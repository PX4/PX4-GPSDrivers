#include "ashtech.h"

#include <algorithm>
#include <cstdio>
#include <deque>
#include <stdexcept>
#include <string>
#include <vector>

// Keep checks active in Release, too.
#define CHECK(condition) do { if (!(condition)) { \
			throw std::runtime_error(std::string("line ") + std::to_string(__LINE__) + ": " #condition); \
		} } while (0)

static std::string sentence(const std::string &body, bool valid_checksum = true)
{
	uint8_t checksum = 0;

	for (const char c : body) {
		checksum ^= uint8_t(c);
	}

	if (!valid_checksum) {
		checksum ^= 0x01;
	}

	char tail[8];
	snprintf(tail, sizeof(tail), "*%02X\r\n", checksum);
	return "$" + body + tail;
}

class Receiver
{
public:
	size_t read_chunk = 32;
	std::vector<std::string> written;
	std::vector<SurveyInStatus> surveys;

	static int callback(GPSCallbackType type, void *data, int size, void *user)
	{
		return static_cast<Receiver *>(user)->handle(type, data, size);
	}

	void queue(const std::string &bytes)
	{
		incoming.insert(incoming.end(), bytes.begin(), bytes.end());
	}

	bool idle() const { return incoming.empty(); }

private:
	std::deque<uint8_t> incoming;

	int handle(GPSCallbackType type, void *data, int size)
	{
		switch (type) {
		case GPSCallbackType::readDeviceData: {
				if (incoming.empty()) {
					gps_test_time += 50 * 1000; // nothing to read: let the driver's timeouts run
					return 0;
				}

				const size_t n = std::min({read_chunk, incoming.size(), size_t(size)});

				for (size_t i = 0; i < n; ++i) {
					static_cast<uint8_t *>(data)[i] = incoming.front();
					incoming.pop_front();
				}

				gps_test_time += 1000;
				return int(n);
			}

		case GPSCallbackType::writeDeviceData:
			written.emplace_back(static_cast<const char *>(data), size_t(size));
			return size;

		case GPSCallbackType::surveyInStatus:
			surveys.push_back(*static_cast<const SurveyInStatus *>(data));
			return 0;

		default:
			return 0;
		}
	}
};

struct Fixture {
	Receiver receiver;
	sensor_gnss_s position{};
	satellite_info_s satellite_info{};
	GPSDriverAshtech driver{Receiver::callback, &receiver, &position, &satellite_info};

	Fixture()
	{
		gps_test_time = 1000000;
	}

	void receiveAll()
	{
		for (int calls = 0; calls < 10 && !receiver.idle(); ++calls) {
			driver.receive(100);
		}

		CHECK(receiver.idle());
	}
};

// The receive buffer is not cleared between sentences. A handler asking for more fields than a sentence has
// used to read on past the checksum into what an earlier, longer sentence left in the buffer.
static void fieldsEndAtTheChecksum()
{
	Fixture f;
	// dropped for its checksum, but its bytes stay in the buffer
	f.receiver.queue(sentence("GPGST" + std::string(14, 'X') + "777.5,888.25," + std::string(20, 'Y'), false));
	// 8 commas as GST requires, two of them in the talker field: only 6 fields follow
	f.receiver.queue(sentence(",,GST,1,2,3,4,5,6"));
	f.receiveAll();

	CHECK(f.position.eph == 6.f); // latitude error 6, no longitude error in the sentence
	CHECK(f.position.epv == 0.f); // no height error in the sentence
}

// The same for the survey-in receipt: a "STARTED" receipt is not a "FINISHED" one because an earlier sentence
// left that word further on in the buffer.
static void receiptEndsAtTheChecksum()
{
	Fixture f;
	f.receiver.queue(sentence("PASHR," + std::string(60, 'X') +
				  ",FINISHED,114642.81,28.12.2011,5542.5178481,N,03739.2954994,E,176.334,OK", false));
	f.receiver.queue(sentence("PASHR,RECEIPT,POS,AVG,STARTED"));
	f.receiveAll();

	CHECK(f.receiver.surveys.empty());
	CHECK(f.receiver.written.empty());
}

int main()
{
	const struct {
		const char *name;
		void (*run)();
	} cases[] = {
		{"fields-end-at-the-checksum", fieldsEndAtTheChecksum},
		{"receipt-ends-at-the-checksum", receiptEndsAtTheChecksum},
	};

	bool success = true;

	for (const auto &test : cases) {
		try {
			test.run();
			std::printf("PASS %s\n", test.name);

		} catch (const std::exception &error) {
			std::fprintf(stderr, "FAIL %s: %s\n", test.name, error.what());
			success = false;
		}
	}

	return success ? 0 : 1;
}
