#include "ashtech.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <stdexcept>
#include <string>
#include <vector>

// Keep checks active in Release, too.
#define CHECK(condition) do { if (!(condition)) { \
			throw std::runtime_error(std::string("line ") + std::to_string(__LINE__) + ": " #condition); \
		} } while (0)

static std::string sentence(const std::string &body)
{
	uint8_t checksum = 0;

	for (const char c : body) {
		checksum ^= uint8_t(c);
	}

	char tail[8];
	snprintf(tail, sizeof(tail), "*%02X\r\n", checksum);
	return "$" + body + tail;
}

// The successful survey-in result, as documented in ashtech.cpp.
static const std::string finished =
	"PASHR,RECEIPT,POS,AVG,100,FINISHED,114642.81,28.12.2011,5542.5178481,N,03739.2954994,E,176.334,OK,CONTINUOUS,100.20";

class Receiver
{
public:
	bool answer_commands = false; // reply to the driver's commands like a Trimble MB-Two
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

	unsigned count(const std::string &prefix) const
	{
		return unsigned(std::count_if(written.begin(), written.end(), [&prefix](const std::string & command) {
			return command.compare(0, prefix.size(), prefix) == 0;
		}));
	}

	unsigned validSurveys() const
	{
		return unsigned(std::count_if(surveys.begin(), surveys.end(), [](const SurveyInStatus & status) {
			return (status.flags & 1) != 0;
		}));
	}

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

		case GPSCallbackType::writeDeviceData: {
				const std::string command(static_cast<const char *>(data), size_t(size));
				written.push_back(command);

				if (answer_commands) {
					reply(command);
				}

				return size;
			}

		case GPSCallbackType::surveyInStatus:
			surveys.push_back(*static_cast<const SurveyInStatus *>(data));
			return 0;

		default:
			return 0;
		}
	}

	void reply(const std::string &command)
	{
		if (command.compare(0, 10, "$PASHQ,PRT") == 0) {
			queue(sentence("PASHR,PRT,A,9"));

		} else if (command.compare(0, 10, "$PASHQ,RID") == 0) {
			queue(sentence("PASHR,RID,MB2,0"));

		} else if (command.compare(0, 14, "$PASHS,POS,AVG") == 0) {
			queue(sentence("PASHR,RECEIPT,POS,AVG,STARTED,INTERVAL,100,114502.56,28.12.2011"));

		} else if (command.compare(0, 7, "$PASHS,") == 0) {
			queue(sentence("PASHR,ACK"));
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
};

// A survey-in result the driver did not ask for must not reconfigure the receiver. It used to call
// activateRTCMOutput(), whose ACK waits receive and handle the next result in turn, one call nesting
// deeper for every result.
static void unsolicitedSurveyInResultIsIgnored()
{
	Fixture f;

	for (int i = 0; i < 10; ++i) {
		f.receiver.queue(sentence(finished));
	}

	for (int calls = 0; calls < 100 && !f.receiver.idle(); ++calls) {
		f.driver.receive(100);
	}

	CHECK(f.receiver.idle());
	CHECK(f.receiver.surveys.empty());
	CHECK(f.receiver.written.empty());
}

// RTCM output on an MB-Two: the first position starts the survey-in, its result is reported once and
// enables the RTCM messages. A repeated result changes nothing.
static void surveyInCompletesOnce()
{
	Fixture f;
	f.receiver.answer_commands = true;
	f.driver.setSurveyInSpecs(20000, 100);

	unsigned baudrate = 0;
	GPSHelper::GPSConfig config{};
	config.output_mode = GPSHelper::OutputMode::RTCM;
	CHECK(f.driver.configure(baudrate, config) == 0);
	CHECK(f.receiver.count("$PASHS,RT3,") == 0);

	f.receiver.queue(sentence("PASHR,POS,3,10,125410.00,5525.8138702,N,03833.9587380,E,131.555,"
				  "1.0,0.0,0.007,-0.001,2.0,1.0,1.7,1.0,"));
	CHECK(f.driver.receive(100) > 0);
	CHECK(f.receiver.count("$PASHS,POS,AVG,100") == 1);
	CHECK(f.receiver.validSurveys() == 0);

	f.receiver.queue(sentence(finished));
	f.driver.receive(100);
	CHECK(f.receiver.validSurveys() == 1);
	CHECK(std::fabs(f.receiver.surveys.back().latitude - (55. + 42.5178481 / 60.)) < 1e-7);
	CHECK(std::fabs(f.receiver.surveys.back().longitude - (37. + 39.2954994 / 60.)) < 1e-7);
	CHECK(f.receiver.count("$PASHS,RT3,") == 13);

	f.receiver.queue(sentence(finished));
	f.driver.receive(100);
	CHECK(f.receiver.validSurveys() == 1);
	CHECK(f.receiver.count("$PASHS,RT3,") == 13);
}

int main()
{
	const struct {
		const char *name;
		void (*run)();
	} cases[] = {
		{"unsolicited-survey-in-result-is-ignored", unsolicitedSurveyInResultIsIgnored},
		{"survey-in-completes-once", surveyInCompletesOnce},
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
