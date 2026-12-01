#include "sbf.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <deque>
#include <stdexcept>
#include <string>
#include <vector>

// Keep checks active in Release, too.
#define CHECK(condition) do { if (!(condition)) { \
			throw std::runtime_error(std::string("line ") + std::to_string(__LINE__) + ": " #condition); \
		} } while (0)

using Bytes = std::vector<uint8_t>;

// Scripted Septentrio receiver: answers every command with "$R: <command>" and its prompt, and the "\n\r"
// probe with the bare prompt, handing the replies out in the chunks a serial port would return.
class Receiver
{
public:
	std::vector<size_t> chunks; // chunk sizes of each reply, the last one repeats; empty: one chunk
	size_t filler = 0;          // bytes still streaming from before the command, ahead of each reply
	int shortest_read = 1 << 30;
	unsigned commands = 0;

	static int callback(GPSCallbackType type, void *data, int size, void *user)
	{
		return static_cast<Receiver *>(user)->handle(type, data, size);
	}

private:
	std::deque<Bytes> pending;

	void reply(const std::string &command)
	{
		std::string text(filler, 'x');
		text += command == "\n\r" ? std::string("COM1>") : "$R: " + command + "\r\nCOM1>";
		const Bytes bytes(text.begin(), text.end());

		for (size_t pos = 0, k = 0; pos < bytes.size(); ++k) {
			const size_t size = chunks.empty() ? bytes.size() : chunks[std::min(k, chunks.size() - 1)];
			const size_t n = std::min(size, bytes.size() - pos);
			pending.emplace_back(bytes.begin() + long(pos), bytes.begin() + long(pos + n));
			pos += n;
		}
	}

	int handle(GPSCallbackType type, void *data, int size)
	{
		if (type == GPSCallbackType::readDeviceData) {
			shortest_read = std::min(shortest_read, size);
			int timeout = 0;

			// read() passes the timeout in the first sizeof(int) bytes of the buffer
			if (size >= int(sizeof(timeout))) {
				memcpy(&timeout, data, sizeof(timeout));
			}

			if (pending.empty()) {
				// The driver's deadlines use strict comparisons; move past the timeout.
				gps_test_time += uint64_t(timeout) * 1000 + 1;
				return 0;
			}

			gps_test_time += 1000;
			Bytes &chunk = pending.front();
			const size_t n = std::min(chunk.size(), size_t(size));
			memcpy(data, chunk.data(), n);
			chunk.erase(chunk.begin(), chunk.begin() + long(n));

			if (chunk.empty()) {
				pending.pop_front();
			}

			return int(n);
		}

		if (type == GPSCallbackType::writeDeviceData) {
			++commands;
			reply(std::string(static_cast<const char *>(data), size_t(size)));
			return size;
		}

		return 0;
	}
};

struct Fixture {
	Receiver receiver;
	sensor_gnss_s position{};
	satellite_info_s satellite_info{};
	GPSDriverSBF driver{Receiver::callback, &receiver, &position, &satellite_info};

	Fixture()
	{
		gps_test_time = 0;
		driver.setSurveyInSpecs(12500, 60);
	}

	int configure()
	{
		unsigned baudrate = 0;
		GPSHelper::GPSConfig config{};
		config.output_mode = GPSHelper::OutputMode::RTCM;
		return driver.configure(baudrate, config);
	}
};

static void configureAcks()
{
	Fixture f;
	CHECK(f.configure() == 0);
	CHECK(f.receiver.commands > 10);
	CHECK(f.receiver.shortest_read >= int(sizeof(int)));
}

// read() stores the timeout in the first sizeof(int) bytes of the buffer it is given, so the reply loops must
// never give it less. A reply that filled the line buffer up to its last few bytes made the next read() write
// past the end of the stack buffer.
static void replyReadsKeepRoomForTimeout()
{
	for (size_t first = 140; first < GPS_READ_BUFFER_SIZE; ++first) {
		Fixture f;
		f.receiver.filler = first;
		f.receiver.chunks = {first, 1};
		f.configure();
		CHECK(f.receiver.commands > 0);
		CHECK(f.receiver.shortest_read >= int(sizeof(int)));
	}
}

int main()
{
	const struct {
		const char *name;
		void (*run)();
	} cases[] = {
		{"configure-acks", configureAcks},
		{"reply-reads-keep-room-for-timeout", replyReadsKeepRoomForTimeout},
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
