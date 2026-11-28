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
// probe with the bare prompt; queued SBF blocks are handed out as they are.
class Receiver
{
public:
	static int callback(GPSCallbackType type, void *data, int size, void *user)
	{
		return static_cast<Receiver *>(user)->handle(type, data, size);
	}

	void queue(const Bytes &bytes)
	{
		pending.push_back(bytes);
	}

private:
	std::deque<Bytes> pending;

	void reply(const std::string &command)
	{
		const std::string text = command == "\n\r" ? std::string("COM1>") : "$R: " + command + "\r\nCOM1>";
		pending.emplace_back(text.begin(), text.end());
	}

	int handle(GPSCallbackType type, void *data, int size)
	{
		if (type == GPSCallbackType::readDeviceData) {
			int timeout;
			memcpy(&timeout, data, sizeof(timeout));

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
			reply(std::string(static_cast<const char *>(data), size_t(size)));
			return size;
		}

		return 0;
	}
};

static void put(Bytes &bytes, size_t offset, uint64_t value, size_t width)
{
	for (size_t i = 0; i < width; ++i) {
		bytes[offset + i] = uint8_t(value >> (8 * i));
	}
}

static void putDouble(Bytes &bytes, size_t offset, double value)
{
	uint64_t bits;
	memcpy(&bits, &value, sizeof(bits));
	put(bytes, offset, bits, 8);
}

// CRC-16-CCITT, polynomial 0x1021, seed 0, no reflection, no final XOR (SBF reference guide)
static uint16_t crc16(const Bytes &bytes, size_t offset)
{
	uint16_t crc = 0;

	for (size_t i = offset; i < bytes.size(); ++i) {
		crc = uint16_t(crc ^ (bytes[i] << 8));

		for (int bit = 0; bit < 8; ++bit) {
			crc = (crc & 0x8000) ? uint16_t((crc << 1) ^ 0x1021) : uint16_t(crc << 1);
		}
	}

	return crc;
}

// SBF block: Sync(2) CRC(2) ID(2) Length(2), then the body; the CRC covers ID to the end of the block
static Bytes block(uint16_t id, Bytes bytes)
{
	bytes[0] = '$';
	bytes[1] = '@';
	put(bytes, 4, id, 2);
	put(bytes, 6, bytes.size(), 2);
	put(bytes, 2, crc16(bytes, 4), 2);
	return bytes;
}

// PVTGeodetic (SBF reference guide): revision 0 ends with AlertFlag at byte 84 (Length 88 with padding), revision 1
// adds NrBases and PPPInfo in that padding, revision 2 adds Latency, HAccuracy, VAccuracy and Misc (Length 96).
// Offsets are from the start of the block.
static Bytes pvtGeodetic(double latitude, double longitude, unsigned revision)
{
	Bytes bytes(revision >= 2 ? 96 : 88, 0);
	put(bytes, 8, 345600000, 4);     // TOW [ms]
	put(bytes, 12, 2300, 2);         // WNc
	bytes[14] = 1;                   // Mode: stand-alone PVT
	putDouble(bytes, 16, latitude);  // [rad]
	putDouble(bytes, 24, longitude); // [rad]
	putDouble(bytes, 32, 100.0);     // height
	bytes[74] = 12;                  // NrSV

	if (revision >= 2) {
		put(bytes, 90, 150, 2); // HAccuracy [cm]
		put(bytes, 92, 250, 2); // VAccuracy [cm]
	}

	return block(uint16_t(4007 | revision << 13), bytes);
}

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

static void revision2Block()
{
	Fixture f;
	CHECK(f.configure() == 0);

	f.receiver.queue(pvtGeodetic(0.7, 0.5, 2));
	CHECK(f.driver.receive(100) > 0);
	CHECK(f.position.latitude > 40.1 && f.position.latitude < 40.2);
	CHECK(f.position.timestamp != 0);
	CHECK(f.position.eph == 0.75f && f.position.epv == 1.25f);
}

// A revision 0 or 1 block carries a position but no accuracy: the accuracy must not be taken from the bytes the
// previous, revision 2 block left in the buffer.
static void revision0BlockHasNoAccuracy()
{
	Fixture f;
	CHECK(f.configure() == 0);

	f.receiver.queue(pvtGeodetic(0.7, 0.5, 2));
	CHECK(f.driver.receive(100) > 0);
	CHECK(f.position.eph == 0.75f);

	f.position = sensor_gnss_s{};
	f.receiver.queue(pvtGeodetic(0.6, 0.5, 0));
	CHECK(f.driver.receive(100) > 0);
	CHECK(f.position.timestamp != 0);
	CHECK(f.position.latitude > 34.3 && f.position.latitude < 34.4);
	CHECK(f.position.eph == 65535 / 200.f && f.position.epv == 65535 / 200.f); // HAccuracy/VAccuracy Do-Not-Use
}

// A block that passes the CRC but is shorter than revision 0 used to be completed from the previous block, or
// from the uninitialized buffer, and published as a new position.
static void shortBlockIsIgnored()
{
	Fixture f;
	CHECK(f.configure() == 0);
	const Bytes header_only = block(4007, Bytes(8, 0)); // Length 8: no payload at all
	const Bytes truncated = block(4007, Bytes(84, 0));  // ends before AlertFlag

	for (const Bytes &bytes : {header_only, truncated}) {
		f.receiver.queue(bytes);
		CHECK(f.driver.receive(100) <= 0);
		CHECK(f.position.timestamp == 0);
	}

	f.receiver.queue(pvtGeodetic(0.7, 0.5, 2));
	CHECK(f.driver.receive(100) > 0);
	CHECK(f.position.timestamp != 0);

	for (const Bytes &bytes : {header_only, truncated}) {
		f.position = sensor_gnss_s{};
		f.receiver.queue(bytes);
		CHECK(f.driver.receive(100) <= 0);
		CHECK(f.position.timestamp == 0 && f.position.latitude == 0.0);
	}
}

int main()
{
	const struct {
		const char *name;
		void (*run)();
	} cases[] = {
		{"revision-2-block", revision2Block},
		{"revision-0-block-has-no-accuracy", revision0BlockHasNoAccuracy},
		{"short-block-is-ignored", shortBlockIsIgnored},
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
