#include "emlid_reach.h"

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

class Receiver
{
public:
	bool read_error = false; // the platform reports an I/O error: the read callback returns < 0
	size_t read_chunk = 7;   // exercise message fragmentation through the real parser
	unsigned reads = 0;

	static int callback(GPSCallbackType type, void *data, int size, void *user)
	{
		return static_cast<Receiver *>(user)->handle(type, data, size);
	}

	void queue(const Bytes &bytes)
	{
		incoming.insert(incoming.end(), bytes.begin(), bytes.end());
	}

private:
	std::deque<uint8_t> incoming;

	int handle(GPSCallbackType type, void *data, int size)
	{
		if (type == GPSCallbackType::readDeviceData) {
			++reads;
			int timeout;
			memcpy(&timeout, data, sizeof(timeout));
			CHECK(timeout >= 0);

			if (read_error) {
				gps_test_time += 1000;
				return -1;
			}

			if (incoming.empty()) {
				// The driver's deadlines use strict comparisons; move past the timeout.
				gps_test_time += uint64_t(timeout) * 1000 + 1;
				return 0;
			}

			gps_test_time += 1000;
			const size_t count = std::min({incoming.size(), size_t(size), read_chunk});

			for (size_t i = 0; i < count; ++i) {
				static_cast<uint8_t *>(data)[i] = incoming.front();
				incoming.pop_front();
			}

			return int(count);
		}

		if (type == GPSCallbackType::writeDeviceData) {
			return size;
		}

		return 0;
	}
};

static void put(Bytes &bytes, uint64_t value, size_t width)
{
	for (size_t i = 0; i < width; ++i) {
		bytes.push_back(uint8_t(value >> (8 * i)));
	}
}

static void putDouble(Bytes &bytes, double value)
{
	uint64_t bits;
	memcpy(&bits, &value, sizeof(bits));
	put(bytes, bits, 8);
}

// ERB frame: 'E' 'R' ID Length(2) payload CK_A CK_B, checksum over ID..payload
static Bytes erb(uint8_t id, const Bytes &payload)
{
	Bytes bytes{'E', 'R', id, uint8_t(payload.size()), uint8_t(payload.size() >> 8)};
	bytes.insert(bytes.end(), payload.begin(), payload.end());
	uint8_t a = 0, b = 0;

	for (size_t i = 2; i < bytes.size(); ++i) {
		a = uint8_t(a + bytes[i]);
		b = uint8_t(b + a);
	}

	bytes.push_back(a);
	bytes.push_back(b);
	return bytes;
}

static Bytes navStatus(uint32_t time_gps)
{
	Bytes payload;
	put(payload, time_gps, 4);
	put(payload, 2300, 2); // week
	put(payload, 1, 1);    // fix type: single
	put(payload, 1, 1);    // fix status: valid
	put(payload, 10, 1);   // satellites used
	return erb(0x03, payload);
}

static Bytes position(uint32_t time_gps, double latitude, double longitude)
{
	Bytes payload;
	put(payload, time_gps, 4);
	putDouble(payload, longitude);
	putDouble(payload, latitude);
	putDouble(payload, 100.0); // altitude above the ellipsoid
	putDouble(payload, 60.0);  // altitude above mean sea level
	put(payload, 1500, 4);     // horizontal accuracy [mm]
	put(payload, 2500, 4);     // vertical accuracy [mm]
	return erb(0x02, payload);
}

static Bytes velocity(uint32_t time_gps)
{
	Bytes payload;
	put(payload, time_gps, 4);
	put(payload, 100, 4);     // north [cm/s]
	put(payload, 200, 4);     // east
	put(payload, 0, 4);       // down
	put(payload, 224, 4);     // speed
	put(payload, 6343495, 4); // heading [1e-5 deg]
	put(payload, 30, 4);      // speed accuracy
	return erb(0x05, payload);
}

struct Fixture {
	Receiver receiver;
	sensor_gnss_s position{};
	satellite_info_s satellite_info{};
	GPSDriverEmlidReach driver{Receiver::callback, &receiver, &position, &satellite_info};

	Fixture()
	{
		gps_test_time = 0;
	}

	int configure()
	{
		unsigned baudrate = 0;
		GPSHelper::GPSConfig config{};
		config.output_mode = GPSHelper::OutputMode::GPS;
		return driver.configure(baudrate, config);
	}
};

static void configureAndReceive()
{
	Fixture f;

	// the connection test wants 5 well-formed sentences
	for (int i = 0; i < 5; ++i) {
		f.receiver.queue(navStatus(1000));
	}

	CHECK(f.configure() == 0);
	f.receiver.queue(navStatus(2000));
	f.receiver.queue(position(2000, 41.0, 29.0));
	f.receiver.queue(velocity(2000));
	CHECK(f.driver.receive(100) == 1);
	CHECK(f.position.latitude == 41.0 && f.position.longitude == 29.0);
	CHECK(f.position.fix_type == 3 && f.position.satellites_used == 10);
}

// A failing read() (< 0) was stored in an unsigned length, and the parse loop then walked the 150-byte stack
// buffer with a wrapping uint8_t index and never returned.
static void readErrorReturns()
{
	Fixture f;
	f.receiver.read_error = true;
	CHECK(f.configure() < 0);
	CHECK(f.driver.receive(100) < 0);
	CHECK(f.receiver.reads > 0);
}

int main()
{
	const struct {
		const char *name;
		void (*run)();
	} cases[] = {
		{"configure-and-receive", configureAndReceive},
		{"read-error-returns", readErrorReturns},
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
