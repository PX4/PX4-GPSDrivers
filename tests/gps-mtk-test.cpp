#include "mtk.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <vector>

struct Receiver {
	std::vector<uint8_t> data;
	size_t position{0};
	bool clock_set{false};
};

static int callback(GPSCallbackType type, void *data, int size, void *user)
{
	Receiver &receiver = *static_cast<Receiver *>(user);

	if (type == GPSCallbackType::readDeviceData) {
		const size_t count = std::min(receiver.data.size() - receiver.position, size_t(size));
		memcpy(data, receiver.data.data() + receiver.position, count);
		receiver.position += count;
		return static_cast<int>(count);
	}

	if (type == GPSCallbackType::setClock) {
		receiver.clock_set = true;
	}

	return 0;
}

static std::vector<uint8_t> message(uint32_t date, uint32_t utc_time)
{
	gps_mtk_packet_t packet{};
	packet.date = date;
	packet.utc_time = utc_time;
	const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&packet);

	for (size_t i = 0; i < sizeof(packet) - 2; ++i) {
		packet.ck_a += bytes[i];
		packet.ck_b += packet.ck_a;
	}

	std::vector<uint8_t> out{MTK_SYNC1_V19, MTK_SYNC2};
	out.insert(out.end(), bytes, bytes + sizeof(packet));
	return out;
}

int main()
{
	const struct {
		const char *name;
		uint32_t date; // ddmmyy
		uint32_t utc_time; // hhmmssmmm
		uint64_t expected; // 0 if the time is not usable
	} cases[] = {
		{"valid", 80926, 155809123, 1788883089123000},
		{"end-of-day", 311226, 235959999, 1798761599999000},
		{"no-time", 0, 0, 0},
		{"date-overflow", UINT32_MAX, 155809123, 0},
		{"time-overflow", 80926, UINT32_MAX, 0},
		{"invalid-day", 320926, 155809123, 0},
		{"invalid-month", 81326, 155809123, 0},
		{"invalid-hour", 80926, 240000000, 0},
	};

	bool success = true;

	for (const auto &test : cases) {
		Receiver receiver{message(test.date, test.utc_time)};
		sensor_gnss_s gnss{};
		gnss.time_utc_usec = 1;
		GPSDriverMTK driver(callback, &receiver, &gnss);

		if (driver.receive(100) != 1 || gnss.time_utc_usec != test.expected || receiver.clock_set != (test.expected != 0)) {
			std::fprintf(stderr, "%s: expected %llu, got %llu, clock set: %d\n", test.name,
				     static_cast<unsigned long long>(test.expected),
				     static_cast<unsigned long long>(gnss.time_utc_usec), receiver.clock_set);
			success = false;
		}
	}

	return success ? 0 : 1;
}
