#include "ubx.h"

#include <algorithm>
#include <cstdio>
#include <deque>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

// Keep checks active in Release, too.
#define CHECK(condition) do { if (!(condition)) { \
			throw std::runtime_error(std::string("line ") + std::to_string(__LINE__) + ": " #condition); \
		} } while (0)

using Bytes = std::vector<uint8_t>;

static uint32_t littleEndian(const Bytes &bytes, size_t offset, size_t width)
{
	CHECK(offset + width <= bytes.size());
	uint32_t value = 0;

	for (size_t i = 0; i < width; ++i) {
		value |= uint32_t(bytes[offset + i]) << (8 * i);
	}

	return value;
}

static Bytes packet(uint16_t message, const Bytes &payload)
{
	Bytes bytes{0xb5, 0x62, uint8_t(message), uint8_t(message >> 8),
		    uint8_t(payload.size()), uint8_t(payload.size() >> 8)};
	bytes.insert(bytes.end(), payload.begin(), payload.end());
	uint8_t a = 0, b = 0;

	for (size_t i = 2; i < bytes.size(); ++i) {
		a += bytes[i];
		b += a;
	}

	bytes.push_back(a);
	bytes.push_back(b);
	return bytes;
}

enum class SurveyReply { stopped, active, valid, silent, bad_checksum, bad_length };

class Receiver
{
public:
	std::vector<SurveyReply> replies{SurveyReply::stopped};
	bool reject_disable = false;
	bool reject_start = false;
	bool fail_poll_write = false;
	bool silent = false; // never answers, like a port with nothing attached
	GPSHelper *abort_driver = nullptr; // aborted from the read callback once abort_at has passed
	gps_abstime abort_at = 0;
	unsigned abort_at_read = 0; // when set, abort at this read instead of at abort_at
	unsigned reads = 0;
	gps_abstime aborted_at = 0;
	unsigned reads_after_abort = 0;
	size_t read_chunk = 7; // Exercise packet fragmentation through the real parser.
	unsigned polls = 0;
	unsigned starts = 0;
	unsigned status_callbacks = 0;
	unsigned rtcm_enables = 0;
	std::vector<uint32_t> modes;
	std::map<uint32_t, uint32_t> start_settings;
	std::string hardware = "00190000";
	std::string module = "MOD=ZED-F9P";
	std::set<uint32_t> unknown_keys; // a VALSET holding any of these is rejected whole
	std::map<uint32_t, uint32_t> applied;
	gps_abstime disabled_at = 0;
	gps_abstime started_at = 0;

	static int callback(GPSCallbackType type, void *data, int size, void *user)
	{
		return static_cast<Receiver *>(user)->handle(type, data, size);
	}

	void survey(SurveyReply reply)
	{
		if (reply == SurveyReply::silent) {
			return;
		}

		// NAV-SVIN has a 40-byte payload: validity at offset 36, active at 37.
		Bytes payload(40, 0);
		payload[36] = reply == SurveyReply::valid;
		payload[37] = reply == SurveyReply::active;

		if (reply == SurveyReply::bad_length) {
			payload.push_back(0);
		}

		Bytes bytes = packet(UBX_MSG_NAV_SVIN, payload);

		if (reply == SurveyReply::bad_checksum) {
			bytes.back() ^= 0xff;
		}

		queue(bytes);
	}

	struct Satellite {
		uint8_t gnss_id;
		uint8_t sv_id;
		int16_t azimuth = 0;
		int8_t elevation = 0;
	};

	// NAV-SAT: 8-byte header with numSvs at offset 5, then 12 bytes per satellite.
	// Each starts with gnssId, svId, cno and elev, then azim as a little-endian I2.
	void satellites(const std::vector<Satellite> &sats)
	{
		Bytes payload(8, 0);
		payload[4] = 1;
		payload[5] = uint8_t(sats.size());

		for (const Satellite &sat : sats) {
			Bytes satellite(12, 0);
			satellite[0] = sat.gnss_id;
			satellite[1] = sat.sv_id;
			satellite[3] = uint8_t(sat.elevation);
			satellite[4] = uint8_t(uint16_t(sat.azimuth));
			satellite[5] = uint8_t(uint16_t(sat.azimuth) >> 8);
			payload.insert(payload.end(), satellite.begin(), satellite.end());
		}

		queue(packet(UBX_MSG_NAV_SAT, payload));
	}

private:
	Bytes outgoing;
	std::deque<uint8_t> incoming;

	void queue(const Bytes &bytes)
	{
		incoming.insert(incoming.end(), bytes.begin(), bytes.end());
	}

	void process(const Bytes &bytes)
	{
		const auto message = uint16_t(littleEndian(bytes, 2, 2));
		const Bytes payload(bytes.begin() + 6, bytes.end() - 2);
		CHECK(bytes == packet(message, payload)); // Validate outgoing framing/checksum.

		if (silent) {
			return;
		}

		if (message == UBX_MSG_MON_VER) {
			CHECK(payload.empty());
			Bytes version(70, 0);
			memcpy(version.data(), "HPG 1.32", 8);
			memcpy(version.data() + 30, hardware.data(), hardware.size());
			memcpy(version.data() + 40, module.data(), module.size());
			queue(packet(message, version));
			return;
		}

		if (message == UBX_MSG_NAV_SVIN) {
			CHECK(payload.empty());
			CHECK(!modes.empty() && modes.back() == 0);
			++polls;
			survey(replies.at(std::min<size_t>(polls - 1, replies.size() - 1)));
			return;
		}

		CHECK(message == UBX_MSG_CFG_VALSET);
		CHECK(payload.size() >= 4);
		std::map<uint32_t, uint32_t> settings;

		for (size_t i = 4; i < payload.size();) {
			const uint32_t key = littleEndian(payload, i, 4);
			i += 4;
			const unsigned size_code = (key >> 28) & 7;
			CHECK(size_code >= 1 && size_code <= 4);
			const size_t width = size_code <= 2 ? 1 : size_code == 3 ? 2 : 4;
			settings[key] = littleEndian(payload, i, width);
			i += width;
		}

		bool reject = false;
		const auto mode = settings.find(UBX_CFG_KEY_TMODE_MODE);

		if (mode != settings.end()) {
			modes.push_back(mode->second);

			if (mode->second == 0) {
				disabled_at = gps_test_time;
				reject = reject_disable;

			} else if (mode->second == 1) {
				++starts;
				started_at = gps_test_time;
				start_settings = settings;
				reject = reject_start;
			}
		}

		const auto rtcm = settings.find(UBX_CFG_KEY_MSGOUT_RTCM_3X_TYPE1005_I2C + 1);

		if (rtcm != settings.end() && rtcm->second == 1) {
			++rtcm_enables;
		}

		for (const auto &setting : settings) {
			reject |= unknown_keys.count(setting.first) != 0;
		}

		if (!reject) {
			for (const auto &setting : settings) {
				applied[setting.first] = setting.second;
			}
		}

		queue(packet(reject ? UBX_MSG_ACK_NAK : UBX_MSG_ACK_ACK,
		{uint8_t(message), uint8_t(message >> 8)}));
	}

	int handle(GPSCallbackType type, void *data, int size)
	{
		if (type == GPSCallbackType::readDeviceData) {
			++reads;

			if (abort_driver) {
				if (abort_driver->aborted()) {
					++reads_after_abort;

				} else if (abort_at_read != 0 ? reads >= abort_at_read : gps_test_time >= abort_at) {
					// What the host does when it is shutting down
					abort_driver->abort();
					aborted_at = gps_test_time;
					return -1;
				}
			}

			int timeout;
			memcpy(&timeout, data, sizeof(timeout));
			CHECK(timeout >= 0);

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

			return static_cast<int>(count);
		}

		if (type == GPSCallbackType::writeDeviceData) {
			if (abort_driver && abort_driver->aborted()) {
				// A driver may still send what it would have sent next; nothing answers it.
				return size;
			}

			const auto *bytes = static_cast<const uint8_t *>(data);

			if (fail_poll_write && outgoing.empty() && size >= 4
			    && bytes[2] == 0x01 && bytes[3] == 0x3b) {
				return -1;
			}

			outgoing.insert(outgoing.end(), bytes, bytes + size);

			if (outgoing.size() >= 6 && outgoing.size() == littleEndian(outgoing, 4, 2) + 8) {
				const Bytes complete = std::move(outgoing);
				outgoing.clear();
				process(complete);
			}

			return size;
		}

		if (type == GPSCallbackType::surveyInStatus) {
			++status_callbacks;
		}

		return 0;
	}
};

struct Fixture {
	Receiver receiver;
	sensor_gnss_s position{};
	satellite_info_s satellite_info{};
	GPSDriverUBX driver{GPSHelper::Interface::UART, Receiver::callback, &receiver,
			     &position, &satellite_info, GPSDriverUBX::Settings{}};

	Fixture()
	{
		gps_test_time = 0;
		driver.setSurveyInSpecs(12500, 60);
	}

	int configure(unsigned baudrate = 115200)
	{
		GPSHelper::GPSConfig config{};
		config.output_mode = GPSHelper::OutputMode::RTCM;
		return driver.configure(baudrate, config);
	}

	void success(unsigned expected_polls)
	{
		CHECK(configure() == 0);
		CHECK(driver.receiverReady());
		CHECK(receiver.modes == std::vector<uint32_t>({0, 1}));
		CHECK(receiver.polls == expected_polls);
		CHECK(receiver.starts == 1);
		CHECK(receiver.start_settings.at(UBX_CFG_KEY_TMODE_SVIN_MIN_DUR) == 60);
		CHECK(receiver.start_settings.at(UBX_CFG_KEY_TMODE_SVIN_ACC_LIMIT) == 12500);
		CHECK(receiver.start_settings.at(UBX_CFG_KEY_MSGOUT_UBX_NAV_SVIN_I2C + 1) == 5);
		CHECK(receiver.start_settings.at(UBX_CFG_KEY_MSGOUT_UBX_NAV_SVIN_I2C + 3) == 5);
		CHECK(receiver.status_callbacks == 0);
		CHECK(receiver.rtcm_enables == 0);
	}

	void timeout()
	{
		CHECK(configure() < 0);
		CHECK(!driver.receiverReady());
		CHECK(receiver.modes == std::vector<uint32_t>({0}));
		CHECK(receiver.starts == 0);
		CHECK(receiver.polls > 1 && receiver.polls <= 31);
		CHECK(gps_test_time - receiver.disabled_at >= 3000000);
		CHECK(gps_test_time - receiver.disabled_at < 3300000);
		CHECK(receiver.status_callbacks == 0);
		CHECK(receiver.rtcm_enables == 0);
	}
};

// What the receiver ends up with for host corrections and Galileo HAS on a ZED-X20P whose firmware lacks
// `unknown_keys`. Both start as u-center can leave them, opposite to what the mode needs.
static void galileoHas(GPSDriverUBX::UBXMode mode, const std::set<uint32_t> &unknown_keys, uint32_t host, uint32_t has)
{
	const bool has_mode = mode == GPSDriverUBX::UBXMode::GalileoHAS;
	Receiver receiver;
	receiver.hardware = "000B0000";
	receiver.module = "MOD=ZED-X20P";
	receiver.unknown_keys = unknown_keys;
	receiver.applied[UBX_CFG_KEY_NAVCOR_ENABLE_HOST] = has_mode;
	receiver.applied[UBX_CFG_KEY_NAVCOR_ENABLE_GAL_HAS] = !has_mode;
	sensor_gnss_s position{};
	GPSDriverUBX::Settings settings{};
	settings.mode = mode;
	gps_test_time = 0;
	GPSDriverUBX driver{GPSHelper::Interface::UART, Receiver::callback, &receiver, &position, nullptr, settings};
	GPSHelper::GPSConfig config{};
	config.output_mode = GPSHelper::OutputMode::GPS;
	unsigned baudrate = 115200;

	CHECK(driver.configure(baudrate, config) == 0);
	CHECK(driver.receiverReady());
	CHECK(receiver.applied[UBX_CFG_KEY_NAVCOR_ENABLE_HOST] == host);
	CHECK(receiver.applied[UBX_CFG_KEY_NAVCOR_ENABLE_GAL_HAS] == has);
}

int main()
{
	const struct {
		const char *name;
		void (*run)();
	} cases[] = {
		{"already-stopped", [] { Fixture f; f.success(1); }},
		{
			"silent-then-stopped", [] {
				Fixture f;
				f.receiver.replies = {SurveyReply::silent, SurveyReply::stopped};
				f.success(2);
			}
		},
		{
			"delayed-stop", [] {
				Fixture f;
				f.receiver.replies = {SurveyReply::active, SurveyReply::active, SurveyReply::stopped};
				f.success(3);
				CHECK(f.receiver.started_at - f.receiver.disabled_at >= 200000);
			}
		},
		{
			"completed-survey-is-not-stopped", [] {
				Fixture f;
				f.receiver.replies = {SurveyReply::valid, SurveyReply::stopped};
				f.success(2);
			}
		},
		{
			"bad-checksum-is-not-confirmation", [] {
				Fixture f;
				f.receiver.replies = {SurveyReply::bad_checksum, SurveyReply::stopped};
				f.success(2);
			}
		},
		{
			"bad-length-is-not-confirmation", [] {
				Fixture f;
				f.receiver.replies = {SurveyReply::bad_length, SurveyReply::stopped};
				f.success(2);
			}
		},
		{
			"silent-port-outlasts-a-stop-timeout", [] {
				// Why the host needs abort(): a full baud rate scan with nothing attached takes
				// longer than PX4 waits for a module to stop.
				Fixture f;
				f.receiver.silent = true;
				CHECK(f.configure(0) < 0);
				CHECK(gps_test_time > 5000000);
			}
		},
		{
			"abort-ends-configure", [] {
				Fixture f;
				f.receiver.silent = true;
				f.receiver.abort_driver = &f.driver;
				f.receiver.abort_at = 1000000;
				CHECK(f.configure(0) < 0);
				CHECK(f.driver.aborted());
				CHECK(!f.driver.receiverReady());
				CHECK(gps_test_time == f.receiver.aborted_at);
				CHECK(f.driver.receive(1000) < 0);
				CHECK(gps_test_time == f.receiver.aborted_at);
				CHECK(f.receiver.reads_after_abort == 0);
			}
		},
		{
			"abort-ends-receive", [] {
				Fixture f;
				f.success(1);
				f.receiver.abort_driver = &f.driver;
				f.receiver.abort_at = gps_test_time;
				CHECK(f.driver.receive(1000) < 0);
				CHECK(gps_test_time == f.receiver.aborted_at);
				CHECK(f.receiver.reads_after_abort == 0);
			}
		},
		{
			"abort-at-every-read-of-configure", [] {
				// Every wait in configure() has to end on abort. One that doesn't spins on the
				// failed reads with the test clock stopped, and the test times out.
				unsigned total_reads = 0;

				{
					Fixture f;
					f.receiver.replies = {SurveyReply::active, SurveyReply::stopped};
					f.success(2);
					total_reads = f.receiver.reads;
				}

				CHECK(total_reads > 1);

				for (unsigned read = 1; read <= total_reads; ++read)
				{
					Fixture f;
					f.receiver.replies = {SurveyReply::active, SurveyReply::stopped};
					f.receiver.abort_driver = &f.driver;
					f.receiver.abort_at_read = read;
					CHECK(f.configure() < 0);
					CHECK(!f.driver.receiverReady());
					CHECK(f.receiver.reads_after_abort == 0);
				}
			}
		},
		{"active-timeout", [] { Fixture f; f.receiver.replies = {SurveyReply::active}; f.timeout(); }},
		{"valid-timeout", [] { Fixture f; f.receiver.replies = {SurveyReply::valid}; f.timeout(); }},
		{"silent-timeout", [] { Fixture f; f.receiver.replies = {SurveyReply::silent}; f.timeout(); }},
		{
			"reconfigure-does-not-reuse-stop-confirmation", [] {
				Fixture f;
				f.success(1);
				f.receiver = Receiver{};
				f.receiver.replies = {SurveyReply::silent};
				f.timeout();
			}
		},
		{
			"disable-nak", [] {
				Fixture f;
				f.receiver.reject_disable = true;
				CHECK(f.configure() < 0);
				CHECK(!f.driver.receiverReady());
				CHECK(f.receiver.modes == std::vector<uint32_t>({0}));
				CHECK(f.receiver.polls == 0 && f.receiver.starts == 0);
			}
		},
		{
			"start-nak", [] {
				Fixture f;
				f.receiver.reject_start = true;
				CHECK(f.configure() < 0);
				CHECK(!f.driver.receiverReady());
				CHECK(f.receiver.modes == std::vector<uint32_t>({0, 1}));
				CHECK(f.receiver.polls == 1 && f.receiver.starts == 1);
			}
		},
		{
			"poll-write-failure", [] {
				Fixture f;
				f.receiver.fail_poll_write = true;
				CHECK(f.configure() < 0);
				CHECK(!f.driver.receiverReady());
				CHECK(f.receiver.modes == std::vector<uint32_t>({0}));
				CHECK(f.receiver.starts == 0);
			}
		},
		{
			"configured-status-callback", [] {
				Fixture f;
				f.success(1);
				f.receiver.survey(SurveyReply::active);
				f.driver.receive(100);
				CHECK(f.receiver.status_callbacks == 1);
			}
		},
		{
			"fixed-base-does-not-poll", [] {
				Fixture f;
				f.driver.setBasePosition(47.0, 8.0, 500.0f, 1000.0f);
				CHECK(f.configure() == 0);
				CHECK(f.driver.receiverReady());
				CHECK(f.receiver.modes == std::vector<uint32_t>({2}));
				CHECK(f.receiver.polls == 0 && f.receiver.starts == 0);
				CHECK(f.receiver.rtcm_enables == 1);
			}
		},
		{
			"galileo-has-hpg-2.10", [] {
				galileoHas(GPSDriverUBX::UBXMode::GalileoHAS, {}, 0, 1);
				galileoHas(GPSDriverUBX::UBXMode::Normal, {}, 1, 0);
			}
		},
		{
			"galileo-has-hpg-2.11-has-no-host-switch", [] {
				const std::set<uint32_t> unknown{UBX_CFG_KEY_NAVCOR_ENABLE_HOST};
				galileoHas(GPSDriverUBX::UBXMode::GalileoHAS, unknown, 1, 1);
				galileoHas(GPSDriverUBX::UBXMode::Normal, unknown, 0, 0);
			}
		},
		{
			"galileo-has-unsupported-keeps-host-corrections", [] {
				galileoHas(GPSDriverUBX::UBXMode::GalileoHAS, {UBX_CFG_KEY_NAVCOR_ENABLE_GAL_HAS}, 1, 0);
				galileoHas(GPSDriverUBX::UBXMode::GalileoHAS,
				{UBX_CFG_KEY_NAVCOR_ENABLE_HOST, UBX_CFG_KEY_NAVCOR_ENABLE_GAL_HAS}, 1, 0);
			}
		},
		{
			"nav-sat-svid-numbering", [] {
				Fixture f;
				f.success(1);
				// BeiDou C1-C5 -> 159-163 and C6-C37 -> 33-64; GLONASS R1 -> 65 follows C37.
				f.receiver.satellites({{3, 1}, {3, 5}, {3, 6}, {3, 37}, {6, 1}, {0, 32}, {2, 1}, {5, 1}});
				f.driver.receive(100); // Returns only for a position; the satellites are parsed on the way.
				const std::vector<uint8_t> expected{159, 163, 33, 64, 65, 32, 211, 193};
				CHECK(f.satellite_info.count == expected.size());
				CHECK(std::equal(expected.begin(), expected.end(), f.satellite_info.svid));
			}
		},
		{
			"nav-sat-azimuth-saturates", [] {
				Fixture f;
				f.success(1);
				// 0..360 degrees scales into 0..255, and anything outside saturates instead of wrapping.
				f.receiver.satellites({{0, 1, -32768}, {0, 2, -1}, {0, 3, 0}, {0, 4, 180},
					{0, 5, 360}, {0, 6, 361}, {0, 7, 567}, {0, 8, 32767}});
				f.driver.receive(100);
				const std::vector<uint8_t> expected{0, 0, 0, 127, 255, 255, 255, 255};
				CHECK(f.satellite_info.count == expected.size());
				CHECK(std::equal(expected.begin(), expected.end(), f.satellite_info.azimuth));
			}
		},
		{
			"nav-sat-elevation-unknown-and-below-horizon", [] {
				Fixture f;
				f.success(1);
				// Anything outside +/-90 is unknown, and a satellite below the horizon is reported on it.
				f.receiver.satellites({{0, 1, 0, -128}, {0, 2, 0, -91}, {0, 3, 0, -90}, {0, 4, 0, -1},
					{0, 5, 0, 0}, {0, 6, 0, 45}, {0, 7, 0, 90}, {0, 8, 0, 91}});
				f.driver.receive(100);
				const std::vector<uint8_t> expected{255, 255, 0, 0, 0, 45, 90, 255};
				CHECK(f.satellite_info.count == expected.size());
				CHECK(std::equal(expected.begin(), expected.end(), f.satellite_info.elevation));
			}
		},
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
