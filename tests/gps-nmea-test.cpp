#include "nmea.h"

#include <algorithm>
#include <cmath>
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

// Append the checksum and line ending to an NMEA sentence body (without '$').
static std::string sentence(const std::string &body)
{
	uint8_t checksum = 0;

	for (char c : body) {
		checksum ^= uint8_t(c);
	}

	char tail[8];
	snprintf(tail, sizeof(tail), "*%02X\r\n", checksum);
	return "$" + body + tail;
}

static std::string gga(const std::string &time,
		       const std::string &lat = "4717.11399",
		       const std::string &lon = "00833.91590",
		       const std::string &alt = "499.6")
{
	return sentence("GPGGA," + time + "," + lat + ",N," + lon + ",E,1,08,1.0," + alt + ",M,48.0,M,,");
}

static std::string rmc(const std::string &time, float speed_m_s = 0.f,
		       const std::string &date = "191126", char status = 'A', float track_deg = 0.f)
{
	char speed[16];
	char track[16];
	snprintf(speed, sizeof(speed), "%.4f", speed_m_s * 1.9438445f);
	snprintf(track, sizeof(track), "%.2f", track_deg);
	return sentence("GPRMC," + time + "," + std::string(1, status)
			+ ",4717.11399,N,00833.91590,E," + speed + "," + track + "," + date + ",,");
}

static std::string gst(const std::string &time, float lat_err = 0.3f,
		       float lon_err = 0.4f, float alt_err = 0.5f)
{
	char buf[128];
	snprintf(buf, sizeof(buf), "GPGST,%s,0.50,0.60,0.40,0.00,%.2f,%.2f,%.2f",
		 time.c_str(), (double)lat_err, (double)lon_err, (double)alt_err);
	return sentence(buf);
}

static std::string gsa(float vdop)
{
	char buf[128];
	snprintf(buf, sizeof(buf), "GPGSA,A,3,12,19,06,17,02,09,28,05,,,,,1.50,0.80,%.2f,1",
		 (double)vdop);
	return sentence(buf);
}

static std::string gsv()
{
	return sentence("GPGSV,1,1,01,05,45,100,40");
}

static std::string gll(const std::string &time = "120000.00",
		       const std::string &lat = "4718.00000",
		       const std::string &lon = "00834.00000")
{
	return sentence("GPGLL," + lat + ",N," + lon + ",E," + time + ",A,A");
}

static std::string gns(const std::string &time = "120000.00",
		       const std::string &lat = "4718.00000",
		       const std::string &lon = "00834.00000",
		       const std::string &alt = "600.0")
{
	return sentence("GPGNS," + time + "," + lat + ",N," + lon + ",E,AA,08,1.0," + alt + ",48.0,,,A");
}

static std::string vtg(float track_deg = 90.f, float speed_knots = 20.f)
{
	char buf[128];
	snprintf(buf, sizeof(buf), "GPVTG,%.2f,T,,M,%.3f,N,%.3f,K,A",
		 (double)track_deg, (double)speed_knots, (double)(speed_knots * 1.852f));
	return sentence(buf);
}

static std::string zda(const std::string &time = "120000.00")
{
	return sentence("GPZDA," + time + ",26,11,2019,00,00");
}

// Real Unicore AGRICA sample: 2019-07-26 06:16:09 UTC, velocity north/east/up 0.003/0.001/-0.002 m/s.
static std::string agrica()
{
	return "#AGRICA,68,GPS,FINE,2063,454587000,0,0,18,38;GNSS,236,19,7,26,6,16,9,4,4,12,10,"
	       "9,306.7191,10724.0176,-16.4796,0.0089,0.0070,0.0181,67.9651,29.3584,0.0000,0.003,0.003,0.001,-0.002,0.021,"
	       "0.039,0.025,40.07896719907,116.23652055432,67.3108,-2160482.7849,4383625.2350,4084735.7632,0.0140,0.0125,0.0296,0.0107,"
	       "0.0198,0.0128,40.07627310896,116.11079363322,65.3740,0.00000000000,0.00000000000,0.0000,454587000,38.000,16.723207,-9.406086,0.000000,0.000000,8,0,0,0*e9402e02";
}

static bool has_warning(const std::string &needle)
{
	for (const auto &warning : gps_test_warnings) {
		if (warning.find(needle) != std::string::npos) {
			return true;
		}
	}

	return false;
}

static bool near(float a, float b, float tolerance = 2e-3f)
{
	return std::fabs(a - b) <= tolerance;
}

class Receiver
{
public:
	std::deque<uint8_t> incoming;
	size_t read_chunk = 7; // Exercise sentence fragmentation through the real parser.

	static int callback(GPSCallbackType type, void *data, int size, void *user)
	{
		return static_cast<Receiver *>(user)->handle(type, data, size);
	}

	void queue(const std::string &text)
	{
		incoming.insert(incoming.end(), text.begin(), text.end());
	}

private:
	int handle(GPSCallbackType type, void *data, int size)
	{
		if (type == GPSCallbackType::readDeviceData) {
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
			return size;
		}

		return 0;
	}
};

struct Fixture {
	Receiver receiver;
	sensor_gnss_s position{};
	satellite_info_s satellite_info{};
	GPSDriverNMEA driver{Receiver::callback, &receiver, &position, &satellite_info};
	std::vector<sensor_gnss_s> published;

	Fixture()
	{
		gps_test_time = 0;
		gps_test_warnings.clear();
	}

	// Feed the stream and count the position reports the driver emits before it runs dry,
	// keeping a snapshot of every published position.
	unsigned reports(const std::vector<std::string> &stream)
	{
		for (const auto &text : stream) {
			receiver.queue(text);
		}

		unsigned count = 0;

		int result;

		while ((result = driver.receive(100)) > 0) {
			// Other bits only say that the link is alive or that satellite info arrived
			if (result & 1) {
				++count;
				published.push_back(position);
			}
		}

		CHECK(receiver.incoming.empty());
		return count;
	}
};

int main()
{
	const struct {
		const char *name;
		void (*run)();
	} cases[] = {
		{
			"one-report-per-complete-epoch", [] {
				Fixture f;
				// GST before RMC is included in the same report.
				CHECK(f.reports({
					gga("120000.00"), gst("120000.00"), rmc("120000.00", 1.f),
					gga("120000.20"), gst("120000.20"), rmc("120000.20", 2.f),
					gga("120000.40"), gst("120000.40"), rmc("120000.40", 3.f)
				}) == 3);
				CHECK(f.published.size() == 3);
				CHECK(near(f.published[0].vel_north, 1.f));
				CHECK(near(f.published[1].vel_north, 2.f));
				CHECK(near(f.published[2].vel_north, 3.f));
				CHECK(near(f.published[0].eph, 0.5f, 1e-4f));
				CHECK(near(f.published[0].epv, 0.5f, 1e-4f));
			}
		},
		{
			"epoch-sentences-are-order-independent", [] {
				Fixture f;
				CHECK(f.reports({gst("120000.00"), rmc("120000.00", 2.f), gga("120000.00")}) == 1);
				CHECK(near(f.published[0].vel_north, 2.f));
				CHECK(f.published[0].fix_type == 3);
				CHECK(f.published[0].satellites_used == 8);
				CHECK(near(f.published[0].hdop, 1.f, 1e-4f));
				CHECK(near(f.published[0].eph, 0.5f, 1e-4f));
				CHECK(near(f.published[0].epv, 0.5f, 1e-4f));
			}
		},
		{
			"missing-gst-does-not-block-publishing", [] {
				Fixture f;
				CHECK(f.reports({gga("120000.00"), rmc("120000.00", 2.f)}) == 1);
				CHECK(f.published.size() == 1);
				CHECK(near(f.published[0].vel_north, 2.f));
				CHECK(gps_test_warnings.empty());
			}
		},
		{
			"gst-after-publish-updates-next-sample", [] {
				Fixture f;
				CHECK(f.reports({gga("120000.00"), rmc("120000.00", 1.f)}) == 1);
				CHECK(near(f.position.eph, 0.f, 1e-6f));
				// GST often follows RMC in the same burst; it must not trigger another publish.
				CHECK(f.reports({gst("120000.00")}) == 0);
				CHECK(near(f.position.eph, 0.5f, 1e-4f));
				CHECK(f.published.size() == 1);
				CHECK(f.reports({gga("120000.20"), rmc("120000.20", 2.f)}) == 1);
				CHECK(near(f.published[1].eph, 0.5f, 1e-4f));
				CHECK(near(f.published[1].epv, 0.5f, 1e-4f));
			}
		},
		{
			"missing-required-sentence-warns-on-epoch-change", [] {
				Fixture f;
				CHECK(f.reports({gga("120000.00")}) == 0);
				// A new epoch drops the incomplete one and reports the missing sentence once.
				CHECK(f.reports({gga("120000.20")}) == 0);
				CHECK(has_warning("required sentences are position (GGA/GLL/GNS), velocity (RMC/VTG) and date/time (RMC/ZDA)"));
				CHECK(f.reports({rmc("120000.20", 3.f)}) == 1);
				CHECK(f.published.size() == 1);
				CHECK(near(f.published[0].vel_north, 3.f));
			}
		},
		{
			"zda-supplies-datetime-and-vtg-velocity", [] {
				Fixture f;
				CHECK(f.reports({gga("120000.00"), vtg(90.f, 20.f), zda("120000.00")}) == 1);
				CHECK(f.published.size() == 1);
				CHECK(near(f.published[0].vel_north, 0.f, 1e-2f));
				CHECK(near(f.published[0].vel_east, 20.f / 1.9438445f, 1e-2f));
				CHECK(f.published[0].vel_ned_valid);
				CHECK(f.published[0].time_utc_usec > 0);
				CHECK(gps_test_warnings.empty());
			}
		},
		{
			"vtg-before-position-in-same-burst", [] {
				Fixture f;
				CHECK(f.reports({vtg(90.f, 20.f), gga("120000.00"), zda("120000.00")}) == 1);
				CHECK(f.published.size() == 1);
				CHECK(near(f.published[0].vel_east, 20.f / 1.9438445f, 1e-2f));
				CHECK(f.published[0].time_utc_usec > 0);
			}
		},
		{
			"vtg-without-date-time-does-not-publish-until-zda", [] {
				Fixture f;
				CHECK(f.reports({gga("120000.00"), vtg(90.f, 20.f)}) == 0);
				CHECK(f.published.empty());
				// A late ZDA for the same epoch supplies date/time and completes it.
				CHECK(f.reports({zda("120000.00")}) == 1);
				CHECK(f.published.size() == 1);
				CHECK(near(f.published[0].vel_east, 20.f / 1.9438445f, 1e-2f));
				CHECK(f.published[0].time_utc_usec > 0);
			}
		},
		{
			"stale-pending-vtg-is-not-attached-to-later-epoch", [] {
				Fixture f;
				CHECK(f.reports({vtg(90.f, 20.f)}) == 0);
				gps_test_time += 1000000;
				// No time-bearing sentence followed the VTG promptly, so it must not speed up
				// a later epoch.
				CHECK(f.reports({gga("120000.00"), zda("120000.00")}) == 0);
				CHECK(f.published.empty());
				CHECK(f.reports({rmc("120000.00", 1.f)}) == 1);
				CHECK(near(f.published[0].vel_north, 1.f));
			}
		},
		{
			"late-sentence-completes-same-epoch", [] {
				Fixture f;
				CHECK(f.reports({gga("120000.00"), gst("120000.00")}) == 0);
				CHECK(f.reports({rmc("120000.00", 4.f)}) == 1);
				CHECK(f.published.size() == 1);
				CHECK(near(f.published[0].vel_north, 4.f));
				CHECK(gps_test_warnings.empty());
			}
		},
		{
			"new-epoch-drops-incomplete-and-late-sentence-is-ignored", [] {
				Fixture f;
				CHECK(f.reports({gga("120000.00")}) == 0);
				CHECK(f.reports({gga("120000.20"), rmc("120000.20", 2.f)}) == 1);
				// Late sentences for the dropped epoch cannot revive or complete it.
				CHECK(f.reports({rmc("120000.00", 9.f), gst("120000.00")}) == 0);
				CHECK(f.published.size() == 1);
				CHECK(near(f.published[0].vel_north, 2.f));
			}
		},
		{
			"duplicate-sentences-inside-epoch-are-ignored", [] {
				Fixture f;
				CHECK(f.reports({
					gga("120000.00", "4717.11399"),
					gga("120000.00", "4718.00000"),
					gst("120000.00"),
					gst("120000.00", 9.f, 9.f, 9.f),
					rmc("120000.00", 2.f),
					rmc("120000.00", 5.f)
				}) == 1);
				CHECK(f.published.size() == 1);
				CHECK(std::fabs(f.published[0].latitude - (47.0 + 17.11399 / 60.0)) < 1e-9);
				CHECK(near(f.published[0].vel_north, 2.f));
				CHECK(near(f.published[0].eph, 0.5f, 1e-4f));
			}
		},
		{
			"duplicate-published-epoch-is-not-reported-twice", [] {
				Fixture f;
				CHECK(f.reports({gga("120000.00"), rmc("120000.00", 1.f), gst("120000.00")}) == 1);
				CHECK(f.reports({gga("120000.00"), rmc("120000.00", 1.f), gst("120000.00")}) == 0);
				CHECK(f.published.size() == 1);
			}
		},
		{
			"older-epoch-is-ignored", [] {
				Fixture f;
				CHECK(f.reports({gga("120001.00"), rmc("120001.00", 1.f), gst("120001.00")}) == 1);
				CHECK(f.reports({gga("120000.00"), rmc("120000.00", 9.f), gst("120000.00")}) == 0);
				CHECK(f.published.size() == 1);
				CHECK(near(f.published[0].vel_north, 1.f));
			}
		},
		{
			"out-of-order-old-sentence-does-not-complete-active-epoch", [] {
				Fixture f;
				CHECK(f.reports({gga("120001.00")}) == 0);
				CHECK(f.reports({rmc("120000.00", 9.f)}) == 0);
				CHECK(f.published.empty());
				CHECK(f.reports({rmc("120001.00", 2.f), gst("120001.00")}) == 1);
				CHECK(f.published.size() == 1);
				CHECK(near(f.published[0].vel_north, 2.f));
			}
		},
		{
			"midnight-rollover", [] {
				Fixture f;
				CHECK(f.reports({
					gga("235959.50"), rmc("235959.50", 1.f),
					gga("000000.00"), rmc("000000.00", 2.f),
					gga("000000.00"), rmc("000000.00", 2.f),
					gga("000000.20"), rmc("000000.20", 3.f)
				}) == 3);
				CHECK(f.published.size() == 3);
				CHECK(near(f.published[0].vel_north, 1.f));
				CHECK(near(f.published[1].vel_north, 2.f));
				CHECK(near(f.published[2].vel_north, 3.f));
			}
		},
		{
			"empty-time-is-not-an-epoch", [] {
				Fixture f;
				CHECK(f.reports({
					gga("120000.00"), rmc("120000.00", 1.f),
					gga(""), rmc("", 9.f), gst("")
				}) == 1);
				CHECK(f.published.size() == 1);
				CHECK(near(f.published[0].vel_north, 1.f));
			}
		},
		{
			"position-timestamp-is-not-frozen-while-waiting-for-velocity", [] {
				Fixture f;
				CHECK(f.reports({gga("120000.00"), gst("120000.00")}) == 0);
				const gps_abstime first_timestamp = f.position.timestamp;
				CHECK(f.reports({gga("120000.20"), gst("120000.20")}) == 0);
				CHECK(f.position.timestamp > first_timestamp);
				const gps_abstime latest_position_timestamp = f.position.timestamp;
				CHECK(f.reports({rmc("120000.20", 4.f)}) == 1);
				CHECK(f.published.size() == 1);
				CHECK(f.published[0].timestamp == latest_position_timestamp);
				CHECK(near(f.published[0].vel_north, 4.f));
			}
		},
		{
			"delayed-velocity-is-not-reused-past-400ms", [] {
				Fixture f;
				CHECK(f.reports({gga("120000.00"), rmc("120000.00", 1.f)}) == 1);
				gps_test_time += 1000000;
				// Next epoch has position but no velocity yet.
				CHECK(f.reports({gga("120000.20")}) == 0);
				// Velocity arrives much later, but for the same epoch: match it by UTC.
				gps_test_time += 600000;
				const gps_abstime delayed_position_timestamp = f.position.timestamp;
				CHECK(f.reports({rmc("120000.20", 5.f)}) == 1);
				CHECK(f.published.size() == 2);
				CHECK(f.published.back().timestamp == delayed_position_timestamp);
				CHECK(near(f.published.back().vel_north, 5.f));
				// New epochs without their own velocity must not reuse the previous velocity.
				CHECK(f.reports({gga("120000.40")}) == 0);
				CHECK(f.reports({gga("120000.60")}) == 0);
				CHECK(f.published.size() == 2);
			}
		},
		{
			"5hz-rising-velocity-publishes-current-epoch", [] {
				Fixture f;
				f.receiver.read_chunk = 32;

				std::vector<std::string> stream;
				const float velocities[] = {1.f, 2.f, 3.f, 4.f, 5.f, 6.f};

				for (int i = 0; i < 6; ++i)
				{
					char time[16];
					snprintf(time, sizeof(time), "%010.2f", 120000.0 + i * 0.2);
					stream.push_back(gga(time));
					stream.push_back(rmc(time, velocities[i]));
					stream.push_back(gst(time));
				}

				CHECK(f.reports(stream) == 6);
				CHECK(f.published.size() == 6);

				for (int i = 0; i < 6; ++i)
				{
					CHECK(near(f.published[i].vel_north, velocities[i]));
				}
			}
		},
		{
			"gsa-and-gsv-do-not-block-publishing", [] {
				Fixture f;
				CHECK(f.reports({gga("120000.00")}) == 0);
				CHECK(f.reports({gsa(1.25f)}) == 0);
				CHECK(near(f.position.vdop, 1.25f, 1e-4f));
				CHECK(f.reports({gsv()}) == 0);
				CHECK(f.satellite_info.count == 1);
				CHECK(f.satellite_info.svid[0] == 5);
				CHECK(f.satellite_info.snr[0] == 40);
				CHECK(f.reports({rmc("120000.00", 2.f)}) == 1);
				CHECK(f.published.size() == 1);
				CHECK(near(f.published[0].vdop, 1.25f, 1e-4f));
			}
		},
		{
			"gll-position-with-rmc-velocity", [] {
				Fixture f;
				CHECK(f.reports({gll(), rmc("120000.00", 2.f)}) == 1);
				CHECK(f.published.size() == 1);
				CHECK(std::fabs(f.published[0].latitude - (47.0 + 18.0 / 60.0)) < 1e-9);
				CHECK(std::fabs(f.published[0].longitude - (8.0 + 34.0 / 60.0)) < 1e-9);
				CHECK(f.published[0].fix_type == 3);
				CHECK(near(f.published[0].vel_north, 2.f));
			}
		},
		{
			"gns-position-with-rmc-velocity", [] {
				Fixture f;
				CHECK(f.reports({gns(), rmc("120000.00", 2.f)}) == 1);
				CHECK(f.published.size() == 1);
				CHECK(std::fabs(f.published[0].latitude - (47.0 + 18.0 / 60.0)) < 1e-9);
				CHECK(std::fabs(f.published[0].longitude - (8.0 + 34.0 / 60.0)) < 1e-9);
				CHECK(near(f.published[0].altitude_msl, 600.f, 1e-4f));
				CHECK(near(f.published[0].hdop, 1.f, 1e-4f));
				CHECK(f.published[0].satellites_used == 8);
				CHECK(f.published[0].fix_type == 3);
				CHECK(near(f.published[0].vel_north, 2.f));
			}
		},
		{
			"gga-preferred-over-gll-gns-same-epoch", [] {
				Fixture f;
				CHECK(f.reports({gll(), gns(), gga("120000.00", "4717.11399"), rmc("120000.00", 1.f)}) == 1);
				CHECK(f.published.size() == 1);
				CHECK(std::fabs(f.published[0].latitude - (47.0 + 17.11399 / 60.0)) < 1e-9);
				CHECK(std::fabs(f.published[0].altitude_msl - 499.6) < 1e-4);
				CHECK(near(f.published[0].hdop, 1.f, 1e-4f));
				CHECK(f.published[0].satellites_used == 8);
				CHECK(f.published[0].fix_type == 3);
			}
		},
		{
			"vtg-does-not-override-rmc-velocity", [] {
				Fixture f;
				CHECK(f.reports({gga("120000.00"), vtg(90.f, 20.f), rmc("120000.00", 5.f)}) == 1);
				CHECK(f.published.size() == 1);
				CHECK(near(f.published[0].vel_north, 5.f));
				CHECK(near(f.published[0].vel_east, 0.f));
			}
		},
		{
			"rmc-only-does-not-provide-position", [] {
				Fixture f;
				CHECK(f.reports({rmc("120000.00", 5.f)}) == 0);
				CHECK(f.published.empty());
				CHECK(f.position.latitude == 0.);
			}
		},
		{
			"gsa-only-owns-vdop", [] {
				Fixture f;
				CHECK(f.reports({gga("120000.00"), gsa(2.5f), rmc("120000.00", 1.f)}) == 1);
				CHECK(f.published.size() == 1);
				CHECK(near(f.published[0].vdop, 2.5f, 1e-4f));
				CHECK(near(f.published[0].hdop, 1.f, 1e-4f));
				CHECK(f.published[0].fix_type == 3);
			}
		},
		{
			"unicore-agrica-velocity-matches-epoch", [] {
				Fixture f;
				CHECK(f.reports({
					agrica(),
					gga("061609.00"),
					rmc("061609.00", 9.f, "260719"),
					gst("061609.00")
				}) == 1);
				CHECK(f.published.size() == 1);
				// Velocity comes from AGRICA, not from RMC.
				CHECK(near(f.published[0].vel_north, 0.003f, 1e-5f));
				CHECK(near(f.published[0].vel_east, 0.001f, 1e-5f));
				CHECK(near(f.published[0].vel_down, 0.002f, 1e-5f));
				CHECK(near(f.published[0].ground_speed, 0.003f, 1e-5f));
				CHECK(f.published[0].vel_ned_valid);
				CHECK(f.published[0].time_utc_usec > 0);
			}
		},
		{
			"unicore-agrica-overrides-rmc-velocity-in-same-epoch", [] {
				Fixture f;
				// RMC arrives before any AGRICA has been seen and supplies provisional velocity.
				// AGRICA for the same epoch then overrides it before GGA completes the epoch.
				CHECK(f.reports({
					rmc("061609.00", 9.f, "260719"),
					agrica(),
					gga("061609.00")
				}) == 1);
				CHECK(f.published.size() == 1);
				CHECK(near(f.published[0].vel_north, 0.003f, 1e-5f));
				CHECK(near(f.published[0].vel_east, 0.001f, 1e-5f));
				CHECK(f.published[0].vel_ned_valid);
			}
		},
	};

	int failures = 0;

	for (const auto &test : cases) {
		try {
			test.run();
			printf("PASS %s\n", test.name);

		} catch (const std::exception &e) {
			printf("FAIL %s: %s\n", test.name, e.what());
			++failures;
		}
	}

	return failures ? 1 : 0;
}
