/****************************************************************************
 *
 *   Copyright (c) 2020 - 2024 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file nmea.cpp
 *
 * NMEA protocol implementation.
 *
 * @author WeiPeng Guo <guoweipeng1990@sina.com>
 * @author Stone White <stone@thone.io>
 * @author Jose Jimenez-Berni <berni@ias.csic.es>
 *
 */

#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#include <ctime>

#include "nmea.h"
#include "rtcm.h"

#ifndef M_PI_F
# define M_PI_F 3.14159265358979323846f
#endif

#define NMEA_UNUSED(x) (void)x;

/**** Warning macros, disable to save memory */
#define NMEA_WARN(...)         {GPS_WARN(__VA_ARGS__);}
#define NMEA_DEBUG(...)        {/*GPS_WARN(__VA_ARGS__);*/}

GPSDriverNMEA::GPSDriverNMEA(GPSCallbackPtr callback, void *callback_user,
			     sensor_gnss_s *gps_position,
			     satellite_info_s *satellite_info) :
	GPSHelper(callback, callback_user),
	_gps_position(gps_position),
	_satellite_info(satellite_info)
{
	decodeInit();
}

GPSDriverNMEA::~GPSDriverNMEA()
{
	delete _rtcm_parsing;
}

/*
 * All NMEA descriptions are taken from
 * http://www.trimble.com/OEM_ReceiverHelp/V4.44/en/NMEA-0183messages_MessageOverview.html
 */

void GPSDriverNMEA::setTimeUtc(int year, int month, int day, double utc_hhmmss)
{
	int utc_hour = static_cast<int>(utc_hhmmss / 10000);
	int utc_minute = static_cast<int>((utc_hhmmss - utc_hour * 10000) / 100);
	double utc_sec = static_cast<double>(utc_hhmmss - utc_hour * 10000 - utc_minute * 100);
	uint64_t usecs = static_cast<uint64_t>((utc_sec - static_cast<uint64_t>(utc_sec)) * 1000000);

	tm timeinfo{};
	timeinfo.tm_year = year - 1900;
	timeinfo.tm_mon = month - 1;
	timeinfo.tm_mday = day;
	timeinfo.tm_hour = utc_hour;
	timeinfo.tm_min = utc_minute;
	timeinfo.tm_sec = int(utc_sec);

	_gps_position->time_utc_usec = timeFromUtc(timeinfo, usecs * 1000, !_clock_set);

	if (_gps_position->time_utc_usec != 0) {
		_clock_set = true;
	}
}

bool GPSDriverNMEA::acceptEpochTime(double utc_hhmmss)
{
	if (_epoch.active) {
		if (isSameEpoch(utc_hhmmss, _epoch.utc_hhmmss)) {
			return true;
		}

		if (!isNewEpoch(utc_hhmmss, _epoch.utc_hhmmss)) {
			// Older or out-of-order sentence belongs to an epoch we already dropped or published.
			return false;
		}

		// The time changed before the pending epoch was complete: drop it.
		warnMissingEpochSentences();
		_last_epoch_timeUTC = _epoch.utc_hhmmss;
		_last_epoch_valid = true;
		resetEpoch();

	} else if (_last_epoch_valid && !isNewEpoch(utc_hhmmss, _last_epoch_timeUTC)) {
		// Duplicate or older than the last published/dropped epoch.
		return false;
	}

	_epoch.active = true;
	_epoch.utc_hhmmss = utc_hhmmss;

	if (_pending_vtg_valid) {
		if (gps_absolute_time() - _pending_vtg_time <= kPendingVelocityMaxAgeUs) {
			applyEpochVelocity(_pending_vtg_speed_ms, _pending_vtg_track_rad, true, VelocityVTG);
		}

		_pending_vtg_valid = false;
	}

	return true;
}

void GPSDriverNMEA::resetEpoch()
{
	_epoch = EpochState{};
}

void GPSDriverNMEA::warnMissingEpochSentences()
{
	uint8_t missing = 0;

	if (!_epoch.position_received) {
		missing |= 1;
	}

	if (!_epoch.time_received) {
		missing |= 2;
	}

	if (!_epoch.velocity_received) {
		missing |= 4;
	}

	if (missing & static_cast<uint8_t>(~_missing_sentence_warning_mask)) {
		NMEA_WARN("NMEA epoch incomplete; required sentences are position (GGA/GLL/GNS),"
			  " velocity (RMC/VTG) and date/time (RMC/ZDA) at the same rate");
		_missing_sentence_warning_mask |= missing;
	}
}

void GPSDriverNMEA::applyEpochVelocity(float speed_ms, float track_rad, bool valid, VelocitySource source)
{
	if (source <= _epoch.velocity_source) {
		return;
	}

	_gps_position->course = track_rad;
	_gps_position->course_accuracy = 0.1f;
	_gps_position->ground_speed = speed_ms;
	_gps_position->vel_north = speed_ms * cosf(track_rad);
	_gps_position->vel_east = speed_ms * sinf(track_rad);
	_gps_position->vel_ned_valid = valid;
	_gps_position->speed_accuracy = 0.f;

	if (!_epoch.velocity_received) {
		_rate_count_vel++;
	}

	_epoch.velocity_received = true;
	_epoch.velocity_source = source;
}

int GPSDriverNMEA::publishEpochIfComplete()
{
	if (!(_epoch.active && _epoch.position_received && _epoch.time_received
	      && _epoch.velocity_received)) {
		return 0;
	}

	_gps_position->timestamp_time_relative = (int32_t)(_last_timestamp_time - _gps_position->timestamp);
	_last_epoch_timeUTC = _epoch.utc_hhmmss;
	_last_epoch_valid = true;
	resetEpoch();
	_pending_vtg_valid = false;
	return 1;
}

int GPSDriverNMEA::handleMessage(int len)
{
	if (len < 7) {
		return 0;
	}

	int fieldCount = 0;

	for (int i = 0 ; i < len; i++) {
		if (_rx_buffer[i] == ',') { fieldCount++; }
	}

	char *bufptr = (char *)(_rx_buffer + 6);
	int ret = 0;
	bool recognized = true;

	// Position, velocity and date/time sentences are grouped by UTC epoch. GGA/GLL/GNS
	// provide position, RMC/VTG provide velocity and RMC/ZDA provide date/time; GGA, RMC and
	// ZDA/RMC are the common case. GST, GSA and GSV are applied independently and never block
	// publishing. VTG has no UTC time and is matched to the surrounding burst.
	if ((memcmp(_rx_buffer + 3, "ZDA,", 4) == 0) && (fieldCount == 6)) {
		/*
		UTC day, month, and year, and local time zone offset
		An example of the ZDA message string is:

		$GPZDA,172809.456,12,07,1996,00,00*45

		ZDA message fields
		Field	Meaning
		0	Message ID $GPZDA
		1	UTC
		2	Day, ranging between 01 and 31
		3	Month, ranging between 01 and 12
		4	Year
		5	Local time zone offset from GMT, ranging from 00 through 13 hours
		6	Local time zone offset from GMT, ranging from 00 through 59 minutes
		7	The checksum data, always begins with *
		Fields 5 and 6 together yield the total offset. For example, if field 5 is -5 and field 6 is +15, local time is 5 hours and 15 minutes earlier than GMT.
		*/
		double utc_time = 0.0;
		int day = 0, month = 0, year = 0, local_time_off_hour = 0, local_time_off_min = 0;
		NMEA_UNUSED(local_time_off_hour);
		NMEA_UNUSED(local_time_off_min);

		const bool utc_valid = nmeaNextField(bufptr, utc_time);

		nmeaNextField(bufptr, day);

		nmeaNextField(bufptr, month);

		nmeaNextField(bufptr, year);

		nmeaNextField(bufptr, local_time_off_hour);

		nmeaNextField(bufptr, local_time_off_min);

		if (utc_valid && !_epoch.time_received
		    && (year > 0) && (month >= 1) && (month <= 12) && (day >= 1) && (day <= 31)
		    && acceptEpochTime(utc_time)) {
			setTimeUtc(year, month, day, utc_time);
			_last_timestamp_time = gps_absolute_time();
			_epoch.time_received = true;
		}

	} else if ((memcmp(_rx_buffer + 3, "GLL,", 4) == 0) && (fieldCount >= 7)) {
		/*
		  Latitude and Longitude data
		  Example:
		  $xxGLL,Lat,N/S,long,E/W,timestamp,A/V data validity,A/V mode indicator
		  $GNGLL,3150.712345,N,11711.912345,E,062735.00,A,A*76
		*/
		double utc_time = 0.0, lat = 0.0, lon = 0.0;
		char ns = '?', ew = '?', dvalid = '?', modeind = '?';

		nmeaNextField(bufptr, lat);

		nmeaNextField(bufptr, ns);

		nmeaNextField(bufptr, lon);

		nmeaNextField(bufptr, ew);

		const bool utc_valid = nmeaNextField(bufptr, utc_time);

		nmeaNextField(bufptr, dvalid);

		nmeaNextField(bufptr, modeind);

		if (ns == 'S') {
			lat = -lat;
		}

		if (ew == 'W') {
			lon = -lon;
		}

		if (dvalid == 'A' && modeind == 'A' && utc_valid && acceptEpochTime(utc_time)
		    && _epoch.position_source < PositionGLL) {
			if (!_epoch.position_received) {
				_rate_count_lat_lon++;
			}

			_gps_position->latitude = nmeaToDegrees(lat);
			_gps_position->longitude = nmeaToDegrees(lon);
			_gps_position->fix_type = 3;
			_gps_position->timestamp = gps_absolute_time();
			_epoch.position_received = true;
			_epoch.position_source = PositionGLL;
			_FIX_received = true;
		}

	} else if ((memcmp(_rx_buffer + 3, "GNS,", 4) == 0) && (fieldCount >= 12)) {
		/*
		Message GNS
		Type Output Message
		Time and position, together with GNSS fixing related data (number of satellites in use, and
		the resulting HDOP, age of differential data if in use, etc.).
		Message Structure:
		$xxGNS,time,lat,NS,long,EW,posMode,numSV,HDOP,alt,altRef,diffAge,diffStation,navStatus*cs<CR><LF>
		Example:
		$GPGNS,091547.00,5114.50897,N,00012.28663,W,AA,10,0.83,111.1,45.6,,,V*71
		$GNGNS,092721.00,2926.688781,N,11127.771644,E,DNNN,08,1.11,106.3,-20,1.0,3721,V*0D
		*/
		double utc_time = 0.0;
		double lat = 0.0, lon = 0.0;
		char pos_Mode[5] = {'N', 'N', 'N', 'N', 'N'};
		int num_of_sv = 0;
		float alt = 0.f, geoid_h = 0.f;
		float hdop = 0.f;
		char ns = '?', ew = '?';
		int i = 0;
		NMEA_UNUSED(pos_Mode);

		const bool utc_valid = nmeaNextField(bufptr, utc_time);

		nmeaNextField(bufptr, lat);

		nmeaNextField(bufptr, ns);

		nmeaNextField(bufptr, lon);

		nmeaNextField(bufptr, ew);

		/* as more GPS systems are added this string can grow, so only parse out the first X, but keep going until we hit the end of field */
		while (*(++bufptr) != ',') {
			if (i < 5) { pos_Mode[i++] = *bufptr; }
		}

		nmeaNextField(bufptr, num_of_sv);

		nmeaNextField(bufptr, hdop);

		nmeaNextField(bufptr, alt);

		nmeaNextField(bufptr, geoid_h);

		if (ns == 'S') {
			lat = -lat;
		}

		if (ew == 'W') {
			lon = -lon;
		}

		char mode = 'N';

		for (int m = 0; m < 5; ++m) {
			if (pos_Mode[m] != 'N' && pos_Mode[m] != '\0' && pos_Mode[m] != ' ') {
				mode = pos_Mode[m];
				break;
			}
		}

		if (utc_valid && mode != 'N' && acceptEpochTime(utc_time) && _epoch.position_source < PositionGNS) {
			if (!_epoch.position_received) {
				_rate_count_lat_lon++;
			}

			_gps_position->latitude = nmeaToDegrees(lat);
			_gps_position->longitude = nmeaToDegrees(lon);
			_gps_position->hdop = hdop;
			_gps_position->altitude_msl = (double)alt;
			_gps_position->altitude_ellipsoid = (double)(alt + geoid_h);
			_sat_num_gns = static_cast<int>(num_of_sv);

			int fix_type = 0;

			if (mode == 'A' || mode == 'E' || mode == 'S') {
				fix_type = 3;

			} else if (mode == 'D') {
				fix_type = 4;

			} else if (mode == 'F') {
				fix_type = 5;

			} else if (mode == 'R') {
				fix_type = 6;
			}

			if (fix_type > 0) {
				_gps_position->fix_type = fix_type;
			}

			_gps_position->timestamp = gps_absolute_time();
			_epoch.position_received = true;
			_epoch.position_source = PositionGNS;
			_SVNUM_received = true;
			_FIX_received = true;
		}

	} else if ((memcmp(_rx_buffer + 3, "GGA,", 4) == 0) && (fieldCount >= 14)) {
		/*
		  Time, position, and fix related data
		  An example of the GGA message string is:
		  $xxGGA,time,lat,NS,long,EW,quality,numSV,HDOP,alt,M,sep,M,diffAge,diffStation*cs
		  $GPGGA,172814.0,3723.46587704,N,12202.26957864,W,2,6,1.2,18.893,M,-25.669,M,2.0,0031*4F
		  $GNGGA,092721.00,2926.688113,N,11127.771644,E,2,08,1.11,106.3,M,-20,M,1.0,3721*53

		  Note - The data string exceeds the nmea standard length.
		  GGA message fields
		  Field   Meaning
		  0   Message ID $GPGGA
		  1   UTC of position fix
		  2   Latitude
		  3   Direction of latitude:
		  N: North
		  S: South
		  4   Longitude
		  5   Direction of longitude:
		  E: East
		  W: West
		  6   GPS Quality indicator:
		  0: Fix not valid
		  1: GPS fix
		  2: Differential GPS fix, OmniSTAR VBS
		  4: Real-Time Kinematic, fixed integers
		  5: Real-Time Kinematic, float integers, OmniSTAR XP/HP or Location RTK
		  7   Number of SVs in use, range from 00 through to 24+
		  8   HDOP
		  9   Orthometric height (MSL reference)
		  10  M: unit of measure for orthometric height is meters
		  11  Geoid separation
		  12  M: geoid separation measured in meters
		  13  Age of differential GPS data record, Type 1 or Type 9. Null field when DGPS is not used.
		  14  Reference station ID, range 0000-4095. A null field when any reference station ID is selected and no corrections are received1.
		  15
		  The checksum data, always begins with *
		*/
		double utc_time = 0.0, lat = 0.0, lon = 0.0;
		float alt = 0.f, geoid_h = 0.f;
		float hdop = 99.9f, dgps_age = NAN;
		int  num_of_sv = 0, fix_quality = 0;
		char ns = '?', ew = '?';

		NMEA_UNUSED(dgps_age);

		const bool utc_valid = nmeaNextField(bufptr, utc_time);

		nmeaNextField(bufptr, lat);

		nmeaNextField(bufptr, ns);

		nmeaNextField(bufptr, lon);

		nmeaNextField(bufptr, ew);

		nmeaNextField(bufptr, fix_quality);

		nmeaNextField(bufptr, num_of_sv);

		nmeaNextField(bufptr, hdop);

		nmeaNextField(bufptr, alt);

		while (*(++bufptr) != ',') {} //skip M

		nmeaNextField(bufptr, geoid_h);

		while (*(++bufptr) != ',') {} //skip M

		nmeaNextField(bufptr, dgps_age);

		if (ns == 'S') {
			lat = -lat;
		}

		if (ew == 'W') {
			lon = -lon;
		}

		if (utc_valid && acceptEpochTime(utc_time) && _epoch.position_source < PositionGGA) {
			if (!_epoch.position_received) {
				_rate_count_lat_lon++;
			}

			/* convert from degrees, minutes and seconds to degrees */
			_gps_position->longitude = nmeaToDegrees(lon);
			_gps_position->latitude = nmeaToDegrees(lat);
			_gps_position->hdop = hdop;
			_gps_position->altitude_msl = (double)alt;
			_gps_position->altitude_ellipsoid = (double)(alt + geoid_h);
			_sat_num_gga = static_cast<int>(num_of_sv);

			if (fix_quality <= 0) {
				_gps_position->fix_type = 0;

			} else {
				/*
				 * in this NMEA message float integers (value 5) mode has higher value than fixed integers (value 4), whereas it provides lower quality,
				 * and since value 3 is not being used, I "moved" value 5 to 3 to add it to _gps_position->fix_type
				 */
				if (fix_quality == 5) { fix_quality = 3; }

				/*
				 * fix quality 1 means just a normal 3D fix, so I'm subtracting 1 here. This way we'll have 3 for auto, 4 for DGPS, 5 for floats, 6 for fixed.
				 */
				_gps_position->fix_type = 3 + fix_quality - 1;
			}

			_gps_position->timestamp = gps_absolute_time();
			_epoch.position_received = true;
			_epoch.position_source = PositionGGA;

			_SVNUM_received = true;
			_FIX_received = true;
		}

	} else if ((memcmp(_rx_buffer + 3, "RMC,", 4) == 0) && (fieldCount >= 11)) {

		/*
		Position, velocity, and time
		The RMC string is:

		$xxRMC,time,status,lat,NS,long,EW,spd,cog,date,mv,mvEW,posMode,navStatus*cs<CR><LF>
		The Talker ID ($--) will vary depending on the satellite system used for the position solution:
		$GNRMC,092721.00,A,2926.688113,N,11127.771644,E,0.780,,200520,,,D,V*1D

		GPRMC message fields
		Field	Meaning
		0	Message ID $GPRMC
		1	UTC of position fix
		2	Status A=active or V=void
		3	Latitude
		4	Longitude
		5	Speed over the ground in knots
		6	Track angle in degrees (True)
		7	Date
		8	Magnetic variation in degrees
		9	The checksum data, always begins with *
		*/
		double utc_time = 0.0;
		char Status = 'V';
		double lat = 0.0, lon = 0.0;
		float ground_speed_K = 0.f;
		float track_true = 0.f;
		int nmea_date = 0;
		float Mag_var = 0.f;
		char ns = '?', ew = '?';
		NMEA_UNUSED(lat);
		NMEA_UNUSED(lon);
		NMEA_UNUSED(ns);
		NMEA_UNUSED(ew);
		NMEA_UNUSED(Mag_var);

		const bool utc_valid = nmeaNextField(bufptr, utc_time);

		nmeaNextField(bufptr, Status);

		nmeaNextField(bufptr, lat);

		nmeaNextField(bufptr, ns);

		nmeaNextField(bufptr, lon);

		nmeaNextField(bufptr, ew);

		nmeaNextField(bufptr, ground_speed_K);

		nmeaNextField(bufptr, track_true);

		nmeaNextField(bufptr, nmea_date);

		nmeaNextField(bufptr, Mag_var);

		if (utc_valid && acceptEpochTime(utc_time)) {
			if (!_epoch.time_received && nmea_date > 0) {
				int nmea_day = static_cast<int>(nmea_date / 10000);
				int nmea_mth = static_cast<int>((nmea_date - nmea_day * 10000) / 100);
				int nmea_year = static_cast<int>(nmea_date - nmea_day * 10000 - nmea_mth * 100);
				setTimeUtc(nmea_year + 2000, nmea_mth, nmea_day, utc_time);
				_last_timestamp_time = gps_absolute_time();
				_epoch.time_received = true;
			}

			if (!_unicore_parser.agricaValid()) {
				// On Unicore, velocity comes only from AGRICA (it also provides vertical speed).
				float track_rad = track_true * M_PI_F / 180.0f; // rad in range [0, 2pi]

				if (track_rad > M_PI_F) {
					track_rad -= 2.f * M_PI_F; // rad in range [-pi, pi]
				}

				float velocity_ms = ground_speed_K / 1.9438445f;
				applyEpochVelocity(velocity_ms, track_rad, Status != 'V', VelocityRMC);
			}
		}

	}	else if ((memcmp(_rx_buffer + 3, "GST,", 4) == 0) && (fieldCount == 8)) {

		/*
		Position error statistics
		An example of the GST message string is:

		$GPGST,172814.0,0.006,0.023,0.020,273.6,0.023,0.020,0.031*6A
		$GNGST,091200.54,45,,,,1.2,0.77,2.2*70
		$GNGST,092720.50,43,,,,2.6,2.6,5.9*49

		The Talker ID ($--) will vary depending on the satellite system used for the position solution:

		$GP - GPS only
		$GL - GLONASS only
		$GN - Combined
		GST message fields
		Field   Meaning
		0   Message ID $GPGST
		1   UTC of position fix
		2   RMS value of the pseudorange residuals; includes carrier phase residuals during periods of RTK (float) and RTK (fixed) processing
		3   Error ellipse semi-major axis 1 sigma error, in meters
		4   Error ellipse semi-minor axis 1 sigma error, in meters
		5   Error ellipse orientation, degrees from true north
		6   Latitude 1 sigma error, in meters
		7   Longitude 1 sigma error, in meters
		8   Height 1 sigma error, in meters
		9   The checksum data, always begins with *
		*/
		double utc_time = 0.0;
		float lat_err = 0.f, lon_err = 0.f, alt_err = 0.f;
		float min_err = 0.f, maj_err = 0.f, deg_from_north = 0.f, rms_err = 0.f;

		NMEA_UNUSED(min_err);
		NMEA_UNUSED(maj_err);
		NMEA_UNUSED(deg_from_north);
		NMEA_UNUSED(rms_err);

		const bool utc_valid = nmeaNextField(bufptr, utc_time);

		nmeaNextField(bufptr, rms_err);

		nmeaNextField(bufptr, maj_err);

		nmeaNextField(bufptr, min_err);

		nmeaNextField(bufptr, deg_from_north);

		nmeaNextField(bufptr, lat_err);

		nmeaNextField(bufptr, lon_err);

		nmeaNextField(bufptr, alt_err);

		if (utc_valid) {
			bool apply = false;

			if (_epoch.active && isSameEpoch(utc_time, _epoch.utc_hhmmss)) {
				if (!_epoch.gst_received) {
					apply = true;
					_epoch.gst_received = true;
				}

			} else if (!_epoch.active && _last_epoch_valid && isSameEpoch(utc_time, _last_epoch_timeUTC)) {
				// GST often follows RMC in the same burst after the epoch was already published.
				apply = true;

			} else if (acceptEpochTime(utc_time)) {
				apply = true;
				_epoch.gst_received = true;
			}

			if (apply) {
				_gps_position->eph = sqrtf(static_cast<float>(lat_err) * static_cast<float>(lat_err)
							   + static_cast<float>(lon_err) * static_cast<float>(lon_err));
				_gps_position->epv = static_cast<float>(alt_err);
			}
		}

	} else if ((memcmp(_rx_buffer + 3, "VTG,", 4) == 0) && (fieldCount >= 8)) {
		/*$GNVTG,,T,,M,0.683,N,1.265,K*30
		  $GNVTG,,T,,M,0.780,N,1.445,K*33

		Field	Meaning
		0	Message ID $GPVTG
		1	Track made good (degrees true)
		2	T: track made good is relative to true north
		3	Track made good (degrees magnetic)
		4	M: track made good is relative to magnetic north
		5	Speed, in knots
		6	N: speed is measured in knots
		7	Speed over ground in kilometers/hour (kph)
		8	K: speed over ground is measured in kph
		9	The checksum data, always begins with *
		*/
		float track_true = 0.f;
		char T = '?';
		float track_mag = 0.f;
		char M = '?';
		float ground_speed = 0.f;
		char N = '?';
		float ground_speed_K = 0.f;
		char K = '?';
		NMEA_UNUSED(track_mag);
		NMEA_UNUSED(T);
		NMEA_UNUSED(M);
		NMEA_UNUSED(N);
		NMEA_UNUSED(ground_speed_K);
		NMEA_UNUSED(K);

		nmeaNextField(bufptr, track_true);

		nmeaNextField(bufptr, T);

		nmeaNextField(bufptr, track_mag);

		nmeaNextField(bufptr, M);

		nmeaNextField(bufptr, ground_speed);

		nmeaNextField(bufptr, N);

		nmeaNextField(bufptr, ground_speed_K);

		nmeaNextField(bufptr, K);

		if (!_unicore_parser.agricaValid()) {
			float track_rad = track_true * M_PI_F / 180.0f; // rad in range [0, 2pi]

			if (track_rad > M_PI_F) {
				track_rad -= 2.f * M_PI_F; // rad in range [-pi, pi]
			}

			float velocity_ms = ground_speed / 1.9438445f;

			if (velocity_ms <= 0.f && ground_speed_K > 0.f) {
				velocity_ms = ground_speed_K / 3.6f;
			}

			if (_epoch.active) {
				applyEpochVelocity(velocity_ms, track_rad, true, VelocityVTG);

			} else {
				// VTG carries no UTC time; hold it briefly for the next time-bearing sentence.
				_pending_vtg_valid = true;
				_pending_vtg_speed_ms = velocity_ms;
				_pending_vtg_track_rad = track_rad;
				_pending_vtg_time = gps_absolute_time();
			}
		}

	} else if ((memcmp(_rx_buffer + 3, "GSA,", 4) == 0) && (fieldCount >= 17)) {

		/*
		GPS DOP and active satellites
		An example of the GSA message string is:
		$GPGSA,<1>,<2>,<3>,<3>,,,,,<3>,<3>,<3>,<4>,<5>,<6>*<7><CR><LF>
		$GNGSA,A,3,82,67,74,68,73,80,83,,,,,,0.99,0.53,0.84,2*09
		$GNGSA,A,3,12,19,06,17,02,09,28,05,,,,,2.38,1.10,2.11,1*05
		$GNGSA,A,3,27,04,16,08,09,26,31,11,,,,,1.96,1.05,1.65,1*08

		GSA message fields
		Field	Meaning
		0	Message ID $GPGSA
		1	Mode 1, M = manual, A = automatic
		2	Mode 2, Fix type, 1 = not available, 2 = 2D, 3 = 3D
		3	PRN number, 01 through 32 for GPS, 33 through 64 for SBAS, 64+ for GLONASS
		4 	PDOP: 0.5 through 99.9
		5	HDOP: 0.5 through 99.9
		6	VDOP: 0.5 through 99.9
		7	The checksum data, always begins with *
		*/
		char M_pos = ' ';
		int fix_mode = 0;
		int sat_id[12] {0};
		float pdop = 99.9f, hdop = 99.9f, vdop = 99.9f;

		NMEA_UNUSED(M_pos);
		NMEA_UNUSED(fix_mode);
		NMEA_UNUSED(sat_id);
		NMEA_UNUSED(pdop);
		NMEA_UNUSED(hdop);

		nmeaNextField(bufptr, M_pos);

		nmeaNextField(bufptr, fix_mode);

		for (int y = 0; y < 12; y++) {
			nmeaNextField(bufptr, sat_id[y]);
		}

		nmeaNextField(bufptr, pdop);

		nmeaNextField(bufptr, hdop);

		nmeaNextField(bufptr, vdop);

		// GSA carries no UTC time; VDOP is used by the next published epoch without blocking it.
		_gps_position->vdop = static_cast<float>(vdop);


	} else if ((memcmp(_rx_buffer + 3, "GSV,", 4) == 0) && (fieldCount >= 3)) {
		/*
		The GSV message string identifies the number of SVs in view, the PRN numbers, elevations, azimuths, and SNR values. An example of the GSV message string is:

		$GPGSV,4,1,13,02,02,213,,03,-3,000,,11,00,121,,14,13,172,05*67

		GSV message fields
		Field   Meaning
		0   Message ID $GPGSV
		1   Total number of messages of this type in this cycle
		2   Message number
		3   Total number of SVs visible
		4   SV PRN number
		5   Elevation, in degrees, 90 maximum
		6   Azimuth, degrees from True North, 000 through 359
		7   SNR, 00 through 99 dB (null when not tracking)
		8-11    Information about second SV, same format as fields 4 through 7
		12-15   Information about third SV, same format as fields 4 through 7
		16-19   Information about fourth SV, same format as fields 4 through 7
		20  The checksum data, always begins with *
		*/

		int all_page_num = 0, this_page_num = 0, tot_sv_visible = 0;
		struct gsv_sat {
			int svid;
			int elevation;
			int azimuth;
			int snr;
		} sat[4] {};

		nmeaNextField(bufptr, all_page_num);

		nmeaNextField(bufptr, this_page_num);

		nmeaNextField(bufptr, tot_sv_visible);

		if ((this_page_num < 1) || (this_page_num > all_page_num) || (tot_sv_visible < 0)) {
			return 0;
		}

		const uint64_t page_start = static_cast<uint64_t>(this_page_num - 1) * 4;

		if (page_start > static_cast<uint64_t>(tot_sv_visible)) {
			return 0;
		}

		if (memcmp(_rx_buffer, "$GP", 3) == 0) {
			_sat_num_gpgsv = tot_sv_visible;

		} else if (memcmp(_rx_buffer, "$GL", 3) == 0) {
			_sat_num_glgsv = tot_sv_visible;

		} else if (memcmp(_rx_buffer, "$GA", 3) == 0) {
			_sat_num_gagsv = tot_sv_visible;

		} else if (memcmp(_rx_buffer, "$GB", 3) == 0) {
			_sat_num_gbgsv = tot_sv_visible;

		} else if (memcmp(_rx_buffer, "$BD", 3) == 0) {
			_sat_num_bdgsv = tot_sv_visible;

		}

		if (this_page_num == 0 && _satellite_info) {
			memset(_satellite_info->svid,     0, sizeof(_satellite_info->svid));
			memset(_satellite_info->used,     0, sizeof(_satellite_info->used));
			memset(_satellite_info->snr,      0, sizeof(_satellite_info->snr));
			memset(_satellite_info->elevation, 0, sizeof(_satellite_info->elevation));
			memset(_satellite_info->azimuth,  0, sizeof(_satellite_info->azimuth));
		}

		const int remaining_satellites = tot_sv_visible - static_cast<int>(page_start);
		const int satellites_in_message = (fieldCount - 3) / 4;
		const int satellites_in_page = remaining_satellites < satellites_in_message ?
					       remaining_satellites : satellites_in_message;
		const int satellites_to_parse = satellites_in_page < 4 ? satellites_in_page : 4;

		if (this_page_num == all_page_num) {
			_SVNUM_received = true;
			_SVINFO_received = true;

			if (_satellite_info) {
				_satellite_info->count = tot_sv_visible < satellite_info_s::SAT_INFO_MAX_SATELLITES ?
							 tot_sv_visible : satellite_info_s::SAT_INFO_MAX_SATELLITES;
				_satellite_info->timestamp = gps_absolute_time();
				ret |= 2;
			}
		}

		if (_satellite_info) {
			for (int y = 0; y < satellites_to_parse; y++) {
				nmeaNextField(bufptr, sat[y].svid);

				nmeaNextField(bufptr, sat[y].elevation);

				nmeaNextField(bufptr, sat[y].azimuth);

				nmeaNextField(bufptr, sat[y].snr);

				const uint64_t satellite_index = page_start + y;

				if (satellite_index < satellite_info_s::SAT_INFO_MAX_SATELLITES) {
					_satellite_info->svid[satellite_index]      = sat[y].svid;
					_satellite_info->used[satellite_index]      = (sat[y].snr > 0);
					_satellite_info->snr[satellite_index]       = sat[y].snr;
					_satellite_info->elevation[satellite_index] = sat[y].elevation;
					_satellite_info->azimuth[satellite_index]   = sat[y].azimuth;
				}
			}
		}


	} else {
		recognized = false;
		NMEA_DEBUG("Unable to parse %c%c%c%c message", _rx_buffer[3], _rx_buffer[4], _rx_buffer[5], _rx_buffer[6]);
	}

	if (_sat_num_gga > 0) {
		_gps_position->satellites_used = _sat_num_gga;

	} else if (_sat_num_gns > 0) {
		_gps_position->satellites_used = _sat_num_gns;

	} else if (_SVNUM_received && _SVINFO_received && _FIX_received) {

		_sat_num_gsv = _sat_num_gpgsv + _sat_num_glgsv + _sat_num_gagsv
			       + _sat_num_gbgsv + _sat_num_bdgsv;
		_gps_position->satellites_used = _sat_num_gsv;
	}

	// Publish once position, date/time and velocity for the same UTC epoch are available.
	// GST, GSA and GSV are handled above without gating the epoch.
	ret |= publishEpochIfComplete();

	if (recognized && ret == 0) {
		// A known, checksummed sentence that carries neither a position nor a
		// satellite-info update (e.g. a lone GSA, or GGA/RMC before a fix).
		// Signals the link is alive without triggering a bogus publish.
		ret |= 4;
	}

	return ret;
}

int GPSDriverNMEA::receive(unsigned timeout)
{
	uint8_t buf[GPS_READ_BUFFER_SIZE];

	/* timeout additional to poll */
	gps_abstime time_started = gps_absolute_time();

	int handled = 0;

	while (true) {
		int ret = read(buf, sizeof(buf), timeout);

		if (ret < 0) {
			/* something went wrong when polling or reading */
			if (!aborted()) {
				NMEA_WARN("poll_or_read err");
			}

			return -1;

		} else if (ret != 0) {

			/* pass received bytes to the packet decoder */
			for (int i = 0; i < ret; i++) {
				int l = parseChar(buf[i]);

				if (l > 0) {
					handled |= handleMessage(l);
				}

				UnicoreParser::Result result = _unicore_parser.parseChar(buf[i]);

				if (result == UnicoreParser::Result::GotHeading) {

					// Don't mark this as handled, it is published on its own.

					_unicore_heading_received_last = gps_absolute_time();

					publishUnicoreHeading();

					NMEA_DEBUG("Got heading: %.1f deg, stddev: %.1f deg, baseline: %.2f m\n",
						   (double)_unicore_parser.heading().heading_deg,
						   (double)_unicore_parser.heading().heading_stddev_deg,
						   (double)_unicore_parser.heading().baseline_m);

				} else if (result == UnicoreParser::Result::GotAgrica) {

					// Receiving this message tells us that we are talking to a UM982. If
					// UNIHEADINGA is not configured by default, we request it now.

					if (gps_absolute_time() - _unicore_heading_received_last > 1000000) {
						request_unicore_messages();
					}

					const UnicoreParser::Agrica &agrica = _unicore_parser.agrica();

					if (agrica.time_valid && acceptEpochTime(agrica.utc_hhmmss)) {
						if (_epoch.velocity_source < VelocityAgrica) {
							_gps_position->ground_speed = agrica.velocity_m_s;
							_gps_position->vel_north = agrica.velocity_north_m_s;
							_gps_position->vel_east = agrica.velocity_east_m_s;
							_gps_position->vel_down = -agrica.velocity_up_m_s;
							// speed_accuracy contains a 1-sigma speed accuracy in m/s.
							_gps_position->speed_accuracy = sqrtf(
												(agrica.stddev_velocity_north_m_s * agrica.stddev_velocity_north_m_s +
														agrica.stddev_velocity_east_m_s * agrica.stddev_velocity_east_m_s +
														agrica.stddev_velocity_up_m_s * agrica.stddev_velocity_up_m_s));

							_gps_position->course = atan2f(
											agrica.velocity_north_m_s,
											agrica.velocity_east_m_s);

							_gps_position->vel_ned_valid = true;

							if (!_epoch.velocity_received) {
								_rate_count_vel++;
							}

							_epoch.velocity_received = true;
							_epoch.velocity_source = VelocityAgrica;
						}

						handled |= publishEpochIfComplete();
					}
				}
			}

			if (handled > 0) {
				return handled;
			}
		}

		/* abort after timeout if no useful packets received */
		if (time_started + timeout * 1000 < gps_absolute_time()) {
			return -1;
		}
	}
}

void GPSDriverNMEA::publishUnicoreHeading()
{
	const UnicoreParser::Heading &heading = _unicore_parser.heading();

	// UNIHEADINGA is the bearing of the baseline from the primary (master) antenna to the secondary (slave) one. A
	// standard deviation of 0 means the receiver has no heading yet.
	const bool heading_valid = heading.heading_stddev_deg > 0.f;

	sensor_gnss_relative_s gps_rel{};

	// timestamp_sample is left unset: the receiver latency is not known here and is applied by the consumer
	gps_rel.position_length = heading.baseline_m;
	gps_rel.heading_valid = heading_valid;
	gps_rel.heading = NAN;
	gps_rel.heading_accuracy = NAN;

	if (heading_valid) {
		float heading_rad = heading.heading_deg * M_PI_F / 180.0f; // rad in range [0, 2pi]

		if (heading_rad > M_PI_F) {
			heading_rad -= 2.f * M_PI_F; // rad in range [-pi, pi]
		}

		gps_rel.heading = heading_rad;
		gps_rel.heading_accuracy = heading.heading_stddev_deg * M_PI_F / 180.0f;
	}

	gotRelativePositionMessage(gps_rel);
}

void GPSDriverNMEA::request_unicore_messages()
{
	// Configure position messages on serial port. Don't save it though.
	{
		// position
		uint8_t buf[] = "GPGGA COM1 0.2\r\n";
		write(buf, sizeof(buf) - 1);
	}

	{
		// velocity
		uint8_t buf[] = "UNIAGRICA COM1 0.2\r\n";
		write(buf, sizeof(buf) - 1);
	}

	{
		// heading
		uint8_t buf[] = "UNIHEADINGA COM1 0.2\r\n";
		write(buf, sizeof(buf) - 1);
	}

	{
		// eph, epv (same rate as GGA and AGRICA so epochs can be grouped)
		uint8_t buf[] = "GPGST COM1 0.2\r\n";
		write(buf, sizeof(buf) - 1);
	}

	{
		// vdop
		uint8_t buf[] = "GPGSA COM1 1.0\r\n";
		write(buf, sizeof(buf) - 1);
	}

	{
		// date and time (same rate as GGA and GST)
		uint8_t buf[] = "GPRMC COM1 0.2\r\n";
		write(buf, sizeof(buf) - 1);
	}
}

#define HEXDIGIT_CHAR(d) ((char)((d) + (((d) < 0xA) ? '0' : 'A'-0xA)))

int GPSDriverNMEA::parseChar(uint8_t b)
{
	int iRet = 0;

	if (_rtcm_parsing) {
		if (_rtcm_parsing->addByte(b)) {
			NMEA_DEBUG("got RTCM message with length %i", (int)_rtcm_parsing->messageLength());
			gotRTCMMessage(_rtcm_parsing->message(), _rtcm_parsing->messageLength());
			decodeInit();
			_rtcm_parsing->reset();
			return iRet;
		}
	}

	switch (_decode_state) {
	/* First, look for sync1 */
	case NMEADecodeState::uninit:
		if (b == '$') {
			_decode_state = NMEADecodeState::got_sync1;
			_rx_buffer_bytes = 0;
			_rx_buffer[_rx_buffer_bytes++] = b;
		}

		break;

	case NMEADecodeState::got_sync1:
		if (b == '$') {
			_decode_state = NMEADecodeState::got_sync1;
			_rx_buffer_bytes = 0;

		} else if (b == '*') {
			_decode_state = NMEADecodeState::got_asteriks;
		}

		if (_rx_buffer_bytes >= (sizeof(_rx_buffer) - 5)) {
			_decode_state = NMEADecodeState::uninit;
			_rx_buffer_bytes = 0;

		} else {
			_rx_buffer[_rx_buffer_bytes++] = b;
		}

		break;

	case NMEADecodeState::got_asteriks:
		_rx_buffer[_rx_buffer_bytes++] = b;
		_decode_state = NMEADecodeState::got_first_cs_byte;
		break;

	case NMEADecodeState::got_first_cs_byte: {
			_rx_buffer[_rx_buffer_bytes++] = b;
			uint8_t checksum = 0;
			uint8_t *buffer = _rx_buffer + 1;
			uint8_t *bufend = _rx_buffer + _rx_buffer_bytes - 3;

			for (; buffer < bufend; buffer++) { checksum ^= *buffer; }

			if ((HEXDIGIT_CHAR(checksum >> 4) == *(_rx_buffer + _rx_buffer_bytes - 2)) &&
			    (HEXDIGIT_CHAR(checksum & 0x0F) == *(_rx_buffer + _rx_buffer_bytes - 1))) {
				iRet = _rx_buffer_bytes;

				if (_rtcm_parsing) {
					_rtcm_parsing->reset();
				}
			}

			decodeInit();
		}
		break;
	}

	return iRet;
}

void GPSDriverNMEA::decodeInit()
{
	_rx_buffer_bytes = 0;
	_decode_state = NMEADecodeState::uninit;
}

int GPSDriverNMEA::configure(unsigned &baudrate, const GPSConfig &config)
{
	_output_mode = config.output_mode;

	if (_output_mode != OutputMode::GPS) {
		NMEA_WARN("RTCM output have to be configured manually");

		if (!_rtcm_parsing) {
			_rtcm_parsing = new RTCMParsing();
		}

		_rtcm_parsing->reset();
	}

	// If a baudrate is defined, we test this first
	if (baudrate > 0) {
		setBaudrate(baudrate);
		decodeInit();
		int ret = receive(400);
		gps_usleep(2000);

		// If a valid POS message is received we have GPS
		if (_epoch.position_received || ret > 0) {
			return 0;
		}
	}

	// If we haven't found the GPS with the defined baudrate, we try other rates
	const unsigned baudrates_to_try[] = {9600, 19200, 38400, 57600, 115200, 230400};
	unsigned test_baudrate;

	for (unsigned int baud_i = 0; !_epoch.position_received
	     && baud_i < sizeof(baudrates_to_try) / sizeof(baudrates_to_try[0]); baud_i++) {

		test_baudrate = baudrates_to_try[baud_i];
		setBaudrate(test_baudrate);

		NMEA_DEBUG("baudrate set to %i", test_baudrate);

		decodeInit();
		int ret = receive(400);
		gps_usleep(2000);

		// If a valid POS message is received we have GPS
		if (_epoch.position_received || ret > 0) {
			return 0;
		}
	}

	// If nothing is found we leave the specified or default
	if (baudrate > 0) {
		return setBaudrate(baudrate);
	}

	return setBaudrate(NMEA_DEFAULT_BAUDRATE);
}
