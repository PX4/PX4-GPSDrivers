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
 * @file nmea.h
 *
 * NMEA protocol definitions
 *
 * @author WeiPeng Guo <guoweipeng1990@sina.com>
 * @author Stone White <stone@thone.io>
 * @author Jose Jimenez-Berni <berni@ias.csic.es>
 *
 */

#pragma once

#include "gps_helper.h"
#include "unicore.h"

class RTCMParsing;

#define NMEA_RECV_BUFFER_SIZE 1024
#define NMEA_DEFAULT_BAUDRATE 115200

class GPSDriverNMEA : public GPSHelper
{
public:
	GPSDriverNMEA(GPSCallbackPtr callback, void *callback_user,
		      sensor_gnss_s *gps_position,
		      satellite_info_s *satellite_info);

	virtual ~GPSDriverNMEA();

	int receive(unsigned timeout) override;
	int configure(unsigned &baudrate, const GPSConfig &config) override;

private:
	void publishUnicoreHeading();
	void request_unicore_messages();

	UnicoreParser _unicore_parser;
	gps_abstime _unicore_heading_received_last{0};

	enum class NMEADecodeState {
		uninit,
		got_sync1,
		got_asteriks,
		got_first_cs_byte
	};

	void decodeInit(void);
	int handleMessage(int len);
	int parseChar(uint8_t b);

	/** Set time_utc_usec from a UTC date and an NMEA hhmmss.ss time, and the system clock the first time */
	void setTimeUtc(int year, int month, int day, double utc_hhmmss);

	/**
	 * Whether an NMEA hhmmss.ss time starts a new epoch after last_hhmmss. The time has no date and wraps
	 * from 235959.99 to 000000.00 at midnight UTC, so a jump back of more than 12 hours is a day rollover,
	 * not an older epoch.
	 */
	static bool isNewEpoch(double utc_hhmmss, double last_hhmmss)
	{
		return (utc_hhmmss > last_hhmmss) || (last_hhmmss - utc_hhmmss > 120000.0);
	}

	/** Whether two NMEA hhmmss.ss times describe the same epoch (tolerance for decimal formatting). */
	static bool isSameEpoch(double utc_hhmmss, double epoch_hhmmss)
	{
		const double delta = utc_hhmmss - epoch_hhmmss;
		return (delta > -0.005) && (delta < 0.005);
	}

	/**
	 * Accept a sentence carrying UTC time into the current epoch. A newer time starts a new epoch and
	 * drops the previous one if it was incomplete; an older or duplicate time is rejected.
	 */
	enum PositionSource : uint8_t {
		PositionNone = 0,
		PositionGLL = 1,
		PositionGNS = 2,
		PositionGGA = 3,
	};

	enum VelocitySource : uint8_t {
		VelocityNone = 0,
		VelocityVTG = 1,
		VelocityRMC = 2,
		VelocityAgrica = 3,
	};

	bool acceptEpochTime(double utc_hhmmss);
	void resetEpoch();
	void warnMissingEpochSentences();
	int publishEpochIfComplete();
	void applyEpochVelocity(float speed_ms, float track_rad, bool valid, VelocitySource source);


	int32_t read_int();
	double read_float();
	char read_char();

	sensor_gnss_s *_gps_position {nullptr};
	satellite_info_s *_satellite_info {nullptr};
	uint64_t _last_timestamp_time{0};

	struct EpochState {
		double utc_hhmmss{0.};
		bool active{false};
		bool position_received{false};
		PositionSource position_source{PositionNone};
		bool time_received{false};
		bool velocity_received{false};
		VelocitySource velocity_source{VelocityNone};
		bool gst_received{false};
	};

	EpochState _epoch;
	double _last_epoch_timeUTC{0};
	bool _last_epoch_valid{false};
	uint8_t _missing_sentence_warning_mask{0};

	// VTG has no UTC time. Keep it briefly so a VTG preceding the epoch's position
	// sentence in the same receiver burst can still be matched to that epoch.
	bool _pending_vtg_valid{false};
	float _pending_vtg_speed_ms{0.f};
	float _pending_vtg_track_rad{0.f};
	gps_abstime _pending_vtg_time{0};
	static constexpr gps_abstime kPendingVelocityMaxAgeUs = 50000;

	uint8_t _sat_num_gns{0};

	uint8_t _sat_num_gga{0};
	uint8_t _sat_num_gsv{0};
	uint8_t _sat_num_gpgsv{0};
	uint8_t _sat_num_glgsv{0};
	uint8_t _sat_num_gagsv{0};
	uint8_t _sat_num_gbgsv{0};
	uint8_t _sat_num_bdgsv{0};

	bool _clock_set {false};

//  check if we got all basic essential packages we need
	bool _SVNUM_received{false};
	bool _SVINFO_received{false};
	bool _FIX_received{false};

	NMEADecodeState _decode_state{NMEADecodeState::uninit};
	uint8_t _rx_buffer[NMEA_RECV_BUFFER_SIZE] {};
	uint16_t _rx_buffer_bytes{0};

	OutputMode _output_mode{OutputMode::GPS};

	RTCMParsing *_rtcm_parsing{nullptr};
};
