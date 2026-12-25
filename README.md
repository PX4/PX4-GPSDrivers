# GPS Drivers

## Overview

This repository contains user-space gps drivers, used as a submodule in
[PX4-Autopilot](https://github.com/PX4/PX4-Autopilot) and
[QGroundControl](https://github.com/mavlink/qgroundcontrol).

All platform-specific stuff is done via a callback function and a
`definitions.h` header file.

In order for the project to build, `definitions.h` must include definitions for `sensor_gnss_relative_s`, `sensor_gnss_s`, `satellite_info_s`, `sensor_gnss_rf_s` (and `sensor_gnss_spectrum_s` when applicable).
For example, check the implementation in [PX4 Autopilot](https://github.com/PX4/PX4-Autopilot/blob/master/src/drivers/gps/definitions.h) or [QGroundControl](https://github.com/mavlink/qgroundcontrol/blob/master/src/GPS/definitions.h).


## NMEA receivers

The NMEA driver groups sentences into epochs by UTC time and publishes once per
complete epoch, so a position is not paired with velocity or UTC time from the
previous epoch when a sentence is missing or delayed.

Common receiver output is sufficient:

- Position: GGA, GLL or GNS (GGA is preferred if several are present in an epoch)
- Velocity: RMC, VTG or, on Unicore, `UNIAGRICA` (RMC overrides VTG; `UNIAGRICA`
  overrides RMC)
- Date/time: RMC or ZDA

VTG carries no UTC time; it is matched to the active epoch, or briefly held for
the next time-bearing sentence in the same burst. GST (EPH/EPV), GSA (VDOP) and
GSV (satellite information) are optional and never block publishing. GST is
matched to the current or just-published epoch, supporting receivers that emit
it after RMC. If the UTC time advances before an epoch has position, velocity
and date/time, the incomplete epoch is dropped and a warning is logged.

On Unicore receivers, velocity comes only from `UNIAGRICA` (which also provides
vertical speed); its UTC time is matched to the epoch. The driver requests
`GPGGA`, `GPRMC`, `GPGST`, `UNIAGRICA` and `UNIHEADINGA` at 5 Hz and `GPGSA` at
1 Hz.

## Parser tests

To test parsers, build and run the cmake project:

```
cmake -Bbuild -H.
cmake --build build && build/tests/gps-parser-test
```

Run `ctest --test-dir build --output-on-failure` to also check UTC conversion in
multiple host timezones, including daylight-saving transitions and SBF GPS-week normalization.
