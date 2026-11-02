set(gps_driver_source_dir "${CMAKE_CURRENT_SOURCE_DIR}/../src")

add_executable(gps-parser-test
    gps-parser-test.cpp
    ${gps_driver_source_dir}/unicore.cpp
    ${gps_driver_source_dir}/crc.cpp
)

target_compile_options(gps-parser-test
    PRIVATE
    -Wall
    -Wextra
    -Wconversion
    -Wpedantic
)

target_include_directories(gps-parser-test
    PRIVATE
    ${gps_driver_source_dir}/
)

add_test(NAME GPSParserTest COMMAND gps-parser-test)

add_executable(gps-time-test gps-time-test.cpp)
target_include_directories(gps-time-test PRIVATE ${gps_driver_source_dir}/)

add_executable(gps-time-fallback-test gps-time-test.cpp)
target_include_directories(gps-time-fallback-test PRIVATE ${gps_driver_source_dir}/)
target_compile_definitions(gps-time-fallback-test PRIVATE GPS_NO_TIMEGM)

foreach(timezone IN ITEMS UTC0 EST5EDT JST-9)
    add_test(NAME GPSUtcTime-${timezone} COMMAND gps-time-test)
    set_tests_properties(GPSUtcTime-${timezone} PROPERTIES ENVIRONMENT "TZ=${timezone}")
    add_test(NAME GPSUtcFallback-${timezone} COMMAND gps-time-fallback-test)
    set_tests_properties(GPSUtcFallback-${timezone} PROPERTIES ENVIRONMENT "TZ=${timezone}")
endforeach()

add_executable(gps-ubx-test
    gps-ubx-test.cpp
    ${gps_driver_source_dir}/ubx.cpp
    ${gps_driver_source_dir}/gps_helper.cpp
    ${gps_driver_source_dir}/rtcm.cpp
)
target_include_directories(gps-ubx-test PRIVATE ${gps_driver_source_dir}/)
target_compile_definitions(gps-ubx-test PRIVATE
    GPS_DEFINITIONS_HEADER="${CMAKE_CURRENT_SOURCE_DIR}/definitions.h"
)
target_compile_options(gps-ubx-test PRIVATE -Wall -Wextra)
add_test(NAME GPSUbxSurveyIn COMMAND gps-ubx-test)
set_tests_properties(GPSUbxSurveyIn PROPERTIES TIMEOUT 10)

add_executable(gps-nmea-test
    gps-nmea-test.cpp
    ${gps_driver_source_dir}/nmea.cpp
    ${gps_driver_source_dir}/unicore.cpp
    ${gps_driver_source_dir}/crc.cpp
    ${gps_driver_source_dir}/gps_helper.cpp
    ${gps_driver_source_dir}/rtcm.cpp
)
target_include_directories(gps-nmea-test PRIVATE ${gps_driver_source_dir}/)
target_compile_definitions(gps-nmea-test PRIVATE
    GPS_DEFINITIONS_HEADER="${CMAKE_CURRENT_SOURCE_DIR}/definitions.h"
)
target_compile_options(gps-nmea-test PRIVATE -Wall -Wextra)
add_test(NAME GPSNmeaEpoch COMMAND gps-nmea-test)
set_tests_properties(GPSNmeaEpoch PROPERTIES TIMEOUT 10)

add_executable(gps-skytraq-test
    gps-skytraq-test.cpp
    ${gps_driver_source_dir}/skytraq.cpp
    ${gps_driver_source_dir}/gps_helper.cpp
)
target_include_directories(gps-skytraq-test PRIVATE ${gps_driver_source_dir}/)
target_compile_definitions(gps-skytraq-test PRIVATE
    GPS_DEFINITIONS_HEADER="${CMAKE_CURRENT_SOURCE_DIR}/definitions.h"
)
target_compile_options(gps-skytraq-test PRIVATE -Wall -Wextra)
add_test(NAME GPSSkyTraq COMMAND gps-skytraq-test)
set_tests_properties(GPSSkyTraq PROPERTIES TIMEOUT 10)
