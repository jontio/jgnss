cmake_minimum_required(VERSION 3.16)
project(gnss_receiver CXX)
if(WIN32)
    # (MinGW's <cmath> has M_PI only with this, in C++17)
    add_compile_definitions(_USE_MATH_DEFINES)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release)
endif()

if(MSVC)
    add_compile_options(/W4)
    add_compile_definitions(_USE_MATH_DEFINES _CRT_SECURE_NO_WARNINGS)
else()
    add_compile_options(-Wall -Wextra)
    # omp simd pragmas only (vectorized reductions in the correlator), no OpenMP runtime
    add_compile_options(-fopenmp-simd)
    # plain complex multiplies (no calls to __muldc3 for the inf/nan cases)
    include(CheckCXXCompilerFlag)
    check_cxx_compiler_flag(-fcx-limited-range GNSS_HAVE_CX_LIMITED_RANGE)
    if(GNSS_HAVE_CX_LIMITED_RANGE)
        add_compile_options(-fcx-limited-range)
    endif()
endif()

# this machine's CPU (AVX2 etc). the programs may not run on other CPUs. no
# fused multiply adds so --exact still gives the Octave's numbers
option(GNSS_NATIVE "optimize for this machine's CPU (-march=native)" OFF)
if(GNSS_NATIVE AND NOT MSVC)
    add_compile_options(-march=native -ffp-contract=off)
endif()

# JFFT (jontio/JFFT, MIT) with the mixed radix addition
add_library(jfft STATIC third_party/jfft/jfft.cpp third_party/jfft/jfft_batch.cpp)
target_include_directories(jfft PUBLIC third_party/jfft)
if(NOT MSVC)
    # the bit reversal ascii art in a comment ends in a backslash and the
    # asserts are compiled out in release builds leaving unused parameters
    target_compile_options(jfft PRIVATE -Wno-comment -Wno-unused-parameter -Wno-unused-variable)
endif()

# the receiver library
add_library(gnss STATIC
    gnss/types.cpp
    gnss/octave_compat.cpp
    gnss/wav_iq_reader.cpp
    gnss/wav_iq_writer.cpp
    gnss/signal_def.cpp
    gnss/galileo_e1_codes.cpp
    gnss/search_2d.cpp
    gnss/prn_block_nco.cpp
    gnss/integrate_and_dump.cpp
    gnss/agc.cpp
    gnss/iir_filter.cpp
    gnss/carrier_tracker.cpp
    gnss/bit_sync.cpp
    gnss/gps_lnav_decoder.cpp
    gnss/galileo_inav.cpp
    gnss/gps_lnav.cpp
    gnss/almanac.cpp
    gnss/rinex_writer.cpp
    gnss/rtcm3.cpp
    gnss/rtk.cpp
    gnss/rtk_l1c.cpp
    gnss/network.cpp
    gnss/galileo_secondary_sync.cpp
    gnss/channel.cpp
    gnss/fast_search.cpp
    gnss/noncoherent_search.cpp
    gnss/correlator.cpp
    gnss/carrier_kf.cpp
    gnss/input_check.cpp
    gnss/lnav_predict.cpp
    gnss/fast_channel.cpp
    gnss/acquisition.cpp
    gnss/gps_time.cpp
    gnss/ephemeris.cpp
    gnss/ephemeris_fit.cpp
    gnss/rinex_nav.cpp
    gnss/satpos.cpp
    gnss/klobuchar.cpp
    gnss/nequick.cpp
    gnss/nequick_data.cpp
    gnss/geoid.cpp
    gnss/egm96_data.cpp
    gnss/troposphere.cpp
    gnss/sun_moon.cpp
    gnss/tides.cpp
    gnss/gpt3.cpp
    gnss/windup.cpp
    gnss/ppp_model.cpp
    gnss/ppp_slips.cpp
    gnss/sources.cpp
    gnss/zip_archive.cpp
    gnss/datum.cpp
    gnss/datums.cpp
    gnss/geotiff.cpp
    gnss/datum_files.cpp
    gnss/ocean_tide.cpp
    gnss/coords.cpp
    gnss/compact.cpp
    gnss/compact_tables.cpp
    gnss/compact_link.cpp
    gnss/compact_upstream.cpp
    gnss/position_solver.cpp
    gnss/receiver.cpp
    gnss/sample_source.cpp
    gnss/thread_pool.cpp
    gnss/nmea.cpp
    gnss/stream_receiver.cpp
    gnss/sim.cpp
    gnss/pvt.cpp
    gnss/signal_biases.cpp
    gnss/bias_fetch.cpp
    gnss/fetch.cpp
    gnss/products.cpp
    gnss/product_check.cpp
    gnss/sp3.cpp
    gnss/sp3_merge.cpp
    gnss/rinex_clk.cpp
    gnss/antex.cpp
    gnss/erp.cpp
    gnss/ppp.cpp
    gnss/ppp_ar.cpp
    gnss/ppp_guard.cpp
    gnss/ppp_fingerprint.cpp
    gnss/smoothing.cpp
    gnss/sbas.cpp
    gnss/sample_numbering.cpp
    gnss/ephemeris_check.cpp
    gnss/sbas_channel.cpp
    gnss/nav_filter.cpp
    gnss/graphic.cpp
    gnss/rinex_obs.cpp
    gnss/beidou_b1c_codes.cpp
    gnss/gps_l1c_codes.cpp
    gnss/gps_l1c_tables.cpp
    gnss/gps_cnav2.cpp
    gnss/l1c_match.cpp
    gnss/beidou_bcnav1.cpp
    gnss/bdgim.cpp
    gnss/sky_predict.cpp
    gnss/sdrplay_source.cpp
    gnss/rtlsdr_source.cpp
    gnss/serial_port.cpp
    gnss/lc29h.cpp
    gnss/lc29h_receiver.cpp
)
target_include_directories(gnss PUBLIC gnss)
find_package(Threads REQUIRED)
target_link_libraries(gnss PUBLIC jfft Threads::Threads)
if(WIN32)
    target_link_libraries(gnss PUBLIC ws2_32)
endif()
# zlib: gunzip the downloaded Bias-SINEX file (bias_fetch.cpp). Present on
# Linux and in MSYS2's mingw64; without it the receiver builds the same, just
# without that download's gunzip
find_package(ZLIB)
if(ZLIB_FOUND)
    target_link_libraries(gnss PUBLIC ZLIB::ZLIB)
    target_compile_definitions(gnss PUBLIC GNSS_HAVE_ZLIB=1)
endif()

# SDRplay RSPs straight from SDRplay's API (--sdrplay), when it's installed
# (sdrplay_api.h and libsdrplay_api, /usr/local on Linux). Without it the
# receiver builds the same, just without --sdrplay
option(GNSS_SDRPLAY "use SDRplay's API for --sdrplay if it's installed" ON)
if(GNSS_SDRPLAY)
    find_path(SDRPLAY_API_INCLUDE_DIR sdrplay_api.h PATHS /usr/local/include "C:/Program Files/SDRplay/API/inc")
    find_library(SDRPLAY_API_LIBRARY NAMES sdrplay_api PATHS /usr/local/lib "C:/Program Files/SDRplay/API/x64")
    if(WIN32 AND SDRPLAY_API_INCLUDE_DIR)
        # (Windows: its DLL loaded when it's first used, gnss/sdrplay_dynload.cpp:
        # the headers are enough to build, and it runs without the API too)
        message(STATUS "SDRplay API: ${SDRPLAY_API_INCLUDE_DIR}, its DLL loaded at run time")
        # (_SDRPLAY_DLL_QUALIFIER empty: the functions are sdrplay_dynload.cpp's,
        # not the DLL's imports)
        target_compile_definitions(gnss PRIVATE GNSS_HAVE_SDRPLAY _SDRPLAY_DLL_QUALIFIER=)
        target_include_directories(gnss PRIVATE ${SDRPLAY_API_INCLUDE_DIR})
        target_sources(gnss PRIVATE gnss/sdrplay_dynload.cpp)
    elseif(SDRPLAY_API_INCLUDE_DIR AND SDRPLAY_API_LIBRARY)
        message(STATUS "SDRplay API: ${SDRPLAY_API_LIBRARY}")
        target_compile_definitions(gnss PRIVATE GNSS_HAVE_SDRPLAY)
        target_include_directories(gnss PRIVATE ${SDRPLAY_API_INCLUDE_DIR})
        target_link_libraries(gnss PUBLIC ${SDRPLAY_API_LIBRARY})
    else()
        message(STATUS "SDRplay API not found: no --sdrplay")
    endif()
endif()

# RTL-SDR dongles through librtlsdr (--rtlsdr), when it's
# installed (rtl-sdr.h and librtlsdr: librtlsdr-dev). Without it, or with
# -DGNSS_RTLSDR=OFF, the receiver is the same, just without --rtlsdr
option(GNSS_RTLSDR "use librtlsdr for --rtlsdr (RTL-SDR dongles) if it's installed" ON)
if(GNSS_RTLSDR)
    find_path(RTLSDR_INCLUDE_DIR rtl-sdr.h)
    find_library(RTLSDR_LIBRARY NAMES rtlsdr)
    if(RTLSDR_INCLUDE_DIR AND RTLSDR_LIBRARY)
        message(STATUS "librtlsdr: ${RTLSDR_LIBRARY}")
        target_compile_definitions(gnss PRIVATE GNSS_HAVE_RTLSDR)
        target_include_directories(gnss PRIVATE ${RTLSDR_INCLUDE_DIR})
        target_link_libraries(gnss PUBLIC ${RTLSDR_LIBRARY})
        include(CheckSymbolExists)
        set(CMAKE_REQUIRED_INCLUDES ${RTLSDR_INCLUDE_DIR})
        set(CMAKE_REQUIRED_LIBRARIES ${RTLSDR_LIBRARY})
        check_symbol_exists(rtlsdr_set_bias_tee rtl-sdr.h GNSS_RTLSDR_HAS_BIAS_TEE)
        unset(CMAKE_REQUIRED_INCLUDES)
        unset(CMAKE_REQUIRED_LIBRARIES)
        if(GNSS_RTLSDR_HAS_BIAS_TEE)
            target_compile_definitions(gnss PRIVATE GNSS_RTLSDR_BIAS_TEE)
        endif()
    else()
        message(STATUS "librtlsdr not found: no --rtlsdr")
    endif()
endif()

# the build's time and git commit (gnss/build_info.h): made again at every
# build, so each program says which build it is
set(GNSS_BUILD_INFO ${CMAKE_CURRENT_BINARY_DIR}/build_info_now.cpp)
add_custom_target(build_info ALL
    COMMAND ${CMAKE_COMMAND} -DOUT=${GNSS_BUILD_INFO} -DSRC=${CMAKE_CURRENT_SOURCE_DIR} -DNS=gnss -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/build_info.cmake
    BYPRODUCTS ${GNSS_BUILD_INFO}
    VERBATIM)
target_sources(gnss PRIVATE gnss/build_info.cpp ${GNSS_BUILD_INFO})
add_dependencies(gnss build_info)

# (installed programs still find a library outside the system's folders,
# SDRplay's API in /usr/local/lib say: its folder is kept in them. Built with
# it too, as they were before there were install rules: otherwise CMake pads
# the build's RPATH to rewrite it at install, "/usr/local/lib:", and glibc
# takes that empty last entry for the current folder, so a program run from
# a folder with a libz.so.1 in it would load that)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH ON)
set(CMAKE_BUILD_WITH_INSTALL_RPATH ON)

add_executable(gnss_receiver app/gnss_receiver.cpp app/status_server.cpp app/nmea_server.cpp app/ntrip_caster.cpp app/ntrip_base.cpp app/ntrip_client.cpp app/rtk_base.cpp app/ntrip_relay.cpp)
target_link_libraries(gnss_receiver PRIVATE gnss)
target_include_directories(gnss_receiver PRIVATE app)

add_executable(gnss_sim app/gnss_sim.cpp)
target_link_libraries(gnss_sim PRIVATE gnss)

add_executable(gnss_postproc app/gnss_postproc.cpp)
target_link_libraries(gnss_postproc PRIVATE gnss)

# daily batch PPP: products, the day's adjustment, RESULT_YYYYDDD.json
add_executable(gnss_ppp app/gnss_ppp.cpp)
target_link_libraries(gnss_ppp PRIVATE gnss)

# what's in an RTCM 3 stream
add_executable(gnss_rtcm app/gnss_rtcm.cpp app/ntrip_client.cpp app/ntrip_caster.cpp)
target_link_libraries(gnss_rtcm PRIVATE gnss)

# low-bandwidth corrections research (for LoRa):
# rtcm_thin measures and thins an RTCM 3 stream (bytes by message
# type; MSM4 from MSM7, systems and signals, decimation, 1006/1033 every N s,
# no ephemerides); rtcm_compact is the prototype compact format (residuals
# modelled, entropy coded) and its decoder. Not built by default
add_executable(rtcm_thin EXCLUDE_FROM_ALL tools/rtcm_thin.cpp)
target_link_libraries(rtcm_thin PRIVATE gnss)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tools/rtcm_compact.cpp")
add_executable(rtcm_compact EXCLUDE_FROM_ALL tools/rtcm_compact.cpp)
target_link_libraries(rtcm_compact PRIVATE gnss)
find_library(LZMA_LIBRARY lzma)
if(LZMA_LIBRARY)
    target_link_libraries(rtcm_compact PRIVATE ${LZMA_LIBRARY})
    target_compile_definitions(rtcm_compact PRIVATE HAVE_LZMA=1)
endif()
endif()

# the compact correction stream (gnss/compact.h, gui/COMPACT.md) off line:
# encode, decode, measure a lossy link, train the coder's tables. Not built
# by default
add_executable(gnss_compact EXCLUDE_FROM_ALL tools/gnss_compact.cpp)
target_link_libraries(gnss_compact PRIVATE gnss)

# New Zealand's datums: a point between ITRF2020 at an epoch and NZGD2000,
# and its NZVD2016 height (LINZ's deformation model and NZGeoid2016,
# fetched once into the cache)
add_executable(gnss_datum app/gnss_datum.cpp)
target_link_libraries(gnss_datum PRIVATE gnss)

# the datum conversions against LINZ's published coordinates (not part of
# gnss_tests: it needs the real files; `cmake --build src/build --target
# datum_validate`, usage in the file)
# (the tests and tools in tests/ aren't in the source package,
# packaging/make-package.sh: they hold the developer's own site and data)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/datum_validate.cpp")
add_executable(datum_validate EXCLUDE_FROM_ALL tests/datum_validate.cpp)
target_link_libraries(datum_validate PRIVATE gnss)
endif()
# the datum framework on the real files, by hand (PROJ's EGM2008 and
# NZGeoid2016 GeoTIFFs against GeographicLib's test set and LINZ's own file)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/datum_framework_validate.cpp")
add_executable(datum_framework_validate EXCLUDE_FROM_ALL tests/datum_framework_validate.cpp)
target_link_libraries(datum_framework_validate PRIVATE gnss)
endif()

# records an RSP to a wav file for gnss_receiver --file (it needs the SDRplay
# API to record; --repair works without)
add_executable(gnss_recorder app/gnss_recorder.cpp)
target_link_libraries(gnss_recorder PRIVATE gnss)

# tests. the repository root is passed in so the tests can find
# octave/gal/demo.wav and octave/gps/test/test_signal.wav if they are there
# (not in the source package: see datum_validate above)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_gnss.cpp")
add_executable(gnss_tests tests/test_gnss.cpp app/status_server.cpp app/nmea_server.cpp app/ntrip_caster.cpp app/ntrip_base.cpp app/ntrip_client.cpp app/rtk_base.cpp app/ntrip_relay.cpp)
target_link_libraries(gnss_tests PRIVATE gnss)
target_include_directories(gnss_tests PRIVATE app)
get_filename_component(GNSS_REPO_DIR "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
target_compile_definitions(gnss_tests PRIVATE GNSS_REPO_DIR="${GNSS_REPO_DIR}" GNSS_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/data")

# fuzzing what comes from an NTRIP caster (libFuzzer: clang only). Build the
# whole tree with the sanitizers too, e.g.
#   cmake -S src -B src/build-fuzz -G Ninja -DGNSS_FUZZ=ON -DCMAKE_CXX_COMPILER=clang++
#     -DCMAKE_CXX_FLAGS="-g -O1 -fsanitize=address,undefined,fuzzer-no-link"
option(GNSS_FUZZ "build fuzz_rtcm (libFuzzer: clang only)" OFF)
if(GNSS_FUZZ)
    add_executable(fuzz_rtcm tests/fuzz_rtcm.cpp app/rtk_base.cpp)
    target_link_libraries(fuzz_rtcm PRIVATE gnss)
    target_include_directories(fuzz_rtcm PRIVATE app gnss)
    target_link_options(fuzz_rtcm PRIVATE -fsanitize=fuzzer,address,undefined)
endif()

enable_testing()
add_test(NAME gnss_tests COMMAND gnss_tests)
endif()

# installing (packaging/linux/install.sh does it; by hand, cmake --install
# build --prefix ~/.local, with DESTDIR=STAGE for a package's staging folder):
# the programs a user runs or jgnss starts (gnss_receiver, gnss_ppp,
# gnss_datum), into the same prefix as jgnss (gui/CMakeLists.txt), which
# looks beside itself for them. Not gnss_sim or the tests. (The Windows zip is
# packaging/windows/build.sh's, not this.)
include(GNUInstallDirs)
install(TARGETS gnss_receiver gnss_postproc gnss_ppp gnss_datum gnss_rtcm gnss_recorder
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
