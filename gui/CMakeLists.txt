cmake_minimum_required(VERSION 3.16)
project(jgnss CXX)
if(WIN32)
    # (MinGW's <cmath> has M_PI only with this, in C++17)
    add_compile_definitions(_USE_MATH_DEFINES)
endif()

# jgnss: the Qt display for gnss_receiver. Its own project: it talks to
# the receiver only through --gui-port (PROTOCOL.md) and shares no code
# with it. Qt 6 Widgets and Network.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Qt6 6.2 REQUIRED COMPONENTS Widgets Network Core)
if(WIN32)
    # (the passwords in the settings protected with DPAPI, CryptProtectData:
    # receiversettings.cpp, in the GUI and the tests that build it)
    link_libraries(crypt32)
endif()
# (an installed jgnss still finds a Qt that isn't the system's, one found
# through CMAKE_PREFIX_PATH: its folder is kept in the program; the system's
# folders aren't. Built with it too: see src/CMakeLists.txt, an RPATH padded
# for rewriting at install ends in an empty entry, the current folder)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH ON)
set(CMAKE_BUILD_WITH_INSTALL_RPATH ON)

# gnss_ppp's sources list (src/gnss/sources.cpp, the standard library only):
# the Settings window's Restore defaults and a cache without sources.conf
# show exactly the built-in list gnss_ppp writes, not a copy that can drift
set(GNSS_SOURCES_CPP ${CMAKE_CURRENT_SOURCE_DIR}/../src/gnss/sources.cpp)
# LINZ's datum conversions, src/gnss/datum.cpp with its zip reader (the
# standard library and zlib alone: no network, no products), for the map's
# datum (src/mapdatum.h): each position converted from its own datum and
# date as gnss_ppp and gnss_datum convert them. zlib reads LINZ's deflated
# zips (Qt has it on every platform); without it the model can't be read
# and the map draws positions as measured, saying so
set(GNSS_DATUM_CPP ${CMAKE_CURRENT_SOURCE_DIR}/../src/gnss/datum.cpp ${CMAKE_CURRENT_SOURCE_DIR}/../src/gnss/datums.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/gnss/geotiff.cpp ${CMAKE_CURRENT_SOURCE_DIR}/../src/gnss/zip_archive.cpp)
find_package(ZLIB)
if(NOT ZLIB_FOUND)
    message(WARNING "zlib not found: the map can't read LINZ's deformation model (its zip is deflated)")
endif()
# EGM96, the receiver's geoid (src/gnss/geoid.cpp and its table, the standard
# library alone): heights above sea level where NZGeoid2016 doesn't reach, or
# before it's loaded (src/heights.h)
set(GNSS_EGM96_CPP ${CMAKE_CURRENT_SOURCE_DIR}/../src/gnss/geoid.cpp ${CMAKE_CURRENT_SOURCE_DIR}/../src/gnss/egm96_data.cpp)
# the survey points and what they need: heights in one system, the kinds'
# dialogs (Type a point, Export), the exports, staking out
set(GUI_POINTS_CPP src/points.cpp src/heights.cpp src/pointsexport.cpp src/exportdialog.cpp src/typepointdialog.cpp
    src/stakeout.cpp ${GNSS_EGM96_CPP})
function(gnss_datum_link target)
    if(ZLIB_FOUND)
        target_link_libraries(${target} PRIVATE ZLIB::ZLIB)
        target_compile_definitions(${target} PRIVATE GNSS_HAVE_ZLIB=1)
    endif()
endfunction()

add_executable(jgnss
    src/main.cpp
    src/mainwindow.cpp
    src/receiverlink.cpp
    src/snapshot.cpp
    src/look.cpp
    src/statuspanel.cpp
    src/satellitetable.cpp
    src/logview.cpp
    src/skytab.cpp
    src/maptab.cpp
    src/shortcuts.cpp
    src/track.cpp
    src/trackdraw.cpp
    src/plotstab.cpp
    src/statetab.cpp
    src/receiversettings.cpp
    src/receiverprocess.cpp
    src/settingsdialog.cpp
    src/datumspage.cpp
    src/points.cpp
    src/geodesy.cpp
    src/terrain.cpp
    src/navtab.cpp
    src/pppjob.cpp
    src/ppptab.cpp
    src/pppdelete.cpp
    src/pppplot.cpp
    src/pppseries.cpp
    src/pppseriesview.cpp
    src/pppseriesplot.cpp
    src/routespanel.cpp
    src/rtktab.cpp
    src/mapdatum.cpp
    src/heights.cpp
    src/pointsexport.cpp
    src/exportdialog.cpp
    src/typepointdialog.cpp
    src/stakeout.cpp
    ${GNSS_EGM96_CPP}
    src/marks.cpp
    src/cards.cpp
    src/fixprogress.cpp
    src/ntriptest.cpp
    src/pppauto.cpp
    src/starthelp.cpp
    src/diagreport.cpp
    src/diagdialog.cpp
    src/zipwriter.cpp
    src/tilesources.cpp
    src/timeshown.cpp
    src/serialprobe.cpp
    src/antexfetch.cpp
    src/datumfetch.cpp
    ${GNSS_SOURCES_CPP}
    ${GNSS_DATUM_CPP}
    icons.qrc
)
gnss_datum_link(jgnss)
if(WIN32)
    # (a window program: started from Explorer, no console window beside it,
    # whose closing killed the GUI without its closeEvent)
    set_target_properties(jgnss PROPERTIES WIN32_EXECUTABLE ON)
    # (its icon inside the program: without it Explorer and a pinned taskbar
    # button show Windows' stock one)
    enable_language(RC)
    target_sources(jgnss PRIVATE icons/app/jgnss.rc)
    set_source_files_properties(icons/app/jgnss.rc PROPERTIES
        INCLUDE_DIRECTORIES ${CMAKE_CURRENT_SOURCE_DIR}/icons/app
        OBJECT_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/icons/app/jgnss.ico)
endif()
target_include_directories(jgnss PRIVATE src)
# the build's time and git commit (src/build_info.h), made again at every
# build, for the About window
set(GUI_BUILD_INFO ${CMAKE_CURRENT_BINARY_DIR}/build_info_now.cpp)
add_custom_target(build_info ALL
    COMMAND ${CMAKE_COMMAND} -DOUT=${GUI_BUILD_INFO} -DSRC=${CMAKE_CURRENT_SOURCE_DIR} -DNS=gnss_gui -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/build_info.cmake
    BYPRODUCTS ${GUI_BUILD_INFO}
    VERBATIM)
target_sources(jgnss PRIVATE ${GUI_BUILD_INFO})
add_dependencies(jgnss build_info)
target_link_libraries(jgnss PRIVATE Qt6::Widgets Qt6::Network)
if(NOT MSVC)
    target_compile_options(jgnss PRIVATE -Wall -Wextra)
endif()

# the tests (not in the source package, packaging/make-package.sh: they hold
# the developer's own site and data paths)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_settings.cpp")
# the PPP tab's rules without a display (`ctest`): the day files a folder
# holds, the day and interval in a file's name, and the command lines
add_executable(gnss_gui_ppp_tests tests/test_ppp.cpp src/pppjob.cpp src/geodesy.cpp ${GNSS_SOURCES_CPP})
target_include_directories(gnss_gui_ppp_tests PRIVATE src)
target_link_libraries(gnss_gui_ppp_tests PRIVATE Qt6::Core)
if(NOT MSVC)
    target_compile_options(gnss_gui_ppp_tests PRIVATE -Wall -Wextra)
endif()
enable_testing()
add_test(NAME gnss_gui_ppp_tests COMMAND gnss_gui_ppp_tests)

# the Settings window (offscreen) with settings an older GUI saved: they
# load into its pages unchanged, the receiver's command line is the same
# through it and its OK, and so is the folder PPP processes; the PPP page's
# station follows the receiver's daily folder or keeps one of its own
add_executable(gnss_gui_settings_tests tests/test_settings.cpp src/settingsdialog.cpp src/serialprobe.cpp src/datumspage.cpp
    src/receiversettings.cpp src/pppjob.cpp src/geodesy.cpp src/look.cpp src/snapshot.cpp ${GNSS_SOURCES_CPP}
    src/mapdatum.cpp src/marks.cpp ${GNSS_DATUM_CPP} src/ntriptest.cpp src/starthelp.cpp)
target_include_directories(gnss_gui_settings_tests PRIVATE src)
target_link_libraries(gnss_gui_settings_tests PRIVATE Qt6::Widgets Qt6::Network)
# (the Map page's default datum: settingsdialog.cpp names the choices and the
# model's version through mapdatum.cpp)
gnss_datum_link(gnss_gui_settings_tests)
if(NOT MSVC)
    target_compile_options(gnss_gui_settings_tests PRIVATE -Wall -Wextra)
endif()
add_test(NAME gnss_gui_settings_tests COMMAND gnss_gui_settings_tests)

# daily use (offscreen): Test the login against a caster made in the test
# (the receiver's request byte for byte, nothing else sent, never the
# password in its words), the answers' parsing (headers, chunks, RTCM 3's
# CRC); the Getting a fix steps (a cold start, RTK float and fixed, an
# LC29H's own test, a restart, a receiver joined late); the Settings page
# that puts a failed start right; the PPP day that's over by its GPS day;
# Get started's words
add_executable(gnss_gui_ux_tests tests/test_ux.cpp src/ntriptest.cpp src/fixprogress.cpp src/cards.cpp src/starthelp.cpp src/antexfetch.cpp
    src/pppauto.cpp src/snapshot.cpp src/look.cpp src/receiversettings.cpp ${GNSS_SOURCES_CPP} ${GNSS_DATUM_CPP})
target_include_directories(gnss_gui_ux_tests PRIVATE src)
target_link_libraries(gnss_gui_ux_tests PRIVATE Qt6::Widgets Qt6::Network)
# (the Map settings' datums are the datum framework's views: datums.cpp)
gnss_datum_link(gnss_gui_ux_tests)
if(NOT MSVC)
    target_compile_options(gnss_gui_ux_tests PRIVATE -Wall -Wextra)
endif()
add_test(NAME gnss_gui_ux_tests COMMAND gnss_gui_ux_tests)

# the PPP tab's painted widgets (offscreen): its bars stay still (no native
# glow), fill as they say and read in light and dark themes; its plan plot
# draws a reference within reach in the plot, one further off as an arrow
add_executable(gnss_gui_widget_tests tests/test_widgets.cpp src/look.cpp src/pppplot.cpp src/pppjob.cpp
    src/geodesy.cpp ${GNSS_SOURCES_CPP})
target_include_directories(gnss_gui_widget_tests PRIVATE src)
target_link_libraries(gnss_gui_widget_tests PRIVATE Qt6::Widgets)
# (no cm in what the GUI shows (the user, 10 Dec 2026): its sources' string
# literals and README read at run time, tests/unitscan.h)
target_compile_definitions(gnss_gui_widget_tests PRIVATE GNSS_GUI_SRC_DIR="${CMAKE_CURRENT_SOURCE_DIR}/src")
if(NOT MSVC)
    target_compile_options(gnss_gui_widget_tests PRIVATE -Wall -Wextra)
endif()
add_test(NAME gnss_gui_widget_tests COMMAND gnss_gui_widget_tests)

# the Map tab's track (offscreen): its limit, its statistics against a brute
# force, and its drawing (against QPainter's, the budget, the time)
add_executable(gnss_gui_track_tests tests/test_track.cpp src/track.cpp src/trackdraw.cpp src/look.cpp src/receiversettings.cpp
               ${GNSS_DATUM_CPP})
target_include_directories(gnss_gui_track_tests PRIVATE src)
target_link_libraries(gnss_gui_track_tests PRIVATE Qt6::Widgets)
# (the Map settings' datums are the datum framework's views: datums.cpp)
gnss_datum_link(gnss_gui_track_tests)
if(NOT MSVC)
    target_compile_options(gnss_gui_track_tests PRIVATE -Wall -Wextra)
endif()
add_test(NAME gnss_gui_track_tests COMMAND gnss_gui_track_tests)

# the map's datum (mapdatum.h): on a small model the test writes, each
# frame and datum placed as LINZ's method has it, the notes, a round trip,
# the tape measure snapped to a PPP result where it's drawn (offscreen).
# With GNSS_DATUM_MODEL (LINZ's model's zip), GNSS_DATUM_PROGRAM (gnss_datum)
# and GNSS_DATUM_MARKS (a folder of LINZ's geodetic database records, MARK.json)
# also every PositioNZ mark there against gnss_datum's own answers, a round
# trip, how much the shift moves in a session, and the time a conversion
# takes (nothing of LINZ's is in the repository). The status bar's position
# and the RTK tab's in the default datum (statuspanel.cpp, rtktab.cpp), and
# UTM's zone with the northing and easting there, on the Navigate tab
# (navtab.cpp) and in the Points table. LINZ's files fetched by themselves
# when the default datum needs them (datumfetch.cpp): through gnss_datum (the
# build's, else a stand-in script) from local sources the test writes, never
# the network; the note while they come, the map's key, Retry, once a start,
# the Settings tick, where they're needed
add_executable(gnss_gui_datum_tests tests/test_datum.cpp src/mapdatum.cpp src/pppjob.cpp src/geodesy.cpp src/track.cpp
               src/receiversettings.cpp ${GUI_POINTS_CPP} src/snapshot.cpp src/look.cpp src/terrain.cpp
               src/maptab.cpp src/shortcuts.cpp src/trackdraw.cpp src/marks.cpp src/statuspanel.cpp src/rtktab.cpp src/navtab.cpp src/fixprogress.cpp src/cards.cpp src/starthelp.cpp
               src/logview.cpp src/plotstab.cpp src/statetab.cpp src/datumfetch.cpp src/zipwriter.cpp ${GNSS_SOURCES_CPP} ${GNSS_DATUM_CPP})
target_include_directories(gnss_gui_datum_tests PRIVATE src)
# (a survey point is placed by its datum and date: points.cpp's, with what it
# needs; the Map tab, offscreen, for the tape measure snapped to a PPP result)
target_link_libraries(gnss_gui_datum_tests PRIVATE Qt6::Widgets Qt6::Network)
gnss_datum_link(gnss_gui_datum_tests)
if(NOT MSVC)
    target_compile_options(gnss_gui_datum_tests PRIVATE -Wall -Wextra)
endif()
add_test(NAME gnss_gui_datum_tests COMMAND gnss_gui_datum_tests)

# the survey fixes (8 December): points.json from older builds read and kept
# as they were; two GUIs on one points.json losing nothing; its backups and
# Undo; heights in NZVD2016 (on a geoid the test writes) and typed in three
# systems, the antenna's height off; the exports in one datum, each format
# parsed back; staking out within the tolerance, cut and fill. With
# GNSS_DATUM_GEOID, GNSS_DATUM_MODEL, GNSS_DATUM_PROGRAM (gnss_datum) and
# GNSS_DATUM_MARKS (LINZ's MARK.json records): every PositioNZ mark's NZVD2016
# height against gnss_datum's and LINZ's published (nothing of LINZ's is in
# the repository)
add_executable(gnss_gui_survey_tests tests/test_survey.cpp ${GUI_POINTS_CPP} src/mapdatum.cpp src/pppjob.cpp src/geodesy.cpp
               src/receiversettings.cpp src/snapshot.cpp src/look.cpp src/terrain.cpp src/maptab.cpp src/shortcuts.cpp src/track.cpp src/trackdraw.cpp
               src/marks.cpp ${GNSS_SOURCES_CPP} ${GNSS_DATUM_CPP})
target_include_directories(gnss_gui_survey_tests PRIVATE src)
target_link_libraries(gnss_gui_survey_tests PRIVATE Qt6::Widgets Qt6::Network)
gnss_datum_link(gnss_gui_survey_tests)
if(NOT MSVC)
    target_compile_options(gnss_gui_survey_tests PRIVATE -Wall -Wextra)
endif()
add_test(NAME gnss_gui_survey_tests COMMAND gnss_gui_survey_tests)

# the PPP time series (pppseries.h), offscreen, on synthetic RESULT files in
# its own folders (never the user's): the days in date order (a year's end,
# a day's two files, an archived result left out); the weighted mean and the
# outlier rule against hand-worked numbers, its sigma from the scatter; the
# provisional days and why; each day and the combined position in every
# default datum on a small model the test writes, and the survey point saved
# from it with its datum and epoch; the re-processing's choice of the next
# day (a better tier, what a day was made without, Stop's hold), and the PPP
# tab itself with a stand-in gnss_ppp (a shell script) taking a day to the
# finals by itself, mending one made without the antenna file, and holding
# both after a Stop; Delete day... and the Result list's deletes (chosen,
# keep only the best, too little data; the best renamed to the day's
# RESULT, the day being processed protected) and the rule that keeps the
# automatic processing from making a deleted result again
add_executable(gnss_gui_series_tests tests/test_series.cpp src/pppseries.cpp src/pppseriesview.cpp src/pppseriesplot.cpp
               src/ppptab.cpp src/pppdelete.cpp src/pppplot.cpp src/pppauto.cpp src/receiverprocess.cpp src/receiversettings.cpp src/look.cpp
               src/pppjob.cpp src/geodesy.cpp src/mapdatum.cpp ${GUI_POINTS_CPP} src/terrain.cpp src/snapshot.cpp
               ${GNSS_SOURCES_CPP} ${GNSS_DATUM_CPP})
target_include_directories(gnss_gui_series_tests PRIVATE src)
target_link_libraries(gnss_gui_series_tests PRIVATE Qt6::Widgets Qt6::Network)
gnss_datum_link(gnss_gui_series_tests)
if(NOT MSVC)
    target_compile_options(gnss_gui_series_tests PRIVATE -Wall -Wextra)
endif()
add_test(NAME gnss_gui_series_tests COMMAND gnss_gui_series_tests)

# LINZ's geodetic marks (marks.h), offscreen: files in the LINZ Data
# Service's and the geodetic database's shapes, written by the test (nothing
# of LINZ's is in the repository): read, joined, indexed; the key kept out
# of what's shown; a download from local sources replacing the cache only
# when whole; the map's overlay thinned, budgeted, greyed and snapped to;
# a mark copied into the points, locked
add_executable(gnss_gui_marks_tests tests/test_marks.cpp src/marks.cpp src/mapdatum.cpp src/pppjob.cpp src/geodesy.cpp
               src/track.cpp src/receiversettings.cpp ${GUI_POINTS_CPP} src/snapshot.cpp src/look.cpp src/terrain.cpp
               src/maptab.cpp src/shortcuts.cpp src/trackdraw.cpp ${GNSS_SOURCES_CPP} ${GNSS_DATUM_CPP})
target_include_directories(gnss_gui_marks_tests PRIVATE src)
target_link_libraries(gnss_gui_marks_tests PRIVATE Qt6::Widgets Qt6::Network)
gnss_datum_link(gnss_gui_marks_tests)
if(NOT MSVC)
    target_compile_options(gnss_gui_marks_tests PRIVATE -Wall -Wextra)
endif()
add_test(NAME gnss_gui_marks_tests COMMAND gnss_gui_marks_tests)

# the diagnostic report (Help, Save a diagnostic report...), offscreen in a
# folder of its own: every kind of secret and an exact place planted in the
# settings, the state and the logs; none of the secrets in the zip in any
# form (as typed, base64, hex, the protected blobs), the place only with
# Include exact positions ticked; the zip read back by zip_archive.h; the
# self-test without the network; the window's list and its default
add_executable(gnss_gui_diag_tests tests/test_diag.cpp src/diagreport.cpp src/diagdialog.cpp src/zipwriter.cpp
               src/receiversettings.cpp src/pppjob.cpp src/geodesy.cpp src/look.cpp src/ntriptest.cpp ${GNSS_SOURCES_CPP}
               ${GNSS_DATUM_CPP} ${GUI_BUILD_INFO})
add_dependencies(gnss_gui_diag_tests build_info)
target_include_directories(gnss_gui_diag_tests PRIVATE src)
target_link_libraries(gnss_gui_diag_tests PRIVATE Qt6::Widgets Qt6::Network)
# (the zip read back by zip_archive.h; the Map settings' datums are the datum
# framework's views, receiversettings.cpp's: datums.cpp)
gnss_datum_link(gnss_gui_diag_tests)
if(NOT MSVC)
    target_compile_options(gnss_gui_diag_tests PRIVATE -Wall -Wextra)
endif()
add_test(NAME gnss_gui_diag_tests COMMAND gnss_gui_diag_tests)

# daily use, round 2 (offscreen, in a folder of its own): a key for each tab
# and the receiver's, none taken twice, the map's own while it has the focus;
# Clear track's question and each answer; the Settings window's size kept
# and its command line folded; the tabs' choices kept at exit (the Map's,
# the Satellites', the Sky's and the Plots')
add_executable(gnss_gui_daily_tests tests/test_daily.cpp src/shortcuts.cpp ${GUI_POINTS_CPP} src/mapdatum.cpp src/pppjob.cpp
               src/geodesy.cpp src/receiversettings.cpp src/snapshot.cpp src/look.cpp src/terrain.cpp src/maptab.cpp src/track.cpp
               src/trackdraw.cpp src/marks.cpp src/settingsdialog.cpp src/serialprobe.cpp src/datumspage.cpp src/ntriptest.cpp src/starthelp.cpp
               src/satellitetable.cpp src/skytab.cpp src/plotstab.cpp
               ${GNSS_SOURCES_CPP} ${GNSS_DATUM_CPP})
target_include_directories(gnss_gui_daily_tests PRIVATE src)
target_link_libraries(gnss_gui_daily_tests PRIVATE Qt6::Widgets Qt6::Network)
gnss_datum_link(gnss_gui_daily_tests)
if(NOT MSVC)
    target_compile_options(gnss_gui_daily_tests PRIVATE -Wall -Wextra)
endif()
add_test(NAME gnss_gui_daily_tests COMMAND gnss_gui_daily_tests)

# the map's backgrounds (tilesources.h), offscreen in a folder of its own,
# nothing fetched from the internet (a server the test runs stands in for the
# tile servers): the four layers and their templates from the sources (a
# cache's sources.conf, else the built-in list), the tiles' URLs (Esri's row
# first), LINZ Basemaps' key in its header and never in a URL, the disk
# cache, the log or the note; a {key} template's tiles filed without it; the
# note without a key, on LINZ's refusal and on too many requests; the key's
# kinds and age; the source kept as chosen; the attribution's credit page;
# Settings, Map's key kept protected; a mark's tile and pixel where the
# WebMercatorQuad tiling has it
add_executable(gnss_gui_tiles_tests tests/test_tiles.cpp src/shortcuts.cpp ${GUI_POINTS_CPP} src/mapdatum.cpp src/pppjob.cpp
               src/geodesy.cpp src/receiversettings.cpp src/snapshot.cpp src/look.cpp src/terrain.cpp src/maptab.cpp src/track.cpp
               src/trackdraw.cpp src/marks.cpp src/settingsdialog.cpp src/serialprobe.cpp src/datumspage.cpp src/ntriptest.cpp src/starthelp.cpp
               ${GNSS_SOURCES_CPP} ${GNSS_DATUM_CPP})
target_include_directories(gnss_gui_tiles_tests PRIVATE src)
target_link_libraries(gnss_gui_tiles_tests PRIVATE Qt6::Widgets Qt6::Network)
gnss_datum_link(gnss_gui_tiles_tests)
if(NOT MSVC)
    target_compile_options(gnss_gui_tiles_tests PRIVATE -Wall -Wextra)
endif()
add_test(NAME gnss_gui_tiles_tests COMMAND gnss_gui_tiles_tests)

# (the map's backgrounds, tilesources.cpp: in every test with the Map tab or
# the Settings window)
foreach(t gnss_gui_settings_tests gnss_gui_datum_tests gnss_gui_survey_tests gnss_gui_marks_tests gnss_gui_daily_tests
          gnss_gui_tiles_tests)
    if(TARGET ${t})
        target_sources(${t} PRIVATE src/tilesources.cpp)
    endif()
endforeach()

# the times shown (src/timeshown.h: UTC, labelled, local time in brackets if chosen): in every
# test, as the settings, the PPP texts, the points and the datum's words use it
foreach(t gnss_gui_ppp_tests gnss_gui_settings_tests gnss_gui_ux_tests gnss_gui_widget_tests gnss_gui_track_tests
          gnss_gui_datum_tests gnss_gui_survey_tests gnss_gui_series_tests gnss_gui_marks_tests gnss_gui_diag_tests
          gnss_gui_daily_tests gnss_gui_tiles_tests)
    target_sources(${t} PRIVATE src/timeshown.cpp)
endforeach()
endif()

# installing (packaging/linux/install.sh does it; by hand, cmake --install
# build --prefix ~/.local, with DESTDIR=STAGE for a package's staging folder):
# jgnss, and on Linux its menu entry and icon. It finds gnss_receiver and
# gnss_ppp beside it: install src's programs (src/CMakeLists.txt) into the same
# prefix. (The Windows zip is packaging/windows/build.sh's, not this.)
include(GNUInstallDirs)
install(TARGETS jgnss RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
if(UNIX AND NOT APPLE)
    install(FILES icons/app/jgnss_48.png
            DESTINATION ${CMAKE_INSTALL_DATADIR}/icons/hicolor/48x48/apps RENAME jgnss.png)
    # (the menu entry, written as it's installed: cmake/install_desktop.cmake)
    install(CODE "set(GNSS_GUI_BINDIR \"${CMAKE_INSTALL_BINDIR}\")
set(GNSS_GUI_DATADIR \"${CMAKE_INSTALL_DATADIR}\")
set(GNSS_GUI_DESKTOP \"${CMAKE_CURRENT_BINARY_DIR}/jgnss.desktop\")")
    install(SCRIPT cmake/install_desktop.cmake)
endif()
