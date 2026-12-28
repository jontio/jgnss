cmake_minimum_required(VERSION 3.16)
project(jgnss_map_bench CXX)
# The Map tab's benchmark (bench_map.cpp), a project of its own: bench_map
# from this tree's gui/src, and bench_map_old from main 8c722e9's, before
# the track was bounded in drawing and statistics:
#   git archive 8c722e9 gui | tar -x -C OLD
#   cmake -S gui/tests/bench -B BUILD -G Ninja -DOLD_SRC=OLD/gui/src
#   cmake --build BUILD
#   gui/tests/bench/run.sh BUILD/bench_map paint 10000 86400 1000000
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()
find_package(Qt6 6.2 REQUIRED COMPONENTS Widgets Network Core)

set(NEW ${CMAKE_CURRENT_SOURCE_DIR}/../../src)
# (the map's datum since P3 stage 3: LINZ's conversions, src/gnss/datum.cpp)
set(LIB ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/gnss)
add_executable(bench_map bench_map.cpp ${NEW}/maptab.cpp ${NEW}/track.cpp ${NEW}/trackdraw.cpp ${NEW}/receiversettings.cpp
               ${NEW}/points.cpp ${NEW}/look.cpp ${NEW}/geodesy.cpp ${NEW}/snapshot.cpp ${NEW}/terrain.cpp
               ${NEW}/mapdatum.cpp ${NEW}/pppjob.cpp ${LIB}/sources.cpp ${LIB}/datum.cpp ${LIB}/zip_archive.cpp)
target_include_directories(bench_map PRIVATE ${NEW})
target_link_libraries(bench_map PRIVATE Qt6::Widgets Qt6::Network)
find_package(ZLIB)
if(ZLIB_FOUND)
    target_link_libraries(bench_map PRIVATE ZLIB::ZLIB)
    target_compile_definitions(bench_map PRIVATE GNSS_HAVE_ZLIB=1)
endif()

set(OLD_SRC "" CACHE PATH "main 8c722e9's gui/src, for bench_map_old")
if(OLD_SRC)
    add_executable(bench_map_old bench_map.cpp ${OLD_SRC}/maptab.cpp ${OLD_SRC}/points.cpp ${OLD_SRC}/look.cpp
                   ${OLD_SRC}/geodesy.cpp ${OLD_SRC}/snapshot.cpp ${OLD_SRC}/terrain.cpp)
    target_compile_definitions(bench_map_old PRIVATE OLD_TRACK)
    target_include_directories(bench_map_old PRIVATE ${OLD_SRC})
    target_link_libraries(bench_map_old PRIVATE Qt6::Widgets Qt6::Network)
endif()
