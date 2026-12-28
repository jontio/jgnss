# Writes OUT, a source file with this build's time (UTC, ISO 8601) and its git
# commit (git describe --dirty: "-dirty" when the working tree has changes)
# in namespace NS, for build_info.h. Run at every build:
#   cmake -DOUT=file.cpp -DSRC=source_dir -DNS=namespace -P build_info.cmake
string(TIMESTAMP T "%Y-%m-%dT%H:%M:%SZ" UTC)
# (a source package, packaging/make-package.sh, has a VERSION file and no git:
# its VERSION, even unpacked inside some other git tree, whose describe isn't
# its own; the git tree itself, its describe)
set(R 1)
if(NOT EXISTS "${SRC}/../VERSION" OR EXISTS "${SRC}/../.git")
    execute_process(COMMAND git -C "${SRC}" describe --always --dirty --abbrev=7
                    OUTPUT_VARIABLE G ERROR_QUIET OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE R)
endif()
if(NOT R EQUAL 0 OR G STREQUAL "")
    if(EXISTS "${SRC}/../VERSION")
        file(STRINGS "${SRC}/../VERSION" G LIMIT_COUNT 1)
    else()
        set(G "unknown")
    endif()
endif()
file(WRITE "${OUT}" "//made by cmake/build_info.cmake at each build\n#include \"build_info.h\"\nnamespace ${NS} {\nconst char *const build_time_utc=\"${T}\";\nconst char *const build_git=\"${G}\";\n}\n")
