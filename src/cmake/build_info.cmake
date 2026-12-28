# Writes OUT, a source file with this build's time (UTC, ISO 8601) and its git
# commit (git describe --dirty: "-dirty" when the working tree has changes)
# in namespace NS, for build_info.h. Run at every build:
#   cmake -DOUT=file.cpp -DSRC=source_dir -DNS=namespace -P build_info.cmake
# Also where that came from (build_source): "git" (git describe), "version"
# (a source package's VERSION file, no git) or "unknown" (neither), for what
# needs the source and not the build (gnss_ppp's result fingerprints: the same
# commit rebuilt is the same program).
string(TIMESTAMP T "%Y-%m-%dT%H:%M:%SZ" UTC)
# (a source package, packaging/make-package.sh, has a VERSION file and no git:
# its VERSION, even unpacked inside some other git tree, whose describe isn't
# its own; the git tree itself, its describe)
set(R 1)
set(K "unknown")
if(NOT EXISTS "${SRC}/../VERSION" OR EXISTS "${SRC}/../.git")
    execute_process(COMMAND git -C "${SRC}" describe --always --dirty --abbrev=7
                    OUTPUT_VARIABLE G ERROR_QUIET OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE R)
endif()
if(R EQUAL 0 AND NOT G STREQUAL "")
    set(K "git")
else()
    set(G "")
    # (a Windows package's build tree, which has no git: the commit its
    # packager wrote beside VERSION, SOURCE_COMMIT, so the same commit
    # packaged again is the same program, whatever the package's letter)
    if(EXISTS "${SRC}/../SOURCE_COMMIT")
        file(STRINGS "${SRC}/../SOURCE_COMMIT" G LIMIT_COUNT 1)
        string(STRIP "${G}" G)
    endif()
    if(NOT G STREQUAL "")
        set(K "git")
    else()
        if(EXISTS "${SRC}/../VERSION")
            file(STRINGS "${SRC}/../VERSION" G LIMIT_COUNT 1)
        endif()
        if(G STREQUAL "")
            set(G "unknown")
        else()
            set(K "version")
        endif()
    endif()
endif()
file(WRITE "${OUT}" "//made by cmake/build_info.cmake at each build\n#include \"build_info.h\"\nnamespace ${NS} {\nconst char *const build_time_utc=\"${T}\";\nconst char *const build_git=\"${G}\";\nconst char *const build_source=\"${K}\";\n}\n")
