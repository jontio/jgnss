#ifndef GNSS_BUILD_INFO_H
#define GNSS_BUILD_INFO_H

//When this program was built and from what: made again at every build
//(cmake/build_info.cmake), so a program says which build it is
//(gnss_receiver --version, the start of its log, --gui-port's hello)

#include <string>

namespace gnss {

extern const char *const build_time_utc;//ISO 8601, e.g. "2026-11-29T01:52:10Z"
extern const char *const build_git;     //git describe --dirty, e.g. "98bdfba-dirty"; "unknown"
//(where build_git came from: "git" (git describe), "version" (a source
//package's VERSION file, no git: build_git is that version) or "unknown")
extern const char *const build_source;

//e.g. "built 2026-11-29 14:52:10 NZDT, git 98bdfba-dirty" (in this computer's time)
std::string build_summary();

}

#endif
