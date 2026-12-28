#ifndef GNSS_GUI_BUILD_INFO_H
#define GNSS_GUI_BUILD_INFO_H

//When jgnss was built and from what: made again at every build
//(cmake/build_info.cmake), for the About window

namespace gnss_gui {

extern const char *const build_time_utc;//ISO 8601, e.g. "2026-11-29T01:52:10Z"
extern const char *const build_git;     //git describe --dirty, e.g. "98bdfba-dirty"; "unknown"

}

#endif
