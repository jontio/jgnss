#ifndef GNSS_SP3_MERGE_H
#define GNSS_SP3_MERGE_H

//Merges consecutive daily SP3 files into one text file that Sp3Reader can
//read as a single span, so 10-point interpolation near a day boundary has
//samples on both sides. Data only: parse the text, take the union of the
//epochs and satellites, sort, write a well-formed SP3 (take the header's
//first file, fix the epoch count, keep the original per-epoch position and
//clock values verbatim - no arithmetic on the data).
//
//The earliest file supplies the header and wins at an epoch two files share
//(the boundary epoch a merged day may repeat). Refuses (with err) when the
//files' epoch spacing differs, or when the epochs are not nearly contiguous
//(a gap of more than 1.5 spacings): a merge must not silently bridge gaps.
//Writes only out_path.

#include <string>
#include <vector>

namespace gnss {

bool sp3_merge_days(const std::vector<std::string> &paths,const std::string &out_path,std::string &err);

}

#endif
