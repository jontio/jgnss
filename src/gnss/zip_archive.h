#ifndef GNSS_ZIP_ARCHIVE_H
#define GNSS_ZIP_ARCHIVE_H

//A small reader for zip files: LINZ's deformation model and geoid come as
//zips, and an .xlsx inside one is a zip too. The whole file is held in
//memory and its members are read by name: stored (method 0) or deflated
//(method 8, raw inflate through zlib), each checked against its CRC-32 and
//its stated size. Downloads are untrusted, so every offset is bounds
//checked and a member's size is capped. No ZIP64, no encryption, no
//multi-disk archives (none of LINZ's files need them). Without zlib only
//stored members can be read

#include <string>
#include <vector>

namespace gnss {

class ZipArchive
{
public:
    //(the zip's bytes from a file, or already in memory; false and err if
    //it isn't a zip this reader can read)
    bool open_file(const std::string &path,std::string &err);
    bool open_memory(const std::string &bytes,std::string &err);
    //(the members' names as the archive has them, folders ("name/") left out)
    std::vector<std::string> names() const;
    bool has(const std::string &name) const;
    //(a member's uncompressed size, -1 if there is no such member)
    long long size_of(const std::string &name) const;
    //(a member's bytes; false and err if it's missing, damaged or too big)
    bool read(const std::string &name,std::string &out,std::string &err) const;
    //(the largest member a read accepts: 512 MB)
    static constexpr unsigned long long max_member=512ull<<20;
private:
    struct Entry
    {
        std::string name;
        unsigned method=0,flags=0;
        unsigned long crc=0;
        unsigned long long csize=0,usize=0,offset=0;
    };
    bool parse(std::string &err);
    std::string bytes_;
    std::vector<Entry> entries_;
};

//(the standard CRC-32 of zip and gzip)
unsigned long zip_crc32(const void *data,size_t n,unsigned long crc=0);

}

#endif
