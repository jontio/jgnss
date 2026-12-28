#ifndef GNSS_PPP_FINGERPRINT_H
#define GNSS_PPP_FINGERPRINT_H

//A PPP result's inputs, so a day is solved again only when something it was
//made from has changed (the user, 9 Dec 2026: Process "still reads the
//entire day and calculates the solution again" when nothing has). gnss_ppp
//run writes them into each RESULT as "fingerprint": every file it reads
//(the observations, the orbits with their neighbouring days', the clocks,
//the ERP, the code biases, the antenna file, the GPT3 grid, LINZ's
//deformation model and geoid), each by its name, size and content hash
//(XXH64: a near-real-time file can be replaced under the same name), the
//program's own source commit (ppp_program_identity), and every option
//that changes the solution. A run whose inputs are those of a result
//already there keeps that result and doesn't read the day or solve
//(gnss_ppp run --force solves anyway).
//
//The list is kept beside the hash, readable, so what changed can be said:
//"the observations have grown since the result of 8 Dec 2026 21:04 UTC",
//"a newer run: ...".

#include <cstdint>
#include <string>
#include <vector>

namespace gnss {

//(XXH64, Yann Collet's 64-bit hash (xxhash.com's specification), written
//here from the specification: about 10 GB/s, so a day's files (the 61 MB
//antenna file the largest) hash in well under a second. Streamed: update()
//any number of times, then digest())
class Xxh64
{
public:
    explicit Xxh64(std::uint64_t seed=0);
    void update(const void *data,std::size_t len);
    std::uint64_t digest() const;
private:
    std::uint64_t v[4];
    std::uint64_t total=0;
    unsigned char buf[32];
    std::size_t used=0;
    std::uint64_t seed_;
};
std::uint64_t xxh64(const void *data,std::size_t len,std::uint64_t seed=0);
//(16 lower-case hex digits)
std::string hex64(std::uint64_t h);

//(this program in a fingerprint: its source, not its build, so the same
//commit rebuilt (every Windows package is a rebuild) is the same program:
//"git 98bdfba" (git describe, "-dirty" after it when the tree had changes,
//KIND "git"); without git, a source package's "version ..." (KIND
//"version"); with neither, the build's time and all (KIND "build time":
//nothing else tells two such builds apart))
std::string ppp_program_identity(std::string &kind);
//(a whole file's XXH64 and size; false with err when it can't be read)
bool xxh64_file(const std::string &path,std::uint64_t &hash,std::uint64_t &bytes,std::string &err);

//(one input: a file (what it is, its name without the folder, its size and
//hash; a file the run would read that isn't there has bytes -1), or a
//value (the program, an option: NAME and VALUE))
struct PppInput
{
    std::string what;       //("observations", "orbits", "clocks", ..., "gnss_ppp", "option")
    bool is_file=false;
    std::string file;       //(a file's name, no folder; empty when the run has none of that kind)
    long long bytes=-1;     //(its size; -1: not there)
    std::string xxh64;      //(its hash, 16 hex digits; empty when it isn't there)
    std::string name,value; //(a value's: the option's name and its value; the program's kind and identity)
    bool there() const {return is_file&&(bytes>=0);}
    bool operator==(const PppInput &o) const;
    bool operator!=(const PppInput &o) const {return !(*this==o);}
};

//(the kinds of input, as "what" says them)
namespace ppp_input {
constexpr const char *observations="observations";
constexpr const char *observations_piece="observations, an earlier piece of the day";
constexpr const char *orbits="orbits";
constexpr const char *orbits_neighbour="orbits, a neighbouring day's";
constexpr const char *clocks="clocks";
constexpr const char *erp="Earth rotation";
constexpr const char *biases="code biases";
constexpr const char *biases_dsb="code biases, the other signals' (CAS's delays)";
constexpr const char *antenna_file="antenna file";
constexpr const char *gpt3="troposphere grid";
constexpr const char *deformation_model="deformation model";
constexpr const char *geoid="geoid";
constexpr const char *datums="datums";
constexpr const char *build="gnss_ppp";
constexpr const char *option="option";
}

struct PppFingerprint
{
    int version=1;
    std::vector<PppInput> inputs;
    //(when the result was computed, UTC, "2026-12-08T21:04:33Z"; not hashed)
    std::string computed;
    //(the antenna file was behind the products when the result was made:
    //their antenna model newer, or satellites it has no entry for. gnss_ppp
    //looks for a newer one then (once a day), so such a result is kept only
    //once that look has been made again; not hashed)
    bool antenna_behind=false;
    //(the result has one: false for a RESULT from before 9 Dec 2026)
    bool present=false;

    //(a file: hashed now; one that isn't there (or an empty PATH: the run has
    //none of that kind) is listed as missing)
    void add_file(const std::string &what,const std::string &path);
    void add_value(const std::string &what,const std::string &name,const std::string &value);
    //(the hash of every input, in order: 16 hex digits)
    std::string hash() const;
    //(the "fingerprint" object, for the RESULT)
    std::string json() const;
    //(the inputs of WHAT, in order)
    std::vector<const PppInput*> of(const std::string &what) const;
};

//(the "fingerprint" object of a RESULT's JSON text; false (present false)
//when it has none, or it can't be read)
bool ppp_fingerprint_from_result(const std::string &json,PppFingerprint &fp);
//(the same inputs, every one; with DATUMS false LINZ's files (deformation
//model, geoid, datums) are left out of the comparison)
bool ppp_same_inputs(const PppFingerprint &a,const PppFingerprint &b,bool datums=true);
//(what changed from OLD to NOW, in a few words, the most telling first:
//"the observations have grown since the result of 8 Dec 2026 21:04 UTC
//(31.92 to 32.10 MB)", "a newer run: 7 Dec 2026 07:00 (was 06:00)", "the
//options: mask 10 to 15". WHEN is OLD's time as said ("8 Dec 2026 21:04
//UTC"); empty when nothing did)
std::string ppp_inputs_changed(const PppFingerprint &old,const PppFingerprint &now,const std::string &when);
//(a UTC time "2026-12-08T21:04:33Z" as "8 Dec 2026 21:04 UTC"; the text as
//it is when it isn't one)
std::string ppp_when_text(const std::string &iso_utc);
//(now, UTC, "2026-12-09T05:12:40Z")
std::string ppp_utc_now();
//(a file's modification time, UTC ISO as above; empty when it has none)
std::string ppp_file_time_utc(const std::string &path);

}

#endif
