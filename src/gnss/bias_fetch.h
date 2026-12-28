#ifndef GNSS_BIAS_FETCH_H
#define GNSS_BIAS_FETCH_H

//The satellites' code delays between their signals (SignalBiases), fetched by
//the receiver itself: a cached CAS Bias-SINEX file in the state directory if
//it is at most two weeks old, else the newest CAS daily file downloaded in
//the background (day-2 back to day-21, the built-in BIAS sources). The epochs
//never wait on it: the receiver takes the biases at an epoch boundary.
//--no-bias-download keeps it to the cache. gunzip needs zlib (GNSS_HAVE_ZLIB;
//the build has it where zlib's headers and library are there, as MSYS2's and
//Linux's are).

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "signal_biases.h"

namespace gnss {

//(unix time, s, to the UTC day number; and the day number to a year and day
//of year, and back)
long long bias_day_from_time(long long unix_s);
void bias_year_doy(long long day,int &year,int &doy);
long long bias_day_of(int year,int doy);

//The newest CAS Bias-SINEX file in dir whose name dates it
//(CAS0OPSRAP_YYYYDDD0000_01D_01D_DCB.BIA), no older than max_age_days at
//now_s: true and its path, year, day of year and age in days. (A .gz isn't
//one: it is gunzipped and removed after a download, and a leftover is no use.)
bool bias_cache_find(const std::string &dir,long long now_s,int max_age_days,
                     std::string &path,int &year,int &doy,long &age_days);

//(what a download or an unpacked file may take: a product or a static
//file (the largest, LINZ's model and geoid zips and the GPT3 grid, are
//tens of MB) at most 2 GB as fetched and 4 GB unpacked; the receiver's CAS
//bias file (a few MB) 100 MB. And never the disk's last 512 MB: a file
//that would take it isn't fetched or unpacked whole)
const long long kDownloadMaxBytes=2000000000LL;
const long long kInflateMaxBytes=4000000000LL;
const long long kBiasFileMaxBytes=100000000LL;
const long long kListingMaxBytes=50000000LL;   //(a folder's listing)
const long long kKeepFreeBytes=512LL*1024*1024;
//(the most a file written at path may be: cap, or less if the disk has
//less room than that beyond kKeepFreeBytes; 0 for none)
long long download_room(const std::string &path,long long cap);
//(curl's --max-filesize for a download to out_path: download_room's, as
//text, at least 1 (curl's 0 is no limit))
std::string curl_max_filesize(const std::string &out_path,long long cap);

//gunzip a .gz with zlib (false if this build hasn't zlib). No more than
//max_bytes unpacked, nor more than leaves the disk kKeepFreeBytes: past
//that the output is removed and err says so (a decompression bomb)
bool bias_gunzip(const std::string &gz_path,const std::string &out_path,std::string &err,
                 long long max_bytes=kInflateMaxBytes);

//download and gunzip the newest CAS daily file that answers (day-2 back to
//day-21) into dir: saved is its .BIA path. log gets a line per day that
//didn't answer.
bool bias_download(const std::string &dir,long long now_s,std::string &saved,std::string &err,
                   const std::function<void(const std::string&)> &log,
                   const std::atomic<bool> *stop=nullptr);

//(the curl every download runs: GNSS_CURL when set (a test's stub, or the
//user's own curl), else the system's: on Windows System32's curl.exe by its
//full path (never one in the current folder or the program's), elsewhere
//curl on the PATH)
std::string curl_command();

//(run a program with its arguments, no shell: POSIX's posix_spawnp; on
//Windows CreateProcess with the command line quoted the Windows way, and no
//console window (the receiver has none). Returns the program's own exit code
//(curl's 78, 28), -1 if it couldn't be started)
int bias_run(const std::vector<std::string> &args);
//(where the bias file is downloaded from: a URL or local path template with
//{yyyy} (the year) and {file} (the file name, .gz included). Empty, as it
//starts: the built-in sources' BIAS rules, in order)
void bias_set_url_template(const std::string &tmpl);
std::string bias_url_template();

//(as bias_run, and the child's standard output in out when it isn't null:
//curl's -w sends the response code there, which tells a busy FTP server
//(421) from a missing file (550). false (with rc -1) only if it can't run)
bool bias_run_capture(const std::vector<std::string> &args,std::string &out,int &rc);
//(the command line CreateProcess gets from an argv: a space or a quote in an
//argument survives; POSIX needs none of it)
std::string bias_windows_command_line(const std::vector<std::string> &args);

//The fetch in the background: start() and the receiver carries on; take()
//hands the biases over once at an epoch boundary, take_message() what the
//fetch has said. A fresh cached file is loaded at once; a download, only
//when allowed.
class BiasFetcher
{
public:
    ~BiasFetcher();
    void start(const std::string &state_dir,long long now_s,bool allow_download);
    std::shared_ptr<SignalBiases> take();
    std::string take_message();
    bool running() const;
private:
    void run(std::string dir,long long now_s,bool allow_download);
    void post_message(const std::string &s);
    mutable std::mutex mutex_;
    std::shared_ptr<SignalBiases> ready_;
    std::string messages_;
    bool message_pending_=false;
    std::thread thread_;
    bool running_=false;
    std::atomic<bool> stop_{false};
};

}
#endif
