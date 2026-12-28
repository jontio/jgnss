#ifndef GNSS_FETCH_H
#define GNSS_FETCH_H

//One download, for everything the programme fetches by itself: the PPP
//products and their folders' listings, the antenna file, the grids, the
//receiver's bias file. It runs the system's curl (curl_command).
//
//  - The answer tells a file that isn't there from a server that can't be
//    reached, so a caller never waits for the first or gives up a set for
//    the second.
//  - 20 s to connect and log in, 25 s without data, then it gives up.
//  - A server that can't be reached isn't asked again for ten minutes: it
//    costs one wait, not one for each file.

#include <functional>
#include <string>
#include <vector>

namespace gnss {

enum class FetchEnd
{
    Ok,
    NotThere,      //the server answered: it has no such file
    Unreachable,   //no answer, refused, too many users, a server error, cut off
    Local          //this computer's own trouble: curl won't run, the disk is full
};

struct FetchOptions
{
    bool list=false;           //a folder's listing (FTP names, or the web page)
    bool head=false;           //only ask whether it's there (HTTP): nothing is kept
    int max_s=900;             //the whole transfer's limit
    long long max_bytes=0;     //0: kDownloadMaxBytes, or kListingMaxBytes for a listing
};

typedef std::function<void(const std::string&)> FetchLog;

//(url into the file out, which is removed first. The log gets one line the
//first time a server can't be reached, saying why. reason, when not null,
//gets it in words every time: "timed out", "error 503")
FetchEnd fetch_url(const std::string &url,const std::string &out,const FetchOptions &o,
                   const FetchLog &log,std::string *reason=nullptr);

//("ftp://user:pw@igs.ign.fr/pub/x" -> "igs.ign.fr")
std::string fetch_host(const std::string &url);
//(url's server couldn't be reached in the last ten minutes)
bool fetch_skipped(const std::string &url);
//(ask every server again: a new round, new sources, the user's Process)
void fetch_forget_servers();
//(the servers not to ask kept in a file as well, so a look at the next day,
//another process, doesn't wait for the same dead server. Empty: not kept)
void fetch_keep_servers(const std::string &file);
//(nothing is started later than this many seconds from now, and nothing
//started runs past it. 0: no limit)
void fetch_set_deadline(int seconds);
//(curl's exit code and the server's last answer, judged; and in words)
FetchEnd fetch_judge(int curl_exit,int response);
std::string fetch_reason(int curl_exit,int response);
//("a", "a and b", "a, b and c")
std::string fetch_join(const std::vector<std::string> &names);

}

#endif
