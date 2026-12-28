#ifndef GNSS_PRODUCT_CHECK_H
#define GNSS_PRODUCT_CHECK_H

//What goes into the products' cache, and who may change it (the PPP
//review's finding 1: a cut, corrupt or non-gzip download, an HTML login
//page among them, was cached under its final name and trusted for good, and
//a partial final orbit file then had the clean-up delete the good rapid and
//near-real-time files).
//
//Every file the cache takes (a download, a local source's copy, a
//pre-fetched .gz) is unpacked or copied to a .part name, read whole by its
//own reader and its span checked against the one its IGS long name says;
//only then is it renamed into place. A cached file found not to read is set
//aside as NAME.bad (never deleted unseen) and fetched again, and the run says
//so in plain words. ProductCacheLock keeps two gnss_ppp runs (the GUI's
//automatic re-processing and a run started by hand, or two GUIs) out of one
//cache at a time.

#include <functional>
#include <string>

namespace gnss {

//(gunzip GZ into OUT, strictly: a file that isn't gzip at all (an HTML page
//or a soft 404 saved under the .gz name, which zlib would otherwise copy
//through as it is), one cut short (a mirror still uploading it, a cut
//transfer, a kill: the gzip trailer missing), a corrupt one, an empty one
//and one that unpacks to more than max_bytes (a gzip bomb from a bad
//mirror) are refused, and OUT is removed. why says which, in plain words)
bool product_gunzip(const std::string &gz,const std::string &out,std::string &why,
                    unsigned long long max_bytes=4000000000ULL);

//(PATH, a file of kind KIND (SP3, CLK, ERP, BIA, GIM, ATX, GPT3, DEFMODEL,
//GEOID, GRID), read whole by its own reader: true when it is what it says it is.
//NAME is the IGS long name it is kept under (empty for the static files):
//for the orbits and clocks the file's last epoch must reach the span the
//name says (_01D_ a day, _02D_ two, from the name's YYYYDDDhhmm start) less
//two of its samples, so a file cut short (the first megabytes of a 114 MB
//clock file, which a kill once left under the full name) isn't taken for
//the day. The ultra-rapid clocks, whose span isn't documented, need half of
//it. why says what's wrong in plain words (an HTML page is called one))
bool product_check_file(const std::string &kind,const std::string &path,const std::string &name,
                        std::string &why);

//(a damaged cached file set aside as PATH.bad (an older .bad of that name is
//replaced), so it is neither used again nor deleted unseen; moved is where
//it went. When it can't be renamed it is removed, and false)
bool product_set_aside(const std::string &path,std::string &moved,std::string &err);

//(the cache's lock, CACHE/.gnss_ppp.lock, held for a gnss_ppp run's use of
//the cache. An operating-system lock (flock; LockFileEx on Windows), so a
//run that is killed releases it, and not inherited by the curl it runs.
//lock() waits up to wait_s seconds (-1: for ever) for another run to finish,
//saying once through log that it waits, and is false with err when the time
//runs out; try_lock() doesn't wait)
class ProductCacheLock
{
public:
    ProductCacheLock()=default;
    ~ProductCacheLock();
    ProductCacheLock(const ProductCacheLock&)=delete;
    ProductCacheLock &operator=(const ProductCacheLock&)=delete;
    bool try_lock(const std::string &cache,std::string &err);
    bool lock(const std::string &cache,int wait_s,std::string &err,
              const std::function<void(const std::string&)> &log);
    void unlock();
    bool held() const;
    //(the lock file's path for a cache)
    static std::string path_for(const std::string &cache);
private:
#ifdef _WIN32
    void *handle_=nullptr;
#else
    int fd_=-1;
#endif
};

}

#endif
