#ifndef GNSS_PRODUCTS_H
#define GNSS_PRODUCTS_H

//PPP's product files: their IGS long names, the mirrors that carry them
//(sources.h), downloading (fetch.h) and unpacking (zlib). A day's files live in
//cache/YYYY/DDD.
//
//The near-real-time tiers (names and paths verified against the live
//mirrors on 2026-12-06, GPS week 2447; day 2026 339 = 12-05, 340 = 12-06):
//  IgsRapid       IGS0OPSRAP: a 15-minute SP3, 5-minute CLK and a daily ERP.
//                 Day 338 (12-04) was on BKG and SOPAC 12-05 17:00 UTC and
//                 on Wuhan 18:11: about 17-18 h after the day ended.
//  IgsUltraRapid  IGS0OPSULT: a 48 h 15-minute SP3, a 2-day ERP and a SUM,
//                 run at 00, 06, 12, 18 UTC and out ~27-30 h after its start
//                 (339 0000 was on BKG 12-06 02:59 and Wuhan 04:42; 339 0600
//                 on BKG 09:02; 338 1200 on Wuhan 12-05 18:11, 30 h). The
//                 combined product has NO clock file: BKG, SOPAC and Wuhan
//                 all answer 404 for _02D_05M_CLK.CLK and _02D_30S_CLK.CLK.
//                 Its SP3 carries 15-minute clocks.
//                 The CLK kind here is GRG0OPSULT's 5-minute clock, the one
//                 ultra-rapid clock the mirrors carry (48 h, multi-GNSS
//                 C/E/G, same 6-hourly cadence; verified 338 1800 on SOPAC
//                 and 339 0000 in Wuhan's listing). GRG0OPSULT's own
//                 5-minute SP3 is a self-consistent alternative a caller can
//                 fetch by naming it.
//  WumUltra       WUM0MGXNRT: Wuhan's hourly near-real-time product (there
//                 is no WUM0MGXULT): a 48 h 5-minute SP3, 5-minute and 30 s
//                 clocks, a 2-day ERP and a 1-day OSB. Run T is out at
//                 ~T+25 h (339 0700 at 12-06 08:10; 339 0800 at 09:30). Its
//                 file-name HHMM is the run's start (minutes are 00 in every
//                 run seen), so a run that starts by the requested day's
//                 00:00 has a 48 h span covering the whole day. For a day
//                 that is today or yesterday, product_fetch lists Wuhan's
//                 mgex week directory (and the week before) and takes the
//                 newest such run before its fixed fallbacks.
//  WumRapid       WUM0MGXRAP: a daily 5-minute SP3, 30 s clock, OSB and ERP,
//                 about 3 days behind (335 was out 12-04 20:16). It lives in
//                 Wuhan's /pub/gps/products/WWWW/, not in mgex/WWWW (which
//                 carries WUM0MGXFIN and WUM0MGXNRT only; verified weeks
//                 2446 and 2447), and on SOPAC.
//  GfzRapid       GFZ0MGXRAP: GFZ's daily multi-GNSS rapid (GPS, GLONASS,
//                 Galileo, BeiDou-2 and -3, QZSS), the same names' tails as
//                 WUM's rapid: a 5-minute SP3, 30 s clock, OSB and ERP. Out
//                 about 15:00-15:30 UTC the day after the day (day 343 on
//                 SOPAC 2026-12-10 15:28 UTC; 326-343 all 15:03-15:28), a
//                 day or two before WUM's rapid; on SOPAC's HTTPS and IGN's
//                 and GSSC's FTP (checked 2026-12-11). Its OSB file carries
//                 only the clocks' own signals (GPS C1W/C2W, L1W/L2W;
//                 Galileo C1C/C5Q, L1C/L5Q; BeiDou-3 C1X/C5X, L1X/L5X, whose
//                 ionosphere-free combination is zero: its BeiDou clocks are
//                 B1C/B2a's). GFZ publishes no multi-GNSS final (its GFZ0OPSFIN
//                 is GPS, GLONASS and Galileo with no biases) and no
//                 multi-GNSS near-real-time set (GFZ0OPSULT: GPS, GLONASS and
//                 Galileo orbits, no clock file, no biases).
//
//A run at T of a 48 h ultra-rapid product covers [T, T+48 h] and is out at
//~T+25 h (WUM) or ~T+27-30 h (IGS); so the day's own 00:00 run observes the
//whole day but is out the next day, while the previous day's 12:00 run
//(out ~13:10-18:00 on the day) still covers the requested day to the next
//day 12:00, and the previous day's 06:00 run (out earlier) covers it to the
//next day 06:00. For WUM's NRT, product_fetch first lists the sources' week
//directories (SOPAC's HTTPS first, then IGN's when SOPAC's newest isn't the
//day's own 00:00 run) and takes the newest run that started by the requested day's
//00:00 (e.g. 339 08:00 for day 340 at 10:00 UTC), fresher than the fixed
//runs; those then follow as the fallback: the day's run, the previous day's
//12:00 and 06:00 runs, and the day-before's 12:00 run, which covers the
//requested day only to 12:00 on it (the truncation the SP3 and clock
//readers must tolerate, which they do).
//
//The app's intended --set names are "igs-rap" (IgsRapid), "igs-ult"
//(IgsUltraRapid), "wum-rap" (WumRapid), "wum-nrt" (WumUltra: Wuhan's
//WUM0MGXNRT near-real-time set), "gfz-rap" (GfzRapid), and "auto": pick a
//centre (IgsFinal or
//WumFinal) and call
//  product_choose(year,doy,cache,preferred,set,err,log)
//then fetch the day's kinds from the chosen set with product_fetch(set,...).

#include "fetch.h"

#include <functional>
#include <string>
#include <vector>

namespace gnss {

class Sources;

enum class ProductSet
{
    IgsFinal,      //IGS0OPSFIN: GPS, the combined final (its CLK, SP3, ERP);
                   //BIA is CODE's final OSB file, COD0OPSFIN (the IGS has none)
    WumFinal,      //WUM0MGXFIN: GPS, Galileo, BeiDou, QZSS; OSBs for the LC29H's signals
    WumRapid,      //WUM0MGXRAP: WUM's daily rapid, ~3 days behind
    CodFinal,      //COD0MGXFIN
    EsaFinal,      //ESA0OPSFIN (GIMs)
    IgsGim,        //IGS0OPSFIN's IONEX
    IgsRapid,      //IGS0OPSRAP: 15M SP3, 5M CLK, daily ERP, ~18 h after the day
    IgsUltraRapid, //IGS0OPSULT 48 h 15M SP3 and ERP; GRG0OPSULT 5M CLK
    WumUltra,      //WUM0MGXNRT: hourly 48 h 5M SP3, 5M/30S CLK, OSB, ERP
    GfzRapid       //GFZ0MGXRAP: GFZ's daily multi-GNSS rapid, ~1.6 days after the day's start
};

//(the km-scale name's fields: 2026 day 340 -> 2026, 340)
void day_of(int year,int doy,int &gps_week,int &weekday);
//(the day a GPS week and weekday are in)
void day_from_week(int week,int weekday,int &year,int &doy);

//(where a day's products are kept, and made)
std::string product_day_dir(const std::string &cache,int year,int doy);

//(the IGS long name of a product of a day: kind "SP3", "CLK", "BIA",
//"ERP", "GIM" (the .gz is added by the download). v3: the 15-minute SP3,
//otherwise WUM's 5-minute. The ultra sets name the 00:00 run; the extra
//hour and minute arguments name another run of the same day (the name's
//YYYYDDDhhmm start field), e.g. the previous day's 12:00 run that covers a
//day before its own 00:00 run is out. Non-ultra sets ignore them)
std::string product_name(ProductSet set,const char *kind,int year,int doy);
std::string product_name(ProductSet set,const char *kind,int year,int doy,int hour);
std::string product_name(ProductSet set,const char *kind,int year,int doy,int hour,int minute);

//(the URLs to try for that file, in order. The GPS week is taken from the
//name's own date, so a previous day's run goes to the week directory its
//file was published in)
std::vector<std::string> product_urls(ProductSet set,const std::string &name,int year,int doy);

//(fetch a day's file into the cache: true and its path when it's there
//(downloaded or already cached, uncompressed). Tries the mirrors in order,
//logs each that didn't answer. gunzip with zlib when the file ends .gz.
//Nothing reaches the file's name before it reads whole by its own reader
//(product_check.h): a download that is an HTML page, cut short, corrupt or
//not gzip is said and not kept, and the next source is tried; a cached file
//that doesn't read is set aside as NAME.bad and fetched again; with
//--cache-only a pre-fetched .gz is unpacked.
//For the ultra sets, tries the newest run that covers the day first (for
//WUM's NRT by listing Wuhan's mgex directory: the newest WUM0MGXNRT run
//that started by the day's 00:00, whose 48 h span covers the day), then
//the day's 00:00 run, the previous day's 12:00 and 06:00 runs, and the
//day-before's 12:00 run)
bool product_fetch(ProductSet set,int year,int doy,const char *kind,const std::string &cache,
                   std::string &path,std::string &err,const std::function<void(const std::string&)> &log,
                   bool *cached=nullptr,FetchEnd *how=nullptr);
//(the day's orbit file with the same set's files of the day before and
//after merged around it (sp3_merge_days), so the day's first and last hours
//are interpolated with samples on both sides. A daily file ends at its own
//last epoch (23:45 for the IGS finals' 15-minute file): the last quarter
//hour had no orbit and the last hour a one-sided window, which on 30 IGS
//days at two GeoNet stations rejected 1500-2200 observations a day and threw the
//last wet-delay knot metres out. The near-real-time sets' 48-hour runs span
//the day already and are left alone. The neighbours come from the cache or
//the sources like the day's own files, but a busy server isn't waited for
//and a missing one (tomorrow's final not out yet) is left out. path is the
//merged file, written into tmp_dir, or day_sp3 itself when nothing was
//merged (no neighbour, or the merge refused them: another spacing, a gap);
//neighbours the files merged in; note a line for the log saying which.
//True when a neighbour was merged in)
bool product_sp3_span(ProductSet set,int year,int doy,const std::string &cache,
                      const std::string &day_sp3,const std::string &tmp_dir,
                      std::string &path,std::vector<std::string> &neighbours,std::string &note,
                      const std::function<void(const std::string&)> &log);
//(how, when not null, says how the fetch ended (fetch.h). When a server
//couldn't be reached and none of the others had the file, the list is gone
//through again after 20, 40 and 60 seconds, for product_set_max_wait in all)
//(the Sources list the programme should use: the built-in defaults until set)
void product_set_sources(const Sources &s);
const Sources &product_get_sources();
//(fetch one of the static files (ATX, GPT3, DEFMODEL, GEOID) into dir by
//its kind's rules in the sources, the same busy handling; path is where it
//landed. A download or a local source's copy is kept only when it reads
//whole by its kind's own reader (product_check.h); a cached copy is used as
//it is, its reader being the caller's: product_static_damaged when it
//doesn't read)
bool product_fetch_static(const char *kind,const std::string &dir,const std::string &name,
                          std::string &path,std::string &err,
                          const std::function<void(const std::string&)> &log);
//(the cached static file found not to read (why says how): set aside as
//NAME.bad, the log says so plainly, and it is fetched again)
bool product_static_damaged(const char *kind,const std::string &dir,const std::string &name,
                            const std::string &why,std::string &path,std::string &err,
                            const std::function<void(const std::string&)> &log);
//(a static file fetched anew whatever the cache holds (a newer igs20.atx):
//into dir/new first, read whole, then put in place, the cached copy kept as
//keep_as (none when empty). false with err leaves the cached copy as it was)
bool product_refresh_static(const char *kind,const std::string &dir,const std::string &name,
                            const std::string &keep_as,std::string &path,std::string &err,
                            const std::function<void(const std::string&)> &log);
//(CAS's daily DCB file, CAS0OPSRAP_YYYYDDD0000_01D_01D_DCB.BIA: every
//satellite's delays between its signals (GPS C1C-C1W and C1C-C5Q, BeiDou
//C2I-C6I and C1X-C6I...), which complete a set's OSB file that has its
//clocks' own signals alone (CODE's final, GFZ's rapid:
//SignalBiases::complete_from). Its delays change by a tenth of a ns or so in
//a month, and CAS publishes a day's about four or five days after it. The
//newest of the day or up to fresh_days before it is taken: from the cache
//(CACHE/YYYY/DDD), else the newest at the BIAS sources; and when they can't
//be reached, a cached one up to kDcbOldestDays old. gnss_ppp check asks for
//a fresher one than a run does, so a run seldom depends on those servers)
const int kDcbOldestDays=60;
std::string product_dcb_name(int year,int doy);
bool product_fetch_dcb(int year,int doy,const std::string &cache,std::string &path,std::string &err,
                       const std::function<void(const std::string&)> &log,int fresh_days=21);
bool product_cached_dcb(int year,int doy,const std::string &cache,int max_age_days,std::string &path,int &age_days,
                        const std::function<void(const std::string&)> &log);
//(a product set's tag, as sources.conf and --set spell it: wum-fin, ...)
const char *product_set_tag(ProductSet set);
//(no downloads at all: every fetch looks only in the cache, and product_fetch
//returns false where it would have downloaded. The tab's "Use only the
//cache" tick and --cache-only)
void product_set_cache_only(bool on);
bool product_get_cache_only();
//(the seconds between rounds when servers couldn't be reached, 20, 40, 60;
//tests mustn't sleep)
void product_set_retry_delays(const std::vector<int> &delays);
//(the longest a fetch goes on trying, in seconds: 150; 0: one round only,
//for gnss_ppp check, and wherever another set can be taken instead)
void product_set_max_wait(int seconds);
int product_get_max_wait();

//(the sets to try for a centre, best first: IGS final, rapid, ultra; else
//the automatic choice: CODE final, Wuhan final, GFZ rapid, Wuhan rapid,
//Wuhan near-real-time. COD, ESA, GFZ's rapid asked for alone and the GIM
//have one set)
std::vector<ProductSet> product_tiers(ProductSet preferred);

//(the best tier of preferred's centre whose marker file a day has (the ERP;
//the GIM for IgsGim), fetched into the cache when it isn't there and
//allow_download is true. The caller then fetches its own kinds with
//product_fetch. allow_download=false looks for the tiers' markers in the
//cache only: what gnss_ppp check --cache-only reports (the markers an
//earlier check fetched), and the tests' proof of the tier order without the
//network. With downloads allowed but product_set_cache_only(true)
//(--cache-only runs), a tier is chosen only when the cache holds it whole
//(its SP3, CLK and ERP), so a marker the hourly check fetched alone never
//chooses a tier whose orbits and clocks aren't there. run, when not null,
//receives the chosen marker file's name (the ERP's, e.g.
//WUM0MGXNRT_20263391400_02D_01D_ERP.ERP, which names the run), or empty
//when no tier was found.
//
//Before fetching anything the best tier the cache holds whole is found (a
//marker alone doesn't count), and when the chosen tier is better the log
//gets the plain sentence "rapid now out: downloaded (replaces
//near-real-time)" (final over rapid: "final now out: downloaded (replaces
//rapid)"; over the near-real-time set "replaces near-real-time"). upgraded,
//when not null, then receives the replaced set's tag (e.g. "wum-nrt"), for
//the app's tier step. For a set of runs (WUM's near-real-time, IGS's
//ultra-rapid) a newer run than the whole one cached is an upgrade too:
//upgraded is then the set's own tag, and WUM's fetch says "a newer
//near-real-time run (5 Dec 19:00) downloaded" when its first file arrives.
//Empty when the run is no upgrade)
bool product_choose(int year,int doy,const std::string &cache,ProductSet preferred,
                    ProductSet &set,std::string &err,const std::function<void(const std::string&)> &log,
                    bool allow_download=true,std::string *run=nullptr,
                    std::string *upgraded=nullptr);

//(product_choose's whole answer. With downloads allowed a daily tier is
//taken only when it can be out and is out whole:
//  - before its earliest plausible publication (product_earliest_utc: a
//    final 7 days after the day, Wuhan's rapid 2, IGS's rapid 1.5) no
//    server is asked (none waited for when busy) unless the cache holds its
//    marker; the log says "WUM rapid not out yet (due about 9 Dec)" and
//    not_out and due name it, for the run's tier step;
//  - a set whose servers can't be reached is passed over for the next at
//    once (unreachable names the best such one, unreachable_why its
//    servers): never waited for, as another set does now and the better one
//    is taken later;
//  - with its marker in hand, its sources are asked for the rest (the one
//    the marker came from first, then the others in order, until each kind
//    is seen: a mirror days behind doesn't hide a set another has whole):
//    its orbits, clocks and (Wuhan's and CODE's own) code biases
//    not all there yet, the tier is "not complete yet", a marker fetched
//    for it is removed again, the day's cache notes which kinds and when,
//    and the next tier is taken (not_out names it, incomplete true, missing
//    and checked say what and when); sources that don't answer leave the
//    tier chosen, and the run steps down itself if its orbits or clocks
//    fail.
//Without downloads (allow_download false: the GUI's look between its
//network looks) a tier counts when the cache holds it whole, or holds its
//marker and no note of it being incomplete: the note's tier is "not
//complete yet" as the network look found it.
//not_out is the better tier closest to the one chosen; of better tiers
//not out yet, the one due first (GFZ's rapid before Wuhan's). SKIP lists tiers
//the caller has found it can't have whole: they are passed over)
struct ProductChoice
{
    ProductSet set=ProductSet::WumFinal;
    std::string run;           //(the chosen marker's file name)
    std::string upgraded;      //(the replaced set's tag, as product_choose's)
    std::string not_out;       //(the closest better tier not out yet (or not complete yet): its tag)
    std::string due;           //(its usual publication day, YYYY-MM-DD; empty when it is incomplete)
    bool incomplete=false;     //(not_out's marker is out but not all of the rest of its set)
    std::string missing;       //(then the kinds not out yet, by commas: "CLK", "SP3,CLK,BIA")
    long long checked=0;       //(and when a look found that, UTC seconds since 1970)
    std::string unreachable;     //(the best better tier whose servers couldn't be reached: its tag)
    std::string unreachable_why; //("couldn't reach igs.ign.fr and igs.gnsswhu.cn")
};
bool product_choose_best(int year,int doy,const std::string &cache,ProductSet preferred,
                         const std::vector<ProductSet> &skip,ProductChoice &choice,std::string &err,
                         const std::function<void(const std::string&)> &log,bool allow_download=true);
//(a daily set the caller found it can't have whole after all: KINDS ("CLK",
//"SP3") failed to arrive though its folders were taken to hold them. Noted
//in the day's cache as a look's listing notes it, so a look without
//downloads doesn't count its marker, and SKIP's tier step says what)
void product_note_incomplete(ProductSet set,int year,int doy,const std::string &cache,
                             const std::string &kinds);
//(a daily set's earliest plausible publication and its usual one, in UTC
//seconds since 1970, from the documented and measured latencies, after the
//day's start: finals 7 and 14 days, Wuhan's rapid 2 and 3 days, IGS's
//rapid 36 and 41 hours (17 h after the day's end). 0 for the sets of runs
//and the GIM, which are out the same day)
long long product_earliest_utc(ProductSet set,int year,int doy);
long long product_due_utc(ProductSet set,int year,int doy);
//(the clock product_choose_best compares those with: the system's (0), or a
//test's)
void product_set_now(long long utc_seconds);

//(remove the products a better set supersedes, once that set is whole in
//the day's directory: its SP3, CLK and ERP all there and each read whole by
//its own reader, the orbits and clocks to the end of their span (a partial
//final orbit file once had the rapid and near-real-time files deleted):
//  CodFinal, WumFinal  WUM0MGXRAP_*, GFZ0MGXRAP_* and WUM0MGXNRT_*
//  WumRapid       WUM0MGXNRT_*
//  GfzRapid       WUM0MGXNRT_*
//  WumUltra       the day's older WUM0MGXNRT_* runs
//  IgsFinal       IGS0OPSRAP_*, IGS0OPSULT_* and GRG0OPSULT_*
//  IgsRapid       IGS0OPSULT_* and GRG0OPSULT_*
//  IgsUltraRapid  the day's older IGS0OPSULT_* and GRG0OPSULT_* runs
//For a set of runs the run used is kept (run_stamp, its YYYYDDDhhmm start,
//names it; else the newest whole run), and so is any newer one (a marker
//the hourly check fetched): only older runs go. Other centres' files are
//never touched (an IGS final, GPS only, doesn't replace Wuhan's
//multi-GNSS sets), but for the automatic choice's own tiers: CODE's or
//Wuhan's final replaces GFZ's rapid, and that
//replaces Wuhan's near-real-time runs (Wuhan's rapid, a rapid set too,
//leaves it). ESA has no lower tier. Only regular files
//with those name prefixes in the day's directory (CACHE/YYYY/DDD) are
//touched: never the antenna file, the GPT3 grid or a RESULT. Each group
//removed is logged ("removed 4 superseded near-real-time files (older runs:
//5 Dec 14:00)"). Returns how many files were removed; err says why nothing
//was when the set isn't whole, or names a file that couldn't be removed.
//product_set_keep_superseded(true) (--keep-superseded) removes nothing)
int product_remove_superseded(ProductSet set,int year,int doy,const std::string &cache,
                              std::string &err,const std::function<void(const std::string&)> &log,
                              const std::string &run_stamp=std::string());
void product_set_keep_superseded(bool on);
bool product_get_keep_superseded();

//(a product file name's run stamp: the YYYYDDDhhmm field after its first
//underscore, e.g. 20263391400 from WUM0MGXNRT_20263391400_02D_05M_ORB.SP3;
//empty when the name has no such field)
std::string product_run_stamp(const std::string &path);

//(a set tag's tier, for which of two results is the better: 3 a final
//(wum-fin, igs-fin, cod-fin, esa-fin), 2 a rapid set (wum-rap, gfz-rap,
//igs-rap), 1 near-real-time
//(wum-nrt, igs-ult), 0 anything else)
int product_set_rank(const std::string &tag);

//(store a day's result JSON in OUT, the best one as the day's
//RESULT_YYYYDDD.json and every other one beside it under its set and run,
//RESULT_YYYYDDD_<set>_<run>.json (e.g. RESULT_2026340_wum-nrt_20263391400.json;
//one whose file doesn't say its set or run as RESULT_YYYYDDD_older_<n>.json).
//The better result is a whole one before a degraded one (its "degraded"
//list not empty: made without the antenna file or the GPT3 grid), then the
//higher tier (product_set_rank), then the newer
//run (run_stamp, the YYYYDDDhhmm of its orbits); the same set and run is the
//day processed again (other settings) and replaces the day's. So a rapid
//result replaces this morning's near-real-time one, which is kept beside
//it, and a near-real-time run made after a rapid one (an explicit --set) is
//kept beside the rapid one rather than replacing it. The new file is
//written whole and the earlier one copied to its own name before the new
//one takes the day's, so a failure leaves the day's result as it was.
//stored is the file written; archived the earlier
//result's new name when it was moved (empty otherwise); false with err when
//nothing could be written)
bool product_store_result(const std::string &out_dir,int year,int doy,const std::string &json,
                          const std::string &set_tag,const std::string &run_stamp,
                          std::string &stored,std::string &archived,std::string &err);

}

#endif
