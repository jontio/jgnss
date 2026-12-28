#ifndef GNSS_PPP_GUARD_H
#define GNSS_PPP_GUARD_H

//gnss_ppp run's guards around a day's adjustment:
//  - a near-real-time run's predicted part: a 48 h WUM0MGXNRT (or IGS/GRG
//    ultra-rapid) run is observed for its first 24 hours from its start (the
//    YYYYDDDhhmm of its files' names) and PREDICTED after. On day 340 (6 Dec
//    2026) the 339 14:00 run's Galileo clocks were 1.2-2.9 m off from 14:00
//    on (its 4.7 h of predicted clocks put the LC29H's day 108 mm east; a
//    run observing all of the data put it 8.6 mm), so the epochs after the
//    observed end are left out by default;
//  - a file with no GPS: the engine's receiver clock is GPS's (Galileo's,
//    BeiDou's and QZSS's are inter-system biases against it), so without
//    GPS its normal equations are singular ("not positive definite");
//  - a solution that can't be one: diverged (igs-rap on the same day went
//    to 1e19 m) or not finite.

#include "ppp.h"
#include "ppp_limits.h"
#include "products.h"

#include <string>
#include <vector>

namespace gnss {

//(the hours of a near-real-time run that are observed, from its start)
constexpr double ppp_nrt_observed_hours=24.0;

//(the GPS time, week*604800+tow seconds, until which a set of runs'
//products are observed: the earlier of the orbit file's and the clock
//file's run start (their names' YYYYDDDhhmm) plus 24 hours. False for the
//daily sets (finals and rapids), observed whole, and for a name with no run
//stamp)
bool ppp_products_observed_until(ProductSet set,const std::string &sp3_path,const std::string &clk_path,
                                 double &gps_seconds);

//(what the cut at a run's observed end leaves out of a day's epochs)
struct PppCut
{
    long kept=0,left_out=0;          //(epochs)
    double data_first=0,data_last=0; //(the data's first and last epochs before the cut, GPS s)
    double hours_kept=0;             //(from the first epoch to the last kept one)
    double hours_left_out=0;         //(from the observed end, or the first epoch after it, to the data's last)
    bool more_than_half=false;       //(more epochs left out than kept)
};
//(the account of the epochs after UNTIL (GPS s); with REMOVE they are taken
//out of EPOCHS, else EPOCHS is left as it is (--allow-predicted's account of
//the hours on predicted products))
PppCut ppp_cut_after(std::vector<PppEpoch> &epochs,double until,bool remove);

//(a near-real-time run's window: the epochs up to OBSERVED_UNTIL (GPS s)
//are on its observed products, those up to WINDOW_H hours after it on its
//predicted part, kept; later ones are left out. WINDOW_H < 0 is no limit
//(--allow-predicted), 0 the cut at the observed end)
struct PppNrtWindow
{
    double window_h=0;           //(as asked; < 0 no limit)
    double until=0;              //(the last epoch kept may be at this GPS s; no limit: the data's last)
    PppCut cut;                  //(the cut at UNTIL: what it keeps and leaves out)
    double hours_observed=0;     //(the data's first epoch to the last kept one at or before the observed end)
    double hours_predicted=0;    //(kept past the observed end: from it (or the first epoch past it, when
                                 //the data doesn't reach it) to the last kept epoch)
    double past_end_h=0;         //(how far past the observed end the last kept epoch is; 0 when none is)
    bool all_predicted=false;    //(every kept epoch is past the observed end)
    //(the predicted hours' share of the session kept (hours_kept), and
    //whether it is more than ppp_predicted_share_less_sure: "less sure")
    double predicted_share=0;
    bool less_sure=false;
};
//(with REMOVE the epochs past the window are taken out of EPOCHS, as
//ppp_cut_after does, else only counted)
PppNrtWindow ppp_nrt_window(std::vector<PppEpoch> &epochs,double observed_until,double window_h,bool remove);
//(whether what the window keeps is enough to run: ppp_min_hours
//(ppp_limits.h) or more of data. When it isn't, DATA_SHORT says the data
//itself is shorter than that (no newer run would help); else
//NEWER_RUN_FROM (GPS s, on the hour) is the start of the first run that
//observes all of the data, its start + 24 h at or past the data's last epoch)
bool ppp_window_enough(const PppNrtWindow &w,bool &data_short,double &newer_run_from);
//(every phase arc with epochs both at or before T_BREAK (GPS s, a run's
//observed end) and after it goes on after it as a new arc with its own
//ambiguity: a run's predicted clocks STEP at its observed end, by up to
//about 1 ns a satellite, rather than drift, and a float ambiguity absorbs
//the step only when no arc spans it (8 Dec 2026, about 1,600 runs at two
//GeoNet stations: with the break 3 h observed + 1 h predicted moved a median
//1.1 cm, worst 2.8 cm; without it 0.5 h predicted moved up to 17.5 cm).
//Arcs begun after T_BREAK, and observations with no arc, are left as they
//are. Pieces shorter than MIN_ARC_SECONDS go, as ppp_read_day's arcs do,
//epochs left empty with them (a receiver restart's flag moving to the next
//kept epoch). Returns the arcs broken)
int ppp_break_arcs_at(std::vector<PppEpoch> &epochs,double t_break,double min_arc_seconds);

//(whether any epoch has a GPS satellite (QZSS doesn't count: its clock is
//an inter-system bias against GPS's))
bool ppp_has_gps(const std::vector<PppEpoch> &epochs);

//(the farthest a day's solution may be from the codes' own position: a
//median of up to 40 single-epoch ionosphere-free code fixes on the same
//products is good to a few metres (an LC29H's multipath included), so a
//converged PPP solution is within metres of it; 100 m is 10-30 times that
//and far short of a diverged adjustment's (1e19 m). Its 1-sigma must be
//under the same: more says the adjustment didn't determine the position.
//With no codes' position (too few epochs of four satellites), the a priori
//start is the reference, a RINEX header's often rough, so 10 km)
constexpr double ppp_max_from_codes_m=100.0;
constexpr double ppp_max_from_header_m=10000.0;
//(true when XYZ (m, ECEF) and SIGMA (its x, y, z 1-sigmas, m) are finite,
//each sigma under BOUND and XYZ within BOUND of REF (REF_NAME says what it
//is, "the codes' position"); else false and WHY says which, in a sentence)
bool ppp_solution_sane(const double xyz[3],const double sigma[3],const double ref[3],double bound,
                       const char *ref_name,std::string &why);

}

#endif
