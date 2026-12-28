#ifndef GNSS_PPP_AR_H
#define GNSS_PPP_AR_H

//PPP's ambiguity resolution (design "PPP AR" sections 2 and 3): with the
//products' code and phase OSBs taken off each band (Bias-SINEX), and each
//band's satellite antenna offset, an arc's ionosphere-free ambiguity is
//
//  B_IF = lambda_NL*N1 + beta*lambda2*N_WL + b_r      (N_WL = N1 - N2)
//
//where b_r, the receiver's own phase bias, is common to a system's
//satellites and cancels in a difference between two of them. ppp_batch
//(ppp.h) does the work when PppOpts::ar.on is set:
//
//  1. Wide lanes: each arc's Melbourne-Wubbena mean above the fixing mask,
//     its sigma from the epochs' autocorrelation (n_eff = n/(1+2 sum rho)),
//     the receiver's fractional wide-lane bias per group of satellites (a
//     system and its satellite block, from the ANTEX type) as the weighted
//     circular mean of the arcs' fractions, then N_WL = round(mean -
//     fraction), accepted when |deviation| <= 0.20 and sigma <= 0.15 cycles
//     (PRIDE PPP-AR's defaults).
//  2. Single differences between satellites of a group: a spanning tree,
//     each arc joined by its greatest overlap (at least 600 s above the
//     mask) to an arc already in, so the differences are independent.
//  3. Narrow lanes: the batch's float SD ambiguities less beta*lambda2 times
//     the SD wide lane, over lambda_NL, with their covariance from the
//     normal matrix's inverse times sigma0^2 times k, k = 1 + 2 sum rho of
//     the arcs' post-fit phase residuals (the batch weights epochs as if
//     independent). LAMBDA (rtk.h's lambda()), accepted when the ratio of
//     the second best to the best squared distance is at least 3 and
//     bootstrapping's success rate (lambda_success()) at least 0.999;
//     otherwise one SD is dropped (partial fixing) and the search repeats.
//  4. The fixed solution: the conditional update of the float, then the
//     batch again with the fixed SDs as pseudo-observations (0.1 mm), and
//     its checks (fixed - float within 3 sigma, sigma0 within 1.5 times the
//     float's, every fixed SD's mean post-fit residual within 0.25 narrow-
//     lane cycles, no post-fit step over 5 cm); a failed check drops the
//     worst SD and repeats, at most three times, else the float stands.
//
//The thresholds are the design's (PRIDE PPP-AR v3.2's defaults and the
//literature's), none fitted to a station or a device; every noise level is
//measured from the run's own data.

#include "types.h"

#include <cmath>
#include <string>
#include <vector>

namespace gnss {

struct PppArOpts
{
    bool on=false;
    double fix_mask=15.0;          //deg: the wide lanes' epochs and the SDs' overlap only above it (PRIDE's 15)
    double min_overlap=600.0;      //s: an SD's two arcs' common time above the mask (PRIDE's 600)
    double wl_dev=0.20;            //cycles: |MW mean - group fraction - N_WL| at most (PRIDE's 0.20)
    double wl_sigma=0.15;          //cycles: the arc mean's sigma at most (PRIDE's 0.15)
    double nl_sigma=0.15;          //narrow-lane cycles: an SD's float sigma at most to be searched (PRIDE's 0.15)
    //narrow-lane cycles: an SD's float (before any conditioning) within
    //this of its integer to be searched (PRIDE's narrow-lane decision,
    //0.15: design section 4's adopted list). Measured: without it
    //the conditional rounds fixed floats 0.2-0.24 cycles off at sigmas of
    //0.025, biases of the products, and moved the east 4 mm off NGL;
    //<=0 or >=0.5 none
    double nl_dev=0.15;
    double ratio=3.0;              //the second best's squared distance over the best's at least
    double success=0.999;          //bootstrapping's success rate at least
    //partial fixing: SDs dropped at most; <0 until min_keep remain in a
    //system (design 3.5.5's "at most all but 4 per system"; PRIDE's own
    //3 left full days float: a day has 70 or more SDs)
    int max_drop=-1;
    int min_keep=4;                //... and never below this many in a system (PRIDE's 4)
    //(which SD a failed ratio drops: false, the one furthest from its
    //integer in its own sigmas; true, the design's literal rule, the
    //largest conditional variance, for comparison)
    bool drop_by_variance=false;
    //(the narrow lanes' searches: after a set passes, the rest are
    //conditioned on it and searched again, each set with its own ratio and
    //success-rate tests; 1 is a single search)
    int max_rounds=10;
    bool group_by_block=true;      //wide-lane fractions and SDs per system and satellite block
    //cycles: a system's block groups whose wide-lane fractions agree
    //within this are joined, so their SDs share one tree (half the 0.20
    //tolerance, so a joined arc's deviation moves at most 0.05); 0 never
    double wl_merge=0.10;
    double restart_settle=300.0;   //s after a receiver restart whose codes are left out of MW
    double mw_outlier=4.0;         //an MW epoch beyond this many sd of its arc's mean is left out
    bool inflate=true;             //k from the post-fit phase residuals' autocorrelation (else 1)
    double constraint_sigma=1.0e-4;//m: the fixed SDs' pseudo-observations
    double max_step=0.05;          //m: a post-fit residual step this big is a missed slip
    double max_sd_residual=0.25;   //narrow-lane cycles: a fixed SD's mean post-fit residual at most
    double sigma0_ratio=1.5;       //the fixed sigma0 over the float's at most
    double fixed_float_sigmas=3.0; //|fixed - float| at most this many of the float's sigmas, E, N and U
    int max_rejections=3;          //SDs the checks may drop before the float is reported
    int max_splits=2;              //rounds of the float redone after splitting arcs at post-fit steps
    bool gps=true,galileo=true,beidou=true;
};

//(one system's counts: G 0, E 1, C 2)
struct PppArSystem
{
    int arcs=0;          //(its arcs in the float)
    int eligible=0;      //(with phase OSBs throughout, no half cycle, no restart, the time above the mask)
    int wl_fixed=0;      //(wide lanes fixed)
    int sd=0;            //(single differences in the trees)
    int candidates=0;    //(searched: the narrow lane's sigma small enough)
    int nl_fixed=0;      //(narrow lanes fixed in the solution)
    //(the bands, 1 and 2, whose phase OSBs the products lack for at least
    //half the system's arcs, and the bands' names: "L1", "L5", "E5a",
    //"B2a"...)
    int missing_phase=0;
    std::string band1,band2;
};

//(one fixed single difference: arc a's ambiguity less arc b's (PppObs::arc
//ids), its wide lane N_WL(a)-N_WL(b) and narrow lane N1(a)-N1(b))
struct PppArFix
{
    int arc_a=-1,arc_b=-1;
    SatId sat_a,sat_b;
    long nwl=0,nl=0;
};

struct PppArResult
{
    bool attempted=false;          //(AR was asked for and the products have phase OSBs)
    bool fixed=false;              //(the solution is the fixed one)
    std::string why;               //(why the float stands, when it does, in plain words)
    std::string detail;            //(the same in the engine's own terms)
    PppArSystem sys[3];
    int arcs=0,eligible=0,wl_fixed=0,sd=0,candidates=0,nl_fixed=0;
    double ratio=0,success=0;      //(the accepted (or last) search's)
    double k=1;                    //(the covariance's inflation: the float's residuals')
    double k_fixed=1;              //(the fixed solution's own residuals' k)
    double k_float_sigma=1;        //(the float's residual k to PppOpts::sigma_max_lag)
    double float_wet=0;            //(the float's mean zenith wet delay, m, beside the result's)
    //(the float's and the fixed solution's residual k to 30, 120 and 480
    //epochs' lags, for comparison; the fixed's 1 when nothing was fixed)
    double k_float_lags[3]={1,1,1},k_fixed_lags[3]={1,1,1};
    double k_float0_lags[3]={1,1,1},k_fixed0_lags[3]={1,1,1};   //(about zero)
    double fixed_cov_formal_xyz[3][3]={{0,0,0},{0,0,0},{0,0,0}};
    int dropped=0;                 //(SDs dropped by partial fixing)
    int rounds=0;                  //(narrow-lane searches whose set passed)
    int rejected=0;                //(SDs dropped by the fixed solution's checks)
    int split=0;                   //(arcs split at post-fit steps)
    double float_xyz[3]={0,0,0};   //(m, ECEF)
    double float_cov_xyz[3][3]={{0,0,0},{0,0,0},{0,0,0}};   //(the formal one: the checks' sigmas)
    //(the float's block covariance (PppOpts::sigma_block's length, an
    //hour's when that is 0) and at ppp_sigma_block_lens' 30, 60 and 120
    //minutes, for the result's float beside a fixed one; the fixed
    //solution's own are PppResult's)
    double float_cov_blocks_xyz[3][3]={{0,0,0},{0,0,0},{0,0,0}};
    double float_cov_blocks_lens[3][3][3]={{{0,0,0},{0,0,0},{0,0,0}},{{0,0,0},{0,0,0},{0,0,0}},
                                           {{0,0,0},{0,0,0},{0,0,0}}};
    double float_cov_blocks_cr1_lens[3][3][3]={{{0,0,0},{0,0,0},{0,0,0}},{{0,0,0},{0,0,0},{0,0,0}},
                                               {{0,0,0},{0,0,0},{0,0,0}}};   //(the plain sums, beside)
    double sigma0_float=0,sigma0_fixed=0;
    double fixed_minus_float_enu[3]={0,0,0};//(m)
    double max_sd_residual=0;      //(NL cycles: the largest fixed SD's mean post-fit residual)
    //(the wide-lane groups: name ("G IIF", "E FOC"...), the receiver's
    //fraction (cycles), and its arcs used)
    std::vector<std::string> group_name;
    std::vector<double> group_frac;
    std::vector<int> group_arcs;
    //(the groups the SDs were formed in, the blocks whose fractions
    //agreed joined: "G III+IIR+IIF")
    std::vector<std::string> joined;
    //(the fixed single differences, when fixed)
    std::vector<PppArFix> fixes;
    //(the float narrow lanes' distance from their nearest integers and the
    //wide lanes' deviations, rms per system (cycles): how integer the
    //products make them)
    double nl_frac_rms[3]={0,0,0};
    double wl_dev_rms[3]={0,0,0};
};

//---- the steps, apart for the tests

//(the integrated autocorrelation of a series in time order, 1 + 2 sum rho_l
//up to the first lag where rho falls under 0.05 (at most max_lag): the
//factor by which n correlated values hold fewer independent ones. 1 for a
//series too short to say)
double ppp_ar_tau(const std::vector<double> &x,int max_lag=30);
//(the same about zero rather than the series' own mean: for residuals whose
//expectation is zero, an offset common to the whole series (a fixed arc's
//error the integers no longer let its ambiguity take) counts as correlation)
double ppp_ar_tau0(const std::vector<double> &x,int max_lag=30);

//(one arc's Melbourne-Wubbena statistics, cycles: its mean and sd after
//dropping the values beyond outlier_sd sds of the mean (twice), and the
//mean's sigma sd/sqrt(n/tau))
struct PppArMw
{
    int n=0;
    double mean=NAN,sd=NAN,sigma=NAN,tau=1;
};
PppArMw ppp_ar_mw(const std::vector<double> &mw,double outlier_sd);

//(the weighted circular mean of fractions of a cycle, in (-0.5,0.5];
//resultant the mean resultant length, 1 when they all agree)
double ppp_ar_circular_mean(const std::vector<double> &v,const std::vector<double> &w,
                            double *resultant=nullptr);

//(one group's wide lanes: each arc's mean and sigma in; the group's
//fraction from the arcs whose sigma is at most max_sigma (weights 1/sigma^2),
//then again from those of them within max_dev of it, then each arc's
//integer and deviation, fixed when |dev| <= max_dev and sigma <= max_sigma.
//Returns the fraction (NAN when no arc could give one, and then none is
//fixed))
struct PppArWlArc
{
    double mean=NAN,sigma=NAN;
    long nwl=0;
    double dev=NAN;
    bool fixed=false;
};
double ppp_ar_widelanes(std::vector<PppArWlArc> &arcs,double max_dev,double max_sigma);

//(the spanning tree of one group's arcs: an arc is its time span above the
//mask; two arcs may be differenced when they overlap by min_overlap
//seconds. The root is the arc overlapping the others most; each next arc is
//the one outside with the greatest overlap with one inside (Prim's), joined
//to it. Edges a-b are indices into arcs: the SD is a less b)
struct PppArSpan
{
    double t0=0,t1=0;
};
struct PppArEdge
{
    int a=-1,b=-1;
    double overlap=0;
};
std::vector<PppArEdge> ppp_ar_tree(const std::vector<PppArSpan> &arcs,double min_overlap);

//(the narrow lanes' search with partial fixing: float a (cycles) and Q
//(n x n, row major, cycles^2), each SD's system (0..2), mean elevation and
//overlap for the ties. The candidates are the SDs whose sigma is at most
//o.nl_sigma and whose float is within o.nl_dev of its integer (PRIDE's
//narrow-lane decision); LAMBDA on them is accepted when ratio >= o.ratio and the
//success rate >= o.success. Otherwise one SD goes: when the success rate is
//short, the one with the largest conditional variance (1/(Q^-1)_ii); when
//the ratio is, the one furthest from its best integer in its own sigmas;
//ties to the lowest elevation, then the shortest overlap; never one whose
//system would fall below o.min_keep, and at most o.max_drop of them. Once
//a set passes, the SDs left (those dropped, and those too imprecise to be
//candidates) are conditioned on it and searched the same way, up to
//o.max_rounds searches: the fixed set pins what they share. A conditioned
//float must still round to the integer its own float does, and the
//fraction test is always the unconditioned float's)
struct PppArNlIn
{
    std::vector<double> a,Q;
    std::vector<int> system;
    std::vector<double> el,overlap;
};
struct PppArNlOut
{
    bool ok=false;
    std::vector<int> index;       //(the SDs fixed, indices into a)
    std::vector<long> value;      //(their integers)
    int candidates=0;             //(searched at first)
    int dropped=0;                //(by the partial fixing, all rounds)
    int rounds=0;                 //(searches whose set passed)
    double ratio=0,success=0;     //(the weakest passed ratio and the product of the
                                  //passed success rates; the first search's when none passed)
    std::string why;              //(when not ok)
};
PppArNlOut ppp_ar_narrowlanes(const PppArNlIn &in,const PppArOpts &o);

//(the largest step in a series of post-fit residuals (m, time order): the
//difference of the means of the window values just after and just before
//each point. A slip is a jump between neighbours; a trend or the low
//elevations' own offsets at an arc's ends move adjacent windows little,
//where the means of the whole parts before and after would differ. at
//receives the first index after the step; 0 (at -1) when the series is
//shorter than two windows)
double ppp_ar_step(const std::vector<double> &r,int window,int *at=nullptr);

//(a satellite's wide-lane group from its ANTEX type: "BLOCK IIF" -> "IIF",
//"BLOCK IIR-M" -> "IIR", "BLOCK IIIA" -> "III", "GALILEO-1" -> "IOV",
//"GALILEO-2" -> "FOC", BeiDou-3's "...CAST..." -> "CAST", "...SECM..." ->
//"SECM"; anything else its type as it is)
std::string ppp_ar_block(const std::string &antex_type);

}

#endif
