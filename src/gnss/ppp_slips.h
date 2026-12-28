#ifndef GNSS_PPP_SLIPS_H
#define GNSS_PPP_SLIPS_H

//Cycle-slip detection for PPP's phase arcs (design 3.4). An arc is a run of
//epochs of one satellite whose carrier phases carry no slip: the batch
//estimator gives it one float ambiguity, so a slip that goes unnoticed
//biases the whole arc. The receiver's own loss-of-lock flag (LLI) catches
//most slips, but a module can miss some (the LC29H's lock time), so every
//epoch is checked with two combinations of the two bands:
//
//  - the geometry-free phase GF = lambda1*l1 - lambda2*l2, in metres. Its
//    departure from the trend of the last two epochs (linear extrapolation)
//    is compared with a threshold that grows as 1/sin(elevation), since the
//    ionosphere and multipath do; one cycle is 0.190 m on L1 and 0.244 m on
//    L2 for GPS. A slip on either band shows; a slip common to both (equal
//    cycles) moves GF only by the wavelength difference, 0.054 m a cycle.
//  - Melbourne-Wubbena, the wide-lane phase less the narrow-lane code over
//    the wide-lane wavelength, in wide-lane cycles (0.862 m for GPS
//    L1/L2). The geometry and the ionosphere cancel to first order, so a
//    common slip stands out; but the code is noisy (0.3 to 1 m, 0.35 to
//    1.2 wide-lane cycles), so only a jump beyond max(4 cycles, 4 scatter)
//    over the last 10 epochs counts.
//
//A module restart is not visible in the phases but is in the codes: the
//LC29H's codes jump by metres together when it restarts and settle over
//tens of seconds, while its phases carry on. Melbourne-Wubbena with those
//codes would split every arc at the restart, so the caller says how long
//before the epoch the module restarted (RINEX epoch flag 1, design 3.4).
//While it is under five minutes the MW test is suspended and its window
//emptied; the geometry-free test, which the codes don't enter, carries on
//through the restart. The window then starts again from the first settled
//epoch, so a value from before the jump can't break the arc late.
//
//A new arc also starts on LLI (bit 0), on a change of the half-cycle flag
//(LLI bit 1: the ambiguity shifts by half a cycle, which a float arc can't
//straddle), on a gap longer than 1.5 nominal epochs, on a missing phase or
//frequency, and when the time doesn't advance. After a break the current
//epoch is the new arc's first: its GF becomes the new arc's first history
//value and its MW the first of the new window. A GF difference beyond 5 m
//is a data glitch, not a measurable slip: the arc breaks but that epoch is
//not trusted as the new arc's first (the next usable epoch starts it), so
//the glitch can't split the arc a second time through the extrapolation.
//
//The estimator's post-fit residual steps are not in this input: the caller
//starts a new arc for them by calling reset() before that epoch. Short
//arcs aren't dropped here either: the estimator drops the ones under 15
//minutes.

#include <cmath>

namespace gnss {

//one epoch's dual-band observations of one satellite, as the reader has them
struct PppSlipInput
{
    double t=0;          //(GPS seconds, the same scale as PppEpoch's week*604800+tow; monotone)
    double l1=0,l2=0;    //(carrier phases, cycles)
    double c1=0,c2=0;    //(code, m)
    double f1=0,f2=0;    //(the two frequencies, Hz)
    double el_deg=0;     //(elevation, for the threshold's growth at low elevation; NaN when unknown)
    bool lli=false;      //(the receiver's own loss-of-lock flag, LLI bit 0, either band)
    //(LLI bit 1, the half-cycle ambiguity: a change from the previous
    //epoch starts a new arc, since the ambiguity shifts by half a cycle
    //and one float arc can't straddle it. a run of flagged epochs stays
    //one arc)
    bool half_cycle=false;
    //(s since the module's last restart (RINEX epoch flag 1). The LC29H's
    //codes are metres out together for up to four minutes after one, so
    //under 300 s (design 3.4) the Melbourne-Wubbena test is suspended and
    //its window emptied; the geometry-free test, which uses no codes,
    //carries on. NAN, the default, means no restart is known or recent:
    //the MW test runs as it always has, so the P1 and P2 callers, which
    //don't know of restarts, are unchanged)
    double since_restart=NAN;
    double interval=30;  //(the nominal epoch spacing, s: a gap above 1.5*interval ends the arc)
};

class PppSlips
{
public:
    //(one satellite, one epoch, in time order. true when this epoch starts a
    //new phase arc: LLI, a change of the half-cycle flag, a gap, a
    //geometry-free phase jump, or a Melbourne-Wubbena jump)
    bool at(const PppSlipInput &in);
    void reset();
private:
    static const int MW_N=10; //(the Melbourne-Wubbena window's length)
    bool have_prev=false;     //(this arc has an epoch in hand)
    bool half_prev=false;     //(the half-cycle flag of the epoch before this one)
    double t_prev=0;          //(its time)
    double gf_prev=0;         //(its geometry-free phase, m)
    double gf_prev2=0;        //(the one before it, the trend's second point)
    int gf_n=0;               //(how many of the two are set, at most 2)
    double mw_hist[MW_N]={};  //(a ring buffer of the last MW_N values, wide-lane cycles)
    int mw_n=0;               //(how many it holds)
    int mw_pos=0;             //(where the next value goes, and the oldest when full)
    void clear();
    void mw_push(double mw);
    double mw_mean() const;
    double mw_scatter(double mean) const;
};

}

#endif
