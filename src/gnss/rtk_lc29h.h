#ifndef GNSS_RTK_LC29H_H
#define GNSS_RTK_LC29H_H

//An LC29H's RTK settings (its two bands, L1 and L5, from RTCM MSM7), over
//rtk.h's defaults: gnss_receiver's with --lc29h or --lc29h-replay, and
//gnss_postproc's with --rtk-lc29h (an L1+L5 rover's RINEX, a GeoNet
//station's, against a base's: the same engine and rules on other data). Until
//8 December these were set in gnss_receiver's own block (if(use_lc29h)), word
//for word as here. The SDR's are rtk_sdr.h's.

#include "rtk.h"

namespace gnss {

inline void rtk_lc29h_settings(RtkSettings &s)
{
    //(an LC29H's carrier phases from 25 dB-Hz, not the SDR's 35: its lock
    //times say when it slips, and on a small antenna most of its
    //satellites are under 35. On 3 December's first 15 minutes, against
    //a base: 35 never fixed (2 to 4 DD), 25 fixed 705 s in, 6 DD)
    //(and its first fix needs a ratio of 10, not 5: its phases are noisier
    //than the SDR's, and its lock times miss slips (the slips and noise are
    //found in lc29h_receiver, but not all). On those runs, against one base
    //(its stream and its RINEX), at 5 three of four fixed somewhere wrong (up to
    //1.4 m in height); at 10 none did, and the one that fixed agreed with
    //the L1 band's fix of the run to 2.4 cm)
    s.phase_cn0=25;
    s.first_ratio=10;
    //(the whole-cycle search where the ratio test can't pass; and
    //the troposphere left after the model 2 cm at most, not 10: with
    //10 the height of what the search held slid 20 to 30 cm, its
    //phases a few cm out trading off against it)
    s.search=true;
    //(and a place that stands out taken from a minute of float: the
    //ladder's afternoon recordings fixed 116 and 246 s in, not 271
    //and 461, at the same place; the morning's, whose phases can't
    //tell two places 0.4 m apart in height, not at all)
    s.search_early_after=60;
    //(the troposphere left after the model, 2 mm: the roof against
    //one base, 32 cold starts, its fixed heights less the
    //module's own 1.4 cm sd from one start to the next (-4.8 to
    //+1.5); at 5 mm 2.7 (-7.3 to +4.1), at 2 cm 4 to 9 cm out in a
    //fix's first seconds. The ladder's recordings fix the same)
    s.tropo_sd=0.002;
    //(and a slow move while still: 4 cm across in 10 s is one)
    s.still_sum_move=0.04;
    //(and a creep slower than that, while its fixes are held: the
    //position free to go a mm in a second. A still antenna's fixed
    //position then wanders as its phases do, 0.7 cm across and 2 cm
    //in height over 40 minutes on the roof, as the module's own;
    //--dynamics static for the filter's average of it)
    s.still_q_held=1e-6;
    //(and where its phases are clean, the ratio test's own 3: under
    //a clear sky that's a fix some 10 to 20 s in, not minutes)
    //(0.7 over 18 ambiguities or more. Over the roof's 30 minutes a
    //candidate passes so in every second, none elsewhere; in the two
    //minutes after each of 12 cold starts of the module, in 77% of the
    //seconds, none over 4 cm from the antenna's place (with 12
    //ambiguities, 123 were, up to 4.3 cm; with 0.75, 70% of the
    //seconds). On the ladder's three recordings none passes)
    s.coherent=0.7;
    s.coherent_n=18;
    //(and where the ratio is short of that: is the second best
    //another place at all, and are its phases as coherent there?
    //After a cold start the module's codes together sit 1 to 2.5 m
    //out for half a minute and more, the float with them, and the
    //ratio stays under 3 though the best candidate is the antenna's
    //place: 22 cold starts, 4 December, fixed 31 to 127 s after
    //the restart (four over 90); with this 30 to 50, none wrong.
    //No fix by the ratio alone where the phases there say no: a
    //live one on 5 ambiguities at a ratio of 165 was 10 s wrong)
    s.coherent_rivals=8;
    s.coherent_res=0.1;
    s.drop_offender=2;
    s.coherent_near=80;
    s.coherent_veto=0.5;
    s.coherent_veto_few=0.7;
    s.coherent_veto_small=0;//(the small sets' rule as coherent_veto's, at coherent)
    //(18 ambiguities in the set whatever the sky: with fewer phases
    //to be had, a base's one band or half a sky, their agreement
    //at one epoch isn't enough to go by. coherent_reduce and
    //coherent_few, which took 12 of them or 8, fixed 2 m out on 9
    //phases 0.92 coherent at a ratio of 4.7 (the roof's recording,
    //the east half of its sky left out) and 1.9 m out on 14 of one
    //band's, live. The ratio test's 10 and the whole-cycle search
    //are what fix there)
    s.coherent_reduce=0;
    s.confirm_gap=2;
    //(and its phases fixed from 5 s continuous, the first fix after 2
    //epochs the same (3 where the set is under first_confirm_n, or
    //the base is one-band, whatever the set's size), not 15 and 5:
    //its arcs have already been through the step check above. On the
    //roof's 30 minutes, 57 starts: the first fix 12 s in (the middle
    //one; 46 the worst) where it was 24 (116), none wrong)
    //(5 December, the 2 for sets of 18 or more, where a set's
    //first_confirm was 3: the first fix 45 s on the 21:08 run (the
    //module's own 45), 64 s on the 21:46 (65), 12 s on the 19:21
    //(12). 2 for every set fixed 4 more fixed seconds 4 to 8 cm out
    //on the RSP1A's one-band base (10 to 14 DDs); the sets under 18,
    //and a one-band base's sets whatever their size, keep 3, so that
    //base, the half-sky roofs and the cold starts' small sets are as
    //they were. The 21:46's gap to the module
    //(65 to 37) is its cold start's phases, not this: the 18-DD
    //sets at the antenna's place from 48 s in have a rival nearly
    //as coherent and the rival test holds them back to 65 s, while
    //the smaller ones before them are metres out or cannot tell a
    //place (ratios of 1.0). On the night of 3-4 December's 62 cold
    //starts, the ladder's three recordings and the roof's two the
    //fixes stay on the antenna's place)
    s.min_lock_s=5;
    s.first_confirm=2;
    s.first_confirm_small=3;
    s.first_confirm_n=18;
    //(and held from its first fix, not after 5 in a row. On 5
    //December's live run (cold, a roof, walk) a slipped satellite's
    //phase (G02, some 10 cycles its lock times didn't say) left the
    //candidate's coherence at 0.59 to 0.70 every few epochs, just
    //under post_coh's 0.7, so fixes came one or two at a time and
    //never five: 26 drops between 12 and 127 s, the hold only at
    //143 s, while the module's own engine fixed once at 86 s and
    //stayed. The first fix is already confirmed first_confirm=3 /
    //post_confirm=2 epochs, and check_hold's shadow still drops a
    //hold that's wrong; holding it at once, as the module does,
    //gives 0 drops (fixed from 11 s), where hold_after 2 gives 2
    //(at 12 and 15 s), 3 gives 3, and 5 gives the 26. It changes no
    //fix rule, only how soon accepted fixes are held; on the live
    //run, roof1 and roof2 every fix stayed within 5.4 cm of its
    //median place. With --rtk-set hold_after=5 the roof recordings
    //are byte-identical)
    s.hold_after=1;
    //(5 December: at once only for a two-band base's sets of 18
    //ambiguities or more; a one-band base's sets, whatever their
    //size, and the smaller sets of a two-band base hold after 5 in a
    //row, as they did before. The one-band RSP1A base (10 to 14 DDs)
    //had held 283 of 384 fixed seconds 4 to 8 cm out at 1, where 5
    //held 92 of 193; the half-sky roofs' 8 to 10 DD sets held a
    //place 2.2 m up at 1. The large sets' first fixes are as they
    //were)
    s.hold_after_n=18;
    s.hold_after_small=5;
    s.base_band_gate=true;
    //(and the coherence's of the phases in the set, not every one
    //there is: a slipped G02's phase, 10 cycles its lock times
    //didn't say, was left out of the set every epoch and still
    //counted at its candidate's place. With this the first fix is
    //46 s in (the module's own 45, and 173 s before), 89.4% of
    //epochs fixed where 53.4% were, no fix over 1.1 cm from the
    //median; the roof recordings, already fixing in 12 s, unchanged)
    s.coh_trim=true;
    //(5 December: the trim only for a two-band base's candidate sets
    //of 18 ambiguities or more; a one-band base's sets, whatever
    //their size, and the smaller sets of a two-band base count every
    //phase there is, as the trim off does. The half-sky roofs' 8 to
    //10 DD sets fixed a place 2.2 m up with the trim, their left-out
    //phases the only ones that would have said no)
    s.coh_trim_n=18;
    //(4 December, after the night: its codes' shared error as states
    //(not a value: worked out each run from the carrier phases; 1 to
    //4 m of give and 200 to 2000 s of memory came out the same),
    //and first fixes by how sure the best integers are among
    //LAMBDA's candidates, with nine tenths of the phases in, them 0.7
    //coherent, two epochs, the one that's out left out (62 cold
    //starts on the roof: the first fix 35 s after the restart where
    //it was 40, the module's 37; 0 wrong; warm 3 s where it was 8);
    //the rivals over 5 epochs; and until it's fixed, the candidates'
    //places weighed for the position given out)
    s.code_bias_sd=2;
    s.code_bias_tau=600;
    s.post=0.001;
    //(7 December: from 16 ambiguities, not 18. On the user's 6
    //December run (06d, a cold start, walking) a set of 16 passed
    //every other test of this path from 59 s in (the others' chance
    //7e-4, its phases 0.92 coherent) while the position given out,
    //the candidates' places weighed, was already on the antenna; at
    //18 the first fix waited for an 18-DD set, 76 s in (the module's
    //own 39), at 16 it's 62. A set of 16 or 17 is a small set to the
    //rest still: three epochs the same, not two (first_confirm_small),
    //held after five in a row (hold_after_small), its coherence over
    //every phase there is, not the set's (coh_trim_n). Played back
    //against 18 (both built on one machine): the 62 cold starts' median
    //and 90% the same, 35 and 43 s, 11 of them 1 to 6 s sooner, none
    //later; roof1 with its east half out 8 of 11 pieces sooner (median
    //151 -> 113 s); the one-band base, the ladder, the live runs, 133
    //warm starts and 3.7 h of continuous runs byte-identical; not one
    //first fix or fixed epoch off the place that 18 hadn't. 15 and 17
    //are as safe; 17 doesn't help the 06d run, 15 adds a little more)
    s.post_n=16;
    //(8 December: 18 again while the base lacks a band this receiver
    //tracks, a system at a time (RtkFilter::base_short). 16 had been
    //played back against bases with both bands only, where a set of
    //16 passes post_share's nine tenths only while the sky gives 17
    //or 18 phases. GeoNet's RINEX has BeiDou's B1I, not its B2a: the
    //B2a phases are in no double difference, and a set of 16 is nine
    //tenths of what's left while there are more. A cold start
    //(livef_014010, 3-4 December) against GeoNet's RINEX: its
    //set of 17's best on the antenna but unsure (0.13 to 0.4),
    //drop_outlier left G07 (L1 only) out, and the 16 left fixed 3.1 m
    //across and 3.2 m down for 3 s (the others' chance 2e-4, 0.80 to
    //0.85 coherent there, the antenna's place 0.45 to 0.57); with 18
    //it fixes right at 55 s, against the LINZ stream (B2a in) at 30.
    //Played back against 16 (both built on one machine): the 81 cold
    //starts against GeoNet's RINEX took 1 wrong first fix to none, the median 37 to
    //38 s, 7 later by 1 to 24 s, 74 byte-identical; its warm starts
    //and whole runs, and all 130 against LINZ, byte-identical. On
    //main every try of the weights that would pass, the antenna's
    //place given: against GeoNet's RINEX 5 of 54 from 16 or 17 over 20 cm
    //(that start's), none of 35,940 from 18 or more over 10 cm. 18 is
    //the size the other rules take as large (coherent_n,
    //first_confirm_n, hold_after_n, coh_trim_n))
    s.post_n_short=18;
    s.post_confirm=2;
    s.post_lock_s=1;
    s.drop_outlier=4;
    s.drop_outlier_n=3;
    s.rival_epochs=5;
    s.bie=true;
    //(and a small set's whole-cycle search must stand out more: the
    //night of 5-6 December's sky simulation of the search's own box
    //(0.75 m east and north, 1.5 m up and down) with 0.05 to 0.08
    //cycle of phase noise has a wrong place's peak at 0.85 or more
    //in 17 to 99% of 100 skies under 12 phases, 0 to 13% at 18, and
    //a wrong best's margin over the next best never reached 0.15 at
    //any size (0 of 400 skies per size), where the search's own
    //0.09 lets one through in 0 to 4%. So 12 phases need 0.15, 9
    //need 0.18, 8 need 0.19, and from 18 the 0.09. It takes the
    //roof2 half sky's 1.9 m wrong place (90,270, 9 phases, 0.09) out
    //and keeps roof1 90,270's right one (8 phases, 0.21). THE COST,
    //the user's safety choice: the ladder's live3 and live4 and some
    //right half-sky fixes are small sets whose right places stood
    //out by 0.05 to 0.15, the same range as the wrong one, so they
    //now stay Float (ladder live3/live4 0 fixed, where 366/246 s and
    //69/59%; live5 unchanged; half a sky 18 of 54 pieces fixed,
    //where 38) - no fix rather than a wrong one)
    s.search_n_small=18;
    s.search_margin_small=0.27;
    //(and the ratio path's small sets (6 December): a fix the ratio
    //test alone takes from a set of fewer than coherent_n (18) must
    //be near-certain by the float's own covariance, lambda_success
    //0.999 (the fixed-failure-rate test's 0.001). The sky simulation
    //has a wrong place 10 cm or more away ahead of the antenna's in
    //97 to 100% of 100 skies at 5 phases, 8 to 55% at 9 and 0 to 4%
    //at 15; the half-sky roof's 10.8 cm wrong fix from 5 of 12
    //phases was 0.94 by it, the ladder's right 9-DD ratio fix 1.00.
    //On 4b81b10 it takes roof1 0,180's 14 W10 epochs to 10 (the
    //6-DD one left, 13 cm for 10 epochs, where 05l refuses the right
    //search fix at 166 s); the other half-sky cases, the ladder, the
    //62 cold starts and the live runs are unchanged, the one-band
    //base 96 -> 95 fixed s and 67 -> 66 wrong, no new wrong)
    s.ratio_success_min=0.999;
    //(and until fixes are held, a first fix needs 8 double
    //differences at least, the SDR's rule: the half-sky roof's
    //10.8 cm fix came from 5 of 12 phases, and a 6-DD one at 13 cm
    //followed it. On 4b81b10 this takes roof1 0,180's 14 W10 epochs
    //to 5 (the 5- and 6-DD classes gone; an 8-DD set at 270 s is
    //left) for 373 fewer fixed epochs on that case, the other sets
    //unchanged)
    s.first_min_na=8;
}

}

#endif
