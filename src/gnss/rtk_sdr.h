#ifndef GNSS_RTK_SDR_H
#define GNSS_RTK_SDR_H

//The SDR's RTK settings (an RSP1A's or a dongle's one band, L1), over
//rtk.h's defaults: gnss_receiver's when it isn't --lc29h, and gnss_postproc's,
//so live and a replay go by the same values for these (gnss_postproc's own
//elevation_mask, max(15,--elevation-mask), is outside them: the same at its
//defaults). gnss_postproc can't tell an SDR's RINEX from an LC29H's, so it
//sets these for any input. An LC29H has its own (gnss_receiver's
//if(use_lc29h)). Every value the SDR needs is set here, even where it's
//rtk.h's default today, so that rtk.h's defaults may move to the LC29H's;
//one the LC29H needs that isn't rtk.h's is set in its block.
//
//next (--rtk-sdr-next): every candidate not yet the SDR's own as well, all
//at once, for the night's paired runs against the settings as they are. A
//candidate shown no worse (no start newly wrong, the first fix no later)
//moves up out of it. Not in it: the loosenings (share_hi's ratio-3 tier,
//inter_system's one pivot: the user's, after new recordings), the items
//shown worse (code_cn0_mask, amb_var_code), and the tracking's options
//(gnss_receiver's alone: --ca-half-reset, --ca-half-bits 20,
//--ca-vote-after-wait, --pll-fade-freeze).

#include "rtk.h"

namespace gnss {

inline void rtk_sdr_settings(RtkSettings &s,bool next)
{
    //(the small sets' veto at 0.5: rtk.h's default, the SDR's from 2ef823a;
    //the LC29H sets 0, its rule as coherent_veto's at coherent. Here so that
    //rtk.h's may move to the LC29H's without the SDR's moving: 30 starts of
    //the five RSP1A recordings, fixed seconds off the antenna's place 1246
    //-> 25, the first fix wrong on 4 -> 2, every right fix kept; the live
    //run of 4 December 74 -> 0)
    s.coherent_veto_small=0.5;
    //(first_share_min and check_float_n, the SDR's since 5 December: no fix
    //until held from a set of under half the phases, and a held fix dropped
    //when the shadow's unheld float, its set of 3/4 of the phases or more at
    //a ratio of 3, is against it 15 epochs (still or static). The wide set,
    //78 kinematic starts of the five recordings every 300 s, 600 s each,
    //shadow on, paired with the settings before: wrong first fixes 7 -> 2,
    //wrong Fixed epochs (0.10 m across or 0.20 m up) 2035 -> 805, none of the
    //starts newly wrong (at 0.05/0.10 m: kin2 +5400, 5 epochs); the price,
    //14 starts fixed later, 2 not in their 600 s (51 of 78 fixed, 53 before).
    //check_float_n alone: no first fix changed, wrong epochs 2035 -> 1606.
    //--rtk-set first_share_min=0 / check_float_n=0 to go back)
    s.first_share_min=0.5;
    s.check_float_n=15;
    //(first_share_more_n 12: while the epoch has fewer than 12 phase DDs,
    //no first fix from half of them or less either. The wide set's passes
    //before a first fix: exactly half with M under 12, 31 of 32 wrong at
    //W10 (with M 12 or more, 1 of 126). It refuses run3 +1200's 5 of 10
    //(ratio 5.00) that held 2.14 m west for 575 s; on the wide set that
    //start alone changes (50 of 51 first-fix times identical, no right
    //first fix refused, no start lost), wrong W10 epochs 805 -> 230.
    //--rtk-set first_share_more_n=0 to go back)
    s.first_share_more_n=12;
    //(first_min_na 8: until fixes are held, a first fix from a set of 8 DDs
    //or more. Night 5-6 December, the wide set with the tropo state starting
    //at 0 m: 0 wrong first fixes at W10 and W05 (main 1 / 15), 66 of 78
    //fixed (65), median 274.5 s (337.5), 7 starts fixed only here and 3 only
    //in main, no start turned wrong. It refuses run6 +4200's 6-7 DD true
    //wrong-integer fix. --rtk-set first_min_na=0 to go back)
    s.first_min_na=8;
    //(share_hi 0.75: the ratio-3 tier, static or kinematic while still,
    //from share_after (60 s) after the float restarted and until first held:
    //a set of 3/4 of the phases or more (share_n 8 DDs at least) fixes at
    //ratio 3. PC-paired wide set (282 replays, reproducing the mini PC): 51 ->
    //65 of 78 fixed, first-fix median 435.5 -> 331 s, no new wrong start at
    //W10 (the same two), W05 10 starts newly wrong, all vertical (<=2.5 cm
    //across, 0.10-0.18 m up; total W05 epochs +1.6%), 5 starts M had wrong
    //at W05 cured; first-fix |up| median 5.2 -> 4.3 cm. Part 3 (27 outage
    //events) identical to H1 + H3. --rtk-set share_hi=0 to go back)
    s.share_hi=0.75;
    //(ref_age, keep_prev_phase, gap_carry: the SDR's since 5 December (H1,
    //H3). The wide set of 78 kinematic starts unchanged (they act at
    //outages); rtk1's 27 outage events, kinematic: Fixed epochs lost 250 ->
    //215, 8 events back sooner; never still 2005 -> 1999; no wrong epochs)
    s.ref_age=true;
    s.keep_prev_phase=true;
    s.gap_carry=6;
    s.gap_carry_acc=1;
    //(tropo_sd 0: the rover's zenith troposphere state's starting sigma 0,
    //the a-priori model trusted at the start, instead of 0.1 m. The night of
    //5-6 December's finding: the SDR's first fixes 0.10-0.18 m out in height
    //(their integers the reference place's own) were the float's height
    //traded against this state; with no start they are right. With
    //first_min_na 8 beside it, the wide set (78 kinematic starts, 600 s,
    //paired with 0d79a0c on the mini PC): 0 wrong first fixes at 0.10/0.20 and
    //0.05/0.10 m (main 1 / 15), 66 of 78 fixed (65), first-fix median
    //274.5 s (337.5), paired median -40 s, 7 starts fixed only here and 3
    //only in main, no start turned wrong. 0.01 and 0.02 cure the height too
    //(1 / 1 and 1 / 2 wrong), but 0.01 with the floor lets run6 +4200's
    //wrong-integer fix back in at 258 s on a larger set, so 0 is the one the
    //combination uses. The state's random walk stays tropo_q ((0.01 m)^2/h);
    //0 removes its start's freedom, not its slow changes.
    //--rtk-set tropo_sd=0.1 to go back)
    s.tropo_sd=0;
    //(bie: while float, the position given out is the integer candidates'
    //places weighed (best integer equivariant), worked out apart from the
    //tries to fix (bie_apart: they go as without it, every Fixed epoch byte
    //for byte as before; nothing while what was held is in the filter).
    //Given out where rtk.h's tests pass (the candidates looked at have all
    //but 5% of the weight, the phases 0.7 coherent at the best's place,
    //within 4 of the float's sigmas of it), from 90 s after the float
    //started (bie_after: before it, the float still the codes', confident
    //wrong candidates; at 60 s a few still came through), where one
    //candidate stands out (bie_best 0.8: four times the rest together; a
    //blend misled) and the base within the distance guard's limit (max_km,
    //10 km on one band: beyond it no integer work is done at all, BIE's
    //with it; at over 20 km the best candidates were pulled to wrong integers.
    //Until 8 December a limit of BIE's own, bie_km 10). The wide set (78 kinematic
    //starts, 600 s, paired with fe304ba on the mini PC): every Fixed line the
    //same, BIE given out on 36.4% of the Float epochs, none of them over
    //10 cm worse than the float, no start's 95th percentile worse; every
    //Float epoch's error across, median 0.378 -> 0.240 m (95th percentile
    //1.737 and max 5.637 the same), up 0.261 -> 0.118 m (1.492, 5.940 the
    //same); on the BIE epochs across 0.247 / 0.720 / 1.429 m (median / 95% /
    //max) -> 0.014 / 0.075 / 0.256, up 0.172 / 0.572 / 1.371 -> 0.020 /
    //0.084 / 0.375. Tried on the same starts' every candidate given out:
    //60 s let 4 epochs over 10 cm worse across and 8 up through, best 0.7
    //23, tail 0.2 3, an 8-sigma gate 67; 120 s, best 0.9, tail 0.01,
    //coherence 0 to 0.8 and a 3-sigma gate none, the 95th percentiles the
    //same in all of them. With GeoNet's RINEX as the base the same
    //starts' 95th percentiles stay too (60 s: 4 mm worse across).
    //--rtk-bie off (bie=0) to go back)
    s.bie=true;
    s.bie_apart=true;
    s.bie_after=90;
    s.bie_best=0.8;
    //(bie_n 12, from 8 December: and only from a set of 12 double
    //differences or more, the engine's own small set (first_share_more_n's,
    //the coherence veto's, coherent_n's): with fewer, one epoch's phases
    //can't tell a wrong place from the right one. The review of 8 December,
    //45 kinematic 600 s starts every 600 s (kin1, kin2, rtk1, align on the
    //LINZ stream; run3, run6 on GeoNet's RINEX, which has no B1C):
    //58 epochs over 10 cm worse than the float, all run6 +6600 at 115-175 s
    //from a 9-DD set every other gate passed (ratio 2.5, the best's weight
    //0.87, coherence 0.80 over 9, 2.9 sigmas), 0.75 m east and 0.58 m low
    //of the truth where the float was 0.25 / 0.20 m out. With 12: none over
    //10 cm worse there or on the wide set, by the old spot's truth or each
    //recording's median Fixed place (the review's, which found 3 more on
    //the wide set at 10 DDs or with a 2.5-sigma gate); every Fixed line the
    //same; BIE on 24.9% (45 starts) and 27.0% (wide; was 36.4%) of the
    //Floats, every Float's median across 0.364 -> 0.274 m and 0.378 ->
    //0.284, up 0.222 -> 0.131 and 0.261 -> 0.154 (95th percentiles the same).
    //Any floor from 10 up was clean on the 45 and 12 to 14 on both; 9 is
    //run6's; a 3-sigma gate or coherence 0.85 let 13 or 6 through, the
    //ordinary ratio test's 5 or 8 left no BIE at all)
    s.bie_n=12;
    if(!next)return;
    //candidates (each item adds its own, with its evidence):
    //(phase_reopen: as the antenna comes to be still, the phases' error
    //states taken up again and their ambiguities as unsure by that much.
    //Kinematic, 13 starts of the five recordings (check_hold 0): the first
    //fix 72.5 s sooner (the paired median over the 12 starts fixed right;
    //10 sooner, 2 later), 364 s where it was 418, as static's; Fixed/Float
    //as static's on 99.5% of 11713 epochs, no first fix newly wrong. kin2
    //+1800 still fixes wrong (0.98 m south), 2 to 4 s sooner: wrong Fixed
    //epochs 252 -> 265, and the shadow filter didn't drop that hold either.
    //Never still: no change. Untried at the stops of a walk, or a pole that
    //sways)
    s.phase_reopen=true;
    //(drop_held_offender: while held, a held satellite failing the
    //residuals' check left out and started again, not the ones back from
    //a gap. rtk1 with half the sky out 5 s, kinematic while still: Float
    //17 of 19 epochs after the return, E36 held at -0.45 to -0.52 of a
    //cycle)
    s.drop_held_offender=1;
    //(ref_age: each system's phase reference one whose ambiguity is old
    //enough to fix, and kept (held, then last epoch's) while 30 deg up or
    //more and within 15 deg of the highest such. rtk1, half the sky out
    //5 s: Float after the return 17 -> 0 epochs kinematic, 5 -> 0 static,
    //6 -> 0 never still; the GPS reference out 3 s: the fixed set 9-11 ->
    //14-17 DDs on the 5 epochs after; none wrong)
    s.ref_age=true;
    //(keep_prev_phase, gap_carry: an epoch with nothing (live, at a total
    //loss) undone, the last phases kept across one without them, and a
    //moving position carried on the Doppler across a gap of up to 6 s
    //(a 5 s loss) at gap_carry_acc 1 m/s^2, a walker's. rtk1 never still,
    //a live 1 s total loss: the float back 0.94 -> 0.71 m out, fixed again
    //+119 -> +25 s; the carry itself gains little at 1 m/s^2 (0.25 is the
    //one to try on a walked recording); none wrong)
    s.keep_prev_phase=true;
    s.gap_carry=6;
    s.gap_carry_acc=1;
    //(rejoin_n: while 8 or more held DDs pin the place, a pilot's phase
    //back (Galileo's, BeiDou's, an L1C's) rejoins the fixed set at its
    //whole cycle there after 2 epochs, not 5 s; C/A's not (rejoin_ca_s 12:
    //its half cycle). rtk1's outages: pilots back in 1-2 s where 5, their
    //integers the later fix's own; none wrong. rejoin_min_s 2: live's,
    //until recordings of real fades say less (a replay's could be 0: the
    //night's runs try both))
    s.rejoin_n=8;
    s.rejoin_ca_s=12;
    s.rejoin_min_s=2;
}

//(--rtk-arc-gap and --rtk-arc-gap-cn0 with next: not RtkSettings but the
//rule for the arcs before the engine (StreamConfig's, gnss_postproc's
//own), so each app sets them where they weren't given. A satellite out of
//one 1 Hz RTK epoch keeps its arc while the fix is held, if it was 38
//dB-Hz or more before. rtk1 with 1 s outages edited in: back in the fixed
//set at once, not after 5 s (the GPS reference's: its system's 7 DDs);
//the 13 natural one-epoch gaps there were all weak satellites (22-36.5
//dB-Hz), 4 of them back with a slip, hence the floor)
inline void rtk_sdr_arc_gap(bool next,double &gap,double &gap_cn0,bool gap_given,bool gap_cn0_given)
{
    if(!next)return;
    if(!gap_given)gap=1;
    if(!gap_cn0_given&&(gap>0))gap_cn0=38;
}

}

#endif
