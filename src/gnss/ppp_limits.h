#ifndef GNSS_PPP_LIMITS_H
#define GNSS_PPP_LIMITS_H

//(the PPP run's two limits that gnss_ppp and the GUI share: one place each)

namespace gnss {

//(the hours of a near-real-time run's PREDICTED part used by default: the
//epochs up to its observed end (its start + 24 h) plus this many hours are
//kept, later ones left out (gnss_ppp --predicted-hours; the GUI's Settings,
//PPP). Measured on 8 Dec 2026 over about 1,600 runs at two GeoNet stations:
//with the arcs begun anew at the observed
//end, 3 h observed + 1 h predicted moved the position by a median 1.1 cm
//(worst 2.8 cm). On day 342 the 04:00 run cut at its observed end left
//0.2 h and a result 3.6 m out)
constexpr double ppp_nrt_predicted_hours_default=1.0;

//(more than this share of a session on a run's predicted clocks is said:
//"1.0 h of 1.5 h on their predicted clocks: less sure")
constexpr double ppp_predicted_share_less_sure=1.0/3.0;

//(below this many hours of data a day isn't run: a PPP solution needs its
//ambiguities to converge; day 341's 0.1 h failed with no usable dual-band
//observations, day 342's 0.2 h was 3.6 m out with a wet delay of -6.5 m)
constexpr double ppp_min_hours=0.5;

}

#endif
