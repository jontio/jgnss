#pragma once
//Satellites' code delays between their signals, from a Bias-SINEX file (the
//IGS's .BIA: CAS's daily DCB file, CAS0OPSRAP_YYYYDDD0000_01D_01D_DCB.BIA, or
//Wuhan's OSB), for an LC29H's ionosphere measured from its two bands: each
//satellite's delay between them is a metre or several (BeiDou's B1I to B2a
//most) and has to come off. They change by a tenth of a ns or so in a month,
//so a file a week or two old does.
//
//For PPP's ambiguity resolution the file's observable-specific biases (OSB)
//are kept as well, code and phase alike, each record with its interval of
//validity and its slope (Bias-SINEX 1.00, Schaer 2016/2018): bias_m() gives
//a signal's bias at a time, from the record whose interval holds it. The
//receiver's dsb() keeps reading only each satellite's first code record of
//a pair, as it always has.
#include <map>
#include <string>
#include <vector>
#include "types.h"

namespace gnss {

//(one OSB record of a Bias-SINEX file: the satellite's bias on one signal
//over [t0,t1), GPS seconds since the GPS epoch (TIME_SYSTEM G), an open end
//unbounded. The value is ns (a code's always; a phase's in WUM's files), or
//cycles when cycles is set ("cyc"); the slope is per second in the same
//unit, 0 when the record has none)
struct BiasRecord
{
    double t0=-1e300,t1=1e300;
    double value=0;
    double slope=0;
    bool slope_given=false;
    bool cycles=false;
};

class SignalBiases
{
public:
    //reads an uncompressed Bias-SINEX file's satellite DSB and OSB lines;
    //false (and err) if it has no code biases
    bool read(const std::string &path,std::string &err);
    //the satellite's code delay on signal a less that on b (RINEX codes, as
    //"C1C" and "C5Q"), in metres, as Bias-SINEX's DSB a-b is: an observation of
    //a less one of b carries it (c times the ns). Through other signals where
    //the file hasn't that pair (BeiDou's C2I-C5P as C2I-C6I, C6I-C1P and
    //C1P-C5P), and through another tracking of the same signal where it hasn't
    //that one (L5's and E5a's 5Q, 5X and 5I, B2a's 5P, 5X and 5D, Galileo E1's
    //1C, 1X and 1B). NAN if not known
    double dsb(const SatId &sat,const std::string &a,const std::string &b) const;
    //the satellite's observable-specific bias on one signal (a RINEX code,
    //as "C1C"), in metres: what an observation of that signal carries over
    //the products' own reference, to be taken off it (Bias-SINEX's OSB).
    //The file's datum makes the clocks' reference pair's ionosphere-free
    //combination of them zero (WUM's and CODE's GPS: alpha C1W - beta C2W).
    //From the signal's OSB record, else through DSB records to a signal
    //that has one, and through another tracking of the same signal as dsb()
    //does. NAN where nothing ties the signal to an OSB (a file of DSBs alone,
    //such as CAS's, has no reference to give)
    double osb(const SatId &sat,const std::string &signal) const;
    int satellites() const {return (int)links.size();}
    //(the signals this file's OSBs don't reach, tied in through OTHER's
    //DSBs (CAS's daily DCB file): for each of this file's satellites, a DSB
    //a-b of OTHER with one end that reaches the products' reference here
    //(its OSB, this file's links, or another tracking of the same signal, as
    //dsb() takes one) and one that doesn't is added, the end that reaches
    //named as this file has it, until none is left. Never a DSB between two
    //signals this file ties already, so its own biases, and the datum of
    //the clocks they belong to, stay exactly as they are: osb() of a signal
    //it had is unchanged, and one it lacked is its OSB through the DSB
    //(GFZ's rapid has GPS C1W/C2W alone: C1C is C1W's OSB plus CAS's
    //C1C-C1W). Code only, no time series (ambiguity resolution takes a code
    //without one through osb()). Returns the links added; added_signals,
    //when not null, gets "G:C1C" and the like, each once)
    int complete_from(const SignalBiases &other,std::vector<std::string> *added_signals=nullptr);

    //---- the OSB records by time, code and phase (ambiguity resolution)
    //
    //(the records of a satellite's signal, a RINEX observation code such as
    //"C1C" or "L2W": the signal's own, else (phase) another tracking of the
    //same band (phase OSBs are the same for every tracking of a band:
    //Wuhan's Readme, and L1C = L1W in its files), else (code) another
    //tracking of the same band as dsb() takes one (C5Q and C5X differ by up
    //to 0.14 ns, so the code's own attribute comes first). which, when not
    //null, receives the signal the records are of. nullptr if none)
    const std::vector<BiasRecord> *series(const SatId &sat,const std::string &signal,
                                          std::string *which=nullptr) const;
    //(a signal's bias at t (GPS seconds since the GPS epoch) in metres:
    //c times the ns, or the cycles times lambda (m, the signal's
    //wavelength). From the record whose interval holds t; with a slope,
    //value + slope*(t - the interval's middle) (Bias-SINEX 5.1: "the bias is
    //referring to the middle of the given time interval"; an open interval's
    //defined end), or its start when slope_from_start is set. Where no
    //record holds t, the nearest record within max_gap seconds gives its
    //value at its own nearer end and gap is set (the float may bridge a
    //short gap; ambiguity resolution leaves such an epoch out); NAN beyond)
    double bias_m(const SatId &sat,const std::string &signal,double t,double lambda,
                  double max_gap=0,bool *gap=nullptr) const;
    //(the same from a series series() gave)
    double bias_m(const std::vector<BiasRecord> &records,double t,double lambda,
                  double max_gap=0,bool *gap=nullptr) const;
    //(whether the file has any phase OSB for a system's satellites)
    bool has_phase(System system) const;
    //(the header's SATELLITE_CLOCK_REFERENCE_OBSERVABLES for a system's
    //letter ('G', 'E', 'C', 'J'): the codes its clocks refer to, e.g. C1W
    //and C2W; empty if the file doesn't say)
    std::vector<std::string> clock_reference(char system) const;
    //(the header's APC_MODEL, e.g. IGS20_2444.ATX; empty if none)
    const std::string &apc_model() const {return apc_model_;}
    //(the slopes' reference epoch: the interval's middle as the format
    //says (false, the default), or its start, which Wuhan's rapid files
    //appear to use (design "PPP AR" 2.2: at most 0.005 ns either way))
    bool slope_from_start=false;
private:
    //per satellite, per signal: the signals it's tied to, and its delay less
    //theirs (ns). An OSB ties its signal to "*", the products' own reference
    std::map<SatId,std::map<std::string,std::map<std::string,double>>> links;
    double path(const std::map<std::string,std::map<std::string,double>> &g,const std::string &a,const std::string &b) const;
    //(every OSB record, code and phase, per satellite and signal, in time order)
    std::map<SatId,std::map<std::string,std::vector<BiasRecord>>> records_;
    std::map<char,std::vector<std::string>> clock_ref_;
    std::string apc_model_;
};

}
