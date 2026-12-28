#ifndef GNSS_RECEIVER_H
#define GNSS_RECEIVER_H

#include "acquisition.h"
#include "almanac.h"
#include "channel.h"
#include "ephemeris.h"
#include "position_solver.h"
#include "rinex_writer.h"
#include "types.h"

#include <array>
#include <map>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace gnss {

//the settings from gps_receiver.m / gal_test.m
struct ReceiverConfig
{
    std::string filename;
    double seconds=std::numeric_limits<double>::infinity();//amount of the wav file to use
    double offset_seconds=0;

    std::vector<SatId> svs;//satellites to track
    bool search_gps=false;//search for detectable svs (adds them to svs)
    bool search_galileo=false;
    bool stop_after_search=false;

    double tuner_frequency_offset_for_carrier_aiding=-11000;
    bool use_carrier_aiding=true;
    bool galileo_use_pilot=true;
    bool print_galileo_bits=false;//print the 25 bit blocks like gal_test.m

    std::string nav_filename;//RINEX nav file. empty for no position solutions
    int gps_week=0;          //0 means from the wav filename date or the nav file
    bool have_reference=false;
    double reference_lla[3]={0,0,0};
    SolverSettings corrections;

    std::string out_dir;//write CSV files here if not empty
    bool verbose=true;
};

struct ChannelResult
{
    SatId sat;
    std::vector<Measurement> measurements;
    std::vector<double> tows;
    std::vector<cd> prn_points;
    ChannelLogs logs;
    GalileoBits galileo;//Galileo only
    bool locked=false;  //at the end
    double cn0=0;       //dB-Hz at the end (realtime receiver)
};

struct ReceiverResult
{
    double Fs=0;
    long long start_sample=1;
    std::vector<SatId> svs;
    std::vector<AcquisitionResult> searches;
    std::vector<ChannelResult> channels;
    //the L1C channels' measurements (the same satellites as channels', where
    //they have both)
    std::vector<ChannelResult> l1c_channels;
    int gps_week=0;
    std::vector<Solution> solutions;
    double reference_lla[3]={0,0,0};
    std::vector<std::array<double,3>> solutions_lla;
    std::vector<std::array<double,3>> solutions_enu;

    //realtime receiver: the nav data it had at the end (read and decoded)
    EphemerisStore nav;
    AlmanacStore almanac;
    //the observables at each epoch (files, if StreamConfig::keep_observables)
    struct ObsEpoch
    {
        long long sample=0;
        double t_rx=0;//receiver clock (GPS time of week)
        std::vector<ObsValue> obs;
    };
    std::vector<ObsEpoch> observables;
    //realtime receiver: seconds of signal to the first lock and fix (-1 none)
    double first_lock_time=-1;
    double first_fix_time=-1;
    double code_minus_carrier_rate=0;//m/s, common to every satellite (the SDR's LO against its sample clock)
    //realtime receiver: the oscillator's offset at the end (Hz, the measured
    //less the predicted Dopplers; NAN unknown), and whether this run
    //measured it (else it's the state's)
    double oscillator_offset=NAN;
    bool oscillator_measured=false;
    double galileo_minus_gps=NAN;    //m: the receiver's own Galileo delay against GPS, if it was measured (PvtSettings::isb_hardware)
    int galileo_minus_gps_fixes=0;   //(and from how many fixes: with SBAS corrections too, their network time put back)
    double qzss_minus_gps=NAN;       //m: QZSS's clock offset from GPS's as the fixes worked it out (PvtSettings::qzss_offset)
    double beidou_minus_gps=NAN;     //m: and BeiDou's (PvtSettings::isb_bds_hardware)
    //realtime receiver, L1C: the receiver's L1C delay against C/A (m, NAN
    //unless this run learned it), how many fixes each satellite was in on
    //its L1C, and each satellite's L1C less C/A pseudorange (m, the mean
    //while tracked on both)
    double l1c_minus_ca=NAN;
    std::map<SatId,int> l1c_fixes;
    std::map<SatId,double> l1c_minus_ca_sat;
    //and its L1C carrier phase, aligned to C/A's (+1/4 cycle), less its C/A's:
    //the fraction of a cycle (its mean, -0.5..0.5), 0 if the alignment's right
    std::map<SatId,double> l1c_phase_vs_ca;
    //and the epochs each satellite had both (C/A's and L1C's usable), and of
    //those how many had C/A's carrier on its L1C pilot's (StreamConfig::l1c_aiding)
    std::map<SatId,int> l1c_both_epochs,l1c_aided_epochs;
    //realtime receiver: stretches of the input that were copies of earlier
    //samples (StreamConfig::blank_repeats), and the seconds blanked
    int repeats_blanked=0;
    double blanked_seconds=0;
    std::vector<SatId> predicted;//warm start
    //(StreamConfig::base_feed) each RTK epoch: rover sample, mode, position
    //(ECEF), the ratio
    struct RtkSol
    {
        long long sample=0;
        int mode=0;
        double x[3]={0,0,0};
        double ratio=0;
        int dd=0;
    };
    std::vector<RtkSol> rtk;
    std::map<SatId,double> multipath;//m rms: each satellite's measured at the end (StreamConfig::multipath_window)
    std::map<int,int> sbas_messages;//messages decoded from each SBAS satellite (PRN)
    int sbas_fixes=0;                //fixes that used SBAS corrections
};

//runs the receiver on a wav recording. port of run_gps_receiver.m with the
//Galileo bits of gal_test.m. returns false and sets error on failure.
//all printing goes through log
bool run_receiver(const ReceiverConfig &config,ReceiverResult &result,std::string &error,const std::function<void(const std::string&)> &log);

}

#endif
