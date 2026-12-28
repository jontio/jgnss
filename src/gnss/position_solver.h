#ifndef GNSS_POSITION_SOLVER_H
#define GNSS_POSITION_SOLVER_H

#include "ephemeris.h"
#include "types.h"

#include <cmath>
#include <vector>

namespace gnss {

//one transmission time measurement from a channel
struct Measurement
{
    long long sample=0;//receiver time: the wav sample (1 based) the measurement is for
    double tsv=0;      //uncorrected sv transmission time t_s (s of GPS week, Galileo: GST)
    double ftsv=0;     //fractional part of tsv

    //raw observables (fast channels)
    double carrier=NAN;    //carrier phase (cycles, RINEX sign: grows with the range) with an arbitrary whole number of cycles
    double doppler=NAN;    //Hz (positive coming closer)
    double cn0=NAN;        //dB-Hz
    int lock_id=0;         //changes whenever the carrier phase ambiguity may have changed (lost lock etc)
    bool half_cycle=false; //true if the half cycle ambiguity of carrier is resolved
    bool usable=true;      //fast channels: the code is checked and settled (see ChannelSettings::settle_s), so use it
    int rough_gen=-1;      //BeiDou: its time is the receiver's rough time's, this try of it (FastChannel::set_rough_time), -1 not
    bool pilot_carrier=false;//GPS/QZSS C/A: its carrier is its satellite's L1C pilot's (FastChannel::set_pilot_ref)
};

struct SatMeasurements
{
    SatId sat;
    std::vector<Measurement> meas;
};

struct Solution
{
    long long sample=0; //epoch
    double x[4]={0,0,0,0};//ECEF x,y,z (m) and c*user clock bias (m)
    std::vector<SatId> sats;
    double hdop=NAN;
    double vdop=NAN;
    double gps_tow=NAN; //GPS time of week at the receiver for this epoch
    double isb=NAN;     //m: Galileo minus GPS receiver clock (solutions with both systems)
    double isb_bds=NAN; //m: BeiDou (BDT + 14 s) minus GPS receiver clock (solutions with BeiDou)
    int n_gps=0,n_gal=0,n_bds=0;
    double vel[3]={NAN,NAN,NAN};//ECEF velocity (m/s), from the Dopplers (realtime receiver)
    double clock_drift=NAN;     //m/s
    int sbas=0;                 //the SBAS satellite whose corrections it used (PRN), 0 for none
    int sbas_sats=0;            //satellites in it with SBAS clock and orbit corrections
    int n_l1c=0;                //satellites in it whose range was their L1C's (realtime receiver)
};

struct SolverSettings
{
    int gps_week=0;
    bool use_clock_correction=true;
    bool use_relativistic_correction=true;
    bool use_tgd_correction=true;
    bool use_sagnac_correction=true;
    bool use_ionospheric_correction=true;
    bool use_tropospheric_correction=true;//solve_pvt only (the Octave port has none)
};

//least squares position solution for every epoch that has at least 4
//satellites with a transmission time. port of solve_positions.m. Epochs are
//matched by receiver sample rather than block number
std::vector<Solution> solve_positions(const std::vector<SatMeasurements> &sats,const EphemerisStore &store,const SolverSettings &settings,std::string &warnings);

}

#endif
