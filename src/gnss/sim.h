#ifndef GNSS_SIM_H
#define GNSS_SIM_H

//A GPS L1 C/A, Galileo E1 and BeiDou B1C signal simulator with real
//navigation messages (GPS LNAV subframes 1..5, Galileo I/NAV pages and
//BeiDou B-CNAV1 frames) for testing. C++ version of
//octave/gps/test/make_test_signal.m, extended to Galileo, BeiDou and to full
//nav data. Models the light time with earth rotation, the sv clocks (with
//relativity, TGD, BGD and B1C's TGD), GST-GPS and BDT-GPS, the ionosphere
//(Klobuchar, NeQuick G or BDGIM), Doppler, the tuning offset and noise.
//
//GPS: signal = prn*symbol*exp(2 pi i phase) as the Octave (prn=2*cacode-1,
//symbol=1-2*bit). Galileo: signal = (E1-B*symbol - E1-C*CS25 chip)/sqrt(2)
//with the BOC(1,1) codes of SignalDef::code (symbol and CS25 chip are 1-2*bit,
//CS25 "0011100000001010110110010" starting on every 100 ms of GST).
//BeiDou (BDS-SIS-ICD-B1C 5.2): signal = data/2 + j*sqrt(3)/2*pilot, data =
//its BOC(1,1) code*symbol, pilot = its BOC(1,1) code*secondary code chip
//(the secondary code starting with each B-CNAV1 frame, on every 18 s of
//BDT, which is GPS time less 14 s plus BDT-GPS). QMBOC's BOC(6,1) part
//isn't sent.
//phase = -fL1*d_carrier - tuner_offset*t, so the true carrier phase in RINEX
//terms (cycles, growing with range) is fL1*d_carrier.

#include "almanac.h"
#include "ephemeris.h"
#include "sample_source.h"
#include "thread_pool.h"

#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace gnss {

//a stretch of a signal weaker: from..to seconds after the first sample,
//db dB down (fading behind trees, a passing blockage)
struct SimDip
{
    double from=0,to=0,db=0;
};

struct SimSat
{
    Ephemeris eph;  //its system and prn are in eph.sat
    double cn0=45;  //dB-Hz (Galileo: the total of E1-B and E1-C)
    //no signal from off_from to off_to seconds after the first sample (a
    //blockage: a building, a bridge)
    double off_from=-1,off_to=-1;
    //the C/N0 going down fade_rate dB/s from fade_from s (after the first
    //sample) to fade_to dB-Hz (a satellite setting or going behind trees)
    double fade_from=-1,fade_rate=0,fade_to=0;
    std::vector<SimDip> dips;
    //multipath: a reflection mp_amp times the direct signal's amplitude whose
    //path is mp_delay m longer and growing mp_rate m/s. Its phase against the
    //direct signal goes round every lambda/mp_rate seconds (0.19 m/mp_rate),
    //and so does the code tracking error it causes (for a reflection less
    //than a correlator spacing away: up to about mp_amp*mp_delay/(1-mp_amp))
    double mp_amp=0,mp_delay=0,mp_rate=0;
    //its C/A carrier turned over (the signal times -1, half a cycle) at each
    //of these times, s after the first sample: a stand-in for a receiver's
    //loop slipping half a cycle. SimTruth's phase has the half cycle in it
    //from then, so a base made from the truth sees it too, and to RTK the
    //phase is as one that hadn't slipped. (Not its L1C's)
    std::vector<double> flips;
    //where the satellite really is and its clock against its broadcast
    //ephemeris: m (ECEF) and m (its clock clock_error/c ahead), which SBAS
    //corrects (SimScenario::sbas_prn)
    double orbit_error[3]={0,0,0};
    double clock_error=0;
    //(GPS) a new ephemeris from eph_new_from seconds after the first sample:
    //the subframes starting then on are made from eph_new, as a satellite
    //starts sending a new one every 2 hours. The signal is still eph's
    //satellite: eph_new should be its orbit too (a new IODE, say)
    Ephemeris eph_new;
    double eph_new_from=-1;
    //L1C (IS-GPS-800J: GPS III, and every QZSS satellite) sent too (l1c), or
    //alone (l1c_only: no C/A, as QZS-1R, QZS-6 and QZS-7). Its pilot at
    //C/A's power and a quarter of a dB more, its data 4.5 dB below C/A (the
    //ICD's minimum levels), its pilot's TMBOC BOC(6,1) chips left out (as a
    //receiver's 8 MHz sees them), a quarter cycle from C/A (in phase with
    //P(Y)), with CNAV-2 made from eph (its toe a multiple of 300 s; 1200 s
    //with LNAV too). eph's isc_l1cp and isc_l1ca (s; NAN as 0) are sent, and
    //are each code's offset in the satellite's time from the LNAV clock's
    //(t_SV-TGD): C/A's ISC_L1CA (which LNAV users leave out), L1C's ISC_L1CP
    bool l1c=false,l1c_only=false;
    //its CNAV-2's subframe 2 a stand-in, as GPS III's were in November 2026
    //while L1C wasn't in service: the reference orbit (every field 0), toe 0
    //of week 0, its ISCs 0, the same on every satellite
    bool cnav2_standin=false;
    //(tests) cycles added to its L1C's carrier: 0 is in phase with P(Y), as
    //real satellites are; a quarter is where a lock on its C/A's own signal
    //in the L1C channel would sit, which the receiver mustn't take for its
    //pilot (StreamConfig::l1c_aiding)
    double l1c_phase=0;
    double l1c_phase_from=0;//(and from this many seconds after the first sample,
    double l1c_phase_ramp=0;//reached over this many: its pilot's PLL follows that without losing its lock)
};

struct SimScenario
{
    double Fs=8000000;
    double duration=40;      //seconds
    int week=2129;           //GPS week of t0
    double t0=81507;         //GPS time of week of the first sample
    double rx_lla[3]={-36.8485,174.7622,50};//where the receiver is at the first sample
    //the receiver moving: a constant velocity (m/s east, north, up) plus an
    //east-west swing of this amplitude (m) and period (s)
    double rx_vel_enu[3]={0,0,0};
    double rx_swing=0,rx_swing_period=20;
    //(and all that only from this many seconds on: still until then)
    double rx_move_after=0;
    //(>0) and getting up to that speed smoothly over this many seconds, as a
    //car pulls away (the swing too), rather than all at once
    double rx_ramp=0;
    double tuner_offset=-11000;//as the receiver's --tuner-offset (the LO is 11 kHz below L1)
    //Hz the LO is from where the sample clock puts it (an SDR's synthesizer
    //rounding): it moves every carrier and not the codes, so code minus
    //carrier grows 0.19 m/s a Hz on every satellite
    double lo_error=0;
    //an SDR's crystal ppm parts per million fast, drifting ppm_drift ppm a
    //second: it clocks the samples and makes the LO, so the samples' clock
    //(u = sample/Fs) runs ahead of true time and the LO turns at
    //(L1+tuner_offset)(1+ppm 1e-6). In the receiver's terms every carrier
    //is about -ppm*1575.42 Hz off (its oscillator offset), the codes run ppm
    //slow, and its clock gains ppm us a second
    double ppm=0,ppm_drift=0;
    //true time less the samples' clock at u seconds of samples (s), true
    //time there, and dt/du
    double clock_offset(double u) const {const double e=1e-6*ppm;return -(e*u/(1+e))-0.5e-6*ppm_drift*u*u;}
    double true_t(double u) const {return u+clock_offset(u);}
    double clock_rate(double u) const {return 1/(1+1e-6*ppm)-1e-6*ppm_drift*u;}
    //and the samples' clock at true time t (its inverse)
    double sample_t(double t) const {return t*(1+1e-6*ppm)+0.5e-6*ppm_drift*t*t;}
    //a DC offset on I and Q, in the noise's rms on each (before quantizing)
    double dc_offset[2]={0,0};
    //a CW line (a spur, an interferer) cw_hz from the samples' centre, its
    //power cw_dbhz over the noise's density (none if not finite)
    double cw_hz=0,cw_dbhz=-INFINITY;
    std::vector<SimSat> sats;
    //the receiver's L1C later than its C/A by this (s): a front end delays a
    //BOC signal and a BPSK one differently
    double l1c_rx_delay=0;
    IonoParams iono;         //GPS Klobuchar, also used for the delay of both systems
    UtcParams utc;           //GPS-UTC
    double gal_ai[3]={0,0,0};//Galileo NeQuick G coefficients (sent in word type 5)
    UtcParams gal_utc;       //GST-UTC (tot is t0t, wnt the GST week)
    GgtoParams ggto;         //GST-GPS (wn0G is the GST week)
    std::vector<Almanac> gps_almanac;
    std::vector<Almanac> gal_almanac;
    //BeiDou (B-CNAV1): BDT-GPS as page type 3 sends it (BGTO with GNSS ID 1:
    //wn0 is BDT's week, A0.. are BDT less 14 s minus GPS time), BDT-UTC
    //(page type 1: wnt and wn_lsf as GPS's numbering of BDT's weeks, as the
    //decoder gives them), BDGIM's coefficients (page type 1) and midi
    //almanacs (page type 4 sends one a frame in turn, page type 2 four at a
    //time as reduced ones). bds_pages: subframe 3's page type frame by
    //frame (round and round, the same for every satellite)
    BgtoParams bgto;
    UtcParams bds_utc;
    BdgimParams bds_iono;
    std::vector<Almanac> bds_almanac;
    std::vector<int> bds_pages={1,3,1,2,4};
    int gal_ioda=5;
    bool gal_almanac_fast=true;//all of word types 7..10 every sub-frame (at T0 7,9,11,13) instead of over two
    bool iono_delay=true;
    //the ionospheric delay: "nequick" (NeQuick G with gal_ai, worked out
    //every second and interpolated), "klobuchar" (with the GPS coefficients)
    //or "bdgim" (with bds_iono)
    std::string iono_model="nequick";
    //troposphere: the standard atmosphere's hydrostatic zenith delay with this
    //wet zenith delay (m), mapped with Chao's functions (not the receiver's
    //model, so it doesn't correct it exactly)
    bool tropo_delay=true;
    double tropo_zenith_wet=0.2;
    bool noise=true;
    unsigned seed=1;
    //an SDR program losing USB buffers and filling their place with the next
    //buffer (SDRconnect with an RSP1A did that with 50 ms buffers): the
    //repeat_len seconds of samples from each of these times (s after the first
    //sample) are a copy of the repeat_len seconds after them
    std::vector<double> repeat_at;
    double repeat_len=0.05;
    bool repeat_previous=false;//filled with the buffer before rather than after
    double scale=2000;       //int16 value = round(scale*signal), noise has unit power
    //a narrow front end, as an RTL-SDR's (the RTL2832U's decimation filter):
    //the signal and the noise band-limited to +-band_limit_hz (0: not; less
    //than Fs/2). They're made at 3 times Fs, filtered (a zero delay
    //Kaiser-windowed sinc, its stopband from Fs-band_limit_hz so nothing
    //folds into the band) and every third sample kept: the BOC signals'
    //spectra past Fs/2 are cut off, not folded in as they would be made at Fs
    double band_limit_hz=0;
    //unsigned 8 bit samples as an RTL-SDR's ((b-127.5)/128), the noise at
    //u8_rms LSB rms in each of I and Q, instead of 16 bit ones at scale
    bool u8=false;
    double u8_rms=25;
    //the ionosphere's delay is this times what its model (iono_model, with
    //the broadcast coefficients) says: something for SBAS's grid to correct
    double iono_scale=1;
    //SBAS (sbas.h): a geostationary satellite over longitude sbas_lon
    //(degrees) sending PRN sbas_prn's code at sbas_cn0 with a message a
    //second (0 for none): the PRN mask (the GPS satellites), fast and long
    //term corrections for their clock and orbit errors (SimSat::clock_error,
    //orbit_error), and the ionosphere's vertical delays on its grid near the
    //receiver (the scaled model's)
    int sbas_prn=0;
    double sbas_lon=143.5;
    double sbas_cn0=42;
    //(its grid's points are those within 20 degrees of latitude and 30 of
    //longitude of here, degrees: NAN, the receiver. Elsewhere, its service
    //area leaves the receiver out)
    double sbas_grid_lat=NAN,sbas_grid_lon=NAN;
    std::vector<SimDip> sbas_dips;//(its C/N0's dips)
    //m: its network time less GPS time, in all of its clock corrections
    //(SouthPAN's isn't tied to a time laboratory). Its PRN mask has the GPS
    //satellites only, as real L1 SBAS's do: QZSS's are out by this
    double sbas_network_time=0;

    //6 GPS and 4 Galileo satellites over Auckland. t0 is 3 s before the start
    //of a GPS frame whose subframe 4 is page 18 (ionosphere and UTC) and
    //whose subframe 5 pages (18, then 19 in the next frame) are almanacs of
    //two of the satellites, and of a Galileo sub-frame. So in about 30 s both
    //systems give ephemerides, and also almanacs
    static SimScenario standard();
    //a QZSS satellite (PRN 193..202) on an inclined geosynchronous orbit
    //like QZSS's (e 0.075, i 43 degrees, perigee at 270), placed as high
    //over the receiver at t0 as it goes, toe 79200 (a multiple of 1200 s, for
    //LNAV and CNAV-2), as test_qzss had it
    void add_qzss(int prn,double cn0,bool l1c,bool l1c_only);

    //standard() with n_bds of BeiDou's MEOs (C19..) spread over the sky as
    //well (or instead, gps_gal false), BDT-GPS 25 ns, the BDGIM coefficients
    //broadcast on 2026-11-26 (and BDGIM for everyone's ionosphere), 60 s long
    static SimScenario with_beidou(int n_bds=6,bool gps_gal=true);

    //puts every broadcast value through its encoder and decoder so the
    //scenario holds exactly what the receiver can decode. standard() does this
    void quantize();

    //moves the scenario dt seconds on (a multiple of 1200 s: every toe and
    //toc stays whole, and the GPS frames as they were) with the same sky:
    //t0, each ephemeris's toe and toc (and week), and its node turned with
    //the earth. The almanacs are made again for the new time. Across the
    //end of a week: shift_time(523200) puts standard()'s t0 93 s before it
    void shift_time(double dt);

    //the scenario's ephemerides, ionosphere, UTC and GST-GPS as a store
    EphemerisStore store() const;
    void receiver_ecef(double xyz[3]) const;
    //where the receiver is t seconds after the first sample (ECEF), and its velocity
    void receiver_ecef_at(double t,double xyz[3],double vel[3]=nullptr) const;
    //satellite elevation (degrees) at GPS time of week tow
    double elevation(size_t sat_index,double tow) const;
};

//what the signal of one satellite is at a sample
struct SimTruth
{
    double tsv=0;        //the sv's own (uncorrected) transmission time, GPS TOW (GPS), GST TOW (Galileo) or BDT TOW (BeiDou)
    double tau=0;        //geometric light time (with earth rotation), s
    double iono=0;       //ionospheric delay of the code, s (the carrier is advanced by the same)
    double tropo=0;      //tropospheric delay of code and carrier, s
    double dtsv=0;       //sv clock offset the receiver should correct by (af0.., relativity, -TGD or -BGD), s
    double ggto=0;       //GST-GPS (Galileo) or BDT-GPS less 14 s (BeiDou), s
    double doppler=0;    //Hz (no tuner offset)
    double phase=0;      //true carrier phase in RINEX terms, cycles: fL1*(tau-iono+tropo-dtsv-ggto)
    //what the receiver measures with the scenario's crystal (SimScenario::ppm;
    //both as above without one): the Doppler on its samples' clock (Hz, no
    //tuner offset: doppler less its oscillator offset), and how far its
    //samples' clock is ahead of true time (s)
    double rx_doppler=0;
    double rx_clock=0;
    double sat_ecef[3]={0,0,0};//at transmission (rotated to the earth frame at reception)
    double elevation=0,azimuth=0;//degrees
};

class SimSource:public SampleSource
{
public:
    explicit SimSource(const SimScenario &scenario,int threads=0);
    ~SimSource();
    double sample_rate() const override {return sc.Fs;}
    size_t read(cf *out,size_t n) override;
    std::string description() const override {return "simulated signal";}

    const SimScenario &scenario() const {return sc;}
    long long total_samples() const {return total;}

    //samples are 1 based, the same as the receiver's sample numbers
    SimTruth truth(size_t sat_index,long long sample) const;
    //the index truth and true_symbol take for satellite sat_index's L1C
    //(its code's time is L1C's), -1 if it sends none
    long long l1c_signal(size_t sat_index) const;
    double true_tsv(size_t sat_index,long long sample) const {return truth(sat_index,sample).tsv;}
    //GPS time of week at a sample
    double true_time(long long sample) const {return sc.t0+sc.true_t((sample-1)/sc.Fs);}
    //the data symbol (+-1) a satellite sends at its transmission time tsv
    //(as SimTruth::tsv), 0 if outside the message
    int true_symbol(size_t sat_index,double tsv) const;
    void true_position(long long sample,double xyz[3],double vel[3]=nullptr) const {sc.receiver_ecef_at(sc.true_t((sample-1)/sc.Fs),xyz,vel);}

    //the samples from sample first (0 based) without moving the read
    //position. any order and size gives the same samples
    void generate(long long first,size_t n,cf *out) const;

private:
    struct SatData;
    SimScenario sc;
    std::vector<std::unique_ptr<SatData>> sat;
    std::unique_ptr<SatData> geo;  //the SBAS satellite (SimScenario::sbas_prn)
    std::vector<const SatData*> gen;//every signal generated: sat and geo
    std::unique_ptr<ParallelFor> pool;
    std::vector<float> gauss;//noise table
    long long next=0;//0 based index of the next sample
    std::map<long long,std::vector<cf>> copy_cache;//(SimScenario::repeat_at) the buffer copied, by its first sample
    long long total=0;
    //(band_limit_hz: the same scenario made at 3 Fs, unquantised, and the
    //filter: blh, 2*blm+1 taps; bl_noise the noise's power after it)
    std::unique_ptr<SimSource> fine;
    std::vector<float> blh;
    int blm=0;
    double bl_noise=1;
    bool raw_out=false;//(fine's: no quantising)
    void generate_plain(long long first,size_t n,cf *out) const;
    void generate_piece(long long first,size_t n,cf *out) const;
    void quantize(cf *out,size_t n,double noise_power) const;
};

}

#endif
