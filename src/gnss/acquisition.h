#ifndef GNSS_ACQUISITION_H
#define GNSS_ACQUISITION_H

#include "noncoherent_search.h"
#include "types.h"
#include "wav_iq_reader.h"

#include <atomic>
#include <cmath>
#include <functional>
#include <string>
#include <array>
#include <vector>

namespace gnss {

struct AcquisitionSettings
{
    int prns_per_correlation=5;//GPS 5, GAL 1
    int number_of_blocks=6;    //GPS 6, GAL 2
    double max_freq_offset_to_try_in_hz=20000;
    double center_freq_offset_in_hz=0;//find_detectable_svs_fast searches about this (the tuner offset)
    bool use_pilot=true;       //GAL
    long long start_sample=1;

    static AcquisitionSettings defaults(System system);
};

struct AcquisitionResult
{
    std::vector<SatId> detected;     //strongest first
    std::vector<double> correlation; //summed correlation for PRN 1..max
    //the best block's search result for each PRN (find_detectable_svs_fast),
    //so a channel can start tracking without searching again
    std::vector<double> best_freq;
    std::vector<int> best_chip;      //1 based full rate sample in the block
    std::vector<double> best_corr;
    std::vector<long long> best_block_offset;//samples from the start of the searched samples
};

//brute force 2D search of every PRN of a system to see which satellites are
//in the recording. port of find_detectable_svs.m and the search in gal_test.m.
//detected svs are more than 3 scaled MADs above the median.
AcquisitionResult find_detectable_svs(WavIqReader &reader,System system,const AcquisitionSettings &settings,const std::function<void(const std::string&)> &log=nullptr);

//the same search on samples in memory using the decimated FastSearch (for the
//realtime receiver). needs samples_needed() samples
//pool (optional) does the PRNs in parallel
class ParallelFor;
AcquisitionResult find_detectable_svs_fast(const std::complex<float> *samples,size_t n,double Fs,System system,const AcquisitionSettings &settings,ParallelFor *pool=nullptr);
size_t acquisition_samples_needed(double Fs,System system,const AcquisitionSettings &settings);

//What the search's guard saw (sky_select): with more than half the PRNs
//searched found, the noise isn't like noise, and only those over floor (the
//PRNs' best peaks' median, plus 5 times their spread) are kept. median and
//floor are set only then
struct SkyNoise
{
    bool not_noise=false;
    double median=NAN,floor=NAN;
};

//The sensitive satellite search (the realtime receiver's): ns prepared on the
//samples, every PRN's highest few peaks over its window, then strongest
//first each one that isn't explained by a stronger satellite's
//cross-correlation (NoncoherentSearch::cross_snr; for GPS: Galileo's 4 ms
//codes hardly cross-correlate). A PRN whose highest is explained can still
//be found by its next. skip[prn-1]: don't search it (tracked already).
//Detections strongest first
//(log: told when the noise doesn't look like noise and it's stricter;
//noise: what the guard saw; stop: once it's set the PRNs not yet searched
//are left out, for a run that's ending)
std::vector<NoncoherentSearch::Result> search_sky(const NoncoherentSearch &ns,ParallelFor *pool,const std::vector<bool> &skip={},const std::function<void(const std::string&)> &log=nullptr,
                                                  SkyNoise *noise=nullptr,const std::atomic<bool> *stop=nullptr);
//the same in two steps: every PRN's highest few peaks (skipped ones empty),
//then the choosing. interferers: other L1 C/A signals found (SBAS, QZSS),
//strong ones whose cross-correlations can look like GPS satellites too
std::vector<std::vector<NoncoherentSearch::Result>> sky_peaks(const NoncoherentSearch &ns,ParallelFor *pool,const std::vector<bool> &skip={},const std::atomic<bool> *stop=nullptr);
std::vector<NoncoherentSearch::Result> sky_select(const NoncoherentSearch &ns,const std::vector<std::vector<NoncoherentSearch::Result>> &peaks,
                                                  const std::vector<bool> &skip={},const std::vector<NoncoherentSearch::Result> &interferers={},
                                                  const std::function<void(const std::string&)> &log=nullptr,SkyNoise *noise=nullptr);

//where a satellite should be: its PRN's search window about the frequency
//its orbit (an ephemeris or almanac, from an approximate position) and the
//oscillator's offset put it at (the channels' convention, as the search's)
struct SearchWindow
{
    int prn=0;
    double center_hz=0,half_hz=0;
};
//The satellites predicted in view searched for where they should be, each
//over just its window (one in chosen, the search's own finds, isn't searched
//again): found over threshold(false_alarm) less what a chosen satellite, one
//found here, or another signal (interferers) 10 dB or more stronger can put
//there (C/A: cross_snr, as sky_select). When the guard saw noise that isn't
//like noise (noise->not_noise), each has to be over the PRNs' median best
//peak too: what a PRN that isn't there reached over the whole window, where
//a window has far fewer cells. So a satellite the guard's floor left out
//(the many strong signals at the roof antenna had it keep only the
//strongest 9 or 10 GPS satellites, and 0 to 3 Galileo ones, of more than
//half the PRNs found) can still be found where it should be. Detections
//strongest first
std::vector<NoncoherentSearch::Result> search_predicted(const NoncoherentSearch &ns,const std::vector<SearchWindow> &windows,
                                                        const std::vector<NoncoherentSearch::Result> &chosen={},
                                                        const std::vector<NoncoherentSearch::Result> &interferers={},
                                                        const SkyNoise *noise=nullptr,double false_alarm=1e-3);
//GPS's search (ns) for other signals with C/A codes (SBAS PRNs 120..158 and
//QZSS 193..202, cacode) over a window: the peak of each one detected that
//the GPS satellites found (gps, and the stronger of these) don't explain as
//a cross-correlation (strong GPS satellites' are in every other PRN's
//search). A false alarm rate of 1e-4 each, as there are 49 of them
std::vector<NoncoherentSearch::Result> search_ca_others(const NoncoherentSearch &ns,ParallelFor *pool,const std::vector<int> &prns,double center_hz,double half_width_hz,
                                                        const std::vector<NoncoherentSearch::Result> &gps={});

//the oscillator offsets (Hz) that every satellite found leaves possible: each
//one's tuner-f is its Doppler plus the offset, and the Doppler is within
//+-max_doppler. False if none (or nothing found)
bool oscillator_window(const std::vector<NoncoherentSearch::Result> &found,double tuner,double max_doppler,double &lo,double &hi);

//what most of some values agree on: the largest group of them within +-tol
//of its median, if it has at least min_n and more than half of them. The
//oscillator's offset each satellite found (or tracked) gives, its measured
//less its predicted Doppler: a satellite's agree, and anything else (a
//cross-correlation, a line, noise) gives an offset of its own
struct Consensus
{
    bool ok=false;
    double value=NAN;   //the group's median
    int n=0;            //how many are in it
    int of=0;           //out of
    double spread=0;    //its largest distance from value
};
Consensus consensus(std::vector<double> values,double tol,int min_n);

//the oscillator offsets the most satellites found leave possible (as
//oscillator_window, over the largest group whose tuner-f are within
//2 max_doppler of each other: a stray find doesn't spoil it). False unless
//that group has min_n and more than half of what was found
bool oscillator_bound(const std::vector<NoncoherentSearch::Result> &found,double tuner,double max_doppler,int min_n,double &lo,double &hi,int *n=nullptr);

//the oscillator's offset and the receiver's velocity (east and north, m/s)
//that most satellites agree on, for a receiver that can be moving (a car, a
//plane at 300 m/s: up to 1.6 kHz on a satellite ahead or behind): each
//one's measured less predicted Doppler (a still receiver's) is the offset
//plus its direction's east and north parts times the velocity over L1's
//wavelength. Every 3 of them is tried (the speed up to max_speed), the one
//the most fit within tol is fitted again by least squares from those that
//fit, if at least min_n and more than half of them. rows: east, north (of
//the unit vector to the satellite), and the offset it gives
struct OscVelocity
{
    bool ok=false;
    double osc=NAN;
    double v[2]={0,0};  //east, north (m/s)
    int n=0,of=0;
    double rms=0;       //Hz, of those that fit
};
OscVelocity osc_velocity_fit(const std::vector<std::array<double,3>> &rows,double tol,int min_n,double max_speed);

}

#endif
