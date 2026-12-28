#ifndef GNSS_BIT_SYNC_H
#define GNSS_BIT_SYNC_H

#include "types.h"

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace gnss {

//uses 1khz bpsk points to form 50Hz nav data points and prn index for
//each 1khz bpsk point. port of bit_sync_class.m
class BitSync
{
public:
    BitSync();

    static const int bit_sync_matrix_col_size=20;//one bit is 20 points in CA gps

    std::vector<cd> bit_points;//nav bits (1 is made up of 20 prn points) only valid when prn_number==0
    std::vector<int> prn_numbers;//prn number (0..19 for each prn point)

    std::function<void(const std::string&)> log;//if set gets "bit sync change was x now y"

    void set_row_size(int rows);//number of bits to look over for bit/symbol timing
    bool update(const std::vector<cd> &points);//returns true if a bit was made
    bool synced() const {return row_start>=1;}//the bit timing is known (prn_numbers mean something)

    //false (default): exactly the Octave. true: counts only the transitions
    //between consecutive points over the last rows bits, and moves the bit
    //timing only when another column has at least 3 more transitions. The
    //Octave's can move the timing back and forth during long runs of the
    //same bit (such as the all zero reserved words of subframe 1), and each
    //move adds or loses a bit
    bool robust=false;

    //true: maximum likelihood bit sync (the fast channel's weak signal pull
    //in). Every 20 ms the energy |sum of 20 points|^2 of a bit starting at
    //each of the 20 places is worked out, and the bits start where it's
    //biggest once that's significant: a paired t test of its energies
    //against each other place's, over the last ml_window bits, of at least
    //ml_threshold. That only needs the frequency within a few Hz, not the
    //carrier phase. The timing only moves if another place beats it by as
    //much. It's the likelihood for weak signals with an unknown phase each
    //bit; about 25 bits are needed when strong (half the bits change sign)
    //and a few hundred at 20 dB-Hz
    bool ml=false;
    int ml_min_bits=10;
    double ml_threshold=5;
    int ml_window=500;
    double ml_t() const {return ml_last_t;}//the last test's t (against the runner up)
    int ml_bits() const {return (int)ml_frames;}

    //start again (a new lock: the bits can be anywhere)
    void reset();
    //the bits start where something else says: the last point given was the
    //place'th (0..19) of its bit
    void force_place(int place);

private:
    //ml: the last 40 points, and each 20 ms frame's 20 energies
    std::array<cd,40> ml_ring;
    int ml_fill=0;
    std::vector<std::array<double,20>> ml_e;
    size_t ml_pos=0,ml_frames=0;
    double ml_sum[20]={};
    double ml_cross[20][20]={};
    double ml_last_t=0;
    void ml_frame();
    void ml_decide();

    std::vector<uint8_t> trans;//robust: a transition (1) before each point of the last rows bits
    int trans_pos=0;
    int counts[20]={};
    int prev_bit=-1;
    int rows=25;
    std::vector<int> matrix;//rows x 20, row major
    int row=1;//1 based like the Octave
    int col=1;
    int row_start=0;
    cd bit_ave=0;
};

}

#endif
