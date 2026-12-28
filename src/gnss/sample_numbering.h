#ifndef GNSS_SAMPLE_NUMBERING_H
#define GNSS_SAMPLE_NUMBERING_H

//The SDRplay API numbers its samples, and a jump in the numbers between two
//callbacks can be samples lost (USB), which the input puts back as zeros so
//the time after them stays right. But the numbers aren't always the
//samples': under load on the mini PC (9 Dec) the API labelled a callback now
//and then 0x3F0000 (516 ms) ahead, and the next went back to the old count;
//the samples were all there, and the true numbers kept pace with the
//host's clock. Filled as lost, the 516 ms of zeros put every satellite's
//code out, the extra samples put the processing behind, and RTK lost its
//fix for minutes. (Earlier, one run's numbers jumped 1396 times by half a
//second, 720 s in 69 s, with nothing lost.)
//
//So a jump is only filled when it's real, and that's decided over the
//callbacks after it (holding their samples back meanwhile, so a real gap's
//zeros still go where the samples went missing):
//  - not filled if the numbers go back to the old count (the count the
//    samples received since the jump give);
//  - not filled if the host's clock says the time isn't there: the time
//    since the start, less the samples received, over the baseline (below),
//    falls short of half the jump at any callback after it. A real loss
//    leaves the time ahead by the whole jump for good; a jump with nothing
//    lost leaves it ahead only by what the API's holding back (it hands out
//    the samples it's held while the host was busy faster than real time
//    once it isn't). Half the jump is the midpoint between the two;
//  - filled, in full, once neither has happened for window_s of the host's
//    clock (and at once by what's been seen if the numbers jump again, or
//    the API restarts them, first).
//Nothing in it is the RSP's: the sample rate and each callback's size are
//all it needs. A jump of at most four callbacks is about the resolution of
//the clock's view (it times a callback's samples all at once, and the least
//lag moves by a callback or so from one second to the next): the clock
//doesn't judge it, and it's filled as the numbers say unless they go back.
//Held back, a jump's samples reach the receiver up to window_s late, a
//burst it takes like any other.
//
//The baseline: the least lag of the samples received behind the host's
//time since the start (the samples can't be handed over sooner than
//they're made: a lag below it is the new baseline at once). The host's
//clock and the SDR's don't run at quite the same rate, a few ppm apart, so
//it also moves up towards each second's least lag, by at most follow_ppm
//of the rate a second, a clock's drift. A jump being decided leaves it be.

#include <complex>
#include <string>
#include <vector>

namespace gnss {

class SampleNumbering
{
public:
    explicit SampleNumbering(double fs):fs(fs){}

    //what to do with a callback's samples
    struct Step
    {
        bool release=false;  //give out the samples held back: a jump decided
        long long fill=0;    //(released) zeros first, at the jump: samples lost
        bool hold=false;     //hold these back (after any held): a jump not decided
                             //yet. Else give them out, after any released
    };
    //a callback's first sample number and its n samples, the time now (s,
    //the host's steady clock) and whether the API says its numbers start again
    Step step(unsigned int first,unsigned int n,double now,bool reset);

    //the same, holding the samples here: what's ready to give out, in order,
    //is appended to ready (zeros: samples lost)
    struct Piece
    {
        std::vector<std::complex<float>> s;
        long long zeros=0;
    };
    void add(unsigned int first,std::vector<std::complex<float>> &&s,double now,bool reset,std::vector<Piece> &ready);
    //(the samples held back: at the end of the input they're given out as
    //they are)
    void flush(std::vector<Piece> &ready);
    long long held_samples() const;

    //forget the numbering (the samples left out at the start: counting
    //starts with the next callback; anything held is dropped)
    void restart();

    //each decision, as it's made (the caller takes them)
    struct Decision
    {
        double t=0;           //when the jump came (now's clock)
        double t_start=0;     //(s since the stream started)
        unsigned int first=0; //the callback's first sample number
        unsigned int expected=0;
        unsigned int n=0;
        long long jump=0;     //first - expected
        bool filled=false;    //samples lost: put back as zeros
        bool went_back=false; //(not filled) the numbers went back to the old count, else the clock said so
        double ahead=0;       //the least the time was ahead (samples) after it, over the baseline
    };
    std::vector<Decision> made;

    //jumps that weren't samples lost: how many, and the samples in them;
    //and those that were, filled
    long long renumbered_times=0,renumbered=0;
    long long filled_times=0,filled=0;
    //the first few not filled, for the log
    std::vector<Decision> first_jumps;
    std::string describe_jumps() const;

    //how long a jump's held back at most before it's filled
    double window_s=0.5;
    //the most the baseline follows the clocks' drift: a PC's crystal and
    //the SDR's are each within about 100 ppm
    double follow_ppm=200;

    //(the baseline now: samples the time since the start is ahead of what's
    //been received, at the least. For tests)
    double baseline() const {return base;}
    bool deciding() const {return pending;}

private:
    double fs;
    bool have_next=false;
    unsigned int next_num=0;
    bool started=false;
    double t0=0;
    long long accounted=0;//samples received and gaps filled since t0
    double base=0;              //the baseline (samples)
    bool base_have=false;
    double sec_t=0;             //when this second's least lag started
    double sec_min=0;           //its least lag so far
    bool sec_have=false;
    void follow(double now,double lag);
    //the jump being decided
    bool pending=false;
    Decision pend;
    unsigned int pend_old_next=0;//the old count's next number
    double pend_min=0;           //the least the time's been ahead since, over the baseline
    void decide(bool fill,bool went_back,Step &st);
    std::vector<Piece> held;
};

//the decisions for the log, as they come: the first said at once, then
//added up and said at most every every_s of the clock
class NumberingReport
{
public:
    explicit NumberingReport(double fs,const std::string &who="the RSP"):fs(fs),who(who){}
    double every_s=5;
    //times as hh:mm:ss UTC, or (since_start) as seconds since the stream
    //started (a replay's)
    bool since_start=false;

    //a decision and when its jump came (s since 1970, UTC)
    void add(const SampleNumbering::Decision &d,double utc);
    //the lines to say at time now (s, any steady clock) if they're due;
    //all: whatever's left
    std::vector<std::string> due(double now,bool all=false);

private:
    double fs;
    std::string who;
    struct Sum
    {
        int times=0;
        long long samples=0,least=0,most=0;
        double from=0,to=0;
        int went_back=0;
    };
    Sum kept,lost;
    bool said_any=false;
    double said_at=0;
    std::string when(double t) const;
};

}

#endif
