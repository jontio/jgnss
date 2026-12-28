#ifndef GNSS_SAMPLE_SOURCE_H
#define GNSS_SAMPLE_SOURCE_H

#include "fast_search.h"
#include "sample_numbering.h"
#include "wav_iq_reader.h"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace gnss {

//somewhere IQ samples come from: a wav file, raw IQ from a file or stdin, or
//a TCP socket. read() blocks until it has n samples or the end of the input
class SampleSource
{
public:
    virtual ~SampleSource()=default;
    virtual double sample_rate() const=0;
    //returns how many samples were read. 0 means the end of the input
    virtual size_t read(cf *out,size_t n)=0;
    //true for things like stdin and TCP that can't go faster than real time
    virtual bool is_live() const {return false;}
    //live samples being received now, so their time is the system clock's: an
    //SDR. (stdin and TCP are taken to be too; the simulator's and the tests'
    //sources, given in StreamConfig::source, aren't unless they say so)
    virtual bool clock_is_now() const {return false;}
    virtual std::string description() const=0;
    const std::string &error() const {return err;}
    //(from another thread) a read() waiting for samples gives up: it returns
    //what it has, 0 if nothing, as at the end of the input, and so does every
    //read() after. For the inputs that can go silent for ever with nothing
    //to say so (stdin, TCP), whose read() otherwise kept the receiver's
    //reader thread, and so its stop, waiting until the other end closed
    virtual void interrupt() {}
    //(from the reader's thread) lines for the log the input has to say as
    //it goes, each said once: an SDR's sample numbering (sample_numbering.h).
    //all: whatever it's still adding up, at the end
    virtual std::vector<std::string> take_notes(bool all=false) {(void)all;return {};}

protected:
    std::string err;
};

enum class SampleFormat
{
    S16,//signed 16 bit I,Q (SDRuno wav, rx_sdr -F CS16)
    U8, //unsigned 8 bit I,Q (rtl_sdr, rtl_tcp)
    F32 //32 bit float I,Q (SDR++, GNU Radio)
};

bool parse_sample_format(const std::string &text,SampleFormat &format);

//16 bit stereo wav. first_sample is 1 based
class WavSource:public SampleSource
{
public:
    bool open(const std::string &filename,long long first_sample=1,long long max_samples=-1);
    double sample_rate() const override {return reader.sample_rate();}
    size_t read(cf *out,size_t n) override;
    std::string description() const override {return "wav file "+name;}
    long long total_samples() const {return reader.total_samples();}

private:
    WavIqReader reader;
    std::string name;
    long long next=1;
    long long end=0;
    std::vector<cd> buf;
};

//raw interleaved IQ from a file or stdin ("-")
class RawSource:public SampleSource
{
public:
    ~RawSource();
    bool open(const std::string &filename,SampleFormat format,double sample_rate);
    double sample_rate() const override {return fs;}
    size_t read(cf *out,size_t n) override;
    bool is_live() const override {return is_stdin;}
    std::string description() const override {return is_stdin?"raw IQ from stdin":"raw IQ file "+name;}
    //(stdin on POSIX: its read waits in poll(), 0.2 s at a time, so this is
    //seen. On Windows, whose pipes can't be polled, a pipe (stdin's, or one
    //named as the file) is read with ReadFile, and a read waiting in it is
    //cancelled here (CancelSynchronousIo))
    void interrupt() override;

private:
    FILE *fp=nullptr;
    bool is_stdin=false;
    std::string name;
    SampleFormat format=SampleFormat::S16;
    double fs=0;
    std::vector<unsigned char> buf;
    std::atomic<bool> stopped{false};
#ifdef _WIN32
    void *pipe_handle=nullptr;     //(a pipe's handle, read with ReadFile; null: not a pipe)
    std::mutex reading_mutex;      //(guards reading_thread)
    unsigned long reading_thread=0;//(the thread id in a pipe's read(), 0 none)
#endif
};

//raw interleaved IQ from a TCP server (e.g. rtl_tcp, or anything that
//serves raw samples). connects to host:port
class TcpSource:public SampleSource
{
public:
    ~TcpSource();
    bool open(const std::string &host_port,SampleFormat format,double sample_rate);
    double sample_rate() const override {return fs;}
    size_t read(cf *out,size_t n) override;
    bool is_live() const override {return true;}
    std::string description() const override {return "TCP "+name;}
    //(its read waits in poll(), 0.2 s at a time, so this is seen)
    void interrupt() override {stopped=true;}

private:
    long long sock=-1;
    std::string name;
    SampleFormat format=SampleFormat::S16;
    double fs=0;
    std::vector<unsigned char> buf;
    size_t buf_have=0;
    std::atomic<bool> stopped{false};
};

//makes another source go no faster than real time (to try out live use
//with a file)
class PacedSource:public SampleSource
{
public:
    explicit PacedSource(std::unique_ptr<SampleSource> src):src(std::move(src)){}
    double sample_rate() const override {return src->sample_rate();}
    size_t read(cf *out,size_t n) override;
    bool is_live() const override {return true;}
    std::string description() const override {return src->description()+" at real time speed";}
    void interrupt() override {src->interrupt();}
    std::vector<std::string> take_notes(bool all=false) override {return src->take_notes(all);}

private:
    std::unique_ptr<SampleSource> src;
    bool started=false;
    std::chrono::steady_clock::time_point t0;
    long long total=0;
};

//interpolates another source's samples by a whole factor, for an SDR too
//slow for the tracking's one-sample early and late correlators: at an
//RTL-SDR's 2.4 MS/s a sample is 0.43 chip, past the band-limited BOC(1,1)
//peak's zero crossing (0.36 chip), so the BOC code loop settles 0.2 chip off.
//x3 (7.2 MS/s) makes it 0.14 chip, as the RSP1A's 8 MS/s gives 0.13, and the
//rest of the receiver runs as it does at 8 MS/s. (x2 isn't enough: the BOC
//side peak check's taps would read a side peak as the main one.)
//The low pass is a Kaiser-windowed sinc (60 dB) passing up to 0.458 of the
//input rate (1.1 MHz at 2.4 MS/s) and stopping the images from 0.542 of it
//(1.3 MHz), split into factor phases that each sum to 1. Its delay, (taps-1)/2
//output samples (9.1 us at 7.2 MS/s), is the same for every satellite, so the
//receiver clock takes it. An exactly zero input sample (a gap the channels
//coast over) comes out, after the delay, as factor exact zeros: a gap stays a
//gap, factor times as long. The output doesn't depend on how reads are split.
//Only used when asked for (StreamConfig::upsample): nothing else changes
class UpsampleSource:public SampleSource
{
public:
    UpsampleSource(std::unique_ptr<SampleSource> src,int factor);
    double sample_rate() const override {return src->sample_rate()*factor;}
    size_t read(cf *out,size_t n) override;
    bool is_live() const override {return src->is_live();}
    bool clock_is_now() const override {return src->clock_is_now();}
    std::string description() const override;
    void interrupt() override {src->interrupt();}
    std::vector<std::string> take_notes(bool all=false) override {return src->take_notes(all);}
    int upsample_factor() const {return factor;}
    //the low pass (factor*taps_per_phase long), and its delay in input samples
    //that the zeros are put after
    static std::vector<float> design(int factor);
    const std::vector<float> &filter() const {return h;}
    int zero_delay() const {return delay;}

private:
    std::unique_ptr<SampleSource> src;
    int factor=1;
    int tpp=0;               //taps per phase
    int delay=0;             //input samples
    std::vector<float> h;    //the low pass
    std::vector<float> ph;   //by phase: ph[p*tpp+k]=h[p+factor*k], each phase summing to 1
    std::vector<cf> w;       //the input: the last hist samples, then the new ones
    size_t hist=0;           //max(tpp-1,delay): what's kept between reads
    std::vector<float> xr,xi;//w's real and imaginary parts
    std::vector<float> ar,ai;//sums for a block of outputs
    std::vector<cf> pend;    //output not handed out yet
    size_t pend_at=0;
    //the outputs for w[first..first+count) into dst (count*factor of them)
    void run(size_t first,size_t count,cf *dst);
};

//takes out a DC offset strong enough to matter: one over min_dbhz as a line
//(its power over the noise's density) correlates with every C/A code at
//its 1 kHz lines about 30 dB down, which a channel can lock onto. The mean
//is worked out over blocks of a tenth of a second (exact zeros, a gap, left
//out) and averaged over about a second, and each block has the mean the
//blocks before it give taken out: so the output doesn't depend on how the
//reads are split. Exact zeros stay zeros (and a sample the subtraction
//makes exactly zero is moved off it). An RSP's API takes its DC out itself
//(sdrplay_source.cpp); an RTL-SDR's R820T (low IF) leaves about 34 dB-Hz;
//a zero IF SDR's can be far more
class DcBlockSource:public SampleSource
{
public:
    explicit DcBlockSource(std::unique_ptr<SampleSource> src,double min_dbhz=40);
    double sample_rate() const override {return src->sample_rate();}
    size_t read(cf *out,size_t n) override;
    bool is_live() const override {return src->is_live();}
    bool clock_is_now() const override {return src->clock_is_now();}
    std::string description() const override {return src->description();}
    void interrupt() override {src->interrupt();}
    std::vector<std::string> take_notes(bool all=false) override {return src->take_notes(all);}
    //(for the log) how many samples had a DC taken out, and the largest
    //taken out (dB-Hz as a line)
    long long removed() const {return n_removed;}
    double max_dbhz() const {return max_db;}

private:
    std::unique_ptr<SampleSource> src;
    double min_dbhz=40;
    long long B=1;          //block length, samples
    long long at=0;         //samples read so far
    double sr=0,si=0,sp=0;  //this block's sums (re, im, power) over its n non-zero samples
    long long sn=0;
    bool have=false;        //an average yet
    double mr=0,mi=0,mp=0;  //the averages
    bool on=false;          //taking it out this block
    cf dc{0,0};
    long long n_removed=0;
    double max_db=-INFINITY;
    void end_block();
};

//(a test: --numbering-test) another source's samples handed over as an
//SDRplay RSP's API hands them to its callback, numbered, a burst of
//callbacks at a time timed by a host's clock made up from the samples, and
//through SampleNumbering (sample_numbering.h) as the live input takes them:
//zeros for the jumps it fills, held back while it decides. Into the
//numbering and the timing go the faults asked for (SPEC, key=value, comma
//separated; times in seconds of the input, lists with /):
//  n=1344 burst=96       samples a callback, callbacks the host gets at once
//  latency=0.002         s after a burst's last sample it gets it
//  start=N               the first sample number (default 10 s before the
//                        2^32 wrap)
//  mislabel=T/T...       the first callback of the burst at or after T
//                        numbered jump ahead (then back to the count)
//  jump=4128768 span=1   by how much, and for how many callbacks in a row
//  persist=1             the numbers don't go back: jump ahead from then on
//  stall=T:S/...         the host busy S seconds from T: the bursts made then
//                        get to it at T+S, at once
//  lose=T:MS/...         MS ms of the input really lost at T: left out, and
//                        the numbers jump over them
//A file input goes through it as through an RSP's, a run's outputs
//comparable with the plain file's
class NumberingTestSource:public SampleSource
{
public:
    explicit NumberingTestSource(std::unique_ptr<SampleSource> src):src(std::move(src)){}
    //(false and error() for a SPEC it can't read)
    bool configure(const std::string &spec);
    double sample_rate() const override {return src->sample_rate();}
    size_t read(cf *out,size_t n) override;
    bool is_live() const override {return src->is_live();}
    bool clock_is_now() const override {return src->clock_is_now();}
    std::string description() const override {return src->description()+" through the SDRplay sample numbering ("+spec_text+")";}
    void interrupt() override {src->interrupt();}
    std::vector<std::string> take_notes(bool all=false) override;
    const SampleNumbering &numbering() const {return num;}
    SampleNumbering &numbering() {return num;}

private:
    std::unique_ptr<SampleSource> src;
    std::string spec_text;
    unsigned int cb_n=1344;
    int burst=96;
    double latency=0.002;
    unsigned int start=0;
    bool start_given=false;
    long long jump=4128768;
    int span=1;
    bool persist=false;
    std::vector<double> mislabels;
    std::vector<std::pair<double,double>> stalls,losses;
    size_t next_mislabel=0,next_loss=0;
    SampleNumbering num{8e6};
    NumberingReport report{8e6,"the input"};
    bool set_up=false,ended=false;
    long long pos=0;          //input samples so far (those lost too): the true count
    long long offset=0;       //the numbers' persistent jump
    int mislabel_left=0;      //callbacks still to number jump ahead
    std::vector<cf> cbuf;
    std::vector<SampleNumbering::Piece> ready;
    size_t ready_at=0,piece_at=0;
    std::vector<std::string> notes;
    void next_burst();
};

//convert raw bytes of a format to samples
void convert_samples(const unsigned char *in,size_t n,SampleFormat format,cf *out);
size_t bytes_per_sample(SampleFormat format);

}

#endif
