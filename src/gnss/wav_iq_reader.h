#ifndef GNSS_WAV_IQ_READER_H
#define GNSS_WAV_IQ_READER_H

#include "types.h"

#include <cstdio>
#include <string>
#include <vector>

namespace gnss {

//reads blocks of IQ samples from a 16 bit stereo wav file (I left, Q right)
//as written by SDRuno, SDRconnect or gnss_recorder. Only the requested block
//is read from disk. Values are scaled like Octave's audioread (int16/32768).
//8 bit ones (unsigned, as WAV's 8 bit PCM is: an RTL-SDR's samples as they
//come, gnss_recorder --rtlsdr's) are read too, as (b-127.5)/128
//Over 4 GB: RF64 (its ds64 chunk's sizes), or a RIFF whose 32 bit sizes are
//0, 0xFFFFFFFF or went round (the data then goes to the end of the file,
//as it does for a recording that was never finished).
//port of octave/gps/wav_iq_reader_class.m
class WavIqReader
{
public:
    WavIqReader()=default;
    ~WavIqReader();
    WavIqReader(const WavIqReader&)=delete;
    WavIqReader &operator=(const WavIqReader&)=delete;

    //returns false and sets error() on failure
    bool open(const std::string &filename);
    void close();

    //first_sample is 1 based like Octave. returns false if past the end
    bool read(long long first_sample,size_t n,std::vector<cd> &out);

    double sample_rate() const {return fs;}
    long long total_samples() const {return total;}
    //16, or 8 for unsigned 8 bit samples (an RTL-SDR's)
    int bits() const {return sample_bits;}
    long long bytes_per_sample() const {return (sample_bits==8)?2:4;}
    const std::string &error() const {return err;}
    //a LIST INFO chunk's comment (ICMT), "" if none. gnss_recorder's has the
    //start (UTC) and the centre frequency: start_utc (YYYY, MM, DD, hh, mm,
    //ss.sss; false if not there) and centre_hz (NAN if not there)
    const std::string &comment() const {return cmt;}
    bool start_utc(int &Y,int &M,int &D,int &h,int &m,double &s) const;
    double centre_hz() const;
    //the data's length in bytes from the header's (32 bit, or RF64's ds64)
    //and how much of the file there is after the data chunk's header
    static long long data_bytes(bool rf64,bool have_ds64,unsigned long long ds64_data,unsigned int len32,long long rest);

private:
    FILE *fp=nullptr;
    double fs=0;
    long long total=0;
    long long data_offset=0;
    std::string err;
    std::string cmt;
    int sample_bits=16;
    std::vector<short> buf;
    std::vector<unsigned char> buf8;
};

}

#endif
