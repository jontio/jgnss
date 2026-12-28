#ifndef GNSS_WAV_IQ_WRITER_H
#define GNSS_WAV_IQ_WRITER_H

//Writes 16 bit IQ (I left, Q right) to a wav file laid out as SDRconnect
//writes its IQ recordings: RIFF WAVE, a 28 byte JUNK chunk, a 16 byte PCM
//fmt chunk (2 channels, 16 bits), then the data from byte 80 on. (Or 8 bit,
//unsigned as WAV's 8 bit PCM is, for an RTL-SDR's samples: bits=8.) The JUNK
//chunk is the room for RF64's ds64 chunk (EBU Tech 3306): a recording that
//passes 4 GB (2 min 14 s at 8 MS/s) is made RF64 when it's closed, nothing
//moved. (SDRconnect's own sizes are off: its RIFF size is the data's, and
//its data size 36 bytes more than there is. These are right.)
//
//The comment, if there is one, goes in a LIST INFO chunk (ICMT) after the
//data, where programs that read the samples don't look: gnss_recorder
//puts the start (UTC) and the centre frequency there, so a renamed
//recording still has them (WavIqReader::start_utc, centre_hz).
//
//While recording the sizes are 0xFFFFFFFF, "not known yet", which
//WavIqReader takes as up to the end of the file: a recording that was
//never closed (the recorder killed, the computer stopped) still plays,
//and wav_iq_repair sets its sizes.

#include <cstdint>
#include <cstdio>
#include <string>

namespace gnss {

class WavIqWriter
{
public:
    WavIqWriter()=default;
    ~WavIqWriter();
    WavIqWriter(const WavIqWriter&)=delete;
    WavIqWriter &operator=(const WavIqWriter&)=delete;

    //16, or 8: unsigned 8 bit samples (an RTL-SDR's as they come). Set
    //before open
    int bits=16;
    bool open(const std::string &filename,double fs,std::string &error);
    //n IQ pairs, interleaved (16 bit files)
    bool write(const int16_t *iq,size_t n,std::string &error);
    //n IQ pairs of unsigned 8 bit samples, interleaved (8 bit files)
    bool write_u8(const uint8_t *iq,size_t n,std::string &error);
    //written after the data when it's closed ("" for none)
    std::string comment;
    //the comment, and the sizes (RF64 over 4 GB)
    bool close(std::string &error);
    bool is_open() const {return fp!=nullptr;}
    long long samples() const {return n_samples;}
    //the header's bytes: the data starts there
    static constexpr long long header_bytes=80;
    //(the size past which it's made RF64, 4 GB less a byte: less for tests)
    long long rf64_over=0xFFFFFFFFLL;
    bool made_rf64=false;

private:
    FILE *fp=nullptr;
    std::string name;
    long long n_samples=0;
};

//sets the sizes of a recording that was never closed (the data up to the
//end of the file, less any part of a sample): RF64 over 4 GB if it has the
//JUNK chunk's room, else 0xFFFFFFFF. samples is how many there are
bool wav_iq_repair(const std::string &filename,long long &samples,bool &made_rf64,std::string &error,long long rf64_over=0xFFFFFFFFLL);

}

#endif
