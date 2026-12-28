#ifndef GNSS_GALILEO_SECONDARY_SYNC_H
#define GNSS_GALILEO_SECONDARY_SYNC_H

#include "types.h"

#include <string>
#include <vector>

namespace gnss {

//Galileo E1 demodulated PRN points to bits. The pilot (E1-C) has no data, just
//the 25 chip CS25 secondary code repeating every 100ms, so this finds where
//it starts and whether the signal is inverted, lines the bits up with it and
//counts how many periods match (a lock check). The data signal (E1-B) carries
//the I/NAV symbols which aren't decoded yet.
//This is the post processing at the end of gal_test.m
struct GalileoBits
{
    std::vector<int> bits;//0/1 per PRN point, aligned to CS25 if pilot
    bool aligned=false;   //true if the pilot was aligned to CS25
    bool inverted=false;
    int loc=0;            //1 based start used, like the Octave
    int code_periods=0;   //pilot: number of whole CS25 periods after alignment
    int code_matches=0;   //pilot: how many of them are exactly CS25
    std::string error;
};

GalileoBits galileo_bits(const std::vector<cd> &prn_points,bool pilot);

//the CS25 secondary code as a string
extern const char *const galileo_cs25;

//"some data in 25 bit blocks" lines like gal_test.m prints
std::vector<std::string> galileo_25_bit_blocks(const std::vector<int> &bits);

}

#endif
