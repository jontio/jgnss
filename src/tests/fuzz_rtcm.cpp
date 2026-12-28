//libFuzzer harness for what comes in from an NTRIP caster: RTCM 3 bytes
//through the stream's framing (RtcmReader), every message reader, the epoch
//assembler (RtcmEpochs) and the RTK base feed (RtcmToBase), as the live
//receiver takes them. Nothing from the network should crash the receiver,
//read past a buffer, or put a non-finite number into the base's epochs.
//
//Clang only (cmake -DGNSS_FUZZ=ON -DCMAKE_CXX_COMPILER=clang++):
//  fuzz_rtcm CORPUS_DIR -max_total_time=600
//The first byte picks how the rest is used: bit 0 set, as messages each
//with a 2-byte length before it (no framing: the readers see anything);
//clear, as a byte stream in chunks of a size from bits 1..7 (framed: a
//real stream, CRCs and all; a recorded one makes a good corpus).

#include "../app/rtk_base.h"
#include "rtcm3.h"
#include "ephemeris.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace gnss;

static void finite_or_nan_ok(const RtkEpoch &e)
{
    //(C, L and S may be NaN for "none"; never infinite. freq must be sane)
    for(const RtkObs &o:e.obs)
    {
        if(std::isinf(o.C)||std::isinf(o.L)||std::isinf(o.S)||!(o.freq>1e9&&o.freq<2e9))
        {
            fprintf(stderr,"fuzz_rtcm: an RTK base obs with C %g L %g S %g freq %g\n",o.C,o.L,o.S,o.freq);
            abort();
        }
    }
    if(!std::isfinite(e.t)||(e.t<0)||(e.t>=604800+1))
    {
        fprintf(stderr,"fuzz_rtcm: an RTK base epoch at t %g\n",e.t);
        abort();
    }
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t *data,size_t size)
{
    if(size<1)return 0;
    const uint8_t mode=data[0];
    data++;
    size--;
    std::vector<std::vector<uint8_t>> msgs;
    auto feed=std::make_shared<BaseFeed>();
    feed->max_queue=100000;
    if(mode&1)
    {
        size_t i=0;
        while(i+2<=size)
        {
            size_t len=(((size_t)data[i]<<8)|data[i+1])&0x3FF;
            i+=2;
            if(len>size-i)len=size-i;
            msgs.emplace_back(data+i,data+i+len);
            i+=len;
        }
    }
    else
    {
        RtcmToBase tb(feed,"FUZZ",nullptr);
        RtcmReader rr;
        const size_t chunk=1+(mode>>1);
        for(size_t i=0;i<size;i+=chunk)
        {
            const size_t n=std::min(chunk,size-i);
            tb.push(data+i,n);
            rr.push(data+i,n);
            std::vector<uint8_t> m;
            while(rr.next(m))msgs.push_back(m);
        }
    }
    RtcmEpochs ep;
    ep.week_hint=2447;
    ep.tow_hint=(mode&2)?NAN:604790;//(near the week's end, now and then)
    for(const std::vector<uint8_t> &m:msgs)
    {
        (void)rtcm_type(m);
        RtcmMsm msm;
        if(rtcm_read_msm(m,msm))
            for(const RtcmObs &o:msm.obs)if(std::isinf(o.C)||std::isinf(o.L))abort();
        int st=0,type=0;
        uint32_t epoch=0;
        bool more=false;
        (void)rtcm_msm_header(m,type,st,epoch,more);
        double xyz[3],h=0;
        (void)rtcm_read_1006(m,st,xyz,h);
        std::string a,b,c;
        (void)rtcm_read_1033(m,st,a,b,c);
        Ephemeris e;
        (void)rtcm_read_1019(m,2447,e);
        (void)rtcm_read_1044(m,2447,e);
        (void)rtcm_read_1042(m,e);
        (void)rtcm_read_1046(m,2447,e);
        RtcmEpoch out;
        if(ep.push(m,out))finite_or_nan_ok(rtk_epoch_of(out));
    }
    RtcmEpoch out;
    if(ep.flush(out))finite_or_nan_ok(rtk_epoch_of(out));
    for(const RtkEpoch &e:feed->take())finite_or_nan_ok(e);
    return 0;
}
