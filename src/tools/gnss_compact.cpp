//gnss_compact: the compact correction stream (gnss/compact.h) off line:
//encode a base's RTCM 3 recording, decode a compact stream, measure a link
//with losses, and train the coder's tables.
//
//  gnss_compact encode IN.rtcm OUT.cpt [link options]
//  gnss_compact decode IN.cpt OUT.rtcm
//  gnss_compact measure IN.rtcm [link options] [--loss P] [--radio-packet B]
//      [--garbage P] [--split] [--seed N] [--joins K] [--out-rtcm F]
//      [--quiet]
//      encodes, sends it through a link that loses whole radio packets
//      (each of ours, cut into radio packets of up to B bytes, each lost
//      with probability P; P garbage bytes; the bytes in random pieces),
//      decodes, and checks every decoded value against the original's
//      (any difference is an error: there must be none). It says the
//      bytes a second, the epochs and cells decoded, how long a cell takes
//      to come back after a loss, and the join time of a rover switched on
//      at K places in the stream (the time until it has the base's
//      position and an epoch with every cell)
//  gnss_compact train OUT.cpp IN.rtcm... [link options]
//      the tables from these recordings (never the ones measured with)
//  link options: --rate B/s or a preset (air-0.3k ... sf12-125), --packet
//      BYTES (0: automatic), --every S, --refresh S, --no-eph, --table N
//  --relay rover|all: IN is another caster's stream (LINZ's), made ready as
//      gnss_receiver --compact-from corrections does (CompactUpstream: no
//      GLONASS, 1013 or 1230; the rover's signals or all), --datum NAME
//      its datum added (a 1029) unless it says its own. measure's checks
//      are then against that stream

#include "compact.h"
#include "rtcm3.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <random>
#include <set>
#include <string>
#include <vector>

using namespace gnss;

namespace {

std::vector<uint8_t> read_file(const std::string &name)
{
    std::vector<uint8_t> d;
    FILE *f=fopen(name.c_str(),"rb");
    if(!f){fprintf(stderr,"can't read %s\n",name.c_str());exit(1);}
    uint8_t b[65536];
    size_t n;
    while((n=fread(b,1,sizeof(b),f))>0)d.insert(d.end(),b,b+n);
    fclose(f);
    return d;
}

std::vector<std::vector<uint8_t>> messages(const std::vector<uint8_t> &d)
{
    RtcmReader r;
    r.push(d.data(),d.size());
    std::vector<std::vector<uint8_t>> out;
    std::vector<uint8_t> m;
    while(r.next(m))out.push_back(m);
    return out;
}

struct Sent
{
    std::vector<uint8_t> bytes;
    double t=0;            //(the stream's time it was made at, s)
};

//the base's stream through the encoder: its packets, each with the time
//(s from the start) of the epoch it came at
std::vector<Sent> encode_all(const std::vector<std::vector<uint8_t>> &ms,const CompactSettings &set,CompactEncoderStats &st,double &span,int id=17)
{
    CompactEncoder enc;
    enc.set=set;
    enc.set_stream_id(id);
    std::vector<Sent> out;
    int64_t t0=-1,tlast=-1;
    double now=0;
    for(const auto &m:ms)
    {
        int sys;
        int64_t t;
        bool more;
        CompactMsmHeader h;
        CompactEpoch e;
        if(compact_read_msm(m,sys,t,more,h,e))
        {
            if(t0<0)t0=t;
            int64_t d=t-t0;
            if(d<0)d+=604800000;
            now=d/1000.0;
            tlast=t;
        }
        const std::vector<uint8_t> f=rtcm_frame(m);
        for(auto &pk:enc.push(f.data(),f.size()))out.push_back({pk,now});
    }
    for(auto &pk:enc.flush())out.push_back({pk,now});
    st=enc.stats();
    span=(t0>=0)?now+1:0;
    (void)tlast;
    return out;
}

struct Opts
{
    CompactSettings set;
    double loss=0,garbage=0;
    int radio=255;
    bool split=false;
    unsigned seed=1;
    int joins=0;
    std::string out_rtcm;
    bool quiet=false;
    double min_cells=0;
    std::string relay,datum;    //(--relay rover|all, --datum NAME)
};

//IN's bytes, or (--relay) as --compact-from corrections makes them ready
std::vector<uint8_t> input_of(const std::string &name,const Opts &o)
{
    std::vector<uint8_t> d=read_file(name);
    if(o.relay.empty())return d;
    CompactUpstream up;
    up.all_signals=(o.relay=="all");
    up.datum=o.datum;
    std::vector<uint8_t> out=up.push(d.data(),d.size());
    const std::vector<uint8_t> f=up.flush();
    out.insert(out.end(),f.begin(),f.end());
    const CompactUpstreamStats s=up.stats();
    fprintf(stderr,"%s as --compact-from corrections (%s): %lld epochs, %lld of %lld cells kept; %lld B of %lld; MSM%d, station %d; datum %s; sent %s; left out %s\n",
            name.c_str(),o.relay.c_str(),s.epochs,s.cells_kept,s.cells_in,s.bytes_out,s.bytes_in,s.msm,s.station,
            s.their_datum.empty()?(s.datum_added?(o.datum+" (ours)").c_str():"none"):(s.their_datum+" (its own)").c_str(),s.kept.c_str(),s.dropped_signals.c_str());
    return out;
}

bool link_opt(const std::string &a,int &i,int argc,char **argv,Opts &o)
{
    auto next=[&]()->std::string{if(i+1>=argc){fprintf(stderr,"%s needs a value\n",a.c_str());exit(1);}return argv[++i];};
    if(a=="--rate"){if(!compact_parse_rate(next(),o.set.rate)){fprintf(stderr,"--rate: B/s or a preset\n");exit(1);}}
    else if(a=="--packet")o.set.max_packet=atoi(next().c_str());
    else if(a=="--every")o.set.every=atoi(next().c_str());
    else if(a=="--refresh")o.set.refresh_s=atof(next().c_str());
    else if(a=="--no-eph")o.set.ephemerides=false;
    else if(a=="--whole")o.set.whole=true;
    else if(a=="--min-cells")o.min_cells=atof(next().c_str());
    else if(a=="--table")o.set.table=atoi(next().c_str());
    else if(a=="--loss")o.loss=atof(next().c_str());
    else if(a=="--garbage")o.garbage=atof(next().c_str());
    else if(a=="--radio-packet")o.radio=atoi(next().c_str());
    else if(a=="--split")o.split=true;
    else if(a=="--seed")o.seed=(unsigned)atoi(next().c_str());
    else if(a=="--joins")o.joins=atoi(next().c_str());
    else if(a=="--out-rtcm")o.out_rtcm=next();
    else if(a=="--quiet")o.quiet=true;
    else if(a=="--relay")
    {
        o.relay=next();
        if((o.relay!="rover")&&(o.relay!="all")){fprintf(stderr,"--relay is rover or all\n");exit(1);}
    }
    else if(a=="--datum")o.datum=next();
    else return false;
    return true;
}

//the original's epochs (MSM4/MSM7 of GPS, Galileo, QZSS, BeiDou)
std::map<int64_t,CompactEpoch> epochs_of(const std::vector<std::vector<uint8_t>> &ms)
{
    std::map<int64_t,CompactEpoch> out;
    for(const auto &m:ms)
    {
        int sys;
        int64_t t;
        bool more;
        CompactMsmHeader h;
        CompactEpoch e;
        if(!compact_read_msm(m,sys,t,more,h,e))continue;
        CompactEpoch &x=out[t];
        x.t=t;
        x.msm=e.msm;
        for(auto &kv:e.cells)x.cells[kv.first]=kv.second;
        for(auto &kv:e.sats)x.sats[kv.first]=kv.second;
    }
    return out;
}

double pct(double a,double b){return (b>0)?100.0*a/b:0;}

int cmd_eval(const std::string &in,const Opts &o)
{
    const auto ms=messages(input_of(in,o));
    const auto orig=epochs_of(ms);
    CompactEncoderStats es;
    double span;
    const std::vector<Sent> pk=encode_all(ms,o.set,es,span);
    long long bytes=0;
    size_t maxp=0;
    for(const Sent &s:pk){bytes+=(long long)s.bytes.size();maxp=std::max(maxp,s.bytes.size());}
    long long cells_in=0;
    for(const auto &kv:orig)cells_in+=(long long)kv.second.cells.size();
    long long msm_bytes=0,all_bytes=0;
    for(const auto &m:ms){all_bytes+=(long long)m.size()+6;const int t=rtcm_type(m);if((t>=1071)&&(t<=1137))msm_bytes+=(long long)m.size()+6;}
    if(!o.quiet)
    {
        printf("%s: %zu epochs, %.1f cells an epoch, over %.0f s; RTCM %.1f B/s (MSMs %.1f B/s)\n",in.c_str(),orig.size(),
               orig.empty()?0.0:(double)cells_in/orig.size(),span,all_bytes/span,msm_bytes/span);
        printf("link: rate %s, packets of at most %d B%s\n",(o.set.rate>0)?(std::to_string((int)o.set.rate)+" B/s").c_str():"unlimited",
               o.set.max_packet,(o.set.max_packet==0)?" (automatic)":"");
    }
    printf("compact: %.1f B/s, %lld packets (%.2f a second, at most %zu B), epochs sent %lld of %lld (every %d s now%s), "
           "refresh every %.0f s now, fast lane %.1f B an epoch (refreshes %.1f of it), slow lane %.1f B/s, framing %.1f B/s; fallbacks %lld\n",
           bytes/span,es.packets,es.packets/span,maxp,es.epochs_sent,es.epochs_in,es.every,es.whole?", each whole":"",es.refresh_s,es.fast_avg,
           es.epochs_sent?(double)es.refresh_bytes/es.epochs_sent:0.0,es.slow_bytes/span,es.framing_bytes/span,es.fallbacks);
    //---- the link's queue: each packet out at the link's capacity after
    //those before it (a token bucket a packet deep, as the base's sender):
    //how long each waits from when it's made to when it's all sent
    if(o.set.rate>0)
    {
        double free_at=0;
        std::vector<double> d;
        for(const Sent &s:pk)
        {
            const double start=std::max(s.t,free_at);
            free_at=start+s.bytes.size()/o.set.rate;
            d.push_back(free_at-s.t);
        }
        std::vector<double> ds=d;
        std::sort(ds.begin(),ds.end());
        double late=0;
        for(size_t i=d.size()/2;i<d.size();i++)late=std::max(late,d[i]);
        if(!ds.empty())printf("the link's queue at %.1f B/s: a packet out %.1f s after it's made (median), %.1f s (95%%), %.1f s at worst; in the second half at worst %.1f s; the interval made longer at once %lld times\n",
                              o.set.rate,ds[ds.size()/2],ds[(size_t)(0.95*ds.size())],ds.back(),late,es.escalations);
    }
    //---- the link: radio packets lost, garbage, pieces
    std::mt19937 rng(o.seed);
    std::uniform_real_distribution<double> U(0,1);
    std::vector<uint8_t> rx,rx0;
    std::vector<std::pair<size_t,double>> rx_time,rx0_time;//(byte offset, its time)
    long long radio_n=0,radio_lost=0;
    for(const Sent &s:pk)
    {
        rx0_time.push_back({rx0.size(),s.t});
        rx0.insert(rx0.end(),s.bytes.begin(),s.bytes.end());
        for(size_t a=0;a<s.bytes.size();a+=(size_t)o.radio)
        {
            const size_t b=std::min(s.bytes.size(),a+(size_t)o.radio);
            radio_n++;
            if(U(rng)<o.loss){radio_lost++;continue;}
            if(U(rng)<o.garbage)
            {
                const int g=1+(int)(U(rng)*20);
                for(int k=0;k<g;k++)rx.push_back((uint8_t)(rng()&255));
            }
            rx_time.push_back({rx.size(),s.t});
            rx.insert(rx.end(),s.bytes.begin()+(long)a,s.bytes.begin()+(long)b);
        }
    }
    //---- decoded, the whole stream (and from K places: the join time)
    auto run=[&](const std::vector<uint8_t> &rx,const std::vector<std::pair<size_t,double>> &rx_time,
                 size_t from,std::map<int64_t,CompactEpoch> &dec,CompactDecoderStats &ds,std::vector<std::vector<uint8_t>> *frames,
                 double &pos_t,double t_of_from)
    {
        CompactDecoder d;
        d.min_cells=o.min_cells;
        double now=t_of_from;
        pos_t=-1;
        d.on_rtcm=[&](const std::vector<uint8_t> &f)
        {
            if(frames)frames->push_back(f);
            std::vector<uint8_t> m(f.begin()+3,f.end()-3);
            const int type=rtcm_type(m);
            if(((type==1005)||(type==1006))&&(pos_t<0))pos_t=now;
            int sys;
            int64_t t;
            bool more;
            CompactMsmHeader h;
            CompactEpoch e;
            if(compact_read_msm(m,sys,t,more,h,e))
            {
                CompactEpoch &x=dec[t];
                x.t=t;
                x.msm=e.msm;
                for(auto &kv:e.cells)x.cells[kv.first]=kv.second;
            }
        };
        size_t k=0;
        size_t a=from;
        while((k<rx_time.size())&&(rx_time[k].first<=a))k++;
        while(a<rx.size())
        {
            //(up to the next radio packet's start: its time is when it came;
            //or in random pieces)
            const size_t next=(k<rx_time.size())?rx_time[k].first:rx.size();
            size_t b=o.split?std::min(next,a+1+(size_t)(U(rng)*60)):next;
            if(b<=a)b=a+1;
            d.push(rx.data()+a,b-a);
            a=b;
            if((k<rx_time.size())&&(a>=rx_time[k].first)){now=rx_time[k].second;k++;}
        }
        ds=d.stats();
    };
    std::map<int64_t,CompactEpoch> dec;
    CompactDecoderStats ds;
    std::vector<std::vector<uint8_t>> frames;
    double pos_t;
    //(what a link that loses nothing gives: the epochs and cells sent)
    std::map<int64_t,CompactEpoch> dec0;
    {
        CompactDecoderStats d0;
        double p0;
        std::vector<std::vector<uint8_t>> fr0;
        run(rx0,rx0_time,0,dec0,d0,&fr0,p0,0);
        //(each epoch's MSM messages back against the original's, byte for byte)
        std::map<int64_t,std::vector<std::vector<uint8_t>>> om,dm;
        auto group=[](const std::vector<uint8_t> &m,std::map<int64_t,std::vector<std::vector<uint8_t>>> &g)
        {
            int sys;
            int64_t t;
            bool more;
            CompactMsmHeader h;
            CompactEpoch e;
            if(compact_read_msm(m,sys,t,more,h,e))g[t].push_back(m);
        };
        for(const auto &m:ms)group(m,om);
        for(const auto &f:fr0)group(std::vector<uint8_t>(f.begin()+3,f.end()-3),dm);
        long long same=0,diff=0;
        for(const auto &kv:dm)
        {
            auto it=om.find(kv.first);
            if((it!=om.end())&&(it->second==kv.second))same++;
            else diff++;
        }
        printf("lossless link: %lld epochs' MSMs byte-identical to the base's, %lld not\n",same,diff);
    }
    compact_field_costs(true,nullptr);
    run(rx,rx_time,0,dec,ds,o.out_rtcm.empty()?nullptr:&frames,pos_t,0);
    {
        std::vector<double> fb;
        compact_field_costs(false,&fb);
        static const char *nm[48]={"frag","time","part","rdelta","common","valid","kind","pmode","dmode","lock","cn","lockA","cnA","ph3","ph3m7","ph2","ph1",
                                    "code","codeP","codesat","phA","refd","d1","d2","d1s","d2s","rate","rough","ext","pref","cnr","",
                                    "fl:hasobs","fl:single","fl:rdelta","fl:satp","fl:satref","fl:cellp","fl:half","fl:whole","fl:rrv","fl:allref","","","","","?","raw"};
        if(!o.quiet)
        {
            printf("bits an epoch sent, by field:");
            for(int i=0;i<48;i++)if(fb[(size_t)i]>0)printf(" %s %.1f",nm[i],fb[(size_t)i]/std::max(1LL,es.epochs_sent));
            printf("\n");
        }
    }
    //(every decoded value against the original's)
    long long wrong=0,cells_out=0,cells_sent=0,ep_full=0,ep_90=0,ep_sent=0,ep_out=0;
    std::set<int64_t> sent_t;
    for(const auto &kv:dec0)sent_t.insert(kv.first);
    for(const auto &kv:dec)
    {
        auto it=orig.find(kv.first);
        if(it==orig.end()){wrong+=(long long)kv.second.cells.size();continue;}
        for(const auto &c:kv.second.cells)
        {
            auto oc=it->second.cells.find(c.first);
            if((oc==it->second.cells.end())||!(oc->second==c.second))wrong++;
        }
    }
    for(int64_t t:sent_t)
    {
        const CompactEpoch &oe=dec0.at(t);
        ep_sent++;
        cells_sent+=(long long)oe.cells.size();
        auto it=dec.find(t);
        if(it==dec.end())continue;
        ep_out++;
        cells_out+=(long long)it->second.cells.size();
        if(it->second.cells.size()==oe.cells.size())ep_full++;
        if(it->second.cells.size()>=0.9*oe.cells.size())ep_90++;
    }
    //(each cell's gaps: epochs sent where it was, not decoded, in a row: s)
    std::vector<double> gaps;
    {
        std::map<uint32_t,int64_t> gap_from;
        for(int64_t t:sent_t)
        {
            const CompactEpoch &oe=dec0.at(t);
            auto it=dec.find(t);
            for(const auto &c:oe.cells)
            {
                const bool got=(it!=dec.end())&&it->second.cells.count(c.first);
                auto g=gap_from.find(c.first);
                if(!got&&(g==gap_from.end()))gap_from[c.first]=t;
                else if(got&&(g!=gap_from.end()))
                {
                    gaps.push_back((t-g->second)/1000.0);
                    gap_from.erase(g);
                }
            }
            //(a cell gone from the original ends its gap uncounted)
            for(auto g=gap_from.begin();g!=gap_from.end();)
            {
                if(!oe.cells.count(g->first))g=gap_from.erase(g);
                else ++g;
            }
        }
    }
    std::sort(gaps.begin(),gaps.end());
    auto q=[&](double f)->double{return gaps.empty()?0:gaps[std::min(gaps.size()-1,(size_t)(f*gaps.size()))];};
    double gmean=0;
    for(double g:gaps)gmean+=g;
    if(!gaps.empty())gmean/=gaps.size();
    printf("link: radio packets of up to %d B, %lld, lost %lld (%.1f%%); decoder: packets %lld, bad CRC %lld, lost %lld, garbage bytes skipped %lld, unparsed %lld\n",
           o.radio,radio_n,radio_lost,pct(radio_lost,radio_n),ds.packets,ds.bad_crc,ds.lost,ds.skipped,ds.unparsed);
    long long cells0=0;
    for(const auto &kv:dec0)cells0+=(long long)kv.second.cells.size();
    printf("lossless link: %zu epochs given out, cells %.2f%% of the original's (the rest: a satellite's first seconds); WRONG VALUES %lld\n",
           dec0.size(),pct(cells0,cells_in),[&]{long long w=0;for(const auto &kv:dec0){auto it=orig.find(kv.first);for(const auto &c:kv.second.cells){if(it==orig.end()){w++;continue;}auto oc=it->second.cells.find(c.first);if((oc==it->second.cells.end())||!(oc->second==c.second))w++;}}return w;}());
    printf("decoded: epochs %lld of %lld sent (%.1f%%), with every cell %.1f%%, 90%% of cells %.1f%%; cells %.2f%% of those sent; WRONG VALUES %lld\n",
           ep_out,ep_sent,pct(ep_out,ep_sent),pct(ep_full,ep_sent),pct(ep_90,ep_sent),pct(cells_out,cells_sent),wrong);
    printf("a cell's gap after a loss (s): %zu gaps, mean %.1f, median %.1f, 95%% %.1f, worst %.1f\n",gaps.size(),gmean,q(0.5),q(0.95),gaps.empty()?0.0:gaps.back());
    //---- joins: the decoder started at K places
    if(o.joins>0)
    {
        std::vector<double> jt;
        long long jwrong=0;
        for(int j=0;j<o.joins;j++)
        {
            const double t_start=span*(0.05+0.8*j/std::max(1,o.joins));
            size_t from=0;
            double tf=0;
            for(const auto &rt:rx_time)if(rt.second<=t_start){from=rt.first;tf=rt.second;}else break;
            //(from the middle of a packet: a rover's radio comes on any time)
            from=std::min(rx.size(),from+7);
            std::map<int64_t,CompactEpoch> dj;
            CompactDecoderStats dsj;
            double pt;
            run(rx,rx_time,from,dj,dsj,nullptr,pt,tf);
            //(joined: the position and an epoch with 90% of its cells... every cell)
            double joined=-1;
            int64_t t0=orig.empty()?0:orig.begin()->first;
            for(const auto &kv:dj)
            {
                auto it=orig.find(kv.first);
                if(it==orig.end())continue;
                for(const auto &c:kv.second.cells)
                {
                    auto oc=it->second.cells.find(c.first);
                    if((oc==it->second.cells.end())||!(oc->second==c.second))jwrong++;
                }
                int64_t d=kv.first-t0;
                if(d<0)d+=604800000;
                const double tt=d/1000.0;
                if((joined<0)&&(pt>=0)&&(kv.second.cells.size()==it->second.cells.size()))joined=std::max(tt,pt)-tf;
            }
            if(joined>=0)jt.push_back(joined);
        }
        std::sort(jt.begin(),jt.end());
        double m=0;
        for(double x:jt)m+=x;
        printf("join (a rover switched on at %d places): joined %zu, time to the position and a whole epoch (s): mean %.1f, median %.1f, worst %.1f; WRONG VALUES %lld\n",
               o.joins,jt.size(),jt.empty()?0.0:m/jt.size(),jt.empty()?0.0:jt[jt.size()/2],jt.empty()?0.0:jt.back(),jwrong);
    }
    if(!o.out_rtcm.empty())
    {
        FILE *f=fopen(o.out_rtcm.c_str(),"wb");
        for(const auto &fr:frames)fwrite(fr.data(),1,fr.size(),f);
        fclose(f);
        printf("wrote %s\n",o.out_rtcm.c_str());
    }
    return wrong?2:0;
}

}

int main(int argc,char **argv)
{
    if(argc<3)
    {
        fprintf(stderr,"usage: gnss_compact encode IN.rtcm OUT.cpt | decode IN.cpt OUT.rtcm | measure IN.rtcm [options] | train OUT.cpp IN.rtcm... (see the source's head)\n");
        return 1;
    }
    const std::string cmd=argv[1];
    Opts o;
    std::vector<std::string> pos;
    for(int i=2;i<argc;i++)
    {
        const std::string a=argv[i];
        if(link_opt(a,i,argc,argv,o))continue;
        if(a.size()>1&&a[0]=='-'){fprintf(stderr,"unknown option %s\n",a.c_str());return 1;}
        pos.push_back(a);
    }
    if(cmd=="measure"&&pos.size()==1)return cmd_eval(pos[0],o);
    if(cmd=="encode"&&pos.size()==2)
    {
        CompactEncoderStats es;
        double span;
        const auto pk=encode_all(messages(input_of(pos[0],o)),o.set,es,span);
        FILE *f=fopen(pos[1].c_str(),"wb");
        long long n=0;
        for(const Sent &s:pk){fwrite(s.bytes.data(),1,s.bytes.size(),f);n+=(long long)s.bytes.size();}
        fclose(f);
        printf("%lld bytes, %.1f B/s, %lld packets, every %d s\n",n,n/std::max(1.0,span),es.packets,es.every);
        return 0;
    }
    if(cmd=="decode"&&pos.size()==2)
    {
        const auto d=read_file(pos[0]);
        FILE *f=fopen(pos[1].c_str(),"wb");
        CompactDecoder dec;
        dec.on_rtcm=[&](const std::vector<uint8_t> &fr){fwrite(fr.data(),1,fr.size(),f);};
        dec.push(d.data(),d.size());
        fclose(f);
        const CompactDecoderStats s=dec.stats();
        printf("packets %lld, bad CRC %lld, epochs %lld (%lld partial), objects %lld\n",s.packets,s.bad_crc,s.epochs,s.epochs_partial,s.objects);
        return 0;
    }
    if(cmd=="train"&&pos.size()>=2)
    {
        std::vector<uint64_t> counts;
        compact_train_counts(&counts);
        o.set.table=0;
        //(each recording at one epoch a second with 200 B packets, every 5 s
        //with 64 B packets, and whole epochs every 15 s with 76 B packets:
        //the tables see each kind of link)
        for(size_t k=1;k<pos.size();k++)for(int pass=0;pass<3;pass++)
        {
            CompactSettings ts=o.set;
            const int ev[3]={1,5,15},mp[3]={200,64,76};
            ts.every=ev[pass];
            ts.max_packet=mp[pass];
            ts.whole=(pass==2);
            CompactEncoderStats es;
            double span;
            const auto pk=encode_all(messages(input_of(pos[k],o)),ts,es,span,(int)k);
            CompactDecoder dec;
            for(const Sent &s:pk)dec.push(s.bytes.data(),s.bytes.size());
            printf("%s (every %d s): %.1f B/s with flat tables\n",pos[k].c_str(),ts.every,span>0?es.bytes/span:0);
        }
        compact_train_counts(nullptr);
        const std::vector<uint16_t> t=compact_train_table(counts);
        FILE *f=fopen(pos[0].c_str(),"w");
        fprintf(f,"//The compact stream's coder tables (gnss/compact.h): each table id's\n"
                  "//starting probabilities, as triples (index high 16 bits, low 16 bits, the\n"
                  "//probability of a 0 out of 2048). Generated by gnss_compact train; see\n"
                  "//gui/COMPACT.md for the recordings. Decoding is exact with any table: a\n"
                  "//table only changes the size.\n#include \"compact.h\"\n\nnamespace gnss {\n\nnamespace {\n");
        fprintf(f,"const uint16_t table1[]={");
        for(size_t i=0;i<t.size();i++)fprintf(f,"%s%u",(i==0)?"\n    ":((i%18)?",":",\n    "),t[i]);
        fprintf(f,"\n};\n}\n\nconst uint16_t *compact_table(int id,size_t &n)\n{\n    if(id==1)\n    {\n        n=sizeof(table1)/sizeof(table1[0]);\n        return table1;\n    }\n    n=0;\n    return nullptr;\n}\n\n}\n");
        fclose(f);
        printf("wrote %s: %zu probabilities\n",pos[0].c_str(),t.size()/3);
        return 0;
    }
    fprintf(stderr,"bad command\n");
    return 1;
}
