//run_lc29h_receiver: an LC29H's raw measurements through this receiver's
//fixes and RTK (stream_receiver.h, lc29h.h)

#include "lc29h.h"
#include "bias_fetch.h"
#include "build_info.h"
#include "signal_biases.h"
#include "stream_receiver.h"

#include "coords.h"
#include "ephemeris_check.h"
#include "geoid.h"
#include "gps_time.h"
#include "nav_filter.h"
#include "nequick.h"
#include "nmea.h"
#include "pvt.h"
#include "rinex_nav.h"
#include "rinex_writer.h"
#include "rtk.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <array>
#include <filesystem>
#include <map>
#include <set>
#include <thread>

namespace gnss {

namespace {

const double C_LIGHT=299792458.0;
const double F_L1=1575.42e6;

std::string fmt(const char *f,...)
{
    char buf[1024];
    va_list ap;
    va_start(ap,f);
    vsnprintf(buf,sizeof(buf),f,ap);
    va_end(ap);
    return buf;
}

//the GPS week now by the system clock
int week_now(int leap)
{
    const std::time_t t=std::time(nullptr);
    std::tm u;
#ifdef _WIN32
    gmtime_s(&u,&t);
#else
    gmtime_r(&t,&u);
#endif
    int w;
    double sow;
    gps_time_from_calendar(u.tm_year+1900,u.tm_mon+1,u.tm_mday,u.tm_hour,u.tm_min,u.tm_sec+leap,w,sow);
    return w;
}

//the GPS week and time of week now by the system clock
void gps_now(int leap,int &week,double &tow)
{
    const std::time_t t=std::time(nullptr);
    std::tm u;
#ifdef _WIN32
    gmtime_s(&u,&t);
#else
    gmtime_r(&t,&u);
#endif
    gps_time_from_calendar(u.tm_year+1900,u.tm_mon+1,u.tm_mday,u.tm_hour,u.tm_min,u.tm_sec+leap,week,tow);
}

//the second band's name, as the satellites table shows it
const char *band2_name(const SatId &s)
{
    if(s.system==System::Galileo)return "E5a";
    if(s.system==System::BeiDou)return "B2a";
    return "L5";
}
const char *band1_name(const SatId &s)
{
    if(s.system==System::Galileo)return "E1";
    if(s.system==System::BeiDou)return "B1I";
    return "L1C/A";
}

//BeiDou's geostationary satellites: their orbits need a rotation this
//receiver's satellite positions don't do (B1C, which the SDR tracks,
//isn't on them): left out
bool bds_geo(const SatId &s)
{
    return (s.system==System::BeiDou)&&((s.prn<=5)||(s.prn>=59));
}

//each satellite's ionosphere on its L1-band signal from its two bands: the
//code's difference (noisy, its multipath), levelled by the carrier phases'
//(smooth, but each arc's ambiguities unknown): their mean difference over
//the arc
struct IonoLevel
{
    long long arc1=-1,arc5=-1;
    double sum=0,sum2=0;
    long long n=0;
};

}

bool run_lc29h_receiver(const StreamConfig &cfg,ReceiverResult &result,std::string &error,const std::function<void(const std::string&)> &log,const std::atomic<bool> *stop)
{
    Lc29hLink *link=cfg.lc29h.get();
    if(!link)
    {
        error="no LC29H";
        return false;
    }
    const bool replay=link->replay();
    auto say=[&](const std::string &s){if(log)log(s);};
    say(link->description()+(replay?"":": its settings sent (raw measurements as MSM7, ephemerides), not saved in it"));
    //(as an RTCM base, the caster's and --rtcm's: its own measurements, both
    //bands, with the carrier phases this receiver's RTK takes. Until 9
    //December it served nothing: an SDR's caster's hook, on_obs, was never
    //called here)
    if(cfg.on_signals)say("LC29H: as a base (the caster, --rtcm): its measurements on both bands (GPS and QZSS L1 C/A and L5, Galileo E1 and E5a, BeiDou B1I and B2a), "
                          "each carrier phase only while this receiver's own RTK would take it (its slips found here start its lock time again); BeiDou's GEOs left out");

    //---- the satellites' data: RTCM from it; the state's and a nav file's
    //to start with. BeiDou's B-CNAV1 ones in a state (an SDR's: B1C's group
    //delay) are left out, this is B1I; its own D1 and D2 ones are taken.
    //(Until 4 December every BeiDou one was left out, from when the state
    //was the SDR's: live, the 13 BeiDou satellites over the roof weren't in
    //RTK until the module sent their ephemerides again, 40 to 50 s after a
    //restart, and a cold start fixed 58 and 65 s in where the recording
    //played back with them fixed at 40 and 50)
    EphemerisStore store;
    int n_state=0;
    //(--biases: the satellites' delays between their signals, for --iono dual
    //or auto. Without a file the receiver fetches one itself in the
    //background: a cached CAS file in the state directory if at most 14 days
    //old, else the CAS daily file (--no-bias-download keeps it to the cache).
    //The epochs never wait on it: the biases are taken at an epoch boundary)
    SignalBiases biases;
    if(!cfg.biases_file.empty())
    {
        std::string err;
        if(biases.read(cfg.biases_file,err))say(fmt("LC29H: the satellites' delays between their signals for %d satellites (%s)",biases.satellites(),cfg.biases_file.c_str()));
        else say("LC29H: can't use the biases file: "+err);
    }
    BiasFetcher bias_fetch;
    if(cfg.biases_file.empty()&&!cfg.state_dir.empty()&&((cfg.iono_model=="dual")||(cfg.iono_model=="auto")))
        bias_fetch.start(cfg.state_dir,(long long)std::time(nullptr),!cfg.no_bias_download);
    if(!cfg.state_dir.empty())
    {
        std::string err;
        EphemerisStore st;
        if(read_rinex_nav(cfg.state_dir+"/ephemerides.rnx",st,err))
        {
            for(const Ephemeris &e:st.all())
            {
                if((e.sat.system==System::BeiDou)&&std::isfinite(e.tgd_b1cp))continue;
                Ephemeris x=e;
                x.source="state";
                if(store.add_if_new(x))n_state++;
            }
            if(st.gps_iono.valid)store.gps_iono=st.gps_iono;
            if(st.gal_iono.valid)store.gal_iono=st.gal_iono;
            //(BeiDou's BDGIM too, an SDR run's: under auto one more model
            //the chooser can rank against the measured; let go at the first
            //epoch if older than bdgim_max_age)
            if(st.bds_iono.valid)store.bds_iono=st.bds_iono;
            if(st.gps_utc.valid)store.gps_utc=st.gps_utc;
            if(st.gal_utc.valid)store.gal_utc=st.gal_utc;
            if(st.ggto.valid)store.ggto=st.ggto;
        }
    }
    if(!cfg.nav_filename.empty())
    {
        std::string err;
        EphemerisStore st;
        if(read_rinex_nav(cfg.nav_filename,st,err))
        {
            for(const Ephemeris &e:st.all())store.add_if_new(e);
            if(!store.gps_iono.valid)store.gps_iono=st.gps_iono;
            if(!store.gal_iono.valid)store.gal_iono=st.gal_iono;
            if(!store.bds_iono.valid)store.bds_iono=st.bds_iono;
            if(!store.gps_utc.valid)store.gps_utc=st.gps_utc;
        }
        else say("LC29H: can't read the nav file: "+err);
    }
    if(n_state)say(fmt("LC29H: %d ephemerides from the state to start with",n_state));
    //(and kept there, live: the next start has them at once, where the
    //module's own from the sky take half a minute and the caster's stream's
    //come every two)
    long long n_eph_base=0,n_eph_base_refused=0,n_eph_base_dropped=0;
    std::set<SatId> said_eph_refused;//(a stream ephemeris refused: said once a satellite)
    bool said_eph_base=false;
    auto save_state=[&](int week,double tow)
    {
        if(replay||cfg.state_dir.empty())return;
        EphemerisStore keep;
        for(const Ephemeris &e:store.all())
        {
            //(nor the corrections' stream's: only its own are kept)
            if((e.source=="almanac")||(e.source==base_ephemeris_source))continue;
            if(std::abs((tow-e.toe)+604800.0*(week-e.week))>86400)continue;
            keep.add(e);
        }
        if(!keep.size())return;
        keep.gps_iono=store.gps_iono;
        keep.gal_iono=store.gal_iono;
        keep.bds_iono=store.bds_iono;
        keep.gps_utc=store.gps_utc;
        keep.gal_utc=store.gal_utc;
        keep.ggto=store.ggto;
        std::error_code ec;
        std::filesystem::create_directories(cfg.state_dir,ec);
        const std::string path=cfg.state_dir+"/ephemerides.rnx",tmp=path+".new";
        std::string err;
        if(write_rinex4_nav(tmp,keep,err))std::filesystem::rename(tmp,path,ec);
        else std::filesystem::remove(tmp,ec);
    };

    int week0=(cfg.gps_week>0)?cfg.gps_week:week_now(cfg.leap_seconds);
    SolverSettings ss=cfg.corrections;
    ss.gps_week=week0;
    NeQuickDelays nequick_delays;
    //(auto: the best ionosphere for each satellite at each moment, IonoChooser)
    IonoChooser chooser;
    auto pvt_settings=[&](int week)
    {
        PvtSettings ps;
        ps.corrections=ss;
        ps.corrections.gps_week=week;
        ps.elevation_mask=cfg.elevation_mask;
        ps.iono_model=(cfg.iono_model=="dual")?"auto":cfg.iono_model;
        ps.cn0_deficit=cfg.cn0_deficit;
        ps.nequick=&nequick_delays;
        //(auto: a model from the recordings' order (auto_order) plus the
        //elevation-only fit of measured less model on the measured
        //satellites; the chooser's ranking and per-satellite blend off
        //(GNSS_IONO_CHOOSER brings it back for research; GNSS_IONO_NOFIT
        //turns the fit off))
        ps.auto_order=(cfg.iono_model=="auto"||cfg.iono_model=="dual")?1:0;
        ps.iono_fit=(cfg.iono_model=="auto"||cfg.iono_model=="dual")&&(getenv("GNSS_IONO_NOFIT")==nullptr);
        ps.chooser=((cfg.iono_model=="auto")&&getenv("GNSS_IONO_CHOOSER"))?&chooser:nullptr;
        return ps;
    };

    //---- the stream
    NmeaRtcmSplitter split;
    Lc29hSetup setup(cfg.lc29h_start);
    RtcmEpochs epochs;
    epochs.bds_b1i=true;
    epochs.keep_l5=true;
    epochs.week_hint=week0;

    //---- the NMEA out (this receiver's positions)
    FILE *nmea=nullptr;
    if(!cfg.nmea_filename.empty())
    {
        nmea=(cfg.nmea_filename=="-")?stdout:fopen(cfg.nmea_filename.c_str(),"wb");
        if(!nmea)
        {
            error="can't write "+cfg.nmea_filename;
            return false;
        }
    }
    struct CloseNmea
    {
        FILE *&f;
        ~CloseNmea(){if(f&&(f!=stdout))fclose(f);}
    } close_nmea{nmea};

    //---- fixes
    NavFilter nav;
    NavFilterSettings::dynamics(cfg.dynamics,nav.settings);
    bool have_fix=false;
    Solution last_sol;
    double last_lla[3]={NAN,NAN,NAN},last_venu[3]={NAN,NAN,NAN};
    double first_fix=NAN;
    std::string iono_said,iono_status;
    int chooser_said=-1;
    bool bdgim_aged=false;
    std::map<SatId,IonoLevel> iono_level;
    //---- its carrier phases: their slips and their quality, found here.
    //Its lock times often don't say (3 December, live, an antenna by a
    //garage: phases jumped tens of cycles, their lock times still growing).
    //Each signal's carrier phase step since it was last seen less its
    //satellite's move (its range from the antenna, its clock), the
    //antenna's own step and its clock's change worked out from them all at
    //once, by least squares with the worst left out while one's past 4
    //sigma or 3 cm (the time-differenced carrier phase: a few mm). Its arc
    //starts again where that's out by more than 8 cm or 4 of its own rms,
    //or (its bands both good) its L1 less its L5 jumps more than 5 cm or 4
    //of theirs, the band whose step is further out the one that slipped;
    //and where that can't be said (no fix yet, under 6 signals to work it
    //out, a gap past 10 s). A phase goes to RTK while its steps are under
    //3 cm rms (over about 20 s); one left out as noisy keeps its arc. Until
    //3 December's afternoon its steps were against its Dopplers, which
    //are cm/s noise: on that morning's 20 minutes (live3) 346 of 496 arcs
    //started again where the double differences at the antenna's known
    //position didn't jump, and 65% of the signal epochs were left out as
    //noise whose double differences were 1 to 2 cm; it never fixed
    struct SlipSig
    {
        double phi=NAN;          //(m: its carrier phase, its satellite's clock off)
        double S[3]={NAN,NAN,NAN};//(its satellite then, ECEF)
        double tropo=0;
        double t=NAN;
        long long chain=-1;      //(the steps' chain then, and the antenna's move and clock in it)
        double P[3]={0,0,0},clk=0;
        long long their_arc=-1;  //(RtcmEpochs's)
        long long arc=-1;        //(ours)
        double ms=NAN;           //(its steps' residuals' mean square, m^2)
        int n=0;
        double slip_t=-1e9;      //(its last slip)
        double L=NAN,D=NAN;      //(its carrier phase (cycles) and Doppler (Hz) the epoch before)
        double tD=NAN;           //(and its time: the Doppler step check's)
    };
    std::map<std::pair<SatId,int>,SlipSig> slip_sig;
    std::map<SatId,std::pair<double,double>> slip_gf;//(each satellite's L1 less L5, m, and its time)
    //(their times, t, tD, slip_t and slip_gf's, are the epoch's time of week
    //in the run's first week and on from there, past 604800 after Sunday
    //00:00 GPS: as bare times of week, at the week's end no step could be
    //checked and every arc started again, and a phase that slipped late in
    //the old week counted as just slipped until the new week passed that
    //time, up to 7 days out of RTK)
    int slip_week0=-1;
    long long next_arc=1,slips_tdcp=0,slips_gf=0,slips_dopp=0,noisy_epochs=0,unchecked=0;
    //---- the daily RINEX file (--obs-daily): its loss-of-lock bits since the
    //last epoch written (bit 0: a slip, or an arc that started again), each
    //signal's arc then and half cycle now, and the module's restarts (the
    //epoch written after one is flagged 1)
    DailyObsWriter daily;
    bool daily_ready=false,daily_failed=false,daily_restart=true;
    std::map<std::pair<SatId,int>,int> daily_lli;
    std::map<std::pair<SatId,int>,long long> daily_arc_was;
    std::map<std::pair<SatId,int>,bool> daily_half;
    //(the chain of epochs whose steps were worked out: the antenna's move
    //and its clock's change since it started)
    long long chain=0;
    double chain_P[3]={0,0,0},chain_clk=0;
    std::map<std::string,std::pair<long long,long long>> arc_count;//(GNSS_LC29H_ARCS: each signal's epochs used and arcs)
    const double slip_min_m=0.08,slip_gf_m=0.05,good_rms_m=0.03,quality_tau=20,max_gap_s=10;
    //(how long after a slip a phase waits before it goes to RTK: its steps
    //checked again. GNSS_LC29H_SETTLE to try others)
    const double settle_s=getenv("GNSS_LC29H_SETTLE")?atof(getenv("GNSS_LC29H_SETTLE")):20;
    //(dB-Hz: its pilots' phases (Galileo's E1 and every second band's) only
    //from 30, its data channels' (GPS's and QZSS's C/A, BeiDou's B1I) from
    //25: on live3 its steps at 25 to 29 dB-Hz were out by more than 8 cm
    //(slips) 11 to 14% of the time on the pilots, 0 to 0.2% on the others;
    //from 30 up 0 to 0.3% on all, a few mm rms)
    const double phase_cn0_pilot=30,phase_cn0_data=25;
    //(its steps the least squares couldn't check (no fix yet, under six to
    //work the antenna's move and the clock out, a signal without its
    //satellite's position): each signal's phase step less its satellite's
    //move as the module's own Doppler gives it, the receiver's clock's step
    //(the median of every signal's, the same for all) taken off. A step
    //more than 6 sigma of that epoch's own steps about their median is a
    //slip -- or more than GNSS_LC29H_SLIP_DOPP (m: 0.5, 2.6 cycles on L1),
    //the floor, where the epoch's steps are quiet. (The module steps its
    //clock or its phases' representation now and then, every signal at
    //once: the median takes that out and the spread it leaves sets the
    //threshold, so those epochs fire nothing: on the 62 cold starts 82% of
    //the detections a fixed 0.5 m made were that, and 9% more were the
    //module's Doppler glitching; only 7% were real steps.) Its arc starts
    //again; a Doppler glitch of one epoch's is not a phase step, but
    //restarting the arc is the safe way round, and the step caught here is
    //what makes a new arc's ambiguity wrong. Where the least squares did
    //check the signal, its step is the one to go by)
    const double slip_dopp_m=getenv("GNSS_LC29H_SLIP_DOPP")?atof(getenv("GNSS_LC29H_SLIP_DOPP")):0.5;
    const double slip_dopp_cn0=getenv("GNSS_LC29H_SLIP_DOPP_CN0")?atof(getenv("GNSS_LC29H_SLIP_DOPP_CN0")):22;
    //(steps checked before a phase goes to RTK. GNSS_LC29H_GOOD_N to try others)
    const int good_n=getenv("GNSS_LC29H_GOOD_N")?atoi(getenv("GNSS_LC29H_GOOD_N")):5;
    //(GNSS_LC29H_USEHALF: its phases flagged half a cycle unknown checked too)
    const bool use_half=getenv("GNSS_LC29H_USEHALF")!=nullptr;
    auto pilot=[](const SatId &sat,int band){return (band==1)||(sat.system==System::Galileo);};
    FILE *tdcp_out=nullptr;//(GNSS_LC29H_TDCP=FILE: each signal's residual, each epoch)
    if(const char *tf=getenv("GNSS_LC29H_TDCP"))
    {
        tdcp_out=fopen(tf,"w");
        if(tdcp_out)fprintf(tdcp_out,"t,sig,cn0,el,r,lim,slip,rms,half\n");
    }
    struct CloseTdcp
    {
        FILE *&f;
        ~CloseTdcp(){if(f)fclose(f);}
    } close_tdcp{tdcp_out};
    //(this epoch's arcs: obs's and obs5's; -1 not for RTK)
    //(GNSS_LC29H_YOUNG=0: as until 4 December, a phase given to RTK only once
    //its steps have been checked good_n times. Now from its first, marked
    //young until then: the float filter has it, its ambiguity's min_lock_s
    //runs, and a set to fix takes it when both are done, 5 s sooner)
    const bool give_young=!(getenv("GNSS_LC29H_YOUNG")&&(atoi(getenv("GNSS_LC29H_YOUNG"))==0));
    std::vector<char> young1,young5;
    auto arcs_of=[&](const RtcmEpoch &ep,const PvtSettings &ps,std::vector<long long> &a1,std::vector<long long> &a5)
    {
        const double c=C_LIGHT;
        if(slip_week0<0)slip_week0=ep.week;
        const double tc=ep.tow+604800.0*(ep.week-slip_week0);
        a1.assign(ep.obs.size(),-1);
        a5.assign(ep.obs5.size(),-1);
        young1.assign(ep.obs.size(),0);
        young5.assign(ep.obs5.size(),0);
        struct Eq
        {
            SatId sat;
            int band=0;
            double phi=NAN,S[3]={0,0,0},tropo=0,el=0,cn0=NAN;
            bool in=false;       //(it was seen before, in this chain: its step's in the least squares)
            double h[4]={0,0,0,1},y=0,sd=1,r=NAN;
            bool half=false;
        };
        std::vector<Eq> eqs;
        std::map<std::pair<SatId,int>,size_t> at;
        double p[3]={0,0,0};
        if(have_fix)for(int j=0;j<3;j++)p[j]=last_sol.x[j];
        if(have_fix)for(int band=0;band<2;band++)
        {
            const std::vector<RtcmObs> &v=band?ep.obs5:ep.obs;
            const std::vector<long long> &ta=band?ep.arc5:ep.arc;
            std::vector<PvtObs> po;
            std::map<SatId,size_t> of;
            for(size_t i=0;i<v.size();i++)
            {
                const RtcmObs &o=v[i];
                if(!std::isfinite(o.C)||!std::isfinite(o.L)||!std::isfinite(o.freq)||(o.half&&!use_half)||o.l1c||bds_geo(o.sat))continue;
                PvtObs q;
                q.sat=o.sat;
                double tsv=ep.tow-o.C/c-((o.sat.system==System::BeiDou)?14.0:0.0);
                if(tsv<0)tsv+=604800;
                if(tsv>=604800)tsv-=604800;
                q.tsv=tsv;
                q.cn0=o.S;
                po.push_back(q);
                of[o.sat]=i;
            }
            if(po.empty())continue;
            PvtSettings q=ps;
            q.sbas=nullptr;
            std::vector<PvtSat> sv=pvt_satellites(po,ep.tow,store,q);
            bool di=false;
            pvt_corrections(sv,p,store,q,di);
            for(const PvtSat &s:sv)
            {
                auto oi=of.find(s.sat);
                if(oi==of.end())continue;
                const RtcmObs &o=v[oi->second];
                const long long their=(oi->second<ta.size())?ta[oi->second]:-1;
                Eq e;
                e.sat=s.sat;
                e.band=band;
                double S[3],V[3];
                pvt_rotated(s,p,true,S,V);
                for(int j=0;j<3;j++)e.S[j]=S[j];
                e.phi=c/o.freq*o.L+(s.rho-o.C);
                e.tropo=s.tropo;
                e.el=s.el;
                e.cn0=o.S;
                e.half=o.half;
                const SlipSig &pr=slip_sig[{s.sat,band}];
                if(std::isfinite(pr.phi)&&(pr.chain==chain)&&(pr.their_arc==their)&&(tc>pr.t)&&(tc-pr.t<=max_gap_s))
                {
                    //(its phase's change less its satellite's range's, both
                    //from the antenna now = -e . the antenna's move since +
                    //the clock's change since; the chain's moves and changes
                    //up to the last epoch taken off: this epoch's step and
                    //change left)
                    double dn[3],dp[3];
                    for(int j=0;j<3;j++)
                    {
                        dn[j]=S[j]-p[j];
                        dp[j]=pr.S[j]-p[j];
                    }
                    const double gn=std::sqrt(dn[0]*dn[0]+dn[1]*dn[1]+dn[2]*dn[2]);
                    const double gp=std::sqrt(dp[0]*dp[0]+dp[1]*dp[1]+dp[2]*dp[2]);
                    double eu[3];
                    for(int j=0;j<3;j++)eu[j]=dn[j]/gn;
                    double before=chain_clk-pr.clk;
                    for(int j=0;j<3;j++)before-=eu[j]*(chain_P[j]-pr.P[j]);
                    e.y=(e.phi-pr.phi)-(gn-gp)-(e.tropo-pr.tropo)-before;
                    for(int j=0;j<3;j++)e.h[j]=-eu[j];
                    e.h[3]=1;
                    const double se=std::max(0.1,std::sin(s.el*M_PI/180));
                    const double floor=std::sqrt(2.0)*0.005/se;
                    e.sd=((pr.n>=5)&&std::isfinite(pr.ms))?std::max(floor,std::sqrt(pr.ms)):std::max(floor,0.02);
                    e.in=true;
                }
                at[{s.sat,band}]=eqs.size();
                eqs.push_back(e);
            }
        }
        //(the antenna's step and the clock's change: least squares, the
        //worst out while one's past 4 sigma or 3 cm and six are left)
        bool solved=false;
        double z[4]={0,0,0,0};
        {
            std::vector<size_t> use;
            for(size_t k=0;k<eqs.size();k++)if(eqs[k].in)use.push_back(k);
            for(int pass=0;pass<40;pass++)
            {
                if(use.size()<6)break;
                double N[16]={0},b[4]={0};
                for(size_t k:use)
                {
                    const Eq &e=eqs[k];
                    const double w=1/(e.sd*e.sd);
                    for(int i=0;i<4;i++)
                    {
                        b[i]+=e.h[i]*w*e.y;
                        for(int j=0;j<4;j++)N[i*4+j]+=e.h[i]*w*e.h[j];
                    }
                }
                //(Gauss-Jordan, 4 x 4)
                double A[4][5];
                for(int i=0;i<4;i++)
                {
                    for(int j=0;j<4;j++)A[i][j]=N[i*4+j];
                    A[i][4]=b[i];
                }
                bool sing=false;
                for(int col=0;col<4;col++)
                {
                    int piv=col;
                    for(int r=col+1;r<4;r++)if(std::abs(A[r][col])>std::abs(A[piv][col]))piv=r;
                    if(std::abs(A[piv][col])<1e-12)
                    {
                        sing=true;
                        break;
                    }
                    if(piv!=col)for(int j=0;j<5;j++)std::swap(A[piv][j],A[col][j]);
                    for(int r=0;r<4;r++)
                    {
                        if(r==col)continue;
                        const double f=A[r][col]/A[col][col];
                        for(int j=col;j<5;j++)A[r][j]-=f*A[col][j];
                    }
                }
                if(sing)break;
                for(int i=0;i<4;i++)z[i]=A[i][4]/A[i][i];
                double worst=0;
                size_t wi=0;
                for(size_t q=0;q<use.size();q++)
                {
                    const Eq &e=eqs[use[q]];
                    double r=e.y;
                    for(int i=0;i<4;i++)r-=e.h[i]*z[i];
                    const double bad=std::abs(r)/std::max(4*e.sd,0.03);
                    if(bad>worst)
                    {
                        worst=bad;
                        wi=q;
                    }
                }
                if(worst>1)
                {
                    use.erase(use.begin()+(long)wi);
                    continue;
                }
                solved=true;
                break;
            }
        }
        //(good: its steps' rms under good_rms_m, not slipped in the last
        //settle_s, its C/N0 up to its kind's)
        auto good=[&](const SatId &sat,int band,double cn0)
        {
            const SlipSig &p=slip_sig[{sat,band}];
            if(std::isfinite(cn0)&&(cn0<(pilot(sat,band)?phase_cn0_pilot:phase_cn0_data)))return false;
            return (p.n>=good_n)&&std::isfinite(p.ms)&&(p.ms<good_rms_m*good_rms_m)&&(tc-p.slip_t>=settle_s);
        };
        std::map<std::pair<SatId,int>,double> cn0_of;
        for(const RtcmObs &o:ep.obs)cn0_of[{o.sat,0}]=o.S;
        for(const RtcmObs &o:ep.obs5)cn0_of[{o.sat,1}]=o.S;
        if(getenv("GNSS_LC29H_STEPDBG"))
        {
            int nin=0;
            for(const Eq &e:eqs)nin+=e.in;
            fprintf(stderr,"STEP %.3f fix %d signals %zu with history %d solved %d chain %lld\n",ep.tow,(int)have_fix,eqs.size(),nin,(int)solved,chain);
        }
        //(each signal's residual: a slip, or its quality. One left out (not
        //good) has its arc started again past 8 cm, whatever its rms: it
        //comes back with none missed)
        std::map<std::pair<SatId,int>,bool> slip;
        std::map<std::pair<SatId,int>,double> resid;
        if(solved)for(Eq &e:eqs)
        {
            if(!e.in)continue;
            double r=e.y;
            for(int i=0;i<4;i++)r-=e.h[i]*z[i];
            e.r=r;
            resid[{e.sat,e.band}]=r;
            const bool was_good=good(e.sat,e.band,NAN);
            SlipSig &pr=slip_sig[{e.sat,e.band}];
            const double rms=((pr.n>=5)&&std::isfinite(pr.ms))?std::sqrt(pr.ms):0.0;
            const double lim=was_good?std::max(slip_min_m,4*rms):slip_min_m;
            const bool sl=std::abs(r)>lim;
            if(sl)
            {
                slip[{e.sat,e.band}]=true;
                pr.slip_t=tc;
                if(was_good)slips_tdcp++;
            }
            else
            {
                pr.ms=std::isfinite(pr.ms)?(pr.ms+(r*r-pr.ms)/quality_tau):r*r;
                pr.n++;
            }
            if(tdcp_out)fprintf(tdcp_out,"%.1f,%s%s,%.1f,%.1f,%.4f,%.4f,%d,%.4f,%d\n",ep.tow,e.sat.str().c_str(),e.band?"/5":"",e.cn0,e.el,r,lim,sl?1:0,rms,(int)e.half);
        }
        for(int j=0;j<3;j++)chain_P[j]+=solved?z[j]:0;
        chain_clk+=solved?z[3]:0;
        //(GNSS_LC29H_CLK=FILE: its clock each epoch, as its codes have it
        //(the fix's, m) and its carrier phases' change since the last)
        if(const char *cf=getenv("GNSS_LC29H_CLK"))
        {
            static FILE *clk=fopen(cf,"w");
            if(clk)fprintf(clk,"%.3f,%.4f,%.4f,%d\n",ep.tow,have_fix?last_sol.x[3]:NAN,solved?z[3]:NAN,solved?1:0);
        }
        //(L1 less L5, both bands good)
        for(const RtcmObs &o:ep.obs)for(const RtcmObs &q:ep.obs5)
        {
            if(!(q.sat==o.sat)||!std::isfinite(o.L)||!std::isfinite(q.L)||o.half||q.half||!std::isfinite(o.freq)||!std::isfinite(q.freq))continue;
            const double gf=c/o.freq*o.L-c/q.freq*q.L;
            auto it=slip_gf.find(o.sat);
            const SlipSig &s1=slip_sig[{o.sat,0}],&s5=slip_sig[{o.sat,1}];
            const double lim=std::max(slip_gf_m,4*std::sqrt((std::isfinite(s1.ms)?s1.ms:0)+(std::isfinite(s5.ms)?s5.ms:0)));
            if(good(o.sat,0,o.S)&&good(o.sat,1,q.S)&&(it!=slip_gf.end())&&(tc-it->second.second<1.5)&&(tc>it->second.second)&&(std::abs(gf-it->second.first)>lim))
            {
                auto r1=resid.find({o.sat,0}),r5=resid.find({o.sat,1});
                const double x1=(r1!=resid.end())?std::abs(r1->second):0,x5=(r5!=resid.end())?std::abs(r5->second):0;
                if(!slip[{o.sat,0}]&&!slip[{o.sat,1}])slips_gf++;
                const int b=(x1>=x5)?0:1;
                slip[{o.sat,b}]=true;
                slip_sig[{o.sat,b}].slip_t=tc;
            }
            slip_gf[o.sat]={gf,tc};
        }
        //---- its steps where the least squares couldn't check them: each
        //signal's phase step less the satellite's move its own Doppler
        //gives, over the epoch since it was last seen (its lock time still
        //continuous: their arc's the same). The receiver's clock's step is
        //the same for every signal: the median of them all, off. A step out
        //by more than slip_dopp_m is a slip: its arc starts again (it would
        //have, a step that couldn't be checked) and it waits settle_s before
        //RTK takes it again, as one the least squares found does. This is
        //independent of the fix, the satellite positions and the chains: a
        //satellite without its ephemeris yet, or an epoch under six signals,
        //is still checked. (Where the least squares did check the signal,
        //its step's the one to go by: the module's Doppler glitching for an
        //epoch (13 Hz on a geostationary QZSS, say) would mark a slip for
        //nothing.)
        std::map<std::pair<SatId,int>,bool> ls_checked;
        if(solved)for(const Eq &e:eqs)if(e.in)ls_checked[{e.sat,e.band}]=true;
        {
            struct Dr
            {
                SatId sat;
                int band=0;
                double r=0,cn0=NAN;
            };
            std::vector<Dr> dr;
            for(int band=0;band<2;band++)
            {
                const std::vector<RtcmObs> &v=band?ep.obs5:ep.obs;
                const std::vector<long long> &ta=band?ep.arc5:ep.arc;
                for(size_t i=0;i<v.size();i++)
                {
                    const RtcmObs &o=v[i];
                    if(!std::isfinite(o.L)||!std::isfinite(o.D)||!std::isfinite(o.freq)||o.l1c||bds_geo(o.sat))continue;
                    const long long their=(i<ta.size())?ta[i]:-1;
                    SlipSig &p=slip_sig[{o.sat,band}];
                    const double dt=tc-p.tD;
                    if((their<0)||(p.their_arc!=their)||!(dt>0)||(dt>max_gap_s)||!std::isfinite(p.L)||!std::isfinite(p.D))continue;
                    if(std::isfinite(o.S)&&(o.S<slip_dopp_cn0))continue;
                    //(its phase's change, m: the carrier's, and the range's
                    //change its Doppler gives (positive approaching, the
                    //range's falling): phase grows with the range)
                    const double lam=C_LIGHT/o.freq;
                    dr.push_back({o.sat,band,lam*((o.L-p.L)+0.5*(o.D+p.D)*dt),o.S});
                }
            }
            if(dr.size()>=4)
            {
                std::vector<double> rs;
                for(const Dr &d:dr)rs.push_back(d.r);
                std::sort(rs.begin(),rs.end());
                const double med=0.5*(rs[rs.size()/2]+rs[(rs.size()-1)/2]);
                //(this epoch's own spread: 6 sigma of the signals' steps
                //about their median, the 0.5 m floor under it. The module
                //steps its clock or its phases' representation now and then,
                //every signal at once; the median takes the step out and
                //what's left of it is the spread, so those epochs fire
                //nothing; a lone signal's step is still far out of it)
                std::vector<double> ad;
                for(const Dr &d:dr)ad.push_back(std::abs(d.r-med));
                std::sort(ad.begin(),ad.end());
                const double mad=0.5*(ad[ad.size()/2]+ad[(ad.size()-1)/2]);
                const double th=std::max(slip_dopp_m,6*1.4826*mad);
                for(const Dr &d:dr)
                {
                    if((std::abs(d.r-med)>th)&&!ls_checked.count({d.sat,d.band}))
                    {
                        if(!slip[{d.sat,d.band}])slips_dopp++;
                        slip[{d.sat,d.band}]=true;
                        slip_sig[{d.sat,d.band}].slip_t=tc;
                        if(getenv("GNSS_LC29H_DOPDBG"))fprintf(stderr,"DOP %.1f %s%s step %.3f clock %.3f th %.3f cn0 %.0f\n",ep.tow,d.sat.str().c_str(),d.band?"/5":"",d.r,med,th,d.cn0);
                    }
                }
            }
        }
        //(the arcs: again where theirs does, a slip's found, or its step
        //couldn't be checked; a noisy phase keeps its arc, left out)
        for(int band=0;band<2;band++)
        {
            const std::vector<RtcmObs> &v=band?ep.obs5:ep.obs;
            const std::vector<long long> &ta=band?ep.arc5:ep.arc;
            std::vector<long long> &out=band?a5:a1;
            for(size_t i=0;i<v.size();i++)
            {
                const RtcmObs &o=v[i];
                SlipSig &p=slip_sig[{o.sat,band}];
                const long long their=(i<ta.size())?ta[i]:-1;
                auto ai=at.find({o.sat,band});
                const bool checked=solved&&(ai!=at.end())&&eqs[ai->second].in;
                const bool cont=(p.arc>=0)&&(p.their_arc==their)&&checked&&!slip[{o.sat,band}];
                if(!cont)
                {
                    if((p.arc>=0)&&(p.their_arc==their)&&!checked&&have_fix)unchecked++;
                    p.arc=next_arc++;
                }
                const bool ok=good(o.sat,band,o.S);
                if(!ok&&(their>=0))noisy_epochs++;
                if(getenv("GNSS_LC29H_ARCS"))
                {
                    auto &cn=arc_count[o.sat.str()+(band?"/5":"")];
                    if(ok&&(their>=0))cn.first++;
                    if(ok&&!cont)cn.second++;
                }
                p.their_arc=their;
                if(ai!=at.end())
                {
                    const Eq &e=eqs[ai->second];
                    p.phi=e.phi;
                    for(int j=0;j<3;j++)
                    {
                        p.S[j]=e.S[j];
                        p.P[j]=chain_P[j];
                    }
                    p.tropo=e.tropo;
                    p.t=tc;
                    p.chain=chain;
                    p.clk=chain_clk;
                }
                else p.phi=NAN;
                //(the Doppler step check's, whether or not its position's
                //worked out this epoch: it needs only its own measurements)
                p.L=o.L;
                p.D=o.D;
                p.tD=tc;
                out[i]=(ok&&(their>=0))?p.arc:-1;
                //(young: nothing against it yet, its steps not all checked)
                if(give_young&&!ok&&(their>=0)&&cont&&(p.n<good_n)&&(!std::isfinite(p.ms)||(p.ms<good_rms_m*good_rms_m))&&(tc-p.slip_t>=settle_s)
                   &&!(std::isfinite(o.S)&&(o.S<(pilot(o.sat,band)?phase_cn0_pilot:phase_cn0_data))))
                {
                    out[i]=p.arc;
                    (band?young5:young1)[i]=1;
                }
            }
        }
        //(the daily file's: a slip, or an arc that started again since the
        //signal was last seen (its loss of lock over the 30 s), and its
        //half-cycle state now)
        for(int band=0;band<2;band++)
        {
            const std::vector<RtcmObs> &v=band?ep.obs5:ep.obs;
            const std::vector<long long> &ta=band?ep.arc5:ep.arc;
            for(size_t i=0;i<v.size();i++)
            {
                const RtcmObs &o=v[i];
                const std::pair<SatId,int> key{o.sat,band};
                const long long their=(i<ta.size())?ta[i]:-1;
                auto sl=slip.find(key);
                auto was=daily_arc_was.find(key);
                if(((sl!=slip.end())&&sl->second)||((was!=daily_arc_was.end())&&(was->second!=their)))daily_lli[key]|=1;
                daily_arc_was[key]=their;
                daily_half[key]=o.half;
            }
        }
        //(not worked out: the next epoch's steps from this one, a new chain)
        if(!solved)
        {
            chain++;
            for(int j=0;j<3;j++)chain_P[j]=0;
            chain_clk=0;
            for(auto &q:slip_sig)
            {
                q.second.chain=chain;
                for(int j=0;j<3;j++)q.second.P[j]=0;
                q.second.clk=0;
                //(only those seen now carry on into it)
                if(q.second.t!=tc)q.second.phi=NAN;
            }
        }
    };
    std::map<SatId,std::pair<double,double>> sky_was;//(each satellite's azimuth and elevation, the epoch before)
    //(as a base, on_signals and on_nav: each signal's arc when last given,
    //and when the ephemerides were)
    std::map<std::pair<SatId,int>,long long> base_arc;
    double last_nav_out=-1e9;
    PvtResult last_pr;
    long long n_epochs=0,n_fixes=0;

    //---- RTK: as the SDR's (stream_receiver.cpp), each second's epoch
    //solved when the base's at that time comes
    RtkFilter rtk;
    rtk.settings=cfg.rtk;
    //(for testing the wrong-hold checks, as gnss_postproc's:
    //GNSS_RTK_WRONG_HOLD=E,N,U, m east, north and up at GNSS_LC29H_POS's
    //LAT,LON: the first hold's integers those of a place that far from its
    //fix, RtkFilter::debug_wrong_hold. When it went in, and each held fix
    //dropped, are said)
    bool wrong_armed=false;
    if(const char *wh=getenv("GNSS_RTK_WRONG_HOLD"))
    {
        double w[3],la=NAN,lo=NAN,hh=0;
        if(const char *pp=getenv("GNSS_LC29H_POS"))sscanf(pp,"%lf,%lf,%lf",&la,&lo,&hh);
        if((sscanf(wh,"%lf,%lf,%lf",&w[0],&w[1],&w[2])==3)&&std::isfinite(la)&&std::isfinite(lo))
        {
            const double a=la*M_PI/180,o=lo*M_PI/180;
            rtk.debug_wrong_hold[0]=-std::sin(o)*w[0]-std::sin(a)*std::cos(o)*w[1]+std::cos(a)*std::cos(o)*w[2];
            rtk.debug_wrong_hold[1]=std::cos(o)*w[0]-std::sin(a)*std::sin(o)*w[1]+std::cos(a)*std::sin(o)*w[2];
            rtk.debug_wrong_hold[2]=std::cos(a)*w[1]+std::sin(a)*w[2];
            wrong_armed=true;
        }
        else say("GNSS_RTK_WRONG_HOLD: needs E,N,U and GNSS_LC29H_POS=LAT,LON,H");
    }
    //(looking into it: GNSS_LC29H_RAW=FILE GNSS_LC29H_POS=LAT,LON,H writes
    //each epoch's rover less base phase and code there, RtkFilter::last_raw)
    FILE *raw_out=nullptr;
    if(const char *rp=getenv("GNSS_LC29H_RAW"))
    {
        double la=NAN,lo=NAN,h=NAN;
        if(const char *pp=getenv("GNSS_LC29H_POS"))sscanf(pp,"%lf,%lf,%lf",&la,&lo,&h);
        if(std::isfinite(h))
        {
            lla_to_ecef(la,lo,h,rtk.debug_pos[0],rtk.debug_pos[1],rtk.debug_pos[2]);
            raw_out=fopen(rp,"w");
            if(raw_out)fprintf(raw_out,"t,sat,phase_m,code_m,el,az,rover_arc,base_arc,rate\n");
        }
    }
    struct CloseRaw
    {
        FILE *&f;
        ~CloseRaw(){if(f)fclose(f);}
    } close_raw{raw_out};
    struct RoverEp
    {
        RtkEpoch e;
        double approx[3]={0,0,0};
        double tsig=0;
    };
    std::deque<RoverEp> rtk_rover;
    std::deque<RtkEpoch> rtk_base;
    int rtk_base_gen=0;      //(the base station's generation its epochs are from, BaseFeed::station)
    bool rtk_model_said=false;//(the base antenna's calibration said, and in RTK's settings)
    std::string rtk_model_note;
    ReceiverSnapshot::Rtk rtk_snap;
    rtk_snap.kinematic=rtk.settings.kinematic;
    rtk_snap.float_only=rtk.settings.float_only;
    //(the ratio a fix needs: not said while its fixes go by the phases'
    //coherence too, at ratios well under the ratio test's own)
    rtk_snap.need=(rtk.settings.coherent>0)?NAN:rtk.ratio_needed();
    //(and the test they do go by, the candidates' weights: the most it
    //fixes at, for the GUI; display only)
    rtk_snap.post_need=(rtk.settings.post>0)?rtk.settings.post:NAN;
    rtk_snap.post_n=std::max(rtk.settings.min_fix,rtk.settings.post_n);
    int rtk_said=-1;
    double rtk_said_t=-1e9;
    bool rtk_far_said=false;       //(the distance guard's float only said)
    int rtk_short_said=0;            //(the bands the base lacks, as last said: RtkFilter::base_short)
    double rtk_short_said_t=-1e9;
    bool rtk_long_said=false;        //(the far model on, as last said: RtkSettings::long_km)
    bool rtk_held_said=false;
    double rtk_held_change=NAN;
    int rtk_bid=-1;
    std::vector<std::array<double,3>> rtk_fixed_x;

    //---- its own position (GGA), by GPS second, to set beside this
    //receiver's RTK at the same time
    ReceiverSnapshot::Ext ext;
    ext.on=true;
    ext.name="LC29H";
    double ext_tow=NAN;            //(the last GGA's GPS time of week)
    //(the module's own date and time from its last RMC, GPS seconds since
    //week 0: which week its measurements are in, once checked)
    double rmc_abs=NAN;
    bool week_checked=false;
    double epe[3]={NAN,NAN,NAN};
    std::map<long long,Lc29hFix> ext_by_s;//(GPS seconds since week 0)
    std::map<long long,std::array<double,3>> ours_by_s;//(this receiver's RTK fixes: lat, lon, height)
    std::vector<double> agree_h,agree_v;//(both fixed: their differences, m)
    //(both fixed at the same second, whichever came second: how far apart)
    auto compare=[&](long long key)
    {
        auto a=ext_by_s.find(key);
        auto b=ours_by_s.find(key);
        if((a==ext_by_s.end())||(b==ours_by_s.end()))return;
        const Lc29hFix &x=a->second;
        if((x.quality==4)&&std::isfinite(x.lat))
        {
            double ex,ey,ez;
            lla_to_ecef(x.lat,x.lon,x.height_msl+(std::isfinite(x.geoid_sep)?x.geoid_sep:0),ex,ey,ez);
            double e,n,u;
            ecef_to_enu(ex,ey,ez,b->second[0],b->second[1],b->second[2],e,n,u);
            ext.d_h=std::sqrt(e*e+n*n);
            ext.d_v=u;
            agree_h.push_back(ext.d_h);
            agree_v.push_back(u);
        }
        ext_by_s.erase(a);
        ours_by_s.erase(b);
    };
    long long ext_q[7]={0,0,0,0,0,0,0};

    double t0=NAN;                 //(the first epoch: GPS seconds since week 0)
    double last_tow=NAN;
    int last_week=0;

    //(the rover's epoch less the base's, s: a recorded base's by absolute
    //time, on the rover's clock (BaseFeed::align, at the first epoch); a
    //live one's by time of week, as before)
    const bool base_abs=cfg.base_feed&&cfg.base_feed->recorded;
    auto rover_less_base=[base_abs](const RtkEpoch &r,const RtkEpoch &b)
    {
        return base_abs?((double)(r.week-b.week)*604800.0+(r.t-b.t)):std::remainder(r.t-b.t,604800.0);
    };
    auto rtk_process=[&](const PvtSettings &ps)
    {
        for(const RtkEpoch &b:cfg.base_feed->take())rtk_base.push_back(b);
        if(!rtk_rover.empty())
        {
            const RtkEpoch &rn=rtk_rover.back().e;
            while(!rtk_base.empty()&&(rover_less_base(rn,rtk_base.front())>65))rtk_base.pop_front();
        }
        while(rtk_base.size()>500000)rtk_base.pop_front();
        double bx[3];
        int bid,bgen=0;
        std::string bname,bant;
        if(!cfg.base_feed->station(bx,bid,bname,bant,&bgen))
        {
            while(rtk_rover.size()>10)rtk_rover.pop_front();
            return;
        }
        //(the base changed station, or moved: its epochs from before, never
        //solved with this position, and RTK started again, what it held
        //with them: its fixes were relative to the last one)
        if(bgen!=rtk_base_gen)
        {
            rtk_base.erase(std::remove_if(rtk_base.begin(),rtk_base.end(),[bgen](const RtkEpoch &b){return b.gen!=bgen;}),rtk_base.end());
            rtk_base_gen=bgen;
            rtk.reset();
            say("warning: RTK: the base station changed (another station, or its position moved): RTK starts again");
        }
        //(the base antenna's calibration, BaseFeed::antenna_model: in from
        //the first epoch solved; another later (another station's antenna)
        //starts RTK again, the base's observations having changed under the
        //filter by the difference)
        {
            std::string note;
            const std::shared_ptr<const AntexEntry> am=cfg.base_feed->antenna_model(&note);
            if(am!=rtk.settings.base_antenna)
            {
                if(rtk_model_said)
                {
                    rtk.reset();
                    say("RTK: the base antenna's calibration changed: RTK starts again");
                }
                rtk.settings.base_antenna=am;
            }
            if(!rtk_model_said||(note!=rtk_model_note))
            {
                rtk_model_said=true;
                rtk_model_note=note;
                say("RTK base antenna "+(bant.empty()?std::string("(none named)"):bant)+": "+note);
            }
        }
        while(!rtk_rover.empty())
        {
            RoverEp &re=rtk_rover.front();
            const RtkEpoch *match=nullptr;
            bool past=false;
            for(const RtkEpoch &b:rtk_base)
            {
                const double d=rover_less_base(re.e,b);
                if(std::abs(d)<=0.5)
                {
                    match=&b;
                    break;
                }
                if(d<-0.5)past=true;
            }
            //(the compact radio link's base, every N s: no epoch at the
            //rover's time, the base's last one up to hold_s older, at once
            //if the base won't send one at this time, else once it's gone
            //past it or two more rover epochs have come. Off (0) for every
            //other base: as before)
            if(!match)
            {
                double hold_s=0;
                int hold_every=0;
                cfg.base_feed->hold(hold_s,hold_every);
                if(hold_s>0)
                {
                    const RtkEpoch *last=nullptr;
                    for(const RtkEpoch &b:rtk_base)
                    {
                        const double d=rover_less_base(re.e,b);
                        if((d>0.5)&&(d<=hold_s))last=&b;
                    }
                    const double tr=std::fmod(std::fmod(re.e.t,604800.0)+604800.0,604800.0);
                    const bool due=(hold_every<=1)||(std::fabs(std::remainder(tr,(double)hold_every))<=0.5);
                    if(last&&(past||!due||(rtk_rover.size()>2)))match=last;
                }
            }
            if(!match)
            {
                if(past||(rtk_rover.size()>8))
                {
                    rtk_rover.pop_front();
                    continue;
                }
                break;
            }
            RtkEpoch b=*match;
            b.week=re.e.week+(int)std::lround((re.e.t-b.t)/604800.0-std::remainder(re.e.t-b.t,604800.0)/604800.0);
            PvtSettings eps=ps;
            eps.corrections.gps_week=re.e.week;
            const RtkResult r=rtk.update(re.e,b,bx,store,eps,re.approx);
            //(a base that lacks a band this receiver tracks (GeoNet's RINEX:
            //BeiDou's B2a): a fix by the candidates' weights needs
            //post_n_short phases in its set, not post_n. Said as it starts
            //(again, if the bands change, a minute apart at most), and the
            //GUI's number is the one it needs now)
            rtk_snap.post_n=std::max(rtk.settings.min_fix,rtk.post_n_need());
            if((rtk.settings.post>0)&&(rtk.settings.post_n_short>rtk.settings.post_n)&&rtk.base_short()&&(rtk.base_short()!=rtk_short_said)&&(re.tsig-rtk_short_said_t>=60))
            {
                static const char *const sys[4]={"GPS","Galileo","QZSS","BeiDou"};
                static const char *const band[8]={"L1","E1","L1","B1I","L5","E5a","L5","B2a"};
                std::string which,who;
                int nb=0;
                for(int k=0;k<8;k++)if(rtk.base_short()&(1<<k))
                {
                    which+=(which.empty()?"":", ")+std::string(band[k])+" for "+sys[k&3];
                    who+=(who.empty()?"":", ")+std::string(sys[k&3]);
                    nb++;
                }
                say(fmt("RTK: the base sends no %s, which this receiver tracks: %s %s on one band only, so a fix by the candidates' weights needs %d phases in its set, not %d",
                        which.c_str(),who.c_str(),(nb>1)?"are":"is",rtk.post_n_need(),rtk.settings.post_n));
                rtk_short_said=rtk.base_short();
                rtk_short_said_t=re.tsig;
            }
            //(RtkSettings::long_km: the far model said as it comes on and goes)
            if(r.long_model!=rtk_long_said)
            {
                say(rtk_long_words(r));
                rtk_long_said=r.long_model;
            }
            if(wrong_armed&&!std::isfinite(rtk.debug_wrong_hold[0]))
            {
                wrong_armed=false;
                say(fmt("RTK (test): wrong hold injected, %.1f s in",re.tsig));
            }
            if(r.dropped_hold)say(fmt("RTK: a held fix found wrong and dropped, %.1f s in (by %s)",re.tsig,
                                      r.by_float?"its shadow's float":(r.by_rejoin?"satellites back whole cycles off":"its shadow's fixes or its search")));
            if(const char *rl=getenv("GNSS_LC29H_RTKLOG"))
            {
                static FILE *rlf=fopen(rl,"w");
                if(rlf)fprintf(rlf,"%.1f,%d,%.2f,%.1f,%d,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",re.e.t,r.mode,r.ratio,rtk.ratio_needed(),r.n_dd,r.n_fixed,r.n_wl,r.n_sats,r.sigma_enu[0],r.sigma_enu[1],r.sigma_enu[2],r.enu[0],r.enu[1],r.enu[2]);
            }
            if(raw_out)for(const RtkFilter::Raw &w:rtk.last_raw)
                fprintf(raw_out,"%.1f,%s,%.4f,%.4f,%.1f,%.1f,%lld,%lld,%.3f\n",re.e.t,w.sat.str().c_str(),w.phase,w.code,w.el,w.az,w.rover_arc,w.base_arc,w.rate);
            const double tsig=re.tsig;
            //(the distance guard: the base too far to fix against, float only;
            //for the snapshot, and said as it starts and ends)
            rtk_snap.base_km=r.base_km;
            rtk_snap.max_km=r.max_km;
            rtk_snap.resume_km=r.resume_km;
            rtk_snap.bands=r.bands;
            rtk_snap.too_far=r.too_far;
            if(r.too_far!=rtk_far_said)
            {
                say(rtk_far_words(r));
                rtk_far_said=r.too_far;
            }
            if(r.mode>=RtkResult::Dgnss)
            {
                double lla[3];
                ecef_to_lla(r.x[0],r.x[1],r.x[2],lla[0],lla[1],lla[2]);
                rtk_snap.mode=r.mode;
                rtk_snap.t=tsig;
                rtk_snap.age=r.age;
                rtk_snap.ratio=r.ratio;
                rtk_snap.need=((rtk.settings.coherent>0)&&!r.holding)?NAN:rtk.ratio_needed();
                rtk_snap.post_fail=r.post_fail;
                rtk_snap.bie=r.bie?1:0;
                rtk_snap.still=r.still;
                rtk_snap.holding=r.holding;
                rtk_snap.sats=r.n_sats;
                rtk_snap.dd=r.n_dd;
                rtk_snap.fixed_dd=r.n_fixed;
                rtk_snap.lat=lla[0];
                rtk_snap.lon=lla[1];
                rtk_snap.height=lla[2];
                for(int j=0;j<3;j++)
                {
                    rtk_snap.enu[j]=r.enu[j];
                    rtk_snap.sigma_enu[j]=r.sigma_enu[j];
                }
                rtk_snap.baseline=r.baseline;
                rtk_snap.epochs++;
                if(r.mode==RtkResult::Fixed)
                {
                    rtk_snap.fixed++;
                    if(!std::isfinite(rtk_snap.first_fix))rtk_snap.first_fix=tsig;
                    if(rtk_fixed_x.size()<200000)rtk_fixed_x.push_back({r.x[0],r.x[1],r.x[2]});
                }
                else if(r.mode==RtkResult::Float)rtk_snap.floated++;
                ReceiverResult::RtkSol q;
                q.sample=(long long)std::llround(tsig);
                q.mode=r.mode;
                for(int j=0;j<3;j++)q.x[j]=r.x[j];
                q.ratio=r.ratio;
                q.dd=r.n_dd;
                if(replay||(result.rtk.size()<100000))result.rtk.push_back(q);
                rtk_bid=bid;
                //(its own at the same second: how far apart, both fixed)
                if(r.mode==RtkResult::Fixed)
                {
                    const long long key=(long long)std::llround(re.e.week*604800.0+re.e.t);
                    ours_by_s[key]={lla[0],lla[1],lla[2]};
                    compare(key);
                }
            }
            if(r.dropped_hold)say("RTK: the fix held was wrong (a filter that holds nothing kept fixing elsewhere, or its search found a better place): dropped, carrying on without it");
            if((r.mode>=RtkResult::Dgnss)&&(r.mode!=rtk_said)&&((r.mode==RtkResult::Fixed)||(tsig-rtk_said_t>=60)))
            {
                if((r.mode==RtkResult::Fixed)&&r.searched)
                    say(fmt("RTK fixed by its whole-cycle search (the ratio test hadn't passed): %d of %d double differences within a fifth of a cycle of whole ones there and held, its peak %.2f, %.2f over the best elsewhere, %.1f km from the base",
                            r.search_in,r.search_of,r.search_peak,r.search_margin,r.baseline/1000)+((rtk_snap.fixed==1)?fmt(" (the first fix, %.0f s in)",tsig):std::string()));
                else if((r.mode==RtkResult::Fixed)&&r.by_post)
                    say(fmt("RTK fixed: %d DD ambiguities, by how sure its best integers are among the candidates (the others' chance %.0e between them; the ratio %.1f), %.1f km from the base",r.n_fixed,r.post_fail,r.ratio,r.baseline/1000)+
                        ((rtk_snap.fixed==1)?fmt(" (the first fix, %.0f s in)",tsig):std::string()));
                else if((r.mode==RtkResult::Fixed)&&std::isfinite(r.coherence))
                    say(fmt("RTK fixed: %d DD ambiguities, its %d phases %.2f coherent there (the ratio %.1f), %.1f km from the base",r.n_fixed,r.coherence_n,r.coherence,r.ratio,r.baseline/1000)+
                        ((rtk_snap.fixed==1)?fmt(" (the first fix, %.0f s in)",tsig):std::string()));
                else if(r.mode==RtkResult::Fixed)say(fmt("RTK fixed: %d DD ambiguities, ratio %.1f, %.1f km from the base",r.n_fixed,r.ratio,r.baseline/1000)+
                                                 ((rtk_snap.fixed==1)?fmt(" (the first fix, %.0f s in)",tsig):std::string()));
                else if(r.mode==RtkResult::Float)say(fmt("RTK float: %d DD, the base's epoch %.1f s old",r.n_dd,r.age)+
                                                     (r.bie?fmt(" (its position: the candidates' places weighed, the best's weight %.2f)",r.bie_w):std::string())+
                                                     (r.too_far?fmt(" (float only: the base %.1f km away, limit %g km)",r.base_km,r.max_km):std::string()));
                else if(r.mode==RtkResult::Dgnss)say("RTK: code only (DGNSS)");
                rtk_said=r.mode;
                rtk_said_t=tsig;
            }
            if(rtk.settings.kinematic&&(r.holding!=rtk_held_said))
            {
                if(!std::isfinite(rtk_held_change))rtk_held_change=tsig;
                if(tsig-rtk_held_change>=3)
                {
                    if(r.holding)say("RTK kinematic: fixed and held, the antenna can move now (keep the sky in view)");
                    else if(r.too_far)say("RTK kinematic: the fix isn't held any more: the base is too far to fix against (float only)");
                    else say("RTK kinematic: the fix isn't held any more: stand still for it to fix again");
                    rtk_held_said=r.holding;
                    rtk_held_change=NAN;
                }
            }
            else rtk_held_change=NAN;
            rtk_rover.pop_front();
        }
        while(ext_by_s.size()>120)ext_by_s.erase(ext_by_s.begin());
        while(ours_by_s.size()>120)ours_by_s.erase(ours_by_s.begin());
    };

    //(on_nmea's NMEA 4.11 sentences for the position given out: its fields
    //here, its satellites once the epoch's snapshot has them, nmea_finish_epoch)
    NmeaFix nmea_fix;
    bool nmea_pending=false;
    //(rr: RTK's solution given out, null for the fix's)
    auto write_nmea=[&](int week,double tow,const double lla[3],int nsats,double hdop,int quality,double age,int station,char mode,const RtkResult *rr)
    {
        const bool all=cfg.on_nmea||(nmea&&cfg.nmea_extra);
        if((!nmea&&!all)||!std::isfinite(tow))return;
        tow=std::round(tow*100)/100;
        //(GPS-UTC with a leap second it schedules once its time's come, its
        //own second written 23:59:60)
        bool in_leap=false;
        const int leap=store.gps_utc.valid?store.gps_utc.leap_at(week,tow,&in_leap):cfg.leap_seconds;
        double speed=NAN,course=NAN;
        if(std::isfinite(last_venu[0]))
        {
            const double hs=std::sqrt(last_venu[0]*last_venu[0]+last_venu[1]*last_venu[1]);
            speed=hs*3600/1852;
            if(hs>0.1)course=std::fmod(std::atan2(last_venu[0],last_venu[1])*180/PI+360,360);
        }
        if(nmea&&!cfg.nmea_extra)
        {
            fputs((nmea_gga(week,tow,leap,lla[0],lla[1],lla[2],nsats,hdop,quality,age,station,in_leap)+nmea_rmc(week,tow,leap,lla[0],lla[1],speed,course,mode,in_leap)).c_str(),nmea);
            fflush(nmea);
        }
        if(!all)return;
        NmeaFix &f=nmea_fix;
        f=NmeaFix();
        f.gps_week=week;
        f.gps_tow=tow;
        f.leap_seconds=leap;
        f.leap_second=in_leap;
        f.lat=lla[0];
        f.lon=lla[1];
        f.height=lla[2];
        f.nsats=nsats;
        f.hdop=hdop;
        f.vdop=last_sol.vdop;
        f.quality=quality;
        f.age=age;
        f.station=station;
        f.mode=mode;
        if(std::isfinite(last_venu[0]))
        {
            f.speed_ms=std::sqrt(last_venu[0]*last_venu[0]+last_venu[1]*last_venu[1]);
            f.course_deg=course;
        }
        //(the sigmas: RTK's, else the navigation filter's; none from least
        //squares: no GST)
        if(rr)
        {
            for(int j=0;j<3;j++)f.sigma_enu[j]=rr->sigma_enu[j];
            f.cov_en=rr->cov_en;
        }
        else if(cfg.kalman)
        {
            f.sigma_enu[0]=nav.sigma_east;
            f.sigma_enu[1]=nav.sigma_north;
            f.sigma_enu[2]=nav.sigma_up;
            f.cov_en=nav.cov_en;
        }
        //(the satellites in it: RTK's, each once (its second band's not
        //another), or the fix's)
        if(rr)for(const SatId &x:rr->sats)f.used.push_back(rtk_real(x));
        else f.used=last_sol.sats;
        nmea_pending=true;
    };
    //(and with the epoch's satellites in view, the snapshot's: where the fix
    //puts each, its L1-band signal's C/N0; rms the fix's range residuals')
    auto nmea_finish_epoch=[&](const std::vector<ReceiverSnapshot::Sat> &sats,double rms)
    {
        if(!nmea_pending)return;
        nmea_pending=false;
        NmeaFix &f=nmea_fix;
        f.rms=rms;
        f.sky=true;
        for(const ReceiverSnapshot::Sat &s:sats)
        {
            NmeaFix::Sat x;
            x.sat=s.sat;
            //(NMEA 4.11's signals: GPS's and QZSS's L1 C/A 1, Galileo's E1
            //B/C 7, BeiDou's B1I 1)
            x.signal_id=(s.sat.system==System::Galileo)?7:1;
            x.el=s.el;
            x.az=s.az;
            x.cn0=s.cn0;
            f.in_view.push_back(x);
        }
        const std::string out=nmea_sentences(f);
        if(nmea&&cfg.nmea_extra)
        {
            fputs(out.c_str(),nmea);
            fflush(nmea);
        }
        if(cfg.on_nmea)cfg.on_nmea(out);
    };

    //(a snapshot's RTK: the last epoch solved, the base and its caster)
    auto fill_rtk=[&](ReceiverSnapshot &sn)
    {
        if(!cfg.base_feed)return;
        sn.rtk=rtk_snap;
        sn.rtk.on=true;
        double bx[3];
        int bid;
        std::string bname,bant;
        if(cfg.base_feed->station(bx,bid,bname,bant))
        {
            ecef_to_lla(bx[0],bx[1],bx[2],sn.rtk.base_lat,sn.rtk.base_lon,sn.rtk.base_height);
            sn.rtk.base_id=bid;
            sn.rtk.base_name=bname;
            sn.rtk.base_antenna=bant;
            //(and whether its phase centre offset is applied, for the RTK tab)
            std::string note;
            cfg.base_feed->antenna_model(&note);
            if(!note.empty())sn.rtk.base_antenna+=(bant.empty()?std::string():std::string("; "))+note;
        }
        cfg.base_feed->caster(sn.rtk.connected,sn.rtk.bytes,sn.rtk.caster_state);
        sn.rtk.datum=cfg.base_feed->datum();
        if(std::isfinite(sn.rtk.t))sn.rtk.age+=sn.t-sn.rtk.t;
        sn.rtk.current=sn.rtk.current&&std::isfinite(sn.rtk.t)&&(sn.t-sn.rtk.t<1.5);
    };

    //---- an epoch of its measurements
    //(looking into it: GNSS_LC29H_MOVE="START:SECONDS:EAST:NORTH:UP;..." with
    //GNSS_LC29H_POS=LAT,LON,H (where the antenna is): the antenna moved, in
    //the measurements: from START s into the run, over SECONDS, by that many
    //metres, one move after another, each on top of the last. Every code,
    //phase and Doppler is changed by what that move does to its satellite's
    //range. A still antenna's recording made a moving one's, the truth
    //known)
    struct Move
    {
        double start=0,secs=1,enu[3]={0,0,0};
    };
    std::vector<Move> moves;
    double move_p[3]={NAN,NAN,NAN},move_lat=0,move_lon=0;
    if(const char *mv=getenv("GNSS_LC29H_MOVE"))
    {
        double la=NAN,lo=NAN,h=NAN;
        if(const char *pp=getenv("GNSS_LC29H_POS"))sscanf(pp,"%lf,%lf,%lf",&la,&lo,&h);
        if(std::isfinite(h))
        {
            lla_to_ecef(la,lo,h,move_p[0],move_p[1],move_p[2]);
            move_lat=la*M_PI/180;
            move_lon=lo*M_PI/180;
            std::string str=mv;
            size_t at=0;
            while(at<str.size())
            {
                size_t end=str.find(';',at);
                if(end==std::string::npos)end=str.size();
                Move m;
                if(sscanf(str.substr(at,end-at).c_str(),"%lf:%lf:%lf:%lf:%lf",&m.start,&m.secs,&m.enu[0],&m.enu[1],&m.enu[2])==5)moves.push_back(m);
                at=end+1;
            }
            say(fmt("LC29H: looking into it: %zu moves of the antenna put into its measurements (GNSS_LC29H_MOVE)",moves.size()));
        }
    }
    auto move_at=[&](double tsig,double d[3],double v[3])
    {
        double enu[3]={0,0,0},venu[3]={0,0,0};
        for(const Move &m:moves)
        {
            const double secs=std::max(1e-3,m.secs);
            const double f=std::min(1.0,std::max(0.0,(tsig-m.start)/secs));
            for(int j=0;j<3;j++)enu[j]+=f*m.enu[j];
            if((tsig>m.start)&&(tsig<m.start+secs))for(int j=0;j<3;j++)venu[j]+=m.enu[j]/secs;
        }
        const double sl=std::sin(move_lat),cl=std::cos(move_lat),so=std::sin(move_lon),co=std::cos(move_lon);
        auto rot=[&](const double *e,double *x)
        {
            x[0]=-so*e[0]-sl*co*e[1]+cl*co*e[2];
            x[1]=co*e[0]-sl*so*e[1]+cl*so*e[2];
            x[2]=cl*e[1]+sl*e[2];
        };
        rot(enu,d);
        rot(venu,v);
    };
    auto do_epoch=[&](const RtcmEpoch &ep_in)
    {
        RtcmEpoch ep_moved;
        if(!moves.empty())
        {
            ep_moved=ep_in;
            const double tabs_m=ep_in.week*604800.0+ep_in.tow;
            double d[3],v[3];
            move_at(std::isfinite(t0)?(tabs_m-t0):0.0,d,v);
            PvtSettings q=pvt_settings(ep_in.week);
            q.sbas=nullptr;
            for(int band=0;band<2;band++)
            {
                std::vector<RtcmObs> &ob=band?ep_moved.obs5:ep_moved.obs;
                std::vector<PvtObs> po;
                std::map<SatId,size_t> of;
                for(size_t i=0;i<ob.size();i++)
                {
                    const RtcmObs &o=ob[i];
                    if(!std::isfinite(o.C)||!std::isfinite(o.freq)||(of.count(o.sat)&&!o.l1c))continue;
                    PvtObs x;
                    x.sat=o.sat;
                    double tsv=ep_in.tow-o.C/C_LIGHT-((o.sat.system==System::BeiDou)?14.0:0.0);
                    if(tsv<0)tsv+=604800;
                    if(tsv>=604800)tsv-=604800;
                    x.tsv=tsv;
                    x.cn0=o.S;
                    if(!of.count(o.sat))
                    {
                        po.push_back(x);
                        of[o.sat]=i;
                    }
                }
                if(po.empty())continue;
                std::vector<PvtSat> sv=pvt_satellites(po,ep_in.tow,store,q);
                std::map<SatId,std::array<double,3>> los;
                for(const PvtSat &sx:sv)
                {
                    double S[3],V[3];
                    pvt_rotated(sx,move_p,true,S,V);
                    const double r=std::sqrt((S[0]-move_p[0])*(S[0]-move_p[0])+(S[1]-move_p[1])*(S[1]-move_p[1])+(S[2]-move_p[2])*(S[2]-move_p[2]));
                    los[sx.sat]={(S[0]-move_p[0])/r,(S[1]-move_p[1])/r,(S[2]-move_p[2])/r};
                }
                for(RtcmObs &o:ob)
                {
                    auto li=los.find(o.sat);
                    if((li==los.end())||!std::isfinite(o.freq))
                    {
                        //(no ephemeris yet: its measurements can't be moved,
                        //and aren't given)
                        o.C=NAN;
                        o.L=NAN;
                        continue;
                    }
                    const double dr=-(li->second[0]*d[0]+li->second[1]*d[1]+li->second[2]*d[2]);
                    const double drr=-(li->second[0]*v[0]+li->second[1]*v[1]+li->second[2]*v[2]);
                    if(std::isfinite(o.C))o.C+=dr;
                    if(std::isfinite(o.L))o.L+=dr*o.freq/C_LIGHT;
                    if(std::isfinite(o.D))o.D-=drr*o.freq/C_LIGHT;
                }
            }
        }
        const RtcmEpoch &ep=moves.empty()?ep_in:ep_moved;
        const int week=ep.week;
        const double t_rx=ep.tow;
        const double tabs=week*604800.0+t_rx;
        if(!std::isfinite(t0))
        {
            t0=tabs;
            //(a recorded base on the rover's clock: its epochs, and the times
            //its ephemerides are taken by below)
            if(cfg.base_feed)
            {
                const int k=cfg.base_feed->align(tabs);
                if(k)say(fmt("RTK: the recorded base's times moved %+d week(s) to the rover's clock",k));
            }
        }
        const double tsig=tabs-t0;
        last_tow=t_rx;
        last_week=week;
        epochs.week_hint=week;
        epochs.tow_hint=t_rx;
        ss.gps_week=week;
        n_epochs++;
        //(BDGIM from the state or a nav file: its coefficients are a fit for 2
        //hours, where Klobuchar's and NeQuick G's are for days: let go if
        //older than bdgim_max_age; --iono bdgim keeps it)
        if(!bdgim_aged)
        {
            bdgim_aged=true;
            if(store.bds_iono.valid&&store.bds_iono.sent.known()&&(cfg.iono_model!="bdgim"))
            {
                const double age=(week-store.bds_iono.sent.week)*604800.0+(t_rx-store.bds_iono.sent.tow);
                if(std::abs(age)>cfg.bdgim_max_age)
                {
                    store.bds_iono.valid=false;
                    say(fmt("LC29H: BeiDou's BDGIM coefficients from the state are %.0f h old: not used",age/3600.0));
                }
            }
        }
        const PvtSettings ps=pvt_settings(week);
        //(the ephemerides the corrections' stream carries: before the
        //module's own are in, a position from them. A recording played back:
        //those that came since it began, as they would have live)
        if(cfg.base_feed)
        {
            int got=0;
            for(Ephemeris &e:cfg.base_feed->take_ephemerides(replay?t0:-1e300,tabs))
            {
                //(only to fill gaps in its own, and only where it agrees with
                //them: add_base_ephemeris)
                e.source=base_ephemeris_source;
                bool refused=false;
                double off=NAN;
                if(add_base_ephemeris(store,e,&refused,&off))
                {
                    n_eph_base++;
                    got++;
                }
                else if(refused)
                {
                    n_eph_base_refused++;
                    if(said_eph_refused.insert(e.sat).second)
                        say(fmt("warning: LC29H: the corrections' stream's ephemeris of %s (IOD %.0f) puts it %.0f m from where the module's own does: not used",
                                e.sat.str().c_str(),e.iode,off));
                }
            }
            if(got&&!said_eph_base)
            {
                say(fmt("LC29H: %d ephemerides from the corrections' stream, %.0f s in",got,tsig));
                said_eph_base=true;
            }
        }
        if(n_epochs%300==0)save_state(week,t_rx);

        //(the second bands, by satellite)
        std::map<SatId,std::pair<const RtcmObs*,long long>> b2;
        for(size_t i=0;i<ep.obs5.size();i++)b2[ep.obs5[i].sat]={&ep.obs5[i],(i<ep.arc5.size())?ep.arc5[i]:-1};

        //(the fetched biases, once: at this epoch's boundary, and what the
        //fetch has said)
        if(auto fetched=bias_fetch.take())biases=*fetched;
        const std::string bias_fetch_said=bias_fetch.take_message();
        if(!bias_fetch_said.empty())say(bias_fetch_said);
        //---- the fix: each satellite's L1-band code, its ionosphere from its
        //two bands where it has both
        std::vector<PvtObs> po;
        int n_measured=0;
        std::map<SatId,IonoLevel> level_now;
        //(looking into it: GNSS_IONO_MEAS_SYS, the systems whose satellites'
        //ionospheres get measured (G, J, E, C; default all). One system at a
        //time, to attribute a fix's offset to it)
        const std::string meas_sys=getenv("GNSS_IONO_MEAS_SYS")?getenv("GNSS_IONO_MEAS_SYS"):"GJECR";
        for(size_t i=0;i<ep.obs.size();i++)
        {
            const RtcmObs &o=ep.obs[i];
            if(o.l1c||!std::isfinite(o.C)||bds_geo(o.sat))continue;
            const bool meas_ok=meas_sys.find(o.sat.str().c_str()[0])!=std::string::npos;
            PvtObs p;
            p.sat=o.sat;
            double tsv=t_rx-o.C/C_LIGHT-((o.sat.system==System::BeiDou)?14.0:0.0);
            if(tsv<0)tsv+=604800;
            if(tsv>=604800)tsv-=604800;
            p.tsv=tsv;
            p.cn0=o.S;
            //(Hz on L1's wavelength, as the fix takes it: B1I's is another)
            if(std::isfinite(o.D)&&std::isfinite(o.freq))p.doppler=o.D*F_L1/o.freq;
            auto it=b2.find(o.sat);
            //(--iono dual: measured, where the satellite's own delay between
            //the two signals is known: a metre or several (BeiDou's B1I to B2a
            //most), which on the first live run, 3 December, put the fixes
            //metres out. From --biases' file (each signal pair's DSB), else
            //Galileo's from its broadcast BGD(E1,E5a): their E1 less E5a delay
            //is -(f1^2/f5a^2-1)*BGD, so k times it is -c*BGD (CAS's DSBs for
            //30 November agreed with the BGDs of 5 December to 0.36 ns sd).
            //A satellite without one has the model's. The receiver's own
            //delay is the same for every satellite of a clock:
            //pvt_corrections takes it off)
            //(auto, too: measured where that's the better, IonoChooser)
            const bool two_band=(cfg.iono_model=="dual")||(cfg.iono_model=="auto");
            //(looking into it: GNSS_IONO_AUTO_MEAS, auto's epochs to level
            //over before it trusts a measurement)
            const int auto_meas_min=getenv("GNSS_IONO_AUTO_MEAS")?std::max(1,atoi(getenv("GNSS_IONO_AUTO_MEAS"))):cfg.iono_auto_min;
            double sat_dsb=NAN;
            if(two_band&&(it!=b2.end()))
            {
                const RtcmObs &q=*it->second.first;
                if(biases.satellites()>0)sat_dsb=biases.dsb(o.sat,"C"+o.code,"C"+q.code);
                if(!std::isfinite(sat_dsb)&&(o.sat.system==System::Galileo)&&std::isfinite(o.freq)&&std::isfinite(q.freq))
                {
                    const Ephemeris *e=store.closest(o.sat,week,t_rx);
                    const double g=o.freq*o.freq/(q.freq*q.freq);
                    if(e&&(e->bgd_e1e5a!=0))sat_dsb=-(g-1)*e->bgd_e1e5a*C_LIGHT;
                }
            }
            if(two_band&&meas_ok&&std::isfinite(sat_dsb)&&(it!=b2.end())&&std::isfinite(it->second.first->C)&&std::isfinite(o.freq)&&std::isfinite(it->second.first->freq))
            {
                const RtcmObs &q=*it->second.first;
                const double f1=o.freq,f2=q.freq;
                const double k=f2*f2/(f1*f1-f2*f2);
                //(I1 = k*(P2-P1+DSB(1-2)): the satellite's delay off)
                const double code=(q.C-o.C+sat_dsb)*k;
                //(only levelled by the carriers, over an arc of at least
                //iono_dual_min epochs: the module's two codes' difference is
                //2 m or so an epoch and slow, 30 to 100 s, so a few minutes'
                //level is a metre out, worse than the model; 5 December's
                //2 to 4 minute recordings were)
                double iono=NAN,iono_var=NAN;
                long long arc_n=0;
                const long long a1=(i<ep.arc.size())?ep.arc[i]:-1,a2=it->second.second;
                if(std::isfinite(o.L)&&std::isfinite(q.L)&&!o.half&&!q.half&&(a1>0)&&(a2>0))
                {
                    const double phase=(C_LIGHT/f1*o.L-C_LIGHT/f2*q.L)*k;
                    IonoLevel l=iono_level.count(o.sat)?iono_level[o.sat]:IonoLevel();
                    if((l.arc1!=a1)||(l.arc5!=a2))l=IonoLevel{a1,a2,0,0};
                    l.sum+=code-phase;
                    l.sum2+=(code-phase)*(code-phase);
                    l.n++;
                    level_now[o.sat]=l;
                    arc_n=l.n;
                    //(auto: from iono_auto_min epochs, with its variance: the
                    //codes' difference's own scatter in this arc, slow (about
                    //100 s: 2*100/n independent looks), and 0.15 m for the
                    //satellite's delay and what multipath doesn't average out.
                    //IonoChooser weighs it against the model's)
                    const bool is_auto=(cfg.iono_model=="auto");
                    if(l.n>=(is_auto?auto_meas_min:cfg.iono_dual_min))
                    {
                        iono=phase+l.sum/(double)l.n;
                        if(is_auto)
                        {
                            const double m=l.sum/(double)l.n;
                            const double sd2=std::max(l.sum2/(double)l.n-m*m,0.0);
                            iono_var=sd2*std::min(1.0,200.0/(double)l.n)+0.15*0.15;
                        }
                    }
                }
                //(a delay that can't be: a wrong pairing, a code glitch)
                if(std::isfinite(iono)&&(iono>-5)&&(iono<60))
                {
                    p.iono_measured=iono;
                    p.iono_measured_var=iono_var;
                    n_measured++;
                    //(--iono-dual-l5: its range from its second band's code,
                    //the module's cleaner one (on the roof, 3 December, L5's
                    //double differences 0.7-2 m rms against L1's 2-4), made
                    //an L1 range: P5-(g-1)*I1+DSB(1-5), g=f1^2/f2^2. The
                    //measured I1 carries k times the module's own delay
                    //between its bands, and (g-1)*k is 1, so that comes off
                    //here exactly, and P5's ionosphere with it; what's left
                    //is the L1 range's, I1 as measured, which the fix takes off)
                    if(cfg.iono_dual_l5&&(arc_n>=cfg.iono_dual_min))
                    {
                        const double g=f1*f1/(f2*f2);
                        const double c5=q.C-(g-1)*iono+sat_dsb;
                        double t5=t_rx-c5/C_LIGHT-((o.sat.system==System::BeiDou)?14.0:0.0);
                        if(t5<0)t5+=604800;
                        if(t5>=604800)t5-=604800;
                        p.tsv=t5;
                    }
                }
            }
            po.push_back(p);
        }
        iono_level.swap(level_now);
        PvtResult pr;
        if(cfg.kalman)pr=nav.update(po,t_rx,tsig,store,ps,have_fix?last_sol.x:nullptr);
        else pr=solve_pvt(po,t_rx,store,ps,have_fix?last_sol.x:nullptr);
        last_pr=pr;
        //(looking into it: GNSS_IONO_DBG, the satellites used and left out)
        if(getenv("GNSS_IONO_DBG")&&pr.ok)
        {
            std::string ex;
            for(const SatId &s:pr.excluded)ex+=" "+s.str();
            fprintf(stderr,"PVT %.1f gps %d gal %d bds %d rms %.2f meas %d excluded%s\n",tsig,pr.n_gps,pr.n_gal,pr.n_bds,pr.residual_rms,n_measured,ex.c_str());
        }
        if(pr.ok)
        {
            Solution sol=pr.sol;
            sol.sample=(long long)std::llround(tsig);
            if(!std::isfinite(sol.gps_tow))sol.gps_tow=t_rx-sol.x[3]/C_LIGHT;
            if(!have_fix)
            {
                first_fix=tsig;
                say(fmt("LC29H: the first fix, %.0f s in, %d satellites",tsig,(int)sol.sats.size()));
            }
            have_fix=true;
            n_fixes++;
            last_sol=sol;
            ecef_to_lla(sol.x[0],sol.x[1],sol.x[2],last_lla[0],last_lla[1],last_lla[2]);
            for(int j=0;j<3;j++)last_venu[j]=NAN;
            if(std::isfinite(sol.vel[0]))ecef_to_enu(sol.x[0]+sol.vel[0],sol.x[1]+sol.vel[1],sol.x[2]+sol.vel[2],last_lla[0],last_lla[1],last_lla[2],last_venu[0],last_venu[1],last_venu[2]);
            std::array<double,3> lla={{last_lla[0],last_lla[1],last_lla[2]}},enu={{0,0,0}};
            if(cfg.have_reference)ecef_to_enu(sol.x[0],sol.x[1],sol.x[2],cfg.reference_lla[0],cfg.reference_lla[1],cfg.reference_lla[2],enu[0],enu[1],enu[2]);
            if(replay||(result.solutions.size()<100000))
            {
                result.solutions.push_back(sol);
                result.solutions_lla.push_back(lla);
                result.solutions_enu.push_back(enu);
            }
            const std::string model=pr.bdgim?"BDGIM":(pr.nequick?"NeQuick G":(pr.default_iono?"Klobuchar (default)":"Klobuchar"));
            const std::string io=(cfg.iono_model=="auto")?("auto, "+model+((n_measured>0)?" and measured":"")):((n_measured>0)?"L1/L5 measured":model);
            if(io!=iono_said)
            {
                //(auto: the model, its shape from the satellites measured
                //from both bands; dual: the measured values themselves)
                if(cfg.iono_model=="auto")
                {
                    if(n_measured>0)say(fmt("LC29H: the ionosphere: %s, corrected by the ionosphere measured from both bands (%d satellites)",model.c_str(),n_measured));
                    else say(fmt("LC29H: the ionosphere: %s, nothing measured from both bands yet",model.c_str()));
                }
                else if(n_measured>0)say(fmt("LC29H: the ionosphere from its two bands (%d satellites), the model's for the others",n_measured));
                iono_said=io;
            }
            //(what it is now, for the GUI: auto says each satellite's)
            if(cfg.iono_model=="auto")
            {
                const int b=chooser.best;
                if(b!=chooser_said)
                {
                    std::string all;
                    for(int m=0;m<3;m++)if(std::isfinite(chooser.ms[m]))all+=fmt(" %s %.2f m",IonoChooser::name(m),std::sqrt(chooser.ms[m]));
                    say(fmt("LC29H: the model agreeing best with the measured ionosphere is now %s (its pattern from the measured, rms:%s)",IonoChooser::name(b),all.c_str()));
                    chooser_said=b;
                }
                const std::string agree=((b>=0)&&std::isfinite(chooser.ms[b]))?fmt(", the model agreeing best with the measured, %.2f m",std::sqrt(chooser.ms[b])):"";
                if(chooser.n_measured>0)
                    iono_status=fmt("best for each satellite: %d measured from both bands (%.0f%% weight), ",chooser.n_measured,100*chooser.weight)+
                                model+fmt(" for %d",chooser.n_model)+agree;
                else iono_status=model+" for all (none measured yet: from a minute of tracking, where the satellite's delay between its bands is known)";
            }
            else iono_status.clear();
        }

        //---- RTK: its carrier phases, in arcs as its slips found here say
        std::vector<long long> arc1,arc5;
        arcs_of(ep,ps,arc1,arc5);
        //---- as a base (the caster, --rtcm): every signal of both bands as
        //its own RTK has them below: the carrier phase only where it takes
        //it (an arc: its steps checked, not slipped in settle_s, its C/N0 up
        //to its kind's), its lock time started again at each new arc (a
        //slip found here, which the module's own lock times often don't
        //say), its half cycle flag as the module's. Its codes as they are:
        //their errors (metres, shared after a restart) are the rover's
        //filter's to carry (code_bias_sd), as against any base
        if(cfg.on_signals)
        {
            std::vector<ObsSignal> sig;
            for(int band=0;band<2;band++)
            {
                const std::vector<RtcmObs> &v=band?ep.obs5:ep.obs;
                const std::vector<long long> &a=band?arc5:arc1;
                for(size_t i=0;i<v.size();i++)
                {
                    const RtcmObs &o=v[i];
                    if(o.l1c||!std::isfinite(o.C)||bds_geo(o.sat)||o.code.empty())continue;
                    const long long arc=(i<a.size())?a[i]:-1;
                    long long &was=base_arc[{o.sat,band}];
                    ObsSignal s;
                    s.sat=o.sat;
                    s.code=o.code;
                    s.C=o.C;
                    s.L=(arc>=0)?o.L:NAN;
                    s.D=o.D;
                    s.S=o.S;
                    s.lli=(((arc>=0)&&(arc!=was))?1:0)|(o.half?2:0);
                    was=arc;
                    sig.push_back(s);
                }
            }
            cfg.on_signals(week,t_rx,sig);
        }
        //(and its ephemerides, every nav_every_s: each satellite's in the
        //epoch nearest now, within 2 hours, never an almanac's; BeiDou's its
        //own B1I ones, 1042's form as they came)
        if(cfg.on_nav&&!(tsig-last_nav_out<cfg.nav_every_s))
        {
            last_nav_out=tsig;
            std::vector<Ephemeris> eph;
            std::set<SatId> seen;
            for(const RtcmObs &o:ep.obs)
            {
                if(o.l1c||bds_geo(o.sat)||!seen.insert(o.sat).second)continue;
                const double tt=t_rx-system_time_offset(o.sat.system);
                const Ephemeris *e=store.closest(o.sat,week,tt);
                if(e&&(e->source!="almanac")&&(std::abs((tt-e->toe)+604800.0*(week-e->week))<=7200))eph.push_back(*e);
            }
            if(!eph.empty())cfg.on_nav(eph);
        }
        //---- the daily RINEX file's epoch, every --obs-daily interval of GPS time
        if(!cfg.obs_daily_dir.empty()&&!daily_failed)
        {
            if(!daily_ready)
            {
                daily.marker=cfg.marker_name;
                daily.marker_number=(cfg.marker_number>=0)?(char)('0'+std::min(9,cfg.marker_number)):'0';
                daily.marker_number_given=cfg.marker_number>=0;
                //(0 the LC29H, 1 the SDR: this is the LC29H's)
                daily.receiver_number=(cfg.receiver_number>=0)?(char)('0'+std::min(9,cfg.receiver_number)):'0';
                //(REC # / TYPE / VERS: the module's model and firmware when it
                //has said them; else the input's type and this build)
                if(!setup.firmware.empty())
                {
                    daily.receiver="LC29H(DA)";
                    daily.receiver_version=setup.firmware;
                    daily.receiver_alt=cfg.receiver_type;
                }
                else
                {
                    daily.receiver=cfg.receiver_type;
                    daily.receiver_version=build_git;
                    daily.receiver_alt="LC29H(DA)";
                }
                daily.country=cfg.country;
                daily.antenna=cfg.antenna_type;
                for(int j=0;j<3;j++)daily.ant_delta[j]=cfg.antenna_delta[j];
                daily.types.clear();
                daily.types['G']={"C1C","L1C","D1C","S1C","C5Q","L5Q","D5Q","S5Q"};
                daily.types['J']=daily.types['G'];
                daily.types['E']={"C1C","L1C","D1C","S1C","C5Q","L5Q","D5Q","S5Q"};
                daily.types['C']={"C2I","L2I","D2I","S2I","C5P","L5P","D5P","S5P"};
                daily.log=[&](const std::string &m){say(m);};
                std::string err;
                if(!daily.open(cfg.obs_daily_dir,cfg.obs_daily_interval,err))
                {
                    say(err);
                    daily_failed=true;
                }
                else daily_ready=true;
            }
            const double iv=(cfg.obs_daily_interval>0)?cfg.obs_daily_interval:30;
            const double q=t_rx/iv;
            if(daily_ready&&(std::abs(q-std::round(q))<1e-3))
            {
                std::vector<ObsSignal> sig;
                int n_sig=0;
                for(int band=0;band<2;band++)
                {
                    const std::vector<RtcmObs> &v=band?ep.obs5:ep.obs;
                    for(const RtcmObs &o:v)
                    {
                        if(o.l1c||!std::isfinite(o.C)||bds_geo(o.sat)||o.code.empty())continue;
                        const std::pair<SatId,int> key{o.sat,band};
                        ObsSignal s;
                        s.sat=o.sat;
                        s.code=o.code;
                        s.C=o.C;
                        s.L=o.L;
                        s.D=o.D;
                        s.S=o.S;
                        auto li=daily_lli.find(key);
                        auto hf=daily_half.find(key);
                        s.lli=((li!=daily_lli.end())?(li->second&1):0)|(((hf!=daily_half.end())&&hf->second)?2:0);
                        sig.push_back(s);
                        if(li!=daily_lli.end())li->second&=~1;
                        n_sig++;
                    }
                }
                if(n_sig>0)
                {
                    //(the file's APPROX POSITION: this receiver's, once it has one)
                    if(have_fix)for(int j=0;j<3;j++)daily.approx[j]=last_sol.x[j];
                    daily.write(week,t_rx,sig,daily_restart?1:0);
                    daily_restart=false;
                }
            }
        }
        RtkEpoch fe;
        fe.week=week;
        fe.t=t_rx;
        for(size_t i=0;i<ep.obs.size();i++)
        {
            const RtcmObs &o=ep.obs[i];
            if(getenv("GNSS_LC29H_OBSDBG"))fprintf(stderr,"OBS %.1f %s 1 C %d L %d half %d lock %.0f S %.0f arc %lld eph %d\n",ep.tow,o.sat.str().c_str(),(int)std::isfinite(o.C),(int)std::isfinite(o.L),(int)o.half,o.lock_s,o.S,(long long)arc1[i],(int)store.has(o.sat));
            if(o.l1c||!std::isfinite(o.C)||bds_geo(o.sat))continue;
            RtkObs x;
            x.sat=o.sat;
            x.C=o.C;
            x.L=o.L;
            x.S=o.S;
            x.D=o.D;
            x.freq=o.freq;
            x.half=o.half;
            x.data=rtk_data_channel(o.sat.system,o.code);
            x.arc=arc1[i];
            x.young=(i<young1.size())&&young1[i];
            fe.obs.push_back(x);
        }
        //(its second band's: L5, E5a, B2a, each as a satellite of its own,
        //rtk_band2)
        for(size_t i=0;i<ep.obs5.size();i++)
        {
            const RtcmObs &o=ep.obs5[i];
            if(getenv("GNSS_LC29H_OBSDBG"))fprintf(stderr,"OBS %.1f %s 5 C %d L %d half %d lock %.0f S %.0f arc %lld eph %d\n",ep.tow,o.sat.str().c_str(),(int)std::isfinite(o.C),(int)std::isfinite(o.L),(int)o.half,o.lock_s,o.S,(long long)arc5[i],(int)store.has(o.sat));
            if(!std::isfinite(o.C)||bds_geo(o.sat))continue;
            RtkObs x;
            x.sat=rtk_band2(o.sat);
            x.C=o.C;
            x.L=o.L;
            x.S=o.S;
            x.D=o.D;
            x.freq=o.freq;
            x.half=o.half;
            x.data=rtk_data_channel(o.sat.system,o.code);
            x.arc=arc5[i];
            x.young=(i<young5.size())&&young5[i];
            fe.obs.push_back(x);
        }
        //(looking into it: GNSS_LC29H_RTK_ONLY=GE, say, only those systems'
        //satellites into RTK; J for QZSS)
        if(const char *only=getenv("GNSS_LC29H_RTK_ONLY"))
        {
            std::vector<RtkObs> keep;
            for(const RtkObs &x:fe.obs)
            {
                const SatId r=rtk_real(x.sat);
                const char c=r.qzss()?'J':system_letter(r.system);
                if(strchr(only,c))keep.push_back(x);
            }
            fe.obs.swap(keep);
        }
        //(looking into it: GNSS_LC29H_SKYMASK=AZ1,AZ2,EL: the satellites from
        //azimuth AZ1 round to AZ2 under EL degrees left out of RTK, a wall
        //there; where they were the epoch before)
        if(const char *sm=getenv("GNSS_LC29H_SKYMASK"))
        {
            double a1=0,a2=0,el=0;
            if(sscanf(sm,"%lf,%lf,%lf",&a1,&a2,&el)==3)
            {
                std::vector<RtkObs> keep;
                for(const RtkObs &x:fe.obs)
                {
                    auto it=sky_was.find(rtk_real(x.sat));
                    bool out=false;
                    if(it!=sky_was.end())
                    {
                        const double az=it->second.first;
                        const bool in=(a1<=a2)?((az>=a1)&&(az<=a2)):((az>=a1)||(az<=a2));
                        out=in&&(it->second.second<el);
                    }
                    if(!out)keep.push_back(x);
                }
                fe.obs.swap(keep);
            }
        }
        RtkResult rr;
        bool use_rtk=false;
        if(cfg.base_feed)
        {
            static const double rtk_after=getenv("GNSS_LC29H_RTK_AFTER")?atof(getenv("GNSS_LC29H_RTK_AFTER")):-1;
            if(have_fix&&pr.ok&&(tsig>=rtk_after))
            {
                RoverEp re;
                re.e=fe;
                for(int j=0;j<3;j++)re.approx[j]=last_sol.x[j];
                re.tsig=tsig;
                rtk_rover.push_back(re);
            }
            rtk_process(ps);
            use_rtk=have_fix&&rtk.carry(fe,store,ps,rr);
            if(use_rtk)
            {
                ecef_to_lla(rr.x[0],rr.x[1],rr.x[2],rtk_snap.lat,rtk_snap.lon,rtk_snap.height);
                for(int j=0;j<3;j++)rtk_snap.enu[j]=rr.enu[j];
                rtk_snap.baseline=rr.baseline;
                rtk_snap.t=tsig;
                rtk_snap.age=rr.age;
            }
            rtk_snap.current=use_rtk;
        }

        //---- this receiver's position out (NMEA)
        if(have_fix&&pr.ok)
        {
            if(use_rtk)
            {
                double lla[3];
                ecef_to_lla(rr.x[0],rr.x[1],rr.x[2],lla[0],lla[1],lla[2]);
                const char m=(rr.mode==RtkResult::Fixed)?'R':((rr.mode==RtkResult::Float)?'F':'D');
                write_nmea(week,last_sol.gps_tow,lla,rr.n_sats,last_sol.hdop,rr.mode,rr.age,rtk_bid,m,&rr);
            }
            else write_nmea(week,last_sol.gps_tow,last_lla,(int)last_sol.sats.size(),last_sol.hdop,1,NAN,-1,'A',nullptr);
        }

        //---- the snapshot
        ReceiverSnapshot sn;
        sn.t=tsig;
        sn.gps_week=week;
        sn.gps_tow=t_rx;
        sn.leap_seconds=store.gps_utc.valid?store.gps_utc.leap_at(week,t_rx):cfg.leap_seconds;
        sn.input=link->description();
        sn.fs=0;
        sn.first_fix=first_fix;
        sn.solver=cfg.kalman?"filter "+cfg.dynamics:"least squares";
        sn.iono=!iono_status.empty()?iono_status:(iono_said.empty()?"none":iono_said);
        sn.state_dir=cfg.state_dir;
        if(have_fix&&pr.ok)
        {
            sn.fix=true;
            sn.lat=last_lla[0];
            sn.lon=last_lla[1];
            sn.height=last_lla[2];
            sn.height_msl=last_lla[2]-geoid_height_egm96(last_lla[0],last_lla[1]);
            sn.hdop=last_sol.hdop;
            sn.vdop=last_sol.vdop;
            sn.clock_bias=last_sol.x[3];
            sn.clock_drift=last_sol.clock_drift;
            for(int j=0;j<3;j++)sn.vel_enu[j]=last_venu[j];
            if(cfg.kalman)
            {
                sn.sigma_enu[0]=nav.sigma_east;
                sn.sigma_enu[1]=nav.sigma_north;
                sn.sigma_enu[2]=nav.sigma_up;
            }
            for(const SatId &x:last_sol.sats)
            {
                if(x.qzss())sn.used_qzss++;
                else if(x.system==System::GPS)sn.used_gps++;
                else if(x.system==System::Galileo)sn.used_galileo++;
                else sn.used_beidou++;
            }
        }
        //(each satellite: where it is and its corrections, for those with
        //ephemerides)
        std::map<SatId,PvtSat> where;
        if(have_fix)
        {
            std::vector<PvtSat> sv=pvt_satellites(po,t_rx,store,ps);
            bool di=false;
            pvt_corrections(sv,last_sol.x,store,ps,di);
            for(const PvtSat &s:sv)where[s.sat]=s;
            for(const PvtSat &s:sv)sky_was[s.sat]={s.az,s.el};
        }
        for(size_t i=0;i<ep.obs.size();i++)
        {
            const RtcmObs &o=ep.obs[i];
            if(o.l1c)continue;
            ReceiverSnapshot::Sat s;
            s.sat=o.sat;
            s.state=3;
            s.cn0=o.S;
            s.doppler=o.D;
            s.locked_s=o.lock_s;
            s.pseudorange=o.C;
            s.carrier=o.L;
            s.sig=band1_name(o.sat);
            auto b=b2.find(o.sat);
            if(b!=b2.end())
            {
                const RtcmObs &q=*b->second.first;
                s.sig2=band2_name(o.sat);
                s.cn0_2=q.S;
                s.pr2=q.C;
                s.carrier2=q.L;
                s.doppler2=q.D;
                s.locked2_s=q.lock_s;
            }
            auto w=where.find(o.sat);
            if(w!=where.end())
            {
                s.el=w->second.el;
                s.az=w->second.az;
                s.iono=w->second.iono;
                s.tropo=w->second.tropo;
                s.masked=s.el<cfg.elevation_mask;
            }
            for(size_t k=0;k<last_sol.sats.size()&&pr.ok;k++)if(last_sol.sats[k]==o.sat)
            {
                s.used=true;
                if(k<pr.residual.size())s.residual=pr.residual[k];
            }
            for(const SatId &x:pr.excluded)if(x==o.sat)s.excluded=true;
            if(bds_geo(o.sat))s.masked=true;
            if(const Ephemeris *e=store.closest(o.sat,week,t_rx))
            {
                s.eph=e->source;
                s.iod=(int)e->iode;
                s.eph_age=(week-e->week)*604800.0+t_rx-e->toe;
                s.health=e->health;
                s.healthy=e->healthy_e1();
            }
            sn.sats.push_back(s);
        }
        //(the ephemerides held)
        {
            const char syss[4]={'G','E','C','J'};
            for(char c:syss)
            {
                ReceiverSnapshot::Held h;
                h.sys=c;
                std::map<SatId,double> newest;
                for(const Ephemeris &e:store.all())
                {
                    const char ec=e.sat.qzss()?'J':system_letter(e.sat.system);
                    if(ec!=c)continue;
                    const double age=(week-e.week)*604800.0+t_rx-e.toe;
                    if(std::abs(age)>4*3600)continue;
                    auto it=newest.find(e.sat);
                    if((it==newest.end())||(std::abs(age)<std::abs(it->second)))newest[e.sat]=age;
                }
                h.ephemerides=(int)newest.size();
                for(const auto &kv:newest)if(!std::isfinite(h.eph_age)||(kv.second<h.eph_age))h.eph_age=kv.second;
                sn.held.push_back(h);
            }
        }
        fill_rtk(sn);
        sn.ext=ext;
        sn.ext.firmware=setup.firmware;
        //(its position's age: none if it's more than 2 s old)
        if(!(std::isfinite(ext_tow)&&(std::abs(std::remainder(t_rx-ext_tow,604800.0))<2.5)))sn.ext.quality=0;
        //(the position's NMEA 4.11, with the satellites in view)
        if(nmea_pending)
        {
            double ss=0;
            int n=0;
            for(double v:pr.residual)if(std::isfinite(v))
            {
                ss+=v*v;
                n++;
            }
            nmea_finish_epoch(sn.sats,n?std::sqrt(ss/n):NAN);
        }
        if(cfg.on_snapshot)cfg.on_snapshot(sn);
        if(cfg.on_fix)
        {
            ReceiverSnapshot fx;
            fx.t=sn.t;
            fx.gps_week=sn.gps_week;
            fx.gps_tow=have_fix?last_sol.gps_tow:NAN;
            fx.leap_seconds=sn.leap_seconds;
            fx.fix=sn.fix;
            fx.lat=sn.lat;
            fx.lon=sn.lon;
            fx.height=sn.height;
            fx.height_msl=sn.height_msl;
            fx.hdop=sn.hdop;
            fx.vdop=sn.vdop;
            for(int j=0;j<3;j++)
            {
                fx.vel_enu[j]=sn.vel_enu[j];
                fx.sigma_enu[j]=sn.sigma_enu[j];
            }
            fx.used_gps=sn.used_gps;
            fx.used_galileo=sn.used_galileo;
            fx.used_beidou=sn.used_beidou;
            fx.used_qzss=sn.used_qzss;
            fx.rtk=sn.rtk;
            cfg.on_fix(fx);
        }
        //(a status line every 30 s)
        if((cfg.status_interval>0)&&(n_epochs%30==1))
        {
            int n[4]={0,0,0,0},n2=0;
            for(const auto &s:sn.sats)
            {
                n[s.sat.qzss()?3:(s.sat.system==System::GPS?0:(s.sat.system==System::Galileo?1:2))]++;
                if(std::isfinite(s.cn0_2))n2++;
            }
            std::string line=fmt("LC29H %.0f s: %d satellites (G %d, E %d, C %d, J %d; %d on both bands)",tsig,(int)sn.sats.size(),n[0],n[1],n[2],n[3],n2);
            if(sn.fix)line+=fmt(", fix %.7f %.7f %.1f m, %d used",sn.lat,sn.lon,sn.height,(int)last_sol.sats.size());
            else line+=", no fix yet";
            if(cfg.base_feed)line+=fmt(", RTK %s",(rtk_snap.mode==4)?"fixed":((rtk_snap.mode==5)?"float":((rtk_snap.mode==2)?"DGNSS":"none")));
            if(ext.quality>0)line+=fmt("; its own: %s",(ext.quality==4)?"RTK fixed":((ext.quality==5)?"RTK float":((ext.quality==2)?"DGNSS":"single")));
            say(line);
        }
    };

    //---- its own position (GGA, PQTMEPE)
    const auto wall0=std::chrono::steady_clock::now();
    auto wall=[&]{return std::chrono::duration<double>(std::chrono::steady_clock::now()-wall0).count();};
    double last_epoch_wall=-1e9;
    auto heard_nmea=[&](const std::vector<std::string> &f,double tsig_now)
    {
        {
            int ry,rm,rd;
            double rs;
            if(lc29h_read_rmc(f,ry,rm,rd,rs))
            {
                //(only once it has a fix (status A): before that its date is
                //its own clock's, which after a long time unpowered needn't
                //be right even where its time of week is)
                if((f.size()>2)&&(f[2]=="A"))
                {
                    const int leap=store.gps_utc.valid?store.gps_utc.dt_ls:cfg.leap_seconds;
                    int wk;
                    double sow;
                    gps_time_from_calendar(ry,rm,rd,0,0,rs+leap,wk,sow);
                    rmc_abs=wk*604800.0+sow;
                }
                return;
            }
        }
        Lc29hFix g;
        if(lc29h_read_gga(f,g))
        {
            if(!std::isfinite(g.utc_s))return;
            //(its GPS time: the UTC time of day, on the day the last epoch's
            //in; before any, the system clock's. GPS-UTC as at the last
            //epoch, with a scheduled leap second once its time has come)
            int leap=cfg.leap_seconds;
            if(store.gps_utc.valid)leap=(std::isfinite(last_tow)&&(last_week>0))?store.gps_utc.leap_at(last_week,last_tow):store.gps_utc.dt_ls;
            const double tod=g.utc_s+leap;
            double ref=last_tow;
            int wk=last_week;
            if(!std::isfinite(ref))gps_now(leap,wk,ref);
            double tow=std::floor((ref-tod)/86400.0+0.5)*86400.0+tod;
            if(tow<0){tow+=604800;wk--;}
            if(tow>=604800){tow-=604800;wk++;}
            ext_tow=tow;
            if((g.quality>=0)&&(g.quality<7))ext_q[g.quality]++;
            ext.quality=g.quality;
            ext.t=tsig_now;
            ext.sats=g.sats;
            ext.hdop=g.hdop;
            ext.age=g.age;
            ext.station=g.station;
            ext.lat=g.lat;
            ext.lon=g.lon;
            ext.height_msl=g.height_msl;
            ext.height=g.height_msl+(std::isfinite(g.geoid_sep)?g.geoid_sep:0);
            for(int j=0;j<3;j++)ext.epe[j]=epe[j];
            if(g.quality>0)ext.epochs++;
            if(g.quality==4)
            {
                ext.fixed++;
                if(!std::isfinite(ext.first_fix))
                {
                    ext.first_fix=tsig_now;
                    say(fmt("LC29H's own RTK fixed (the first time, %.0f s in)",tsig_now));
                }
            }
            if(g.quality==5)ext.floated++;
            const long long key=(long long)std::llround(wk*604800.0+tow);
            ext_by_s[key]=g;
            compare(key);
            //(no measurements from it, or none for 2 s: its own position
            //still goes out, in a snapshot of its own)
            if(cfg.on_snapshot&&(wall()-last_epoch_wall>2))
            {
                ReceiverSnapshot sn;
                sn.t=std::isfinite(t0)?tsig_now:wall();
                sn.gps_week=wk;
                sn.gps_tow=tow;
                sn.leap_seconds=leap;
                sn.input=link->description();
                sn.solver=cfg.kalman?"filter "+cfg.dynamics:"least squares";
                sn.iono="none";
                sn.state_dir=cfg.state_dir;
                fill_rtk(sn);
                sn.ext=ext;
                sn.ext.firmware=setup.firmware;
                if(!std::isfinite(t0))sn.ext.t=sn.t;
                cfg.on_snapshot(sn);
            }
            return;
        }
        double n,e,d;
        if(lc29h_read_epe(f,n,e,d))
        {
            epe[0]=n;
            epe[1]=e;
            epe[2]=d;
            for(int j=0;j<3;j++)ext.epe[j]=epe[j];
        }
    };

    //---- the loop
    std::vector<uint8_t> chunk,msg;
    std::string line;
    std::vector<std::string> f;
    bool said_no_bytes=false,said_no_msm=false,said_no_nmea=false,said_dropped=false;
    long long quiet_bytes=-1,quiets=0;
    double quiet_since=0,quiet_first=0;
    int quiet_n=0;
    double first_msm_wall=-1;
    long long n_eph=0;
    static const int bauds[]={115200,460800,921600,230400,38400,9600};
    const int baud_asked=link->baud();
    size_t baud_try=0;
    for(size_t i=0;i<sizeof(bauds)/sizeof(bauds[0]);i++)if(bauds[i]==baud_asked)baud_try=i;
    double baud_since=0;
    bool any_sentence=false;
    bool ok=true;
    while(!(stop&&*stop))
    {
        const double now=wall();
        if(!replay)
        {
            //(its settings, once it's answering at this baud rate)
            if(any_sentence)
            {
                const std::string b=setup.due(now);
                if(!b.empty())link->send(b);
            }
            for(const std::string &s:setup.said)say(s);
            setup.said.clear();
            //(nothing it says at this baud rate after 3 s: the next one)
            if(!any_sentence&&(now-baud_since>3))
            {
                if(!said_no_bytes&&(link->bytes_in()==0)&&(now>5))
                {
                    say("LC29H: nothing from it at all on "+link->description()+": the right port? its power? (TX to RX, RX to TX, and a common ground)");
                    said_no_bytes=true;
                }
                baud_try=(baud_try+1)%(sizeof(bauds)/sizeof(bauds[0]));
                std::string err;
                if(link->set_baud(bauds[baud_try],err))
                {
                    if(link->bytes_in()>0)say(fmt("LC29H: nothing readable from it: trying %d baud",bauds[baud_try]));
                }
                baud_since=now;
            }
            //(it was talking and has stopped (its power, its cable, a
            //restart that lost its settings): its settings again after 8 s
            //of nothing, every 8 s, and from the third time the other baud
            //rates too, the log saying so rather than nothing)
            if(any_sentence)
            {
                if(link->bytes_in()!=quiet_bytes)
                {
                    if(quiet_n)
                    {
                        say(fmt("LC29H: it's back after %.0f s of nothing",now-quiet_first));
                        //(the daily file flags the epoch after a module restart:
                        //its codes can sit 1-2.5 m out for minutes after one)
                        daily_restart=true;
                    }
                    quiet_bytes=link->bytes_in();
                    quiet_since=now;
                    quiet_n=0;
                }
                else if(now-quiet_since>8)
                {
                    if(!quiet_n)quiet_first=quiet_since;
                    quiet_n++;
                    quiet_since=now;
                    quiets++;
                    say(fmt("LC29H: nothing from it for %.0f s: its settings sent again%s",now-quiet_first,(quiet_n>=3)?", the other baud rates tried":""));
                    setup=Lc29hSetup("");
                    if(quiet_n>=3)
                    {
                        any_sentence=false;
                        baud_since=now-3;
                    }
                }
            }
            //(its port not taking the corrections as fast as they come)
            if(!said_dropped&&(link->rtcm_dropped()>0))
            {
                say(fmt("LC29H: its port isn't taking the corrections as fast as they come (%lld bytes not sent so far): its own RTK may go without; this receiver's has them all the same",link->rtcm_dropped()));
                said_dropped=true;
            }
            if(any_sentence&&setup.done()&&(first_msm_wall<0)&&(now-baud_since>12)&&!said_no_msm)
            {
                say("LC29H: no raw measurements (RTCM MSM) from it yet: its firmware may not send them ($PAIR432 above). Its own position still shows");
                said_no_msm=true;
            }
            if(any_sentence&&!said_no_nmea&&(split.messages>100)&&(split.sentences<5))
            {
                say("LC29H: no NMEA from it (its own position)");
                said_no_nmea=true;
            }
        }
        if(!link->take(chunk,100))
        {
            if(!replay)
            {
                error="LC29H: "+link->end_reason();
                ok=false;
            }
            break;
        }
        if(chunk.empty())continue;
        split.push(chunk.data(),chunk.size());
        int k;
        //(a stop seen between messages: a replay hands over up to 1 MB at a
        //time, about 5 minutes of the module's, all of which went through
        //before the stop was looked at again)
        while(!(stop&&*stop)&&((k=split.next(line,msg))!=0))
        {
            if(k==1)
            {
                if(!nmea_fields(line,f))continue;
                if(!any_sentence)
                {
                    any_sentence=true;
                    baud_since=now;
                    if(!replay&&(link->baud()!=baud_asked))say(fmt("LC29H: it's at %d baud, not %d",link->baud(),baud_asked));
                }
                setup.heard(f,now);
                heard_nmea(f,std::isfinite(t0)&&std::isfinite(last_tow)?(last_week*604800.0+last_tow-t0):0);
                continue;
            }
            const int t=rtcm_type(msg);
            if((t==1019)||(t==1042)||(t==1044)||(t==1046))
            {
                Ephemeris e;
                bool got=false;
                if(t==1019)got=rtcm_read_1019(msg,epochs.week_hint,e);
                else if(t==1044)got=rtcm_read_1044(msg,epochs.week_hint,e);
                else if(t==1046)got=rtcm_read_1046(msg,epochs.week_hint,e);
                else got=rtcm_read_1042(msg,e);
                if(got)
                {
                    //(its own: in a stream one's place with its IOD, and the
                    //stream's of that satellite that don't agree with it out)
                    e.source="RTCM";
                    int dropped=0;
                    double off=NAN;
                    if(add_own_ephemeris(store,e,&dropped,&off))n_eph++;
                    if(dropped)
                    {
                        n_eph_base_dropped+=dropped;
                        say(fmt("warning: LC29H: %d of the corrections' stream's ephemerides of %s put it up to %.0f m from where the module's own does: taken out",
                                dropped,e.sat.str().c_str(),off));
                    }
                }
                continue;
            }
            RtcmEpoch ep;
            if(epochs.push(msg,ep))
            {
                if(first_msm_wall<0)
                {
                    first_msm_wall=now;
                    if(!any_sentence)any_sentence=true;
                }
                //(the week: MSM epochs carry only the time of week, so theirs
                //was --week's or the computer's clock's, and a wrong one never
                //fixed and said nothing. The module's own date and time (RMC,
                //once it has a fix, and its time of week the epoch's), says
                //which: taken while nothing's been fixed, else said)
                if(!week_checked&&std::isfinite(rmc_abs))
                {
                    const double rmc_tow=rmc_abs-604800.0*std::floor(rmc_abs/604800.0);
                    const double d=std::remainder(rmc_tow-ep.tow,604800.0);
                    if(std::abs(d)<5)
                    {
                        week_checked=true;
                        const int wk=(int)std::llround((rmc_abs-d-ep.tow)/604800.0);
                        if(wk!=ep.week)
                        {
                            const std::string was=(cfg.gps_week>0)?fmt("--week %d",cfg.gps_week):std::string("the computer's clock's");
                            if(n_fixes==0)
                            {
                                say(fmt("LC29H: its own date and time (RMC) put its measurements in GPS week %d, not %d (%s): taking week %d",wk,ep.week,was.c_str(),wk));
                                //(the run's start, the slips' week and the last
                                //epoch's move with it: its first epochs can
                                //come before the module's first RMC, and the
                                //time since the start then jumped a week:
                                //--seconds ended the run at once, a real-time
                                //replay waited a week, or ran on at full speed
                                //and took none of the base's ephemerides)
                                const int dw=wk-ep.week;
                                if(std::isfinite(t0))t0+=604800.0*dw;
                                if(slip_week0>=0)slip_week0+=dw;
                                if(last_week>0)last_week+=dw;
                                ep.week=wk;
                                epochs.week_hint=wk;
                                ss.gps_week=wk;
                            }
                            else say(fmt("LC29H: its own date and time (RMC) put its measurements in GPS week %d, not %d (%s): its positions so far were taken in the wrong week; run it with --week %d",wk,ep.week,was.c_str(),wk));
                        }
                    }
                }
                //(a recording played at real time: each epoch when it's due)
                if(replay&&cfg.realtime&&std::isfinite(t0))
                {
                    const double due=first_msm_wall+(ep.week*604800.0+ep.tow-t0);
                    while(!(stop&&*stop)&&(wall()<due))std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    //(stopped while it waited: not this epoch, nor the rest)
                    if(stop&&*stop)break;
                }
                do_epoch(ep);
                last_epoch_wall=wall();
                if(std::isfinite(t0)&&((ep.week*604800.0+ep.tow-t0)>=cfg.seconds))break;
            }
        }
        if(std::isfinite(t0)&&std::isfinite(last_tow)&&((last_week*604800.0+last_tow-t0)>=cfg.seconds))break;
    }
    {
        RtcmEpoch ep;
        if(epochs.flush(ep))do_epoch(ep);
    }

    //---- the summary
    if(last_week>0)save_state(last_week,last_tow);
    //(GNSS_LC29H_NAVOUT=FILE: its ephemerides at the end, RINEX 4, for a
    //recording's piece to be given with --nav)
    if(const char *no=getenv("GNSS_LC29H_NAVOUT"))
    {
        std::string err;
        write_rinex4_nav(no,store,err);
    }
    if(n_eph_base)say(fmt("LC29H: %lld ephemerides from the corrections' stream",n_eph_base));
    if(n_eph_base_refused||n_eph_base_dropped)say(fmt("warning: LC29H: %lld of the corrections' stream's ephemerides refused, %lld taken out, as they put their satellites elsewhere than the module's own",
                                                      n_eph_base_refused,n_eph_base_dropped));
    say(fmt("LC29H: %lld epochs of its measurements, %lld fixes; %lld ephemerides from it; %lld bytes in, %lld out (corrections; %lld more not sent); %lld RTCM messages, %lld NMEA sentences, %lld bad CRCs",
            n_epochs,n_fixes,n_eph,link->bytes_in(),link->bytes_out(),link->rtcm_dropped(),split.messages,split.sentences,split.bad_crc));
    say(fmt("LC29H: carrier phase slips its lock times didn't say, found here: %lld by its steps, %lld more by its Doppler (where its steps couldn't be checked), %lld more by L1 less L5; %lld arcs started again where a step couldn't be checked; %lld signal epochs left out of RTK as their phases were noisy",slips_tdcp,slips_dopp,slips_gf,unchecked,noisy_epochs));
    for(const auto &kv:arc_count)say(fmt("  %-6s %5lld epochs, %4lld arcs, %.0f s each",kv.first.c_str(),kv.second.first,kv.second.second,(double)kv.second.first/std::max(1LL,kv.second.second)));
    if(cfg.base_feed)
    {
        std::string s=fmt("RTK (this receiver's): %lld epochs, %lld fixed (%.1f%%), %lld float",rtk_snap.epochs,rtk_snap.fixed,
                          rtk_snap.epochs?100.0*rtk_snap.fixed/rtk_snap.epochs:0.0,rtk_snap.floated);
        if(rtk.searches)s+=fmt("; %lld whole-cycle searches, %lld of them taken, %lld of those dropped by a later one",rtk.searches,rtk.search_fixes,rtk.search_drops);
        if(rtk.slow_moves)s+=fmt("; %lld slow moves while still",rtk.slow_moves);
        if(rtk.long_epochs)s+=fmt("; the far model (the ionosphere and troposphere estimated) on %lld epochs",rtk.long_epochs);
        if(rtk.long_epochs&&(rtk.settings.long_iono_k>0))s+=fmt(" (its ionosphere check left %lld DDs out of %lld candidates)",rtk.long_iono_drops,rtk.long_iono_sets);
        if(rtk.settings.wl_mw)s+=fmt("; MW wide lanes fixed %lld times (the first %s), unfixed %lld, the search's float with them %lld epochs",rtk.wl_fixes,
                                     std::isfinite(rtk.wl_first_t)?fmt("at %.0f",std::fmod(rtk.wl_first_t,604800.0)).c_str():"never",rtk.wl_unfixes,rtk.wl_epochs);
        if(rtk.dropped_holds||rtk.shadow_fixed)s+=fmt("; check_hold's shadow fixed %lld epochs (%lld with what was held, %lld against), held fixes dropped %lld times",
                                                       rtk.shadow_fixed,rtk.shadow_with,rtk.shadow_away,rtk.dropped_holds);
        if(rtk.far_epochs)s+=fmt("; float only for the base's distance %lld epochs (the limit %g km on one band, %g km on two)",rtk.far_epochs,rtk.max_km_for(false),rtk.max_km_for(true))+
                             (rtk.far_drops?fmt(", the fix held dropped %lld time%s as the limit was crossed",rtk.far_drops,(rtk.far_drops==1)?"":"s"):std::string());
        if(cfg.rtk.kinematic&&getenv("GNSS_RTK_STILLDBG"))s+=fmt("; kinematic: %lld steps taken, %lld started again, %lld by Doppler, still %lld epochs, ended %lld times",rtk.tdcp_ok,rtk.tdcp_fail,rtk.doppler_steps,rtk.still_epochs_n,rtk.still_ends);
        if(std::isfinite(rtk_snap.first_fix))s+=fmt(", first fix %.0f s in",rtk_snap.first_fix);
        if(!rtk_fixed_x.empty())
        {
            std::vector<double> c[3];
            for(const auto &x:rtk_fixed_x)for(int j=0;j<3;j++)c[j].push_back(x[j]);
            double m[3];
            for(int j=0;j<3;j++)
            {
                std::nth_element(c[j].begin(),c[j].begin()+(long)(c[j].size()/2),c[j].end());
                m[j]=c[j][c[j].size()/2];
            }
            double lla[3];
            ecef_to_lla(m[0],m[1],m[2],lla[0],lla[1],lla[2]);
            s+=fmt("; the fixes' median %.9f %.9f %.3f m",lla[0],lla[1],lla[2]);
        }
        say(s);
    }
    {
        const long long all=ext_q[0]+ext_q[1]+ext_q[2]+ext_q[4]+ext_q[5]+ext_q[6];
        if(all>0)
        {
            std::string s=fmt("its own (the LC29H's): %lld positions, %lld RTK fixed (%.1f%%), %lld float, %lld DGNSS, %lld single, %lld none",all,ext_q[4],100.0*ext_q[4]/all,ext_q[5],ext_q[2],ext_q[1],ext_q[0]);
            if(std::isfinite(ext.first_fix))s+=fmt(", first fix %.0f s in",ext.first_fix);
            say(s);
        }
        if(!agree_h.empty())
        {
            std::vector<double> h=agree_h,v;
            for(double x:agree_v)v.push_back(std::abs(x));
            std::sort(h.begin(),h.end());
            std::sort(v.begin(),v.end());
            auto pct=[](const std::vector<double> &x,double p){return x[std::min(x.size()-1,(size_t)(p*(double)x.size()))];};
            say(fmt("both fixed at the same second %zu times: its position from this receiver's median %.3f m across, %.3f m up or down (95%%: %.3f, %.3f m)",
                    h.size(),pct(h,0.5),pct(v,0.5),pct(h,0.95),pct(v,0.95)));
        }
    }
    return ok;
}

}
