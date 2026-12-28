//Positions from a RINEX 3 observation file (the receiver's --obs, or another
//receiver's) and nav files: the navigation filter on carrier smoothed code
//(as the receiver), and the code and carrier phase filter (GRAPHIC,
//graphic.h), side by side, with how far each is from a reference.

#include "coords.h"
#include "geoid.h"
#include "graphic.h"
#include "l1c_match.h"
#include "nav_filter.h"
#include "nequick.h"
#include "octave_compat.h"
#include "pvt.h"
#include "rinex_nav.h"
#include "network.h"
#include "rinex_obs.h"
#include "rtcm3.h"
#include "rtk.h"
#include "rtk_lc29h.h"
#include "rtk_sdr.h"
#include "sbas.h"
#include "smoothing.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <set>
#include <string>
#include <vector>

using namespace gnss;

static void usage()
{
    fprintf(stderr,
        "usage: gnss_postproc --obs FILE --nav FILE [options]\n"
        "\n"
        "Positions from a RINEX 3 obs file: the navigation filter on carrier smoothed\n"
        "code (as gnss_receiver) and the code and carrier phase filter (as gnss_receiver\n"
        "--graphic), side by side.\n"
        "\n"
        "  --obs FILE               RINEX 3 observations (C1C L1C D1C S1C)\n"
        "  --nav FILE               RINEX nav file (repeatable)\n"
        "  --dynamics static|walk|car  how the antenna moves (default static)\n"
        "  --ref LAT,LON,H          reference position (H ellipsoidal, or with an msl suffix\n"
        "                           above sea level) for the errors; default the GRAPHIC\n"
        "                           filter's median position over the second half\n"
        "  --iono auto|klobuchar|nequick  ionosphere model (default auto)\n"
        "  --elevation-mask DEG     (default 10)\n"
        "  --smoothing S            carrier smoothing of the code filter's pseudoranges (default 100)\n"
        "  --from S, --to S         seconds from the start of the file to use\n"
        "  --status S               print the errors every S seconds (default 300, 0 none)\n"
        "  --learn-minutes          each minute's median of what the receiver learns about itself\n"
        "                           (its Galileo, BeiDou and QZSS offsets from GPS, each filter's),\n"
        "                           from the start: how far off the first minutes are\n"
        "  --csv FILE               every epoch: t, east, north, up of each (from the reference)\n"
        "  --sbas FILE              SBAS messages (EMS: gnss_receiver --sbas-log's, or the EGNOS\n"
        "                           Message Server's / EDAS's hourly files; repeatable): each\n"
        "                           epoch uses those received by then, from the SBAS satellite\n"
        "                           that corrects the most (as gnss_receiver chooses)\n"
        "  --sbas-prn N             only that SBAS satellite's\n"
        "  --systems LETTERS        the systems in the positions: G, E, C (default GEC)\n"
        "  --signals ca|l1c         GPS's and QZSS's: C/A's (default), or each satellite's L1C\n"
        "                           (C1L) once it can be matched to its C/A's, as gnss_receiver\n"
        "                           --l1c auto does (its CNAV-2's ISCs, from a RINEX 4 nav file,\n"
        "                           and the receiver's L1C delay learned from satellites with\n"
        "                           both, else its own L1C less C/A), and L1C-only QZSS\n"
        "  --l1c-delay M            the receiver's L1C delay against C/A (gnss_receiver's log\n"
        "                           and state have it), until the file's own is known\n"
        "\nRTK, against a base station (rtk.h):\n"
        "  --base-obs FILE          its observations, RINEX 3 (repeatable, in time order: GeoNet's\n"
        "                           15 minute files of LINZ's stations, say)\n"
        "  --base-rtcm FILE         or its RTCM 3 stream as it came (gnss_receiver --ntrip-record)\n"
        "  --base-pos X,Y,Z         its antenna (ECEF m; default the RINEX header's position and\n"
        "                           antenna height, or the stream's 1006)\n"
        "  --antex FILE             ANTEX (igs20.atx): the base antenna's phase centre offset and\n"
        "                           variation, by the type its 1033 or RINEX header names, taken\n"
        "                           off its observations; without it they aren't\n"
        "  --vrs FILE               or a virtual base made where the rover is from a network of\n"
        "                           bases (network.h): FILE has a line each, the master first:\n"
        "                           NAME X Y Z RINEX... (its antenna now, ECEF m; its RINEX 3\n"
        "                           files with two bands, in time order)\n"
        "  --vrs-pos LAT,LON,H      the virtual base (default the rover's first fix)\n"
        "  --vrs-set NAME=VALUE     a VrsSettings value (mask, corrected_km, min_corrected, ...)\n"
        "  --rtk static|kinematic   (default static with --dynamics static, else kinematic)\n"
        "  --rtk-float-only         the float solution only: the ambiguities are never fixed nor\n"
        "                           held, and every epoch is Float (as gnss_receiver's)\n"
        "  --rtk-max-km KM[,KM2]    fix only while the base is within KM km on one band and KM2\n"
        "                           on two (the rover's and the base's second band); one number\n"
        "                           sets both (default 10,15; 30 at most: there's no off). Beyond,\n"
        "                           float only (no BIE either), a fix held dropped as it's crossed,\n"
        "                           fixing again 1 km back inside (gnss_receiver's --rtk-max-km: how\n"
        "                           the limits were chosen is there). A virtual base (--vrs) is where\n"
        "                           the rover is: its distance is its own, not its network's\n"
        "  --rtk-bie on|off         while float, the position the integer candidates' places\n"
        "                           weighed (BIE), as gnss_receiver's (default on)\n"
        "  --rtk-csv FILE           every epoch: t, mode (4 fixed, 5 float, 2 DGNSS), east, north,\n"
        "                           up (from the reference), ratio, satellites, DD, age, s0 (the best\n"
        "                           integers' distance from the float a DD), DD tried, held, still, and\n"
        "                           the unheld shadow filter's mode, east, north, up, ratio; the\n"
        "                           troposphere left at the zenith (m)\n"
        "  --rtk-sdr-next           the SDR's candidate settings too, all at once (rtk_sdr.h), to try\n"
        "                           against its settings as they are (gnss_receiver's alike);\n"
        "                           --rtk-arc-gap 1 --rtk-arc-gap-cn0 38 too where not given\n"
        "  --rtk-lc29h              two bands, as an LC29H's RTK: the rover's and the base's RINEX\n"
        "                           read for L1 (E1, BeiDou's B1I) and L5 (E5a, B2a), and the LC29H's\n"
        "                           RTK settings (gnss/rtk_lc29h.h), not the SDR's; no L1C. For a\n"
        "                           dual-frequency receiver's RINEX (a GeoNet station's) on the\n"
        "                           LC29H's engine and rules\n"
        "  --rtk-known LAT,LON,H    where the antenna is known to be (H ellipsoidal, or with an msl\n"
        "                           suffix): the first fix held there, static or still, once its own\n"
        "                           phases agree with it (rtk.h's known_*). One 80 mm or more out\n"
        "                           across or 100 mm up or down is turned down; 30 to 50 mm can be taken\n"
        "  --rtk-set NAME=VALUE     an RtkSettings value (repeatable: code_sd=1.5, min_lock_s=15,\n"
        "                           iono_ppm=3, max_km=10, ...)\n"
        "  --rtk-l1c on|off         a GPS III or QZSS satellite's L1C pilot (C1L L1L) in place of\n"
        "                           its C/A where the base has its L1C too (default on)\n"
        "  --rtk-arc-gap S          a rover satellite missing from the file for up to S s (whole s,\n"
        "                           1 Hz epochs) keeps its RTK arc if it's back with no loss of lock\n"
        "                           and the same half cycle flag while the fix is held\n"
        "                           (gnss_receiver's --rtk-arc-gap; the positions' arcs and the\n"
        "                           base's as before; default 0: a new arc)\n"
        "  --rtk-arc-gap-cn0 DBHZ   and only if its C/N0 was at least this before (default 0: any)\n"
        "  --rtk-live S             RTK epochs also while the last fix is under S s old, at it, with\n"
        "                           what observations there are (none at a total loss), as the live\n"
        "                           receiver makes them (its S is 2 from a fix that can fall between\n"
        "                           epochs: one or two at 1 Hz; 2.5 makes two); default none\n"
        "  --base-hold S            a rover epoch without the base's at its time paired with the\n"
        "                           base's last epoch, up to S s older (a base sent every few s,\n"
        "                           over a slow link; RTK's max_age, 30 s, the limit); default 0:\n"
        "                           only the base's epoch at its time (as the live receiver)\n"
        "  --base-latency L         (with --base-hold) the base's epochs reach the rover L s late\n"
        "                           (a slow radio link's air time and queue): each rover epoch\n"
        "                           paired with the base's last epoch L s or more before it\n"
        "  --rtk-res FILE           every epoch's DD residuals after the update: t, satellite, its\n"
        "                           reference, P (phase) or C (code) or G (gated: then el is its\n"
        "                           sigma), residual (m), elevation, the rover's C/N0, the\n"
        "                           reference's elevation and C/N0, the epoch's mode\n");
}

int main(int argc,char **argv)
{
    std::string obs_file,csv_file,dynamics="static",iono="auto";
    std::vector<std::string> navs;
    double ref_lla[3]={NAN,NAN,NAN};
    bool ref_msl=false;
    double mask=10,smoothing=100,from=0,to=1e30,status=300;
    bool learn_minutes=false;
    std::vector<std::string> sbas_files;
    int sbas_prn=0;
    std::string systems="GEC",signals="ca";
    double l1c_delay=NAN;
    std::vector<std::string> base_obs;
    std::string base_rtcm,rtk_mode,rtk_csv,rtk_res;
    std::string antex_file;
    bool rtk_hold=true;
    bool rtk_float_only=false;
    double rtk_max_km[2]={NAN,NAN};//(--rtk-max-km: one band's, two bands'; NAN: the defaults)
    std::string rtk_bie;//(--rtk-bie on|off; empty: rtk_sdr.h's)
    bool rtk_hold_pos=false;
    bool rtk_l1c=true;//(on since 4 December, as gnss_receiver's)
    double rtk_arc_gap=0,rtk_arc_gap_cn0=0;
    double rtk_live=0;
    double base_hold=0,base_latency=0;
    bool rtk_sdr_next=false;
    bool rtk_lc29h=false;//(--rtk-lc29h: two bands, the LC29H's settings)
    bool rtk_arc_gap_given=false,rtk_arc_gap_cn0_given=false;
    double rtk_known[3]={NAN,NAN,NAN};
    std::vector<std::pair<std::string,double>> rtk_set;
    std::string rtk_raw;
    double rtk_raw_pos[3]={NAN,NAN,NAN};
    double base_pos[3]={NAN,NAN,NAN};
    std::string vrs_file;
    double vrs_lla[3]={NAN,NAN,NAN};
    std::vector<std::pair<std::string,double>> vrs_set;
    for(int i=1;i<argc;i++)
    {
        const std::string a=argv[i];
        auto next=[&]()->std::string{if(i+1>=argc){usage();exit(1);}return argv[++i];};
        if(a=="--obs")obs_file=next();
        else if(a=="--nav")navs.push_back(next());
        else if(a=="--dynamics")dynamics=next();
        else if(a=="--iono")iono=next();
        else if(a=="--elevation-mask")mask=atof(next().c_str());
        else if(a=="--smoothing")smoothing=atof(next().c_str());
        else if(a=="--from")from=atof(next().c_str());
        else if(a=="--to")to=atof(next().c_str());
        else if(a=="--status")status=atof(next().c_str());
        else if(a=="--learn-minutes")learn_minutes=true;
        else if(a=="--csv")csv_file=next();
        else if(a=="--sbas")sbas_files.push_back(next());
        else if(a=="--sbas-prn")sbas_prn=atoi(next().c_str());
        else if(a=="--systems")systems=next();
        else if(a=="--signals")
        {
            signals=next();
            if((signals!="ca")&&(signals!="l1c"))
            {
                fprintf(stderr,"--signals is ca or l1c\n");
                return 1;
            }
        }
        else if(a=="--l1c-delay")l1c_delay=atof(next().c_str());
        else if(a=="--base-obs")base_obs.push_back(next());
        else if(a=="--base-rtcm")base_rtcm=next();
        else if(a=="--antex")antex_file=next();
        else if(a=="--rtk")rtk_mode=next();
        else if(a=="--rtk-csv")rtk_csv=next();
        else if(a=="--rtk-res")rtk_res=next();
        else if(a=="--rtk-no-hold")rtk_hold=false;
        else if(a=="--rtk-float-only")rtk_float_only=true;
        else if(a=="--rtk-max-km")
        {
            if(!rtk_max_km_parse(next(),rtk_max_km))
            {
                fprintf(stderr,"--rtk-max-km needs KM or KM,KM2: km above 0 and %g at most (one band's, two bands'; default 10,15)\n",rtk_max_km_limit);
                return 1;
            }
        }
        else if(a=="--rtk-bie")
        {
            rtk_bie=next();
            if((rtk_bie!="on")&&(rtk_bie!="off"))
            {
                fprintf(stderr,"--rtk-bie is on or off\n");
                return 1;
            }
        }
        else if(a=="--rtk-hold-pos")rtk_hold_pos=true;
        else if(a=="--rtk-l1c")
        {
            const std::string v=next();
            if((v!="on")&&(v!="off"))
            {
                fprintf(stderr,"--rtk-l1c is on or off\n");
                return 1;
            }
            rtk_l1c=(v=="on");
        }
        else if(a=="--rtk-arc-gap")
        {
            rtk_arc_gap=atof(next().c_str());
            rtk_arc_gap_given=true;
            if(!(rtk_arc_gap>=0)||!(rtk_arc_gap<=10)||(rtk_arc_gap!=std::floor(rtk_arc_gap)))
            {
                fprintf(stderr,"--rtk-arc-gap: whole s, 0 to 10\n");
                return 1;
            }
        }
        else if(a=="--rtk-arc-gap-cn0")
        {
            rtk_arc_gap_cn0=atof(next().c_str());
            rtk_arc_gap_cn0_given=true;
            if(!(rtk_arc_gap_cn0>=0)||!(rtk_arc_gap_cn0<=60))
            {
                fprintf(stderr,"--rtk-arc-gap-cn0: 0 to 60 dB-Hz\n");
                return 1;
            }
        }
        else if(a=="--rtk-live")rtk_live=atof(next().c_str());
        else if(a=="--base-hold")base_hold=atof(next().c_str());
        else if(a=="--base-latency")base_latency=atof(next().c_str());
        else if(a=="--rtk-sdr-next")rtk_sdr_next=true;
        else if(a=="--rtk-lc29h")rtk_lc29h=true;
        else if(a=="--rtk-known")
        {
            //(as --ref: msl, or nothing after H)
            std::string r=next();
            const bool msl=(r.size()>3)&&(r.substr(r.size()-3)=="msl");
            if(msl)r=r.substr(0,r.size()-3);
            int end=0;
            if((sscanf(r.c_str(),"%lf,%lf,%lf%n",&rtk_known[0],&rtk_known[1],&rtk_known[2],&end)!=3)||(end!=(int)r.size()))
            {
                fprintf(stderr,"--rtk-known needs LAT,LON,H (H ellipsoidal, or with an msl suffix)\n");
                return 1;
            }
            if(msl)rtk_known[2]+=geoid_height_egm96(rtk_known[0],rtk_known[1]);
        }
        else if(a=="--rtk-set")
        {
            //(tuning: NAME=VALUE for amb_q, phase_sd, code_sd, code_epochs, near_float, ratio, phase_cn0, min_lock_s, elevation_mask)
            const std::string v=next();
            const size_t e=v.find('=');
            if(e==std::string::npos)return 1;
            rtk_set.push_back({v.substr(0,e),atof(v.substr(e+1).c_str())});
        }
        else if(a=="--rtk-raw")
        {
            rtk_raw=next();
            const std::string v=next();
            if(sscanf(v.c_str(),"%lf,%lf,%lf",&rtk_raw_pos[0],&rtk_raw_pos[1],&rtk_raw_pos[2])!=3)return 1;
        }
        else if(a=="--vrs")vrs_file=next();
        else if(a=="--vrs-pos")
        {
            if(sscanf(next().c_str(),"%lf,%lf,%lf",&vrs_lla[0],&vrs_lla[1],&vrs_lla[2])!=3)
            {
                fprintf(stderr,"--vrs-pos needs LAT,LON,H\n");
                return 1;
            }
        }
        else if(a=="--vrs-set")
        {
            const std::string v=next();
            const size_t e=v.find('=');
            if(e==std::string::npos)return 1;
            vrs_set.push_back({v.substr(0,e),atof(v.c_str()+e+1)});
        }
        else if(a=="--base-pos")
        {
            if(sscanf(next().c_str(),"%lf,%lf,%lf",&base_pos[0],&base_pos[1],&base_pos[2])!=3)
            {
                fprintf(stderr,"--base-pos needs X,Y,Z\n");
                return 1;
            }
        }
        else if(a=="--ref")
        {
            std::string r=next();
            if(r.size()>3&&r.substr(r.size()-3)=="msl")
            {
                ref_msl=true;
                r=r.substr(0,r.size()-3);
            }
            if(sscanf(r.c_str(),"%lf,%lf,%lf",&ref_lla[0],&ref_lla[1],&ref_lla[2])!=3)
            {
                fprintf(stderr,"--ref needs LAT,LON,H\n");
                return 1;
            }
        }
        else if((a=="-h")||(a=="--help"))
        {
            usage();
            return 0;
        }
        else
        {
            fprintf(stderr,"unknown option %s\n",a.c_str());
            usage();
            return 1;
        }
    }
    if(obs_file.empty()||navs.empty())
    {
        usage();
        return 1;
    }
    //(--rtk-sdr-next: its --rtk-arc-gap and --rtk-arc-gap-cn0 where not given)
    rtk_sdr_arc_gap(rtk_sdr_next,rtk_arc_gap,rtk_arc_gap_cn0,rtk_arc_gap_given,rtk_arc_gap_cn0_given);
    if((rtk_arc_gap_cn0>0)&&!(rtk_arc_gap>0))
    {
        fprintf(stderr,"--rtk-arc-gap-cn0: with --rtk-arc-gap only\n");
        return 1;
    }
    if(ref_msl&&std::isfinite(ref_lla[0]))ref_lla[2]+=geoid_height_egm96(ref_lla[0],ref_lla[1]);
    EphemerisStore store;
    for(const std::string &n:navs)
    {
        std::string err;
        if(!read_rinex_nav(n,store,err))
        {
            fprintf(stderr,"%s\n",err.c_str());
            return 1;
        }
    }
    //SBAS messages, by when they came
    struct SbasLine
    {
        double t;
        int prn;
        std::vector<uint8_t> bits;
    };
    std::vector<SbasLine> sbas_lines;
    for(const std::string &n:sbas_files)
    {
        FILE *f=fopen(n.c_str(),"r");
        if(!f)
        {
            fprintf(stderr,"can't read %s\n",n.c_str());
            return 1;
        }
        char buf[512];
        long long bad=0;
        while(fgets(buf,sizeof(buf),f))
        {
            SbasLine m;
            if(sbas_parse_ems_line(buf,m.prn,m.t,m.bits))sbas_lines.push_back(m);
            else bad++;
        }
        fclose(f);
        if(bad)fprintf(stderr,"%s: %lld lines that aren't SBAS messages\n",n.c_str(),bad);
    }
    std::stable_sort(sbas_lines.begin(),sbas_lines.end(),[](const SbasLine &a,const SbasLine &b){return a.t<b.t;});
    size_t sbas_next=0;
    std::map<int,SbasCorrections> sbas_corr;
    int sbas_using=0;
    std::map<int,long long> sbas_epochs;
    long long sbas_fix_epochs=0,sbas_fix_gps=0,sbas_fix_corrected=0,sbas_fix_mixed=0,sbas_fix_left=0;
    std::vector<double> qzss_isb_n,qzss_isb_g;//(QZSS's clock offset from GPS's, each filter's, over the second half)
    std::vector<double> gal_hw[2],bds_hw[2];//(the receiver's Galileo and BeiDou delays against GPS, each filter's)
    //(--learn-minutes: those, and QZSS's, each by the minute from the start)
    std::map<int,std::vector<double>> lm_gal[2],lm_bds[2],lm_qzss[2];
    std::map<int,std::vector<double>> ls_gal[2],ls_bds[2],ls_qzss[2];//(and the filters' sigmas)
    RinexObsReader reader;
    //(--rtk-lc29h: its second band too, L5 for GPS and QZSS, and BeiDou's B1I
    //as an LC29H's band 1)
    if(rtk_lc29h)
    {
        reader.band2_l5=true;
        reader.bds_l1=RinexObsReader::BdsL1::B1I;
        rtk_l1c=false;
    }
    {
        std::string err;
        if(!reader.open(obs_file,err))
        {
            fprintf(stderr,"%s\n",err.c_str());
            return 1;
        }
    }
    NavFilterSettings ns;
    if(!NavFilterSettings::dynamics(dynamics,ns))
    {
        fprintf(stderr,"--dynamics: static, walk or car\n");
        return 1;
    }
    NavFilter nav;
    nav.settings=ns;
    GraphicFilter gf;
    gf.settings=ns;
    gf.carrier_rate=0;//(L1C has the receiver's code minus carrier rate taken out)
    NeQuickDelays nequick;
    const double c=SPEED_OF_LIGHT;

    struct SatTrack
    {
        long long arc=0;
        double last_t=-1e9;
        double last_C=NAN,last_L=NAN,last_D=NAN;//(the file's, for the receiver clock's jumps)
        double last_S=NAN;//(--rtk-arc-gap-cn0)
        bool last_half=false;//(--rtk-arc-gap: its half cycle flag, LLI bit 1)
        HatchFilter hatch;
        CmcMonitor mp;
    };
    std::map<SatId,SatTrack> track,track_l1c;
    std::map<SatId,SatTrack> track_rtk_l1c;//(--rtk-l1c: each satellite's L1C arcs)
    //(--rtk-arc-gap: each satellite's RTK arcs apart from the positions',
    //whose smoothing and GRAPHIC start again after any gap)
    std::map<SatId,SatTrack> track_rtk;
    //(--rtk-lc29h: each satellite's second band's arcs, from its LLI and gaps)
    std::map<SatId,SatTrack> track_b2;
    //(--signals l1c: L1C's ranges matched to C/A's, l1c_match.h; and since
    //when each satellite's L1C has been continuous, s)
    const bool use_l1c=(signals=="l1c");
    L1cMatch l1c_match;
    l1c_match.b_state=l1c_delay;
    std::map<SatId,double> l1c_since;
    std::map<SatId,long long> l1c_epochs;
    std::map<SatId,double> iono_rate;
    double approx[3]={reader.approx_xyz[0],reader.approx_xyz[1],reader.approx_xyz[2]};
    bool have_approx=(approx[0]!=0)||(approx[1]!=0)||(approx[2]!=0);

    struct Row
    {
        double t;
        double xn[3],xg[3];
        bool okn,okg;
        int n;
    };
    std::vector<Row> rows;
    int week;
    double tow;
    std::vector<ObsValue> ov;
    std::vector<ObsValue> ov2;//(--rtk-lc29h: each satellite's second band)
    double t0=NAN,t_prev=NAN,dt_epoch=1;
    long long epochs=0;
    //the receiver clock set again (gnss_receiver does when it's 1 ms out):
    //every pseudorange jumps by c*dt; the carrier phase too in files written
    //since that was put right, not in earlier ones. Both filters are told,
    //the smoothing gets carrier phases that jump with the code, and GRAPHIC
    //ones that don't (its clock_moved)
    double clock_step_prev=NAN;  //m: the last epoch's common code change against the Dopplers
    double add_L=0;              //cycles added to the file's L so it moves with the clock
    double clock_cycles=0;       //cycles the clock has moved the carrier phase by
    int clock_jumps=0;
    const double lambda_l1=SPEED_OF_LIGHT/1575.42e6;
    std::vector<ObsValue> ov_l1c,ov_rtk_l1c;

    //---- RTK against a base: its epochs one after another (RINEX files in
    //turn, or its RTCM stream), each satellite's arc from its LLI (or its
    //lock time) and gaps
    const bool rtk_on=!base_obs.empty()||!base_rtcm.empty()||!vrs_file.empty();
    if(rtk_sdr_next&&!rtk_on)
    {
        fprintf(stderr,"--rtk-sdr-next is for RTK: a base (--base-obs, --base-rtcm or --vrs)\n");
        return 1;
    }
    if(rtk_lc29h&&(!rtk_on||rtk_sdr_next||!vrs_file.empty()))
    {
        fprintf(stderr,"--rtk-lc29h is for RTK against one base (--base-obs or --base-rtcm), not with --rtk-sdr-next\n");
        return 1;
    }
    if(rtk_float_only&&!rtk_on)
    {
        fprintf(stderr,"--rtk-float-only is for RTK: a base (--base-obs, --base-rtcm or --vrs)\n");
        return 1;
    }
    if(std::isfinite(rtk_max_km[0])&&!rtk_on)
    {
        fprintf(stderr,"--rtk-max-km is for RTK: a base (--base-obs, --base-rtcm or --vrs)\n");
        return 1;
    }
    if(std::isfinite(rtk_known[0])&&!rtk_on)
    {
        fprintf(stderr,"--rtk-known is for RTK: a base (--base-obs, --base-rtcm or --vrs)\n");
        return 1;
    }
    //(a virtual base: the network's stations and their files)
    VrsNetwork vrs;
    std::vector<NetRinexSource> vrs_src;
    std::vector<NetEpoch> vrs_ep;
    std::vector<bool> vrs_have;
    double vrs_x[3]={NAN,NAN,NAN};
    if(!vrs_file.empty())
    {
        FILE *f=fopen(vrs_file.c_str(),"r");
        if(!f)
        {
            fprintf(stderr,"can't read %s\n",vrs_file.c_str());
            return 1;
        }
        char line[16384];
        while(fgets(line,sizeof(line),f))
        {
            char name[64];
            double x,y,z;
            int used=0;
            if(sscanf(line,"%63s %lf %lf %lf%n",name,&x,&y,&z,&used)!=4)continue;
            VrsNetwork::Station st;
            st.name=name;
            st.xyz[0]=x;
            st.xyz[1]=y;
            st.xyz[2]=z;
            vrs.stations.push_back(st);
            NetRinexSource src;
            char *p=line+used;
            char fn[4096];
            int k=0;
            while(sscanf(p,"%4095s%n",fn,&k)==1)
            {
                src.files.push_back(fn);
                p+=k;
            }
            vrs_src.push_back(src);
        }
        fclose(f);
        if(vrs.stations.empty())
        {
            fprintf(stderr,"%s: no stations\n",vrs_file.c_str());
            return 1;
        }
        vrs_ep.resize(vrs_src.size());
        vrs_have.assign(vrs_src.size(),false);
        for(const auto &kv:vrs_set)
        {
            VrsSettings &q=vrs.settings;
            const std::string &n=kv.first;
            const double v=kv.second;
            if(n=="mask")q.mask=v;
            else if(n=="phase_sd")q.phase_sd=v;
            else if(n=="wl_min_n")q.wl_min_n=v;
            else if(n=="wl_corr_s")q.wl_corr_s=v;
            else if(n=="wl_max_sd")q.wl_max_sd=v;
            else if(n=="wl_max_frac")q.wl_max_frac=v;
            else if(n=="nl_max_sd")q.nl_max_sd=v;
            else if(n=="nl_max_frac")q.nl_max_frac=v;
            else if(n=="zwd_sd")q.zwd_sd=v;
            else if(n=="zwd_q")q.zwd_q=v;
            else if(n=="check")q.check=v;
            else if(n=="corrected_km")q.corrected_km=v;
            else if(n=="fix_mask")q.fix_mask=v;
            else if(n=="confirm_s")q.confirm_s=v;
            else if(n=="check_s")q.check_s=v;
            else if(n=="jump")q.jump=v;
            else if(n=="wl_jump")q.wl_jump=v;
            else if(n=="gf_jump")q.gf_jump=v;
            else if(n=="max_gap")q.max_gap=v;
            else if(n=="min_corrected")q.min_corrected=(int)v;
            else fprintf(stderr,"--vrs-set: no %s\n",n.c_str());
        }
        if(std::isfinite(vrs_lla[0]))lla_to_ecef(vrs_lla[0],vrs_lla[1],vrs_lla[2],vrs_x[0],vrs_x[1],vrs_x[2]);
        printf("VRS: master %s",vrs.stations[0].name.c_str());
        for(size_t k=1;k<vrs.stations.size();k++)printf(", %s",vrs.stations[k].name.c_str());
        printf("\n");
    }
    RtkFilter rtk;
    rtk.settings.kinematic=rtk_mode.empty()?(dynamics!="static"):(rtk_mode=="kinematic");
    rtk.settings.elevation_mask=std::max(15.0,mask);
    rtk.settings.hold=rtk_hold;
    rtk.settings.float_only=rtk_float_only;
    //(the distance guard's limits: the defaults, 10 and 15 km, unless given)
    if(std::isfinite(rtk_max_km[0]))
    {
        rtk.settings.max_km=rtk_max_km[0];
        rtk.settings.max_km2=rtk_max_km[1];
    }
    //(the SDR's, as gnss_receiver's: gnss/rtk_sdr.h; for any input, an
    //LC29H's RINEX too, as there's no telling them apart here. --rtk-lc29h:
    //the LC29H's, gnss/rtk_lc29h.h, as gnss_receiver's --lc29h)
    if(rtk_lc29h)rtk_lc29h_settings(rtk.settings);
    else rtk_sdr_settings(rtk.settings,rtk_sdr_next);
    if(!rtk_bie.empty())rtk.settings.bie=(rtk_bie=="on");
    for(const auto &kv:rtk_set)if(!gnss::rtk_set(rtk.settings,kv.first,kv.second))fprintf(stderr,"--rtk-set: no %s\n",kv.first.c_str());
    if(rtk_on&&!rtk.settings.float_only)printf("%s\n",rtk_limits_words(rtk.settings).c_str());
    bool rtk_far_said=false;//(the distance guard's float only said)
    //(the base antenna's calibration, --antex: its type from the stream's
    //first 1033, or the first RINEX file's header)
    if(rtk_on&&vrs_src.empty())
    {
        std::string type;
        if(!base_rtcm.empty())
        {
            if(FILE *bf=fopen(base_rtcm.c_str(),"rb"))
            {
                RtcmReader pr;
                uint8_t pb[65536];
                size_t pk;
                std::vector<uint8_t> pm;
                bool got=false;
                while(!got&&((pk=fread(pb,1,sizeof(pb),bf))>0))
                {
                    pr.push(pb,pk);
                    while(pr.next(pm))
                    {
                        int st;
                        std::string rcv,fw;
                        if((rtcm_type(pm)==1033)&&rtcm_read_1033(pm,st,type,rcv,fw))
                        {
                            got=true;
                            break;
                        }
                    }
                }
                fclose(bf);
            }
        }
        else if(!base_obs.empty())
        {
            RinexObsReader hr;
            std::string herr;
            if(hr.open(base_obs[0],herr))type=hr.antenna_type;
        }
        while(!type.empty()&&(type.back()==' '))type.pop_back();
        std::string aerr;
        auto e=std::make_shared<AntexEntry>();
        if(type.empty())printf("RTK base antenna: none named: its phase centre offset not applied\n");
        else if(antex_file.empty())printf("RTK base antenna %s: no ANTEX file (--antex): its phase centre offset not applied\n",type.c_str());
        else if(!AntexReader::read_receiver(antex_file,type,*e,aerr)||!e->band.count("G01"))
            printf("RTK base antenna %s: %s: its phase centre offset not applied\n",type.c_str(),aerr.empty()?"its ANTEX entry has no GPS L1":aerr.c_str());
        else
        {
            rtk.settings.base_antenna=e;
            printf("RTK base antenna %s: phase centre offset and variation applied (ANTEX: L1 %+.1f mm up)\n",type.c_str(),1000*e->band.at("G01").pco[2]);
        }
    }
    //(for testing the wrong-hold checks: GNSS_RTK_WRONG_HOLD=E,N,U (m, about
    //--ref): the first hold's integers those of a place that far from its fix)
    if(const char *wh=getenv("GNSS_RTK_WRONG_HOLD"))
    {
        double w[3];
        if((sscanf(wh,"%lf,%lf,%lf",&w[0],&w[1],&w[2])==3)&&std::isfinite(ref_lla[0]))
        {
            const double la=ref_lla[0]*M_PI/180,lo=ref_lla[1]*M_PI/180;
            rtk.debug_wrong_hold[0]=-std::sin(lo)*w[0]-std::sin(la)*std::cos(lo)*w[1]+std::cos(la)*std::cos(lo)*w[2];
            rtk.debug_wrong_hold[1]=std::cos(lo)*w[0]-std::sin(la)*std::sin(lo)*w[1]+std::cos(la)*std::sin(lo)*w[2];
            rtk.debug_wrong_hold[2]=std::cos(la)*w[1]+std::sin(la)*w[2];
        }
        else fprintf(stderr,"GNSS_RTK_WRONG_HOLD: needs E,N,U and --ref\n");
    }
    if(std::isfinite(rtk_known[0]))lla_to_ecef(rtk_known[0],rtk_known[1],rtk_known[2],rtk.settings.known_pos[0],rtk.settings.known_pos[1],rtk.settings.known_pos[2]);
    FILE *rraw=nullptr;
    if(!rtk_raw.empty())
    {
        lla_to_ecef(rtk_raw_pos[0],rtk_raw_pos[1],rtk_raw_pos[2],rtk.debug_pos[0],rtk.debug_pos[1],rtk.debug_pos[2]);
        rtk.debug_hold_pos=rtk_hold_pos;
        rraw=fopen(rtk_raw.c_str(),"w");
        if(rraw)fprintf(rraw,"t,sat,phase_m,code_m,el,az,rover_arc,base_arc\n");
    }
    FILE *rres=nullptr;
    if(!rtk_res.empty())
    {
        rres=fopen(rtk_res.c_str(),"w");
        if(rres)fprintf(rres,"t,sat,ref,kind,res_m,el,cn0,ref_el,ref_cn0,mode\n");
    }
    struct BaseSrc
    {
        size_t fi=0;
        RinexObsReader r;
        bool r_open=false;
        FILE *rf=nullptr;
        RtcmReader rr;
        RtcmEpochs re;
        std::map<SatId,long long> arc,arc_l1c;
        std::map<SatId,double> last,last_l1c;
        double prev=NAN;
        long long next_arc=1;
        bool ended=false;
        double head_xyz[3]={0,0,0};
        double head_h=0;
        std::string datum;//(the datum its 1029s say: said as it first comes, and again if it changes)
    } bs;
    //(BeiDou: the base's signal the rover's, B1I an LC29H's, else B1C, the
    //SDR's: RTK pairs them by their frequencies, labelled from the readers
    //(GeoNet's daily files have both; B1I paired with B1C as if it were
    //drifts by 0.9% of the range rate))
    const bool rover_b1i=std::abs(reader.bds_l1_freq-1561.098e6)<1;
    bs.r.bds_l1=rover_b1i?RinexObsReader::BdsL1::B1I:RinexObsReader::BdsL1::B1C;
    bs.re.bds_b1i=rover_b1i;
    //(--rtk-lc29h: the base's second band too, as an LC29H's base's)
    bs.r.band2_l5=rtk_lc29h;
    bs.re.keep_l5=rtk_lc29h;
    auto antenna_delta_h=[](const std::string &f)->double
    {
        FILE *h=fopen(f.c_str(),"r");
        if(!h)return 0;
        char line[256];
        double v=0;
        while(fgets(line,sizeof(line),h))
        {
            const std::string l(line);
            if(l.find("ANTENNA: DELTA H/E/N")!=std::string::npos)v=atof(l.substr(0,14).c_str());
            if(l.find("END OF HEADER")!=std::string::npos)break;
        }
        fclose(h);
        return v;
    };
    if(!base_rtcm.empty())
    {
        bs.rf=fopen(base_rtcm.c_str(),"rb");
        if(!bs.rf)
        {
            fprintf(stderr,"can't read %s\n",base_rtcm.c_str());
            return 1;
        }
    }
    //(the base's next epoch, false at its end)
    auto base_next=[&](RtkEpoch &e)->bool
    {
        e=RtkEpoch();
        if(bs.ended)return false;
        if(!vrs_src.empty())
        {
            //(the master's next epoch, the others' at its time; the network
            //on with them, and the virtual base where the rover is)
            NetEpoch m;
            if(!vrs_src[0].next(m))
            {
                bs.ended=true;
                return false;
            }
            const double tm=m.week*604800.0+m.t;
            std::vector<const NetEpoch*> eps(vrs_src.size(),nullptr);
            eps[0]=&m;
            for(size_t k=1;k<vrs_src.size();k++)
            {
                while(!vrs_have[k]||(vrs_ep[k].week*604800.0+vrs_ep[k].t<tm-0.5))
                {
                    vrs_have[k]=vrs_src[k].next(vrs_ep[k]);
                    if(!vrs_have[k])break;
                }
                if(vrs_have[k]&&(std::abs(vrs_ep[k].week*604800.0+vrs_ep[k].t-tm)<=0.5))eps[k]=&vrs_ep[k];
            }
            PvtSettings vps;
            vrs.update(eps,store,vps);
            e.week=m.week;
            e.t=m.t;
            if(std::isfinite(vrs_x[0]))vrs.virtual_epoch(vrs_x,store,vps,e);
            return true;
        }
        if(bs.rf)
        {
            uint8_t b[4096];
            while(true)
            {
                std::vector<uint8_t> m;
                RtcmEpoch ep;
                while(bs.rr.next(m))
                {
                    bs.re.week_hint=week;
                    bs.re.tow_hint=tow;
                    const bool got=bs.re.push(m,ep);
                    //(the datum the base says its positions are in, its RTCM
                    //1029 "datum NAME" (gnss_receiver --base-datum-out))
                    if(bs.re.datum!=bs.datum)
                    {
                        bs.datum=bs.re.datum;
                        printf("RTK base: the base says its positions are in %s (RTCM 1029)\n",bs.datum.c_str());
                    }
                    if(got)
                    {
                        e.week=ep.week;
                        e.t=ep.tow;
                        for(size_t i=0;i<ep.obs.size();i++)
                        {
                            const RtcmObs &o=ep.obs[i];
                            if(o.l1c&&!rtk_l1c)continue;
                            RtkObs x;
                            x.sat=o.sat;
                            x.l1c=o.l1c;
                            x.C=o.C;
                            x.L=o.L;
                            x.S=o.S;
                            x.freq=o.freq;
                            x.half=o.half;
                            x.data=rtk_data_channel(o.sat.system,o.code);
                            x.arc=ep.arc[i];
                            e.obs.push_back(x);
                        }
                        //(--rtk-lc29h: the second band's, RtcmEpochs::keep_l5)
                        for(size_t i=0;i<ep.obs5.size();i++)
                        {
                            const RtcmObs &o=ep.obs5[i];
                            RtkObs x;
                            x.sat=rtk_band2(o.sat);
                            x.C=o.C;
                            x.L=o.L;
                            x.S=o.S;
                            x.freq=o.freq;
                            x.half=o.half;
                            x.data=rtk_data_channel(o.sat.system,o.code);
                            x.arc=(i<ep.arc5.size())?ep.arc5[i]:-1;
                            e.obs.push_back(x);
                        }
                        return true;
                    }
                }
                const size_t k=fread(b,1,sizeof(b),bs.rf);
                if(!k)
                {
                    bs.ended=true;
                    return false;
                }
                bs.rr.push(b,k);
            }
        }
        while(true)
        {
            if(!bs.r_open)
            {
                if(bs.fi>=base_obs.size())
                {
                    bs.ended=true;
                    return false;
                }
                std::string err;
                if(!bs.r.open(base_obs[bs.fi],err))
                {
                    fprintf(stderr,"%s\n",err.c_str());
                    bs.fi++;
                    continue;
                }
                if(bs.fi==0)
                {
                    for(int j=0;j<3;j++)bs.head_xyz[j]=bs.r.approx_xyz[j];
                    bs.head_h=antenna_delta_h(base_obs[0]);
                }
                bs.r_open=true;
            }
            int w;
            double tw;
            std::vector<ObsValue> v,v2;
            if(!bs.r.next(w,tw,v,rtk_lc29h?&v2:nullptr))
            {
                bs.r_open=false;
                bs.fi++;
                continue;
            }
            e.week=w;
            e.t=tw;
            const double ta=w*604800.0+tw;
            //(--rtk-lc29h: the second band's as satellites of their own,
            //rtk_band2, their arcs their own)
            for(const ObsValue &o:v2)
            {
                ObsValue b=o;
                b.sat=rtk_band2(o.sat);
                v.push_back(b);
            }
            for(const ObsValue &o:v)
            {
                if(o.l1c&&!rtk_l1c)continue;
                const SatId rs=rtk_real(o.sat);
                const bool b2=rtk_is_band2(o.sat);
                RtkObs x;
                x.sat=o.sat;
                x.C=o.C;
                x.L=o.L;
                x.S=o.S;
                x.half=(o.lli&2)!=0;
                x.l1c=o.l1c;
                if(b2)x.freq=1176.45e6;
                else if((o.sat.system==System::BeiDou)&&std::isfinite(bs.r.bds_l1_freq))x.freq=bs.r.bds_l1_freq;
                //(a data channel's phase can slip half a cycle, RtkObs::data)
                if(!o.l1c)
                {
                    const std::string oc=bs.r.obs_code(rs.qzss()?'J':system_letter(rs.system),b2?2:1,'L');
                    x.data=(oc.size()==3)&&rtk_data_channel(rs.system,oc.substr(1));
                }
                //(an L1C's arc its own)
                std::map<SatId,long long> &arc=o.l1c?bs.arc_l1c:bs.arc;
                std::map<SatId,double> &last=o.l1c?bs.last_l1c:bs.last;
                auto it=last.find(o.sat);
                if((o.lli&1)||(it==last.end())||!(std::isfinite(bs.prev)&&(std::abs(it->second-bs.prev)<1e-6)))arc[o.sat]=bs.next_arc++;
                last[o.sat]=ta;
                x.arc=arc[o.sat];
                e.obs.push_back(x);
            }
            bs.prev=ta;
            return true;
        }
    };
    RtkEpoch base_ep;
    bool base_have=false;
    //(--base-hold: the base's epoch before base_ep)
    RtkEpoch base_prev;
    bool base_prev_have=false;
    bool rtk_long_said=false;//(the far model on, as last said: RtkSettings::long_km)
    RtkL1c l1c_pick;
    FILE *rcsv=nullptr;
    if(rtk_on&&!rtk_csv.empty())
    {
        rcsv=fopen(rtk_csv.c_str(),"w");
        if(rcsv)fprintf(rcsv,"t,mode,east,north,up,ratio,sats,dd,age,s0,na,held,still,smode,seast,snorth,sup,sratio,tropo\n");
    }
    struct RtkRow
    {
        double t;
        int mode;
        double x[3];
    };
    std::vector<RtkRow> rtk_rows;
    long long rtk_epochs=0,rtk_matched=0;
    double rtk_fix_t=NAN,rtk_fix_x[3]={NAN,NAN,NAN};//(--rtk-live: the last fix)
    double rtk_bpos[3]={NAN,NAN,NAN};
    while(reader.next(week,tow,ov,rtk_lc29h?&ov2:nullptr))
    {
        //(L1C's apart: C/A's, E1's and B1C's are the satellites' signals unless
        //--signals l1c)
        ov_l1c.clear();
        if(use_l1c)for(const ObsValue &o:ov)if(o.l1c&&std::isfinite(o.C))ov_l1c.push_back(o);
        ov_rtk_l1c.clear();
        if(rtk_l1c)for(const ObsValue &o:ov)if(o.l1c&&std::isfinite(o.C))ov_rtk_l1c.push_back(o);
        ov.erase(std::remove_if(ov.begin(),ov.end(),[](const ObsValue &o){return o.l1c;}),ov.end());
        const double tabs=(double)week*604800.0+tow;
        if(!std::isfinite(t0))t0=tabs;
        const double t=tabs-t0;
        if(t<from)continue;
        if(t>to)break;
        //(the rover's RTK arcs: a new one after a loss of lock or a gap, one
        //longer than --rtk-arc-gap's s (RTK's epochs whole seconds, one
        //missed 2 s on), with its half cycle flag changed across it, while
        //no fix is held (the live receiver's RtkArcs::holding) or after a
        //C/N0 under --rtk-arc-gap-cn0 with it)
        auto rtk_arc_new=[&](const SatTrack &k,const ObsValue &o)
        {
            return (o.lli&1)||!((std::isfinite(t_prev)&&(std::abs(k.last_t-t_prev)<1e-6))||
                                ((rtk_arc_gap>0)&&(t-k.last_t<rtk_arc_gap+1.5)&&(((o.lli&2)!=0)==k.last_half)&&rtk.holding()&&
                                 (!(rtk_arc_gap_cn0>0)||(k.last_S>=rtk_arc_gap_cn0))));
        };
        //(--rtk-l1c: each satellite's L1C arc, as its C/A's)
        for(const ObsValue &o:ov_rtk_l1c)
        {
            SatTrack &k=track_rtk_l1c[o.sat];
            if(rtk_arc_new(k,o))k.arc++;
            k.last_t=t;
            k.last_S=o.S;
            k.last_half=(o.lli&2)!=0;
        }
        if(std::isfinite(t_prev)&&(t>t_prev))dt_epoch=std::min(dt_epoch,t-t_prev);
        if(std::isfinite(t_prev)&&(t-t_prev<dt_epoch*1.01))dt_epoch=t-t_prev;
        if(std::isfinite(t_prev))
        {
            std::vector<double> dc,dcl;
            for(const ObsValue &o:ov)
            {
                auto it=track.find(o.sat);
                if((it==track.end())||!(std::abs(it->second.last_t-t_prev)<1e-6))continue;
                const SatTrack &k=it->second;
                if(std::isfinite(o.C)&&std::isfinite(k.last_C)&&std::isfinite(o.D)&&std::isfinite(k.last_D))
                    dc.push_back((o.C-k.last_C)+lambda_l1*0.5*(o.D+k.last_D)*(t-t_prev));
                if(std::isfinite(o.C)&&std::isfinite(k.last_C)&&std::isfinite(o.L)&&std::isfinite(k.last_L)&&!(o.lli&1))
                    dcl.push_back((o.C-k.last_C)-lambda_l1*(o.L-k.last_L));
            }
            if(dc.size()>=4)
            {
                const double m=octave_median(dc);
                if(std::isfinite(clock_step_prev)&&(std::abs(m-clock_step_prev)>1e5))
                {
                    const double dt=(m-clock_step_prev)/c;
                    //(the file's carrier phase didn't jump with the code)
                    const bool kept=(dcl.size()>=4)&&(std::abs(octave_median(dcl))>0.5*std::abs(m-clock_step_prev));
                    if(kept)add_L+=dt*1575.42e6;
                    clock_cycles+=dt*1575.42e6;
                    nav.clock_moved(dt);
                    gf.clock_moved(dt);
                    clock_jumps++;
                    printf("t %7.0f s: the receiver clock was set again by %.6f ms (the carrier phase %s)\n",t,dt*1e3,kept?"didn't move with it":"moved with it");
                }
                else clock_step_prev=m;
            }
        }
        PvtSettings ps;
        ps.corrections.gps_week=week;
        ps.elevation_mask=mask;
        ps.iono_model=iono;
        ps.nequick=&nequick;
        //(the SBAS messages received by now, and the satellite whose to use)
        while((sbas_next<sbas_lines.size())&&(sbas_lines[sbas_next].t<=tabs))
        {
            const SbasLine &m=sbas_lines[sbas_next++];
            auto it=sbas_corr.find(m.prn);
            if(it==sbas_corr.end())it=sbas_corr.emplace(m.prn,SbasCorrections(m.prn)).first;
            it->second.add(m.bits,m.t);
        }
        if(!sbas_corr.empty())
        {
            std::vector<SatId> gps;
            for(const ObsValue &o:ov)if((o.sat.system==System::GPS)&&!o.sat.qzss()&&std::isfinite(o.C))gps.push_back(o.sat);
            double la=NAN,lo=NAN,hh;
            if(have_approx)ecef_to_lla(approx[0],approx[1],approx[2],la,lo,hh);
            sbas_using=sbas_choose(sbas_corr,gps,store,week,tow,la,lo,sbas_using,[&](int p){return (sbas_prn==0)||(p==sbas_prn);},sbas_prn!=0);
            if(sbas_using)
            {
                ps.sbas=&sbas_corr.at(sbas_using);
                sbas_epochs[sbas_using]++;
            }
        }
        //(L1C: each satellite's L1C less C/A, and how long its L1C has been
        //continuous; then the receiver's L1C delay)
        std::map<SatId,const ObsValue*> l1c_of;
        if(use_l1c)
        {
            std::map<SatId,const ObsValue*> ca_of;
            for(const ObsValue &o:ov)if(std::isfinite(o.C))ca_of[o.sat]=&o;
            for(const ObsValue &o:ov_l1c)
            {
                if(systems.find('G')==std::string::npos)continue;
                const SatTrack &k=track_l1c[o.sat];
                if((o.lli&1)||(o.lli&2)||!(std::isfinite(t_prev)&&(std::abs(k.last_t-t_prev)<1e-6))||!l1c_since.count(o.sat))l1c_since[o.sat]=t;
                auto ca=ca_of.find(o.sat);
                if(ca!=ca_of.end())
                {
                    const double s_min=std::min(std::isfinite(o.S)?o.S:0.0,std::isfinite(ca->second->S)?ca->second->S:0.0);
                    if(!l1c_match.pair(o.sat,o.C-ca->second->C,t,s_min>=20))l1c_since[o.sat]=t;
                }
                l1c_of[o.sat]=&o;
            }
            l1c_match.update(store,week,tow);
        }
        std::vector<PvtObs> po;
        //(a satellite's observation to a PvtObs, its track's smoothing and
        //arcs moved on; shift: metres added to its range, L1C's to C/A's)
        auto make_po=[&](const ObsValue &o,SatTrack &k,long long arc_base,double shift)->PvtObs
        {
            //a new arc after a loss of lock or a gap
            if((o.lli&1)||!(std::isfinite(t_prev)&&(std::abs(k.last_t-t_prev)<1e-6)))k.arc++;
            k.last_t=t;
            k.last_C=o.C;
            k.last_L=o.L;
            k.last_D=o.D;
            const bool usable=std::isfinite(o.L)&&!(o.lli&2);
            const double L=o.L+add_L;//(moves with the clock, as the code does)
            PvtObs p;
            p.sat=o.sat;
            p.cn0=o.S;
            p.doppler=o.D;
            p.doppler_sigma=0.1;
            const double off=system_time_offset(o.sat.system);//(BeiDou's times are BDT)
            double tr=tow-(o.C+shift)/c-off;
            if(tr<0)tr+=604800;
            p.tsv_raw=tr;
            if(usable)
            {
                p.carrier=L-clock_cycles;
                p.arc=arc_base+k.arc;
            }
            auto ir=iono_rate.find(o.sat);
            const double rate=(ir!=iono_rate.end())?ir->second:0;
            const long long sample=std::llround(t*1000);
            const double Cs=k.hatch.update(o.C,usable?L:NAN,(int)(k.arc&0x7fffffff),usable,tow,sample,1000,
                                           (int)std::lround(smoothing/dt_epoch),(long long)(1500*dt_epoch),0,rate);
            k.mp.update(o.C,usable?L:NAN,(int)(k.arc&0x7fffffff),usable,t,(int)std::lround(smoothing/dt_epoch),1.5*dt_epoch,0,rate,600);
            p.mp_var=k.mp.variance(120);
            if(std::isfinite(p.mp_var))p.mp_dof=k.mp.span()/(2*std::max(smoothing,10.0));
            p.code_var=k.mp.fast_variance();
            p.code_var_slow=k.mp.slow_variance();
            double ts=tow-(Cs+shift)/c-off;
            if(ts<0)ts+=604800;
            p.tsv=ts;
            return p;
        };
        //(each satellite's L1C, once it's been continuous for 10 s and can be
        //matched; its C/A else. Both tracks are kept up)
        auto l1c_for=[&](const SatId &id,PvtObs &out)->bool
        {
            auto it=l1c_of.find(id);
            if(it==l1c_of.end())return false;
            const PvtObs p=make_po(*it->second,track_l1c[id],1LL<<40,0);
            if(t-l1c_since[id]<10)return false;
            const L1cMatch::Shift sh=l1c_match.shift(id,store,week,tow);
            if(!std::isfinite(sh.m))return false;
            out=p;
            const double dt=-sh.m/c;
            out.tsv+=dt;
            out.tsv_raw+=dt;
            if(out.tsv<0)out.tsv+=604800;
            else if(out.tsv>=604800)out.tsv-=604800;
            if(out.tsv_raw<0)out.tsv_raw+=604800;
            else if(out.tsv_raw>=604800)out.tsv_raw-=604800;
            l1c_epochs[id]++;
            return true;
        };
        std::set<SatId> done;
        for(const ObsValue &o:ov)
        {
            if(!std::isfinite(o.C))continue;
            if((o.sat.system!=System::GPS)&&(o.sat.system!=System::Galileo)&&(o.sat.system!=System::BeiDou))continue;
            if(systems.find(o.sat.qzss()?'G':system_letter(o.sat.system))==std::string::npos)continue;
            if(rtk_arc_gap>0)
            {
                SatTrack &k=track_rtk[o.sat];
                if(rtk_arc_new(k,o))k.arc++;
                k.last_t=t;
                k.last_S=o.S;
                k.last_half=(o.lli&2)!=0;
            }
            PvtObs p=make_po(o,track[o.sat],0,0);
            PvtObs q;
            if(use_l1c&&l1c_for(o.sat,q))p=q;
            done.insert(o.sat);
            po.push_back(p);
        }
        //(L1C alone: QZS-1R)
        for(const auto &kv:l1c_of)
        {
            if(done.count(kv.first))continue;
            PvtObs q;
            if(l1c_for(kv.first,q))po.push_back(q);
        }
        //(--rtk-lc29h: each satellite's second band's arc, a new one after a
        //loss of lock or a gap, as its first band's)
        for(const ObsValue &o:ov2)
        {
            SatTrack &k=track_b2[o.sat];
            if((o.lli&1)||!(std::isfinite(t_prev)&&(std::abs(k.last_t-t_prev)<1e-6)))k.arc++;
            k.last_t=t;
        }
        t_prev=t;
        epochs++;
        //the ionosphere model's rates for the next epoch's smoothing
        if(have_approx)
        {
            std::vector<PvtSat> sv=pvt_satellites(po,tow,store,ps);
            bool di=false;
            pvt_corrections(sv,approx,store,ps,di);
            for(const PvtSat &s:sv)iono_rate[s.sat]=s.iono_rate;
        }
        Row r;
        r.t=t;
        r.n=(int)po.size();
        PvtResult a=nav.update(po,tow,t,store,ps,have_approx?approx:nullptr);
        //(SBAS: how many of the fix's GPS satellites had its corrections)
        if(a.ok&&a.sol.sbas)
        {
            sbas_fix_epochs++;
            sbas_fix_gps+=a.n_gps;
            sbas_fix_corrected+=a.sbas_corrected;
            sbas_fix_left+=(long long)a.sbas_left_out.size();
            if(a.sbas_corrected<a.n_gps)sbas_fix_mixed++;
        }
        PvtResult b=gf.update(po,tow,t,store,ps,have_approx?approx:nullptr);
        if(a.ok&&std::isfinite(a.isb_qzss))qzss_isb_n.push_back(a.isb_qzss);
        if(b.ok&&std::isfinite(b.isb_qzss))qzss_isb_g.push_back(b.isb_qzss);
        const int minute=(int)std::floor(t/60);
        if(a.ok&&std::isfinite(a.isb_qzss)&&!a.sol.sbas){lm_qzss[0][minute].push_back(a.isb_qzss);ls_qzss[0][minute].push_back(a.isb_qzss_sigma);}
        if(b.ok&&std::isfinite(b.isb_qzss)&&!b.sol.sbas){lm_qzss[1][minute].push_back(b.isb_qzss);ls_qzss[1][minute].push_back(b.isb_qzss_sigma);}
        //(the receiver's own Galileo and BeiDou delays against GPS, as the
        //live receiver learns them: each filter's clock offset of the system
        //from GPS's plus c times its broadcast time offset from GPS time,
        //from fixes without SBAS with both systems)
        for(int w=0;w<2;w++)
        {
            const PvtResult &x=w?b:a;
            if(!x.ok||x.sol.sbas)continue;
            if(std::isfinite(x.isb)&&(x.n_gps>0)&&(x.n_gal>0)&&(x.n_gps+x.n_gal>=5)&&store.ggto.valid)
            {
                gal_hw[w].push_back(x.isb+SPEED_OF_LIGHT*store.ggto.offset(week,tow));
                lm_gal[w][minute].push_back(gal_hw[w].back());
                ls_gal[w][minute].push_back(x.isb_sigma);
            }
            if(x.isb_bds_solved&&std::isfinite(x.isb_bds)&&(x.n_gps>=2)&&(x.n_bds>=4)&&store.bgto_gps.valid)
            {
                bds_hw[w].push_back(x.isb_bds+SPEED_OF_LIGHT*store.bgto_gps.offset(week,tow));
                lm_bds[w][minute].push_back(bds_hw[w].back());
                ls_bds[w][minute].push_back(x.isb_bds_sigma);
            }
        }
        //---- RTK: the base's epoch at the same time (the rover's clock is
        //within a millisecond of GPS time)
        if(rtk_on)
        {
            rtk_epochs++;
            const double tr=week*604800.0+tow;
            if(!vrs_src.empty()&&!std::isfinite(vrs_x[0])&&(a.ok||b.ok))
            {
                //(the virtual base at the rover's first fix, as a VRS caster
                //puts it at the rover's first GGA)
                const double *p=a.ok?a.sol.x:b.sol.x;
                for(int j=0;j<3;j++)vrs_x[j]=p[j];
                double la,lo,hh;
                ecef_to_lla(p[0],p[1],p[2],la,lo,hh);
                printf("t %.0f: VRS at %.7f %.7f %.1f (the rover's first fix), %.1f km from %s\n",t,la,lo,hh,
                       std::sqrt((p[0]-vrs.stations[0].xyz[0])*(p[0]-vrs.stations[0].xyz[0])+(p[1]-vrs.stations[0].xyz[1])*(p[1]-vrs.stations[0].xyz[1])+(p[2]-vrs.stations[0].xyz[2])*(p[2]-vrs.stations[0].xyz[2]))/1000,
                       vrs.stations[0].name.c_str());
            }
            if((base_hold>0)&&(base_latency>0))
            {
                //(--base-latency: only the base's epochs L s or more before)
                while(!bs.ended&&(!base_have||(base_ep.week*604800.0+base_ep.t<=tr-base_latency+1e-6)))
                {
                    if(base_have)
                    {
                        base_prev=base_ep;
                        base_prev_have=true;
                    }
                    base_have=base_next(base_ep);
                }
            }
            else while(!bs.ended&&(!base_have||(base_ep.week*604800.0+base_ep.t<tr-0.5)))
            {
                if(base_have&&(base_hold>0))
                {
                    base_prev=base_ep;
                    base_prev_have=true;
                }
                base_have=base_next(base_ep);
            }
            //(the base's epoch at the rover's time; with --base-hold, else
            //its last one before, up to base_hold s older)
            const RtkEpoch *base_sel=nullptr;
            if((base_hold>0)&&(base_latency>0))
            {
                if(base_prev_have&&(tr-(base_prev.week*604800.0+base_prev.t)<=base_hold+0.5))base_sel=&base_prev;
            }
            else if(base_have&&(std::abs(base_ep.week*604800.0+base_ep.t-tr)<=0.5))base_sel=&base_ep;
            else if((base_hold>0)&&base_prev_have)
            {
                const double age=tr-(base_prev.week*604800.0+base_prev.t);
                if((age>=-0.5)&&(age<=base_hold+0.5))base_sel=&base_prev;
            }
            if(!std::isfinite(rtk_bpos[0]))
            {
                if(!vrs_src.empty())
                {
                    if(std::isfinite(vrs_x[0]))for(int j=0;j<3;j++)rtk_bpos[j]=vrs_x[j];
                }
                else if(std::isfinite(base_pos[0]))for(int j=0;j<3;j++)rtk_bpos[j]=base_pos[j];
                else if(bs.rf&&bs.re.have_position)
                {
                    double la,lo,hh;
                    ecef_to_lla(bs.re.arp[0],bs.re.arp[1],bs.re.arp[2],la,lo,hh);
                    //(1006's is the antenna reference point: its antenna height, above the mark, isn't added)
                    lla_to_ecef(la,lo,hh,rtk_bpos[0],rtk_bpos[1],rtk_bpos[2]);
                }
                else if(!bs.rf&&(bs.head_xyz[0]!=0))
                {
                    double la,lo,hh;
                    ecef_to_lla(bs.head_xyz[0],bs.head_xyz[1],bs.head_xyz[2],la,lo,hh);
                    lla_to_ecef(la,lo,hh+bs.head_h,rtk_bpos[0],rtk_bpos[1],rtk_bpos[2]);
                }
            }
            //(--rtk-live: and while the last fix is under rtk_live s old, at
            //it, as live makes them: at a total loss, epochs with nothing in)
            if(a.ok||b.ok)
            {
                rtk_fix_t=t;
                for(int j=0;j<3;j++)rtk_fix_x[j]=a.ok?a.sol.x[j]:b.sol.x[j];
            }
            const bool live_ep=(rtk_live>0)&&!(a.ok||b.ok)&&std::isfinite(rtk_fix_t)&&(t-rtk_fix_t<rtk_live);
            if(base_sel&&std::isfinite(rtk_bpos[0])&&(a.ok||b.ok||live_ep))
            {
                rtk_matched++;
                RtkEpoch rv;
                rv.week=week;
                rv.t=tow;
                for(const ObsValue &o:ov)
                {
                    if(o.l1c||!std::isfinite(o.C))continue;
                    RtkObs x;
                    x.sat=o.sat;
                    x.C=o.C;
                    x.L=o.L;
                    x.S=o.S;
                    x.D=o.D;
                    x.half=(o.lli&2)!=0;
                    if((o.sat.system==System::BeiDou)&&std::isfinite(reader.bds_l1_freq))x.freq=reader.bds_l1_freq;
                    //(a data channel's phase can slip half a cycle, RtkObs::data)
                    {
                        const std::string oc=reader.obs_code(o.sat.qzss()?'J':system_letter(o.sat.system),1,'L');
                        x.data=(oc.size()==3)&&rtk_data_channel(o.sat.system,oc.substr(1));
                    }
                    x.arc=((rtk_arc_gap>0)?track_rtk:track)[o.sat].arc;
                    rv.obs.push_back(x);
                }
                //(--rtk-lc29h: the second band's, as satellites of their own)
                for(const ObsValue &o:ov2)
                {
                    if(!std::isfinite(o.C))continue;
                    RtkObs x;
                    x.sat=rtk_band2(o.sat);
                    x.C=o.C;
                    x.L=o.L;
                    x.S=o.S;
                    x.D=o.D;
                    x.half=(o.lli&2)!=0;
                    x.freq=1176.45e6;
                    const std::string oc=reader.obs_code(o.sat.qzss()?'J':system_letter(o.sat.system),2,'L');
                    x.data=(oc.size()==3)&&rtk_data_channel(o.sat.system,oc.substr(1));
                    x.arc=track_b2[o.sat].arc;
                    rv.obs.push_back(x);
                }
                //(--rtk-l1c: L1C's beside them, and each satellite's one picked)
                RtkEpoch bv;
                const RtkEpoch *bp=base_sel;
                if(rtk_l1c)
                {
                    for(const ObsValue &o:ov_rtk_l1c)
                    {
                        RtkObs x;
                        x.sat=o.sat;
                        x.C=o.C;
                        x.L=o.L;
                        x.S=o.S;
                        x.D=o.D;
                        x.half=(o.lli&2)!=0;
                        x.l1c=true;
                        x.arc=track_rtk_l1c[o.sat].arc;
                        rv.obs.push_back(x);
                    }
                    bv=*base_sel;
                    l1c_pick.pick(rv,bv);
                    bp=&bv;
                }
                const double *ap=a.ok?a.sol.x:(b.ok?b.sol.x:rtk_fix_x);
                const RtkResult rr=rtk.update(rv,*bp,rtk_bpos,store,ps,ap);
                if(rtk_l1c)rtk_l1c_used(l1c_pick,rv,rtk,rr);
                //(RtkSettings::long_km: the far model said as it comes on and goes)
                if(rr.long_model!=rtk_long_said)
                {
                    printf("t %.0f: %s\n",t,rtk_long_words(rr).c_str());
                    rtk_long_said=rr.long_model;
                }
                //(the distance guard: said as its float only starts and ends)
                if(rr.too_far!=rtk_far_said)
                {
                    printf("t %.0f: %s\n",t,rtk_far_words(rr).c_str());
                    rtk_far_said=rr.too_far;
                }
                if(rres)for(const RtkFilter::Res &q:rtk.last_res)
                    fprintf(rres,"%.1f,%s,%s,%c,%.4f,%.1f,%.1f,%.1f,%.1f,%d\n",t,q.sat.str().c_str(),q.ref.str().c_str(),q.phase?'P':'C',q.v,q.el,q.cn0,q.ref_el,q.ref_cn0,rr.mode);
                if(rraw)for(const RtkFilter::Raw &q:rtk.last_raw)fprintf(rraw,"%.1f,%s,%.4f,%.3f,%.3f,%.3f,%lld,%lld\n",t,q.sat.str().c_str(),q.phase,q.code,q.el,q.az,q.rover_arc,q.base_arc);
                if(!vrs_src.empty()&&(std::fmod(t+1e-6,300)<0.5))
                {
                    printf("t %.0f: VRS: %d satellites corrected, %d not;",t,vrs.corrected,vrs.uncorrected);
                    for(const VrsNetwork::Line &l:vrs.lines())printf(" %s %.0f km: %d sats, %d wide lanes, %d L1 fixed, troposphere %+.3f m, %lld slips, %lld unfixed;",
                                                                    l.name.c_str(),l.km,l.sats,l.wl,l.nl,l.zwd,l.slips,l.unfixed);
                    printf("\n");
                }
                if(std::fmod(t+1e-6,600)<0.5)
                {
                    printf("t %.0f: tropo %.3f m; ratio %.2f, s0 %.1f over %zu DD:",t,rtk.tropo_left(),rtk.last_ratio,rtk.last_s0,rtk.last_ar.size());
                    for(const RtkFilter::Ar &q:rtk.last_ar)printf(" %s-%s %+.2f(%.2f)",q.sat.str().c_str(),q.ref.str().c_str(),q.a-q.z,q.sd);
                    printf("\n");
                }
                if(rres)for(const RtkFilter::Res &q:rtk.last_gated)
                    fprintf(rres,"%.1f,%s,%s,G,%.4f,%.4f,,,,%d\n",t,q.sat.str().c_str(),q.ref.str().c_str(),q.v,q.el,rr.mode);
                if(rr.mode>=RtkResult::Dgnss)
                {
                    RtkRow q;
                    q.t=t;
                    q.mode=rr.mode;
                    for(int j=0;j<3;j++)q.x[j]=rr.x[j];
                    rtk_rows.push_back(q);
                }
                if(rr.rejoin_off)printf("t %.0f: RTK: %d satellite%s back off whole cycles where what's held puts it (rejoin_n)\n",t,rr.rejoin_off,(rr.rejoin_off==1)?"":"s");
                if(rr.dropped_hold&&rr.by_rejoin)printf("t %.0f: RTK: what was held was against the satellites back (off whole cycles there): dropped, started again from the unheld filter's\n",t);
                else if(rr.dropped_hold)printf("t %.0f: RTK: what was held was against the unheld filter's %s: dropped, started again from it\n",t,rr.by_float?"float":"fixes");
                if(rcsv)
                {
                    double e=NAN,n=NAN,u=NAN;
                    if(std::isfinite(ref_lla[0]))ecef_to_enu(rr.x[0],rr.x[1],rr.x[2],ref_lla[0],ref_lla[1],ref_lla[2],e,n,u);
                    double se=NAN,sn=NAN,su=NAN;
                    const RtkResult &sh=rtk.last_shadow;
                    if(std::isfinite(ref_lla[0]))ecef_to_enu(sh.x[0],sh.x[1],sh.x[2],ref_lla[0],ref_lla[1],ref_lla[2],se,sn,su);
                    fprintf(rcsv,"%.1f,%d,%.4f,%.4f,%.4f,%.2f,%d,%d,%.1f,%.2f,%d,%d,%d,%d,%.4f,%.4f,%.4f,%.2f,%.4f\n",t,rr.mode,e,n,u,rr.ratio,rr.n_sats,rr.n_dd,rr.age,
                            rtk.last_ar.empty()?NAN:rtk.last_s0/(double)rtk.last_ar.size(),(int)rtk.last_ar.size(),(int)rr.holding,(int)rr.still,
                            sh.mode,se,sn,su,sh.ratio,rtk.tropo_left());
                }
            }
        }
        r.okn=a.ok;
        r.okg=b.ok;
        for(int j=0;j<3;j++)
        {
            r.xn[j]=a.ok?a.sol.x[j]:NAN;
            r.xg[j]=b.ok?b.sol.x[j]:NAN;
        }
        if(b.ok||a.ok)
        {
            for(int j=0;j<3;j++)approx[j]=b.ok?b.sol.x[j]:a.sol.x[j];
            have_approx=true;
        }
        //(the receiver clock is put right when it's over a millisecond out:
        //here the filters just follow the jump)
        rows.push_back(r);
        if((status>0)&&(rows.size()>1)&&(std::fmod(t+1e-6,status)<dt_epoch*0.5))
        {
            double lla[3];
            char where[64]="none";
            if(b.ok)
            {
                ecef_to_lla(b.sol.x[0],b.sol.x[1],b.sol.x[2],lla[0],lla[1],lla[2]);
                snprintf(where,sizeof(where),"%.7f %.7f %.1f",lla[0],lla[1],lla[2]);
            }
            fprintf(stderr,"t %7.0f s: %2d sats  GRAPHIC %s sigma e %.2f n %.2f u %.2f, %d carriers (rms %.1f mm), arcs %lld mended %lld slips %lld gated %lld\n",
                    t,r.n,where,gf.sigma_east,gf.sigma_north,gf.sigma_up,gf.carriers,gf.carrier_rms*1e3,
                    gf.counts.arcs,gf.counts.mended,gf.counts.slips,gf.counts.gated);
        }
    }
    if(rcsv)fclose(rcsv);
    if(rres)fclose(rres);
    if(!vrs_src.empty())
    {
        printf("VRS: corrections first %s; reference changes %lld, restarts %lld\n",
               std::isfinite(vrs.first_corrected_t)?(std::to_string((long long)(vrs.first_corrected_t-t0))+" s from the rover's start").c_str():"never",vrs.ref_changes,vrs.restarts);
        for(const VrsNetwork::Line &l:vrs.lines())printf("VRS: %s %.1f km: first L1 fix %s, %lld slips, %lld unfixed\n",l.name.c_str(),l.km,
               std::isfinite(l.first_nl_t)?(std::to_string((long long)(l.first_nl_t-t0))+" s").c_str():"never",l.slips,l.unfixed);
    }
    if(rtk_on)printf("RTK: ambiguities started %lld times, phase DD gated %lld (a reference's slip %lld times), code DD gated %lld, fixes turned down %lld (residuals) and %lld (away from the others; started again %lld times); held DDs put against another reference %lld times\n",
                     rtk.inits,rtk.gated_phase,rtk.ref_slips,rtk.gated_code,rtk.rejected,rtk.away,rtk.restarts,rtk.rebased);
    if(rtk_on&&rtk_l1c)
    {
        printf("RTK on L1C (epochs picked/in a phase DD/in a code DD):");
        if(l1c_pick.epochs.empty())printf(" none");
        for(const auto &kv:l1c_pick.epochs)printf(" %s %lld/%lld/%lld",kv.first.str().c_str(),kv.second,l1c_pick.phase_dd[kv.first],l1c_pick.code_dd[kv.first]);
        printf("; arcs gone on from one signal to the other %lld\n",l1c_pick.links);
    }
    if(rtk_on&&std::isfinite(rtk.settings.known_pos[0]))printf("RTK known position: %s; looked at %lld epochs, turned down %lld (too few or not coherent), %lld (the float away), %lld (the peak elsewhere), %lld (a place as good near), %lld (not held)\n",
                                                             std::isfinite(rtk.known_t)?("held "+std::to_string((long long)std::llround(rtk.known_t-(rows.empty()?0:std::fmod(t0,604800.0))))+" s after the start").c_str():"never held",
                                                             rtk.known_tries,rtk.known_no[0],rtk.known_no[1],rtk.known_no[2],rtk.known_no[4],rtk.known_no[3]);
    if(rtk_on&&rtk.settings.check_hold)printf("RTK held fixes checked: the unheld shadow fixed %lld epochs, %lld of them against what was held and %lld for it; dropped %lld times\n",rtk.shadow_fixed,rtk.shadow_away,rtk.shadow_with,rtk.dropped_holds);
    if(rtk_on&&rtk.settings.check_hold&&(rtk.settings.check_float_n>0))printf("RTK held fixes checked against the shadow's float: %lld epochs against what was held, %lld for it; dropped %lld times\n",rtk.float_away,rtk.float_with,rtk.float_drops);
    if(rtk_on&&rtk.long_epochs)printf("RTK far model (long_km %g, the ionosphere and troposphere estimated): on %lld epochs, from %lld times, off again %lld times\n",
                                      rtk.settings.long_km,rtk.long_epochs,rtk.long_starts,rtk.long_ends);
    if(rtk_on&&rtk.long_epochs&&(rtk.settings.long_iono_k>0))printf("RTK far model's ionosphere check (long_iono_k %g): DDs left out of candidates %lld, from %lld candidates\n",
                                                                rtk.settings.long_iono_k,rtk.long_iono_drops,rtk.long_iono_sets);
    if(rtk_on&&rtk.settings.wl_mw)printf("RTK MW wide lanes (wl_mw): fixed %lld times, unfixed %lld; the search's float with them %lld epochs; the first fixed %s\n",
                                         rtk.wl_fixes,rtk.wl_unfixes,rtk.wl_epochs,std::isfinite(rtk.wl_first_t)?("at "+std::to_string((long long)std::llround(std::fmod(rtk.wl_first_t,604800.0)))+" s of the week").c_str():"never");
    if(rtk_on&&rtk.far_epochs)printf("RTK float only for the base's distance: %lld epochs (the limit %g km on one band, %g km on two), from %lld times, fixing again %lld times; the fix held dropped %lld times as the limit was crossed\n",
                                     rtk.far_epochs,rtk.max_km_for(false),rtk.max_km_for(true),rtk.far_starts,rtk.far_ends,rtk.far_drops);
    if(rtk_on&&(rtk.settings.rejoin_n>0))printf("RTK satellites back fixed sooner at the held place (rejoin_n): %lld arcs; off whole cycles there %lld (pilots', against what was held) and %lld (C/A's); pilots not joined in time %lld; the set's integer not the one shown %lld times; holds dropped %lld times\n",
                                                rtk.rejoins,rtk.rejoin_fails,rtk.rejoin_fails_ca,rtk.rejoin_slow,rtk.rejoin_differ,rtk.rejoin_drops);
    //(RTK: how many epochs had the base's, fixed, float and DGNSS, and the
    //fixed positions' median and scatter)
    if(rtk_on)
    {
        long long nf=0,nfl=0,nd=0;
        for(const RtkRow &q:rtk_rows)
        {
            if(q.mode==RtkResult::Fixed)nf++;
            else if(q.mode==RtkResult::Float)nfl++;
            else if(q.mode==RtkResult::Dgnss)nd++;
        }
        double bla[3]={NAN,NAN,NAN};
        if(std::isfinite(rtk_bpos[0]))ecef_to_lla(rtk_bpos[0],rtk_bpos[1],rtk_bpos[2],bla[0],bla[1],bla[2]);
        printf("RTK (%s, base at %.8f %.8f %.3f): %lld of %lld epochs with the base's; fixed %lld (%.1f%%), float %lld, DGNSS %lld; first fix %s\n",
               rtk.settings.kinematic?"kinematic":"static",bla[0],bla[1],bla[2],rtk_matched,rtk_epochs,nf,rtk_matched?100.0*nf/rtk_matched:0.0,nfl,nd,
               std::isfinite(rtk.first_fix_t)?(std::to_string((long long)std::llround(rtk.first_fix_t-(rows.empty()?0:std::fmod(t0,604800.0))))+" s after the start").c_str():"none");
        if(rtk.settings.kinematic&&rtk.settings.kinematic_tdcp)
            printf("RTK kinematic: %lld epochs moved on by the carrier phase (TDCP; %lld of them by the Doppler), %lld gaps bridged still (%lld not, it had moved), %lld started again (%lld far from the code); still %lld epochs (%.1f%%), %lld times it stopped being\n",
                   rtk.tdcp_ok,rtk.doppler_steps,rtk.gaps_bridged,rtk.gaps_moved,rtk.tdcp_fail,rtk.far_resets,rtk.still_epochs_n,(rtk.tdcp_ok+rtk.tdcp_fail)?100.0*rtk.still_epochs_n/(rtk.tdcp_ok+rtk.tdcp_fail):0.0,rtk.still_ends);
        if(rtk.gap_carries||rtk.phases_kept)
            printf("RTK kinematic: %lld gaps carried on by the Doppler (gap_carry), %lld epochs without phases that kept the last (keep_prev_phase)\n",rtk.gap_carries,rtk.phases_kept);
        for(int mode:{(int)RtkResult::Fixed,(int)RtkResult::Float})
        {
            std::vector<double> v[3];
            for(const RtkRow &q:rtk_rows)if(q.mode==mode)for(int j=0;j<3;j++)v[j].push_back(q.x[j]);
            if(v[0].empty())continue;
            double m[3],lla[3];
            for(int j=0;j<3;j++)m[j]=octave_median(v[j]);
            ecef_to_lla(m[0],m[1],m[2],lla[0],lla[1],lla[2]);
            std::vector<double> e,n,u;
            for(size_t i=0;i<v[0].size();i++)
            {
                double a,b,cc;
                ecef_to_enu(v[0][i],v[1][i],v[2][i],lla[0],lla[1],lla[2],a,b,cc);
                e.push_back(a);
                n.push_back(b);
                u.push_back(cc);
            }
            auto sd=[](const std::vector<double> &x){double mm=0;for(double y:x)mm+=y;mm/=x.size();double ss=0;for(double y:x)ss+=(y-mm)*(y-mm);return std::sqrt(ss/std::max<size_t>(1,x.size()-1));};
            printf("RTK %s: median %.9f %.9f %.4f (ellipsoid), std east %.3f north %.3f up %.3f m over %zu epochs",(mode==RtkResult::Fixed)?"fixed":"float",
                   lla[0],lla[1],lla[2],sd(e),sd(n),sd(u),e.size());
            if(std::isfinite(ref_lla[0]))
            {
                double a,b,cc;
                ecef_to_enu(m[0],m[1],m[2],ref_lla[0],ref_lla[1],ref_lla[2],a,b,cc);
                printf("; from the reference east %+.3f north %+.3f up %+.3f m",a,b,cc);
            }
            printf("\n");
        }
    }
    if(rows.empty())
    {
        fprintf(stderr,"no epochs\n");
        return 1;
    }
    //the reference: given, or GRAPHIC's median over the second half
    double ref[3];
    if(std::isfinite(ref_lla[0]))lla_to_ecef(ref_lla[0],ref_lla[1],ref_lla[2],ref[0],ref[1],ref[2]);
    else
    {
        std::vector<double> v[3];
        for(size_t i=rows.size()/2;i<rows.size();i++)if(rows[i].okg)for(int j=0;j<3;j++)v[j].push_back(rows[i].xg[j]);
        if(v[0].empty())for(const Row &r:rows)if(r.okn)for(int j=0;j<3;j++)v[j].push_back(r.xn[j]);
        for(int j=0;j<3;j++)ref[j]=v[j].empty()?0:octave_median(v[j]);
        ecef_to_lla(ref[0],ref[1],ref[2],ref_lla[0],ref_lla[1],ref_lla[2]);
        printf("reference: GRAPHIC's median over the second half, %.7f %.7f %.2f m (%.2f m msl)\n",ref_lla[0],ref_lla[1],ref_lla[2],ref_lla[2]-geoid_height_egm96(ref_lla[0],ref_lla[1]));
    }
    FILE *csv=csv_file.empty()?nullptr:fopen(csv_file.c_str(),"w");
    if(csv)fprintf(csv,"t,sats,code_e,code_n,code_u,graphic_e,graphic_n,graphic_u\n");
    struct Stat
    {
        std::vector<double> e,n,u,h;
    };
    //from the start, and from 30 minutes on
    Stat sn[2],sg[2];
    for(const Row &r:rows)
    {
        double en[3]={NAN,NAN,NAN},eg[3]={NAN,NAN,NAN};
        if(r.okn)ecef_to_enu(r.xn[0],r.xn[1],r.xn[2],ref_lla[0],ref_lla[1],ref_lla[2],en[0],en[1],en[2]);
        if(r.okg)ecef_to_enu(r.xg[0],r.xg[1],r.xg[2],ref_lla[0],ref_lla[1],ref_lla[2],eg[0],eg[1],eg[2]);
        if(csv)fprintf(csv,"%.1f,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",r.t,r.n,en[0],en[1],en[2],eg[0],eg[1],eg[2]);
        for(int w=0;w<2;w++)
        {
            if((w==1)&&(r.t-rows[0].t<1800))continue;
            if(r.okn){sn[w].e.push_back(en[0]);sn[w].n.push_back(en[1]);sn[w].u.push_back(en[2]);sn[w].h.push_back(std::hypot(en[0],en[1]));}
            if(r.okg){sg[w].e.push_back(eg[0]);sg[w].n.push_back(eg[1]);sg[w].u.push_back(eg[2]);sg[w].h.push_back(std::hypot(eg[0],eg[1]));}
        }
    }
    if(csv)fclose(csv);
    auto pct=[](std::vector<double> v,double p)->double{if(v.empty())return NAN;std::sort(v.begin(),v.end());return v[std::min(v.size()-1,(size_t)(p*v.size()))];};
    auto mean=[](const std::vector<double> &v)->double{double s=0;for(double x:v)s+=x;return v.empty()?NAN:s/v.size();};
    auto sd=[&](const std::vector<double> &v)->double{double m=mean(v),s=0;for(double x:v)s+=(x-m)*(x-m);return v.size()<2?NAN:std::sqrt(s/(v.size()-1));};
    printf("%lld epochs, %.0f s\n",epochs,rows.back().t-rows.front().t);
    if(!sbas_files.empty())
    {
        printf("SBAS: %zu messages",sbas_lines.size());
        for(const auto &kv:sbas_corr)printf(", S%d %d",kv.first,kv.second.messages);
        printf("; corrections from");
        if(sbas_epochs.empty())printf(" none");
        for(const auto &kv:sbas_epochs)printf(" S%d in %lld epochs",kv.first,kv.second);
        printf(" (of %lld)\n",epochs);
        if(sbas_fix_epochs)printf("SBAS in the code filter's fixes: %.1f of %.1f GPS satellites corrected on average, %.1f left out (it says not to use them); %lld of %lld fixes with some not\n",
                                  (double)sbas_fix_corrected/sbas_fix_epochs,(double)sbas_fix_gps/sbas_fix_epochs,(double)sbas_fix_left/sbas_fix_epochs,
                                  sbas_fix_mixed,sbas_fix_epochs);
    }
    //(QZSS's clock offset from GPS's, PvtSettings::qzss_offset: each filter's
    //over its second half)
    if(!qzss_isb_n.empty()||!qzss_isb_g.empty())
    {
        auto half=[](const std::vector<double> &v){std::vector<double> h(v.begin()+(long)(v.size()/2),v.end());return h.empty()?NAN:octave_median(h);};
        printf("QZSS's clock offset from GPS's in its ranges (median over the second half): code filter %.2f m, GRAPHIC %.2f m\n",half(qzss_isb_n),half(qzss_isb_g));
    }
    //(and the receiver's Galileo and BeiDou delays, as gnss_receiver's state
    //has them: galileo_minus_gps_m, beidou_minus_gps_m)
    {
        auto half=[](const std::vector<double> &v){std::vector<double> h(v.begin()+(long)(v.size()/2),v.end());return h.empty()?NAN:octave_median(h);};
        if(!gal_hw[0].empty()||!gal_hw[1].empty())printf("Galileo delayed against GPS by the receiver, on top of the broadcast GST-GPS (median over the second half): code filter %.2f m (%zu fixes), GRAPHIC %.2f m\n",
                                                        half(gal_hw[0]),gal_hw[0].size(),half(gal_hw[1]));
        if(!bds_hw[0].empty()||!bds_hw[1].empty())printf("BeiDou B1C delayed against GPS by the receiver, on top of the broadcast BDT-GPS (median over the second half): code filter %.2f m (%zu fixes), GRAPHIC %.2f m\n",
                                                        half(bds_hw[0]),bds_hw[0].size(),half(bds_hw[1]));
    }
    //(--learn-minutes: each minute's median, m, and how many fixes)
    if(learn_minutes)
    {
        int last=0;
        for(int w=0;w<2;w++)for(auto *m:{&lm_gal[w],&lm_bds[w],&lm_qzss[w]})if(!m->empty())last=std::max(last,m->rbegin()->first);
        printf("each minute from the start (median m, the filter's sigma m): Galileo, BeiDou and QZSS against GPS; code filter | GRAPHIC\n");
        auto cell=[](const std::map<int,std::vector<double>> &m,const std::map<int,std::vector<double>> &sg,int k)->std::string
        {
            auto it=m.find(k);
            if((it==m.end())||it->second.empty())return "      -      ";
            auto is=sg.find(k);
            const double sd=((is!=sg.end())&&!is->second.empty())?octave_median(is->second):NAN;
            char b[40];
            snprintf(b,sizeof(b),"%6.2f (%5.3f)",octave_median(it->second),sd);
            return b;
        };
        for(int k=0;k<=last;k++)
            printf("  %3d: %s %s %s | %s %s %s\n",k,cell(lm_gal[0],ls_gal[0],k).c_str(),cell(lm_bds[0],ls_bds[0],k).c_str(),cell(lm_qzss[0],ls_qzss[0],k).c_str(),
                   cell(lm_gal[1],ls_gal[1],k).c_str(),cell(lm_bds[1],ls_bds[1],k).c_str(),cell(lm_qzss[1],ls_qzss[1],k).c_str());
    }
    for(int w=0;w<2;w++)
    {
        printf("%s\n",w?"from 30 minutes on:":"all epochs:");
        for(int m=0;m<2;m++)
        {
            const Stat &s=m?sg[w]:sn[w];
            if(s.e.empty())continue;
            printf("  %-8s mean e %+.2f n %+.2f u %+.2f m, sd e %.2f n %.2f u %.2f m, horizontal 50%% %.2f 95%% %.2f m, |up| 95%% %.2f m\n",m?"GRAPHIC":"code",
                   mean(s.e),mean(s.n),mean(s.u),sd(s.e),sd(s.n),sd(s.u),pct(s.h,0.5),pct(s.h,0.95),[&]{std::vector<double> a;for(double x:s.u)a.push_back(std::abs(x));return pct(a,0.95);}());
        }
    }
    if(use_l1c)
    {
        printf("L1C:");
        if(l1c_match.pairs().empty()&&l1c_epochs.empty())printf(" none in the file");
        std::set<SatId> all;
        for(const auto &kv:l1c_match.pairs())all.insert(kv.first);
        for(const auto &kv:l1c_epochs)all.insert(kv.first);
        for(const SatId &id:all)
        {
            auto e=l1c_epochs.find(id);
            auto p=l1c_match.pairs().find(id);
            printf(" %s in %lld epochs",id.str().c_str(),(e!=l1c_epochs.end())?e->second:0LL);
            if((p!=l1c_match.pairs().end())&&(p->second.n>0))printf(" (L1C %+.2f m from C/A)",p->second.mean());
            printf(";");
        }
        printf("\n");
        if(std::isfinite(l1c_match.b_run))printf("the receiver's L1C delay against C/A: %.2f m (from %d satellites with their CNAV-2's ISCs)\n",l1c_match.b_run,l1c_match.b_sats);
        else if(std::isfinite(l1c_match.b_state))printf("the receiver's L1C delay against C/A: %.2f m (--l1c-delay)\n",l1c_match.b_state);
    }
    const GraphicFilter::Counts &gc=gf.counts;
    printf("GRAPHIC: %lld carrier arcs, %lld cycle slips mended, %lld slips and %lld jumps started new arcs, %lld epochs couldn't be checked; restarts: code %d GRAPHIC %d\n",
           gc.arcs,gc.mended,gc.slips,gc.gated,gc.unchecked,nav.restarts,gf.restarts);
    return 0;
}
