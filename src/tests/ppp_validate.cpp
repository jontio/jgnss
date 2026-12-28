//A day's daily batch PPP on real products, against NGL's daily position:
//the validation harness (not part of gnss_tests; build it by hand, e.g.
//  cmake -S src -B src/build -G Ninja -DCMAKE_BUILD_TYPE=Release
//  cmake --build src/build --target gnss
//  g++ -O2 -std=c++17 -Isrc/gnss src/tests/ppp_validate.cpp src/build/libgnss.a -lz -o ppp_validate
//then
//  ppp_validate WUM.sp3 WUM.clk STATION.rnx igs20.atx STATION.txyz2 RESULT_YYYYDDD.json AUCK \
//      [YYMMMDD] [--erp FILE] [--gpt3 gpt3_1.grd] [--bia FILE] [--l5] [--bds] [--no-tides] [--no-windup] [--no-att]
//The RINEX header's antenna type and approximate position are read from the
//observation file; the solution is the antenna reference point when the
//antenna is in the ANTEX (subtract the RINEX DELTA H to reach the marker).
//RESULT_YYYYDDD.json is the shape the PPP validation kit's compare.py takes.
//
//The experiments' switches (none changes a default):
//  --window H0 H1        only the epochs from hour H0 to H1 of the GPS day,
//                        the arcs then shorter than --min-arc dropped (a
//                        partial day, as a receiver's file a few hours old)
//  --weights             the day's own weights (PppOpts::empirical_weights);
//                        --weights-code-only, --weights-phase-only for one
//                        type, --weights-scale for one factor per
//                        constellation and type on the a priori shape
//  --el-power P          the a priori sigma over sin(el)^P (1)
//  --code-sigma M, --phase-sigma M   the a priori sigmas (1, 0.01)
//  --no-gradients, --wet-interval S   the troposphere's parameters
//  --ztd                 print the zenith total delay at each wet knot
//                        (hour, ZTD, GPT3's hydrostatic part, wet; m)
//  --sp3-days PREV NEXT  merge the day before's and after's SP3 files around
//                        the day's (sp3_merge_days; "-" for none), so the
//                        day's edges are interpolated with samples on both
//                        sides: a daily file's own last epoch is 23:45 for
//                        the IGS finals, and its last hour one-sided
//  --gal                 Galileo on E1/E5a beside GPS's L1/L2
//  --ar                  ambiguity resolution (PppOpts::ar, ppp_ar.h); the
//                        float and the fixed are both printed against NGL.
//                        Its thresholds, for the sensitivity runs:
//                        --ar-max-drop N, --ar-min-keep N, --ar-ratio R,
//                        --ar-success P, --ar-wl-dev C, --ar-wl-sigma C,
//                        --ar-nl-sigma C, --ar-nl-dev C, --ar-mask DEG, --ar-overlap S,
//                        --ar-rejections N, --ar-no-blocks, --ar-wl-merge C, --ar-no-inflate,
//                        --ar-no-splits, --ar-only G|E|C (one system),
//                        --ar-slope-start (the OSB slopes from their start)
//  --slip-check          the float's arcs split at post-fit residual steps
//                        (PppOpts::slip_check, as AR's float); the unsplit
//                        float is printed and written beside ("slip")
//  --realistic-sigma     the covariance times the day's residual k
//                        (PppOpts::realistic_sigma); --sigma-lag N its lags,
//                        --sigma-mean its autocorrelation about each arc's
//                        mean rather than zero
//  --no-rx-antenna       no receiver antenna offsets or variations (the
//                        height lift's test)
//  --sigma-block MIN     the covariance from the residuals' own effect on the
//                        position in blocks of MIN minutes (PppOpts::
//                        sigma_block, gnss_ppp's default at 60)
//  --sigma-info          the RESULT also says the formal sigmas, the
//                        residual k's and the block sigmas at 30, 60 and
//                        120 minutes ("sigma"; with --ar the float's and the
//                        fixed's)
//  The 7 December 2026 fixes, each undone alone for the before/after tables:
//  --no-turn-split       arcs not split after an attitude window
//  --erp-no-hold         an ERP record not held beyond the file's span
//  --clk-bridge          clock gaps bridged however long
//  --no-antenna-required a satellite missing from the ANTEX used anyway

#include "ppp.h"
#include "antex.h"
#include "coords.h"
#include "erp.h"
#include "gps_time.h"
#include "gpt3.h"
#include "rinex_clk.h"
#include "signal_biases.h"
#include "ocean_tide.h"
#include "sp3.h"
#include "sp3_merge.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <vector>

using namespace gnss;

static std::string trim(const std::string &s)
{
    const size_t b=s.find_first_not_of(" \t\r\n");
    const size_t e=s.find_last_not_of(" \t\r\n");
    return (b==std::string::npos)?std::string():s.substr(b,e-b+1);
}

//(a RINEX observation file's APPROX POSITION XYZ and ANT # / TYPE)
static bool header(const std::string &file,double approx[3],std::string &ant)
{
    std::ifstream in(file);
    if(!in)return false;
    std::string line;
    while(std::getline(in,line))
    {
        if(line.size()<=60)continue;
        const std::string label=trim(line.substr(60));
        if(label=="APPROX POSITION XYZ")
            std::sscanf(line.c_str(),"%lf %lf %lf",&approx[0],&approx[1],&approx[2]);
        else if(label=="ANT # / TYPE")
        {
            std::string t=line.substr(20,20),q;
            for(char c:t)
            {
                if((c==' ')&&(!q.empty()&&(q.back()==' ')))continue;
                q+=c;
            }
            ant=trim(q);
        }
        else if(label=="END OF HEADER")break;
    }
    return true;
}

//(NGL's daily ECEF for a date such as 26NOV14)
static bool ngl(const std::string &file,const char *tag,const char *date,double xyz[3])
{
    std::ifstream in(file);
    if(!in)return false;
    std::string line;
    while(std::getline(in,line))
    {
        if(line.compare(0,4,tag)!=0)continue;
        char site[16]={0},day[16]={0};
        double year=0;
        if(std::sscanf(line.c_str(),"%15s %15s %lf %lf %lf %lf",site,day,&year,&xyz[0],&xyz[1],&xyz[2])==6&&
           !std::strcmp(day,date))return true;
    }
    return false;
}

int main(int argc,char **argv)
{
    if(argc<8)
    {
        std::printf("usage: %s sp3 clk rinex atex txyz2 out.json station [YYMMMDD]"
                    " [--erp FILE] [--gpt3 FILE] [--bia FILE] [--no-tides] [--no-windup] [--no-att] [--l5] [--bds] [--weights] [--blq FILE] [--mask DEG] [--min-arc SECS]"
                    " [--window H0 H1] [--weights-code-only|--weights-phase-only|--weights-scale] [--el-power P]"
                    " [--code-sigma M] [--phase-sigma M] [--no-gradients] [--wet-interval S]\n",argv[0]);
        return 1;
    }
    const char *date="26NOV14";
    const char *erp_path=nullptr,*gpt3_path=nullptr,*bia_path=nullptr,*blq_path=nullptr;
    bool tides=true,windup=true,att=true,l5=false,bds=false,weights=false;
    bool w_code=true,w_phase=true,w_bins=true,gradients=true,print_ztd=false;
    double mask=10.0,min_arc=900.0,el_power=1.0,code_sigma=1.0,phase_sigma=0.01,wet_interval=3600.0;
    double win0=-1,win1=-1;
    bool gal=false,slope_start=false;
    bool slip_check=false,realistic=false,sigma_info=false;
    double slip_z=4.0;
    bool sigma_zero=true;
    bool no_rx_antenna=false;
    bool turn_split=true,erp_hold=true,clk_bridge=false,antenna_required=true;
    int sigma_lag=120;
    double sigma_block=0;
    PppArOpts aro;
    const char *sp3_prev=nullptr,*sp3_next=nullptr;
    for(int i=8;i<argc;i++)
    {
        if(!std::strcmp(argv[i],"--sp3-days")&&(i+2<argc))
        {
            sp3_prev=argv[++i];
            sp3_next=argv[++i];
            continue;
        }
        if(!std::strcmp(argv[i],"--gal"))gal=true;
        else if(!std::strcmp(argv[i],"--slip-check"))slip_check=true;
        else if(!std::strcmp(argv[i],"--slip-z")&&(i+1<argc))slip_z=std::atof(argv[++i]);
        else if(!std::strcmp(argv[i],"--realistic-sigma"))realistic=true;
        else if(!std::strcmp(argv[i],"--sigma-info"))sigma_info=true;
        else if(!std::strcmp(argv[i],"--sigma-lag")&&(i+1<argc))sigma_lag=std::atoi(argv[++i]);
        else if(!std::strcmp(argv[i],"--sigma-block")&&(i+1<argc))sigma_block=60.0*std::atof(argv[++i]);
        else if(!std::strcmp(argv[i],"--sigma-mean"))sigma_zero=false;
        else if(!std::strcmp(argv[i],"--no-rx-antenna"))no_rx_antenna=true;
        else if(!std::strcmp(argv[i],"--no-turn-split"))turn_split=false;
        else if(!std::strcmp(argv[i],"--erp-no-hold"))erp_hold=false;
        else if(!std::strcmp(argv[i],"--clk-bridge"))clk_bridge=true;
        else if(!std::strcmp(argv[i],"--no-antenna-required"))antenna_required=false;
        else if(!std::strcmp(argv[i],"--ar"))aro.on=true;
        else if(!std::strcmp(argv[i],"--ar-max-drop")&&(i+1<argc))aro.max_drop=std::atoi(argv[++i]);
        else if(!std::strcmp(argv[i],"--ar-min-keep")&&(i+1<argc))aro.min_keep=std::atoi(argv[++i]);
        else if(!std::strcmp(argv[i],"--ar-ratio")&&(i+1<argc))aro.ratio=std::atof(argv[++i]);
        else if(!std::strcmp(argv[i],"--ar-success")&&(i+1<argc))aro.success=std::atof(argv[++i]);
        else if(!std::strcmp(argv[i],"--ar-wl-dev")&&(i+1<argc))aro.wl_dev=std::atof(argv[++i]);
        else if(!std::strcmp(argv[i],"--ar-wl-sigma")&&(i+1<argc))aro.wl_sigma=std::atof(argv[++i]);
        else if(!std::strcmp(argv[i],"--ar-nl-sigma")&&(i+1<argc))aro.nl_sigma=std::atof(argv[++i]);
        else if(!std::strcmp(argv[i],"--ar-nl-dev")&&(i+1<argc))aro.nl_dev=std::atof(argv[++i]);
        else if(!std::strcmp(argv[i],"--ar-mask")&&(i+1<argc))aro.fix_mask=std::atof(argv[++i]);
        else if(!std::strcmp(argv[i],"--ar-overlap")&&(i+1<argc))aro.min_overlap=std::atof(argv[++i]);
        else if(!std::strcmp(argv[i],"--ar-rejections")&&(i+1<argc))aro.max_rejections=std::atoi(argv[++i]);
        else if(!std::strcmp(argv[i],"--ar-no-blocks"))aro.group_by_block=false;
        else if(!std::strcmp(argv[i],"--ar-wl-merge")&&(i+1<argc))aro.wl_merge=std::atof(argv[++i]);
        else if(!std::strcmp(argv[i],"--ar-no-inflate"))aro.inflate=false;
        else if(!std::strcmp(argv[i],"--ar-no-splits"))aro.max_splits=0;
        else if(!std::strcmp(argv[i],"--ar-drop-variance"))aro.drop_by_variance=true;
        else if(!std::strcmp(argv[i],"--ar-rounds")&&(i+1<argc))aro.max_rounds=std::atoi(argv[++i]);
        else if(!std::strcmp(argv[i],"--ar-slope-start"))slope_start=true;
        else if(!std::strcmp(argv[i],"--ar-constraint")&&(i+1<argc))aro.constraint_sigma=std::atof(argv[++i]);
        else if(!std::strcmp(argv[i],"--ar-only")&&(i+1<argc))
        {
            const char c=argv[++i][0];
            aro.gps=(c=='G');
            aro.galileo=(c=='E');
            aro.beidou=(c=='C');
        }
        else if(!std::strcmp(argv[i],"--erp")&&(i+1<argc))erp_path=argv[++i];
        else if(!std::strcmp(argv[i],"--gpt3")&&(i+1<argc))gpt3_path=argv[++i];
        else if(!std::strcmp(argv[i],"--bia")&&(i+1<argc))bia_path=argv[++i];
        else if(!std::strcmp(argv[i],"--blq")&&(i+1<argc))blq_path=argv[++i];
        else if(!std::strcmp(argv[i],"--mask")&&(i+1<argc))mask=std::atof(argv[++i]);
        else if(!std::strcmp(argv[i],"--no-tides"))tides=false;
        else if(!std::strcmp(argv[i],"--no-windup"))windup=false;
        else if(!std::strcmp(argv[i],"--no-att"))att=false;
        else if(!std::strcmp(argv[i],"--l5"))l5=true;
        else if(!std::strcmp(argv[i],"--bds"))bds=true;
        else if(!std::strcmp(argv[i],"--weights"))weights=true;
        else if(!std::strcmp(argv[i],"--weights-code-only")){weights=true;w_phase=false;}
        else if(!std::strcmp(argv[i],"--weights-phase-only")){weights=true;w_code=false;}
        else if(!std::strcmp(argv[i],"--weights-scale")){weights=true;w_bins=false;}
        else if(!std::strcmp(argv[i],"--el-power")&&(i+1<argc))el_power=std::atof(argv[++i]);
        else if(!std::strcmp(argv[i],"--code-sigma")&&(i+1<argc))code_sigma=std::atof(argv[++i]);
        else if(!std::strcmp(argv[i],"--phase-sigma")&&(i+1<argc))phase_sigma=std::atof(argv[++i]);
        else if(!std::strcmp(argv[i],"--no-gradients"))gradients=false;
        else if(!std::strcmp(argv[i],"--ztd"))print_ztd=true;
        else if(!std::strcmp(argv[i],"--wet-interval")&&(i+1<argc))wet_interval=std::atof(argv[++i]);
        else if(!std::strcmp(argv[i],"--window")&&(i+2<argc))
        {
            win0=std::atof(argv[++i]);
            win1=std::atof(argv[++i]);
        }
        else if(!std::strcmp(argv[i],"--min-arc")&&(i+1<argc))min_arc=std::atof(argv[++i]);
        else date=argv[i];
    }
    std::string err;
    double approx[3]={0,0,0};
    std::string ant;
    if(!header(argv[3],approx,ant))
    {
        std::printf("can't read the RINEX header\n");
        return 1;
    }
    std::printf("antenna [%s]  approx %.4f %.4f %.4f\n",ant.c_str(),approx[0],approx[1],approx[2]);
    Sp3Reader sp3;
    RinexClockReader clk;
    AntexReader antex;
    std::string sp3_path=argv[1];
    if(sp3_prev||sp3_next)
    {
        //(the days merged into one span beside the output file)
        std::vector<std::string> days;
        if(sp3_prev&&std::strcmp(sp3_prev,"-"))days.push_back(sp3_prev);
        days.push_back(argv[1]);
        if(sp3_next&&std::strcmp(sp3_next,"-"))days.push_back(sp3_next);
        sp3_path=std::string(argv[6])+".sp3";
        if(!sp3_merge_days(days,sp3_path,err))
        {
            std::printf("sp3 merge: %s\n",err.c_str());
            return 1;
        }
        std::printf("sp3: %zu days merged\n",days.size());
    }
    const bool sp3_read=sp3.read(sp3_path,err);
    if(sp3_prev||sp3_next)std::remove(sp3_path.c_str());
    if(!sp3_read||!clk.read(argv[2],err)||!antex.read(argv[4],err))
    {
        std::printf("%s\n",err.c_str());
        return 1;
    }
    clk.bridge_gaps=clk_bridge;
    for(const std::string &w:sp3.warnings())std::printf("warning SP3: %s\n",w.c_str());
    for(const std::string &w:clk.warnings())std::printf("warning CLK: %s\n",w.c_str());
    for(const std::string &w:antex.warnings())std::printf("warning ANTEX: %s\n",w.c_str());
    ErpReader erp;
    if(!erp_hold)erp.hold_days=0.0;
    Gpt3Model gpt3;
    SignalBiases osb;
    BlqFile blq;
    BlqEntry blq_entry;
    bool have_blq=false;
    if(erp_path&&!erp.read(erp_path,err))
    {
        std::printf("%s\n",err.c_str());
        return 1;
    }
    if(gpt3_path&&!gpt3.load(gpt3_path,&err))
    {
        std::printf("%s\n",err.c_str());
        return 1;
    }
    osb.slope_from_start=slope_start;
    if(bia_path&&!osb.read(bia_path,err))
    {
        std::printf("%s\n",err.c_str());
        return 1;
    }
    if(blq_path)
    {
        std::string low=argv[7];
        for(char &ch:low)ch=(char)std::tolower((unsigned char)ch);
        if(!blq.load(blq_path,err))
        {
            std::printf("%s\n",err.c_str());
            return 1;
        }
        have_blq=blq.find(low,blq_entry);
        std::printf("  ocean loading: %s\n",have_blq?("BLQ entry for "+low).c_str():"no BLQ entry for the station, none applied");
    }
    PppOpts opts;
    opts.receiver_antenna=no_rx_antenna?std::string():ant;
    opts.tides=tides;
    opts.windup=windup;
    opts.drop_attitude=att;
    opts.elevation_mask=mask;
    opts.min_arc_seconds=min_arc;
    if(l5)opts.f2=1176.45e6;
    if(bds)opts.bds_f1=1561.098e6;
    opts.empirical_weights=weights;
    opts.empirical_code=w_code;
    opts.empirical_phase=w_phase;
    opts.empirical_by_elevation=w_bins;
    opts.elevation_power=el_power;
    opts.code_sigma=code_sigma;
    opts.phase_sigma=phase_sigma;
    opts.gradients=gradients;
    opts.wet_interval=wet_interval;
    opts.galileo_e5a=gal;
    opts.ar=aro;
    opts.slip_check=slip_check;
    opts.slip_check_z=slip_z;
    opts.realistic_sigma=realistic;
    opts.sigma_max_lag=sigma_lag;
    opts.sigma_about_zero=sigma_zero;
    opts.sigma_block=sigma_block;
    opts.split_at_turns=turn_split;
    opts.antenna_required=antenna_required;
    std::vector<PppEpoch> epochs;
    if(!ppp_read_day(argv[3],opts,epochs,err))
    {
        std::printf("%s\n",err.c_str());
        return 1;
    }
    if(win1>win0)
    {
        //(a partial day: the window's epochs, then its arcs shorter than
        //min_arc dropped as ppp_read_day drops the day's)
        std::vector<PppEpoch> keep;
        for(const PppEpoch &e:epochs)
        {
            const double hour=std::fmod(e.tow,86400.0)/3600.0;
            if((hour>=win0)&&(hour<win1))keep.push_back(e);
        }
        std::map<int,double> first_t,last_t;
        for(const PppEpoch &e:keep)
            for(const PppObs &o:e.obs)
            {
                const double t=(double)e.week*604800.0+e.tow;
                if(!first_t.count(o.arc))first_t[o.arc]=t;
                last_t[o.arc]=t;
            }
        epochs.clear();
        for(PppEpoch &e:keep)
        {
            std::vector<PppObs> obs;
            for(const PppObs &o:e.obs)
                if(last_t[o.arc]-first_t[o.arc]>=min_arc)obs.push_back(o);
            e.obs.swap(obs);
            if(!e.obs.empty())epochs.push_back(e);
        }
        std::printf("window %.2f-%.2f h: %zu epochs\n",win0,win1,epochs.size());
        if(epochs.empty())return 1;
    }
    std::printf("epochs %zu  tides %d windup %d attitude turns %d gpt3 %d\n",
                epochs.size(),(int)tides,(int)windup,(int)att,(int)(gpt3_path!=nullptr));
    PppResult res;
    if(!ppp_batch(epochs,sp3,clk,antex,erp_path?&erp:nullptr,gpt3_path?&gpt3:nullptr,
                  bia_path?&osb:nullptr,have_blq?&blq_entry:nullptr,opts,approx,res,err))
    {
        std::printf("%s\n",err.c_str());
        return 1;
    }
    std::printf("iterations %d  arcs %ld (used %ld)  code %ld  phase %ld  rejected %ld\n",
                res.iterations,res.n_arcs,res.n_arcs_used,res.n_code,res.n_phase,res.n_rejected);
    std::printf("turn splits %d  dropped arcs %d  start from codes %d  left out: no antex %zu no band %zu bad orbit %zu\n",
                res.turn_splits,res.dropped_arcs,(int)res.approx_from_codes,res.left_out_no_antex.size(),
                res.left_out_no_band.size(),res.left_out_bad_orbit.size());
    std::printf("xyz  %.6f %.6f %.6f\n",res.xyz[0],res.xyz[1],res.xyz[2]);
    std::printf("sigma0 %.4e  rms code %.4e phase %.4e\n",res.sigma0,res.rms_code,res.rms_phase);
    std::printf("wet %.6f  grad_n %.6f  grad_e %.6f  isb gal %.4f m bds %.4f m\n",
                res.wet,res.grad_n,res.grad_e,res.isb_galileo,res.isb_beidou);
    if(aro.on)
    {
        //(ambiguity resolution's account: per system arcs, eligible, wide
        //lanes, SDs, candidates, narrow lanes; the groups' wide-lane fractions)
        const PppArResult &A=res.ar;
        std::printf("ar %s  why \"%s\"  ratio %.2f success %.6f k %.2f dropped %d rounds %d rejected %d split %d  sigma0 float %.4f fixed %.4f  max SD residual %.3f\n",
                    A.fixed?"FIXED":"float",A.why.c_str(),A.ratio,A.success,A.k,A.dropped,A.rounds,A.rejected,A.split,
                    A.sigma0_float,A.sigma0_fixed,A.max_sd_residual);
        static const char *sl[3]={"G","E","C"};
        for(int s=0;s<3;s++)
            if(A.sys[s].arcs>0)
                std::printf("ar %s arcs %d eligible %d wl %d sd %d candidates %d nl %d  wl dev rms %.3f  nl frac rms %.3f\n",
                            sl[s],A.sys[s].arcs,A.sys[s].eligible,A.sys[s].wl_fixed,A.sys[s].sd,A.sys[s].candidates,
                            A.sys[s].nl_fixed,A.wl_dev_rms[s],A.nl_frac_rms[s]);
        for(size_t g=0;g<A.group_name.size();g++)
            std::printf("ar group %-8s fraction %+.3f arcs %d\n",A.group_name[g].c_str(),A.group_frac[g],A.group_arcs[g]);
        for(const std::string &g:A.joined)std::printf("ar joined %s\n",g.c_str());
        std::printf("ar fixed-float E %+.2f N %+.2f U %+.2f mm\n",A.fixed_minus_float_enu[0]*1e3,
                    A.fixed_minus_float_enu[1]*1e3,A.fixed_minus_float_enu[2]*1e3);
    }
    if(print_ztd&&gpt3_path)
    {
        //(the zenith total delay at each wet knot: GPT3's hydrostatic delay
        //there plus the estimated wet delay, for comparison with the
        //analysis centres' troposphere SINEX)
        double lat=0,lon=0,h=0;
        ecef_to_lla(res.xyz[0],res.xyz[1],res.xyz[2],lat,lon,h);
        for(size_t k=0;k<res.wet_t.size();k++)
        {
            const double t=res.wet_t[k];
            const int wk=(int)std::floor(t/604800.0);
            const double mjd=44244.0+7.0*wk+(t-wk*604800.0)/86400.0;
            Gpt3Site site;
            if(!gpt3.at(lat,lon,h,mjd,site))continue;
            std::printf("ztd %.4f %.4f %.4f %.4f\n",std::fmod(t,86400.0)/3600.0,
                        site.zhd_m+res.wet_z[k],site.zhd_m,res.wet_z[k]);
        }
    }
    if(res.weight_cells.size()==36)
    {
        //(the day's own weights: per constellation, code and phase, the
        //elevation bins' sigmas in m (or the factor on the a priori sigma))
        static const char *sys[3]={"G","E","C"};
        for(int s=0;s<3;s++)
            for(int ph=0;ph<2;ph++)
            {
                const double *c=&res.weight_cells[(size_t)((s*2+ph)*6)];
                bool any=false;
                for(int k=0;k<6;k++)any|=(c[k]>0);
                if(!any)continue;
                std::printf("weights %s %s  10-15 %.4f  15-25 %.4f  25-35 %.4f  35-50 %.4f  50-70 %.4f  70-90 %.4f\n",
                            sys[s],ph?"phase":"code ",c[0],c[1],c[2],c[3],c[4],c[5]);
            }
    }
    double truth[3];
    if(ngl(argv[5],argv[7],date,truth))
    {
        std::printf("NGL marker %.6f %.6f %.6f\n",truth[0],truth[1],truth[2]);
        double lat,lon,h;
        ecef_to_lla(truth[0],truth[1],truth[2],lat,lon,h);
        double de,dn,du;
        ecef_to_enu(res.xyz[0],res.xyz[1],res.xyz[2],lat,lon,h,de,dn,du);
        std::printf("vs NGL marker: E %.1f mm N %.1f mm U %.1f mm (the ARP: U ~ +DELTA H)\n",
                    de*1000,dn*1000,du*1000);
        std::printf("vs NGL marker with the RINEX DELTA H: E %.1f mm N %.1f mm U %.1f mm\n",
                    de*1000,dn*1000,(du-0.0550)*1000);
        double R[3][3];
        const double sl=std::sin(lat*M_PI/180),cl=std::cos(lat*M_PI/180);
        const double so=std::sin(lon*M_PI/180),co=std::cos(lon*M_PI/180);
        R[0][0]=-so;R[0][1]=co;R[0][2]=0;
        R[1][0]=-sl*co;R[1][1]=-sl*so;R[1][2]=cl;
        R[2][0]=cl*co;R[2][1]=cl*so;R[2][2]=sl;
        double cov[3][3];
        for(int i=0;i<3;i++)for(int j=0;j<3;j++)
        {
            double sum=0;
            for(int p=0;p<3;p++)for(int q=0;q<3;q++)sum+=R[i][p]*res.cov_xyz[p][q]*R[j][q];
            cov[i][j]=sum;
        }
        std::printf("formal sigma E %.2f mm N %.2f mm U %.2f mm\n",
                    1000*std::sqrt(std::fabs(cov[0][0])),1000*std::sqrt(std::fabs(cov[1][1])),
                    1000*std::sqrt(std::fabs(cov[2][2])));
        //(a covariance's east, north and up sigmas, m)
        auto enu_sig=[&](const double c[3][3],double out[3])
        {
            for(int i=0;i<3;i++)
            {
                double s=0;
                for(int p=0;p<3;p++)for(int q=0;q<3;q++)s+=R[i][p]*c[p][q]*R[i][q];
                out[i]=std::sqrt(std::fabs(s));
            }
        };
        const bool more=sigma_info||slip_check||realistic||(sigma_block>0);
        //(the block covariances at the comparison lengths, as JSON: three
        //east-north-up triples, m)
        auto lens_json=[&](const double c[3][3][3])
        {
            std::string s="[";
            for(int L=0;L<3;L++)
            {
                double o[3];
                enu_sig(c[L],o);
                char b[96];
                std::snprintf(b,sizeof b,"%s[%.6f, %.6f, %.6f]",L?", ":"",o[0],o[1],o[2]);
                s+=b;
            }
            return s+"]";
        };
        if(more)
        {
            std::printf("sigma scale %.2f  residual k (lags 30/120/480) %.2f %.2f %.2f\n",res.cov_scale,
                        res.residual_k_lags[0],res.residual_k_lags[1],res.residual_k_lags[2]);
            if(aro.on)
                std::printf("ar k float %.2f %.2f %.2f  fixed %.2f %.2f %.2f\n",res.ar.k_float_lags[0],
                            res.ar.k_float_lags[1],res.ar.k_float_lags[2],res.ar.k_fixed_lags[0],
                            res.ar.k_fixed_lags[1],res.ar.k_fixed_lags[2]);
        }
        if(res.have_unsplit)
        {
            double ue=0,un=0,uu=0;
            ecef_to_enu(res.unsplit_xyz[0],res.unsplit_xyz[1],res.unsplit_xyz[2],lat,lon,h,ue,un,uu);
            std::printf("slip check: %d split; unsplit vs NGL marker with the RINEX DELTA H: E %.1f mm N %.1f mm U %.1f mm\n",
                        res.slips_split,ue*1000,un*1000,(uu-0.0550)*1000);
        }
        double fe=0,fn=0,fu=0;
        if(aro.on)
        {
            //(the float beside the fixed, both against NGL's marker)
            ecef_to_enu(res.ar.float_xyz[0],res.ar.float_xyz[1],res.ar.float_xyz[2],lat,lon,h,fe,fn,fu);
            std::printf("float vs NGL marker with the RINEX DELTA H: E %.1f mm N %.1f mm U %.1f mm\n",
                        fe*1000,fn*1000,(fu-0.0550)*1000);
        }
        FILE *f=std::fopen(argv[6],"w");
        if(f)
        {
            std::fprintf(f,"{\"solution\": {\"xyz\": [%.6f, %.6f, %.6f], \"sigma_enu\": [%.6f, %.6f, %.6f]}",
                         res.xyz[0],res.xyz[1],res.xyz[2],
                         std::sqrt(std::fabs(cov[0][0])),std::sqrt(std::fabs(cov[1][1])),
                         std::sqrt(std::fabs(cov[2][2])));
            if(aro.on)
            {
                const PppArResult &A=res.ar;
                std::fprintf(f,", \"ar\": {\"fixed\": %d, \"why\": \"%s\", \"float_xyz\": [%.6f, %.6f, %.6f], "
                               "\"wl\": %d, \"eligible\": %d, \"sd\": %d, \"candidates\": %d, \"nl\": %d, "
                               "\"ratio\": %.3f, \"success\": %.6f, \"k\": %.3f, \"dropped\": %d, \"rounds\": %d, \"rejected\": %d, \"split\": %d, "
                               "\"fixed_minus_float_enu_mm\": [%.3f, %.3f, %.3f], \"nl_frac_rms\": [%.4f, %.4f, %.4f], "
                               "\"wl_dev_rms\": [%.4f, %.4f, %.4f], \"sys\": [",
                             A.fixed?1:0,A.why.c_str(),A.float_xyz[0],A.float_xyz[1],A.float_xyz[2],
                             A.wl_fixed,A.eligible,A.sd,A.candidates,A.nl_fixed,A.ratio,A.success,A.k,
                             A.dropped,A.rounds,A.rejected,A.split,
                             A.fixed_minus_float_enu[0]*1e3,A.fixed_minus_float_enu[1]*1e3,A.fixed_minus_float_enu[2]*1e3,
                             A.nl_frac_rms[0],A.nl_frac_rms[1],A.nl_frac_rms[2],
                             A.wl_dev_rms[0],A.wl_dev_rms[1],A.wl_dev_rms[2]);
                for(int s=0;s<3;s++)
                    std::fprintf(f,"%s[%d, %d, %d, %d, %d, %d]",s?", ":"",A.sys[s].arcs,A.sys[s].eligible,
                                 A.sys[s].wl_fixed,A.sys[s].sd,A.sys[s].candidates,A.sys[s].nl_fixed);
                std::fprintf(f,"], \"groups\": [");
                for(size_t g=0;g<A.group_name.size();g++)
                    std::fprintf(f,"%s[\"%s\", %.4f, %d]",g?", ":"",A.group_name[g].c_str(),
                                 std::isfinite(A.group_frac[g])?A.group_frac[g]:0.0,A.group_arcs[g]);
                std::fprintf(f,"]");
                if(more)
                {
                    double ff[3],fx[3];
                    enu_sig(A.float_cov_xyz,ff);
                    enu_sig(A.fixed_cov_formal_xyz,fx);
                    std::fprintf(f,", \"float_sigma_formal_enu\": [%.6f, %.6f, %.6f], \"fixed_sigma_formal_enu\": [%.6f, %.6f, %.6f], "
                                   "\"k_float\": [%.3f, %.3f, %.3f], \"k_fixed\": [%.3f, %.3f, %.3f], \"float_wet\": %.6f, \"wet\": %.6f, "
                                   "\"k_float0\": [%.3f, %.3f, %.3f], \"k_fixed0\": [%.3f, %.3f, %.3f]",
                                 ff[0],ff[1],ff[2],fx[0],fx[1],fx[2],A.k_float_lags[0],A.k_float_lags[1],A.k_float_lags[2],
                                 A.k_fixed_lags[0],A.k_fixed_lags[1],A.k_fixed_lags[2],A.float_wet,res.wet,
                                 A.k_float0_lags[0],A.k_float0_lags[1],A.k_float0_lags[2],
                                 A.k_fixed0_lags[0],A.k_fixed0_lags[1],A.k_fixed0_lags[2]);
                    //(the block sigmas at 30, 60 and 120 minutes: the AR
                    //float's, and the fixed solution's (the result's own)
                    //when it fixed)
                    std::fprintf(f,", \"float_sigma_blocks_enu\": %s, \"float_sigma_blocks_cr1_enu\": %s",
                                 lens_json(A.float_cov_blocks_lens).c_str(),lens_json(A.float_cov_blocks_cr1_lens).c_str());
                    if(A.fixed)
                        std::fprintf(f,", \"fixed_sigma_blocks_enu\": %s, \"fixed_sigma_blocks_cr1_enu\": %s",
                                     lens_json(res.cov_blocks_lens).c_str(),lens_json(res.cov_blocks_cr1_lens).c_str());
                }
                std::fprintf(f,"}");
            }
            if(more)
            {
                //(the result's own: what sigma_enu is (0 formal, 1 times k,
                //2 blocks), its formal sigmas, its block sigmas at 30, 60 and
                //120 minutes with their blocks, the mean wet delay's sigmas)
                double sf[3];
                enu_sig(res.cov_formal_xyz,sf);
                std::fprintf(f,", \"sigma\": {\"cov_scale\": %.3f, \"k\": [%.3f, %.3f, %.3f], \"k0\": [%.3f, %.3f, %.3f], "
                               "\"kind\": %d, \"formal_enu\": [%.6f, %.6f, %.6f], \"blocks_enu\": %s, \"blocks_cr1_enu\": %s, "
                               "\"n_blocks\": [%d, %d, %d], \"n_blocks_plain\": %d, "
                               "\"wet\": %.6f, \"wet_sigma_formal\": %.6f, \"wet_sigma_blocks\": %.6f}",res.cov_scale,
                             res.residual_k_lags[0],res.residual_k_lags[1],res.residual_k_lags[2],
                             res.residual_k0_lags[0],res.residual_k0_lags[1],res.residual_k0_lags[2],
                             res.sigma_kind,sf[0],sf[1],sf[2],lens_json(res.cov_blocks_lens).c_str(),
                             lens_json(res.cov_blocks_cr1_lens).c_str(),
                             res.n_blocks_lens[0],res.n_blocks_lens[1],res.n_blocks_lens[2],res.n_blocks_plain,
                             res.wet,res.wet_sigma_formal,res.wet_sigma_blocks);
            }
            if(res.have_unsplit)
            {
                double us[3];
                enu_sig(res.unsplit_cov_xyz,us);
                std::fprintf(f,", \"slip\": {\"split\": %d, \"unsplit_xyz\": [%.6f, %.6f, %.6f], \"unsplit_sigma_enu\": [%.6f, %.6f, %.6f]}",
                             res.slips_split,res.unsplit_xyz[0],res.unsplit_xyz[1],res.unsplit_xyz[2],us[0],us[1],us[2]);
            }
            std::fprintf(f,"}\n");
            std::fclose(f);
        }
    }
    else std::printf("no NGL row for %s %s\n",argv[7],date);
    return 0;
}
