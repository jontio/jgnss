#include "rinex_writer.h"
#include "ephemeris_fit.h"
#include "gps_time.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <set>
#include <cstring>
#include <ctime>
#include <map>
#include <system_error>

namespace gnss {

static std::string D19(double v)
{
    char buf[32];
    snprintf(buf,sizeof(buf),"%19.12E",v);
    return buf;
}

//GST-GPS's week as a whole GPS week: the one nearest the ephemerides' (or
//the time's) with the same week mod 64. Decoded it's mod 64, as word type 10
//sends it; read from a file a whole GPS week; the simulator's a GST week:
//the same mod 64 (1024 is a multiple of 64), so any of them
static int ggto_week(const EphemerisStore &store)
{
    const int wn=store.ggto.wn0G;
    int ref=0;
    for(const Ephemeris &e:store.all())ref=std::max(ref,e.week);
    if(store.gps_utc.valid)ref=std::max(ref,store.gps_utc.wnt);
    if(store.gal_utc.valid)ref=std::max(ref,store.gal_utc.wnt+1024);
    if(ref<=0)return wn;
    int d=((ref-1024-wn)%64+64)%64;
    if(d>32)d-=64;
    return ref-d;
}

static std::string label(const std::string &text,const char *lab)
{
    char buf[128];
    snprintf(buf,sizeof(buf),"%-60.60s%-20s\n",text.c_str(),lab);
    return buf;
}

bool write_rinex3_nav(const std::string &filename,const EphemerisStore &store,std::string &error,bool fit_beidou)
{
    bool any_fitted=false,any_bcnav1=false;
    //(GPS and QZSS satellites with LNAV ephemerides: the others' CNAV-2 ones
    //are fitted to LNAV's form, if fit_beidou)
    std::set<SatId> lnav;
    for(const Ephemeris &e:store.all())if((e.source!="almanac")&&(e.sat.system==System::GPS)&&!e.cnav2)lnav.insert(e.sat);
    std::string cnav2_fitted;
    if(fit_beidou)for(const Ephemeris &e:store.all())if(e.source!="almanac")
    {
        any_fitted|=has_cnav_rates(e);
        any_bcnav1|=from_bcnav1(e);
        if(e.cnav2&&!lnav.count(e.sat)&&(cnav2_fitted.find(e.sat.str())==std::string::npos))cnav2_fitted+=(cnav2_fitted.empty()?"":" ")+e.sat.str();
    }
    FILE *f=fopen(filename.c_str(),"w");
    if(!f)
    {
        error="can't write "+filename;
        return false;
    }
    char buf[128];
    snprintf(buf,sizeof(buf),"%9.2f%11s%-20s%-20s",3.04,"","N: GNSS NAV DATA","M: MIXED");
    fputs(label(buf,"RINEX VERSION / TYPE").c_str(),f);
    std::time_t now=std::time(nullptr);
    char date[32];
    std::strftime(date,sizeof(date),"%Y%m%d %H%M%S UTC",std::gmtime(&now));
    snprintf(buf,sizeof(buf),"%-20s%-20s%-20s","gnss_receiver","",date);
    fputs(label(buf,"PGM / RUN BY / DATE").c_str(),f);
    if(any_fitted)
    {
        fputs(label("BDS: from B1C's B-CNAV1, its orbit fitted to this D1 form","COMMENT").c_str(),f);
        fputs(label("over +-1 h of toe (Adot and dndot have no fields here)","COMMENT").c_str(),f);
    }
    if(any_bcnav1)fputs(label("BDS: TGD1 is B1C's pilot group delay (TGD_B1Cp), TGD2 0","COMMENT").c_str(),f);
    if(!cnav2_fitted.empty())
    {
        fputs(label(cnav2_fitted.substr(0,59)+":","COMMENT").c_str(),f);
        fputs(label("from L1C's CNAV-2 (no C/A sent), orbit fitted to this","COMMENT").c_str(),f);
        fputs(label("LNAV form over +-1 h of toe; IODE/IODC from toe","COMMENT").c_str(),f);
    }
    if(store.gps_iono.valid)
    {
        auto D12=[](double v){char b[16];snprintf(b,sizeof(b),"%12.4E",v);return std::string(b);};
        std::string a="GPSA "+D12(store.gps_iono.alpha[0])+D12(store.gps_iono.alpha[1])+D12(store.gps_iono.alpha[2])+D12(store.gps_iono.alpha[3]);
        std::string b="GPSB "+D12(store.gps_iono.beta[0])+D12(store.gps_iono.beta[1])+D12(store.gps_iono.beta[2])+D12(store.gps_iono.beta[3]);
        fputs(label(a,"IONOSPHERIC CORR").c_str(),f);
        fputs(label(b,"IONOSPHERIC CORR").c_str(),f);
    }
    if(store.gal_iono.valid)
    {
        auto D12=[](double v){char b[16];snprintf(b,sizeof(b),"%12.4E",v);return std::string(b);};
        std::string a="GAL  "+D12(store.gal_iono.ai[0])+D12(store.gal_iono.ai[1])+D12(store.gal_iono.ai[2])+D12(0);
        fputs(label(a,"IONOSPHERIC CORR").c_str(),f);
    }
    //(RINEX's week numbers are continuous GPS weeks)
    auto time_corr=[&](const char *what,double a0,double a1,int t,int w)
    {
        snprintf(buf,sizeof(buf),"%s %17.10E%16.9E%7d%5d",what,a0,a1,t,w);
        fputs(label(buf,"TIME SYSTEM CORR").c_str(),f);
    };
    //GPS-UTC (sent in subframe 4 page 18, once every 12.5 minutes) and
    //GST-UTC (word type 6, every 30 s; its week is a GST week)
    if(store.gps_utc.valid)time_corr("GPUT",store.gps_utc.A0,store.gps_utc.A1,store.gps_utc.tot,store.gps_utc.wnt);
    if(store.gal_utc.valid)time_corr("GAUT",store.gal_utc.A0,store.gal_utc.A1,store.gal_utc.tot,store.gal_utc.wnt+1024);
    if(store.ggto.valid)time_corr("GAGP",store.ggto.A0G,store.ggto.A1G,store.ggto.t0G,ggto_week(store));
    //BDT-UTC (B-CNAV1's subframe 3; RINEX's week for it is BDT's). BDGIM's
    //ionosphere and BDT-GPS/GST (BGTO) have no place in RINEX 3
    if(store.bds_utc.valid)time_corr("BDUT",store.bds_utc.A0,store.bds_utc.A1,store.bds_utc.tot,store.bds_utc.wnt-1356);
    //(the same leap seconds for GPS and Galileo; BeiDou's are BDT's 14 s
    //fewer, written as BeiDou's only when there are no others)
    if(store.gps_utc.valid||store.gal_utc.valid)
    {
        snprintf(buf,sizeof(buf),"%6d",store.gps_utc.valid?store.gps_utc.dt_ls:store.gal_utc.dt_ls);
        fputs(label(buf,"LEAP SECONDS").c_str(),f);
    }
    else if(store.bds_utc.valid)
    {
        snprintf(buf,sizeof(buf),"%6d%18s%-3s",store.bds_utc.dt_ls,"","BDS");
        fputs(label(buf,"LEAP SECONDS").c_str(),f);
    }
    fputs(label("","END OF HEADER").c_str(),f);

    for(const Ephemeris &e0:store.all())
    {
        //(RINEX 3 has no record for CNAV-2: GPS's and QZSS's LNAV only, and
        //for a satellite that sends no C/A, its CNAV-2 fitted to that form)
        if(e0.source=="almanac")continue;
        if(e0.cnav2&&(!fit_beidou||lnav.count(e0.sat)))continue;
        const Ephemeris e=e0.cnav2?lnav_of_cnav2(e0):((fit_beidou&&from_bcnav1(e0))?bds_as_d1(e0):e0);
        int y,mo,d,h,mi;
        double s;
        calendar_from_gps_time(e.week,e.toc,y,mo,d,h,mi,s);
        bool gal=e.sat.system==System::Galileo;
        const bool bds=e.sat.system==System::BeiDou;
        //(BeiDou's epoch is BDT, its week BDT's: its toc is BDT seconds and week 1356 more)
        fprintf(f,"%s %04d %02d %02d %02d %02d %02d%s%s%s\n",e.sat.str().c_str(),y,mo,d,h,mi,(int)std::lround(s),D19(e.af0).c_str(),D19(e.af1).c_str(),D19(e.af2).c_str());
        double lines[7][4]={{e.iode,e.crs,e.dn,e.m0},
                            {e.cuc,e.e,e.cus,e.sqrtA},
                            {e.toe,e.cic,e.omg0,e.cis},
                            {e.i0,e.crc,e.w,e.odot},
                            //(Galileo data sources: I/NAV from E1-B, the clock for E5b and E1)
                            //(BeiDou from B-CNAV1: the semi-major axis and mean motion rates in line 5's
                            //spare fields, and B1C's pilot group delay with a 1 after it in line 7's)
                            {e.idot,gal?513.0:(bds?e.adot:1.0),(double)(bds?e.week-1356:e.week),bds?e.dndot:0},
                            {ura_metres(e.sat.system,e.ura),(double)e.health,gal?e.bgd_e1e5a:e.tgd,gal?e.bgd_e1e5b:(bds?e.tgd2:(double)e.iodc)},
                            {e.toe,gal?0.0:(bds?(double)e.iodc:4.0),(bds&&std::isfinite(e.tgd_b1cp))?e.tgd_b1cp:0,(bds&&std::isfinite(e.tgd_b1cp))?1.0:0}};
        for(int r=0;r<7;r++)
        {
            fprintf(f,"    ");
            int n=((r==6)&&!(bds&&std::isfinite(e.tgd_b1cp)))?2:4;
            for(int c=0;c<n;c++)fputs(D19(lines[r][c]).c_str(),f);
            fprintf(f,"\n");
        }
    }
    fclose(f);
    return true;
}

//---- RINEX 4

namespace {

//a value, or 19 blanks for one not known (NAN)
std::string F19(double v)
{
    return std::isfinite(v)?D19(v):std::string(19,' ');
}

//RINEX 4's transmission time: seconds from the start of week ref_week (so
//it can be less than 0 or more than a week), "not known" without one
double t_tm(const SentTime &s,int ref_week)
{
    if(!s.known())return 0.999999999999e9;
    return s.tow+604800.0*(s.week-ref_week);
}

//an epoch as RINEX has it (its system's calendar: GPS time, GST or BDT,
//week in GPS's numbering)
std::string cal(int week,double tow)
{
    int y,mo,d,h,mi;
    double sec;
    calendar_from_gps_time(week,tow,y,mo,d,h,mi,sec);
    int is=(int)std::lround(sec);
    char buf[64];
    snprintf(buf,sizeof(buf),"%04d %02d %02d %02d %02d %02d",y,mo,d,h,mi,is);
    return buf;
}

void orbit_line(FILE *f,std::initializer_list<std::string> v)
{
    fprintf(f,"    ");
    for(const std::string &x:v)fputs(x.c_str(),f);
    fprintf(f,"\n");
}

}

bool write_rinex4_nav(const std::string &filename,const EphemerisStore &store,std::string &error)
{
    FILE *f=fopen(filename.c_str(),"w");
    if(!f)
    {
        error="can't write "+filename;
        return false;
    }
    char buf[160];
    snprintf(buf,sizeof(buf),"%9.2f%11s%-20s%-20s",4.02,"","N: GNSS NAV DATA","M: MIXED");
    fputs(label(buf,"RINEX VERSION / TYPE").c_str(),f);
    std::time_t now=std::time(nullptr);
    char date[32];
    std::strftime(date,sizeof(date),"%Y%m%d %H%M%S UTC",std::gmtime(&now));
    snprintf(buf,sizeof(buf),"%-20s%-20s%-20s","gnss_receiver","",date);
    fputs(label(buf,"PGM / RUN BY / DATE").c_str(),f);
    //(compulsory, and GPS's: BeiDou's are BDT's 14 s fewer. Without any, the
    //count since 2017, which the receiver assumes too)
    const int leap=store.gps_utc.valid?store.gps_utc.dt_ls:(store.gal_utc.valid?store.gal_utc.dt_ls:(store.bds_utc.valid?store.bds_utc.dt_ls+14:UtcParams().dt_ls));
    snprintf(buf,sizeof(buf),"%6d",leap);
    fputs(label(buf,"LEAP SECONDS").c_str(),f);
    fputs(label("","END OF HEADER").c_str(),f);

    const std::vector<Ephemeris> all=store.all();
    //(an ionosphere's record has its transmit time as its epoch: one not
    //known, as from a RINEX 3 header, is given its system's latest toe)
    auto latest_toe=[&](System sys,SentTime &t)
    {
        if(t.known())return true;
        double best=-1;
        for(const Ephemeris &e:all)
        {
            if((e.sat.system!=sys)||e.sat.qzss()||(e.source=="almanac"))continue;
            const double x=604800.0*e.week+e.toe;
            if(x>best)
            {
                best=x;
                t.week=e.week;
                t.tow=e.toe;
            }
        }
        return best>=0;
    };

    //STO: the time offsets (the epoch is the reference time, in the sending
    //system's time)
    auto sto=[&](const char *source,const char *type,const char *utc_id,int week,double t_ref,const SentTime &sent,double a0,double a1,double a2)
    {
        fprintf(f,"> STO %s\n",source);
        fprintf(f,"    %s %-18s %-18s %-18s\n",cal(week,t_ref).c_str(),type,"",utc_id);
        orbit_line(f,{D19(t_tm(sent,week)),D19(a0),D19(a1),D19(a2)});
    };
    if(store.gps_utc.valid)sto("G   LNAV","GPUT","UTC(USNO)",store.gps_utc.wnt,store.gps_utc.tot,store.gps_utc.sent,store.gps_utc.A0,store.gps_utc.A1,0);
    if(store.gal_utc.valid)sto("E   IFNV","GAUT","UTCGAL",store.gal_utc.wnt+1024,store.gal_utc.tot,store.gal_utc.sent,store.gal_utc.A0,store.gal_utc.A1,0);
    if(store.ggto.valid)sto("E   IFNV","GAGP","",ggto_week(store),store.ggto.t0G,store.ggto.sent,store.ggto.A0G,store.ggto.A1G,0);
    if(store.bds_utc.valid)sto("C   CNVX","BDUT","UTC(NTSC)",store.bds_utc.wnt,store.bds_utc.tot,store.bds_utc.sent,store.bds_utc.A0,store.bds_utc.A1,store.bds_utc.A2);
    //(BGTO: BDT against GPS time and GST, less BDT's 14 s; its week is BDT's)
    if(store.bgto_gps.valid)sto("C   CNVX","BDGP","",store.bgto_gps.wn0+1356,store.bgto_gps.t0,store.bgto_gps.sent,store.bgto_gps.A0,store.bgto_gps.A1,store.bgto_gps.A2);
    if(store.bgto_gal.valid)sto("C   CNVX","BDGA","",store.bgto_gal.wn0+1356,store.bgto_gal.t0,store.bgto_gal.sent,store.bgto_gal.A0,store.bgto_gal.A1,store.bgto_gal.A2);

    //ION: the ionosphere models
    {
        SentTime t=store.gps_iono.sent;
        if(store.gps_iono.valid&&latest_toe(System::GPS,t))
        {
            const IonoParams &io=store.gps_iono;
            fprintf(f,"> ION G   LNAV\n");
            fprintf(f,"    %s%s%s%s\n",cal(t.week,t.tow).c_str(),D19(io.alpha[0]).c_str(),D19(io.alpha[1]).c_str(),D19(io.alpha[2]).c_str());
            orbit_line(f,{D19(io.alpha[3]),D19(io.beta[0]),D19(io.beta[1]),D19(io.beta[2])});
            orbit_line(f,{D19(io.beta[3])});
        }
    }
    {
        SentTime t=store.gal_iono.sent;
        if(store.gal_iono.valid&&latest_toe(System::Galileo,t))
        {
            const NeQuickParams &io=store.gal_iono;
            fprintf(f,"> ION E   IFNV\n");
            fprintf(f,"    %s%s%s%s\n",cal(t.week,t.tow).c_str(),D19(io.ai[0]).c_str(),D19(io.ai[1]).c_str(),D19(io.ai[2]).c_str());
            orbit_line(f,{D19(io.flags)});
        }
    }
    {
        SentTime t=store.bds_iono.sent;
        if(store.bds_iono.valid&&latest_toe(System::BeiDou,t))
        {
            const double *a=store.bds_iono.alpha;
            fprintf(f,"> ION C   CNVX\n");
            fprintf(f,"    %s%s%s%s\n",cal(t.week,t.tow).c_str(),D19(a[0]).c_str(),D19(a[1]).c_str(),D19(a[2]).c_str());
            orbit_line(f,{D19(a[3]),D19(a[4]),D19(a[5]),D19(a[6])});
            orbit_line(f,{D19(a[7]),D19(a[8])});
        }
    }

    //EPH: the ephemerides, each as its message type
    for(const Ephemeris &e:all)
    {
        if(e.source=="almanac")continue;
        int y,mo,d,h,mi;
        double sec;
        calendar_from_gps_time(e.week,e.toc,y,mo,d,h,mi,sec);
        //(toc's week: the week goes with toe, which can be across a week's
        //end from toc)
        int toc_week=e.week;
        if(e.toc-e.toe>302400)toc_week--;
        else if(e.toe-e.toc>302400)toc_week++;
        calendar_from_gps_time(toc_week,e.toc,y,mo,d,h,mi,sec);
        const std::string sv=e.sat.str();
        const bool gal=e.sat.system==System::Galileo;
        const bool bds=e.sat.system==System::BeiDou;
        const bool cnv1=bds&&from_bcnav1(e);
        const char *type=gal?"INAV":(bds?(cnv1?"CNV1":(e.bds_geo()?"D2":"D1")):(e.cnav2?"CNV2":"LNAV"));
        fprintf(f,"> EPH %s %s\n",sv.c_str(),type);
        fprintf(f,"%s %04d %02d %02d %02d %02d %02d%s%s%s\n",sv.c_str(),y,mo,d,h,mi,(int)std::lround(sec),D19(e.af0).c_str(),D19(e.af1).c_str(),D19(e.af2).c_str());
        const double ttm=t_tm(e.sent,toc_week);
        if(cnv1)
        {
            //(B-CNAV1: no week, it's the epoch's; the satellite type from
            //the orbit if it wasn't kept)
            const int sat_type=(e.sat_type>0)?e.sat_type:(e.bds_geo()?1:((e.sqrtA<6000)?3:2));
            const int flags=(((e.health>>3)&1)<<2)|(((e.health>>2)&1)<<1)|(e.aif&1);
            orbit_line(f,{D19(e.adot),D19(e.crs),D19(e.dn),D19(e.m0)});
            orbit_line(f,{D19(e.cuc),D19(e.e),D19(e.cus),D19(e.sqrtA)});
            orbit_line(f,{D19(e.toe),D19(e.cic),D19(e.omg0),D19(e.cis)});
            orbit_line(f,{D19(e.i0),D19(e.crc),D19(e.w),D19(e.odot)});
            orbit_line(f,{D19(e.idot),D19(e.dndot),D19(sat_type),F19(e.t_op)});
            orbit_line(f,{F19(e.sisai_oe),F19(e.sisai_ocb),F19(e.sisai_oc1),F19(e.sisai_oc2)});
            orbit_line(f,{F19(e.isc_b1cd),F19(NAN),D19(std::isfinite(e.tgd_b1cp)?e.tgd_b1cp:e.tgd),D19(e.tgd2)});
            orbit_line(f,{F19(e.sismai),D19(e.health&3),D19(flags),D19(e.iodc)});
            orbit_line(f,{D19(ttm),F19(NAN),F19(NAN),D19(e.iode)});
            continue;
        }
        if(e.cnav2)
        {
            //(GPS's or QZSS's CNAV-2, Table A11: toe is the epoch, t_op where
            //LNAV has toe, and wn_op the whole week of t_op)
            int wn_op=e.wn_op;
            if(wn_op<256)wn_op=e.week-((((e.week-wn_op)%256)+256)%256);
            orbit_line(f,{D19(e.adot),D19(e.crs),D19(e.dn),D19(e.m0)});
            orbit_line(f,{D19(e.cuc),D19(e.e),D19(e.cus),D19(e.sqrtA)});
            orbit_line(f,{F19(e.t_op),D19(e.cic),D19(e.omg0),D19(e.cis)});
            orbit_line(f,{D19(e.i0),D19(e.crc),D19(e.w),D19(e.odot)});
            orbit_line(f,{D19(e.idot),D19(e.dndot),D19(e.ura_ned0),D19(e.ura_ned1)});
            orbit_line(f,{D19(e.ura),D19(e.health),D19(e.tgd),D19(e.ura_ned2)});
            orbit_line(f,{F19(e.isc_l1ca),F19(e.isc_l2c),F19(e.isc_l5i5),F19(e.isc_l5q5)});
            orbit_line(f,{F19(e.isc_l1cd),F19(e.isc_l1cp)});
            orbit_line(f,{D19(ttm),D19(wn_op),D19(e.isf&1)});
            continue;
        }
        orbit_line(f,{D19(e.iode),D19(e.crs),D19(e.dn),D19(e.m0)});
        orbit_line(f,{D19(e.cuc),D19(e.e),D19(e.cus),D19(e.sqrtA)});
        orbit_line(f,{D19(e.toe),D19(e.cic),D19(e.omg0),D19(e.cis)});
        orbit_line(f,{D19(e.i0),D19(e.crc),D19(e.w),D19(e.odot)});
        if(gal)
        {
            //(I/NAV from E1-B, its clock for E5b and E1)
            orbit_line(f,{D19(e.idot),D19(513),D19(e.week)});
            orbit_line(f,{D19(ura_metres(e.sat.system,e.ura)),D19(e.health),D19(e.bgd_e1e5a),D19(e.bgd_e1e5b)});
            orbit_line(f,{D19(ttm)});
        }
        else if(bds)
        {
            //(B1I's D1/D2, as a nav file had it)
            orbit_line(f,{D19(e.idot),F19(NAN),D19(e.week-1356),F19(NAN)});
            orbit_line(f,{D19(ura_metres(e.sat.system,e.ura)),D19(e.health),D19(e.tgd),D19(e.tgd2)});
            orbit_line(f,{D19(ttm),D19(e.iodc)});
        }
        else
        {
            //(GPS's fit interval is the nominal 4 hours; QZSS's field is a flag)
            orbit_line(f,{D19(e.idot),D19(1),D19(e.week),D19(0)});
            orbit_line(f,{D19(ura_metres(e.sat.system,e.ura)),D19(e.health),D19(e.tgd),D19(e.iodc)});
            orbit_line(f,{D19(ttm),D19(e.sat.qzss()?0:4)});
        }
    }
    if(fclose(f)!=0)
    {
        error="can't write "+filename;
        return false;
    }
    return true;
}

RinexObsWriter::~RinexObsWriter()
{
    close();
}

bool RinexObsWriter::open(const std::string &filename,const double approx_xyz[3],double iv,std::string &error)
{
    close();
    f=fopen(filename.c_str(),"w");
    if(!f)
    {
        error="can't write "+filename;
        return false;
    }
    for(int j=0;j<3;j++)xyz[j]=approx_xyz?approx_xyz[j]:0;
    interval=iv;
    header_done=false;
    approx_at=-1;
    return true;
}

void RinexObsWriter::set_approx_position(const double p[3])
{
    for(int j=0;j<3;j++)xyz[j]=p[j];
    if(!f||!header_done||(approx_at<0))return;
    //(the same width, so the rest of the file stays where it is)
    const long end=std::ftell(f);
    if((end<0)||std::fseek(f,approx_at,SEEK_SET))return;
    char buf[128];
    snprintf(buf,sizeof(buf),"%14.4f%14.4f%14.4f",xyz[0],xyz[1],xyz[2]);
    fputs(label(buf,"APPROX POSITION XYZ").c_str(),f);
    std::fseek(f,end,SEEK_SET);
}

void RinexObsWriter::header(int week,double tow)
{
    char buf[128];
    snprintf(buf,sizeof(buf),"%9.2f%11s%-20s%-20s",3.04,"","OBSERVATION DATA","M: MIXED");
    fputs(label(buf,"RINEX VERSION / TYPE").c_str(),f);
    std::time_t now=std::time(nullptr);
    char date[32];
    std::strftime(date,sizeof(date),"%Y%m%d %H%M%S UTC",std::gmtime(&now));
    snprintf(buf,sizeof(buf),"%-20s%-20s%-20s","gnss_receiver","",date);
    fputs(label(buf,"PGM / RUN BY / DATE").c_str(),f);
    fputs(label("GNSS","MARKER NAME").c_str(),f);
    fputs(label("","OBSERVER / AGENCY").c_str(),f);
    snprintf(buf,sizeof(buf),"%-20s%-20s%-20s","1","gnss_receiver","");
    fputs(label(buf,"REC # / TYPE / VERS").c_str(),f);
    snprintf(buf,sizeof(buf),"%-20s%-20s","1","");
    fputs(label(buf,"ANT # / TYPE").c_str(),f);
    snprintf(buf,sizeof(buf),"%14.4f%14.4f%14.4f",xyz[0],xyz[1],xyz[2]);
    approx_at=std::ftell(f);
    fputs(label(buf,"APPROX POSITION XYZ").c_str(),f);
    snprintf(buf,sizeof(buf),"%14.4f%14.4f%14.4f",0.0,0.0,0.0);
    fputs(label(buf,"ANTENNA: DELTA H/E/N").c_str(),f);
    fputs(label(l1c?"G    8 C1C L1C D1C S1C C1L L1L D1L S1L":"G    4 C1C L1C D1C S1C","SYS / # / OBS TYPES").c_str(),f);
    fputs(label("E    4 C1C L1C D1C S1C","SYS / # / OBS TYPES").c_str(),f);
    fputs(label(l1c?"J    8 C1C L1C D1C S1C C1L L1L D1L S1L":"J    4 C1C L1C D1C S1C","SYS / # / OBS TYPES").c_str(),f);
    //(BeiDou B1C's pilot: band 1, attribute P)
    fputs(label("C    4 C1P L1P D1P S1P","SYS / # / OBS TYPES").c_str(),f);
    snprintf(buf,sizeof(buf),"%10.3f",interval);
    fputs(label(buf,"INTERVAL").c_str(),f);
    int y,mo,d,h,mi;
    double s;
    calendar_from_gps_time(week,tow,y,mo,d,h,mi,s);
    snprintf(buf,sizeof(buf),"%6d%6d%6d%6d%6d%13.7f     GPS",y,mo,d,h,mi,s);
    fputs(label(buf,"TIME OF FIRST OBS").c_str(),f);
    fputs(label("     0","RCV CLOCK OFFS APPL").c_str(),f);
    fputs(label("G L1C  0.00000","SYS / PHASE SHIFT").c_str(),f);
    //(L1C's pilot: the receiver puts it a quarter cycle on, to C/A's)
    if(l1c)
    {
        fputs(label("G L1L  0.25000","SYS / PHASE SHIFT").c_str(),f);
        fputs(label("J L1C  0.00000","SYS / PHASE SHIFT").c_str(),f);
        fputs(label("J L1L  0.25000","SYS / PHASE SHIFT").c_str(),f);
    }
    //(Galileo's and BeiDou's pilots: half a cycle on to E1-B's, a quarter
    //to B1C's data, as LINZ's base has them. Until 2 December not done, and 0)
    fputs(label("E L1C  0.50000","SYS / PHASE SHIFT").c_str(),f);
    fputs(label("C L1P  0.25000","SYS / PHASE SHIFT").c_str(),f);
    fputs(label("","END OF HEADER").c_str(),f);
    header_done=true;
}

static std::string obs_field(double v,int lli,int ssi)
{
    char buf[32];
    //(missing, or too many digits for F14.3: a field left blank rather than
    //one that pushes the rest of the line along)
    if(std::isnan(v)||(v>=9999999999.9995)||(v<=-999999999.9995))return std::string(16,' ');
    char l=(lli>0)?(char)('0'+lli):' ';
    char sg=(ssi>0)?(char)('0'+ssi):' ';
    snprintf(buf,sizeof(buf),"%14.3f%c%c",v,l,sg);
    return buf;
}

void RinexObsWriter::write_epoch(int week,double tow,const std::vector<ObsValue> &obs)
{
    if(!f)return;
    if(!header_done)header(week,tow);
    int y,mo,d,h,mi;
    double s;
    calendar_from_gps_time(week,tow,y,mo,d,h,mi,s);
    //(each satellite once, in the order they come: its L1 signal's four
    //fields, then with l1c a GPS or QZSS one's L1C's four, left off when it
    //has none; blank where it has no L1 signal)
    std::vector<SatId> order;
    std::map<SatId,std::pair<const ObsValue*,const ObsValue*>> of;
    for(const ObsValue &o:obs)
    {
        if(o.l1c&&!(l1c&&(o.sat.system==System::GPS)))continue;
        auto it=of.find(o.sat);
        if(it==of.end())
        {
            order.push_back(o.sat);
            it=of.emplace(o.sat,std::make_pair((const ObsValue*)nullptr,(const ObsValue*)nullptr)).first;
        }
        (o.l1c?it->second.second:it->second.first)=&o;
    }
    auto four=[](const ObsValue *o)
    {
        if(!o)return std::string(64,' ');
        //signal strength indicator 1..9 from C/N0
        const int ssi=std::isnan(o->S)?0:std::max(1,std::min(9,(int)(o->S/6)));
        return obs_field(o->C,0,ssi)+obs_field(o->L,o->lli,ssi)+obs_field(o->D,0,0)+obs_field(o->S,0,0);
    };
    fprintf(f,"> %04d %02d %02d %02d %02d%11.7f  0%3d\n",y,mo,d,h,mi,s,(int)order.size());
    for(const SatId &id:order)
    {
        const auto &p=of[id];
        std::string line=id.str()+four(p.first);
        if(p.second)line+=four(p.second);
        fprintf(f,"%s\n",line.c_str());
    }
    fflush(f);
}

void RinexObsWriter::close()
{
    if(f)fclose(f);
    f=nullptr;
}

//---- the daily files

DailyObsWriter::~DailyObsWriter()
{
    close();
}

bool DailyObsWriter::open(const std::string &d,double iv,std::string &error)
{
    close();
    dir=d;
    interval=iv;
    std::error_code ec;
    std::filesystem::create_directories(dir,ec);
    if(ec)
    {
        error="can't make "+dir+": "+ec.message();
        dir.clear();
        return false;
    }
    return true;
}

void DailyObsWriter::close()
{
    if(f)fclose(f);
    f=nullptr;
    path.clear();
    day=-1;
}

//(the day of the year from a calendar date)
static int doy_of(int y,int mo,int d)
{
    static const int ml[12]={31,28,31,30,31,30,31,31,30,31,30,31};
    const bool leap=((y%4==0)&&((y%100!=0)||(y%400==0)));
    int doy=d;
    for(int m=1;m<mo;m++)doy+=ml[m-1]+((m==2)&&leap);
    return doy;
}

std::string DailyObsWriter::header_text(int y,int mo,int dd,int h,int mi,double s,const std::string &mk) const
{
    std::string out;
    char buf[128];
    snprintf(buf,sizeof buf,"%9.2f%11s%-20s%-20s",3.05,"","OBSERVATION DATA","M: MIXED");
    out+=label(buf,"RINEX VERSION / TYPE");
    std::time_t now=std::time(nullptr);
    char date[32];
    std::strftime(date,sizeof date,"%Y%m%d %H%M%S UTC",std::gmtime(&now));
    snprintf(buf,sizeof buf,"%-20s%-20s%-20s","gnss_receiver","",date);
    out+=label(buf,"PGM / RUN BY / DATE");
    //(the long name's fields: SSSS M R CCC; MARKER NUMBER only when the
    //marker's number was given)
    out+=label(mk,"MARKER NAME");
    if(marker_number_given)snprintf(buf,sizeof buf,"%c",marker_number);
    else buf[0]=0;
    out+=label(buf,"MARKER NUMBER");
    out+=label("","OBSERVER / AGENCY");
    snprintf(buf,sizeof buf,"%-20s%-20s%-20s",std::string(1,receiver_number).c_str(),receiver.c_str(),receiver_version.substr(0,20).c_str());
    out+=label(buf,"REC # / TYPE / VERS");
    snprintf(buf,sizeof buf,"%-20s%-20s","0",antenna.empty()?"UNKNOWN":antenna.c_str());
    out+=label(buf,"ANT # / TYPE");
    snprintf(buf,sizeof buf,"%14.4f%14.4f%14.4f",approx[0],approx[1],approx[2]);
    out+=label(buf,"APPROX POSITION XYZ");
    snprintf(buf,sizeof buf,"%14.4f%14.4f%14.4f",ant_delta[0],ant_delta[1],ant_delta[2]);
    out+=label(buf,"ANTENNA: DELTA H/E/N");
    for(auto &kv:types)
    {
        std::string line;
        line+=kv.first;
        snprintf(buf,sizeof buf,"%5d",(int)kv.second.size());
        line+=buf;
        for(size_t k=0;k<kv.second.size();k++)
        {
            if((k>0)&&(k%13==0))
            {
                out+=label(line,"SYS / # / OBS TYPES");
                line="     ";
            }
            line+=" "+kv.second[k];
        }
        out+=label(line,"SYS / # / OBS TYPES");
    }
    snprintf(buf,sizeof buf,"%10.3f",interval);
    out+=label(buf,"INTERVAL");
    snprintf(buf,sizeof buf,"%6d%6d%6d%6d%6d%13.7f     GPS",y,mo,dd,h,mi,s);
    out+=label(buf,"TIME OF FIRST OBS");
    out+=label("","END OF HEADER");
    return out;
}

namespace {

//(a header's lines that must agree for a file to be appended to, each its
//label and its text right-trimmed: all but the run's own (PGM / RUN BY /
//DATE, APPROX POSITION XYZ, TIME OF FIRST OBS, COMMENT) and REC # / TYPE /
//VERS's version. Lines end '\n' or "\r\n" (a Windows text-mode file's).
//Sets end to the byte after END OF HEADER's line; false without one)
bool header_fields(const std::string &text,std::vector<std::pair<std::string,std::string>> &fields,size_t &end)
{
    fields.clear();
    size_t pos=0;
    while(pos<text.size())
    {
        const size_t nl=text.find('\n',pos);
        if(nl==std::string::npos)return false;
        std::string line=text.substr(pos,nl-pos);
        pos=nl+1;
        if(!line.empty()&&(line.back()=='\r'))line.pop_back();
        std::string lab=(line.size()>60)?line.substr(60):std::string();
        while(!lab.empty()&&(lab.back()==' '))lab.pop_back();
        std::string body=line.substr(0,std::min<size_t>(60,line.size()));
        if(lab=="END OF HEADER")
        {
            end=pos;
            return true;
        }
        if((lab=="PGM / RUN BY / DATE")||(lab=="APPROX POSITION XYZ")||(lab=="TIME OF FIRST OBS")||(lab=="COMMENT"))continue;
        if(lab=="REC # / TYPE / VERS")body=body.substr(0,std::min<size_t>(40,body.size()));
        while(!body.empty()&&(body.back()==' '))body.pop_back();
        fields.emplace_back(lab,body);
    }
    return false;
}

bool sat_line(const std::string &line)
{
    if(line.size()<3)return false;
    if((line[0]==0)||!std::strchr("GRESCJI",line[0]))return false;
    return ((line[1]==' ')||std::isdigit((unsigned char)line[1]))&&std::isdigit((unsigned char)line[2]);
}

//(an existing daily file's data from its header's end: the byte after its
//last complete epoch (the header's end when it has none), and that epoch's
//time (GPS seconds; NAN without one). An epoch is complete with its record
//line and as many satellite lines as it says, each ended by a newline;
//whatever follows the last complete one (part of an epoch written when the
//receiver stopped, or a crash's garbage) is what's cut. Nothing before it
//is: an odd epoch in the middle stays as it is)
void last_complete_epoch(const std::string &text,size_t from,size_t &good_end,double &good_t)
{
    good_end=from;
    good_t=NAN;
    size_t pos=from;
    bool ok=false;
    int n=0,seen=0,flag=0;
    double t=NAN;
    while(pos<text.size())
    {
        const size_t nl=text.find('\n',pos);
        if(nl==std::string::npos)break;
        std::string line=text.substr(pos,nl-pos);
        pos=nl+1;
        if(!line.empty()&&(line.back()=='\r'))line.pop_back();
        if(!line.empty()&&(line[0]=='>'))
        {
            int y=0,mo=0,d=0,h=0,mi=0,fl=-1,ns=-1;
            double sec=0;
            ok=(std::sscanf(line.c_str(),"> %d %d %d %d %d %lf %d %d",&y,&mo,&d,&h,&mi,&sec,&fl,&ns)==8)&&
               (y>=1980)&&(mo>=1)&&(mo<=12)&&(d>=1)&&(d<=31)&&(fl>=0)&&(fl<=6)&&(ns>=0);
            if(!ok)continue;
            int week=0;
            double sow=0;
            gps_time_from_calendar(y,mo,d,h,mi,sec,week,sow);
            t=(double)week*604800.0+sow;
            n=ns;
            seen=0;
            flag=fl;
            if(n==0)
            {
                good_end=pos;
                if(flag<=1)good_t=t;
            }
            continue;
        }
        if(!ok)continue;
        //(an event's records (flags 2 to 5) are any lines; an epoch's are
        //satellites')
        if((flag<=1)&&!sat_line(line))
        {
            ok=false;
            continue;
        }
        seen++;
        if(seen==n)
        {
            good_end=pos;
            if(flag<=1)good_t=t;
        }
        else if(seen>n)ok=false;
    }
}

}

void DailyObsWriter::open_day(int week,double tow)
{
    if(f)fclose(f);
    f=nullptr;
    path.clear();
    restart_next=false;
    int y=0,mo=0,dd=0,h=0,mi=0;
    double s=0;
    calendar_from_gps_time(week,tow,y,mo,dd,h,mi,s);
    const int doy=doy_of(y,mo,dd);
    const long long this_day=(long long)week*7+(long long)std::floor(tow/86400.0);
    //(the long name's characters: [A-Z0-9] only, so no file name has one
    //Windows can't take ('?', a space, a quote...). Padded with X)
    auto sane=[](std::string t,size_t n)->std::string
    {
        std::string r;
        for(char c:t)
        {
            const char u=(char)std::toupper((unsigned char)c);
            if(((u>='A')&&(u<='Z'))||((u>='0')&&(u<='9')))r+=u;
        }
        r.resize(n,'X');
        return r;
    };
    const std::string mk=sane(marker,4);
    const std::string cc=sane(country,3);
    const int ivl=(int)std::llround(interval);
    char ivt[16];
    if(ivl<60)snprintf(ivt,sizeof ivt,"%02dS",ivl);
    else snprintf(ivt,sizeof ivt,"%02dM",(ivl+30)/60);
    char name[96];
    snprintf(name,sizeof name,"%s%c%c%s_R_%04d%03d0000_01D_%s_MO.rnx",mk.c_str(),marker_number,receiver_number,cc.c_str(),y,doy,ivt);
    const std::string p=dir+"/"+name;
    const std::string hdr=header_text(y,mo,dd,h,mi,s,mk);
    //---- a file of the day there already (the receiver stopped and started
    //again): appended to when it's this run's kind, else kept under another
    //name. Read in binary, so a Windows text-mode file's "\r\n" counts as the
    //bytes it is. (An empty one has nothing to keep: written afresh)
    std::error_code ec;
    bool append=false;
    const bool there=std::filesystem::exists(p,ec);
    const std::uintmax_t size=there?std::filesystem::file_size(p,ec):0;
    if(there&&(ec||(size>0)))
    {
        std::string text;
        {
            FILE *r=fopen(p.c_str(),"rb");
            if(r)
            {
                std::vector<char> buf(1<<16);
                size_t got;
                while((got=fread(buf.data(),1,buf.size(),r))>0)text.append(buf.data(),got);
                fclose(r);
            }
        }
        std::vector<std::pair<std::string,std::string>> theirs,ours;
        size_t their_end=0,our_end=0;
        std::string why;
        if(text.empty())why="it can't be read";
        else if(!header_fields(text,theirs,their_end))why="its header has no end";
        else
        {
            header_fields(hdr,ours,our_end);
            //(the same receiver under its other type: as this run's)
            if(!receiver_alt.empty())
            {
                char alt[64];
                snprintf(alt,sizeof alt,"%-20s%-20s",std::string(1,receiver_number).c_str(),receiver_alt.c_str());
                std::string a=alt;
                while(!a.empty()&&(a.back()==' '))a.pop_back();
                for(auto &x:theirs)
                    if((x.first=="REC # / TYPE / VERS")&&(x.second==a))
                        for(const auto &y:ours)
                            if(y.first==x.first)x.second=y.second;
            }
            if(theirs!=ours)
            {
                //(the first line that differs, to say)
                size_t k=0;
                while((k<theirs.size())&&(k<ours.size())&&(theirs[k]==ours[k]))k++;
                const std::string lab=(k<ours.size())?ours[k].first:((k<theirs.size())?theirs[k].first:std::string());
                why="its header isn't this run's settings' ("+lab+")";
            }
        }
        size_t good_end=0;
        double good_t=NAN;
        if(why.empty())
        {
            last_complete_epoch(text,their_end,good_end,good_t);
            const double t_new=(double)week*604800.0+tow;
            if(std::isfinite(good_t)&&!(good_t<t_new-1e-3))why="its last epoch isn't before this run's first";
        }
        if(why.empty()&&(good_end<text.size()))
        {
            std::filesystem::resize_file(p,good_end,ec);
            if(ec)why="its incomplete last epoch can't be cut off ("+ec.message()+")";
            else say("daily RINEX: cut "+std::to_string(text.size()-good_end)+" bytes of an incomplete last epoch off "+p);
        }
        if(why.empty())
        {
            //(text mode, as "w" wrote it: on Windows "\r\n" again)
            f=fopen(p.c_str(),"a");
            if(f)
            {
                append=true;
                restart_next=true;
                say("daily RINEX: appending to "+p+" (the same header as this run's; the first epoch flagged 1, a restart)");
            }
            else why="it can't be opened to append to";
        }
        if(!append)
        {
            //(kept: the first free name of name.part1, .part2...)
            std::string kept;
            for(int k=1;k<1000;k++)
            {
                const std::string q=p+".part"+std::to_string(k);
                std::error_code e2;
                if(!std::filesystem::exists(q,e2)&&!e2){kept=q;break;}
            }
            ec.clear();
            if(!kept.empty())std::filesystem::rename(p,kept,ec);
            if(kept.empty()||ec)
            {
                say("daily RINEX: "+p+" is there and "+why+", but it can't be renamed to keep it"+
                    (ec?" ("+ec.message()+")":std::string())+": nothing is written to the day's file this run");
                dead_day=this_day;
                day=this_day;
                return;
            }
            say("daily RINEX: "+p+" is there and "+why+": kept as "+kept+", and a new file started");
        }
    }
    path=p;
    if(!append)
    {
        f=fopen(path.c_str(),"w");
        if(!f)
        {
            path.clear();
            day=-1;
            return;
        }
        fputs(hdr.c_str(),f);
    }
    day=this_day;
    fflush(f);
}

void DailyObsWriter::write(int week,double tow,const std::vector<ObsSignal> &obs,int epoch_flag)
{
    if(dir.empty())return;
    const long long d=(long long)week*7+(long long)std::floor(tow/86400.0);
    if(d==dead_day)return;
    if(!f||(d!=day))open_day(week,tow);
    if(!f)return;
    if(restart_next)epoch_flag=1;
    restart_next=false;
    int y=0,mo=0,dd=0,h=0,mi=0;
    double s=0;
    calendar_from_gps_time(week,tow,y,mo,dd,h,mi,s);
    std::map<SatId,std::map<std::string,const ObsSignal*>> by;
    for(const ObsSignal &o:obs)by[o.sat][o.code]=&o;
    //(by system, then PRN: each satellite's signals in the type list's order.
    //The record's count is the lines written: a satellite of a system with
    //no types has none)
    std::vector<std::string> lines;
    for(char sys:{'G','E','J','C','R'})
    {
        auto t=types.find(sys);
        if(t==types.end())continue;
        for(const auto &kv:by)
        {
            const char sc=kv.first.qzss()?'J':system_letter(kv.first.system);
            if(sc!=sys)continue;
            std::string line=kv.first.str();
            for(const std::string &type:t->second)
            {
                const ObsSignal *o=nullptr;
                if(type.size()>=3)
                {
                    auto it=kv.second.find(type.substr(1,2));
                    if(it!=kv.second.end())o=it->second;
                }
                if(!o)
                {
                    line+=std::string(16,' ');
                    continue;
                }
                const char kind=type[0];
                if(kind=='C')line+=obs_field(o->C,0,0);
                else if(kind=='L')line+=obs_field(o->L,o->lli,0);
                else if(kind=='D')line+=obs_field(o->D,0,0);
                else line+=obs_field(o->S,0,0);
            }
            lines.push_back(line);
        }
    }
    fprintf(f,"> %04d %02d %02d %02d %02d%11.7f  %d%3d\n",y,mo,dd,h,mi,s,epoch_flag?1:0,(int)lines.size());
    for(const std::string &line:lines)fprintf(f,"%s\n",line.c_str());
    fflush(f);
}

}
