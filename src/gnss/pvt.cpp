#include "pvt.h"
#include "bdgim.h"
#include "coords.h"
#include "gps_time.h"
#include "klobuchar.h"
#include "satpos.h"
#include "troposphere.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace gnss {

static const double OMEGAE_DOT=7.2921151467e-5;
static const double L1_HZ=1575.42e6;
static const double LAMBDA_L1=SPEED_OF_LIGHT/L1_HZ;
//s: the ionosphere model's rate of change is from it this far apart
static const double IONO_STEP=10;
//the multipath model's weight against a measurement of it (PvtObs::mp_dof)
static const double MP_MODEL_DOF=1;

//(a smooth elevation-only fit a0+a1*sin(el) of the values b at sinel, weighted
//by w: a0, a1 and the weighted mean square of what's left. false if the
//elevations are too alike to fit. Looking into it: the measured ionosphere's
//per-satellite values carry the L1 code's multipath, which follows the sky
//and not the ionosphere; what a smooth elevation profile can't explain is
//mostly that, and ranks the models and shapes the measured)
static bool elev_fit(const std::vector<double> &sinel,const std::vector<double> &b,const std::vector<double> &w,
                     double &a0,double &a1,double &rms)
{
    double S0=0,S1=0,S2=0,T0=0,T1=0;
    for(size_t k=0;k<b.size();k++)
    {
        S0+=w[k];
        S1+=w[k]*sinel[k];
        S2+=w[k]*sinel[k]*sinel[k];
        T0+=w[k]*b[k];
        T1+=w[k]*sinel[k]*b[k];
    }
    const double det=S0*S2-S1*S1;
    if(!(std::abs(det)>1e-12))return false;
    a0=(T0*S2-T1*S1)/det;
    a1=(S0*T1-S1*T0)/det;
    double sr=0,sw=0;
    for(size_t k=0;k<b.size();k++)
    {
        const double r=b[k]-a0-a1*sinel[k];
        sr+=w[k]*r*r;
        sw+=w[k];
    }
    rms=(sw>0)?sr/sw:0;
    return true;
}

//RTKLIB's defaults (from 2004/1/1)
static IonoParams default_klobuchar()
{
    IonoParams p;
    const double a[4]={0.1118e-07,-0.7451e-08,-0.5961e-07,0.1192e-06};
    const double b[4]={0.1167e+06,-0.2294e+06,-0.1311e+06,0.1049e+07};
    for(int k=0;k<4;k++)
    {
        p.alpha[k]=a[k];
        p.beta[k]=b[k];
    }
    p.valid=true;
    return p;
}
const IonoParams DEFAULT_KLOBUCHAR=default_klobuchar();

//solves the m x m system M x = v (Gauss Jordan with pivoting). M is
//replaced by its inverse
static bool solve_sym(int m,double M[6][6],double v[6],double x[6])
{
    double A[6][12];
    for(int i=0;i<m;i++)
    {
        for(int j=0;j<m;j++)
        {
            A[i][j]=M[i][j];
            A[i][m+j]=(i==j)?1:0;
        }
    }
    for(int k=0;k<m;k++)
    {
        int p=k;
        for(int i=k+1;i<m;i++)if(std::abs(A[i][k])>std::abs(A[p][k]))p=i;
        if(std::abs(A[p][k])<1e-12)return false;
        for(int j=0;j<2*m;j++)std::swap(A[k][j],A[p][j]);
        double d=A[k][k];
        for(int j=0;j<2*m;j++)A[k][j]/=d;
        for(int i=0;i<m;i++)if(i!=k)
        {
            double f=A[i][k];
            for(int j=0;j<2*m;j++)A[i][j]-=f*A[k][j];
        }
    }
    for(int i=0;i<m;i++)
    {
        x[i]=0;
        for(int j=0;j<m;j++)
        {
            M[i][j]=A[i][m+j];
            x[i]+=M[i][j]*v[j];
        }
    }
    return true;
}

std::vector<PvtSat> pvt_satellites(const std::vector<PvtObs> &obs,double t_rx,const EphemerisStore &store,const PvtSettings &settings)
{
    const double c=SPEED_OF_LIGHT;
    const SolverSettings &cs=settings.corrections;
    SatPosCalculator calc(store);
    calc.use_clock_correction=cs.use_clock_correction;
    calc.use_relativistic_correction=cs.use_relativistic_correction;
    calc.use_tgd_correction=cs.use_tgd_correction;
    calc.max_age=settings.max_age;
    SatPosOptions opt;
    opt.use_clock_correction=cs.use_clock_correction;
    opt.use_relativistic_correction=cs.use_relativistic_correction;
    opt.use_tgd_correction=cs.use_tgd_correction;

    std::vector<PvtSat> sv;
    for(const PvtObs &o:obs)
    {
        //the week of the transmission (GST weeks are GPS weeks here)
        int week=cs.gps_week;
        if(o.tsv-t_rx>302400)week--;
        else if(t_rx-o.tsv>302400)week++;
        //(SBAS's long term corrections are for the ephemeris the satellite is
        //broadcasting: that one if the store has it, rather than the closest)
        const Ephemeris *sbas_eph=nullptr;
        if(settings.sbas&&(o.sat.system==System::GPS))
        {
            const int iode=settings.sbas->long_term_iode(o.sat.prn,(double)cs.gps_week*604800.0+t_rx);
            if(iode>=0)sbas_eph=store.with_iode(o.sat,iode,week,o.tsv);
        }
        if(sbas_eph?!calc.getpos(*sbas_eph,week,o.tsv,true):!calc.getpos(o.sat,week,o.tsv,true))continue;
        if(calc.ephemeris&&!calc.ephemeris->healthy_e1()&&(calc.ephemeris->source!="almanac"))continue;
        PvtSat s;
        s.sat=o.sat;
        s.gal=o.sat.system==System::Galileo;
        s.bds=o.sat.system==System::BeiDou;
        for(int j=0;j<3;j++)s.S[j]=calc.ECEF[j];
        double dt=t_rx-(o.tsv+system_time_offset(o.sat.system));
        if(dt<-302400)dt+=604800;
        else if(dt>302400)dt-=604800;
        s.rho=c*dt+c*calc.sv_clock_bias;
        //SBAS: the long term corrections to the orbit and clock, and the
        //fast correction, for the ephemeris the satellite is broadcasting
        if(settings.sbas&&(o.sat.system==System::GPS)&&calc.ephemeris)
        {
            double prc,dpos[3],dclk,var;
            const double t=(double)cs.gps_week*604800.0+t_rx;
            if(settings.sbas->satellite(o.sat.prn,(int)std::lround(calc.ephemeris->iode),t,prc,dpos,dclk,var))
            {
                for(int j=0;j<3;j++)
                {
                    s.S[j]+=dpos[j];
                    s.sbas_dpos[j]=dpos[j];
                }
                s.rho+=c*dclk+prc;
                s.sbas_clk=c*dclk+prc;
                s.sbas=true;
                s.sbas_var=var;
            }
        }
        s.tsv=o.tsv;
        s.cn0=o.cn0;
        s.el_mask=o.elevation_mask;
        s.mp_var=o.mp_var;
        s.mp_dof=o.mp_dof;
        s.iono_measured=o.iono_measured;
        s.iono_measured_var=o.iono_measured_var;
        s.code_var=o.code_var;
        s.code_var_slow=o.code_var_slow;
        //velocity and clock drift from either side
        const double h=0.05;
        double p0[3],p1[3],b0,b1;
        satellite_position(*calc.ephemeris,week,o.tsv-h,true,opt,p0,b0);
        satellite_position(*calc.ephemeris,week,o.tsv+h,true,opt,p1,b1);
        for(int j=0;j<3;j++)s.V[j]=(p1[j]-p0[j])/(2*h);
        if(std::isfinite(o.doppler))
        {
            s.rate=-LAMBDA_L1*o.doppler+c*(b1-b0)/(2*h);
            double sd=std::isfinite(o.doppler_sigma)?o.doppler_sigma:0.2;
            s.rate_var=(LAMBDA_L1*sd)*(LAMBDA_L1*sd);
        }
        sv.push_back(s);
    }
    return sv;
}

std::vector<SatId> pvt_sbas_rules(std::vector<PvtSat> &sv,const PvtSettings &settings,double t_rx)
{
    std::vector<SatId> out;
    if(!settings.sbas)return out;
    const double t=(double)settings.corrections.gps_week*604800.0+t_rx;
    auto gps=[](const PvtSat &s){return !s.gal&&!s.bds&&!s.sat.qzss();};
    //(the ones it says not to use)
    for(const PvtSat &s:sv)if(gps(s)&&!s.sbas&&settings.sbas->dont_use(s.sat.prn,t))out.push_back(s.sat);
    sv.erase(std::remove_if(sv.begin(),sv.end(),[&](const PvtSat &s){return gps(s)&&!s.sbas&&settings.sbas->dont_use(s.sat.prn,t);}),sv.end());
    //(the others it doesn't correct, on its network time)
    const double nt=settings.sbas->network_time(t);
    if(std::isfinite(nt))for(PvtSat &s:sv)if(gps(s)&&!s.sbas)
    {
        s.rho+=nt;
        s.sbas_clk=nt;
    }
    return out;
}

void pvt_rotated(const PvtSat &s,const double x[3],bool sagnac,double S[3],double V[3])
{
    for(int j=0;j<3;j++)
    {
        S[j]=s.S[j];
        V[j]=s.V[j];
    }
    if(!sagnac)return;
    double d=std::sqrt((S[0]-x[0])*(S[0]-x[0])+(S[1]-x[1])*(S[1]-x[1])+(S[2]-x[2])*(S[2]-x[2]));
    double g=OMEGAE_DOT*d/SPEED_OF_LIGHT;
    const double cg=std::cos(g),sg=std::sin(g);
    double a=cg*S[0]+sg*S[1],b=-sg*S[0]+cg*S[1];
    S[0]=a;
    S[1]=b;
    a=cg*V[0]+sg*V[1];
    b=-sg*V[0]+cg*V[1];
    V[0]=a;
    V[1]=b;
}

bool predict_satellite(const SatId &sat,double t_rx,const EphemerisStore &store,const PvtSettings &settings,
                       const double pos[3],const double vel[3],double b,double d,double isb,SatPrediction &out,double isb_bds)
{
    const double c=SPEED_OF_LIGHT;
    const bool sagnac=settings.corrections.use_sagnac_correction;
    //the Doppler at t_rx+dt for the receiver moved on by dt, and the
    //transmission time (the measurement models of the filter, backwards)
    auto at=[&](double dt,double &tsv,double &doppler,double &el,double &az)->bool
    {
        double x[3];
        for(int j=0;j<3;j++)x[j]=pos[j]+(std::isfinite(vel[j])?vel[j]:0)*dt;
        const double t=t_rx+dt;
        PvtObs o;
        o.sat=sat;
        const double off=system_time_offset(sat.system);//(BDT is 14 s behind)
        o.tsv=t-0.075-off;
        o.doppler=0;//(so the PvtSat's rate is just the satellite clock's drift)
        for(int it=0;it<3;it++)
        {
            std::vector<PvtSat> sv=pvt_satellites({o},t,store,settings);
            if(sv.empty())return false;
            bool di=false;
            pvt_corrections(sv,x,store,settings,di);
            const PvtSat &s=sv[0];
            double S[3],V[3];
            pvt_rotated(s,x,sagnac,S,V);
            const double e[3]={S[0]-x[0],S[1]-x[1],S[2]-x[2]};
            const double r=std::sqrt(e[0]*e[0]+e[1]*e[1]+e[2]*e[2]);
            //rho (the pseudorange corrected for the satellite clock) =
            //c*(t-tsv)+c*dtsv = r+b(+isb)+iono+tropo
            double span=t-(o.tsv+off);
            if(span<-302400)span+=604800;
            else if(span>302400)span-=604800;
            const double c_dtsv=s.rho-c*span;
            const double rho=r+b+(s.gal?isb:0)+(s.bds?isb_bds:0)+s.iono+s.tropo;
            double ts=t-off-(rho-c_dtsv)/c;
            if(ts<0)ts+=604800;
            else if(ts>=604800)ts-=604800;
            o.tsv=ts;
            if(it==2)
            {
                //rate = -lambda*D + c*(satellite clock drift) = e.(V-v)+d
                double rr=d;
                for(int j=0;j<3;j++)rr+=e[j]/r*(V[j]-(std::isfinite(vel[j])?vel[j]:0));
                doppler=(s.rate-rr)/LAMBDA_L1;
                tsv=ts;
                el=s.el;
                az=s.az;
            }
        }
        return true;
    };
    double tsv,dop,el,az,t1,d1,e1,a1;
    if(!at(0,tsv,dop,el,az)||!at(1,t1,d1,e1,a1))return false;
    out.tsv=tsv;
    out.doppler=dop;
    out.doppler_rate=d1-dop;
    out.el=el;
    out.az=az;
    return true;
}

//day of the year (1..366.x) of a GPS week and time of week
static double day_of_year(int week,double tow)
{
    int Y,M,D,h,m;
    double s;
    calendar_from_gps_time(week,tow,Y,M,D,h,m,s);
    int w0;
    double s0;
    gps_time_from_calendar(Y,1,1,0,0,0,w0,s0);
    return 1+((week-w0)*604800.0+(tow-s0))/86400.0;
}

void pvt_corrections(std::vector<PvtSat> &sv,const double x[3],const EphemerisStore &store,const PvtSettings &settings,bool &default_iono,bool *nequick,double *iono_key,bool *bdgim)
{
    const SolverSettings &cs=settings.corrections;
    double lat,lon,h;
    ecef_to_lla(x[0],x[1],x[2],lat,lon,h);
    const double rx_lla[3]={lat,lon,h};
    //BeiDou's BDGIM, else NeQuick G with Galileo's coefficients, else
    //Klobuchar: one model for every satellite, whichever system it's from.
    //(BDGIM's 9 coefficients are refreshed every 2 hours. Against ESA's
    //global ionosphere maps over 2026-11-26, 60S..60N with the coefficients
    //broadcast then, BDGIM took out 73% of the slant delay, NeQuick G 69%
    //and Klobuchar 63%; around New Zealand 81%, 71% and 75%)
    //(an LC29H's auto: the model its IonoChooser has found agrees best with
    //the measured ionosphere, once it has; before that, this order)
    const bool have_ai=store.gal_iono.valid&&((store.gal_iono.ai[0]!=0)||(store.gal_iono.ai[1]!=0)||(store.gal_iono.ai[2]!=0));
    const int force=((settings.iono_model=="auto")&&settings.chooser)?settings.chooser->best:-1;
    //(research: GNSS_IONO_AUTO_FIRST=neq|klob|bdgim, the model used before
    //the chooser has ranked them)
    int ffirst=force;
    if((ffirst<0)&&(settings.iono_model=="auto")&&settings.chooser)
    {
        const char *ff=getenv("GNSS_IONO_AUTO_FIRST");
        if(ff&&!std::strcmp(ff,"neq")&&have_ai&&settings.nequick)ffirst=1;
        else if(ff&&!std::strcmp(ff,"klob"))ffirst=0;
        else if(ff&&!std::strcmp(ff,"bdgim")&&store.bds_iono.valid)ffirst=2;
    }
    bool bd=false,nq=false;
    if(cs.use_ionospheric_correction)
    {
        if(settings.iono_model=="bdgim")bd=true;
        else if(settings.iono_model=="nequick")nq=settings.nequick;
        else if(settings.iono_model=="auto")
        {
            if(settings.chooser)
            {
                //(research: the chooser's pick, else the old order)
                bd=store.bds_iono.valid&&((ffirst<0)||(ffirst==2));
                nq=!bd&&settings.nequick&&have_ai&&((ffirst<0)||(ffirst==1));
            }
            else if(settings.auto_order==1)
            {
                //(an LC29H's: NeQuick G with real coefficients, then
                //Klobuchar with real ones, then BDGIM under a day old, then
                //Klobuchar's defaults: what the 14 recordings chose. See
                //PvtSettings::auto_order)
                nq=settings.nequick&&have_ai;
                bd=!nq&&!store.gps_iono.valid&&store.bds_iono.valid;
            }
            else
            {
                //(the SDR's: BDGIM once decoded, else NeQuick G, else Klobuchar)
                bd=store.bds_iono.valid;
                nq=!bd&&settings.nequick&&have_ai;
            }
        }
    }
    double ai[3]={0,0,0};
    if(nq&&store.gal_iono.valid)for(int k=0;k<3;k++)ai[k]=store.gal_iono.ai[k];
    //(BDGIM asked for before its coefficients are decoded: the background
    //model alone, Table 7-12's)
    double alpha_bd[9]={0,0,0,0,0,0,0,0,0};
    if(bd&&store.bds_iono.valid)for(int k=0;k<9;k++)alpha_bd[k]=store.bds_iono.alpha[k];
    const IonoParams *iono=nullptr;
    default_iono=false;
    if(cs.use_ionospheric_correction&&!nq&&!bd)
    {
        iono=store.gps_iono.valid?&store.gps_iono:&DEFAULT_KLOBUCHAR;
        default_iono=!store.gps_iono.valid;
    }
    if(nequick)*nequick=nq;
    if(bdgim)*bdgim=bd;
    if(iono_key)
    {
        double key=0;
        if(bd)
        {
            key=2e6;
            for(int k=0;k<9;k++)key+=alpha_bd[k]*std::pow(10.0,k-4);
        }
        else if(nq)key=1e6+ai[0]*1e3+ai[1]*1e5+ai[2]*1e7;
        else if(iono)for(int k=0;k<4;k++)key+=iono->alpha[k]*1e9*(k+1)+iono->beta[k]*1e-4*(k+5);
        //(and starting or stopping SBAS corrections, or another SBAS satellite's)
        if(settings.sbas)key+=1e12*settings.sbas->geo_prn;
        *iono_key=key;
    }
    double doy=NAN;
    for(PvtSat &s:sv)
    {
        double r,S[3],V[3];
        pvt_rotated(s,x,cs.use_sagnac_correction,S,V);
        ecef_to_aer(S[0],S[1],S[2],lat,lon,h,s.az,s.el,r);
        s.iono_rate=0;
        //(the SBAS grid's where it covers the pierce point, and 10 s on for its rate)
        s.sbas_iono=false;
        double sbas_iono_var=0;
        if(settings.sbas&&cs.use_ionospheric_correction)
        {
            const double t=(double)cs.gps_week*604800.0+s.tsv;
            double d,v;
            if(settings.sbas->iono(t,lat,lon,s.az,s.el,d,v))
            {
                s.iono=d;
                s.sbas_iono=true;
                sbas_iono_var=v;
                const double S1[3]={S[0]+V[0]*IONO_STEP,S[1]+V[1]*IONO_STEP,S[2]+V[2]*IONO_STEP};
                double az1,el1,r1,d1,v1;
                ecef_to_aer(S1[0],S1[1],S1[2],lat,lon,h,az1,el1,r1);
                if(settings.sbas->iono(t+IONO_STEP,lat,lon,az1,el1,d1,v1))s.iono_rate=(d1-d)/IONO_STEP;
            }
        }
        if(!s.sbas_iono)
        {
            if(bd)
            {
                //(the time: GPS time's, the transmission's)
                double t=s.tsv+system_time_offset(s.sat.system);
                int wk=cs.gps_week;
                if(t>=604800)
                {
                    t-=604800;
                    wk++;
                }
                const double mjd=mjd_of_gps(wk,t);
                s.iono=bdgim_delay(alpha_bd,mjd,lat,lon,s.el,s.az,L1_HZ);
                const double S1[3]={S[0]+V[0]*IONO_STEP,S[1]+V[1]*IONO_STEP,S[2]+V[2]*IONO_STEP};
                double az1,el1,r1;
                ecef_to_aer(S1[0],S1[1],S1[2],lat,lon,h,az1,el1,r1);
                s.iono_rate=(bdgim_delay(alpha_bd,mjd+IONO_STEP/86400.0,lat,lon,el1,az1,L1_HZ)-s.iono)/IONO_STEP;
            }
            else if(nq)s.iono=settings.nequick->delay(s.sat,ai,cs.gps_week,s.tsv,rx_lla,S,V,&s.iono_rate);
            else if(iono)
            {
                s.iono=klobuchar(lat,lon,s.el,s.az,s.tsv,iono->alpha,iono->beta);
                //and IONO_STEP seconds on, with the satellite moved on
                const double S1[3]={S[0]+V[0]*IONO_STEP,S[1]+V[1]*IONO_STEP,S[2]+V[2]*IONO_STEP};
                double az1,el1,r1;
                ecef_to_aer(S1[0],S1[1],S1[2],lat,lon,h,az1,el1,r1);
                s.iono_rate=(klobuchar(lat,lon,el1,az1,s.tsv+IONO_STEP,iono->alpha,iono->beta)-s.iono)/IONO_STEP;
            }
            else s.iono=0;
        }
        //(looking into it: GNSS_IONO_SKIP_AZ lo,hi: no measured ionosphere for
        //satellites in that azimuth sector (degrees, 0 north, clockwise), to
        //find whether an offset is theirs)
        if(const char *sa=getenv("GNSS_IONO_SKIP_AZ"))
        {
            double lo=0,hi=0;
            if(sscanf(sa,"%lf,%lf",&lo,&hi)==2)
            {
                const double az=std::fmod(s.az+360.0,360.0);
                if((lo<=hi)?((az>=lo)&&(az<hi)):((az>=lo)||(az<hi)))s.iono_measured=NAN;
            }
        }
        //(measured: two bands' difference; its error's their code's, levelled
        //by their carrier phases, and the satellite's and receiver's delays
        //between the bands: a metre or so)
        const bool measured=std::isfinite(s.iono_measured);
        if(measured)
        {
            s.iono_model=s.iono;
            s.iono=s.iono_measured;
            s.iono_rate=0;
            //(looking into it: GNSS_IONO_DBG, each measured satellite's delay
            //against the model's. An offset that's a system's or an azimuth's
            //shows where the measured values are out)
            if(getenv("GNSS_IONO_DBG"))fprintf(stderr,"IONO %.1f %s el %.1f az %.1f meas %.2f model %.2f d %+.2f bd %d nq %d ff %d\n",s.tsv,s.sat.str().c_str(),s.el,s.az,s.iono_measured,s.iono_model,s.iono_measured-s.iono_model,(int)bd,(int)nq,ffirst);
        }
        s.tropo=0;
        if(cs.use_tropospheric_correction)
        {
            if(!std::isfinite(doy))doy=(cs.gps_week>0)?day_of_year(cs.gps_week,s.tsv):182;
            s.tropo=tropo_delay_unb3m(lat,h,doy,s.el);
        }
        //(what every satellite's pseudorange is out by whatever its C/N0:
        //the broadcast orbit and clock, a metre or so, and what's left of the
        //ionosphere after the model, the multipath and the troposphere, more
        //at low elevations. With just the noise (0.3 m), a strong satellite
        //high up had a sigma of 0.7 m, so the filter's 5 sigma gate left out
        //the best Galileo satellites live, for errors of 3 or 4 m every
        //satellite has)
        //  1 m^2 + (0.5 m/sin el)^2: the orbit, clock, ionosphere and troposphere
        //  multipath and noise: (0.62 m/sin el)^2 + the C/N0's, or what's been
        //  measured of it (PvtObs::mp_var) mixed in by how much there was
        double se=std::max(std::sin(s.el*PI/180),0.05);
        double mp=0.39/(se*se);
        if(std::isfinite(s.cn0)&&(s.cn0>0))mp+=0.25*std::pow(10.0,(45-std::min(s.cn0,55.0))/10);
        if(std::isfinite(s.mp_var)&&(s.mp_dof>0))mp=(MP_MODEL_DOF*mp+s.mp_dof*std::max(s.mp_var,0.01))/(MP_MODEL_DOF+s.mp_dof);
        //(SBAS's UDRE and GIVE bound the errors rather than estimate them, a
        //few times over: only a satellite or grid it says is poorly known
        //gets less weight)
        const double oc=(s.sbas&&std::isfinite(s.sbas_var))?std::max(1.0,s.sbas_var/4):1.0;
        const double io=measured?0.25:(s.sbas_iono?std::max(0.21/(se*se),sbas_iono_var/4):0.21/(se*se));
        s.iono_var=io;
        s.noise_var=0.04/(se*se)+mp;
        s.var=oc+io+s.noise_var;
        s.w=settings.weighted?1/s.var:1;
    }
    //(measured ionospheres: the receiver's own delay between its two bands
    //is in every one of a clock's satellites' (GPS's and QZSS's, Galileo's,
    //BeiDou's), which that clock takes where they're all measured but not
    //where some have the model's (GPS's without L5, BeiDou-2's without B2a).
    //So each clock's measured ones less their model's, the median, comes off
    //them: that delay and the model's own level, the same in each, which the
    //clock takes; what's left is what was measured, satellite by satellite.
    //An LC29H's auto (an IonoChooser) then ranks the models against them and
    //blends each measured one with the model by their variances)
    {
        auto clock_of=[](const PvtSat &s){return s.bds?2:(s.gal?1:0);};
        auto median=[](std::vector<double> v){if(v.empty())return 0.0;std::nth_element(v.begin(),v.begin()+v.size()/2,v.end());return v[v.size()/2];};
        auto measured=[](const PvtSat &s){return std::isfinite(s.iono_measured)&&std::isfinite(s.iono_model);};
        //(each clock's median of measured less a model's, the model's per satellite given)
        auto offsets=[&](const std::vector<double> &mod,double off[3])
        {
            std::vector<double> d[3];
            for(size_t i=0;i<sv.size();i++)
                if(measured(sv[i])&&std::isfinite(mod[i]))d[clock_of(sv[i])].push_back(sv[i].iono_measured-mod[i]);
            for(int c=0;c<3;c++)off[c]=median(d[c]);
        };
        std::vector<double> mine(sv.size(),NAN);
        for(size_t i=0;i<sv.size();i++)if(measured(sv[i]))mine[i]=sv[i].iono_model;
        double off[3];
        offsets(mine,off);
        IonoChooser *ch=((settings.iono_model=="auto")&&cs.use_ionospheric_correction)?settings.chooser:nullptr;
        bool auto_fit_applied=false;
        if(ch)
        {
            if(const char *me=getenv("GNSS_IONO_AUTO_MIN_EPOCHS"))ch->min_epochs=std::max(1,atoi(me));
            //(looking into it: GNSS_IONO_AUTO_SWITCH, another model's share
            //of the one in use's mean square to take over; 0.8's the default,
            //smaller is stickier)
            if(const char *sr=getenv("GNSS_IONO_AUTO_SWITCH"))ch->switch_ratio=atof(sr);
            //(the three models' delays at the measured satellites: their mean
            //square from the measured, each clock's median off, weighted by
            //1/(the measurement's variance + 0.2^2))
            std::vector<double> mod[3];
            for(int m=0;m<3;m++)mod[m].assign(sv.size(),NAN);
            const IonoParams *kp=store.gps_iono.valid?&store.gps_iono:&DEFAULT_KLOBUCHAR;
            auto model_val=[&](int m,size_t i)->double
            {
                PvtSat &s=sv[i];
                if(m==0)return klobuchar(lat,lon,s.el,s.az,s.tsv,kp->alpha,kp->beta);
                if(m==1)
                {
                    if(!(have_ai&&settings.nequick))return NAN;
                    double S[3],V[3];
                    pvt_rotated(s,x,cs.use_sagnac_correction,S,V);
                    return settings.nequick->delay(s.sat,store.gal_iono.ai,cs.gps_week,s.tsv,rx_lla,S,V);
                }
                if(m==2)
                {
                    if(!store.bds_iono.valid)return NAN;
                    double t=s.tsv+system_time_offset(s.sat.system);
                    int wk=cs.gps_week;
                    if(t>=604800)
                    {
                        t-=604800;
                        wk++;
                    }
                    return bdgim_delay(store.bds_iono.alpha,mjd_of_gps(wk,t),lat,lon,s.el,s.az,L1_HZ);
                }
                return NAN;
            };
            for(size_t i=0;i<sv.size();i++)
                if(measured(sv[i]))
                    for(int m=0;m<3;m++)mod[m][i]=model_val(m,i);
            //(looking into it: GNSS_IONO_AUTO_RANK_FIT ranks by what a smooth
            //elevation profile can't explain, so sky multipath steers it less)
            const bool rank_fit=getenv("GNSS_IONO_AUTO_RANK_FIT")!=nullptr;
            double e[3]={NAN,NAN,NAN},vw=NAN;
            for(int m=0;m<3;m++)
            {
                double om[3];
                offsets(mod[m],om);
                std::vector<double> sinel,b,w;
                double sw=0,sv2=0;
                for(size_t i=0;i<sv.size();i++)
                {
                    if(!measured(sv[i])||!std::isfinite(mod[m][i]))continue;
                    const double var=std::isfinite(sv[i].iono_measured_var)?sv[i].iono_measured_var:0.25;
                    const double ww=1/(var+0.04);
                    sinel.push_back(std::sin(sv[i].el*M_PI/180.0));
                    b.push_back((sv[i].iono_measured-mod[m][i])-om[clock_of(sv[i])]);
                    w.push_back(ww);
                    sw+=ww;
                    sv2+=ww*var;
                }
                if((int)b.size()<ch->min_sats)continue;
                if(rank_fit)
                {
                    double a0=0,a1=0,rms=0;
                    e[m]=elev_fit(sinel,b,w,a0,a1,rms)?rms:0.0;
                }
                else
                {
                    double sr=0;
                    for(size_t k=0;k<b.size();k++)sr+=w[k]*b[k]*b[k];
                    e[m]=sr/sw;
                }
                vw=sv2/sw;
            }
            ch->update(e,vw,(double)cs.gps_week*604800.0+(sv.empty()?0.0:sv[0].tsv));
            //(looking into it: GNSS_IONO_AUTO_FIT: the model in use plus the
            //elevation-only fit of measured less model, for every satellite,
            //in place of blending each measured one with it)
            if(getenv("GNSS_IONO_AUTO_FIT"))
            {
                const int mu=bd?2:(nq?1:0);
                double om[3];
                offsets(mod[mu],om);
                std::vector<double> sinel,b,w;
                for(size_t i=0;i<sv.size();i++)
                {
                    if(!measured(sv[i])||!std::isfinite(mod[mu][i]))continue;
                    sinel.push_back(std::sin(sv[i].el*M_PI/180.0));
                    b.push_back((sv[i].iono_measured-mod[mu][i])-om[clock_of(sv[i])]);
                    //(each measured satellite alike: equal weights, as the
                    //dual path's fit; the measurement's own variance is
                    //itself what's in question)
                    w.push_back(1.0);
                }
                double a0=0,a1=0,rms=0;
                if((int)b.size()>=ch->min_sats&&elev_fit(sinel,b,w,a0,a1,rms))
                {
                    if(getenv("GNSS_IONO_DBG"))fprintf(stderr,"FITA %.1f n %d mu %d b0 %+.3f b1 %+.3f rms %.3f\n",sv.empty()?0.0:sv[0].tsv,(int)b.size(),mu,a0,a1,rms);
                    //(looking into it: GNSS_IONO_AUTO_FIT_MEAS applies the fit
                    //to the measured satellites only, as --iono dual's does)
                    const bool fit_all=getenv("GNSS_IONO_AUTO_FIT_MEAS")==nullptr;
                    for(size_t i=0;i<sv.size();i++)
                    {
                        if(!fit_all&&!measured(sv[i]))continue;
                        const double mv=model_val(mu,i);
                        if(std::isfinite(mv))sv[i].iono=mv+a0+a1*std::sin(sv[i].el*M_PI/180.0);
                    }
                    auto_fit_applied=true;
                }
            }
        }
        //(the measured ionosphere's per-satellite values replaced by a smooth
        //fit of measured less model over the sky (n=2: with sin el; n=4: and
        //the east and north gradients), to keep the measured level and broad
        //shape but not a satellite's own code multipath: on by default for an
        //LC29H's auto and dual (iono_fit). GNSS_IONO_FIT still picks 2 or 4
        //parameters for research; GNSS_IONO_NOFIT turns it off)
        std::vector<double> fitb(sv.size(),NAN);
        const int nf=settings.iono_fit?2:(getenv("GNSS_IONO_FIT")?std::min(std::max(atoi(getenv("GNSS_IONO_FIT")),1),4):0);
        if(nf>0)
        {
            std::vector<double> A((size_t)nf*(size_t)nf,0.0),y((size_t)nf,0.0);
            int nfit=0;
            for(const PvtSat &s:sv)
            {
                if(!measured(s))continue;
                const double im=s.iono_measured-off[clock_of(s)];
                const double b=im-s.iono_model;
                const double r=s.az*M_PI/180.0,e=s.el*M_PI/180.0;
                const double h[4]={1.0,std::sin(e),std::cos(r)*std::cos(e),std::sin(r)*std::cos(e)};
                for(int a=0;a<nf;a++)
                {
                    y[(size_t)a]+=h[a]*b;
                    for(int c=0;c<nf;c++)A[(size_t)a*(size_t)nf+(size_t)c]+=h[a]*h[c];
                }
                nfit++;
            }
            bool ok=(nfit>=nf+2);
            double co[4]={0,0,0,0};
            for(int i=0;i<nf&&ok;i++)
            {
                int p=i;
                for(int j=i+1;j<nf;j++)if(std::abs(A[(size_t)j*(size_t)nf+(size_t)i])>std::abs(A[(size_t)p*(size_t)nf+(size_t)i]))p=j;
                if(std::abs(A[(size_t)p*(size_t)nf+(size_t)i])<1e-9){ok=false;break;}
                if(p!=i)
                {
                    for(int k=0;k<nf;k++)std::swap(A[(size_t)i*(size_t)nf+(size_t)k],A[(size_t)p*(size_t)nf+(size_t)k]);
                    std::swap(y[(size_t)i],y[(size_t)p]);
                }
                for(int j=i+1;j<nf;j++)
                {
                    const double f=A[(size_t)j*(size_t)nf+(size_t)i]/A[(size_t)i*(size_t)nf+(size_t)i];
                    for(int k=i;k<nf;k++)A[(size_t)j*(size_t)nf+(size_t)k]-=f*A[(size_t)i*(size_t)nf+(size_t)k];
                    y[(size_t)j]-=f*y[(size_t)i];
                }
            }
            if(ok)
            {
                for(int i=nf-1;i>=0;i--)
                {
                    double s2=y[(size_t)i];
                    for(int j=i+1;j<nf;j++)s2-=A[(size_t)i*(size_t)nf+(size_t)j]*co[j];
                    co[i]=s2/A[(size_t)i*(size_t)nf+(size_t)i];
                }
                if(getenv("GNSS_IONO_DBG"))fprintf(stderr,"FITD %.1f nf %d n %d co %+.3f %+.3f %+.3f %+.3f\n",sv.empty()?0.0:sv[0].tsv,nf,nfit,co[0],co[1],co[2],co[3]);
                for(size_t i=0;i<sv.size();i++)
                {
                    const PvtSat &s=sv[i];
                    if(!measured(s))continue;
                    const double r=s.az*M_PI/180.0,e=s.el*M_PI/180.0;
                    const double h[4]={1.0,std::sin(e),std::cos(r)*std::cos(e),std::sin(r)*std::cos(e)};
                    double f2=0;
                    for(int a=0;a<nf;a++)f2+=co[a]*h[a];
                    fitb[i]=f2;
                }
            }
        }
        //(each measured one: blended (auto) or as measured (--iono dual))
        const double pvar=ch?ch->model_var():NAN;
        std::vector<double> mm;
        for(const PvtSat &s:sv)if(measured(s))mm.push_back(std::abs(s.iono_model));
        const double mmed=std::max(median(mm),0.1);
        int n_meas=0,n_mod=0;
        double wsum=0;
        for(size_t si=0;si<sv.size();si++)
        {
            PvtSat &s=sv[si];
            if(!measured(s))
            {
                n_mod++;
                continue;
            }
            //(the fit mode has set every satellite's iono already)
            if(auto_fit_applied)
            {
                n_meas++;
                continue;
            }
            const double im=s.iono_measured-off[clock_of(s)];
            n_meas++;
            if(!ch||!std::isfinite(s.iono_measured_var))
            {
                s.iono=std::isfinite(fitb[si])?s.iono_model+fitb[si]:im;
                wsum+=1;
                continue;
            }
            //(the model's variance here: the ranking's pattern error, larger
            //with the delay (a slant through more of it); before that, 30%
            //of the delay + 0.2 m)
            double vm=std::isfinite(pvar)?pvar*std::pow(std::abs(s.iono_model)/mmed,2):std::pow(0.3*std::abs(s.iono_model)+0.2,2);
            vm=std::min(std::max(vm,0.01),100.0);
            const double vmeas=std::max(s.iono_measured_var,1e-4);
            const double w=vm/(vm+vmeas);
            //(looking into it: GNSS_IONO_FIT, the fit stands for the measured
            //value's shape)
            const double imv=std::isfinite(fitb[si])?s.iono_model+fitb[si]:im;
            s.iono=w*imv+(1-w)*s.iono_model;
            const double iv=vm*vmeas/(vm+vmeas);
            s.var+=iv-s.iono_var;
            s.iono_var=iv;
            s.w=settings.weighted?1/s.var:1;
            wsum+=w;
        }
        if(ch)
        {
            ch->n_measured=n_meas;
            ch->n_model=n_mod;
            ch->weight=(n_meas>0)?wsum/n_meas:NAN;
        }
    }
    //A satellite far weaker than its elevation should make it has its
    //direct signal blocked (a building, a tree): what's tracked is a
    //reflection, or what comes through, and its pseudorange can be metres
    //out (on the 28 November recording C32, 14 dB down, was 7.5 m out for
    //20 s; G23 and G26, 11 and 12 dB down, 4 and 5 m). A system's
    //satellites' C/N0 + 10 dB*(1-sin el) (a patch antenna's fall off to the
    //horizon) is about the same for those in the clear: one more than 6 dB
    //under their median has its multipath and noise variance made that much
    //bigger (14 dB down: 6.3 times). With 3 or more of the system's
    //satellites 15 degrees up to compare with. Off unless asked for
    //(PvtSettings::cn0_deficit): over 5 recordings and every combination of
    //the systems it took the mean error from 2.17 to 2.09 m horizontally and
    //4.86 to 4.62 m in height, but where a weak satellite is just weak (the
    //simulator's G08 at 20 dB-Hz, 160 times) it nearly doubled the error
    //(0.29 to 0.54 m), and C/N0 can't tell them apart. Only from 28 dB-Hz
    //it was neither better nor worse on the recordings (2.20 and 4.90 m)
    if(settings.cn0_deficit)
    {
        auto level=[](const PvtSat &s){return s.cn0+10*(1-std::sin(s.el*PI/180));};
        auto sys_of=[](const PvtSat &s){return s.bds?2:(s.gal?1:0);};
        for(int sys=0;sys<3;sys++)
        {
            std::vector<double> lv;
            for(const PvtSat &s:sv)if((sys_of(s)==sys)&&std::isfinite(s.cn0)&&(s.cn0>0)&&(s.el>=15))lv.push_back(level(s));
            if(lv.size()<3)continue;
            std::sort(lv.begin(),lv.end());
            const size_t m=lv.size()/2;
            const double ref=(lv.size()&1)?lv[m]:0.5*(lv[m-1]+lv[m]);
            for(PvtSat &s:sv)
            {
                if((sys_of(s)!=sys)||!std::isfinite(s.cn0)||!(s.cn0>0))continue;
                const double deficit=ref-level(s);
                if(deficit<=6)continue;
                const double extra=(std::pow(10.0,(deficit-6)/10)-1)*s.noise_var;
                s.noise_var+=extra;
                s.var+=extra;
                s.w=settings.weighted?1/s.var:1;
            }
        }
    }
}

void pvt_known_isbs(const EphemerisStore &store,const PvtSettings &settings,int week,double t_rx,double &isb,double &isb_bds)
{
    const double c=SPEED_OF_LIGHT;
    isb=store.ggto.valid?-c*store.ggto.offset(week,t_rx)+settings.isb_hardware:NAN;
    //(BDT-GPS as broadcast, else by way of GST: BDT-GST and GST-GPS)
    if(store.bgto_gps.valid)isb_bds=-c*store.bgto_gps.offset(week,t_rx)+settings.isb_bds_hardware;
    else if(store.bgto_gal.valid&&store.ggto.valid)isb_bds=-c*(store.bgto_gal.offset(week,t_rx)+store.ggto.offset(week,t_rx))+settings.isb_bds_hardware;
    else isb_bds=settings.isb_bds_fallback;
}

namespace {
//the clock offsets known: Galileo's and BeiDou's from GPS's (pvt_known_isbs, NAN if not)
struct Known
{
    double isb=NAN,isb_bds=NAN;
};
//the unknowns: x,y,z and b, the clock of the base system (GPS's if there
//are GPS satellites, else Galileo's, else BeiDou's); Galileo's clock
//offset from GPS's if there are both with at least 5 satellites (else the
//known one, if there's one); BeiDou's from the base system's if there's
//BeiDou and another system, unless the offset is known and there are too
//few satellites for it to be worth working out: fewer than 2 BeiDou
//satellites, or no satellite to spare
struct Geometry
{
    bool with_isb=false;
    bool with_bds=false;
    double bds_fixed=0;      //m: BeiDou's known clock offset from the base system's, if !with_bds
    int n=0,n_gps=0,n_gal=0,n_bds=0;
    int unknowns() const {return 4+(with_isb?1:0)+(with_bds?1:0);}
    int base() const {return (n_gps>0)?0:((n_gal>0)?1:2);}
};
}

static Geometry geometry_of(const std::vector<PvtSat> &sv,const Known &k)
{
    Geometry g;
    for(const PvtSat &s:sv)if(s.use)
    {
        g.n++;
        (s.bds?g.n_bds:(s.gal?g.n_gal:g.n_gps))++;
    }
    const int ng=g.n-g.n_bds;
    g.with_isb=(g.n_gps>0)&&(g.n_gal>0)&&(ng>=5);
    g.with_bds=(g.n_bds>0)&&(ng>0);
    if(g.with_bds)
    {
        const double rel=(g.base()==0)?k.isb_bds:(k.isb_bds-k.isb);
        if(std::isfinite(rel)&&((g.n_bds<2)||(g.n<4+(g.with_isb?1:0)+2)))
        {
            g.with_bds=false;
            g.bds_fixed=rel;
        }
    }
    return g;
}

//4 satellites of both systems: use the broadcast GST-GPS for the Galileo
//clock offset if there is one, else just the system with most. BeiDou with
//GPS or Galileo: its clock offset is one more unknown, so if they can't all
//be solved for (and BeiDou's isn't known), the bigger of the two groups
static void one_system_if_needed(std::vector<PvtSat> &sv,const Known &k)
{
    Geometry g=geometry_of(sv,k);
    if((g.n_gps>0)&&(g.n_gal>0)&&!g.with_isb&&!std::isfinite(k.isb))
    {
        bool keep_gal=g.n_gal>g.n_gps;
        for(PvtSat &s:sv)if(!s.bds&&(s.gal!=keep_gal))s.use=false;
    }
    g=geometry_of(sv,k);
    if(g.with_bds&&(g.n<g.unknowns()))
    {
        const bool keep_bds=g.n_bds>g.n-g.n_bds;
        for(PvtSat &s:sv)if(s.bds!=keep_bds)s.use=false;
    }
}

//weighted Gauss Newton. x: x,y,z,b,isb (Galileo),isb (BeiDou, from the base
//system). On return every used satellite's res is its residual at x, rms is
//their (unweighted) rms and Q is inv(H'H) (unweighted, for the DOPs; x's
//order, the unknowns not solved for 0)
static bool iterate(std::vector<PvtSat> &sv,bool sagnac,double x[6],double Q[6][6],double &rms,const Known &k)
{
    const Geometry g=geometry_of(sv,k);
    const bool with_isb=g.with_isb;
    //(the unknowns solved for, as indices into x)
    int idx[6],m=0;
    for(int j=0;j<4;j++)idx[m++]=j;
    if(with_isb)idx[m++]=4;
    if(g.with_bds)idx[m++]=5;
    //both systems but too few to solve for the Galileo clock offset: the known one
    const double isb_fixed=(!with_isb&&(g.n_gps>0)&&(g.n_gal>0)&&std::isfinite(k.isb))?k.isb:0;
    if(g.n<m)return false;
    if(!with_isb)x[4]=0;
    if(!g.with_bds)x[5]=0;
    auto row=[&](const PvtSat &s,double h[6],double &res)
    {
        double S[3],V[3];
        pvt_rotated(s,x,sagnac,S,V);
        double dx=S[0]-x[0],dy=S[1]-x[1],dz=S[2]-x[2];
        double r=std::sqrt(dx*dx+dy*dy+dz*dz);
        h[0]=-dx/r;
        h[1]=-dy/r;
        h[2]=-dz/r;
        h[3]=1;
        h[4]=(s.gal&&with_isb)?1.0:0.0;
        h[5]=(s.bds&&g.with_bds)?1.0:0.0;
        double pred=r+x[3]+(s.gal?(with_isb?x[4]:isb_fixed):0)+(s.bds?(g.with_bds?x[5]:g.bds_fixed):0);
        res=(s.rho-s.iono-s.tropo)-pred;
    };
    for(int it=0;it<12;it++)
    {
        double N[6][6]={{0}},v[6]={0};
        for(PvtSat &s:sv)
        {
            if(!s.use)continue;
            double h[6],res;
            row(s,h,res);
            for(int i=0;i<m;i++)
            {
                v[i]+=s.w*h[idx[i]]*res;
                for(int j=0;j<m;j++)N[i][j]+=s.w*h[idx[i]]*h[idx[j]];
            }
        }
        double dxv[6];
        if(!solve_sym(m,N,v,dxv))return false;
        for(int i=0;i<m;i++)x[idx[i]]+=dxv[i];
        if(std::sqrt(dxv[0]*dxv[0]+dxv[1]*dxv[1]+dxv[2]*dxv[2])<1e-4)break;
    }
    //residuals and the unweighted geometry at the solution
    double N[6][6]={{0}},ss=0,dummy_v[6]={0},dummy_x[6];
    for(PvtSat &s:sv)
    {
        if(!s.use)continue;
        double h[6];
        row(s,h,s.res);
        ss+=s.res*s.res;
        for(int i=0;i<m;i++)for(int j=0;j<m;j++)N[i][j]+=h[idx[i]]*h[idx[j]];
    }
    rms=std::sqrt(ss/g.n);
    if(!solve_sym(m,N,dummy_v,dummy_x))return false;
    for(int i=0;i<6;i++)for(int j=0;j<6;j++)Q[i][j]=0;
    for(int i=0;i<m;i++)for(int j=0;j<m;j++)Q[idx[i]][idx[j]]=N[i][j];
    return true;
}

static double worst_residual(const std::vector<PvtSat> &sv)
{
    double w=0;
    for(const PvtSat &s:sv)if(s.use)w=std::max(w,std::abs(s.res));
    return w;
}

//velocity and clock drift from the Dopplers of the satellites used, with the
//position known: rate = e.(V - v) + d
static bool solve_velocity(const std::vector<PvtSat> &sv,const double x[3],bool sagnac,double v[3],double &drift)
{
    double N[6][6]={{0}},b[6]={0};
    int n=0;
    for(const PvtSat &s:sv)
    {
        if(!s.use||!std::isfinite(s.rate))continue;
        double S[3],V[3];
        pvt_rotated(s,x,sagnac,S,V);
        double d[3]={S[0]-x[0],S[1]-x[1],S[2]-x[2]};
        double r=std::sqrt(d[0]*d[0]+d[1]*d[1]+d[2]*d[2]);
        double e[3]={d[0]/r,d[1]/r,d[2]/r};
        double h[4]={-e[0],-e[1],-e[2],1};
        double y=s.rate-(e[0]*V[0]+e[1]*V[1]+e[2]*V[2]);
        double w=1/s.rate_var;
        for(int i=0;i<4;i++)
        {
            b[i]+=w*h[i]*y;
            for(int j=0;j<4;j++)N[i][j]+=w*h[i]*h[j];
        }
        n++;
    }
    if(n<4)return false;
    double sol[6];
    if(!solve_sym(4,N,b,sol))return false;
    for(int j=0;j<3;j++)v[j]=sol[j];
    drift=sol[3];
    return true;
}

PvtResult solve_pvt(const std::vector<PvtObs> &obs,double t_rx,const EphemerisStore &store,const PvtSettings &settings,const double *approx)
{
    const double c=SPEED_OF_LIGHT;
    const SolverSettings &cs=settings.corrections;
    PvtResult out;
    std::vector<PvtSat> sv=pvt_satellites(obs,t_rx,store,settings);
    out.sbas_left_out=pvt_sbas_rules(sv,settings,t_rx);
    //(QZSS's clock offset from GPS's: the known one, taken off)
    bool qzss=false;
    for(PvtSat &s:sv)if(s.sat.qzss())
    {
        s.rho-=settings.qzss_offset;
        qzss=true;
    }
    if(qzss)out.isb_qzss=settings.qzss_offset;
    //the Galileo and BeiDou clock offsets for when there aren't enough
    //satellites to solve for them: mostly -c*(GST-GPS) and -c*(BDT-GPS),
    //which they broadcast, and the receiver's own delays
    Known isb_known;
    pvt_known_isbs(store,settings,cs.gps_week,t_rx,isb_known.isb,isb_known.isb_bds);
    if((int)sv.size()<4)
    {
        out.why="need 4 satellites with ephemerides";
        return out;
    }
    one_system_if_needed(sv,isb_known);
    if(geometry_of(sv,isb_known).n<4)
    {
        out.why="need 4 satellites of one system or 5 of both";
        return out;
    }

    double x[6]={0,0,0,0,0,0};
    if(approx)for(int j=0;j<3;j++)x[j]=approx[j];
    double Q[6][6];
    double rms=0;
    if(!iterate(sv,cs.use_sagnac_correction,x,Q,rms,isb_known))
    {
        out.why="no solution";
        return out;
    }

    //elevations, ionosphere, troposphere, weights and the mask from the
    //first solution
    double lat,lon,h;
    ecef_to_lla(x[0],x[1],x[2],lat,lon,h);
    bool plausible=(h>-5000)&&(h<100000);
    if(plausible)
    {
        pvt_corrections(sv,x,store,settings,out.default_iono,&out.nequick,nullptr,&out.bdgim);
        for(PvtSat &s:sv)if(s.el<(std::isfinite(s.el_mask)?s.el_mask:settings.elevation_mask))s.use=false;
        one_system_if_needed(sv,isb_known);
        if(!iterate(sv,cs.use_sagnac_correction,x,Q,rms,isb_known))
        {
            out.why="no solution after the elevation mask";
            return out;
        }

        //outliers: while a residual is too big and there are at least 2
        //more satellites than unknowns, leave out the satellite that makes
        //the rest fit best
        for(int k=0;(k<settings.max_outliers)&&(settings.outlier_threshold>0);k++)
        {
            if(worst_residual(sv)<=settings.outlier_threshold)break;
            Geometry g=geometry_of(sv,isb_known);
            if(g.n-g.unknowns()<2)break;
            int best=-1;
            double best_worst=0,best_x[6]={},best_Q[6][6]={},best_rms=0;
            for(size_t i=0;i<sv.size();i++)
            {
                if(!sv[i].use)continue;
                std::vector<PvtSat> trial=sv;
                trial[i].use=false;
                one_system_if_needed(trial,isb_known);
                if(geometry_of(trial,isb_known).n<4)continue;
                double tx[6],tQ[6][6],trms;
                for(int j=0;j<6;j++)tx[j]=x[j];
                if(!iterate(trial,cs.use_sagnac_correction,tx,tQ,trms,isb_known))continue;
                double w=worst_residual(trial);
                if((best<0)||(w<best_worst))
                {
                    best=(int)i;
                    best_worst=w;
                    for(int j=0;j<6;j++)best_x[j]=tx[j];
                    for(int a=0;a<6;a++)for(int b=0;b<6;b++)best_Q[a][b]=tQ[a][b];
                    best_rms=trms;
                }
            }
            if(best<0)break;
            sv[best].use=false;
            out.excluded.push_back(sv[best].sat);
            one_system_if_needed(sv,isb_known);
            for(int j=0;j<6;j++)x[j]=best_x[j];
            for(int a=0;a<6;a++)for(int b=0;b<6;b++)Q[a][b]=best_Q[a][b];
            rms=best_rms;
            //the residuals of the satellites left
            iterate(sv,cs.use_sagnac_correction,x,Q,rms,isb_known);
        }
    }

    Geometry g=geometry_of(sv,isb_known);
    Solution &sol=out.sol;
    //(the clock against GPS time: a fix without GPS satellites has
    //Galileo's or BeiDou's clock, less its known offset from GPS's if there
    //is one, which is then also the offset reported for it)
    const int base=g.base();
    double base_off=0;
    if((base==1)&&std::isfinite(isb_known.isb))base_off=isb_known.isb;
    else if((base==2)&&std::isfinite(isb_known.isb_bds))base_off=isb_known.isb_bds;
    for(int j=0;j<3;j++)sol.x[j]=x[j];
    sol.x[3]=x[3]-base_off;
    out.isb=g.with_isb?x[4]:NAN;
    sol.isb=out.isb;
    out.isb_bds=g.with_bds?x[5]+base_off:NAN;
    out.isb_bds_solved=g.with_bds;
    if(!g.with_bds&&(g.n_bds>0))out.isb_bds=(base==2)?base_off:g.bds_fixed+base_off;
    sol.isb_bds=out.isb_bds;
    for(const PvtSat &s:sv)
    {
        if(!s.use)continue;
        sol.sats.push_back(s.sat);
        out.elevation.push_back(s.el);
        out.residual.push_back(s.res);
        (s.bds?out.n_bds:(s.gal?out.n_gal:out.n_gps))++;
        out.sbas_corrected+=s.sbas;
        out.sbas_iono+=s.sbas_iono;
    }
    if(settings.sbas&&(out.sbas_corrected+out.sbas_iono>0))sol.sbas=settings.sbas->geo_prn;
    sol.sbas_sats=out.sbas_corrected;
    sol.n_gps=out.n_gps;
    sol.n_gal=out.n_gal;
    sol.n_bds=out.n_bds;
    out.residual_rms=rms;
    sol.gps_tow=t_rx-sol.x[3]/c;
    if(sol.gps_tow<0)sol.gps_tow+=604800;
    else if(sol.gps_tow>=604800)sol.gps_tow-=604800;
    if(plausible)
    {
        double v[3],d;
        if(solve_velocity(sv,x,cs.use_sagnac_correction,v,d))
        {
            for(int j=0;j<3;j++)sol.vel[j]=v[j];
            sol.clock_drift=d;
        }
    }

    //DOPs: Q is inv(H'H)
    ecef_to_lla(x[0],x[1],x[2],lat,lon,h);
    double la=lat*PI/180,lo=lon*PI/180;
    double R[3][3]={{-std::sin(lo),std::cos(lo),0},
                    {-std::sin(la)*std::cos(lo),-std::sin(la)*std::sin(lo),std::cos(la)},
                    {std::cos(la)*std::cos(lo),std::cos(la)*std::sin(lo),std::sin(la)}};
    double q[3];
    for(int a=0;a<3;a++)
    {
        double v=0;
        for(int i=0;i<3;i++)for(int j=0;j<3;j++)v+=R[a][i]*Q[i][j]*R[a][j];
        q[a]=v;
    }
    sol.hdop=std::sqrt(std::max(q[0]+q[1],0.0));
    sol.vdop=std::sqrt(std::max(q[2],0.0));
    out.ok=plausible;
    if(!plausible)out.why="the solution isn't near the earth's surface";
    return out;
}


void IonoChooser::update(const double e[3],double var_epoch,double t)
{
    const double a=(std::isfinite(t_last)&&(t>t_last))?std::min(1.0,(t-t_last)/tau):1.0;
    t_last=t;
    for(int m=0;m<3;m++)
    {
        if(std::isfinite(e[m]))
        {
            ms[m]=std::isfinite(ms[m])?ms[m]+a*(e[m]-ms[m]):e[m];
            t_seen[m]=t;
        }
        //(a model that's gone (its coefficients let go) for tau: out of it)
        else if(std::isfinite(t_seen[m])&&(t-t_seen[m]>tau))ms[m]=NAN;
    }
    if(std::isfinite(var_epoch))meas_var=std::isfinite(meas_var)?meas_var+a*(var_epoch-meas_var):var_epoch;
    epochs++;
    if(epochs<min_epochs)return;
    int b=-1;
    for(int m=0;m<3;m++)if(std::isfinite(ms[m])&&((b<0)||(ms[m]<ms[b])))b=m;
    if(b<0)return;
    if((best<0)||!std::isfinite(ms[best]))best=b;
    else if((b!=best)&&(ms[b]<switch_ratio*ms[best]))best=b;
}

double IonoChooser::model_var() const
{
    if((best<0)||!std::isfinite(ms[best]))return NAN;
    return std::max(ms[best]-(std::isfinite(meas_var)?meas_var:0.0),0.04);
}

const char *IonoChooser::name(int m)
{
    return (m==0)?"Klobuchar":((m==1)?"NeQuick G":((m==2)?"BDGIM":"none"));
}

}
