#include "nav_filter.h"
#include "coords.h"

#include <algorithm>
#include <cmath>

namespace gnss {

bool NavFilterSettings::dynamics(const std::string &name,NavFilterSettings &s)
{
    if(name=="static")
    {
        s.accel_h=1e-6;
        s.accel_v=1e-6;
    }
    else if(name=="walk")
    {
        s.accel_h=0.5;
        s.accel_v=0.05;
    }
    else if(name=="car")
    {
        s.accel_h=5;
        s.accel_v=0.5;
    }
    else return false;
    return true;
}

//rows: east, north and up unit vectors at an ECEF position
static void enu_axes(const double x[3],double R[3][3])
{
    double lat,lon,h;
    ecef_to_lla(x[0],x[1],x[2],lat,lon,h);
    double la=lat*PI/180,lo=lon*PI/180;
    double r[3][3]={{-std::sin(lo),std::cos(lo),0},
                    {-std::sin(la)*std::cos(lo),-std::sin(la)*std::sin(lo),std::cos(la)},
                    {std::cos(la)*std::cos(lo),std::cos(la)*std::sin(lo),std::sin(la)}};
    for(int i=0;i<3;i++)for(int j=0;j<3;j++)R[i][j]=r[i][j];
}

//inverse of a small symmetric matrix (Gauss Jordan with pivoting)
static bool invert(int m,double M[6][6])
{
    double A[6][12];
    for(int i=0;i<m;i++)for(int j=0;j<m;j++)
    {
        A[i][j]=M[i][j];
        A[i][m+j]=(i==j)?1:0;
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
    for(int i=0;i<m;i++)for(int j=0;j<m;j++)M[i][j]=A[i][m+j];
    return true;
}

PvtResult NavFilter::start(const std::vector<PvtObs> &obs,double t_rx,double t,const EphemerisStore &store,const PvtSettings &ps,const double *approx)
{
    running=false;
    PvtResult pr=solve_pvt(obs,t_rx,store,ps,approx);
    if(!pr.ok)return pr;
    if(started_once)restarts++;
    started_once=true;
    for(int i=0;i<N;i++)
    {
        x[i]=0;
        for(int j=0;j<N;j++)P[i][j]=0;
    }
    for(int j=0;j<3;j++)x[j]=pr.sol.x[j];
    //the Galileo clock offset: from the fix if it had both systems, else
    //-c*(GST-GPS) as broadcast, which is what it mostly is, and the
    //receiver's own delay. BeiDou's likewise (BDT-GPS, B-CNAV1's BGTO)
    double known_isb,known_bds;
    pvt_known_isbs(store,ps,ps.corrections.gps_week,t_rx,known_isb,known_bds);
    const bool ggto=std::isfinite(known_isb);
    const double isb0=std::isfinite(pr.isb)?pr.isb:(ggto?known_isb:0);
    x[8]=isb0;
    //(the fix's clock is GPS's, or another system's less its known offset:
    //the same offset as x[8] or x[9] start with)
    x[6]=pr.sol.x[3];
    const bool vel=std::isfinite(pr.sol.vel[0]);
    for(int j=0;j<3;j++)x[3+j]=vel?pr.sol.vel[j]:0;
    x[7]=vel?pr.sol.clock_drift:0;
    for(int j=0;j<3;j++)
    {
        P[j][j]=25;
        P[3+j][3+j]=vel?0.25:100;
    }
    P[6][6]=25;
    P[7][7]=vel?0.25:4e4;//0.5 ppm is 150 m/s
    P[8][8]=std::isfinite(pr.isb)?4:(ggto?9:100);
    //(BeiDou's clock offset: BDT-GPS, tens of ns, and the receiver's delays.
    //Worked out by the fix, else the one it used)
    x[9]=std::isfinite(pr.isb_bds)?pr.isb_bds:(std::isfinite(known_bds)?known_bds:0);
    P[9][9]=pr.isb_bds_solved?4:(std::isfinite(known_bds)?9:1e4);
    //(QZSS's: the known one, PvtSettings::qzss_offset, which the fix used.
    //Its datum is within 2 m of GPS's (6.67 ns, 95%))
    x[10]=ps.qzss_offset;
    P[10][10]=(ps.qzss_offset!=0)?0.25:4;
    t_last=t;
    bad=0;
    running=true;
    iono_key=NAN;
    return pr;
}

void NavFilter::predict(double dt)
{
    //x+ = F x, P+ = F P F' + Q with F the constant velocity and clock drift model
    for(int j=0;j<3;j++)x[j]+=x[3+j]*dt;
    x[6]+=x[7]*dt;
    double FP[N][N];
    for(int i=0;i<N;i++)for(int j=0;j<N;j++)FP[i][j]=P[i][j];
    for(int j=0;j<N;j++)
    {
        for(int i=0;i<3;i++)FP[i][j]+=dt*P[3+i][j];
        FP[6][j]+=dt*P[7][j];
    }
    for(int i=0;i<N;i++)for(int j=0;j<N;j++)P[i][j]=FP[i][j];
    for(int i=0;i<N;i++)
    {
        for(int j=0;j<3;j++)P[i][j]+=dt*FP[i][3+j];
        P[i][6]+=dt*FP[i][7];
    }
    //white noise acceleration, more horizontal than vertical
    double R[3][3];
    enu_axes(x,R);
    const double q[3]={settings.accel_h,settings.accel_h,settings.accel_v};
    double A[3][3];
    for(int i=0;i<3;i++)for(int j=0;j<3;j++)
    {
        A[i][j]=0;
        for(int k=0;k<3;k++)A[i][j]+=R[k][i]*q[k]*R[k][j];
    }
    const double dt2=dt*dt,dt3=dt2*dt;
    for(int i=0;i<3;i++)for(int j=0;j<3;j++)
    {
        P[i][j]+=A[i][j]*dt3/3;
        P[i][3+j]+=A[i][j]*dt2/2;
        P[3+i][j]+=A[i][j]*dt2/2;
        P[3+i][3+j]+=A[i][j]*dt;
    }
    P[6][6]+=settings.clock_bias_q*dt+settings.clock_drift_q*dt3/3;
    P[6][7]+=settings.clock_drift_q*dt2/2;
    P[7][6]+=settings.clock_drift_q*dt2/2;
    P[7][7]+=settings.clock_drift_q*dt;
    P[8][8]+=settings.isb_q*dt;
    P[9][9]+=settings.isb_q*dt;
    P[10][10]+=settings.isb_q*dt;
}

void NavFilter::clock_moved(double dt)
{
    if(running)x[6]+=SPEED_OF_LIGHT*dt;
}

PvtResult NavFilter::update(const std::vector<PvtObs> &obs,double t_rx,double t,const EphemerisStore &store,const PvtSettings &ps,const double *approx)
{
    const double c=SPEED_OF_LIGHT;
    if(!running)return start(obs,t_rx,t,store,ps,approx);
    const double dt=t-t_last;
    PvtResult out;
    if(dt<=0)
    {
        out.why="no time since the last epoch";
        return out;
    }
    if(dt>settings.max_gap)return start(obs,t_rx,t,store,ps,approx);
    predict(dt);
    t_last=t;

    //the measurements at the predicted state
    const bool sagnac=ps.corrections.use_sagnac_correction;
    std::vector<PvtSat> sv=pvt_satellites(obs,t_rx,store,ps);
    out.sbas_left_out=pvt_sbas_rules(sv,ps,t_rx);
    double key=0;
    pvt_corrections(sv,x,store,ps,out.default_iono,&out.nequick,&key,&out.bdgim);
    bool corr_changed=false;
    for(const PvtSat &s:sv)
    {
        const int st=(s.sbas?1:0)|(s.sbas_iono?2:0);
        auto it=corr_state.find(s.sat);
        if((it!=corr_state.end())&&(it->second!=st))corr_changed=true;
        corr_state[s.sat]=st;
    }
    {
        if((std::isfinite(iono_key)&&(key!=iono_key))||corr_changed)
        {
            for(int i=0;i<N;i++)
            {
                if((i>=3)&&(i<6))continue;
                if(i==7)continue;
                for(int j=0;j<N;j++)if((i!=j)&&!((j>=3)&&(j<6))&&(j!=7))P[i][j]=0;
            }
            for(int j=0;j<3;j++)P[j][j]+=25;
            P[6][6]+=25;
            P[8][8]+=4;
            P[9][9]+=4;
            P[10][10]+=1;
        }
        iono_key=key;
    }
    struct Meas
    {
        double h[N];
        double nu;   //innovation at the predicted state
        double r;    //variance
        size_t sat;  //index into sv
        bool range;
        bool use=true;
    };
    std::vector<Meas> ms;
    for(size_t i=0;i<sv.size();i++)
    {
        const PvtSat &s=sv[i];
        if(s.el<(std::isfinite(s.el_mask)?s.el_mask:ps.elevation_mask))continue;
        double S[3],V[3];
        pvt_rotated(s,x,sagnac,S,V);
        double d[3]={S[0]-x[0],S[1]-x[1],S[2]-x[2]};
        double r=std::sqrt(d[0]*d[0]+d[1]*d[1]+d[2]*d[2]);
        double e[3]={d[0]/r,d[1]/r,d[2]/r};
        Meas m;
        for(double &v:m.h)v=0;
        for(int j=0;j<3;j++)m.h[j]=-e[j];
        m.h[6]=1;
        if(s.gal)m.h[8]=1;
        if(s.bds)m.h[9]=1;
        const bool qz=s.sat.qzss();
        if(qz)m.h[10]=1;
        m.nu=(s.rho-s.iono-s.tropo)-(r+x[6]+(s.gal?x[8]:0)+(s.bds?x[9]:0)+(qz?x[10]:0));
        m.r=s.var;
        m.sat=i;
        m.range=true;
        ms.push_back(m);
        if(std::isfinite(s.rate))
        {
            Meas q;
            for(double &v:q.h)v=0;
            for(int j=0;j<3;j++)q.h[3+j]=-e[j];
            q.h[7]=1;
            double pred=e[0]*(V[0]-x[3])+e[1]*(V[1]-x[4])+e[2]*(V[2]-x[5])+x[7];
            q.nu=s.rate-pred;
            q.r=s.rate_var;
            q.sat=i;
            q.range=false;
            ms.push_back(q);
        }
    }

    //gate each against the predicted covariance
    int range_ok=0,range_bad=0;
    for(Meas &m:ms)
    {
        double S=m.r;
        for(int i=0;i<N;i++)
        {
            if(m.h[i]==0)continue;
            for(int j=0;j<N;j++)if(m.h[j]!=0)S+=m.h[i]*P[i][j]*m.h[j];
        }
        m.use=std::abs(m.nu)<=settings.gate*std::sqrt(S);
        if(m.range)(m.use?range_ok:range_bad)++;
    }
    if((range_ok<4)||(range_bad>range_ok))
    {
        //it doesn't agree with most of them: after a few epochs like that the
        //filter is probably what's wrong
        if(++bad>=settings.bad_epochs)return start(obs,t_rx,t,store,ps,approx);
        out.why="most measurements disagree with the filter";
        return out;
    }
    bad=0;
    //A filter that started from a few satellites with poor geometry can be
    //well out where they don't pin it down, and then leaves out the
    //satellites that come later as outliers because they disagree with it
    //(on the outdoor recording, Galileo alone from its 4 strongest: HDOP 33,
    //107 m out, the others left out). If those left out would make the
    //geometry much better, after a few epochs like that start again from
    //all of them: least squares, whose outlier check finds a satellite
    //that's really wrong. At most every 30 s, so one that is doesn't keep
    //it starting again
    //(the horizontal DOP of the pseudoranges used, or of all of them, with
    //the clocks as the solution's below)
    auto range_hdop=[&](bool all)->double
    {
        bool hg=false,he=false,hc=false;
        int n=0;
        for(const Meas &q:ms)if(q.range&&(all||q.use))
        {
            n++;
            (sv[q.sat].bds?hc:(sv[q.sat].gal?he:hg))=true;
        }
        int idx[6],m=0;
        for(int k=0;k<4;k++)idx[m++]=k;
        if(hg&&he&&(n>=5))idx[m++]=4;
        if(hc&&(hg||he))idx[m++]=5;
        if(n<m)return INFINITY;
        double M[6][6]={{0}};
        for(const Meas &q:ms)
        {
            if(!q.range||!(all||q.use))continue;
            const double h[6]={q.h[0],q.h[1],q.h[2],1,q.h[8],q.h[9]};
            for(int i=0;i<m;i++)for(int j=0;j<m;j++)M[i][j]+=h[idx[i]]*h[idx[j]];
        }
        if(!invert(m,M))return INFINITY;
        double R[3][3];
        enu_axes(x,R);
        double dq=0;
        for(int a=0;a<2;a++)for(int i=0;i<3;i++)for(int j=0;j<3;j++)dq+=R[a][i]*M[i][j]*R[a][j];
        return std::sqrt(std::max(dq,0.0));
    };
    if(range_bad>0)
    {
        const double hu=range_hdop(false),ha=range_hdop(true);
        if((hu>5)&&(ha<0.5*hu)&&(t-last_geometry_start>30))
        {
            if(++poor_geometry>=settings.bad_epochs)
            {
                poor_geometry=0;
                last_geometry_start=t;
                return start(obs,t_rx,t,store,ps,approx);
            }
        }
        else poor_geometry=0;
    }
    else poor_geometry=0;

    //sequential updates, linearised at the predicted state
    double x0[N];
    for(int i=0;i<N;i++)x0[i]=x[i];
    for(const Meas &m:ms)
    {
        if(!m.use)continue;
        double nu=m.nu;
        for(int i=0;i<N;i++)nu-=m.h[i]*(x[i]-x0[i]);
        double PH[N];
        for(int i=0;i<N;i++)
        {
            PH[i]=0;
            for(int j=0;j<N;j++)PH[i]+=P[i][j]*m.h[j];
        }
        double S=m.r;
        for(int i=0;i<N;i++)S+=m.h[i]*PH[i];
        for(int i=0;i<N;i++)x[i]+=PH[i]/S*nu;
        for(int i=0;i<N;i++)for(int j=0;j<N;j++)P[i][j]-=PH[i]*PH[j]/S;
    }
    //(no GPS satellites: the measurements only give the clock of the
    //systems there are, with their offsets from GPS's. The base system's
    //offset (Galileo's, else BeiDou's) is pulled to the known one, the
    //broadcast GST-GPS or BDT-GPS and the receiver's delay, so the time is
    //GPS time: else a BeiDou only filter that started before BGTO was
    //decoded had it wrong by BGTO, 20 ns. With both, BeiDou's against
    //Galileo's is in the measurements, so only Galileo's is pulled: pulling
    //both to their known values would fight the measurements by the
    //receiver's delays not yet learnt, 2 m on the RSP1A)
    {
        bool hg=false,he=false,hc=false;
        for(const Meas &m:ms)if(m.range&&m.use)(sv[m.sat].bds?hc:(sv[m.sat].gal?he:hg))=true;
        if(!hg&&(he||hc))
        {
            double ki,kb;
            pvt_known_isbs(store,ps,ps.corrections.gps_week,t_rx,ki,kb);
            auto pin=[&](int i,double v)
            {
                if(!std::isfinite(v)||(std::abs(v-x[i])<0.5))return;
                const double R=1.0,S=P[i][i]+R;
                double PH[N];
                for(int a=0;a<N;a++)PH[a]=P[a][i];
                const double nu=v-x[i];
                for(int a=0;a<N;a++)x[a]+=PH[a]/S*nu;
                for(int a=0;a<N;a++)for(int b=0;b<N;b++)P[a][b]-=PH[a]*PH[b]/S;
            };
            if(he)pin(8,ki);
            else if(hc)pin(9,kb);
        }
    }
    for(int i=0;i<N;i++)for(int j=0;j<i;j++)P[i][j]=P[j][i]=(P[i][j]+P[j][i])/2;

    //the solution
    Solution &sol=out.sol;
    for(int j=0;j<3;j++)
    {
        sol.x[j]=x[j];
        sol.vel[j]=x[3+j];
    }
    sol.x[3]=x[6];
    sol.clock_drift=x[7];
    double rms=0;
    int nr=0;
    bool g=false,e=false,c_=false,q_=false;
    for(const Meas &m:ms)
    {
        if(!m.range)continue;
        const PvtSat &s=sv[m.sat];
        if(!m.use)
        {
            out.excluded.push_back(s.sat);
            continue;
        }
        double res=m.nu;
        for(int i=0;i<N;i++)res-=m.h[i]*(x[i]-x0[i]);
        q_|=s.sat.qzss();
        sol.sats.push_back(s.sat);
        out.elevation.push_back(s.el);
        out.residual.push_back(res);
        rms+=res*res;
        nr++;
        if(s.bds)
        {
            out.n_bds++;
            c_=true;
            continue;
        }
        (s.gal?out.n_gal:out.n_gps)++;
        (s.gal?e:g)=true;
        out.sbas_corrected+=s.sbas;
        out.sbas_iono+=s.sbas_iono;
    }
    if(ps.sbas&&(out.sbas_corrected+out.sbas_iono>0))sol.sbas=ps.sbas->geo_prn;
    sol.sbas_sats=out.sbas_corrected;
    out.residual_rms=nr?std::sqrt(rms/nr):NAN;
    sol.n_gps=out.n_gps;
    sol.n_gal=out.n_gal;
    sol.n_bds=out.n_bds;
    out.isb=(g&&e)?x[8]:NAN;
    sol.isb=out.isb;
    out.isb_sigma=(g&&e)?std::sqrt(P[8][8]):NAN;
    out.isb_bds_sigma=c_?std::sqrt(P[9][9]):NAN;
    out.isb_qzss_sigma=q_?std::sqrt(P[10][10]):NAN;
    out.isb_bds=c_?x[9]:NAN;
    out.isb_bds_solved=c_&&(g||e);
    sol.isb_bds=out.isb_bds;
    out.isb_qzss=q_?x[10]:NAN;
    sol.gps_tow=t_rx-x[6]/c;
    if(sol.gps_tow<0)sol.gps_tow+=604800;
    else if(sol.gps_tow>=604800)sol.gps_tow-=604800;

    //DOPs from the geometry of the pseudoranges used, and the position's
    //sigmas from the covariance
    {
        int nr_used=0;
        for(const Meas &q:ms)if(q.range&&q.use)nr_used++;
        //(with both systems but fewer than 5 satellites the Galileo clock
        //offset comes from its prior, the broadcast GST-GPS. BeiDou's clock
        //offset is an unknown of its own with another system: its
        //satellites' geometry pays for it. With BeiDou alone its clock is
        //the clock)
        int idx[6],m=0;
        for(int k=0;k<4;k++)idx[m++]=k;
        if(g&&e&&(nr_used>=5))idx[m++]=4;
        if(c_&&(g||e))idx[m++]=5;
        double M[6][6]={{0}};
        for(const Meas &q:ms)
        {
            if(!q.range||!q.use)continue;
            const double h[6]={q.h[0],q.h[1],q.h[2],1,q.h[8],q.h[9]};
            for(int i=0;i<m;i++)for(int j=0;j<m;j++)M[i][j]+=h[idx[i]]*h[idx[j]];
        }
        double R[3][3];
        enu_axes(x,R);
        if(invert(m,M))
        {
            double dq[3];
            for(int a=0;a<3;a++)
            {
                dq[a]=0;
                for(int i=0;i<3;i++)for(int j=0;j<3;j++)dq[a]+=R[a][i]*M[i][j]*R[a][j];
            }
            sol.hdop=std::sqrt(std::max(dq[0]+dq[1],0.0));
            sol.vdop=std::sqrt(std::max(dq[2],0.0));
        }
        double sg[3];
        for(int a=0;a<3;a++)
        {
            double v=0;
            for(int i=0;i<3;i++)for(int j=0;j<3;j++)v+=R[a][i]*P[i][j]*R[a][j];
            sg[a]=std::sqrt(std::max(v,0.0));
        }
        sigma_east=sg[0];
        sigma_north=sg[1];
        sigma_up=sg[2];
        cov_en=0;
        for(int i=0;i<3;i++)for(int j=0;j<3;j++)cov_en+=R[0][i]*P[i][j]*R[1][j];
    }
    out.ok=true;
    return out;
}

}
