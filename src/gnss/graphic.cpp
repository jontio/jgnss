#include "graphic.h"
#include "coords.h"

#include <algorithm>
#include <cmath>

namespace gnss {

static const double LAMBDA=SPEED_OF_LIGHT/1575.42e6;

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

//solve the m x m system A u = b (m <= 5, A symmetric positive), false if singular
static bool solve_small(int m,double A[5][5],double b[5],double u[5])
{
    double M[5][6];
    for(int i=0;i<m;i++)
    {
        for(int j=0;j<m;j++)M[i][j]=A[i][j];
        M[i][m]=b[i];
    }
    for(int k=0;k<m;k++)
    {
        int p=k;
        for(int i=k+1;i<m;i++)if(std::abs(M[i][k])>std::abs(M[p][k]))p=i;
        if(std::abs(M[p][k])<1e-12)return false;
        for(int j=0;j<=m;j++)std::swap(M[k][j],M[p][j]);
        for(int i=0;i<m;i++)if(i!=k)
        {
            const double f=M[i][k]/M[k][k];
            for(int j=k;j<=m;j++)M[i][j]-=f*M[k][j];
        }
    }
    for(int i=0;i<m;i++)u[i]=M[i][m]/M[i][i];
    return true;
}

//inverse of a small symmetric matrix, for the DOPs
static bool invert_small(int m,double M[6][6])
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

void GraphicFilter::reset()
{
    running=false;
    bad=0;
    sats.clear();
    n=0;
    x.clear();
    P.clear();
}

int GraphicFilter::add_states(int k,const double *var)
{
    const int m=n+k;
    std::vector<double> Q((size_t)m*m,0.0);
    for(int i=0;i<n;i++)for(int j=0;j<n;j++)Q[(size_t)i*m+j]=P[(size_t)i*n+j];
    for(int a=0;a<k;a++)Q[(size_t)(n+a)*m+n+a]=var[a];
    P.swap(Q);
    x.resize(m,0.0);
    const int idx=n;
    n=m;
    return idx;
}

void GraphicFilter::remove_states(int idx,int k)
{
    const int m=n-k;
    auto from=[&](int i){return (i<idx)?i:i+k;};
    std::vector<double> Q((size_t)m*m);
    for(int i=0;i<m;i++)for(int j=0;j<m;j++)Q[(size_t)i*m+j]=P[(size_t)from(i)*n+from(j)];
    std::vector<double> y(m);
    for(int i=0;i<m;i++)y[i]=x[from(i)];
    P.swap(Q);
    x.swap(y);
    n=m;
    for(auto &kv:sats)if(kv.second.idx>idx)kv.second.idx-=k;
}

void GraphicFilter::restart_arc(int idx,double value,double var)
{
    x[idx]=value;
    for(int j=0;j<n;j++)
    {
        p(idx,j)=0;
        p(j,idx)=0;
    }
    p(idx,idx)=var;
}

void GraphicFilter::clock_moved(double dt)
{
    if(!running)return;
    //the code's clock moves, the carrier phase's doesn't
    x[6]+=SPEED_OF_LIGHT*dt;
    x[9]-=SPEED_OF_LIGHT*dt;
}

PvtResult GraphicFilter::start(const std::vector<PvtObs> &obs,double t_rx,double t,const EphemerisStore &store,const PvtSettings &ps,const double *approx)
{
    running=false;
    PvtResult pr=solve_pvt(obs,t_rx,store,ps,approx);
    if(!pr.ok)return pr;
    if(started_once)restarts++;
    started_once=true;
    sats.clear();
    n=NC;
    x.assign(n,0.0);
    P.assign((size_t)n*n,0.0);
    for(int j=0;j<3;j++)x[j]=pr.sol.x[j];
    //(the clock offsets: as NavFilter::start)
    double known_isb,known_bds;
    pvt_known_isbs(store,ps,ps.corrections.gps_week,t_rx,known_isb,known_bds);
    const bool ggto=std::isfinite(known_isb);
    const double isb0=std::isfinite(pr.isb)?pr.isb:(ggto?known_isb:0);
    x[8]=isb0;
    x[6]=pr.sol.x[3];
    const bool vel=std::isfinite(pr.sol.vel[0]);
    for(int j=0;j<3;j++)x[3+j]=vel?pr.sol.vel[j]:0;
    x[7]=vel?pr.sol.clock_drift:0;
    for(int j=0;j<3;j++)
    {
        p(j,j)=25;
        p(3+j,3+j)=vel?0.25:100;
    }
    p(6,6)=25;
    p(7,7)=vel?0.25:4e4;
    p(8,8)=std::isfinite(pr.isb)?4:(ggto?9:100);
    //(the carrier's clock offset is pinned: the carriers' constants take
    //what it would be)
    x[9]=0;
    p(9,9)=1e-6;
    x[10]=carrier_rate;
    p(10,10)=2.5e-5;
    x[11]=std::isfinite(pr.isb_bds)?pr.isb_bds:(std::isfinite(known_bds)?known_bds:0);
    p(11,11)=pr.isb_bds_solved?4:(std::isfinite(known_bds)?9:1e4);
    //(QZSS's: as NavFilter::start)
    x[12]=ps.qzss_offset;
    p(12,12)=(ps.qzss_offset!=0)?0.25:4;
    t_last=t;
    t_prev=NAN;
    bad=0;
    running=true;
    //and this epoch's measurements
    want_restart=false;
    PvtResult m=measure(obs,t_rx,t,0,store,ps);
    if(want_restart)
    {
        want_restart=false;
        running=false;
        return pr;
    }
    return m.ok?m:pr;
}

void GraphicFilter::predict(double dt)
{
    for(int j=0;j<3;j++)x[j]+=x[3+j]*dt;
    x[6]+=x[7]*dt;
    x[9]+=x[10]*dt;
    //P = F P F' with F the constant velocity, clock drift and carrier clock rate models
    auto row_add=[&](int i,int k){double *a=&P[(size_t)i*n],*b=&P[(size_t)k*n];for(int j=0;j<n;j++)a[j]+=dt*b[j];};
    auto col_add=[&](int j,int k){for(int i=0;i<n;i++)P[(size_t)i*n+j]+=dt*P[(size_t)i*n+k];};
    for(int i=0;i<3;i++)row_add(i,3+i);
    row_add(6,7);
    row_add(9,10);
    for(int j=0;j<3;j++)col_add(j,3+j);
    col_add(6,7);
    col_add(9,10);
    //white noise acceleration, more horizontal than vertical
    double R[3][3];
    enu_axes(x.data(),R);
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
        p(i,j)+=A[i][j]*dt3/3;
        p(i,3+j)+=A[i][j]*dt2/2;
        p(3+i,j)+=A[i][j]*dt2/2;
        p(3+i,3+j)+=A[i][j]*dt;
    }
    p(6,6)+=settings.clock_bias_q*dt+settings.clock_drift_q*dt3/3;
    p(6,7)+=settings.clock_drift_q*dt2/2;
    p(7,6)+=settings.clock_drift_q*dt2/2;
    p(7,7)+=settings.clock_drift_q*dt;
    p(8,8)+=settings.isb_q*dt;
    p(11,11)+=settings.isb_q*dt;
    p(12,12)+=settings.isb_q*dt;
    p(9,9)+=carrier.carrier_clock_q*dt+carrier.carrier_rate_q*dt3/3;
    p(9,10)+=carrier.carrier_rate_q*dt2/2;
    p(10,9)+=carrier.carrier_rate_q*dt2/2;
    p(10,10)+=carrier.carrier_rate_q*dt;
    for(auto &kv:sats)
    {
        const int i=kv.second.idx;
        p(i,i)+=carrier.ambiguity_q*dt;
        p(i+1,i+1)+=carrier.iono_q*dt;
        //(the multipath: first order Gauss-Markov, its variance kept steady)
        const double f=std::exp(-dt/std::max(carrier.mp_tau,1.0));
        x[i+2]*=f;
        for(int j=0;j<n;j++)
        {
            P[(size_t)(i+2)*n+j]*=f;
            P[(size_t)j*n+i+2]*=f;
        }
        p(i+2,i+2)+=kv.second.mp_var*(1-f*f);
    }
}

PvtResult GraphicFilter::update(const std::vector<PvtObs> &obs,double t_rx,double t,const EphemerisStore &store,const PvtSettings &ps,const double *approx)
{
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
    want_restart=false;
    out=measure(obs,t_rx,t,dt,store,ps);
    if(want_restart)
    {
        want_restart=false;
        return start(obs,t_rx,t,store,ps,approx);
    }
    return out;
}

PvtResult GraphicFilter::measure(const std::vector<PvtObs> &obs,double t_rx,double t,double dt,const EphemerisStore &store,const PvtSettings &ps)
{
    const double c=SPEED_OF_LIGHT;
    PvtResult out;
    const bool sagnac=ps.corrections.use_sagnac_correction;
    if(dt>0)epoch_dt=dt;

    //the satellites, from the raw code
    std::vector<PvtObs> raw=obs;
    for(PvtObs &o:raw)if(std::isfinite(o.tsv_raw))o.tsv=o.tsv_raw;
    std::vector<PvtSat> sv=pvt_satellites(raw,t_rx,store,ps);
    out.sbas_left_out=pvt_sbas_rules(sv,ps,t_rx);
    pvt_corrections(sv,x.data(),store,ps,out.default_iono,&out.nequick,nullptr,&out.bdgim);
    std::map<SatId,const PvtObs*> obs_of;
    for(const PvtObs &o:raw)obs_of[o.sat]=&o;

    //satellites gone for a while lose their states
    for(auto it=sats.begin();it!=sats.end();)
    {
        if(t-it->second.t_seen>carrier.sat_timeout)
        {
            remove_states(it->second.idx,3);
            it=sats.erase(it);
        }
        else ++it;
    }

    struct One
    {
        size_t i;            //into sv
        Sat *s;
        double e[3];         //unit vector to the satellite from the predicted position
        double R;            //range from it
        double Lc=NAN;       //carrier phase (m) with the satellite clock taken out as the code has it, NAN if none
        long long arc=-1;
        double J=0;          //the SBAS corrections' change since the last epoch (m, as the carrier sees them)
        double y=NAN;        //the carrier's change since the last epoch less the range's (m)
        double sig=0.003;    //carrier sigma (m)
        bool checked=false;  //its change agreed with the others'
        int mend=0;          //half cycles it slipped by, mended
        bool reset=false;    //slipped: a new arc
        bool fresh=false;    //its constant is new this epoch
        bool late=false;     //an arc carried on that couldn't be checked: gated after the others
    };
    std::vector<One> ones;
    ones.reserve(sv.size());
    int gross=0;
    for(size_t i=0;i<sv.size();i++)
    {
        const PvtSat &s=sv[i];
        Sat &st=sats[s.sat];
        //(its multipath's variance: as measured from its code minus carrier
        //(PvtSat::mp_var, which has the DLL's noise in it too), else the
        //model's share of noise_var, the rest being the DLL's noise,
        //0.04/sin^2(el))
        {
            const double se=std::max(std::sin(s.el*PI/180),0.05);
            const bool measured=std::isfinite(s.mp_var)&&(s.mp_dof>=1);
            st.mp_var=carrier.mp_states?std::max((measured?s.mp_var:s.noise_var)-0.04/(se*se),0.01):1e-6;
        }
        if(st.idx<0)
        {
            //(a new satellite: its constant isn't known, its ionosphere's
            //error is the model's, its multipath its steady variance)
            const double iv=std::max(s.iono_var,carrier.iono_frac*carrier.iono_frac*s.iono*s.iono);
            const double var[3]={1e4,std::max(iv,0.01),st.mp_var};
            st.idx=add_states(3,var);
            st.arc=-1;
            st.have_last=false;
        }
        st.t_seen=t;
        One o;
        o.i=i;
        o.s=&st;
        double S[3],V[3];
        pvt_rotated(s,x.data(),sagnac,S,V);
        const double d[3]={S[0]-x[0],S[1]-x[1],S[2]-x[2]};
        o.R=std::sqrt(d[0]*d[0]+d[1]*d[1]+d[2]*d[2]);
        for(int j=0;j<3;j++)o.e[j]=d[j]/o.R;
        //(a pseudorange kilometres from the prediction is a wrong time, not
        //an error to weigh: its satellite position is wrong too, so it's
        //left out altogether, carrier phase and all)
        if(std::abs(s.rho-(o.R+x[6]+(s.gal?x[8]:0)+(s.bds?x[11]:0)+(s.sat.qzss()?x[12]:0)+s.iono+x[st.idx+1]+x[st.idx+2]+s.tropo))>carrier.gross)
        {
            gross++;
            continue;
        }
        auto it=obs_of.find(s.sat);
        if((it!=obs_of.end())&&std::isfinite(it->second->carrier)&&(it->second->arc>=0))
        {
            double dtc=t_rx-s.tsv;
            if(dtc<-302400)dtc+=604800;
            else if(dtc>302400)dtc-=604800;
            o.Lc=LAMBDA*it->second->carrier+(s.rho-c*dtc);
            o.arc=it->second->arc;
            //(PLL jitter: 3 mm at 45 dB-Hz, growing as 1/sqrt(C/N0))
            const double cn0=std::isfinite(s.cn0)?std::min(s.cn0,55.0):40;
            o.sig=carrier.carrier_sigma*std::sqrt(std::pow(10.0,(45-cn0)/10));
        }
        if(st.have_last)
        {
            double dp=0;
            for(int j=0;j<3;j++)dp+=o.e[j]*(s.sbas_dpos[j]-st.last_sbas_dpos[j]);
            o.J=(s.sbas_clk-st.last_sbas_clk)-dp;
            //the ionosphere model jumped (new coefficients, SBAS's grid starting
            //or stopping): the satellite's ionosphere carries on
            const double ddt=t-st.last_t;
            const double jump=s.iono-(st.last_I+st.last_I_rate*ddt);
            if(std::abs(jump)>0.01)
            {
                x[st.idx+1]-=jump;
                p(st.idx+1,st.idx+1)+=0.09*jump*jump;
            }
        }
        ones.push_back(o);
    }

    //---- cycle slips: each carrier phase's change since the last epoch less
    //its range's change, with the receiver's movement and clock change fitted
    //to them all
    std::vector<size_t> cand;
    for(size_t k=0;k<ones.size();k++)
    {
        One &o=ones[k];
        const Sat &st=*o.s;
        if(!std::isfinite(o.Lc)||(st.arc<0)||(o.arc!=st.arc))continue;
        if(!(st.have_last&&(st.last_arc==o.arc)))continue;
        const PvtSat &s=sv[o.i];
        if(std::isfinite(t_prev)&&(std::abs(st.last_t-t_prev)<1e-6)&&(t-t_prev<=10))
        {
            const double ddt=t-st.last_t;
            o.y=(o.Lc-st.last_Lc)-o.J-(o.R-st.last_R)-(s.tropo-st.last_T)+0.5*(s.iono_rate+st.last_I_rate)*ddt;
            cand.push_back(k);
        }
        else o.late=true;
    }
    {
        const bool still=settings.accel_h<1e-3;
        const int m=((cand.size()>=6)||!still)?4:1;
        std::vector<char> in(cand.size(),1);
        int nin=(int)cand.size();
        double u[5]={0,0,0,0,0};
        auto model=[&](const One &o){return (m==4)?(-o.e[0]*u[0]-o.e[1]*u[1]-o.e[2]*u[2]+u[3]):u[0];};
        auto thr=[&](const One &o){return std::max(carrier.slip_threshold,5*std::sqrt(2.0)*o.sig);};
        bool ok=false;
        if(nin>=m+1)
        {
            for(;;)
            {
                double A[5][5]={{0}},b[5]={0};
                for(size_t a=0;a<cand.size();a++)
                {
                    if(!in[a])continue;
                    const One &o=ones[cand[a]];
                    const double h[4]={-o.e[0],-o.e[1],-o.e[2],1};
                    const double *hh=(m==4)?h:h+3;
                    const double w=1/(2*o.sig*o.sig);
                    for(int i=0;i<m;i++)
                    {
                        b[i]+=w*hh[i]*o.y;
                        for(int j=0;j<m;j++)A[i][j]+=w*hh[i]*hh[j];
                    }
                }
                if(!solve_small(m,A,b,u))break;
                int worst=-1;
                double wv=1;
                for(size_t a=0;a<cand.size();a++)
                {
                    if(!in[a])continue;
                    const One &o=ones[cand[a]];
                    const double v=std::abs(o.y-model(o))/thr(o);
                    if(v>wv)
                    {
                        wv=v;
                        worst=(int)a;
                    }
                }
                if(worst<0)
                {
                    ok=true;
                    break;
                }
                if(nin-1<m+1)break;//(can't tell which)
                in[worst]=0;
                nin--;
            }
        }
        if(ok)
        {
            //(a slip is mended when the fit has some to spare)
            const bool sure=nin>=m+2;
            for(size_t a=0;a<cand.size();a++)
            {
                One &o=ones[cand[a]];
                if(in[a])
                {
                    o.checked=true;
                    continue;
                }
                const double r=o.y-model(o);
                const long k=std::lround(r/(LAMBDA/2));
                if(sure&&(k!=0)&&(std::abs(r-k*LAMBDA/2)<0.4*thr(o)))
                {
                    o.mend=(int)k;
                    o.checked=true;
                    counts.mended++;
                }
                else
                {
                    o.reset=true;
                    counts.slips++;
                }
            }
        }
        else if(nin>=m+1)
        {
            //they don't agree and it can't be told which slipped: all new arcs
            for(size_t a=0;a<cand.size();a++)
            {
                ones[cand[a]].reset=true;
                counts.slips++;
            }
        }
        else
        {
            //too few to check: gated against the filter once the others are in
            for(size_t a=0;a<cand.size();a++)ones[cand[a]].late=true;
            if(!cand.empty())counts.unchecked++;
        }
    }

    //the carriers' constants: new arcs start from the prediction, slips are mended
    auto carrier_model=[&](const One &o)
    {
        const PvtSat &s=sv[o.i];
        const int i=o.s->idx;
        return o.R+x[6]+x[9]+(s.gal?x[8]:0)+(s.bds?x[11]:0)+(s.sat.qzss()?x[12]:0)-(s.iono+x[i+1])+s.tropo+x[i];
    };
    for(One &o:ones)
    {
        Sat &st=*o.s;
        if(!std::isfinite(o.Lc))
        {
            st.arc=-1;
            continue;
        }
        if((st.arc<0)||(o.arc!=st.arc)||o.reset)
        {
            x[st.idx]=0;
            restart_arc(st.idx,o.Lc-carrier_model(o),1e2);
            st.arc=o.arc;
            st.epochs=0;
            o.fresh=true;
            o.late=false;
            counts.arcs++;
            continue;
        }
        x[st.idx]+=o.J+o.mend*LAMBDA/2;
    }

    //---- the measurements, at the predicted state
    struct Meas
    {
        int nh=0;
        int hi[8];
        double hv[8];
        double nu=0;   //innovation at the predicted state
        double r=1;    //variance
        size_t k=0;    //into ones
        int kind=0;    //0 code, 1 carrier, 2 Doppler
        bool use=true;
        bool late=false;
        void add(int i,double v){hi[nh]=i;hv[nh]=v;nh++;}
    };
    std::vector<Meas> ms;
    const double kc=std::min(1000.0,std::max(1.0,(carrier.mp_states?carrier.mp_code_corr:carrier.code_corr)/epoch_dt));
    const double kc_slow=std::min(1000.0,std::max(1.0,carrier.slow_code_corr/epoch_dt));
    for(size_t k=0;k<ones.size();k++)
    {
        const One &o=ones[k];
        const PvtSat &s=sv[o.i];
        if(s.el<(std::isfinite(s.el_mask)?s.el_mask:ps.elevation_mask))continue;
        const int i=o.s->idx;
        {
            Meas q;
            for(int j=0;j<3;j++)q.add(j,-o.e[j]);
            q.add(6,1);
            if(s.gal)q.add(8,1);
            if(s.bds)q.add(11,1);
            if(s.sat.qzss())q.add(12,1);
            q.add(i+1,1);
            q.add(i+2,1);
            q.nu=s.rho-(o.R+x[6]+(s.gal?x[8]:0)+(s.bds?x[11]:0)+(s.sat.qzss()?x[12]:0)+s.iono+x[i+1]+x[i+2]+s.tropo);
            //(with the multipath a state, the code's noise is what's left: its
            //C/N0's, or what its code minus carrier says if more: over 2 s
            //(PvtSat::code_var), weighted as one look every mp_code_corr s,
            //and what more it moves over 30 s (code_var_slow), as one look
            //every slow_code_corr s. At 0.2 m/sin(el) whatever the C/N0 and
            //the code, as it was, G03 fading in and out with a reflection on
            //the mini PC (36 to 23 dB-Hz, its code minus carrier moving 2.6 m over
            //2 s and 11 m over 30) was believed a hundred times too much, and
            //over the first 27 minutes the GRAPHIC fix was 3.9 m out
            //horizontally (95%) and 3.1 m (sd) in height, where the code
            //filter's 1.2 and 0.7. Now 1.1 and 0.8, and white noise (the
            //simulator's) is weighted as before)
            const double se=std::max(std::sin(s.el*PI/180),0.05);
            double dll=0.04/(se*se);
            if(std::isfinite(s.cn0)&&(s.cn0>0))dll+=0.25*std::pow(10.0,(45-std::min(s.cn0,55.0))/10);
            if(std::isfinite(s.code_var))dll=std::max(dll,s.code_var);
            //(and what comes and goes over half a minute, as one look that long)
            double slow=0;
            if(std::isfinite(s.code_var_slow))slow=std::max(s.code_var_slow-(std::isfinite(s.code_var)?s.code_var:dll),0.0);
            q.r=carrier.mp_states?dll*kc+slow*kc_slow:s.noise_var*kc;
            q.k=k;
            q.kind=0;
            ms.push_back(q);
        }
        if(std::isfinite(o.Lc))
        {
            Meas q;
            for(int j=0;j<3;j++)q.add(j,-o.e[j]);
            q.add(6,1);
            q.add(9,1);
            if(s.gal)q.add(8,1);
            if(s.bds)q.add(11,1);
            if(s.sat.qzss())q.add(12,1);
            q.add(i+1,-1);
            q.add(i,1);
            q.nu=o.Lc-carrier_model(o);
            q.r=o.sig*o.sig;
            q.k=k;
            q.kind=1;
            q.late=o.late;
            ms.push_back(q);
        }
        else if(std::isfinite(s.rate))
        {
            double S[3],V[3];
            pvt_rotated(s,x.data(),sagnac,S,V);
            Meas q;
            for(int j=0;j<3;j++)q.add(3+j,-o.e[j]);
            q.add(7,1);
            const double pred=o.e[0]*(V[0]-x[3])+o.e[1]*(V[1]-x[4])+o.e[2]*(V[2]-x[5])+x[7];
            q.nu=s.rate-pred;
            q.r=s.rate_var;
            q.k=k;
            q.kind=2;
            ms.push_back(q);
        }
    }

    //gate the code and the checked carriers against the predicted covariance
    auto innov_var=[&](const Meas &m)
    {
        double S=m.r;
        for(int a=0;a<m.nh;a++)for(int b=0;b<m.nh;b++)S+=m.hv[a]*P[(size_t)m.hi[a]*n+m.hi[b]]*m.hv[b];
        return S;
    };
    int range_ok=0,range_bad=0;
    for(Meas &m:ms)
    {
        if(m.late)continue;
        const double S=innov_var(m);
        m.use=std::abs(m.nu)<=settings.gate*std::sqrt(S);
        if(m.kind==0)(m.use?range_ok:range_bad)++;
        if((m.kind==1)&&!m.use)
        {
            //(a carrier the filter doesn't believe: a new arc)
            One &o=ones[m.k];
            restart_arc(o.s->idx,x[o.s->idx]+m.nu,1e2);
            o.fresh=true;
            o.s->epochs=0;
            m.nu=0;
            m.use=true;
            counts.gated++;
        }
    }
    range_bad+=gross;
    if((range_ok<4)||(range_bad>range_ok))
    {
        if(++bad>=settings.bad_epochs)want_restart=true;
        out.why="most measurements disagree with the filter";
        return out;
    }
    bad=0;

    //sequential updates, linearised at the predicted state: the code and the
    //checked carriers, then the unchecked ones, gated against the state so far
    std::stable_sort(ms.begin(),ms.end(),[](const Meas &a,const Meas &b){return a.late<b.late;});
    const std::vector<double> x0=x;
    std::vector<double> PH(n);
    for(Meas &m:ms)
    {
        if(!m.use)continue;
        double nu=m.nu;
        for(int a=0;a<m.nh;a++)nu-=m.hv[a]*(x[m.hi[a]]-x0[m.hi[a]]);
        for(int i=0;i<n;i++)
        {
            double v=0;
            for(int a=0;a<m.nh;a++)v+=P[(size_t)i*n+m.hi[a]]*m.hv[a];
            PH[i]=v;
        }
        double S=m.r;
        for(int a=0;a<m.nh;a++)S+=m.hv[a]*PH[m.hi[a]];
        if(!(S>0))continue;
        if(m.late&&(std::abs(nu)>std::max(settings.gate*std::sqrt(S),carrier.slip_threshold)))
        {
            One &o=ones[m.k];
            const double now=x[o.s->idx]+nu;
            restart_arc(o.s->idx,now,1e2);
            o.fresh=true;
            o.s->epochs=0;
            counts.gated++;
            continue;
        }
        for(int i=0;i<n;i++)x[i]+=PH[i]/S*nu;
        for(int i=0;i<n;i++)
        {
            const double f=PH[i]/S;
            double *row=&P[(size_t)i*n];
            for(int j=0;j<n;j++)row[j]-=f*PH[j];
        }
    }
    //(no GPS satellites: the base system's clock offset, Galileo's else
    //BeiDou's, is pulled to the known one so the time is GPS time, as
    //NavFilter::update)
    {
        bool hg=false,he=false,hc=false;
        for(const Meas &m:ms)if((m.kind==0)&&m.use)
        {
            const PvtSat &s=sv[ones[m.k].i];
            (s.bds?hc:(s.gal?he:hg))=true;
        }
        if(!hg&&(he||hc))
        {
            double ki,kb;
            pvt_known_isbs(store,ps,ps.corrections.gps_week,t_rx,ki,kb);
            auto pin=[&](int i,double v)
            {
                if(!std::isfinite(v)||(std::abs(v-x[i])<0.5))return;
                const double R=1.0,S=P[(size_t)i*n+i]+R;
                for(int a=0;a<n;a++)PH[a]=P[(size_t)a*n+i];
                const double nu=v-x[i];
                for(int a=0;a<n;a++)x[a]+=PH[a]/S*nu;
                for(int a=0;a<n;a++)
                {
                    const double f=PH[a]/S;
                    double *row=&P[(size_t)a*n];
                    for(int b=0;b<n;b++)row[b]-=f*PH[b];
                }
            };
            if(he)pin(8,ki);
            else if(hc)pin(11,kb);
        }
    }
    for(int i=0;i<n;i++)
    {
        for(int j=0;j<i;j++)P[(size_t)i*n+j]=P[(size_t)j*n+i]=(P[(size_t)i*n+j]+P[(size_t)j*n+i])/2;
        if(P[(size_t)i*n+i]<1e-12)P[(size_t)i*n+i]=1e-12;
    }

    //remember this epoch for the next one's slip check
    for(One &o:ones)
    {
        Sat &st=*o.s;
        const PvtSat &s=sv[o.i];
        double S[3],V[3];
        pvt_rotated(s,x.data(),sagnac,S,V);
        st.last_R=std::sqrt((S[0]-x[0])*(S[0]-x[0])+(S[1]-x[1])*(S[1]-x[1])+(S[2]-x[2])*(S[2]-x[2]));
        st.last_Lc=o.Lc;
        st.last_arc=std::isfinite(o.Lc)?o.arc:-1;
        st.last_t=t;
        st.last_T=s.tropo;
        st.last_I=s.iono;
        st.last_I_rate=s.iono_rate;
        st.last_sbas_clk=s.sbas_clk;
        for(int j=0;j<3;j++)st.last_sbas_dpos[j]=s.sbas_dpos[j];
        st.have_last=true;
        if(std::isfinite(o.Lc))st.epochs++;
    }
    t_prev=t;

    //the solution
    Solution &sol=out.sol;
    for(int j=0;j<3;j++)
    {
        sol.x[j]=x[j];
        sol.vel[j]=x[3+j];
    }
    sol.x[3]=x[6];
    sol.clock_drift=x[7];
    double rms=0,crms=0;
    int nr=0,nc=0;
    bool g=false,e=false;
    for(const Meas &m:ms)
    {
        const One &o=ones[m.k];
        const PvtSat &s=sv[o.i];
        double res=m.nu;
        for(int a=0;a<m.nh;a++)res-=m.hv[a]*(x[m.hi[a]]-x0[m.hi[a]]);
        if(m.kind==1)
        {
            if(!o.fresh)
            {
                crms+=res*res;
                nc++;
            }
            continue;
        }
        if(m.kind!=0)continue;
        if(!m.use)
        {
            out.excluded.push_back(s.sat);
            continue;
        }
        sol.sats.push_back(s.sat);
        out.elevation.push_back(s.el);
        out.residual.push_back(res);
        rms+=res*res;
        nr++;
        if(s.sat.qzss())out.isb_qzss=x[12];
        if(s.bds)
        {
            out.n_bds++;
            continue;
        }
        (s.gal?out.n_gal:out.n_gps)++;
        (s.gal?e:g)=true;
        out.sbas_corrected+=s.sbas;
        out.sbas_iono+=s.sbas_iono;
    }
    carriers=nc;
    carrier_rms=nc?std::sqrt(crms/nc):NAN;
    if(ps.sbas&&(out.sbas_corrected+out.sbas_iono>0))sol.sbas=ps.sbas->geo_prn;
    sol.sbas_sats=out.sbas_corrected;
    out.residual_rms=nr?std::sqrt(rms/nr):NAN;
    sol.n_gps=out.n_gps;
    sol.n_gal=out.n_gal;
    sol.n_bds=out.n_bds;
    out.isb=(g&&e)?x[8]:NAN;
    sol.isb=out.isb;
    out.isb_sigma=(g&&e)?std::sqrt(p(8,8)):NAN;
    out.isb_bds_sigma=out.n_bds?std::sqrt(p(11,11)):NAN;
    out.isb_qzss_sigma=std::isfinite(out.isb_qzss)?std::sqrt(p(12,12)):NAN;
    out.isb_bds=out.n_bds?x[11]:NAN;
    out.isb_bds_solved=(out.n_bds>0)&&(g||e);
    sol.isb_bds=out.isb_bds;
    sol.gps_tow=t_rx-x[6]/c;
    if(sol.gps_tow<0)sol.gps_tow+=604800;
    else if(sol.gps_tow>=604800)sol.gps_tow-=604800;
    {
        //(as the navigation filter: the Galileo and BeiDou clock offsets as unknowns)
        int idx[6],m=0;
        for(int k=0;k<4;k++)idx[m++]=k;
        if(g&&e&&(nr-out.n_bds>=5))idx[m++]=4;
        if((out.n_bds>0)&&(g||e))idx[m++]=5;
        double M[6][6]={{0}};
        for(const Meas &q:ms)
        {
            if((q.kind!=0)||!q.use)continue;
            const One &o=ones[q.k];
            const double h[6]={-o.e[0],-o.e[1],-o.e[2],1,sv[o.i].gal?1.0:0.0,sv[o.i].bds?1.0:0.0};
            for(int i=0;i<m;i++)for(int j=0;j<m;j++)M[i][j]+=h[idx[i]]*h[idx[j]];
        }
        double R[3][3];
        enu_axes(x.data(),R);
        if(invert_small(m,M))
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
            for(int i=0;i<3;i++)for(int j=0;j<3;j++)v+=R[a][i]*p(i,j)*R[a][j];
            sg[a]=std::sqrt(std::max(v,0.0));
        }
        sigma_east=sg[0];
        sigma_north=sg[1];
        sigma_up=sg[2];
    }
    out.ok=true;
    return out;
}

}
