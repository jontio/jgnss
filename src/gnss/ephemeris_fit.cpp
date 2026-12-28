#include "ephemeris_fit.h"
#include "satpos.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace gnss {

namespace {
void position(const Ephemeris &e,double t,double p[3])
{
    double cb;
    SatPosOptions opt;
    satellite_position(e,e.week,t,false,opt,p,cb);
}

//the parameters fitted: the D1 form's 15, with the eccentricity and the
//argument of perigee as e cos w and e sin w, and the mean anomaly as the mean
//argument of latitude M0+w. With e itself, w and M0, a near-circular orbit
//(C29's e is 0.0001) has w and M0 all but the same thing and a step can swing
//w round: Gauss-Newton stopped at 0.33 m there (1.4 m at e 2e-5)
const int NP=15;
void parameters(const Ephemeris &e,double x[NP])
{
    const double v[NP]={e.sqrtA,e.e*std::cos(e.w),e.e*std::sin(e.w),e.i0,e.omg0,e.m0+e.w,e.dn,e.odot,e.idot,e.cuc,e.cus,e.crc,e.crs,e.cic,e.cis};
    std::copy(v,v+NP,x);
}
void set_parameters(const double x[NP],Ephemeris &e)
{
    e.sqrtA=x[0];
    e.e=std::hypot(x[1],x[2]);
    e.w=std::atan2(x[2],x[1]);
    e.i0=x[3];
    e.omg0=x[4];
    e.m0=std::remainder(x[5]-e.w,2*M_PI);
    e.dn=x[6];
    e.odot=x[7];
    e.idot=x[8];
    e.cuc=x[9];
    e.cus=x[10];
    e.crc=x[11];
    e.crs=x[12];
    e.cic=x[13];
    e.cis=x[14];
}
}

//d's orbit (its rates 0) fitted to where cnav puts the satellite
static void fit_orbit(const Ephemeris &cnav,Ephemeris &d,double span,double *worst);

Ephemeris bds_as_d1(const Ephemeris &cnav,double span,double *worst)
{
    if(worst)*worst=0;
    if(!from_bcnav1(cnav))return cnav;
    Ephemeris d=cnav;
    if(std::isfinite(d.tgd_b1cp))d.tgd=d.tgd_b1cp;
    d.tgd2=0;
    if(!has_cnav_rates(cnav))return d;
    fit_orbit(cnav,d,span,worst);
    return d;
}

Ephemeris lnav_of_cnav2(const Ephemeris &cnav2,double span,double *worst)
{
    if(worst)*worst=0;
    if(!cnav2.cnav2||(cnav2.sat.system!=System::GPS))return cnav2;
    Ephemeris d=cnav2;
    d.cnav2=false;
    //(CNAV-2 has no IODE: one from its toe, which changes with it)
    d.iode=d.iodc=(double)(((int)std::lround(cnav2.toe/900))%256);
    //(its L1C health bit: LNAV's six all set if it's unhealthy)
    d.health=(cnav2.health!=0)?0x3F:0;
    d.isc_l1cp=d.isc_l1cd=NAN;
    if((cnav2.adot!=0)||(cnav2.dndot!=0))fit_orbit(cnav2,d,span,worst);
    return d;
}

static void fit_orbit(const Ephemeris &cnav,Ephemeris &d,double span,double *worst)
{
    d.adot=0;
    d.dndot=0;
    double x[NP];
    parameters(cnav,x);
    //(each parameter's step for its derivative)
    const double H[NP]={1e-4,1e-9,1e-9,1e-9,1e-9,1e-9,1e-13,1e-13,1e-13,1e-9,1e-9,1e-3,1e-3,1e-9,1e-9};
    std::vector<double> ts;
    for(double dt=-span;dt<=span+1e-9;dt+=120)ts.push_back(cnav.toe+dt);
    const size_t N=ts.size(),M=3*N;
    std::vector<double> target(M),r(M),J(M*NP),p(M),r2(M),p2(M);
    for(size_t k=0;k<N;k++)position(cnav,ts[k],&target[3*k]);
    auto residuals=[&](const double xx[NP],std::vector<double> &out,std::vector<double> &pos)
    {
        Ephemeris e=d;
        set_parameters(xx,e);
        double ss=0;
        for(size_t k=0;k<N;k++)
        {
            position(e,ts[k],&pos[3*k]);
            for(int j=0;j<3;j++)
            {
                out[3*k+j]=target[3*k+j]-pos[3*k+j];
                ss+=out[3*k+j]*out[3*k+j];
            }
        }
        return ss;
    };
    double ss=residuals(x,r,p);
    for(int it=0;it<20;it++)
    {
        for(int c=0;c<NP;c++)
        {
            double xx[NP];
            std::copy(x,x+NP,xx);
            xx[c]+=H[c];
            Ephemeris e=d;
            set_parameters(xx,e);
            for(size_t k=0;k<N;k++)
            {
                double q[3];
                position(e,ts[k],q);
                for(int j=0;j<3;j++)J[(3*k+j)*NP+c]=(q[j]-p[3*k+j])/H[c];
            }
        }
        //(the normal equations, each column scaled to 1)
        double s[NP],A[NP][NP+1];
        for(int c=0;c<NP;c++)
        {
            double n2=0;
            for(size_t i=0;i<M;i++)n2+=J[i*NP+c]*J[i*NP+c];
            s[c]=(n2>0)?1/std::sqrt(n2):1;
        }
        for(int a=0;a<NP;a++)
        {
            for(int c=0;c<NP;c++)
            {
                double v=0;
                for(size_t i=0;i<M;i++)v+=J[i*NP+a]*J[i*NP+c];
                A[a][c]=v*s[a]*s[c]+((a==c)?1e-12:0);
            }
            double v=0;
            for(size_t i=0;i<M;i++)v+=J[i*NP+a]*r[i];
            A[a][NP]=v*s[a];
        }
        for(int col=0;col<NP;col++)
        {
            int piv=col;
            for(int a=col+1;a<NP;a++)if(std::abs(A[a][col])>std::abs(A[piv][col]))piv=a;
            for(int c=0;c<=NP;c++)std::swap(A[col][c],A[piv][c]);
            const double v=A[col][col];
            if(std::abs(v)<1e-30)continue;
            for(int c=0;c<=NP;c++)A[col][c]/=v;
            for(int a=0;a<NP;a++)
            {
                if(a==col)continue;
                const double f=A[a][col];
                if(f!=0)for(int c=0;c<=NP;c++)A[a][c]-=f*A[col][c];
            }
        }
        //(the step, halved while it makes it worse; none that helps, and
        //that's as good as it gets)
        bool better=false;
        double ss2=ss;
        for(double f=1;f>1.0/64;f/=2)
        {
            double xn[NP];
            for(int c=0;c<NP;c++)xn[c]=x[c]+f*A[c][NP]*s[c];
            ss2=residuals(xn,r2,p2);
            if(ss2<ss)
            {
                std::copy(xn,xn+NP,x);
                r.swap(r2);
                p.swap(p2);
                better=true;
                break;
            }
        }
        if(!better)break;
        const bool done=(ss-ss2)<1e-9*ss+1e-10;
        ss=ss2;
        if(done)break;
    }
    set_parameters(x,d);
    if(worst)
    {
        double w=0;
        for(double dt=-span;dt<=span+1e-9;dt+=30)
        {
            double a[3],b[3];
            position(cnav,cnav.toe+dt,a);
            position(d,cnav.toe+dt,b);
            w=std::max(w,std::sqrt((a[0]-b[0])*(a[0]-b[0])+(a[1]-b[1])*(a[1]-b[1])+(a[2]-b[2])*(a[2]-b[2])));
        }
        *worst=w;
    }
}

}
