#include "position_solver.h"
#include "coords.h"
#include "klobuchar.h"
#include "octave_compat.h"
#include "satpos.h"

#include <array>
#include <cmath>
#include <map>
#include <set>

namespace gnss {

//least squares solve of A x = b for an n x 4 A (n>=4) using Householder QR
static bool least_squares4(std::vector<double> A,std::vector<double> b,int n,double x[4])
{
    const int m=4;
    for(int k=0;k<m;k++)
    {
        double norm=0;
        for(int i=k;i<n;i++)norm+=A[i*m+k]*A[i*m+k];
        norm=std::sqrt(norm);
        if(norm==0)return false;
        double alpha=(A[k*m+k]>0)?-norm:norm;
        std::vector<double> v(n,0);
        for(int i=k;i<n;i++)v[i]=A[i*m+k];
        v[k]-=alpha;
        double vv=0;
        for(int i=k;i<n;i++)vv+=v[i]*v[i];
        if(vv==0)continue;
        for(int j=k;j<m;j++)
        {
            double d=0;
            for(int i=k;i<n;i++)d+=v[i]*A[i*m+j];
            d=2*d/vv;
            for(int i=k;i<n;i++)A[i*m+j]-=d*v[i];
        }
        double d=0;
        for(int i=k;i<n;i++)d+=v[i]*b[i];
        d=2*d/vv;
        for(int i=k;i<n;i++)b[i]-=d*v[i];
    }
    for(int k=m-1;k>=0;k--)
    {
        double s=b[k];
        for(int j=k+1;j<m;j++)s-=A[k*m+j]*x[j];
        if(A[k*m+k]==0)return false;
        x[k]=s/A[k*m+k];
    }
    return true;
}

static void ls_solve(const std::vector<std::array<double,3>> &lsS_org,const std::vector<double> &rho_measured,double guessed_sol[4],bool use_sagnac)
{
    const double c=2.99792458e8;
    const double omegae_dot=7.2921151467e-5;// earth's rotation rate (rad/sec)
    const int nsv=(int)lsS_org.size();
    std::vector<std::array<double,3>> lsS=lsS_org;
    std::vector<double> A(nsv*4);
    std::vector<double> delta_rho(nsv);
    for(int k=0;k<10;k++)
    {
        //rotate svs back for earth rotation while svs are transmitting
        if(use_sagnac)
        {
            for(int s=0;s<nsv;s++)
            {
                double dx=lsS_org[s][0]-guessed_sol[0];
                double dy=lsS_org[s][1]-guessed_sol[1];
                double dz=lsS_org[s][2]-guessed_sol[2];
                double propagation_distance_in_meters=std::sqrt(dx*dx+dy*dy+dz*dz);
                double gamma=omegae_dot*propagation_distance_in_meters/c;
                lsS[s][0]=std::cos(gamma)*lsS_org[s][0]+std::sin(gamma)*lsS_org[s][1];
                lsS[s][1]=-std::sin(gamma)*lsS_org[s][0]+std::cos(gamma)*lsS_org[s][1];
                lsS[s][2]=lsS_org[s][2];
            }
        }

        //create A and expected rho
        for(int s=0;s<nsv;s++)
        {
            double dx=lsS[s][0]-guessed_sol[0];
            double dy=lsS[s][1]-guessed_sol[1];
            double dz=lsS[s][2]-guessed_sol[2];
            double r=std::sqrt(dx*dx+dy*dy+dz*dz);
            A[s*4+0]=dx/r;
            A[s*4+1]=dy/r;
            A[s*4+2]=dz/r;
            A[s*4+3]=-1;
            double rho_expected=r+guessed_sol[3];
            delta_rho[s]=rho_expected-rho_measured[s];
        }

        //this is least squares. solve for delta_x --> A*delta_x=delta_rho
        double delta_x[4];
        if(!least_squares4(A,delta_rho,nsv,delta_x))return;

        //update guessed_sol as we just solved for delta_X
        for(int j=0;j<4;j++)guessed_sol[j]+=delta_x[j];
    }
}

//HDOP, VDOP and the receiver's GPS time for a solution
static void dops_and_time(const std::vector<std::array<double,3>> &lsS_org,const std::vector<double> &tsv,const std::vector<double> &clock_bias,const double sol[4],bool use_sagnac,Solution &out)
{
    const double c=2.99792458e8;
    const double omegae_dot=7.2921151467e-5;
    const int n=(int)lsS_org.size();
    double H[64][4];
    if(n>64)return;
    double r0=0;
    for(int s=0;s<n;s++)
    {
        double S[3]={lsS_org[s][0],lsS_org[s][1],lsS_org[s][2]};
        if(use_sagnac)
        {
            double d=std::sqrt(std::pow(S[0]-sol[0],2)+std::pow(S[1]-sol[1],2)+std::pow(S[2]-sol[2],2));
            double g=omegae_dot*d/c;
            double x=std::cos(g)*S[0]+std::sin(g)*S[1];
            double y=-std::sin(g)*S[0]+std::cos(g)*S[1];
            S[0]=x;
            S[1]=y;
        }
        double dx=S[0]-sol[0],dy=S[1]-sol[1],dz=S[2]-sol[2];
        double r=std::sqrt(dx*dx+dy*dy+dz*dz);
        if(s==0)r0=r;
        H[s][0]=-dx/r;
        H[s][1]=-dy/r;
        H[s][2]=-dz/r;
        H[s][3]=1;
    }
    out.gps_tow=tsv[0]-clock_bias[0]+r0/c;

    //Q=inv(H'H) by Gauss Jordan
    double M[4][8];
    for(int i=0;i<4;i++)for(int j=0;j<4;j++)
    {
        double v=0;
        for(int s=0;s<n;s++)v+=H[s][i]*H[s][j];
        M[i][j]=v;
        M[i][4+j]=(i==j)?1:0;
    }
    for(int k=0;k<4;k++)
    {
        int p=k;
        for(int i=k+1;i<4;i++)if(std::abs(M[i][k])>std::abs(M[p][k]))p=i;
        if(std::abs(M[p][k])<1e-12)return;
        for(int j=0;j<8;j++)std::swap(M[k][j],M[p][j]);
        double d=M[k][k];
        for(int j=0;j<8;j++)M[k][j]/=d;
        for(int i=0;i<4;i++)if(i!=k)
        {
            double f=M[i][k];
            for(int j=0;j<8;j++)M[i][j]-=f*M[k][j];
        }
    }
    double lat,lon,h;
    ecef_to_lla(sol[0],sol[1],sol[2],lat,lon,h);
    lat*=PI/180;
    lon*=PI/180;
    double R[3][3]={{-std::sin(lon),std::cos(lon),0},
                    {-std::sin(lat)*std::cos(lon),-std::sin(lat)*std::sin(lon),std::cos(lat)},
                    {std::cos(lat)*std::cos(lon),std::cos(lat)*std::sin(lon),std::sin(lat)}};
    double Qenu[3]={0,0,0};
    for(int a=0;a<3;a++)
    {
        double v=0;
        for(int i=0;i<3;i++)for(int j=0;j<3;j++)v+=R[a][i]*M[i][4+j]*R[a][j];
        Qenu[a]=v;
    }
    out.hdop=std::sqrt(std::max(Qenu[0]+Qenu[1],0.0));
    out.vdop=std::sqrt(std::max(Qenu[2],0.0));
}

std::vector<Solution> solve_positions(const std::vector<SatMeasurements> &sats,const EphemerisStore &store,const SolverSettings &settings,std::string &warnings)
{
    const double c=2.99792458e8;
    std::vector<Solution> sols;

    SatPosCalculator satposcalc(store);
    satposcalc.use_clock_correction=settings.use_clock_correction;
    satposcalc.use_relativistic_correction=settings.use_relativistic_correction;
    satposcalc.use_tgd_correction=settings.use_tgd_correction;

    //all the epochs
    std::set<long long> epochs;
    std::vector<std::map<long long,size_t>> index(sats.size());
    for(size_t s=0;s<sats.size();s++)
    {
        for(size_t k=0;k<sats[s].meas.size();k++)
        {
            epochs.insert(sats[s].meas[k].sample);
            index[s][sats[s].meas[k].sample]=k;
        }
    }

    std::set<std::string> warned;

    //run through each epoch one at a time solving for position
    for(long long epoch:epochs)
    {
        //find all svs that have this epoch
        std::vector<SatId> lssv;
        std::vector<double> lsrho;
        std::vector<double> lstsv;
        for(size_t s=0;s<sats.size();s++)
        {
            auto it=index[s].find(epoch);
            if(it==index[s].end())continue;
            if(!store.has(sats[s].sat))
            {
                if(!warned.count(sats[s].sat.str()))warnings+="no ephemeris for "+sats[s].sat.str()+"\n";
                warned.insert(sats[s].sat.str());
                continue;
            }
            lssv.push_back(sats[s].sat);
            lsrho.push_back(sats[s].meas[it->second].ftsv);
            lstsv.push_back(sats[s].meas[it->second].tsv);
        }
        //we need at least 4 svs per epoch to solve
        if(lssv.size()<4)continue;

        //create rho from ftsv by moving hands to bottom of clock, mod by 1 then multiply by -c
        double shift_val=lsrho[0];
        for(double &rho:lsrho)rho=-c*octave_mod(rho-shift_val+0.5,1);//no local prn

        //fill in sv locations and make rho corrections
        std::vector<std::array<double,3>> lsS(lssv.size());
        std::vector<double> clock_bias(lssv.size());
        bool ok=true;
        for(size_t s=0;s<lssv.size();s++)
        {
            if(!satposcalc.getpos(lssv[s],settings.gps_week,lstsv[s],true))
            {
                if(!warned.count(satposcalc.error))warnings+=satposcalc.error+"\n";
                warned.insert(satposcalc.error);
                ok=false;
                break;
            }
            for(int j=0;j<3;j++)lsS[s][j]=satposcalc.ECEF[j];
            clock_bias[s]=satposcalc.sv_clock_bias;
            lsrho[s]=lsrho[s]+c*satposcalc.sv_clock_bias;//pseudorange correction
        }
        if(!ok)continue;

        double guessed_sol[4]={0,0,0,0};
        ls_solve(lsS,lsrho,guessed_sol,settings.use_sagnac_correction);

        //ion estimate using the solution without it as the approx receiver position
        if(settings.use_ionospheric_correction&&store.gps_iono.valid)
        {
            double lat,lon,h;
            ecef_to_lla(guessed_sol[0],guessed_sol[1],guessed_sol[2],lat,lon,h);
            for(size_t s=0;s<lssv.size();s++)
            {
                double azimuth,elev,range;
                ecef_to_aer(lsS[s][0],lsS[s][1],lsS[s][2],lat,lon,h,azimuth,elev,range);
                double Ion_estimate=klobuchar(lat,lon,elev,azimuth,lstsv[s],store.gps_iono.alpha,store.gps_iono.beta);
                lsrho[s]=lsrho[s]-Ion_estimate;
            }
            ls_solve(lsS,lsrho,guessed_sol,settings.use_sagnac_correction);
        }

        Solution sol;
        sol.sample=epoch;
        for(int j=0;j<4;j++)sol.x[j]=guessed_sol[j];
        sol.sats=lssv;
        dops_and_time(lsS,lstsv,clock_bias,guessed_sol,settings.use_sagnac_correction,sol);
        sols.push_back(sol);
    }
    return sols;
}

}
