#include "satpos.h"

#include <cmath>
#include <cstdio>

namespace gnss {

//Newton-Raphson solution for the eccentric anomaly, as in the Octave.
//Far from the ephemeris's time (a prediction from an old one, or from an
//almanac) M can be tens or hundreds of radians, where a double's last bit
//is more than the 1e-15 the Octave stops at, and about one time in 200
//Newton then steps back and forth by that bit for ever: the live receiver
//hung in it, predicting the sky for jgnss. So there M is taken round to
//within pi of 0 and E put back on its turn (E is only used through its sine
//and cosine), and the steps are limited. Within 2 pi, where the broadcast
//ephemerides are used, it's the Octave's to the bit.
double eccentric_anomaly(double M,double e,int *iterations)
{
    const double two_pi=6.283185307179586476925287;
    double turns=0;
    if(std::abs(M)>two_pi)
    {
        const double r=std::remainder(M,two_pi);
        turns=M-r;
        M=r;
    }
    double NRnext=0;
    double NR=1;
    int i=0;
    while((std::abs(NRnext-NR)>1e-15)&&(i<50))
    {
        NR=NRnext;
        double f=NR-e*std::sin(NR)-M;
        double f1=1-e*std::cos(NR);
        double f2=e*std::sin(NR);
        NRnext=NR-(f/(f1-(f2*f/2*f1)));
        i++;
    }
    if(iterations)*iterations=i;
    return NRnext+turns;
}

void satellite_position(const Ephemeris &eph,int weekreq,double towreq,bool correct_for_sv_time,const SatPosOptions &opt,double ecef[3],double &sv_clock_bias)
{
    const bool galileo=eph.sat.system==System::Galileo;
    const bool beidou=eph.sat.system==System::BeiDou;
    //(Galileo and BeiDou's CGCS2000 have the same GM; BeiDou's earth rate is 7.2921150e-5)
    const double GM=(galileo||beidou)?3.986004418e14:3.986005e14;// earth's universal gravitational [m^3/s^2]
    const double c=2.99792458e8;            // speed of light (m/s)
    const double omegae_dot=beidou?7.2921150e-5:7.2921151467e-5;// earth's rotation rate (rad/sec)

    const double a=eph.sqrtA*eph.sqrtA;
    const double e=eph.e;
    const double toe=eph.toe;

    //whole weeks between the request and the ephemeris (0 nearly always)
    if(weekreq!=eph.week)towreq=towreq+604800.0*(weekreq-eph.week);

    //deal with week rollover (an ephemeris whose week isn't its toe's).
    //Not an almanac's: its week is right, and more than 3.5 days from its
    //toa this put it a week out, thousands of km (live, 30 November: BeiDou's
    //almanac, 3.66 days on, had every new BeiDou ephemeris 4300-5200 km
    //from it, so each was taken for another satellite's and its channel
    //dropped, and the sky had 2 BeiDou satellites up of 14)
    if(!eph.from_almanac)
    {
        if((towreq-toe)>302400.0)towreq=towreq-604800;
        else if((toe-towreq)>302400.0)towreq=towreq+604800;
    }

    // Procedure for coordinate calculation
    double n0=std::sqrt(GM/std::pow(a,3)); // (rad/s)
    double tk=towreq-toe;                  // Time from eph ref epoch (s)
    double n=n0+eph.dn+0.5*eph.dndot*tk;   // Corrected mean motion (rad/s) (B-CNAV1: and its rate)
    double M=eph.m0+n*tk;                  // Mean anomaly (rad/s)

    sv_clock_bias=0;
    if(correct_for_sv_time)
    {
        double E=eccentric_anomaly(M,e);// Eccentric anomaly estimate for computing delta_tr (rad)

        // Time correction
        double F=-2*std::sqrt(GM)/(c*c);            // (s/m^1/2)
        double delta_tr=F*e*std::sqrt(a)*std::sin(E);// relativity eccentricity error
        double delta_tsv=0;
        if(opt.use_clock_correction)
        {
            //the writeup uses toe for GPS (toc is the same for GPS in practice)
            double tc=(galileo||beidou)?(towreq-eph.toc):(towreq-toe);
            if((galileo||beidou)&&!eph.from_almanac)
            {
                if(tc>302400.0)tc-=604800;
                else if(tc<-302400.0)tc+=604800;
            }
            delta_tsv=eph.af0+eph.af1*tc+eph.af2*(tc*tc);//sv clock offset
        }
        if(opt.use_relativistic_correction)delta_tsv=delta_tsv+delta_tr;
        //(BeiDou B1C: the pilot's group delay if it's known, else B1I's)
        if(opt.use_tgd_correction)delta_tsv=delta_tsv-(galileo?eph.bgd_e1e5b:((beidou&&std::isfinite(eph.tgd_b1cp))?eph.tgd_b1cp:eph.tgd));//jonti for L1C/A
        double t=towreq-delta_tsv;
        sv_clock_bias=delta_tsv;

        //deal with week rollover (as above)
        if(!eph.from_almanac)
        {
            if((t-toe)>302400.0)t=t-604800;
            else if((toe-t)>302400.0)t=t+604800;
        }

        tk=t-toe;          // Time from eph ref epoch (s)
        n=n0+eph.dn+0.5*eph.dndot*tk;
        M=eph.m0+n*tk;     // Mean anomaly (rad/s)
    }

    double E=eccentric_anomaly(M,e);// Eccentric anomaly (rad)
    double v=std::atan2(std::sqrt(1-e*e)*std::sin(E),std::cos(E)-e);
    double phi=v+eph.w;
    double u=phi+eph.cuc*std::cos(2*phi)+eph.cus*std::sin(2*phi);
    const double ak=a+eph.adot*tk;//(B-CNAV1's semi-major axis rate)
    double r=ak*(1-e*std::cos(E))+eph.crc*std::cos(2*phi)+eph.crs*std::sin(2*phi);
    double i=eph.i0+eph.idot*tk+eph.cic*std::cos(2*phi)+eph.cis*std::sin(2*phi);
    double Omega=eph.omg0+(eph.odot-omegae_dot)*tk-omegae_dot*toe;
    double x1=std::cos(u)*r;
    double y1=std::sin(u)*r;

    // ECEF coordinates
    ecef[0]=x1*std::cos(Omega)-y1*std::cos(i)*std::sin(Omega);
    ecef[1]=x1*std::sin(Omega)+y1*std::cos(i)*std::cos(Omega);
    ecef[2]=y1*std::sin(i);
}

bool SatPosCalculator::getpos(const SatId &sv,int weekreq,double towreq,bool correct_for_sv_time)
{
    error.clear();

    //get the closest ephemeride wrt weekreq and towreq
    const Ephemeris *e=store.closest(sv,weekreq,towreq);
    if(!e)
    {
        ephemeris=nullptr;
        error="no ephemeris for "+sv.str();
        return false;
    }
    return getpos(*e,weekreq,towreq,correct_for_sv_time);
}

bool SatPosCalculator::getpos(const Ephemeris &e,int weekreq,double towreq,bool correct_for_sv_time)
{
    error.clear();
    ephemeris=&e;
    const Ephemeris &eph=*ephemeris;
    double toedelta=(towreq-eph.toe)+604800.0*(weekreq-eph.week);
    if(std::abs(toedelta)>=max_age)
    {
        char buf[100];
        snprintf(buf,sizeof(buf),"toe wrt now has to be less than %g hours for ",max_age/3600);
        error=buf+eph.sat.str();
        return false;
    }
    SatPosOptions opt;
    opt.use_clock_correction=use_clock_correction;
    opt.use_relativistic_correction=use_relativistic_correction;
    opt.use_tgd_correction=use_tgd_correction;
    //(a BeiDou ephemeris from a RINEX 3 nav file has only B1I's group delay,
    //TGD1: B1C's from the B-CNAV1 ephemerides there have been of it)
    if((eph.sat.system==System::BeiDou)&&!std::isfinite(eph.tgd_b1cp)&&use_tgd_correction)
    {
        const double tgd=store.b1c_tgd(eph.sat);
        if(std::isfinite(tgd))
        {
            Ephemeris b1c=eph;
            b1c.tgd_b1cp=tgd;
            satellite_position(b1c,weekreq,towreq,correct_for_sv_time,opt,ECEF,sv_clock_bias);
            return true;
        }
    }
    satellite_position(eph,weekreq,towreq,correct_for_sv_time,opt,ECEF,sv_clock_bias);
    return true;
}

}
