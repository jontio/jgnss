#include "almanac.h"
#include "checked.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace gnss {

Ephemeris ephemeris_from_almanac(const Almanac &a)
{
    Ephemeris e;
    e.sat=a.sat;
    e.week=a.week;
    e.toe=a.toa;
    e.toc=a.toa;
    e.e=a.e;
    e.i0=a.i0;
    e.odot=a.odot;
    e.sqrtA=a.sqrtA;
    e.omg0=a.omg0;
    e.w=a.w;
    e.m0=a.m0;
    e.af0=a.af0;
    e.af1=a.af1;
    e.health=a.health;
    e.source="almanac";
    e.from_almanac=true;
    return e;
}

void AlmanacStore::add(const Almanac &a)
{
    //(a toa that isn't in a week is a page that wasn't right: GPS's 8 bits go
    //to 1044480 s, its ICD's toas to 602112. G02's, live on 30 November, was
    //778240, which as the newest kept every later one out, in the state too)
    if(!(a.toa>=0)||(a.toa>=604800))return;
    auto it=alm.find(a.sat);
    if(it!=alm.end())
    {
        const Almanac &o=it->second;
        const double d=(a.week*604800.0+a.toa)-(o.week*604800.0+o.toa);
        //(how good each is: a reduced one, BeiDou's, is coarse)
        const int qa=a.reduced()?0:1,qo=o.reduced()?0:1;
        if(qa==qo)
        {
            if(d<0)return;
        }
        else if(qa<qo)
        {
            if(d<=7*86400.0)return;
        }
        else if(d<-7*86400.0)return;
    }
    alm[a.sat]=a;
}

bool AlmanacStore::get(const SatId &sat,Almanac &a) const
{
    auto it=alm.find(sat);
    if(it==alm.end())return false;
    a=it->second;
    return true;
}

std::vector<Almanac> AlmanacStore::all() const
{
    std::vector<Almanac> out;
    for(auto &kv:alm)out.push_back(kv.second);
    return out;
}

int AlmanacStore::count(System system) const
{
    int n=0;
    for(auto &kv:alm)if(kv.first.system==system)n++;
    return n;
}

//YUMA almanac, e.g.
//******** Week 129 almanac for PRN-01 ********
//ID:                         01
//Health:                     000
//Eccentricity:               0.1083850861E-001
//Time of Applicability(s):  405504.0000
//Orbital Inclination(rad):   0.9893426011
//Rate of Right Ascen(r/s):  -0.7908900866E-008
//SQRT(A)  (m 1/2):           5153.623047
//Right Ascen at Week(rad):   0.2828085244E+001
//Argument of Perigee(rad):   0.811963022
//Mean Anom(rad):            -0.1683021083E+001
//Af0(s):                    -0.6151199341E-003
//Af1(s/s):                  -0.1091393642E-010
//week:                        129
bool AlmanacStore::load_yuma(const std::string &filename,System system,std::string &error)
{
    std::ifstream in(filename);
    if(!in)
    {
        error="can't open almanac "+filename;
        return false;
    }
    std::string line;
    Almanac a;
    a.sat.system=system;
    int have=0;
    int n=0;
    while(std::getline(in,line))
    {
        size_t colon=line.find(':');
        if(colon==std::string::npos)continue;
        std::string key=line.substr(0,colon);
        double v=strtod(line.c_str()+colon+1,nullptr);
        if(key.rfind("ID",0)==0)
        {
            a=Almanac();
            a.sat.system=system;
            //(a PRN no int holds: the entry is left out)
            have=int_of(v,a.sat.prn)?1:0;
        }
        else if(key.rfind("Health",0)==0)a.health=int_or(v,63);//(no int's: unhealthy)
        else if(key.rfind("Eccentricity",0)==0)a.e=v;
        else if(key.rfind("Time of Applicability",0)==0)a.toa=v;
        else if(key.rfind("Orbital Inclination",0)==0)a.i0=v;
        else if(key.rfind("Rate of Right Ascen",0)==0)a.odot=v;
        else if(key.rfind("SQRT(A)",0)==0)a.sqrtA=v;
        else if(key.rfind("Right Ascen at Week",0)==0)a.omg0=v;
        else if(key.rfind("Argument of Perigee",0)==0)a.w=v;
        else if(key.rfind("Mean Anom",0)==0)a.m0=v;
        else if(key.rfind("Af0",0)==0)a.af0=v;
        else if(key.rfind("Af1",0)==0)a.af1=v;
        else if((key.rfind("week",0)==0)&&have)
        {
            //YUMA weeks are mod 1024. our files write the full week. (One no
            //int holds, negative or past a million: the entry is left out)
            int w=0;
            if(!int_of(v,w)||(w<0)||(w>1000000))
            {
                have=0;
                continue;
            }
            if(w<1024)w+=2048;
            a.week=w;
            add(a);
            n++;
            have=0;
        }
    }
    if(n==0)
    {
        error="no almanac entries in "+filename;
        return false;
    }
    return true;
}

bool AlmanacStore::save_yuma(const std::string &filename,System system) const
{
    FILE *f=fopen(filename.c_str(),"w");
    if(!f)return false;
    for(auto &kv:alm)
    {
        const Almanac &a=kv.second;
        if(a.sat.system!=system)continue;
        fprintf(f,"******** Week %d almanac for PRN-%02d ********\n",a.week,a.sat.prn);
        fprintf(f,"ID:                         %02d\n",a.sat.prn);
        fprintf(f,"Health:                     %03d\n",a.health);
        fprintf(f,"Eccentricity:               %.10E\n",a.e);
        fprintf(f,"Time of Applicability(s):  %.4f\n",a.toa);
        fprintf(f,"Orbital Inclination(rad):   %.10f\n",a.i0);
        fprintf(f,"Rate of Right Ascen(r/s):  %.10E\n",a.odot);
        fprintf(f,"SQRT(A)  (m 1/2):           %.6f\n",a.sqrtA);
        fprintf(f,"Right Ascen at Week(rad):   %.10E\n",a.omg0);
        fprintf(f,"Argument of Perigee(rad):   %.10f\n",a.w);
        fprintf(f,"Mean Anom(rad):            %.10E\n",a.m0);
        fprintf(f,"Af0(s):                    %.10E\n",a.af0);
        fprintf(f,"Af1(s/s):                  %.10E\n",a.af1);
        fprintf(f,"week:                        %d\n\n",a.week);
    }
    fclose(f);
    return true;
}

}
