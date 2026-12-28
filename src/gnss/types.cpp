#include "types.h"

#include <cstdio>
#include <cstdlib>

namespace gnss {

char system_letter(System system)
{
    switch(system)
    {
    case System::GPS: return 'G';
    case System::Galileo: return 'E';
    case System::BeiDou: return 'C';
    }
    return '?';
}

const char *signal_name(Signal signal)
{
    switch(signal)
    {
    case Signal::L1CA: return "L1C/A";
    case Signal::E1: return "E1";
    case Signal::B1C: return "B1C";
    case Signal::L1C: return "L1C";
    }
    return "?";
}

std::string SatId::str() const
{
    char buf[16];
    //(RTK's second band of a satellite, rtk_band2: G11/5 is G11's L5)
    if(prn>=1000)return SatId{system,prn-1000}.str()+"/5";
    if(qzss())snprintf(buf,sizeof(buf),"J%02d",prn-192);
    else snprintf(buf,sizeof(buf),"%c%02d",system_letter(system),prn);
    return buf;
}

bool SatId::parse(const std::string &text,SatId &sat)
{
    if(text.size()<2)return false;
    bool j=false;
    switch(text[0])
    {
    case 'G': case 'g': sat.system=System::GPS; break;
    case 'E': case 'e': sat.system=System::Galileo; break;
    case 'C': case 'c': sat.system=System::BeiDou; break;
    case 'J': case 'j': sat.system=System::GPS; j=true; break;
    default: return false;
    }
    char *end=nullptr;
    long prn=strtol(text.c_str()+1,&end,10);
    if((*end!=0)||(prn<1)||(prn>(j?10:63)))return false;
    sat.prn=(int)prn+(j?192:0);
    return true;
}

}
