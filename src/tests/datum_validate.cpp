//The datum conversions (src/gnss/datum.h) against LINZ's published values,
//on the real files: the validation harness, not part of gnss_tests.
//
//  cmake --build src/build --target datum_validate
//  src/build/datum_validate MODEL.zip GEOID.zip VALIDATION_DIR
//
//MODEL.zip   LINZ's nzgd2000_deformation_20180701_full.zip
//GEOID.zip   LINZ's nzgeoid2016_sid.zip (its "Test points.xlsx" is read too)
//VALIDATION_DIR
//            ngl/SSSS.txyz2  Nevada Geodetic Laboratory's IGS20 daily XYZ
//                            (geodesy.unr.edu/gps_timeseries/IGS20/txyz/)
//            gdb/SSSS.json   LINZ's geodetic database record of the mark
//                            (www.geodesy.linz.govt.nz/gdb/api/mark/SSSS)
//
//It prints Markdown tables:
//  1. LINZ's worked example (ITRF2008 in April 2013, model 20130801)
//  2. NZGeoid2016 against LINZ's test points and the marks' NZVD2016 heights
//  3. every mark at 2023-07-01: LINZ's 2024 PositioNZ update computed the
//     marks' NZGD2000 coordinates from ITRF2020 at 2023-07-01 with model
//     20180701, so NGL's week around that day converted here should give
//     them to the millimetre (the implementation, not the model, is tested)
//  4. other dates: how well the model follows the ground (centimetres)
//  5. the marks Kaikoura moved, through the event
//  6. round trips, and LINZ's choice of where the model is evaluated
//NGL's positions are the marker (the RINEX antenna height taken off), as
//LINZ's coordinates are, both checked against the mark's description.

#include "datum.h"
#include "zip_archive.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace gnss;

namespace {

const double kPi=3.14159265358979323846;

// ------------------------------------------------------------------- JSON

//(enough JSON for LINZ's geodetic database records)
struct Json
{
    enum Type {Null,Bool,Number,String,Array,Object} type=Null;
    bool b=false;
    double num=0;
    std::string str;
    std::vector<Json> arr;
    std::vector<std::pair<std::string,Json>> obj;
    const Json *get(const std::string &k) const
    {
        if(type!=Object)return nullptr;
        for(const auto &p:obj)
            if(p.first==k)return &p.second;
        return nullptr;
    }
};

struct JsonParser
{
    const std::string &s;
    size_t i=0;
    explicit JsonParser(const std::string &text):s(text){}
    explicit JsonParser(std::string &&)=delete;     //(it keeps a reference)
    void ws(){while(i<s.size()&&std::isspace((unsigned char)s[i]))i++;}
    bool lit(const char *w)
    {
        const size_t n=std::strlen(w);
        if(s.compare(i,n,w)!=0)return false;
        i+=n;
        return true;
    }
    static void utf8(std::string &o,unsigned c)
    {
        if(c<0x80)o+=(char)c;
        else if(c<0x800){o+=(char)(0xC0|(c>>6));o+=(char)(0x80|(c&0x3F));}
        else{o+=(char)(0xE0|(c>>12));o+=(char)(0x80|((c>>6)&0x3F));o+=(char)(0x80|(c&0x3F));}
    }
    bool string(std::string &o)
    {
        if(i>=s.size()||s[i]!='"')return false;
        i++;
        while(i<s.size()&&s[i]!='"')
        {
            if(s[i]=='\\')
            {
                if(++i>=s.size())return false;
                const char e=s[i++];
                if(e=='n')o+='\n';
                else if(e=='t')o+='\t';
                else if(e=='r')o+='\r';
                else if(e=='b')o+='\b';
                else if(e=='f')o+='\f';
                else if(e=='u')
                {
                    if(i+4>s.size())return false;
                    utf8(o,(unsigned)std::strtoul(s.substr(i,4).c_str(),nullptr,16));
                    i+=4;
                }
                else o+=e;
            }
            else o+=s[i++];
        }
        if(i>=s.size())return false;
        i++;
        return true;
    }
    bool value(Json &v,int depth=0)
    {
        if(depth>64)return false;
        ws();
        if(i>=s.size())return false;
        const char c=s[i];
        if(c=='{')
        {
            v.type=Json::Object;
            i++;
            ws();
            if(i<s.size()&&s[i]=='}'){i++;return true;}
            for(;;)
            {
                ws();
                std::string k;
                if(!string(k))return false;
                ws();
                if(i>=s.size()||s[i]!=':')return false;
                i++;
                Json x;
                if(!value(x,depth+1))return false;
                v.obj.push_back({k,x});
                ws();
                if(i<s.size()&&s[i]==','){i++;continue;}
                if(i<s.size()&&s[i]=='}'){i++;return true;}
                return false;
            }
        }
        if(c=='[')
        {
            v.type=Json::Array;
            i++;
            ws();
            if(i<s.size()&&s[i]==']'){i++;return true;}
            for(;;)
            {
                Json x;
                if(!value(x,depth+1))return false;
                v.arr.push_back(x);
                ws();
                if(i<s.size()&&s[i]==','){i++;continue;}
                if(i<s.size()&&s[i]==']'){i++;return true;}
                return false;
            }
        }
        if(c=='"'){v.type=Json::String;return string(v.str);}
        if(lit("true")){v.type=Json::Bool;v.b=true;return true;}
        if(lit("false")){v.type=Json::Bool;return true;}
        if(lit("null")){v.type=Json::Null;return true;}
        char *end=nullptr;
        v.num=std::strtod(s.c_str()+i,&end);
        if(end==s.c_str()+i)return false;
        i=(size_t)(end-s.c_str());
        v.type=Json::Number;
        return true;
    }
};

std::string read_file(const std::string &path)
{
    std::ifstream f(path,std::ios::binary);
    std::ostringstream ss;
    ss<<f.rdbuf();
    return ss.str();
}

// --------------------------------------------------------------- the marks

//(one of a mark's earlier NZGD2000 coordinates and how LINZ computed it)
struct Past
{
    double lat=NAN,lon=NAN,h=NAN;
    std::string calc_ref;
};

struct Mark
{
    std::string code;
    double lat=NAN,lon=NAN,h=NAN;    //(NZGD2000, the authoritative coordinate)
    double nzvd=NAN;                 //(NZVD2016, authoritative)
    std::string calc_ref,description;
    double spacer=NAN;               //(the antenna height the description gives)
    std::vector<Past> past;          //(the database's history of the coordinate)
};

bool read_mark(const std::string &path,Mark &m)
{
    Json j;
    const std::string text=read_file(path);
    JsonParser p(text);
    if(!p.value(j)||j.type!=Json::Object)return false;
    const Json *code=j.get("geodetic_code");
    const Json *c=j.get("coordinate");
    if(!code||!c)return false;
    m.code=code->str;
    const Json *la=c->get("latitude"),*lo=c->get("longitude"),*h=c->get("height"),*cr=c->get("calc_ref");
    const Json *cs=c->get("coordsys");
    if(!la||!lo||!h||la->type!=Json::Number||lo->type!=Json::Number||h->type!=Json::Number)return false;
    if(!cs||cs->str!="NZGD2000")return false;
    m.lat=la->num;
    m.lon=lo->num;
    m.h=h->num;
    if(cr)m.calc_ref=cr->str;
    if(const Json *md=j.get("mark_data"))
        if(const Json *d=md->get("description"))m.description=d->str;
    if(const Json *hist=j.get("datum"))
        for(const Json &x:hist->arr)
        {
            const Json *xs=x.get("coordsys"),*cs2=x.get("coordinate");
            if(!xs||xs->str!="NZGD2000"||!cs2)continue;
            for(const Json &y:cs2->arr)
            {
                const Json *a=y.get("latitude"),*o=y.get("longitude"),*hh=y.get("height"),*r=y.get("calc_ref");
                if(!a||!o||!hh||a->type!=Json::Number||o->type!=Json::Number||hh->type!=Json::Number||!r)continue;
                Past p;
                p.lat=a->num;
                p.lon=o->num;
                p.h=hh->num;
                p.calc_ref=r->str;
                m.past.push_back(p);
            }
        }
    if(const Json *vd=j.get("vdatum"))
        for(const Json &x:vd->arr)
        {
            const Json *xs=x.get("coordsys");
            const Json *hs=x.get("height");
            if(!xs||xs->str!="NZVD2016"||!hs)continue;
            for(const Json &y:hs->arr)
            {
                const Json *st=y.get("status"),*hv=y.get("height");
                if(st&&st->str=="AUTH"&&hv&&hv->type==Json::Number)m.nzvd=hv->num;
            }
        }
    //(the first "0.055m" or "0.002 m" in the description: the spacer between
    //the antenna reference point and the mark)
    const std::string &d=m.description;
    for(size_t k=0;k<d.size();k++)
    {
        if(!std::isdigit((unsigned char)d[k])||(k>0&&(std::isdigit((unsigned char)d[k-1])||d[k-1]=='.')))continue;
        size_t e=k;
        while(e<d.size()&&std::isdigit((unsigned char)d[e]))e++;
        if(e>=d.size()||d[e]!='.')continue;
        e++;
        const size_t f=e;
        while(e<d.size()&&std::isdigit((unsigned char)d[e]))e++;
        if(e==f)continue;
        size_t g=e;
        if(g<d.size()&&d[g]==' ')g++;
        if(g<d.size()&&d[g]=='m'&&(g+1>=d.size()||!std::isalpha((unsigned char)d[g+1])))
        {
            m.spacer=std::atof(d.substr(k,e-k).c_str());
            break;
        }
    }
    return true;
}

// ------------------------------------------------------------ NGL's series

struct Day
{
    double mjd;
    double xyz[3];
    double ant;
};

bool read_ngl(const std::string &path,std::vector<Day> &days)
{
    std::ifstream f(path);
    if(!f)return false;
    static const char *mon[12]={"JAN","FEB","MAR","APR","MAY","JUN","JUL","AUG","SEP","OCT","NOV","DEC"};
    std::string line;
    while(std::getline(f,line))
    {
        char site[16]={0},tag[16]={0};
        double y=0,x[3],s[3],c[3],ant=0;
        if(std::sscanf(line.c_str(),"%15s %15s %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf",site,tag,&y,
                       &x[0],&x[1],&x[2],&s[0],&s[1],&s[2],&c[0],&c[1],&c[2],&ant)!=13)continue;
        if(std::strlen(tag)!=7)continue;
        int month=0;
        for(int k=0;k<12;k++)
            if(std::strncmp(tag+2,mon[k],3)==0)month=k+1;
        if(!month)continue;
        const int yy=(tag[0]-'0')*10+(tag[1]-'0'),dd=(tag[5]-'0')*10+(tag[6]-'0');
        const int year=(yy<90)?2000+yy:1900+yy;
        //(NGL's day is a 24 h solution: its middle)
        days.push_back({datum_mjd(year,month,dd,12),{x[0],x[1],x[2]},ant});
    }
    return !days.empty();
}

//(the mean of the days within half of centre, leaving out any day more
//than 0.1 m from the days' median (NGL's series has the odd wild day);
//false with fewer than min)
bool window(const std::vector<Day> &days,double centre,double half,int min,double xyz[3],double &mjd,
            int &n,double &ant)
{
    std::vector<const Day *> in;
    for(const Day &d:days)
        if(std::fabs(d.mjd-centre)<=half)in.push_back(&d);
    if(in.empty())
    {
        n=0;
        return false;
    }
    double med[3];
    for(int k=0;k<3;k++)
    {
        std::vector<double> v;
        for(const Day *d:in)v.push_back(d->xyz[k]);
        std::nth_element(v.begin(),v.begin()+(long)(v.size()/2),v.end());
        med[k]=v[v.size()/2];
    }
    double sx=0,sy=0,sz=0,st=0,sa=0;
    n=0;
    for(const Day *dp:in)
    {
        const Day &d=*dp;
        if(std::hypot(std::hypot(d.xyz[0]-med[0],d.xyz[1]-med[1]),d.xyz[2]-med[2])>0.1)continue;
        sx+=d.xyz[0];
        sy+=d.xyz[1];
        sz+=d.xyz[2];
        st+=d.mjd;
        sa+=d.ant;
        n++;
    }
    if(n<min)return false;
    xyz[0]=sx/n;
    xyz[1]=sy/n;
    xyz[2]=sz/n;
    mjd=st/n;
    ant=sa/n;
    return true;
}

//(a's offset from b, east north up in metres, through the metres per
//degree at b)
void offset(const double a[3],const double b[3],double enu[3])
{
    double me=0,mn=0;
    grs80_metres_per_degree(b[0],me,mn);
    double dlon=a[1]-b[1];
    while(dlon>180)dlon-=360;
    while(dlon<-180)dlon+=360;
    enu[0]=dlon*me;
    enu[1]=(a[0]-b[0])*mn;
    enu[2]=a[2]-b[2];
}

struct Stats
{
    std::vector<double> e,n,u;
    void add(const double d[3]){e.push_back(d[0]);n.push_back(d[1]);u.push_back(d[2]);}
    static double rms(const std::vector<double> &v)
    {
        double s=0;
        for(double x:v)s+=x*x;
        return v.empty()?NAN:std::sqrt(s/v.size());
    }
    static double mean(const std::vector<double> &v)
    {
        double s=0;
        for(double x:v)s+=x;
        return v.empty()?NAN:s/v.size();
    }
    static double maxabs(const std::vector<double> &v)
    {
        double m=0;
        for(double x:v)m=std::max(m,std::fabs(x));
        return m;
    }
    double max_horizontal() const
    {
        double m=0;
        for(size_t i=0;i<e.size();i++)m=std::max(m,std::hypot(e[i],n[i]));
        return m;
    }
};

std::string date_text(double mjd)
{
    return datum_epoch_text(mjd).substr(0,10);
}

//(the one translation (earth-centred, mm) that best explains marks' east,
//north and up offsets (mm) at their latitudes and longitudes, and the
//offsets it leaves)
void translation_fit(const std::vector<std::vector<double>> &at,const Stats &s,double t[3],Stats &rest)
{
    auto axes=[](double lat,double lon,double r[3][3])
    {
        const double p=lat*kPi/180,l=lon*kPi/180;
        const double e[3]={-std::sin(l),std::cos(l),0};
        const double n[3]={-std::sin(p)*std::cos(l),-std::sin(p)*std::sin(l),std::cos(p)};
        const double u[3]={std::cos(p)*std::cos(l),std::cos(p)*std::sin(l),std::sin(p)};
        for(int k=0;k<3;k++){r[0][k]=e[k];r[1][k]=n[k];r[2][k]=u[k];}
    };
    t[0]=t[1]=t[2]=0;
    const size_t n=s.e.size();
    for(size_t i=0;i<n;i++)
    {
        double r[3][3];
        axes(at[i][0],at[i][1],r);
        const double d[3]={s.e[i],s.n[i],s.u[i]};
        for(int k=0;k<3;k++)t[k]+=(r[0][k]*d[0]+r[1][k]*d[1]+r[2][k]*d[2])/(double)n;
    }
    for(size_t i=0;i<n;i++)
    {
        double r[3][3];
        axes(at[i][0],at[i][1],r);
        double d[3]={s.e[i],s.n[i],s.u[i]};
        for(int j=0;j<3;j++)d[j]-=r[j][0]*t[0]+r[j][1]*t[1]+r[j][2]*t[2];
        rest.add(d);
    }
}

//(the scatter about the mean)
double spread(const std::vector<double> &v)
{
    const double m=Stats::mean(v);
    double s=0;
    for(double x:v)s+=(x-m)*(x-m);
    return v.size()>1?std::sqrt(s/(v.size()-1)):NAN;
}

// ------------------------------------------------------- the xlsx's points

//(an .xlsx's first sheet as rows of cells by column letters: shared strings
//resolved, XML entities decoded. Data only)
std::string xml_text(const std::string &s)
{
    std::string o;
    for(size_t i=0;i<s.size();i++)
    {
        if(s[i]!='&'){o+=s[i];continue;}
        const size_t e=s.find(';',i);
        if(e==std::string::npos){o+=s[i];continue;}
        const std::string ent=s.substr(i+1,e-i-1);
        if(ent=="amp")o+='&';
        else if(ent=="lt")o+='<';
        else if(ent=="gt")o+='>';
        else if(ent=="quot")o+='"';
        else if(ent=="apos")o+='\'';
        else if(!ent.empty()&&ent[0]=='#')
        {
            const unsigned c=(ent.size()>1&&(ent[1]=='x'||ent[1]=='X'))
                ?(unsigned)std::strtoul(ent.c_str()+2,nullptr,16):(unsigned)std::strtoul(ent.c_str()+1,nullptr,10);
            JsonParser::utf8(o,c);
        }
        else o+="&"+ent+";";
        i=e;
    }
    return o;
}

std::string attribute(const std::string &tag,const char *name)
{
    const std::string key=std::string(" ")+name+"=\"";
    const size_t a=tag.find(key);
    if(a==std::string::npos)return std::string();
    const size_t b=tag.find('"',a+key.size());
    return (b==std::string::npos)?std::string():tag.substr(a+key.size(),b-a-key.size());
}

bool xlsx_rows(const std::string &xlsx,std::vector<std::map<std::string,std::string>> &rows,std::string &err)
{
    ZipArchive z;
    if(!z.open_memory(xlsx,err))return false;
    std::vector<std::string> shared;
    std::string ss;
    if(z.has("xl/sharedStrings.xml")&&z.read("xl/sharedStrings.xml",ss,err))
    {
        size_t at=0;
        while((at=ss.find("<si",at))!=std::string::npos)
        {
            const size_t end=ss.find("</si>",at);
            if(end==std::string::npos)break;
            std::string text;
            size_t t=at;
            while((t=ss.find("<t",t))!=std::string::npos&&t<end)
            {
                const size_t gt=ss.find('>',t);
                if(gt==std::string::npos||gt>end)break;
                if(ss[gt-1]=='/'){t=gt;continue;}
                const size_t close=ss.find("</t>",gt);
                if(close==std::string::npos||close>end)break;
                if(ss[t+2]=='>'||ss[t+2]==' ')text+=xml_text(ss.substr(gt+1,close-gt-1));
                t=close+4;
            }
            shared.push_back(text);
            at=end+5;
        }
    }
    std::string sheet;
    if(!z.read("xl/worksheets/sheet1.xml",sheet,err))return false;
    size_t at=0;
    while((at=sheet.find("<row",at))!=std::string::npos)
    {
        const size_t end=sheet.find("</row>",at);
        if(end==std::string::npos)break;
        std::map<std::string,std::string> row;
        size_t c=at;
        while((c=sheet.find("<c ",c))!=std::string::npos&&c<end)
        {
            const size_t gt=sheet.find('>',c);
            if(gt==std::string::npos)break;
            const std::string tag=sheet.substr(c,gt-c+1);
            std::string ref=attribute(tag,"r");
            while(!ref.empty()&&std::isdigit((unsigned char)ref.back()))ref.pop_back();
            if(tag[tag.size()-2]=='/'){c=gt;continue;}
            const size_t close=sheet.find("</c>",gt);
            if(close==std::string::npos)break;
            const std::string body=sheet.substr(gt+1,close-gt-1);
            const std::string type=attribute(tag,"t");
            std::string v;
            const size_t va=body.find("<v>"),vb=body.find("</v>");
            if(va!=std::string::npos&&vb!=std::string::npos)v=xml_text(body.substr(va+3,vb-va-3));
            if(type=="s")
            {
                const size_t k=(size_t)std::atol(v.c_str());
                v=(k<shared.size())?shared[k]:std::string();
            }
            else if(type=="inlineStr")
            {
                const size_t ta=body.find("<t"),tb=body.find("</t>");
                const size_t tg=(ta==std::string::npos)?ta:body.find('>',ta);
                if(tg!=std::string::npos&&tb!=std::string::npos)v=xml_text(body.substr(tg+1,tb-tg-1));
            }
            row[ref]=v;
            c=close;
        }
        rows.push_back(row);
        at=end+6;
    }
    return true;
}

}

int main(int argc,char **argv)
{
    if(argc<4)
    {
        std::fprintf(stderr,"usage: datum_validate MODEL.zip GEOID.zip VALIDATION_DIR\n");
        return 1;
    }
    const std::string model_path=argv[1],geoid_path=argv[2],vdir=argv[3];
    DeformationModel model;
    GeoidGrid geoid;
    std::string err;
    if(!model.load(model_path,err))
    {
        std::fprintf(stderr,"model: %s\n",err.c_str());
        return 1;
    }
    if(!geoid.load(geoid_path,err))
    {
        std::fprintf(stderr,"geoid: %s\n",err.c_str());
        return 1;
    }
    const DatumExtent ext=model.extent();
    std::printf("# Datum validation\n\nModel: %s version %s (versions",model.metadata("model_name").c_str(),
                model.version().c_str());
    for(const std::string &v:model.versions())std::printf(" %s",v.c_str());
    std::printf("), defined %.2f-%.2f E, %.2f-%.2f S. Geoid: %s.\n\n",ext.min_lon,ext.max_lon,-ext.max_lat,-ext.min_lat,
                geoid.name().c_str());

    // ---------------------------------------------- 1. LINZ's worked example
    {
        std::printf("## 1. LINZ's worked example\n\n");
        std::printf("\"Transforming between ITRF and NZGD2000\" (LINZ, 9 May 2017), section 5: ITRF2008 "
                    "(174.774752, -41.284944, 48.52) observed 27 April 2013 (2013.32), deformation model version 20130801.\n\n");
        double x08[3],x96[3],lat=0,lon=0,h=0;
        grs80_to_ecef(-41.284944,174.774752,48.52,x08);
        itrf_to_itrf96(Itrf::Itrf2008,x08,2013.32,x96);
        grs80_from_ecef(x96,lat,lon,h);
        std::string verr;
        model.set_version("20130801",verr);
        double d[3]={0,0,0};
        std::string why;
        const bool ok=model.displacement(lon,lat,datum_mjd(2013,4,27),d,&why);
        model.set_version(model.latest_version(),verr);
        double me=0,mn=0;
        grs80_metres_per_degree(lat,me,mn);
        const double nz_lon=lon-d[0]/me,nz_lat=lat-d[1]/mn;
        std::printf("| step | LINZ | here | difference |\n|---|---|---|---|\n");
        std::printf("| ITRF2008 XYZ | -4779860.9786 437125.2533 -4186286.2229 | %.4f %.4f %.4f | %.2f %.2f %.2f mm |\n",
                    x08[0],x08[1],x08[2],(x08[0]+4779860.9786)*1e3,(x08[1]-437125.2533)*1e3,(x08[2]+4186286.2229)*1e3);
        std::printf("| ITRF96 XYZ | -4779860.9739 437125.2316 -4186286.2485 | %.4f %.4f %.4f | %.2f %.2f %.2f mm |\n",
                    x96[0],x96[1],x96[2],(x96[0]+4779860.9739)*1e3,(x96[1]-437125.2316)*1e3,(x96[2]+4186286.2485)*1e3);
        std::printf("| ITRF96 lon lat h | 174.774752252 -41.284944213 48.5319 | %.9f %.9f %.4f | %.2f %.2f %.2f mm |\n",
                    lon,lat,h,(lon-174.774752252)*me*1e3,(lat+41.284944213)*mn*1e3,(h-48.5319)*1e3);
        if(ok)
        {
            std::printf("| deformation E N U (20130801) | -0.2717 0.4346 0.0000 | %.4f %.4f %.4f | %.2f %.2f %.2f mm |\n",
                        d[0],d[1],d[2],(d[0]+0.2717)*1e3,(d[1]-0.4346)*1e3,(d[2]-0.0)*1e3);
            std::printf("| NZGD2000 lon lat h | 174.77475550 -41.28494813 48.5319 | %.8f %.8f %.4f | %.2f %.2f %.2f mm |\n\n",
                        nz_lon,nz_lat,h-d[2],(nz_lon-174.77475550)*me*1e3,(nz_lat+41.28494813)*mn*1e3,(h-d[2]-48.5319)*1e3);
        }
        else std::printf("| deformation | | undefined: %s | |\n\n",why.c_str());
    }

    // ------------------------------------------------------------ 2. geoid
    {
        std::printf("## 2. NZGeoid2016\n\n### LINZ's test points (Test points.xlsx in the geoid's zip)\n\n");
        ZipArchive z;
        std::vector<std::map<std::string,std::string>> rows;
        std::string zerr,xlsx;
        bool have=false;
        if(z.open_file(geoid_path,zerr))
            for(const std::string &n:z.names())
                if(n.size()>=5&&n.compare(n.size()-5,5,".xlsx")==0&&z.read(n,xlsx,zerr))
                {
                    have=xlsx_rows(xlsx,rows,zerr);
                    break;
                }
        if(!have)std::printf("(no test points: %s)\n\n",zerr.c_str());
        std::printf("| mark | lat | lon | h NZGD2000 | H NZVD2016 | N = h - H | N here | difference (mm) |\n|---|---|---|---|---|---|---|---|\n");
        std::vector<double> diffs;
        for(const auto &r:rows)
        {
            auto cell=[&](const char *c){const auto it=r.find(c);return (it==r.end())?std::string():it->second;};
            if(cell("A").rfind("NZGD2000",0)!=0)continue;
            const std::string code=cell("B");
            const double lat=std::atof(cell("C").c_str()),lon=std::atof(cell("D").c_str());
            const double h=std::atof(cell("E").c_str()),H=std::atof(cell("F").c_str());
            if(code.empty()||cell("E").empty()||cell("F").empty())continue;
            double n=NAN;
            geoid.undulation(lat,lon,n);
            const double diff=(n-(h-H))*1e3;
            diffs.push_back(diff);
            std::printf("| %s | %.9f | %.9f | %.3f | %.3f | %.3f | %.4f | %+.1f |\n",code.c_str(),lat,lon,h,H,h-H,n,diff);
        }
        std::printf("\n%d points: mean %+.2f mm, rms %.2f mm, largest %.1f mm (LINZ gives N to the millimetre).\n\n",
                    (int)diffs.size(),Stats::mean(diffs),Stats::rms(diffs),Stats::maxabs(diffs));
    }

    // ------------------------------------------------------------ the marks
    std::vector<Mark> marks;
    std::map<std::string,std::vector<Day>> series;
    {
        std::vector<std::string> files;
        std::error_code ec;
        for(const auto &e:std::filesystem::directory_iterator(vdir+"/gdb",ec))
            if(e.path().extension()==".json")files.push_back(e.path().string());
        std::sort(files.begin(),files.end());
        for(const std::string &f:files)
        {
            Mark m;
            if(!read_mark(f,m))
            {
                std::printf("(%s: not a mark record)\n",f.c_str());
                continue;
            }
            std::vector<Day> days;
            if(!read_ngl(vdir+"/ngl/"+m.code+".txyz2",days))
            {
                std::printf("(%s: no NGL series)\n",m.code.c_str());
                continue;
            }
            series[m.code]=days;
            marks.push_back(m);
        }
    }
    {
        std::printf("### The marks' NZVD2016 heights (LINZ's geodetic database)\n\n");
        std::vector<double> diffs;
        std::string worst;
        double worst_v=0;
        for(const Mark &m:marks)
        {
            double H=NAN;
            if(std::isnan(m.nzvd)||!nzvd2016_height(geoid,m.lat,m.lon,m.h,H))continue;
            const double d=(H-m.nzvd)*1e3;
            diffs.push_back(d);
            if(std::fabs(d)>=std::fabs(worst_v)){worst_v=d;worst=m.code;}
        }
        std::printf("%d marks: (h - N here) - NZVD2016 = mean %+.2f mm, rms %.2f mm, largest %+.1f mm (%s).\n\n",
                    (int)diffs.size(),Stats::mean(diffs),Stats::rms(diffs),worst_v,worst.c_str());
    }

    // ---------------------------------------------------------- 3. 2023-07-01
    const double ref_day=datum_mjd(2023,7,1,12);
    {
        std::printf("## 3. Every mark at 2023-07-01 (LINZ's ITRF2020@2023-07-01, model 20180701)\n\n");
        std::printf("NGL's days 28 June to 4 July 2023 averaged (IGS20 = ITRF2020), converted here, less the database's "
                    "authoritative NZGD2000 coordinate. Antenna heights: NGL's RINEX value and the spacer in LINZ's description.\n\n");
        std::printf("| mark | days | dE mm | dN mm | dU mm | NGL ant | LINZ spacer | LINZ coordinate |\n|---|---|---|---|---|---|---|---|\n");
        Stats all,same_ref;
        for(const Mark &m:marks)
        {
            double xyz[3],mjd=0,ant=0,nz[3];
            int n=0;
            if(!window(series[m.code],ref_day,3.5,3,xyz,mjd,n,ant))
            {
                std::printf("| %s | 0 | | | | | | no NGL days |\n",m.code.c_str());
                continue;
            }
            std::string cerr;
            if(!itrf2020_to_nzgd2000(model,xyz,mjd,nz,&cerr))
            {
                std::printf("| %s | %d | | | | | | %s |\n",m.code.c_str(),n,cerr.c_str());
                continue;
            }
            const double gdb[3]={m.lat,m.lon,m.h};
            double d[3];
            offset(nz,gdb,d);
            for(double &x:d)x*=1e3;
            all.add(d);
            const bool ref2023=m.calc_ref.find("ITRF2020@2023-07-01")!=std::string::npos;
            if(ref2023)same_ref.add(d);
            std::printf("| %s | %d | %+.1f | %+.1f | %+.1f | %.4f | %.4f | %s |\n",m.code.c_str(),n,d[0],d[1],d[2],ant,
                        m.spacer,ref2023?"2023-07-01 update":m.calc_ref.c_str());
        }
        auto line=[](const char *what,const Stats &s)
        {
            std::printf("| %s | %d | %+.1f / %.1f / %.1f | %+.1f / %.1f / %.1f | %+.1f / %.1f / %.1f | %.1f |\n",what,
                        (int)s.e.size(),Stats::mean(s.e),Stats::rms(s.e),Stats::maxabs(s.e),Stats::mean(s.n),Stats::rms(s.n),
                        Stats::maxabs(s.n),Stats::mean(s.u),Stats::rms(s.u),Stats::maxabs(s.u),s.max_horizontal());
        };
        std::printf("\n| marks | n | E mean / rms / max (mm) | N mean / rms / max | U mean / rms / max | largest horizontal |\n|---|---|---|---|---|---|\n");
        line("all",all);
        line("coordinate from the 2023-07-01 update",same_ref);
        std::printf("\n");
    }

    //(the offset common to every mark: does it depend on the days averaged
    //(seasons), and is it one translation?)
    auto campaign=[&](double centre,double half,const std::string &version,
                      const std::function<const Past *(const Mark &)> &coordinate,
                      Stats &s,std::vector<std::vector<double>> &at)
    {
        std::string verr;
        model.set_version(version,verr);
        for(const Mark &m:marks)
        {
            const Past *p=coordinate(m);
            if(!p)continue;
            double xyz[3],mjd=0,ant=0,nz[3];
            int n=0;
            if(!window(series[m.code],centre,half,3,xyz,mjd,n,ant))continue;
            if(!itrf2020_to_nzgd2000(model,xyz,mjd,nz))continue;
            const double ref[3]={p->lat,p->lon,p->h};
            double d[3];
            offset(nz,ref,d);
            for(double &x:d)x*=1e3;
            s.add(d);
            at.push_back({p->lat,p->lon});
        }
        model.set_version(model.latest_version(),verr);
    };
    std::vector<Past> current(marks.size());
    for(size_t i=0;i<marks.size();i++)
    {
        current[i].lat=marks[i].lat;
        current[i].lon=marks[i].lon;
        current[i].h=marks[i].h;
        current[i].calc_ref=marks[i].calc_ref;
    }
    auto current_of=[&](const Mark &m)->const Past *
    {
        for(size_t i=0;i<marks.size();i++)
            if(&marks[i]==&m&&m.calc_ref.find("ITRF2020@2023-07-01")!=std::string::npos)return &current[i];
        return nullptr;
    };
    auto offset_row=[&](const std::string &what,const Stats &s,const std::vector<std::vector<double>> &at)
    {
        double t[3];
        Stats rest;
        translation_fit(at,s,t,rest);
        std::printf("| %s | %d | %+.1f %+.1f %+.1f | %.1f %.1f %.1f | %+.1f %+.1f %+.1f | %.1f %.1f %.1f |\n",what.c_str(),
                    (int)s.e.size(),Stats::mean(s.e),Stats::mean(s.n),Stats::mean(s.u),spread(s.e),spread(s.n),spread(s.u),
                    t[0],t[1],t[2],Stats::rms(rest.e),Stats::rms(rest.n),Stats::rms(rest.u));
    };
    {
        std::printf("### The offset common to every mark\n\n");
        std::printf("The 41 marks of the 2023-07-01 update, NGL's positions averaged over longer spans around the date "
                    "(seasonal signals average out over a year), and the one earth-centred translation that best fits "
                    "each set (NZGD2000 here less LINZ's).\n\n");
        std::printf("| NGL days averaged | marks | mean E N U (mm) | scatter about it E N U | translation X Y Z (mm) | left after it E N U (rms) |\n|---|---|---|---|---|---|\n");
        const struct {double half;const char *what;} spans[]={{3.5,"a week"},{15.5,"a month"},{45.5,"three months"},{182.6,"a year"}};
        for(const auto &sp:spans)
        {
            Stats s;
            std::vector<std::vector<double>> at;
            campaign(ref_day,sp.half,model.latest_version(),current_of,s,at);
            offset_row(sp.what,s,at);
        }
        std::printf("\n");
    }
    {
        //(LINZ's earlier PositioNZ updates, from each mark's history: the
        //model version, the ITRF and the epoch are in the coordinate's
        //calc_ref, e.g. "DefMod v20171201 ITRF2014@2018-08-17")
        std::printf("### LINZ's earlier PositioNZ updates (the database's history)\n\n");
        std::map<std::string,int> keys;
        for(const Mark &m:marks)
            for(const Past &p:m.past)
            {
                const size_t a=p.calc_ref.find("DefMod v"),b=p.calc_ref.find("@");
                if(a==std::string::npos||b==std::string::npos||p.calc_ref.size()<b+11)continue;
                keys[p.calc_ref.substr(a+7,9)+" "+p.calc_ref.substr(p.calc_ref.find("ITRF",a),
                     b-p.calc_ref.find("ITRF",a))+" "+p.calc_ref.substr(b+1,10)]++;
            }
        std::printf("| update (model, frame, epoch) | marks | mean E N U (mm) | scatter about it E N U | translation X Y Z (mm) | left after it E N U (rms) |\n|---|---|---|---|---|---|\n");
        for(const auto &k:keys)
        {
            if(k.second<5)continue;
            const std::string version=k.first.substr(1,8);
            const std::string date=k.first.substr(k.first.size()-10);
            double c=0;
            if(!datum_parse_epoch(date,c))continue;
            const std::string tag=k.first.substr(10,k.first.size()-21)+"@"+date;
            Stats s;
            std::vector<std::vector<double>> at;
            campaign(c+0.5,3.5,version,[&](const Mark &m)->const Past *
            {
                for(const Past &p:m.past)
                    if(p.calc_ref.find("v"+version)!=std::string::npos&&p.calc_ref.find(tag)!=std::string::npos)return &p;
                return nullptr;
            },s,at);
            if(s.e.size()>=5)offset_row(k.first,s,at);
        }
        std::printf("\n");
    }

    // ------------------------------------------------------- 4. other dates
    {
        std::printf("## 4. Other dates: how well the model follows the ground\n\n");
        std::printf("Each date: NGL's week around it converted, less the database's coordinate. Marks whose coordinate "
                    "is from the 2023-07-01 update only.\n\n");
        const struct {int y,m,d;} dates[]={{2005,7,1},{2010,7,1},{2013,7,1},{2015,7,1},{2016,11,8},{2017,7,1},
                                           {2019,7,1},{2021,7,1},{2023,7,1},{2025,7,1},{2026,11,14}};
        std::printf("| date | marks | E rms / max (mm) | N rms / max | U rms / max | largest horizontal (mark) |\n|---|---|---|---|---|---|\n");
        std::map<std::string,std::map<std::string,std::vector<double>>> detail;
        for(const auto &dt:dates)
        {
            const double c=datum_mjd(dt.y,dt.m,dt.d,12);
            Stats s;
            std::string worst;
            double worst_h=0;
            for(const Mark &m:marks)
            {
                if(m.calc_ref.find("ITRF2020@2023-07-01")==std::string::npos)continue;
                double xyz[3],mjd=0,ant=0,nz[3];
                int n=0;
                if(!window(series[m.code],c,3.5,3,xyz,mjd,n,ant))continue;
                if(!itrf2020_to_nzgd2000(model,xyz,mjd,nz))continue;
                const double gdb[3]={m.lat,m.lon,m.h};
                double d[3];
                offset(nz,gdb,d);
                for(double &x:d)x*=1e3;
                s.add(d);
                if(std::hypot(d[0],d[1])>worst_h){worst_h=std::hypot(d[0],d[1]);worst=m.code;}
                detail[m.code][date_text(c)]={d[0],d[1],d[2],(double)n};
            }
            if(s.e.empty())continue;
            std::printf("| %s | %d | %.1f / %.1f | %.1f / %.1f | %.1f / %.1f | %.1f (%s) |\n",date_text(c).c_str(),(int)s.e.size(),
                        Stats::rms(s.e),Stats::maxabs(s.e),Stats::rms(s.n),Stats::maxabs(s.n),Stats::rms(s.u),Stats::maxabs(s.u),
                        worst_h,worst.c_str());
        }
        for(const char *code:{"AUCK","WGTN"})
        {
            std::printf("\n%s:\n\n| date | days | dE mm | dN mm | dU mm |\n|---|---|---|---|---|\n",code);
            for(const auto &p:detail[code])
                std::printf("| %s | %d | %+.1f | %+.1f | %+.1f |\n",p.first.c_str(),(int)p.second[3],p.second[0],p.second[1],p.second[2]);
        }
        //(the offset between ITRF2020 and NZGD2000 at AUCK in November 2026)
        for(const Mark &m:marks)
        {
            if(m.code!="AUCK")continue;
            double xyz[3],mjd=0,ant=0,llh[3],nz[3],enu[3];
            int n=0;
            if(!window(series[m.code],datum_mjd(2026,11,14,12),3.5,3,xyz,mjd,n,ant))break;
            grs80_from_ecef(xyz,llh[0],llh[1],llh[2]);
            const double gdb[3]={m.lat,m.lon,m.h};
            double d[3];
            offset(llh,gdb,d);
            itrf2020_to_nzgd2000(model,xyz,mjd,nz,nullptr,enu);
            std::printf("\nAUCK, NGL's week around 2026-11-14 (%d days): ITRF2020 less NZGD2000 is E %+.3f m, N %+.3f m, U %+.3f m; "
                        "the model's part E %+.3f N %+.3f U %+.3f m, the rest LINZ's ITRF2020-ITRF96 Helmert.\n",
                        n,d[0],d[1],d[2],enu[0],enu[1],enu[2]);
        }
        std::printf("\n");
    }

    // ------------------------------------------------------------ 5. Kaikoura
    {
        std::printf("## 5. The marks Kaikoura moved\n\n");
        const double before=datum_mjd(2016,11,1);
        std::vector<const Mark *> moved;
        for(const Mark &m:marks)
        {
            double d[3];
            std::vector<DeformationPart> parts;
            if(!model.displacement(m.lon,m.lat,before,d,nullptr,&parts))continue;
            for(const DeformationPart &p:parts)
                if(p.submodel=="patch_ka_20161114"&&std::hypot(std::hypot(p.enu[0],p.enu[1]),p.enu[2])>0.01)
                {
                    moved.push_back(&m);
                    std::printf("- %s: the reverse patch before the event E %+.3f N %+.3f U %+.3f m\n",m.code.c_str(),
                                p.enu[0],p.enu[1],p.enu[2]);
                }
        }
        const struct {int y,m,d;} dates[]={{2016,10,1},{2016,11,8},{2016,11,21},{2017,3,1},{2018,1,1},{2020,7,1},{2023,7,1},{2026,11,14}};
        std::printf("\n| mark | date | days | dE mm | dN mm | dU mm |\n|---|---|---|---|---|---|\n");
        for(const Mark *m:moved)
            for(const auto &dt:dates)
            {
                const double c=datum_mjd(dt.y,dt.m,dt.d,12);
                double xyz[3],mjd=0,ant=0,nz[3];
                int n=0;
                if(!window(series[m->code],c,3.5,3,xyz,mjd,n,ant))continue;
                std::string cerr;
                if(!itrf2020_to_nzgd2000(model,xyz,mjd,nz,&cerr))continue;
                const double gdb[3]={m->lat,m->lon,m->h};
                double d[3];
                offset(nz,gdb,d);
                std::printf("| %s | %s | %d | %+.1f | %+.1f | %+.1f |\n",m->code.c_str(),date_text(c).c_str(),n,d[0]*1e3,
                            d[1]*1e3,d[2]*1e3);
            }
        std::printf("\n");
    }

    // ----------------------------------------------------- 6. round trips
    {
        std::printf("## 6. Round trips, and where the model is evaluated\n\n");
        double worst_rt=0,worst_eval=0;
        std::string wr,we;
        for(const Mark &m:marks)
            for(int year:{2005,2016,2023,2026})
            {
                const double t=datum_mjd(year,7,1);
                const double nz[3]={m.lat,m.lon,m.h};
                double xyz[3],back[3];
                if(!nzgd2000_to_itrf2020(model,nz,t,xyz)||!itrf2020_to_nzgd2000(model,xyz,t,back))continue;
                double d[3];
                offset(back,nz,d);
                const double r=std::sqrt(d[0]*d[0]+d[1]*d[1]+d[2]*d[2]);
                if(r>worst_rt){worst_rt=r;wr=m.code+" "+std::to_string(year);}
                //(LINZ evaluates ITRF96 to NZGD2000 at the ITRF96 position:
                //how far that is from evaluating at the NZGD2000 one)
                double a[3],b[3],lat=0,lon=0,h=0,x96[3];
                itrf_to_itrf96(Itrf::Itrf2020,xyz,datum_decimal_year(t),x96);
                grs80_from_ecef(x96,lat,lon,h);
                if(!model.displacement(lon,lat,t,a)||!model.displacement(m.lon,m.lat,t,b))continue;
                const double e=std::sqrt((a[0]-b[0])*(a[0]-b[0])+(a[1]-b[1])*(a[1]-b[1])+(a[2]-b[2])*(a[2]-b[2]));
                if(e>worst_eval){worst_eval=e;we=m.code+" "+std::to_string(year);}
            }
        std::printf("NZGD2000 to ITRF2020 and back, every mark in 2005, 2016, 2023 and 2026: largest %.4f mm (%s).\n\n",
                    worst_rt*1e3,wr.c_str());
        std::printf("The model at the ITRF96 position rather than the NZGD2000 one (LINZ's tools don't iterate): "
                    "largest difference %.4f mm (%s).\n",worst_eval*1e3,we.c_str());
    }
    return 0;
}
