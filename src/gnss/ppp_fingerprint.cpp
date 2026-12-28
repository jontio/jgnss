#include "ppp_fingerprint.h"
#include "build_info.h"
#include "products.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <memory>
#include <utility>

namespace gnss {

// ------------------------------------------------------------------- XXH64

namespace {

constexpr std::uint64_t P1=0x9E3779B185EBCA87ULL;
constexpr std::uint64_t P2=0xC2B2AE3D27D4EB4FULL;
constexpr std::uint64_t P3=0x165667B19E3779F9ULL;
constexpr std::uint64_t P4=0x85EBCA77C2B2AE63ULL;
constexpr std::uint64_t P5=0x27D4EB2F165667C5ULL;

inline std::uint64_t rotl(std::uint64_t x,int r){return (x<<r)|(x>>(64-r));}
//(little-endian whatever the machine: the hash of a file is the same everywhere)
inline std::uint64_t read64(const unsigned char *p)
{
    std::uint64_t v=0;
    for(int i=7;i>=0;i--)v=(v<<8)|p[i];
    return v;
}
inline std::uint32_t read32(const unsigned char *p)
{
    return (std::uint32_t)p[0]|((std::uint32_t)p[1]<<8)|((std::uint32_t)p[2]<<16)|((std::uint32_t)p[3]<<24);
}
inline std::uint64_t round1(std::uint64_t acc,std::uint64_t in)
{
    acc+=in*P2;
    acc=rotl(acc,31);
    return acc*P1;
}
inline std::uint64_t merge(std::uint64_t acc,std::uint64_t v)
{
    acc^=round1(0,v);
    return acc*P1+P4;
}

}

Xxh64::Xxh64(std::uint64_t seed):seed_(seed)
{
    v[0]=seed+P1+P2;
    v[1]=seed+P2;
    v[2]=seed;
    v[3]=seed-P1;
}

void Xxh64::update(const void *data,std::size_t len)
{
    const unsigned char *p=static_cast<const unsigned char*>(data);
    total+=len;
    if(used+len<32)
    {
        if(len)std::memcpy(buf+used,p,len);
        used+=len;
        return;
    }
    if(used)
    {
        const std::size_t take=32-used;
        std::memcpy(buf+used,p,take);
        for(int i=0;i<4;i++)v[i]=round1(v[i],read64(buf+8*i));
        p+=take;
        len-=take;
        used=0;
    }
    while(len>=32)
    {
        v[0]=round1(v[0],read64(p));
        v[1]=round1(v[1],read64(p+8));
        v[2]=round1(v[2],read64(p+16));
        v[3]=round1(v[3],read64(p+24));
        p+=32;
        len-=32;
    }
    if(len)std::memcpy(buf,p,len);
    used=len;
}

std::uint64_t Xxh64::digest() const
{
    std::uint64_t h;
    if(total>=32)
    {
        h=rotl(v[0],1)+rotl(v[1],7)+rotl(v[2],12)+rotl(v[3],18);
        for(int i=0;i<4;i++)h=merge(h,v[i]);
    }
    else h=seed_+P5;
    h+=total;
    const unsigned char *p=buf,*end=buf+used;
    while(p+8<=end)
    {
        h^=round1(0,read64(p));
        h=rotl(h,27)*P1+P4;
        p+=8;
    }
    if(p+4<=end)
    {
        h^=(std::uint64_t)read32(p)*P1;
        h=rotl(h,23)*P2+P3;
        p+=4;
    }
    while(p<end)
    {
        h^=(std::uint64_t)(*p)*P5;
        h=rotl(h,11)*P1;
        p++;
    }
    h^=h>>33;
    h*=P2;
    h^=h>>29;
    h*=P3;
    h^=h>>32;
    return h;
}

std::uint64_t xxh64(const void *data,std::size_t len,std::uint64_t seed)
{
    Xxh64 x(seed);
    x.update(data,len);
    return x.digest();
}

std::string hex64(std::uint64_t h)
{
    char b[20];
    std::snprintf(b,sizeof b,"%016llx",(unsigned long long)h);
    return b;
}

std::string ppp_program_identity(std::string &kind)
{
    const std::string source=build_source,g=build_git;
    if((source=="git")&&!g.empty()&&(g!="unknown"))
    {
        kind="git";
        return "git "+g;
    }
    if((source=="version")&&!g.empty())
    {
        kind="version";
        return "version "+g;
    }
    kind="build time";
    return build_summary()+" (no git commit or VERSION known)";
}

bool xxh64_file(const std::string &path,std::uint64_t &hash,std::uint64_t &bytes,std::string &err)
{
    hash=0;
    bytes=0;
    FILE *f=std::fopen(path.c_str(),"rb");
    if(!f)
    {
        err="can't open "+path;
        return false;
    }
    Xxh64 x;
    std::unique_ptr<unsigned char[]> b(new unsigned char[1<<20]);
    std::size_t n=0;
    while((n=std::fread(b.get(),1,1<<20,f))>0)
    {
        x.update(b.get(),n);
        bytes+=n;
    }
    const bool bad=std::ferror(f)!=0;
    std::fclose(f);
    if(bad)
    {
        err="can't read "+path;
        return false;
    }
    hash=x.digest();
    return true;
}

// ------------------------------------------------------------- the inputs

bool PppInput::operator==(const PppInput &o) const
{
    return (what==o.what)&&(is_file==o.is_file)&&(file==o.file)&&(bytes==o.bytes)&&(xxh64==o.xxh64)&&
           (name==o.name)&&(value==o.value);
}

void PppFingerprint::add_file(const std::string &what,const std::string &path)
{
    PppInput in;
    in.what=what;
    in.is_file=true;
    if(!path.empty())in.file=std::filesystem::path(path).filename().string();
    std::error_code ec;
    if(!path.empty()&&std::filesystem::is_regular_file(path,ec)&&!ec)
    {
        std::uint64_t h=0,n=0;
        std::string err;
        if(xxh64_file(path,h,n,err))
        {
            in.bytes=(long long)n;
            in.xxh64=hex64(h);
        }
    }
    inputs.push_back(in);
}

void PppFingerprint::add_value(const std::string &what,const std::string &name,const std::string &value)
{
    PppInput in;
    in.what=what;
    in.name=name;
    in.value=value;
    inputs.push_back(in);
}

std::string PppFingerprint::hash() const
{
    //(each input's fields, separated by unit separators, each input ended
    //by a record separator: no two lists give the same text)
    Xxh64 x;
    const std::string head="ppp-fingerprint "+std::to_string(version)+"\x1e";
    x.update(head.data(),head.size());
    for(const PppInput &in:inputs)
    {
        const std::string t=in.what+"\x1f"+(in.is_file?"f":"v")+"\x1f"+in.file+"\x1f"+std::to_string(in.bytes)+"\x1f"+
                            in.xxh64+"\x1f"+in.name+"\x1f"+in.value+"\x1e";
        x.update(t.data(),t.size());
    }
    return hex64(x.digest());
}

std::vector<const PppInput*> PppFingerprint::of(const std::string &what) const
{
    std::vector<const PppInput*> v;
    for(const PppInput &in:inputs)if(in.what==what)v.push_back(&in);
    return v;
}

namespace {

std::string jstr(const std::string &s)
{
    std::string o="\"";
    for(unsigned char c:s)
    {
        if(c=='"'||c=='\\'){o+='\\';o+=(char)c;}
        else if(c=='\n')o+="\\n";
        else if(c=='\r')o+="\\r";
        else if(c=='\t')o+="\\t";
        else if(c<0x20){char b[8];std::snprintf(b,sizeof b,"\\u%04x",(unsigned)c);o+=b;}
        else o+=(char)c;
    }
    o+='"';
    return o;
}

}

std::string PppFingerprint::json() const
{
    //(one input a line, so the RESULT shows the list as it is)
    std::string j="{\"version\": "+std::to_string(version)+", \"hash\": "+jstr(hash())+", \"computed\": "+
                  jstr(computed)+", \"antenna_behind\": "+(antenna_behind?"true":"false")+", \"inputs\": [";
    for(size_t i=0;i<inputs.size();i++)
    {
        const PppInput &in=inputs[i];
        j+=(i?",\n  ":"\n  ");
        if(in.is_file)
        {
            j+="{\"what\": "+jstr(in.what)+", \"file\": "+jstr(in.file)+", \"bytes\": "+std::to_string(in.bytes);
            if(!in.xxh64.empty())j+=", \"xxh64\": "+jstr(in.xxh64);
            j+="}";
        }
        else j+="{\"what\": "+jstr(in.what)+", \"name\": "+jstr(in.name)+", \"value\": "+jstr(in.value)+"}";
    }
    j+="]}";
    return j;
}

// --------------------------------------------------- reading it back again

namespace {

//(a small JSON reader for the RESULT's "fingerprint": objects, arrays,
//strings, numbers, true, false, null; nested at most 64 deep)
struct JVal
{
    enum Type {Null,Bool,Num,Str,Arr,Obj} type=Null;
    bool b=false;
    double n=0;
    std::string s;
    std::vector<JVal> a;
    std::vector<std::pair<std::string,JVal>> o;
    const JVal *get(const std::string &k) const
    {
        for(const auto &p:o)if(p.first==k)return &p.second;
        return nullptr;
    }
};

struct JReader
{
    const std::string &t;
    size_t i=0;
    explicit JReader(const std::string &text):t(text){}
    void ws(){while(i<t.size()&&(t[i]==' '||t[i]=='\t'||t[i]=='\r'||t[i]=='\n'))i++;}
    static void utf8(std::string &o,unsigned cp)
    {
        if(cp<0x80)o+=(char)cp;
        else if(cp<0x800){o+=(char)(0xC0|(cp>>6));o+=(char)(0x80|(cp&0x3F));}
        else if(cp<0x10000){o+=(char)(0xE0|(cp>>12));o+=(char)(0x80|((cp>>6)&0x3F));o+=(char)(0x80|(cp&0x3F));}
        else
        {
            o+=(char)(0xF0|(cp>>18));
            o+=(char)(0x80|((cp>>12)&0x3F));
            o+=(char)(0x80|((cp>>6)&0x3F));
            o+=(char)(0x80|(cp&0x3F));
        }
    }
    bool hex4(unsigned &v)
    {
        if(i+4>t.size())return false;
        v=0;
        for(int k=0;k<4;k++)
        {
            const char c=t[i++];
            v<<=4;
            if(c>='0'&&c<='9')v|=(unsigned)(c-'0');
            else if(c>='a'&&c<='f')v|=(unsigned)(c-'a'+10);
            else if(c>='A'&&c<='F')v|=(unsigned)(c-'A'+10);
            else return false;
        }
        return true;
    }
    bool str(std::string &o)
    {
        if(i>=t.size()||t[i]!='"')return false;
        i++;
        o.clear();
        while(i<t.size())
        {
            const char c=t[i++];
            if(c=='"')return true;
            if(c!='\\'){o+=c;continue;}
            if(i>=t.size())return false;
            const char e=t[i++];
            if(e=='n')o+='\n';
            else if(e=='t')o+='\t';
            else if(e=='r')o+='\r';
            else if(e=='b')o+='\b';
            else if(e=='f')o+='\f';
            else if(e=='u')
            {
                unsigned cp=0;
                if(!hex4(cp))return false;
                if((cp>=0xD800)&&(cp<0xDC00)&&(i+1<t.size())&&(t[i]=='\\')&&(t[i+1]=='u'))
                {
                    i+=2;
                    unsigned lo=0;
                    if(!hex4(lo))return false;
                    if((lo>=0xDC00)&&(lo<0xE000))cp=0x10000+((cp-0xD800)<<10)+(lo-0xDC00);
                }
                utf8(o,cp);
            }
            else o+=e;
        }
        return false;
    }
    bool val(JVal &v,int depth)
    {
        if(depth>64)return false;
        ws();
        if(i>=t.size())return false;
        const char c=t[i];
        if(c=='{')
        {
            v.type=JVal::Obj;
            i++;
            ws();
            if(i<t.size()&&t[i]=='}'){i++;return true;}
            while(true)
            {
                ws();
                std::string k;
                if(!str(k))return false;
                ws();
                if(i>=t.size()||t[i]!=':')return false;
                i++;
                JVal x;
                if(!val(x,depth+1))return false;
                v.o.emplace_back(std::move(k),std::move(x));
                ws();
                if(i<t.size()&&t[i]==','){i++;continue;}
                if(i<t.size()&&t[i]=='}'){i++;return true;}
                return false;
            }
        }
        if(c=='[')
        {
            v.type=JVal::Arr;
            i++;
            ws();
            if(i<t.size()&&t[i]==']'){i++;return true;}
            while(true)
            {
                JVal x;
                if(!val(x,depth+1))return false;
                v.a.push_back(std::move(x));
                ws();
                if(i<t.size()&&t[i]==','){i++;continue;}
                if(i<t.size()&&t[i]==']'){i++;return true;}
                return false;
            }
        }
        if(c=='"'){v.type=JVal::Str;return str(v.s);}
        if(t.compare(i,4,"true")==0){v.type=JVal::Bool;v.b=true;i+=4;return true;}
        if(t.compare(i,5,"false")==0){v.type=JVal::Bool;v.b=false;i+=5;return true;}
        if(t.compare(i,4,"null")==0){v.type=JVal::Null;i+=4;return true;}
        //(a number)
        const size_t from=i;
        while(i<t.size()&&(std::strchr("+-0123456789.eE",t[i])!=nullptr))i++;
        if(i==from)return false;
        const std::string num=t.substr(from,i-from);
        char *end=nullptr;
        v.type=JVal::Num;
        v.n=std::strtod(num.c_str(),&end);
        return (end!=nullptr)&&(*end=='\0');
    }
};

}

bool ppp_fingerprint_from_result(const std::string &json,PppFingerprint &fp)
{
    fp=PppFingerprint();
    //(only the fingerprint's own object is read: found by its key, the
    //RESULT's last, so the rest isn't parsed. A list that isn't whole, or
    //whose hash isn't its own, is no fingerprint: the day is computed)
    const std::string key="\"fingerprint\":";
    const size_t at=json.rfind(key);
    if(at==std::string::npos)return false;
    JReader r(json);
    r.i=at+key.size();
    JVal v;
    if(!r.val(v,0)||(v.type!=JVal::Obj))return false;
    const JVal *ver=v.get("version"),*hash=v.get("hash"),*inputs=v.get("inputs");
    if(!ver||(ver->type!=JVal::Num)||!hash||(hash->type!=JVal::Str)||!inputs||(inputs->type!=JVal::Arr))return false;
    PppFingerprint f;
    f.version=(int)ver->n;
    if(const JVal *x=v.get("computed"))if(x->type==JVal::Str)f.computed=x->s;
    if(const JVal *x=v.get("antenna_behind"))if(x->type==JVal::Bool)f.antenna_behind=x->b;
    for(const JVal &e:inputs->a)
    {
        if(e.type!=JVal::Obj)return false;
        PppInput in;
        const JVal *what=e.get("what");
        if(!what||(what->type!=JVal::Str))return false;
        in.what=what->s;
        if(const JVal *file=e.get("file"))
        {
            if(file->type!=JVal::Str)return false;
            in.is_file=true;
            in.file=file->s;
            const JVal *bytes=e.get("bytes");
            if(!bytes||(bytes->type!=JVal::Num))return false;
            in.bytes=(long long)bytes->n;
            if(const JVal *h=e.get("xxh64"))if(h->type==JVal::Str)in.xxh64=h->s;
        }
        else
        {
            const JVal *name=e.get("name"),*value=e.get("value");
            if(!name||(name->type!=JVal::Str)||!value||(value->type!=JVal::Str))return false;
            in.name=name->s;
            in.value=value->s;
        }
        f.inputs.push_back(in);
    }
    //(a list that doesn't give its own hash isn't the one it was written
    //with: not used)
    if(f.hash()!=hash->s)return false;
    f.present=true;
    fp=f;
    return true;
}

namespace {

bool datum_kind(const std::string &what)
{
    return (what==ppp_input::deformation_model)||(what==ppp_input::geoid)||(what==ppp_input::datums);
}

}

bool ppp_same_inputs(const PppFingerprint &a,const PppFingerprint &b,bool datums)
{
    if(!a.present&&a.inputs.empty())return false;
    if(!b.present&&b.inputs.empty())return false;
    if(a.version!=b.version)return false;
    std::vector<const PppInput*> x,y;
    for(const PppInput &in:a.inputs)if(datums||!datum_kind(in.what))x.push_back(&in);
    for(const PppInput &in:b.inputs)if(datums||!datum_kind(in.what))y.push_back(&in);
    if(x.size()!=y.size())return false;
    for(size_t i=0;i<x.size();i++)if(*x[i]!=*y[i])return false;
    return true;
}

// ------------------------------------------------------------ what changed

namespace {

std::string size_text(long long b)
{
    char t[32];
    if(b>=1000000)std::snprintf(t,sizeof t,"%.2f MB",b/1e6);
    else if(b>=1000)std::snprintf(t,sizeof t,"%.1f kB",b/1e3);
    else std::snprintf(t,sizeof t,"%lld bytes",b);
    return t;
}

const char *const kMonths[12]={"Jan","Feb","Mar","Apr","May","Jun","Jul","Aug","Sep","Oct","Nov","Dec"};

//(a product's run, its name's YYYYDDDhhmm, as "7 Dec 2026 07:00 UTC" (the
//runs are named on their GPS hour, as the GUI says them); empty when the
//name has none)
std::string run_text(const std::string &file)
{
    const std::string st=product_run_stamp(file);
    if(st.size()!=11)return std::string();
    const int y=std::atoi(st.substr(0,4).c_str()),doy=std::atoi(st.substr(4,3).c_str());
    const int h=std::atoi(st.substr(7,2).c_str()),mi=std::atoi(st.substr(9,2).c_str());
    static const int ml[12]={31,28,31,30,31,30,31,31,30,31,30,31};
    int d=doy,m=0;
    while(m<12)
    {
        const int n=ml[m]+(((m==1)&&(((y%4==0)&&(y%100!=0))||(y%400==0)))?1:0);
        if(d<=n)break;
        d-=n;
        m++;
    }
    if(m>=12)return std::string();
    char b[48];
    std::snprintf(b,sizeof b,"%d %s %d %02d:%02d UTC",d,kMonths[m],y,h,mi);
    return b;
}

const PppInput *first_of(const PppFingerprint &f,const std::string &what)
{
    for(const PppInput &in:f.inputs)if(in.what==what)return &in;
    return nullptr;
}

std::string value_of(const PppFingerprint &f,const std::string &what,const std::string &name)
{
    for(const PppInput &in:f.inputs)if((in.what==what)&&(in.name==name))return in.value;
    return std::string();
}

//(one file's change, said: "the clocks X were replaced (the same name, new
//contents)", "the Earth rotation file is there now (X)")
std::string file_change(const char *label,const PppInput *o,const PppInput *n)
{
    if(!o&&!n)return std::string();
    if(!o||!o->there())
    {
        if(n&&n->there())return std::string("the ")+label+" is there now ("+n->file+")";
        return std::string();
    }
    if(!n||!n->there())return std::string("the ")+label+" is gone ("+o->file+")";
    if(o->file!=n->file)return std::string("the ")+label+" is another file: "+n->file+" (was "+o->file+")";
    if(o->xxh64!=n->xxh64||o->bytes!=n->bytes)
        return std::string("the ")+label+" "+n->file+" has changed (the same name, new contents)";
    return std::string();
}

}

std::string ppp_inputs_changed(const PppFingerprint &old,const PppFingerprint &now,const std::string &when)
{
    std::vector<std::string> said;
    const std::string since=when.empty()?std::string():" since the result of "+when;
    //(the observations first: the usual reason, today's file growing)
    {
        const PppInput *o=first_of(old,ppp_input::observations),*n=first_of(now,ppp_input::observations);
        if(o&&n)
        {
            if(o->file!=n->file)said.push_back("other observations: "+n->file+" (was "+o->file+")");
            else if(!o->there()&&n->there())said.push_back("the observations are there now");
            else if(o->there()&&n->there())
            {
                if(o->bytes<n->bytes)
                    said.push_back("the observations have grown"+since+" ("+size_text(o->bytes)+" to "+size_text(n->bytes)+")");
                else if(o->bytes>n->bytes)
                    said.push_back("the observations have shrunk"+since+" ("+size_text(o->bytes)+" to "+size_text(n->bytes)+")");
                else if(o->xxh64!=n->xxh64)
                    said.push_back("the observations have changed"+since+" (the same size, other contents)");
            }
        }
        std::vector<PppInput> op,np;
        for(const PppInput *p:old.of(ppp_input::observations_piece))op.push_back(*p);
        for(const PppInput *p:now.of(ppp_input::observations_piece))np.push_back(*p);
        if(op!=np)said.push_back("the day's earlier pieces of observations (.partN) have changed");
    }
    //(the products: another set, a newer run, a file replaced or now there)
    const std::string oset=value_of(old,ppp_input::option,"set"),nset=value_of(now,ppp_input::option,"set");
    bool products_said=false;
    if(!oset.empty()&&!nset.empty()&&(oset!=nset))
    {
        said.push_back("other products: the "+nset+" set (was "+oset+")");
        products_said=true;
    }
    {
        const PppInput *o=first_of(old,ppp_input::orbits),*n=first_of(now,ppp_input::orbits);
        if(o&&n&&o->there()&&n->there()&&(o->file!=n->file))
        {
            const std::string ro=run_text(o->file),rn=run_text(n->file);
            if(!ro.empty()&&!rn.empty()&&(ro!=rn))
            {
                if(!products_said)
                    said.push_back(std::string((product_run_stamp(n->file)>product_run_stamp(o->file))?"a newer run":"another run")+
                                   ": the "+rn+" run (was the "+ro+" run)");
                products_said=true;
            }
        }
        const struct {const char *what,*label;} kinds[]=
        {
            {ppp_input::orbits,"orbits"},
            {ppp_input::clocks,"clocks"},
            {ppp_input::erp,"Earth rotation file"},
            {ppp_input::biases,"code biases"},
            {ppp_input::biases_dsb,"CAS delays between signals"}
        };
        for(const auto &k:kinds)
        {
            const PppInput *a=first_of(old,k.what),*b=first_of(now,k.what);
            //(a file of the new run or set already said)
            if(products_said&&a&&b&&a->there()&&b->there()&&(a->file!=b->file))continue;
            const std::string t=file_change(k.label,a,b);
            if(!t.empty())said.push_back(t);
        }
    }
    //(the neighbouring days' orbits merged around the day's: the day after's
    //comes out a day or so later)
    {
        std::vector<PppInput> oa,na;
        for(const PppInput *p:old.of(ppp_input::orbits_neighbour))oa.push_back(*p);
        for(const PppInput *p:now.of(ppp_input::orbits_neighbour))na.push_back(*p);
        if(!products_said&&(oa!=na))
        {
            std::string added;
            for(const PppInput &f:na)
            {
                if(!f.there())continue;
                bool had=false;
                for(const PppInput &g:oa)had|=(g.there()&&(g.file==f.file));
                if(!had)added+=(added.empty()?"":", ")+f.file;
            }
            if(!added.empty())said.push_back("a neighbouring day's orbits are there now ("+added+")");
            else said.push_back("the neighbouring days' orbits have changed");
        }
    }
    //(the antenna file, the GPT3 grid, LINZ's files)
    {
        const struct {const char *what,*label;} kinds[]=
        {
            {ppp_input::antenna_file,"antenna file"},
            {ppp_input::gpt3,"troposphere grid (GPT3)"},
            {ppp_input::deformation_model,"deformation model"},
            {ppp_input::geoid,"geoid"}
        };
        for(const auto &k:kinds)
        {
            const std::string t=file_change(k.label,first_of(old,k.what),first_of(now,k.what));
            if(!t.empty())said.push_back(t);
        }
        const PppInput *o=first_of(old,ppp_input::datums),*n=first_of(now,ppp_input::datums);
        if(o&&n&&(o->value!=n->value))said.push_back("the datums: "+n->value+" (was "+o->value+")");
    }
    //(the program itself)
    {
        const PppInput *o=first_of(old,ppp_input::build),*n=first_of(now,ppp_input::build);
        if(o&&n&&((o->value!=n->value)||(o->name!=n->name)))
            said.push_back("another gnss_ppp: "+n->value+" (the result's: "+o->value+")");
    }
    //(the options, each that changed)
    {
        std::string opts;
        std::vector<std::string> names;
        for(const PppFingerprint *f:{&old,&now})
            for(const PppInput &in:f->inputs)
                if(in.what==ppp_input::option)
                {
                    bool seen=false;
                    for(const std::string &x:names)seen|=(x==in.name);
                    if(!seen)names.push_back(in.name);
                }
        for(const std::string &nm:names)
        {
            if(nm=="set")continue;
            const std::string a=value_of(old,ppp_input::option,nm),b=value_of(now,ppp_input::option,nm);
            if(a==b)continue;
            opts+=(opts.empty()?"":", ")+nm+" "+(a.empty()?std::string("(not said)"):a)+" to "+(b.empty()?std::string("(not said)"):b);
        }
        if(!opts.empty())said.push_back("the options: "+opts);
    }
    if(said.empty()&&!ppp_same_inputs(old,now))said.push_back("the inputs have changed");
    std::string t;
    for(size_t i=0;i<said.size();i++)t+=(i?"; ":"")+said[i];
    return t;
}

// ------------------------------------------------------------------- times

std::string ppp_when_text(const std::string &iso_utc)
{
    int y=0,mo=0,d=0,h=0,mi=0,s=0;
    if((std::sscanf(iso_utc.c_str(),"%d-%d-%dT%d:%d:%d",&y,&mo,&d,&h,&mi,&s)!=6)||(mo<1)||(mo>12))return iso_utc;
    char b[48];
    std::snprintf(b,sizeof b,"%d %s %d %02d:%02d UTC",d,kMonths[mo-1],y,h,mi);
    return b;
}

namespace {

std::string iso_of(std::time_t t)
{
    std::tm g{};
#ifdef _WIN32
    gmtime_s(&g,&t);
#else
    gmtime_r(&t,&g);
#endif
    char b[32];
    std::strftime(b,sizeof b,"%Y-%m-%dT%H:%M:%SZ",&g);
    return b;
}

}

std::string ppp_utc_now()
{
    return iso_of(std::time(nullptr));
}

std::string ppp_file_time_utc(const std::string &path)
{
    std::error_code ec;
    const auto ft=std::filesystem::last_write_time(path,ec);
    if(ec)return std::string();
    //(the file clock's offset from the system clock now: C++17 has no clock_cast)
    const auto sys=std::chrono::system_clock::now()+
        std::chrono::duration_cast<std::chrono::system_clock::duration>(ft-std::filesystem::file_time_type::clock::now());
    return iso_of(std::chrono::system_clock::to_time_t(sys));
}

}
