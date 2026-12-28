#include "geotiff.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <new>
#include <sstream>

#ifdef GNSS_HAVE_ZLIB
#include <zlib.h>
#endif

namespace gnss {

namespace {

const double kNaN=std::numeric_limits<double>::quiet_NaN();

//(a double as the nearest float, past float's range an infinity: how PROJ
//compares a node with the nodata value, both as floats)
float single(double d)
{
    const double big=(double)std::numeric_limits<float>::max();
    if(d>big)return std::numeric_limits<float>::infinity();
    if(d<-big)return -std::numeric_limits<float>::infinity();
    return static_cast<float>(d);
}

//(TIFF's field types and their sizes in bytes; 0: not one)
int type_size(unsigned t)
{
    switch(t)
    {
    case 1:case 2:case 6:case 7:return 1;    //(BYTE ASCII SBYTE UNDEFINED)
    case 3:case 8:return 2;                  //(SHORT SSHORT)
    case 4:case 9:case 11:case 13:return 4;  //(LONG SLONG FLOAT IFD)
    case 5:case 10:case 12:return 8;         //(RATIONAL SRATIONAL DOUBLE)
    case 16:case 17:case 18:return 8;        //(LONG8 SLONG8 IFD8, BigTIFF's)
    }
    return 0;
}

bool host_big_endian()
{
    const unsigned short one=1;
    unsigned char b[2];
    std::memcpy(b,&one,2);
    return b[0]==0;
}

std::string trimmed(const std::string &s)
{
    const size_t a=s.find_first_not_of(" \t\r\n");
    if(a==std::string::npos)return std::string();
    const size_t b=s.find_last_not_of(" \t\r\n");
    return s.substr(a,b-a+1);
}

//(an XML text's five entities)
std::string unescape_xml(const std::string &s)
{
    std::string o;
    for(size_t i=0;i<s.size();)
    {
        if(s[i]=='&')
        {
            static const char *ent[5][2]={{"&amp;","&"},{"&lt;","<"},{"&gt;",">"},{"&quot;","\""},{"&apos;","'"}};
            bool done=false;
            for(const auto &e:ent)
                if(s.compare(i,std::strlen(e[0]),e[0])==0)
                {
                    o+=e[1];
                    i+=std::strlen(e[0]);
                    done=true;
                    break;
                }
            if(done)continue;
        }
        o+=s[i++];
    }
    return o;
}

//(an attribute's value in an XML start tag's text, empty if absent)
std::string attribute(const std::string &tag,const char *name)
{
    const std::string key=std::string(name)+"=";
    size_t at=0;
    while((at=tag.find(key,at))!=std::string::npos)
    {
        //(a whole word: not the end of a longer name)
        if((at>0)&&!std::isspace((unsigned char)tag[at-1])){at++;continue;}
        const size_t q=at+key.size();
        if(q>=tag.size())return std::string();
        const char quote=tag[q];
        if((quote!='"')&&(quote!='\''))return std::string();
        const size_t e=tag.find(quote,q+1);
        if(e==std::string::npos)return std::string();
        return unescape_xml(tag.substr(q+1,e-q-1));
    }
    return std::string();
}

bool parse_number(const std::string &s,double &v)
{
    const std::string t=trimmed(s);
    if(t.empty())return false;
    char *end=nullptr;
    v=std::strtod(t.c_str(),&end);
    return end&&(*end=='\0');
}

//(the tags parse() reads; no other is decoded. A file of 4,096 tags all
//pointing at one 256 KB block (311 KB in all), each value decoded at 16
//bytes, asked for 16 GB)
bool tag_read(unsigned tag)
{
    switch(tag)
    {
    case 254:case 256:case 257:case 258:case 259:case 270:case 273:case 277:case 278:case 279:case 284:
    case 306:case 317:case 322:case 323:case 324:case 325:case 339:
    case 33432:case 33550:case 33922:case 34264:case 34735:case 42112:case 42113:
        return true;
    }
    return false;
}

//(the strips' and tiles' offsets and byte counts: kept exactly, as integers;
//every other tag's numbers as doubles)
bool tag_exact(unsigned tag)
{
    return (tag==273)||(tag==279)||(tag==324)||(tag==325);
}

//(a longitude as a grid's columns have it: whole turns added up to the
//first value at or past the west edge less TOL, or taken off down to the
//east edge plus TOL while that stays at or past the west edge. The loops
//that did it a turn at a time never ended for a tie point or a longitude of
//1e20 (adding 360 to it changes nothing): fmod first, then a step each, the
//same value the loops gave for any longitude within a turn of 0)
double into_columns(double lon,double west,double east,double tol)
{
    const double lo=west-tol,hi=east+tol;
    double x=std::fmod(lon,360.0);      //(exact: LON itself within a turn of 0)
    if(x<lo)x+=360.0*std::ceil((lo-x)/360.0);
    if(x>hi)
    {
        const double down=std::min(std::ceil((x-hi)/360.0),std::floor((x-lo)/360.0));
        if(down>0)x-=360.0*down;
    }
    return x;
}

}

// ------------------------------------------------------------- LZW, rows

bool tiff_lzw_decode(const std::string &in,size_t want,std::string &out,std::string &err)
{
    out.assign(want,'\0');
    //(the old, LSB-first LZW of TIFF 5's day starts 0x00 0x01)
    if((in.size()>=2)&&((unsigned char)in[0]==0x00)&&((unsigned char)in[1]&0x01))
    {
        err="old-style (TIFF 5) LZW isn't supported";
        return false;
    }
    static const int kClear=256,kEoi=257,kMax=4096;
    std::vector<int> prefix(kMax,-1);
    std::vector<unsigned char> suffix(kMax,0),first(kMax,0);
    std::vector<int> length(kMax,0);
    for(int i=0;i<256;i++){suffix[i]=(unsigned char)i;first[i]=(unsigned char)i;length[i]=1;}
    int next=258,width=9,prev=-1;
    size_t pos=0;                  //(bytes written)
    unsigned long long bitbuf=0;
    int bits=0;
    size_t at=0;
    std::vector<unsigned char> stack;
    auto emit=[&](int code)->bool
    {
        //(the string a code stands for, written from its end back)
        const int n=length[code];
        if(pos+(size_t)n>want)
        {
            //(more than the block holds: keep what fits, as libtiff does,
            //and stop)
            stack.assign((size_t)n,0);
            int c=code;
            for(int k=n-1;k>=0;k--){stack[(size_t)k]=suffix[c];c=prefix[c];}
            for(int k=0;k<n&&pos<want;k++)out[pos++]=(char)stack[(size_t)k];
            return false;
        }
        int c=code;
        for(int k=n-1;k>=0;k--)
        {
            out[pos+(size_t)k]=(char)suffix[c];
            c=prefix[c];
        }
        pos+=(size_t)n;
        return true;
    };
    while(true)
    {
        while(bits<width)
        {
            if(at>=in.size())
            {
                //(the stream ran out before its end code: what came is
                //kept, as libtiff's decoder does)
                return true;
            }
            bitbuf=(bitbuf<<8)|(unsigned char)in[at++];
            bits+=8;
        }
        const int code=(int)((bitbuf>>(bits-width))&((1u<<width)-1));
        bits-=width;
        if(code==kEoi)return true;
        if(code==kClear)
        {
            next=258;
            width=9;
            prev=-1;
            continue;
        }
        if(prev<0)
        {
            if(code>255)
            {
                err="LZW: a code that isn't a byte after a clear";
                return false;
            }
            if(!emit(code))return true;
            prev=code;
            continue;
        }
        //(a code in the table: its string, and the previous one's with its
        //first byte added; the code about to be added (KwKwK): the
        //previous string with its own first byte, added and then written)
        const bool known=(code<next);
        if(!known&&(code!=next||next>=kMax))
        {
            err="LZW: a code past the table's end";
            return false;
        }
        if(known&&length[code]==0)
        {
            err="LZW: a code not in the table";
            return false;
        }
        const int add_first=known?first[code]:first[prev];
        if(known&&!emit(code))return true;
        if(next<kMax)
        {
            prefix[next]=prev;
            suffix[next]=(unsigned char)add_first;
            first[next]=first[prev];
            length[next]=length[prev]+1;
            next++;
        }
        if(!known&&!emit(code))return true;
        //(TIFF's early change: one code before the table's size needs it)
        if(next==511)width=10;
        else if(next==1023)width=11;
        else if(next==2047)width=12;
        prev=code;
    }
}

void tiff_undo_predictor(unsigned char *row,int predictor,size_t count,int bytes,int spp,bool big)
{
    const bool swap=(big!=host_big_endian())&&(bytes>1);
    if(predictor==3)
    {
        //(Adobe's floating-point predictor: the row's bytes differenced
        //with a stride of a node's samples, and each value's bytes put in
        //planes, the most significant first; undone into the host's order)
        const size_t cc=count*(size_t)bytes;
        const size_t stride=(size_t)std::max(1,spp);
        for(size_t i=stride;i<cc;i++)row[i]=(unsigned char)(row[i]+row[i-stride]);
        std::vector<unsigned char> tmp(row,row+cc);
        const bool hb=host_big_endian();
        for(size_t c=0;c<count;c++)
            for(int b=0;b<bytes;b++)
                row[(size_t)bytes*c+(size_t)b]=hb?tmp[(size_t)b*count+c]:tmp[(size_t)(bytes-b-1)*count+c];
        return;
    }
    if(swap)
        for(size_t c=0;c<count;c++)std::reverse(row+c*(size_t)bytes,row+(c+1)*(size_t)bytes);
    if(predictor!=2)return;
    //(horizontal differencing: each value less the one a node before it,
    //on the values as unsigned integers of their size (a float's bits too,
    //as libtiff does), wrapping)
    const size_t stride=(size_t)std::max(1,spp);
    for(size_t c=stride;c<count;c++)
    {
        unsigned char *p=row+c*(size_t)bytes,*q=row+(c-stride)*(size_t)bytes;
        switch(bytes)
        {
        case 1:p[0]=(unsigned char)(p[0]+q[0]);break;
        case 2:{unsigned short a,b;std::memcpy(&a,p,2);std::memcpy(&b,q,2);a=(unsigned short)(a+b);std::memcpy(p,&a,2);break;}
        case 4:{unsigned int a,b;std::memcpy(&a,p,4);std::memcpy(&b,q,4);a+=b;std::memcpy(p,&a,4);break;}
        case 8:{unsigned long long a,b;std::memcpy(&a,p,8);std::memcpy(&b,q,8);a+=b;std::memcpy(p,&a,8);break;}
        }
    }
}

// ------------------------------------------------------------------- IFDs

//(a grid's layout in the file: its tiles or strips)
struct GeoTiff::Ifd
{
    int bits=0,format=1;        //(bits a sample; 1 unsigned, 2 signed, 3 float)
    int compression=1,predictor=1,planar=1;
    bool tiled=false;           //(tiles, each whole; else strips, the last of them short)
    bool bottom_up=false;       //(its rows run north: the grid's row r is the file's height-1-r)
    int block_w=0,block_h=0;    //(a tile's size, or a strip's: the width and its rows)
    int across=0,down=0;        //(blocks across and down a plane)
    std::vector<unsigned long long> offsets,counts;
    int bytes() const {return bits/8;}
};

//(one tile or strip, decoded: the host's byte order, the predictor undone)
struct GeoTiff::Block
{
    std::vector<unsigned char> data;
    int w=0,h=0,spp=1;          //(its values: rows of w nodes, spp samples each)
};

GeoTiff::GeoTiff()=default;
GeoTiff::~GeoTiff()=default;

bool GeoTiff::read_bytes(unsigned long long at,unsigned long long n,std::string &out,std::string &err) const
{
    if((at>file_size_)||(n>file_size_-at))
    {
        err=name_+": an offset past the file's end";
        return false;
    }
    if(in_memory_)
    {
        out.assign(bytes_,(size_t)at,(size_t)n);
        return true;
    }
    std::ifstream f(path_,std::ios::binary);
    if(!f)
    {
        err="can't open "+path_;
        return false;
    }
    f.seekg((std::streamoff)at);
    out.assign((size_t)n,'\0');
    if(n&&!f.read(&out[0],(std::streamsize)n))
    {
        err=name_+": can't read "+std::to_string(n)+" bytes at "+std::to_string(at);
        return false;
    }
    return true;
}

bool GeoTiff::open(const std::string &path,std::string &err)
{
    grids_.clear();
    ifds_.clear();
    blocks_.clear();
    cached_bytes_=0;
    in_memory_=false;
    bytes_.clear();
    path_=path;
    const size_t s=path.find_last_of("/\\");
    name_=(s==std::string::npos)?path:path.substr(s+1);
    std::ifstream f(path,std::ios::binary|std::ios::ate);
    if(!f)
    {
        err="can't open "+path;
        return false;
    }
    file_size_=(unsigned long long)f.tellg();
    if(parse_whole(err))return true;
    //(nothing half read kept: a file that fails is no grid at all)
    grids_.clear();
    ifds_.clear();
    return false;
}

bool GeoTiff::parse_whole(std::string &err)
{
    try
    {
        return parse(err);
    }
    catch(const std::bad_alloc &)
    {
        //(what a file asks for is bounded by its size (parse), but a big
        //file on a small computer may still not fit: a refusal, never an
        //end to the program)
        err=name_+": not enough memory to read its tags";
        return false;
    }
}

bool GeoTiff::open_memory(const std::string &bytes,const std::string &name,std::string &err)
{
    grids_.clear();
    ifds_.clear();
    blocks_.clear();
    cached_bytes_=0;
    in_memory_=true;
    bytes_=bytes;
    path_.clear();
    name_=name;
    file_size_=bytes_.size();
    if(parse_whole(err))return true;
    //(nothing half read kept: a file that fails is no grid at all)
    grids_.clear();
    ifds_.clear();
    return false;
}

bool GeoTiff::parse(std::string &err)
{
    copyright_.clear();
    description_.clear();
    datetime_.clear();
    std::string head;
    if(file_size_<8||!read_bytes(0,std::min<unsigned long long>(16,file_size_),head,err))
    {
        if(err.empty())err=name_+": too short to be a TIFF";
        return false;
    }
    if(head.compare(0,2,"II")==0)big_endian_=false;
    else if(head.compare(0,2,"MM")==0)big_endian_=true;
    else
    {
        err=name_+" isn't a TIFF (no II or MM)";
        return false;
    }
    const bool swap=(big_endian_!=host_big_endian());
    auto u16=[&](const unsigned char *p)->unsigned
    {
        return swap?((unsigned)p[0]<<8|p[1]):((unsigned)p[1]<<8|p[0]);
    };
    auto u32=[&](const unsigned char *p)->unsigned long long
    {
        unsigned long long v=0;
        for(int i=0;i<4;i++)v|=(unsigned long long)p[i]<<(8*(swap?3-i:i));
        return v;
    };
    auto u64=[&](const unsigned char *p)->unsigned long long
    {
        unsigned long long v=0;
        for(int i=0;i<8;i++)v|=(unsigned long long)p[i]<<(8*(swap?7-i:i));
        return v;
    };
    //(the host is little-endian on every machine this runs on, but say so
    //in the arithmetic: "swap" is the file against the host)
    const unsigned char *h=(const unsigned char *)head.data();
    const unsigned version=u16(h+2);
    unsigned long long first=0;
    if(version==42)
    {
        bigtiff_=false;
        first=u32(h+4);
    }
    else if(version==43)
    {
        if(head.size()<16||u16(h+4)!=8||u16(h+6)!=0)
        {
            err=name_+": a BigTIFF header this reader doesn't know";
            return false;
        }
        bigtiff_=true;
        first=u64(h+8);
    }
    else
    {
        err=name_+": TIFF version "+std::to_string(version)+" isn't 42 or 43";
        return false;
    }
    //(each IFD, until the chain ends; a loop or too many is damage. What
    //the IFDs and the tags' values take from the file, together, is held
    //to twice its size (and a MB): a whole file's never overlap, and so
    //never come to more than the file; a file whose tags point at the same
    //bytes again and again could make every one of its IFDs read it all)
    std::vector<unsigned long long> seen;
    unsigned long long at=first;
    int index=0;
    const unsigned long long budget=2*file_size_+(1ull<<20);
    unsigned long long spent=0;
    auto take=[&](unsigned long long from,unsigned long long n,std::string &out)->bool
    {
        if(n>budget-spent)
        {
            err=name_+": its IFDs and tags ask for more than twice the file's "+std::to_string(file_size_)+
                " bytes: damaged, or made to use up memory";
            return false;
        }
        spent+=n;
        return read_bytes(from,n,out,err);
    };
    while(at!=0)
    {
        if(std::find(seen.begin(),seen.end(),at)!=seen.end()||seen.size()>=1000)
        {
            err=name_+": its IFDs loop or are too many";
            return false;
        }
        seen.push_back(at);
        const int cbytes=bigtiff_?8:2,ebytes=bigtiff_?20:12,nbytes=bigtiff_?8:4;
        std::string cnt;
        if(!take(at,(unsigned long long)cbytes,cnt))return false;
        const unsigned long long n=bigtiff_?u64((const unsigned char *)cnt.data()):u16((const unsigned char *)cnt.data());
        if(n==0||n>4096)
        {
            err=name_+": an IFD with "+std::to_string(n)+" entries";
            return false;
        }
        std::string body;
        if(!take(at+(unsigned long long)cbytes,n*(unsigned long long)ebytes+(unsigned long long)nbytes,body))return false;
        const unsigned char *b=(const unsigned char *)body.data();
        //(the values of the entries parse() reads (tag_read), each read
        //whole once: numbers as doubles (the offsets and counts exactly, as
        //integers), texts as text. Another tag's values aren't read; a tag
        //twice in one IFD is read the first time)
        struct Field
        {
            unsigned type=0;
            unsigned long long count=0;
            std::vector<double> num;
            std::vector<unsigned long long> big;    //(offsets and counts, exactly)
            std::string text;
        };
        std::map<unsigned,Field> tags;
        for(unsigned long long i=0;i<n;i++)
        {
            const unsigned char *e=b+i*(unsigned long long)ebytes;
            Field fl;
            const unsigned tag=u16(e);
            if(!tag_read(tag)||tags.count(tag))continue;
            fl.type=u16(e+2);
            fl.count=bigtiff_?u64(e+4):u32(e+4);
            const int ts=type_size(fl.type);
            if(ts==0)continue;      //(a type this reader doesn't know: not one it needs)
            if(fl.count>(1ull<<26))
            {
                err=name_+": tag "+std::to_string(tag)+" has "+std::to_string(fl.count)+" values";
                return false;
            }
            const unsigned long long total=fl.count*(unsigned long long)ts;
            std::string vbytes;
            const unsigned long long inline_max=bigtiff_?8:4;
            if(total<=inline_max)vbytes.assign((const char *)(e+(bigtiff_?12:8)),(size_t)total);
            else
            {
                const unsigned long long off=bigtiff_?u64(e+12):u32(e+8);
                if(!take(off,total,vbytes))return false;
            }
            const unsigned char *v=(const unsigned char *)vbytes.data();
            const bool exact=tag_exact(tag);
            if(fl.type==2)
            {
                fl.text.assign(vbytes.c_str());     //(to its first NUL)
            }
            else
            {
                if(exact)fl.big.reserve((size_t)fl.count);
                else fl.num.reserve((size_t)fl.count);
                for(unsigned long long k=0;k<fl.count;k++)
                {
                    const unsigned char *p=v+k*(unsigned long long)ts;
                    double d=0;
                    unsigned long long ub=0;
                    switch(fl.type)
                    {
                    case 1:case 7:ub=p[0];d=(double)ub;break;
                    case 6:d=(double)(signed char)p[0];break;
                    case 3:ub=u16(p);d=(double)ub;break;
                    case 8:d=(double)(short)u16(p);break;
                    case 4:case 13:ub=u32(p);d=(double)ub;break;
                    case 9:d=(double)(int)(unsigned)u32(p);break;
                    case 16:case 18:ub=u64(p);d=(double)ub;break;
                    case 17:d=(double)(long long)u64(p);break;
                    case 5:{const unsigned long long a=u32(p),c=u32(p+4);d=c?(double)a/(double)c:kNaN;break;}
                    case 10:{const int a=(int)(unsigned)u32(p),c=(int)(unsigned)u32(p+4);d=c?(double)a/(double)c:kNaN;break;}
                    case 11:{unsigned x=(unsigned)u32(p);float fv;std::memcpy(&fv,&x,4);d=fv;break;}
                    case 12:{unsigned long long x=u64(p);double dv;std::memcpy(&dv,&x,8);d=dv;break;}
                    }
                    if(exact)fl.big.push_back(ub);
                    else fl.num.push_back(d);
                }
            }
            tags[tag]=std::move(fl);
        }
        const unsigned long long next=bigtiff_?u64(b+n*(unsigned long long)ebytes):u32(b+n*(unsigned long long)ebytes);
        auto num=[&](unsigned tag,double def)->double
        {
            const auto it=tags.find(tag);
            return (it==tags.end()||it->second.num.empty())?def:it->second.num[0];
        };
        auto text=[&](unsigned tag)->std::string
        {
            const auto it=tags.find(tag);
            return (it==tags.end())?std::string():it->second.text;
        };
        const std::string where=name_+" IFD "+std::to_string(index);
        const int this_index=index++;
        at=next;
        //(overviews and masks: not grids)
        const unsigned long long subfile=(unsigned long long)num(254,0);
        if(subfile&5ull)continue;
        if(this_index==0)
        {
            copyright_=trimmed(text(33432));
            description_=trimmed(text(270));
            datetime_=trimmed(text(306));
        }
        GeoTiffGrid g;
        std::unique_ptr<Ifd> L(new Ifd);
        g.ifd=this_index;
        g.width=(int)num(256,0);
        g.height=(int)num(257,0);
        g.samples=(int)num(277,1);
        if(g.width<1||g.height<1||g.width>1000000||g.height>1000000||g.samples<1||g.samples>64)
        {
            err=where+": a size this reader doesn't take ("+std::to_string(g.width)+" x "+std::to_string(g.height)+
                ", "+std::to_string(g.samples)+" samples)";
            return false;
        }
        {
            const auto it=tags.find(258);
            L->bits=(it==tags.end()||it->second.num.empty())?1:(int)it->second.num[0];
            if(it!=tags.end())
                for(double x:it->second.num)
                    if((int)x!=L->bits)
                    {
                        err=where+": its samples differ in size";
                        return false;
                    }
            const auto sf=tags.find(339);
            L->format=(sf==tags.end()||sf->second.num.empty())?1:(int)sf->second.num[0];
        }
        //(PROJ's specification's types: 16 and 32 bit integers, signed or
        //not, and 32 and 64 bit floats; bytes and complex samples aren't)
        const bool fmt_ok=((L->format==1||L->format==2)&&(L->bits==16||L->bits==32))||
                          ((L->format==3)&&(L->bits==32||L->bits==64));
        if(!fmt_ok)
        {
            err=where+": samples of "+std::to_string(L->bits)+" bits, format "+std::to_string(L->format)+
                " (PROJ's grids are 16 or 32 bit integers or 32 or 64 bit floats)";
            return false;
        }
        L->compression=(int)num(259,1);
        L->predictor=(int)num(317,1);
        L->planar=(int)num(284,1);
        if(L->compression!=1&&L->compression!=5&&L->compression!=8&&L->compression!=32946)
        {
            err=where+": compression "+std::to_string(L->compression)+
                ((L->compression==50000)?" (ZSTD)":((L->compression==34887)?" (LERC)":""))+
                " isn't read (none, LZW and DEFLATE are)";
            return false;
        }
#ifndef GNSS_HAVE_ZLIB
        if(L->compression==8||L->compression==32946)
        {
            err=where+": DEFLATE needs zlib, which this build hasn't";
            return false;
        }
#endif
        if(L->predictor<1||L->predictor>3||(L->predictor==3&&L->format!=3))
        {
            err=where+": predictor "+std::to_string(L->predictor)+" with sample format "+std::to_string(L->format);
            return false;
        }
        if(L->planar!=1&&L->planar!=2)
        {
            err=where+": planar configuration "+std::to_string(L->planar);
            return false;
        }
        //(tiles, or strips as tiles the width of the image)
        const bool tiled=tags.count(322)&&tags.count(323);
        L->tiled=tiled;
        const unsigned offs_tag=tiled?324:273,cnts_tag=tiled?325:279;
        if(tiled)
        {
            L->block_w=(int)num(322,0);
            L->block_h=(int)num(323,0);
        }
        else
        {
            L->block_w=g.width;
            const double rps=num(278,(double)g.height);
            L->block_h=(int)std::min<double>(rps,(double)g.height);
        }
        if(L->block_w<1||L->block_h<1||L->block_w>65536||L->block_h>1000000)
        {
            err=where+": tiles or strips of a size this reader doesn't take";
            return false;
        }
        L->across=(g.width+L->block_w-1)/L->block_w;
        L->down=(g.height+L->block_h-1)/L->block_h;
        const unsigned long long nblocks=(unsigned long long)L->across*(unsigned long long)L->down*
                                         (unsigned long long)((L->planar==2)?g.samples:1);
        {
            const auto o=tags.find(offs_tag),c=tags.find(cnts_tag);
            if(o==tags.end()||c==tags.end()||o->second.big.size()<nblocks||c->second.big.size()<nblocks)
            {
                err=where+": its "+(tiled?std::string("tile"):std::string("strip"))+" offsets or counts are missing or short";
                return false;
            }
            L->offsets.assign(o->second.big.begin(),o->second.big.begin()+(long)nblocks);
            L->counts.assign(c->second.big.begin(),c->second.big.begin()+(long)nblocks);
            //(every tile inside the file: a download cut short is refused
            //here, not when a value happens to need its lost tiles)
            for(size_t b=0;b<L->offsets.size();b++)
                if((L->offsets[b]>file_size_)||(L->counts[b]>file_size_-L->offsets[b]))
                {
                    err=where+": a "+(tiled?std::string("tile"):std::string("strip"))+" past the file's end (cut short?)";
                    return false;
                }
        }
        const unsigned long long block_bytes=(unsigned long long)L->block_w*(unsigned long long)L->block_h*
                                             (unsigned long long)((L->planar==1)?g.samples:1)*(unsigned long long)L->bytes();
        if(block_bytes>max_block)
        {
            err=where+": a tile or strip of "+std::to_string(block_bytes)+" bytes is more than this reader takes";
            return false;
        }
        //(where: the GeoKeys, the tie point and the scale. As PROJ reads
        //them: keys that don't say (a subgrid's often don't) mean a
        //geographic grid, PixelIsPoint; a model type said must be geographic)
        int model=2,raster=2,angular=0;
        {
            const auto k=tags.find(34735);
            if(k!=tags.end())
            {
                const std::vector<double> &kv=k->second.num;
                if(kv.size()<4||(kv.size()%4)!=0||kv[0]!=1)
                {
                    err=where+": a GeoKeyDirectory of a GeoTIFF version or shape this reader doesn't take";
                    return false;
                }
                const size_t nkeys=(size_t)kv[3];
                for(size_t i=0;i<nkeys&&4+i*4+3<kv.size();i++)
                {
                    const int id=(int)kv[4+i*4],loc=(int)kv[4+i*4+1];
                    const int val=(int)kv[4+i*4+3];
                    if(loc!=0)continue;     //(doubles and texts: none of these keys)
                    if(id==1024)model=val;
                    else if(id==1025)raster=val;
                    else if(id==2048)g.epsg=val;
                    else if(id==2054)angular=val;
                }
            }
        }
        if(model!=2)
        {
            err=where+": not a geographic grid (GTModelTypeGeoKey "+std::to_string(model)+
                ((model==1)?", projected":"")+")";
            return false;
        }
        if(angular!=0&&angular!=9102)
        {
            err=where+": its angles aren't degrees (GeogAngularUnitsGeoKey "+std::to_string(angular)+")";
            return false;
        }
        //(the raster to the model, X = ma i + mb j + md, Y = me i + mf j + mh: from
        //the tie point and the pixel scale (north-up when the scale's Y is
        //positive, bottom-up when it's negative), or from a
        //ModelTransformationTag without rotation, as PROJ reads both)
        double ma=0,mb=0,md=0,me=0,mf=0,mh=0;
        const auto mt=tags.find(34264);
        if(mt!=tags.end())
        {
            if(mt->second.num.size()<16)
            {
                err=where+": a short ModelTransformationTag";
                return false;
            }
            const std::vector<double> &m=mt->second.num;
            ma=m[0];
            mb=m[1];
            md=m[3];
            me=m[4];
            mf=m[5];
            mh=m[7];
            if(mb!=0||me!=0)
            {
                err=where+": a rotated ModelTransformationTag (grids are axis-aligned)";
                return false;
            }
        }
        else
        {
            const auto sc=tags.find(33550),tp=tags.find(33922);
            if(sc==tags.end()||tp==tags.end()||sc->second.num.size()<2||tp->second.num.size()<6)
            {
                err=where+": no tie point and pixel scale";
                return false;
            }
            const double sx=sc->second.num[0],sy=sc->second.num[1];
            const double ti=tp->second.num[0],tj=tp->second.num[1],tx=tp->second.num[3],ty=tp->second.num[4];
            ma=sx;
            md=tx-ti*sx;
            mf=-sy;
            mh=ty+tj*sy;
        }
        if(!(ma>0)||!(mf!=0)||!std::isfinite(md)||!std::isfinite(mh)||!std::isfinite(mf))
        {
            err=where+": its columns don't run east (a pixel scale that isn't positive)";
            return false;
        }
        g.pixel_is_point=(raster!=1);
        //(the node of column 0, row 0: a cell's centre for PixelIsArea;
        //rows running north (bottom-up) are read from the last)
        const double half=g.pixel_is_point?0.0:0.5;
        const double x0=ma*half+md,y0=mf*half+mh;
        g.dlon=ma;
        g.lon0=x0;
        if(mf<0)
        {
            g.dlat=-mf;
            g.lat0=y0;
        }
        else
        {
            g.dlat=mf;
            g.lat0=y0+(g.height-1)*mf;
            L->bottom_up=true;
        }
        if(std::fabs(g.lat0)>90+1e-6||g.south()<-90-1e-6)
        {
            err=where+": its rows pass a pole";
            return false;
        }
        //(a grid a lookup can use: its first column within a turn and a
        //half of 0 (one in 0 to 360 degrees may start past 180), a spacing of
        //at most a turn east and half one south, and its columns once round
        //the earth at most, and a column more (a grid round it may repeat its
        //first). A tie point 1e20 degrees east was taken, and the product
        //check kept it: every lookup in it then turned a longitude 360
        //degrees at a time for ever)
        if(!std::isfinite(g.lon0)||(std::fabs(g.lon0)>540.0)||!(g.dlon<=360.0)||!(g.dlat<=180.0)||
           ((double)(g.width-1)*g.dlon>360.0+g.dlon+1e-9))
        {
            err=where+": a grid of no use (its first column at "+std::to_string(g.lon0)+" degrees, its spacing "+
                std::to_string(g.dlon)+" by "+std::to_string(g.dlat)+", "+std::to_string(g.width)+" columns): damaged";
            return false;
        }
        //(nodata, and GDAL's metadata)
        {
            double nd=0;
            if(parse_number(text(42113),nd))
            {
                g.has_nodata=true;
                g.nodata=nd;
            }
        }
        g.sample_description.assign((size_t)g.samples,std::string());
        g.sample_unit.assign((size_t)g.samples,std::string());
        g.sample_scale.assign((size_t)g.samples,1.0);
        g.sample_offset.assign((size_t)g.samples,0.0);
        g.sample_metadata.assign((size_t)g.samples,std::map<std::string,std::string>());
        {
            const std::string xml=text(42112);
            size_t p=0;
            while((p=xml.find("<Item",p))!=std::string::npos)
            {
                const size_t close=xml.find('>',p);
                if(close==std::string::npos)break;
                const std::string tag=xml.substr(p,close-p);
                const size_t end=xml.find("</Item>",close);
                if(end==std::string::npos)break;
                const std::string value=trimmed(unescape_xml(xml.substr(close+1,end-close-1)));
                p=end+7;
                const std::string nm=attribute(tag,"name"),sample=attribute(tag,"sample"),role=attribute(tag,"role");
                if(sample.empty())
                {
                    g.metadata[nm]=value;
                    continue;
                }
                const int si=std::atoi(sample.c_str());
                if(si<0||si>=g.samples)continue;
                if(!nm.empty())g.sample_metadata[(size_t)si][nm]=value;
                if(!role.empty())g.sample_metadata[(size_t)si][role]=value;
                double d=0;
                if(role=="description"||nm=="DESCRIPTION")g.sample_description[(size_t)si]=value;
                else if(role=="unittype"||nm=="UNITTYPE")g.sample_unit[(size_t)si]=value;
                else if((role=="scale"||nm=="SCALE")&&parse_number(value,d))g.sample_scale[(size_t)si]=d;
                else if((role=="offset"||nm=="OFFSET")&&parse_number(value,d))g.sample_offset[(size_t)si]=d;
            }
            const auto it=g.metadata.find("TYPE");
            if(it!=g.metadata.end())g.type=it->second;
            const auto gn=g.metadata.find("grid_name");
            if(gn!=g.metadata.end())g.grid_name=gn->second;
            const auto pg=g.metadata.find("parent_grid_name");
            if(pg!=g.metadata.end())g.parent_grid_name=pg->second;
        }
        grids_.push_back(g);
        ifds_.push_back(std::move(L));
    }
    if(grids_.empty())
    {
        err=name_+" holds no grid";
        return false;
    }
    return true;
}

std::string GeoTiff::metadata(const std::string &item) const
{
    if(grids_.empty())return std::string();
    const auto it=grids_[0].metadata.find(item);
    return (it==grids_[0].metadata.end())?std::string():it->second;
}

bool GeoTiffGrid::global_lon() const
{
    return std::fabs(width*dlon-360.0)<1e-6*std::max(1.0,dlon);
}

// ----------------------------------------------------------------- values

bool GeoTiff::load_block(int grid,int sample,int col,int row,const Block *&out,std::string &err) const
{
    const GeoTiffGrid &g=grids_[(size_t)grid];
    const Ifd &L=*ifds_[(size_t)grid];
    const int bx=col/L.block_w,by=row/L.block_h;
    long long index=(long long)by*L.across+bx;
    if(L.planar==2)index+=(long long)sample*L.across*L.down;
    const auto key=std::make_pair(grid,index);
    const auto it=blocks_.find(key);
    if(it!=blocks_.end())
    {
        out=it->second.get();
        return true;
    }
    if(index<0||(size_t)index>=L.offsets.size())
    {
        err=name_+": a tile index out of range";
        return false;
    }
    const int spp=(L.planar==1)?g.samples:1;
    //(a strip at the bottom holds only the rows left; a tile is whole)
    const bool strips=!L.tiled;
    const int rows=strips?std::min(L.block_h,g.height-by*L.block_h):L.block_h;
    const size_t row_values=(size_t)L.block_w*(size_t)spp;
    const size_t want=row_values*(size_t)rows*(size_t)L.bytes();
    std::string raw;
    if(!read_bytes(L.offsets[(size_t)index],L.counts[(size_t)index],raw,err))return false;
    std::unique_ptr<Block> b(new Block);
    b->w=L.block_w;
    b->h=rows;
    b->spp=spp;
    b->data.assign(want,0);
    if(L.compression==1)
    {
        if(raw.size()<want)
        {
            err=name_+": a tile shorter than its size";
            return false;
        }
        std::memcpy(b->data.data(),raw.data(),want);
    }
    else if(L.compression==5)
    {
        std::string dec;
        if(!tiff_lzw_decode(raw,want,dec,err))
        {
            err=name_+": "+err;
            return false;
        }
        std::memcpy(b->data.data(),dec.data(),want);
    }
    else
    {
#ifdef GNSS_HAVE_ZLIB
        z_stream z;
        std::memset(&z,0,sizeof z);
        if(inflateInit(&z)!=Z_OK)
        {
            err=name_+": inflate can't start";
            return false;
        }
        z.next_in=(Bytef *)raw.data();
        z.avail_in=(uInt)raw.size();
        z.next_out=(Bytef *)b->data.data();
        z.avail_out=(uInt)want;
        const int rc=inflate(&z,Z_FINISH);
        const size_t got=want-z.avail_out;
        inflateEnd(&z);
        if((rc!=Z_STREAM_END&&rc!=Z_BUF_ERROR&&rc!=Z_OK)||got!=want)
        {
            err=name_+": a tile doesn't inflate to its size ("+std::to_string(got)+" of "+std::to_string(want)+" bytes)";
            return false;
        }
#else
        err=name_+": DEFLATE needs zlib";
        return false;
#endif
    }
    //(each row: the host's byte order, the predictor undone)
    const size_t row_bytes=row_values*(size_t)L.bytes();
    for(int r=0;r<rows;r++)
        tiff_undo_predictor(b->data.data()+(size_t)r*row_bytes,L.predictor,row_values,L.bytes(),spp,big_endian_);
    //(a cap on what's kept: past it, the cache starts again)
    if(cached_bytes_+want>(512ull<<20))
    {
        blocks_.clear();
        cached_bytes_=0;
    }
    cached_bytes_+=want;
    out=b.get();
    blocks_[key]=std::move(b);
    return true;
}

bool GeoTiff::node(int grid,int sample,int col,int row,double &v,std::string &err) const
{
    if(grid<0||(size_t)grid>=grids_.size())
    {
        err="no such grid";
        return false;
    }
    const GeoTiffGrid &g=grids_[(size_t)grid];
    if(sample<0||sample>=g.samples||col<0||col>=g.width||row<0||row>=g.height)
    {
        err="a node outside the grid";
        return false;
    }
    const Ifd &L=*ifds_[(size_t)grid];
    //(the file's row: a bottom-up grid's are stored from the south)
    const int frow=L.bottom_up?(g.height-1-row):row;
    std::lock_guard<std::mutex> lock(mutex_);
    const Block *b=nullptr;
    try
    {
        if(!load_block(grid,sample,col,frow,b,err))return false;
    }
    catch(const std::bad_alloc &)
    {
        //(a tile of max_block at most, and the file's bytes for it: no
        //value rather than an end to the program on a small computer)
        err=name_+": not enough memory to read a tile";
        return false;
    }
    const int c=col%L.block_w,r=frow%L.block_h;
    const size_t k=((size_t)r*(size_t)b->w+(size_t)c)*(size_t)b->spp+(size_t)((b->spp>1)?sample:0);
    const unsigned char *p=b->data.data()+k*(size_t)L.bytes();
    double raw=0;
    switch(L.format*100+L.bits)
    {
    case 108:raw=p[0];break;
    case 208:raw=(signed char)p[0];break;
    case 116:{unsigned short x;std::memcpy(&x,p,2);raw=x;break;}
    case 216:{short x;std::memcpy(&x,p,2);raw=x;break;}
    case 132:{unsigned int x;std::memcpy(&x,p,4);raw=x;break;}
    case 232:{int x;std::memcpy(&x,p,4);raw=x;break;}
    case 332:{float x;std::memcpy(&x,p,4);raw=x;break;}
    case 364:{double x;std::memcpy(&x,p,8);raw=x;break;}
    }
    //(nodata as PROJ compares it, in single precision: GDAL_NODATA's text
    //is a double, -88.8888000000000034, and a float32 grid's nodes hold its
    //nearest float; a NaN node has no value whatever the tag says)
    if(std::isnan(raw)||(g.has_nodata&&(single(raw)==single(g.nodata))))
    {
        v=kNaN;
        return true;
    }
    v=raw*g.sample_scale[(size_t)sample]+g.sample_offset[(size_t)sample];
    return true;
}

int GeoTiff::grid_at(double lat,double lon,const std::vector<char> *use) const
{
    int best=-1;
    double best_cell=0;
    if(!std::isfinite(lat)||!std::isfinite(lon))return -1;
    for(size_t i=0;i<grids_.size();i++)
    {
        if(use&&(i>=use->size()||!(*use)[i]))continue;
        const GeoTiffGrid &g=grids_[i];
        const double tol_x=1e-3*g.dlon,tol_y=1e-3*g.dlat;
        if(lat>g.north()+tol_y||lat<g.south()-tol_y)continue;
        if(!g.global_lon())
        {
            const double x=into_columns(lon,g.west(),g.east(),tol_x);
            if(x<g.west()-tol_x||x>g.east()+tol_x)continue;
        }
        const double cell=g.dlon*g.dlat;
        //(the most detailed; on a tie the later, a subgrid after its parent)
        if(best<0||cell<=best_cell)
        {
            best=(int)i;
            best_cell=cell;
        }
    }
    return best;
}

bool GeoTiff::bilinear(double lat,double lon,int sample,double &v,std::string *why) const
{
    v=kNaN;
    if(!std::isfinite(lat)||!std::isfinite(lon))
    {
        if(why)*why="no position";
        return false;
    }
    const int gi=grid_at(lat,lon);
    if(gi<0)
    {
        if(why)*why="outside "+name_+"'s grids";
        return false;
    }
    return bilinear_in(gi,lat,lon,sample,v,why);
}

bool GeoTiff::bilinear_in(int gi,double lat,double lon,int sample,double &v,std::string *why) const
{
    v=kNaN;
    if(gi<0||(size_t)gi>=grids_.size()||!std::isfinite(lat)||!std::isfinite(lon))
    {
        if(why)*why=(gi<0||(size_t)gi>=grids_.size())?"no such grid":"no position";
        return false;
    }
    const GeoTiffGrid &g=grids_[(size_t)gi];
    if(sample<0||sample>=g.samples)
    {
        if(why)*why=name_+" has no sample "+std::to_string(sample);
        return false;
    }
    const bool wrap=g.global_lon();
    double x=lon;
    if(wrap)
    {
        x=std::fmod(x-g.west(),360.0);
        if(x<0)x+=360.0;
        x+=g.west();
    }
    else x=into_columns(x,g.west(),g.east(),1e-3*g.dlon);
    //(a place outside the grid is clamped to its edge below: held to a
    //cell past it here first, so the floor is an int's)
    const double c=std::max(-1.0,std::min((double)g.width,(x-g.west())/g.dlon));
    const double r=std::max(-1.0,std::min((double)g.height,(g.north()-lat)/g.dlat));
    int j=(int)std::floor(c),i=(int)std::floor(r);
    i=std::max(0,std::min(i,g.height-2));
    if(!wrap)j=std::max(0,std::min(j,g.width-2));
    else j=std::max(0,std::min(j,g.width-1));
    const double fr=std::max(0.0,std::min(1.0,r-i)),fc=std::max(0.0,std::min(1.0,c-j));
    const int j1=wrap?((j+1)%g.width):(j+1);
    double v00=0,v01=0,v10=0,v11=0;
    std::string err;
    if(g.height<2||(!wrap&&g.width<2))
    {
        if(why)*why=name_+": a grid of one row or column";
        return false;
    }
    if(!node(gi,sample,j,i,v00,err)||!node(gi,sample,j1,i,v01,err)||
       !node(gi,sample,j,i+1,v10,err)||!node(gi,sample,j1,i+1,v11,err))
    {
        if(why)*why=err;
        return false;
    }
    if(std::isnan(v00)||std::isnan(v01)||std::isnan(v10)||std::isnan(v11))
    {
        if(why)*why=name_+" has no value here (a node without one)";
        return false;
    }
    v=(1-fr)*((1-fc)*v00+fc*v01)+fr*((1-fc)*v10+fc*v11);
    return true;
}

}
