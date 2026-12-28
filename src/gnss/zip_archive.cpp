#include "zip_archive.h"

#include <cstdio>
#include <fstream>
#include <sstream>

#ifdef GNSS_HAVE_ZLIB
#include <zlib.h>
#endif

namespace gnss {

namespace {

//(little-endian fields, read only where the bytes are there: the caller
//checks the span first)
unsigned u16(const std::string &b,size_t at)
{
    return (unsigned)(unsigned char)b[at]|((unsigned)(unsigned char)b[at+1]<<8);
}

unsigned long u32(const std::string &b,size_t at)
{
    return (unsigned long)u16(b,at)|((unsigned long)u16(b,at+2)<<16);
}

bool span(const std::string &b,unsigned long long at,unsigned long long n)
{
    return (at<=b.size())&&(n<=b.size()-at);
}

}

unsigned long zip_crc32(const void *data,size_t n,unsigned long crc)
{
#ifdef GNSS_HAVE_ZLIB
    //(zlib's, which is the same polynomial, done a word at a time)
    const unsigned char *p=(const unsigned char *)data;
    uLong c=(uLong)crc;
    while(n>0)
    {
        const uInt k=(n>(size_t)0x40000000)?(uInt)0x40000000:(uInt)n;
        c=crc32(c,p,k);
        p+=k;
        n-=k;
    }
    return (unsigned long)c;
#else
    static unsigned long table[256];
    static bool made=false;
    if(!made)
    {
        for(unsigned i=0;i<256;i++)
        {
            unsigned long c=i;
            for(int k=0;k<8;k++)c=(c&1)?(0xEDB88320ul^(c>>1)):(c>>1);
            table[i]=c;
        }
        made=true;
    }
    const unsigned char *p=(const unsigned char *)data;
    unsigned long c=crc^0xFFFFFFFFul;
    for(size_t i=0;i<n;i++)c=table[(c^p[i])&0xFF]^(c>>8);
    return (c^0xFFFFFFFFul)&0xFFFFFFFFul;
#endif
}

bool ZipArchive::open_file(const std::string &path,std::string &err)
{
    std::ifstream f(path,std::ios::binary);
    if(!f)
    {
        err="can't open "+path;
        return false;
    }
    std::ostringstream ss;
    ss<<f.rdbuf();
    if(!f.good()&&!f.eof())
    {
        err="can't read "+path;
        return false;
    }
    bytes_=ss.str();
    if(!parse(err))
    {
        err=path+": "+err;
        return false;
    }
    return true;
}

bool ZipArchive::open_memory(const std::string &bytes,std::string &err)
{
    bytes_=bytes;
    return parse(err);
}

bool ZipArchive::parse(std::string &err)
{
    entries_.clear();
    const std::string &b=bytes_;
    if(b.size()<22)
    {
        err="not a zip file (too short)";
        return false;
    }
    //(the end of central directory record: the last "PK\5\6" whose comment
    //length reaches exactly to the end of the file)
    size_t eocd=std::string::npos;
    const size_t lowest=(b.size()>22+65535)?b.size()-22-65535:0;
    for(size_t at=b.size()-22;;at--)
    {
        if(u32(b,at)==0x06054b50ul&&(at+22+u16(b,at+20)==b.size()))
        {
            eocd=at;
            break;
        }
        if(at==lowest)break;
    }
    if(eocd==std::string::npos)
    {
        err="not a zip file (no end of central directory)";
        return false;
    }
    const unsigned disk=u16(b,eocd+4),cd_disk=u16(b,eocd+6);
    const unsigned n_disk=u16(b,eocd+8),n_total=u16(b,eocd+10);
    const unsigned long cd_size=u32(b,eocd+12),cd_offset=u32(b,eocd+16);
    if(disk!=0||cd_disk!=0||n_disk!=n_total)
    {
        err="multi-disk zip files are not supported";
        return false;
    }
    if(n_total==0xFFFF||cd_size==0xFFFFFFFFul||cd_offset==0xFFFFFFFFul)
    {
        err="ZIP64 files are not supported";
        return false;
    }
    if(!span(b,cd_offset,cd_size)||(cd_offset+cd_size>eocd))
    {
        err="the central directory is outside the file";
        return false;
    }
    size_t at=cd_offset;
    for(unsigned i=0;i<n_total;i++)
    {
        if(!span(b,at,46)||u32(b,at)!=0x02014b50ul)
        {
            err="damaged central directory (entry "+std::to_string(i)+")";
            return false;
        }
        Entry e;
        e.flags=u16(b,at+8);
        e.method=u16(b,at+10);
        e.crc=u32(b,at+16);
        e.csize=u32(b,at+20);
        e.usize=u32(b,at+24);
        const unsigned nl=u16(b,at+28),xl=u16(b,at+30),cl=u16(b,at+32);
        e.offset=u32(b,at+42);
        if(!span(b,at+46,(unsigned long long)nl+xl+cl))
        {
            err="damaged central directory (entry "+std::to_string(i)+")";
            return false;
        }
        e.name=b.substr(at+46,nl);
        if(e.csize==0xFFFFFFFFul||e.usize==0xFFFFFFFFul||e.offset==0xFFFFFFFFul)
        {
            err="ZIP64 members are not supported ("+e.name+")";
            return false;
        }
        at+=46+(size_t)nl+xl+cl;
        if(!e.name.empty()&&e.name.back()=='/')continue;
        entries_.push_back(e);
    }
    return true;
}

std::vector<std::string> ZipArchive::names() const
{
    std::vector<std::string> v;
    for(const Entry &e:entries_)v.push_back(e.name);
    return v;
}

bool ZipArchive::has(const std::string &name) const
{
    for(const Entry &e:entries_)
        if(e.name==name)return true;
    return false;
}

long long ZipArchive::size_of(const std::string &name) const
{
    for(const Entry &e:entries_)
        if(e.name==name)return (long long)e.usize;
    return -1;
}

bool ZipArchive::read(const std::string &name,std::string &out,std::string &err) const
{
    out.clear();
    const Entry *e=nullptr;
    for(const Entry &x:entries_)
        if(x.name==name){e=&x;break;}
    if(!e)
    {
        err="no "+name+" in the zip";
        return false;
    }
    if(e->flags&1u)
    {
        err=name+" is encrypted";
        return false;
    }
    if(e->usize>max_member)
    {
        err=name+" is too big ("+std::to_string(e->usize)+" bytes)";
        return false;
    }
    const std::string &b=bytes_;
    if(!span(b,e->offset,30)||u32(b,(size_t)e->offset)!=0x04034b50ul)
    {
        err=name+": damaged local header";
        return false;
    }
    const unsigned long long data=e->offset+30+u16(b,(size_t)e->offset+26)+u16(b,(size_t)e->offset+28);
    if(!span(b,data,e->csize))
    {
        err=name+": its data runs past the end of the file";
        return false;
    }
    if(e->method==0)
    {
        if(e->csize!=e->usize)
        {
            err=name+": stored with two different sizes";
            return false;
        }
        out=b.substr((size_t)data,(size_t)e->usize);
    }
    else if(e->method==8)
    {
#ifdef GNSS_HAVE_ZLIB
        out.assign((size_t)e->usize,'\0');
        z_stream z{};
        if(inflateInit2(&z,-MAX_WBITS)!=Z_OK)
        {
            err=name+": inflate can't start";
            return false;
        }
        z.next_in=(Bytef *)(b.data()+data);
        z.avail_in=(uInt)e->csize;
        z.next_out=(Bytef *)(out.empty()?nullptr:&out[0]);
        z.avail_out=(uInt)e->usize;
        //(the output is exactly the stated size: a member that inflates to
        //more stops short of its stream's end, one that inflates to less
        //ends early, and both are damaged)
        const int rc=inflate(&z,Z_FINISH);
        const unsigned long long produced=z.total_out;
        inflateEnd(&z);
        if(rc!=Z_STREAM_END||produced!=e->usize)
        {
            err=name+": damaged deflate data";
            out.clear();
            return false;
        }
#else
        err=name+" is deflated and this build has no zlib: unzip it and give the folder or file instead";
        return false;
#endif
    }
    else
    {
        err=name+": compression method "+std::to_string(e->method)+" is not supported";
        return false;
    }
    if(zip_crc32(out.data(),out.size())!=e->crc)
    {
        err=name+": CRC-32 mismatch";
        out.clear();
        return false;
    }
    return true;
}

}
