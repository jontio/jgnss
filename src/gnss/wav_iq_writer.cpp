#include "wav_iq_writer.h"

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <vector>

#ifdef _WIN32
#define GNSS_FSEEK _fseeki64
#define GNSS_FTELL _ftelli64
#else
#define GNSS_FSEEK fseeko
#define GNSS_FTELL ftello
#endif

namespace gnss {

namespace {

const long long DATA_START=WavIqWriter::header_bytes;//the data's first byte, as SDRconnect's
const long long DATA_SIZE_AT=76; //the data chunk's size

void put_u16(std::vector<uint8_t> &b,uint16_t v)
{
    b.push_back((uint8_t)(v&0xFF));
    b.push_back((uint8_t)(v>>8));
}

void put_u32(std::vector<uint8_t> &b,uint32_t v)
{
    for(int i=0;i<4;i++)b.push_back((uint8_t)((v>>(8*i))&0xFF));
}

void put_u64(std::vector<uint8_t> &b,uint64_t v)
{
    for(int i=0;i<8;i++)b.push_back((uint8_t)((v>>(8*i))&0xFF));
}

void put_id(std::vector<uint8_t> &b,const char *id)
{
    for(int i=0;i<4;i++)b.push_back((uint8_t)id[i]);
}

bool put_at(FILE *fp,long long at,const std::vector<uint8_t> &b)
{
    return (GNSS_FSEEK(fp,at,SEEK_SET)==0)&&(fwrite(b.data(),1,b.size(),fp)==b.size());
}

//the sizes, once the file's done: RIFF's and the data's, or over 4 GB RF64
//(RIFF to RF64 and the JUNK chunk to ds64 with the 64 bit sizes, the 32 bit
//ones 0xFFFFFFFF)
bool set_sizes(FILE *fp,long long file_bytes,long long data_bytes,long long rf64_over,bool &made_rf64,long long frame_bytes=4)
{
    const long long riff_size=file_bytes-8;
    std::vector<uint8_t> v;
    made_rf64=riff_size>rf64_over;
    if(!made_rf64)
    {
        put_u32(v,(uint32_t)riff_size);
        bool ok=put_at(fp,4,v);
        v.clear();
        put_u32(v,(uint32_t)data_bytes);
        return ok&&put_at(fp,DATA_SIZE_AT,v);
    }
    put_id(v,"RF64");
    put_u32(v,0xFFFFFFFFu);
    bool ok=put_at(fp,0,v);
    v.clear();
    put_id(v,"ds64");
    put_u32(v,28);
    put_u64(v,(uint64_t)riff_size);
    put_u64(v,(uint64_t)data_bytes);
    put_u64(v,(uint64_t)(data_bytes/frame_bytes));//(sample frames)
    put_u32(v,0);                       //(no table)
    ok&=put_at(fp,12,v);
    v.clear();
    put_u32(v,0xFFFFFFFFu);
    return ok&&put_at(fp,DATA_SIZE_AT,v);
}

}

WavIqWriter::~WavIqWriter()
{
    std::string e;
    if(fp)close(e);
}

bool WavIqWriter::open(const std::string &filename,double fs,std::string &error)
{
    if(fp)
    {
        error="already open";
        return false;
    }
    fp=fopen(filename.c_str(),"wb");
    if(!fp)
    {
        error="can't write "+filename;
        return false;
    }
    name=filename;
    std::vector<uint8_t> h;
    put_id(h,"RIFF");
    put_u32(h,0xFFFFFFFFu);
    put_id(h,"WAVE");
    put_id(h,"JUNK");
    put_u32(h,28);
    for(int i=0;i<28;i++)h.push_back(0);
    if((bits!=16)&&(bits!=8))
    {
        error="a wav file here is 16 or 8 bits";
        fclose(fp);
        fp=nullptr;
        return false;
    }
    const uint16_t frame=(bits==8)?2:4;
    put_id(h,"fmt ");
    put_u32(h,16);
    put_u16(h,1);//PCM
    put_u16(h,2);//I and Q
    put_u32(h,(uint32_t)fs);
    put_u32(h,(uint32_t)(fs*frame));
    put_u16(h,frame);
    put_u16(h,(uint16_t)bits);
    put_id(h,"data");
    put_u32(h,0xFFFFFFFFu);
    if((h.size()!=(size_t)DATA_START)||(fwrite(h.data(),1,h.size(),fp)!=h.size()))
    {
        error="can't write the header of "+filename;
        fclose(fp);
        fp=nullptr;
        return false;
    }
    n_samples=0;
    made_rf64=false;
    return true;
}

bool WavIqWriter::write(const int16_t *iq,size_t n,std::string &error)
{
    if(!fp)
    {
        error="not open";
        return false;
    }
    if(bits!=16)
    {
        error="this wav file is 8 bit: write_u8";
        return false;
    }
    //(wav is little endian: the host is taken to be too)
    if(fwrite(iq,4,n,fp)!=n)
    {
        error="couldn't write the samples (is the disk full, or a FAT32 one with its 4 GB limit?)";
        return false;
    }
    n_samples+=(long long)n;
    return true;
}

bool WavIqWriter::write_u8(const uint8_t *iq,size_t n,std::string &error)
{
    if(!fp)
    {
        error="not open";
        return false;
    }
    if(bits!=8)
    {
        error="this wav file is 16 bit: write";
        return false;
    }
    if(fwrite(iq,2,n,fp)!=n)
    {
        error="couldn't write the samples (is the disk full, or a FAT32 one with its 4 GB limit?)";
        return false;
    }
    n_samples+=(long long)n;
    return true;
}

bool WavIqWriter::close(std::string &error)
{
    if(!fp)return true;
    const long long frame=(bits==8)?2:4;
    const long long data_bytes=frame*n_samples;
    long long file_bytes=DATA_START+data_bytes;
    //(the samples on the disk first: a disk that's full is found here)
    bool ok=(fflush(fp)==0);
    bool comment_failed=false;
    if(ok&&!comment.empty())
    {
        //LIST INFO ICMT, null terminated and padded to an even length
        std::string c=comment;
        c.push_back('\0');
        if(c.size()&1)c.push_back('\0');
        std::vector<uint8_t> v;
        put_id(v,"LIST");
        put_u32(v,(uint32_t)(4+8+c.size()));
        put_id(v,"INFO");
        put_id(v,"ICMT");
        put_u32(v,(uint32_t)c.size());
        for(char ch:c)v.push_back((uint8_t)ch);
        if(put_at(fp,file_bytes,v)&&(fflush(fp)==0))file_bytes+=(long long)v.size();
        else comment_failed=true;
    }
    //(the sizes are written over bytes that are there, so they go in even
    //with the disk full)
    ok&=set_sizes(fp,file_bytes,data_bytes,rf64_over,made_rf64,frame);
    ok&=(fclose(fp)==0);
    fp=nullptr;
    if(comment_failed)
    {
        //(any part of the comment that went in is cut off)
        std::error_code ec;
        std::filesystem::resize_file(name,(uintmax_t)file_bytes,ec);
    }
    if(!ok)error="couldn't finish the wav file (is the disk full?)";
    else if(comment_failed)error="couldn't add the comment to the wav file (the disk full?): the samples are all there";
    return ok&&!comment_failed;
}

bool wav_iq_repair(const std::string &filename,long long &samples,bool &made_rf64,std::string &error,long long rf64_over)
{
    samples=0;
    made_rf64=false;
    FILE *fp=fopen(filename.c_str(),"r+b");
    if(!fp)
    {
        error="can't open "+filename+" to change it";
        return false;
    }
    unsigned char h[DATA_START];
    const bool got=fread(h,1,sizeof(h),fp)==sizeof(h);
    //(only the layout written here and by SDRconnect: the data from byte 80,
    //after the JUNK chunk's room for ds64)
    const bool ours=got&&(!memcmp(h,"RIFF",4)||!memcmp(h,"RF64",4))&&!memcmp(h+8,"WAVEJUNK",8)&&(h[16]==28)&&!h[17]&&!h[18]&&!h[19]&&
                    !memcmp(h+48,"fmt ",4)&&!memcmp(h+72,"data",4);
    if(!ours)
    {
        fclose(fp);
        error=filename+" isn't laid out as gnss_recorder's and SDRconnect's recordings are (RIFF, JUNK, fmt, then the data from byte 80)";
        return false;
    }
    if(GNSS_FSEEK(fp,0,SEEK_END)!=0)
    {
        fclose(fp);
        error="can't find the end of "+filename;
        return false;
    }
    const long long file_bytes=GNSS_FTELL(fp);
    //(a sample frame's bytes from the fmt chunk's block align: 4, or 2 for 8 bit)
    const long long frame=((h[68]|(h[69]<<8))==2)?2:4;
    const long long data_bytes=std::max(0LL,(file_bytes-DATA_START)/frame*frame);
    //(the JUNK chunk back to zeros, in case it was RF64 before)
    std::vector<uint8_t> v;
    put_id(v,"RIFF");
    v.resize(8,0xFF);
    bool ok=put_at(fp,0,v);
    v.clear();
    put_id(v,"JUNK");
    put_u32(v,28);
    v.resize(36,0);
    ok&=put_at(fp,12,v);
    ok&=set_sizes(fp,DATA_START+data_bytes,data_bytes,rf64_over,made_rf64,frame);
    ok&=(fclose(fp)==0);
    if(ok&&(DATA_START+data_bytes<file_bytes))
    {
        //(part of a sample at the end)
        std::error_code ec;
        std::filesystem::resize_file(filename,(uintmax_t)(DATA_START+data_bytes),ec);
        if(ec)ok=false;
    }
    if(!ok)
    {
        error="couldn't change "+filename;
        return false;
    }
    samples=data_bytes/frame;
    return true;
}

}
