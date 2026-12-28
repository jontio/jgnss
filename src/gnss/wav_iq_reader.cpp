#include "wav_iq_reader.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

//64 bit file offsets so recordings over 2GB work everywhere
#ifdef _WIN32
#define GNSS_FSEEK _fseeki64
#define GNSS_FTELL _ftelli64
#else
#define GNSS_FSEEK fseeko
#define GNSS_FTELL ftello
#endif

namespace gnss {

static bool read_u32(FILE *fp,uint32_t &v)
{
    unsigned char b[4];
    if(fread(b,1,4,fp)!=4)return false;
    v=((uint32_t)b[0])|((uint32_t)b[1]<<8)|((uint32_t)b[2]<<16)|((uint32_t)b[3]<<24);
    return true;
}

static bool read_u64(FILE *fp,uint64_t &v)
{
    uint32_t lo,hi;
    if(!read_u32(fp,lo)||!read_u32(fp,hi))return false;
    v=((uint64_t)hi<<32)|lo;
    return true;
}

static bool read_u16(FILE *fp,uint16_t &v)
{
    unsigned char b[2];
    if(fread(b,1,2,fp)!=2)return false;
    v=(uint16_t)(((uint16_t)b[0])|((uint16_t)b[1]<<8));
    return true;
}

WavIqReader::~WavIqReader()
{
    close();
}

void WavIqReader::close()
{
    if(fp)fclose(fp);
    fp=nullptr;
}

bool WavIqReader::open(const std::string &filename)
{
    close();
    err.clear();
    fp=fopen(filename.c_str(),"rb");
    if(!fp)
    {
        err="can't open wav file \""+filename+"\"";
        return false;
    }

    char id[4];
    uint32_t len;
    char wave[4];
    cmt.clear();
    if((fread(id,1,4,fp)!=4)||!read_u32(fp,len)||(fread(wave,1,4,fp)!=4)||(memcmp(id,"RIFF",4)&&memcmp(id,"RF64",4)&&memcmp(id,"BW64",4))||memcmp(wave,"WAVE",4))
    {
        err="\""+filename+"\" is not a RIFF (or RF64) WAVE file";
        close();
        return false;
    }
    const bool rf64=memcmp(id,"RIFF",4)!=0;
    uint64_t ds64_data=0;
    bool have_ds64=false;
    GNSS_FSEEK(fp,0,SEEK_END);
    const long long file_bytes=GNSS_FTELL(fp);
    GNSS_FSEEK(fp,12,SEEK_SET);

    //walk the chunks for "fmt " and "data", RF64's "ds64", and a LIST INFO
    //comment (gnss_recorder's is after the data)
    bool got_fmt=false;
    bool got_data=false;
    long long data_bytes_found=0;
    while(fread(id,1,4,fp)==4)
    {
        if(!read_u32(fp,len))break;
        long long chunk_start=GNSS_FTELL(fp);
        long long chunk_len=len;
        if(!memcmp(id,"ds64",4))
        {
            uint64_t riff_size;
            if(read_u64(fp,riff_size)&&read_u64(fp,ds64_data))have_ds64=true;
        }
        else if(!memcmp(id,"LIST",4))
        {
            //INFO subchunks: ICMT is the comment
            char type[4];
            if((len>=4)&&(fread(type,1,4,fp)==4)&&!memcmp(type,"INFO",4))
            {
                long long p=chunk_start+4;
                while(p+8<=chunk_start+(long long)len)
                {
                    GNSS_FSEEK(fp,p,SEEK_SET);
                    char sid[4];
                    uint32_t slen;
                    if((fread(sid,1,4,fp)!=4)||!read_u32(fp,slen))break;
                    if(!memcmp(sid,"ICMT",4)&&(slen<65536))
                    {
                        std::string t(slen,'\0');
                        if(fread(&t[0],1,slen,fp)==slen)
                        {
                            while(!t.empty()&&(t.back()=='\0'))t.pop_back();
                            cmt=t;
                        }
                    }
                    p+=8+slen+(slen&1);
                }
            }
        }
        else if(!memcmp(id,"fmt ",4))
        {
            uint16_t format_tag,channels,block_align,bits;
            uint32_t rate,byte_rate;
            if(!read_u16(fp,format_tag)||!read_u16(fp,channels)||!read_u32(fp,rate)||!read_u32(fp,byte_rate)||!read_u16(fp,block_align)||!read_u16(fp,bits))break;
            //1 is PCM, 0xFFFE is WAVE_FORMAT_EXTENSIBLE. 8 bit PCM is unsigned
            //(an RTL-SDR's samples as they come: gnss_recorder --rtlsdr)
            if(((format_tag!=1)&&(format_tag!=0xFFFE))||(channels!=2)||((bits!=16)&&(bits!=8)))
            {
                err="wav file must be 16 (or 8) bit PCM with 2 channels (I and Q)";
                close();
                return false;
            }
            fs=rate;
            sample_bits=bits;
            got_fmt=true;
        }
        else if(!memcmp(id,"data",4)&&!got_data)
        {
            data_offset=chunk_start;
            data_bytes_found=data_bytes(rf64,have_ds64,ds64_data,len,file_bytes-chunk_start);
            got_data=true;
            chunk_len=data_bytes_found;
        }
        //chunks are padded to an even number of bytes
        const long long next=chunk_start+chunk_len+(chunk_len&1);
        if(next+8>file_bytes)break;
        GNSS_FSEEK(fp,next,SEEK_SET);
    }
    if(!got_fmt||!got_data)
    {
        err="wav file has no fmt or data chunk";
        close();
        return false;
    }
    total=data_bytes_found/bytes_per_sample();
    return true;
}

long long WavIqReader::data_bytes(bool rf64,bool have_ds64,unsigned long long ds64_data,unsigned int len32,long long rest)
{
    //RF64's from its ds64 chunk. Some recorders write 0 or 0xFFFFFFFF while
    //recording (or for good, over 4 GB): the data then goes to the end of
    //the file, as it does if a 32 bit length over 4 GB went round. And
    //SDRconnect's is 36 bytes more than there is
    long long n;
    if(rf64&&have_ds64&&(len32==0xFFFFFFFFu))n=(long long)ds64_data;
    else if((len32==0)||(len32==0xFFFFFFFFu))n=rest;
    else
    {
        n=len32;
        if((rest>n)&&(((rest-n)%(1LL<<32))<4))n=rest;
    }
    return std::max(0LL,std::min(n,rest));
}

bool WavIqReader::read(long long first_sample,size_t n,std::vector<cd> &out)
{
    if(!fp)return false;
    if((first_sample<1)||((first_sample-1+(long long)n)>total))return false;
    if(GNSS_FSEEK(fp,data_offset+(first_sample-1)*bytes_per_sample(),SEEK_SET))return false;
    if(sample_bits==8)
    {
        //(unsigned, as rtl_sdr's u8: (b-127.5)/128)
        buf8.resize(2*n);
        if(fread(buf8.data(),1,2*n,fp)!=2*n)return false;
        out.resize(n);
        for(size_t i=0;i<n;i++)out[i]=cd((buf8[2*i]-127.5)/128.0,(buf8[2*i+1]-127.5)/128.0);
        return true;
    }
    buf.resize(2*n);
    if(fread(buf.data(),2,2*n,fp)!=2*n)return false;
    out.resize(n);
    for(size_t i=0;i<n;i++)
    {
        //wav is little endian. assume the host is too
        out[i]=cd(buf[2*i]/32768.0,buf[2*i+1]/32768.0);
    }
    return true;
}

bool WavIqReader::start_utc(int &Y,int &M,int &D,int &h,int &m,double &sec) const
{
    //(gnss_recorder: "... start 2026-11-28T01:23:45.678Z ...")
    const size_t p=cmt.find("start ");
    if(p==std::string::npos)return false;
    return sscanf(cmt.c_str()+p+6,"%4d-%2d-%2dT%2d:%2d:%lfZ",&Y,&M,&D,&h,&m,&sec)==6;
}

double WavIqReader::centre_hz() const
{
    //(gnss_recorder: "... centre 1575920000 Hz ...")
    const size_t p=cmt.find("centre ");
    double f;
    if((p==std::string::npos)||(sscanf(cmt.c_str()+p+7,"%lf",&f)!=1))return NAN;
    return f;
}

}
