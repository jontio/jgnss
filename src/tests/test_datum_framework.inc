//The datum framework's tests (src/gnss/datums.h, geotiff.h), included by
//test_gnss.cpp into the quick suite. Nothing downloaded: the GeoTIFFs are
//written here, in PROJ's documented layouts ("Geodetic TIFF grids",
//proj.org/specifications/geodetictiffgrids.html), and the published values
//are transcribed:
//  - IERS's ITRF2020 to the past ITRFs against EUREF Technical Note 1's
//    numerical examples (Altamimi and Collilieux, 4 March 2024, Appendix B:
//    one station in ITRF2020, ITRF2014 and ITRF2000 at 2010.0 and 2020.0,
//    and in ETRF2020), against LINZ's rows (which compose them through
//    ITRF96), and against IERS's ITRF2014 table (Transfo-ITRF2014_ITRFs.txt
//    as PROJ 8.2.1's ITRF2014 file has it);
//  - ITRF2020-PMM's table (Altamimi et al. 2023, Table 1's rates in degrees
//    per million years) and its velocity at TN1's station;
//  - UTM against PROJ 8.2.1's own (+proj=utm +ellps=WGS84, its exact
//    transverse Mercator) at 12 places, and NZTM2000 against PROJ's;
//  - EGM2008 at points of GeographicLib's published test set
//    (GeoidHeights.dat, C. F. F. Karney: NGA's harmonic synthesis), when
//    GNSS_EGM2008_GRID names PROJ's us_nga_egm08_25.tif.

#include "datums.h"
#include "geotiff.h"

#ifdef GNSS_HAVE_ZLIB
#include <zlib.h>
#endif

namespace dfw {

//---------------------------------------------------- a GeoTIFF writer

struct TestGrid
{
    int w=0,h=0,spp=1;
    int bits=32,format=3;           //(format 1 unsigned, 2 signed, 3 float)
    int compression=1,predictor=1,planar=1;
    bool tiled=true;
    int tw=16,th=16,rows_per_strip=4;
    double lon0=0,lat0=0,dlon=1,dlat=1;   //(the first node's centre; spacing)
    bool point=true;                //(PixelIsPoint; else PixelIsArea)
    std::vector<double> values;     //(sample s, row r, column c: (s*h+r)*w+c)
    std::string xml,nodata,copyright,description;
    unsigned subfile=0;
    //(the GeoKeys: 2 the model type, raster type and CRS; 1 the raster type
    //alone, as PROJ's subgrid test has it; 0 no GeoKeyDirectory at all)
    int keys=2,model=2;
};

struct Bytes
{
    bool big=false;
    std::string s;
    void put(unsigned long long v,int n)
    {
        for(int i=0;i<n;i++)
        {
            const int sh=8*(big?(n-1-i):i);
            s+=(char)((v>>sh)&0xff);
        }
    }
    void put_double(double d)
    {
        unsigned long long u;
        std::memcpy(&u,&d,8);
        put(u,8);
    }
};

//(TIFF's LZW, MSB first, early change, a clear code when the table fills,
//as libtiff writes it)
static std::string lzw_encode(const std::string &in)
{
    std::string out;
    unsigned long long acc=0;
    int nacc=0;
    int width=9;
    auto emit=[&](int code)
    {
        acc=(acc<<width)|(unsigned long long)code;
        nacc+=width;
        while(nacc>=8)
        {
            out+=(char)((acc>>(nacc-8))&0xff);
            nacc-=8;
        }
    };
    std::map<int,int> table;            //(prefix*256+byte -> code)
    int next=258;
    emit(256);
    int prefix=-1;
    auto grow=[&]()
    {
        next++;
        if(next==512)width=10;
        else if(next==1024)width=11;
        else if(next==2048)width=12;
    };
    for(unsigned char c:in)
    {
        if(prefix<0)
        {
            prefix=c;
            continue;
        }
        const int key=prefix*256+c;
        const auto it=table.find(key);
        if(it!=table.end())
        {
            prefix=it->second;
            continue;
        }
        emit(prefix);
        if(next==4094)
        {
            emit(256);
            table.clear();
            next=258;
            width=9;
        }
        else
        {
            table[key]=next;
            grow();
        }
        prefix=c;
    }
    if(prefix>=0)
    {
        emit(prefix);
        if(next==4094)
        {
            emit(256);
            next=258;
            width=9;
        }
        else grow();
    }
    emit(257);
    if(nacc>0)out+=(char)((acc<<(8-nacc))&0xff);
    return out;
}

static int bytes_of(const TestGrid &g){return g.bits/8;}

//(one value in the host's order as the sample's type)
static void value_bytes(const TestGrid &g,double v,unsigned char *p)
{
    switch(g.format*100+g.bits)
    {
    case 108:{unsigned char x=(unsigned char)v;std::memcpy(p,&x,1);break;}
    case 208:{signed char x=(signed char)v;std::memcpy(p,&x,1);break;}
    case 116:{unsigned short x=(unsigned short)v;std::memcpy(p,&x,2);break;}
    case 216:{short x=(short)std::lround(v);std::memcpy(p,&x,2);break;}
    case 132:{unsigned int x=(unsigned int)v;std::memcpy(p,&x,4);break;}
    case 232:{int x=(int)std::lround(v);std::memcpy(p,&x,4);break;}
    case 332:{float x=(float)v;std::memcpy(p,&x,4);break;}
    case 364:{std::memcpy(p,&v,8);break;}
    }
}

static bool host_big()
{
    const unsigned short one=1;
    unsigned char b[2];
    std::memcpy(b,&one,2);
    return b[0]==0;
}

//(one row of COUNT values (host order) encoded as the file has it)
static std::string encode_row(const TestGrid &g,const std::vector<unsigned char> &row,size_t count,int spp,bool big)
{
    const int nb=bytes_of(g);
    std::vector<unsigned char> r(row);
    if(g.predictor==3)
    {
        //(planes of bytes, most significant first, then byte differences)
        std::vector<unsigned char> t(r.size());
        const bool hb=host_big();
        for(size_t c=0;c<count;c++)
            for(int b=0;b<nb;b++)
                t[(size_t)b*count+c]=hb?r[(size_t)nb*c+(size_t)b]:r[(size_t)nb*c+(size_t)(nb-1-b)];
        const size_t stride=(size_t)spp;
        for(size_t i=t.size();i-->stride;)t[i]=(unsigned char)(t[i]-t[i-stride]);
        return std::string(t.begin(),t.end());
    }
    if(g.predictor==2)
    {
        const size_t stride=(size_t)spp;
        for(size_t c=count;c-->stride;)
        {
            unsigned char *p=&r[c*(size_t)nb],*q=&r[(c-stride)*(size_t)nb];
            switch(nb)
            {
            case 1:p[0]=(unsigned char)(p[0]-q[0]);break;
            case 2:{unsigned short a,b;std::memcpy(&a,p,2);std::memcpy(&b,q,2);a=(unsigned short)(a-b);std::memcpy(p,&a,2);break;}
            case 4:{unsigned int a,b;std::memcpy(&a,p,4);std::memcpy(&b,q,4);a-=b;std::memcpy(p,&a,4);break;}
            case 8:{unsigned long long a,b;std::memcpy(&a,p,8);std::memcpy(&b,q,8);a-=b;std::memcpy(p,&a,8);break;}
            }
        }
    }
    if(big!=host_big()&&nb>1)
        for(size_t c=0;c<count;c++)std::reverse(r.begin()+(long)(c*(size_t)nb),r.begin()+(long)((c+1)*(size_t)nb));
    return std::string(r.begin(),r.end());
}

static std::string compress(const TestGrid &g,const std::string &raw)
{
    if(g.compression==5)return lzw_encode(raw);
#ifdef GNSS_HAVE_ZLIB
    if(g.compression==8)
    {
        uLongf n=compressBound((uLong)raw.size());
        std::string out(n,'\0');
        compress2((Bytef *)&out[0],&n,(const Bytef *)raw.data(),(uLong)raw.size(),6);
        out.resize(n);
        return out;
    }
#endif
    return raw;
}

//(the grids' blocks: tiles or strips, each sample's plane apart when
//separate)
static std::vector<std::string> blocks(const TestGrid &g,bool big)
{
    std::vector<std::string> v;
    const int nb=bytes_of(g);
    const int bw=g.tiled?g.tw:g.w,bh=g.tiled?g.th:g.rows_per_strip;
    const int across=(g.w+bw-1)/bw,down=(g.h+bh-1)/bh;
    const int planes=(g.planar==2)?g.spp:1,spp=(g.planar==2)?1:g.spp;
    for(int pl=0;pl<planes;pl++)
        for(int by=0;by<down;by++)
            for(int bx=0;bx<across;bx++)
            {
                const int rows=g.tiled?bh:std::min(bh,g.h-by*bh);
                std::string raw;
                for(int r=0;r<rows;r++)
                {
                    std::vector<unsigned char> row((size_t)bw*(size_t)spp*(size_t)nb,0);
                    for(int c=0;c<bw;c++)
                        for(int s=0;s<spp;s++)
                        {
                            const int gr=by*bh+r,gc=bx*bw+c,smp=(g.planar==2)?pl:s;
                            const double val=(gr<g.h&&gc<g.w)?g.values[((size_t)smp*(size_t)g.h+(size_t)gr)*(size_t)g.w+(size_t)gc]:0.0;
                            value_bytes(g,val,&row[((size_t)c*(size_t)spp+(size_t)s)*(size_t)nb]);
                        }
                    raw+=encode_row(g,row,(size_t)bw*(size_t)spp,spp,big);
                }
                v.push_back(compress(g,raw));
            }
    return v;
}

static std::string write_tiff(const std::vector<TestGrid> &grids,bool big,bool bigtiff)
{
    Bytes f;
    f.big=big;
    f.s+=big?"MM":"II";
    f.put(bigtiff?43:42,2);
    size_t first_at=0;
    if(bigtiff)
    {
        f.put(8,2);
        f.put(0,2);
        first_at=f.s.size();
        f.put(0,8);
    }
    else
    {
        first_at=f.s.size();
        f.put(0,4);
    }
    size_t prev_next_at=first_at;
    for(const TestGrid &g:grids)
    {
        //(the blocks first, then the tags' data, then the IFD)
        std::vector<unsigned long long> offs,cnts;
        for(const std::string &b:blocks(g,big))
        {
            offs.push_back(f.s.size());
            cnts.push_back(b.size());
            f.s+=b;
        }
        struct E{unsigned tag,type;std::vector<unsigned long long> u;std::vector<double> d;std::string a;};
        std::vector<E> es;
        auto shorts=[&](unsigned tag,std::vector<unsigned long long> u){es.push_back({tag,3,u,{},{}});};
        auto longs=[&](unsigned tag,std::vector<unsigned long long> u){es.push_back({tag,bigtiff?16u:4u,u,{},{}});};
        auto doubles=[&](unsigned tag,std::vector<double> d){es.push_back({tag,12,{},d,{}});};
        auto ascii=[&](unsigned tag,const std::string &a){if(!a.empty())es.push_back({tag,2,{},{},a+'\0'});};
        if(g.subfile)longs(254,{g.subfile});
        shorts(256,{(unsigned long long)g.w});
        shorts(257,{(unsigned long long)g.h});
        shorts(258,std::vector<unsigned long long>((size_t)g.spp,(unsigned long long)g.bits));
        shorts(259,{(unsigned long long)g.compression});
        shorts(262,{1});
        ascii(270,g.description);
        if(!g.tiled)
        {
            longs(273,offs);
            shorts(277,{(unsigned long long)g.spp});
            shorts(278,{(unsigned long long)g.rows_per_strip});
            longs(279,cnts);
        }
        else shorts(277,{(unsigned long long)g.spp});
        shorts(284,{(unsigned long long)g.planar});
        if(g.predictor!=1)shorts(317,{(unsigned long long)g.predictor});
        if(g.tiled)
        {
            shorts(322,{(unsigned long long)g.tw});
            shorts(323,{(unsigned long long)g.th});
            longs(324,offs);
            longs(325,cnts);
        }
        shorts(339,std::vector<unsigned long long>((size_t)g.spp,(unsigned long long)g.format));
        ascii(33432,g.copyright);
        doubles(33550,{g.dlon,g.dlat,0.0});
        //(the tie point: the first node for PixelIsPoint, its cell's corner for PixelIsArea)
        const double half=g.point?0.0:0.5;
        doubles(33922,{0,0,0,g.lon0-half*g.dlon,g.lat0+half*g.dlat,0});
        if(g.keys==2)
            shorts(34735,{1,1,0,3, 1024,0,1,(unsigned long long)g.model, 1025,0,1,(unsigned long long)(g.point?2:1), 2048,0,1,4326});
        else if(g.keys==1)shorts(34735,{1,1,0,1, 1025,0,1,(unsigned long long)(g.point?2:1)});
        ascii(42112,g.xml);
        ascii(42113,g.nodata);
        std::sort(es.begin(),es.end(),[](const E &a,const E &b){return a.tag<b.tag;});
        //(values that don't fit in an entry: written before the IFD)
        std::vector<unsigned long long> data_at(es.size(),0);
        const size_t inl=bigtiff?8:4;
        auto size_of=[&](const E &e)->size_t
        {
            const size_t ts=(e.type==3)?2:((e.type==4)?4:((e.type==2)?1:8));
            const size_t n=(e.type==2)?e.a.size():((e.type==12)?e.d.size():e.u.size());
            return ts*n;
        };
        auto write_vals=[&](const E &e)
        {
            if(e.type==2)f.s+=e.a;
            else if(e.type==12)for(double d:e.d)f.put_double(d);
            else for(unsigned long long u:e.u)f.put(u,(e.type==3)?2:((e.type==4)?4:8));
        };
        for(size_t i=0;i<es.size();i++)
            if(size_of(es[i])>inl)
            {
                if(f.s.size()%2)f.s+='\0';
                data_at[i]=f.s.size();
                write_vals(es[i]);
            }
        if(f.s.size()%2)f.s+='\0';
        const unsigned long long ifd_at=f.s.size();
        //(the previous IFD's next, or the header's first)
        {
            Bytes p;
            p.big=big;
            p.put(ifd_at,bigtiff?8:4);
            f.s.replace(prev_next_at,p.s.size(),p.s);
        }
        f.put(es.size(),bigtiff?8:2);
        for(size_t i=0;i<es.size();i++)
        {
            const E &e=es[i];
            f.put(e.tag,2);
            f.put(e.type,2);
            const size_t n=(e.type==2)?e.a.size():((e.type==12)?e.d.size():e.u.size());
            f.put(n,bigtiff?8:4);
            if(size_of(e)>inl)f.put(data_at[i],bigtiff?8:4);
            else
            {
                const size_t before=f.s.size();
                write_vals(e);
                while(f.s.size()<before+inl)f.s+='\0';
            }
        }
        prev_next_at=f.s.size();
        f.put(0,bigtiff?8:4);
    }
    return f.s;
}

//(a smooth function to fill grids with, and its bilinear interpolation's
//exactness: linear in longitude and latitude)
static double plane(double lon,double lat,int s){return 10.0+0.25*lon-0.5*lat+3.0*s;}

static TestGrid plane_grid(int w,int h,double lon0,double lat0,double step,int spp=1)
{
    TestGrid g;
    g.w=w;
    g.h=h;
    g.spp=spp;
    g.lon0=lon0;
    g.lat0=lat0;
    g.dlon=g.dlat=step;
    g.values.resize((size_t)spp*(size_t)w*(size_t)h);
    for(int s=0;s<spp;s++)
        for(int r=0;r<h;r++)
            for(int c=0;c<w;c++)
                g.values[((size_t)s*(size_t)h+(size_t)r)*(size_t)w+(size_t)c]=plane(lon0+c*step,lat0-r*step,s);
    g.xml="<GDALMetadata>\n  <Item name=\"TYPE\">VERTICAL_OFFSET_GEOGRAPHIC_TO_VERTICAL</Item>\n"
          "  <Item name=\"area_of_use\">a test's &amp; more</Item>\n"
          "  <Item name=\"DESCRIPTION\" sample=\"0\" role=\"description\">geoid_undulation</Item>\n"
          "  <Item name=\"UNITTYPE\" sample=\"0\" role=\"unittype\">metre</Item>\n</GDALMetadata>";
    g.copyright="Derived from work by a test. CC BY 4.0 & more";
    return g;
}

//(a classic little-endian TIFF by hand, for the reader's limits: N IFDs,
//each a 4 x 4 float32 grid, plane() from 170 E 40 S a degree apart, all in
//the same strip with the same pixel scale and tie point; EXTRA entries
//(tag, type, count, value or offset) in each, one of a tag the grid has
//in its place; DUP entries added after them as they are, a tag twice;
//BLOB written once after the header, at BLOB_AT, for entries to point at)
struct RawEntry{unsigned tag,type;unsigned long long count,value;};
static std::string raw_tiff(int n,const std::vector<RawEntry> &extra,const std::vector<RawEntry> &dup,
                            const std::string &blob,unsigned long long &blob_at)
{
    Bytes f;
    f.s="II";
    f.put(42,2);
    f.put(0,4);
    const unsigned long long strip_at=f.s.size();
    for(int r=0;r<4;r++)
        for(int c=0;c<4;c++)
        {
            const float v=(float)plane(170.0+c,-40.0-r,0);
            unsigned u=0;
            std::memcpy(&u,&v,4);
            f.put(u,4);
        }
    const unsigned long long scale_at=f.s.size();
    for(double d:{1.0,1.0,0.0})f.put_double(d);
    const unsigned long long tie_at=f.s.size();
    for(double d:{0.0,0.0,0.0,170.0,-40.0,0.0})f.put_double(d);
    blob_at=f.s.size();
    f.s+=blob;
    if(f.s.size()%2)f.s+='\0';
    size_t prev=4;
    for(int k=0;k<n;k++)
    {
        std::vector<RawEntry> es={{256,3,1,4},{257,3,1,4},{258,3,1,32},{259,3,1,1},{273,4,1,strip_at},{277,3,1,1},
                                  {278,3,1,4},{279,4,1,64},{339,3,1,3},{33550,12,3,scale_at},{33922,12,6,tie_at}};
        for(const RawEntry &x:extra)
        {
            bool in=false;
            for(RawEntry &e:es)if(e.tag==x.tag){e=x;in=true;}
            if(!in)es.push_back(x);
        }
        std::sort(es.begin(),es.end(),[](const RawEntry &a,const RawEntry &b){return a.tag<b.tag;});
        for(const RawEntry &x:dup)
        {
            size_t at=0;
            while(at<es.size()&&es[at].tag<=x.tag)at++;
            es.insert(es.begin()+(long)at,x);
        }
        const unsigned long long ifd_at=f.s.size();
        {
            Bytes p;
            p.put(ifd_at,4);
            f.s.replace(prev,4,p.s);
        }
        f.put(es.size(),2);
        for(const RawEntry &e:es)
        {
            f.put(e.tag,2);
            f.put(e.type,2);
            f.put(e.count,4);
            f.put(e.value,4);
        }
        prev=f.s.size();
        f.put(0,4);
    }
    return f.s;
}

}

static void test_datum_framework()
{
    namespace fs=std::filesystem;
    using namespace dfw;
    const std::string dir=(fs::temp_directory_path()/("gnss_test_dfw_"+std::to_string((int)getpid()))).string();
    std::error_code ec;
    fs::remove_all(dir,ec);
    fs::create_directories(dir,ec);

    //---- LZW: TIFF's, early change and a clear when the table fills, as
    //libtiff writes it; a stream cut short keeps what came
    {
        std::mt19937 rng(7);
        std::string in;
        for(int i=0;i<20000;i++)in+=(char)("abcdefgh"[rng()%8]);
        in+=std::string(3000,'z');
        const std::string enc=lzw_encode(in);
        std::string dec,err;
        const bool ok=tiff_lzw_decode(enc,in.size(),dec,err);
        std::string cut,err2;
        const bool ok2=tiff_lzw_decode(enc.substr(0,enc.size()/2),in.size(),cut,err2);
        std::string bad,err3;
        const bool refused=!tiff_lzw_decode(std::string("\x00\x01\x02",3),10,bad,err3)&&!err3.empty();
        check(ok&&(dec==in)&&ok2&&(cut.compare(0,cut.size()/3,in,0,cut.size()/3)==0)&&refused,
              "geotiff: TIFF LZW decoded (9 to 12 bit codes, early change, a clear when full; a cut stream keeps what came; "
              "TIFF 5's old LZW refused)");
    }

    //---- PROJ's documented layouts: each read back node for node and
    //interpolated bilinearly (exact on a plane), every combination of
    //byte order, classic and BigTIFF, tiles and strips, compression and
    //predictor, sample type, and both raster types
    {
        struct Case{const char *what;int compression,predictor,bits,format;bool tiled,big,bigtiff,point;int planar,spp;};
        const Case cases[]=
        {
            {"float32 tiles DEFLATE predictor 3 (PROJ's own)",8,3,32,3,true,false,false,true,1,1},
            {"the same big-endian",8,3,32,3,true,true,false,true,1,1},
            {"the same BigTIFF",8,3,32,3,true,false,true,true,1,1},
            {"float32 strips LZW predictor 2",5,2,32,3,false,false,false,true,1,1},
            {"float32 strips LZW predictor 3, big-endian",5,3,32,3,false,true,false,false,1,1},
            {"float64 tiles uncompressed",1,1,64,3,true,false,false,true,1,1},
            {"float64 DEFLATE predictor 3 big-endian BigTIFF",8,3,64,3,true,true,true,false,1,1},
            {"int32 strips DEFLATE predictor 2",8,2,32,2,false,false,false,true,1,1},
            {"two samples, planar separate (an offset grid's)",8,3,32,3,true,false,false,true,2,2},
            {"two samples, contiguous",8,3,32,3,true,true,false,true,1,2},
            {"three samples contiguous, strips, predictor 2 LZW",5,2,32,3,false,false,false,false,1,3},
        };
        std::string fails;
        int n_ok=0;
        for(const Case &k:cases)
        {
            TestGrid g=plane_grid(37,23,170.0,-30.0,0.25,k.spp);
            g.compression=k.compression;
            g.predictor=k.predictor;
            g.bits=k.bits;
            g.format=k.format;
            g.tiled=k.tiled;
            g.point=k.point;
            g.planar=k.planar;
            g.rows_per_strip=5;
            if(k.format!=3)
            {
                //(integers: values in mm, SCALE 0.001 and OFFSET 5 m in the metadata)
                for(double &v:g.values)v=std::round((v-5.0)*1000.0);
                g.xml="<GDALMetadata><Item name=\"TYPE\">VERTICAL_OFFSET_GEOGRAPHIC_TO_VERTICAL</Item>"
                      "<Item name=\"SCALE\" sample=\"0\" role=\"scale\">0.001</Item>"
                      "<Item name=\"OFFSET\" sample=\"0\" role=\"offset\">5</Item></GDALMetadata>";
            }
            const std::string bytes=write_tiff({g},k.big,k.bigtiff);
            GeoTiff t;
            std::string err;
            bool ok=t.open_memory(bytes,"case.tif",err)&&(t.grids().size()==1);
            if(ok)
            {
                const GeoTiffGrid &q=t.grids()[0];
                ok=(q.width==37)&&(q.height==23)&&(q.samples==k.spp)&&(std::fabs(q.lon0-170.0)<1e-12)&&
                   (std::fabs(q.lat0+30.0)<1e-12)&&(q.pixel_is_point==k.point)&&(q.epsg==4326);
                //(floats exactly; integers to their millimetre)
                const double tol=(k.format==3)?2e-5:6e-4;
                for(int s=0;ok&&s<k.spp;s++)
                    for(int r=0;ok&&r<23;r+=3)
                        for(int c=0;ok&&c<37;c+=4)
                        {
                            double v=0;
                            std::string e;
                            ok=t.node(0,s,c,r,v,e)&&(std::fabs(v-plane(170.0+c*0.25,-30.0-r*0.25,s))<tol);
                        }
                for(int s=0;ok&&s<k.spp;s++)
                    for(double la=-30.0;ok&&la>=-35.5;la-=0.37)
                        for(double lo=170.0;ok&&lo<=179.0;lo+=0.61)
                        {
                            double v=0;
                            ok=t.bilinear(la,lo,s,v)&&(std::fabs(v-plane(lo,la,s))<tol);
                        }
                if(k.spp==1&&k.format==3)ok=ok&&(t.metadata("TYPE")=="VERTICAL_OFFSET_GEOGRAPHIC_TO_VERTICAL")&&
                                            (t.copyright()=="Derived from work by a test. CC BY 4.0 & more")&&(t.metadata("area_of_use")=="a test's & more")&&
                                            (q.sample_description[0]=="geoid_undulation")&&(q.sample_unit[0]=="metre");
            }
            if(ok)n_ok++;
            else fails+=std::string(" [")+k.what+": "+err+"]";
        }
        check(n_ok==(int)(sizeof cases/sizeof cases[0]),
              "geotiff: PROJ's grid layouts read node for node and bilinearly ("+std::to_string(n_ok)+" of "+
              std::to_string(sizeof cases/sizeof cases[0])+": tiles and strips, LE and BE, classic and BigTIFF, none, LZW and "
              "DEFLATE, predictors 1 2 3, float32/64 and int32 with SCALE and OFFSET, 1 to 3 samples contiguous or separate, "
              "PixelIsPoint and PixelIsArea; the licence in the copyright tag kept)"+fails);
    }

    //---- subgrids (a finer grid inside, after its parent, named), an
    //overview IFD skipped, nodata, the edges, a longitude 360 out, and a
    //grid round the earth wrapping across 180
    {
        TestGrid parent=plane_grid(21,21,160.0,-30.0,1.0);
        parent.xml="<GDALMetadata><Item name=\"grid_name\">parent</Item></GDALMetadata>";
        TestGrid child=plane_grid(41,41,170.0,-40.0,0.125);
        for(double &v:child.values)v+=100.0;    //(so it's plain which answered)
        child.xml="<GDALMetadata><Item name=\"grid_name\">child</Item><Item name=\"parent_grid_name\">parent</Item></GDALMetadata>";
        child.nodata="-32768";
        child.values[(size_t)(10*41+10)]=-32768;
        TestGrid overview=plane_grid(11,11,160.0,-30.0,2.0);
        overview.subfile=1;
        const std::string bytes=write_tiff({parent,child,overview},false,false);
        GeoTiff t;
        std::string err;
        const bool open=t.open_memory(bytes,"subgrids.tif",err)&&(t.grids().size()==2);
        double vp=0,vc=0,vw=0,vx=0,nd=0;
        std::string why;
        const bool p_ok=open&&t.bilinear(-33.3,163.7,0,vp)&&(std::fabs(vp-plane(163.7,-33.3,0))<2e-5);
        const bool c_ok=open&&t.bilinear(-41.3,172.6,0,vc)&&(std::fabs(vc-100.0-plane(172.6,-41.3,0))<2e-5);
        const bool wrap=open&&t.bilinear(-33.3,163.7-360.0,0,vw)&&(std::fabs(vw-vp)<1e-12);
        const bool nodata=open&&!t.bilinear(-41.25+0.06,171.25+0.06,0,nd,&why)&&(why.find("no value")!=std::string::npos);
        const bool corner=open&&t.bilinear(-50.0,180.0,0,vx)&&(std::fabs(vx-plane(180.0,-50.0,0))<2e-5);
        const bool outside=open&&!t.bilinear(-51.0,175.0,0,vx)&&!t.bilinear(-40.0,181.5,0,vx);
        const bool names=open&&(t.grids()[1].grid_name=="child")&&(t.grids()[1].parent_grid_name=="parent")&&(t.grid_at(-41.3,172.6)==1);
        //(a 1 degree grid round the earth, its last column at 179 E: 179.5 E
        //interpolates between it and the first, 180 W)
        TestGrid globe=plane_grid(360,181,-180.0,90.0,1.0);
        for(int r=0;r<181;r++)for(int c=0;c<360;c++)globe.values[(size_t)r*360+(size_t)c]=std::cos((-180.0+c)*M_PI/180.0)+0.01*r;
        GeoTiff gt;
        const bool gopen=gt.open_memory(write_tiff({globe},false,false),"globe.tif",err)&&gt.grids()[0].global_lon();
        double a=0,b=0;
        const bool gwrap=gopen&&gt.bilinear(-0.5,179.5,0,a)&&gt.bilinear(-0.5,-180.5,0,b)&&
                         (std::fabs(a-(0.5*(std::cos(179.0*M_PI/180.0)+std::cos(-180.0*M_PI/180.0))+0.01*90.5))<1e-6)&&
                         (std::fabs(a-b)<1e-12);
        check(open&&p_ok&&c_ok&&wrap&&nodata&&corner&&outside&&names&&gwrap,
              "geotiff: a subgrid answers inside it, its parent elsewhere; an overview skipped; a nodata node among the four "
              "refused; the edges and 360 out; a grid round the earth wraps across 180");
    }

    //---- as PROJ reads its own test grids: a subgrid whose GeoKeys hold
    //the raster type alone (test_vgrid_with_subgrid's), or none at all, is
    //a geographic grid; a projected one is refused; GDAL_NODATA's
    //-88.8888000000000034 finds a float32 grid's -88.8888 (single
    //precision, test_vgrid_nodata's); a geoid's channel by its description:
    //the first grid described otherwise refused
    //(test_vgrid_invalid_channel_type's), a later one passed over, a
    //hydroid_height in a second sample found
    {
        TestGrid parent=plane_grid(21,21,160.0,-30.0,1.0);
        TestGrid child=plane_grid(41,41,170.0,-40.0,0.125);
        for(double &v:child.values)v+=100.0;
        child.keys=1;
        TestGrid child2=plane_grid(9,9,162.0,-32.0,0.25);
        for(double &v:child2.values)v+=200.0;
        child2.keys=0;
        GeoTiff t;
        std::string err;
        double v1=0,v2=0;
        const bool keys=t.open_memory(write_tiff({parent,child,child2},false,false),"keys.tif",err)&&(t.grids().size()==3)&&
                        t.grids()[1].pixel_is_point&&t.grids()[2].pixel_is_point&&
                        t.bilinear(-41.3,172.6,0,v1)&&(std::fabs(v1-100.0-plane(172.6,-41.3,0))<2e-5)&&
                        t.bilinear(-33.1,162.6,0,v2)&&(std::fabs(v2-200.0-plane(162.6,-33.1,0))<2e-5);
        TestGrid proj=plane_grid(8,8,170.0,-40.0,0.5);
        proj.model=1;
        GeoTiff tp;
        std::string ep;
        const bool projected=!tp.open_memory(write_tiff({proj},false,false),"projected.tif",ep)&&(ep.find("projected")!=std::string::npos);

        TestGrid nd=plane_grid(16,16,170.0,-40.0,0.5);
        nd.nodata="-88.8888000000000034";
        nd.values[(size_t)(5*16+5)]=-88.8888;
        GeoTiff tn;
        std::string en,why;
        double vn=0,vok=0;
        const bool nodata=tn.open_memory(write_tiff({nd},false,false),"nodata.tif",en)&&
                          !tn.bilinear(-42.6,172.6,0,vn,&why)&&(why.find("no value")!=std::string::npos)&&
                          tn.bilinear(-41.1,171.1,0,vok)&&(std::fabs(vok-plane(171.1,-41.1,0))<2e-5);

        TestGrid bad=plane_grid(8,8,170.0,-40.0,0.5);
        bad.xml="<GDALMetadata><Item name=\"DESCRIPTION\" sample=\"0\" role=\"description\">invalid_channel_type</Item></GDALMetadata>";
        const std::string bad_path=dir+"/channel.tif";
        {
            std::ofstream f(bad_path,std::ios::binary);
            f<<write_tiff({bad},false,false);
        }
        GeoTiffGeoid gb;
        std::string eb;
        const bool refused=!gb.load(bad_path,eb)&&!gb.loaded()&&(eb.find("none as a height offset")!=std::string::npos);
        TestGrid acc=plane_grid(41,41,170.0,-40.0,0.125);
        for(double &v:acc.values)v+=100.0;
        acc.xml="<GDALMetadata><Item name=\"DESCRIPTION\" sample=\"0\" role=\"description\">accuracy</Item></GDALMetadata>";
        TestGrid hyd=plane_grid(9,9,162.0,-32.0,0.25,2);
        hyd.xml="<GDALMetadata><Item name=\"DESCRIPTION\" sample=\"0\" role=\"description\">other</Item>"
                "<Item name=\"DESCRIPTION\" sample=\"1\" role=\"description\">hydroid_height</Item></GDALMetadata>";
        const std::string geoid_path=dir+"/channels.tif";
        {
            std::ofstream f(geoid_path,std::ios::binary);
            f<<write_tiff({parent,acc,hyd},false,false);
        }
        GeoTiffGeoid gg;
        std::string eg;
        double n1=0,n2=0;
        const bool channels=gg.load(geoid_path,eg)&&gg.loaded()&&(gg.sample()==0)&&
                            gg.undulation(-41.3,172.6,n1)&&(std::fabs(n1-plane(172.6,-41.3,0))<2e-5)&&
                            gg.undulation(-33.1,162.6,n2)&&(std::fabs(n2-plane(162.6,-33.1,1))<2e-5);
        check(keys&&projected&&nodata&&refused&&channels,
              "geotiff: as PROJ reads its test grids: a subgrid's GeoKeys with the raster type alone, or none, read as "
              "geographic; a projected grid refused; GDAL_NODATA -88.8888000000000034 finds a float32 -88.8888; a geoid's "
              "channel by description (the first grid described otherwise refused, a later one passed over, hydroid_height "
              "in sample 1 found)"+(err.empty()?"":" ["+err+"]")+(en.empty()?"":" ["+en+"]")+(eg.empty()?"":" ["+eg+"]"));
    }

    //---- damage refused, never read past: a file cut short, an offset past
    //its end, a compression not read (ZSTD), not a TIFF; and from a file
    {
        TestGrid g=plane_grid(16,16,170.0,-40.0,0.5);
        g.compression=8;
        g.predictor=3;
        const std::string good=write_tiff({g},false,false);
        GeoTiff t;
        std::string e1,e2,e3,e4,e5;
        const bool cut=!t.open_memory(good.substr(0,good.size()-40),"cut.tif",e1)||![&]{double v=0;std::string e;return t.node(0,0,3,3,v,e);}();
        TestGrid z=g;
        z.compression=50000;
        const std::string zstd=write_tiff({z},false,false);
        GeoTiff tz;
        const bool zr=!tz.open_memory(zstd,"zstd.tif",e2)&&(e2.find("ZSTD")!=std::string::npos);
        GeoTiff tn;
        const bool nr=!tn.open_memory("PK\x03\x04 not a tiff at all","x.zip",e3)&&!e3.empty();
        const std::string path=dir+"/grid.tif";
        {
            std::ofstream f(path,std::ios::binary);
            f<<good;
        }
        GeoTiff tf;
        double v=0;
        const bool from_file=tf.open(path,e4)&&tf.bilinear(-42.1,173.3,0,v)&&(std::fabs(v-plane(173.3,-42.1,0))<2e-5);
        GeoTiff tm;
        const bool missing=!tm.open(dir+"/none.tif",e5)&&!e5.empty();
        check(cut&&zr&&nr&&from_file&&missing,
              "geotiff: a file cut short, ZSTD, a zip and a missing file refused with a reason; one read from a file");
    }

    //---- georeferencing a lookup can use, and no lookup that loops: a tie
    //point 1e20 degrees east (the 8 Dec review's file: grid_at and bilinear
    //turned a longitude 360 degrees at a time for ever, and the product
    //check kept it in the cache), one 600 east, a spacing past a turn,
    //columns more than once round the earth, rows 200 degrees apart:
    //refused, by the product check too; a grid in 0 to 360 from 359 E read
    //across 0; a longitude of 1e20 in a good grid answered at once
    {
        auto refused=[&](const TestGrid &g,std::string &e)
        {
            GeoTiff t;
            return !t.open_memory(write_tiff({g},false,false),"bad.tif",e)&&!e.empty();
        };
        std::string e1,e2,e3,e4,e5;
        TestGrid far=plane_grid(4,4,0.0,0.0,1.0);
        far.lon0=1e20;
        TestGrid past=plane_grid(4,4,600.0,-40.0,1.0);
        TestGrid step=plane_grid(4,4,0.0,-40.0,1.0);
        step.dlon=400.0;
        TestGrid wide=plane_grid(400,4,-180.0,-40.0,1.0);
        TestGrid tall=plane_grid(4,1,170.0,-40.0,1.0);
        tall.dlat=200.0;
        const bool geometry=refused(far,e1)&&refused(past,e2)&&refused(step,e3)&&refused(wide,e4)&&refused(tall,e5);
        const std::string far_path=dir+"/far.tif";
        {
            std::ofstream f(far_path,std::ios::binary);
            f<<write_tiff({far},false,false);
        }
        std::string why;
        const bool checked=!product_check_file("GRID",far_path,"",why)&&!why.empty();
        //(a grid from 359 E in 0 to 360: 0.25 E is 360.25 in it)
        GeoTiff t0;
        std::string e0;
        double v0=0;
        const bool from_359=t0.open_memory(write_tiff({plane_grid(5,4,359.0,-40.0,0.5)},false,false),"east.tif",e0)&&
                            (t0.grid_at(-40.7,0.25)==0)&&t0.bilinear(-40.7,0.25,0,v0)&&
                            (std::fabs(v0-plane(360.25,-40.7,0))<2e-5);
        //(a longitude of +-1e20 in a good grid: no value, at once. On a
        //thread with a deadline, so a lookup that loops fails the check
        //rather than the suite)
        bool prompt=false;
        {
            auto t=std::make_shared<GeoTiff>();
            std::string e;
            if(t->open_memory(write_tiff({plane_grid(8,8,170.0,-40.0,0.5)},false,false),"good.tif",e))
            {
                auto done=std::make_shared<std::atomic<int>>(0);
                std::thread th([t,done]
                {
                    double v=0;
                    const bool none=(t->grid_at(-41.0,1e20)<0)&&!t->bilinear(-41.0,-1e20,0,v);
                    //(in a grid named: its edge, as ever (it clamps); what
                    //counts is that it returns)
                    (void)t->bilinear_in(0,-41.0,1e20,0,v);
                    *done=none?1:2;
                });
                for(int i=0;(i<500)&&(*done==0);i++)std::this_thread::sleep_for(std::chrono::milliseconds(10));
                prompt=(*done==1);
                if(*done!=0)th.join();
                else th.detach();
            }
        }
        check(geometry&&checked&&from_359&&prompt,
              "geotiff: a tie point 1e20 or 600 degrees east, a spacing past a turn, columns more than once round, rows 200 "
              "degrees apart refused (the product check too: \""+why+"\"); a grid from 359 E read at 0.25 E; a longitude of "
              "1e20 answered at once (they looped for ever)"+(geometry?"":" ["+e1+"|"+e2+"|"+e3+"|"+e4+"|"+e5+"]")+
              (from_359?"":" ["+e0+"]"));
    }

    //---- a file's tags cost no more than the file: tags the reader doesn't
    //use aren't read (the 8 Dec review's file: 4,096 tags on one 256 KB
    //block, each value decoded at 16 bytes, asked for 16 GB), a tag twice
    //is read the first time, and the IFDs' and tags' bytes read together
    //are held to twice the file's size (64 IFDs each pointing a 256 KB tie
    //point list at the same bytes: refused)
    {
        unsigned long long at=0;
        const std::string blob(4096,'\x5a');
        std::vector<RawEntry> junk;
        for(unsigned i=0;i<3000;i++)junk.push_back({50000+i,1,4096,0});
        raw_tiff(1,{},{},blob,at);
        for(RawEntry &j:junk)j.value=at;
        GeoTiff ta;
        std::string ea;
        double va=0;
        const std::string junky=raw_tiff(1,junk,{},blob,at);
        const bool unread=ta.open_memory(junky,"junk.tif",ea)&&ta.bilinear(-41.5,171.5,0,va)&&
                          (std::fabs(va-plane(171.5,-41.5,0))<2e-5);
        //(GDAL_METADATA twice: the first's TYPE)
        const std::string m1="<GDALMetadata><Item name=\"TYPE\">VERTICAL_OFFSET_GEOGRAPHIC_TO_VERTICAL</Item></GDALMetadata>";
        const std::string m2="<GDALMetadata><Item name=\"TYPE\">HORIZONTAL_OFFSET</Item></GDALMetadata>";
        const std::string texts=m1+'\0'+m2+'\0';
        raw_tiff(1,{},{},texts,at);
        GeoTiff tt;
        std::string et;
        const bool first=tt.open_memory(raw_tiff(1,{{42112,2,m1.size()+1,at}},{{42112,2,m2.size()+1,at+m1.size()+1}},texts,at),
                                        "twice.tif",et)&&(tt.metadata("TYPE")=="VERTICAL_OFFSET_GEOGRAPHIC_TO_VERTICAL");
        //(64 IFDs, each with a tie point list of 32,768 doubles on the same
        //256 KB: 16 MB read from a 270 KB file)
        std::string ties;
        {
            Bytes b;
            for(double d:{0.0,0.0,0.0,170.0,-40.0,0.0})b.put_double(d);
            while(b.s.size()<(256u<<10))b.put_double(0.0);
            ties=b.s;
        }
        raw_tiff(1,{},{},ties,at);
        GeoTiff tb;
        std::string eb;
        const std::string bomb=raw_tiff(64,{{33922,12,ties.size()/8,at}},{},ties,at);
        const bool held=!tb.open_memory(bomb,"bomb.tif",eb)&&(eb.find("twice the file")!=std::string::npos);
        GeoTiff t1;
        std::string e1;
        const bool one=t1.open_memory(raw_tiff(1,{{33922,12,ties.size()/8,at}},{},ties,at),"one.tif",e1);
        check(unread&&first&&held&&one,
              "geotiff: 3,000 tags it doesn't use on the same 4 KB passed over unread (decoded at 16 bytes a value they "
              "asked 196 MB); GDAL_METADATA twice: the first read; 64 IFDs each reading the same 256 KB refused (\""+eb+
              "\"), one reading it read"+(unread?"":" ["+ea+"]")+(first?"":" ["+et+"]")+(one?"":" ["+e1+"]"));
    }

    //---- IERS's table: EUREF TN1's examples (one station, ITRF2020 to
    //ITRF2014 and ITRF2000 at 2010.0 and 2020.0, 0.1 mm as printed), both
    //ways; ETRF2020 by TN1's rotation rates (the convention); LINZ's rows
    //composing to IERS's; and IERS's ITRF2014 table composing too
    {
        struct Ex{double year;double x20[3],x14[3],x00[3],etrf20[3];};
        const Ex ex[2]=
        {
            {2010.0,{4027893.6750,307045.9069,4919475.1721},{4027893.6719,307045.9064,4919475.1704},
                    {4027893.6812,307045.9082,4919475.1547},{4027893.9585,307045.5550,4919474.9619}},
            {2020.0,{4027893.5389,307046.0755,4919475.2745},{4027893.5358,307046.0740,4919475.2748},
                    {4027893.5505,307046.0772,4919475.2456},{4027893.9574,307045.5561,4919474.9643}},
        };
        //(TN1's Table 1: ETRF2020 from ITRF2020, rotation rates only, at 1989.0)
        const HelmertSet etrf2020{"tn1:itrf2020>etrf2020","itrf2020","etrf2020",{0,0,0,0,0,0,0},
                                  {0,0,0,0,0.086,0.519,-0.753},1989.0,"EUREF TN1 Table 1"};
        double worst=0,worst_back=0,worst_e=0;
        for(const Ex &e:ex)
        {
            const double mjd=datum_mjd_of_decimal_year(e.year);
            DatumEngine eng;
            DatumCoords c14,c00;
            eng.to_datum(*datum_find("itrf2014"),e.x20,mjd,c14);
            eng.to_datum(*datum_find("itrf2000"),e.x20,mjd,c00);
            double h14[3],et[3],b00[3];
            helmert_apply(*helmert_set("iers:itrf2020>itrf2014"),1.0,e.x20,e.year,h14);
            helmert_apply(etrf2020,1.0,e.x20,e.year,et);
            DatumCoords in;
            for(int k=0;k<3;k++)in.xyz[k]=e.x00[k];
            eng.from_datum(*datum_find("itrf2000"),in,mjd,b00);
            for(int k=0;k<3;k++)
            {
                worst=std::max({worst,std::fabs(c14.xyz[k]-e.x14[k]),std::fabs(h14[k]-e.x14[k]),std::fabs(c00.xyz[k]-e.x00[k])});
                worst_back=std::max(worst_back,std::fabs(b00[k]-e.x20[k]));
                worst_e=std::max(worst_e,std::fabs(et[k]-e.etrf20[k]));
            }
        }
        //(LINZ's rows through ITRF96 against IERS's at each frame, 1990 to 2030)
        double worst_linz=0;
        const char *frames[4][2]={{"itrf2014","linz:itrf2014>itrf96"},{"itrf2008","linz:itrf2008>itrf96"},
                                  {"itrf2005","linz:itrf2005>itrf96"},{"itrf2000","linz:itrf2000>itrf96"}};
        const double x[3]={-4787264.0,436000.0,-4179000.0};
        for(const auto &fr:frames)
            for(double y=1990.0;y<=2030.0;y+=5.0)
            {
                double a96[3],a[3],b[3];
                helmert_apply(*helmert_set("linz:itrf2020>itrf96"),1.0,x,y,a96);
                helmert_apply(*helmert_set(fr[1]),-1.0,a96,y,a);
                helmert_apply(*helmert_set(std::string("iers:itrf2020>")+fr[0]),1.0,x,y,b);
                for(int k=0;k<3;k++)worst_linz=std::max(worst_linz,std::fabs(a[k]-b[k]));
            }
        //(IERS's ITRF2014 table at 2010.0, as PROJ 8.2.1's ITRF2014 file has
        //it: ITRF2014 to ITRF2008 T 1.6 1.9 2.4 mm, D -0.02 ppb, rates 0 0
        //-0.1 mm/yr, 0.03 ppb/yr; to ITRF2005 T 2.6 1.0 -2.3, D 0.92, rates
        //0.3 0 -0.1, 0.03)
        const HelmertSet i14_08{"x","itrf2014","itrf2008",{1.6,1.9,2.4,-0.02,0,0,0},{0,0,-0.1,0.03,0,0,0},2010.0,"IERS ITRF2014 table"};
        const HelmertSet i14_05{"x","itrf2014","itrf2005",{2.6,1.0,-2.3,0.92,0,0,0},{0.3,0,-0.1,0.03,0,0,0},2010.0,"IERS ITRF2014 table"};
        double worst_14=0;
        for(double y=2000.0;y<=2030.0;y+=10.0)
        {
            double a14[3],a08[3],a05[3],d08[3],d05[3];
            helmert_apply(*helmert_set("iers:itrf2020>itrf2014"),1.0,x,y,a14);
            helmert_apply(i14_08,1.0,a14,y,a08);
            helmert_apply(i14_05,1.0,a14,y,a05);
            helmert_apply(*helmert_set("iers:itrf2020>itrf2008"),1.0,x,y,d08);
            helmert_apply(*helmert_set("iers:itrf2020>itrf2005"),1.0,x,y,d05);
            for(int k=0;k<3;k++)worst_14=std::max({worst_14,std::fabs(a08[k]-d08[k]),std::fabs(a05[k]-d05[k])});
        }
        check((worst<0.15e-3)&&(worst_back<0.15e-3)&&(worst_e<0.15e-3)&&(worst_linz<1e-8)&&(worst_14<1e-5),
              fmt("datums: IERS's ITRF2020 table against EUREF TN1's examples, %.3f mm (ITRF2014 and ITRF2000 at 2010.0 and "
                  "2020.0, both ways; TN1 prints 0.1 mm); ETRF2020 by TN1's rates %.3f mm; LINZ's rows compose to IERS's within "
                  "%.1g mm (ITRF2014 to ITRF2000, 1990 to 2030); IERS's ITRF2014 table composes to its ITRF2020 rows within %.1g mm",
                  worst*1e3,worst_e*1e3,worst_linz*1e3,worst_14*1e3));
    }

    //---- ITRF2020-PMM: Table 1's rates (degrees a million years) from the
    //poles transcribed; the Eurasian plate's velocity at TN1's station
    //against its ITRF2020 velocity there (TN1: -13.61 16.86 10.24 mm/yr),
    //horizontal; the plate-fixed frame from 2020.0 back to 2010.0 against
    //the station's own 2010.0; no vertical; there and back
    {
        const struct {const char *code;double omega;} t1[13]={{"AMUR",0.281},{"ANTA",0.220},{"ARAB",0.509},{"AUST",0.627},
            {"CARB",0.447},{"EURA",0.255},{"INDI",0.511},{"NAZC",0.629},{"NOAM",0.187},{"NUBI",0.258},{"PCFC",0.672},
            {"SOAM",0.115},{"SOMA",0.313}};
        double worst_om=0;
        int n_sites=0;
        for(const auto &r:t1)
        {
            const PlatePole *p=pmm_plate(r.code);
            if(!p){worst_om=1;continue;}
            const double om=std::sqrt(p->w[0]*p->w[0]+p->w[1]*p->w[1]+p->w[2]*p->w[2])*1e-3/3600.0*1e6;
            worst_om=std::max(worst_om,std::fabs(om-r.omega));
            n_sites+=p->sites;
        }
        const double x10[3]={4027893.6750,307045.9069,4919475.1721},x20[3]={4027893.5389,307046.0755,4919475.2745};
        const double vi[3]={-0.01361,0.01686,0.01024};
        double v[3];
        pmm_velocity(*pmm_plate("EURA"),x20,v);
        double lat=0,lon=0,h=0;
        grs80_from_ecef(x20,lat,lon,h);
        const double cl=std::cos(lat*M_PI/180),sl=std::sin(lat*M_PI/180),co=std::cos(lon*M_PI/180),so=std::sin(lon*M_PI/180);
        auto en=[&](const double a[3],double &e,double &n,double &u)
        {
            e=-so*a[0]+co*a[1];
            n=-sl*co*a[0]-sl*so*a[1]+cl*a[2];
            u=cl*co*a[0]+cl*so*a[1]+sl*a[2];
        };
        double ve=0,vn=0,vu=0,ie=0,in=0,iu=0;
        en(v,ve,vn,vu);
        en(vi,ie,in,iu);
        const double dv=std::hypot(ve-ie,vn-in);
        double fixed[3],back[3];
        pmm_fix(*pmm_plate("EURA"),x20,2020.0,2010.0,fixed);
        pmm_unfix(*pmm_plate("EURA"),fixed,2020.0,2010.0,back);
        double de=0,dn=0,du=0;
        const double d[3]={fixed[0]-x10[0],fixed[1]-x10[1],fixed[2]-x10[2]};
        en(d,de,dn,du);
        const double round=std::fabs(back[0]-x20[0])+std::fabs(back[1]-x20[1])+std::fabs(back[2]-x20[2]);
        //(the catalogue's plate-fixed datum is the same step)
        DatumEngine eng;
        DatumCoords c;
        eng.to_datum(*datum_find("plate:EURA"),x20,datum_mjd_of_decimal_year(2020.0),c);
        double f2020[3];
        pmm_fix(*pmm_plate("EURA"),x20,2020.0,2020.0,f2020);
        const bool cat=(datum_find("itrf2020-pmm-eura")==datum_find("plate:eura"))&&(datum_find("plate:EURA")->epoch==2020.0)&&
                       (std::fabs(c.xyz[0]-f2020[0])<1e-9)&&(pmm_plates().size()==13)&&(n_sites==518);
        check((worst_om<0.0015)&&(dv<0.5e-3)&&(std::fabs(vu)<1e-12)&&(std::hypot(de,dn)<5e-3)&&(round<1e-6)&&cat,
              fmt("datums: ITRF2020-PMM's 13 poles give Table 1's rates within %.4f deg/Ma (518 sites); the Eurasian plate at "
                  "TN1's station %.2f mm/yr from its ITRF2020 velocity, horizontal; fixed back ten years, %.1f mm from its 2010.0 "
                  "position; there and back %.1g m",worst_om,dv*1e3,std::hypot(de,dn)*1e3,round));
    }

    //---- UTM: PROJ 8.2.1's at 12 places (+proj=utm +ellps=WGS84, its exact
    //transverse Mercator), Norway's and Svalbard's zones, the inverse at
    //PROJ's; NZTM2000's TM at PROJ's numbers (the GUI's test has 42)
    {
        struct P{const char *what;double lat,lon;int zone;bool south;double e,n;};
        const P pts[]=
        {
            {"Paris",48.8566,2.3522,31,false,452482.532703,5411717.176869},
            {"Longyearbyen",78.2232,15.6267,33,false,514278.715113,8683355.469471},
            {"Bergen (32V)",60.39,5.32,32,false,297230.220210,6700510.175254},
            {"Wellington",-41.2866,174.7756,60,true,313731.107631,5427040.404898},
            {"Queenstown",-45.0312,168.6626,59,true,315877.116778,5010925.814505},
            {"New York",40.7128,-74.0060,18,false,583959.372324,4507350.998243},
            {"Adak",51.88,-176.66,1,false,523403.512338,5747746.237613},
            {"Sydney",-33.8688,151.2093,56,true,334368.633648,6250948.345385},
            {"the equator on 3 E",0.0,3.0,31,false,500000.0,0.0},
            {"80 S",-79.9,0.5,31,true,451070.714912,1128524.571853},
            {"Svalbard 35X",83.9,25.0,35,false,476276.993605,9317341.897046},
            {"by 180",-20.0,179.999,60,true,813821.604578,7785707.850368},
        };
        double worst=0;
        bool zones=true;
        std::string zf;
        for(const P &p:pts)
        {
            int z=0;
            bool s=false;
            double e=0,n=0,la=0,lo=0;
            const bool ok=utm_forward(wgs84_ellipsoid(),p.lat,p.lon,z,s,e,n);
            if(!ok||z!=p.zone||s!=p.south){zones=false;zf+=std::string(" ")+p.what;continue;}
            worst=std::max(worst,std::hypot(e-p.e,n-p.n));
            utm_inverse(wgs84_ellipsoid(),z,s,p.e,p.n,la,lo);
            worst=std::max(worst,std::hypot((la-p.lat)*111e3,(lo-p.lon)*111e3*std::cos(p.lat*M_PI/180)));
        }
        //(PROJ's inverse: zone 33N 400000 6500000 and 60S 300000 5400000)
        double l1=0,o1=0,l2=0,o2=0;
        utm_inverse(wgs84_ellipsoid(),33,false,400000,6500000,l1,o1);
        utm_inverse(wgs84_ellipsoid(),60,true,300000,5400000,l2,o2);
        const double inv=std::max(std::hypot((l1-58.6287710487)*111e3,(o1-13.2778067532)*58e3),
                                  std::hypot((l2+41.5266723108)*111e3,(o2-174.6028240283)*83e3));
        const bool rules=(utm_zone(72.5,8.9)==31)&&(utm_zone(72.5,9.0)==33)&&(utm_zone(56.5,2.9)==31)&&(utm_zone(56.5,3.0)==32)&&
                         (utm_zone(63.9,11.9)==32)&&(utm_zone(64.0,5.0)==31)&&(utm_zone(84.0,0.0)==0)&&(utm_zone(-80.0,0.0)==31)&&
                         (utm_zone(-80.1,0.0)==0)&&(utm_zone(0,180.0)==1)&&(utm_zone(0,-180.0)==1)&&(utm_zone(0,179.99)==60);
        //(NZTM2000, PROJ 8.2.1's +proj=tmerc +lat_0=0 +lon_0=173 +k=0.9996 +x_0=1600000 +y_0=10000000 +ellps=GRS80)
        const GridDef *nz=grid_find("nztm2000");
        double e1=0,n1=0,e2=0,n2=0;
        tm_forward(nz->tm,-41.0,175.5,e1,n1);
        tm_forward(nz->tm,-46.0,166.0,e2,n2);
        const double tmw=std::max(std::hypot(e1-1810263.241697,n1-5458232.413927),std::hypot(e2-1058021.874903,n2-4882078.243285));
        check(zones&&rules&&(worst<1e-5)&&(inv<2e-5)&&(tmw<1e-5),
              fmt("datums: UTM within %.2g mm of PROJ's at 12 places and back (Norway's 32V, Svalbard's 33X and 35X, by 80 S "
                  "and by 180), PROJ's inverse within %.2g mm; the zone rules; NZTM2000 within %.2g mm of PROJ's",
                  worst*1e3,inv*1e3,tmw*1e3)+(zones?std::string():" (zone wrong:"+zf+")"));
    }

    //---- the catalogue: keys and aliases, regions (New Zealand's box as
    //nzgd2000_region always had it), the most specific first, the views'
    //region test with its reason, the files and heights
    {
        const bool keys=datum_find("IGS20")&&(datum_find("IGS20")->key=="itrf2020")&&datum_find("IGb08")&&
                        (datum_find("IGb08")->key=="itrf2008")&&(datum_find("NZGD2000")->key=="nzgd2000")&&
                        (datum_find("plate:aust")->key=="itrf2020-pmm-aust")&&!datum_find("wgs72")&&!datum_find("");
        //(the old box's comparisons, at its edges and wrapped)
        std::mt19937 rng(11);
        std::uniform_real_distribution<double> ula(-62.0,-20.0),ulo(-400.0,400.0);
        bool same=true;
        auto old_box=[](double lat,double lon)
        {
            if(!std::isfinite(lat)||!std::isfinite(lon))return false;
            double x=std::fmod(lon,360.0);
            if(x<0)x+=360.0;
            return (lat>=-58.0)&&(lat<=-25.0)&&(x>=158.0)&&(x<=194.0);
        };
        for(int i=0;i<200000;i++)
        {
            const double la=ula(rng),lo=ulo(rng);
            same=same&&(nzgd2000_region(la,lo)==old_box(la,lo));
        }
        for(const double la:{-58.0,-25.0,-25.0000001,-57.9999999,-58.0000001})
            for(const double lo:{158.0,194.0,-166.0,157.9999999,194.0000001,-166.0000001,518.0})
                same=same&&(nzgd2000_region(la,lo)==old_box(la,lo));
        same=same&&!nzgd2000_region(NAN,175.0);
        const std::vector<const DatumDef*> w=datums_at(-41.2866,174.7756),s=datums_at(-33.8688,151.2093);
        bool s_nz=false;
        for(const DatumDef *d:s)s_nz=s_nz||(d->key=="nzgd2000");
        std::string why,why2;
        const bool views=(datum_views().size()==23)&&datum_view_covers(*datum_view_find("nzgd2000"),-41.29,174.78)&&
                         !datum_view_covers(*datum_view_find("nztm2000"),-33.87,151.21,&why)&&(why.find("New Zealand")!=std::string::npos)&&
                         !datum_view_covers(*datum_view_find("utm"),84.5,10.0,&why2)&&(why2.find("84 N")!=std::string::npos)&&
                         datum_view_covers(*datum_view_find("plate-aust"),51.0,0.0);
        const DatumFileDef *eg=datum_file_find("egm2008");
        const bool files=eg&&(eg->kind=="GRID")&&(eg->name=="us_nga_egm08_25.tif")&&(eg->format=="geotiff")&&
                         height_find("egm2008")&&(height_find("egm2008")->file=="egm2008")&&
                         height_find("NZVD2016")&&(height_find("nzvd2016")->datum=="nzgd2000");
        check(keys&&same&&!w.empty()&&(w.front()->key=="nzgd2000")&&!s.empty()&&!s_nz&&views&&files,
              "datums: the catalogue's keys and aliases (IGS20, IGb08, plate:AUST); NZGD2000's region exactly the old box "
              "(200,000 places and its edges); the most specific first; the views' regions with their reasons; EGM2008's file");
    }

    //---- heights: EGM2008 through the framework on a grid round the earth
    //(H = WGS84's h - N, bilinear across 180), and NZGeoid2016 as before
    {
        TestGrid globe=plane_grid(360,181,-180.0,90.0,1.0);
        for(int r=0;r<181;r++)for(int c=0;c<360;c++)globe.values[(size_t)r*360+(size_t)c]=20.0*std::sin((-180.0+c)*M_PI/90.0)+0.1*r;
        const std::string path=dir+"/us_nga_egm08_25.tif";
        {
            std::ofstream f(path,std::ios::binary);
            f<<write_tiff({globe},false,false);
        }
        GeoTiffGeoid g;
        std::string err;
        const bool loaded=g.load(path,err);
        DatumEngine eng;
        eng.set_geoid("egm2008",&g);
        double H=0,N=0;
        const bool h_ok=loaded&&eng.height(*height_find("egm2008"),-0.5,179.5,100.0,H,N)&&
                        (std::fabs(N-(0.5*(20.0*std::sin(179.0*M_PI/90.0)+20.0*std::sin(-180.0*M_PI/90.0))+0.1*90.5))<1e-5)&&
                        (std::fabs(H-(100.0-N))<1e-12);
        //(a GeoTIFF that isn't a geoid refused)
        TestGrid off=plane_grid(8,8,170.0,-40.0,1.0);
        off.xml="<GDALMetadata><Item name=\"TYPE\">HORIZONTAL_OFFSET</Item></GDALMetadata>";
        const std::string opath=dir+"/offset.tif";
        {
            std::ofstream f(opath,std::ios::binary);
            f<<write_tiff({off},false,false);
        }
        GeoTiffGeoid o;
        std::string oerr;
        const bool refused=!o.load(opath,oerr)&&(oerr.find("HORIZONTAL_OFFSET")!=std::string::npos);
        check(h_ok&&refused,"datums: EGM2008's heights through the framework (H = h - N, a grid round the earth, across 180); "
                            "a GeoTIFF that isn't a geoid refused");
    }

    //---- GRID's sources: the PROJ CDN by default ({file} the grid's name);
    //an older sources.conf gets it added; a grid's own rule (SET its id)
    //tried first; a grid fetched once into CACHE/datum under its name; one
    //that doesn't load removed; and the file's state
    {
        const Sources d=Sources::defaults();
        const std::vector<std::string> u=d.urls("GRID","any","us_nga_egm08_25.tif",0,0,0,0);
        const std::string cache=dir+"/cache";
        fs::create_directories(cache,ec);
        {
            std::ofstream f(cache+"/sources.conf");
            f<<"SP3 wum-fin ftp://x/{week}/{file}\nDEFMODEL any /m.zip\nGEOID any /g.zip\nBIA igs-fin /b\nMARKS geodetic /k\nMARK record /r\n";
        }
        Sources s;
        std::string serr;
        Sources::ensure_in_cache(cache,s,serr);
        int n_grid=0;
        for(const SourceRule &r:s.rules())if(r.kind=="GRID")n_grid++;
        //(a grid's own rule before the CDN's: a local copy, its id the set)
        TestGrid globe=plane_grid(36,19,-180.0,90.0,10.0);
        const std::string own=dir+"/mine/egm08.tif";
        fs::create_directories(dir+"/mine",ec);
        {
            std::ofstream f(own,std::ios::binary);
            f<<write_tiff({globe},false,false);
        }
        Sources local;
        local.set_rules({{"GRID","any","https://example.invalid/{file}"},{"GRID","egm2008",own}});
        product_set_sources(local);
        const DatumFileDef &eg=*datum_file_find("egm2008");
        const DatumFileState before=datum_file_state(eg,cache);
        std::unique_ptr<GeoidSurface> geoid;
        std::string path,ferr;
        product_set_cache_only(false);
        const bool got=datum_load_geoid_file(eg,cache,geoid,path,ferr,nullptr);
        const DatumFileState after=datum_file_state(eg,cache);
        double n=0;
        const bool reads=got&&geoid&&geoid->undulation(-41.0,175.0,n)&&(path==cache+"/datum/us_nga_egm08_25.tif");
        //(a download that doesn't load: refused whole by the GeoTIFF reader
        //(product_check_file) or removed, so the next run tries again. Its
        //own copy alone: nothing asked of the network, whose failures are
        //tried again for minutes)
        {
            std::ofstream f(own,std::ios::binary);
            f<<std::string(500,'x');
        }
        Sources own_only;
        own_only.set_rules({{"GRID","egm2008",own}});
        product_set_sources(own_only);
        fs::remove(cache+"/datum/us_nga_egm08_25.tif",ec);
        std::unique_ptr<GeoidSurface> g2;
        std::string p2,e2;
        const bool bad=!datum_load_geoid_file(eg,cache,g2,p2,e2,nullptr)&&!fs::exists(cache+"/datum/us_nga_egm08_25.tif");
        //(no GRID rule at all: said so)
        Sources none;
        none.set_rules({{"SP3","any","x"}});
        product_set_sources(none);
        std::string p3,e3;
        const bool no_rule=!datum_fetch_file(eg,cache,p3,e3,nullptr)&&(e3.find("no source for GRID")!=std::string::npos);
        product_set_sources(Sources::defaults());
        check((u.size()==1)&&(u[0]=="https://cdn.proj.org/us_nga_egm08_25.tif")&&(n_grid==1)&&!before.cached&&
              (before.source==own)&&reads&&after.cached&&bad&&no_rule,
              "datums: GRID's sources (the PROJ CDN's {file} by default, added to an older sources.conf; a grid's own rule, "
              "its id the set, first); fetched once into CACHE/datum under its name; one that doesn't load removed; none said");
    }
    fs::remove_all(dir,ec);
}

//(EGM2008 at points of GeographicLib's published test set, GeoidHeights.dat
//(C. F. F. Karney; its EGM2008 column computed by NGA's harmonic synthesis),
//from PROJ's us_nga_egm08_25.tif when GNSS_EGM2008_GRID names it: bilinear
//on the 2.5' grid, within what GeographicLib documents for bilinear
//interpolation of that grid (0.135 m at worst, 3.2 mm rms). Skipped without
//the file: nothing is downloaded by the quick suite)
static void test_egm2008_published()
{
    const char *path=std::getenv("GNSS_EGM2008_GRID");
    if(!path||!path[0])
    {
        std::printf("SKIP  EGM2008's published test points: GNSS_EGM2008_GRID not set (PROJ's us_nga_egm08_25.tif)\n");
        return;
    }
    struct P{double lat,lon,n;};
    //(the test set's first 5 lines, its first 4 in New Zealand's waters and
    //land (34 to 47 S, 166 to 179 E), and every 50,000th: latitude,
    //longitude and the EGM2008 column, as published)
    const P pts[]=
    {
        {-76.981466,34.17016,12.63629},{79.695484,88.805571,0.749472},{-15.244804,168.747961,65.108852},
        {-19.379357,15.85511,24.888926},{43.377784,229.448418,-29.55705},
        {-40.875541,173.910816,13.624703},{-44.686773,171.508214,7.781263},{-38.241541,169.38203,24.839285},
        {-34.6777,167.238825,28.332594},
        {25.455397,232.106982,-42.792724},{-63.289231,12.833306,21.423781},{-21.05083,312.189377,-6.766534},
        {-14.910212,55.831963,-22.407612},{-44.115294,260.894834,-5.536734},{23.798715,49.42517,-25.965413},
        {8.418845,87.372103,-76.419182},{-18.788555,117.700098,-0.815941},{-79.060099,13.820019,1.449166},
        {20.823096,186.389203,5.74824},
    };
    GeoTiffGeoid g;
    std::string err;
    if(!g.load(path,err))
    {
        check(false,"EGM2008's published test points: "+err);
        return;
    }
    double worst=0,ss=0;
    for(const P &p:pts)
    {
        double n=0;
        if(!g.undulation(p.lat,p.lon,n)){worst=1e9;continue;}
        worst=std::max(worst,std::fabs(n-p.n));
        ss+=(n-p.n)*(n-p.n);
    }
    const int np=(int)(sizeof pts/sizeof pts[0]);
    check(worst<0.135,fmt("EGM2008 from PROJ's grid at %.0f of GeographicLib's published points: %.1f mm at worst, %.1f mm rms "
                          "(bilinear on the 2.5' grid; GeographicLib documents 0.135 m at worst, 3.2 mm rms)",np,worst*1e3,
                          std::sqrt(ss/np)*1e3));
}
