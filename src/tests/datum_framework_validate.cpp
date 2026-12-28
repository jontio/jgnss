//The datum framework's validation on the real files (not in gnss_tests:
//nothing of the agencies' is in the repository), run by hand:
//
//  datum_framework_validate --egm2008 us_nga_egm08_25.tif --geoid-heights GeoidHeights.dat.gz
//      [--nzgeoid-tif nz_linz_nzgeoid2016.tif --nzgeoid-sid nzgeoid2016_sid.zip] [--proj-tests DIR]
//
//  - EGM2008: PROJ's GeoTIFF (us_nga_egm08_25.tif, public domain), read by
//    geotiff.h and interpolated bilinearly, against every point of
//    GeographicLib's published test set (GeoidHeights.dat, C. F. F. Karney:
//    500,000 places, their EGM2008 heights from NGA's harmonic synthesis);
//    GeographicLib documents 0.135 m at worst and 3.2 mm rms for bilinear
//    interpolation of the 2.5' grid;
//  - NZGeoid2016: PROJ's GeoTIFF copy (nz_linz_nzgeoid2016.tif) against
//    LINZ's own Sideris file, at every node and at 100,000 places;
//  - each GeoTIFF's layout and its licence, as the file keeps them;
//  - PROJ's own test grids (data/tests in DIR) against what its
//    geotiff_grids.gie expects of each layout.

#include "datums.h"
#include "geotiff.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <vector>

#ifdef GNSS_HAVE_ZLIB
#include <zlib.h>
#endif

using namespace gnss;

//(for comparison only, not used by the framework: Catmull-Rom's bicubic
//convolution on the 4 x 4 nodes round a place in the first grid of a
//grid round the earth, as an indication of what a better interpolation
//than PROJ's bilinear would give against the harmonic synthesis)
static bool bicubic(const GeoTiff &t,double lat,double lon,double &v)
{
    const GeoTiffGrid &g=t.grids().front();
    double x=std::fmod(lon-g.west(),360.0);
    if(x<0)x+=360.0;
    const double c=x/g.dlon,r=(g.north()-lat)/g.dlat;
    const int j=(int)std::floor(c),i=(int)std::floor(r);
    if(i<1||i+2>=g.height)return false;
    const double fc=c-j,fr=r-i;
    auto w=[](double s,double k[4])
    {
        k[0]=((-0.5*s+1.0)*s-0.5)*s;
        k[1]=(1.5*s-2.5)*s*s+1.0;
        k[2]=((-1.5*s+2.0)*s+0.5)*s;
        k[3]=(0.5*s-0.5)*s*s;
    };
    double kc[4],kr[4];
    w(fc,kc);
    w(fr,kr);
    v=0;
    std::string err;
    for(int a=0;a<4;a++)
        for(int b=0;b<4;b++)
        {
            double n=0;
            const int col=((j-1+b)%g.width+g.width)%g.width;
            if(!t.node(0,0,col,i-1+a,n,err)||std::isnan(n))return false;
            v+=kr[a]*kc[b]*n;
        }
    return true;
}

static void describe(const GeoTiff &t)
{
    std::printf("  %s: %zu grid(s)\n",t.name().c_str(),t.grids().size());
    for(const GeoTiffGrid &g:t.grids())
        std::printf("    IFD %d: %d x %d, %d sample(s), first node %.6f %.6f, step %.8f x %.8f deg, %s, EPSG %d, TYPE %s%s\n",
                    g.ifd,g.width,g.height,g.samples,g.lon0,g.lat0,g.dlon,g.dlat,g.pixel_is_point?"PixelIsPoint":"PixelIsArea",
                    g.epsg,g.type.c_str(),g.global_lon()?", round the earth":"");
    std::printf("    copyright (the licence PROJ keeps): %s\n",t.copyright().c_str());
    std::printf("    description: %s\n    date: %s\n",t.description().c_str(),t.datetime().c_str());
    for(const char *k:{"area_of_use","target_crs_epsg_code","grid_name","interpolation_method"})
        if(!t.metadata(k).empty())std::printf("    %s: %s\n",k,t.metadata(k).c_str());
}

//PROJ's own test grids (PROJ 9.5.1's data/tests, MIT) and what its
//geotiff_grids.gie expects of them, transcribed: each layout's value at a
//place (vgridshift with +multiplier=1: the grid's value; 0.5 mm, gie's
//default tolerance, 1 mm for the antimeridian's), the places it refuses,
//and its horizontal offset grids' shifts (hgridshift: 2 mm). One case
//differs by design: test_vgrid_nodata, where PROJ weighs the nodes that
//have values (10 m) and this reader refuses, as LINZ's rule has it (a
//node without a value among the four: no value)
static int proj_tests(const std::string &dir)
{
    std::printf("\n## PROJ's own test grids (PROJ 9.5.1, data/tests; test/gie/geotiff_grids.gie)\n\n");
    int failures=0,n=0;
    struct V{const char *file;double lon,lat,expect,tol;};
    const V vs[]=
    {
        {"test_vgrid_pixelispoint",4.5,52.5,11.5,0.5e-3},{"test_vgrid_pixelisarea",4.5,52.5,11.5,0.5e-3},
        {"test_vgrid_deflate",4.5,52.5,11.5,0.5e-3},{"test_vgrid_deflate_floatingpointpredictor",4.5,52.5,11.5,0.5e-3},
        {"test_vgrid_uint16",4.5,52.5,11.5,0.5e-3},{"test_vgrid_uint16_with_scale_offset",4.5,52.5,11.5,0.5e-3},
        {"test_vgrid_int16",4.5,52.5,11.5,0.5e-3},{"test_vgrid_int32",4.5,52.5,11.5,0.5e-3},
        {"test_vgrid_uint32",4.5,52.5,11.5,0.5e-3},{"test_vgrid_float64",4.5,52.5,11.5,0.5e-3},
        {"test_vgrid_with_overview",4.5,52.5,11.5,0.5e-3},{"test_vgrid_in_second_channel",4.5,52.5,11.5,0.5e-3},
        {"test_vgrid_bigtiff",4.5,52.5,11.5,0.5e-3},{"test_vgrid_bigendian",4.5,52.5,11.5,0.5e-3},
        {"test_vgrid_bigendian_bigtiff",4.5,52.5,11.5,0.5e-3},{"test_vgrid_bottomup_with_scale",4.5,52.5,11.5,0.5e-3},
        {"test_vgrid_bottomup_with_matrix",4.5,52.5,11.5,0.5e-3},{"test_vgrid_with_subgrid",4.5,52.5,11.5,0.5e-3},
        {"test_vgrid_with_subgrid",5.5,53.5,110.0,0.5e-3},{"test_hydroid_height",2.0,49.0,44.643493652,0.5e-3},
        {"us_noaa_geoid06_ak_subset_at_antimeridian",179.99,54.5,-2.2226,1e-3},
        {"us_noaa_geoid06_ak_subset_at_antimeridian",-179.99,54.5,-2.3488,1e-3},
        {"us_noaa_geoid06_ak_subset_at_antimeridian",179.999999,54.5,-2.2872,1e-3},
        {"us_noaa_geoid06_ak_subset_at_antimeridian",-179.999999,54.5,-2.2872,1e-3},
        {"us_noaa_geoid06_ak_subset_at_antimeridian",179.8,54.5,-0.7011,1e-3},
        {"us_noaa_geoid06_ak_subset_at_antimeridian",180.1833333,54.5,-3.1933,1e-3},
        {"us_noaa_geoid06_ak_subset_at_antimeridian",-179.8166667,54.5,-3.1933,1e-3},
    };
    for(const V &v:vs)
    {
        GeoTiffGeoid g;
        std::string err;
        double val=0;
        const bool ok=g.load(dir+"/"+v.file+".tif",err)&&g.undulation(v.lat,v.lon,val);
        const bool pass=ok&&(std::fabs(val-v.expect)<=v.tol);
        n++;
        if(!pass)failures++;
        std::printf("  %-44s %11.6f %10.6f: %s%s\n",v.file,v.lon,v.lat,
                    ok?std::to_string(val).c_str():("refused: "+err).c_str(),pass?"  ok":("  FAIL (PROJ "+std::to_string(v.expect)+")").c_str());
    }
    //(the places PROJ says are outside, and the files it refuses)
    const struct {const char *file;double lon,lat;} outside[]=
    {
        {"us_noaa_geoid06_ak_subset_at_antimeridian",179.799,54.5},{"us_noaa_geoid06_ak_subset_at_antimeridian",180.184,54.5},
        {"us_noaa_geoid06_ak_subset_at_antimeridian",-179.816,54.5},
    };
    for(const auto &o:outside)
    {
        GeoTiffGeoid g;
        std::string err;
        double val=0;
        const bool loaded=g.load(dir+"/"+o.file+".tif",err);
        const bool pass=loaded&&!g.undulation(o.lat,o.lon,val);
        n++;
        if(!pass)failures++;
        std::printf("  %-44s %11.6f %10.6f: %s\n",o.file,o.lon,o.lat,pass?"outside, as PROJ  ok":"FAIL (PROJ: outside)");
    }
    for(const char *f:{"test_vgrid_invalid_channel_type","test_vgrid_unsupported_byte"})
    {
        GeoTiffGeoid g;
        std::string err;
        const bool pass=!g.load(dir+"/"+f+".tif",err);
        n++;
        if(!pass)failures++;
        std::printf("  %-44s refused, as PROJ: %s%s\n",f,err.c_str(),pass?"  ok":"  FAIL");
    }
    //(the one by design: refused, a node without a value seen)
    bool design_ok=false;
    {
        GeoTiffGeoid g;
        std::string err;
        double val=0;
        const bool loaded=g.load(dir+"/test_vgrid_nodata.tif",err);
        design_ok=loaded&&!g.undulation(52.1,4.05,val);
        std::printf("  %-44s %11.6f %10.6f: %s (PROJ weighs the nodes with values: 10)%s\n","test_vgrid_nodata",4.05,52.1,
                    design_ok?"refused, a node without a value among the four (by design)":
                              (loaded?std::to_string(val).c_str():("refused: "+err).c_str()),
                    design_ok?"  ok":"  FAIL");
    }
    //(the horizontal offset grids: latitude_offset and longitude_offset,
    //found by their DESCRIPTION, else the first two; in UNITTYPE's units,
    //arc-seconds unless said; positive_value west negates the longitude's)
    struct H{const char *file;double lon,lat,elon,elat;};
    const H hs[]=
    {
        {"test_hgrid",4.5,52.5,5.875,55.375},{"test_hgrid_separate",4.5,52.5,5.875,55.375},
        {"test_hgrid_strip",4.5,52.5,5.875,55.375},{"test_hgrid_tiled",4.5,52.5,5.875,55.375},
        {"test_hgrid_tiled_separate",4.5,52.5,5.875,55.375},{"test_hgrid_positive_west",4.5,52.5,5.875,55.375},
        {"test_hgrid_lon_shift_first",4.5,52.5,5.875,55.375},{"test_hgrid_radian",4.5,52.5,5.875,55.375},
        {"test_hgrid_degree",4.5,52.5,5.875,55.375},{"test_hgrid_with_overview",4.5,52.5,5.875,55.375},
        {"test_hgrid_extra_ifd_with_other_info",4.5,52.5,5.875,55.375},
        {"test_hgrid_with_subgrid",-115.5416667,51.1666667,-115.5427092888,51.1666899972},
        {"test_hgrid_with_subgrid",-80.5041667,44.5458333,-80.50401615833,44.5458827236},
        {"test_hgrid_with_subgrid_no_grid_name",-115.5416667,51.1666667,-115.5427092888,51.1666899972},
        {"test_hgrid_with_subgrid_no_grid_name",-80.5041667,44.5458333,-80.50401615833,44.5458827236},
    };
    for(const H &h:hs)
    {
        GeoTiff t;
        std::string err;
        n++;
        if(!t.open(dir+"/"+h.file+".tif",err))
        {
            failures++;
            std::printf("  %-44s FAIL: %s\n",h.file,err.c_str());
            continue;
        }
        const int gi=t.grid_at(h.lat,h.lon);
        if(gi<0)
        {
            failures++;
            std::printf("  %-44s FAIL: outside its grids\n",h.file);
            continue;
        }
        const GeoTiffGrid &g=t.grids()[(size_t)gi];
        int slat=0,slon=1;
        for(int s=0;s<g.samples;s++)
        {
            if(g.sample_description[(size_t)s]=="latitude_offset")slat=s;
            if(g.sample_description[(size_t)s]=="longitude_offset")slon=s;
        }
        auto deg=[&](int s,double v)
        {
            const std::string u=g.sample_unit[(size_t)s];
            if(u=="radian")return v*180.0/M_PI;
            if(u=="degree")return v;
            return v/3600.0;
        };
        double vlat=0,vlon=0;
        const bool ok=t.bilinear(h.lat,h.lon,slat,vlat)&&t.bilinear(h.lat,h.lon,slon,vlon);
        double dlat=deg(slat,vlat),dlon=deg(slon,vlon);
        const auto pv=g.sample_metadata[(size_t)slon].find("positive_value");
        if(pv!=g.sample_metadata[(size_t)slon].end()&&pv->second=="west")dlon=-dlon;
        const double olat=h.lat+dlat,olon=h.lon+dlon;
        const double err_m=std::hypot((olat-h.elat)*111.2e3,(olon-h.elon)*111.2e3*std::cos(h.lat*M_PI/180));
        const bool pass=ok&&(err_m<2e-3);
        if(!pass)failures++;
        std::printf("  %-44s %11.6f %10.6f -> %.9f %.9f: %.3f mm from PROJ's%s\n",h.file,h.lon,h.lat,olon,olat,err_m*1e3,
                    pass?"  ok":"  FAIL");
    }
    std::printf("\n  %d of %d as PROJ's tests have them; test_vgrid_nodata %s\n",n-failures,n,
                design_ok?"refused by design":"NOT refused: a node without a value went unseen");
    return failures+(design_ok?0:1);
}

int main(int argc,char **argv)
{
    std::string egm,heights,nz_tif,nz_sid,proj_dir;
    for(int i=1;i+1<argc;i+=2)
    {
        const std::string a=argv[i];
        if(a=="--egm2008")egm=argv[i+1];
        else if(a=="--geoid-heights")heights=argv[i+1];
        else if(a=="--nzgeoid-tif")nz_tif=argv[i+1];
        else if(a=="--nzgeoid-sid")nz_sid=argv[i+1];
        else if(a=="--proj-tests")proj_dir=argv[i+1];
    }
    int failures=0;
    if(!proj_dir.empty())failures+=proj_tests(proj_dir);
    if(!egm.empty()&&!heights.empty())
    {
        GeoTiffGeoid g;
        std::string err;
        if(!g.load(egm,err))
        {
            std::printf("EGM2008: %s\n",err.c_str());
            return 1;
        }
        std::printf("## EGM2008\n\n");
        describe(g.tiff());
#ifdef GNSS_HAVE_ZLIB
        gzFile f=gzopen(heights.c_str(),"rb");
        if(!f)
        {
            std::printf("can't open %s\n",heights.c_str());
            return 1;
        }
        char line[256];
        std::vector<double> e;
        e.reserve(500000);
        double worst=0,wlat=0,wlon=0,cubic_ss=0,cubic_worst=0;
        long cubic_n=0;
        int fails=0;
        const bool global=g.tiff().grids().front().global_lon();
        while(gzgets(f,line,sizeof line))
        {
            double la=0,lo=0,n84=0,n96=0,n08=0;
            if(std::sscanf(line,"%lf %lf %lf %lf %lf",&la,&lo,&n84,&n96,&n08)!=5)continue;
            double n=0;
            if(!g.undulation(la,lo,n))
            {
                fails++;
                continue;
            }
            const double d=n-n08;
            e.push_back(d);
            if(std::fabs(d)>worst)
            {
                worst=std::fabs(d);
                wlat=la;
                wlon=lo;
            }
            double nc=0;
            if(global&&bicubic(g.tiff(),la,lo,nc))
            {
                cubic_n++;
                cubic_ss+=(nc-n08)*(nc-n08);
                cubic_worst=std::max(cubic_worst,std::fabs(nc-n08));
            }
        }
        gzclose(f);
        if(cubic_n)
            std::printf("\n  for comparison, Catmull-Rom bicubic on the same grid (not used): rms %.2f mm, worst %.1f mm at %ld points\n",
                        std::sqrt(cubic_ss/cubic_n)*1e3,cubic_worst*1e3,cubic_n);
        double ss=0,mean=0;
        for(double d:e)
        {
            ss+=d*d;
            mean+=d;
        }
        std::vector<double> a(e.size());
        for(size_t i=0;i<e.size();i++)a[i]=std::fabs(e[i]);
        std::sort(a.begin(),a.end());
        const double rms=e.empty()?0:std::sqrt(ss/e.size());
        std::printf("\n%zu of GeographicLib's points (%d not answered): bilinear on PROJ's 2.5' grid less the harmonic synthesis:\n"
                    "  mean %.2f mm, rms %.2f mm, 50%% %.2f mm, 95%% %.2f mm, 99.9%% %.1f mm, worst %.1f mm (%.4f, %.4f)\n"
                    "  GeographicLib documents for bilinear on its 2.5' grid: 0.135 m at worst, 3.2 mm rms\n",
                    e.size(),fails,e.empty()?0:mean/e.size()*1e3,rms*1e3,a.empty()?0:a[a.size()/2]*1e3,
                    a.empty()?0:a[(size_t)(a.size()*0.95)]*1e3,a.empty()?0:a[(size_t)(a.size()*0.999)]*1e3,worst*1e3,wlat,wlon);
        if(fails||e.size()<499000||worst>0.2||rms>0.005)failures++;
#else
        std::printf("no zlib: the test set (gzipped) can't be read\n");
        failures++;
#endif
    }
    if(!nz_tif.empty()&&!nz_sid.empty())
    {
        GeoTiffGeoid t;
        GeoidGrid s;
        std::string e1,e2;
        if(!t.load(nz_tif,e1)||!s.load(nz_sid,e2))
        {
            std::printf("NZGeoid2016: %s %s\n",e1.c_str(),e2.c_str());
            return 1;
        }
        std::printf("\n## NZGeoid2016: PROJ's GeoTIFF against LINZ's Sideris file\n\n");
        describe(t.tiff());
        const DatumExtent x=s.extent(),xt=t.extent();
        std::printf("  Sideris %s: %.4f to %.4f E, %.4f to %.4f N\n",s.name().c_str(),x.min_lon,x.max_lon,x.min_lat,x.max_lat);
        std::printf("  GeoTIFF %s: %.4f to %.4f E, %.4f to %.4f N\n",t.name().c_str(),xt.min_lon,xt.max_lon,xt.min_lat,xt.max_lat);
        //(every node of LINZ's grid where both have one (PROJ's file stops
        //at 180, LINZ's goes on to 190 E for the Chathams): 1' steps)
        const double w=std::max(x.min_lon,xt.min_lon),e=std::min(x.max_lon,xt.max_lon);
        const double so=std::max(x.min_lat,xt.min_lat),no=std::min(x.max_lat,xt.max_lat);
        double worst=0;
        long nodes=0,missing=0,outside=0;
        for(double la=x.max_lat;la>=x.min_lat-1e-9;la-=1.0/60.0)
            for(double lo=x.min_lon;lo<=x.max_lon+1e-9;lo+=1.0/60.0)
            {
                if(lo<w-1e-9||lo>e+1e-9||la<so-1e-9||la>no+1e-9){outside++;continue;}
                double a=0,b=0;
                const bool ok=t.undulation(la,lo,a)&&s.undulation(la,lo,b);
                if(!ok){missing++;continue;}
                nodes++;
                worst=std::max(worst,std::fabs(a-b));
            }
        std::mt19937 rng(42);
        std::uniform_real_distribution<double> ula(so,no),ulo(w,e);
        double worst_r=0;
        long ok_r=0,missing_r=0;
        for(int i=0;i<100000;i++)
        {
            const double la=ula(rng),lo=ulo(rng);
            double a=0,b=0;
            if(!t.undulation(la,lo,a)||!s.undulation(la,lo,b)){missing_r++;continue;}
            ok_r++;
            worst_r=std::max(worst_r,std::fabs(a-b));
        }
        std::printf("\n  at %ld nodes where both reach (%ld outside the GeoTIFF's extent left out; %ld not answered by one of them): "
                    "%.3g mm at worst\n"
                    "  at %ld random places there, bilinear both (%ld not answered): %.3g mm at worst\n",
                    nodes,outside,missing,worst*1e3,ok_r,missing_r,worst_r*1e3);
        if(missing||missing_r||!nodes||worst>1e-4||worst_r>1e-4)failures++;
    }
    std::printf("\n%s\n",failures?"FAILED":"all passed");
    return failures?1:0;
}
