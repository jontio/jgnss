//New Zealand's datums for one point (P3 datums): an ITRF2020 position at an
//epoch to NZGD2000 and its NZVD2016 height, or an NZGD2000 position to
//ITRF2020 at an epoch, by LINZ's method (src/gnss/datum.h); and the cached
//files' versions, and whether newer copies are out. And the datum
//framework's (src/gnss/datums.h) anywhere: a position from one of its
//datums to another, its grid coordinates (NZTM2000, UTM) and its height in
//a height system (NZVD2016, EGM2008).
//
//  gnss_datum --cache DIR --xyz X Y Z --epoch 2026-11-14 [--to-epoch DATE]
//  gnss_datum --cache DIR --from nzgd2000 --llh -36.85 174.76 50.0 --epoch 2026.87
//  gnss_datum --cache DIR --info | --check | --update  [--json]
//  gnss_datum --cache DIR --xyz X Y Z --epoch E --to itrf2008|plate:AUST|... [--grid utm] [--height egm2008]
//  gnss_datum --list [--at LAT LON] [--json]
//  gnss_datum --cache DIR --file egm2008 --info | --check | --update
//
//LINZ's NZGD2000 deformation model and NZGeoid2016 are fetched once into
//DIR/datum by the sources in DIR/sources.conf (kinds DEFMODEL and GEOID),
//the same list and cache gnss_ppp uses. Both are LINZ's, CC BY 4.0. The
//framework's grids (EGM2008's) come by the sources' GRID rules, the PROJ
//CDN's by default, only when a result needs them. --json prints one JSON
//object instead of the words (the GUI's Datums page and the PPP tab's
//reference read it).

#include "build_info.h"
#include "datum.h"
#include "datums.h"
#include "products.h"
#include "sources.h"

#include <cctype>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

using namespace gnss;

static void usage()
{
    std::fprintf(stderr,
        "usage: gnss_datum --cache DIR --xyz X Y Z --epoch DATE [options]\n"
        "       gnss_datum --cache DIR --from nzgd2000 --llh LAT LON H --epoch DATE [options]\n"
        "       gnss_datum --cache DIR --info | --check | --update [options]\n"
        "\n"
        "New Zealand's datums by LINZ's method: an ITRF2020 position at an epoch (IGS20\n"
        "is ITRF2020) to NZGD2000 and its NZVD2016 height, or NZGD2000 to ITRF2020.\n"
        "\n"
        "  --cache DIR        LINZ's deformation model and geoid are kept in DIR/datum,\n"
        "                     fetched once by the sources in DIR/sources.conf (kinds\n"
        "                     DEFMODEL and GEOID)\n"
        "  --sources FILE     the sources file instead of DIR/sources.conf\n"
        "  --from FRAME       the input's frame: itrf2020 (default) or nzgd2000\n"
        "  --xyz X Y Z        earth-centred metres\n"
        "  --llh LAT LON H    degrees and ellipsoidal metres (GRS80)\n"
        "  --epoch DATE       the ITRF2020 position's date (UTC): YYYY-MM-DD[THH:MM[:SS]]\n"
        "                     or a decimal year such as 2026.87\n"
        "  --to-epoch DATE    ITRF2020 input: also the position moved to this date by\n"
        "                     the deformation model (through NZGD2000)\n"
        "  --model FILE       a deformation model zip or folder instead of the cache's\n"
        "  --geoid FILE       an NZGeoid2016 .sid or its zip instead of the cache's\n"
        "  --no-geoid         no NZVD2016 height (the geoid isn't fetched)\n"
        "  --model-version V  an earlier version of the model (default the newest)\n"
        "  --cache-only       no downloads: only what the cache has\n"
        "  --info             the cached files: their versions, dates and extents\n"
        "                     (fetched first unless --cache-only)\n"
        "  --check            also ask each file's source whether it has a newer copy\n"
        "                     (a one-byte request: nothing is downloaded)\n"
        "  --update           download the files whose source has a newer copy, or\n"
        "                     that aren't in the cache yet; a copy replaces the cached\n"
        "                     one only once it's whole and loads\n"
        "  --json             one JSON object on stdout instead of the words\n"
        "\n"
        "The datum framework, anywhere (gnss_datum --list names its datums):\n"
        "  --from DATUM       the input's datum: any of the list's (itrf2020, wgs84,\n"
        "                     itrf2014, itrf2008, itrf2005, itrf2000, nzgd2000, plate:AUST, ...)\n"
        "  --to DATUM         the output's: the input at --epoch in that datum (dynamic\n"
        "                     datums at the epoch, plate-fixed ones at theirs)\n"
        "  --grid GRID        also its grid coordinates: nztm2000 (NZGD2000's), utm\n"
        "  --height SYSTEM    also its height above sea level: nzvd2016, egm2008\n"
        "                     (EGM2008's grid, 81 MB, fetched once by the GRID sources)\n"
        "  --list             the datums, heights, grids, views and files\n"
        "  --at LAT LON       with --list: those that cover this place, the most\n"
        "                     specific first\n"
        "  --file ID          with --info, --check or --update: that file of the\n"
        "                     list's (egm2008, nzgd2000-model, nzgeoid2016) instead\n");
}

static bool numbers(int argc,char **argv,int &i,double *v,int n)
{
    for(int k=0;k<n;k++)
    {
        if(i+1>=argc)return false;
        char *end=nullptr;
        v[k]=std::strtod(argv[++i],&end);
        if(!end||*end!='\0'||!std::isfinite(v[k]))return false;
    }
    return true;
}

// ------------------------------------------------------------------- JSON

static void addf(std::string &s,const char *fmt,...)
{
    va_list ap;
    va_start(ap,fmt);
    va_list ap2;
    va_copy(ap2,ap);
    const int n=std::vsnprintf(nullptr,0,fmt,ap);
    va_end(ap);
    if(n>0)
    {
        std::string b((size_t)n+1,'\0');
        std::vsnprintf(&b[0],b.size(),fmt,ap2);
        s.append(b.data(),(size_t)n);
    }
    va_end(ap2);
}

static std::string jstr(const std::string &s)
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

//(a UTC MJD as ISO 8601, "2026-12-06T09:20:15Z"; empty when it isn't a number)
static std::string iso(double mjd)
{
    if(!std::isfinite(mjd))return std::string();
    int y=0,mo=0,d=0,h=0,mi=0;
    double s=0;
    datum_calendar(mjd,y,mo,d,h,mi,s);
    char b[32];
    std::snprintf(b,sizeof b,"%04d-%02d-%02dT%02d:%02d:%02dZ",y,mo,d,h,mi,(int)std::floor(s));
    return b;
}

static void fail(bool json,const std::string &message)
{
    if(json)std::printf("{\"error\": %s}\n",jstr(message).c_str());
    std::fprintf(stderr,"gnss_datum: %s\n",message.c_str());
}

// ---------------------------------------------------------------- sources

//(the sources: --sources FILE, else CACHE/sources.conf. ensure writes the
//defaults there on first use, as gnss_ppp does; without it (--info, --check)
//the cache is only read: a missing file is the defaults, and a file from
//before the datum kinds has their default rules added in memory)
static void set_up_sources(const std::string &cache,const std::string &file,bool ensure)
{
    Sources sx=Sources::defaults();
    std::string err;
    if(!file.empty())
    {
        if(!sx.read(file,err))
        {
            std::fprintf(stderr,"  warning: %s; the built-in sources are used\n",err.c_str());
            sx=Sources::defaults();
        }
    }
    else if(!cache.empty())
    {
        if(ensure)
        {
            Sources::ensure_in_cache(cache,sx,err);
            if(!err.empty())std::fprintf(stderr,"  warning: %s\n",err.c_str());
        }
        else
        {
            std::error_code ec;
            Sources r;
            if(std::filesystem::is_regular_file(cache+"/sources.conf",ec)&&r.read(cache+"/sources.conf",err)&&
               !Sources::retired_defaults(r.rules()))
            {
                std::vector<SourceRule> rules=r.rules();
                //(held first: a range-for over a temporary's member would
                //walk it after it's gone)
                const Sources defs=Sources::defaults();
                for(const char *kind:{"DEFMODEL","GEOID","GRID"})
                {
                    bool have=false;
                    for(const SourceRule &x:rules)have=have||(x.kind==kind);
                    if(have)continue;
                    for(const SourceRule &x:defs.rules())
                        if(x.kind==kind)rules.push_back(x);
                }
                sx.set_rules(rules);
            }
        }
    }
    product_set_sources(sx);
}

// -------------------------------------------------- the files, and newer

//(one kind's state, its loaded file's versions, and its source's answer,
//as words or as JSON)
struct KindReport
{
    DatumFileState st;
    bool loaded=false;
    std::string load_error;
    //(the model's)
    std::string name,version,release_date,reason;
    std::vector<std::string> versions;
    //(the geoid's)
    std::string grid;
    DatumExtent extent;
    std::string action;              //(--update: what was done)
};

static void load_for_report(KindReport &k)
{
    if(!k.st.cached)return;
    std::string err;
    if(k.st.kind=="DEFMODEL")
    {
        DeformationModel m;
        k.loaded=m.load(k.st.path,err);
        if(!k.loaded){k.load_error=err;return;}
        k.name=m.metadata("model_name").empty()?std::string("NZGD2000 deformation model"):m.metadata("model_name");
        k.version=m.version();
        k.release_date=m.release_date(k.version);
        k.reason=m.version_reason(k.version);
        k.versions=m.versions();
        k.extent=m.extent();
    }
    else
    {
        GeoidGrid g;
        k.loaded=g.load(k.st.path,err);
        if(!k.loaded){k.load_error=err;return;}
        k.name="NZGeoid2016";
        k.grid=g.name();
        k.extent=g.extent();
    }
}

static std::string report_json(const KindReport &k)
{
    std::string j;
    addf(j,"{\"kind\": %s, \"file\": %s, \"path\": %s, \"source\": %s, \"cached\": %s",
         jstr(k.st.kind).c_str(),jstr(k.st.name).c_str(),jstr(k.st.path).c_str(),jstr(k.st.source).c_str(),
         k.st.cached?"true":"false");
    if(k.st.cached)
        addf(j,", \"bytes\": %lld, \"downloaded\": %s",k.st.bytes,jstr(iso(k.st.fetched)).c_str());
    addf(j,", \"loaded\": %s",k.loaded?"true":"false");
    if(!k.load_error.empty())addf(j,", \"error\": %s",jstr(k.load_error).c_str());
    if(k.loaded)
    {
        addf(j,", \"name\": %s",jstr(k.name).c_str());
        if(k.st.kind=="DEFMODEL")
        {
            addf(j,", \"version\": %s, \"release_date\": %s, \"reason\": %s, \"versions\": [",
                 jstr(k.version).c_str(),jstr(k.release_date).c_str(),jstr(k.reason).c_str());
            for(size_t i=0;i<k.versions.size();i++)addf(j,"%s%s",i?", ":"",jstr(k.versions[i]).c_str());
            j+="]";
        }
        else addf(j,", \"grid\": %s",jstr(k.grid).c_str());
        addf(j,", \"extent\": [%.4f, %.4f, %.4f, %.4f]",k.extent.min_lon,k.extent.max_lon,k.extent.min_lat,
             k.extent.max_lat);
    }
    if(k.st.asked)
    {
        addf(j,", \"server\": {\"answered\": %s, \"url\": %s",k.st.answered?"true":"false",jstr(k.st.url).c_str());
        if(k.st.answered)
            addf(j,", \"bytes\": %lld, \"date\": %s, \"etag\": %s",k.st.server_bytes,jstr(iso(k.st.server_date)).c_str(),
                 jstr(k.st.server_etag).c_str());
        if(!k.st.error.empty())addf(j,", \"error\": %s",jstr(k.st.error).c_str());
        addf(j,", \"state\": %s}",jstr(datum_freshness_name(k.st.freshness)).c_str());
    }
    addf(j,", \"verdict\": %s",jstr(k.st.verdict).c_str());
    if(!k.action.empty())addf(j,", \"action\": %s",jstr(k.action).c_str());
    j+="}";
    return j;
}

static void report_words(const KindReport &k)
{
    std::printf("%s: %s\n",(k.st.kind=="DEFMODEL")?"deformation model":"geoid",
                k.st.name.empty()?"(no source)":k.st.name.c_str());
    if(!k.st.source.empty())std::printf("  source %s\n",k.st.source.c_str());
    std::printf("  %s\n",k.st.verdict.c_str());
    if(!k.load_error.empty())std::printf("  it doesn't load: %s\n",k.load_error.c_str());
    if(k.loaded&&k.st.kind=="DEFMODEL")
    {
        std::printf("  %s version %s",k.name.c_str(),k.version.c_str());
        if(!k.release_date.empty())std::printf(" (released %s)",k.release_date.c_str());
        std::printf(", versions %s to %s\n",k.versions.empty()?"":k.versions.front().c_str(),
                    k.versions.empty()?"":k.versions.back().c_str());
        if(!k.reason.empty())std::printf("  %s\n",k.reason.c_str());
    }
    if(k.loaded&&k.st.kind=="GEOID")std::printf("  NZGeoid2016 %s\n",k.grid.c_str());
    if(k.loaded)
        std::printf("  defined %.2f to %.2f E, %.2f to %.2f S (LINZ, CC BY 4.0)\n",k.extent.min_lon,k.extent.max_lon,
                    -k.extent.max_lat,-k.extent.min_lat);
    if(!k.action.empty())std::printf("  %s\n",k.action.c_str());
}

//(--info, --check and --update: each kind's report; the files fetched
//first for --info unless --cache-only)
static int run_files(const std::string &cache,bool check,bool update,bool no_geoid,bool json)
{
    const std::function<void(const std::string&)> log=[json](const std::string &m)
    {
        if(!json)std::printf("    %s\n",m.c_str());
        else std::fprintf(stderr,"    %s\n",m.c_str());
    };
    std::vector<KindReport> out;
    bool ok=true;
    for(const char *kind:{"DEFMODEL","GEOID"})
    {
        if(no_geoid&&std::string(kind)=="GEOID")continue;
        KindReport k;
        k.st=(check||update)?datum_check(kind,cache):datum_file_state(kind,cache);
        if(update&&((k.st.freshness==DatumFreshness::NotCached)||(k.st.freshness==DatumFreshness::Newer)))
        {
            std::string path,err;
            const bool fresh=(k.st.freshness==DatumFreshness::NotCached);
            const bool got=fresh?datum_fetch(kind,cache,path,err,log):datum_refetch(kind,cache,path,err,log);
            k.action=got?(fresh?"downloaded":"the newer copy downloaded, in place of the cached one")
                        :"not downloaded: "+err;
            ok=ok&&got;
            //(the state now: what's in the cache, and the source asked again)
            const std::string action=k.action;
            k.st=datum_check(kind,cache);
            k.action=action;
        }
        else if(update)k.action="nothing to download";
        else if(!check&&!product_get_cache_only()&&!k.st.cached)
        {
            //(--info fetches what it hasn't, as gnss_ppp would)
            std::string path,err;
            if(datum_fetch(kind,cache,path,err,log))k.st=datum_file_state(kind,cache);
            else
            {
                k.action="not downloaded: "+err;
                ok=false;
            }
        }
        load_for_report(k);
        ok=ok&&(k.loaded||!k.st.cached);
        out.push_back(k);
    }
    if(json)
    {
        std::string j="{";
        for(size_t i=0;i<out.size();i++)
            addf(j,"%s%s: %s",i?", ":"",(out[i].st.kind=="DEFMODEL")?"\"model\"":"\"geoid\"",report_json(out[i]).c_str());
        addf(j,", \"licence\": %s}\n",
             jstr("(c) Land Information New Zealand (LINZ), CC BY 4.0").c_str());
        std::printf("%s",j.c_str());
    }
    else for(const KindReport &k:out)report_words(k);
    return ok?0:1;
}

// ----------------------------------------------------------- conversions

static void print_llh(const char *label,const double llh[3])
{
    std::printf("  %-10s %15.9f %15.9f %11.4f\n",label,llh[0],llh[1],llh[2]);
}

static void print_xyz(const char *label,const double xyz[3])
{
    std::printf("  %-10s %15.4f %15.4f %15.4f\n",label,xyz[0],xyz[1],xyz[2]);
}

// ------------------------------------------------- the datum framework

static const char *kind_name(DatumKind k)
{
    switch(k)
    {
    case DatumKind::Static:return "static";
    case DatumKind::PlateFixed:return "plate-fixed";
    case DatumKind::Dynamic:break;
    }
    return "dynamic";
}

static std::string region_words(const std::vector<DatumBox> &r,const std::string &text)
{
    if(r.empty())return "everywhere";
    return text;
}

//(--list: the catalogue, or what covers a place)
static int run_list(bool at,double lat,double lon,bool json)
{
    std::vector<const DatumDef*> ds;
    if(at)ds=datums_at(lat,lon);
    else for(const DatumDef &d:datum_catalog())ds.push_back(&d);
    if(json)
    {
        std::string j="{";
        if(at)addf(j,"\"at\": [%.9f, %.9f], ",lat,lon);
        j+="\"datums\": [";
        for(size_t i=0;i<ds.size();i++)
        {
            const DatumDef &d=*ds[i];
            addf(j,"%s{\"key\": %s, \"name\": %s, \"kind\": %s",i?", ":"",jstr(d.key).c_str(),jstr(d.name).c_str(),
                 jstr(kind_name(d.kind)).c_str());
            if(d.kind!=DatumKind::Dynamic)addf(j,", \"epoch\": %.1f",d.epoch);
            addf(j,", \"ellipsoid\": %s, \"region\": %s, \"method\": %s",jstr(d.ellipsoid).c_str(),
                 jstr(region_words(d.region,d.region_text)).c_str(),jstr(d.method).c_str());
            if(!d.note.empty())addf(j,", \"note\": %s",jstr(d.note).c_str());
            if(!d.licence.empty())addf(j,", \"licence\": %s",jstr(d.licence+", "+d.attribution).c_str());
            j+="}";
        }
        j+="], \"heights\": [";
        bool first=true;
        for(const HeightDef &h:height_catalog())
        {
            if(at&&!datum_boxes_cover(h.region,lat,lon))continue;
            addf(j,"%s{\"key\": %s, \"name\": %s, \"datum\": %s, \"file\": %s, \"region\": %s, \"licence\": %s}",
                 first?"":", ",jstr(h.key).c_str(),jstr(h.name).c_str(),jstr(h.datum).c_str(),jstr(h.file).c_str(),
                 jstr(region_words(h.region,h.region_text)).c_str(),jstr(h.licence).c_str());
            first=false;
        }
        j+="], \"grids\": [";
        first=true;
        for(const GridDef &g:grid_catalog())
        {
            if(at&&!datum_boxes_cover(g.region,lat,lon))continue;
            addf(j,"%s{\"key\": %s, \"name\": %s, \"datum\": %s, \"region\": %s}",first?"":", ",jstr(g.key).c_str(),
                 jstr(g.name).c_str(),jstr(g.datum).c_str(),jstr(region_words(g.region,g.region_text)).c_str());
            first=false;
        }
        j+="], \"views\": [";
        first=true;
        for(const DatumView &v:datum_views())
        {
            std::string why;
            const bool ok=!at||datum_view_covers(v,lat,lon,&why);
            addf(j,"%s{\"key\": %s, \"name\": %s, \"covers\": %s",first?"":", ",jstr(v.key).c_str(),jstr(v.name).c_str(),
                 ok?"true":"false");
            if(!ok)addf(j,", \"why\": %s",jstr(why).c_str());
            j+="}";
            first=false;
        }
        j+="], \"files\": [";
        first=true;
        for(const DatumFileDef &f:datum_file_catalog())
        {
            addf(j,"%s{\"id\": %s, \"kind\": %s, \"name\": %s, \"format\": %s, \"what\": %s, \"licence\": %s, "
                   "\"attribution\": %s, \"bytes\": %lld}",first?"":", ",jstr(f.id).c_str(),jstr(f.kind).c_str(),
                 jstr(f.name).c_str(),jstr(f.format).c_str(),jstr(f.what).c_str(),jstr(f.licence).c_str(),
                 jstr(f.attribution).c_str(),f.bytes);
            first=false;
        }
        j+="]}\n";
        std::printf("%s",j.c_str());
        return 0;
    }
    if(at)std::printf("At %.6f %.6f, the most specific first:\n",lat,lon);
    std::printf("datums:\n");
    for(const DatumDef *d:ds)
    {
        std::printf("  %-20s %s: %s",d->key.c_str(),d->name.c_str(),kind_name(d->kind));
        if(d->kind!=DatumKind::Dynamic)std::printf(" (%.1f)",d->epoch);
        std::printf(", %s, %s\n",d->ellipsoid.c_str(),region_words(d->region,d->region_text).c_str());
        std::printf("  %-20s %s\n","",d->method.c_str());
        if(!d->note.empty())std::printf("  %-20s %s\n","",d->note.c_str());
    }
    std::printf("heights:\n");
    for(const HeightDef &h:height_catalog())
        if(!at||datum_boxes_cover(h.region,lat,lon))
            std::printf("  %-20s %s: %s's heights less the geoid in file %s (%s), %s; %s\n",h.key.c_str(),h.name.c_str(),
                        h.datum.c_str(),h.file.c_str(),h.interpolation.c_str(),region_words(h.region,h.region_text).c_str(),
                        h.licence.c_str());
    std::printf("grids:\n");
    for(const GridDef &g:grid_catalog())
        if(!at||datum_boxes_cover(g.region,lat,lon))
            std::printf("  %-20s %s: %s's, %s\n",g.key.c_str(),g.name.c_str(),g.datum.c_str(),
                        region_words(g.region,g.region_text).c_str());
    std::printf("views (the GUI's lists):\n");
    for(const DatumView &v:datum_views())
    {
        std::string why;
        const bool ok=!at||datum_view_covers(v,lat,lon,&why);
        std::printf("  %-20s %s%s\n",v.key.c_str(),v.name.c_str(),ok?"":(" -- not here: "+why).c_str());
    }
    std::printf("files (fetched through the sources only when a result needs them):\n");
    for(const DatumFileDef &f:datum_file_catalog())
        std::printf("  %-20s %s: kind %s%s, %.1f MB, %s; %s\n",f.id.c_str(),f.what.c_str(),f.kind.c_str(),
                    f.name.empty()?"":(" "+f.name).c_str(),f.bytes/1e6,f.licence.c_str(),f.attribution.c_str());
    return 0;
}

//(--file ID with --info, --check or --update: one of the catalogue's files)
static int run_file(const std::string &cache,const std::string &id,bool check,bool update,bool json)
{
    const DatumFileDef *f=datum_file_find(id);
    if(!f)
    {
        fail(json,"no file "+id+" in the catalogue (gnss_datum --list)");
        return 1;
    }
    const std::function<void(const std::string&)> log=[json](const std::string &m)
    {
        if(!json)std::printf("    %s\n",m.c_str());
        else std::fprintf(stderr,"    %s\n",m.c_str());
    };
    DatumFileState st=(check||update)?datum_check(*f,cache):datum_file_state(*f,cache);
    std::string action;
    bool ok=true;
    if(update&&((st.freshness==DatumFreshness::NotCached)||(st.freshness==DatumFreshness::Newer)))
    {
        std::string path,err;
        const bool fresh=(st.freshness==DatumFreshness::NotCached);
        const bool got=fresh?datum_fetch_file(*f,cache,path,err,log):datum_refetch(*f,cache,path,err,log);
        action=got?(fresh?"downloaded":"the newer copy downloaded, in place of the cached one"):"not downloaded: "+err;
        ok=got;
        st=datum_check(*f,cache);
    }
    else if(update)action="nothing to download";
    //(what the file says of itself: a GeoTIFF's licence, as PROJ keeps it)
    std::string copyright,description;
    if(st.cached&&f->format=="geotiff")
    {
        GeoTiff t;
        std::string err;
        if(t.open(st.path,err))
        {
            copyright=t.copyright();
            description=t.description();
        }
        else
        {
            ok=false;
            action+=(action.empty()?"":"; ")+std::string("it doesn't load: ")+err;
        }
    }
    if(json)
    {
        std::string j;
        addf(j,"{\"id\": %s, \"kind\": %s, \"file\": %s, \"path\": %s, \"source\": %s, \"cached\": %s",
             jstr(f->id).c_str(),jstr(st.kind).c_str(),jstr(st.name).c_str(),jstr(st.path).c_str(),jstr(st.source).c_str(),
             st.cached?"true":"false");
        if(st.cached)addf(j,", \"bytes\": %lld, \"downloaded\": %s",st.bytes,jstr(iso(st.fetched)).c_str());
        if(st.asked)
        {
            addf(j,", \"server\": {\"answered\": %s, \"url\": %s",st.answered?"true":"false",jstr(st.url).c_str());
            if(st.answered)
                addf(j,", \"bytes\": %lld, \"date\": %s, \"etag\": %s",st.server_bytes,jstr(iso(st.server_date)).c_str(),
                     jstr(st.server_etag).c_str());
            if(!st.error.empty())addf(j,", \"error\": %s",jstr(st.error).c_str());
            addf(j,", \"state\": %s}",jstr(datum_freshness_name(st.freshness)).c_str());
        }
        addf(j,", \"what\": %s, \"licence\": %s, \"attribution\": %s",jstr(f->what).c_str(),jstr(f->licence).c_str(),
             jstr(f->attribution).c_str());
        if(!copyright.empty())addf(j,", \"copyright\": %s",jstr(copyright).c_str());
        if(!description.empty())addf(j,", \"description\": %s",jstr(description).c_str());
        addf(j,", \"verdict\": %s",jstr(st.verdict).c_str());
        if(!action.empty())addf(j,", \"action\": %s",jstr(action).c_str());
        j+="}\n";
        std::printf("%s",j.c_str());
    }
    else
    {
        std::printf("%s (%s): %s\n",f->id.c_str(),f->what.c_str(),st.name.empty()?"(no source)":st.name.c_str());
        if(!st.source.empty())std::printf("  source %s\n",st.source.c_str());
        std::printf("  %s\n",st.verdict.c_str());
        std::printf("  licence: %s; %s\n",f->licence.c_str(),f->attribution.c_str());
        if(!copyright.empty())std::printf("  the file's copyright tag: %s\n",copyright.c_str());
        if(!description.empty())std::printf("  the file's description: %s\n",description.c_str());
        if(!action.empty())std::printf("  %s\n",action.c_str());
    }
    return ok?0:1;
}

//(a position from one datum to another through ITRF2020 at the epoch, with
//a grid's and a height system's coordinates when asked)
struct GenericJob
{
    std::string cache,sources,from="itrf2020",to,grid,height,model_file,geoid_file,version;
    bool have_xyz=false,json=false;
    double xyz[3]={0,0,0},llh[3]={0,0,0},mjd=0;
};

static int run_generic(const GenericJob &job)
{
    const bool json=job.json;
    const DatumDef *from=datum_find(job.from),*to=datum_find(job.to.empty()?std::string("itrf2020"):job.to);
    if(!from||!to)
    {
        fail(json,"no datum "+(from?job.to:job.from)+" (gnss_datum --list names them)");
        return 1;
    }
    const Ellipsoid *fe=ellipsoid_named(from->ellipsoid),*te=ellipsoid_named(to->ellipsoid);
    if(!fe||!te)
    {
        fail(json,"a datum on an ellipsoid this programme doesn't know");
        return 1;
    }
    //(the input in its datum, and where it is, for the regions)
    DatumCoords in;
    double plat=0,plon=0,ph=0;
    if(from->kind==DatumKind::Static)
    {
        if(job.have_xyz)ellipsoid_from_ecef(*fe,job.xyz,in.llh[0],in.llh[1],in.llh[2]);
        else for(int k=0;k<3;k++)in.llh[k]=job.llh[k];
        in.geodetic=true;
        plat=in.llh[0];
        plon=in.llh[1];
    }
    else
    {
        if(job.have_xyz)for(int k=0;k<3;k++)in.xyz[k]=job.xyz[k];
        else ellipsoid_to_ecef(*fe,job.llh[0],job.llh[1],job.llh[2],in.xyz);
        ellipsoid_from_ecef(*fe,in.xyz,plat,plon,ph);
    }
    //(nothing fetched for a datum whose region doesn't hold the place)
    for(const DatumDef *d:{from,to})
        if(!datum_covers(*d,plat,plon))
        {
            fail(json,d->name+" is for "+d->region_text+" alone: the position is outside it");
            return 1;
        }
    const GridDef *grid=nullptr;
    if(!job.grid.empty())
    {
        grid=grid_find(job.grid);
        if(!grid)
        {
            fail(json,"no grid "+job.grid+" (nztm2000, utm)");
            return 1;
        }
        if(!grid->zones&&(grid->datum!=to->key))
        {
            fail(json,grid->name+" is "+grid->datum+"'s grid: give --to "+grid->datum);
            return 1;
        }
    }
    const HeightDef *hs=nullptr;
    if(!job.height.empty())
    {
        hs=height_find(job.height);
        if(!hs)
        {
            fail(json,"no height system "+job.height+" (nzvd2016, egm2008)");
            return 1;
        }
        if((hs->datum=="nzgd2000")&&(to->key!="nzgd2000"))
        {
            fail(json,hs->name+" heights are NZGD2000's: give --to nzgd2000");
            return 1;
        }
        if(!datum_boxes_cover(hs->region,plat,plon))
        {
            fail(json,hs->name+" covers "+hs->region_text+": the position is outside it");
            return 1;
        }
    }
    if(!job.cache.empty())set_up_sources(job.cache,job.sources,true);
    const std::function<void(const std::string&)> log=[](const std::string &m){std::fprintf(stderr,"  %s\n",m.c_str());};
    //(the model, when a chain has one)
    DatumEngine eng;
    DeformationModel model;
    bool need_model=false;
    for(const DatumDef *d:{from,to})
        for(const DatumStep &s:d->chain)need_model=need_model||(s.kind==DatumStepKind::Deformation);
    if(need_model)
    {
        std::string err,path;
        if(!job.model_file.empty())
        {
            if(!model.load(job.model_file,err))
            {
                fail(json,"the deformation model: "+err);
                return 1;
            }
        }
        else if(job.cache.empty()||!datum_load_model(job.cache,model,path,err,log))
        {
            fail(json,job.cache.empty()?std::string("--cache DIR (or --model) is needed for ")+to->name:err);
            return 1;
        }
        if(!job.version.empty()&&!model.set_version(job.version,err))
        {
            fail(json,err);
            return 1;
        }
        eng.set_model("nzgd2000-model",&model);
    }
    std::string why;
    double x2020[3];
    if(!eng.from_datum(*from,in,job.mjd,x2020,&why))
    {
        fail(json,why);
        return 1;
    }
    DatumCoords out;
    if(!eng.to_datum(*to,x2020,job.mjd,out,&why,true))
    {
        fail(json,why);
        return 1;
    }
    double tllh[3],txyz[3];
    if(out.geodetic)
    {
        for(int k=0;k<3;k++)tllh[k]=out.llh[k];
        ellipsoid_to_ecef(*te,tllh[0],tllh[1],tllh[2],txyz);
    }
    else
    {
        for(int k=0;k<3;k++)txyz[k]=out.xyz[k];
        ellipsoid_from_ecef(*te,txyz,tllh[0],tllh[1],tllh[2]);
    }
    double ill[3];
    grs80_from_ecef(x2020,ill[0],ill[1],ill[2]);
    //(the grid)
    int zone=0;
    bool south=false;
    double east=0,north=0;
    if(grid)
    {
        if(!datum_boxes_cover(grid->region,tllh[0],tllh[1]))
        {
            fail(json,grid->name+" covers "+grid->region_text+": the position is outside it");
            return 1;
        }
        if(grid->zones)
        {
            if(!utm_forward(*te,tllh[0],tllh[1],zone,south,east,north,&why))
            {
                fail(json,why);
                return 1;
            }
        }
        else tm_forward(grid->tm,tllh[0],tllh[1],east,north);
    }
    //(the height: NZGD2000's own for NZVD2016; WGS84's of the ITRF2020
    //position at the epoch for EGM2008)
    double H=0,N=0,hl[3]={0,0,0};
    std::string geoid_name;
    std::unique_ptr<GeoidSurface> geoid;
    if(hs)
    {
        if(hs->datum=="nzgd2000")for(int k=0;k<3;k++)hl[k]=tllh[k];
        else ellipsoid_from_ecef(wgs84_ellipsoid(),x2020,hl[0],hl[1],hl[2]);
        const DatumFileDef *f=datum_file_find(hs->file);
        std::string err,path;
        if(!job.geoid_file.empty())
        {
            geoid=geoid_for_format(f?f->format:std::string("geotiff"));
            if(!geoid||!geoid->load(job.geoid_file,err))
            {
                fail(json,"the geoid: "+err);
                return 1;
            }
        }
        else if(!f||job.cache.empty()||!datum_load_geoid_file(*f,job.cache,geoid,path,err,log))
        {
            fail(json,job.cache.empty()?std::string("--cache DIR (or --geoid) is needed for ")+hs->name:err);
            return 1;
        }
        eng.set_geoid(hs->file,geoid.get());
        if(!eng.height(*hs,hl[0],hl[1],hl[2],H,N,&why))
        {
            fail(json,why);
            return 1;
        }
        geoid_name=geoid->name();
    }
    const bool dated=(to->kind==DatumKind::Dynamic);
    if(json)
    {
        std::string j;
        addf(j,"{\"epoch\": %s, \"epoch_year\": %.6f, \"from\": %s, \"to\": %s",jstr(iso(job.mjd)).c_str(),
             datum_decimal_year(job.mjd),jstr(from->key).c_str(),jstr(to->key).c_str());
        addf(j,", \"itrf2020\": {\"xyz\": [%.4f, %.4f, %.4f], \"lat\": %.10f, \"lon\": %.10f, \"h\": %.4f}",
             x2020[0],x2020[1],x2020[2],ill[0],ill[1],ill[2]);
        addf(j,", \"datum\": {\"key\": %s, \"name\": %s, \"kind\": %s, \"ellipsoid\": %s, \"xyz\": [%.4f, %.4f, %.4f], "
               "\"lat\": %.10f, \"lon\": %.10f, \"h\": %.4f",jstr(to->key).c_str(),jstr(to->name).c_str(),
             jstr(kind_name(to->kind)).c_str(),jstr(to->ellipsoid).c_str(),txyz[0],txyz[1],txyz[2],tllh[0],tllh[1],tllh[2]);
        if(dated)addf(j,", \"at\": %s",jstr(iso(job.mjd)).c_str());
        else addf(j,", \"reference_epoch\": %.1f",to->epoch);
        if(out.geodetic)addf(j,", \"deformation_enu\": [%.4f, %.4f, %.4f]",out.enu[0],out.enu[1],out.enu[2]);
        addf(j,", \"method\": %s",jstr(to->method).c_str());
        if(!to->note.empty())addf(j,", \"note\": %s",jstr(to->note).c_str());
        j+="}";
        if(grid)
        {
            addf(j,", \"grid\": {\"key\": %s, \"name\": %s",jstr(grid->key).c_str(),jstr(grid->name).c_str());
            if(grid->zones)addf(j,", \"zone\": %d, \"hemisphere\": %s",zone,south?"\"S\"":"\"N\"");
            addf(j,", \"east\": %.4f, \"north\": %.4f}",east,north);
        }
        if(hs)addf(j,", \"height\": {\"key\": %s, \"name\": %s, \"height\": %.4f, \"geoid_height\": %.4f, \"grid\": %s}",
                   jstr(hs->key).c_str(),jstr(hs->name).c_str(),H,N,jstr(geoid_name).c_str());
        j+="}\n";
        std::printf("%s",j.c_str());
        return 0;
    }
    std::printf("ITRF2020 at %s (%.4f)\n",datum_epoch_text(job.mjd).c_str(),datum_decimal_year(job.mjd));
    print_xyz("X Y Z",x2020);
    print_llh("lat lon h",ill);
    if(dated)std::printf("%s at %s\n",to->name.c_str(),datum_epoch_text(job.mjd).c_str());
    else std::printf("%s (%s, %.1f)\n",to->name.c_str(),kind_name(to->kind),to->epoch);
    std::printf("  %s\n",to->method.c_str());
    print_xyz("X Y Z",txyz);
    print_llh("lat lon h",tllh);
    std::printf("  (%s)\n",to->ellipsoid.c_str());
    if(out.geodetic)
        std::printf("  the model's east north up (m): %+.4f %+.4f %+.4f\n",out.enu[0],out.enu[1],out.enu[2]);
    if(!to->note.empty())std::printf("  note: %s\n",to->note.c_str());
    if(grid&&grid->zones)std::printf("UTM zone %d%s: N %.4f E %.4f\n",zone,south?"S":"N",north,east);
    else if(grid)std::printf("%s: N %.4f E %.4f\n",grid->name.c_str(),north,east);
    if(hs)std::printf("%s height %.4f m (%s %.4f m above the %s ellipsoid; %s, %s)\n",hs->name.c_str(),H,hs->name.c_str(),N,
                      (hs->datum=="nzgd2000")?"GRS80":"WGS84",geoid_name.c_str(),hs->interpolation.c_str());
    return 0;
}

int main(int argc,char **argv)
{
    std::string cache,model_file,geoid_file,from="itrf2020",version,sources_file;
    std::string epoch_text,to_epoch_text;
    std::string to,grid,height,file_id;
    double xyz[3]={0,0,0},llh[3]={0,0,0},at_ll[2]={0,0};
    bool have_xyz=false,have_llh=false,no_geoid=false,info=false,cache_only=false;
    bool check=false,update=false,json=false,list=false,have_at=false;
    for(int i=1;i<argc;i++)
    {
        const std::string a=argv[i];
        auto next=[&](std::string &v)
        {
            if(i+1>=argc)
            {
                usage();
                std::exit(1);
            }
            v=argv[++i];
        };
        if(a=="--cache")next(cache);
        else if(a=="--sources")next(sources_file);
        else if(a=="--model")next(model_file);
        else if(a=="--geoid")next(geoid_file);
        else if(a=="--from")next(from);
        else if(a=="--to")next(to);
        else if(a=="--grid")next(grid);
        else if(a=="--height")next(height);
        else if(a=="--file")next(file_id);
        else if(a=="--list")list=true;
        else if(a=="--at")
        {
            if(!numbers(argc,argv,i,at_ll,2)){usage();return 1;}
            have_at=true;
        }
        else if(a=="--epoch")next(epoch_text);
        else if(a=="--to-epoch")next(to_epoch_text);
        else if(a=="--model-version")next(version);
        else if(a=="--no-geoid")no_geoid=true;
        else if(a=="--cache-only")cache_only=true;
        else if(a=="--info")info=true;
        else if(a=="--check")check=true;
        else if(a=="--update")update=true;
        else if(a=="--json")json=true;
        else if(a=="--xyz")
        {
            if(!numbers(argc,argv,i,xyz,3)){usage();return 1;}
            have_xyz=true;
        }
        else if(a=="--llh")
        {
            if(!numbers(argc,argv,i,llh,3)){usage();return 1;}
            have_llh=true;
        }
        else if(a=="--help"||a=="-h"){usage();return 0;}
        else if(a=="--version")
        {
            std::printf("gnss_datum %s\n",build_summary().c_str());
            return 0;
        }
        else
        {
            std::fprintf(stderr,"gnss_datum: unknown option %s\n",a.c_str());
            usage();
            return 1;
        }
    }
    product_set_cache_only(cache_only);

    //(the framework's catalogue, or what covers a place)
    if(list)return run_list(have_at,at_ll[0],at_ll[1],json);

    //(the cached files: their state, and their sources' newer copies)
    if(info||check||update)
    {
        if(cache.empty())
        {
            fail(json,"--cache DIR is needed with --info, --check or --update");
            return 1;
        }
        if(update&&cache_only)
        {
            fail(json,"--update downloads: not with --cache-only");
            return 1;
        }
        set_up_sources(cache,sources_file,update);
        if(!file_id.empty())return run_file(cache,file_id,check,update,json);
        return run_files(cache,check,update,no_geoid,json);
    }

    for(char &c:from)c=(char)std::tolower((unsigned char)c);
    const bool from_nz=(from=="nzgd2000");
    //(the framework's own: another datum, a grid or a height system asked
    //for. New Zealand's own conversion, below, stays as it always was)
    {
        Itrf f;
        const bool classic=(from_nz||(itrf_from_name(from,f)&&f==Itrf::Itrf2020))&&grid.empty()&&height.empty()&&
                           (to.empty()||(datum_find(to)==datum_find("nzgd2000")));
        if(!classic)
        {
            if(have_xyz==have_llh)
            {
                fail(json,"give one of --xyz and --llh");
                usage();
                return 1;
            }
            GenericJob job;
            if(!datum_parse_epoch(epoch_text,job.mjd))
            {
                fail(json,"--epoch YYYY-MM-DD[THH:MM[:SS]] or a decimal year is needed");
                return 1;
            }
            if(!to_epoch_text.empty())
            {
                fail(json,"--to-epoch is for ITRF2020 to NZGD2000 alone");
                return 1;
            }
            job.cache=cache;
            job.sources=sources_file;
            job.from=from;
            job.to=to;
            job.grid=grid;
            job.height=height;
            job.model_file=model_file;
            job.geoid_file=geoid_file;
            job.version=version;
            job.have_xyz=have_xyz;
            job.json=json;
            for(int k=0;k<3;k++)
            {
                job.xyz[k]=xyz[k];
                job.llh[k]=llh[k];
            }
            return run_generic(job);
        }
    }
    if(have_xyz==have_llh)
    {
        fail(json,"give one of --xyz and --llh");
        usage();
        return 1;
    }
    double mjd=0,mjd_to=0;
    if(!datum_parse_epoch(epoch_text,mjd))
    {
        fail(json,"--epoch YYYY-MM-DD[THH:MM[:SS]] or a decimal year is needed");
        return 1;
    }
    const bool move=!to_epoch_text.empty();
    if(move&&(from_nz||!datum_parse_epoch(to_epoch_text,mjd_to)))
    {
        fail(json,"--to-epoch takes a date, with ITRF2020 input");
        return 1;
    }
    if(cache.empty()&&(model_file.empty()||(!no_geoid&&geoid_file.empty())))
    {
        fail(json,"--cache DIR is needed (or --model and --geoid)");
        return 1;
    }

    //(the sources: CACHE/sources.conf, the defaults written there on first
    //use, as gnss_ppp)
    if(!cache.empty())set_up_sources(cache,sources_file,true);
    const std::function<void(const std::string&)> log=[](const std::string &m)
    {
        std::fprintf(stderr,"  %s\n",m.c_str());
    };

    DeformationModel model;
    {
        std::string err,path;
        if(!model_file.empty())
        {
            if(!model.load(model_file,err))
            {
                fail(json,"the deformation model: "+err);
                return 1;
            }
        }
        else if(!datum_load_model(cache,model,path,err,log))
        {
            fail(json,err);
            return 1;
        }
        if(!version.empty()&&!model.set_version(version,err))
        {
            fail(json,err);
            return 1;
        }
    }
    GeoidGrid geoid;
    if(!no_geoid)
    {
        std::string err,path;
        if(!geoid_file.empty())
        {
            if(!geoid.load(geoid_file,err))
            {
                fail(json,"the geoid: "+err);
                return 1;
            }
        }
        else if(!datum_load_geoid(cache,geoid,path,err,log))
        {
            fail(json,err);
            return 1;
        }
    }
    const DatumExtent me=model.extent();
    if(!json)
    {
        std::printf("%s version %s (LINZ, CC BY 4.0), defined %.2f to %.2f E, %.2f to %.2f S\n",
                    model.metadata("model_name").empty()?"deformation model":model.metadata("model_name").c_str(),
                    model.version().c_str(),me.min_lon,me.max_lon,-me.max_lat,-me.min_lat);
        if(geoid.loaded())
        {
            const DatumExtent ge=geoid.extent();
            std::printf("NZGeoid2016 %s (LINZ, CC BY 4.0), %.2f to %.2f E, %.2f to %.2f S\n",
                        geoid.name().c_str(),ge.min_lon,ge.max_lon,-ge.max_lat,-ge.min_lat);
        }
    }

    std::string err;
    double nz[3],itrf[3],enu[3];
    std::vector<DeformationPart> parts;
    if(!from_nz)
    {
        if(have_llh)grs80_to_ecef(llh[0],llh[1],llh[2],itrf);
        else for(int k=0;k<3;k++)itrf[k]=xyz[k];
        if(!itrf2020_to_nzgd2000(model,itrf,mjd,nz,&err,enu,&parts))
        {
            fail(json,err);
            return 1;
        }
    }
    else
    {
        if(have_llh)for(int k=0;k<3;k++)nz[k]=llh[k];
        else grs80_from_ecef(xyz,nz[0],nz[1],nz[2]);
        if(!nzgd2000_to_itrf2020(model,nz,mjd,itrf,&err,enu))
        {
            fail(json,err);
            return 1;
        }
        //(the shares, for the output: the same evaluation)
        double d[3];
        model.displacement(nz[1],nz[0],mjd,d,nullptr,&parts);
    }
    double itrf_llh[3],nz_xyz[3];
    grs80_from_ecef(itrf,itrf_llh[0],itrf_llh[1],itrf_llh[2]);
    grs80_to_ecef(nz[0],nz[1],nz[2],nz_xyz);
    double n=0;
    const bool have_height=geoid.loaded()&&geoid.undulation(nz[0],nz[1],n);
    double moved[3]={0,0,0},moved_llh[3]={0,0,0},moved_enu[3]={0,0,0};
    if(move)
    {
        if(!nzgd2000_to_itrf2020(model,nz,mjd_to,moved,&err))
        {
            fail(json,err);
            return 1;
        }
        grs80_from_ecef(moved,moved_llh[0],moved_llh[1],moved_llh[2]);
        //(the move in the first position's east, north and up)
        const double rad=3.14159265358979323846/180;
        const double la=itrf_llh[0]*rad,lo=itrf_llh[1]*rad;
        const double dx=moved[0]-itrf[0],dy=moved[1]-itrf[1],dz=moved[2]-itrf[2];
        moved_enu[0]=-std::sin(lo)*dx+std::cos(lo)*dy;
        moved_enu[1]=-std::sin(la)*std::cos(lo)*dx-std::sin(la)*std::sin(lo)*dy+std::cos(la)*dz;
        moved_enu[2]=std::cos(la)*std::cos(lo)*dx+std::cos(la)*std::sin(lo)*dy+std::sin(la)*dz;
    }

    if(json)
    {
        std::string j;
        addf(j,"{\"epoch\": %s, \"epoch_year\": %.6f, \"model\": %s",jstr(iso(mjd)).c_str(),
             datum_decimal_year(mjd),jstr(model.version()).c_str());
        addf(j,", \"itrf2020\": {\"xyz\": [%.4f, %.4f, %.4f], \"lat\": %.10f, \"lon\": %.10f, \"h\": %.4f}",
             itrf[0],itrf[1],itrf[2],itrf_llh[0],itrf_llh[1],itrf_llh[2]);
        addf(j,", \"nzgd2000\": {\"xyz\": [%.4f, %.4f, %.4f], \"lat\": %.10f, \"lon\": %.10f, \"h\": %.4f}",
             nz_xyz[0],nz_xyz[1],nz_xyz[2],nz[0],nz[1],nz[2]);
        addf(j,", \"deformation_enu\": [%.4f, %.4f, %.4f]",enu[0],enu[1],enu[2]);
        if(have_height)addf(j,", \"nzvd2016\": {\"height\": %.4f, \"geoid_height\": %.4f}",nz[2]-n,n);
        if(move)
            addf(j,", \"moved\": {\"epoch\": %s, \"xyz\": [%.4f, %.4f, %.4f], \"lat\": %.10f, \"lon\": %.10f, "
                   "\"h\": %.4f, \"enu\": [%.4f, %.4f, %.4f]}",
                 jstr(iso(mjd_to)).c_str(),moved[0],moved[1],moved[2],moved_llh[0],moved_llh[1],moved_llh[2],
                 moved_enu[0],moved_enu[1],moved_enu[2]);
        j+="}\n";
        std::printf("%s",j.c_str());
        return 0;
    }

    std::printf("\nITRF2020 at %s (%.4f)\n",datum_epoch_text(mjd).c_str(),datum_decimal_year(mjd));
    print_xyz("X Y Z",itrf);
    print_llh("lat lon h",itrf_llh);
    std::printf("deformation at the epoch, east north up (m): %+.4f %+.4f %+.4f (model %s)\n",
                enu[0],enu[1],enu[2],model.version().c_str());
    for(const DeformationPart &p:parts)
        if(std::fabs(p.enu[0])+std::fabs(p.enu[1])+std::fabs(p.enu[2])>0)
            std::printf("  %-22s %+.4f %+.4f %+.4f\n",p.submodel.c_str(),p.enu[0],p.enu[1],p.enu[2]);
    std::printf("NZGD2000\n");
    print_llh("lat lon h",nz);
    print_xyz("X Y Z",nz_xyz);
    if(geoid.loaded())
    {
        if(have_height)std::printf("NZVD2016 height %.4f m (NZGeoid2016 %.4f m)\n",nz[2]-n,n);
        else std::printf("NZVD2016 height: outside NZGeoid2016\n");
    }
    if(move)
    {
        std::printf("ITRF2020 at %s (%.4f)\n",datum_epoch_text(mjd_to).c_str(),datum_decimal_year(mjd_to));
        print_xyz("X Y Z",moved);
        print_llh("lat lon h",moved_llh);
        std::printf("  moved east north up (m): %+.4f %+.4f %+.4f\n",moved_enu[0],moved_enu[1],moved_enu[2]);
    }
    return 0;
}
