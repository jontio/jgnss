#include "sources.h"

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace gnss {

namespace {

std::string trimmed(const std::string &s)
{
    const size_t a=s.find_first_not_of(" \t\r\n");
    if(a==std::string::npos)return std::string();
    const size_t b=s.find_last_not_of(" \t\r\n");
    return s.substr(a,b-a+1);
}

}

Sources Sources::defaults()
{
    Sources s;
    //(the archives proved by this programme on 2026-12-07, in the order
    //that answered best then. IGN's anonymous FTP carries every WUM and
    //IGS/COD set in one tree and answered while Wuhan was too busy to
    //serve; its anonymous password is "anonymous@" (curl's own default is
    //refused). Wuhan's anonymous FTP is the original source of the MGEX
    //sets and the freshest for the IGS finals, but it stalls under load;
    //BKG and SOPAC have the IGS rapid and ultra but never the IGS finals
    //or the COD MGEX finals. AIUB (CODE's home) has the freshest COD MGEX
    //finals, in calendar-year directories. The IGS site, BKG and the EPN
    //carry the antenna file; TU Wien alone has the GPT3 grid; Wuhan's and
    //IGN's DCB trees carry the CAS bias file.
    //
    //HTTPS first wherever the same files are served over it (checked
    //2026-12-07, sizes and gzip CRCs against IGN's FTP): SOPAC's for WUM's
    //rapid and the IGS rapid and ultra (GRG's clock too), BKG's for the IGS
    //rapid and ultra, IGN's RGP server (rgpdata) for the IGS orbits (not the
    //finals' 30 s clock), AIUB and BKG's IGSac tree for CODE's final OSB
    //file. FTP stays after them, as the fallback: IGN, Wuhan and GSSC
    //answer no HTTPS, and only they have WUM's finals, the IGS finals' 30 s
    //clock, the GIM and the CAS file. One rule keeps FTP first: a daily
    //set's marker (its ERP) must come from a folder that also holds its
    //orbits and clocks, which the whole-set check lists (rgpdata has no
    //final 30 s clock). WUM's near-real-time runs, found by listing, have
    //SOPAC's HTTPS first since 2026-12-11: the listing goes on to IGN when
    //SOPAC's newest run isn't the day's own)
    const char *wuhan="ftp://igs.gnsswhu.cn/pub/gps/products";
    const char *ign="ftp://anonymous:anonymous@igs.ign.fr/pub/igs/products";
    const char *sopac="https://garner.ucsd.edu/pub/products";
    const char *gssc="ftp://gssc.esa.int/gnss/products";
    const char *bkg="https://igs.bkg.bund.de/root_ftp/IGS/products";
    const char *aiub="https://www.aiub.unibe.ch/download/CODE_MGEX/CODE";
    const char *rgp="https://rgpdata.ign.fr/pub/products/ephemerides";
    const char *aiub_ops="https://www.aiub.unibe.ch/download/CODE";
    const char *bkg_ac="https://igs.bkg.bund.de/root_ftp/IGSac/products";
    auto add=[&](const char *kind,const char *set,const std::string &t)
    {
        s.r_.push_back({kind,set,t});
    };
    //(WUM's MGEX finals: IGN and Wuhan (the mgex area))
    for(const char *kind:{"SP3","CLK","ERP","BIA"})
    {
        add(kind,"wum-fin",std::string(ign)+"/{week}/{file}");
        add(kind,"wum-fin",std::string(wuhan)+"/mgex/{week}/{file}");
    }
    //(WUM's rapid: SOPAC's HTTPS (a few days behind: a newer day falls
    //through to the next), IGN, Wuhan's week directory, then GSSC)
    for(const char *kind:{"SP3","CLK","ERP","BIA"})
    {
        add(kind,"wum-rap",std::string(sopac)+"/{week}/{file}");
        add(kind,"wum-rap",std::string(ign)+"/{week}/{file}");
        add(kind,"wum-rap",std::string(wuhan)+"/{week}/{file}");
        add(kind,"wum-rap",std::string(gssc)+"/{week}/{file}");
    }
    //(Wuhan's near-real-time two-day runs: SOPAC's HTTPS first (the same
    //files, about two days later), then IGN, which mirrors them at Wuhan's
    //freshness, Wuhan's mgex area and GSSC. The newest run is found by
    //listing: a first source whose newest whole run isn't the day's own
    //00:00 run has the next source listed too, so SOPAC's lag never hides a
    //newer run IGN has (2026-12-11, the user: HTTPS before FTP))
    for(const char *kind:{"SP3","CLK","ERP","BIA"})
    {
        add(kind,"wum-nrt",std::string(sopac)+"/{week}/{file}");
        add(kind,"wum-nrt",std::string(ign)+"/{week}/{file}");
        add(kind,"wum-nrt",std::string(wuhan)+"/mgex/{week}/{file}");
        add(kind,"wum-nrt",std::string(gssc)+"/{week}/{file}");
    }
    //(GFZ's multi-GNSS rapid, GFZ0MGXRAP (checked 2026-12-11): GPS,
    //GLONASS, Galileo, BeiDou-2 and -3 and QZSS, a 5-minute SP3, a 30 s
    //clock, its OSB and ERP, out about 15:00-15:30 UTC the day after. On two
    //web servers, SOPAC's and BKG's IGSac tree (checked 2026-12-29); then
    //IGN's and GSSC's FTP)
    for(const char *kind:{"SP3","CLK","ERP","BIA"})
    {
        add(kind,"gfz-rap",std::string(sopac)+"/{week}/{file}");
        add(kind,"gfz-rap",std::string(bkg_ac)+"/{week}/{file}");
        add(kind,"gfz-rap",std::string(ign)+"/{week}/{file}");
        add(kind,"gfz-rap",std::string(gssc)+"/{week}/{file}");
    }
    //(the IGS finals: IGN then GSSC (both carry them; BKG and SOPAC do
    //not), Wuhan freshest but least reliable. The orbits from IGN's RGP
    //server over HTTPS first (the same files, out sooner); not the clock
    //(it has the 5-minute one only) nor the ERP, the set's marker, whose
    //folder must hold the clock)
    add("SP3","igs-fin",std::string(rgp)+"/{week}/{file}");
    for(const char *kind:{"SP3","CLK","ERP"})
    {
        add(kind,"igs-fin",std::string(ign)+"/{week}/{file}");
        add(kind,"igs-fin",std::string(gssc)+"/{week}/{file}");
        add(kind,"igs-fin",std::string(wuhan)+"/{week}/{file}");
    }
    //(the IGS finals' code biases: CODE's final OSB file
    //(COD0OPSFIN_..._OSB.BIA): from AIUB, CODE's home, and BKG's IGSac
    //tree over HTTPS (BKG recompresses it: the same content), then the
    //IGS finals' weekly directories (IGN's checked 2026-12-07))
    add("BIA","igs-fin",std::string(aiub_ops)+"/{yyyy}/{file}");
    add("BIA","igs-fin",std::string(bkg_ac)+"/{week}/{file}");
    add("BIA","igs-fin",std::string(ign)+"/{week}/{file}");
    add("BIA","igs-fin",std::string(gssc)+"/{week}/{file}");
    add("BIA","igs-fin",std::string(wuhan)+"/{week}/{file}");
    //(the IGS rapid: BKG's HTTPS first (freshest), SOPAC's and IGN's RGP
    //server's HTTPS, then IGN, Wuhan and GSSC)
    for(const char *kind:{"SP3","CLK","ERP"})
    {
        add(kind,"igs-rap",std::string(bkg)+"/{week}/{file}");
        add(kind,"igs-rap",std::string(sopac)+"/{week}/{file}");
        add(kind,"igs-rap",std::string(rgp)+"/{week}/{file}");
        add(kind,"igs-rap",std::string(ign)+"/{week}/{file}");
        add(kind,"igs-rap",std::string(wuhan)+"/{week}/{file}");
        add(kind,"igs-rap",std::string(gssc)+"/{week}/{file}");
    }
    //(the IGS ultra: BKG, SOPAC and IGN's RGP server over HTTPS, then
    //GSSC, Wuhan and IGN. BKG and rgpdata have no GRG0OPSULT, so a GRG
    //clock falls through to SOPAC's)
    for(const char *kind:{"SP3","CLK","ERP"})
    {
        add(kind,"igs-ult",std::string(bkg)+"/{week}/{file}");
        add(kind,"igs-ult",std::string(sopac)+"/{week}/{file}");
        add(kind,"igs-ult",std::string(rgp)+"/{week}/{file}");
        add(kind,"igs-ult",std::string(gssc)+"/{week}/{file}");
        add(kind,"igs-ult",std::string(wuhan)+"/{week}/{file}");
        add(kind,"igs-ult",std::string(ign)+"/{week}/{file}");
    }
    //(CODE's MGEX finals: AIUB, their home, over HTTPS in calendar-year
    //directories, but a week behind the FTP servers (checked 2026-12-29:
    //day 346 its newest, theirs day 353); then those, Wuhan's last)
    for(const char *kind:{"SP3","CLK","ERP","BIA"})
    {
        add(kind,"cod-fin",std::string(aiub)+"/{yyyy}/{file}");
        add(kind,"cod-fin",std::string(ign)+"/{week}/{file}");
        add(kind,"cod-fin",std::string(gssc)+"/{week}/{file}");
        add(kind,"cod-fin",std::string(wuhan)+"/{week}/{file}");
    }
    add("SP3","esa-fin","https://navigation-office.esa.int/products/gnss-products/{week}/{file}");
    add("CLK","esa-fin","https://navigation-office.esa.int/products/gnss-products/{week}/{file}");
    add("ERP","esa-fin","https://navigation-office.esa.int/products/gnss-products/{week}/{file}");
    add("GIM","igs-gim",std::string(wuhan)+"/ionex/{yyyy}/{doy}/{file}");
    //(the static files: three mirrors of the antenna file; the GPT3 grid
    //has one source and is cached once)
    add("ATX","any","https://files.igs.org/pub/station/general/igs20.atx");
    add("ATX","any","https://igs.bkg.bund.de/root_ftp/IGS/station/general/igs20.atx");
    add("ATX","any","https://epncb.oma.be/pub/station/general/igs20.atx");
    add("GPT3","any","https://vmf.geo.tuwien.ac.at/codes/gpt3_1.grd");
    //(CAS's daily bias file, the receiver's and the one that completes
    //CODE's and GFZ's: FTP alone, on three servers)
    add("BIAS","any",std::string(ign)+"/bias/{yyyy}/{file}");
    add("BIAS","any",std::string(gssc)+"/mgex/dcb/{yyyy}/{file}");
    add("BIAS","any",std::string(wuhan)+"/mgex/dcb/{yyyy}/{file}");
    //(New Zealand's datum files, LINZ's (CC BY 4.0), checked 2026-12-07:
    //the NZGD2000 deformation model, version 20180701 (current), and
    //NZGeoid2016 in LINZ's own Sideris format. Each is cached under its
    //URL's last part, so a rule changed to a newer file fetches that one.
    //LINZ's server answers with redirects, which curl follows (-L))
    add("DEFMODEL","any","https://www.geodesy.linz.govt.nz/download/nzgd2000/nzgd2000_deformation_20180701_full.zip");
    add("GEOID","any","https://www.geodesy.linz.govt.nz/download/nzgeoid/nzgeoid2016/nzgeoid2016_sid.zip");
    //(the datum framework's official grids (src/gnss/datums.h), checked
    //2026-12-07: the PROJ project's CDN, which redistributes the agencies'
    //grids as GeoTIFFs, each keeping its source's licence (EGM2008's
    //us_nga_egm08_25.tif, public domain). {file} is the grid's name; a
    //rule whose SET is a grid's id (egm2008) is tried before these, for an
    //agency's own copy or a file downloaded by hand)
    add("GRID","any","https://cdn.proj.org/{file}");
    //(LINZ's geodetic marks, for the GUI's map (CC BY 4.0), checked
    //2026-12-07. MARKS: the whole country's, never an area, so a request
    //says nothing of where the user is: the LINZ Data Service's layers
    //50787 "NZ Geodetic Marks" (NZGD2000 positions, orders, condition) and
    //50784 "NZ Geodetic Vertical Marks" (their heights, NZVD2016's among
    //them), by its documented WFS as CSV, which needs the user's free LDS
    //API key ({key}, filled in by the GUI from its Settings, never written
    //here); and each layer's description (keyless: its date and size).
    //MARK: one mark by its four-letter code ({code}), the code alone sent:
    //its record in LINZ's geodetic database, and the page to open)
    add("MARKS","geodetic","https://data.linz.govt.nz/services;key={key}/wfs?service=WFS&version=2.0.0&request=GetFeature&typeNames=layer-50787&outputFormat=csv");
    add("MARKS","vertical","https://data.linz.govt.nz/services;key={key}/wfs?service=WFS&version=2.0.0&request=GetFeature&typeNames=layer-50784&outputFormat=csv");
    add("MARKS","geodetic-info","https://data.linz.govt.nz/services/api/v1.x/layers/50787/");
    add("MARKS","vertical-info","https://data.linz.govt.nz/services/api/v1.x/layers/50784/");
    add("MARK","record","https://www.geodesy.linz.govt.nz/gdb/api/mark/{code}");
    add("MARK","page","https://www.geodesy.linz.govt.nz/gdb/mark/{code}");
    //(the GUI map's backgrounds (TILES; SET the layer, {z} {x} {y} the
    //tile in Web Mercator's 256-pixel tiling, which the GUI fills in),
    //checked 2026-12-09: OpenStreetMap's standard tiles; Esri's World
    //Imagery (its row before its column); LINZ Basemaps' aerial imagery
    //(JPEG) and NZ Topo50 and Topo250 maps (topo-raster, PNG: line work)
    //in WebMercatorQuad, NZGD2000 as LINZ publishes them. PNG and JPEG
    //because Qt reads them without a plugin the Windows package lacks
    //(LINZ's default is WebP). LINZ's need the user's free Basemaps API key:
    //the GUI sends it in the X-LINZ-Api-Key header, so it's never in these
    //URLs, the tile cache or anything shown (a {key} in a template puts it
    //in the URL instead, ?api={key}, LINZ's documented way). LAYER-credit:
    //the page the map's attribution opens (LINZ asks for a link to its
    //attribution requirements; OpenStreetMap for its copyright page))
    add("TILES","streets","https://tile.openstreetmap.org/{z}/{x}/{y}.png");
    add("TILES","streets-credit","https://www.openstreetmap.org/copyright");
    add("TILES","satellite","https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}");
    add("TILES","linz-aerial","https://basemaps.linz.govt.nz/v1/tiles/aerial/WebMercatorQuad/{z}/{x}/{y}.jpeg");
    add("TILES","linz-aerial-credit","https://www.linz.govt.nz/products-services/data/licensing-and-using-data/attributing-linz-basemaps-data");
    add("TILES","linz-topo","https://basemaps.linz.govt.nz/v1/tiles/topo-raster/WebMercatorQuad/{z}/{x}/{y}.png");
    add("TILES","linz-topo-credit","https://www.linz.govt.nz/products-services/data/licensing-and-using-data/attributing-linz-basemaps-data");
    return s;
}

//(rules added after sources.conf files were first written: a file with no
//rule of the kind (for that set, when one is named; a rule for "any" set
//counts) gets the defaults' rules for it at its end, so it can be fetched
//and the user sees them in the list. The datum kinds came on 2026-12-07,
//and the IGS finals' code biases (CODE's final OSB file) the same day;
//LINZ's geodetic marks (MARKS, MARK) that evening; the datum framework's
//official grids (GRID, the PROJ CDN) that night; the map's backgrounds
//(TILES, each layer and its credit page apart) on 2026-12-09; GFZ's rapid
//(gfz-rap, each kind apart) on 2026-12-11)
struct AddedRules
{
    const char *kind;
    const char *set;   //(null: any of the kind's rules)
};
static const AddedRules g_added[]={{"DEFMODEL",nullptr},{"GEOID",nullptr},{"BIA","igs-fin"},{"MARKS",nullptr},{"MARK",nullptr},
                                   {"GRID",nullptr},{"TILES","streets"},{"TILES","streets-credit"},{"TILES","satellite"},
                                   {"TILES","linz-aerial"},{"TILES","linz-aerial-credit"},{"TILES","linz-topo"},
                                   {"TILES","linz-topo-credit"},
                                   {"SP3","gfz-rap"},{"CLK","gfz-rap"},{"ERP","gfz-rap"},{"BIA","gfz-rap"}};

std::vector<SourceRule> Sources::missing_added(const std::vector<SourceRule> &rules)
{
    const Sources d=defaults();
    std::vector<SourceRule> added;
    for(const AddedRules &a:g_added)
    {
        bool have=false;
        for(const SourceRule &r:rules)
            have=have||((r.kind==a.kind)&&(!a.set||(r.set==a.set)||(r.set=="any")));
        if(have)continue;
        for(const SourceRule &r:d.r_)
            if((r.kind==a.kind)&&(!a.set||(r.set==a.set)))added.push_back(r);
    }
    return added;
}

bool Sources::parse_line(const std::string &line,SourceRule &rule)
{
    std::istringstream in(line);
    if(!(in>>rule.kind>>rule.set))return false;
    std::string rest;
    std::getline(in,rest);
    rule.tmpl=trimmed(rest);
    return !rule.tmpl.empty();
}

bool Sources::read(const std::string &path,std::string &err)
{
    std::ifstream f(path);
    if(!f)
    {
        err="can't open "+path;
        return false;
    }
    std::vector<SourceRule> r;
    std::string line;
    while(std::getline(f,line))
    {
        const std::string t=trimmed(line);
        if(t.empty()||(t[0]=='#'))continue;
        SourceRule rule;
        if(!parse_line(t,rule))continue;
        //(a folder of this computer's may have spaces in its name; a URL's
        //would be asked for as nonsense)
        if((rule.tmpl.find("://")!=std::string::npos)&&(rule.tmpl.find_first_of(" \t")!=std::string::npos))
        {
            err=path+": a URL can't contain spaces: "+t;
            return false;
        }
        r.push_back(rule);
    }
    if(r.empty())
    {
        err=path+" has no sources";
        return false;
    }
    r_=r;
    return true;
}

std::string Sources::line_of(const SourceRule &r)
{
    return r.kind+" "+r.set+" "+r.tmpl;
}

std::string Sources::text() const
{
    std::string t;
    t+="# gnss_ppp's sources, one rule a line:  KIND  SET  TEMPLATE\n";
    t+="# KIND: SP3 CLK ERP BIA (the products' biases) ATX GPT3 BIAS (the\n";
    t+="#   receiver's own bias file) GIM DEFMODEL GEOID (New Zealand's\n";
    t+="#   deformation model and geoid); SET: a product set or 'any'\n";
    t+="#   MARKS and MARK: LINZ's geodetic marks for the GUI's map (the whole\n";
    t+="#   country's; one mark by its {code}; {key}: the GUI's LDS API key)\n";
    t+="#   GRID: the datums' official grids, {file} the grid's name (SET a\n";
    t+="#   grid's id, egm2008, for its own copy; 'any': every grid)\n";
    t+="#   TILES: the GUI map's backgrounds, SET the layer (streets, satellite,\n";
    t+="#   linz-aerial, linz-topo; LAYER-credit its attribution's page), {z}\n";
    t+="#   {x} {y} the tile (LINZ's Basemaps key goes in a header, not here)\n";
    t+="# placeholders: {week} {yyyy} {yy} {doy} {hh} {file} (the file name,\n";
    t+="#   .gz included). A template without '://' is a local path.\n";
    for(const SourceRule &r:r_)t+=line_of(r)+"\n";
    return t;
}

bool Sources::write(const std::string &path,std::string &err) const
{
    std::ofstream f(path);
    if(!f)
    {
        err="can't write "+path;
        return false;
    }
    f<<text();
    return true;
}

bool Sources::ensure_in_cache(const std::string &cache,Sources &out,std::string &err)
{
    std::error_code ec;
    std::filesystem::create_directories(cache,ec);
    const std::string path=cache+"/sources.conf";
    {
        std::ifstream f(path);
        if(f)
        {
            f.close();
            if(out.read(path,err))
            {
                if(retired_defaults(out.rules()))
                {
                    //(the old built-in list, never edited: today's defaults
                    //replace it, so a cache set up before the survey gets
                    //IGN's mirror first too, and the DEFMODEL and GEOID kinds)
                    out=defaults();
                    std::string werr;
                    if(out.write(path,werr))
                        err="the sources file was the old built-in list (Wuhan first): replaced with today's defaults (IGN first)";
                    else
                        err="the sources file is the old built-in list and couldn't be replaced ("+werr+"): today's defaults are used";
                    return true;
                }
                //(a group of rules (a set's kind) exactly as 2026-12-07's
                //built-in list had it, never edited: today's rules for it
                //(HTTPS first) replace it in place; the user's own rules,
                //and every group edited, stay as they are)
                {
                    std::vector<SourceRule> up=out.r_;
                    std::vector<std::string> changed;
                    if(upgrade_groups(up,changed))
                    {
                        out.r_=up;
                        std::string werr;
                        std::string which;
                        for(const std::string &c:changed)which+=(which.empty()?"":", ")+c;
                        if(out.write(path,werr))
                            err="the sources file's built-in rules for "+which+" are brought up to date (your own "
                                "rules are left as they are)";
                        else
                            err="the sources file's built-in rules for "+which+" couldn't be updated ("+werr+"): "
                                "today's are used";
                    }
                }
                //(a file from before a kind (or a kind's set) existed: its
                //default rules are added to it, at its end, the rest left
                //as it is)
                const std::vector<SourceRule> added=missing_added(out.r_);
                if(!added.empty())
                {
                    std::string text;
                    {
                        std::ifstream in(path,std::ios::binary);
                        std::ostringstream ss;
                        ss<<in.rdbuf();
                        text=ss.str();
                    }
                    std::ofstream app(path,std::ios::binary|std::ios::app);
                    if(app&&!text.empty()&&text.back()!='\n')app<<"\n";
                    for(const SourceRule &r:added)
                    {
                        if(app)app<<line_of(r)<<"\n";
                        out.r_.push_back(r);
                    }
                    if(!app)err="couldn't add the new kinds' sources to "+path;
                }
                return true;
            }
            //(a broken file: say so and use the defaults rather than fail)
        }
    }
    out=defaults();
    std::string werr;
    if(!out.write(path,werr))
    {
        err="couldn't write "+path+" ("+werr+"): the built-in sources are used";
        return true;
    }
    return true;
}

std::vector<SourceRule> Sources::newer_rules_missing(const std::vector<SourceRule> &rules)
{
    //(the same as missing_added: both branches that merged here added it)
    return missing_added(rules);
}

std::vector<SourceRule> Sources::defaults_20261207()
{
    //(the built-in list as 2026-12-07's builds wrote it (07l to 07p): IGN's
    //FTP first, before the HTTPS mirrors were put first)
    const std::string wuhan="ftp://igs.gnsswhu.cn/pub/gps/products";
    const std::string ign="ftp://anonymous:anonymous@igs.ign.fr/pub/igs/products";
    const std::string sopac="https://garner.ucsd.edu/pub/products";
    const std::string gssc="ftp://gssc.esa.int/gnss/products";
    const std::string bkg="https://igs.bkg.bund.de/root_ftp/IGS/products";
    std::vector<SourceRule> old;
    auto add=[&](const char *kind,const char *set,const std::string &tmpl)
    {
        old.push_back({kind,set,tmpl});
    };
    for(const char *kind:{"SP3","CLK","ERP","BIA"})
    {
        add(kind,"wum-rap",ign+"/{week}/{file}");
        add(kind,"wum-rap",wuhan+"/{week}/{file}");
        add(kind,"wum-rap",sopac+"/{week}/{file}");
        add(kind,"wum-rap",gssc+"/{week}/{file}");
    }
    for(const char *kind:{"SP3","CLK","ERP"})
    {
        add(kind,"igs-fin",ign+"/{week}/{file}");
        add(kind,"igs-fin",gssc+"/{week}/{file}");
        add(kind,"igs-fin",wuhan+"/{week}/{file}");
    }
    add("BIA","igs-fin",ign+"/{week}/{file}");
    add("BIA","igs-fin",gssc+"/{week}/{file}");
    add("BIA","igs-fin",wuhan+"/{week}/{file}");
    for(const char *kind:{"SP3","CLK","ERP"})
    {
        add(kind,"igs-rap",bkg+"/{week}/{file}");
        add(kind,"igs-rap",ign+"/{week}/{file}");
        add(kind,"igs-rap",wuhan+"/{week}/{file}");
        add(kind,"igs-rap",sopac+"/{week}/{file}");
        add(kind,"igs-rap",gssc+"/{week}/{file}");
    }
    for(const char *kind:{"SP3","CLK","ERP"})
    {
        add(kind,"igs-ult",bkg+"/{week}/{file}");
        add(kind,"igs-ult",gssc+"/{week}/{file}");
        add(kind,"igs-ult",wuhan+"/{week}/{file}");
        add(kind,"igs-ult",ign+"/{week}/{file}");
        add(kind,"igs-ult",sopac+"/{week}/{file}");
    }
    //(only the groups (a kind of a set) that changed since; the others are
    //as they were)
    return old;
}

std::vector<SourceRule> Sources::defaults_20261211()
{
    //(the groups 2026-12-11's builds wrote that have changed since: WUM's
    //near-real-time runs, IGN's FTP first and SOPAC's HTTPS third, before
    //the user asked for HTTPS before FTP that day)
    const std::string wuhan="ftp://igs.gnsswhu.cn/pub/gps/products";
    const std::string ign="ftp://anonymous:anonymous@igs.ign.fr/pub/igs/products";
    const std::string sopac="https://garner.ucsd.edu/pub/products";
    const std::string gssc="ftp://gssc.esa.int/gnss/products";
    std::vector<SourceRule> old;
    for(const char *kind:{"SP3","CLK","ERP","BIA"})
    {
        old.push_back({kind,"wum-nrt",ign+"/{week}/{file}"});
        old.push_back({kind,"wum-nrt",wuhan+"/mgex/{week}/{file}"});
        old.push_back({kind,"wum-nrt",sopac+"/{week}/{file}"});
        old.push_back({kind,"wum-nrt",gssc+"/{week}/{file}"});
    }
    return old;
}

std::vector<SourceRule> Sources::defaults_20261229()
{
    //(the groups this day's earlier builds wrote: GFZ's rapid with one web
    //server, CODE's final with Wuhan before GSSC, the bias file with Wuhan
    //first and no GSSC)
    const std::string wuhan="ftp://igs.gnsswhu.cn/pub/gps/products";
    const std::string ign="ftp://anonymous:anonymous@igs.ign.fr/pub/igs/products";
    const std::string sopac="https://garner.ucsd.edu/pub/products";
    const std::string gssc="ftp://gssc.esa.int/gnss/products";
    const std::string aiub="https://www.aiub.unibe.ch/download/CODE_MGEX/CODE";
    std::vector<SourceRule> old;
    for(const char *kind:{"SP3","CLK","ERP","BIA"})
    {
        for(const std::string &s:{sopac,ign,gssc})old.push_back({kind,"gfz-rap",s+"/{week}/{file}"});
        old.push_back({kind,"cod-fin",aiub+"/{yyyy}/{file}"});
        for(const std::string &s:{ign,wuhan,gssc})old.push_back({kind,"cod-fin",s+"/{week}/{file}"});
    }
    old.push_back({"BIAS","any",wuhan+"/mgex/dcb/{yyyy}/{file}"});
    old.push_back({"BIAS","any",ign+"/bias/{yyyy}/{file}"});
    return old;
}

bool Sources::upgrade_groups(std::vector<SourceRule> &rules,std::vector<std::string> &changed)
{
    changed.clear();
    const Sources now=defaults();
    auto group=[](const std::vector<SourceRule> &v,const std::string &kind,const std::string &set)
    {
        std::vector<std::string> t;
        for(const SourceRule &r:v)
            if((r.kind==kind)&&(r.set==set))t.push_back(r.tmpl);
        return t;
    };
    //(each built-in list that has since changed, oldest first: a group as
    //one of them had it, never edited, gets today's)
    for(const std::vector<SourceRule> &old:{defaults_20261207(),defaults_20261211(),defaults_20261229()})
    {
        //(the groups the old list has, each once)
        std::vector<std::pair<std::string,std::string>> keys;
        for(const SourceRule &r:old)
        {
            bool seen=false;
            for(const auto &k:keys)seen=seen||((k.first==r.kind)&&(k.second==r.set));
            if(!seen)keys.push_back({r.kind,r.set});
        }
        for(const auto &k:keys)
        {
            const std::vector<std::string> was=group(old,k.first,k.second);
            const std::vector<std::string> is=group(now.r_,k.first,k.second);
            //(the file's own rules for it, exactly the old built-in ones: never
            //edited, so today's replace them where the first of them was)
            if((was==is)||(group(rules,k.first,k.second)!=was))continue;
            std::vector<SourceRule> out;
            bool placed=false;
            for(const SourceRule &r:rules)
            {
                if((r.kind!=k.first)||(r.set!=k.second))
                {
                    out.push_back(r);
                    continue;
                }
                if(placed)continue;
                for(const std::string &t:is)out.push_back({k.first,k.second,t});
                placed=true;
            }
            rules=out;
            changed.push_back(k.first+" "+k.second);
        }
    }
    return !changed.empty();
}

bool Sources::retired_defaults(const std::vector<SourceRule> &rules)
{
    const std::vector<SourceRule> old=retired_defaults_list();
    if(rules.size()!=old.size())return false;
    for(size_t i=0;i<old.size();i++)
        if((rules[i].kind!=old[i].kind)||(rules[i].set!=old[i].set)||(rules[i].tmpl!=old[i].tmpl))
            return false;
    return true;
}

std::vector<SourceRule> Sources::retired_defaults_list()
{
    //(the built-in list before the 2026-12-07 survey, as gnss_ppp and the
    //GUI's Settings window wrote it: Wuhan first, SOPAC by plain HTTP, no
    //IGN, BKG for the IGS sets)
    const std::string wuhan="ftp://igs.gnsswhu.cn/pub/gps/products";
    const std::string sopac="http://garner.ucsd.edu/pub/products";
    const std::string bkg="https://igs.bkg.bund.de/root_ftp/IGS/products";
    std::vector<SourceRule> old;
    auto add=[&](const char *kind,const char *set,const std::string &tmpl)
    {
        old.push_back({kind,set,tmpl});
    };
    for(const char *kind:{"SP3","CLK","ERP","BIA"})add(kind,"wum-fin",wuhan+"/mgex/{week}/{file}");
    add("SP3","wum-rap",wuhan+"/{week}/{file}");
    add("SP3","wum-rap",sopac+"/{week}/{file}");
    add("CLK","wum-rap",wuhan+"/{week}/{file}");
    add("CLK","wum-rap",sopac+"/{week}/{file}");
    add("ERP","wum-rap",wuhan+"/{week}/{file}");
    add("BIA","wum-rap",wuhan+"/{week}/{file}");
    add("SP3","wum-nrt",wuhan+"/mgex/{week}/{file}");
    add("SP3","wum-nrt",sopac+"/{week}/{file}");
    add("CLK","wum-nrt",wuhan+"/mgex/{week}/{file}");
    add("CLK","wum-nrt",sopac+"/{week}/{file}");
    add("ERP","wum-nrt",wuhan+"/mgex/{week}/{file}");
    add("BIA","wum-nrt",wuhan+"/mgex/{week}/{file}");
    for(const char *set:{"igs-fin","igs-rap","igs-ult"})
        for(const char *kind:{"SP3","CLK","ERP"})
        {
            add(kind,set,bkg+"/{week}/{file}");
            add(kind,set,sopac+"/{week}/{file}");
            add(kind,set,wuhan+"/{week}/{file}");
        }
    for(const char *kind:{"SP3","CLK","ERP"})add(kind,"cod-fin",wuhan+"/{week}/{file}");
    for(const char *kind:{"SP3","CLK","ERP"})
        add(kind,"esa-fin","https://navigation-office.esa.int/products/gnss-products/{week}/{file}");
    add("GIM","igs-gim",wuhan+"/ionex/{yyyy}/{doy}/{file}");
    add("ATX","any","https://files.igs.org/pub/station/general/igs20.atx");
    add("GPT3","any","https://vmf.geo.tuwien.ac.at/codes/gpt3_1.grd");
    add("BIAS","any",wuhan+"/mgex/dcb/{yyyy}/{file}");
    return old;
}

void Sources::add_mirror(const std::string &tmpl)
{
    mirrors_.insert(mirrors_.begin(),{ "","",tmpl });
}

std::string Sources::expand(const std::string &tmpl,const std::string &file,
                            int week,int year,int doy,int hour)
{
    std::string o;
    char b[16];
    for(size_t i=0;i<tmpl.size();)
    {
        if(tmpl.compare(i,6,"{week}")==0){std::snprintf(b,sizeof b,"%04d",week);o+=b;i+=6;}
        else if(tmpl.compare(i,6,"{yyyy}")==0){std::snprintf(b,sizeof b,"%04d",year);o+=b;i+=6;}
        else if(tmpl.compare(i,4,"{yy}")==0){std::snprintf(b,sizeof b,"%02d",year%100);o+=b;i+=4;}
        else if(tmpl.compare(i,5,"{doy}")==0){std::snprintf(b,sizeof b,"%03d",doy);o+=b;i+=5;}
        else if(tmpl.compare(i,4,"{hh}")==0){std::snprintf(b,sizeof b,"%02d",hour);o+=b;i+=4;}
        else if(tmpl.compare(i,6,"{file}")==0){o+=file;i+=6;}
        else o+=tmpl[i++];
    }
    return o;
}

std::vector<std::string> Sources::urls(const std::string &kind,const std::string &set,
                                       const std::string &file,int week,int year,int doy,
                                       int hour) const
{
    std::vector<std::string> u;
    for(const SourceRule &m:mirrors_)
        u.push_back(expand(m.tmpl,file,week,year,doy,hour));
    for(const SourceRule &r:r_)
    {
        if(r.kind!=kind)continue;
        if((r.set!="any")&&(r.set!=set))continue;
        u.push_back(expand(r.tmpl,file,week,year,doy,hour));
    }
    return u;
}

std::vector<std::string> Sources::dirs(const std::string &kind,const std::string &set,
                                       int week,int year,int doy,int hour) const
{
    std::vector<std::string> u;
    auto add=[&](const SourceRule &r)
    {
        const std::string d=expand(r.tmpl,std::string(),week,year,doy,hour);
        if(d.empty()||d.back()!='/')return;
        for(const std::string &e:u)if(e==d)return;
        u.push_back(d);
    };
    for(const SourceRule &m:mirrors_)add(m);
    for(const SourceRule &r:r_)
    {
        if(r.kind!=kind)continue;
        if((r.set!="any")&&(r.set!=set))continue;
        add(r);
    }
    return u;
}

}
