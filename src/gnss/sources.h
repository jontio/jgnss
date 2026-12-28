#ifndef GNSS_SOURCES_H
#define GNSS_SOURCES_H

//Where the PPP program's files come from, as an ordered list the user can
//edit (the user's request: URLs must not be hard coded). One rule a line:
//
//  KIND  SET  TEMPLATE
//
// KIND is what is fetched: SP3, CLK, ERP, BIA (the products' Bias-SINEX),
// ATX (the antenna file), GPT3 (the troposphere grid), BIAS (the receiver's
// own bias file), GIM, DEFMODEL and GEOID (LINZ's NZGD2000 deformation
// model and NZGeoid2016, src/gnss/datum.h: whole URLs, the file cached
// under the first one's last part), MARKS and MARK (LINZ's geodetic marks,
// for the GUI's map: MARKS geodetic and vertical are the whole country's
// marks and heights from the LINZ Data Service, with {key} the user's LDS
// API key, and geodetic-info and vertical-info their layers' descriptions;
// MARK record and page are one mark's, by its four-letter {code}. {key} and
// {code} are filled in by the GUI, never kept in this file), GRID (the
// datum framework's official grids, src/gnss/datums.h: {file} is a grid's
// name, us_nga_egm08_25.tif; SET a grid's id (egm2008) for that grid's
// own source, tried first, or "any" for every grid: the PROJ CDN by
// default), TILES (the GUI map's backgrounds: SET the layer, streets,
// satellite, linz-aerial or linz-topo, {z} {x} {y} the tile, filled in by
// the GUI; SET LAYER-credit the page its attribution opens. LINZ's layers
// need the user's Basemaps API key, which the GUI sends in a request header,
// never in this file; a {key} in a template puts it in the URL instead).
// SET is a product set's name (wum-fin,
// wum-rap, wum-nrt, gfz-rap, igs-fin, igs-rap, igs-ult, cod-fin, esa-fin,
// igs-gim)
// or "any" for a rule that applies to every set (the static files use any).
// TEMPLATE is a URL or a local path with placeholders:
//   {week}  the GPS week directory (2447)
//   {yyyy}  {yy}  the year (2026, 26)
//   {doy}   the day of year (340)
//   {hh}    the run's start hour (02 digits; product rules with runs)
//   {file}  the product's file name, .gz included
// A TEMPLATE without "://" is a local path (a mounted archive, a copied
// cache); file:/// URLs are curl's own local files.
//
// The built-in defaults are the archives this programme has proved
// (HTTPS first where the same files are served over it: SOPAC, BKG, IGN's
// RGP server, AIUB; then the anonymous FTP of IGN, Wuhan and ESA's GSSC,
// which alone have some sets; the IGS site and TU Wien for the two static
// files). They are
// written to CACHE/sources.conf on first use so the user can read and edit
// them; after that the file is the list. --mirror TEMPLATE (repeatable)
// puts a template in front without editing the file.

#include <string>
#include <vector>

namespace gnss {

struct SourceRule
{
    std::string kind;    //(SP3, CLK, ERP, BIA, ATX, GPT3, BIAS, GIM, DEFMODEL, GEOID, MARKS, MARK, GRID, TILES)
    std::string set;     //(a product set's tag, or "any")
    std::string tmpl;    //(URL or path with the placeholders)
};

class Sources
{
public:
    //(the built-in list: today's archives in the order that has worked)
    static Sources defaults();
    //(read a sources file; false and err if it can't be opened)
    bool read(const std::string &path,std::string &err);
    bool write(const std::string &path,std::string &err) const;
    //(the file's text as write writes it: the comment that explains it,
    //then a rule a line. gnss_ppp sources --defaults prints the defaults'
    //for the GUI's Restore defaults, and the GUI writes its edits with it)
    std::string text() const;
    //(CACHE/sources.conf, written from the defaults when it isn't there
    //yet. false only if the file is missing and cannot be written; the
    //defaults are used either way. A file that is exactly a retired
    //built-in list (retired_defaults) is replaced with today's defaults, and
    //err says so; any other file written before the DEFMODEL and GEOID kinds
    //existed, with no rule of one, gets their default rules added at its end)
    static bool ensure_in_cache(const std::string &cache,Sources &out,std::string &err);
    //(the default rules ensure_in_cache adds to a file with RULES: the kinds
    //(and a kind's set) that came after it was written, DEFMODEL and GEOID
    //among them; none for a file that has them all)
    static std::vector<SourceRule> newer_rules_missing(const std::vector<SourceRule> &rules);
    //(the list is exactly one the programme itself once wrote as its
    //defaults, never edited: the one before the 2026-12-07 survey (Wuhan
    //first, no IGN), which gnss_ppp and the GUI's Settings window wrote into
    //caches. Such a file is replaced; an edited one is the user's and stays)
    static bool retired_defaults(const std::vector<SourceRule> &rules);
    static std::vector<SourceRule> retired_defaults_list();
    //(the groups (a set's kind) 2026-12-07's built-in list had that today's
    //list has otherwise: HTTPS first where the same files are served over
    //it. upgrade_groups replaces each such group of rules that is exactly
    //as that list had it (never edited) with today's, where its first rule
    //was, and says which; ensure_in_cache does it to a cache's file)
    static std::vector<SourceRule> defaults_20261207();
    //(the groups of 2026-12-11's list that have changed since: WUM's
    //near-real-time runs, IGN's FTP first, now SOPAC's HTTPS first.
    //upgrade_groups takes each of the old lists in turn)
    static std::vector<SourceRule> defaults_20261211();
    //(the groups changed on 2026-12-29: GFZ's rapid, CODE's final, the bias
    //file)
    static std::vector<SourceRule> defaults_20261229();
    static bool upgrade_groups(std::vector<SourceRule> &rules,std::vector<std::string> &changed);
    //(the default rules of the kinds added since sources files were first
    //written (DEFMODEL, GEOID, the IGS finals' BIA, MARKS, MARK, GRID, each
    //TILES layer) that RULES
    //has none of: what ensure_in_cache appends to an older file, and what
    //the GUI shows with one)
    static std::vector<SourceRule> missing_added(const std::vector<SourceRule> &rules);
    //(a template tried before the list's rules, e.g. from --mirror)
    void add_mirror(const std::string &tmpl);
    //(the expanded URLs or local paths to try for one file, in order:
    //the mirrors, then the rules whose kind matches and whose set is this
    //product's or "any")
    std::vector<std::string> urls(const std::string &kind,const std::string &set,
                                  const std::string &file,int week,int year,int doy,
                                  int hour) const;
    //(the folder URLs to LIST for a set, in the same order as urls: each
    //rule expanded with no file name, so a template ending in {file} gives
    //its directory. Rules whose name isn't last in the template are left
    //out; duplicates are one)
    std::vector<std::string> dirs(const std::string &kind,const std::string &set,
                                  int week,int year,int doy,int hour) const;
    //(the rules, for an editor)
    const std::vector<SourceRule> &rules() const {return r_;}
    void set_rules(const std::vector<SourceRule> &r){r_=r;}
    static std::string expand(const std::string &tmpl,const std::string &file,
                              int week,int year,int doy,int hour);
    //(a rule from its line: KIND, SET, and the rest of it the template,
    //which may be a folder with spaces in its name. False: not a rule)
    static bool parse_line(const std::string &line,SourceRule &rule);
    //(a rule's line as the file has it)
    static std::string line_of(const SourceRule &r);
private:
    std::vector<SourceRule> r_,mirrors_;
};

}

#endif
