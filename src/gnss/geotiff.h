#ifndef GNSS_GEOTIFF_H
#define GNSS_GEOTIFF_H

//A reader for the GeoTIFF grids the PROJ project redistributes on its CDN
//(cdn.proj.org): the agencies' official grids (geoids, offset and velocity
//grids) converted to one format, each keeping its source's licence in the
//file. The format is PROJ's "Geodetic TIFF grids (GTG)" specification
//(https://proj.org/specifications/geodetictiffgrids.html), on TIFF 6.0
//(Adobe, 1992), BigTIFF (libtiff.org) and GeoTIFF 1.1 (OGC 19-008r4):
//  - classic TIFF or BigTIFF, little- or big-endian;
//  - one grid an IFD, several IFDs for subgrids (each IFD's GDAL metadata
//    may name its grid and its parent); reduced-resolution IFDs (overviews)
//    and masks (NewSubfileType bits 0 and 2) are skipped;
//  - strips or tiles; PlanarConfiguration contiguous or separate;
//  - uncompressed, LZW (5) or DEFLATE (8, 32946, through zlib), with no
//    predictor, horizontal differencing (2) or the floating-point predictor
//    (3, Adobe's TIFF Technical Note 3);
//  - samples: 8, 16 or 32 bit integers, signed or not, and 32 or 64 bit
//    IEEE floats;
//  - north-up georeferencing by ModelTiepointTag and ModelPixelScaleTag on
//    a geographic CRS in degrees; GTRasterTypeGeoKey PixelIsPoint (the
//    spec's choice: the tie point is a node) or PixelIsArea (the tie point
//    is a cell's corner: the nodes are the cells' centres, half a cell in);
//    GeoKeys that don't say (a subgrid's IFD often has none) are read as
//    PROJ reads them: a geographic grid, PixelIsPoint;
//  - GDAL_NODATA (tag 42113: compared with the nodes in single precision,
//    as PROJ does; a NaN node has no value either) and GDAL_METADATA (tag 42112: TYPE,
//    grid_name, parent_grid_name, area_of_use, each sample's DESCRIPTION,
//    UNITTYPE, SCALE and OFFSET, ...), TIFFTAG_COPYRIGHT (33432: where PROJ
//    keeps the source's licence), ImageDescription and DateTime.
//Downloads are untrusted: every offset and count is bounds checked, sizes
//are capped, and tiles are read only when a value needs them (a 60 MB
//grid costs the tiles it touches), behind a lock so lookups may come from
//several threads. Only the tags it uses are read, each once, and what the
//IFDs and tags take from a file is held to twice its size; a grid whose
//georeferencing a lookup can't use (a first column past 540 degrees, a
//spacing past a turn, columns more than once round the earth) is refused;
//running out of memory is a refusal, never an exception. The standard
//library and zlib alone (no zlib: only uncompressed and LZW grids).

#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace gnss {

//(one grid, an IFD of the file, as its tags and metadata describe it)
struct GeoTiffGrid
{
    int ifd=0;                      //(its place in the file, 0 the first)
    int width=0,height=0;           //(nodes: columns and rows)
    int samples=1;                  //(values per node)
    //(the north-west node, column 0 row 0, and the spacing in degrees: the
    //columns run east, the rows south)
    double lon0=0,lat0=0,dlon=0,dlat=0;
    bool pixel_is_point=true;       //(as the file said; lon0 and lat0 are the nodes either way)
    int epsg=0;                     //(GeographicTypeGeoKey: the CRS the grid is in, 0 not said)
    bool has_nodata=false;
    double nodata=std::numeric_limits<double>::quiet_NaN();
    std::string grid_name,parent_grid_name,type;
    //(each sample's DESCRIPTION, UNITTYPE, SCALE and OFFSET (1 and 0 unless said))
    std::vector<std::string> sample_description,sample_unit;
    std::vector<double> sample_scale,sample_offset;
    //(each sample's GDAL metadata items, by name and by role:
    //positive_value, ...)
    std::vector<std::map<std::string,std::string>> sample_metadata;
    //(the GDAL metadata's dataset items: TYPE, area_of_use, ...)
    std::map<std::string,std::string> metadata;
    //(the nodes' extent, degrees)
    double west() const {return lon0;}
    double east() const {return lon0+(width-1)*dlon;}
    double north() const {return lat0;}
    double south() const {return lat0-(height-1)*dlat;}
    //(its columns go once round the earth: a longitude past the last
    //column wraps to the first)
    bool global_lon() const;
};

class GeoTiff
{
public:
    GeoTiff();
    ~GeoTiff();
    GeoTiff(const GeoTiff &)=delete;
    GeoTiff &operator=(const GeoTiff &)=delete;
    //(the file's header and every IFD's tags, no pixels: false and err if
    //it isn't a grid this reader reads, or is damaged)
    bool open(const std::string &path,std::string &err);
    //(the same from bytes already in memory, NAME for the messages)
    bool open_memory(const std::string &bytes,const std::string &name,std::string &err);
    bool loaded() const {return !grids_.empty();}
    const std::string &name() const {return name_;}
    //(the grids, in the file's order; overviews and masks left out)
    const std::vector<GeoTiffGrid> &grids() const {return grids_;}
    //(the first grid's TIFF texts: the copyright tag, where PROJ keeps the
    //source's licence; the description; the date)
    const std::string &copyright() const {return copyright_;}
    const std::string &description() const {return description_;}
    const std::string &datetime() const {return datetime_;}
    //(the first grid's GDAL metadata item, empty if absent)
    std::string metadata(const std::string &item) const;
    //(one node's value, the sample's SCALE and OFFSET applied; NaN where it
    //is the grid's nodata. False only if its tile can't be read, err why)
    bool node(int grid,int sample,int col,int row,double &v,std::string &err) const;
    //(the grid a place falls in: the most detailed one holding it, a
    //subgrid before its parent; -1 outside them all. USE, if given, one
    //flag a grid: those not flagged are passed over)
    int grid_at(double lat,double lon,const std::vector<char> *use=nullptr) const;
    //(a sample at a latitude and longitude (degrees), bilinear between the
    //four nodes round it in grid_at's grid: false outside every grid, or
    //with a nodata node among the four, or a tile that can't be read; why
    //says which)
    bool bilinear(double lat,double lon,int sample,double &v,std::string *why=nullptr) const;
    //(the same in grid GRID, one grid_at chose)
    bool bilinear_in(int grid,double lat,double lon,int sample,double &v,std::string *why=nullptr) const;
    //(the largest tile or strip a read accepts, uncompressed: 64 MB)
    static constexpr unsigned long long max_block=64ull<<20;
private:
    struct Ifd;
    struct Block;
    //(parse, a std::bad_alloc a refusal)
    bool parse_whole(std::string &err);
    bool parse(std::string &err);
    bool read_bytes(unsigned long long at,unsigned long long n,std::string &out,std::string &err) const;
    bool load_block(int grid,int sample,int col,int row,const Block *&b,std::string &err) const;
    std::string name_,path_;
    bool in_memory_=false;
    std::string bytes_;                     //(open_memory's)
    unsigned long long file_size_=0;
    bool big_endian_=false,bigtiff_=false;
    std::vector<GeoTiffGrid> grids_;
    std::vector<std::unique_ptr<Ifd>> ifds_; //(each grid's layout, as grids_)
    std::string copyright_,description_,datetime_;
    mutable std::mutex mutex_;
    mutable std::map<std::pair<int,long long>,std::unique_ptr<Block>> blocks_;
    mutable unsigned long long cached_bytes_=0;
};

//(TIFF's LZW and the predictors, for the tests: LZW-decode IN into OUT,
//WANT bytes expected (the rest of a short stream is left 0); undo
//predictor 2 or 3 on one row of COUNT values of BYTES bytes each, SPP
//samples a node, in the file's byte order (BIG))
bool tiff_lzw_decode(const std::string &in,size_t want,std::string &out,std::string &err);
void tiff_undo_predictor(unsigned char *row,int predictor,size_t count,int bytes,int spp,bool big);

}

#endif
