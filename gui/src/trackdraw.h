#ifndef GNSS_GUI_TRACKDRAW_H
#define GNSS_GUI_TRACKDRAW_H

//The map's track drawn into the map's picture, its cost bounded whatever the
//track's length and the zoom:
//  - the fixes from the newest back: Track's runs of them off the screen, or
//    all within a pixel and a half, passed over as their newest and oldest
//    (nothing of the rest could show); a fix within a pixel and a half of the
//    last one drawn left out, as before;
//  - up to a budget of points (the Map settings'): each segment of the line
//    counts one, and one more for each 10 pixels it's long past that (closer
//    in than the tiles go, one fix to the next can cross the screen), each
//    dot one. Past it the older fixes aren't drawn, and drawn() says from
//    which one;
//  - drawn here, not with QPainter: the line's 5 px white halo and its
//    2.5 px colour each as the union of round-ended segments, antialiased,
//    in a coverage mask laid over the picture once. QPainter's stroker
//    takes ~10 us a segment here, and one path of thousands of overlapping
//    segments, as the track was drawn until December, took seconds at the
//    deepest zooms (its rasteriser goes over the whole path again for each
//    band of the screen it fills).
//The mask: a segment's coverage is added to the pixels' (as a path's fill
//is where the track crosses itself), except where the segment before it
//(they share their round end) had covered them, which takes the larger: so
//the line looks as QPainter's one path did, with no seams at its points.

#include <QColor>
#include <QImage>
#include <cstdint>
#include <utility>
#include <vector>

class Track;

struct TrackView
{
    double cx=0,cy=0;   //the middle of the view (world pixels at zoom 0)
    double scale=1;     //the view's pixels a world pixel: 2^zoom
    double w=0,h=0;     //the view, logical pixels
    bool dots=false;    //each fix a dot too (closer in)
};

struct TrackDrawn
{
    int points=0;       //the budget used: the line's segments (long ones more) and the dots
    int segments=0;     //the line's segments drawn
    int dots=0;
    int fixes=0;        //the newest fixes drawn or passed over (off the screen, within a pixel)
    int oldest=-1;      //(the oldest of them: its index in the track)
    bool cut=false;     //the budget spent before the oldest fix: those before oldest aren't drawn
};

class TrackPainter
{
public:
    //(the line's colour for a mode)
    typedef QColor (*Colour)(int mode);
    //(the line's points: a segment's length that counts as another point)
    static constexpr double long_segment=10;
    //into img (RGB32 or ARGB32_Premultiplied; its devicePixelRatio the
    //view's): the line, and the dots if v.dots
    TrackDrawn draw(QImage &img,const Track &track,const TrackView &v,int budget,Colour colour);
private:
    struct Vertex
    {
        double x,y;     //logical pixels
        int mode;
    };
    std::vector<Vertex> verts;          //(newest first)
    std::vector<std::pair<double,double>> dot_at;
    //the coverage mask (device pixels), with which segment touched each pixel last
    int mw=0,mh=0;
    std::vector<uint8_t> cov;
    std::vector<uint16_t> who;
    std::vector<int> span0,span1;       //(each row's touched pixels)
    uint16_t seg=0;
    //(the dots: none within dot_gap of another, a dot's width (2.6 px and
    //its edge's 0.4 each side): they never overlap. Cells dot_gap across,
    //each with the one in it, stamped with this paint's number)
    static constexpr double dot_gap=6;
    std::vector<uint8_t> cells;
    std::vector<std::pair<float,float>> cell_at;
    int cw=0,ch=0;
    uint8_t stamp=0;
    void mask_size(int w,int h);
    void mask_clear();
    void capsule(double ax,double ay,double bx,double by,double r);
    void composite(QImage &img,QColor c) const;
    //(a dot's fill and edge alphas, by where its middle is in its pixel)
    double dot_dpr=-1;
    int dot_k=0;
    std::vector<uint8_t> dot_a;
    void dot_tables(double dpr);
    void dot(QImage &img,double x,double y) const;
};

#endif
