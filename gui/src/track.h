#ifndef GNSS_GUI_TRACK_H
#define GNSS_GUI_TRACK_H

//The Map tab's track: the latest fixes (a point a second at most), as many
//as the Map settings keep (a day's, 86,400, unless they say otherwise; the
//oldest dropped first), with what drawing it and its statistics need kept
//as each one comes:
//  - each fix's place in Web Mercator's world pixels (zoom 0), and the box
//    round each run of 16 of them and of 256, so a paint can pass over those
//    off the screen, or all within a pixel, without looking at their fixes
//    (16 s of a receiver standing still are within a pixel to about zoom 17,
//    4 minutes to about 15: a million fixes are a few thousand runs then);
//  - the statistics of the three kinds of position (the receiver's own;
//    RTK's; RTK's fixed), each kept as the fixes come and go: the medians
//    exactly (sorted blocks: a fix in or out costs about the square root of
//    their number), the rms about them (sums about a nearby origin, done
//    again from the fixes now and then so rounding doesn't build up), and
//    the circle 95% of them are in (exact up to 100,000 of them; past that
//    from an evenly spaced 100,000, and the panel says so).
//  - each fix in the map's datum (mapdatum.h: NZGD2000 in New Zealand), as
//    it was converted when it came, with the shift that took it there and
//    its own datum, so the whole track can be put in another (the model
//    loaded later, another datum chosen) without converting it in a paint.
//About 130 bytes a fix kept (the measured figures are the benchmark's; an
//RTK fixed position is in two kinds' statistics, about 180): a million
//(the most the settings allow), 130 to 180 MB.

#include <QHash>
#include <QString>
#include <QtGlobal>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

struct TrackPoint
{
    double t=0;       //seconds of signal
    double lat=0,lon=0;
    double h=0;       //above the ellipsoid
    double h_msl=0;   //above sea level (the geoid)
    QString utc;
    int mode=1;       //1 the fix, else RTK's: 2 code only, 4 fixed, 5 float
    //(the map's datum: lat, lon, h and h_msl are in it, and the fix as it was
    //measured is them less this shift (degrees, degrees, m; 0: not moved).
    //frame is its own datum, MapDatum::Frame's number)
    double shift_lat=0,shift_lon=0,shift_h=0;
    int frame=0;
};

//the statistics of one kind of position in the track
struct TrackSummary
{
    int n=0;                                 //positions of that kind
    double t_first=qQNaN(),t_last=qQNaN();   //the oldest's and the newest's
    double lat=qQNaN(),lon=qQNaN(),h_msl=qQNaN();//their median (each on its own)
    double rms_e=qQNaN(),rms_n=qQNaN(),rms_u=qQNaN();//the spread about it (m)
    double r95=qQNaN();                      //95% of them within this of it, across (m)
    int r95_of=0;                            //the positions r95 is from: n, or an evenly spaced part of them
};

//a sorted multiset of numbers with the k-th smallest found quickly, a number
//in or out costing about sqrt(n): blocks of a few hundred, each sorted
class OrderStat
{
public:
    void clear() {blocks.clear();n=0;}
    int size() const {return n;}
    void insert(double v);
    //(one of v taken out: false if there isn't one)
    bool erase(double v);
    double kth(int k) const;
    //(all of them at once: from scratch)
    void build(std::vector<double> v);
    //(the bytes it holds)
    size_t memory() const;
private:
    static constexpr int B=512;
    std::vector<std::vector<double>> blocks;
    int n=0;
    int first_ge(double v) const;//(the first block whose largest is v or more; blocks.size() if none)
};

class Track
{
public:
    //the kinds of position the statistics are of: the receiver's own fixes
    //(standalone, SBAS); RTK's (code only, float, fixed); RTK's fixed
    enum Kind {Own=0,Rtk=1,Fixed=2};
    static constexpr int default_limit=86400,min_limit=1000,max_limit=1000000;
    //(the fixes in a run of the boxes the drawing passes over: the small
    //runs, and the large runs of them)
    static constexpr int chunk=16,big_chunk=256;
    explicit Track(int limit=default_limit);
    //how many it keeps (the oldest dropped first)
    void set_limit(int n);
    int limit() const {return lim;}
    void add(const TrackPoint &p);
    void clear();
    int size() const {return (int)count;}
    bool isEmpty() const {return count==0;}
    //(0 the oldest kept)
    TrackPoint at(int i) const;
    TrackPoint back() const {return at(size()-1);}
    //(as it was measured: its own datum's position, the shift 0)
    TrackPoint measured(int i) const;
    //every fix kept put in the map's datum again (the model loaded, another
    //datum chosen): f gets each as it was measured (its frame with it) and
    //its UTC as a modified Julian date (NaN when it had none, or its UTC
    //wasn't the receiver's form: utc is that string then, else left empty),
    //and leaves it in the new datum with its shift; the boxes and the
    //statistics are made again
    void reconvert(const std::function<void(TrackPoint &,double mjd)> &f);
    //(for(const TrackPoint &p:track): each kept, the oldest first)
    struct const_iterator
    {
        const Track *tr;
        int i;
        TrackPoint operator*() const {return tr->at(i);}
        const_iterator &operator++() {++i;return *this;}
        bool operator!=(const const_iterator &o) const {return i!=o.i;}
    };
    const_iterator begin() const {return {this,0};}
    const_iterator end() const {return {this,size()};}
    double t(int i) const {return item(i).t;}
    double lat(int i) const {return item(i).lat;}
    double lon(int i) const {return item(i).lon;}
    double h(int i) const {return item(i).h;}
    double h_msl(int i) const {return item(i).h_msl;}
    int mode(int i) const {return item(i).mode;}
    QString utc(int i) const;
    //(Web Mercator: world pixels at zoom 0, the world 256 across)
    double wx(int i) const {return item(i).wx;}
    double wy(int i) const {return item(i).wy;}
    static double world_x(double lon);
    static double world_y(double lat);
    //the boxes round its runs of `chunk` fixes (level 0) and of `big_chunk`
    //(level 1), 0 the oldest: their fixes (first and last, kept indices) and
    //the box (world pixels, zoom 0). A run whose oldest fixes have been
    //dropped keeps its box (it holds the rest). A big run's small ones are
    //those from chunk_of(its first) to chunk_of(its last)
    struct Chunk
    {
        int first=0,last=0;
        double x0=0,x1=0,y0=0,y1=0;
        bool mixed=false;  //(more than one mode in it)
    };
    int chunks(int level=0) const {return (int)(cbuf[level].size()-cfront[level]);}
    Chunk chunk_at(int k,int level=0) const;
    int chunk_of(int i,int level=0) const;
    //(the fixes from last back to first, for drawing: f(i,wx,wy,mode),
    //false from it stops)
    template<class F> void each_back(int first,int last,F &&f) const
    {
        if((last<first)||buf.empty())return;
        size_t k=head+(size_t)last;
        if(k>=buf.size())k-=buf.size();
        for(int i=last;i>=first;i--)
        {
            const Item &it=buf[k];
            if(!f(i,it.wx,it.wy,(int)it.mode))return;
            k=(k==0)?buf.size()-1:k-1;
        }
    }
    //the statistics: whether a mode is of a kind (an RTK fixed position is
    //RTK's and RTK fixed), how many of a kind there are, and theirs
    static bool of_kind(Kind k,int mode);
    int count_of(Kind k) const {return acc[k].n;}
    TrackSummary summary(Kind k,int r95_most=100000) const;
    //(fixes added since the start or the last clear)
    quint64 added() const {return next_seq;}
    //(the bytes it holds: the fixes, their boxes and the statistics)
    size_t memory() const;
private:
    struct Item
    {
        double t=0,lat=0,lon=0,h=0,h_msl=0;
        double wx=0,wy=0;
        qint64 utc_tenths=0;   //(the UTC string's: tenths of a second since 1970)
        qint8 mode=1;
        qint8 utc_kind=0;      //0 none, 1 yyyy-MM-ddTHH:mm:ss.dZ (as tenths), 2 another (in odd_utc)
        qint8 frame=0;         //(its own datum: TrackPoint's)
        //(the shift into the map's datum: a float is 1e-7 m in a metre's
        //worth of degrees)
        float s_lat=0,s_lon=0,s_h=0;
    };
    int lim;
    std::vector<Item> buf;     //(a ring: count of them from head)
    size_t head=0,count=0;
    quint64 next_seq=0;        //(the next fix's number; the oldest kept is next_seq-count)
    QHash<quint64,QString> odd_utc;
    const Item &item(int i) const
    {
        size_t k=head+(size_t)i;
        if(k>=buf.size())k-=buf.size();
        return buf[k];
    }
    const Item &item_seq(quint64 s) const {return item((int)(s-(next_seq-count)));}
    void drop_oldest();
    void repack(size_t capacity);
    //(each run's box from its fixes again)
    void rebuild_boxes();
    //the boxes, each level's (a vector with its front dropped, squeezed now
    //and then)
    struct ChunkRec
    {
        double x0,x1,y0,y1;
        qint8 mode;
        bool mixed;
    };
    static constexpr int level_size[2]={chunk,big_chunk};
    std::vector<ChunkRec> cbuf[2];
    size_t cfront[2]={0,0};
    //each kind's statistics
    struct Acc
    {
        int n=0,nh=0;               //(nh: those with a height)
        OrderStat lat,lon,h;
        double o_lat=0,o_lon=0,o_h=0;//(the sums' origin)
        double s_lat=0,s_lat2=0,s_lon=0,s_lon2=0,s_h=0,s_h2=0;
        quint64 ops=0;              //(fixes in and out since the sums were done again)
        std::vector<quint64> seqs;  //(its fixes' numbers, oldest first, from front)
        size_t front=0;
        void clear();
    };
    Acc acc[3];
    void acc_add(Kind k,const Item &it,quint64 seq);
    void acc_remove(Kind k,const Item &it);
    void rebase(Kind k);
    void rebuild_stats();
    mutable std::vector<double> scratch;
};

#endif
