#include "trackdraw.h"
#include "track.h"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstring>

//(the map's look, as it was drawn with QPainter)
static const QColor halo_colour(255,255,255,200);
static constexpr double halo_width=5,line_width=2.5;
static const QColor dot_fill(255,170,0,170),dot_pen(120,70,0,160);
static constexpr double dot_radius=2.6,dot_pen_width=0.8;
//(how far off the screen a segment's still drawn: wider than the halo and a dot)
static constexpr double margin=30;

//(a line's part inside the box: false if none. Liang and Barsky's)
static bool clip(double &ax,double &ay,double &bx,double &by,double l,double t,double r,double b)
{
    const double dx=bx-ax,dy=by-ay;
    const double pp[4]={-dx,dx,-dy,dy},qq[4]={ax-l,r-ax,ay-t,b-ay};
    double t0=0,t1=1;
    for(int i=0;i<4;i++)
    {
        if(pp[i]==0)
        {
            if(qq[i]<0)return false;
            continue;
        }
        const double u=qq[i]/pp[i];
        if(pp[i]<0)
        {
            if(u>t1)return false;
            t0=std::max(t0,u);
        }
        else
        {
            if(u<t0)return false;
            t1=std::min(t1,u);
        }
    }
    const double x0=ax,y0=ay;
    ax=x0+dx*t0;
    ay=y0+dy*t0;
    bx=x0+dx*t1;
    by=y0+dy*t1;
    return true;
}

//(x times a/255 in each of its four bytes, rounded)
static inline uint32_t byte_mul(uint32_t x,uint32_t a)
{
    uint32_t t=(x&0xff00ff)*a;
    t=(t+((t>>8)&0xff00ff)+0x800080)>>8;
    t&=0xff00ff;
    x=((x>>8)&0xff00ff)*a;
    x=(x+((x>>8)&0xff00ff)+0x800080);
    x&=0xff00ff00;
    return x|t;
}

//(an opaque colour c with alpha a over a premultiplied pixel d)
static inline uint32_t over(uint32_t d,uint32_t c,uint32_t a)
{
    return byte_mul(c,a)+byte_mul(d,255-a);
}

void TrackPainter::mask_size(int w,int h)
{
    if((w==mw)&&(h==mh))return;
    mw=w;
    mh=h;
    cov.assign((size_t)w*h,0);
    who.assign((size_t)w*h,0);
    span0.assign(h,INT_MAX);
    span1.assign(h,INT_MIN);
}

void TrackPainter::mask_clear()
{
    for(int y=0;y<mh;y++)
    {
        if(span0[y]<span1[y])std::memset(&cov[(size_t)y*mw+span0[y]],0,span1[y]-span0[y]);
        span0[y]=INT_MAX;
        span1[y]=INT_MIN;
    }
}

//(where a row of pixel middles, y=yc, is within D of the segment from a,
//its direction d, length L: [lo,hi] in x, false if nowhere. The discs at
//its ends and the band between them, each an interval; together, convex)
static bool row_span(double yc,double D,double ax,double ay,double bx,double by,double dx,double dy,double L,double &lo,double &hi)
{
    lo=1e300;
    hi=-1e300;
    for(int k=0;k<2;k++)
    {
        const double cx=k?bx:ax,vy=yc-(k?by:ay);
        if(std::fabs(vy)>D)continue;
        const double w=std::sqrt(D*D-vy*vy);
        lo=std::min(lo,cx-w);
        hi=std::max(hi,cx+w);
    }
    if(L>0)
    {
        //(0 <= (x-ax)dx+(yc-ay)dy <= L^2, and |(yc-ay)dx-(x-ax)dy| <= D L)
        const double py=yc-ay,L2=L*L;
        double x0=-1e300,x1=1e300;
        if(dx!=0)
        {
            double u0=ax-py*dy/dx,u1=ax+(L2-py*dy)/dx;
            if(u0>u1)std::swap(u0,u1);
            x0=std::max(x0,u0);
            x1=std::min(x1,u1);
        }
        else if((py*dy<0)||(py*dy>L2))x1=-1e300;
        if(dy!=0)
        {
            double u0=ax+(py*dx-D*L)/dy,u1=ax+(py*dx+D*L)/dy;
            if(u0>u1)std::swap(u0,u1);
            x0=std::max(x0,u0);
            x1=std::min(x1,u1);
        }
        else if(std::fabs(py*dx)>D*L)x1=-1e300;
        if(x0<=x1)
        {
            lo=std::min(lo,x0);
            hi=std::max(hi,x1);
        }
    }
    return lo<=hi;
}

void TrackPainter::capsule(double ax,double ay,double bx,double by,double r)
{
    //(the pixels whose middles are within r+0.5 of the segment: their
    //coverage r+0.5 less that distance, to 1. Each row's run of them is
    //found exactly; within r-0.5 they're covered, filled without working
    //out a distance, and only the few at its ends are. One already covered
    //can't change, added to or the larger taken: passed over, which makes a
    //track that goes over itself again and again (a receiver standing
    //still, closer in) cheaper)
    const double E=r+0.5,E2=E*E;
    const double I=r-0.5;
    const int ya=std::max(0,(int)std::floor(std::min(ay,by)-E)),yb=std::min(mh-1,(int)std::ceil(std::max(ay,by)+E));
    const double dx=bx-ax,dy=by-ay,L2=dx*dx+dy*dy,L=std::sqrt(L2);
    const double inv=(L2>0)?1.0/L2:0;
    const uint16_t me=++seg,before=(uint16_t)(me-1);
    for(int y=ya;y<=yb;y++)
    {
        const double yc=y+0.5;
        double lo,hi;
        if(!row_span(yc,E,ax,ay,bx,by,dx,dy,L,lo,hi))continue;
        const int xl=std::max(0,(int)std::ceil(lo-0.5)),xr=std::min(mw-1,(int)std::floor(hi-0.5));
        if(xl>xr)continue;
        //(the part wholly covered)
        int il=xr+1,ir=xr;
        double li,hj;
        if((I>0)&&row_span(yc,I,ax,ay,bx,by,dx,dy,L,li,hj))
        {
            il=std::max(xl,(int)std::ceil(li-0.5));
            ir=std::min(xr,(int)std::floor(hj-0.5));
            if(il>ir)
            {
                il=xr+1;
                ir=xr;
            }
        }
        uint8_t *row=&cov[(size_t)y*mw];
        uint16_t *wrow=&who[(size_t)y*mw];
        const double py=yc-ay;
        auto edge=[&](int x)
        {
            if(row[x]==255)return;
            const double px=x+0.5-ax;
            double t=(px*dx+py*dy)*inv;
            t=(t<0)?0:((t>1)?1:t);
            const double ex=px-t*dx,ey=py-t*dy;
            const double d2=ex*ex+ey*ey;
            if(d2>=E2)return;
            int v=(int)((E-std::sqrt(d2))*255+0.5);
            if(v<=0)return;
            if(v>255)v=255;
            if(wrow[x]==before)row[x]=(uint8_t)std::max<int>(row[x],v);
            else row[x]=(uint8_t)std::min(255,row[x]+v);
            wrow[x]=me;
        };
        for(int x=xl;x<il;x++)edge(x);
        if(il<=ir)
        {
            std::memset(row+il,255,ir-il+1);
            std::fill(wrow+il,wrow+ir+1,me);
            for(int x=ir+1;x<=xr;x++)edge(x);
        }
        span0[y]=std::min(span0[y],xl);
        span1[y]=std::max(span1[y],xr+1);
    }
}

void TrackPainter::composite(QImage &img,QColor c) const
{
    const uint32_t col=0xff000000u|(c.rgb()&0xffffffu);
    const uint32_t A=c.alpha();
    for(int y=0;y<mh;y++)
    {
        if(span0[y]>=span1[y])continue;
        uint32_t *d=reinterpret_cast<uint32_t *>(img.scanLine(y));
        const uint8_t *m=&cov[(size_t)y*mw];
        for(int x=span0[y];x<span1[y];x++)
        {
            if(!m[x])continue;
            const uint32_t a=(A*m[x]+127)/255;
            d[x]=over(d[x],col,a);
        }
    }
}

void TrackPainter::dot_tables(double dpr)
{
    //(a dot's coverage depends only on where its middle is in its pixel: a
    //table for each quarter of a pixel each way, made once for the screen's
    //pixel ratio)
    if(dpr==dot_dpr)return;
    dot_dpr=dpr;
    const double r=dot_radius*dpr,hw=dot_pen_width*dpr/2;
    dot_k=(int)std::ceil(r+hw+1);
    const int n=2*dot_k+1;
    dot_a.assign((size_t)16*n*n*2,0);
    for(int ph=0;ph<16;ph++)
    {
        const double fx=((ph%4)+0.5)/4,fy=((ph/4)+0.5)/4;
        for(int j=0;j<n;j++)for(int i=0;i<n;i++)
        {
            const double ddx=(i-dot_k)+0.5-fx,ddy=(j-dot_k)+0.5-fy;
            const double dist=std::sqrt(ddx*ddx+ddy*ddy);
            const double cf=std::clamp(r+0.5-dist,0.0,1.0);
            //(a line narrower than a pixel covers no more than its width of one)
            const double cp=std::clamp(std::min(hw+0.5-std::fabs(dist-r),2*hw),0.0,1.0);
            uint8_t *e=&dot_a[(((size_t)ph*n+j)*n+i)*2];
            e[0]=(uint8_t)(dot_fill.alpha()*cf+0.5);
            e[1]=(uint8_t)(dot_pen.alpha()*cp+0.5);
        }
    }
}

void TrackPainter::dot(QImage &img,double x,double y) const
{
    //(as QPainter drew it: the disc filled, then its edge stroked over it)
    const int ix=(int)std::floor(x),iy=(int)std::floor(y);
    const int ph=std::min(3,(int)((x-ix)*4))+4*std::min(3,(int)((y-iy)*4));
    const int n=2*dot_k+1;
    const uint32_t fill=0xff000000u|(dot_fill.rgb()&0xffffffu),pen=0xff000000u|(dot_pen.rgb()&0xffffffu);
    for(int j=0;j<n;j++)
    {
        const int py=iy-dot_k+j;
        if((py<0)||(py>=img.height()))continue;
        uint32_t *d=reinterpret_cast<uint32_t *>(img.scanLine(py));
        const uint8_t *e=&dot_a[(((size_t)ph*n+j)*n)*2];
        for(int i=0;i<n;i++,e+=2)
        {
            const int px=ix-dot_k+i;
            if((px<0)||(px>=img.width()))continue;
            if(e[0])d[px]=over(d[px],fill,e[0]);
            if(e[1])d[px]=over(d[px],pen,e[1]);
        }
    }
}

TrackDrawn TrackPainter::draw(QImage &img,const Track &tr,const TrackView &v,int budget,Colour colour)
{
    TrackDrawn r;
    verts.clear();
    dot_at.clear();
    const int n=tr.size();
    if((n==0)||img.isNull())return r;
    const double dpr=img.devicePixelRatio();
    const double L=-margin,T=-margin,R=v.w+margin,B=v.h+margin;
    const double s=v.scale,ox=v.w/2.0,oy=v.h/2.0;
    //(the dots: none within dot_gap of another, a dot's width, so they never
    //overlap: each fix has its dot once they're that far apart, and a dense
    //track's a string of them, not a band. Cells dot_gap across, each
    //holding one, and a few pixels past each side for those half on)
    static constexpr int dm=4;
    if(v.dots)
    {
        const int w=(int)std::ceil((v.w+2*dm)/dot_gap)+1,h=(int)std::ceil((v.h+2*dm)/dot_gap)+1;
        if((w!=cw)||(h!=ch))
        {
            cw=w;
            ch=h;
            cells.assign((size_t)cw*ch,0);
            cell_at.assign((size_t)cw*ch,{0.0f,0.0f});
            stamp=0;
        }
        if(++stamp==0)
        {
            std::fill(cells.begin(),cells.end(),0);
            stamp=1;
        }
    }
    //the fixes from the newest back
    bool have=false;
    double lx=0,ly=0;
    int lmode=0;
    double used=0;
    int oldest=n;
    bool stop=false;
    auto visit=[&](int i,double wx,double wy,int m,bool dot_ok)
    {
        const double x=(wx-v.cx)*s+ox,y=(wy-v.cy)*s+oy;
        oldest=i;
        if(!have||(m!=lmode)||((std::fabs(x-lx)+std::fabs(y-ly))>=1.5))
        {
            if(have)
            {
                //(the segment from the last one, newer: on the screen, it's drawn)
                double ax=lx,ay=ly,bx=x,by=y;
                if(clip(ax,ay,bx,by,L,T,R,B))
                {
                    used+=std::max(1.0,std::hypot(bx-ax,by-ay)/long_segment);
                    r.segments++;
                }
            }
            verts.push_back({x,y,m});
            have=true;
            lx=x;
            ly=y;
            lmode=m;
        }
        if(v.dots&&dot_ok&&(x>=-dm)&&(y>=-dm)&&(x<v.w+dm)&&(y<v.h+dm))
        {
            const int gx=(int)((x+dm)/dot_gap),gy=(int)((y+dm)/dot_gap);
            bool clear=(cells[(size_t)gy*cw+gx]!=stamp);
            for(int j=std::max(0,gy-1);clear&&(j<=std::min(ch-1,gy+1));j++)
                for(int i=std::max(0,gx-1);clear&&(i<=std::min(cw-1,gx+1));i++)
                {
                    const size_t c=(size_t)j*cw+i;
                    if(cells[c]!=stamp)continue;
                    const double ex=cell_at[c].first-x,ey=cell_at[c].second-y;
                    clear=(ex*ex+ey*ey>=dot_gap*dot_gap);
                }
            if(clear)
            {
                const size_t c=(size_t)gy*cw+gx;
                cells[c]=stamp;
                cell_at[c]={(float)x,(float)y};
                dot_at.push_back({x,y});
                used+=1;
            }
        }
        if(used>=budget)stop=true;
    };
    //(a run off the screen, or all within a pixel and a half, is passed over:
    //its newest and oldest visited, so the lines to the runs either side are
    //drawn; its own, in its box, are off the screen or within a pixel. A big
    //run that isn't, its small runs; a small one that isn't, its fixes)
    auto passed=[&](const Track::Chunk &c)
    {
        const double x0=(c.x0-v.cx)*s+ox,x1=(c.x1-v.cx)*s+ox,y0=(c.y0-v.cy)*s+oy,y1=(c.y1-v.cy)*s+oy;
        const bool off=(x1<L)||(x0>R)||(y1<T)||(y0>B);
        const bool tiny=!c.mixed&&((x1-x0)+(y1-y0)<1.5);
        if(!off&&!tiny)return false;
        visit(c.last,tr.wx(c.last),tr.wy(c.last),tr.mode(c.last),!off);
        if(!stop&&(c.first!=c.last))visit(c.first,tr.wx(c.first),tr.wy(c.first),tr.mode(c.first),false);
        return true;
    };
    for(int K=tr.chunks(1)-1;(K>=0)&&!stop;K--)
    {
        const Track::Chunk C=tr.chunk_at(K,1);
        if(passed(C))continue;
        for(int k=tr.chunk_of(C.last,0);(k>=tr.chunk_of(C.first,0))&&!stop;k--)
        {
            const Track::Chunk c=tr.chunk_at(k,0);
            if(passed(c))continue;
            tr.each_back(c.first,c.last,[&](int i,double wx,double wy,int m)
            {
                visit(i,wx,wy,m,true);
                return !stop;
            });
        }
    }
    r.points=(int)std::ceil(used);
    r.oldest=oldest;
    r.fixes=n-oldest;
    r.cut=stop&&(oldest>0);
    r.dots=(int)dot_at.size();
    //the line: its halo, then each run of a colour, the oldest first (the
    //newest on top), as QPainter drew them
    mask_size(img.width(),img.height());
    if(verts.size()>=2)
    {
        auto segments=[&](double rad,size_t from,size_t to)
        {
            //(verts[j-1], newer, to verts[j], for j in (from, to])
            for(size_t j=from+1;j<=to;j++)
            {
                double ax=verts[j-1].x,ay=verts[j-1].y,bx=verts[j].x,by=verts[j].y;
                if(!clip(ax,ay,bx,by,L,T,R,B))continue;
                capsule(ax*dpr,ay*dpr,bx*dpr,by*dpr,rad*dpr);
            }
        };
        mask_clear();
        segments(halo_width/2,0,verts.size()-1);
        composite(img,halo_colour);
        //(a segment's colour is its newer end's mode's)
        size_t j=verts.size()-1;
        while(j>0)
        {
            const QRgb run=colour(verts[j-1].mode).rgb();
            size_t i=j;
            while((i>0)&&(colour(verts[i-1].mode).rgb()==run))i--;
            //(segments (i, j]: verts[i..j], i the newest)
            mask_clear();
            segments(line_width/2,i,j);
            composite(img,colour(verts[j-1].mode));
            j=i;
        }
        mask_clear();
    }
    //the dots, the oldest first
    if(!dot_at.empty())dot_tables(dpr);
    for(size_t k=dot_at.size();k-->0;)dot(img,dot_at[k].first*dpr,dot_at[k].second*dpr);
    return r;
}
