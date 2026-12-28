//gnss_gui_widget_tests (ctest, offscreen): the PPP tab's painted widgets.
//look::SteadyBar stays still (the native Windows bar swept a glow over
//every bar, the user, 07n: "the green bars shimmer"): pictures of it, full
//and busy, the same a moment apart; its fill where its value says; its
//text readable on its green in a light theme and a dark one. PppPlot: a
//reference 4 cm from a 2 mm solution is drawn in the plot, its marker where
//it is, not only an arrow at the edge; one 3 m off is that arrow.

#include "look.h"
#include "pppjob.h"
#include "pppplot.h"
#include "pppplotgeom.h"
#include "unitscan.h"

#include <QApplication>
#include <QElapsedTimer>
#include <QFile>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QImage>
#include <QLabel>
#include <QPalette>
#include <QProgressBar>
#include <QStyle>
#include <QThread>

#include <cmath>
#include <cstdio>

static int failures=0;

#define CHECK(c) do{\
    if(!(c)){std::fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#c);++failures;}\
}while(0)

//(the events of MS milliseconds: an animation's timers run meanwhile)
static void wait_ms(int ms)
{
    QElapsedTimer t;
    t.start();
    while(t.elapsed()<ms)
    {
        QApplication::processEvents(QEventLoop::AllEvents,20);
        QThread::msleep(5);
    }
}

static QImage picture(QWidget *w)
{
    return w->grab().toImage().convertToFormat(QImage::Format_ARGB32);
}

//(WCAG's relative luminance and contrast ratio)
static double luminance(const QColor &c)
{
    auto lin=[](double v){v/=255.0;return (v<=0.03928)?v/12.92:std::pow((v+0.055)/1.055,2.4);};
    return 0.2126*lin(c.red())+0.7152*lin(c.green())+0.0722*lin(c.blue());
}
static double contrast(const QColor &a,const QColor &b)
{
    const double la=luminance(a),lb=luminance(b);
    return (std::max(la,lb)+0.05)/(std::min(la,lb)+0.05);
}

static bool near_colour(QRgb p,const QColor &c,int tol)
{
    return (std::abs(qRed(p)-c.red())<=tol)&&(std::abs(qGreen(p)-c.green())<=tol)&&(std::abs(qBlue(p)-c.blue())<=tol);
}

static void test_steady_bar()
{
    //(full, as a finished step's, and busy: the same a moment apart)
    look::SteadyBar full,busy,part;
    for(look::SteadyBar *b:{&full,&busy,&part})
    {
        b->resize(120,14);
        b->show();
    }
    full.setRange(0,100);
    full.setValue(100);
    busy.setRange(0,0);
    part.setRange(0,100);
    part.setValue(30);
    wait_ms(100);
    const QImage f0=picture(&full),b0=picture(&busy);
    wait_ms(900);
    CHECK(picture(&full)==f0);
    CHECK(picture(&busy)==b0);
    CHECK(busy.busy()&&!full.busy());
    //(the native bar beside it, for the record: its busy one under this
    //style a moment apart (offscreen has no Windows glow to show))
    {
        QProgressBar native;
        native.resize(120,14);
        native.setRange(0,0);
        native.show();
        wait_ms(100);
        const QImage n0=picture(&native);
        wait_ms(900);
        std::printf("  a native busy QProgressBar (style %s) %s a moment apart; SteadyBar's the same\n",
                    qPrintable(QApplication::style()->name()),(picture(&native)==n0)?"is the same":"moved");
    }
    //(30%: green to 30% of the way, the track after it)
    const QImage p=picture(&part);
    const QColor fill=look::SteadyBar::fill_colour(part.palette());
    const int y=p.height()/2;
    CHECK(near_colour(p.pixel((int)(0.15*p.width()),y),fill,8));
    CHECK(!near_colour(p.pixel((int)(0.70*p.width()),y),fill,40));
    CHECK(near_colour(p.pixel((int)(0.70*p.width()),y),part.palette().color(QPalette::Base),8));
    //(readable text on the green: a light theme's dark text on a lighter
    //green, a dark theme's light text on a darker one, 4.5:1 at least)
    QPalette light,dark;
    light.setColor(QPalette::Window,QColor(239,240,241));
    light.setColor(QPalette::Text,QColor(35,38,41));
    light.setColor(QPalette::Base,QColor(252,252,252));
    dark.setColor(QPalette::Window,QColor(49,54,59));
    dark.setColor(QPalette::Text,QColor(239,240,241));
    dark.setColor(QPalette::Base,QColor(27,30,32));
    const QColor fl=look::SteadyBar::fill_colour(light),fd=look::SteadyBar::fill_colour(dark);
    CHECK(fl!=fd);
    CHECK(contrast(fl,light.color(QPalette::Text))>=4.5);
    CHECK(contrast(fd,dark.color(QPalette::Text))>=4.5);
    //(and on the track beside it)
    CHECK(contrast(light.color(QPalette::Base),light.color(QPalette::Text))>=4.5);
    CHECK(contrast(dark.color(QPalette::Base),dark.color(QPalette::Text))>=4.5);
    //(the bar itself shows against the track in both)
    CHECK(contrast(fl,light.color(QPalette::Base))>=1.8);
    CHECK(contrast(fd,dark.color(QPalette::Base))>=1.8);
    std::printf("  fill/text contrast: light %.1f:1, dark %.1f:1\n",
                contrast(fl,light.color(QPalette::Text)),contrast(fd,dark.color(QPalette::Text)));
}

static void test_plot()
{
    //(a 2 mm solution, and the reference 4 cm away: the comparison's
    //offsets are the result's from the reference, the plot puts the
    //reference at their opposite)
    pppjob::Result r;
    r.sigma_enu[0]=0.0021;
    r.sigma_enu[1]=0.0019;
    r.sigma_enu[2]=0.0062;
    const double res_e=0.0285,res_n=-0.0281;
    const double ref_e=-res_e,ref_n=-res_n;
    PppPlot plot;
    plot.resize(380,260);
    plot.set_result(r,30);
    plot.set_comparison(true,"Roof",res_e,res_n,"NZGD2000");
    plot.show();
    wait_ms(50);
    QImage img=picture(&plot);
    const pppplotgeom::Scale sc=pppplotgeom::plan_scale(r.sigma_enu[0],r.sigma_enu[1],ref_e,ref_n);
    const pppplotgeom::Frame fr=pppplotgeom::frame(img.width(),img.height(),sc.half);
    const double qx=fr.cx+ref_e*fr.scale,qy=fr.cy-ref_n*fr.scale;
    //(its red disc (5.5 px, a white rim), off its white cross: two pixels
    //from its centre each way)
    const QColor red(211,47,47);
    CHECK(near_colour(img.pixel((int)std::lround(qx+2),(int)std::lround(qy+2)),red,30));
    CHECK(near_colour(img.pixel((int)std::lround(qx-2),(int)std::lround(qy-2)),red,30));
    //(well inside the plot square, not at its edge)
    const double half_px=sc.half*fr.scale;
    CHECK(std::fabs(qx-fr.cx)<0.85*half_px);
    CHECK(std::fabs(qy-fr.cy)<0.85*half_px);
    //(the same reference 3 m away: beyond reach, so the ellipse's scale,
    //and the red arrow at the square's edge)
    plot.set_comparison(true,"Roof",2.4,-1.8,"NZGD2000");
    wait_ms(50);
    img=picture(&plot);
    const pppplotgeom::Scale s2=pppplotgeom::plan_scale(r.sigma_enu[0],r.sigma_enu[1],-2.4,1.8);
    CHECK(std::fabs(s2.half-pppplotgeom::plan_scale(r.sigma_enu[0],r.sigma_enu[1]).half)<1e-12);
    const pppplotgeom::Frame f2=pppplotgeom::frame(img.width(),img.height(),s2.half);
    //(the edge point in its direction: up-left, the arrow's head there)
    const double m=std::max(2.4,1.8);
    const double hx=f2.cx+(-2.4/m*s2.half)*f2.scale,hy=f2.cy-(1.8/m*s2.half)*f2.scale;
    int red_near=0;
    for(int dy=-12;dy<=12;dy++)
        for(int dx=-12;dx<=12;dx++)
        {
            const int x=(int)std::lround(hx)+dx,y=(int)std::lround(hy)+dy;
            if((x>=0)&&(y>=0)&&(x<img.width())&&(y<img.height())&&near_colour(img.pixel(x,y),red,40))red_near++;
        }
    CHECK(red_near>=10);
}

//(the labels apart, 10 Dec 2026: the user's screenshot had the reference
//"L1/L5 ours RTK  2.3 cm" (2.3 cm north-east of the solution on a 10 cm
//plot) written over the solution's datum, NZGD2000. At the plot's sizes in
//the tab, small and large, and with the reference in each direction: the
//two labels don't meet, neither covers the other's marker, both inside;
//a reference with room keeps the labels where they always were, above right)
static void test_plot_labels()
{
    pppjob::Result r;
    r.sigma_enu[0]=0.0115;
    r.sigma_enu[1]=0.0041;
    r.sigma_enu[2]=0.0302;
    PppPlot plot;
    plot.set_result(r,30);
    plot.show();
    int checked=0,moved=0;
    const QSize sizes[]={{316,242},{380,260},{508,530},{258,280}};
    const double dirs[][2]={{1,1},{1,0},{0,1},{-1,1},{-1,0},{-1,-1},{0,-1},{1,-1}};
    for(const QSize &sz:sizes)
        for(const auto &d:dirs)
        {
            plot.resize(sz);
            //(the comparison's offsets are the result from the reference: the
            //reference 2.3 cm off in the direction D)
            const double k=0.023/std::hypot(d[0],d[1]);
            plot.set_comparison(true,"L1/L5 ours RTK",-k*d[0],-k*d[1],"NZGD2000");
            wait_ms(20);
            const QImage img=picture(&plot);
            const QRectF s=plot.solution_label_rect(),q=plot.reference_label_rect();
            const QRectF all(0,0,img.width(),img.height());
            CHECK(!s.isEmpty()&&!q.isEmpty());
            const bool apart=!s.intersects(q);
            CHECK(apart);
            CHECK(all.contains(s)&&all.contains(q));
            if(!apart)std::fprintf(stderr,"  labels meet at %dx%d, reference to (%g, %g)\n",sz.width(),sz.height(),d[0],d[1]);
            //(the solution's label above right, unless the reference's would meet it)
            if(s.left()<plot.width()/2.0||s.top()>plot.height()/2.0)moved++;
            checked++;
        }
    //(4 cm off with the ellipse small, as before: the labels where they were)
    plot.resize(380,260);
    pppjob::Result small;
    small.sigma_enu[0]=0.0021;
    small.sigma_enu[1]=0.0019;
    plot.set_result(small,30);
    plot.set_comparison(true,"Roof",0.0285,-0.0281,"NZGD2000");
    wait_ms(20);
    picture(&plot);
    const QRectF s=plot.solution_label_rect(),q=plot.reference_label_rect();
    CHECK(!s.intersects(q));
    CHECK((s.left()>plot.width()/2.0)&&(s.bottom()<plot.height()/2.0));
    std::printf("the plot's labels: apart in %d placements (the solution's moved in %d)\n",checked,moved);
}

//(with GNSS_GUI_TEST_SHOTS=DIR, a picture of the bars as the PPP tab has
//them, in a light palette and a dark one: DIR/steady_bars.png)
static void save_bar_samples(const QString &dir)
{
    QWidget sheet;
    QHBoxLayout *h=new QHBoxLayout(&sheet);
    for(int dark=0;dark<2;dark++)
    {
        QWidget *side=new QWidget(&sheet);
        side->setAutoFillBackground(true);
        QPalette pal=side->palette();
        pal.setColor(QPalette::Window,dark?QColor(49,54,59):QColor(239,240,241));
        pal.setColor(QPalette::WindowText,dark?QColor(239,240,241):QColor(35,38,41));
        pal.setColor(QPalette::Text,dark?QColor(239,240,241):QColor(35,38,41));
        pal.setColor(QPalette::Base,dark?QColor(27,30,32):QColor(252,252,252));
        pal.setColor(QPalette::Mid,dark?QColor(76,82,88):QColor(160,164,168));
        side->setPalette(pal);
        QGridLayout *g=new QGridLayout(side);
        g->addWidget(new QLabel(dark?"Dark":"Light",side),0,0,1,2);
        auto row=[&](const QString &what,int r,int lo,int hi,int v,const QString &text,int w,int ht)
        {
            g->addWidget(new QLabel(what,side),r,0);
            look::SteadyBar *b=new look::SteadyBar(side);
            b->setRange(lo,hi);
            b->setValue(v);
            if(!text.isEmpty())
            {
                b->setFormat(text);
                b->setTextVisible(true);
            }
            if(w>0)b->setFixedWidth(w);
            b->setFixedHeight(ht);
            g->addWidget(b,r,1);
        };
        row("Step done",1,0,100,100,QString(),68,8);
        row("Downloading, 30%",2,0,100,30,QString(),68,8);
        row("Busy",3,0,0,0,QString(),68,8);
        row("GPS satellites",4,0,14,11,"11",0,15);
        row("QZSS satellites",5,0,14,2,"2",0,15);
        h->addWidget(side);
    }
    sheet.resize(560,170);
    sheet.show();
    wait_ms(50);
    sheet.grab().save(dir+"/steady_bars.png");
}

//(the user, 10 Dec 2026: "0.4cm should be in mm. cm units should be avoided
//as its not a standard unit". Every string literal of the GUI's sources
//(what's shown, painted or not: the PPP plot's axes and scale bar, the
//map's scale bar, Navigate's rings, tooltips, notes, the help) and the
//GUI's README: no cm, no dm, no centimetres or decimetres (unitscan.h);
//the scanner sees one when there is one)
static void test_no_cm()
{
    CHECK(!unitscan::breaks("PPP 3 days to 9 Dec 2026 UTC  0.4 cm").isEmpty());
    CHECK(!unitscan::breaks("N up  E right  (cm)").isEmpty());
    CHECK(!unitscan::breaks("5cm").isEmpty()&&!unitscan::breaks("RTK float (dm)").isEmpty());
    CHECK(!unitscan::breaks("RTK gives centimetres").isEmpty()&&!unitscan::breaks("float, decimetres").isEmpty());
    CHECK(unitscan::breaks("PPP 3 days to 9 Dec 2026 UTC  4 mm").isEmpty());
    CHECK(unitscan::breaks("cmd=\"$1\"; the cmake build, 12 mm, 0.5 m").isEmpty());
    int n=0;
    const QStringList bad=unitscan::check_sources(GNSS_GUI_SRC_DIR,&n);
    for(const QString &b:bad)std::fprintf(stderr,"  a cm unit in the sources: %s\n",qPrintable(b));
    std::printf("no cm: %d string literals read in %s, %d with a cm unit\n",n,GNSS_GUI_SRC_DIR,(int)bad.size());
    CHECK(bad.isEmpty()&&(n>3000));
    QFile readme(QString(GNSS_GUI_SRC_DIR)+"/../README.md");
    CHECK(readme.open(QIODevice::ReadOnly));
    const QStringList lines=QString::fromUtf8(readme.readAll()).split('\n');
    int k=0;
    for(int i=0;i<lines.size();i++)
    {
        const QString why=unitscan::breaks(lines[i]);
        if(why.isEmpty())continue;
        std::fprintf(stderr,"  a cm unit in README.md:%d: %s\n",i+1,qPrintable(why));
        k++;
    }
    CHECK((k==0)&&(lines.size()>100));
}

int main(int argc,char *argv[])
{
    if(qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM"))qputenv("QT_QPA_PLATFORM","offscreen");
    QApplication app(argc,argv);
    test_steady_bar();
    test_plot();
    test_plot_labels();
    test_no_cm();
    const QString shots=qEnvironmentVariable("GNSS_GUI_TEST_SHOTS");
    if(!shots.isEmpty())save_bar_samples(shots);
    if(failures)
    {
        std::fprintf(stderr,"gnss_gui_widget_tests: %d check(s) FAILED\n",failures);
        return 1;
    }
    std::printf("gnss_gui_widget_tests: all checks passed\n");
    return 0;
}
