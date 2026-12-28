#include "look.h"

#include <QApplication>
#include <QEvent>
#include <QPainter>
#include <QPaintEvent>
#include <QtMath>

namespace look {

QColor cn0_colour(double cn0)
{
    if(!(cn0==cn0))return QColor(150,150,150);
    if(cn0<20)return QColor(229,57,53);
    if(cn0<25)return QColor(251,140,0);
    if(cn0<30)return QColor(253,216,53);
    if(cn0<40)return QColor(156,204,101);
    return QColor(67,160,71);
}

QColor system_colour(QChar sys)
{
    switch(sys.toLatin1())
    {
    case 'G':return QColor(30,136,229);
    case 'E':return QColor(142,36,170);
    case 'C':return QColor(229,57,53);
    case 'J':return QColor(0,137,123);
    case 'S':return QColor(109,76,65);
    default:return QColor(120,120,120);
    }
}

QString system_name(QChar sys)
{
    switch(sys.toLatin1())
    {
    case 'G':return "GPS";
    case 'E':return "Galileo";
    case 'C':return "BeiDou";
    case 'J':return "QZSS";
    case 'S':return "SBAS";
    default:return "?";
    }
}

static QPainterPath polygon(int n,double r,double start_deg)
{
    QPainterPath p;
    for(int k=0;k<n;k++)
    {
        const double a=qDegreesToRadians(start_deg+360.0*k/n);
        const QPointF q(r*std::cos(a),r*std::sin(a));
        if(k==0)p.moveTo(q);
        else p.lineTo(q);
    }
    p.closeSubpath();
    return p;
}

QPainterPath system_marker(QChar sys,double r)
{
    switch(sys.toLatin1())
    {
    case 'E':return polygon(3,r*1.2,-90);
    case 'C':return polygon(5,r*1.1,-90);
    case 'J':
    {
        QPainterPath p;
        p.addRect(QRectF(-r*0.9,-r*0.9,r*1.8,r*1.8));
        return p;
    }
    case 'S':
    {
        QPainterPath p;
        for(int k=0;k<10;k++)
        {
            const double a=qDegreesToRadians(-90+36.0*k);
            const double rr=(k&1)?r*0.5:r*1.2;
            const QPointF q(rr*std::cos(a),rr*std::sin(a));
            if(k==0)p.moveTo(q);
            else p.lineTo(q);
        }
        p.closeSubpath();
        return p;
    }
    default:
    {
        QPainterPath p;
        p.addEllipse(QPointF(0,0),r,r);
        return p;
    }
    }
}

QColor mode_colour(int mode)
{
    switch(mode)
    {
    case 4:return QColor(46,125,50);  //fixed
    case 5:return QColor(245,124,0);  //float
    case 2:return QColor(123,31,162); //code only
    case 6:return QColor(84,110,122); //a point dropped on the map
    case 7:return QColor(0,137,123);  //a PPP result (survey points)
    case 8:return QColor(57,73,171);  //a design point, typed (survey points)
    case 9:return QColor(173,20,87);  //a copy of a LINZ mark (the marks' magenta)
    case 10:return QColor(109,76,65); //the RTK base (on the map, and saved as a survey point)
    default:return QColor(229,57,53); //the fix (the track's colour)
    }
}

QIcon icon(const QString &name)
{
    QIcon i;
    for(const char *sz:{"16x16","22x22","32x32","48x48"})i.addFile(QString(":/icons/%1/%2.png").arg(sz,name));
    return i;
}

QIcon app_icon()
{
    QIcon i;
    for(int n:{16,24,32,48,64,256})i.addFile(QString(":/icons/app/jgnss_%1.png").arg(n));
    return i;
}

QColor alternate_shade(const QPalette &p,QPalette::ColorGroup g)
{
    const QColor b=p.color(g,QPalette::Base).toRgb(),t=p.color(g,QPalette::Text).toRgb();
    const double f=0.06;
    return QColor::fromRgbF(b.redF()+(t.redF()-b.redF())*f,b.greenF()+(t.greenF()-b.greenF())*f,
                            b.blueF()+(t.blueF()-b.blueF())*f);
}

namespace {

void shade_rows(QAbstractItemView *v)
{
    //(from the application's palette for the list, not its own, whose
    //AlternateBase is this one's)
    const QPalette app=QApplication::palette(v);
    QPalette p=v->palette();
    for(QPalette::ColorGroup g:{QPalette::Active,QPalette::Inactive,QPalette::Disabled})
        p.setColor(g,QPalette::AlternateBase,alternate_shade(app,g));
    v->setPalette(p);
}

//(the theme changed: the shade again from its colours)
class AlternateRows:public QObject
{
public:
    using QObject::QObject;
    bool eventFilter(QObject *o,QEvent *e) override
    {
        if(e->type()==QEvent::ApplicationPaletteChange)
            if(QAbstractItemView *v=qobject_cast<QAbstractItemView*>(o))shade_rows(v);
        return false;
    }
};

}

void alternate_rows(QAbstractItemView *v)
{
    if(!v)return;
    v->setAlternatingRowColors(true);
    shade_rows(v);
    v->installEventFilter(new AlternateRows(v));
}

void set_text(QLabel *l,const QString &t,bool force)
{
    if(l->text()==t)return;
    if(l->hasSelectedText()&&!force)return;
    l->setText(t);
}

//------------------------------------------------------------------ SteadyBar

SteadyBar::SteadyBar(QWidget *parent):QWidget(parent)
{
    setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Fixed);
}

void SteadyBar::setRange(int minimum,int maximum)
{
    if(maximum<minimum)maximum=minimum;
    if((minimum==lo)&&(maximum==hi))return;
    lo=minimum;
    hi=maximum;
    update();
}

void SteadyBar::setValue(int value)
{
    if(value==val)return;
    val=value;
    update();
}

void SteadyBar::setFormat(const QString &t)
{
    if(t==text)return;
    text=t;
    update();
}

void SteadyBar::setTextVisible(bool visible)
{
    if(visible==text_visible)return;
    text_visible=visible;
    update();
}

QColor SteadyBar::fill_colour(const QPalette &pal)
{
    //(a dark theme's text is light: a darker green under it (5.3:1 with
    //Breeze Dark's, and 2.7:1 against its track), a light theme's dark: a
    //lighter one (6.4:1; 2.3:1 against the track))
    const bool dark=pal.color(QPalette::Window).lightness()<128;
    return dark?QColor(40,112,44):QColor(102,187,106);
}

QSize SteadyBar::sizeHint() const
{
    return QSize(120,fontMetrics().height()+4);
}

QSize SteadyBar::minimumSizeHint() const
{
    return QSize(16,6);
}

void SteadyBar::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QPalette &pal=palette();
    const QRectF r=QRectF(rect()).adjusted(0.5,0.5,-0.5,-0.5);
    const double rad=qMin(3.0,r.height()/2.0);
    //the track: the palette's base, its edge the palette's mid
    p.setPen(QPen(pal.color(QPalette::Mid),1.0));
    p.setBrush(pal.color(QPalette::Base));
    p.drawRoundedRect(r,rad,rad);
    const QColor fill=fill_colour(pal);
    const QRectF in=r.adjusted(1,1,-1,-1);
    if(busy())
    {
        //(busy, how far along not known: stripes across the track, still)
        p.save();
        QPainterPath clip;
        clip.addRoundedRect(in,rad,rad);
        p.setClipPath(clip);
        QColor s=fill;
        s.setAlpha(140);
        p.setPen(QPen(s,3.0));
        for(double x=in.left()-in.height();x<in.right()+in.height();x+=8.0)
            p.drawLine(QPointF(x,in.bottom()),QPointF(x+in.height(),in.top()));
        p.restore();
    }
    else if(hi>lo)
    {
        const double f=qBound(0.0,(double)(val-lo)/(double)(hi-lo),1.0);
        if(f>0)
        {
            QRectF fr=in;
            fr.setWidth(in.width()*f);
            const double fr_rad=qMin(rad,fr.width()/2.0);
            p.setPen(Qt::NoPen);
            p.setBrush(fill);
            p.drawRoundedRect(fr,fr_rad,fr_rad);
        }
    }
    if(text_visible&&!text.isEmpty())
    {
        p.setPen(pal.color(QPalette::Text));
        p.drawText(rect(),Qt::AlignCenter,text);
    }
}

}
