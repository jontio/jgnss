#ifndef GNSS_GUI_LOOK_H
#define GNSS_GUI_LOOK_H

//The colours, shapes and icons the whole GUI uses, so a satellite looks the
//same everywhere.

#include <QAbstractItemView>
#include <QColor>
#include <QIcon>
#include <QLabel>
#include <QPainterPath>
#include <QString>
#include <QWidget>

namespace look {

//C/N0 (dB-Hz) as a colour: red under 20, orange, yellow, light green, green
//from 40 (the receiver tracks down to about 20)
QColor cn0_colour(double cn0);
//the system's own colour (labels, legends): GPS blue, Galileo purple, BeiDou
//red, QZSS teal
QColor system_colour(QChar sys);
QString system_name(QChar sys);
//its marker on the sky plot, centred on 0,0 with radius r: GPS a circle,
//Galileo a triangle, BeiDou a pentagon, QZSS a square, SBAS a star
QPainterPath system_marker(QChar sys,double r);
//a position's mode as a colour (the map's track, the RTK and Points tabs):
//4 RTK fixed green, 5 float orange, 2 code only purple, 6 a point dropped on
//the map blue grey, else (the receiver's own fix) red
QColor mode_colour(int mode);
//an Oxygen icon from the resources (16, 22, 32 and 48 pixels)
QIcon icon(const QString &name);
//the program's own icon (icons/app): its window's and the taskbar's
QIcon app_icon();
//a label's text, for labels that are updated as the receiver goes and can
//be selected: set only when it's changed, and not while some of it is
//selected (unless force). Setting it lost the selection, and laid the
//panel out again each time: on the Map tab's side panel, text being
//selected vanished every few seconds and the panel flickered
void set_text(QLabel *l,const QString &t,bool force=false);
//a list's rows told apart by a slight shade on every other one (the user, 10
//Dec 2026, of the PPP Days list: "can you make it so rows have a slight
//different shade to make it more clear what row is what?"): alternating
//rows, their shade the list's base 6% of the way to its text colour, so it
//shows in every style, light or dark (a style's own can be barely there),
//and again when the theme changes. The selection's colours are the theme's
void alternate_rows(QAbstractItemView *v);
//(that shade, for a palette)
QColor alternate_shade(const QPalette &p,QPalette::ColorGroup g=QPalette::Active);

//a progress bar painted plainly, so it stays still: the native Windows one
//sweeps a glow across itself over and over (the user, 07n: "the green bars
//shimmer"), and its busy one runs to and fro. QProgressBar's calls: the
//value's part of the range filled green, the text (setFormat) centred when
//shown; busy (a range of 0 to 0, as QProgressBar has it) the track striped,
//still. Its colours from the palette, so a light theme and a dark one both
//read: a lighter green under dark text, a darker one under light text
class SteadyBar:public QWidget
{
public:
    explicit SteadyBar(QWidget *parent=nullptr);
    void setRange(int minimum,int maximum);
    void setValue(int value);
    int value() const {return val;}
    void setFormat(const QString &text);
    void setTextVisible(bool visible);
    bool busy() const {return (lo==0)&&(hi==0);}
    static QColor fill_colour(const QPalette &pal);
    QSize sizeHint() const override;
    QSize minimumSizeHint() const override;
protected:
    void paintEvent(QPaintEvent *) override;
private:
    int lo=0,hi=100,val=0;
    QString text;
    bool text_visible=false;
};

}

#endif
