#include "typepointdialog.h"
#include "heights.h"
#include "look.h"
#include "mapdatum.h"
#include "points.h"

#include <QComboBox>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QRadioButton>
#include <QRegularExpression>
#include <QSettings>
#include <QVBoxLayout>

#include <cmath>

TypePointDialog::TypePointDialog(SurveyPoints *p,int r,QWidget *parent):QDialog(parent),points(p),row(r)
{
    const bool again=(row>=0)&&(row<points->list().size())&&points->list().at(row).by_hand();
    if(!again)row=-1;
    const SurveyPoint was=again?points->list().at(row):SurveyPoint();
    setWindowTitle(again?"Type "+was.name+"'s position":"Type a point");
    setWindowIcon(look::icon("flag-blue"));
    QVBoxLayout *l=new QVBoxLayout(this);
    QFormLayout *f=new QFormLayout();
    name=new QLineEdit(again?was.name:points->next_name(),this);
    f->addRow("Name:",name);
    //what it is
    design=new QRadioButton("Design point: exact (a peg from a plan, a mark's published coordinates), to stake out",this);
    rough=new QRadioButton("A place on the map: rough, as one dropped on it",this);
    (again&&was.dropped()?rough:design)->setChecked(true);
    QVBoxLayout *kl=new QVBoxLayout();
    kl->addWidget(design);
    kl->addWidget(rough);
    f->addRow("Kind:",kl);
    //where
    coords=new QComboBox(this);
    coords->addItem("NZGD2000: latitude, longitude (degrees)","nzgd2000");
    coords->addItem("NZTM2000: northing, easting (m)","nztm2000");
    //(the map's named by the default it draws in now: until 8 Dec "The
    //map's" alone, which with WGS84 the default didn't say WGS84. Kept in
    //that datum and its epoch now (MapDatum::kept), as a point dropped on
    //the map is: until 9 Dec as the map's own numbers, which a later
    //default then put somewhere else)
    const MapDatum *md=MapDatum::shared();
    coords->addItem(QString("The map's, in %1: latitude, longitude, as it shows them").arg(md->default_name()),"default");
    coords->setToolTip("The datum of the coordinates typed. LINZ's marks and plans are in NZGD2000 or its grid, "
        "NZTM2000.");
    const bool was_nz=(MapDatum::frame_of(was.datum)==MapDatum::Nzgd2000);
    const QString ck=again?(was_nz?QString("nzgd2000"):QString("default")):QSettings().value("points/type_coords","nzgd2000").toString();
    coords->setCurrentIndex(qMax(0,coords->findData(ck)));
    f->addRow("Coordinates:",coords);
    a=new QLineEdit(this);
    b=new QLineEdit(this);
    a_label=new QLabel(this);
    b_label=new QLabel(this);
    a->setToolTip("a latitude, longitude and height pasted here in one go are shared out among the boxes");
    f->addRow(a_label,a);
    f->addRow(b_label,b);
    //the height, and its system
    QHBoxLayout *hl=new QHBoxLayout();
    height=new QLineEdit(this);
    height->setPlaceholderText("none");
    height->setMaximumWidth(140);
    system=new QComboBox(this);
    system->addItem("NZVD2016 (NZGeoid2016): what LINZ publishes",(int)heights::Nzvd2016);
    system->addItem("ellipsoidal (GRS80, in the coordinates' datum)",(int)heights::Ellipsoidal);
    system->addItem("EGM96 (the receiver's geoid, approximate)",(int)heights::Egm96);
    system->setToolTip("The system the height is in. LINZ's heights are NZVD2016.");
    const int sys=QSettings().value("points/type_system",(int)heights::Nzvd2016).toInt();
    system->setCurrentIndex(qMax(0,system->findData(sys)));
    hl->addWidget(height);
    hl->addWidget(new QLabel("m",this));
    hl->addWidget(system,1);
    f->addRow("Height:",hl);
    heights_now=new QLabel(this);
    heights_now->setTextFormat(Qt::RichText);
    //(a line a height system, unwrapped: the dialog as wide as they need)
    heights_now->setWordWrap(false);
    f->addRow("",heights_now);
    note=new QLineEdit(again?was.note:QString(),this);
    note->setPlaceholderText("what it is (optional)");
    f->addRow("Note:",note);
    l->addLayout(f);
    warn=new QLabel(this);
    warn->setWordWrap(true);
    warn->setTextFormat(Qt::RichText);
    l->addWidget(warn);
    QDialogButtonBox *bb=new QDialogButtonBox(QDialogButtonBox::Ok|QDialogButtonBox::Cancel,this);
    bb->button(QDialogButtonBox::Ok)->setText(again?"Set it":"Add the point");
    connect(bb,&QDialogButtonBox::accepted,this,&TypePointDialog::accept_it);
    connect(bb,&QDialogButtonBox::rejected,this,&QDialog::reject);
    l->addWidget(bb);
    //(a point typed again: as it is, in NZGD2000, else where the map shows
    //it now (as measured where it can't))
    if(again)
    {
        const MapDatum::Placed s=was_nz?MapDatum::Placed():md->place(was,md->display());
        const bool shown=!was_nz&&s.in_datum;
        a->setText(QString::number(shown?s.lat:was.lat,'f',9));
        b->setText(QString::number(shown?s.lon:was.lon,'f',9));
        const heights::System ts=heights::from_key(was.height_typed);
        if(was.height_from=="typed")
        {
            if(ts==heights::Ellipsoidal)height->setText(QString::number((shown&&std::isfinite(s.h))?s.h:was.h,'f',3));
            else height->setText(QString::number(was.h_msl,'f',3));
            //(typed before 8 December: taken as EGM96, as it was)
            const heights::System s=(ts!=heights::None)?ts:heights::Egm96;
            system->setCurrentIndex(qMax(0,system->findData((int)s)));
        }
    }
    connect(coords,QOverload<int>::of(&QComboBox::currentIndexChanged),this,[this]
    {
        //(the boxes' meaning changed: what's in them converted)
        refresh();
    });
    connect(system,QOverload<int>::of(&QComboBox::currentIndexChanged),this,&TypePointDialog::refresh);
    for(QLineEdit *e:{a,b,height})connect(e,&QLineEdit::textEdited,this,&TypePointDialog::refresh);
    connect(a,&QLineEdit::textEdited,this,[this](const QString &t)
    {
        //(several numbers pasted at once: shared out)
        const QStringList v=t.split(QRegularExpression("[,;\\s]+"),Qt::SkipEmptyParts);
        if(v.size()<2)return;
        a->setText(v[0]);
        b->setText(v[1]);
        if(v.size()>=3)height->setText(v[2]);
        refresh();
    });
    for(QRadioButton *x:{design,rough})connect(x,&QRadioButton::toggled,this,&TypePointDialog::refresh);
    setMinimumWidth(640);
    refresh();
}

void TypePointDialog::fill(const QString &n,double lat,double lon,double h,int s,const QString &nt,const QString &coords_key)
{
    name->setText(n);
    coords->setCurrentIndex(qMax(0,coords->findData(coords_key)));
    a->setText(QString::number(lat,'f',9));
    b->setText(QString::number(lon,'f',9));
    height->setText(std::isfinite(h)?QString::number(h,'f',4):QString());
    system->setCurrentIndex(qMax(0,system->findData(s)));
    note->setText(nt);
    refresh();
}

bool TypePointDialog::place(double &lat,double &lon,QString &why) const
{
    bool ok1=false,ok2=false;
    const double x=a->text().trimmed().toDouble(&ok1),y=b->text().trimmed().toDouble(&ok2);
    if(!ok1||!ok2)
    {
        why=a->text().trimmed().isEmpty()?QString():QString("those aren't numbers");
        return false;
    }
    if(coords->currentData().toString()=="nztm2000")
    {
        //(NZTM2000's northings are about 4.7 to 6.3 million m, eastings 1 to 2.1 million)
        if((x<4.0e6)||(x>7.0e6)||(y<0.5e6)||(y>2.6e6))
        {
            why="that isn't an NZTM2000 northing and easting (e.g. 5427123.456, 1748765.432)";
            return false;
        }
        MapDatum::nztm_to_latlon(y,x,lat,lon);
        return true;
    }
    if((std::fabs(x)>90)||(std::fabs(y)>180))
    {
        why="that isn't a latitude and longitude in degrees (e.g. -41.2880, 174.7790)";
        return false;
    }
    lat=x;
    lon=y;
    return true;
}

void TypePointDialog::refresh()
{
    const bool grid=(coords->currentData().toString()=="nztm2000");
    a_label->setText(grid?"Northing (m):":"Latitude (°):");
    b_label->setText(grid?"Easting (m):":"Longitude (°):");
    a->setPlaceholderText(grid?"5427123.456":"-41.288800000");
    b->setPlaceholderText(grid?"1748765.432":"174.777000000");
    double lat=0,lon=0;
    QString why;
    const bool there=place(lat,lon,why);
    bool okh=false;
    const double hv=height->text().trimmed().toDouble(&okh);
    const heights::System s=(heights::System)system->currentData().toInt();
    QString t;
    if(there&&grid)t+=QString("NZGD2000 %1, %2<br>").arg(lat,0,'f',9).arg(lon,0,'f',9);
    QStringList w;
    if(!why.isEmpty())w<<why;
    if(there&&okh)
    {
        QString hwhy;
        const double h=heights::ellipsoidal_from(hv,s,lat,lon,&hwhy);
        double nz=0;
        const bool have_nz=heights::nzgeoid_n(lat,lon,nz);
        const double ne=heights::egm96_n(lat,lon);
        if(std::isfinite(h))
        {
            //(the height in each system, a line each: what's kept is the first)
            t+=QString("<table cellspacing='0' cellpadding='1'><tr><td><b>ellipsoidal</b>&nbsp;</td><td align='right'><b>%1 m</b></td><td></td></tr>").arg(h,0,'f',4);
            if(have_nz)t+=QString("<tr><td><b>NZVD2016</b>&nbsp;</td><td align='right'><b>%1 m</b></td><td>&nbsp;NZGeoid2016's N %2 m here</td></tr>").arg(h-nz,0,'f',4).arg(nz,0,'f',4);
            t+=QString("<tr><td>EGM96&nbsp;</td><td align='right'>%1 m</td><td>&nbsp;EGM96's N %2 m here (approximate)</td></tr></table>").arg(h-ne,0,'f',4).arg(ne,0,'f',4);
        }
        else
        {
            t+=QString("NZVD2016 %1 m: its ellipsoidal height is worked out once NZGeoid2016 is loaded").arg(hv,0,'f',3);
            w<<"<span style='color:#c62828'>"+hwhy.toHtmlEscaped()+"</span>";
        }
    }
    else if(there&&height->text().trimmed().isEmpty())
        t+=rough->isChecked()?QString("no height typed: the ground's there (the terrain tiles: rough)"):QString("no height: no cut or fill when staking it out");
    else if(!height->text().trimmed().isEmpty())w<<"the height isn't a number";
    look::set_text(heights_now,t);
    if(design->isChecked())w<<"<small>A design point is exact: Navigate stakes it out to the stake-out tolerance (Settings, Survey), "
                            "and it can't be dragged on the map.</small>";
    look::set_text(warn,w.join("<br>"));
}

void TypePointDialog::accept_it()
{
    double lat=0,lon=0;
    QString why;
    if(!place(lat,lon,why))
    {
        look::set_text(warn,"<span style='color:#c62828'>"+(why.isEmpty()?QString("type where it is"):why).toHtmlEscaped()+"</span>");
        return;
    }
    bool okh=false;
    const double hv=height->text().trimmed().toDouble(&okh);
    if(!okh&&!height->text().trimmed().isEmpty())
    {
        look::set_text(warn,"<span style='color:#c62828'>the height isn't a number</span>");
        return;
    }
    const int s=okh?system->currentData().toInt():(int)heights::None;
    //(NZGD2000's as typed; the map's kept in the default datum and its epoch
    //now, an ellipsoidal height typed carried into it with them)
    QString datum="NZGD2000",epoch;
    double hh=okh?hv:qQNaN();
    if(coords->currentData().toString()=="default")
    {
        const MapDatum::Kept k=MapDatum::shared()->kept(MapDatum::shared()->display(),lat,lon,
                                                         (s==(int)heights::Ellipsoidal)?hh:qQNaN());
        if(!k.ok)
        {
            look::set_text(warn,"<span style='color:#c62828'>"+k.why.toHtmlEscaped()+"</span>");
            return;
        }
        datum=k.datum;
        epoch=k.epoch;
        lat=k.lat;
        lon=k.lon;
        if((s==(int)heights::Ellipsoidal)&&std::isfinite(k.h))hh=k.h;
    }
    QSettings st;
    st.setValue("points/type_coords",coords->currentData().toString());
    st.setValue("points/type_system",system->currentData().toInt());
    if(row<0)
    {
        SurveyPoint p;
        p.name=name->text().trimmed();
        p.note=note->text().trimmed();
        p.lat=lat;
        p.lon=lon;
        p.datum=datum;
        p.epoch=epoch;
        p.mode=design->isChecked()?8:6;
        done_row=points->add_typed(p,hh,s);
    }
    else
    {
        const QString id=points->list().at(row).id;
        points->set_typed(row,lat,lon,datum,epoch,hh,s,design->isChecked(),name->text(),note->text());
        done_row=points->row_of(id);
    }
    accept();
}
