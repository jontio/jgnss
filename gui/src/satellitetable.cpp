#include "satellitetable.h"
#include "look.h"

#include <QHBoxLayout>
#include <QHeaderView>
#include <QPainter>
#include <QSettings>
#include <QSortFilterProxyModel>
#include <QVBoxLayout>
#include <cmath>

static const char *STATE[4]={"searching","pulling in","no time yet","tracking"};

//healthy for the signal this receiver tracks: the receiver's own call where
//it sends one (Ephemeris::healthy_e1, which knows CNAV-2's L1C health),
//else as it: Galileo's E1-B bits (0-2), QZSS's all but bit 0 (its L6
//signal's), the rest all
static bool healthy(const SatInfo &s)
{
    if(s.has_healthy)return s.healthy;
    if(s.sys==QChar('E'))return (s.health&7)==0;
    if(s.sys==QChar('J'))return (s.health&0x3E)==0;
    return s.health==0;
}

int SatModel::rowCount(const QModelIndex &parent) const
{
    return parent.isValid()?0:rows.size();
}

int SatModel::columnCount(const QModelIndex &parent) const
{
    return parent.isValid()?0:Columns;
}

QVariant SatModel::headerData(int section,Qt::Orientation orientation,int role) const
{
    if(orientation!=Qt::Horizontal)return QVariant();
    static const char *names[Columns]={"Satellite","Band","State","C/N0","El","Az","In fix","Residual","Pseudorange","Carrier","Doppler","Locked","Multipath","Iono","Tropo","Loop","Nav data","Ephemeris","IOD","Eph age","Health"};
    static const char *tips[Columns]={"the satellite (G GPS, E Galileo, C BeiDou, J QZSS, S SBAS: S22 is PRN 122)",
                                      "the signal this row is: L1 C/A, L1C, E1, B1C (an LC29H's BeiDou: B1I); GPS III's and QZSS's L1C is a signal of its own, a row under its L1 C/A; a module with two bands (an LC29H) has a second row a satellite for its L5, E5a or B2a",
                                      "what its channel is doing","carrier to noise density, dB-Hz",
                                      "elevation, degrees","azimuth, degrees from north","this row's signal's range in the last fix (GPS III's and QZSS's: their L1C's or their C/A's, whichever the fix took), left out as an outlier, below a mask, or unhealthy (SBAS: its corrections in the fix)",
                                      "its residual in the last fix, m","the raw pseudorange, m","carrier phase, cycles","Hz","seconds since it locked",
                                      "multipath rms from code minus carrier, m (after 2 minutes)","the ionosphere correction, m","the troposphere correction, m",
                                      "the carrier loop: bits (GPS PLL), pilot (Galileo/BeiDou/L1C PLL; on GPS III's and QZSS's C/A, its carrier on its L1C pilot's), costas, hold, search; (aided): by the fix (vector tracking)",
                                      "nav data decoded: GPS subframes, L1C CNAV-2 frames, Galileo I/NAV pages, BeiDou B-CNAV1 frames, SBAS messages",
                                      "where its ephemeris is from (SBAS: its position, from its MT9 or where it was last run)","issue of data","seconds since its ephemeris's toe",
                                      "whether the signal tracked is healthy, as broadcast (the number is in the cell's tooltip)"};
    if(role==Qt::DisplayRole)return names[section];
    if(role==Qt::ToolTipRole)return tips[section];
    return QVariant();
}

static QString n(double v,int decimals)
{
    return std::isfinite(v)?QString::number(v,'f',decimals):QString();
}

//the signal a row is
static QString band_of(const SatInfo &s)
{
    if(s.l1c_row)return "L1C";
    if(s.second)return s.sig2;
    if(s.l1c_alone)return "L1C";
    //(a module's: as it names it)
    if(!s.sig2.isEmpty()&&!s.sig.isEmpty())return s.sig;
    if((s.sig=="B1I")||(s.sig=="B1C")||(s.sig=="E1"))return s.sig;
    if(s.sys==QChar('E'))return "E1";
    if(s.sys==QChar('C'))return "B1C";
    return "L1C/A";
}

//this row's signal's range in the last fix: a satellite with an L1C row has
//its range from one of its two signals (sig), the other's row not in it
static bool in_fix(const SatInfo &s)
{
    if(!s.used)return false;
    if(s.l1c_row)return s.sig=="L1C";
    const bool l1c_row_too=(s.l1c_state>=0)&&!s.l1c_alone&&!s.second;
    return !(l1c_row_too&&(s.sig=="L1C"));
}

QVariant SatModel::data(const QModelIndex &index,int role) const
{
    if(!index.isValid()||(index.row()>=rows.size()))return QVariant();
    const SatInfo &s=rows.at(index.row());
    const int c=index.column();
    if(role==Qt::DisplayRole)
    {
        switch(c)
        {
        case Id:return s.id;
        case Band:return band_of(s);
        case State:return STATE[qBound(0,s.state,3)];
        case Cn0:return n(s.cn0,1);
        case El:return n(s.el,1);
        case Az:return n(s.az,1);
        case Used:return in_fix(s)?QString("yes"):(s.excluded?QString("outlier"):(s.masked?QString("masked"):
                         ((!s.eph.isEmpty()&&(s.sys!=QChar('S'))&&!healthy(s))?QString("unhealthy"):QString())));
        case Residual:return in_fix(s)?n(s.res,2):QString();
        case Pseudorange:return n(s.pr,3);
        case Carrier:return n(s.L,3);
        case Doppler:return n(s.doppler,1);
        case Locked:return n(s.locked_s,0);
        case Multipath:return n(s.mp,2);
        case Iono:return n(s.iono,2);
        case Tropo:return n(s.tropo,2);
        case Loop:return s.loop+(s.aided?" (aided)":"");
        case Nav:return s.second?QVariant():QVariant(s.nav);
        case Eph:return s.eph;
        case Iod:return (s.iod>=0)?QVariant(s.iod):QVariant();
        case EphAge:return std::isfinite(s.eph_age)?QString::number(s.eph_age/60.0,'f',0)+" min":QString();
        case Health:
            //(healthy for the signal tracked, as the receiver takes it: QZSS's
            //bit 0 is its L6 signal's, Galileo's bits 0-2 E1-B's)
            //(SBAS's isn't decoded)
            if(s.eph.isEmpty()||(s.sys==QChar('S')))return QVariant();
            return healthy(s)?QString("ok"):QString("unhealthy (%1)").arg(s.health);
        }
    }
    else if((role==Qt::ToolTipRole)&&(c==Health)&&!s.eph.isEmpty()&&(s.sys!=QChar('S')))
    {
        if((s.sys==QChar('J'))&&(s.health==1))return QString("broadcast 1: QZSS's bit 0 is its L6 signal's; its L1 C/A is healthy");
        return QString("broadcast %1").arg(s.health);
    }
    else if(role==Qt::UserRole)
    {
        //(for sorting: the numbers)
        switch(c)
        {
        //(a satellite's second band under its first)
        case Id:return QString(s.sys)+QString::number(s.prn).rightJustified(3,'0')+(s.second?"c":(s.l1c_row?"b":"a"));
        case State:return s.state;
        case Cn0:return std::isfinite(s.cn0)?s.cn0:-1;
        case El:return std::isfinite(s.el)?s.el:-99;
        case Az:return std::isfinite(s.az)?s.az:-1;
        case Used:return in_fix(s)?2:(s.excluded?1:0);
        case Residual:return (in_fix(s)&&std::isfinite(s.res))?std::abs(s.res):-1;
        case Pseudorange:return std::isfinite(s.pr)?s.pr:-1;
        case Doppler:return std::isfinite(s.doppler)?s.doppler:-1e9;
        case Locked:return std::isfinite(s.locked_s)?s.locked_s:-1;
        case Multipath:return std::isfinite(s.mp)?s.mp:-1;
        case EphAge:return std::isfinite(s.eph_age)?s.eph_age:-1e9;
        default:return data(index,Qt::DisplayRole);
        }
    }
    else if(role==Qt::DecorationRole&&(c==Id))
    {
        QPixmap pm(12,12);
        pm.fill(Qt::transparent);
        QPainter p(&pm);
        p.setRenderHint(QPainter::Antialiasing);
        p.translate(6,6);
        p.setBrush(look::system_colour(s.sys));
        p.setPen(Qt::NoPen);
        p.drawPath(look::system_marker(s.sys,4.5));
        return pm;
    }
    else if(role==Qt::ForegroundRole)
    {
        if(c==Used&&s.excluded)return QColor(200,40,40);
        if(s.state<3)return QColor(140,140,140);
        if(c==Id)return look::system_colour(s.sys);
    }
    else if(role==Qt::FontRole&&(c==Id))
    {
        QFont f;
        f.setBold(true);
        return f;
    }
    else if(role==Qt::TextAlignmentRole)
    {
        if((c==Id)||(c==Band)||(c==State)||(c==Loop)||(c==Eph)||(c==Used))return int(Qt::AlignLeft|Qt::AlignVCenter);
        return int(Qt::AlignRight|Qt::AlignVCenter);
    }
    return QVariant();
}

void SatModel::set_sats(const QVector<SatInfo> &sats)
{
    //(the same satellites as before: just new values, so the view keeps its place)
    bool same=sats.size()==rows.size();
    for(int i=0;same&&(i<sats.size());i++)same=(sats[i].id==rows[i].id)&&(sats[i].second==rows[i].second)&&(sats[i].l1c_row==rows[i].l1c_row);
    if(same)
    {
        rows=sats;
        if(!rows.isEmpty())emit dataChanged(index(0,0),index(rows.size()-1,Columns-1));
        return;
    }
    beginResetModel();
    rows=sats;
    endResetModel();
}

void Cn0Delegate::paint(QPainter *p,const QStyleOptionViewItem &option,const QModelIndex &index) const
{
    QStyledItemDelegate::paint(p,option,QModelIndex());
    bool ok=false;
    const double v=index.data(Qt::DisplayRole).toString().toDouble(&ok);
    if(!ok)return;
    p->save();
    p->setRenderHint(QPainter::Antialiasing);
    const QRectF r=QRectF(option.rect).adjusted(3,4,-3,-4);
    const double f=qBound(0.0,(v-15)/40.0,1.0);
    QColor c=look::cn0_colour(v);
    QLinearGradient g(r.topLeft(),r.bottomLeft());
    g.setColorAt(0,c.lighter(140));
    g.setColorAt(1,c);
    p->setPen(Qt::NoPen);
    p->setBrush(g);
    p->drawRoundedRect(QRectF(r.left(),r.top(),r.width()*f,r.height()),3,3);
    p->setPen(option.palette.color(QPalette::Text));
    p->drawText(r,Qt::AlignVCenter|Qt::AlignRight,QString::number(v,'f',1));
    p->restore();
}

SatelliteTable::SatelliteTable(QWidget *parent):QWidget(parent)
{
    QVBoxLayout *l=new QVBoxLayout(this);
    QHBoxLayout *top=new QHBoxLayout();
    const char syss[5]={'G','E','C','J','S'};
    //(the systems shown and the order, as they were at exit: the user, 10
    //Dec. Kept as they change, under satellites/; settings from before:
    //every system, by C/N0)
    for(int k=0;k<5;k++)
    {
        const QString key=QString("satellites/show_%1").arg(QChar(syss[k]));
        show[k]=new QCheckBox(look::system_name(syss[k]),this);
        show[k]->setObjectName(QString("sats_show_%1").arg(QChar(syss[k])));
        show[k]->setChecked(QSettings().value(key,true).toBool());
        connect(show[k],&QCheckBox::toggled,this,[this,key](bool b)
        {
            QSettings().setValue(key,b);
            apply();
        });
        top->addWidget(show[k]);
    }
    top->addStretch();
    pause=new QCheckBox("Pause",this);
    pause->setToolTip("stop the table changing, to read it");
    top->addWidget(pause);
    l->addLayout(top);
    model=new SatModel(this);
    proxy=new QSortFilterProxyModel(this);
    proxy->setSourceModel(model);
    proxy->setSortRole(Qt::UserRole);
    view=new QTableView(this);
    view->setModel(proxy);
    view->setSortingEnabled(true);
    {
        QSettings st;
        const int c=st.value("satellites/sort_column",(int)SatModel::Cn0).toInt();
        const bool up=st.value("satellites/sort_order","descending").toString()=="ascending";
        view->sortByColumn(((c>=0)&&(c<SatModel::Columns))?c:(int)SatModel::Cn0,up?Qt::AscendingOrder:Qt::DescendingOrder);
    }
    connect(view->horizontalHeader(),&QHeaderView::sortIndicatorChanged,this,[](int c,Qt::SortOrder o)
    {
        QSettings st;
        st.setValue("satellites/sort_column",c);
        st.setValue("satellites/sort_order",(o==Qt::AscendingOrder)?"ascending":"descending");
    });
    view->setItemDelegateForColumn(SatModel::Cn0,new Cn0Delegate(view));
    view->setAlternatingRowColors(true);
    view->setSelectionBehavior(QAbstractItemView::SelectRows);
    view->verticalHeader()->hide();
    view->horizontalHeader()->setSectionResizeMode(QHeaderView::Interactive);
    //(each column as wide as the widest it can hold, set once: sized to what's
    //in it each second, the columns moved about as the states changed)
    {
        const QFontMetrics fm(view->font()),hm(view->horizontalHeader()->font());
        const char *widest[SatModel::Columns]={"S158","L1C/A","no time yet","","-90.0","359.9","yes (L1C)","-100.00","25000000.000","-123456789.123",
                                               "-5000.0","99999","10.00","10.00","10.00","costas (aided)","999","nav file","1023","9999 min","unhealthy (63)"};
        for(int c=0;c<SatModel::Columns;c++)
        {
            const QString h=model->headerData(c,Qt::Horizontal,Qt::DisplayRole).toString();
            view->setColumnWidth(c,qMax(hm.horizontalAdvance(h)+28,fm.horizontalAdvance(QString(widest[c]))+16));
        }
    }
    view->setColumnWidth(SatModel::Cn0,110);
    connect(view,&QTableView::doubleClicked,this,[this](const QModelIndex &i)
    {
        emit sat_chosen(model->sat(proxy->mapToSource(i).row()).id);
    });
    l->addWidget(view);
}

void SatelliteTable::update_from(const Snapshot &s)
{
    last=s.sats;
    if(!pause->isChecked())apply();
}

void SatelliteTable::apply()
{
    QVector<SatInfo> v;
    const char syss[5]={'G','E','C','J','S'};
    for(const SatInfo &x:last)
    {
        bool want=true;
        for(int k=0;k<5;k++)if(x.sys==QChar(syss[k]))want=show[k]->isChecked();
        if(!want)continue;
        v.push_back(x);
        //(its L1C, GPS III's and QZSS's: a signal of its own, so a row of its
        //own under its C/A, what's the satellite's (where it is, its ephemeris,
        //its health, its corrections: the same frequency) the same, what's
        //the signal's its L1C channel's)
        if((x.l1c_state>=0)&&!x.l1c_alone)
        {
            SatInfo b=x;
            b.l1c_row=true;
            b.state=x.l1c_state;
            b.cn0=x.l1c_cn0;
            b.pr=x.l1c_pr;
            b.L=x.l1c_L;
            b.doppler=x.l1c_doppler;
            b.locked_s=x.l1c_locked_s;
            b.mp=x.l1c_mp;
            b.loop=x.l1c_loop;
            b.aided=x.l1c_aided;
            b.nav=x.l1c_nav;
            v.push_back(b);
        }
        //(its second band: a row of its own, what's the satellite's (where
        //it is, its ephemeris, its health) the same, what's the signal's its
        //own; the fix is from the first's range, so nothing of that)
        if(!x.sig2.isEmpty())
        {
            SatInfo b=x;
            b.second=true;
            b.cn0=x.cn0_2;
            b.pr=x.pr2;
            b.L=x.L2;
            b.doppler=x.doppler2;
            b.locked_s=x.locked2_s;
            b.used=b.excluded=b.masked=false;
            b.res=b.mp=b.iono=qQNaN();
            b.loop.clear();
            b.aided=false;
            b.nav=0;
            b.l1c_state=-1;
            b.l1c_alone=false;
            v.push_back(b);
        }
    }
    model->set_sats(v);
}
