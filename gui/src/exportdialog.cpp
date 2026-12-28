#include "exportdialog.h"
#include "look.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDialogButtonBox>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QFontDatabase>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRadioButton>
#include <QSettings>
#include <QVBoxLayout>

using namespace pointsexport;

ExportDialog::ExportDialog(SurveyPoints *p,const QList<int> &r,QWidget *parent):QDialog(parent),points(p),rows(r)
{
    setWindowTitle("Export survey points");
    setWindowIcon(look::icon("document-export"));
    QSettings st;
    QVBoxLayout *l=new QVBoxLayout(this);
    QFormLayout *f=new QFormLayout();
    //what
    QHBoxLayout *wl=new QHBoxLayout();
    some=new QRadioButton(QString("the %1 chosen").arg(rows.size()),this);
    all=new QRadioButton(QString("all %1 points").arg(points->list().size()),this);
    some->setEnabled(!rows.isEmpty());
    (rows.isEmpty()?all:some)->setChecked(true);
    with_routes=new QCheckBox(QString("the routes (%1; GPX)").arg(points->routes().size()),this);
    with_routes->setChecked(st.value("export/routes",true).toBool());
    with_routes->setToolTip("GPX only: each route through its points, with all the points");
    wl->addWidget(some);
    wl->addWidget(all);
    wl->addWidget(with_routes);
    wl->addStretch();
    f->addRow("What:",wl);
    //the format
    format=new QComboBox(this);
    format->setObjectName("export_format");
    for(const Format x:formats())format->addItem(format_name(x),(int)x);
    format->setCurrentIndex(qMax(0,format->findData(st.value("export/format",(int)CsvAll).toInt())));
    format->setToolTip("CSV for surveyors, DXF and LandXML suit 12d Model, Civil 3D and TBC. GeoJSON is for GIS; KML and "
        "GPX for Google Earth and GPS units, always in WGS84.");
    f->addRow("Format:",format);
    //the datum
    datum=new QComboBox(this);
    datum->setObjectName("export_datum");
    const MapDatum *md=MapDatum::shared();
    //(the datum framework's views; of the grids, NZTM2000's alone: the
    //formats write latitude and longitude, or NZTM2000's northing and easting)
    for(const MapDatum::Display d:MapDatum::displays())
        if(!MapDatum::grid_display(d)||(d==MapDatum::ShowNztm2000))datum->addItem(md->choice_name(d),(int)d);
    //(the format's default (WGS84 now for GPX and KML, else the map's as
    //the list has it: UTM's WGS84 now) unless another was chosen for that
    //kind of format last time)
    wgs_group=wgs84_format((Format)format->currentData().toInt());
    const int dd=wgs_group?st.value("export/datum_wgs84_formats",(int)MapDatum::ShowWgs84Today).toInt()
                          :st.value("export/datum",(int)default_datum(CsvAll)).toInt();
    choose_datum(dd);
    datum->setToolTip("Every point is converted to this datum. One that can't be is left out and named.");
    f->addRow("Coordinates in:",datum);
    heights=new QComboBox(this);
    for(const Heights h:height_choices())heights->addItem(heights_name(h),(int)h);
    heights->setCurrentIndex(qMax(0,heights->findData(st.value("export/heights",(int)HNzvd2016).toInt())));
    heights->setToolTip("NZVD2016 is New Zealand's sea level, as LINZ publishes. Ellipsoidal is above GRS80 in the datum "
        "chosen. A pole's height is taken off.");
    f->addRow("Heights:",heights);
    header=new QCheckBox("Say the datum, heights, epoch, model and geoid in the file, with LINZ's attribution",this);
    header->setChecked(st.value("export/header",true).toBool());
    f->addRow("",header);
    l->addLayout(f);
    notes=new QLabel(this);
    notes->setObjectName("export_notes");
    notes->setWordWrap(true);
    notes->setTextFormat(Qt::RichText);
    l->addWidget(notes);
    preview=new QPlainTextEdit(this);
    preview->setReadOnly(true);
    preview->setLineWrapMode(QPlainTextEdit::NoWrap);
    preview->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    preview->setMinimumHeight(180);
    preview->setToolTip("the file's first lines, as they'll be written");
    l->addWidget(new QLabel("<b>The file's first lines:</b>",this));
    l->addWidget(preview,1);
    QDialogButtonBox *bb=new QDialogButtonBox(QDialogButtonBox::Cancel,this);
    export_b=bb->addButton("Export...",QDialogButtonBox::AcceptRole);
    export_b->setIcon(look::icon("document-export"));
    connect(bb,&QDialogButtonBox::rejected,this,&QDialog::reject);
    connect(export_b,&QPushButton::clicked,this,[this]{if(save())accept();});
    l->addWidget(bb);
    connect(format,QOverload<int>::of(&QComboBox::currentIndexChanged),this,&ExportDialog::format_changed);
    for(QComboBox *c:{datum,heights})connect(c,QOverload<int>::of(&QComboBox::currentIndexChanged),this,&ExportDialog::refresh);
    for(QAbstractButton *b:std::initializer_list<QAbstractButton*>{some,all,with_routes,header})connect(b,&QAbstractButton::toggled,this,&ExportDialog::refresh);
    resize(860,560);
    refresh();
}

Options ExportDialog::options() const
{
    Options o;
    o.format=(Format)format->currentData().toInt();
    o.datum=(MapDatum::Display)datum->currentData().toInt();
    o.heights=(Heights)heights->currentData().toInt();
    o.header=header->isChecked();
    return o;
}

QVector<SurveyPoint> ExportDialog::chosen_points() const
{
    QVector<SurveyPoint> v;
    if(all->isChecked())return points->list();
    for(int r:rows)if((r>=0)&&(r<points->list().size()))v.push_back(points->list().at(r));
    return v;
}

QVector<SurveyRoute> ExportDialog::chosen_routes() const
{
    if(!all->isChecked()||!with_routes->isChecked())return {};
    return points->routes();
}

void ExportDialog::choose_datum(int want)
{
    //(one the list doesn't have (a datum kept from a build with others):
    //the kind of format's default, then the first)
    int i=datum->findData(want);
    if(i<0)i=datum->findData((int)default_datum((Format)format->currentData().toInt()));
    datum->setCurrentIndex(qMax(0,i));
}

void ExportDialog::format_changed()
{
    //(from one kind of format to the other, GPX or KML and the rest: the
    //datum that kind had, its default if none was chosen. The one chosen for
    //the kind being left is kept for this dialog)
    const bool g=wgs84_format((Format)format->currentData().toInt());
    if(g!=wgs_group)
    {
        QSettings st;
        const int was=datum->currentData().toInt();
        if(wgs_group)wgs_datum=was;
        else other_datum=was;
        wgs_group=g;
        const int want=g?((wgs_datum>=0)?wgs_datum:st.value("export/datum_wgs84_formats",(int)MapDatum::ShowWgs84Today).toInt())
                        :((other_datum>=0)?other_datum:st.value("export/datum",(int)default_datum(CsvAll)).toInt());
        datum->blockSignals(true);
        choose_datum(want);
        datum->blockSignals(false);
    }
    refresh();
}

void ExportDialog::refresh()
{
    const Options o=options();
    //(the surveyors' formats are a grid's: NZTM2000)
    datum->setEnabled(!grid_only(o.format));
    with_routes->setEnabled(all->isChecked()&&(o.format==Gpx)&&!points->routes().isEmpty());
    QStringList skipped;
    const QVector<SurveyPoint> v=chosen_points();
    const QString t=text(v,chosen_routes(),points->list(),o,&skipped);
    const QStringList lines=t.split('\n');
    preview->setPlainText(lines.mid(0,40).join('\n')+((lines.size()>40)?"\n...":""));
    QStringList n;
    n<<"<b>"+datum_text(o).toHtmlEscaped()+"</b>; heights "+heights_text(o).toHtmlEscaped()+".";
    if(grid_only(o.format))n<<"This format is written in NZTM2000, New Zealand's grid.";
    //(the 1.1 m is NZGD2000's (and NZTM2000's) from WGS84 here in 2026; an
    //ITRF as at today is within cm of it, a plate's its own distance: until
    //8 Dec the 1.1 m was said for every datum but WGS84 now)
    if(wgs84_format(o.format)&&(o.datum!=MapDatum::ShowWgs84Today))
        n<<QString("<span style='color:#c62828'><b>%1 is defined in WGS84</b>, and Google Earth and GPS units read it so: in %2 every point lands "
                   "%3. Its default is WGS84 now.</span>")
           .arg((o.format==Kml)?"KML":"GPX",MapDatum::shared()->display_name(o.datum).toHtmlEscaped(),
                ((o.datum==MapDatum::ShowNzgd2000)||(o.datum==MapDatum::ShowNztm2000))
                    ?QString("about 1.1 m off in them (NZGD2000 and WGS84 are that far apart here in 2026)")
                    :QString("off in them by as much as that datum is from WGS84 now there (tens of mm for an ITRF as at today, more for a plate's)"));
    else if((o.format==GeoJson)&&(o.datum!=MapDatum::ShowWgs84Today))
    {
        //(a datum with no EPSG code (a plate's frame): no crs, warned, with
        //the datums that have one)
        const QString w=geojson_warning(v,o);
        if(!w.isEmpty())n<<"<span style='color:#c62828'><b>"+w.toHtmlEscaped()+"</b></span>";
        else n<<QString("GeoJSON (RFC 7946) is WGS84 by its standard; QGIS and GDAL read the datum named in it (EPSG:%1). "
                        "Choose WGS84 now for programs that hold to the standard.").arg(epsg_code(o.datum));
    }
    if((o.heights==HNzvd2016)&&!MapDatum::shared()->have_geoid())
        n<<"<span style='color:#c62828'>NZGeoid2016 isn't loaded ("+MapDatum::shared()->geoid_note().toHtmlEscaped()+"): no NZVD2016 heights.</span>";
    if(!skipped.isEmpty())
        n<<QString("<span style='color:#c62828'>%1 of %2 left out, as they can't be put in this datum: %3</span>")
           .arg(skipped.size()).arg(v.size()).arg(skipped.join("; ").toHtmlEscaped());
    look::set_text(notes,n.join("<br>"));
    const int out=v.size()-skipped.size();
    export_b->setText(QString("Export %1 point%2...").arg(out).arg((out==1)?"":"s"));
    export_b->setEnabled(out>0);
}

bool ExportDialog::save()
{
    const Options o=options();
    QSettings st;
    st.setValue("export/format",(int)o.format);
    //(the datum, for its kind of format: GPX and KML's apart)
    st.setValue(wgs84_format(o.format)?"export/datum_wgs84_formats":"export/datum",(int)o.datum);
    st.setValue("export/heights",(int)o.heights);
    st.setValue("export/header",o.header);
    st.setValue("export/routes",with_routes->isChecked());
    const QString dir=st.value("export/dir",QDir::homePath()).toString();
    //(the time in its name UTC, as the track's export and the backups have
    //it (timeshown.h: file names UTC); until 9 Dec 2026 local time)
    const QString name=dir+"/points-"+QDateTime::currentDateTimeUtc().toString("yyyyMMdd-HHmm")+
                       ((o.format==CsvSurvey)?"-nztm":"")+"."+suffix(o.format);
    QString f=QFileDialog::getSaveFileName(this,"Export the points",name,filter(o.format));
    if(f.isEmpty())return false;
    if(QFileInfo(f).suffix().isEmpty())f+="."+suffix(o.format);
    st.setValue("export/dir",QFileInfo(f).absolutePath());
    QString err;
    QStringList skipped;
    if(!write(f,chosen_points(),chosen_routes(),points->list(),o,err,&skipped))
    {
        QMessageBox::warning(this,"Export points",err);
        return false;
    }
    if(!skipped.isEmpty())QMessageBox::information(this,"Export points",QString("Written, without %1 that can't be put in %2:\n%3")
                                                    .arg(skipped.size()).arg(datum_text(o),skipped.join("\n")));
    return true;
}
