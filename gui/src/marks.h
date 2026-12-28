#ifndef GNSS_GUI_MARKS_H
#define GNSS_GUI_MARKS_H

//LINZ's geodetic marks: an overlay on the map, turned on and off (the Map
//tab's panel, and Settings, Map), kept apart from the user's own survey
//points (points.json). Each mark is LINZ's published position: NZGD2000
//latitude and longitude (and its ellipsoidal height when it's a 3D mark),
//its coordinate order, type, beacon and condition, and its NZVD2016 height
//when LINZ has one. They are drawn in the map's datum, measured to with the
//tape measure, compared with, gone to and copied like survey points; one
//can be copied into the points (locked: "LINZ CODE", mode 7).
//
//Where they come from: the sources (src/gnss/sources.h, the PPP page's
//list), never a URL written here:
//  - MARKS geodetic and vertical: the whole country's marks and their
//    heights, the LINZ Data Service's layers 50787 ("NZ Geodetic Marks") and
//    50784 ("NZ Geodetic Vertical Marks") by its WFS as CSV. The LDS wants a
//    free API key ({key}: Settings, Map; kept in the GUI's settings, never
//    logged or shown). MARKS geodetic-info and vertical-info: the layers'
//    descriptions (their date and feature count), keyless.
//  - MARK record: one mark's record in LINZ's geodetic database, by its
//    four-letter code ({code}); MARK page: its page there, for the browser.
//Privacy: only the whole country is ever asked for, never an area, and
//one mark by its code alone: nothing asked says where the user is.
//The marks are cached in the products' cache (Settings, PPP), its marks/
//folder: the files as LINZ sent them, and marks_info.json with when and
//what (the layers' dates). Settings, Map downloads them again (LINZ
//updates the layers daily).
//
//Licence: the marks are Land Information New Zealand's,
//licensed for re-use under CC BY 4.0: credited wherever they're shown.

#include <QColor>
#include <QDateTime>
#include <QDialog>
#include <QHash>
#include <QJsonObject>
#include <QNetworkReply>
#include <QObject>
#include <QPointF>
#include <QPointer>
#include <QString>
#include <QStringList>
#include <QVector>

class QFile;
class QLabel;
class QLineEdit;
class QNetworkAccessManager;
class QPushButton;
struct SurveyPoint;

struct GeodeticMark
{
    QString code;              //(four letters or digits: B8YA)
    QString name;              //(LINZ's current name: "BM 6A SO 35872")
    QString description;
    QString type,beacon,condition;//(as LINZ names them: "Tube", "Not Beaconed", "Reliably Placed")
    QString order;             //(the NZGD2000 coordinate order: "0" to "12"; empty, none)
    QString land_district;
    double lat=qQNaN(),lon=qQNaN();//(NZGD2000, degrees; longitudes east of 180 as negative)
    double h=qQNaN();          //(NZGD2000 ellipsoidal height, m: 3D marks)
    double nzvd2016=qQNaN();   //(NZVD2016 height, m, as LINZ publishes it)
    QString nzvd_order;        //(its order: "1V" to "5V")
    QString auth_date,calc_ref;//(a database record's: when the coordinate was authorised, and by what)
    QString source;            //(where it came from, a few words with the date)
    //(the order as a number: 0 to 12; 99, none)
    int order_rank() const;
    //LINZ's word on its condition: Good (reliably placed), Unrecorded (not
    //specified, none), Warn (threatened, not accessible, temporary), Bad
    //(destroyed, damaged, not found, disturbed, removed, submerged,
    //unstable: greyed on the map, it may not be there)
    enum Health {Good,Unrecorded,Warn,Bad};
    Health health() const;
    bool bad() const {return health()==Bad;}
    //("destroyed: it may not be there", "threatened"; empty when it's good
    //or not recorded)
    QString condition_note() const;
    //(a beacon over it, a trig: drawn as a triangle; else a circle)
    bool beaconed() const;
};

namespace marks {

//the CSV of the LDS's WFS for layer 50787: a header naming the columns
//(geodetic_code, current_mark_name, description, mark_type, beacon_type,
//mark_condition, order, land_district, latitude, longitude,
//ellipsoidal_height; others, a WKT geometry, left), quoted fields with
//commas, quotes and line ends in them. Rows without a code or a place are
//skipped (counted). False with ERROR when it isn't such a file
bool parse_csv(const QByteArray &data,QVector<GeodeticMark> &out,QString &error,int *skipped=nullptr);
//(layer 50784's: each code's NZVD2016 height and order, the rows in
//"New Zealand Vertical Datum 2016" (the others, local datums', left)
struct Height
{
    double h=qQNaN();
    QString order;
};
bool parse_vertical_csv(const QByteArray &data,QHash<QString,Height> &out,QString &error,int *rows=nullptr);
//(the heights put on the marks of the same code: how many got one)
int join_heights(QVector<GeodeticMark> &m,const QHash<QString,Height> &h);
//one mark's record from LINZ's geodetic database (its JSON): the
//authorised NZGD2000 coordinate, its order and date, the NZVD2016 height,
//the mark's type, beacon, current condition and description
bool parse_record(const QByteArray &json,GeodeticMark &m,QString &error);
//(an LDS layer's description: its data's date (data published) and its
//feature count)
bool parse_layer_info(const QByteArray &json,QString &published,int &count);
//(a whole layer by a WFS GetFeature with no count of its own: asked for in
//pages (STARTINDEX and COUNT) when it has more than a page's features)
bool wfs(const QString &tmpl);
//(a code as LINZ writes it, upper case: four letters or digits; empty when
//what's typed can't be one)
QString normal_code(const QString &typed);
//(several typed with commas or spaces between: each, once)
QStringList codes_in(const QString &typed);
//(a source's template with {key} and {code} put in: the code as it goes
//in a URL)
QString fill(const QString &tmpl,const QString &key,const QString &code=QString());
//(text with the key taken out, as anything shown or logged must be)
QString scrub(const QString &text,const QString &key);
//(the sources' templates of a kind and set: the products' cache's
//sources.conf, else the built-in list's)
QStringList templates(const QString &cache,const QString &kind,const QString &set);
//(a mark for the tooltip and the dialogs: its code and name, order, type,
//condition (a warning when it's bad), NZGD2000 position and heights,
//description, source and LINZ's credit)
QString mark_html(const GeodeticMark &m,bool with_description=true);
//(LINZ's credit, as its licence asks)
QString credit();
//a survey point that is a copy of the mark: "LINZ CODE", mode 7 (a LINZ
//mark: locked, never moved or retyped), NZGD2000, LINZ's coordinates and
//heights as published (the NZVD2016 one labelled as such), its details
//and the credit in its "linz" record
SurveyPoint to_point(const GeodeticMark &m);
//(the colour of a coordinate order: darker, better)
QColor order_colour(int rank);

}

//The marks in the cache: loaded once and when the files change; the
//whole country downloaded again on asking; one mark's record by its code.
class GeodeticMarks:public QObject
{
    Q_OBJECT
public:
    //(the GUI's one: its folder the products' cache's marks/)
    static GeodeticMarks *shared();
    explicit GeodeticMarks(QObject *parent=nullptr);
    ~GeodeticMarks() override;
    //(tests: a folder of their own, not the settings', and the sources of
    //SOURCES_CACHE's sources.conf (empty: the built-in list's))
    void set_folder(const QString &folder,const QString &sources_cache=QString());
    QString folder() const;
    //(the files there: the whole country's marks and heights, and what's known of them)
    static QString marks_file_name() {return "nz_geodetic_marks.csv";}
    static QString heights_file_name() {return "nz_geodetic_vertical_marks.csv";}
    static QString info_file_name() {return "marks_info.json";}
    //loaded (the first time it's needed; again when the files have changed):
    //false when there are none
    bool ensure_loaded();
    bool loaded() const {return loaded_;}
    const QVector<GeodeticMark> &list() const {return marks_;}
    //(where each is in Web Mercator's world pixels at zoom 0, for drawing)
    const QVector<QPointF> &world() const {return world_;}
    //(how each is drawn, worked out once: its rank for thinning (in good
    //condition first, then the lowest order, then a beacon), its health,
    //a beacon or not)
    struct Look
    {
        quint16 rank=0;
        quint8 health=0;
        bool beacon=false;
    };
    const QVector<Look> &looks() const {return looks_;}
    int find(const QString &code) const;
    //(a mark fetched by its code: put with the others for this session,
    //its record's details over the file's (the NZVD2016 height, the dates);
    //drawn with them. Its index)
    int put(const GeodeticMark &m);
    //(the whole country's file is there and read)
    bool have_file() const {return from_file_;}
    //(the marks in a box, from the grid they're kept in)
    void in_box(double lat0,double lon0,double lat1,double lon1,QVector<int> &out) const;
    //what's in the cache, for Settings: "133,230 marks (107,967 with an
    //NZVD2016 height), LINZ's of 6 Dec 2026, downloaded 7 Dec 2026 18:05;
    //21.4 MB"; or why there are none
    QString info_text() const;
    QJsonObject info() const {return info_;}
    QString load_error() const {return load_error_;}

    //downloading the whole country (the MARKS sources, KEY the LDS API
    //key): the files replace the cached ones only once they're whole and
    //read; progress() as it goes, done() at the end
    bool busy() const {return (bool)reply_;}
    void download(const QString &key);
    void cancel();
    //one mark's record by its code (MARK record): only the code is sent
    void fetch_record(const QString &code);
    //(a whole layer by the LDS's WFS comes in pages of this many features
    //when it has more: 50,000 (LINZ's guide: no more than 250,000 a
    //request); tests ask for smaller)
    void set_page_features(int n) {page_features_=qMax(1,n);}
    //(the page of a mark at LINZ's geodetic database: MARK page)
    QString page_url(const QString &code) const;
signals:
    void changed();
    void progress(const QString &text);
    void done(bool ok,const QString &text);
    void record(const QString &code,const GeodeticMark &m,const QString &error);
private:
    QString folder_,sources_cache_;
    bool pinned_=false;
    //(the cache whose sources.conf has the sources: the products' cache)
    QString sources_cache() const;
    bool loaded_=false,looked_=false;
    qint64 size_=-1;
    QDateTime time_;
    QVector<GeodeticMark> marks_;
    QVector<QPointF> world_;
    QVector<Look> looks_;
    QHash<QString,int> by_code_;
    QHash<qint64,QVector<int>> grid_;
    QJsonObject info_;
    QString load_error_;
    bool from_file_=false;
    QVector<GeodeticMark> fetched_;   //(by code, this session)
    bool load();
    void index(int i,bool to_grid=true);
    //(the download's steps, one after another)
    QNetworkAccessManager *net_=nullptr;
    QPointer<QNetworkReply> reply_;
    QFile *part_=nullptr;
    struct Step
    {
        QString set,file;      //(the source set, the file it's saved as; empty: kept in memory)
        QStringList urls;      //(the templates, in order)
        bool needed=true;      //(the marks themselves; the heights and descriptions aren't)
    };
    QVector<Step> steps_;
    int step_=0,url_=0;
    //(the page of a whole layer being asked for, of how many; the bytes of
    //the pages before; a later page's header still to be left out)
    int page_features_=50000;
    int page_=0,pages_=1;
    qint64 got_before_=0,page_got_=0;
    bool skip_header_=false;
    void request_page();
    QString key_;
    QByteArray got_;           //(a description, kept in memory)
    QJsonObject new_info_;
    QStringList notes_;
    void next();
    void step_done();
    void fail(const QString &text);
    QHash<QNetworkReply *,QString> records_;
};

//Find a LINZ mark by its code: looked up in the cached file first (nothing
//sent), and LINZ's geodetic database asked for its record when asked (only
//the code is sent). Shown on the map, or copied into the points.
class MarkCodeDialog:public QDialog
{
    Q_OBJECT
public:
    explicit MarkCodeDialog(QWidget *parent=nullptr);
    //(the code(s) typed, and looked up; ask: the database asked at once)
    void look_up(const QString &codes,bool ask=false);
signals:
    void show_on_map(const GeodeticMark &m);
    void add_to_points(const GeodeticMark &m);
private:
    QLineEdit *codes;
    QLabel *result;
    QPushButton *ask_b,*show_b,*add_b;
    QVector<GeodeticMark> found;
    QStringList asked;
    void refresh();
};

#endif
