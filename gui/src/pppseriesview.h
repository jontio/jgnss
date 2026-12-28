#ifndef GNSS_GUI_PPPSERIESVIEW_H
#define GNSS_GUI_PPPSERIESVIEW_H

//The PPP tab's left side: every processed day together. East, north and up
//against the date with their sigmas and the day-to-day scatter; under it the
//chosen day's own plot (the tab's) and a table of the days, the newest first
//(products, fixed or float, hours, satellites, the position in the default
//datum (Settings, Map) and in its own frame, ITRF2020 at its epoch, the
//sigmas, its offsets from the combined position, and whether it was used).
//A day that isn't final yet is marked (an amber clock, and why in the Status
//column). The combined position (combined_box, which the tab puts in its
//panel on the right): the weighted mean with the far-off days dropped (which
//and why), its sigma from the scatter, Show on map and Save as survey point
//(in the default datum, with its epoch). A day can be left out by hand (its
//right click menu), and all that aren't final at once; both are kept. The
//day chosen here is the one chosen in the Days list, both ways, and a right
//click processes it again (the user, 29 Dec 2026: "they should be linked",
//"process again say for when i want to do the final").
//Until 29 Dec 2026 this was a page of its own, Time series, beside a Days
//page (the user: the other tabs have "images on the left and controls on
//the right").
//pppseries.h has the rules.

#include "pppseries.h"

#include <QSet>
#include <QWidget>

class QCheckBox;
class QGroupBox;
class QLabel;
class QMenu;
class QPushButton;
class QSplitter;
class QTableWidget;
class PppSeriesPlot;
class SurveyPoints;

class PppSeriesView:public QWidget
{
    Q_OBJECT
public:
    explicit PppSeriesView(SurveyPoints *points,QWidget *parent=nullptr);
    //(the Days' processed days again; AUTO_RERUN: the re-processing takes
    //provisional days to better products by itself)
    void set_days(const QVector<pppseries::Input> &days,bool auto_rerun);
    const pppseries::Series &series() const {return ser;}
    //(Save as survey point, as its button; false with why in MESSAGE)
    bool save_point(QString *message=nullptr);
    //(tests and --ui: the table, and a day left out or used again)
    QTableWidget *table_widget() const {return table;}
    void set_excluded(const QDate &day,bool out);
    void set_finals_only(bool on);
    //(the day chosen in the Days list: its row here and its day on the plot,
    //none when it has no result yet; day_chosen isn't said back)
    void select_day(const QDate &day);
    //(gnss_ppp: RUNNING while one goes; its menu's Process waits for it)
    void set_run(bool running);
    //(the chosen day's plot, beside the table)
    void set_day_plot(QWidget *plot);
    //(the combined position's box, for the tab's panel)
    QGroupBox *combined_box() const {return combined;}
    //(the products a run would use: Settings, PPP's product set, "auto" for
    //the best out)
    void set_product_set(const QString &tag);
    //(a row's right click menu, the caller's to delete; null for no such row)
    QMenu *day_menu(int row);
signals:
    //(a day chosen here, by a click, the arrow keys or the plot)
    void day_chosen(const QString &name,const QDate &day);
    //(its menu's Process ... again)
    void process_requested(const QString &name);
    //(the combined position for the Map tab: its ITRF2020 at EPOCH, its
    //east and north sigmas)
    void show_on_map(double lat,double lon,double h,double sigma_e,double sigma_n,const QString &label,const QDateTime &epoch);
private:
    SurveyPoints *points;
    QVector<pppseries::Input> inputs;
    bool rerun=true;
    pppseries::Series ser;
    QSet<QDate> excluded;
    QLabel *summary;
    bool run_going=false;
    QString product_set="auto";
    QCheckBox *finals_only;
    QSplitter *vsplit,*low;
    QGroupBox *combined;
    QTableWidget *table;
    PppSeriesPlot *plot;
    QLabel *c_head,*c_datum,*c_position,*c_msl_name,*c_msl,*c_epoch,*c_sigma,*c_scatter;
    QLabel *c_provisional,*c_dropped,*c_note,*c_status;
    QPushButton *map_b,*point_b;
    bool filling=false;
    void recompute();
    void fill_table();
    void fill_plot();
    void fill_combined();
    void save_choices();
    void row_menu(const QPoint &at);
    int row_of(const QDate &day) const;
    void map_combined();
};

#endif
