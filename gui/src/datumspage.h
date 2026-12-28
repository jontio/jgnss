#ifndef GNSS_GUI_DATUMSPAGE_H
#define GNSS_GUI_DATUMSPAGE_H

//The Settings window's Datums page: which datums the PPP tab's result shows
//(ITRF2020 at the day's epoch, NZGD2000 with the height above sea level,
//NZVD2016's; both at first), and the two LINZ files NZGD2000 and NZVD2016
//need: the deformation model and NZGeoid2016. For each, its source (the PPP
//page's DEFMODEL and GEOID rules, as the table has them now), the cached
//copy's version and dates (gnss_datum --info), and "Check for a newer
//version" (gnss_datum --check: one byte asked of the source, nothing
//downloaded), with a newer copy downloaded when asked (gnss_datum --update:
//it replaces the cached one only once it's whole and loads). Its settings
//are the GUI's [datums] group (DatumSettings: whether LINZ's files are
//downloaded by themselves when the default datum needs them); OK writes them.

#include "pppjob.h"

#include <QWidget>

#include <functional>

class QCheckBox;
class QLabel;
class QProcess;
class QPushButton;
class QShowEvent;
class QTemporaryFile;

class DatumsPage:public QWidget
{
    Q_OBJECT
public:
    //(the PPP page's products cache and sources as they are now, before OK)
    DatumsPage(std::function<QString()> cache_dir,std::function<QVector<pppjob::SourceRule>()> rules,
               QWidget *parent=nullptr);
    ~DatumsPage() override;
    //(OK and Defaults: "Download LINZ's datum files when needed"
    //(DatumSettings, on by default), since 9 Dec 2026; the PPP tab's two
    //datum ticks went on 8 Dec (its second column is the default datum))
    void save() const;
    void set_defaults();
protected:
    void showEvent(QShowEvent *e) override;
private:
    enum class Job {Info,Check,Update};
    std::function<QString()> cache_dir;
    std::function<QVector<pppjob::SourceRule>()> rules;
    QLabel *model_source,*model_cached,*model_server;
    QLabel *geoid_source,*geoid_cached,*geoid_server;
    QLabel *status;
    QCheckBox *auto_b;
    QPushButton *check_b,*update_b;
    QProcess *proc=nullptr;
    QTemporaryFile *sources_tmp=nullptr;
    Job job=Job::Info;
    QString looked_at;      //(the cache and sources the files were last read for)
    void show_sources();
    void run(Job j);
    void finished();
    void stop();
};

#endif
