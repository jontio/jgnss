#ifndef GNSS_GUI_DATUMFETCH_H
#define GNSS_GUI_DATUMFETCH_H

//LINZ's datum files fetched by themselves (9 Dec 2026, the user on the mini PC:
//Settings, Map said Automatic, LINZ's deformation model had never been
//downloaded there, so the map said "WGS84 as measured (no deformation
//model)"). When the default datum needs them and the products' cache hasn't
//got them, the GUI fetches them once, in the background, as the Datums
//page's Download and gnss_ppp do: gnss_datum --info, through the sources'
//DEFMODEL and GEOID rules (Settings, PPP: Sources; LINZ's public site by
//default, no key), each file treated as untrusted: curl's size cap, and a
//download kept only once it's whole and loads. Needed:
//  - where the receiver is (else the map's view) is inside LINZ's model's
//    region: both, whatever the default (New Zealand's datums are reached
//    through the model there, and heights above sea level are NZVD2016 by
//    the geoid);
//  - where isn't known yet: when NZGD2000 or NZTM2000 is the chosen
//    default (not Automatic, which waits for a position).
//Once a GUI start: a failure isn't tried again by itself (Retry, the map's
//link, asks again). Only with Settings, Datums' "Download LINZ's datum files
//when needed" ticked (DatumSettings). While it downloads, MapDatum's
//fetch_note says so where the model is missing (the map's badge and key, the
//PPP tab, the log); once the files are in, MapDatum loads them and
//everything is drawn in the default datum again; a failure keeps the note
//there was, with why.

#include <QObject>
#include <QString>

class MapDatum;
class QProcess;
class QTimer;

class DatumFetch:public QObject
{
    Q_OBJECT
public:
    enum class State {Idle,Downloading,Done,Failed};
    explicit DatumFetch(MapDatum *datum,QObject *parent=nullptr);
    ~DatumFetch() override;
    State state() const {return state_;}
    //(what's being fetched, "downloading LINZ's deformation model and
    //NZGeoid2016, 23 MB…"; after a failure why it failed; after a fetch,
    //what came)
    QString note() const {return note_;}
    //(the fetches started this GUI start, Retry's too: tests)
    int runs() const {return runs_;}
    //(tests: gnss_datum, or a stand-in; empty: found beside the GUI)
    void set_program(const QString &p) {program_=p;}
    //(how long a fetch may take before it's given up, ms: tests)
    void set_timeout(int ms) {timeout_ms=ms;}
    //(off: nothing is fetched by itself; jgnss's pictures, --shots)
    void set_enabled(bool on) {enabled=on;}
    //which of LINZ's files the default datum needs where it is: the model,
    //the geoid; WHY in words (for the log)
    static void needed(const MapDatum *md,bool &model,bool &geoid,QString *why=nullptr);
public slots:
    //(look now: started if needed, missing, allowed and not tried yet)
    void consider();
    //(Retry: once more, whatever was tried)
    void retry();
signals:
    //(the state or the note changed; LINE for the log: what happened)
    void changed(const QString &line);
private:
    MapDatum *md;
    QProcess *proc=nullptr;
    QTimer *kill_timer=nullptr;
    State state_=State::Idle;
    QString note_,program_;
    int runs_=0;
    int timeout_ms=20*60*1000;
    bool tried=false;           //(a fetch started by itself this GUI start)
    bool enabled=true;
    bool want_model=false,want_geoid=false;
    void start(bool model,bool geoid);
    void finished();
    void fail(const QString &why);
};

#endif
