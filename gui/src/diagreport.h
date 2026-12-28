#ifndef GNSS_GUI_DIAGREPORT_H
#define GNSS_GUI_DIAGREPORT_H

//Help, "Save a diagnostic report...": one zip the user can email when
//something's wrong (the roadmap's item 5). Built here, without a display, so
//the tests can take it apart; diagdialog.h shows its file list and each file
//as it'll be saved, and the self-test.
//
//What it holds (each a file in the zip):
//  README.txt          what this is, and what was taken out or rounded
//  versions.txt        jgnss's build and git, the receiver program's and
//                      the running receiver's, Qt, the OS, the CPU (AVX2 and
//                      the rest), the memory, the GUI's folders
//  selftest.txt        the self-test's results
//  settings.txt        every setting, the secrets taken out
//  gui_log.txt         the Log tab's last lines
//  logs/receiver.log, receiver.old.log, ppp.log, ppp.old.log
//                      what the receiver and gnss_ppp printed (stdout and
//                      stderr), their first and last lines when long
//  snapshots.jsonl     the receiver's hello and its last snapshots
//  state/...           the state's text files (last_fix.txt,
//                      base_position.txt, rtk_known.txt, sbas_geo.txt), and
//                      listing.txt, its folders' files
//  nmea_tail.txt       the NMEA file's last lines, when there is one
//  ppp/RESULT_*.json   the newest PPP results
//  products.txt        the product cache: names, sizes and dates
//  rinex.txt           the RINEX folders: names only
//  devices.txt         the serial ports, SDRplay's API, USB devices (Linux)
//
//Secrets, always taken out (Scrubber), wherever they're found:
//  run/ntrip_password, run/ntrip_password_protected   the caster's password
//  run/rtk_password, run/rtk_password_protected       the corrections' (LINZ's)
//  map/lds_key, map/lds_key_protected                 the LINZ Data Service's key
//  run/ntrip_user, run/rtk_user                       the user names
//  any other key that says it's one: *_protected (DPAPI on Windows), password,
//  passwd, secret, token, key, credential, login, *_user
//  a password in More options (--ntrip-user USER:PASSWORD), a URL's user and
//  password (scheme://USER:PASSWORD@host), an Authorization header, and the
//  receiver's password variables (GNSS_NTRIP_CASTER_PASSWORD,
//  GNSS_NTRIP_USER, GNSS_NTRIP_PASSWORD)
//Each secret's value is looked for as typed, in base64 (each of the three
//alignments it can have inside a longer base64 text, so a Basic
//Authorization's user:password too), in hex (both cases), percent- and
//JSON-encoded. A secret under 3 characters (a user name under 6) is too short
//to look for everywhere without taking words out: it goes only where it's
//known to be (its setting, --ntrip-user, a URL, a header). The LINZ login
//file and .netrc are never read, nor named in a listing. The home folder is
//written "~".
//
//Positions are rounded to about 1 km unless the user asks for them exactly
//(Options::exact_positions; exact_positions_default is the default), in
//every file: latitude and longitude to 0.01 degree (a pair of them, or one
//named lat, lon, latitude or longitude; NMEA's ddmm.mmmm; degrees, minutes and
//seconds), east and north in any grid (NZTM2000's N and E, a pair of large
//numbers), ECEF (three numbers on the Earth's surface) and RTK's line from the
//base (its enu and baseline, the distance in km) to 1 km, the map's centre
//(world pixels) to 0.01. And any number near a place known to be the user's
//(the settings', the state's, the snapshots', the PPP results', the survey
//points' and any pair found in the files) is rounded in whatever form it has.
//Heights are left as they are.

#include "zipwriter.h"

#include <QByteArray>
#include <QDateTime>
#include <QList>
#include <QPointF>
#include <QSet>
#include <QString>
#include <QStringList>
#include <QVector>

#include <cmath>
#include <functional>

namespace diag {

//(the user's decision 7 in the roadmap: the report's positions exact by
//default, for the lead, or rounded. false: rounded to about 1 km unless
//"Include exact positions" is ticked; true: exact unless it's unticked.
//This one line is the default)
constexpr bool exact_positions_default=false;

//------------------------------------------------------------- the self-test

enum class Status {Ok,Warn,Fail,Info,NotRun};
//("ok", "warning", "FAILED", "-", "not run")
QString status_word(Status s);

struct Check
{
    QString id;         //(program, products, curl, disk, sdrplay, serial, linz, caster; a hook's own)
    QString name;       //(what's checked, for the page: "The product folder is writable")
    Status status=Status::NotRun;
    QString result;     //(what it found, in plain words: a line)
    QString detail;     //(more: paths, what was run; the tooltip and the report)
};

//------------------------------------------------------------- the report

//(what the window knows that the report needs)
struct Inputs
{
    QStringList gui_log;            //(the Log tab's lines, oldest first)
    QByteArray hello;               //(the receiver's hello, as it came)
    QList<QByteArray> snapshots;    //(its last snapshots, as they came, oldest first)
    QString connected_to;           //(host:port while connected; empty if not)
    bool started_here=false;        //(a receiver started from this GUI is running)
    QVector<QPointF> known;         //(places that are the user's, the survey points: x latitude, y longitude)
    QVector<Check> checks;          //(the self-test's results: selftest.txt)
    QString log_dir;                //(the receiver's and gnss_ppp's logs; empty: the GUI's cache folder)
};

struct Options
{
    bool exact_positions=exact_positions_default;
};

struct File
{
    QString name;           //(its path in the zip)
    QByteArray data;        //(as it's saved: the secrets out, the positions rounded)
    QDateTime modified;
    QString about;          //(what it is, for the list)
};

struct Report
{
    QVector<File> files;
    QStringList notes;      //(what couldn't be had, said in README.txt too)
    qint64 bytes() const;
};

//(everything gathered, each file scrubbed; a few seconds at most: the
//receiver program asked its --version and its serial ports (3 s each at most))
Report build(const Inputs &in,const Options &o=Options());
//(the zip's members)
QVector<zipwriter::Member> members(const Report &r);
//("gnss_diagnostic_20261208-0123.zip")
QString default_file_name();

//------------------------------------------------------------- the checks

//(each check this computer can answer itself, without the network: the
//receiver program, the product folder written to, curl (on Windows
//System32's), the disk space, SDRplay's API, the serial ports, the LINZ login
//(set or not, never its value); then the caster, not run (caster_untested):
//only the window's Test asks it. Then extra_checks')
QVector<Check> run_checks(const Inputs &in);
//(the caster's row before Test is pressed)
Check caster_untested();
//(the corrections' caster Test asks, host and port; empty host: none set)
void caster_address(QString &host,int &port);

//(more checks, for features that add their own, run after the built-in
//ones, locally, without the network. The hook for the roadmap's #3: RF
//health's antenna-power check registers here, reading the snapshot's rf
//object from in.snapshots; until it's built there's none)
using CheckFn=std::function<Check(const Inputs &in)>;
void add_check(const CheckFn &f);
const QVector<CheckFn> &extra_checks();

//------------------------------------------------------------- the scrubber

class Scrubber
{
public:
    //(a password, key or protected blob: taken out wherever it's found, in
    //each of forms(), when 3 characters or more)
    void add_secret(const QString &value);
    //(a user name: where it's a login, and everywhere when 6 or more)
    void add_identity(const QString &value);
    //(a place that's the user's, degrees (H, m, when known: its ECEF's)):
    //numbers near it are rounded in any form)
    void add_known(double lat,double lon,double h=qQNaN());
    //(the places in TEXT: pairs of latitude and longitude with 5 decimals or
    //more, ECEF positions, NMEA's)
    void learn(const QString &text);
    //(the home folder, written "~")
    void set_home(const QString &home);
    void set_round_positions(bool on) {round_=on;}
    bool rounds_positions() const {return round_;}
    QString text(const QString &s) const;
    QByteArray bytes(const QByteArray &utf8) const;
    //(the positions in one line rounded, alone: the secrets aren't touched)
    QString positions(const QString &line) const;
    //(the forms a secret is looked for in, longest first)
    static QStringList forms(const QString &secret);
    int known_count() const {return (int)known_.size();}
    //(rounded to about 1 km: degrees to 0.01, metres to 1000)
    static double round_degrees(double v) {return std::round(v*100.0)/100.0;}
    static double round_metres(double v) {return std::round(v/1000.0)*1000.0;}
private:
    struct Known {double lat,lon,h;};
    QVector<Known> known_;
    QSet<qint64> cells_;    //(each place once to about 1 km, which is all the sweep needs)
    QStringList secret_forms_,identity_forms_;
    QStringList homes_;
    bool round_=true;
    //(for the sweep: each known place's |lat| and |lon| (degrees), its ECEF
    //components (m) and its map centre in world pixels, sorted; made again
    //when places have been added)
    mutable bool dirty_=false;
    mutable QVector<double> deg_,ecef_,world_;
    void index() const;
    void keep(double lat,double lon,double h);
    QString secrets(QString s) const;
    QString nmea(const QString &line) const;
    QString dms(const QString &line) const;
};

//(a setting's key that holds a secret, and one that holds a user name)
bool is_secret_key(const QString &key);
bool is_identity_key(const QString &key);

}

#endif
