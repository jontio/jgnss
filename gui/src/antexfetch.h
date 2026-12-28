#ifndef GNSS_GUI_ANTEXFETCH_H
#define GNSS_GUI_ANTEXFETCH_H

//The base station's antenna calibration, for RTK. The receiver applies the
//base antenna's phase-centre offset (a GeoNet station's TRM57971.00: heights about
//6 cm) only when it's given the IGS's antenna file (--antex), which the GUI
//passes from the PPP products' cache, CACHE/antex/igs20.atx. Until 9 Dec
//that file was there only once PPP had fetched it: on a fresh install RTK
//heights were silently about 6 cm low (the user's condition for not
//correcting old heights: the calibration always applied). Now, before a
//receiver with RTK starts, a missing file is fetched here: through the PPP
//page's ATX sources (src/gnss/sources.h, CACHE/sources.conf: the same list
//gnss_ppp fetches it with), each tried in turn, one that stalls for
//stall_ms given up, and the whole within total_ms; kept only once it's read
//to its end and is an ANTEX file (an HTML page served as "200" isn't). If
//it still isn't there, warning() says so, in the log, the RTK tab and the
//RTK light's tooltip, for as long as a receiver runs RTK without it.

#include <QFile>
#include <QObject>
#include <QPointer>
#include <QSaveFile>
#include <QStringList>

#include <memory>

class QNetworkAccessManager;
class QNetworkReply;
class QTimer;

namespace antexfetch {
//CACHE/antex/igs20.atx ("" for no cache)
QString path(const QString &cache);
//(it's there: a file of at least a few kB)
bool present(const QString &cache);
//(the ATX sources' URLs (or local files) in order, the cache's sources.conf
//written from the defaults if it isn't there; ERR when there are none)
QStringList sources(const QString &cache,QString &err);
//(an ANTEX file read whole: its first line's "ANTEX VERSION / SYST", its
//header's end, and an antenna's END at its end)
bool whole(const QByteArray &head,const QByteArray &tail);
//(the receiver started with these arguments (the hello's, or the GUI's
//own) applies the base antenna's calibration: --antex is among them)
bool applied(const QString &args);
bool applied(const QStringList &args);
//(the words for it missing, for the log and the tooltips; the RTK tab's,
//HTML with its own line breaks)
QString warning();
QString warning_html();
}

class AntexFetch:public QObject
{
    Q_OBJECT
public:
    explicit AntexFetch(const QString &cache,QObject *parent=nullptr);
    ~AntexFetch() override;
    //(a stall of this long (ms) gives a source up; the whole fetch within
    //total_ms)
    int stall_ms=15000,total_ms=120000;
    void start();
    //(given up: finished(false, "cancelled"))
    void cancel();
    bool running() const {return busy;}
signals:
    //"igs20.atx: 12 of 61 MB from files.igs.org"
    void progress(const QString &text);
    //OK: the file's in the cache now; MESSAGE what happened, for the log
    void finished(bool ok,const QString &message);
private:
    QString cache;
    QStringList urls;
    int at=-1;
    bool busy=false;
    QStringList tried;
    QNetworkAccessManager *net=nullptr;
    QPointer<QNetworkReply> reply;
    std::unique_ptr<QSaveFile> out;
    QByteArray head,tail;
    qint64 got=0;
    QTimer *overall=nullptr;
    void next();
    void finish(bool ok,const QString &message);
    void abandon_reply();
};

#endif
