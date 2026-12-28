#ifndef GNSS_GUI_SERIALPROBE_H
#define GNSS_GUI_SERIALPROBE_H

//Find devices (Settings, Input): which serial ports have a GNSS module on
//them, an LC29H among them, by listening alone, and only when the user
//clicks Find devices: never by itself (the user, 9 Dec).
//
//- Nothing is ever sent: a port is opened read-only, so no device's
//  settings can be changed. Its local settings (the baud rate) are put back
//  as they were when it's closed.
//- A port the GUI's own receiver uses is skipped.
//- A port another program has open is left alone, as listening to it would
//  take its bytes from that program. Linux: one opened exclusively
//  (TIOCEXCL, as gnss_receiver opens its port) can't be opened; one in
//  another process's open files (/proc, this user's processes), with a lock
//  file (/var/lock or /run/lock's LCK..NAME) or an flock is busy; while it's
//  listened to here it's opened exclusively. Windows opens a COM port for
//  one program at a time: one in use can't be opened, and is said busy.
//- Each is listened to at the LC29H's baud rates, as the receiver tries them
//  (115200, 460800, 921600, 230400, 38400, 9600), a little over a second
//  each, until NMEA or RTCM 3 is heard; one that sends nothing at all at the
//  first is said to be silent at once.
//
//"LC29H on /dev/ttyUSB0 at 115200". Tested with pseudo terminals only.

#include <QList>
#include <QString>
#include <QStringList>
#include <QVector>

namespace serialprobe {

//what a port's bytes are
struct Heard
{
    int nmea=0;          //NMEA sentences, their checksums good
    int rtcm=0;          //RTCM 3 messages, their CRCs good
    int quectel=0;       //Quectel's and Airoha's own sentences ($PQTM..., $PAIR...)
    bool dual=false;     //a GSV with a second band's signal (NMEA 4.11: GPS L5, Galileo E5a, BeiDou B2a)
    bool rtcm_l5=false;  //an MSM with L5, E5a or B2a's signal
    qint64 bytes=0;
};
Heard listen(const QByteArray &bytes);
//(GNSS heard: NMEA or RTCM 3)
bool is_gnss(const Heard &h);
//"an LC29H", "a GNSS module sending NMEA (L1 and L5)", "RTCM 3 messages",
//"" if nothing GNSS
QString what(const Heard &h);
//(it's an LC29H, or may be: a Quectel/Airoha module, or one sending L1 and
//L5 (NMEA or RTCM), as the receiver sets an LC29H up)
bool lc29h(const Heard &h);

struct Port
{
    QString name;
    QString state;       //"found", "silent", "other" (bytes, not GNSS), "busy", "skipped", "error"
    int baud=0;          //where it was heard
    Heard heard;
    QString text;        //"LC29H on /dev/ttyUSB0 at 115200", "/dev/ttyUSB1: in use by another program: left alone"
};

//the baud rates, in the order they're tried (the receiver's)
const QList<int> &bauds();
//(Linux: another process has NAME open, or a lock file or flock says so;
//WHY which)
bool busy_elsewhere(const QString &name,QString *why=nullptr);
//(the same port: /dev/serial/by-id's names and /dev/ttyUSB0 alike)
bool same_port(const QString &a,const QString &b);
//listen to one port, read-only, at BAUDS in turn, MS at each
Port probe(const QString &name,const QList<int> &bauds,int ms=1200);
//every port in NAMES (SKIP: the GUI's own receiver's, left alone)
QVector<Port> probe_all(const QStringList &names,const QStringList &skip,int ms=1200);
//(how many ports have been listened to since the program started: the
//tests' proof that nothing listens by itself)
int probes_run();

}

#endif
