#ifndef GNSS_GUI_NTRIPTEST_H
#define GNSS_GUI_NTRIPTEST_H

//The Corrections page's "Test the login": is the caster there, is the
//mount point in its list, does it take the user and password, and does the
//stream come? In two connections, as the receiver's own would go:
//  1. the caster's sourcetable (GET /, as Get the list asks: no login, which
//     anyone can have), to see the mount point is in it;
//  2. the request the receiver itself sends for the mount point
//     (NtripClient::session's: NTRIP 2, else NTRIP 1, the user and password
//     in its Basic Authorization header, as the receiver sends them), its
//     answer read, and a few seconds of what it sends counted (RTCM 3's
//     message numbers); then it's closed.
//Nothing else goes to the caster: no position (no GGA, whatever the page
//says), nothing more about this computer. The password goes only into that
//request's header, as the receiver's does; it's never in the words the
//test gives back (scrub, in case a caster's answer echoed it), never logged
//and never printed.
//The parsing is ntriptest's, without a display or a network (the
//gnss_gui_ux_tests); NtripLoginTest drives it with Qt's sockets.

#include <QByteArray>
#include <QList>
#include <QMap>
#include <QObject>
#include <QString>
#include <QVector>

class QTcpSocket;
class QTimer;

namespace ntriptest {

//the sourcetable's request (Get the list's) and the receiver's own for a
//mount point (NTRIP 2 or 1; no Authorization header without a user)
QByteArray sourcetable_request(const QString &host,int port);
QByteArray mount_request(const QString &host,const QString &mount,const QString &user,const QString &password,int version);

//a sourcetable's STR lines
struct Mount
{
    QString name,identifier,format,details,systems,country;
    double lat=0,lon=0;
    bool nmea=false;            //(it wants the antenna's position, a GGA)
    QString authentication;     //(N none, B basic, D digest)
};
QVector<Mount> parse_sourcetable(const QByteArray &text);

//an answer's header, as NtripClient::session reads it
struct Head
{
    bool complete=false;        //(all of it's come)
    bool icy=false;             //(NTRIP 1's "ICY 200 OK")
    int code=0;                 //(the HTTP status; 200 for ICY)
    QString first;              //(its first line)
    bool sourcetable=false;     //(the caster's list instead of the stream: no such mount point)
    bool chunked=false;
    int body=-1;                //(where what follows the header starts)
};
Head parse_head(const QByteArray &got);

//NTRIP 2's chunked data, the chunks' bytes (ok false: cut short, what there was)
QByteArray dechunk(const QByteArray &body,bool *ok=nullptr);

//RTCM 3: the message numbers of the whole frames whose CRC checks
struct Rtcm
{
    QMap<int,int> types;        //(number: frames of it)
    int frames=0,bad=0;
};
Rtcm count_rtcm(const QByteArray &data);
//"1006 1033 1074 1084 1094 1124 1230"
QString types_text(const Rtcm &r);

//(a text with anything of the password in it cut out: the password itself
//and the Authorization header's encoding of it)
QString scrub(QString text,const QString &user,const QString &password);

enum class Verdict
{
    Works,      //(the login was taken, and the stream came)
    Quiet,      //(the login was taken, nothing came in the seconds listened)
    NoMount,    //(no such mount point: not in its list, or it sent its list)
    BadLogin,   //(401 or 403 with a user)
    NoLogin,    //(401 or 403 with none)
    NoChoice,   //(the caster answers; no mount point chosen to test)
    Offline,    //(no answer in time)
    Refused,    //(nothing listening there)
    NotFound,   //(the name doesn't resolve)
    NotNtrip,   //(an answer that isn't NTRIP)
    Other       //(refused for another reason: its status line)
};
struct Result
{
    Verdict verdict=Verdict::Other;
    QString text;               //(plain words, a line or two)
    QString detail;             //(more, for a tooltip)
    bool good() const {return (verdict==Verdict::Works)||(verdict==Verdict::Quiet);}
};

}

class NtripLoginTest:public QObject
{
    Q_OBJECT
public:
    struct Params
    {
        QString host;
        int port=2101;
        QString mount,user,password;
        int connect_ms=8000;    //(to connect, as Get the list waits)
        int answer_ms=15000;    //(the answer's header: the receiver waits 15 s)
        int listen_ms=3000;     //(the stream, counted this long)
        bool keep_sent=false;   //(the tests: what was sent kept, sent())
    };
    explicit NtripLoginTest(QObject *parent=nullptr);
    ~NtripLoginTest() override;
    void start(const Params &p);
    void cancel();
    bool running() const {return stage!=Stage::Idle;}
    //(keep_sent: each connection's bytes as they were sent)
    QList<QByteArray> sent() const {return sent_;}
signals:
    void progress(const QString &text);
    void finished(const ntriptest::Result &r);
private:
    enum class Stage {Idle,Table,Mount,Listen};
    Params p;
    Stage stage=Stage::Idle;
    int version=2;
    QTcpSocket *sock=nullptr;
    QTimer *timer=nullptr;
    QByteArray got;
    bool connected=false;
    int table_mounts=-1;        //(mount points in its list; -1 not read)
    ntriptest::Mount mount_info;
    bool mount_listed=false;
    ntriptest::Head head;
    QList<QByteArray> sent_;
    void open(Stage s);
    void send(const QByteArray &b);
    void on_connected();
    void on_data();
    void on_closed();
    void on_timeout();
    void on_error();
    void table_done();
    void mount_head();
    void listen_done();
    void finish(ntriptest::Verdict v,const QString &text,const QString &detail=QString());
    void drop_socket();
    QString where() const;
};

#endif
