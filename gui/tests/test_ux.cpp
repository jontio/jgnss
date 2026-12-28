//gnss_gui_ux_tests: the daily-use pieces without a display (ctest,
//offscreen): Test the login against a caster made here (QTcpServer, on
//127.0.0.1: the sourcetable, a login taken with an RTCM stream, a wrong
//password, no login, a mount point that isn't there, one that sends
//nothing, nothing listening, a name that doesn't resolve, a caster that
//never answers), every request byte for byte the receiver's, nothing else
//sent and the password in none of the words; the answers' parsing (the
//header, NTRIP 2's chunks, RTCM 3's frames and CRC); the Getting a fix
//steps over a cold start, RTK float and fixed, an LC29H's own test, a
//restart and a receiver joined late, the base too far to fix (the distance
//guard's float only, in the words and the JSON); which Settings page puts a failed
//start right; the PPP day that's over by its GPS day; and Get started's
//words for the input and the corrections (never the password).

#include "antexfetch.h"
#include "cards.h"
#include "fixprogress.h"
#include "ntriptest.h"
#include "pppauto.h"
#include "receiversettings.h"
#include "starthelp.h"

#include "../../src/gnss/sources.h"

#include <QApplication>
#include <QDir>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QEventLoop>
#include <QHostAddress>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QSettings>
#include <QStandardPaths>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTemporaryDir>
#include <QTimeZone>
#include <QTimer>
#include <QToolButton>

#include <cmath>
#include <cstdio>

static int failures=0;

#define CHECK(c) do{\
    if(!(c)){std::fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#c);++failures;}\
}while(0)

static void check_text(const QString &got,const QString &want,const char *what)
{
    if(got==want)return;
    ++failures;
    std::fprintf(stderr,"FAIL %s:\n  got  %s\n  want %s\n",what,qPrintable(got),qPrintable(want));
}

//------------------------------------------------------------ RTCM frames

static quint32 crc24q(const QByteArray &d)
{
    quint32 crc=0;
    for(char ch:d)
    {
        crc^=(quint32)(uchar)ch<<16;
        for(int k=0;k<8;k++)
        {
            crc<<=1;
            if(crc&0x1000000)crc^=0x1864CFB;
        }
    }
    return crc&0xFFFFFF;
}

//(a frame of message TYPE, its body N bytes)
static QByteArray frame(int type,int n=20,bool bad_crc=false)
{
    QByteArray m(n,'\x55');
    m[0]=(char)(type>>4);
    m[1]=(char)(((type&0x0F)<<4)|(m[1]&0x0F));
    QByteArray f;
    f.append((char)0xD3);
    f.append((char)((n>>8)&0x03));
    f.append((char)(n&0xFF));
    f+=m;
    quint32 c=crc24q(f);
    if(bad_crc)c^=1;
    f.append((char)(c>>16));
    f.append((char)(c>>8));
    f.append((char)c);
    return f;
}

static QByteArray chunked(const QByteArray &b)
{
    return QByteArray::number(b.size(),16)+"\r\n"+b+"\r\n";
}

static void test_parsing()
{
    using namespace ntriptest;
    //the receiver's requests, byte for byte (src/app/ntrip_client.cpp)
    check_text(QString::fromLatin1(mount_request("caster.example","AUCK00NZL0","user","secret",2)),
               "GET /AUCK00NZL0 HTTP/1.1\r\nHost: caster.example\r\nNtrip-Version: Ntrip/2.0\r\nUser-Agent: NTRIP gnss_receiver/1.0\r\n"
               "Authorization: Basic dXNlcjpzZWNyZXQ=\r\nConnection: close\r\n\r\n","NTRIP 2's request");
    check_text(QString::fromLatin1(mount_request("caster.example","AUCK00NZL0","user","secret",1)),
               "GET /AUCK00NZL0 HTTP/1.0\r\nUser-Agent: NTRIP gnss_receiver/1.0\r\nAuthorization: Basic dXNlcjpzZWNyZXQ=\r\n\r\n","NTRIP 1's request");
    CHECK(!mount_request("h","M",QString(),QString(),2).contains("Authorization"));
    check_text(QString::fromLatin1(sourcetable_request("caster.example",2101)),
               "GET / HTTP/1.1\r\nHost: caster.example:2101\r\nNtrip-Version: Ntrip/2.0\r\nUser-Agent: NTRIP jgnss\r\nConnection: close\r\n\r\n",
               "the sourcetable's request (Get the list's)");
    //answers
    Head h=parse_head("ICY 200 OK\r\n\xD3");
    CHECK(h.complete&&h.icy&&(h.code==200)&&(h.body==12));
    h=parse_head("ICY 200 OK");
    CHECK(!h.complete);
    h=parse_head("HTTP/1.1 200 OK\r\nNtrip-Version: Ntrip/2.0\r\nContent-Type: gnss/data\r\nTransfer-Encoding: chunked\r\n\r\nxx");
    CHECK(h.complete&&!h.icy&&(h.code==200)&&h.chunked&&!h.sourcetable&&(h.body>0));
    h=parse_head("HTTP/1.1 200 OK\r\nContent-Type: gnss/sourcetable\r\n\r\nSTR;A;");
    CHECK(h.complete&&h.sourcetable);
    h=parse_head("SOURCETABLE 200 OK\r\nServer: x\r\n");
    CHECK(h.complete&&h.sourcetable);
    h=parse_head("HTTP/1.0 401 Unauthorized\r\nWWW-Auth");
    CHECK(h.complete&&(h.code==401));
    h=parse_head("HTTP/1.1 200 OK\r\nContent-Type: gnss/data\r\n");
    CHECK(!h.complete);
    //NTRIP 2's chunks
    bool ok=false;
    CHECK(dechunk("5\r\nhello\r\n3\r\nabc\r\n0\r\n\r\n",&ok)=="helloabc");
    CHECK(ok);
    CHECK(dechunk("5\r\nhello\r\n8\r\nabc",&ok)=="helloabc");
    CHECK(!ok);
    //RTCM 3: whole frames whose CRC checks, by number
    //(junk, a preamble that isn't one, a frame whose CRC fails)
    QByteArray s="junk"+frame(1005)+frame(1077,60)+QByteArray("\x00\xD3\x01",3)+frame(1077,33)+frame(1094,40,true)+frame(1230,8);
    const Rtcm r=count_rtcm(s);
    CHECK((r.frames==4)&&(r.types.value(1005)==1)&&(r.types.value(1077)==2)&&(r.types.value(1230)==1)&&!r.types.contains(1094)&&(r.bad>=1));
    check_text(types_text(r),"1005 1077 1230","the types' words");
    //the sourcetable
    const QVector<Mount> m=parse_sourcetable("SOURCETABLE 200 OK\r\n\r\nSTR;AUCK00NZL0;Whangaparaoa;RTCM 3.3;1006(10),1077(1);2;GPS+GLO+GAL+BDS+QZS;"
                                             "LINZ;NZL;-36.60;174.83;0;0;Trimble;none;B;N;9600;\r\n"
                                             "STR;VRS;Network;RTCM 3.2;1077;2;GPS;NET;NZL;-37.00;175.00;1;1;x;none;B;N;0;\r\nENDSOURCETABLE\r\n");
    CHECK((m.size()==2)&&(m[0].name=="AUCK00NZL0")&&(m[0].identifier=="Whangaparaoa")&&!m[0].nmea&&(m[0].authentication=="B")&&m[1].nmea);
    //never the password
    const QString enc=QString::fromLatin1(QByteArray("user:secret").toBase64());
    const QString sc=scrub("a secret and "+enc+" here","user","secret");
    CHECK(!sc.contains("secret")&&!sc.contains(enc));
}

//------------------------------------------------------------ a caster here

//(what the caster made for the tests sends: a request's first line and its
//Authorization header decide)
class FakeCaster:public QObject
{
public:
    QTcpServer server;
    bool silent=false;              //(it takes the connection, and never answers)
    QList<QByteArray> requests;     //(each connection's bytes)
    explicit FakeCaster(QObject *parent=nullptr):QObject(parent)
    {
        server.listen(QHostAddress::LocalHost,0);
        connect(&server,&QTcpServer::newConnection,this,[this]
        {
            while(QTcpSocket *s=server.nextPendingConnection())
            {
                const int k=requests.size();
                requests<<QByteArray();
                connect(s,&QTcpSocket::readyRead,this,[this,s,k]
                {
                    requests[k]+=s->readAll();
                    if(!requests[k].contains("\r\n\r\n")||silent)return;
                    answer(s,requests[k]);
                });
                connect(s,&QTcpSocket::disconnected,s,&QObject::deleteLater);
            }
        });
    }
    quint16 port() const {return server.serverPort();}
    void answer(QTcpSocket *s,const QByteArray &req)
    {
        const QByteArray table="STR;GOOD;Good Station;RTCM 3.3;1006(10),1077(1);2;GPS+GAL;X;NZL;-37.00;174.75;0;0;x;none;B;N;9600;\r\n"
                               "STR;QUIET;Quiet Station;RTCM 3.3;1077(1);2;GPS;X;NZL;-37.10;174.90;1;0;x;none;B;N;9600;\r\nENDSOURCETABLE\r\n";
        const QByteArray first=req.left(req.indexOf("\r\n"));
        const bool good_login=req.contains("Authorization: Basic "+QByteArray("user:secret").toBase64()+"\r\n");
        //(the login as it came: echoed back in a refusal, to see the test's
        //words never carry it)
        QByteArray login;
        {
            const int a=req.indexOf("Authorization: Basic ");
            if(a>=0)
            {
                const int e=req.indexOf("\r\n",a);
                login=QByteArray::fromBase64(req.mid(a+21,e-a-21));
            }
        }
        if(first.startsWith("GET / "))
        {
            s->write("HTTP/1.1 200 OK\r\nContent-Type: gnss/sourcetable\r\nConnection: close\r\n\r\n"+table);
            s->disconnectFromHost();
            return;
        }
        if(!first.startsWith("GET /GOOD ")&&!first.startsWith("GET /QUIET "))
        {
            s->write("HTTP/1.1 200 OK\r\nContent-Type: gnss/sourcetable\r\nConnection: close\r\n\r\n"+table);
            s->disconnectFromHost();
            return;
        }
        if(!good_login)
        {
            s->write(QByteArray("HTTP/1.1 401 Unauthorized")+(login.isEmpty()?QByteArray():" for "+login)+
                     "\r\nWWW-Authenticate: Basic realm=\"x\"\r\nConnection: close\r\n\r\n");
            s->disconnectFromHost();
            return;
        }
        s->write("HTTP/1.1 200 OK\r\nNtrip-Version: Ntrip/2.0\r\nContent-Type: gnss/data\r\nTransfer-Encoding: chunked\r\nConnection: close\r\n\r\n");
        if(first.startsWith("GET /GOOD "))s->write(chunked(frame(1006,21)+frame(1077,80))+chunked(frame(1077,70)+frame(1230,8)));
    }
};

//(the test run to its end; the result, and what was sent)
static ntriptest::Result run_test(const NtripLoginTest::Params &p,QList<QByteArray> *sent=nullptr,QStringList *progress=nullptr)
{
    NtripLoginTest t;
    ntriptest::Result out;
    bool done=false;
    QEventLoop loop;
    QObject::connect(&t,&NtripLoginTest::finished,&loop,[&](const ntriptest::Result &r){out=r;done=true;loop.quit();});
    QObject::connect(&t,&NtripLoginTest::progress,&loop,[&](const QString &x){if(progress)*progress<<x;});
    QTimer guard;
    guard.setSingleShot(true);
    QObject::connect(&guard,&QTimer::timeout,&loop,&QEventLoop::quit);
    guard.start(30000);
    NtripLoginTest::Params q=p;
    q.keep_sent=true;
    t.start(q);
    if(!done)loop.exec();
    if(!done)std::fprintf(stderr,"  (the test didn't finish in 30 s)\n");
    if(sent)*sent=t.sent();
    return out;
}

static bool no_password(const ntriptest::Result &r)
{
    const QString enc=QString::fromLatin1(QByteArray("user:secret").toBase64());
    return !r.text.contains("secret")&&!r.detail.contains("secret")&&!r.text.contains(enc)&&!r.detail.contains(enc);
}

static void test_login_live()
{
    using namespace ntriptest;
    FakeCaster c;
    CHECK(c.server.isListening());
    NtripLoginTest::Params p;
    p.host="127.0.0.1";
    p.port=c.port();
    p.user="user";
    p.password="secret";
    p.listen_ms=1500;
    p.connect_ms=3000;
    p.answer_ms=3000;
    //the login taken, the stream counted
    {
        p.mount="GOOD";
        QList<QByteArray> sent;
        QStringList prog;
        const Result r=run_test(p,&sent,&prog);
        CHECK(r.verdict==Verdict::Works);
        CHECK(r.text.contains("1006 1077 1230"));
        CHECK(no_password(r));
        //(byte for byte: the sourcetable's request, then the receiver's)
        CHECK((sent.size()==2)&&(sent.value(0)==sourcetable_request("127.0.0.1",c.port()))&&
              (sent.value(1)==mount_request("127.0.0.1","GOOD","user","secret",2)));
        CHECK(!sent.join().contains("GGA"));
        CHECK(!prog.join(' ').contains("secret"));
        std::printf("  login taken: %s\n",qPrintable(r.text));
    }
    //a wrong password: refused, said; the caster's answer echoes the login,
    //and the words never carry it
    {
        p.mount="GOOD";
        p.password="Wr0ngPass";
        const Result r=run_test(p);
        CHECK(r.verdict==Verdict::BadLogin);
        CHECK(!r.text.contains("Wr0ngPass")&&!r.detail.contains("Wr0ngPass"));
        CHECK(r.text.contains("401"));
        p.password="secret";
        std::printf("  wrong password: %s\n",qPrintable(r.text));
    }
    //no login at all
    {
        NtripLoginTest::Params q=p;
        q.mount="GOOD";
        q.user.clear();
        q.password.clear();
        const Result r=run_test(q);
        CHECK(r.verdict==Verdict::NoLogin);
    }
    //a mount point that isn't in its list: the login isn't sent
    {
        p.mount="NOPE";
        QList<QByteArray> sent;
        const Result r=run_test(p,&sent);
        CHECK(r.verdict==Verdict::NoMount);
        CHECK((sent.size()==1)&&!sent.join().contains("Authorization"));
        std::printf("  no such mount: %s\n",qPrintable(r.text));
        p.mount="good";
        const Result r2=run_test(p);
        CHECK((r2.verdict==Verdict::NoMount)&&r2.text.contains("case sensitive"));
    }
    //none chosen: the caster answers, and how many it has
    {
        p.mount.clear();
        const Result r=run_test(p);
        CHECK((r.verdict==Verdict::NoChoice)&&r.text.contains("2 mount points"));
    }
    //taken, and nothing comes: a mount that wants a GGA, which isn't sent
    {
        p.mount="QUIET";
        p.listen_ms=800;
        const Result r=run_test(p);
        CHECK((r.verdict==Verdict::Quiet)&&r.text.contains("GGA"));
        std::printf("  quiet mount: %s\n",qPrintable(r.text));
        p.listen_ms=1500;
    }
    //a caster that takes the connection and never answers
    {
        FakeCaster mute;
        mute.silent=true;
        NtripLoginTest::Params q=p;
        q.port=mute.port();
        q.mount="GOOD";
        q.answer_ms=800;
        QElapsedTimer el;
        el.start();
        const Result r=run_test(q);
        //(no list in time, then no answer to the mount's request either)
        CHECK(r.verdict==Verdict::Offline);
        CHECK(el.elapsed()<10000);
    }
    //nothing listening
    {
        quint16 dead=0;
        {
            QTcpServer s;
            s.listen(QHostAddress::LocalHost,0);
            dead=s.serverPort();
        }
        NtripLoginTest::Params q=p;
        q.port=dead;
        q.mount="GOOD";
        const Result r=run_test(q);
        CHECK(r.verdict==Verdict::Refused);
        std::printf("  nothing listening: %s\n",qPrintable(r.text));
    }
    //a name that doesn't resolve (.invalid never does)
    {
        NtripLoginTest::Params q=p;
        q.host="caster.example.invalid";
        q.mount="GOOD";
        q.connect_ms=8000;
        const Result r=run_test(q);
        CHECK((r.verdict==Verdict::NotFound)||(r.verdict==Verdict::Offline));
        std::printf("  no such name: %s\n",qPrintable(r.text));
    }
}

//------------------------------------------------------------ the steps

static SatInfo sat(const QString &id,int state,const QString &eph=QString())
{
    SatInfo s;
    s.id=id;
    s.sys=id.at(0);
    s.state=state;
    s.cn0=40;
    s.eph=eph;
    return s;
}

static void test_stages()
{
    FixStages st;
    Snapshot s;
    s.fs=8e6;
    s.lost=0;
    s.behind=0;
    //searching: nothing yet
    s.t=10;
    st.update(s);
    CHECK(st.started()&&(st.current()==FixStages::Search)&&!st.complete());
    CHECK(st.stages()[FixStages::Search].state==FixStage::Active);
    CHECK(st.stages()[FixStages::Search].detail.contains("no samples lost"));
    check_text(st.headline(),"Getting a fix: searching the sky","the headline while searching");
    //(RTK off: one line saying so, with Corrections' page)
    CHECK((st.stages()[FixStages::Float].state==FixStage::Off)&&(st.stages()[FixStages::Float].page==4));
    //three minutes and nothing: a question about the antenna, with Input's page
    {
        FixStages q;
        Snapshot n=s;
        n.t=10;
        q.update(n);
        n.t=200;
        q.update(n);
        CHECK((q.stages()[FixStages::Search].state==FixStage::Problem)&&(q.stages()[FixStages::Search].page==0));
    }
    //two found
    s.t=40;
    s.sats={sat("G07",2),sat("E11",1)};
    st.update(s);
    CHECK(st.stages()[FixStages::Search].state==FixStage::Done);
    CHECK(st.stages()[FixStages::Search].at==40);
    CHECK((st.current()==FixStages::Sats)&&st.stages()[FixStages::Sats].detail.contains("a position needs 4"));
    //six, two with an ephemeris
    s.t=50;
    s.sats={sat("G07",3,"decoded"),sat("G08",2),sat("G09",2),sat("E11",3,"state"),sat("E12",2),sat("C19",2),sat("S22",3)};
    st.update(s);
    CHECK(st.stages()[FixStages::Sats].state==FixStage::Done);
    CHECK(st.stages()[FixStages::Sats].detail.contains("GPS 3")&&st.stages()[FixStages::Sats].detail.contains("Galileo 2"));
    CHECK((st.current()==FixStages::Eph)&&st.stages()[FixStages::Eph].detail.startsWith("2 of the 4 needed"));
    //all with an ephemeris: working out the position
    s.t=80;
    for(SatInfo &x:s.sats){x.state=3;if(x.eph.isEmpty())x.eph="decoded";}
    st.update(s);
    CHECK(st.stages()[FixStages::Eph].state==FixStage::Done);
    CHECK((st.current()==FixStages::Position)&&st.stages()[FixStages::Position].detail.startsWith("working it out"));
    //the first position: done (RTK off)
    s.t=95;
    s.fix.ok=true;
    s.fix.first_fix=93;
    s.fix.used_g=3;
    s.fix.used_e=2;
    s.fix.hdop=1.2;
    st.update(s);
    CHECK(st.complete()&&st.has_position());
    CHECK(st.stages()[FixStages::Position].at==93);
    check_text(st.headline(),"A position 1 min 33 s in","the headline with a position");
    //RTK on: the caster refused
    s.t=100;
    s.rtk.have=true;
    s.rtk.caster_state="refused: waiting 5 minutes";
    s.rtk.mode="none";
    st.update(s);
    CHECK(!st.complete()&&(st.current()==FixStages::Float));
    CHECK((st.stages()[FixStages::Float].state==FixStage::Problem)&&(st.stages()[FixStages::Float].page==4));
    //connected, the SDR's RTK float: the ratio and what it needs
    s.t=130;
    s.rtk.caster_state="connected";
    s.rtk.connected=true;
    s.rtk.bytes=24000;
    s.rtk.mode="float";
    s.rtk.age=1.2;
    s.rtk.says_current=true;
    s.rtk.current=true;
    s.rtk.ratio=1.7;
    s.rtk.need=3;
    s.rtk.sats=12;
    s.rtk.dd=18;
    st.update(s);
    CHECK(st.stages()[FixStages::Float].state==FixStage::Done);
    CHECK(st.stages()[FixStages::Float].at==130);
    CHECK((st.current()==FixStages::Fixed)&&st.stages()[FixStages::Fixed].detail.contains("ratio 1.7 (it fixes from 3)"));
    //an LC29H's: its own test, the chance its best is wrong against the most it fixes at
    {
        RtkInfo r=s.rtk;
        r.need=qQNaN();
        r.says_post=true;
        r.post_fail=3.12e-3;
        r.post_need=1e-3;
        check_text(FixStages::test_words(r,true,true),"1 in 320 wrong (needs 1 in 1,000 or better)","an LC29H's test, short");
        CHECK(FixStages::test_words(r,true).contains("1 in 320")&&!FixStages::test_words(r,true).contains("ratio"));
        //(a set too small for its test: the chance said as what it is)
        r.post_n=16;
        r.dd=13;
        check_text(FixStages::test_words(r,true,true),"needs 16 phases (13)","an LC29H's test, too few phases");
        CHECK(FixStages::test_words(r,true).contains("1 in 320")&&FixStages::test_words(r,true).contains("16 phases"));
        r.dd=18;
        check_text(FixStages::test_words(r,true,true),"1 in 320 wrong (needs 1 in 1,000 or better)","an LC29H's test, enough phases");
        r.post_fail=qQNaN();
        CHECK(FixStages::test_words(r,true,true)=="not tried this second");
        //(from a receiver that doesn't say: what it goes by, the ratio beside)
        RtkInfo o=s.rtk;
        o.need=qQNaN();
        o.ratio=4.1;
        CHECK(FixStages::test_words(o,true).contains("coherence")&&FixStages::test_words(o,true).contains("4.1"));
    }
    //fixed
    s.t=160;
    s.rtk.mode="fixed";
    s.rtk.first_fix=155;
    s.rtk.fixed_dd=18;
    st.update(s);
    CHECK(st.complete());
    CHECK(st.stages()[FixStages::Fixed].at==155);
    check_text(st.headline(),"RTK fixed 2 min 35 s in","the headline once fixed");
    //the receiver started again: from the start
    s.t=2;
    s.sats.clear();
    s.fix=FixInfo();
    s.rtk=RtkInfo();
    st.update(s);
    CHECK((st.current()==FixStages::Search)&&!std::isfinite(st.stages()[FixStages::Search].at));
    //joined late, already fixed: the steps done, when unknown but the receiver's own
    {
        FixStages late;
        Snapshot j;
        j.t=3600;
        j.sats={sat("G01",3,"decoded"),sat("G02",3,"decoded"),sat("G03",3,"decoded"),sat("G04",3,"decoded")};
        j.fix.ok=true;
        j.fix.first_fix=40;
        late.update(j);
        CHECK(late.complete()&&!std::isfinite(late.stages()[FixStages::Search].at)&&(late.stages()[FixStages::Position].at==40));
    }
    //float only by choice: nothing to wait for past the float
    {
        FixStages fo;
        Snapshot f=s;
        f.t=50;
        f.fix.ok=true;
        f.rtk.have=true;
        f.rtk.mode="float";
        f.rtk.age=1;
        f.rtk.says_current=true;
        f.rtk.current=true;
        f.rtk.connected=true;
        f.rtk.bytes=1000;
        f.rtk.says_float_only=true;
        f.rtk.float_only=true;
        fo.update(f);
        CHECK(fo.complete()&&(fo.stages()[FixStages::Fixed].state==FixStage::Off));
    }
    //the base too far to fix (the distance guard): float only, said with the
    //distance and the limit, the Corrections page linked; nothing to wait for
    {
        FixStages far;
        Snapshot f=s;
        f.t=50;
        f.fix.ok=true;
        f.rtk.have=true;
        f.rtk.mode="float";
        f.rtk.age=1;
        f.rtk.says_current=true;
        f.rtk.current=true;
        f.rtk.connected=true;
        f.rtk.bytes=1000;
        f.rtk.dd=14;
        f.rtk.says_limit=true;
        f.rtk.too_far=true;
        f.rtk.limit_km=10;
        f.rtk.resume_km=9;
        f.rtk.bands=1;
        f.rtk.base_km=25.04;
        far.update(f);
        const FixStage &x=far.stages()[FixStages::Fixed];
        CHECK(far.complete()&&(x.state==FixStage::Off)&&(x.page==4));
        check_text(x.detail,"not tried: float only: the base 25.0 km away, over the 10 km limit for one band. A fix that far could be metres out: "
                            "a nearer base fixes (Settings, Corrections)","the fix step, the base too far");
        check_text(far.headline(),"RTK float: the base is too far to fix","the headline, the base too far");
        check_text(f.rtk.kinematic_advice(),"float only: the base 25.0 km away, over the 10 km limit for one band: a nearer base fixes (Settings, Corrections)",
                   "the advice, the base too far");
        check_text(f.rtk.far_words(true),"the base 25.0 km away: too far to fix","the short words, the base too far");
        //(and an LC29H's test needing more phases than there are, a base that
        //lacks a band it tracks: both reasons said)
        {
            FixStages both;
            Snapshot b=f;
            b.rtk.says_post=true;
            b.rtk.post_need=1e-3;
            b.rtk.post_n=18;
            b.rtk.dd=14;
            both.update(b);
            const QString d=both.stages()[FixStages::Fixed].detail;
            CHECK(d.contains("over the 10 km limit for one band")&&d.contains("Its test would also need 18 phases in a set, 14 now"));
        }
        //(back under the limit but not yet where it fixes again: said so)
        f.rtk.base_km=9.6;
        check_text(f.rtk.far_words(),"float only: the base 9.6 km away, not yet back within 9 km (the limit 10 km for one band)","the words inside the limit, not yet back");
        //(two bands' limit; and once it's near enough, the steps as before)
        f.rtk.bands=2;
        f.rtk.limit_km=15;
        f.rtk.base_km=31.0;
        CHECK(f.rtk.far_words().contains("over the 15 km limit for two bands"));
        f.rtk.too_far=false;
        far.update(f);
        CHECK(!far.complete()&&(far.current()==FixStages::Fixed)&&(far.stages()[FixStages::Fixed].state==FixStage::Active));
        CHECK(f.rtk.far_words().isEmpty());
        //(from a receiver that doesn't say: as before)
        Snapshot o=f;
        o.rtk.says_limit=false;
        o.rtk.too_far=true;
        CHECK(o.rtk.far_words().isEmpty()&&o.rtk.kinematic_advice().isEmpty());
    }
    //(the receiver's JSON: the limit read)
    {
        const QByteArray j="{\"type\":\"snapshot\",\"t\":12,\"rtk\":{\"mode\":\"float\",\"t\":12,\"age\":1.0,\"current\":true,\"limit\":"
                           "{\"km\":10.0,\"resume_km\":9.0,\"bands\":1,\"base_km\":25.04,\"too_far\":true},\"base\":{\"name\":\"AUCK\"}}}";
        const Snapshot q=Snapshot::from_json(QJsonDocument::fromJson(j).object());
        CHECK(q.rtk.have&&q.rtk.says_limit&&q.rtk.too_far&&(q.rtk.limit_km==10)&&(q.rtk.resume_km==9)&&(q.rtk.bands==1)&&(std::abs(q.rtk.base_km-25.04)<1e-9));
        const QByteArray o="{\"type\":\"snapshot\",\"t\":12,\"rtk\":{\"mode\":\"float\",\"t\":12,\"age\":1.0,\"base\":{\"name\":\"AUCK\"}}}";
        const Snapshot q0=Snapshot::from_json(QJsonDocument::fromJson(o).object());
        CHECK(q0.rtk.have&&!q0.rtk.says_limit&&!q0.rtk.too_far);
    }
    //the words
    check_text(FixStages::odds(3.12e-3),"1 in 320","odds");
    check_text(FixStages::odds(7e-4),"1 in 1,400","odds");
    check_text(FixStages::odds(1e-3),"1 in 1,000","odds");
    check_text(FixStages::odds(0.6),"1 in 2 or worse","odds");
    check_text(FixStages::odds(1e-7),"under 1 in a million","odds");
    check_text(FixStages::clock(47),"47 s","clock");
    check_text(FixStages::clock(72),"1 min 12 s","clock");
    check_text(FixStages::clock(3900),"1 h 05 min","clock");
    //(the panel shows them: a problem's Settings link)
    {
        FixProgressPanel panel;
        FixStages q;
        Snapshot n;
        n.t=5;
        n.rtk.have=true;
        n.rtk.caster_state="refused: trying again";
        q.update(n);
        panel.show_stages(q);
        bool link=false;
        for(QLabel *l:panel.findChildren<QLabel *>())if(l->text().contains("href='settings:4'"))link=true;
        CHECK(link);
    }
}

//(when the Sky tab's cards show: Get started never by itself (the user, 9
//Dec: not even at the first start, with nothing running, nor on a click on
//the status bar), only from Help, Get started; then over the Map tab's map
//too, and put away by Hide; Getting a fix from a connection's first
//snapshot, gone once all done, back for a while on a click, not at all for
//a receiver joined that had got there, closed until the receiver starts
//again)
static void test_skycards()
{
    QWidget host,map_host;
    host.resize(900,700);
    map_host.resize(1000,600);
    host.show();
    map_host.show();
    //(a first start: no settings at all, nothing running, for longer than
    //the old 2.5 s wait: no card)
    QSettings().clear();
    SkyCards c(&host);
    c.done_tail_ms=0;
    c.set_connected(false);
    c.set_started_here(false);
    {
        QEventLoop wait;
        QTimer::singleShot(3200,&wait,&QEventLoop::quit);
        wait.exec();
    }
    c.update();
    CHECK(c.get_started()->isHidden()&&c.progress()->isHidden());
    //(a click on the status bar with nothing running: still none)
    c.status_clicked();
    CHECK(c.get_started()->isHidden());
    //(an old setting from when it showed by itself: it doesn't bring it back)
    QSettings().setValue("ui/get_started_hidden",false);
    c.update();
    CHECK(c.get_started()->isHidden());
    //(Help, Get started: shown, on the Sky tab's plot)
    c.show_get_started();
    CHECK(!c.get_started()->isHidden()&&(c.get_started()->parentWidget()==&host)&&(c.start_host()==&host));
    //(the Map tab shown: it goes there, over the map, in its middle)
    c.set_start_host(&map_host);
    CHECK(!c.get_started()->isHidden()&&(c.get_started()->parentWidget()==&map_host));
    {
        const QRect g=c.get_started()->geometry();
        CHECK(map_host.rect().contains(g)&&(qAbs(g.center().x()-map_host.width()/2)<=2));
    }
    //(and back to the Sky tab)
    c.set_start_host(&host);
    CHECK(!c.get_started()->isHidden()&&(c.get_started()->parentWidget()==&host));
    //(Hide: away, and not back by itself)
    {
        QToolButton *hide=nullptr;
        for(QToolButton *b:c.get_started()->findChildren<QToolButton *>())if(b->text()=="Hide")hide=b;
        CHECK(hide);
        if(hide)hide->click();
    }
    CHECK(c.get_started()->isHidden());
    c.set_connected(false);
    c.update();
    CHECK(c.get_started()->isHidden());
    c.show_get_started();
    CHECK(!c.get_started()->isHidden());
    //connected: Get started goes; the steps from the first snapshot
    c.set_connected(true);
    CHECK(c.get_started()->isHidden());
    Snapshot s;
    s.t=5;
    c.snapshot(s);
    //(never by itself at a start, the user 9 Dec: only when asked for)
    CHECK(c.progress()->isHidden());
    c.show_fix();
    CHECK(!c.progress()->isHidden());
    //a position, RTK off: all done; asked for, it stays until closed
    s.t=60;
    s.sats={sat("G01",3,"decoded"),sat("G02",3,"decoded"),sat("G03",3,"decoded"),sat("G04",3,"decoded")};
    s.fix.ok=true;
    s.fix.first_fix=58;
    c.snapshot(s);
    CHECK(c.stages().complete()&&!c.progress()->isHidden());
    {
        QToolButton *close=nullptr;
        for(QToolButton *b:c.progress()->findChildren<QToolButton *>())if(b->text()==QString::fromUtf8("×"))close=b;
        CHECK(close);
        if(close)close->click();
    }
    CHECK(c.progress()->isHidden());
    //a click on the status bar: back for a while
    c.status_clicked();
    CHECK(!c.progress()->isHidden());
    //joined late, already there: nothing shown
    {
        SkyCards j(&host);
        j.set_connected(true);
        Snapshot f=s;
        f.t=3600;
        j.snapshot(f);
        CHECK(j.progress()->isHidden());
    }
    //closed: and not back by itself, not even when the receiver starts again
    {
        SkyCards k(&host);
        k.set_connected(true);
        Snapshot a;
        a.t=5;
        k.snapshot(a);
        CHECK(k.progress()->isHidden());
        k.show_fix();
        CHECK(!k.progress()->isHidden());
        QToolButton *close=nullptr;
        for(QToolButton *b:k.progress()->findChildren<QToolButton *>())if(b->text()==QString::fromUtf8("×"))close=b;
        CHECK(close);
        if(close)close->click();
        CHECK(k.progress()->isHidden());
        a.t=6;
        k.snapshot(a);
        CHECK(k.progress()->isHidden());
        a.t=1;
        k.snapshot(a);
        CHECK(k.progress()->isHidden());
    }
}

//------------------------------------------------------------ a failed start

static void test_starthelp()
{
    using namespace starthelp;
    CHECK(page_of("Choose the LC29H's serial port (Input).")==0);
    CHECK(page_of("LINZ's caster needs your PositioNZ-RT user name and password (Corrections).")==4);
    CHECK(page_of("The base's position is LAT,LON,H (Base station).")==5);
    CHECK(page_of("Can't find gnss_receiver: set where it is (Program).")==7);
    CHECK(page_of("nothing in brackets")==-1);
    CHECK(page_label(4)==QString::fromUtf8("Settings \u203a Corrections"));
    Advice a=advise({"can't open /dev/ttyNONEXIST0: No such file or directory","serial ports there are: none"},"lc29h");
    CHECK((a.page==0)&&a.why.contains("isn't there"));
    a=advise({"can't open /dev/ttyUSB0: Permission denied (on Linux, add yourself to the dialout group: sudo usermod -aG dialout $USER, then log in again)"},"lc29h");
    CHECK((a.page==0)&&a.why.contains("dialout"));
    a=advise({"no SDRplay RSP found (is it plugged in, SDRconnect closed, and not shared with WSL: usbipd list says \"Not shared\"?)"},"sdrplay");
    CHECK((a.page==0)&&a.why.contains("SDRplay"));
    a=advise({"no RTL-SDR found (librtlsdr sees no devices: is it plugged in, and the TV driver dvb_usb_rtl28xxu not holding it?)"},"rtlsdr");
    CHECK(a.page==0);
    a=advise({"--gui-port: can't listen on 127.0.0.1:7790 (in use?)"},"sdrplay");
    CHECK((a.page==7)&&a.why.contains("another JGNSS window"));
    //(a second jgnss window's receiver where the first's has the device
    //or a port: said plainly, with the page)
    a=advise({"can't select the RSP (is something else using it?) (sdrplay_api_Fail)"},"sdrplay");
    CHECK((a.page==0)&&a.why.contains("The RSP is in use"));
    a=advise({"--nmea-tcp: can't listen on 127.0.0.1:10110 (in use? an address this computer hasn't?)"},"sdrplay");
    CHECK((a.page==3)&&a.why.contains("NMEA over TCP port is in use"));
    a=advise({"can't listen on 0.0.0.0:2101 (in use?)"},"sdrplay");
    CHECK((a.page==5)&&a.why.contains("caster port is in use"));
    a=advise({"can't open /dev/ttyUSB0: Device or resource busy (another program has it open?)"},"lc29h");
    CHECK((a.page==0)&&a.why.contains("Another program has the LC29H's serial port open"));
    a=advise({"unknown option --frobnicate"},"sim");
    CHECK(a.page==6);
    a=advise({"something else went wrong"},"sim");
    CHECK(a.page<0);
    //(the antenna power, on by default since 9 Dec, asked of an SDR that
    //can't: the Input page, and its box named)
    a=advise({"--bias-t is only done for the RSP1A and RSP1B here"},"sdrplay");
    CHECK((a.page==0)&&a.why.contains("untick")&&a.why.contains("bias-T"));
    a=advise({"the RTL-SDR won't switch its bias-T on"},"rtlsdr");
    CHECK((a.page==0)&&a.why.contains("untick")&&a.why.contains("Blog V3"));
    a=advise({"this librtlsdr has no bias-T call (rtlsdr_set_bias_tee): 2.0 or later has"},"rtlsdr");
    CHECK((a.page==0)&&a.why.contains("2.0"));
    //(LINZ's caster without a login stops Start, with Corrections' page)
    ReceiverSettings s;
    s.rtk=true;
    s.rtk_mount="AUCK00NZL0";
    CHECK(page_of(s.problem())==4);
    CHECK(s.problem().contains("PositioNZ-RT"));
    s.rtk_user="someone";
    CHECK(!s.problem().contains("PositioNZ-RT"));
}

//------------------------------------------------------------ the PPP day

static void test_ppp_auto()
{
    using namespace pppauto;
    const QDate d340(2026,12,6),d341(2026,12,7),d342(2026,12,8);
    CHECK(gps_day_end_utc(d340)==QDateTime(QDate(2026,12,6),QTime(23,59,42),QTimeZone::utc()));
    CHECK(gps_day_now(QDateTime(QDate(2026,12,6),QTime(23,59,41),QTimeZone::utc()))==d340);
    CHECK(gps_day_now(QDateTime(QDate(2026,12,6),QTime(23,59,43),QTimeZone::utc()))==d341);
    const QDateTime end340=gps_day_end_utc(d340);
    CHECK(!day_over(d340,end340.addSecs(299)));
    CHECK(day_over(d340,end340.addSecs(300)));
    //(in New Zealand's summer, UTC+13, the GPS day ends at 12:59:42)
    CHECK(gps_day_end_utc(d340).toOffsetFromUtc(13*3600).time()==QTime(12,59,42));
    QVector<Day> days(4);
    days[0].name="d340";days[0].day=d340;days[0].processed=true;
    days[1].name="d341";days[1].day=d341;
    days[2].name="d342";days[2].day=d342;
    days[3].name="no day";
    const QDateTime now=QDateTime(QDate(2026,12,8),QTime(0,10),QTimeZone::utc());
    //(the finished day, never the one being written, nor a processed one)
    CHECK(pick(days,now)==1);
    //(before five minutes past its end: not yet)
    CHECK(pick(days,gps_day_end_utc(d341).addSecs(60))==-1);
    //(tried three times this session: left to Process)
    days[1].tries=3;
    CHECK(pick(days,now)==-1);
    days[1].tries=0;
    //(a failed result: left to Process)
    days[1].failed=true;
    CHECK(pick(days,now)==-1);
    days[1].failed=false;
    //(two over: the newest first)
    days[0].processed=false;
    CHECK(pick(days,now)==1);
    //(over a week ago: an archive's, left alone)
    QVector<Day> old(1);
    old[0].name="old";
    old[0].day=QDate(2026,11,20);
    CHECK(pick(old,now)==-1);
    old[0].day=QDate(2026,12,2);
    CHECK(pick(old,now)==0);
}

//------------------------------------------------------------ Get started

static void test_getstarted()
{
    using namespace getstarted;
    ReceiverSettings s;
    bool warn=false;
    //(the antenna power on by default since 9 Dec: nothing to look at)
    QString t=input_text(s,&warn);
    CHECK(t.startsWith("An SDRplay RSP")&&t.contains("bias-T) on")&&!warn);
    s.bias_t=false;
    t=input_text(s,&warn);
    CHECK(t.contains("bias-T) off")&&warn);
    s.bias_t=true;
    t=input_text(s,&warn);
    CHECK(t.contains("bias-T) on")&&!warn);
    {
        ReceiverSettings r;
        r.input="rtlsdr";
        CHECK(input_text(r,&warn).contains("bias-T) on")&&!warn);
    }
    s.input="lc29h";
    t=input_text(s,&warn);
    CHECK(t.contains("choose its serial port")&&warn);
    s.lc29h_port="/dev/ttyUSB0";
    t=input_text(s,&warn);
    CHECK(t.contains("/dev/ttyUSB0")&&!warn);
    s.input="sim";
    CHECK(input_text(s,&warn).startsWith("The simulator")&&!warn);
    //the corrections: off, LINZ's without a login, with one, never the password
    t=corrections_text(s,&warn);
    CHECK(t.startsWith("Off")&&!warn);
    s.rtk=true;
    t=corrections_text(s,&warn);
    CHECK(t.startsWith("LINZ PositioNZ-RT")&&t.contains("mount point")&&warn);
    s.rtk_mount="AUCK00NZL0";
    t=corrections_text(s,&warn);
    CHECK(t.contains("AUCK00NZL0")&&t.contains("no login")&&warn);
    s.rtk_user="sam";
    s.rtk_password="hunter2";
    t=corrections_text(s,&warn);
    CHECK(t.contains("as sam")&&!t.contains("hunter2")&&!warn);
    s.rtk_host="caster.example";
    s.rtk_user.clear();
    t=corrections_text(s,&warn);
    CHECK(t.startsWith("caster.example:2101")&&!warn);
    CHECK(is_linz(QString())&&is_linz("positionz-rt.linz.govt.nz")&&!is_linz("caster.example"));
    //(the card: the settings saved, its words; a problem with its page's link)
    {
        ReceiverSettings saved;
        saved.input="lc29h";
        saved.rtk=true;
        saved.rtk_mount="AUCK00NZL0";
        saved.rtk_password="hunter2";
        saved.save();
        GetStartedCard card;
        card.refresh();
        bool port=false,link=false,leak=false;
        for(QLabel *l:card.findChildren<QLabel *>())
        {
            if(l->text().contains("choose its serial port"))port=true;
            if(l->text().contains("href='settings:"))link=true;
            if(l->text().contains("hunter2"))leak=true;
        }
        CHECK(port&&link&&!leak);
    }
}

//------------------------------------------------------------ BIE while float

//a Float the receiver gives out as BIE (the status JSON's "bie"): is_bie()
//only for a recent float that says so, not a fix nor a receiver that
//doesn't say; Settings' "While float, give out the candidates weighed" on
//by default and no option for it, --rtk-bie off unticked, and nothing with
//float only (no candidates to weigh)
static void test_rtk_bie()
{
    auto rtk_of=[](const QString &mode,const char *bie)->RtkInfo
    {
        QString j=QString("{\"type\":\"snapshot\",\"t\":10,\"rtk\":{\"mode\":\"%1\",\"t\":10,\"age\":1.0,\"current\":true%2}}")
                  .arg(mode,bie?QString(",\"bie\":%1").arg(bie):QString());
        return Snapshot::from_json(QJsonDocument::fromJson(j.toUtf8()).object()).rtk;
    };
    const RtkInfo on=rtk_of("float","true"),off=rtk_of("float","false"),none=rtk_of("float",nullptr),fixed=rtk_of("fixed","true");
    CHECK(on.says_bie&&on.bie&&on.is_bie());
    CHECK(off.says_bie&&!off.bie&&!off.is_bie());
    CHECK(!none.says_bie&&!none.is_bie());
    CHECK(!fixed.is_bie());
    ReceiverSettings s;
    s.rtk=true;
    s.rtk_source="file";
    s.rtk_file="base.rtcm";
    CHECK(s.rtk_bie&&!s.args().contains("--rtk-bie"));
    s.rtk_bie=false;
    const QStringList a=s.args();
    const int i=(int)a.indexOf("--rtk-bie");
    CHECK((i>=0)&&(i+1<a.size())&&(a[i+1]=="off"));
    s.rtk_float_only=true;
    CHECK(!s.args().contains("--rtk-bie")&&s.args().contains("--rtk-float-only"));
}

//------------------------------------------------------------ the base antenna's calibration

//(a stand-in for the IGS's antenna file: ANTEX's header, an antenna and
//its end, past 4 kB)
static QByteArray fake_antex()
{
    QByteArray a;
    auto line=[&](const QByteArray &content,const char *label){a+=content.leftJustified(60,' ')+QByteArray(label)+"\n";};
    line("     1.4            M","ANTEX VERSION / SYST");
    line("A","PCV TYPE / REFANT");
    for(int i=0;i<80;i++)line("a stand-in for the tests","COMMENT");
    line("","END OF HEADER");
    line("","START OF ANTENNA");
    line("TRM57971.00     NONE","TYPE / SERIAL NO");
    line("","END OF ANTENNA");
    return a;
}

//(an HTTP server on 127.0.0.1 for the fetch: /good the file, /html a page
//served as "200", /stall its headers and a few bytes then nothing, else 404)
static void serve_antex(QTcpServer &srv,const QByteArray &good)
{
    QObject::connect(&srv,&QTcpServer::newConnection,&srv,[&srv,good]
    {
        while(QTcpSocket *c=srv.nextPendingConnection())
            QObject::connect(c,&QTcpSocket::readyRead,c,[c,good]
            {
                const QByteArray req=c->property("req").toByteArray()+c->readAll();
                c->setProperty("req",req);
                if(!req.contains("\r\n\r\n"))return;
                const QByteArray path=req.split(' ').value(1);
                if(path=="/good")
                    c->write("HTTP/1.1 200 OK\r\nContent-Length: "+QByteArray::number(good.size())+"\r\nConnection: close\r\n\r\n"+good);
                else if(path=="/html")
                {
                    const QByteArray h="<html><body>Not here</body></html>";
                    c->write("HTTP/1.1 200 OK\r\nContent-Type: text/html\r\nContent-Length: "+QByteArray::number(h.size())+
                             "\r\nConnection: close\r\n\r\n"+h);
                }
                else if(path=="/stall")
                {
                    c->write("HTTP/1.1 200 OK\r\nContent-Length: 100000\r\n\r\n     1.4");
                    return;
                }
                else c->write("HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
                c->disconnectFromHost();
            });
    });
}

//(RTK's base antenna calibration always applied (the user, 9 Dec): the IGS
//antenna file fetched into the PPP cache through the sources' ATX rules
//when it isn't there. An HTML page served as "200" and a 404 aren't kept,
//the next source tried, the file kept whole; a source that stalls given up
//within its time, nothing kept; a local copy as a source; no cache, said.
//Whether a receiver's arguments apply it; the warning's words)
static void test_antex_fetch()
{
    QTemporaryDir dir;
    const QString cache=dir.path()+"/cache";
    QDir().mkpath(cache);
    QTcpServer srv;
    CHECK(srv.listen(QHostAddress::LocalHost,0));
    const QByteArray good=fake_antex();
    serve_antex(srv,good);
    const QString base=QString("http://127.0.0.1:%1").arg(srv.serverPort());
    auto rules=[&](const QStringList &urls)
    {
        gnss::Sources s;
        std::vector<gnss::SourceRule> v;
        for(const QString &u:urls)v.push_back({"ATX","any",u.toStdString()});
        s.set_rules(v);
        std::string err;
        CHECK(s.write(QDir(cache).filePath("sources.conf").toStdString(),err));
    };
    auto run=[&](const QString &c,int stall_ms,bool &ok,QString &msg)
    {
        AntexFetch f(c);
        f.stall_ms=stall_ms;
        f.total_ms=20000;
        bool done=false;
        QEventLoop loop;
        QObject::connect(&f,&AntexFetch::finished,&loop,[&](bool o,const QString &m){ok=o;msg=m;done=true;loop.quit();});
        QTimer::singleShot(30000,&loop,&QEventLoop::quit);
        f.start();
        if(!done)loop.exec();
        CHECK(done);
    };
    CHECK(!antexfetch::present(cache));
    CHECK(antexfetch::applied("--sdrplay --ntrip-client positionz-rt.linz.govt.nz:2101/AUCK00NZL0 --antex /c/antex/igs20.atx --gui-port 7790"));
    CHECK(!antexfetch::applied("--sdrplay --ntrip-client positionz-rt.linz.govt.nz:2101/AUCK00NZL0 --gui-port 7790"));
    CHECK(antexfetch::applied(QStringList{"--antex","/c/igs20.atx"})&&!antexfetch::applied(QStringList{"--antexx"}));
    //(a page "200" and a 404 first: the file fetched whole from the third)
    rules({base+"/html",base+"/missing",base+"/good"});
    bool ok=false;
    QString msg;
    run(cache,3000,ok,msg);
    CHECK(ok&&msg.contains("/good")&&antexfetch::present(cache));
    {
        QFile f(antexfetch::path(cache));
        CHECK(f.open(QIODevice::ReadOnly)&&(f.readAll()==good));
    }
    std::printf("  the antenna file: %s\n",qPrintable(msg));
    //(a source that stalls: given up within its time, nothing kept)
    QFile::remove(antexfetch::path(cache));
    rules({base+"/stall"});
    QElapsedTimer t;
    t.start();
    run(cache,800,ok,msg);
    CHECK(!ok&&msg.contains("nothing came")&&(t.elapsed()<6000));
    CHECK(!QFileInfo::exists(antexfetch::path(cache)));
    std::printf("  a stalled source: %s (%.1f s)\n",qPrintable(msg),t.elapsed()/1000.0);
    //(only an HTML page: not kept as igs20.atx)
    rules({base+"/html"});
    run(cache,3000,ok,msg);
    CHECK(!ok&&msg.contains("isn't an ANTEX file")&&!QFileInfo::exists(antexfetch::path(cache)));
    //(a local copy as a source: a copied cache, a mounted archive)
    const QString local=dir.path()+"/igs20_copy.atx";
    {
        QFile c(local);
        CHECK(c.open(QIODevice::WriteOnly)&&(c.write(good)==good.size()));
    }
    rules({local});
    run(cache,3000,ok,msg);
    CHECK(ok&&antexfetch::present(cache));
    //(no cache to keep it in: said)
    run(QString(),3000,ok,msg);
    CHECK(!ok&&msg.contains("no PPP products' cache"));
    CHECK(antexfetch::warning().contains("about 60 mm low")&&antexfetch::warning().contains("igs20.atx")&&
          antexfetch::warning_html().contains("<br>"));
}

int main(int argc,char *argv[])
{
    if(qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM"))qputenv("QT_QPA_PLATFORM","offscreen");
    QApplication app(argc,argv);
    QTemporaryDir dir;
    if(!dir.isValid())
    {
        std::fprintf(stderr,"gnss_gui_ux_tests: no temporary folder\n");
        return 1;
    }
    //(the settings in a test folder's INI file, never the user's)
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,dir.path());
    QStandardPaths::setTestModeEnabled(true);
    QCoreApplication::setOrganizationName("gnss_receiver_tests");
    QCoreApplication::setApplicationName("gnss_gui_ux_tests");
    test_parsing();
    test_login_live();
    test_stages();
    test_skycards();
    test_starthelp();
    test_ppp_auto();
    test_getstarted();
    test_rtk_bie();
    test_antex_fetch();
    if(failures)
    {
        std::fprintf(stderr,"gnss_gui_ux_tests: %d check(s) FAILED\n",failures);
        return 1;
    }
    std::printf("gnss_gui_ux_tests: all checks passed\n");
    return 0;
}
