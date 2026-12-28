#include "ntriptest.h"

#include <QNetworkProxy>
#include <QTcpSocket>
#include <QTimer>

#include <algorithm>

namespace ntriptest {

QByteArray sourcetable_request(const QString &host,int port)
{
    //(Get the list's own: settingsdialog.cpp's fetch_sourcetable)
    return QString("GET / HTTP/1.1\r\nHost: %1:%2\r\nNtrip-Version: Ntrip/2.0\r\nUser-Agent: NTRIP jgnss\r\nConnection: close\r\n\r\n")
           .arg(host).arg(port).toLatin1();
}

QByteArray mount_request(const QString &host,const QString &mount,const QString &user,const QString &password,int version)
{
    //(the receiver's, byte for byte: NtripClient::session in
    //src/app/ntrip_client.cpp, its user and password as the GUI gives them
    //to it, in its environment, UTF-8)
    const QByteArray auth=user.isEmpty()?QByteArray():("Authorization: Basic "+(user+":"+password).toUtf8().toBase64()+"\r\n");
    if(version==2)
        return "GET /"+mount.toUtf8()+" HTTP/1.1\r\nHost: "+host.toUtf8()+"\r\nNtrip-Version: Ntrip/2.0\r\nUser-Agent: NTRIP gnss_receiver/1.0\r\n"+
               auth+"Connection: close\r\n\r\n";
    return "GET /"+mount.toUtf8()+" HTTP/1.0\r\nUser-Agent: NTRIP gnss_receiver/1.0\r\n"+auth+"\r\n";
}

QVector<Mount> parse_sourcetable(const QByteArray &text)
{
    QVector<Mount> out;
    for(const QByteArray &raw:text.split('\n'))
    {
        const QString line=QString::fromUtf8(raw).trimmed();
        if(!line.startsWith("STR;"))continue;
        const QStringList f=line.split(';');
        if(f.size()<12)continue;
        Mount m;
        m.name=f[1];
        m.identifier=f[2];
        m.format=f[3];
        m.details=f[4];
        m.systems=f[6];
        m.country=f[8];
        m.lat=f[9].toDouble();
        m.lon=f[10].toDouble();
        m.nmea=(f[11].trimmed()=="1");
        m.authentication=(f.size()>15)?f[15].trimmed():QString();
        out.push_back(m);
    }
    return out;
}

Head parse_head(const QByteArray &got)
{
    Head h;
    const int eol=got.indexOf("\r\n");
    //(NTRIP 1's stream: its one line, then the data)
    if(got.startsWith("ICY 200 OK"))
    {
        if(eol<0)return h;
        h.complete=true;
        h.icy=true;
        h.code=200;
        h.first="ICY 200 OK";
        h.body=eol+2;
        if(got.mid(h.body,2)=="\r\n")h.body+=2;
        return h;
    }
    if(eol<0)return h;
    h.first=QString::fromLatin1(got.left(eol)).trimmed();
    //(NTRIP 1's list for a mount point it hasn't)
    if(h.first.startsWith("SOURCETABLE 200 OK"))
    {
        h.complete=true;
        h.sourcetable=true;
        h.code=200;
        const int e=got.indexOf("\r\n\r\n");
        h.body=(e<0)?eol+2:e+4;
        return h;
    }
    {
        const int sp=h.first.indexOf(' ');
        if(sp>0)h.code=h.first.mid(sp+1).section(' ',0,0).toInt();
    }
    //(a refusal says enough in its first line; a 200 needs its header, for
    //what it's sending)
    const int e=got.indexOf("\r\n\r\n");
    if(e<0)
    {
        if(h.first.startsWith("HTTP/")&&(h.code>0)&&(h.code!=200))h.complete=true;
        return h;
    }
    h.complete=true;
    h.body=e+4;
    const QByteArray lower=got.left(e).toLower();
    h.sourcetable=lower.contains("gnss/sourcetable");
    h.chunked=lower.contains("transfer-encoding: chunked");
    return h;
}

QByteArray dechunk(const QByteArray &body,bool *ok)
{
    QByteArray out;
    int i=0;
    bool whole=false;
    while(i<body.size())
    {
        const int e=body.indexOf("\r\n",i);
        if(e<0)break;
        bool hex=false;
        const qlonglong n=body.mid(i,e-i).trimmed().split(';').value(0).toLongLong(&hex,16);
        if(!hex||(n<0))break;
        i=e+2;
        if(n==0)
        {
            whole=true;
            break;
        }
        const qlonglong take=std::min<qlonglong>(n,body.size()-i);
        out+=body.mid(i,(int)take);
        if(take<n)break;
        i+=(int)n+2;
    }
    if(ok)*ok=whole;
    return out;
}

static quint32 crc24q(const uchar *d,int n)
{
    //(the receiver's rtcm_crc24q)
    quint32 crc=0;
    for(int i=0;i<n;i++)
    {
        crc^=(quint32)d[i]<<16;
        for(int k=0;k<8;k++)
        {
            crc<<=1;
            if(crc&0x1000000)crc^=0x1864CFB;
        }
    }
    return crc&0xFFFFFF;
}

Rtcm count_rtcm(const QByteArray &data)
{
    //(as the receiver's RtcmParser: the preamble, six bits that are 0, ten
    //of length, the message, its CRC)
    Rtcm r;
    const uchar *b=(const uchar *)data.constData();
    const int n=data.size();
    int i=0;
    while(i+3<=n)
    {
        if(b[i]!=0xD3||(b[i+1]&0xFC))
        {
            i++;
            continue;
        }
        const int len=((b[i+1]&0x03)<<8)|b[i+2];
        //(past the end: the last frame cut short, or a 0xD3 that isn't a
        //preamble; what's read is all there is, so the rest is looked at)
        if(i+len+6>n)
        {
            i++;
            continue;
        }
        const quint32 c=((quint32)b[i+3+len]<<16)|((quint32)b[i+4+len]<<8)|b[i+5+len];
        if((len>=2)&&(crc24q(b+i,len+3)==c))
        {
            const int type=((int)b[i+3]<<4)|(b[i+4]>>4);
            r.types[type]++;
            r.frames++;
            i+=len+6;
            continue;
        }
        r.bad++;
        i++;
    }
    return r;
}

QString types_text(const Rtcm &r)
{
    QStringList t;
    for(auto it=r.types.constBegin();it!=r.types.constEnd();++it)t<<QString::number(it.key());
    if(t.size()>16)
    {
        const int more=t.size()-16;
        t=t.mid(0,16);
        t<<QString("and %1 more").arg(more);
    }
    return t.join(' ');
}

QString scrub(QString text,const QString &user,const QString &password)
{
    if(password.isEmpty())return text;
    const QString enc=QString::fromLatin1((user+":"+password).toUtf8().toBase64());
    text.replace(enc,"(hidden)");
    text.replace(password,"(hidden)");
    return text;
}

}

using namespace ntriptest;

NtripLoginTest::NtripLoginTest(QObject *parent):QObject(parent)
{
    timer=new QTimer(this);
    timer->setSingleShot(true);
    connect(timer,&QTimer::timeout,this,&NtripLoginTest::on_timeout);
}

NtripLoginTest::~NtripLoginTest()
{
    drop_socket();
}

QString NtripLoginTest::where() const
{
    return QString("%1:%2").arg(p.host).arg(p.port);
}

void NtripLoginTest::start(const Params &q)
{
    cancel();
    p=q;
    p.host=p.host.trimmed();
    p.mount=p.mount.trimmed();
    sent_.clear();
    table_mounts=-1;
    mount_listed=false;
    mount_info=Mount();
    version=2;
    emit progress(QString("Asking %1 for its list of mount points...").arg(where()));
    open(Stage::Table);
}

void NtripLoginTest::cancel()
{
    timer->stop();
    drop_socket();
    stage=Stage::Idle;
}

void NtripLoginTest::drop_socket()
{
    if(!sock)return;
    QTcpSocket *s=sock;
    sock=nullptr;
    s->disconnect(this);
    s->abort();
    s->deleteLater();
}

void NtripLoginTest::open(Stage s)
{
    drop_socket();
    stage=s;
    got.clear();
    head=Head();
    connected=false;
    sock=new QTcpSocket(this);
    //(straight to the caster, as the receiver's own connection goes: no
    //proxy the desktop may have set)
    sock->setProxy(QNetworkProxy::NoProxy);
    connect(sock,&QTcpSocket::connected,this,&NtripLoginTest::on_connected);
    connect(sock,&QTcpSocket::readyRead,this,&NtripLoginTest::on_data);
    connect(sock,&QTcpSocket::disconnected,this,&NtripLoginTest::on_closed);
    connect(sock,&QTcpSocket::errorOccurred,this,&NtripLoginTest::on_error);
    timer->start(p.connect_ms);
    sock->connectToHost(p.host,(quint16)p.port);
}

void NtripLoginTest::send(const QByteArray &b)
{
    if(p.keep_sent)sent_<<b;
    sock->write(b);
}

void NtripLoginTest::on_connected()
{
    connected=true;
    timer->start(p.answer_ms);
    if(stage==Stage::Table)send(sourcetable_request(p.host,p.port));
    else send(mount_request(p.host,p.mount,p.user,p.password,version));
}

void NtripLoginTest::on_data()
{
    if(!sock)return;
    got+=sock->readAll();
    if(stage==Stage::Table)
    {
        //(its list's end, or more than any list: what's there is read)
        if(got.contains("ENDSOURCETABLE")||(got.size()>(4<<20)))table_done();
    }
    else if(stage==Stage::Mount)
    {
        head=parse_head(got);
        if(head.complete)mount_head();
    }
    else if((stage==Stage::Listen)&&(got.size()>(1<<20)))listen_done();
}

void NtripLoginTest::on_closed()
{
    if(sock)got+=sock->readAll();
    if(stage==Stage::Table)table_done();
    else if(stage==Stage::Mount)
    {
        head=parse_head(got);
        if(head.complete)mount_head();
        else
        {
            timer->stop();
            //(nothing NTRIP: as the receiver, NTRIP 1 next)
            if(got.isEmpty())finish(Verdict::NotNtrip,QString("%1 took the request for %2 and closed the connection without an answer.").arg(where(),p.mount));
            else if(version==2)
            {
                version=1;
                emit progress(QString("Asking %1 for %2 again, as NTRIP 1...").arg(where(),p.mount));
                open(Stage::Mount);
            }
            else finish(Verdict::NotNtrip,QString("%1's answer isn't NTRIP: %2").arg(where(),QString::fromLatin1(got.left(60)).simplified()));
        }
    }
    else if(stage==Stage::Listen)listen_done();
}

void NtripLoginTest::on_error()
{
    if(!sock)return;
    //(the caster closing after its answer: disconnected says it)
    if(connected)
    {
        if(sock->error()!=QAbstractSocket::RemoteHostClosedError)on_closed();
        return;
    }
    switch(sock->error())
    {
    case QAbstractSocket::HostNotFoundError:
        finish(Verdict::NotFound,QString("Can't find %1: the name doesn't resolve (no internet, or a typing mistake in the address?).").arg(p.host));
        break;
    case QAbstractSocket::ConnectionRefusedError:
        finish(Verdict::Refused,QString("Nothing answers at %1 (connection refused): the address or the port is wrong, or the caster is down.").arg(where()));
        break;
    case QAbstractSocket::SocketTimeoutError:
        finish(Verdict::Offline,QString("No answer from %1 in %2 s: offline, a wrong address, or a firewall.").arg(where()).arg(p.connect_ms/1000));
        break;
    default:
        finish(Verdict::Offline,QString("Can't connect to %1: %2.").arg(where(),sock->errorString()));
        break;
    }
}

void NtripLoginTest::on_timeout()
{
    if(!connected)
    {
        finish(Verdict::Offline,QString("No answer from %1 in %2 s: offline, a wrong address, or a firewall.").arg(where()).arg(p.connect_ms/1000));
        return;
    }
    if(stage==Stage::Table)table_done();
    else if(stage==Stage::Mount)
    {
        if(got.isEmpty())finish(Verdict::Offline,QString("%1 connected but didn't answer the request for %2 in %3 s.").arg(where(),p.mount).arg(p.answer_ms/1000));
        else if(version==2)
        {
            version=1;
            emit progress(QString("Asking %1 for %2 again, as NTRIP 1...").arg(where(),p.mount));
            open(Stage::Mount);
        }
        else finish(Verdict::NotNtrip,QString("%1's answer isn't NTRIP: %2").arg(where(),QString::fromLatin1(got.left(60)).simplified()));
    }
    else if(stage==Stage::Listen)listen_done();
}

void NtripLoginTest::table_done()
{
    timer->stop();
    const QVector<Mount> list=parse_sourcetable(got);
    drop_socket();
    table_mounts=list.size();
    if(p.mount.isEmpty())
    {
        finish(Verdict::NoChoice,list.isEmpty()?QString("%1 answers, but sent no list of mount points. Choose the mount point to test.").arg(where())
                                               :QString("%1 answers: %2 mount points in its list. Choose one (Get the list, or Nearest) to test the login.").arg(where()).arg(list.size()));
        return;
    }
    if(!list.isEmpty())
    {
        QString near;
        for(const Mount &m:list)
        {
            if(m.name==p.mount)
            {
                mount_listed=true;
                mount_info=m;
            }
            else if(m.name.compare(p.mount,Qt::CaseInsensitive)==0)near=m.name;
        }
        //(not there: the login isn't sent)
        if(!mount_listed)
        {
            finish(Verdict::NoMount,QString("No mount point %1 in %2's list of %3%4: Get the list shows them. The login wasn't sent.")
                                    .arg(p.mount,where()).arg(list.size())
                                    .arg(near.isEmpty()?QString():QString(" (%1 is: the names are case sensitive)").arg(near)));
            return;
        }
    }
    emit progress(QString("Asking %1 for %2 with the login...").arg(where(),p.mount));
    version=2;
    open(Stage::Mount);
}

void NtripLoginTest::mount_head()
{
    timer->stop();
    if(head.sourcetable)
    {
        finish(Verdict::NoMount,QString("%1 has no mount point %2: it sent its list instead (Get the list shows them).").arg(where(),p.mount),
               "its answer: "+head.first);
        return;
    }
    if(head.icy||(head.code==200))
    {
        stage=Stage::Listen;
        emit progress(QString("The login's taken: listening to %1 for %2 s...").arg(p.mount).arg(p.listen_ms/1000));
        timer->start(p.listen_ms);
        return;
    }
    if((head.code==401)||(head.code==403))
    {
        if(p.user.isEmpty())finish(Verdict::NoLogin,QString("%1 wants a login for %2 (%3): give the user and password.").arg(where(),p.mount,head.first));
        else finish(Verdict::BadLogin,QString("%1 refused the user or the password (%2): check them%3.").arg(where(),head.first)
                                      .arg(p.host.contains("linz.govt.nz",Qt::CaseInsensitive)?QString(", as LINZ gave them"):QString()));
        return;
    }
    //(another answer: as the receiver, NTRIP 1 next)
    if(version==2)
    {
        version=1;
        emit progress(QString("Asking %1 for %2 again, as NTRIP 1...").arg(where(),p.mount));
        open(Stage::Mount);
        return;
    }
    finish(Verdict::Other,QString("%1 refused the request for %2: %3").arg(where(),p.mount,head.first));
}

void NtripLoginTest::listen_done()
{
    timer->stop();
    if(sock)got+=sock->readAll();
    QByteArray data=(head.body>=0)?got.mid(head.body):QByteArray();
    if(head.chunked)data=dechunk(data);
    drop_socket();
    const Rtcm r=count_rtcm(data);
    const double s=p.listen_ms/1000.0;
    const QString amount=(data.size()>=1000)?QString("%1 kB").arg(data.size()/1000.0,0,'f',1):QString("%1 bytes").arg(data.size());
    QString about;
    if(mount_listed)
    {
        about=mount_info.identifier.isEmpty()?mount_info.name:mount_info.name+" ("+mount_info.identifier+")";
        about+=": "+QString(mount_info.format+" "+mount_info.details).simplified();
        if(!mount_info.systems.isEmpty())about+=", "+mount_info.systems;
    }
    const QString how=head.icy?QString("NTRIP 1"):QString("NTRIP 2");
    if(data.isEmpty())
    {
        finish(Verdict::Quiet,QString("The login works (%1 took it), but %2 sent nothing in %3 s%4.").arg(where(),p.mount).arg(s,0,'f',0)
                              .arg(mount_info.nmea?QString(": it waits for the antenna's position (a GGA), which this test doesn't send")
                                                  :QString(": the station may be down")),
               about+(about.isEmpty()?"":"; ")+how);
        return;
    }
    finish(Verdict::Works,QString("The login works: %1 sent %2 in %3 s%4.").arg(p.mount,amount).arg(s,0,'f',0)
                          .arg(r.frames?QString(", RTCM ")+types_text(r):QString(" (not RTCM 3 that the receiver can read)")),
           about+(about.isEmpty()?"":"; ")+how+QString(", %1 RTCM frames").arg(r.frames));
}

void NtripLoginTest::finish(Verdict v,const QString &text,const QString &detail)
{
    timer->stop();
    drop_socket();
    stage=Stage::Idle;
    Result r;
    r.verdict=v;
    r.text=scrub(text,p.user,p.password);
    r.detail=scrub(detail,p.user,p.password);
    emit finished(r);
}
