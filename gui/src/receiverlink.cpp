#include "receiverlink.h"

#include <QJsonDocument>

ReceiverLink::ReceiverLink(QObject *parent):QObject(parent)
{
    connect(&sock,&QTcpSocket::readyRead,this,&ReceiverLink::on_ready_read);
    connect(&sock,&QTcpSocket::stateChanged,this,&ReceiverLink::on_state);
    retry_timer.setInterval(2000);
    connect(&retry_timer,&QTimer::timeout,this,&ReceiverLink::retry);
}

ReceiverLink::~ReceiverLink()
{
    //(the socket is the first member, so it's destroyed last, after host_
    //and buf: its abort then mustn't reach on_state or on_ready_read)
    disconnect(&sock,nullptr,this,nullptr);
    retry_timer.stop();
}

void ReceiverLink::connect_to(const QString &host,quint16 port)
{
    //(another receiver: its hello and snapshots aren't this one's. The same
    //one started again (after it stopped by itself) keeps those from before,
    //until its own come)
    if((host!=host_)||(port!=port_))
    {
        hello_raw_.clear();
        snapshots_raw_.clear();
    }
    host_=host;
    port_=port;
    wanted=true;
    sock.abort();
    buf.clear();
    sock.connectToHost(host_,port_);
    retry_timer.start();
}

void ReceiverLink::disconnect_from()
{
    wanted=false;
    retry_timer.stop();
    sock.abort();
}

bool ReceiverLink::is_connected() const
{
    return sock.state()==QAbstractSocket::ConnectedState;
}

void ReceiverLink::send_command(const QJsonObject &cmd)
{
    if(!is_connected())return;
    sock.write(QJsonDocument(cmd).toJson(QJsonDocument::Compact)+"\n");
}

void ReceiverLink::retry()
{
    if(wanted&&(sock.state()==QAbstractSocket::UnconnectedState))
    {
        buf.clear();
        sock.connectToHost(host_,port_);
    }
}

void ReceiverLink::on_state(QAbstractSocket::SocketState s)
{
    if((s==QAbstractSocket::ConnectedState)&&!was_connected)
    {
        was_connected=true;
        emit connected_changed(true);
    }
    else if((s==QAbstractSocket::UnconnectedState)&&was_connected)
    {
        was_connected=false;
        emit connected_changed(false);
    }
}

void ReceiverLink::on_ready_read()
{
    buf+=sock.readAll();
    int p;
    while((p=buf.indexOf('\n'))>=0)
    {
        const QByteArray line=buf.left(p);
        buf.remove(0,p+1);
        QJsonParseError e;
        const QJsonDocument d=QJsonDocument::fromJson(line,&e);
        if(e.error!=QJsonParseError::NoError||!d.isObject())continue;
        const QJsonObject o=d.object();
        const QString type=o.value("type").toString();
        if(type=="snapshot")
        {
            snapshots_raw_.push_back(line);
            while(snapshots_raw_.size()>snapshots_kept)snapshots_raw_.removeFirst();
            emit snapshot(Snapshot::from_json(o));
        }
        else if(type=="fix")emit fix(o);
        else if(type=="log")emit log_line(o.value("t").toDouble(),o.value("text").toString());
        else if(type=="hello")
        {
            hello_raw_=line;
            emit hello(o);
        }
    }
    //(a line that never ends: whatever's sending it isn't the receiver)
    if(buf.size()>(1<<22))buf.clear();
}
