#ifndef GNSS_GUI_RECEIVERLINK_H
#define GNSS_GUI_RECEIVERLINK_H

//The connection to gnss_receiver --gui-port: a JSON object a line each
//way (PROTOCOL.md). It connects again every 2 s while it's lost, until
//disconnect_from() is called.

#include "snapshot.h"

#include <QJsonObject>
#include <QObject>
#include <QTcpSocket>
#include <QTimer>

class ReceiverLink:public QObject
{
    Q_OBJECT
public:
    explicit ReceiverLink(QObject *parent=nullptr);
    ~ReceiverLink() override;
    void connect_to(const QString &host,quint16 port);
    void disconnect_from();
    bool is_connected() const;
    QString host() const {return host_;}
    quint16 port() const {return port_;}
    void send_command(const QJsonObject &cmd);
    //(the receiver's hello and its last snapshots, as they came: the
    //diagnostic report's. Kept when the connection drops and when it's
    //started again on the same port (the last ones before a receiver
    //stopped say most); cleared by connect_to another host or port)
    QByteArray hello_raw() const {return hello_raw_;}
    QList<QByteArray> snapshots_raw() const {return snapshots_raw_;}
    static constexpr int snapshots_kept=3;

signals:
    void connected_changed(bool connected);
    void hello(const QJsonObject &hello);
    void snapshot(const Snapshot &s);
    //(a position between the snapshots, --fix-rate: Snapshot::apply_fix)
    void fix(const QJsonObject &fix);
    void log_line(double t,const QString &text);

private slots:
    void on_ready_read();
    void on_state(QAbstractSocket::SocketState s);
    void retry();

private:
    QTcpSocket sock;
    QTimer retry_timer;
    QString host_;
    quint16 port_=0;
    bool wanted=false;
    bool was_connected=false;//(connected_changed only when it changes, not each try)
    QByteArray buf;
    QByteArray hello_raw_;
    QList<QByteArray> snapshots_raw_;
};

#endif
