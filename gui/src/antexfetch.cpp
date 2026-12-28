#include "antexfetch.h"

#include "../../src/gnss/sources.h"

#include <QDir>
#include <QFileInfo>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QRegularExpression>
#include <QTimer>
#include <QUrl>

namespace antexfetch {

QString path(const QString &cache)
{
    return cache.isEmpty()?QString():QDir(cache).filePath("antex/igs20.atx");
}

bool present(const QString &cache)
{
    if(cache.isEmpty())return false;
    const QFileInfo f(path(cache));
    return f.isFile()&&(f.size()>=4096);
}

QStringList sources(const QString &cache,QString &err)
{
    err.clear();
    gnss::Sources s;
    std::string e;
    //(the cache's list, written from the defaults when it isn't there yet:
    //the defaults are used either way)
    gnss::Sources::ensure_in_cache(cache.toStdString(),s,e);
    QStringList v;
    for(const std::string &u:s.urls("ATX","any","igs20.atx",0,0,0,0))v<<QString::fromStdString(u);
    v.removeDuplicates();
    if(v.isEmpty())err="there's no ATX rule in "+QDir::toNativeSeparators(QDir(cache).filePath("sources.conf"))+
                       " (Settings, PPP: Sources)";
    return v;
}

bool whole(const QByteArray &head,const QByteArray &tail)
{
    return head.left(81).contains("ANTEX VERSION / SYST")&&head.contains("END OF HEADER")&&tail.contains("END OF ANTENNA");
}

bool applied(const QStringList &args)
{
    return args.contains("--antex");
}

bool applied(const QString &args)
{
    static const QRegularExpression re("(^|\\s)--antex(\\s|=|$)");
    return re.match(args).hasMatch();
}

QString warning()
{
    return "RTK heights are about 60 mm low: the base antenna's calibration isn't applied, as the receiver hasn't the IGS "
           "antenna file (igs20.atx, in the PPP products' cache: Settings, PPP). It's fetched before a receiver with RTK "
           "starts; once it's there, restart the receiver";
}

QString warning_html()
{
    return "<b>RTK heights are about 60 mm low:</b> the base antenna's calibration isn't applied.<br>"
           "The receiver hasn't the IGS antenna file (igs20.atx, in the PPP products' cache: Settings, PPP).<br>"
           "It's fetched before a receiver with RTK starts; once it's there, restart the receiver.";
}

}

AntexFetch::AntexFetch(const QString &c,QObject *parent):QObject(parent),cache(c)
{
    overall=new QTimer(this);
    overall->setSingleShot(true);
    connect(overall,&QTimer::timeout,this,[this]
    {
        finish(false,QString("igs20.atx wasn't fetched within %1 s%2").arg(total_ms/1000)
                     .arg(tried.isEmpty()?QString():" ("+tried.join("; ")+")"));
    });
}

AntexFetch::~AntexFetch()
{
    abandon_reply();
}

void AntexFetch::start()
{
    if(busy)return;
    busy=true;
    tried.clear();
    at=-1;
    QString err;
    if(cache.isEmpty())err="there's no PPP products' cache to keep it in (Settings, PPP: Cache)";
    else
    {
        urls=antexfetch::sources(cache,err);
        if(!QDir().mkpath(QFileInfo(antexfetch::path(cache)).absolutePath()))
            err="can't make "+QDir::toNativeSeparators(QFileInfo(antexfetch::path(cache)).absolutePath());
    }
    if(!err.isEmpty())
    {
        //(said once the caller's back in its loop, as a fetch's end is)
        QTimer::singleShot(0,this,[this,err]{finish(false,"igs20.atx can't be fetched: "+err);});
        return;
    }
    if(!net)net=new QNetworkAccessManager(this);
    overall->start(total_ms);
    next();
}

void AntexFetch::cancel()
{
    finish(false,"the fetch of igs20.atx was cancelled");
}

void AntexFetch::abandon_reply()
{
    if(!reply)return;
    QNetworkReply *r=reply;
    reply=nullptr;
    r->disconnect(this);
    r->abort();
    r->deleteLater();
}

void AntexFetch::next()
{
    abandon_reply();
    if(out)
    {
        out->cancelWriting();
        out.reset();
    }
    at++;
    if(at>=urls.size())
    {
        finish(false,"igs20.atx couldn't be fetched: "+tried.join("; "));
        return;
    }
    const QString u=urls[at];
    const QUrl url=u.contains("://")?QUrl(u):QUrl::fromLocalFile(u);
    const QString from=url.isLocalFile()?QDir::toNativeSeparators(url.toLocalFile()):url.host();
    //(written beside it and put in its place only once it's whole: never a
    //half file, nor an error page, as igs20.atx)
    out=std::make_unique<QSaveFile>(antexfetch::path(cache));
    out->setDirectWriteFallback(false);
    if(!out->open(QIODevice::WriteOnly))
    {
        const QString e=out->errorString();
        out.reset();
        finish(false,"igs20.atx can't be written in "+QDir::toNativeSeparators(QFileInfo(antexfetch::path(cache)).absolutePath())+": "+e);
        return;
    }
    head.clear();
    tail.clear();
    got=0;
    QNetworkRequest rq(url);
    rq.setHeader(QNetworkRequest::UserAgentHeader,QString("jgnss/1.0 (GNSS receiver display; Qt %1)").arg(qVersion()));
    rq.setAttribute(QNetworkRequest::RedirectPolicyAttribute,QNetworkRequest::NoLessSafeRedirectPolicy);
    rq.setAttribute(QNetworkRequest::CacheLoadControlAttribute,QNetworkRequest::AlwaysNetwork);
    rq.setAttribute(QNetworkRequest::CacheSaveControlAttribute,false);
    //(no bytes for this long: this source is given up, the next tried)
    rq.setTransferTimeout(stall_ms);
    reply=net->get(rq);
    auto take=[this]
    {
        if(!reply||!out)return;
        const QByteArray b=reply->readAll();
        if(b.isEmpty())return;
        if(head.size()<65536)head+=b.left(65536-head.size());
        tail=(tail+b).right(4096);
        got+=b.size();
        out->write(b);
    };
    connect(reply,&QNetworkReply::readyRead,this,[this,take,from]
    {
        take();
        if(!reply)return;
        const qint64 total=reply->header(QNetworkRequest::ContentLengthHeader).toLongLong();
        emit progress((total>0)?QString("igs20.atx: %1 of %2 MB from %3").arg(got/1e6,0,'f',0).arg(total/1e6,0,'f',0).arg(from)
                               :QString("igs20.atx: %1 MB from %2").arg(got/1e6,0,'f',0).arg(from));
    });
    connect(reply,&QNetworkReply::finished,this,[this,take,u]
    {
        if(!reply)return;
        take();
        QNetworkReply *r=reply;
        reply=nullptr;
        const int http=r->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
        QString why;
        if(r->error()!=QNetworkReply::NoError)
            why=((r->error()==QNetworkReply::OperationCanceledError)||(r->error()==QNetworkReply::TimeoutError))
                ?QString("nothing came for %1 s").arg(stall_ms/1000.0,0,'g',3):r->errorString();
        else if((http!=0)&&(http!=200))why=QString("HTTP %1").arg(http);
        else if(!antexfetch::whole(head,tail))why="what came isn't an ANTEX file read to its end";
        r->deleteLater();
        if(why.isEmpty())
        {
            if(out->commit())
            {
                out.reset();
                finish(true,QString("igs20.atx fetched from %1 (%2 MB) into %3").arg(u).arg(got/1e6,0,'f',1)
                            .arg(QDir::toNativeSeparators(antexfetch::path(cache))));
                return;
            }
            why="it couldn't be kept: "+out->errorString();
        }
        tried<<u+": "+why;
        next();
    });
}

void AntexFetch::finish(bool ok,const QString &message)
{
    if(!busy)return;
    busy=false;
    overall->stop();
    abandon_reply();
    if(out)
    {
        out->cancelWriting();
        out.reset();
    }
    emit finished(ok,message);
}
