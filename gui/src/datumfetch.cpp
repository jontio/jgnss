#include "datumfetch.h"
#include "mapdatum.h"
#include "pppjob.h"
#include "receiversettings.h"

#include "../../src/gnss/datums.h"

#include <QDir>
#include <QFileInfo>
#include <QProcess>
#include <QSettings>
#include <QTimer>

#include <cmath>

#ifdef Q_OS_WIN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

//(a catalogue file's size in MB, as said before it's fetched: "8 MB")
static double catalogue_mb(const char *id)
{
    const gnss::DatumFileDef *f=gnss::datum_file_find(id);
    return f?f->bytes/1e6:0.0;
}

//(a file the cache should have and hasn't: a source names it and it isn't there)
static bool missing(const QString &path)
{
    return !path.isEmpty()&&!QFileInfo::exists(path);
}

DatumFetch::DatumFetch(MapDatum *datum,QObject *parent):QObject(parent),md(datum)
{
    //(the default datum chosen again, a fix in New Zealand, the cache or
    //its sources changed, the files looked at every minute: looked at again)
    connect(md,&MapDatum::changed,this,&DatumFetch::consider);
    //(the map's Retry)
    connect(md,&MapDatum::fetch_requested,this,&DatumFetch::retry);
    kill_timer=new QTimer(this);
    kill_timer->setSingleShot(true);
    connect(kill_timer,&QTimer::timeout,this,[this]
    {
        if(!proc)return;
        QProcess *p=proc;
        proc=nullptr;
        p->disconnect(this);
        p->kill();
        p->waitForFinished(2000);
        p->deleteLater();
        fail(QString("it took longer than %1 minutes").arg(timeout_ms/60000.0,0,'f',0));
    });
}

DatumFetch::~DatumFetch()
{
    //(the GUI closed while a fetch runs: it ends; gnss_datum keeps a
    //download only once it's whole, so the next start fetches it again)
    if(proc)
    {
        proc->disconnect(this);
        proc->kill();
        proc->waitForFinished(2000);
    }
}

void DatumFetch::needed(const MapDatum *md,bool &model,bool &geoid,QString *why)
{
    model=geoid=false;
    double lat=qQNaN(),lon=qQNaN();
    bool receiver=false;
    const bool known=md->here(lat,lon,&receiver);
    const MapDatum::Display d=md->display();
    const bool nz_default=(d==MapDatum::ShowNzgd2000)||(d==MapDatum::ShowNztm2000);
    if(known)
    {
        //(inside LINZ's model's region, whatever the default: New Zealand's
        //datums are reached through the model, heights above sea level are
        //NZVD2016's)
        if(MapDatum::available(MapDatum::ShowNzgd2000,lat,lon))
        {
            model=geoid=true;
            if(why)*why=QString(receiver?"the receiver is":"the map shows a place")+" in New Zealand";
        }
        return;
    }
    //(where isn't known: only a New Zealand default chosen by the user;
    //Automatic waits for a position)
    if(nz_default&&!md->automatic())
    {
        model=geoid=true;
        if(why)*why=QString("the default datum is %1").arg(md->display_name());
    }
}

void DatumFetch::consider()
{
    if(proc||!enabled)return;
    //(once a GUI start: a failure isn't tried again by itself)
    if(tried)return;
    if(!DatumSettings::load().auto_download)return;
    bool model=false,geoid=false;
    needed(md,model,geoid);
    //(what's needed and not in the cache: the files the sources name
    //(MapDatum's paths, as gnss_datum names them), not loaded and not there)
    const bool get_model=model&&!md->have_model()&&missing(md->model_path());
    const bool get_geoid=geoid&&!md->have_geoid()&&missing(md->geoid_path());
    if(!get_model&&!get_geoid)return;
    tried=true;
    start(get_model,get_geoid);
}

void DatumFetch::retry()
{
    if(proc||!enabled)return;
    bool get_model=!md->have_model()&&missing(md->model_path());
    bool get_geoid=!md->have_geoid()&&missing(md->geoid_path());
    //(Retry asks for what's missing, even where it isn't needed by the rule)
    if(!get_model&&!get_geoid)
    {
        //(nothing missing any more: fetched some other way since)
        state_=State::Done;
        md->set_fetch_note(QString(),false);
        emit changed(QString());
        return;
    }
    tried=true;
    start(get_model,get_geoid);
}

void DatumFetch::start(bool model,bool geoid)
{
    want_model=model;
    want_geoid=geoid;
    QSettings st;
    const QString cache=pppjob::absolute_dir(pppjob::load_settings(st).cache_dir);
    const QString program=program_.isEmpty()?pppjob::find_program("gnss_datum"):program_;
    runs_++;
    if(cache.isEmpty())
    {
        fail("no products' cache is chosen (Settings, PPP)");
        return;
    }
    if(program.isEmpty())
    {
        fail("gnss_datum wasn't found beside jgnss");
        return;
    }
    //(what's coming, and its size, as LINZ's catalogue has it)
    const double mb=(model?catalogue_mb("nzgd2000-model"):0.0)+(geoid?catalogue_mb("nzgeoid2016"):0.0);
    const QString what=(model&&geoid)?QString("LINZ's deformation model and NZGeoid2016")
                                     :(model?QString("LINZ's deformation model"):QString("LINZ's NZGeoid2016"));
    note_=QString::fromUtf8("downloading %1, %2 MB…").arg(what).arg(std::round(mb),0,'f',0);
    state_=State::Downloading;
    //(gnss_datum --info fetches what the cache hasn't, and nothing else (no
    //newer copies: that's the Datums page's Check), through the cache's
    //sources.conf, else the built-in sources; --no-geoid when only the
    //model's wanted)
    QStringList args{"--cache",cache,"--info","--json"};
    if(!geoid)args<<"--no-geoid";
    proc=new QProcess(this);
    proc->setProgram(program);
    proc->setArguments(args);
    proc->setWorkingDirectory(QDir::homePath());
    proc->setProcessChannelMode(QProcess::SeparateChannels);
    proc->setStandardInputFile(QProcess::nullDevice());
#ifdef Q_OS_WIN
    proc->setCreateProcessArgumentsModifier([](QProcess::CreateProcessArguments *a){a->flags|=CREATE_NO_WINDOW;});
#endif
    connect(proc,QOverload<int,QProcess::ExitStatus>::of(&QProcess::finished),this,[this]{finished();});
    connect(proc,&QProcess::errorOccurred,this,[this](QProcess::ProcessError e)
    {
        if(e==QProcess::FailedToStart)finished();
    });
    md->set_fetch_note(note_,false);
    emit changed(QString("%1 into the products' cache (%2), from the sources' %3 (Settings, PPP: Sources)")
                     .arg(note_.left(1).toUpper()+note_.mid(1),QDir::toNativeSeparators(cache),
                          (model&&geoid)?QString("DEFMODEL and GEOID"):(model?QString("DEFMODEL"):QString("GEOID"))));
    kill_timer->start(timeout_ms);
    proc->start();
}

void DatumFetch::finished()
{
    if(!proc)return;
    kill_timer->stop();
    QProcess *p=proc;
    proc=nullptr;
    const QByteArray out=p->readAllStandardOutput();
    const QByteArray err=p->readAllStandardError();
    const bool started=(p->error()!=QProcess::FailedToStart);
    p->deleteLater();
    if(!started)
    {
        fail("gnss_datum couldn't be started");
        return;
    }
    pppjob::DatumFile model,geoid;
    QString perr;
    if(!pppjob::parse_datum_files(out,model,geoid,perr))
    {
        //(its last words on stderr, if it said nothing on stdout)
        const QStringList lines=QString::fromUtf8(err).split('\n',Qt::SkipEmptyParts);
        fail(lines.isEmpty()?perr:perr+": "+lines.last().trimmed());
        return;
    }
    //(each file wanted: in the cache now, else why not, in gnss_datum's words)
    QStringList why;
    auto check=[&why](bool wanted,const pppjob::DatumFile &f,const QString &name)
    {
        if(!wanted)return;
        if(f.cached&&f.loaded)return;
        QString a=f.action;
        if(a.startsWith("not downloaded: "))a=a.mid(16);
        if(a.isEmpty())a=f.cached?QString("it doesn't load")+(f.error.isEmpty()?QString():" ("+f.error+")")
                                 :QString("it isn't in the cache");
        why<<name+": "+a;
    };
    check(want_model,model,"the model");
    check(want_geoid,geoid,"the geoid");
    //(the map's datum takes the files now, not at its next minute's look:
    //everything is placed again in the default datum)
    md->reload();
    if(!why.isEmpty())
    {
        fail(why.join("; "));
        return;
    }
    state_=State::Done;
    const QString what=(want_model&&want_geoid)?QString("LINZ's deformation model and NZGeoid2016")
                                               :(want_model?QString("LINZ's deformation model"):QString("LINZ's NZGeoid2016"));
    note_=what+" downloaded";
    md->set_fetch_note(QString(),false);
    emit changed(QString("%1 into the products' cache: positions are shown in %2 again").arg(note_,md->default_name()));
}

void DatumFetch::fail(const QString &why)
{
    state_=State::Failed;
    note_="the automatic download failed: "+why;
    md->set_fetch_note(note_,true);
    emit changed(QString("LINZ's datum files: %1 (Retry: the map's key, or Settings, Datums)").arg(note_));
}
