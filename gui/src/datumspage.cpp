#include "datumspage.h"
#include "mapdatum.h"
#include "receiversettings.h"
#include "timeshown.h"

#include <QCheckBox>
#include <QDateTime>
#include <QDir>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QProcess>
#include <QPushButton>
#include <QSettings>
#include <QShowEvent>
#include <QTemporaryFile>
#include <QVBoxLayout>

#ifdef Q_OS_WIN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

//(a small grey line of explanation, as the other pages' notes)
static QLabel *page_note(const QString &t)
{
    QLabel *l=new QLabel(t);
    l->setWordWrap(true);
    QFont f=l->font();
    f.setPointSizeF(f.pointSizeF()*0.92);
    l->setFont(f);
    l->setForegroundRole(QPalette::PlaceholderText);
    return l;
}

static QLabel *value_label()
{
    QLabel *l=new QLabel();
    l->setWordWrap(true);
    l->setTextInteractionFlags(Qt::TextSelectableByMouse);
    return l;
}

//(a sentence of gnss_datum's, as a sentence: capital first, a full stop)
static QString sentence(const QString &s)
{
    const QString t=s.trimmed();
    if(t.isEmpty())return t;
    return t.left(1).toUpper()+t.mid(1)+(t.endsWith('.')?"":".");
}

DatumsPage::DatumsPage(std::function<QString()> cache,std::function<QVector<pppjob::SourceRule>()> r,
                       QWidget *parent)
    :QWidget(parent),cache_dir(std::move(cache)),rules(std::move(r))
{
    QVBoxLayout *l=new QVBoxLayout(this);

    //(until 8 Dec 2026 two ticks here chose the PPP tab's columns, ITRF2020
    //and NZGD2000: the second is the default datum now, as everywhere else.
    //Their keys, datums/show_itrf2020 and datums/show_nzgd2000, are left in
    //old settings files, unread)
    QGroupBox *shown=new QGroupBox("The PPP tab's result");
    QVBoxLayout *sl=new QVBoxLayout(shown);
    sl->addWidget(page_note("The PPP tab shows its result in ITRF2020 at the day's epoch (the frame PPP works in: its "
                            "products' IGS20) and in the default datum (Settings, Map), as the map, the Points tab and "
                            "the status bar show positions: NZGD2000, WGS84 now, UTM and the rest, converted from the "
                            "ITRF2020 at its epoch as the map converts a point (LINZ's deformation model below in New "
                            "Zealand). Its reference survey point is compared, Save as survey point keeps it and the "
                            "Time series combines the days the same way."));
    l->addWidget(shown);

    QGroupBox *model=new QGroupBox("LINZ's deformation model (ITRF2020 to NZGD2000)");
    QFormLayout *mf=new QFormLayout(model);
    model_source=value_label();
    model_cached=value_label();
    model_server=value_label();
    mf->addRow("Source:",model_source);
    mf->addRow("In the cache:",model_cached);
    mf->addRow("At the source:",model_server);
    l->addWidget(model);

    QGroupBox *geoid=new QGroupBox("NZGeoid2016 (heights above sea level, NZVD2016)");
    QFormLayout *gf=new QFormLayout(geoid);
    geoid_source=value_label();
    geoid_cached=value_label();
    geoid_server=value_label();
    gf->addRow("Source:",geoid_source);
    gf->addRow("In the cache:",geoid_cached);
    gf->addRow("At the source:",geoid_server);
    l->addWidget(geoid);

    //(9 Dec 2026: fetched by themselves when the default datum needs them,
    //datumfetch.h; this turns that off)
    auto_b=new QCheckBox("Download LINZ's datum files when needed");
    auto_b->setObjectName("datums_auto_download");
    auto_b->setToolTip("Download LINZ's deformation model and geoid once, when a position needs them. From LINZ's public "
        "site; no key.");
    auto_b->setChecked(DatumSettings::load().auto_download);
    l->addWidget(auto_b);
    QHBoxLayout *bl=new QHBoxLayout;
    check_b=new QPushButton("Check for a newer version");
    check_b->setToolTip("asks each file's source (one byte, through gnss_datum --check) for its copy's size and date: "
                        "nothing is downloaded");
    update_b=new QPushButton("Download the newer version");
    update_b->setToolTip("downloads the files whose source has a newer copy (or that aren't in the cache yet); the "
                         "cached copy is replaced only once the new one is whole and loads");
    update_b->setEnabled(false);
    bl->addWidget(check_b);
    bl->addWidget(update_b);
    bl->addStretch();
    l->addLayout(bl);
    status=value_label();
    l->addWidget(status);
    l->addWidget(page_note("Both are downloaded once into the products' cache (its datum folder) when the default datum "
                           "first needs them (the box above) or a result in New Zealand does. Their addresses are the PPP page's sources (kinds DEFMODEL and "
                           "GEOID): a new version LINZ publishes under another name goes there. The GUI uses the model "
                           "too, in New Zealand: every position is shown in the default datum (Settings, Map), put there "
                           "from its own datum and date by the model. Heights above sea level are NZVD2016 by the "
                           "geoid wherever it covers, whatever the default datum."));
    QLabel *licence=page_note(QString::fromUtf8("The NZGD2000 deformation model and NZGeoid2016 are © "
                              "Land Information New Zealand (LINZ), licensed for re-use under the Creative Commons "
                              "Attribution 4.0 International licence (CC BY 4.0)."));
    l->addWidget(licence);
    l->addStretch();

    connect(check_b,&QPushButton::clicked,this,[this]{run(Job::Check);});
    connect(update_b,&QPushButton::clicked,this,[this]{run(Job::Update);});

    for(QLabel *v:{model_cached,geoid_cached})v->setText("(looked at when this page is shown)");
    for(QLabel *v:{model_server,geoid_server})v->setText("not asked yet: Check for a newer version asks");
}

DatumsPage::~DatumsPage()
{
    stop();
}

void DatumsPage::save() const
{
    //(the files are the products cache's; its own: the automatic download)
    DatumSettings d;
    d.auto_download=auto_b->isChecked();
    d.save();
}

void DatumsPage::set_defaults()
{
    auto_b->setChecked(DatumSettings().auto_download);
}

void DatumsPage::showEvent(QShowEvent *e)
{
    QWidget::showEvent(e);
    show_sources();
    //(the cache's files read again when the cache or the sources changed
    //since: the PPP page may have been edited)
    QString key=cache_dir();
    for(const pppjob::SourceRule &x:rules())if((x.kind=="DEFMODEL")||(x.kind=="GEOID"))key+="|"+x.tmpl;
    if(key!=looked_at)
    {
        looked_at=key;
        run(Job::Info);
    }
}

void DatumsPage::show_sources()
{
    QString m,g;
    for(const pppjob::SourceRule &x:rules())
    {
        if((x.kind=="DEFMODEL")&&m.isEmpty())m=x.tmpl;
        if((x.kind=="GEOID")&&g.isEmpty())g=x.tmpl;
    }
    model_source->setText(m.isEmpty()?QString("none: add a DEFMODEL rule on the PPP page"):m);
    geoid_source->setText(g.isEmpty()?QString("none: add a GEOID rule on the PPP page"):g);
}

void DatumsPage::stop()
{
    if(proc)
    {
        QProcess *p=proc;
        proc=nullptr;
        p->disconnect(this);
        p->kill();
        p->waitForFinished(2000);
        p->deleteLater();
    }
    delete sources_tmp;
    sources_tmp=nullptr;
}

void DatumsPage::run(Job j)
{
    if(proc)return;
    const QString cache=cache_dir();
    const QString program=pppjob::find_program("gnss_datum");
    if(program.isEmpty())
    {
        status->setText("gnss_datum wasn't found beside jgnss: the files can't be looked at from here.");
        return;
    }
    if(cache.isEmpty())
    {
        status->setText("Choose the products' cache on the PPP page first: the files are kept in it.");
        return;
    }
    //(the PPP page's sources as they are now, before OK: a file of its own
    //for gnss_datum, which only reads it)
    delete sources_tmp;
    sources_tmp=new QTemporaryFile(QDir::temp().filePath("gnss_datum_sources_XXXXXX.conf"));
    if(!sources_tmp->open()||(sources_tmp->write(pppjob::sources_text(rules()))<0)||!sources_tmp->flush())
    {
        status->setText("Can't write a temporary file for the sources: "+sources_tmp->errorString());
        delete sources_tmp;
        sources_tmp=nullptr;
        return;
    }
    sources_tmp->close();
    QStringList args{"--cache",cache,"--sources",sources_tmp->fileName(),"--json"};
    if(j==Job::Info)args<<"--info"<<"--cache-only";
    else if(j==Job::Check)args<<"--check";
    else args<<"--update";
    job=j;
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
    check_b->setEnabled(false);
    update_b->setEnabled(false);
    status->setText((j==Job::Info)?"Looking at the cache...":
                    ((j==Job::Check)?"Asking the sources...":"Downloading..."));
    proc->start();
}

void DatumsPage::finished()
{
    if(!proc)return;
    QProcess *p=proc;
    proc=nullptr;
    const QByteArray out=p->readAllStandardOutput();
    const bool started=(p->error()!=QProcess::FailedToStart);
    p->deleteLater();
    delete sources_tmp;
    sources_tmp=nullptr;
    check_b->setEnabled(true);
    pppjob::DatumFile model,geoid;
    QString err;
    if(!started||!pppjob::parse_datum_files(out,model,geoid,err))
    {
        status->setText(started?"gnss_datum: "+err:QString("gnss_datum couldn't be started."));
        return;
    }
    model_cached->setText(pppjob::datum_file_text(model));
    geoid_cached->setText(pppjob::datum_file_text(geoid));
    if(model.loaded&&!model.reason.isEmpty())model_cached->setToolTip("LINZ: "+model.reason);
    //(the sources' answers: the cached copy is theirs, or they have a newer)
    bool newer=false;
    auto server=[&](const pppjob::DatumFile &f,QLabel *lab)
    {
        if(!f.asked)return;
        QString t=sentence(f.verdict);
        if(f.state=="newer")
        {
            newer=true;
            t="<b>"+t.toHtmlEscaped()+"</b>";
            lab->setTextFormat(Qt::RichText);
        }
        else lab->setTextFormat(Qt::PlainText);
        lab->setText(t);
    };
    server(model,model_server);
    server(geoid,geoid_server);
    //(a file with a source that isn't in the cache: "Download them now",
    //without a Check first; the map's red note sends the user here)
    auto missing_with_source=[](const pppjob::DatumFile &f){return (f.state=="not-cached")&&!f.source.isEmpty();};
    const bool fetchable=missing_with_source(model)||missing_with_source(geoid);
    if(job==Job::Info)
    {
        update_b->setEnabled(fetchable);
        update_b->setText(fetchable?"Download them now":"Download the newer version");
        status->setText(fetchable?QString("Not in the cache yet: Download them now fetches them from their sources (else the first PPP "
                                          "result in New Zealand does). The map uses the model as soon as it's here.")
                                 :QString());
        return;
    }
    if(job==Job::Update)
    {
        QStringList done;
        for(const pppjob::DatumFile *f:{&model,&geoid})
            if(!f->action.isEmpty())
                done<<((f->kind=="DEFMODEL")?"the model: ":"the geoid: ")+f->action;
        status->setText(sentence(done.join("; ")));
        update_b->setEnabled(newer);
        //(the map's datum takes a model just downloaded now, not at its
        //next minute's look)
        MapDatum::shared()->reload();
        return;
    }
    const bool unsure=(model.asked&&!model.answered)||(geoid.asked&&!geoid.answered);
    const bool missing=(model.state=="not-cached")||(geoid.state=="not-cached");
    update_b->setEnabled(newer||missing);
    update_b->setText((newer||!missing)?"Download the newer version":"Download them now");
    status->setText(QString("Checked %1: %2").arg(TimeShown::date_time(QDateTime::currentDateTimeUtc(),false),
        newer?QString("a newer version is out.")
             :(unsure?QString("a source didn't answer (above).")
                     :(missing?QString("not downloaded yet: they're fetched when a result in New Zealand first needs them.")
                              :QString("the cached copies are the current ones.")))));
}
