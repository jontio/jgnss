#include "pppdelete.h"
#include "pppjob.h"

#include <QCheckBox>
#include <QDialogButtonBox>
#include <QDir>
#include <QDirIterator>
#include <QFile>
#include <QFileInfo>
#include <QFont>
#include <QFrame>
#include <QLabel>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollArea>
#include <QSet>
#include <QSettings>
#include <QVBoxLayout>

#include <algorithm>

namespace pppdelete {

//(where the deleted things go, by the system's own name for it)
QString trash_name()
{
#ifdef Q_OS_WIN
    return "the Recycle Bin";
#else
    return "the trash";
#endif
}

QString products_dir(const QString &cache_dir,const QDate &day)
{
    if(cache_dir.isEmpty()||!day.isValid())return QString();
    return QDir(cache_dir).filePath(QString("%1/%2").arg(day.year(),4,10,QChar('0')).arg(day.dayOfYear(),3,10,QChar('0')));
}

qint64 bytes_of(const QString &path)
{
    const QFileInfo fi(path);
    if(!fi.exists())return 0;
    if(!fi.isDir())return fi.size();
    qint64 n=0;
    QDirIterator it(path,QDir::Files|QDir::Hidden|QDir::System,QDirIterator::Subdirectories);
    while(it.hasNext())
    {
        it.next();
        n+=it.fileInfo().size();
    }
    return n;
}

QString size_text(qint64 bytes)
{
    if(bytes<1024)return QString("%1 bytes").arg(bytes);
    const double k=bytes/1024.0;
    if(k<1024)return QString("%1 KB").arg(k,0,'f',k<10?1:0);
    const double m=k/1024.0;
    if(m<1024)return QString("%1 MB").arg(m,0,'f',1);
    return QString("%1 GB").arg(m/1024.0,0,'f',2);
}

QString kind_name(Kind k)
{
    switch(k)
    {
    case Kind::Observations:return "observations";
    case Kind::Results:return "results";
    case Kind::Products:return "products";
    }
    return QString();
}

Day plan(const QString &station_dir,const QString &name,const QDate &day,const QString &cache_dir,
         const QDate &gps_today,const QDateTime &now,int recent)
{
    Day d;
    d.name=name;
    d.day=day;
    //(the observations: the row's file, then the .partN files the receiver
    //kept beside it, in their numbers' order)
    if(!station_dir.isEmpty()&&!name.isEmpty())
    {
        QStringList files;
        const QString main=QDir(station_dir).filePath(name);
        if(QFileInfo(main).isFile())files<<main;
        const QRegularExpression part("^"+QRegularExpression::escape(name)+"\\.part(\\d+)$");
        QVector<QPair<int,QString>> parts;
        for(const QFileInfo &f:QDir(station_dir).entryInfoList({name+".part*"},QDir::Files,QDir::NoSort))
        {
            const QRegularExpressionMatch m=part.match(f.fileName());
            if(m.hasMatch())parts.push_back({m.captured(1).toInt(),f.absoluteFilePath()});
        }
        std::sort(parts.begin(),parts.end());
        for(const auto &p:parts)files<<p.second;
        const bool today=day.isValid()&&(day==gps_today);
        for(const QString &f:files)
        {
            const QFileInfo fi(f);
            Item it;
            it.kind=Kind::Observations;
            it.path=fi.absoluteFilePath();
            it.bytes=fi.size();
            if(today)
                it.keep="today's file: its GPS day isn't over, so the receiver may still be writing it";
            else if(fi.lastModified().isValid()&&(fi.lastModified().secsTo(now)<recent))
                it.keep=QString("written to in the last %1 minutes: the receiver may still be writing it").arg(recent/60);
            d.items.push_back(it);
        }
    }
    //(the results: the best, then the earlier ones kept beside it)
    if(!cache_dir.isEmpty()&&day.isValid())
    {
        const QString rdir=pppjob::results_dir(cache_dir);
        QStringList files;
        const QString best=pppjob::result_file(rdir,day);
        if(QFileInfo(best).isFile())files<<best;
        files<<pppjob::archived_results(rdir,day);
        for(const QString &f:files)
        {
            Item it;
            it.kind=Kind::Results;
            it.path=QFileInfo(f).absoluteFilePath();
            it.bytes=QFileInfo(f).size();
            d.items.push_back(it);
        }
        //(the products: the day's folder of the cache, whole)
        const QString p=products_dir(cache_dir,day);
        if(QFileInfo(p).isDir())
        {
            Item it;
            it.kind=Kind::Products;
            it.path=QFileInfo(p).absoluteFilePath();
            it.dir=true;
            it.bytes=bytes_of(p);
            d.items.push_back(it);
        }
    }
    return d;
}

Outcome remove(const QVector<Day> &days,const QVector<Kind> &kinds,
               const std::function<bool(const QStringList &failed)> &ask)
{
    Outcome o;
    QVector<Item> failed;
    QStringList failed_lines;
    for(const Day &d:days)
        for(const Item &it:d.items)
        {
            if(!kinds.contains(it.kind))continue;
            if(!it.keep.isEmpty())
            {
                o.skipped++;
                o.lines<<QString("kept %1: %2").arg(QDir::toNativeSeparators(it.path),it.keep);
                continue;
            }
            if(!QFileInfo::exists(it.path))continue;
            QFile f(it.path);
            if(f.moveToTrash())
            {
                o.trashed++;
                o.bytes+=it.bytes;
                o.lines<<QString("moved to %1: %2 (%3)").arg(trash_name(),QDir::toNativeSeparators(it.path),size_text(it.bytes));
            }
            else
            {
                failed.push_back(it);
                failed_lines<<QString("%1 (%2)").arg(QDir::toNativeSeparators(it.path),
                                                     f.errorString().isEmpty()?QString("no reason given"):f.errorString());
            }
        }
    if(failed.isEmpty())return o;
    const bool for_good=ask&&ask(failed_lines);
    for(int i=0;i<failed.size();i++)
    {
        const Item &it=failed[i];
        if(!for_good)
        {
            o.skipped++;
            o.lines<<QString("left in place (it couldn't be moved to %1): %2").arg(trash_name(),failed_lines[i]);
            continue;
        }
        const bool ok=it.dir?QDir(it.path).removeRecursively():QFile::remove(it.path);
        if(ok)
        {
            o.deleted++;
            o.bytes+=it.bytes;
            o.lines<<QString("deleted for good: %1 (%2)").arg(QDir::toNativeSeparators(it.path),size_text(it.bytes));
        }
        else
        {
            o.failed++;
            o.lines<<QString("couldn't be deleted: %1").arg(failed_lines[i]);
        }
    }
    return o;
}

// ------------------------------------------------------ one day's results

ResultsPlan plan_results(const QString &results_dir,const QDate &day,const QVector<pppjob::DayResult> &ranked,
                         const QStringList &paths)
{
    ResultsPlan p;
    p.day=day;
    p.results_dir=results_dir;
    const QString main=QFileInfo(pppjob::result_file(results_dir,day)).absoluteFilePath();
    QSet<QString> want;
    for(const QString &s:paths)want.insert(QFileInfo(s).absoluteFilePath());
    for(int i=0;i<ranked.size();i++)
    {
        const pppjob::DayResult &r=ranked[i];
        const QString abs=QFileInfo(r.path).absoluteFilePath();
        if(want.contains(abs))
        {
            p.going<<r;
            p.going_bytes<<QFileInfo(r.path).size();
            if(i==0)p.best_going=true;
            if(abs==main)p.disk_best_going=true;
        }
        else p.left<<r;
    }
    return p;
}

QStringList all_but_best(const QVector<pppjob::DayResult> &ranked)
{
    QStringList v;
    for(int i=1;i<ranked.size();i++)v<<ranked[i].path;
    return v;
}

QStringList too_short(const QVector<pppjob::DayResult> &ranked)
{
    QStringList v;
    for(const pppjob::DayResult &r:ranked)if(pppjob::result_too_short(r))v<<r.path;
    return v;
}

ResultsOutcome remove_results(const ResultsPlan &plan,int interval_s,double window_h,
                              const std::function<bool(const QStringList &failed)> &ask)
{
    ResultsOutcome out;
    //(each a Results item of the day, as Delete day... moves them)
    Day d;
    d.day=plan.day;
    for(int i=0;i<plan.going.size();i++)
    {
        Item it;
        it.kind=Kind::Results;
        it.path=QFileInfo(plan.going[i].path).absoluteFilePath();
        it.bytes=plan.going_bytes.value(i,QFileInfo(plan.going[i].path).size());
        d.items<<it;
    }
    out.removed=remove({d},{Kind::Results},ask);
    for(const pppjob::DayResult &r:plan.going)if(!QFileInfo::exists(r.path))out.gone<<r;
    //(the day's RESULT gone: the best left takes its name, chosen again
    //from what's on disk now, so one that couldn't go counts too)
    const QString main=pppjob::result_file(plan.results_dir,plan.day);
    if(main.isEmpty()||QFileInfo::exists(main))return out;
    bool main_went=false;
    for(const pppjob::DayResult &r:out.gone)
        if(QFileInfo(r.path).absoluteFilePath()==QFileInfo(main).absoluteFilePath())main_went=true;
    if(!main_went)return out;
    const QVector<pppjob::DayResult> left=pppjob::day_results(plan.results_dir,plan.day,interval_s,window_h);
    if(left.isEmpty())return out;
    QFile f(left[0].path);
    if(f.rename(main))out.promoted=left[0].path;
    else out.promote_error=QString("%1 couldn't be renamed to %2: %3").arg(QDir::toNativeSeparators(left[0].path),
        QFileInfo(main).fileName(),f.errorString().isEmpty()?QString("no reason given"):f.errorString());
    return out;
}

static QString deleted_key(const QDate &day)
{
    return QString("ppp_deleted/%1%2").arg(day.year()).arg(day.dayOfYear(),3,10,QChar('0'));
}

QVector<DeletedRun> deleted_runs(const QDate &day)
{
    QVector<DeletedRun> v;
    if(!day.isValid())return v;
    QSettings st;
    for(const QString &s:st.value(deleted_key(day)).toStringList())
    {
        const int sp=s.indexOf(' ');
        if(sp<=0)continue;
        DeletedRun r;
        r.set=s.left(sp);
        r.sp3=s.mid(sp+1);
        v<<r;
    }
    return v;
}

void remember_deleted(const QDate &day,const QVector<pppjob::DayResult> &gone)
{
    if(!day.isValid())return;
    QSettings st;
    QStringList v=st.value(deleted_key(day)).toStringList();
    for(const pppjob::DayResult &r:gone)
    {
        const QString set=r.result.set.trimmed();
        if(set.isEmpty()||set.contains(' '))continue;
        const QString s=set+" "+QFileInfo(r.result.sp3).fileName();
        if(!v.contains(s))v<<s;
    }
    if(!v.isEmpty())st.setValue(deleted_key(day),v);
}

void forget_deleted(const QDate &day)
{
    if(!day.isValid())return;
    QSettings().remove(deleted_key(day));
}

static bool same_run(const DeletedRun &d,const pppjob::Result &r)
{
    return (d.set==r.set.trimmed())&&(d.sp3==QFileInfo(r.sp3).fileName());
}

QVector<DeletedRun> still_deleted(const QVector<DeletedRun> &runs,const QVector<pppjob::DayResult> &on_disk)
{
    QVector<DeletedRun> v;
    for(const DeletedRun &d:runs)
    {
        bool back=false;
        for(const pppjob::DayResult &r:on_disk)if(same_run(d,r.result))back=true;
        if(!back)v<<d;
    }
    return v;
}

bool beyond_deleted(const QVector<DeletedRun> &runs,const QString &set,const QString &product_file)
{
    const pppjob::Tier t=pppjob::set_tier(set.trimmed());
    const QDateTime at=pppjob::run_start(QFileInfo(product_file).fileName());
    for(const DeletedRun &d:runs)
    {
        const pppjob::Tier td=pppjob::set_tier(d.set);
        if(pppjob::tier_is_better(t,td))continue;
        if(t!=td)return false;
        //(the same tier: a later run only, both runs known)
        const QDateTime atd=pppjob::run_start(d.sp3);
        if(!at.isValid()||!atd.isValid()||(at<=atd))return false;
    }
    return true;
}

QString deleted_label(const DeletedRun &r)
{
    return pppjob::product_label(r.set,r.sp3);
}

QString recreate_rule_text()
{
    return "Process again automatically and Process each day by itself (Settings, PPP) won't make a deleted result "
           "again: they run the day only with products newer than every one deleted (a better tier, or a later "
           "run of the same tier). Process runs it whenever you press it.";
}

}

using pppdelete::Kind;

static int kind_index(Kind k)
{
    return (k==Kind::Observations)?0:((k==Kind::Results)?1:2);
}

static const Kind all_kinds[3]={Kind::Observations,Kind::Results,Kind::Products};

DeleteDaysDialog::DeleteDaysDialog(const QVector<pppdelete::Day> &days_,const QStringList &skipped,QWidget *parent)
    :QDialog(parent),days(days_)
{
    setObjectName("ppp_delete_dialog");
    setWindowTitle(days.size()==1?QString("Delete a day's data"):QString("Delete %1 days' data").arg(days.size()));
    QVBoxLayout *v=new QVBoxLayout(this);
    QString which;
    if(days.size()==1)
    {
        const pppdelete::Day &d=days[0];
        which=d.day.isValid()?pppjob::day_name(d.day):d.name;
    }
    else which=QString("%1 days").arg(days.size());
    QLabel *head=new QLabel(QString("Move the data of %1 to %2? Untick what you want to keep.")
        .arg(which,pppdelete::trash_name()),this);
    head->setWordWrap(true);
    v->addWidget(head);
    //(a tick box a kind, its count and size; disabled with nothing that can go)
    const QString tips[3]={
        "the day's RINEX file in the daily folder, and any .partN files the receiver kept beside it",
        "the day's PPP results: the best one and the earlier ones kept beside it",
        "the day's folder of downloaded products (orbits, clocks, biases): downloaded again when the day is processed"};
    for(Kind k:all_kinds)
    {
        int n=0,can=0;
        qint64 bytes=0;
        QStringList whys;
        for(const pppdelete::Day &d:days)
            for(const pppdelete::Item &it:d.items)
            {
                if(it.kind!=k)continue;
                n++;
                if(it.keep.isEmpty()){can++;bytes+=it.bytes;}
                else if(!whys.contains(it.keep))whys<<it.keep;
            }
        QString name=pppdelete::kind_name(k);
        name[0]=name[0].toUpper();
        QString text;
        if(n==0)text=QString("%1: none").arg(name);
        else if(can==0)text=QString("%1: can't be deleted now").arg(name);
        else text=QString("%1: %2 %3, %4").arg(name).arg(can)
            .arg(QString(k==Kind::Products?(can==1?"folder":"folders"):(can==1?"file":"files")),pppdelete::size_text(bytes));
        QCheckBox *b=new QCheckBox(text,this);
        b->setObjectName("ppp_delete_"+pppdelete::kind_name(k));
        b->setChecked(can>0);
        b->setEnabled(can>0);
        if(n==0)b->setToolTip("there's nothing of this kind for "+(days.size()==1?QString("this day"):QString("these days")));
        else if(can==0)b->setToolTip("kept: "+whys.join("; "));
        else b->setToolTip(tips[kind_index(k)]+(whys.isEmpty()?QString():"\nkept: "+whys.join("; ")));
        boxes[kind_index(k)]=b;
        connect(b,&QCheckBox::toggled,this,&DeleteDaysDialog::update_list);
        v->addWidget(b);
    }
    //(what will go, each file and folder with its size; what's kept, and why)
    QScrollArea *sa=new QScrollArea(this);
    sa->setWidgetResizable(true);
    sa->setFrameShape(QFrame::StyledPanel);
    list_label=new QLabel(sa);
    list_label->setObjectName("ppp_delete_list");
    list_label->setTextFormat(Qt::PlainText);
    list_label->setTextInteractionFlags(Qt::TextSelectableByMouse);
    list_label->setAlignment(Qt::AlignLeft|Qt::AlignTop);
    list_label->setMargin(6);
    sa->setWidget(list_label);
    sa->setMinimumHeight(160);
    v->addWidget(sa,1);
    total_label=new QLabel(this);
    total_label->setObjectName("ppp_delete_total");
    v->addWidget(total_label);
    if(!skipped.isEmpty())
    {
        QLabel *sk=new QLabel("Not deleted: "+skipped.join("; ")+".",this);
        sk->setObjectName("ppp_delete_skipped");
        sk->setWordWrap(true);
        v->addWidget(sk);
    }
    QLabel *note=new QLabel("Products can be downloaded again: they're fetched when the day is processed. A day whose "
                            "results alone are deleted is processed again by itself if Settings > PPP's “Process each "
                            "day by itself once its GPS day is over” is on (days of the last week); otherwise press "
                            "Process. Everything goes to "+pppdelete::trash_name()+", from where it can be restored.",this);
    note->setObjectName("ppp_delete_note");
    note->setWordWrap(true);
    QFont f=note->font();
    f.setPointSizeF(qMax(7.0,f.pointSizeF()-1.0));
    note->setFont(f);
    v->addWidget(note);
    QDialogButtonBox *bb=new QDialogButtonBox(QDialogButtonBox::Cancel,this);
#ifdef Q_OS_WIN
    ok=bb->addButton("Move to Recycle Bin",QDialogButtonBox::AcceptRole);
#else
    ok=bb->addButton("Move to Trash",QDialogButtonBox::AcceptRole);
#endif
    ok->setObjectName("ppp_delete_ok");
    bb->button(QDialogButtonBox::Cancel)->setDefault(true);
    connect(bb,&QDialogButtonBox::accepted,this,&QDialog::accept);
    connect(bb,&QDialogButtonBox::rejected,this,&QDialog::reject);
    v->addWidget(bb);
    resize(620,440);
    update_list();
}

QVector<Kind> DeleteDaysDialog::kinds() const
{
    QVector<Kind> v;
    for(Kind k:all_kinds)
    {
        const QCheckBox *b=boxes[kind_index(k)];
        if(b&&b->isEnabled()&&b->isChecked())v<<k;
    }
    return v;
}

QCheckBox *DeleteDaysDialog::box(Kind k) const
{
    return boxes[kind_index(k)];
}

QString DeleteDaysDialog::listing() const
{
    return list_label?list_label->text():QString();
}

void DeleteDaysDialog::update_list()
{
    const QVector<Kind> want=kinds();
    QStringList lines;
    qint64 total=0;
    int count=0;
    for(const pppdelete::Day &d:days)
    {
        if(days.size()>1)
        {
            if(!lines.isEmpty())lines<<QString();
            lines<<(d.day.isValid()?pppjob::day_name(d.day):d.name);
        }
        bool any=false;
        for(Kind k:all_kinds)
            for(const pppdelete::Item &it:d.items)
            {
                if(it.kind!=k)continue;
                any=true;
                const QString what=QDir::toNativeSeparators(it.path)+(it.dir?QString(QDir::separator()):QString());
                //(what's kept, why on a line of its own: it reads without scrolling)
                if(!it.keep.isEmpty())
                    lines<<QString("  kept: %1 (%2)\n      %3").arg(what,pppdelete::size_text(it.bytes),it.keep);
                else if(!want.contains(k))
                    lines<<QString("  kept: %1 (%2)\n      %3 unticked").arg(what,pppdelete::size_text(it.bytes),pppdelete::kind_name(k));
                else
                {
                    lines<<QString("  %1 (%2)").arg(what,pppdelete::size_text(it.bytes));
                    total+=it.bytes;
                    count++;
                }
            }
        if(!any)lines<<"  nothing on disk for this day";
    }
    list_label->setText(lines.join("\n"));
    total_label->setText(count?QString("To %1: %2 %3, %4.").arg(pppdelete::trash_name()).arg(count)
                                   .arg(QString(count==1?"item":"items"),pppdelete::size_text(total))
                              :QString("Nothing ticked will go."));
    ok->setEnabled(count>0);
}

// ------------------------------------------------- the results' confirmation

//(a result's three lines as the Result list has them, and its file's name
//and size: the folder, the same for all, is said once under the list)
static QString result_lines(const pppjob::DayResult &r,bool best,qint64 bytes)
{
    QString solution=pppjob::day_result_solution(r);
    if(pppjob::result_too_short(r))
        solution+=QString(" · too little data for PPP to settle (under %1 h)").arg(pppjob::min_ppp_hours,0,'f',1);
    return QString("%1%2\n      %3\n      %4\n      %5 (%6)")
        .arg(best?QString("★ Best: "):QString(),pppjob::day_result_products(r),pppjob::day_result_data(r),solution,
             QFileInfo(r.path).fileName(),pppdelete::size_text(bytes));
}

DeleteResultsDialog::DeleteResultsDialog(const QString &what,const pppdelete::ResultsPlan &plan,const QString &lead,
                                         QWidget *parent)
    :QDialog(parent)
{
    setObjectName("ppp_delete_results_dialog");
    setWindowTitle(what);
    QVBoxLayout *v=new QVBoxLayout(this);
    const int n=plan.going.size(),total=n+plan.left.size();
    const QString day=plan.day.isValid()?pppjob::day_name(plan.day):QString("the day");
    QString which;
    if(total==1)which=QString("the only result for %1").arg(day);
    else if(n==total)which=QString("all %1 results for %2").arg(total).arg(day);
    else which=QString("%1 of the %2 results for %3").arg(n).arg(total).arg(day);
    QLabel *head=new QLabel(lead.isEmpty()?QString("Move %1 to %2?").arg(which,pppdelete::trash_name())
                                          :QString("%1: move %2 to %3?").arg(lead,which,pppdelete::trash_name()),this);
    head->setObjectName("ppp_delete_results_head");
    head->setWordWrap(true);
    QFont hf=head->font();
    hf.setBold(true);
    head->setFont(hf);
    v->addWidget(head);
    //(each one going: its products, data, solution, and its file with its size)
    QStringList blocks;
    qint64 bytes=0;
    for(int i=0;i<n;i++)
    {
        const qint64 b=plan.going_bytes.value(i,0);
        bytes+=b;
        blocks<<result_lines(plan.going[i],plan.best_going&&(i==0),b);
    }
    QScrollArea *sa=new QScrollArea(this);
    sa->setWidgetResizable(true);
    sa->setFrameShape(QFrame::StyledPanel);
    list_label=new QLabel(sa);
    list_label->setObjectName("ppp_delete_results_list");
    list_label->setTextFormat(Qt::PlainText);
    list_label->setTextInteractionFlags(Qt::TextSelectableByMouse);
    list_label->setAlignment(Qt::AlignLeft|Qt::AlignTop);
    list_label->setWordWrap(true);
    list_label->setMargin(6);
    list_label->setText(blocks.join("\n\n"));
    sa->setWidget(list_label);
    sa->setMinimumHeight(170);
    v->addWidget(sa,1);
    QLabel *total_label=new QLabel(QString("To %1: %2 %3, %4, from %5").arg(pppdelete::trash_name()).arg(n)
        .arg(QString(n==1?"file":"files"),pppdelete::size_text(bytes),QDir::toNativeSeparators(plan.results_dir)),this);
    total_label->setObjectName("ppp_delete_results_total");
    total_label->setWordWrap(true);
    total_label->setTextInteractionFlags(Qt::TextSelectableByMouse);
    v->addWidget(total_label);
    //(what's left, and the day's best then)
    QString left;
    if(plan.left.isEmpty())
        left="None will be left: the day shows as not processed (its observation file stays).";
    else
    {
        const pppjob::DayResult &b=plan.left[0];
        const QString best=pppjob::day_result_products(b)+" · "+
            ((b.hours>=0)?QString("%1 h used").arg(b.hours,0,'f',1):QString("hours used unknown"))+" · "+
            pppjob::day_result_solution(b);
        const QString count=(plan.left.size()==1)?QString("1 result"):QString("%1 results").arg(plan.left.size());
        left=plan.best_going?QString("Left: %1. The day's best (★) then: %2.").arg(count,best)
                            :QString("Left: %1. The day's best (★) stays: %2.").arg(count,best);
        if(plan.disk_best_going)
            left+=QString(" It takes the name %1, the day's result the Days list, the Time series and gnss_ppp's next "
                          "run read.").arg(QFileInfo(pppjob::result_file(plan.results_dir,plan.day)).fileName());
    }
    after_label=new QLabel(left,this);
    after_label->setObjectName("ppp_delete_results_after");
    after_label->setWordWrap(true);
    v->addWidget(after_label);
    QLabel *note=new QLabel(pppdelete::recreate_rule_text()+" Everything goes to "+pppdelete::trash_name()+
                            ", from where it can be restored; what can't is deleted for good only if you say so.",this);
    note->setObjectName("ppp_delete_results_note");
    note->setWordWrap(true);
    QFont f=note->font();
    f.setPointSizeF(qMax(7.0,f.pointSizeF()-1.0));
    note->setFont(f);
    v->addWidget(note);
    QDialogButtonBox *bb=new QDialogButtonBox(QDialogButtonBox::Cancel,this);
#ifdef Q_OS_WIN
    QPushButton *ok=bb->addButton("Move to Recycle Bin",QDialogButtonBox::AcceptRole);
#else
    QPushButton *ok=bb->addButton("Move to Trash",QDialogButtonBox::AcceptRole);
#endif
    ok->setObjectName("ppp_delete_results_ok");
    ok->setEnabled(n>0);
    bb->button(QDialogButtonBox::Cancel)->setDefault(true);
    connect(bb,&QDialogButtonBox::accepted,this,&QDialog::accept);
    connect(bb,&QDialogButtonBox::rejected,this,&QDialog::reject);
    v->addWidget(bb);
    resize(660,480);
}

QString DeleteResultsDialog::listing() const
{
    return list_label?list_label->text():QString();
}

QString DeleteResultsDialog::after() const
{
    return after_label?after_label->text():QString();
}
