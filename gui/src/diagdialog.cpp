#include "diagdialog.h"
#include "look.h"
#include "ntriptest.h"

#include <QApplication>
#include <QCheckBox>
#include <QDialogButtonBox>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QFontDatabase>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMessageBox>
#include <QPainter>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSettings>
#include <QSplitter>
#include <QStandardPaths>
#include <QTabWidget>
#include <QTreeWidget>
#include <QVBoxLayout>

using diag::Check;
using diag::Status;

namespace {

QString human(qint64 n)
{
    if(n<1024)return QString("%1 bytes").arg(n);
    if(n<1024*1024)return QString("%1 kB").arg(n/1024.0,0,'f',1);
    return QString("%1 MB").arg(n/1048576.0,0,'f',1);
}

//(a check's state as a small round mark: a tick, a "!", a cross, a dash,
//an empty ring for not run; drawn, so it's the same in every style)
QIcon status_icon(Status s)
{
    const int n=16;
    QPixmap pm(n,n);
    pm.fill(Qt::transparent);
    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing);
    QColor c;
    switch(s)
    {
    case Status::Ok:c=QColor("#2e7d32");break;
    case Status::Warn:c=QColor("#ef6c00");break;
    case Status::Fail:c=QColor("#c62828");break;
    default:c=QColor("#9e9e9e");break;
    }
    if(s==Status::NotRun)
    {
        p.setPen(QPen(c,1.6));
        p.drawEllipse(QRectF(2,2,n-4,n-4));
        return QIcon(pm);
    }
    p.setPen(Qt::NoPen);
    p.setBrush(c);
    p.drawEllipse(QRectF(1,1,n-2,n-2));
    p.setPen(QPen(Qt::white,2.0,Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));
    switch(s)
    {
    case Status::Ok:
        p.drawPolyline(QPolygonF({QPointF(4.5,8.5),QPointF(7,11),QPointF(11.5,5.5)}));
        break;
    case Status::Warn:
        p.drawLine(QPointF(8,4),QPointF(8,9));
        p.drawPoint(QPointF(8,12));
        break;
    case Status::Fail:
        p.drawLine(QPointF(5,5),QPointF(11,11));
        p.drawLine(QPointF(11,5),QPointF(5,11));
        break;
    default:
        p.drawLine(QPointF(5,8),QPointF(11,8));
        break;
    }
    return QIcon(pm);
}

}

DiagnosticDialog::DiagnosticDialog(const diag::Inputs &inputs,QWidget *parent):QDialog(parent),in(inputs)
{
    setWindowTitle("Diagnostic report");
    setWindowIcon(look::icon("document-save"));
    QVBoxLayout *l=new QVBoxLayout(this);
    tabs=new QTabWidget(this);
    l->addWidget(tabs,1);

    //the report: what's in it, each file as it'll be saved
    QWidget *rp=new QWidget();
    QVBoxLayout *rl=new QVBoxLayout(rp);
    QLabel *intro=new QLabel("One zip to send when something's wrong: the builds, the settings, the logs, the receiver's state and "
                             "last snapshots, the PPP results and the folders' listings. Every file in it is listed here: click one "
                             "to see it as it'll be saved. Passwords, user names and keys are always taken out.",rp);
    intro->setWordWrap(true);
    rl->addWidget(intro);
    exact=new QCheckBox("Include exact positions (for a precise-positioning problem)",rp);
    exact->setObjectName("diag_exact");
    exact->setChecked(diag::exact_positions_default);
    exact->setToolTip("Off: every position in the report is rounded to about 1 km. On: they're exact, for a problem "
        "only exact positions show.");
    rl->addWidget(exact);
    QSplitter *split=new QSplitter(Qt::Horizontal,rp);
    files=new QTreeWidget(split);
    files->setObjectName("diag_files");
    files->setColumnCount(3);
    files->setHeaderLabels({"File","Size","What it is"});
    files->setRootIsDecorated(false);
    files->setUniformRowHeights(true);
    files->setSelectionMode(QAbstractItemView::SingleSelection);
    files->header()->setSectionResizeMode(0,QHeaderView::ResizeToContents);
    files->header()->setSectionResizeMode(1,QHeaderView::ResizeToContents);
    preview=new QPlainTextEdit(split);
    preview->setObjectName("diag_preview");
    preview->setReadOnly(true);
    preview->setLineWrapMode(QPlainTextEdit::NoWrap);
    preview->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    preview->setToolTip("the file as it'll be in the zip");
    split->addWidget(files);
    split->addWidget(preview);
    split->setStretchFactor(0,2);
    split->setStretchFactor(1,3);
    rl->addWidget(split,1);
    summary=new QLabel(rp);
    summary->setObjectName("diag_summary");
    summary->setWordWrap(true);
    rl->addWidget(summary);
    tabs->addTab(rp,look::icon("document-save"),"Report");

    //the self-test
    QWidget *tp=new QWidget();
    QVBoxLayout *tl=new QVBoxLayout(tp);
    QLabel *tintro=new QLabel("What this computer can check by itself. Nothing goes over the network: the NTRIP caster is asked "
                              "only when you press its Test. The results go in the report (selftest.txt).",tp);
    tintro->setWordWrap(true);
    tl->addWidget(tintro);
    checks_view=new QTreeWidget(tp);
    checks_view->setObjectName("diag_checks");
    checks_view->setColumnCount(3);
    checks_view->setHeaderLabels({"Check","Result",""});
    checks_view->setRootIsDecorated(false);
    checks_view->setWordWrap(true);
    checks_view->header()->setSectionResizeMode(0,QHeaderView::ResizeToContents);
    checks_view->header()->setSectionResizeMode(1,QHeaderView::Stretch);
    checks_view->header()->setSectionResizeMode(2,QHeaderView::ResizeToContents);
    checks_view->header()->setStretchLastSection(false);
    tl->addWidget(checks_view,1);
    QHBoxLayout *tb=new QHBoxLayout();
    QPushButton *again=new QPushButton(look::icon("view-refresh"),"Run again",tp);
    again->setToolTip("check again (the caster's answer, if it was asked, is kept)");
    connect(again,&QPushButton::clicked,this,&DiagnosticDialog::run_checks);
    tb->addStretch();
    tb->addWidget(again);
    tl->addLayout(tb);
    tabs->addTab(tp,look::icon("dialog-information"),"Self-test");

    QDialogButtonBox *bb=new QDialogButtonBox(QDialogButtonBox::Close,this);
    QPushButton *save_b=bb->addButton("Save...",QDialogButtonBox::AcceptRole);
    save_b->setObjectName("diag_save");
    save_b->setIcon(look::icon("document-save"));
    save_b->setDefault(true);
    connect(bb,&QDialogButtonBox::rejected,this,&QDialog::reject);
    connect(save_b,&QPushButton::clicked,this,&DiagnosticDialog::save);
    l->addWidget(bb);

    connect(exact,&QCheckBox::toggled,this,&DiagnosticDialog::rebuild);
    connect(files,&QTreeWidget::currentItemChanged,this,&DiagnosticDialog::show_file);
    resize(1000,640);
    //(the self-test first: its results are in the report)
    in.checks=diag::run_checks(in);
    fill_checks();
    rebuild();
}

bool DiagnosticDialog::exact_positions() const
{
    return exact->isChecked();
}

void DiagnosticDialog::set_exact_positions(bool on)
{
    exact->setChecked(on);
}

void DiagnosticDialog::show_selftest()
{
    tabs->setCurrentIndex(1);
}

void DiagnosticDialog::show_report()
{
    tabs->setCurrentIndex(0);
}

void DiagnosticDialog::choose(const QString &name)
{
    for(int i=0;i<files->topLevelItemCount();i++)
        if(files->topLevelItem(i)->text(0)==name)files->setCurrentItem(files->topLevelItem(i));
}

void DiagnosticDialog::rebuild()
{
    QApplication::setOverrideCursor(Qt::WaitCursor);
    const QString was=files->currentItem()?files->currentItem()->text(0):QString("README.txt");
    diag::Options o;
    o.exact_positions=exact->isChecked();
    rep=diag::build(in,o);
    files->blockSignals(true);
    files->clear();
    QTreeWidgetItem *keep=nullptr;
    for(const diag::File &f:rep.files)
    {
        QTreeWidgetItem *it=new QTreeWidgetItem(files,{f.name,human(f.data.size()),f.about});
        it->setTextAlignment(1,Qt::AlignRight|Qt::AlignVCenter);
        it->setToolTip(2,f.about);
        if(f.name==was)keep=it;
    }
    files->blockSignals(false);
    files->setCurrentItem(keep?keep:files->topLevelItem(0));
    show_file();
    QString err;
    const QByteArray z=zipwriter::make(diag::members(rep),err);
    summary->setText(QString("<b>%1 files, %2</b> (%3 zipped). Passwords, user names and keys are taken out; positions are %4.")
                     .arg(rep.files.size()).arg(human(rep.bytes()),z.isEmpty()?QString("can't be"):human(z.size()),
                          exact->isChecked()?QString("<b>exact</b>"):QString("rounded to about 1 km")));
    QApplication::restoreOverrideCursor();
}

void DiagnosticDialog::show_file()
{
    const QTreeWidgetItem *it=files->currentItem();
    preview->clear();
    if(!it)return;
    for(const diag::File &f:rep.files)
        if(f.name==it->text(0))
        {
            preview->setPlainText(QString::fromUtf8(f.data));
            break;
        }
}

void DiagnosticDialog::fill_checks()
{
    checks_view->clear();
    test_b=nullptr;
    for(const Check &c:in.checks)
    {
        QTreeWidgetItem *it=new QTreeWidgetItem(checks_view,{c.name,c.result,QString()});
        it->setIcon(0,status_icon(c.status));
        const QString tip=diag::status_word(c.status)+": "+c.result+(c.detail.isEmpty()?QString():"\n"+c.detail);
        it->setToolTip(0,tip);
        it->setToolTip(1,tip);
        it->setData(0,Qt::UserRole,c.id);
        if(c.id=="caster")
        {
            QString host;
            int port=2101;
            diag::caster_address(host,port);
            test_b=new QPushButton("Test",checks_view);
            test_b->setObjectName("diag_test_caster");
            test_b->setEnabled(!host.isEmpty()&&!(caster&&caster->running()));
            test_b->setToolTip(host.isEmpty()?QString("no caster set (Settings, Corrections)")
                                             :QString("ask %1:%2 for its list of mount points (no login, nothing else sent)").arg(host).arg(port));
            connect(test_b,&QPushButton::clicked,this,&DiagnosticDialog::test_caster);
            checks_view->setItemWidget(it,2,test_b);
        }
    }
}

void DiagnosticDialog::run_checks()
{
    Check tested;
    for(const Check &c:in.checks)if((c.id=="caster")&&(c.status!=Status::NotRun)&&(c.status!=Status::Info))tested=c;
    in.checks=diag::run_checks(in);
    if(!tested.id.isEmpty())
        for(Check &c:in.checks)if(c.id=="caster")c=tested;
    fill_checks();
    rebuild();
}

void DiagnosticDialog::test_caster()
{
    QString host;
    int port=2101;
    diag::caster_address(host,port);
    if(host.isEmpty()||(caster&&caster->running()))return;
    //(made only now: until Test, nothing could go to the network)
    if(!caster)
    {
        caster=new NtripLoginTest(this);
        connect(caster,&NtripLoginTest::finished,this,&DiagnosticDialog::caster_done);
        connect(caster,&NtripLoginTest::progress,this,[this](const QString &t)
        {
            for(int i=0;i<checks_view->topLevelItemCount();i++)
                if(checks_view->topLevelItem(i)->data(0,Qt::UserRole).toString()=="caster")checks_view->topLevelItem(i)->setText(1,t);
        });
    }
    //(no mount point, user or password: only the caster's list of mount
    //points, which anyone can have, as Settings' Get the list asks)
    NtripLoginTest::Params p;
    p.host=host;
    p.port=port;
    for(int i=0;i<checks_view->topLevelItemCount();i++)
        if(checks_view->topLevelItem(i)->data(0,Qt::UserRole).toString()=="caster")
            checks_view->topLevelItem(i)->setText(1,QString("asking %1:%2...").arg(host).arg(port));
    if(test_b)test_b->setEnabled(false);
    caster->start(p);
}

void DiagnosticDialog::caster_done(const ntriptest::Result &r)
{
    QString host;
    int port=2101;
    diag::caster_address(host,port);
    Check c{"caster","The NTRIP caster answers",Status::Fail,r.text,r.detail};
    //(its list came: it's there. The page's text asks for a mount point to
    //test a login with, which this doesn't)
    if((r.verdict==ntriptest::Verdict::NoChoice)||r.good())
    {
        c.status=Status::Ok;
        const int cut=(int)r.text.indexOf(". Choose");
        if(cut>0)c.result=r.text.left(cut+1);
    }
    c.detail=QString("Asked %1:%2 for its list of mount points (no login). ").arg(host).arg(port)+r.detail;
    for(Check &x:in.checks)if(x.id=="caster")x=c;
    fill_checks();
    rebuild();
}

bool DiagnosticDialog::save_to(const QString &path,QString &error)
{
    if(!zipwriter::save(path,diag::members(rep),error))return false;
    emit saved(path);
    return true;
}

void DiagnosticDialog::save()
{
    QSettings st;
    const QString dir=st.value("diag/dir",QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).toString();
    QString f=QFileDialog::getSaveFileName(this,"Save the diagnostic report",QDir(dir).filePath(diag::default_file_name()),"Zip (*.zip)");
    if(f.isEmpty())return;
    if(!f.endsWith(".zip",Qt::CaseInsensitive))f+=".zip";
    st.setValue("diag/dir",QFileInfo(f).absolutePath());
    QString err;
    if(!save_to(f,err))
    {
        QMessageBox::warning(this,"Save the diagnostic report",err);
        return;
    }
    QMessageBox::information(this,"Diagnostic report",
                             QString("Saved %1: %2 files.\n\nSend it to whoever asked for it. It has no passwords, user names or keys, "
                                     "and its positions are %3.").arg(QDir::toNativeSeparators(f)).arg(rep.files.size())
                             .arg(exact->isChecked()?QString("exact"):QString("rounded to about 1 km")));
    accept();
}
