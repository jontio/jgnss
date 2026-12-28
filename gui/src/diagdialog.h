#ifndef GNSS_GUI_DIAGDIALOG_H
#define GNSS_GUI_DIAGDIALOG_H

//Help, "Save a diagnostic report...": the report's files listed, each shown
//as it'll be saved (the secrets out, the positions rounded), "Include exact
//positions" (off by default: diag::exact_positions_default), and Save...;
//and on a page of its own the self-test. Its checks are this computer's
//alone; the NTRIP caster is asked only when Test is pressed, so opening the
//window sends nothing anywhere (diagreport.h)

#include "diagreport.h"

#include <QDialog>

class QCheckBox;
class QLabel;
class QPlainTextEdit;
class QPushButton;
class QTabWidget;
class QTreeWidget;
class NtripLoginTest;
namespace ntriptest {struct Result;}

class DiagnosticDialog:public QDialog
{
    Q_OBJECT
public:
    //(IN: what the window knows; its checks are run here, without the caster)
    explicit DiagnosticDialog(const diag::Inputs &in,QWidget *parent=nullptr);
    //(the report as it'll be saved: the box's choice)
    const diag::Report &report() const {return rep;}
    bool exact_positions() const;
    void set_exact_positions(bool on);
    const QVector<diag::Check> &checks() const {return in.checks;}
    //(the Self-test page, or the Report page, shown)
    void show_selftest();
    void show_report();
    //(the file named NAME chosen in the list, shown beside it)
    void choose(const QString &name);
    //(the report written to PATH, as Save... writes it)
    bool save_to(const QString &path,QString &error);
    //(the caster asked: Test's button)
    void test_caster();
    //(the self-test run again: Run again's button. The caster's answer, if
    //it was asked, is kept)
    void run_checks();
signals:
    void saved(const QString &path);
private:
    diag::Inputs in;
    diag::Report rep;
    QTabWidget *tabs=nullptr;
    QCheckBox *exact=nullptr;
    QTreeWidget *files=nullptr;
    QPlainTextEdit *preview=nullptr;
    QLabel *summary=nullptr;
    QTreeWidget *checks_view=nullptr;
    QPushButton *test_b=nullptr;
    NtripLoginTest *caster=nullptr;
    void rebuild();
    void show_file();
    void fill_checks();
    void caster_done(const ntriptest::Result &r);
    void save();
};

#endif
