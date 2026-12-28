#ifndef GNSS_GUI_STARTHELP_H
#define GNSS_GUI_STARTHELP_H

//Errors that offer the fix: which page of the Settings window puts right
//what stopped a start. A setting the GUI can see is wrong already names
//its page (ReceiverSettings::problem's "(Corrections)"); a receiver that
//stopped before it got going says why in what it printed (a serial port
//that isn't there, no SDR found, the GUI's port in use, an option it
//doesn't know). No display: gnss_gui_ux_tests.

#include <QString>
#include <QStringList>

namespace starthelp {

//the Settings window's pages, in its order (SettingsDialog's add_page):
//"Input", "Satellites", ... "Datums"
const QStringList &page_names();
//(the page a message names in brackets, "... (Corrections).": its index;
//-1 none)
int page_of(const QString &message);
//"Settings › Corrections"
QString page_label(int page);

//a receiver that stopped before it got going, from what it printed (and
//the input it was started with: sdrplay, rtlsdr, lc29h, file, ...): the
//page that puts it right (-1: none can) and why, in a line
struct Advice
{
    int page=-1;
    QString why;
};
Advice advise(const QStringList &printed,const QString &input);

}

#endif
