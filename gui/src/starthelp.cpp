#include "starthelp.h"

#include <QRegularExpression>

namespace starthelp {

const QStringList &page_names()
{
    //(SettingsDialog's pages in their order: its constructor's add_page
    //calls, and PagePPP, PageMap, PageDatums, PageSurvey; gnss_gui_settings_tests
    //checks the window's list against this)
    static const QStringList names={"Input","Satellites","Positions","Output","Corrections","Base station","Tracking","Program",
                                    "PPP","Map","Datums","Survey"};
    return names;
}

int page_of(const QString &message)
{
    //(the last bracketed page name: "There's no recording x.wav (Input).")
    static const QRegularExpression re("\\(([A-Za-z ]+)\\)");
    int page=-1;
    QRegularExpressionMatchIterator it=re.globalMatch(message);
    while(it.hasNext())
    {
        const QString name=it.next().captured(1).trimmed();
        for(int i=0;i<page_names().size();i++)if(page_names()[i].compare(name,Qt::CaseInsensitive)==0)page=i;
    }
    return page;
}

QString page_label(int page)
{
    if((page<0)||(page>=page_names().size()))return "Settings";
    return QString::fromUtf8("Settings › ")+page_names()[page];
}

Advice advise(const QStringList &printed,const QString &input)
{
    Advice a;
    const QString all=printed.join('\n');
    auto has=[&](const char *t){return all.contains(QLatin1String(t),Qt::CaseInsensitive);};
    const int input_page=0,program_page=7,tracking_page=6;
    //(the LC29H's serial port: not there, or not this user's, or another
    //program's)
    if(has("serial ports there are")||((input=="lc29h")&&has("can't open")))
    {
        a.page=input_page;
        a.why=has("dialout")?QString("The LC29H's serial port isn't yours to open: on Linux, add yourself to the dialout group and log in again.")
             :(has("another program")?QString("Another program has the LC29H's serial port open: close it, or choose the port again.")
                                     :QString("The LC29H's serial port isn't there: plug it in, or choose its port again (Settings, Input lists the ports there are)."));
        return a;
    }
    //(the antenna power, on by default since 9 Dec, asked of an SDR that
    //can't give it: an RSP other than the 1A and 1B, an RTL-SDR or a
    //librtlsdr without the call)
    if(has("--bias-t is only done for"))
    {
        a.page=input_page;
        a.why="This RSP can't power the antenna from here (only an RSP1A or RSP1B can): untick \"Power the antenna through the antenna socket (bias-T)\" (Input).";
        return a;
    }
    if(has("RTL-SDR won't switch its bias-T on")||has("no bias-T call"))
    {
        a.page=input_page;
        a.why=has("no bias-T call")?QString("This receiver's librtlsdr can't power the antenna (it needs 2.0 or later): untick \"Power the antenna through the antenna socket (bias-T)\" (Input).")
                                   :QString("The RTL-SDR won't power the antenna (only a dongle with a bias-T can, an RTL-SDR Blog V3 or V4): untick \"Power the antenna through the antenna socket (bias-T)\" (Input).");
        return a;
    }
    //(the RSP there, but another program has it: another receiver (another
    //jgnss window's, say) or SDRconnect)
    if(has("can't select the RSP"))
    {
        a.page=input_page;
        a.why="The RSP is in use: another receiver (another JGNSS window's?) or SDRconnect has it. Stop that one first.";
        return a;
    }
    if(has("no SDRplay RSP")||has("SDRplay's API isn't installed")||has("no SDRplay support"))
    {
        a.page=input_page;
        a.why=has("isn't installed")?QString("SDRplay's API isn't installed: install it from SDRplay, then start again.")
             :(has("no SDRplay support")?QString("This receiver was built without SDRplay support.")
                                        :QString("No SDRplay RSP found: is it plugged in, and SDRconnect (or anything else using it) closed?"));
        return a;
    }
    if(has("RTL-SDR")&&(has("no RTL-SDR")||has("can't open the RTL-SDR")||has("without librtlsdr")))
    {
        a.page=input_page;
        a.why=has("without librtlsdr")?QString("This receiver was built without RTL-SDR support.")
             :(has("can't open the RTL-SDR")?QString("The RTL-SDR is there but another program (or the TV driver) has it.")
                                            :QString("No RTL-SDR found: is it plugged in?"));
        return a;
    }
    if(has("--gui-port")&&has("can't listen"))
    {
        a.page=program_page;
        a.why="The GUI's port is in use: another receiver is running on it (another JGNSS window's?): stop it, or give this one another port.";
        return a;
    }
    //(the other ports a receiver listens on: NMEA over TCP's, and its own
    //NTRIP caster's)
    if(has("--nmea-tcp")&&has("can't listen"))
    {
        a.page=3;
        a.why="The NMEA over TCP port is in use: another receiver (another JGNSS window's?) or another program serves it. "
              "Stop that one, or choose another port (Output).";
        return a;
    }
    if(has("can't listen on"))
    {
        a.page=5;
        a.why="The base station's caster port is in use: another receiver (another JGNSS window's?) or caster has it. "
              "Stop that one, or choose another port (Base station).";
        return a;
    }
    if(has("unknown option"))
    {
        a.page=tracking_page;
        a.why="The receiver doesn't know an option it was given: the extra options (Settings, Tracking) or an older receiver program.";
        return a;
    }
    if(((input=="file")||(input=="raw"))&&(has("can't open")||has("no such file")||has("not a wav")))
    {
        a.page=input_page;
        a.why="The recording can't be read: choose it again.";
        return a;
    }
    return a;
}

}
