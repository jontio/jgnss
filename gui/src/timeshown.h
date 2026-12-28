#ifndef GNSS_GUI_TIMESHOWN_H
#define GNSS_GUI_TIMESHOWN_H

//The times the GUI shows. UTC is the standard (the user, 9 Dec 2026): every
//time is shown in UTC first, "UTC" after it, "08:30:05 UTC", "6 Dec 2026
//13:28 UTC". Local time is shown only in brackets after the UTC time ("any
//local time should be in brackets"), and only when Settings, Map, "Also
//show local time" is ticked (off by default): "08:30:05 UTC (21:30:05
//NZDT)", "6 Dec 2026 13:28 UTC (7 Dec 02:28 NZDT)". Never alone, never
//first. The status bar, the log's own lines, the RTK and PPP tabs, the
//plots' time axes (UTC), the points, the map's popups and the rest go
//through here. Only what's shown: what's stored and written keeps its own
//time system (RINEX GPS time; NMEA, points.json, the exports and file names
//UTC). No display: the tests set the zone and the choice.
//(Until 9 Dec 2026 midday it was "Show times in" local time (the default)
//or UTC, kept as map/times = "local" or "utc"; a saved "local" is read as
//"also show local time" ticked)

#include <QDateTime>
#include <QObject>
#include <QString>
#include <QTimeZone>

class QSettings;

class TimeShown:public QObject
{
    Q_OBJECT
public:
    static TimeShown *shared();
    //(the setting's key, true or false; MapSettings (receiversettings.h)
    //keeps it with the Map page's. old_key: the earlier "Show times in")
    static constexpr const char *key="map/local_too";
    static constexpr const char *old_key="map/times";
    //(the choice as ST has it: its own key, else the earlier one's "local")
    static bool saved_choice(const QSettings &st);
    //local time in brackets after UTC (false, the default: UTC alone)
    static bool local_too();
    //(the choice, from Settings' OK or a test; changed() said when it's new)
    static void set_local_too(bool on);
    //(the settings read again)
    static void load();
    //(the tests': a zone to be "local" instead of the computer's; an
    //invalid one, the computer's again)
    static void set_local_zone(const QTimeZone &z);
    //T in UTC as Qt's FORMAT, "UTC" after it: "08:30:05 UTC" (never local)
    static QString utc_text(const QDateTime &t,const QString &format);
    //T in UTC as FORMAT and UTC after it, then local time in brackets when
    //it's chosen, as LOCAL_FORMAT (empty: FORMAT without its year):
    //"6 Dec 2026 13:28 UTC (7 Dec 02:28 NZDT)"
    static QString text(const QDateTime &t,const QString &format,const QString &local_format=QString());
    //(the bracket alone, " (21:30:05 NZDT)", or empty when local time isn't
    //chosen or T is invalid)
    static QString local_part(const QDateTime &t,const QString &local_format);
    //(UTC and local time both, whatever's chosen, local in brackets with
    //its offset: a tooltip's "6 Dec 2026 08:30:05 UTC (6 Dec 2026 21:30:05
    //NZDT, UTC+13)")
    static QString both(const QDateTime &t,const QString &format);
    //"08:30:05 UTC" (no SECONDS: "08:30 UTC"), local in brackets if chosen
    static QString time(const QDateTime &t,bool seconds=true);
    //"8 Dec 2026 08:30:05 UTC", local in brackets if chosen
    static QString date_time(const QDateTime &t,bool seconds=true);
    //its time alone when it's today (UTC's day), else with its day:
    //"08:30 UTC", "7 Dec 08:30 UTC"; local in brackets if chosen
    static QString when(const QDateTime &t,bool seconds=false);
    //a span: within one UTC day its times, "08:17–18:41 UTC"; across a
    //midnight both ends dated, "5 Dec 23:59 – 6 Dec 23:59 UTC"; local in
    //brackets if chosen, dated the same way by its own days, "08:17–18:41
    //UTC (6 Dec 21:17 – 7 Dec 07:41 NZDT)". Cut to the minute, both ends alike
    //(SECONDS: to the second)
    static QString range(const QDateTime &from,const QDateTime &to,bool seconds=false);
    //(the local zone's name at T: its short name ("NZDT", "NZST"), else its
    //offset ("UTC+13", "UTC+5:30", "UTC-3"; Windows' long names aren't used))
    static QString local_label(const QDateTime &t);
    //(an MJD, UTC's: its time; invalid for a NaN)
    static QDateTime from_mjd(double mjd);
    //(the receiver's UTC, "2026-11-28T00:43:05.9Z", or any ISO 8601 UTC
    //time without its zone: its time, to the second; invalid if it isn't one)
    static QDateTime from_utc_iso(const QString &s);
    //(the offset of the local zone at T from UTC, as "UTC+13")
    static QString offset_text(const QDateTime &t);
    //the Settings box's words, with the local zone now: "Also show local
    //time, in brackets after UTC (NZDT, UTC+13 now)"
    static QString local_choice_text();
signals:
    void changed();
private:
    TimeShown()=default;
};

#endif
