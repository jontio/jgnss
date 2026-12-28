#ifndef GNSS_GUI_SNAPSHOT_H
#define GNSS_GUI_SNAPSHOT_H

//What the receiver sends (PROTOCOL.md), as plain structs. Numbers it
//doesn't know (null) are NaN.

#include <QJsonObject>
#include <QString>
#include <QVector>

#include <cmath>

struct SatInfo
{
    QString id;          //"G07"
    QChar sys;           //'G', 'E', 'C' or 'J'
    int prn=0;
    int state=0;         //0 searching, 1 pulling in, 2 tracking with no time yet, 3 with its time
    double cn0=qQNaN();
    double el=qQNaN(),az=qQNaN();
    bool used=false,excluded=false,masked=false;
    double doppler=qQNaN(),locked_s=qQNaN();
    double pr=qQNaN(),L=qQNaN();
    double res=qQNaN(),mp=qQNaN(),iono=qQNaN(),tropo=qQNaN();
    QString loop;
    bool aided=false,time_from_rx=false;
    int nav=0;
    QString eph;
    int iod=-1;
    double eph_age=qQNaN();
    int health=0;
    bool healthy=true,has_healthy=false;//(the receiver's own call, from receivers that send it)
    //the signal its range in the last fix is from ("L1C/A", "L1C", "E1",
    //"B1C"; empty if not in it), and its L1C channel (GPS III, QZSS: state as
    //state's, -1 none; alone: it has no C/A, the rest of the row is L1C's)
    QString sig;
    //(a module's input, an LC29H's) its second band: L5, E5a, B2a; empty none
    QString sig2;
    double cn0_2=qQNaN();
    double pr2=qQNaN(),L2=qQNaN(),doppler2=qQNaN(),locked2_s=qQNaN();
    //(the Satellites table's: this row is the satellite's second band's)
    bool second=false;
    int l1c_state=-1;
    double l1c_cn0=qQNaN();
    bool l1c_alone=false;
    //(with a C/A beside it: its L1C channel's own values)
    double l1c_pr=qQNaN(),l1c_L=qQNaN(),l1c_doppler=qQNaN(),l1c_locked_s=qQNaN(),l1c_mp=qQNaN();
    QString l1c_loop;
    bool l1c_aided=false;
    int l1c_nav=0;
    //(the Satellites table's: this row is the satellite's L1C, under its C/A)
    bool l1c_row=false;
};

struct SbasInfo
{
    int prn=0;
    double cn0=qQNaN();
    bool used=false;
};

struct FixInfo
{
    bool ok=false;
    double lat=qQNaN(),lon=qQNaN(),height=qQNaN(),height_msl=qQNaN();
    double vel[3]={qQNaN(),qQNaN(),qQNaN()};
    double hdop=qQNaN(),vdop=qQNaN();
    double sigma[3]={qQNaN(),qQNaN(),qQNaN()};
    int used_g=0,used_e=0,used_c=0,used_j=0;
    int sbas=0;
    QString solver,iono;
    double first_fix=qQNaN();
    double clock_bias=qQNaN(),clock_drift=qQNaN();
    int used() const {return used_g+used_e+used_c+used_j;}
};

//what the receiver keeps for its next run (its state, PROTOCOL.md): the
//values it learns about this receiver and the satellites' data it holds.
//From the receiver while it runs (have), else read from the state's folder
//(from_folder)
struct StateInfo
{
    struct Learned
    {
        QString key;         //as in last_fix.txt: oscillator_offset_hz, galileo_minus_gps_m, beidou_minus_gps_m,
                             //qzss_minus_gps_m, l1c_minus_ca_m; lo_minus_sample_clock_hz (each run's, not kept)
        double value=qQNaN();
        bool this_run=false; //worked out this run (else the state's)
        int week=0;          //when it was measured: GPS week and seconds (0: not known)
        double tow=qQNaN();
        int n=0;             //from how many fixes (the oscillator's: satellites)
        double now=qQNaN();  //(the delays, from a running receiver) the filters' value now, while it isn't learnt this run yet
    };
    struct Held
    {
        QChar sys;           //G, E, C, J
        int eph=0,alm=0;     //satellites with an ephemeris, an almanac
        double eph_age=qQNaN(),alm_age=qQNaN();//s since the newest's toe and toa
    };
    bool have=false;
    bool from_receiver=false;
    QString dir;
    QVector<Learned> learned;
    QVector<Held> held;
    //(read from the folder: its last fix and when the files were written)
    double lat=qQNaN(),lon=qQNaN(),height=qQNaN();
    int fix_week=0;
    double fix_tow=qQNaN();
    qint64 saved_ms=0;       //(ms since 1970, the newest file's)
    int base=0;              //(a base_position.txt)
    //the state in a folder, now being GPS week and seconds now (for the ages)
    static StateInfo from_folder(const QString &dir,int week_now,double tow_now);
};

//RTK against a base station (PROTOCOL.md's rtk; have false: the receiver
//has no base)
struct RtkInfo
{
    bool have=false;
    QString mode;            //fixed, float, dgnss, none
    double t=qQNaN(),age=qQNaN(),ratio=qQNaN();
    double need=qQNaN();     //the ratio a fix needs now (receivers since 1 December)
    bool kinematic=false,says_kinematic=false;//(static or kinematic, if the receiver says)
    //(kinematic, receivers since 2 December) the antenna still now, and fixes
    //held (it can move and stay fixed)
    bool still=false,holding=false,says_still=false;
    //(receivers since 5 December) the float solution only, by choice: the
    //ambiguities are never fixed, so every epoch is float
    bool float_only=false,says_float_only=false;
    //(the distance guard, receivers since 8 December: PROTOCOL.md's limit)
    //fixed only within limit_km of the base on `bands` bands, again from
    //resume_km; base_km the distance it went by; too_far: float only for it
    //now. says_limit false: an older receiver
    bool says_limit=false,too_far=false;
    double limit_km=qQNaN(),resume_km=qQNaN(),base_km=qQNaN();
    int bands=1;
    //(too far, for the user: "float only: the base 25.0 km away, over the
    //10 km limit for one band"; SHORT "the base 25.0 km away: too far to
    //fix"; empty when it isn't)
    QString far_words(bool short_form=false) const;
    //for the user, kinematic: what to do (keep still to fix, or move); empty
    //static, or from a receiver that doesn't say
    QString kinematic_advice() const;
    //(the SDR's, receivers since 5 December; says_held false: older ones and
    //an LC29H's) the DDs held now (whether or not there are enough to hold:
    //holding says) and for how long it's been holding, the last epoch solved
    //(seconds of signal), none solved for over 2.5 s (the mode and the rest
    //that one's, carried on), a held fix found wrong and dropped with none
    //held since, those dropped this run, and (--rtk-known) what's held is
    //the known place's, not yet checked by the filter that holds nothing
    bool says_held=false;
    int held_dd=0;
    double held_s=qQNaN(),solved=qQNaN();
    bool carried=false,rechecking=false,known_unchecked=false;
    qint64 dropped=0;
    //the fix's state for the user, beside its mode: "held", "not held",
    //"re-checking" (fixed; float, re-checking alone), empty if the receiver
    //doesn't say (before 2 December) or it isn't recent()
    QString hold_word() const;
    //"held (11 DDs, 42 s)" ("held (the known place, unchecked; 11 DDs,
    //42 s)"), "not held", "re-checking", with ", carried 4 s" when it is;
    //empty as hold_word
    QString state_text() const;
    //shorter, for a line that's already long: "held 11 DDs" (" · unchecked"),
    //"not held", "re-checking", with " · carried" when it is
    QString state_short() const;
    //what that means for the user, a line or two ('\n' between; empty:
    //nothing to say. Not held, kinematic: nothing, its advice says it)
    QString state_note() const;
    //(carried: seconds since the epoch it's carried on from; NaN: it isn't)
    double carried_s() const {return (says_held&&carried&&std::isfinite(solved)&&std::isfinite(t))?t-solved:qQNaN();}
    int sats=0,dd=0,fixed_dd=0;
    //(receivers since 5 December, display only: a Float's best-ratio
    //candidate, of the phase double differences there were, and why it
    //didn't fix (ratio, share, coherence, residuals, confirm, other, none).
    //Not said: says_cand false (an LC29H path doesn't))
    int cand_na=-1,cand_of=0;
    double cand_coh=qQNaN();
    QString cand_why;
    bool says_cand=false;
    //(receivers since 8 December, display only: a Float's position is the
    //best integer equivariant one, BIE: the integer candidates' places
    //weighed, not the float's own. says_bie false: a receiver that doesn't say)
    bool bie=false,says_bie=false;
    //(a Float given out as BIE, the receiver says: recent and float)
    bool is_bie() const {return says_bie&&bie&&(mode=="float");}
    //(an LC29H's, receivers since 7 December, display only: the test its
    //first fixes go by, the candidates' weights: the chance its best
    //candidate's integers are wrong this epoch (NaN: not tried), the most a
    //fix takes, and the ambiguities a set needs for it. says_post false: a
    //receiver that doesn't fix so (the SDR's ratio test) or doesn't say)
    double post_fail=qQNaN(),post_need=qQNaN();
    int post_n=0;
    bool says_post=false;
    double lat=qQNaN(),lon=qQNaN(),height=qQNaN();
    double enu[3]={qQNaN(),qQNaN(),qQNaN()};
    double baseline=qQNaN();
    double sigma_enu[3]={qQNaN(),qQNaN(),qQNaN()};
    QString base_name,base_antenna;
    int base_id=-1;
    double base_lat=qQNaN(),base_lon=qQNaN(),base_height=qQNaN();
    bool connected=false;
    qint64 bytes=0;
    QString caster_state;
    QString datum;           //the base's datum (empty: not known; LINZ's NZGD2000)
    qint64 epochs=0,fixed=0,floated=0;
    double first_fix=qQNaN();
    //(receivers since 3 December) its position is the one the receiver's
    //giving out now: false, the corrections have stopped (or the carrier
    //phase can't carry it on) and this is the last, as it was
    bool current=true,says_current=false;
    //(RTK's position is where the antenna is now: current, or from a
    //receiver that doesn't say, the last epoch solved under 10 s old)
    bool recent() const {return (mode!="none")&&!mode.isEmpty()&&std::isfinite(age)&&(says_current?current:(age<10));}
    //(the ratio as shown: once fixes are held, the float ambiguities are
    //pulled onto the integers and it's huge, which says nothing more)
    QString ratio_text() const {return !std::isfinite(ratio)?QString("-"):((ratio>=1000)?QString("over 999"):QString::number(ratio,'f',1));}
};

//the input module's own position (an LC29H's: its own RTK, with the same
//corrections; PROTOCOL.md's ext; have false: no module)
struct ExtInfo
{
    bool have=false;
    QString name,firmware;
    QString mode;            //fixed, float, dgnss, single, dr, none
    int quality=0;           //GGA's
    double t=qQNaN();
    double lat=qQNaN(),lon=qQNaN(),height=qQNaN(),height_msl=qQNaN();
    int sats=0;
    double hdop=qQNaN(),age=qQNaN();
    int station=-1;
    double epe[3]={qQNaN(),qQNaN(),qQNaN()};//its own error estimate, north, east, down (m)
    double d_h=qQNaN(),d_v=qQNaN();//from the receiver's own RTK at the same second, both fixed (m)
    qint64 epochs=0,fixed=0,floated=0;
    double first_fix=qQNaN();
    bool ok() const {return have&&(quality>0)&&std::isfinite(lat)&&std::isfinite(lon);}
};

//the receiver's NMEA over TCP server (PROTOCOL.md's nmea_tcp, receivers
//since 8 December; have false: none): a phone's QField and other apps
struct NmeaTcpInfo
{
    bool have=false;
    QString listen;          //the address it listens on: 127.0.0.1 this computer only, * every address
    int port=0;
    int clients=0;           //connected now
    qint64 served=0,dropped=0;//connections taken this run, and dropped for falling behind
};

//the receiver's NTRIP caster (PROTOCOL.md's ntrip_caster, receivers since
//10 December; have false: none): each mountpoint's clients, its own first,
//and the relay's (--ntrip-relay-mount: another caster's corrections
//passed on) with its upstream
struct CasterInfo
{
    bool have=false;
    int port=0;
    struct Mount
    {
        QString name;
        int clients=0;           //streaming now
        qint64 served=0;         //streams started this run
        bool relay=false;
    };
    QVector<Mount> mounts;
    QString upstream;            //(the relay's: HOST:PORT/MOUNT)
    bool upstream_connected=false;
    qint64 upstream_bytes=0,relay_frames=0;
    QString upstream_state;
    //(a line for the RTK tab: "GNSS 1 client · AUCK00NZL0 (passed on) 2 clients")
    QString words() const;
};

//the compact radio link (PROTOCOL.md's radio_out and radio_in, receivers
//since 10 December; have false: none): a base sending its corrections to a
//one-way radio, a rover taking them from one
struct RadioInfo
{
    bool out=false,in=false;
    //(radio_out)
    QString out_link,out_state;
    double rate=0,bytes_per_s=0,refresh=0;
    int every=1;
    bool whole=false,fits=true;
    qint64 out_packets=0,out_bytes=0,epochs_in=0,epochs_sent=0,queued=0;
    //(what's sent: "base", our own base's measurements, or "corrections",
    //the NTRIP client's, from its mount point, signals "rover" or "all":
    //receivers since 11 December; before, "base")
    QString source="base",from,signal_set;
    //(radio_in)
    QString in_link,in_state;
    bool connected=false,joined=false;
    qint64 in_bytes=0,packets=0,lost=0,bad_crc=0,epochs=0,partial=0;
    double age=qQNaN(),cells_pct=0;
    int in_every=0;
    //(lines for the RTK tab and the base: "Radio: 1234 packets, 12 lost
    //(1.0%), 0 bad, the last 0.8 s ago; joined; an epoch every 5 s")
    QString in_words() const;
    QString out_words() const;
};

//where the antenna is now: RTK's position while it's solving (its last
//epoch recent), else the fix's. Its mode as the map's track has it
struct Position
{
    bool ok=false;
    int mode=0;              //1 standalone, 3 SBAS (the receiver's own fix), else RTK's: 2 code only, 4 fixed, 5 float
                             //(survey points: 6 dropped on the map, not measured; 7 a PPP result;
                             //8 a design point, typed: exact; 9 a copy of a LINZ mark; 10 the RTK
                             //base's position as it sends it)
    double t=qQNaN();        //the solution's time, seconds of signal (a new one: a new t)
    QString utc;             //(the snapshot's)
    double lat=qQNaN(),lon=qQNaN();
    double h=qQNaN();        //above the ellipsoid
    double h_msl=qQNaN();    //above sea level (EGM96: the fix's geoid height)
    double sigma_h=qQNaN(),sigma_v=qQNaN();//1 sigma: horizontal (drms) and up
    QString datum;           //WGS84 for the receiver's own fix; RTK's: the base's, if known
    QString base;            //RTK's base station
    //as it's kept (points.json, CSV): fixed, float, code only, sbas, standalone, map
    //(survey points' kinds: ppp, design; points.json writes them for older
    //builds as standalone and map, with a "kind")
    static QString mode_name(int mode);
    //as it's shown: RTK fixed, RTK float, RTK code only, SBAS, Standalone, On the map,
    //PPP, Design
    static QString kind(int mode);
    static bool is_rtk(int mode) {return (mode==2)||(mode==4)||(mode==5);}
    //(better: RTK fixed, float, code only, SBAS, standalone)
    static int rank(int mode);
};

struct Snapshot
{
    double t=0;
    int gps_week=0;
    double gps_tow=qQNaN();
    QString utc;
    int leap_seconds=18;
    FixInfo fix;
    QString input;
    double fs=0;
    qint64 lost=-1,behind=-1;
    QVector<SatInfo> sats;
    QVector<SbasInfo> sbas;
    StateInfo state;         //(from receivers since 30 November)
    RtkInfo rtk;
    ExtInfo ext;
    NmeaTcpInfo nmea_tcp;
    CasterInfo caster;
    RadioInfo radio;

    static Snapshot from_json(const QJsonObject &o);
    //(a fix message, --fix-rate: its times, fix and RTK solution over this
    //snapshot's; the satellites and the rest as they were)
    void apply_fix(const QJsonObject &o);
    Position position() const;
};

#endif
