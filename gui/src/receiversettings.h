#ifndef GNSS_GUI_RECEIVERSETTINGS_H
#define GNSS_GUI_RECEIVERSETTINGS_H

//How the GUI starts gnss_receiver: what the Settings window sets, kept in
//the GUI's settings, and the command line that makes. The defaults are the
//receiver's own, so an option is only on the command line when it's changed;
//the one exception is the SDRs' antenna power (bias-T), on by the GUI's
//default since 9 Dec (--bias-t).

#include <QList>
#include <QProcessEnvironment>
#include <QString>
#include <QStringList>

#include <functional>

struct ReceiverSettings
{
    //the program, and the port it talks to the GUI on
    QString program;              //empty: found (find_program)
    int port=7790;
    //the input: sdrplay, file, raw, tcp, sim, rtlsdr or lc29h
    QString input="sdrplay";
    double rf_mhz=1575.92;
    //(the antenna powered through the socket: on by default since 9 Dec, the
    //user's choice, as a GNSS antenna is nearly always an active one. The
    //GUI's default alone: the receiver's own stays off, so --bias-t is on
    //its command line; settings saved keep what was saved)
    bool bias_t=true;
    int lna=3;
    bool agc=true;
    int agc_dbfs=-30;
    int gr=40;
    int bandwidth_khz=8000;
    int rate_khz=8000;            //the RSP's sample rate (4000: about half the CPU, for slower computers)
    QString serial;
    //an RTL-SDR dongle (rtlsdr), as --rtlsdr's defaults
    double rtl_rf_mhz=1575.42;
    bool rtl_bias_t=true;         //(as bias_t: on by default since 9 Dec)
    bool rtl_gain_auto=true;      //chosen by the receiver at the start
    double rtl_gain=40;           //dB, when not
    double rtl_rate_msps=2.4;
    QString rtl_serial;
    //a Quectel LC29H GNSS module on a serial port (lc29h): its own
    //measurements, no SDR
    QString lc29h_port;           //COM5, /dev/ttyUSB0
    int lc29h_baud=115200;
    QString lc29h_record;         //everything it sends kept (appended) to this file; empty: not
    QString file;                 //a wav recording
    double file_offset=0;
    QString raw;                  //a raw IQ file
    QString tcp;                  //host:port of a raw IQ server
    QString format="s16";
    double rate_msps=8;
    double sim_seconds=40;
    bool realtime=false;          //files and the simulator: no faster than real time
    double seconds=0;             //0: all of it
    QString tuner_offset;         //Hz; empty: from the file's name, or the default
    //the satellites
    bool gps=true,galileo=true,beidou=true,qzss=true;
    bool l1c=true;                //GPS III's and QZSS's L1C too (--l1c; off: --l1c off)
    QString sbas="auto";
    bool sbas_service_area=true;  //with auto, stop tracking an SBAS whose own grid leaves this position out (--sbas-service-area)
    QString approx;               //LAT,LON,H; empty: the last fix
    QString time;                 //empty: the recording's start, or the clock
    QString almanac,nav;
    bool cold=false;
    //the positions
    QString dynamics="walk";      //static, walk or car
    int fix_rate=1;               //positions given out a second (--fix-rate): 1, 2, 5 or 10
    QString solver="filter";      //filter, least-squares or graphic
    double elevation_mask=5,cn0_mask=20,smoothing=100;
    double elevation_hysteresis=2,cn0_hysteresis=2;//(in until this far below the masks)
    QString iono="auto";          //auto, klobuchar, nequick or bdgim
    bool cn0_deficit=false;
    bool fix_gps=true,fix_galileo=true,fix_beidou=true;
    QString ref;                  //LAT,LON,H to compare with; empty: none
    //what it writes
    QString obs,nav_out,nmea,csv_dir;
    QString obs_daily;            //RINEX 3.05 daily files' folder (empty: obs_daily_default())
    bool obs_daily_on=false;      //the daily files on (their own switch: a ticked box with no folder stayed off before)
    double obs_daily_interval=30; //s between their epochs (--obs-daily-interval when not the receiver's 30)
    static QString obs_daily_default();//(Documents/gnss_rinex)
    QString obs_daily_dir() const;//(the folder --obs-daily is given: obs_daily, else the default)
    QString sbas_log;             //every SBAS message decoded, appended as EMS (--sbas-log)
    int nav_out_version=3;        //3 (BeiDou's fitted to B1I's form) or 4 (each as it was sent)
    double obs_interval=1;
    //NMEA over TCP (--nmea-tcp): the positions as NMEA 4.11 (GGA, RMC, GSA,
    //GSV, GST, VTG) to a phone's or tablet's GIS app, QField 2.6 and later
    bool nmea_tcp=false;
    int nmea_tcp_port=10110;      //(IANA's for NMEA 0183)
    QString nmea_tcp_listen="127.0.0.1";//127.0.0.1 this computer only, * every address, or one of its addresses
    bool nmea_extra=false;        //(--nmea-extra) the NMEA file gets those sentences too, not GPGGA and GPRMC alone
    //(--nmea-tcp's argument: [ADDR:]PORT, the address left out for 127.0.0.1)
    QString nmea_tcp_arg() const;
    QString state_dir;            //the folder the states are in (empty: ~/.gnss_receiver): one for each input in it (input_state_dir)
    bool no_state=false;
    //an RTCM 3 base station: an NTRIP caster and/or a file
    bool ntrip=false;
    int ntrip_port=2101;
    QString ntrip_listen;         //the address it listens on: empty every address, 127.0.0.1 this computer only
    bool ntrip_require_password=false;//(--ntrip-require-password: no caster without one)
    QString ntrip_mount="GNSS";
    QString ntrip_user,ntrip_password;
    //(the user, 10 Dec: "this pc could connect to a linz station and could send
    //the same data via our caster ... it could be another mount point")
    //the caster also passes on the corrections from the Corrections page's
    //caster (its login there, never passed on), at mountpoint
    //ntrip_relay_mount ("": that caster's own mount point's name), to any
    //number of clients with the caster's user and password
    //(--ntrip-relay-mount). With corrections off (rtk), they're passed on
    //only (--ntrip-relay-only: a base relaying them beside its own)
    bool ntrip_relay=false;
    QString ntrip_relay_mount;
    //(the relay's on: the caster on, the relay ticked; and its mountpoint's name)
    bool relay_on() const {return ntrip&&ntrip_relay;}
    QString relay_mount_name() const;
    QString rtcm_file;
    //(the user, 10 Dec: "one way broadcast info so multiple rovers can get
    //the ntrip info") the same stream, compact and lossless, to a one-way
    //radio's serial port (a LoRa module's USB serial): --compact-out
    //serial:PORT@BAUD, --compact-rate (a preset's name, or bytes a second
    //with radio_rate "custom"), --compact-eph off when unticked
    bool radio_out=false;
    QString radio_out_port;
    int radio_out_baud=9600;
    QString radio_rate="air-2.4k";
    double radio_rate_bps=200;
    bool radio_eph=true;
    bool radio_whole=false;          //every epoch whole (--compact-whole): a link that loses many packets
    //(the user, 11 Dec: "how do we say we want to send the stuff from the
    //ntrip server we are connected to (ie a linz station as the base) vs our
    //corrections using our measurments") what the radio sends: "base", this
    //receiver's own measurements as our base station; "corrections", the
    //Corrections page's caster's (LINZ's AUCK00NZL0, say: --compact-from
    //corrections, its --ntrip-client with RTK or for this alone), no base
    //of our own needed. Settings from before 11 Dec: "base"
    QString radio_from="base";
    bool radio_all_signals=false;    //(corrections) every signal the caster sends, not only our rovers' (--compact-signals all)
    bool radio_corrections() const {return radio_out&&(radio_from=="corrections");}
    //(the base on: the caster, a file, or the radio with our own measurements)
    bool base_on() const {return ntrip||!rtcm_file.isEmpty()||(radio_out&&!radio_corrections());}
    //(--compact-rate's argument)
    QString radio_rate_arg() const;
    int rtcm_msm=4,rtcm_station=0;
    bool rtcm_eph_gps=true,rtcm_eph_qzss=true,rtcm_eph_gal=true,rtcm_eph_bds=false;
    //where the base's antenna is (1006), and the datum that's in (the user,
    //9 Dec: "you should just select one of the survey points, and it's
    //already got the datum of each"): base_from "point", a survey point
    //(base_point its id, base_point_name its name as it was chosen): its
    //position (--base) and its own datum (--base-datum-out), as the point is
    //when the receiver starts, so an edit of the point follows; "typed",
    //base as typed, LAT,LON,H, and base_datum beside it ("" as measured,
    //not known: none passed); "survey" (or base empty), the state's if the
    //fixes agree, else surveyed: its datum the receiver's own fixes', WGS84
    //now, which the receiver says itself (nothing passed). "" (settings from
    //before 9 Dec, or none set): typed if base has a position, else
    //surveyed, their command line as it was
    QString base_from;
    QString base;                 //LAT,LON,H as typed
    QString base_datum;           //its datum (datum_choices' names); "" not known
    QString base_point,base_point_name;
    double base_survey=600;
    //RTK: corrections from a base station, from an NTRIP caster (LINZ's
    //PositioNZ-RT by default) or a recorded RTCM file
    bool rtk=false;
    QString rtk_source="caster";  //caster, file, or radio (our base's compact stream: --compact-in)
    QString radio_in_port;        //(radio) its serial port
    int radio_in_baud=9600;
    QString rtk_host="positionz-rt.linz.govt.nz";
    int rtk_port=2101;
    QString rtk_mount;
    QString rtk_user,rtk_password;//(the password to the receiver in its environment, never on its command line)
    bool rtk_gga=false;           //send the caster where we are (a network's virtual stations need it)
    QString rtk_record;           //the stream kept to a file
    QString rtk_file;             //a recorded stream to use instead
    QString rtk_mode="auto";      //auto (static with --dynamics static), static or kinematic
    bool rtk_float_only=false;    //the float solution only: never fixed (--rtk-float-only)
    //the distance guard (--rtk-max-km): fixed only while the base is within
    //this many km, one band's (an SDR's) and two bands' (an LC29H against a
    //base with both); beyond, float only (no BIE either). At most
    //rtk_max_km_most: no "off"
    double rtk_max_km=10,rtk_max_km2=15;
    static constexpr double rtk_max_km_most=30;//(gnss/rtk.h's rtk_max_km_limit)
    bool rtk_bie=true;            //while float, the candidates' places weighed (BIE); off: --rtk-bie off
    //the datum the base's positions are in, so RTK's are known to be in it:
    //"auto" (Automatic: LINZ's casters NZGD2000, this receiver's own caster
    //the datum it announces, else not known), or a name (datum_choices'),
    //--base-datum, which wins over what the base announces
    QString rtk_datum="auto";
    //tracking
    bool fixed_loops=false,no_vector=false,octave_loops=false,no_bit_prediction=false,keep_repeats=false;
    bool narrow_channel_search=false;//channels search only where their satellites can be (--narrow-channel-search)
    //GPS and QZSS C/A's half cycle (--ca-half-reset, --ca-half-bits N,
    //--ca-half-tlm): each off by default until a live test (the receiver
    //core review's R5), and only on the command line when on
    bool ca_half_reset=false,ca_half_bits_on=false,ca_half_tlm=false;
    int ca_half_bits=20;          //predicted bits in a row (20 to 40), when ca_half_bits_on
    int threads=0;                //0: all the cores
    QString extra;                //more options, as typed

    void load();
    void save() const;
    //the datums a base's position can be given in (Corrections' and Base
    //station's choices): the name the receiver takes (gnss/datums.h's
    //catalogue) and as a list shows it. NZGD2000; WGS84 now / ITRF2020
    //(WGS84, taken as ITRF2020); ITRF2014, 2008, 2005, 2000
    struct DatumChoice {QString name,label;};
    static QList<DatumChoice> datum_choices();
    //(a datum as the catalogue names it, "nzgd2000": NZGD2000; "" if it
    //doesn't know it, as a point's "the base's")
    static QString datum_name(const QString &d);
    //a survey point as the base's position: --base's LAT,LON,H (H above
    //EGM96, msl), its datum, its name, and whether it has a height
    struct BasePoint
    {
        QString text,datum,name;
        bool has_height=false;
    };
    //(the survey points, looked up by id: the main window's, set as it
    //starts; the tests' own. Unset, or the id not found: false)
    static std::function<bool(const QString &id,BasePoint &out)> point_lookup;
    //the base's position and its datum as the receiver gets them: the
    //point's (looked up now), or as typed; false: surveyed (none given)
    bool base_given(QString &position,QString &datum) const;
    //the passwords at rest (rtk_password, ntrip_password): on Windows
    //protected with DPAPI (CryptProtectData, this Windows user's key) under
    //KEY_protected; elsewhere as they are, in a settings file that only its
    //owner can read (0600: secure_settings_file). A plain one an older GUI
    //saved is protected on load, checked to open to the same text before
    //the plain one is removed; one that can't be protected stays plain
    //(never lost). GNSS_GUI_TEST_PROTECT=1: a stand-in protection, for the
    //tests on Linux
    static bool protect_secret(const QString &plain,QString &stored);
    static bool unprotect_secret(const QString &stored,QString &plain);
    //(the GUI's settings file made its owner's alone (0600), and made if it
    //isn't there, before anything is written to it: QSettings keeps a
    //file's mode when it saves. Not Windows, whose settings are the
    //registry's)
    static void secure_settings_file();
    //(the caster has no user and password: anyone who can reach its port
    //takes the stream, and the antenna's position)
    bool caster_open() const {return ntrip&&ntrip_user.isEmpty()&&ntrip_password.isEmpty();}
    //the arguments, with --gui-port (and --quiet: the GUI shows what the
    //status lines would)
    QStringList args() const;
    //the environment it starts with: the passwords (the caster's we serve,
    //GNSS_NTRIP_CASTER_PASSWORD; the corrections', GNSS_NTRIP_USER and
    //GNSS_NTRIP_PASSWORD), which a command line would show to anyone (ps,
    //the log)
    QProcessEnvironment environment() const;
    //what's wrong, if anything (empty if it's fine)
    QString problem() const;
    //the state (--state): each input has its own, in state_dir, as what one
    //learns about its receiver (its oscillator, its delays) and the
    //satellites' data it holds (a recording's are its time's) aren't
    //another's. state_input is sdrplay (sdrplay-SERIAL with a serial), file,
    //raw, tcp or sim; input_state_dir state_dir's folder of that name
    QString state_base() const;
    QString state_input() const;
    QString input_state_dir() const;
    //(before the receiver starts with it, the first time: an SDRplay's gets a
    //copy of a state kept in state_dir itself, as one was before each input
    //had its own; note says so)
    void prepare_state(QString &note) const;
    //the files a state has (the receiver writes these), and those that hold
    //what's learnt about the receiver, not the satellites: last_fix.txt's
    //lines with these keys
    static QStringList state_files();
    static QStringList device_keys();
    //the program: the one set, else gnss_receiver on the PATH, beside
    //jgnss, or in the repository's src/build next to gui/build
    QString find_program() const;
    //a command line to paste into a shell, and an argument quoted for one
    static QString quoted(const QString &program,const QStringList &args);
    static QString quote_arg(const QString &a);
    //(the arguments for a log: a password given as --ntrip-user USER:PASSWORD
    //(typed in More options) shown as USER:...)
    static QStringList redacted(const QStringList &args);
};

//The Map tab's own settings (the Settings window's Map page; the GUI's
//[map] group, nothing to do with the receiver's command line)
struct MapSettings
{
    //the fixes the track keeps (a point a second at most: 86,400 is a day);
    //past it the oldest are dropped, from the drawing, the statistics and
    //Export track alike
    static constexpr int track_default=86400,track_min=1000,track_max=1000000;
    int track_points=track_default;
    //the most points of the track drawn, the newest first (trackdraw.h):
    //what drawing it costs, whatever its length and the zoom
    static constexpr int drawn_default=20000,drawn_min=1000,drawn_max=1000000;
    int drawn_points=drawn_default;
    //the default datum (mapdatum.h): the map draws in it, comparisons are
    //made in it, and points are shown in it unless they say otherwise.
    //"auto" (Automatic, the default since 9 Dec: the local datum where the
    //receiver is, MapDatum::automatic_at: NZGD2000 in New Zealand);
    //"nzgd2000", New Zealand's inside LINZ's deformation model (its aerial
    //photos and map data are in it; elsewhere positions as measured);
    //"nztm2000" (its grid: drawn as NZGD2000, coordinates as easting and
    //northing); "itrf2020-own" (ITRF2020 at each position's own epoch);
    //"itrf2020-today"; "wgs84" (now, as ITRF2020 at today's date);
    //"itrf2014-today"; the framework's further views (datums())
    QString datum="auto";
    static QStringList datums();
    //LINZ's geodetic marks on the map (marks.h): shown or not (the Map
    //tab's panel has it too), and the LINZ Data Service's API key their
    //download needs (free, from data.linz.govt.nz: the user's own; kept
    //here, never logged, shown or put on a command line)
    bool marks=false;
    QString lds_key;
    //LINZ Basemaps' API key, for the LINZ aerial and LINZ Topo backgrounds
    //(tilesources.h): not the LDS key. Free with no account: LINZ's page
    //makes one. Kept as the LDS key is, sent only in LINZ's request header,
    //never logged, shown or put in a URL
    QString basemaps_key;
    //the times the GUI shows (timeshown.h): always UTC first, labelled;
    //local time too, in brackets after it, when this is on (off by default:
    //UTC alone, the user's rule of 9 Dec). Until 9 Dec midday "Show times
    //in" local time or UTC: a saved local time reads as on. What's stored
    //and written keeps its own time system
    bool local_too=false;
    static MapSettings load();
    void save() const;
};

//The datums' settings (the Settings window's Datums page; the GUI's
//[datums] group)
struct DatumSettings
{
    //LINZ's deformation model and NZGeoid2016 downloaded by themselves, once,
    //from their sources (Settings, PPP: kinds DEFMODEL and GEOID) when the
    //default datum needs them and the products' cache hasn't got them
    //(datumfetch.h). On by default (9 Dec 2026); off: only the Datums page's
    //Download and a PPP result fetch them
    bool auto_download=true;
    static DatumSettings load();
    void save() const;
};

//Surveying's settings (the Settings window's Survey page; the GUI's
//[survey] group, nothing to do with the receiver's command line)
struct SurveySettings
{
    //the antenna's height above the mark, m, to its reference point (ARP):
    //Mark point's default (each point keeps its own), and the pole's height
    //Navigate takes off for cut and fill. 0: the antenna itself
    static constexpr double antenna_max=100.0;
    double antenna_height=0.0;
    //staking out with RTK fixed: arrived within this, mm (else the fix's
    //own accuracy, twice its sigma)
    static constexpr double tolerance_default=20.0,tolerance_min=1.0,tolerance_max=5000.0;
    double tolerance_mm=tolerance_default;
    //points.json's earlier versions kept (points-backups/ beside it: one
    //written before each change), 0 none
    static constexpr int backups_default=20,backups_max=1000;
    int backups=backups_default;
    static SurveySettings load();
    void save() const;
};

#endif
