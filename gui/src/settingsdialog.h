#ifndef GNSS_GUI_SETTINGSDIALOG_H
#define GNSS_GUI_SETTINGSDIALOG_H

//The Settings window: how the GUI starts gnss_receiver, a page each for the
//input, the satellites, the positions, what it writes, tracking and the
//program, with the command line that makes underneath (to copy into a
//terminal too).

#include "pppjob.h"
#include "receiversettings.h"
#include "serialprobe.h"

#include <QDialog>
#include <QHostAddress>
#include <QPair>
#include <QVector>

#include <functional>

class DatumsPage;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QGroupBox;
class QLabel;
class QLineEdit;
class QListWidget;
class QPlainTextEdit;
class QRadioButton;
class QSpinBox;
class QTableWidget;
class QToolButton;
class QStackedWidget;

class NtripLoginTest;

//(the Output page's NMEA over TCP, "One address:": this computer's own IPv4
//addresses offered, each with what it is, Tailscale's first (the one a
//phone away from home reaches it on))
struct ListenChoice
{
    QString address;   //(as saved, and given to the receiver: 100.101.102.103)
    QString label;     //(Tailscale, local network, or the interface's name)
};
//(an address's label: Tailscale for 100.64.0.0/10, local network for the
//private ranges (10/8, 172.16/12, 192.168/16), otherwise the interface's
//human-readable name)
QString listen_label(const QHostAddress &a,const QString &interface_name);
//(the choices from (address, interface name) pairs: IPv4 only, no loopback,
//each once; Tailscale's first, then the others as found)
QVector<ListenChoice> listen_choices(const QVector<QPair<QHostAddress,QString>> &found);
//(this computer's: the addresses of its interfaces that are up, with their
//names)
QVector<QPair<QHostAddress,QString>> this_computers_addresses();
//(whether an address is one of this computer's now, IPv6 too; a name, not
//an address, can't be told here: yes)
bool is_this_computers(const QString &address);

class SettingsDialog:public QDialog
{
    Q_OBJECT
public:
    //(the Input, Corrections and Program pages' rows: for the cards and the
    //errors that say which page puts them right, starthelp.h's names)
    static constexpr int PageInput=0;
    static constexpr int PageCorrections=4;
    static constexpr int PageProgram=7;
    //(the PPP page's row in the list: for the tab's Settings... button)
    static constexpr int PagePPP=8;
    //(the Map page's: the Map tab's track)
    static constexpr int PageMap=9;
    //(the Datums page's: the datums the PPP result shows, LINZ's files)
    static constexpr int PageDatums=10;
    //(the Survey page's: the antenna height, the stake-out tolerance, the
    //points file's backups)
    static constexpr int PageSurvey=11;
    //a survey point, for the positions it can fill in (rough start, known
    //position, the base's): its name, LAT,LON,Hmsl (H 0 if it isn't known,
    //fine for the rough start but not the others), its kind and datum, and
    //whether it's the reference (the one the fixes are compared with)
    //(and its id, by which the base's is kept, and its datum as it was
    //measured: "NZGD2000", "WGS84", "ITRF2020", "" not known)
    struct Place
    {
        QString name,text,about;
        bool has_height=false,reference=false;
        QString id,datum;
    };
    SettingsDialog(const ReceiverSettings &s,const QVector<Place> &places,QWidget *parent=nullptr);
    ReceiverSettings settings() const;
    void show_page(int i);
    //(the PPP tab's "Turn them on": the PPP page, its daily files ticked and
    //the box focused, for OK to save)
    void turn_on_daily_files();
    //(the receiver started from here is running: its state isn't cleared
    //under it)
    void set_receiver_running(bool r);
    //the size it opens at: the one it had when it was last closed (within
    //the screen AVAIL), else, the first time, 90% of the screen's height and
    //up to 1040 wide, never under 880x640 (until 8 Dec: 880x640 every time)
    static QSize opening_size(const QRect &avail,const QSize &kept);
    //(its size kept as it closes, by OK, Cancel or the window's close)
    void done(int r) override;
    //the command line under the pages: shown or folded (remembered; folded
    //at first), its toggle "Command line"
    void show_command(bool on);
    bool command_shown() const;
    //Find devices (the Input page): the serial ports listened to, read only,
    //for a GNSS module, only when it's clicked (serialprobe.h). PORTS the
    //GUI's own receiver uses are left alone
    void set_ports_in_use(const QStringList &ports) {ports_in_use=ports;}
    void find_devices();
    //(the tests': the ports to listen to instead of the receiver's
    //--list-serial, the time at each baud rate, and what was found)
    std::function<QStringList()> port_lister;
    int probe_ms=1200;
    const QVector<serialprobe::Port> &found_ports() const {return found;}
private:
    QStringList ports_in_use;
    QVector<serialprobe::Port> found;
    QPushButton *find_b=nullptr;
    QLabel *found_label=nullptr;
    //(the serial ports there are: the receiver's --list-serial, else
    //Linux's /dev/ttyUSB* and /dev/ttyACM*)
    QStringList serial_port_names();
    QToolButton *command_toggle=nullptr;
    bool receiver_running=false;
    QLabel *state_here=nullptr;
    QPushButton *forget_device=nullptr,*delete_state=nullptr;
    void update_state_here();
    void clear_state(bool device_only);
    QListWidget *page_list;
    QStackedWidget *pages;
    QPlainTextEdit *command=nullptr;
    QLabel *problem=nullptr;
    QVector<Place> places;
    //(a button whose menu puts a survey point's position in the box; need
    //its height for the known position and the base's)
    QToolButton *places_button(QLineEdit *box,bool need_height);
    //the input
    QRadioButton *in_sdrplay,*in_file,*in_raw,*in_tcp,*in_sim,*in_rtlsdr,*in_lc29h;
    QVector<QWidget *> in_boxes;//(the chosen input's options shown, the others hidden)
    QDoubleSpinBox *rf;
    QCheckBox *bias_t;
    QSpinBox *lna;
    QComboBox *gain;
    QSpinBox *agc_dbfs,*gr;
    QComboBox *bandwidth,*sdr_rate;
    QLineEdit *serial;
    QDoubleSpinBox *rtl_rf,*rtl_gain,*rtl_rate;
    QCheckBox *rtl_bias_t,*rtl_gain_auto;
    QLineEdit *rtl_serial;
    QComboBox *lc29h_port,*lc29h_baud;
    QLineEdit *lc29h_record;
    void list_serial_ports();
    QLineEdit *file;
    QDoubleSpinBox *file_offset;
    QLineEdit *raw,*tcp;
    QGroupBox *raw_box;
    QComboBox *format;
    QDoubleSpinBox *rate;
    QSpinBox *sim_seconds;
    QCheckBox *realtime;
    QDoubleSpinBox *seconds;
    QLineEdit *tuner_offset;
    //the satellites
    QCheckBox *gps,*galileo,*beidou,*qzss,*l1c,*cold;
    QComboBox *sbas;
    QCheckBox *sbas_service_area;
    QLineEdit *approx,*time,*almanac,*nav;
    //the positions
    QComboBox *dynamics,*solver,*iono,*fix_rate;
    QCheckBox *fix_gps,*fix_galileo,*fix_beidou,*cn0_deficit;
    QDoubleSpinBox *el_mask,*cn0_mask,*smoothing,*el_hyst,*cn0_hyst;
    QLineEdit *ref;
    //what it writes
    QLineEdit *obs,*nav_out,*nmea,*csv_dir,*state_dir,*sbas_log;
    QDoubleSpinBox *obs_interval;
    //(NMEA over TCP, a phone's QField: on, its port and listen address (this
    //computer only, every address, or one of this computer's, picked from
    //its list or typed), the NMEA file's sentences, and the warning while
    //it's open beyond this computer or on an address that isn't its)
    QCheckBox *nmea_tcp,*nmea_extra;
    QSpinBox *nmea_tcp_port;
    QComboBox *nmea_tcp_listen_mode;
    QComboBox *nmea_tcp_listen;
    QLabel *nmea_tcp_open;
    //(the daily RINEX files: on the PPP page, beside the folder PPP
    //processes, though they're the receiver's (ReceiverSettings))
    QCheckBox *obs_daily_on;
    QLineEdit *obs_daily;
    QComboBox *obs_daily_interval;
    QString daily_dir() const;   //(the folder they're saved into, where the receiver puts it)
    QCheckBox *no_state;
    QCheckBox *ntrip,*rtcm_eph_gps,*rtcm_eph_qzss,*rtcm_eph_gal,*rtcm_eph_bds;
    QSpinBox *ntrip_port,*rtcm_station;
    QLineEdit *ntrip_mount,*ntrip_user,*ntrip_password,*rtcm_file,*base;
    //(the caster's listen address (every address, this computer only, or
    //one typed), whether it must have a password, and the warning while it
    //has none)
    QComboBox *ntrip_listen_mode;
    QComboBox *ntrip_listen;
    QCheckBox *ntrip_require;
    //(the corrections passed on: Also pass on ..., as mount point [name])
    QCheckBox *ntrip_relay=nullptr;
    QLineEdit *ntrip_relay_mount=nullptr;
    QLabel *ntrip_open;
    QComboBox *rtcm_msm;
    QComboBox *nav_out_version;
    QDoubleSpinBox *base_survey;
    //(where the base's antenna is: a survey point (the main way, its own
    //datum with it), typed with its datum beside it, or surveyed; and what
    //datum that is, said under them)
    QRadioButton *base_from_point=nullptr,*base_typed=nullptr,*base_surveyed=nullptr;
    QComboBox *base_point=nullptr,*base_datum=nullptr;
    QLabel *base_datum_note=nullptr;
    void update_base_datum_note(const ReceiverSettings &s);
    //(the base's datum for RTK: Automatic or one chosen)
    QComboBox *rtk_datum=nullptr;
    //RTK
    QCheckBox *rtk,*rtk_gga,*rtk_float_only,*rtk_bie;
    QRadioButton *rtk_caster,*rtk_from_file,*rtk_radio=nullptr;
    //(the compact radio link: the base's sending, a rover's taking)
    QCheckBox *radio_out=nullptr,*radio_eph=nullptr,*radio_whole=nullptr,*radio_all=nullptr;
    QComboBox *radio_out_port=nullptr,*radio_out_baud=nullptr,*radio_rate=nullptr,*radio_in_port=nullptr,*radio_in_baud=nullptr;
    //(what the radio sends: "base", this receiver's measurements, or
    //"corrections", the Corrections page's caster's)
    QComboBox *radio_from=nullptr;
    bool radio_from_corrections() const;
    QDoubleSpinBox *radio_rate_bps=nullptr;
    QLabel *radio_need=nullptr;
    void update_radio_need();
    void list_ports_into(QComboBox *box);
    QLineEdit *rtk_host,*rtk_user,*rtk_password,*rtk_record,*rtk_file;
    QSpinBox *rtk_port;
    QComboBox *rtk_mount,*rtk_mode;
    QLabel *rtk_mount_about,*rtk_hint;
    //(the distance guard: fixed only within these of the base, one band's
    //and two bands'; the warning while either is raised past its default)
    QDoubleSpinBox *rtk_max_km=nullptr,*rtk_max_km2=nullptr;
    QLabel *rtk_max_km_warn=nullptr;
    void update_max_km_warning();
    //(Test the login: the caster's list, then the receiver's own request
    //with the user and password; its answer in plain words, never the
    //password. LINZ's login asked for by name; the solution's note fitted
    //to the input, an LC29H's two bands or an SDR's one)
    QPushButton *rtk_test=nullptr;
    QLabel *rtk_test_result=nullptr,*rtk_login_note=nullptr,*rtk_solution_note=nullptr;
    NtripLoginTest *login_test=nullptr;
    void test_login();
    void update_corrections_notes();
    struct Mount
    {
        QString name,identifier,format,systems,country;
        double lat=0,lon=0;
        bool nmea=false;
        double km=-1;            //from here (-1 not known)
    };
    QVector<Mount> mounts;       //(the caster's sourcetable, once fetched)
    void fetch_sourcetable(bool nearest);
    void show_mount();
    bool here(double &lat,double &lon) const;
    //tracking
    QCheckBox *fixed_loops,*no_vector,*octave_loops,*no_bit_prediction,*keep_repeats,*narrow_channel_search;
    //(GPS and QZSS C/A's half cycle: the receiver core review's R5, each off
    //until a live test)
    QCheckBox *ca_half_reset,*ca_half_bits_on,*ca_half_tlm;
    QSpinBox *ca_half_bits;
    QSpinBox *threads;
    QLineEdit *extra;
    //the program
    QLineEdit *program;
    QSpinBox *port;
    //PPP (kept in the GUI's [ppp] group, not in ReceiverSettings)
    QLineEdit *ppp_station,*ppp_cache,*ppp_antenna,*ppp_arp;
    QComboBox *ppp_set,*ppp_signals,*ppp_ar;
    QCheckBox *ppp_cache_only,*ppp_keep_superseded,*ppp_auto_upgrade;
    QCheckBox *ppp_auto_process=nullptr;//(each finished day processed by itself: opt-in)
    QDoubleSpinBox *ppp_mask;
    QDoubleSpinBox *ppp_predicted_hours=nullptr;//(a near-real-time run's predicted part used, hours past its observed end)
    QTableWidget *ppp_sources;
    //(the station: the folder the receiver saves its daily files into,
    //shown and followed while ticked; else a folder of its own, kept while
    //the tick shows the receiver's)
    QCheckBox *ppp_station_same;
    QString ppp_station_own;
    void ppp_update_station();
    void ppp_load_sources();
    void ppp_fill_sources(const QVector<pppjob::SourceRule> &rules);
    void ppp_set_defaults();
    bool ppp_save(QString &error);
    QVector<pppjob::SourceRule> ppp_rules() const;

    QWidget *page_input();
    QWidget *page_satellites();
    QWidget *page_positions();
    QWidget *page_output();
    QWidget *page_base();
    QWidget *page_corrections();
    QWidget *page_tracking();
    QWidget *page_program();
    QWidget *page_ppp();
    //the Map tab's (kept in the GUI's [map] group: MapSettings, not
    //ReceiverSettings): the datum it draws in, the fixes its track keeps, the
    //points it draws
    QWidget *page_map();
    QComboBox *map_datum=nullptr;
    QCheckBox *map_local_too=nullptr;  //(local time in brackets after UTC: timeshown.h)
    QSpinBox *map_track_points=nullptr,*map_drawn_points=nullptr;
    //(LINZ's geodetic marks: shown or not, the LDS API key, what's in the
    //cache and its date, and the download of the whole country's)
    QCheckBox *map_marks=nullptr;
    QLineEdit *map_lds_key=nullptr;
    QLabel *marks_cached=nullptr,*marks_status=nullptr,*marks_sources=nullptr;
    QPushButton *marks_get=nullptr;
    void marks_show_info();
    //(the map's backgrounds (tilesources.h): LINZ Basemaps' API key, what
    //it is, how to get one, and where each background comes from)
    QGroupBox *map_backgrounds(const MapSettings &m);
    QLineEdit *map_basemaps_key=nullptr;
    QLabel *basemaps_status=nullptr,*tiles_sources=nullptr;
    void tiles_show_info();
    void map_set_defaults();
    void map_save() const;
    //(the Datums page: datumspage.h; its settings are the GUI's [datums])
    DatumsPage *datums_page=nullptr;
    //surveying's (the GUI's [survey] group: SurveySettings): the antenna's
    //height above the mark, the stake-out tolerance, the backups kept
    QWidget *page_survey();
    QDoubleSpinBox *survey_antenna=nullptr,*survey_tolerance=nullptr;
    QSpinBox *survey_backups=nullptr;
    void survey_set_defaults();
    void survey_save() const;
    void add_page(const QString &icon,const QString &name,const QString &title,QWidget *w);
    QWidget *path_row(QLineEdit *&e,const QString &placeholder,const QString &filter,int kind);
    void set_from(const ReceiverSettings &s);
    void update_command();
};

#endif
