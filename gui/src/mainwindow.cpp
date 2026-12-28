#include "mainwindow.h"
#include "antexfetch.h"
#include "build_info.h"
#include "cards.h"
#include "datumfetch.h"
#include "diagdialog.h"
#include "diagreport.h"
#include "exportdialog.h"
#include "heights.h"
#include "typepointdialog.h"
#include "logview.h"
#include "look.h"
#include "mapdatum.h"
#include "satellitetable.h"
#include "maptab.h"
#include "navtab.h"
#include "plotstab.h"
#include "points.h"
#include "pppjob.h"
#include "ppptab.h"
#include "routespanel.h"
#include "rtktab.h"
#include "receiversettings.h"
#include "settingsdialog.h"
#include "shortcuts.h"
#include "skytab.h"
#include "starthelp.h"
#include "statetab.h"
#include "statuspanel.h"
#include "timeshown.h"

#include <QApplication>
#include <QAbstractButton>
#include <QComboBox>
#include <QMenu>
#include <QPainter>
#include <QProgressDialog>
#include <QCloseEvent>
#include <QDateTime>
#include <QDir>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QFileDialog>
#include <QFileInfo>
#include <QInputDialog>
#include <QLabel>
#include <QListWidget>
#include <QMenuBar>
#include <QMessageBox>
#include <QProcess>
#include <QPushButton>
#include <QScreen>
#include <QSettings>
#include <QStatusBar>
#include <QTabWidget>
#include <QTableWidget>
#include <QTimeZone>
#include <QTimer>
#include <QToolBar>
#include <QToolTip>
#include <QVBoxLayout>

#include <algorithm>

MainWindow::MainWindow(const QString &host,quint16 port,QWidget *parent):QMainWindow(parent)
{
    setWindowTitle("JGNSS");
    setWindowIcon(look::app_icon());
    tabs=new QTabWidget(this);
    tabs->setDocumentMode(true);
    tabs->setIconSize(QSize(22,22));
    table=new SatelliteTable(this);
    log=new LogView(this);
    sky=new SkyTab(this);
    map=new MapTab(this);
    plots=new PlotsTab(this);
    state_tab=new StateTab(this);
    points=new SurveyPoints(this);
    //(the Base station's survey point, looked up as the receiver starts:
    //its position and datum as the point is then)
    ReceiverSettings::point_lookup=[this](const QString &id,ReceiverSettings::BasePoint &out){return base_point(id,out);};
    rtk_tab=new RtkTab(this);
    plots->also_on(rtk_tab->position_plot(),rtk_tab->ratio_plot());
    connect(rtk_tab,&RtkTab::shown,plots,&PlotsTab::catch_up);
    ppp_tab=new PppTab(points,this);
    points_tab=new PointsTab(points,this);
    nav=new NavTab(points,this);
    routes_tab=new RoutesPanel(points,this);
    map->set_points(points);
    tabs->addTab(sky,look::icon("weather-clear-night"),"Sky");
    tabs->addTab(table,look::icon("view-list-details"),"Satellites");
    tabs->addTab(map,look::icon("applications-internet"),"Map");
    tabs->addTab(nav,look::icon("go-next"),"Navigate");
    tabs->addTab(rtk_tab,look::icon("network-wireless-connected-100"),"RTK");
    tabs->addTab(ppp_tab,look::icon("applications-science"),"PPP");
    tabs->addTab(points_tab,look::icon("flag-green"),"Points");
    tabs->addTab(routes_tab,look::icon("draw-path"),"Routes");
    tabs->addTab(plots,look::icon("office-chart-area"),"Plots");
    tabs->addTab(state_tab,look::icon("document-save"),"State");
    tabs->addTab(log,look::icon("utilities-log-viewer"),"Log");
    //(the window's smallest size mustn't follow what the tabs hold, a
    //satellite's details or the map's statistics: they scroll instead, and
    //the window never grows by itself, past the bottom of the screen)
    tabs->setMinimumSize(560,360);
    setCentralWidget(tabs);
    status=new StatusPanel(this);
    statusBar()->addPermanentWidget(status,1);
    statusBar()->setSizeGripEnabled(true);
    make_actions();
    //the cards over the Sky tab's plot: Get started when Help asks for it
    //(over the Map tab's map too, when that's the tab shown), Getting a fix
    //while a receiver gets its first fix (cards.h)
    sky_cards=new SkyCards(sky->plot_area(),this);
    connect(tabs,&QTabWidget::currentChanged,this,[this]
    {
        if(tabs->currentWidget()==map)sky_cards->set_start_host(map->map_view());
        else if(tabs->currentWidget()==sky)sky_cards->set_start_host(sky->plot_area());
    });
    connect(sky_cards,&SkyCards::settings_requested,this,[this](int page){open_settings(page);});
    connect(sky_cards,&SkyCards::start_requested,this,&MainWindow::start_receiver);
    connect(sky_cards,&SkyCards::connect_requested,this,&MainWindow::choose_receiver);
    connect(sky_cards,&SkyCards::note,log,&LogView::note);
    //(a click on the status bar: Getting a fix, for half a minute)
    status->installEventFilter(this);

    connect(&link,&ReceiverLink::connected_changed,this,[this](bool c)
    {
        if(c&&proc.running())seen_since_start=true;
        if(!c)have_snapshot=false;
        if(!c)
        {
            //(the next receiver's hello says again)
            antex_missing=false;
            antex_warned=false;
            rtk_tab->set_antex_warning(QString());
            status->set_antex_warning(QString());
        }
        sky_cards->set_connected(c);
        update_actions();
        status->set_connected(c,where());
        setWindowTitle(c?"JGNSS - "+where():"JGNSS (not connected)");
        log->note(c?"connected to "+where():"not connected to "+where());
    });
    connect(&link,&ReceiverLink::hello,this,[this](const QJsonObject &h)
    {
        running_build=h.value("build").toString();
        running_git=h.value("git").toString();
        running_args=h.value("args").toString();
        //(started without the IGS antenna file: RTK's heights without the
        //base antenna's calibration. A receiver that doesn't say its
        //arguments isn't judged)
        antex_missing=!running_args.isEmpty()&&!antexfetch::applied(running_args);
        antex_warned=false;
        const QDateTime b=QDateTime::fromString(running_build,Qt::ISODate);
        const QString built=b.isValid()?QString(", built %1 (git %2)").arg(TimeShown::date_time(b),running_git):QString();
        log->note(QString("the receiver: %1, %2 MS/s%3 (%4)").arg(h.value("input").toString()).arg(h.value("fs").toDouble()/1e6).arg(built,h.value("args").toString()));
    });
    connect(&link,&ReceiverLink::snapshot,this,[this](const Snapshot &s)
    {
        last_snapshot=s;
        have_snapshot=true;
        last_heard_ms=QDateTime::currentMSecsSinceEpoch();
        //(RTK without the base antenna's calibration: heights about 6 cm low,
        //said in the RTK tab, the tooltips, and once in the log)
        {
            const bool no_atx=s.rtk.have&&antex_missing;
            rtk_tab->set_antex_warning(no_atx?antexfetch::warning_html():QString());
            status->set_antex_warning(no_atx?antexfetch::warning():QString());
            if(no_atx&&!antex_warned)
            {
                antex_warned=true;
                log->note("warning: "+antexfetch::warning());
            }
        }
        status->set_quiet(0,where());
        points->update_from(s);
        status->update_from(s);
        table->update_from(s);
        sky->update_from(s);
        map->update_from(s);
        rtk_tab->update_from(s);
        nav->update_from(s);
        points_tab->update_from(s);
        plots->update_from(s);
        if(s.state.have)
        {
            state_tab->show_state(s.state,"the running receiver's");
            live_state_ms=QDateTime::currentMSecsSinceEpoch();
        }
        //(the steps to a fix)
        sky_cards->snapshot(s);
    });
    //(the positions in between, --fix-rate: over the last snapshot, to what
    //shows the position (the map's latest, the Navigate and RTK tabs, the
    //status bar, a point being marked); the satellites, plots and the rest
    //each snapshot)
    connect(&link,&ReceiverLink::fix,this,[this](const QJsonObject &o)
    {
        if(!have_snapshot)return;
        last_heard_ms=QDateTime::currentMSecsSinceEpoch();
        Snapshot s=last_snapshot;
        s.apply_fix(o);
        points->update_from(s);
        status->update_position(s);
        map->update_position(s);
        rtk_tab->update_from(s);
        nav->update_from(s);
    });
    //(connected and nothing from the receiver for 5 s: said, in the status bar)
    QTimer *quiet_timer=new QTimer(this);
    connect(quiet_timer,&QTimer::timeout,this,[this]
    {
        if(!link.is_connected()||!have_snapshot)return;
        const double q=(QDateTime::currentMSecsSinceEpoch()-last_heard_ms)/1000.0;
        if(q>=5)status->set_quiet(q,where());
    });
    quiet_timer->start(1000);
    //(no receiver sending its state: the chosen input's, read from its folder
    //every 5 s)
    QTimer *st_timer=new QTimer(this);
    connect(st_timer,&QTimer::timeout,this,&MainWindow::show_folder_state);
    st_timer->start(5000);
    show_folder_state();
    //(your pin of before 2 December: a survey point now, the reference)
    take_old_pin();
    //(the reference survey point, for the plots to measure against: in the
    //map's datum, as the positions there are, each from its own)
    auto ref=[this]
    {
        SurveyPoint p;
        const bool have=points->reference_point(p);
        const MapDatum::Placed rp=have?MapDatum::shared()->place(p):MapDatum::Placed();
        const double du=rp.moved?rp.du:0.0;
        //(above sea level as the track's are, EGM96's: compared only when
        //its height above the ellipsoid isn't known. The pole, Settings,
        //Survey's, taken off the fixes: the reference is a mark's)
        plots->set_reference(have,rp.lat,rp.lon,heights::egm96(p)+du,p.name,rp.h,SurveySettings::load().antenna_height);
    };
    reference_to_plots=ref;
    connect(points,&SurveyPoints::reference_changed,this,ref);
    connect(points,&SurveyPoints::changed,this,ref);
    connect(MapDatum::shared(),&MapDatum::changed,this,ref);
    ref();
    //(the map's statistics on the RTK tab too)
    connect(map,&MapTab::stats_changed,this,[this]{rtk_tab->set_stats(map->track_stats());});
    rtk_tab->set_stats(map->track_stats());
    //survey points: marked from any tab, shown on the map
    connect(map,&MapTab::mark_requested,this,&MainWindow::mark_point);
    connect(rtk_tab,&RtkTab::open_corrections,this,[this]{open_settings(4);});
    connect(points_tab,&PointsTab::show_on_map,this,[this](int row)
    {
        tabs->setCurrentWidget(map);
        map->show_point(row);
    });
    connect(points,&SurveyPoints::note,log,&LogView::note);
    connect(map,&MapTab::note,log,&LogView::note);
    //(the PPP tab's result on the map: a marker and its 1-sigma ellipse,
    //cleared by the next run or a right click on it there)
    connect(ppp_tab,&PppTab::show_on_map,this,[this](double lat,double lon,double h,double se,double sn,const QString &label,const QDateTime &epoch)
    {
        tabs->setCurrentWidget(map);
        map->show_ppp(lat,lon,se,sn,label,epoch,h);
    });
    connect(ppp_tab,&PppTab::run_started,map,&MapTab::clear_ppp);
    //(and by the deletion of the result it was of: Delete day...)
    connect(ppp_tab,&PppTab::map_result_deleted,map,&MapTab::clear_ppp);
    //(its Turn them on...: the PPP page, the daily files ticked)
    connect(ppp_tab,&PppTab::daily_files_requested,this,[this]{open_settings(SettingsDialog::PagePPP,true);});
    //(the waypoint: chosen on the Navigate tab, or Go to on the Points tab or a point's menu on the map)
    connect(nav,&NavTab::target_changed,map,&MapTab::set_target);
    map->set_target(nav->target_index());
    auto go_to=[this](int row)
    {
        nav->go_to(row);
        tabs->setCurrentWidget(nav);
    };
    connect(points_tab,&PointsTab::go_to,this,go_to);
    connect(map,&MapTab::go_to,this,go_to);
    //(routes: one made on the map is followed on the Navigate tab, which the
    //map draws; Go and Show on the map on the Points tab; arrivals in the log)
    connect(map,&MapTab::route_made,nav,&NavTab::follow_route);
    connect(nav,&NavTab::route_followed,map,&MapTab::set_followed_route);
    map->set_followed_route(nav->followed_route());
    connect(routes_tab,&RoutesPanel::follow,this,[this](const QString &id)
    {
        nav->follow_route(id);
        tabs->setCurrentWidget(nav);
    });
    connect(routes_tab,&RoutesPanel::show_on_map,this,[this](const QString &id)
    {
        //(the map shown first: its size is the one it's fitted to)
        tabs->setCurrentWidget(map);
        QApplication::processEvents();
        map->show_route(id,true);
    });
    connect(routes_tab,&RoutesPanel::make_on_map,this,[this]
    {
        tabs->setCurrentWidget(map);
        map->start_route();
    });
    connect(nav,&NavTab::note,log,&LogView::note);
    connect(points,&SurveyPoints::marked,this,[this](int row)
    {
        const SurveyPoint &p=points->list().at(row);
        QString t=QString("marked %1: %2, %3 position%4 over %5 s").arg(p.name,Position::kind(p.mode)).arg(p.n).arg((p.n==1)?"":"s").arg(p.seconds,0,'f',0);
        //(where it's shown, as the Points tab shows it: in the default datum
        //(Settings, Map), put there from its own and its date, labelled; as
        //measured after it when it moved)
        const MapDatum *md=MapDatum::shared();
        const MapDatum::Display sd=md->shown(p);
        MapDatum::Placed sp=md->place(p,sd);
        sp.h=qQNaN();
        t+=", "+md->coordinates_text(sp,sd,MapDatum::epoch_of(p),9);
        const heights::Height sl=heights::sea_level(p);
        if(sl.ok())t+=", "+sl.text(3);
        if(p.antenna_height!=0)t+=QString(" (the mark's: the antenna %1 m above it)").arg(p.antenna_height,0,'f',3);
        if(std::isfinite(p.sigma_h))t+=QString(" (+/-%1 m, %2 m up)").arg(p.sigma_h,0,'f',3).arg(p.sigma_v,0,'f',3);
        if(sp.moved)t+=QString("; as measured %1, %2 (%3)").arg(p.lat,0,'f',9).arg(p.lon,0,'f',9).arg(p.datum_epoch_text());
        //(RTK fixed: whether the fix was held while it was marked)
        const QString held=points->last_mark_hold();
        if(!held.isEmpty())t+="; the fix "+held;
        log->note(t);
    });
    connect(&link,&ReceiverLink::log_line,log,&LogView::add);
    //(a satellite double clicked in the table: shown on the sky)
    connect(table,&SatelliteTable::sat_chosen,this,[this](const QString &id)
    {
        sky->choose(id);
        tabs->setCurrentWidget(sky);
    });

    //the receiver started from here has stopped
    connect(&proc,&ReceiverProcess::finished,this,[this]
    {
        const bool asked=stopping||restart_after_stop;
        const bool got_going=seen_since_start;
        //(what it printed: its summary if it got going, else why it didn't, which
        //can be at the start, an option it didn't know, or the end)
        const QStringList t=got_going?proc.printed(0,14):proc.printed(4,8);
        log->note("the receiver started from here has stopped; it printed:");
        for(const QString &x:t)log->note("    "+x);
        stopping=false;
        seen_since_start=false;
        update_actions();
        if(restart_after_stop)
        {
            restart_after_stop=false;
            start_receiver();
        }
        else if(!asked&&!got_going)
        {
            //(why, when it can be told, and the page that puts it right)
            ReceiverSettings s;
            s.load();
            cards::show_start_failure(this,t,s.input,[this](int page){open_settings(page);},[this]{tabs->setCurrentWidget(log);});
        }
        else if(!asked&&got_going)
        {
            //(a live SDR's receiver that stopped by itself after it had got
            //going (the SDR's USB glitched, its samples stopped): started
            //again in 5 s, five times in 10 minutes at most, so a drive
            //goes on unattended. A recording or the simulator ends by itself)
            ReceiverSettings s;
            s.load();
            const qint64 now=QDateTime::currentMSecsSinceEpoch();
            while(!auto_restarts.isEmpty()&&(now-auto_restarts.front()>600000))auto_restarts.removeFirst();
            //(not one given a length to run for (Input's seconds): that ended as asked)
            const bool live_sdr=((s.input=="sdrplay")||(s.input=="rtlsdr")||(s.input=="lc29h"))&&!(s.seconds>0);
            if(live_sdr&&(auto_restarts.size()<5))
            {
                auto_restarts.push_back(now);
                log->note("the receiver stopped by itself: starting it again in 5 s");
                QTimer::singleShot(5000,this,[this]{if(!proc.running()&&!link.is_connected())start_receiver();});
            }
            else if(live_sdr)log->note("the receiver stopped by itself five times in 10 minutes: not starting it again");
        }
    });

    QSettings st;
    restoreGeometry(st.value("window/geometry").toByteArray());
    restoreState(st.value("window/state").toByteArray());
    //(a size kept from when it was too big for the screen: made to fit)
    if(QScreen *sc=screen())
    {
        const QRect a=sc->availableGeometry();
        if((width()>a.width())||(height()>a.height()))resize(qMin(width(),a.width()),qMin(height(),a.height()));
    }
    //(LINZ's deformation model and NZGeoid2016 fetched by themselves when the
    //default datum needs them and the cache hasn't got them (9 Dec 2026): a
    //few seconds after the start, then as the datum, the position or the
    //cache change; what happens said in the log)
    datum_fetch=new DatumFetch(MapDatum::shared(),this);
    connect(datum_fetch,&DatumFetch::changed,this,[this](const QString &line){if(!line.isEmpty())log->note(line);});
    QTimer::singleShot(3000,datum_fetch,&DatumFetch::consider);
    if(!host.isEmpty())link.connect_to(host,port);
    else link.connect_to(st.value("receiver/host","127.0.0.1").toString(),(quint16)st.value("receiver/port",7790).toInt());
    status->set_connected(false,where());
    if(proc.running())
    {
        seen_since_start=true;
        log->note(QString("the receiver started from here before is still running (process %1)").arg(proc.pid()));
    }
    update_actions();
}

MainWindow::~MainWindow()
{
    //(quitting: the link's and the started receiver's signals let go of this
    //window first, then the link closed, while every member is still here.
    //Left to the members' destruction, the link went last: its socket's
    //abort said "not connected" to the lambda above, which read proc (gone
    //already) and the link's host (going), undefined behaviour at nearly
    //every quit while connected)
    disconnect(&link,nullptr,this,nullptr);
    disconnect(&proc,nullptr,this,nullptr);
    link.disconnect_from();
    ReceiverSettings::point_lookup=nullptr;
}

QString MainWindow::where() const
{
    return QString("%1:%2").arg(link.host()).arg(link.port());
}

bool MainWindow::eventFilter(QObject *o,QEvent *e)
{
    //(a click on the status bar: Getting a fix on the Sky tab for half a
    //minute. With no receiver, nothing: Get started only from Help)
    if((o==status)&&(e->type()==QEvent::MouseButtonRelease)&&link.is_connected())
    {
        sky_cards->status_clicked();
        tabs->setCurrentWidget(sky);
    }
    return QMainWindow::eventFilter(o,e);
}

void MainWindow::make_actions()
{
    QAction *start=start_act=new QAction(look::icon("media-playback-start"),"&Start receiver",this);
    start->setToolTip("start gnss_receiver here with the settings");
    start->setShortcut(shortcuts::key("start"));
    connect(start,&QAction::triggered,this,&MainWindow::start_receiver);
    QAction *stop=stop_act=new QAction(look::icon("media-playback-stop"),"S&top receiver",this);
    stop->setToolTip("stop the receiver (it finishes, saves what it remembers and prints its summary)");
    stop->setShortcut(shortcuts::key("stop"));
    connect(stop,&QAction::triggered,this,&MainWindow::stop_receiver);
    QAction *restart=restart_act=new QAction(look::icon("view-refresh"),"&Restart receiver",this);
    restart->setToolTip("stop the receiver started from here and start it again with the settings");
    restart->setShortcut(shortcuts::key("restart"));
    connect(restart,&QAction::triggered,this,&MainWindow::restart_receiver);
    QAction *conn=new QAction(look::icon("network-connect"),"&Connect...",this);
    conn->setToolTip("which receiver to show: host and its --gui-port");
    connect(conn,&QAction::triggered,this,&MainWindow::choose_receiver);
    QAction *settings=new QAction(look::icon("configure"),"S&ettings...",this);
    settings->setToolTip("how the receiver is started from here");
    settings->setShortcut(shortcuts::key("settings"));
    connect(settings,&QAction::triggered,this,[this]{open_settings();});
    QAction *clear=new QAction(look::icon("edit-clear-history"),"C&lear track",this);
    clear->setToolTip("clear the track on the map (it asks first, and offers to export it)");
    connect(clear,&QAction::triggered,map,&MapTab::ask_clear_track);
    //(its Export first...: File, Export track's)
    connect(map,&MapTab::export_requested,this,&MainWindow::export_track);
    //(the map key's Settings, Datums, after LINZ's files couldn't be fetched)
    connect(map,&MapTab::datums_requested,this,[this]{open_settings(SettingsDialog::PageDatums);});
    QAction *exp=new QAction(look::icon("document-export"),"&Export track...",this);
    exp->setToolTip("save the track as GPX, KML or CSV");
    exp->setShortcut(shortcuts::key("export-track"));
    connect(exp,&QAction::triggered,this,&MainWindow::export_track);
    QAction *mark=new QAction(look::icon("flag-green"),"&Mark point...",this);
    mark->setToolTip("mark where the antenna is now as a survey point (averaged over a few seconds): on the Points tab and the map");
    mark->setShortcut(shortcuts::key("mark"));
    mark->setIconText("Mark point");
    connect(mark,&QAction::triggered,this,&MainWindow::mark_point);
    QAction *expp=new QAction(look::icon("document-export"),"Export &points...",this);
    expp->setToolTip("save the survey points as CSV, GPX or KML");
    connect(expp,&QAction::triggered,this,&MainWindow::export_points);
    //(Edit, Undo: the survey points' last delete or edit taken back)
    QAction *undo=new QAction(look::icon("edit-undo"),"&Undo",this);
    undo->setShortcut(shortcuts::key("undo"));
    undo->setToolTip("take back the last delete or edit of the survey points and routes");
    connect(undo,&QAction::triggered,points,&SurveyPoints::undo);
    auto undo_state=[this,undo]
    {
        undo->setEnabled(points->can_undo());
        undo->setText(points->can_undo()?"&Undo "+points->undo_text():QString("&Undo"));
    };
    connect(points,&SurveyPoints::undo_changed,this,undo_state);
    undo_state();
    QAction *about=new QAction(look::icon("help-about"),"&About",this);
    connect(about,&QAction::triggered,this,&MainWindow::about);
    //(one zip to send when something's wrong, and a self-test: diagdialog.h)
    QAction *diagnostic=new QAction(look::icon("document-save"),"Save a &diagnostic report...",this);
    diagnostic->setToolTip("one zip of the builds, the settings, the logs and the state, to send when something's wrong "
                           "(passwords and keys taken out, positions rounded); and a self-test");
    connect(diagnostic,&QAction::triggered,this,&MainWindow::diagnostic_report);
    //(the Get started card, only ever shown from here: over the Map tab if
    //that's the tab shown, else on the Sky tab)
    QAction *started=new QAction(look::icon("media-playback-start"),"&Get started",this);
    started->setToolTip("the Get started card, on the Sky tab (or over the map, from the Map tab): the input, the corrections and Start");
    connect(started,&QAction::triggered,this,[this]
    {
        if(tabs->currentWidget()!=map)tabs->setCurrentWidget(sky);
        sky_cards->set_start_host((tabs->currentWidget()==map)?static_cast<QWidget *>(map->map_view()):sky->plot_area());
        sky_cards->show_get_started();
    });
    QAction *quit=new QAction(look::icon("application-exit"),"&Quit",this);
    quit->setShortcut(shortcuts::key("quit"));
    connect(quit,&QAction::triggered,this,&QWidget::close);

    //(each key in its tooltip too: the toolbar's say it)
    for(QAction *x:{start,stop,restart,settings,exp,mark,undo,quit})shortcuts::tip_with_key(x);
    QMenu *file=menuBar()->addMenu("&File");
    file->addAction(conn);
    file->addSeparator();
    file->addAction(start);
    file->addAction(stop);
    file->addAction(restart);
    file->addSeparator();
    file->addAction(exp);
    file->addAction(expp);
    file->addSeparator();
    file->addAction(quit);
    QMenu *edit=menuBar()->addMenu("&Edit");
    edit->addAction(undo);
    //(View: a key for each tab, Ctrl+1 ... Ctrl+9, Ctrl+0 and Ctrl+L; the
    //map's own keys said at its end)
    QMenu *view=menuBar()->addMenu("&View");
    view->setToolTipsVisible(true);
    shortcuts::tab_actions(tabs,view);
    view->addSeparator();
    //(Getting a fix: only from here or a click on the status bar, never by
    //itself at a start (the user, 9 Dec))
    QAction *fixing=view->addAction(look::icon("view-statistics"),"&Getting a fix");
    fixing->setToolTip("Show the Getting a fix panel on the Sky tab: how far the receiver has got.");
    connect(fixing,&QAction::triggered,this,[this]
    {
        tabs->setCurrentWidget(sky);
        sky_cards->show_fix();
    });
    view->addSeparator();
    QAction *map_keys=view->addAction("On the map: + and - zoom, F follows the fix");
    map_keys->setEnabled(false);
    QMenu *tools=menuBar()->addMenu("&Tools");
    tools->addAction(mark);
    tools->addAction(settings);
    tools->addAction(clear);
    QMenu *help=menuBar()->addMenu("&Help");
    help->addAction(started);
    help->addAction(diagnostic);
    help->addSeparator();
    help->addAction(about);

    QToolBar *tb=addToolBar("Main");
    tb->setObjectName("main toolbar");
    tb->setIconSize(QSize(32,32));
    tb->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    //(Clear track isn't here, beside Settings and Export, where a slip of the
    //mouse dropped a day's track: Tools and the Map's panel have it, and ask.
    //Restart has its place)
    tb->addAction(start);
    tb->addAction(stop);
    tb->addAction(restart);
    tb->addAction(conn);
    tb->addSeparator();
    tb->addAction(mark);
    tb->addSeparator();
    tb->addAction(settings);
    tb->addAction(exp);
}

void MainWindow::choose_receiver()
{
    bool ok=false;
    const QString t=QInputDialog::getText(this,"Connect to a receiver","The receiver's host and --gui-port (host:port):",QLineEdit::Normal,where(),&ok);
    if(!ok||t.isEmpty())return;
    const int c=t.lastIndexOf(':');
    const QString host=(c>0)?t.left(c):t;
    const quint16 port=(c>0)?(quint16)t.mid(c+1).toInt():7790;
    QSettings st;
    st.setValue("receiver/host",host);
    st.setValue("receiver/port",port);
    link.connect_to(host,port);
}

void MainWindow::update_actions()
{
    if(!start_act)return;
    const bool ours=proc.running();
    //(not while the antenna file is fetched for a start)
    start_act->setEnabled(!ours&&!antex_fetch);
    stop_act->setEnabled(ours||link.is_connected());
    restart_act->setEnabled(ours);
    //(one started from here: not "nothing runs" while it gets going)
    if(sky_cards)sky_cards->set_started_here(ours);
}

static bool is_here(const QString &host)
{
    return (host=="127.0.0.1")||(host=="localhost")||(host=="::1");
}

QStringList MainWindow::ports_in_use() const
{
    QStringList v;
    //(the receiver connected here: its --lc29h PORT, from its command line)
    if(link.is_connected()&&is_here(link.host()))
    {
        const QStringList a=QProcess::splitCommand(running_args);
        const int i=a.indexOf("--lc29h");
        if((i>=0)&&(i+1<a.size()))v<<a[i+1];
    }
    //(one started from here, connected or not yet: the settings' port)
    if(proc.running())
    {
        ReceiverSettings s;
        s.load();
        if(s.input=="lc29h")v<<s.lc29h_port.trimmed();
    }
    v.removeAll(QString());
    v.removeDuplicates();
    return v;
}

void MainWindow::start_receiver()
{
    if(proc.running())
    {
        if(!unattended)QMessageBox::information(this,"Start the receiver","The receiver started from here is already running.");
        return;
    }
    ReceiverSettings s;
    s.load();
    const QString why=s.problem();
    if(!why.isEmpty())
    {
        log->note("can't start the receiver: "+why);
        if(!unattended)
        {
            //(the page that puts it right, named in its brackets)
            const int page=starthelp::page_of(why);
            QMessageBox box(QMessageBox::Warning,"Start the receiver",why,QMessageBox::Cancel,this);
            QPushButton *go=box.addButton("Open "+starthelp::page_label(page),QMessageBox::AcceptRole);
            box.setDefaultButton(go);
            box.exec();
            if(box.clickedButton()==go)open_settings(page);
        }
        return;
    }
    //(a receiver already answering on that port: the new one couldn't have it)
    if(link.is_connected()&&(link.port()==s.port)&&is_here(link.host()))
    {
        log->note(QString("a receiver is already running on port %1").arg(s.port));
        if(!unattended)QMessageBox::information(this,"Start the receiver",QString("A receiver is already running here on port %1: stop it first.").arg(s.port));
        return;
    }
    //(another jgnss window's receiver (a second window shares the
    //settings, the user's choice of 9 Dec): it has the SDR or the serial
    //port and the GUI's port; said plainly rather than a second one failing)
    {
        qint64 other=0;
        if(proc.other_running(&other))
        {
            const QString t=QString("A receiver started from another JGNSS window is already running (process %1): it has the "
                                    "input and the GUI's port. Stop it there first, or watch it here (Connect..., %2).")
                            .arg(other).arg(QSettings().value("receiver/host","127.0.0.1").toString()+":"+
                                            QString::number(QSettings().value("receiver/port",s.port).toInt()));
            log->note(t);
            if(!unattended)QMessageBox::information(this,"Start the receiver",t);
            return;
        }
    }
    const QString prog=s.find_program();
    QStringList a=s.args();
    //(RTK: the base antenna's calibration, by the type its 1033 names, from
    //the PPP products cache's igs20.atx (Settings, PPP: the cache folder).
    //Always applied, the user's condition (9 Dec): until then it was only
    //once PPP had fetched the file, and on a fresh install RTK heights were
    //silently about 6 cm low (a GeoNet station's TRM57971.00). Not there, it's
    //fetched first through the PPP sources' ATX rules (antexfetch.h), the
    //start waiting for it a short while at most; still not there, said)
    if(s.rtk)
    {
        QSettings st;
        const QString cache=pppjob::absolute_dir(pppjob::load_settings(st).cache_dir);
        if(!antex_skip&&!antexfetch::present(cache))
        {
            fetch_antex_then_start(cache);
            return;
        }
        if(antexfetch::present(cache))a<<"--antex"<<QDir::toNativeSeparators(antexfetch::path(cache));
        else log->note("warning: "+antexfetch::warning());
    }
    {
        QString note;
        s.prepare_state(note);
        if(!note.isEmpty())log->note(note);
    }
    QString err;
    if(!proc.start(prog,a,s.environment(),err))
    {
        log->note("can't start the receiver: "+err);
        if(!unattended)
        {
            //(the program: Settings, Program says which)
            QMessageBox box(QMessageBox::Warning,"Start the receiver",err,QMessageBox::Cancel,this);
            QPushButton *go=box.addButton("Open "+starthelp::page_label(SettingsDialog::PageProgram),QMessageBox::AcceptRole);
            box.setDefaultButton(go);
            box.exec();
            if(box.clickedButton()==go)open_settings(SettingsDialog::PageProgram);
        }
        return;
    }
    seen_since_start=false;
    //(a stop asked of a receiver not started from here never came back
    //through finished: this one's stopping isn't asked for)
    stopping=false;
    log->note(QString("started (process %1): ").arg(proc.pid())+ReceiverSettings::quoted(prog,ReceiverSettings::redacted(a)));
    QSettings st;
    st.setValue("receiver/host","127.0.0.1");
    st.setValue("receiver/port",s.port);
    link.connect_to("127.0.0.1",(quint16)s.port);
    update_actions();
}

void MainWindow::fetch_antex_then_start(const QString &cache)
{
    if(antex_fetch)return;
    antex_fetch=new AntexFetch(cache,this);
    log->note("RTK: the IGS antenna file (igs20.atx), which the base antenna's calibration needs, isn't in the PPP products' "
              "cache yet: fetching it before the receiver starts (Settings, PPP: the sources' ATX rules)");
    const QString lead="Fetching the IGS antenna file (igs20.atx), so that RTK applies the base station antenna's calibration "
                       "(without it, heights are about 60 mm low)...";
    if(!unattended)
    {
        QProgressDialog *pd=new QProgressDialog(lead,"Start without it",0,0,this);
        pd->setWindowTitle("Start the receiver");
        pd->setMinimumDuration(0);
        pd->setAutoClose(false);
        pd->setAutoReset(false);
        connect(pd,&QProgressDialog::canceled,antex_fetch,&AntexFetch::cancel);
        antex_dialog=pd;
        pd->show();
    }
    connect(antex_fetch,&AntexFetch::progress,this,[this,lead](const QString &t)
    {
        if(antex_dialog)antex_dialog->setLabelText(lead+"\n"+t);
    });
    connect(antex_fetch,&AntexFetch::finished,this,[this](bool ok,const QString &m)
    {
        if(antex_dialog)
        {
            antex_dialog->hide();
            antex_dialog->deleteLater();
        }
        log->note(m);
        if(!ok)log->note("warning: "+antexfetch::warning());
        if(antex_fetch)antex_fetch->deleteLater();
        antex_fetch=nullptr;
        //(the start goes on, with the file or without it)
        antex_skip=true;
        start_receiver();
        antex_skip=false;
        update_actions();
    });
    antex_fetch->start();
    update_actions();
}

void MainWindow::stop_receiver()
{
    if(!link.is_connected()&&!proc.running())return;
    if(QMessageBox::question(this,"Stop the receiver","Stop the receiver at "+where()+"?")!=QMessageBox::Yes)return;
    stop_now();
}

void MainWindow::stop_now()
{
    stopping=true;
    if(link.is_connected())link.send_command(QJsonObject{{"cmd","stop"}});
    else proc.terminate();
    if(!proc.running())return;
    //(not stopped in 15 s: SIGTERM, and if that hasn't in 10 s, SIGKILL)
    const qint64 pid=proc.pid();
    QTimer::singleShot(15000,this,[this,pid]
    {
        if(!proc.running()||(proc.pid()!=pid))return;
        log->note("the receiver hasn't stopped: SIGTERM");
        proc.terminate();
        QTimer::singleShot(10000,this,[this,pid]
        {
            if(!proc.running()||(proc.pid()!=pid))return;
            log->note("the receiver still hasn't stopped: SIGKILL");
            proc.kill();
        });
    });
}

void MainWindow::restart_receiver()
{
    if(!proc.running())
    {
        start_receiver();
        return;
    }
    restart_after_stop=true;
    stop_now();
}

void MainWindow::open_settings(int page,bool daily_files)
{
    ReceiverSettings old;
    old.load();
    SettingsDialog d(old,places(),this);
    d.set_receiver_running(proc.running());
    d.set_ports_in_use(ports_in_use());
    if(daily_files)d.turn_on_daily_files();
    else if(page>=0)d.show_page(page);
    if(d.exec()!=QDialog::Accepted)return;
    const ReceiverSettings now=d.settings();
    now.save();
    //(the PPP page writes its own [ppp] settings; the tab shows them)
    ppp_tab->reload_settings();
    //(and the Map page its [map] ones: the track's limits; and the Survey
    //page its pole, which the comparisons with the reference take off)
    map->reload_settings();
    if(reference_to_plots)reference_to_plots();
    //(Get started shows the input and corrections as they are now)
    sky_cards->settings_changed();
    //(Settings, Datums' Download LINZ's datum files when needed just ticked,
    //or the cache or its sources changed: LINZ's files looked for again)
    datum_fetch->consider();
    const bool changed=(now.args()!=old.args())||(now.find_program()!=old.find_program());
    if(!changed)return;
    if(proc.running())
    {
        if(QMessageBox::question(this,"Settings","The receiver is running with the settings it had. Restart it with these?")==QMessageBox::Yes)restart_receiver();
    }
    else if(link.is_connected())log->note("the settings are for a receiver started from here: the one running now was started elsewhere");
}

//(the Settings window's pages, in order: their names for the pictures)
static const QStringList &settings_page_names()
{
    static const QStringList names={"input","satellites","positions","output","corrections","base","tracking","program","ppp","map",
                                    "datums","survey"};
    return names;
}

void MainWindow::shoot_settings(const QString &dir)
{
    ReceiverSettings s;
    s.load();
    SettingsDialog d(s,places(),this);
    d.set_receiver_running(proc.running());
    d.show();
    const QStringList &names=settings_page_names();
    for(int i=0;i<names.size();i++)
    {
        d.show_page(i);
        QApplication::processEvents();
        d.grab().save(dir+"/settings_"+names[i]+".png");
    }
    d.close();
}

void MainWindow::shoot_settings_page(const QString &file,const QSize &size,const QString &page,double wait_s,
                                     const QStringList &actions)
{
    ReceiverSettings s;
    s.load();
    SettingsDialog d(s,places(),this);
    d.set_receiver_running(proc.running());
    d.resize(size);
    const int i=settings_page_names().indexOf(page.toLower());
    d.show_page((i>=0)?i:SettingsDialog::PagePPP);
    d.show();
    QApplication::processEvents();
    auto wait=[](double seconds)
    {
        QEventLoop loop;
        QTimer::singleShot((int)(1000*seconds),&loop,&QEventLoop::quit);
        loop.exec();
    };
    //(a page that fills itself in, the Datums page's gnss_datum: a moment)
    if(wait_s>0)wait(wait_s);
    //(--ui's "click TEXT" on the page: a button with that text, or starting
    //so; each given the same moment to answer)
    for(const QString &a:actions)
    {
        //(--ui's "wait S": seconds more, for an answer that takes them, Test
        //the login's)
        if(a.trimmed().startsWith("wait "))
        {
            wait(a.trimmed().mid(5).toDouble());
            continue;
        }
        if(!a.trimmed().startsWith("click "))continue;
        const QString want=a.trimmed().mid(6);
        QAbstractButton *hit=nullptr;
        for(QAbstractButton *b:d.findChildren<QAbstractButton*>())
            if(b->isVisible()&&b->isEnabled()&&((b->text()==want)||(!hit&&b->text().startsWith(want))))hit=b;
        fprintf(stderr,"settings: %s%s\n",qPrintable(a.trimmed()),hit?"":" (no such button)");
        if(hit)hit->click();
        wait((wait_s>0)?wait_s:2.0);
    }
    //(--ui's "open NAME": the combo box of that name's list open, the
    //default datum's on the Map page)
    for(const QString &a:actions)
    {
        if(!a.trimmed().startsWith("open "))continue;
        QComboBox *c=d.findChild<QComboBox*>(a.trimmed().mid(5));
        fprintf(stderr,"settings: %s%s\n",qPrintable(a.trimmed()),c?"":" (no such list)");
        if(c)c->showPopup();
        wait(0.6);
    }
    grab_with_popups(&d).save(file);
    d.close();
}

QImage MainWindow::grab_with_popups(QWidget *w)
{
    QImage img=w->grab().toImage();
    QList<QWidget*> pops;
    //(menus, a tooltip a click showed, and a dialog of the window's own open
    //beside it, Find a LINZ mark's)
    for(QWidget *t:QApplication::topLevelWidgets())
        if((t!=w)&&t->isVisible()&&((t->windowType()==Qt::Popup)||(t->windowType()==Qt::ToolTip)||
                                   (qobject_cast<QDialog*>(t)&&(t->parentWidget()==w||w->isAncestorOf(t->parentWidget())))))
            pops.push_back(t);
    auto depth=[](const QWidget *x)
    {
        int n=0;
        for(const QObject *o=x->parent();o;o=o->parent())if(qobject_cast<const QMenu*>(o))n++;
        return n;
    };
    std::stable_sort(pops.begin(),pops.end(),[&](const QWidget *a,const QWidget *b){return depth(a)<depth(b);});
    QPainter p(&img);
    const QPoint origin=w->mapToGlobal(QPoint(0,0));
    for(QWidget *x:pops)p.drawPixmap(x->geometry().topLeft()-origin,x->grab());
    return img;
}

void MainWindow::mark_point()
{
    if(mark_dlg)
    {
        mark_dlg->show();
        mark_dlg->raise();
        mark_dlg->activateWindow();
        return;
    }
    mark_dlg=new MarkDialog(points,this);
    mark_dlg->show();
}

void MainWindow::mark_point_now(const QString &name)
{
    points->start_mark(name,QString(),QSettings().value("points/average_s",10).toInt());
}

void MainWindow::tape_through(const QStringList &places)
{
    tabs->setCurrentWidget(map);
    QApplication::processEvents();
    map->map_view()->click_through(places);
}

void MainWindow::map_do(const QStringList &actions)
{
    tabs->setCurrentWidget(map);
    QApplication::processEvents();
    map->act(actions);
}

void MainWindow::ui_do(const QStringList &actions)
{
    for(const QString &a0:actions)
    {
        const QString a=a0.trimmed();
        QWidget *page=tabs->currentWidget();
        QList<QListWidget*> lists;
        for(QListWidget *l:page->findChildren<QListWidget*>())if(l->isVisible())lists.push_back(l);
        auto item=[&](const QString &spec)->QListWidgetItem*
        {
            const int c=spec.indexOf(':');
            const int n=spec.left(c).toInt();
            if((c<0)||(n<0)||(n>=lists.size()))return nullptr;
            for(int k=0;k<lists[n]->count();k++)if(lists[n]->item(k)->text().startsWith(spec.mid(c+1)))return lists[n]->item(k);
            return nullptr;
        };
        if(a.startsWith("tab "))show_tab(a.mid(4));
        else if(a.startsWith("select "))
        {
            if(QListWidgetItem *it=item(a.mid(7)))
            {
                it->listWidget()->setCurrentItem(it);
                it->setSelected(true);
            }
        }
        else if(a.startsWith("dblclick "))
        {
            if(QListWidgetItem *it=item(a.mid(9)))emit it->listWidget()->itemDoubleClicked(it);
        }
        else if(a.startsWith("pick "))
        {
            //(a table's row whose first cell is NAME, added to what's chosen
            //as Ctrl and a click would: the Points tab's. "pick -": none)
            const QString name=a.mid(5).trimmed();
            for(QTableWidget *t:page->findChildren<QTableWidget*>())if(t->isVisible())
            {
                if(name=="-")t->clearSelection();
                else for(int r=0;r<t->rowCount();r++)if(t->item(r,0)&&(t->item(r,0)->text()==name))
                    t->selectionModel()->select(t->model()->index(r,0),QItemSelectionModel::Select|QItemSelectionModel::Rows);
            }
        }
        else if(a.startsWith("combo "))
        {
            //(a list's item starting with TEXT chosen, as a click would: the
            //Plots tab's "against", say)
            const QString want=a.mid(6).trimmed();
            for(QComboBox *c:page->findChildren<QComboBox*>())if(c->isVisible())
            {
                int k=-1;
                for(int j=0;(j<c->count())&&(k<0);j++)if(c->itemText(j).startsWith(want))k=j;
                if(k>=0)
                {
                    c->setCurrentIndex(k);
                    break;
                }
            }
        }
        else if(a.startsWith("action "))
        {
            //(a menu's action by its text, triggered as a click on it would:
            //"action Get started", Help's)
            const QString want=a.mid(7).trimmed();
            for(QAction *m:findChildren<QAction *>())
                if(QString(m->text()).remove('&')==want)
                {
                    m->trigger();
                    break;
                }
        }
        else if(a.startsWith("menubar "))
        {
            //(a menu of the menu bar open below it, as a click there would:
            //"menubar View")
            const QString want=a.mid(8).trimmed();
            for(QAction *m:menuBar()->actions())
                if(m->menu()&&(QString(m->text()).remove('&')==want))
                {
                    m->menu()->popup(menuBar()->mapToGlobal(menuBar()->actionGeometry(m).bottomLeft()));
                    break;
                }
        }
        else if(a.startsWith("menu ")&&(page==points_tab))
        {
            //(a point's right click menu, its Show in open beside it)
            points_tab->show_menu_for(a.mid(5).trimmed());
        }
        else if(a.startsWith("tip "))
        {
            //(a label's tooltip shown below it, as a hover would: the PPP
            //tab's "tip 1 sigma" for what its 1 sigma is)
            const QString want=a.mid(4).trimmed();
            for(QLabel *l:page->findChildren<QLabel*>())
                if(l->isVisible()&&l->text().startsWith(want)&&!l->toolTip().isEmpty())
                {
                    QToolTip::showText(l->mapToGlobal(QPoint(l->width()/2,l->height())),l->toolTip(),l,QRect(),120000);
                    break;
                }
        }
        else if(a.startsWith("click "))
        {
            //("click A>B": A, then B in the window that opens)
            const QStringList ab=a.mid(6).split('>');
            if(ab.size()==2)
            {
                const QString then=ab[1];
                QTimer::singleShot(400,this,[then]
                {
                    if(QWidget *m=QApplication::activeModalWidget())
                        for(QAbstractButton *b:m->findChildren<QAbstractButton*>())if(b->text()==then)
                        {
                            b->click();
                            break;
                        }
                });
            }
            //(the button with that text, else one starting with it: "click
            //Process" on the PPP tab, whose button names the day; tool
            //buttons too, like the PPP tab's Details)
            QAbstractButton *hit=nullptr,*prefix=nullptr;
            for(QAbstractButton *b:page->findChildren<QAbstractButton*>())if(b->isVisible())
            {
                if(b->text()==ab[0]){hit=b;break;}
                if(!prefix&&!ab[0].isEmpty()&&b->text().startsWith(ab[0]))prefix=b;
            }
            if(!hit)hit=prefix;
            if(hit)hit->click();
        }
        QApplication::processEvents();
        //(what the lists hold now)
        fprintf(stderr,"ui: %s\n",qPrintable(a));
        for(int n=0;n<lists.size();n++)
        {
            QStringList t;
            for(int k=0;k<lists[n]->count();k++)t<<lists[n]->item(k)->text();
            fprintf(stderr,"  list %d: %s\n",n,qPrintable(t.join(" | ")));
        }
    }
}

void MainWindow::shoot_dialog(const QString &which,const QString &file,const QSize &size)
{
    //(a dialog as it opens, for --dialog-shot: Type a point filled in as an
    //example, a mark's published NZVD2016 height; Export with the points)
    QDialog *d=nullptr;
    if(which=="type-point")
    {
        TypePointDialog *t=new TypePointDialog(points,-1,this);
        //(an example: about where PositioNZ's AUCK is)
        t->fill("AUCK",-36.60284400,174.83438600,99.0,(int)heights::Nzvd2016,"an example: about where PositioNZ's AUCK is");
        d=t;
    }
    else if(which=="type-point-map")
    {
        //(the map's choice: a place read off the map, in the default datum,
        //where the map's view is)
        TypePointDialog *t=new TypePointDialog(points,-1,this);
        double lat=0,lon=0;
        if(!MapDatum::shared()->here(lat,lon))lat=lon=0;
        t->fill("Gate",lat,lon,qQNaN(),(int)heights::Nzvd2016,"read off the map","default");
        d=t;
    }
    else if(which=="export")
    {
        QList<int> rows;
        for(int k=0;k<points->list().size();k++)rows<<k;
        d=new ExportDialog(points,rows,this);
    }
    else if(which=="clear-track")
    {
        //(Clear track's question, with the track there is)
        d=map->clear_box(this);
    }
    else if(which=="mark")
    {
        //(Mark point as it opens, with the position there is now)
        d=new MarkDialog(points,this);
    }
    else if((which=="settings")||which.startsWith("settings@"))
    {
        //(the Settings window at the size it opens at, on its first page or
        //the one after "@": input ... survey)
        ReceiverSettings s;
        s.load();
        SettingsDialog *g=new SettingsDialog(s,places(),this);
        g->set_receiver_running(proc.running());
        const int i=settings_page_names().indexOf(which.mid(9).toLower());
        if(i>=0)g->show_page(i);
        d=g;
    }
    else if(which.startsWith("diagnostic"))
    {
        //(its Report page, README or the file after "@"; or its Self-test page)
        DiagnosticDialog *g=new DiagnosticDialog(diagnostic_inputs(),this);
        if(which=="diagnostic-selftest")g->show_selftest();
        else if(which.startsWith("diagnostic@"))g->choose(which.mid(11));
        d=g;
    }
    if(!d)
    {
        fprintf(stderr,"--dialog-shot: no dialog %s (type-point, type-point-map, export, clear-track, mark, settings, settings@PAGE, diagnostic, diagnostic@FILE, diagnostic-selftest)\n",qPrintable(which));
        return;
    }
    if(size.isValid())d->resize(size);
    d->show();
    QApplication::processEvents();
    QEventLoop wait;
    QTimer::singleShot(600,&wait,&QEventLoop::quit);
    wait.exec();
    //(over the window, in its middle with a shadow, as it opens there: the
    //picture the window's size)
    QImage img=grab().toImage();
    {
        QPainter p(&img);
        p.fillRect(img.rect(),QColor(0,0,0,70));
        const QImage dl=grab_with_popups(d);
        const QPoint at((img.width()-dl.width())/2,(img.height()-dl.height())/2);
        p.fillRect(QRect(at+QPoint(6,6),dl.size()),QColor(0,0,0,60));
        p.drawImage(at,dl);
    }
    img.save(file);
    d->hide();
    d->deleteLater();
}

void MainWindow::shoot_mark(const QString &dir)
{
    MarkDialog *d=new MarkDialog(points,this);
    d->show();
    QApplication::processEvents();
    d->grab().save(dir+"/mark.png");
    //(closed without cancelling a mark --mark started)
    d->hide();
    d->deleteLater();
}

void MainWindow::export_points()
{
    if(points->list().isEmpty())
    {
        QMessageBox::information(this,"Export points","There are no survey points yet: Mark point (Ctrl+M) marks where the antenna is.");
        return;
    }
    points_tab->export_points();
}

bool MainWindow::save_points(const QString &file,QString &error) const
{
    return points->export_to(file,error);
}

void MainWindow::about()
{
    QMessageBox::about(this,"About JGNSS",about_html());
}

diag::Inputs MainWindow::diagnostic_inputs() const
{
    diag::Inputs in;
    in.gui_log=log->tail(3000);
    in.hello=link.hello_raw();
    in.snapshots=link.snapshots_raw();
    in.connected_to=link.is_connected()?where():QString();
    in.started_here=proc.running();
    //(the survey points: places that are the user's, rounded wherever
    //they're found)
    for(const SurveyPoint &p:points->list())in.known<<QPointF(p.lat,p.lon);
    in.log_dir=QFileInfo(proc.log_file()).absolutePath();
    return in;
}

void MainWindow::diagnostic_report()
{
    //(its self-test asks the receiver program its version and the serial
    //ports: a moment)
    QApplication::setOverrideCursor(Qt::WaitCursor);
    DiagnosticDialog d(diagnostic_inputs(),this);
    QApplication::restoreOverrideCursor();
    connect(&d,&DiagnosticDialog::saved,log,[this](const QString &f){log->note("diagnostic report saved: "+f);});
    d.exec();
}

bool MainWindow::save_diagnostic(const QString &file,bool exact,QString &error)
{
    QElapsedTimer t;
    t.start();
    diag::Inputs in=diagnostic_inputs();
    in.checks=diag::run_checks(in);
    const double checks_s=t.nsecsElapsed()/1e9;
    diag::Options o;
    o.exact_positions=exact;
    const diag::Report r=diag::build(in,o);
    const bool ok=zipwriter::save(file,diag::members(r),error);
    fprintf(stderr,"diagnostic report %s: %d files, %lld bytes, positions %s; the self-test %.2f s, the report %.2f s\n",
            qPrintable(file),(int)r.files.size(),(long long)r.bytes(),exact?"exact":"rounded",checks_s,t.nsecsElapsed()/1e9-checks_s);
    for(const diag::File &f:r.files)fprintf(stderr,"  %-28s %8lld  %s\n",qPrintable(f.name),(long long)f.data.size(),qPrintable(f.about));
    for(const diag::Check &c:in.checks)fprintf(stderr,"  check %-9s %-8s %s\n",qPrintable(c.id),qPrintable(diag::status_word(c.status)),qPrintable(c.result));
    if(ok)log->note("diagnostic report saved: "+file);
    return ok;
}

void MainWindow::shoot_about(const QString &dir)
{
    QMessageBox box(QMessageBox::Information,"About JGNSS",about_html(),QMessageBox::Ok,this);
    box.show();
    QApplication::processEvents();
    box.grab().save(dir+"/about.png");
}

QString MainWindow::about_html()
{
    //which builds: this GUI, the receiver it's connected to, and the
    //receiver program the settings start (which can have been built since
    //the running one started). Times as the times are shown (Settings, Map),
    //with their zone
    auto built=[](const QString &utc,const QString &git)
    {
        const QDateTime t=QDateTime::fromString(utc,Qt::ISODate);
        return QString("built %1, git %2").arg(t.isValid()?TimeShown::date_time(t):utc.toHtmlEscaped(),git.toHtmlEscaped());
    };
    QString h="<b>JGNSS</b><br>The display for gnss_receiver: GPS, Galileo and BeiDou on L1.<br><br><table>";
    auto row=[&](const QString &a,const QString &b){h+="<tr><td valign='top'><b>"+a+"</b>&nbsp;&nbsp;</td><td>"+b+"</td></tr>";};
    row("This GUI",built(gnss_gui::build_time_utc,gnss_gui::build_git));
    if(!link.is_connected())row("The receiver running","not connected");
    else row("The receiver running",running_build.isEmpty()?QString("doesn't say (built before receivers did)"):built(running_build,running_git));
    ReceiverSettings s;
    s.load();
    const QString prog=s.find_program();
    QString disk="not found (Settings, Program)";
    if(!prog.isEmpty())
    {
        QProcess p;
        p.start(prog,{"--version"});
        if(!p.waitForFinished(3000))disk="didn't answer";
        else
        {
            //("gnss_receiver UTC-time git" first)
            const QStringList w=QString::fromUtf8(p.readAllStandardOutput()).split('\n').value(0).split(' ');
            if((w.size()>=3)&&(w[0]=="gnss_receiver"))
            {
                disk=built(w[1],w[2]);
                if(link.is_connected()&&!running_build.isEmpty()&&(w[1]!=running_build))
                    disk+="<br><span style='color:#c62828'>not the running one's build: it runs when the receiver's started again</span>";
            }
            else disk="doesn't say (built before receivers did)";
        }
        disk+="<br><span style='color:#666'>"+prog.toHtmlEscaped()+"</span>";
    }
    row("The receiver program",disk);
    h+="</table><br>Icons: KDE's Oxygen theme (LGPL-3.0-or-later).";
    //(LINZ's data, CC BY 4.0's attribution: the PPP tab's NZGD2000 and its
    //heights above sea level come from them, and the map's datum)
    h+=QString::fromUtf8("<br>NZGD2000 and NZVD2016 (positions put in the default datum, heights above sea level, the PPP tab, "
                         "Settings' Datums page): LINZ's NZGD2000 "
                         "deformation model and NZGeoid2016, sourced from Land Information New "
                         "Zealand (LINZ) and licensed for re-use under "
                         "<a href='https://creativecommons.org/licenses/by/4.0/'>CC BY 4.0</a>; "
                         "© LINZ. Used as LINZ publishes them.");
    //(and the map's geodetic marks, the same licence)
    h+=QString::fromUtf8("<br>Geodetic marks (the map's overlay, Find a LINZ mark by code): LINZ Data Service layers "
                         "NZ Geodetic Marks and NZ Geodetic Vertical Marks, and LINZ's geodetic database, sourced from "
                         "Land Information New Zealand (LINZ) and licensed for re-use under "
                         "<a href='https://creativecommons.org/licenses/by/4.0/'>CC BY 4.0</a>.");
    return h;
}

void MainWindow::show_folder_state()
{
    if(QDateTime::currentMSecsSinceEpoch()-live_state_ms<10000)return;
    ReceiverSettings rs;
    rs.load();
    //(GPS time now from the clock, for the ages: 18 s ahead of UTC)
    const QDateTime e(QDate(1980,1,6),QTime(0,0),QTimeZone::utc());
    const double s=e.msecsTo(QDateTime::currentDateTimeUtc())/1000.0+18;
    const int week=(int)(s/604800);
    const QString in=rs.state_input();
    const QString what=in.startsWith("sdrplay")?QString("the SDRplay's"):((in=="file")?QString("recordings'"):((in=="raw")?QString("raw files'"):
                       ((in=="tcp")?QString("TCP's"):((in=="sim")?QString("the simulator's"):(in.startsWith("rtlsdr")?QString("the RTL-SDR's"):((in=="lc29h")?QString("the LC29H's"):in))))));
    StateInfo st=rs.no_state?StateInfo():StateInfo::from_folder(rs.input_state_dir(),week,s-week*604800.0);
    state_tab->show_state(st,what+", the input chosen in the settings");
}

bool MainWindow::show_tab(const QString &name)
{
    for(int i=0;i<tabs->count();i++)if(tabs->tabText(i).compare(name,Qt::CaseInsensitive)==0)
    {
        tabs->setCurrentIndex(i);
        return true;
    }
    //(a tab's own page: the PPP tab's Days or Time series)
    if(ppp_tab&&ppp_tab->show_page(name))
    {
        tabs->setCurrentWidget(ppp_tab);
        return true;
    }
    return false;
}

void MainWindow::export_track()
{
    if(map->points()==0)
    {
        QMessageBox::information(this,"Export track","There's no track yet.");
        return;
    }
    QSettings st;
    QString filter;
    const QString dir=st.value("export/dir",QDir::homePath()).toString();
    const QString name=dir+"/track-"+QDateTime::currentDateTimeUtc().toString("yyyyMMdd-HHmm")+".gpx";
    QString f=QFileDialog::getSaveFileName(this,"Export the track",name,"GPX (*.gpx);;KML (*.kml);;CSV (*.csv)",&filter);
    if(f.isEmpty())return;
    //(the kind chosen, if the name doesn't say)
    if(QFileInfo(f).suffix().isEmpty())f+=filter.contains("kml")?".kml":(filter.contains("csv")?".csv":".gpx");
    st.setValue("export/dir",QFileInfo(f).absolutePath());
    QString err;
    if(!map->export_track(f,err))QMessageBox::warning(this,"Export track",err);
}

bool MainWindow::save_track(const QString &file,QString &error) const
{
    return map->export_track(file,error);
}

void MainWindow::select_sat(const QString &id)
{
    sky->choose(id);
}

QStringList MainWindow::tab_names() const
{
    QStringList n;
    for(int i=0;i<tabs->count();i++)n<<tabs->tabText(i);
    return n;
}

void MainWindow::set_unattended(bool u)
{
    unattended=u;
    if(datum_fetch)datum_fetch->set_enabled(!u);
}

QSize MainWindow::page_size() const
{
    return tabs->currentWidget()?tabs->currentWidget()->size():QSize();
}

void MainWindow::closeEvent(QCloseEvent *e)
{
    //the receiver started from here: it can keep going without the GUI
    if(proc.running()&&!stopping)
    {
        if(unattended)proc.terminate();
        else
        {
            QMessageBox box(QMessageBox::Question,"Quit","The receiver started from here is still running.",QMessageBox::NoButton,this);
            box.setInformativeText("It can keep going without the GUI: open JGNSS again to see it.");
            QPushButton *keep=box.addButton("Leave it running",QMessageBox::AcceptRole);
            QPushButton *stop=box.addButton("Stop it",QMessageBox::DestructiveRole);
            box.addButton(QMessageBox::Cancel);
            box.setDefaultButton(keep);
            box.exec();
            if(box.clickedButton()==stop)proc.terminate();
            else if(box.clickedButton()!=keep)
            {
                e->ignore();
                return;
            }
        }
    }
    //(a route half made: made if it has two points, else not, and the points
    //dropped for it go, as when its button's pressed again)
    map->map_view()->set_routing(false);
    //(the map's view as it is now, opened there again: kept as it changes
    //too, so a crash loses nothing either)
    map->map_view()->save_view();
    QSettings st;
    st.setValue("window/geometry",saveGeometry());
    st.setValue("window/state",saveState());
    e->accept();
}

QVector<SettingsDialog::Place> MainWindow::places() const
{
    QVector<SettingsDialog::Place> v;
    for(const SurveyPoint &p:points->list())
    {
        SettingsDialog::Place q;
        q.name=p.name;
        //(the receiver reads "msl" as above EGM96 there: EGM96's height at
        //the point, of the antenna as it was measured (the mark's plus its
        //antenna height), which it turns back into this one above the
        //ellipsoid exactly)
        const double e96=std::isfinite(p.h)?p.antenna_h()-heights::egm96_n(p.lat,p.lon):heights::egm96(p);
        q.has_height=std::isfinite(e96);
        const int dp=p.dropped()?7:9;
        q.text=QString("%1,%2,%3msl").arg(p.lat,0,'f',dp).arg(p.lon,0,'f',dp).arg(q.has_height?e96:0.0,0,'f',q.has_height?3:0);
        q.about=point_kind(p)+", "+p.datum_epoch_text()+(q.has_height?QString():QString(", no height"))+
                ((p.antenna_height!=0)?QString(", the antenna's (%1 m above the mark)").arg(p.antenna_height,0,'f',3):QString());
        q.reference=(p.id==points->reference_id());
        q.id=p.id;
        q.datum=p.datum;
        v.push_back(q);
    }
    return v;
}

bool MainWindow::base_point(const QString &id,ReceiverSettings::BasePoint &out) const
{
    //(the Base station's survey point, as it is now: places()'s position
    //(the antenna's, above EGM96) and its own datum)
    for(const SettingsDialog::Place &q:places())
        if(q.id==id)
        {
            out.text=q.text;
            out.datum=q.datum;
            out.has_height=q.has_height;
            for(const SurveyPoint &p:points->list())if(p.id==id)out.name=p.name;
            return true;
        }
    return false;
}

void MainWindow::take_old_pin()
{
    //(the Map tab's pin, until 2 December: where the antenna was known to be,
    //kept in the settings. A point dropped there now, its height as it was
    //typed (else the ground's), named Your pin, and the reference. Left in
    //the settings if the points' file couldn't be opened, so it isn't lost)
    QSettings st;
    if(!st.contains("map/pin_lat")||points->not_opened())return;
    const double la=st.value("map/pin_lat").toDouble(),lo=st.value("map/pin_lon").toDouble();
    const double h=st.value("map/pin_h",qQNaN()).toDouble();
    if(!std::isfinite(la)||!std::isfinite(lo))return;
    const int r0=points->add_dropped(la,lo);
    if(r0<0)return;
    const QString id=points->list().at(r0).id;
    //(its height as it was typed then, its system not said: read as EGM96's,
    //as it was, and marked for re-interpreting)
    if(std::isfinite(h))points->set_legacy_height(points->row_of(id),h);
    points->set_name(points->row_of(id),"Your pin");
    points->set_reference(id);
    st.remove("map/pin_lat");
    st.remove("map/pin_lon");
    st.remove("map/pin_h");
    log->note(QString("your pin is a survey point now, \"Your pin\" (%1, %2%3), and the reference: the fixes are compared with it. The flag's gone: "
                      "any point can be the reference (Compare with this, on the Points tab)").arg(la,0,'f',9).arg(lo,0,'f',9)
              .arg(std::isfinite(h)?QString(", %1 m above sea level").arg(h,0,'f',3):QString()));
}
