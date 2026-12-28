//jgnss: the display for gnss_receiver --gui-port (PROTOCOL.md)
//
//  jgnss                           the receiver last connected to (127.0.0.1:7790 at first)
//  jgnss --connect minipc:7790
//  jgnss --screenshot sky.png --tab sky --after 20   (a picture of the window, then quit)
//  jgnss --shots dir --after 60 --export track.gpx    (a picture of every tab, and the track)
//  jgnss --mark P1 --shots dir --after 60 --export-points p.csv  (a survey point marked, and saved)
//
//  GNSS_GUI_TEST_HOME=DIR jgnss ...  (tests: its settings in DIR's INI
//  file, not the registry or ~/.config, and its log, points and the rest in
//  Qt's test folders, so a test run doesn't touch the user's)

#include "mainwindow.h"
#include "receiversettings.h"

#include <QApplication>
#include <QCommandLineParser>
#include <QDialog>
#include <QEventLoop>
#include <QSettings>
#include <QStandardPaths>
#include <QTimer>
#include <cstdio>

int main(int argc,char *argv[])
{
    QApplication app(argc,argv);
    //(jgnss was gnss_gui until 29 December 2026. This name stays: the
    //settings, survey points, logs and tiles are in folders called it (on
    //Windows the registry's key), so they carry over)
    QApplication::setApplicationName("gnss_gui");
    QApplication::setOrganizationName("gnss_receiver");
    const QByteArray test_home=qgetenv("GNSS_GUI_TEST_HOME");
    if(!test_home.isEmpty())
    {
        QSettings::setDefaultFormat(QSettings::IniFormat);
        QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,QString::fromLocal8Bit(test_home));
        QStandardPaths::setTestModeEnabled(true);
    }
    //(the settings file, which holds the passwords on Linux, made its
    //owner's alone (0600) before anything is written to it; QSettings keeps
    //the mode from then on)
    ReceiverSettings::secure_settings_file();
    QCommandLineParser p;
    p.setApplicationDescription("The display for gnss_receiver --gui-port");
    p.addHelpOption();
    QCommandLineOption connect({"c","connect"},"The receiver's host:port (its --gui-port).","host:port");
    QCommandLineOption shot("screenshot","Save a picture of the window and quit (with --after).","file");
    QCommandLineOption after("after","Seconds to wait before the screenshot (default 10).","s","10");
    QCommandLineOption tab("tab","The tab to show: sky, satellites, map, navigate, rtk, ppp, points, routes, plots, state or log;\nor a page of the PPP tab: days or \"time series\".","name");
    QCommandLineOption size("size","The window's size for the screenshot (default 1280x800).","WxH","1280x800");
    QCommandLineOption shots("shots","Save a picture of every tab in this folder (tabname.png) and quit (with --after).","dir");
    QCommandLineOption settingsShot("settings-shot","Save a picture of the Settings window's PPP page and quit (with --after and --size).","file");
    QCommandLineOption settingsPage("settings-page","With --settings-shot: the page instead: input, satellites, positions, output, corrections,\nbase, tracking, program, ppp, map or datums (--ui's click TEXT then acts on its buttons).","name");
    QCommandLineOption select("select","The satellite to show on the Sky tab (e.g. G07).","id");
    QCommandLineOption start("start","Start the receiver with the settings (the Settings window's).");
    QCommandLineOption exp("export","With --screenshot or --shots: save the map's track then too (GPX, KML or CSV by the\nname; can be given more than once).","file");
    QCommandLineOption mark("mark","Mark a survey point with this name as soon as there's a position (averaged over the\nseconds Mark point last had), as Mark point does.","name");
    QCommandLineOption expp("export-points","With --screenshot or --shots: save the survey points then too (CSV, GPX or KML by\nthe name; can be given more than once).","file");
    QCommandLineOption tape("tape","With --screenshot or --shots: the map's tape measure, clicked through these places\n(';' between them): a survey point's name, here, LAT,LON; undo (a right click);\n~ before one: the mouse moved there.","places");
    QCommandLineOption mapdo("map-do","At --after: on the map, these (';' between them): drop LAT,LON (a point dropped there),\ndrag NAME LAT,LON (a dropped point moved), ref NAME (the reference: a survey point; ref -: none),\nppp LAT,LON[,H] EPOCH [LABEL] (a PPP result there, ITRF2020 at EPOCH), zoom Z (on the latest fix),\nmenu NAME (a point's right click menu, its Show in open), show NAME KEY (a point shown in\nanother datum: nzgd2000, nztm2000, itrf2020-own, itrf2020-today, wgs84, itrf2014-today; - the default).","actions");
    QCommandLineOption ui("ui","At --after: on the tab shown, these (';' between them): tab NAME, select N:TEXT (the Nth\nlist's first item starting so), dblclick N:TEXT, click TEXT (a button; its text may start so, so\n'click Process' finds 'Process Sun 6 Dec'), combo TEXT (a list's item starting so chosen), pick NAME (a table's row by its first cell, added to\nthose chosen, as Ctrl and a click; pick -: none chosen), menu NAME (the Points tab's right click\nmenu on a point), menubar NAME (a menu of the menu bar open: View), action NAME (a menu's action triggered: Get started), tip TEXT (the tooltip of a label starting so, as a hover shows it); with --settings-shot, open NAME (a list's choices open: map_datum); the lists printed after each.","actions");
    QCommandLineOption uiwait("ui-wait","With --ui: seconds to wait after the actions before the picture (default 0.6).","s","0.6");
    QCommandLineOption dialogShot("dialog-shot","With --screenshot: a dialog's picture too, NAME:FILE (type-point: Type a point, filled in\nas an example; type-point-map: the same with the map's coordinates where its view is; export: Export points, with every point; clear-track: Clear track's question; mark: Mark point;\nsettings: the Settings window at its own size (settings@PAGE on that page: input ... survey);\ndiagnostic: the diagnostic report's\nfiles (diagnostic@NAME with that file shown); diagnostic-selftest: its self-test), at --dialog-size.","name:file");
    QCommandLineOption dialogSize("dialog-size","With --dialog-shot: the dialog's size (default its own).","WxH");
    QCommandLineOption diagnostic("diagnostic","At --after: save the diagnostic report (Help, Save a diagnostic report...) as this zip,\nits self-test without the caster, and quit (with --screenshot or --shots, after them).","file");
    QCommandLineOption diagnosticExact("diagnostic-exact","With --diagnostic: the positions exact, as Include exact positions ticked.");
    p.addOptions({connect,shot,after,tab,size,shots,settingsShot,settingsPage,select,exp,start,mark,expp,tape,mapdo,ui,uiwait,dialogShot,dialogSize,
                  diagnostic,diagnosticExact});
    p.process(app);
    QString host;
    quint16 port=7790;
    if(p.isSet(connect))
    {
        const QString t=p.value(connect);
        const int c=t.lastIndexOf(':');
        host=(c>0)?t.left(c):t;
        if(c>0)port=(quint16)t.mid(c+1).toInt();
    }
    MainWindow w(host,port);
    if(p.isSet(tab))w.show_tab(p.value(tab));
    if(p.isSet(select))w.select_sat(p.value(select));
    if(p.isSet(shot)||p.isSet(shots)||p.isSet(settingsShot))w.set_unattended(true);
    if(p.isSet(start))QTimer::singleShot(0,&w,[&w]{w.start_receiver();});
    if(p.isSet(mark))w.mark_point_now(p.value(mark));
    if(p.isSet(shot)||p.isSet(shots))
    {
        const QStringList wh=p.value(size).split('x');
        if(wh.size()==2)w.resize(wh[0].toInt(),wh[1].toInt());
        QTimer::singleShot((int)(1000*p.value(after).toDouble()),&w,[&]
        {
            if(p.isSet(mapdo))
            {
                w.map_do(p.value(mapdo).split(';'));
                //(a moment for the ground's heights to come)
                QEventLoop wait;
                QTimer::singleShot(4000,&wait,&QEventLoop::quit);
                wait.exec();
            }
            if(p.isSet(tape))w.tape_through(p.value(tape).split(';'));
            if(p.isSet(ui))
            {
                w.ui_do(p.value(ui).split(';'));
                //(a moment for the style's animations, a box ticked, to finish;
                //longer with --ui-wait, to catch a run's steps)
                QEventLoop wait;
                QTimer::singleShot((int)(1000*p.value(uiwait).toDouble()),&wait,&QEventLoop::quit);
                wait.exec();
            }
            if(p.isSet(shot))
            {
                if(p.isSet(tab))w.show_tab(p.value(tab));
                QApplication::processEvents();
                //(with a menu open over it: --map-do's or --ui's menu)
                MainWindow::grab_with_popups(&w).save(p.value(shot));
                //(and a window it has open, a failed start's: FILE_dialog.png)
                for(QWidget *t:QApplication::topLevelWidgets())
                    if((t!=&w)&&t->isVisible()&&qobject_cast<QDialog *>(t))
                    {
                        const QString f=p.value(shot);
                        const int dot=f.lastIndexOf('.');
                        t->grab().save(((dot>0)?f.left(dot):f)+"_dialog.png");
                        break;
                    }
            }
            for(const QString &ds:p.values(dialogShot))
            {
                const int c=ds.indexOf(':');
                const QStringList dz=p.value(dialogSize).split('x');
                const QSize dsz=(dz.size()==2)?QSize(dz[0].toInt(),dz[1].toInt()):QSize();
                if(c>0)w.shoot_dialog(ds.left(c),ds.mid(c+1),dsz);
            }
            if(p.isSet(shots))
            {
                for(const QString &t:w.tab_names())
                {
                    w.show_tab(t);
                    //(a moment to paint; the map asks for its tiles when it's
                    //painted, so it has longer to get them)
                    w.grab();
                    QEventLoop wait;
                    QTimer::singleShot((t.compare("map",Qt::CaseInsensitive)==0)?8000:300,&wait,&QEventLoop::quit);
                    wait.exec();
                    w.grab().save(p.value(shots)+"/"+t.toLower()+".png");
                }
                w.shoot_settings(p.value(shots));
                w.shoot_about(p.value(shots));
                w.shoot_mark(p.value(shots));
                //(the sizes, to see the window's smallest doesn't follow the tabs' content)
                fprintf(stderr,"window %dx%d, smallest %dx%d (its minimum %dx%d), the tab's page %dx%d\n",w.width(),w.height(),
                        w.minimumSizeHint().width(),w.minimumSizeHint().height(),w.minimumSize().width(),w.minimumSize().height(),
                        w.page_size().width(),w.page_size().height());
            }
            for(const QString &f:p.values(exp))
            {
                QString err;
                if(!w.save_track(f,err))fprintf(stderr,"%s\n",qPrintable(err));
            }
            for(const QString &f:p.values(expp))
            {
                QString err;
                if(!w.save_points(f,err))fprintf(stderr,"%s\n",qPrintable(err));
            }
            for(const QString &f:p.values(diagnostic))
            {
                QString err;
                if(!w.save_diagnostic(f,p.isSet(diagnosticExact),err))fprintf(stderr,"%s\n",qPrintable(err));
            }
            app.quit();
        });
    }
    else if(p.isSet(diagnostic)&&!p.isSet(settingsShot))
    {
        //(the report alone, at --after: what a receiver connected by then
        //has sent is in it)
        w.set_unattended(true);
        QTimer::singleShot((int)(1000*p.value(after).toDouble()),&w,[&]
        {
            for(const QString &f:p.values(diagnostic))
            {
                QString err;
                if(!w.save_diagnostic(f,p.isSet(diagnosticExact),err))fprintf(stderr,"%s\n",qPrintable(err));
            }
            app.quit();
        });
    }
    if(p.isSet(settingsShot))
    {
        //(the Settings window at the --size, on its PPP page or --settings-page;
        //the Datums page fills itself in from gnss_datum: a moment for it)
        QTimer::singleShot((int)(1000*p.value(after).toDouble()),&w,[&]
        {
            const QStringList wh=p.value(size).split('x');
            QSize sz(1280,800);
            if(wh.size()==2)sz=QSize(wh[0].toInt(),wh[1].toInt());
            const QString page=p.value(settingsPage);
            w.shoot_settings_page(p.value(settingsShot),sz,page,
                                  (page.compare("datums",Qt::CaseInsensitive)==0)?5.0:0.0,
                                  p.isSet(ui)?p.value(ui).split(';'):QStringList());
            app.quit();
        });
    }
    w.show();
    return app.exec();
}
