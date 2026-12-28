#ifndef GNSS_GUI_RECEIVERPROCESS_H
#define GNSS_GUI_RECEIVERPROCESS_H

//A program started from the GUI, detached, so it keeps going if the GUI is
//closed (a long GRAPHIC run, a day's PPP, say) and the GUI can come back to
//it, with what it prints going to a log file. The receiver is followed
//through its --gui-port like any other receiver: this only starts it, sees
//whether it's still going, and stops it with a signal if the stop command
//can't (it stops for SIGTERM as it does for Ctrl-C, saving its state).
//gnss_ppp uses it too (the PPP tab), with its own process number, log and
//no --stop-file.

#include <QObject>
#include <QProcessEnvironment>
#include <QTimer>

class ReceiverProcess:public QObject
{
    Q_OBJECT
public:
    //(program_name: what the process is called, to tell it from another with
    //the same number; settings_prefix: the settings its number is kept under
    //(PREFIX/pid); log_name: its log's name, without .log, in the cache)
    explicit ReceiverProcess(const QString &program_name="gnss_receiver",
                             const QString &settings_prefix="run",
                             const QString &log_name="receiver",
                             QObject *parent=nullptr);
    //(fresh_log: the last log kept as NAME.old.log first; false appends, for
    //a second program in the same job, run's after fetch's)
    bool start(const QString &program,const QStringList &args,const QProcessEnvironment &env,QString &error,bool fresh_log=true);
    bool running() const;
    //running, or ended and finished() not sent yet (up to a second, the
    //poll's): what it wrote hasn't been read
    bool active() const {return pid_!=0;}
    qint64 pid() const {return pid_;}
    //a second jgnss window (the user's choice, 9 Dec: a second start opens
    //one) shares the settings, where each started program's number is kept:
    //one another window started that's still running (its number in PID).
    //start() won't start a second beside it, and forget() leaves its number
    //be
    bool other_running(qint64 *pid=nullptr) const;
    //(PID is running and is PROGRAM_NAME: numbers are used again)
    static bool alive(qint64 pid,const QString &program_name);
    //seconds since it was started from here
    double age() const;
    void terminate();
    void kill();
    //(it and every process it started, and theirs: gnss_ppp's curl, which
    //a signal or TerminateProcess to gnss_ppp alone leaves downloading.
    //terminate_tree: SIGTERM to each on Unix; kill_tree: SIGKILL. Windows
    //has TerminateProcess for both)
    void terminate_tree();
    void kill_tree();
    //(the same for any process: PID and its descendants, HARD SIGKILL,
    //else SIGTERM; a QProcess's, gnss_ppp check's, before it's killed)
    static void end_tree(qint64 pid,bool hard);
    QString log_file() const;
    //what it printed: all of it if it's short, else its first and last lines
    QStringList printed(int first,int last) const;
signals:
    void finished();//it was running and isn't now
private:
    QString program_name_,settings_prefix_,log_name_;
    qint64 pid_=0;
    qint64 started_ms=0;
    QTimer poll;
    void forget();
    bool stop_file_arg() const {return program_name_=="gnss_receiver";}
};

#endif
