#include "receiverprocess.h"

#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QProcess>
#include <QSettings>
#include <QStandardPaths>
#include <QVector>

#ifdef Q_OS_UNIX
#include <csignal>
#include <sys/types.h>
#include <unistd.h>
#endif
#ifdef Q_OS_WIN
#include <windows.h>
#include <tlhelp32.h>
#endif

ReceiverProcess::ReceiverProcess(const QString &program_name,const QString &settings_prefix,
                                 const QString &log_name,QObject *parent):
    QObject(parent),program_name_(program_name),settings_prefix_(settings_prefix),log_name_(log_name)
{
    //(the one started before the GUI was last closed, if it's still going)
    QSettings st;
    pid_=st.value(settings_prefix_+"/pid",0).toLongLong();
    started_ms=st.value(settings_prefix_+"/started_ms",0).toLongLong();
    if(!running())forget();
    poll.setInterval(1000);
    connect(&poll,&QTimer::timeout,this,[this]
    {
        if(pid_&&!running())
        {
            forget();
            emit finished();
        }
    });
    poll.start();
}

void ReceiverProcess::forget()
{
    const qint64 was=pid_;
    pid_=0;
    //(only its own: the settings are every jgnss window's, and another's
    //started since is that one's, kept)
    QSettings st;
    st.sync();
    if(st.value(settings_prefix_+"/pid",0).toLongLong()!=was)return;
    st.remove(settings_prefix_+"/pid");
    st.remove(settings_prefix_+"/started_ms");
}

bool ReceiverProcess::other_running(qint64 *pid) const
{
    //(the file as it is now: another process's writes read again)
    QSettings st;
    st.sync();
    const qint64 p=st.value(settings_prefix_+"/pid",0).toLongLong();
    if((p<=0)||(p==pid_))return false;
    //(that number's process is still that program)
    if(!alive(p,program_name_))return false;
    if(pid)*pid=p;
    return true;
}

QString ReceiverProcess::log_file() const
{
    return QStandardPaths::writableLocation(QStandardPaths::CacheLocation)+"/"+log_name_+".log";
}

bool ReceiverProcess::start(const QString &program,const QStringList &args,const QProcessEnvironment &env,QString &error,bool fresh_log)
{
    if(running())
    {
        error="the process started from here is still running";
        return false;
    }
    //(another jgnss window's, started since this one looked: never two)
    qint64 other=0;
    if(other_running(&other))
    {
        error=QString("another JGNSS window started %1 (process %2), and it's still running").arg(program_name_).arg(other);
        return false;
    }
    QDir().mkpath(QFileInfo(log_file()).absolutePath());
    if(fresh_log)
    {
        //(the last run's log kept as NAME.old.log)
        const QString old=QFileInfo(log_file()).absolutePath()+"/"+log_name_+".old.log";
        QFile::remove(old);
        QFile::rename(log_file(),old);
    }
    QProcess p;
    p.setProgram(program);
#ifdef Q_OS_WIN
    QStringList a=args;
    //(the receiver has no signals to stop it with: it's started with
    //--stop-file, which terminate() makes; gnss_ppp doesn't take it)
    if(stop_file_arg())
    {
        const QString stop=QStandardPaths::writableLocation(QStandardPaths::CacheLocation)+"/"+log_name_+".stop";
        QFile::remove(stop);
        a<<"--stop-file"<<QDir::toNativeSeparators(stop);
    }
    p.setArguments(a);
    //(no console window of its own: its output goes to the log. And its
    //stderr the same handle as its stdout: Qt opens the file twice, each at
    //its end then, not appending (Windows has no O_APPEND), so the two would
    //write over each other)
    p.setCreateProcessArgumentsModifier([](QProcess::CreateProcessArguments *a)
    {
        a->flags|=CREATE_NO_WINDOW;
        if(a->startupInfo&&(a->startupInfo->dwFlags&STARTF_USESTDHANDLES))a->startupInfo->hStdError=a->startupInfo->hStdOutput;
    });
#else
    p.setArguments(args);
#endif
    p.setProcessEnvironment(env);
    p.setWorkingDirectory(QDir::homePath());
    p.setStandardInputFile(QProcess::nullDevice());
    //(both appending, or one would write over the other)
    p.setStandardOutputFile(log_file(),QIODevice::Append);
    p.setStandardErrorFile(log_file(),QIODevice::Append);
    qint64 pid=0;
    if(!p.startDetached(&pid)||(pid<=0))
    {
        error="couldn't start "+program;
        return false;
    }
    pid_=pid;
    started_ms=QDateTime::currentMSecsSinceEpoch();
    QSettings st;
    st.setValue(settings_prefix_+"/pid",pid_);
    st.setValue(settings_prefix_+"/started_ms",started_ms);
    return true;
}

double ReceiverProcess::age() const
{
    return pid_?(QDateTime::currentMSecsSinceEpoch()-started_ms)/1000.0:0;
}

bool ReceiverProcess::running() const
{
    return alive(pid_,program_name_);
}

bool ReceiverProcess::alive(qint64 pid,const QString &program_name)
{
    if(pid<=0)return false;
#ifdef Q_OS_UNIX
    if(::kill((pid_t)pid,0)!=0)return false;
#endif
#ifdef Q_OS_WIN
    //(still running, and still that program: process numbers are used again)
    HANDLE h=OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION|SYNCHRONIZE,FALSE,(DWORD)pid);
    if(!h)return false;
    bool live=WaitForSingleObject(h,0)==WAIT_TIMEOUT;
    if(live)
    {
        wchar_t name[MAX_PATH];
        DWORD n=MAX_PATH;
        if(QueryFullProcessImageNameW(h,0,name,&n))live=QString::fromWCharArray(name,(int)n).contains(program_name,Qt::CaseInsensitive);
    }
    CloseHandle(h);
    return live;
#endif
#ifdef Q_OS_LINUX
    //(and it's still that program: process numbers are used again)
    QFile f(QString("/proc/%1/cmdline").arg(pid));
    if(f.open(QIODevice::ReadOnly))return f.readAll().contains(program_name.toUtf8());
#endif
    return true;
}

void ReceiverProcess::terminate()
{
#ifdef Q_OS_UNIX
    if(running())::kill((pid_t)pid_,SIGTERM);
#endif
#ifdef Q_OS_WIN
    if(running())
    {
        if(stop_file_arg())
        {
            QFile f(QStandardPaths::writableLocation(QStandardPaths::CacheLocation)+"/"+log_name_+".stop");
            if(f.open(QIODevice::WriteOnly))f.write("stop\n");
        }
        else kill();//(gnss_ppp takes no --stop-file)
    }
#endif
}

void ReceiverProcess::kill()
{
#ifdef Q_OS_UNIX
    if(running())::kill((pid_t)pid_,SIGKILL);
#endif
#ifdef Q_OS_WIN
    if(running())
    {
        HANDLE h=OpenProcess(PROCESS_TERMINATE,FALSE,(DWORD)pid_);
        if(h)
        {
            TerminateProcess(h,1);
            CloseHandle(h);
        }
    }
#endif
}

void ReceiverProcess::terminate_tree()
{
    if(running())end_tree(pid_,false);
}

void ReceiverProcess::kill_tree()
{
    if(running())end_tree(pid_,true);
}

#ifdef Q_OS_LINUX
//(the processes whose parent is PID: /proc/N/stat's fourth field)
static QVector<pid_t> children_of(pid_t pid)
{
    QVector<pid_t> v;
    const QStringList names=QDir("/proc").entryList(QDir::Dirs|QDir::NoDotAndDotDot);
    for(const QString &n:names)
    {
        bool ok=false;
        const pid_t p=(pid_t)n.toInt(&ok);
        if(!ok||(p<=0))continue;
        QFile f("/proc/"+n+"/stat");
        if(!f.open(QIODevice::ReadOnly))continue;
        const QByteArray s=f.read(1024);
        //(after the name in brackets, which may hold spaces: the state, then
        //the parent)
        const int close=s.lastIndexOf(')');
        if(close<0)continue;
        const QList<QByteArray> w=s.mid(close+2).split(' ');
        if((w.size()>=2)&&(w[1].toLongLong()==(qint64)pid))v.push_back(p);
    }
    return v;
}
#endif

void ReceiverProcess::end_tree(qint64 pid,bool hard)
{
    if(pid<=0)return;
#ifdef Q_OS_UNIX
    if(pid==(qint64)::getpid())return;
#endif
#if defined(Q_OS_LINUX)
    //(each frozen as it's found, so none starts another meanwhile; then all
    //ended, the children first. Ended first, a parent's children would be
    //the init process's, no longer found by it)
    QVector<pid_t> tree{(pid_t)pid};
    ::kill((pid_t)pid,SIGSTOP);
    for(int i=0;i<tree.size();i++)
        for(pid_t k:children_of(tree[i]))
            if(!tree.contains(k))
            {
                ::kill(k,SIGSTOP);
                tree.push_back(k);
            }
    for(int i=tree.size()-1;i>=0;i--)
    {
        ::kill(tree[i],hard?SIGKILL:SIGTERM);
        ::kill(tree[i],SIGCONT);
    }
#elif defined(Q_OS_UNIX)
    ::kill((pid_t)pid,hard?SIGKILL:SIGTERM);
#endif
#ifdef Q_OS_WIN
    (void)hard;
    //(the parent ended first, so it starts nothing more, its handle kept
    //open so its number isn't used again while its children are found by
    //it; a child counts only if it started after its parent, not a process
    //with a reused number's)
    const DWORD access=PROCESS_TERMINATE|PROCESS_QUERY_LIMITED_INFORMATION|SYNCHRONIZE;
    HANDLE root=OpenProcess(access,FALSE,(DWORD)pid);
    if(!root)return;
    FILETIME born0{},e,k,u;
    GetProcessTimes(root,&born0,&e,&k,&u);
    TerminateProcess(root,1);
    WaitForSingleObject(root,2000);
    QVector<HANDLE> open{root};
    QVector<DWORD> parents{(DWORD)pid};
    QVector<FILETIME> born{born0};
    for(int i=0;i<parents.size();i++)
    {
        HANDLE snap=CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS,0);
        if(snap==INVALID_HANDLE_VALUE)break;
        PROCESSENTRY32W pe;
        pe.dwSize=sizeof pe;
        for(BOOL more=Process32FirstW(snap,&pe);more;more=Process32NextW(snap,&pe))
        {
            if((pe.th32ParentProcessID!=parents[i])||parents.contains(pe.th32ProcessID))continue;
            HANDLE h=OpenProcess(access,FALSE,pe.th32ProcessID);
            if(!h)continue;
            FILETIME c{};
            if(GetProcessTimes(h,&c,&e,&k,&u)&&(CompareFileTime(&c,&born[i])>=0))
            {
                TerminateProcess(h,1);
                open.push_back(h);
                parents.push_back(pe.th32ProcessID);
                born.push_back(c);
            }
            else CloseHandle(h);
        }
        CloseHandle(snap);
    }
    for(HANDLE h:open)CloseHandle(h);
#endif
}

QStringList ReceiverProcess::printed(int first,int last) const
{
    QFile f(log_file());
    if(!f.open(QIODevice::ReadOnly|QIODevice::Text))return QStringList();
    //(its start, and its end: what went wrong is at one or the other)
    const QByteArray head=f.read(16384);
    QByteArray end;
    if(f.size()>32768)
    {
        f.seek(f.size()-16384);
        end=f.readAll();
    }
    else end=head+f.readAll();
    QStringList h=QString::fromUtf8(head).split('\n',Qt::SkipEmptyParts);
    QStringList t=QString::fromUtf8(end).split('\n',Qt::SkipEmptyParts);
    if((f.size()<=32768)&&(t.size()<=first+last))return t;
    if(h.size()>first)h=h.mid(0,first);
    if(t.size()>last)t=t.mid(t.size()-last);
    return h+QStringList("...")+t;
}
