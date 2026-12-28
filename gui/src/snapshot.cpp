#include "snapshot.h"

#include <QDate>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QMap>
#include <QSet>
#include <QStringList>

#include <algorithm>
#include <cmath>

static double num(const QJsonValue &v)
{
    return v.isDouble()?v.toDouble():qQNaN();
}

//(a snapshot's or fix message's fix, and RTK's solution: its position and
//how it was solved)
static void read_fix(const QJsonObject &f,FixInfo &fix)
{
    fix.ok=f.value("ok").toBool();
    fix.lat=num(f.value("lat"));
    fix.lon=num(f.value("lon"));
    fix.height=num(f.value("height"));
    fix.height_msl=num(f.value("height_msl"));
    const QJsonArray v=f.value("vel_enu").toArray(),sg=f.value("sigma_enu").toArray();
    for(int j=0;j<3;j++)
    {
        fix.vel[j]=num(v.at(j));
        fix.sigma[j]=num(sg.at(j));
    }
    fix.hdop=num(f.value("hdop"));
    fix.vdop=num(f.value("vdop"));
    const QJsonObject u=f.value("used").toObject();
    fix.used_g=u.value("G").toInt();
    fix.used_e=u.value("E").toInt();
    fix.used_c=u.value("C").toInt();
    fix.used_j=u.value("J").toInt();
    fix.sbas=f.value("sbas").toInt();
    fix.solver=f.value("solver").toString();
    fix.iono=f.value("iono").toString();
    fix.first_fix=num(f.value("first_fix"));
    fix.clock_bias=num(f.value("clock_bias"));
    fix.clock_drift=num(f.value("clock_drift"));
}

static void read_rtk_solution(const QJsonObject &r,RtkInfo &k)
{
    k.mode=r.value("mode").toString();
    k.t=num(r.value("t"));
    k.age=num(r.value("age"));
    k.says_current=r.contains("current");
    k.current=r.value("current").toBool();
    k.ratio=num(r.value("ratio"));
    k.need=num(r.value("need"));
    k.says_kinematic=r.contains("kinematic");
    k.kinematic=r.value("kinematic").toBool();
    k.says_still=r.contains("still");
    k.still=r.value("still").toBool();
    k.says_float_only=r.contains("float_only");
    k.float_only=r.value("float_only").toBool();
    //(the distance guard, when the receiver says)
    k.says_limit=r.contains("limit");
    {
        const QJsonObject g=r.value("limit").toObject();
        k.limit_km=num(g.value("km"));
        k.resume_km=num(g.value("resume_km"));
        k.base_km=num(g.value("base_km"));
        k.bands=g.value("bands").toInt(1);
        k.too_far=g.value("too_far").toBool();
    }
    k.holding=r.value("holding").toBool();
    k.says_held=r.contains("held_dd");
    k.held_dd=r.value("held_dd").toInt();
    k.held_s=num(r.value("held_s"));
    k.solved=num(r.value("solved"));
    k.carried=r.value("carried").toBool();
    k.rechecking=r.value("rechecking").toBool();
    k.dropped=(qint64)r.value("dropped").toDouble();
    k.known_unchecked=r.value("known_unchecked").toBool();
    k.sats=r.value("sats").toInt();
    k.dd=r.value("dd").toInt();
    k.fixed_dd=r.value("fixed_dd").toInt();
    //(a Float's best-ratio candidate and why it didn't fix, only when the
    //receiver says; an LC29H path doesn't)
    k.says_cand=r.contains("cand_na");
    k.cand_na=r.value("cand_na").toInt(-1);
    k.cand_of=r.value("cand_of").toInt();
    k.cand_coh=num(r.value("cand_coh"));
    k.cand_why=r.value("cand_why").toString();
    //(a Float given out as the candidates' places weighed, BIE, when the
    //receiver says)
    k.says_bie=r.contains("bie");
    k.bie=r.value("bie").toBool();
    //(an LC29H's fixing test, the candidates' weights, when the receiver says)
    k.says_post=r.contains("post_need");
    k.post_fail=num(r.value("post_fail"));
    k.post_need=num(r.value("post_need"));
    k.post_n=r.value("post_n").toInt();
    k.lat=num(r.value("lat"));
    k.lon=num(r.value("lon"));
    k.height=num(r.value("height"));
    const QJsonArray e=r.value("enu").toArray(),se=r.value("sigma_enu").toArray();
    for(int j=0;j<3;j++)
    {
        k.enu[j]=num(e.at(j));
        k.sigma_enu[j]=num(se.at(j));
    }
    k.baseline=num(r.value("baseline"));
}

Snapshot Snapshot::from_json(const QJsonObject &o)
{
    Snapshot s;
    s.t=o.value("t").toDouble();
    s.gps_week=o.value("gps_week").toInt();
    s.gps_tow=num(o.value("gps_tow"));
    s.utc=o.value("utc").toString();
    s.leap_seconds=o.value("leap_seconds").toInt(18);
    read_fix(o.value("fix").toObject(),s.fix);
    const QJsonObject in=o.value("input").toObject();
    s.input=in.value("name").toString();
    s.fs=in.value("fs").toDouble();
    s.lost=in.value("lost").isDouble()?(qint64)in.value("lost").toDouble():-1;
    s.behind=in.value("behind").isDouble()?(qint64)in.value("behind").toDouble():-1;
    for(const QJsonValue &x:o.value("sats").toArray())
    {
        const QJsonObject a=x.toObject();
        SatInfo i;
        i.id=a.value("id").toString();
        const QString sys=a.value("sys").toString();
        i.sys=sys.isEmpty()?QChar('?'):sys.at(0);
        i.prn=a.value("prn").toInt();
        i.state=a.value("state").toInt();
        i.cn0=num(a.value("cn0"));
        i.el=num(a.value("el"));
        i.az=num(a.value("az"));
        i.used=a.value("used").toBool();
        i.excluded=a.value("excluded").toBool();
        i.masked=a.value("masked").toBool();
        i.doppler=num(a.value("doppler"));
        i.locked_s=num(a.value("locked_s"));
        i.pr=num(a.value("pr"));
        i.L=num(a.value("L"));
        i.res=num(a.value("res"));
        i.mp=num(a.value("mp"));
        i.iono=num(a.value("iono"));
        i.tropo=num(a.value("tropo"));
        i.loop=a.value("loop").toString();
        i.aided=a.value("aided").toBool();
        i.time_from_rx=a.value("time_from_rx").toBool();
        i.nav=a.value("nav").toInt();
        i.eph=a.value("eph").toString();
        i.iod=a.value("iod").toInt(-1);
        i.eph_age=num(a.value("eph_age"));
        i.health=a.value("health").toInt();
        if(a.contains("healthy"))
        {
            i.healthy=a.value("healthy").toBool();
            i.has_healthy=true;
        }
        i.sig=a.value("sig").toString();
        const QJsonValue b2=a.value("band2");
        if(b2.isObject())
        {
            i.sig2=b2.toObject().value("sig").toString();
            i.cn0_2=num(b2.toObject().value("cn0"));
            i.pr2=num(b2.toObject().value("pr"));
            i.L2=num(b2.toObject().value("L"));
            i.doppler2=num(b2.toObject().value("doppler"));
            i.locked2_s=num(b2.toObject().value("locked_s"));
        }
        const QJsonValue l=a.value("l1c");
        if(l.isObject())
        {
            const QJsonObject lo=l.toObject();
            i.l1c_state=lo.value("state").toInt(-1);
            i.l1c_cn0=num(lo.value("cn0"));
            i.l1c_alone=lo.value("alone").toBool();
            i.l1c_pr=num(lo.value("pr"));
            i.l1c_L=num(lo.value("L"));
            i.l1c_doppler=num(lo.value("doppler"));
            i.l1c_locked_s=num(lo.value("locked_s"));
            i.l1c_mp=num(lo.value("mp"));
            i.l1c_loop=lo.value("loop").toString();
            i.l1c_aided=lo.value("aided").toBool();
            i.l1c_nav=lo.value("nav").toInt(0);
        }
        s.sats.push_back(i);
    }
    for(const QJsonValue &x:o.value("sbas").toArray())
    {
        const QJsonObject a=x.toObject();
        SbasInfo b;
        b.prn=a.value("prn").toInt();
        b.cn0=num(a.value("cn0"));
        b.used=a.value("used").toBool();
        s.sbas.push_back(b);
    }
    if(o.contains("rtk"))
    {
        const QJsonObject r=o.value("rtk").toObject();
        RtkInfo &k=s.rtk;
        k.have=true;
        read_rtk_solution(r,k);
        const QJsonObject b=r.value("base").toObject();
        k.base_name=b.value("name").toString();
        k.base_id=b.value("id").toInt(-1);
        k.base_antenna=b.value("antenna").toString().simplified();
        k.base_lat=num(b.value("lat"));
        k.base_lon=num(b.value("lon"));
        k.base_height=num(b.value("height"));
        const QJsonObject c=r.value("caster").toObject();
        k.connected=c.value("connected").toBool();
        k.bytes=(qint64)c.value("bytes").toDouble();
        k.caster_state=c.value("state").toString();
        k.datum=r.value("datum").toString();
        k.epochs=(qint64)r.value("epochs").toDouble();
        k.fixed=(qint64)r.value("fixed").toDouble();
        k.floated=(qint64)r.value("floated").toDouble();
        k.first_fix=num(r.value("first_fix"));
    }
    if(o.contains("ext"))
    {
        const QJsonObject x=o.value("ext").toObject();
        ExtInfo &e=s.ext;
        e.have=true;
        e.name=x.value("name").toString();
        e.firmware=x.value("firmware").toString();
        e.mode=x.value("mode").toString();
        e.quality=x.value("quality").toInt();
        e.t=num(x.value("t"));
        e.lat=num(x.value("lat"));
        e.lon=num(x.value("lon"));
        e.height=num(x.value("height"));
        e.height_msl=num(x.value("height_msl"));
        e.sats=x.value("sats").toInt();
        e.hdop=num(x.value("hdop"));
        e.age=num(x.value("age"));
        e.station=x.value("station").toInt(-1);
        const QJsonArray ep=x.value("epe").toArray();
        for(int j=0;(j<3)&&(j<ep.size());j++)e.epe[j]=num(ep[j]);
        e.d_h=num(x.value("d_h"));
        e.d_v=num(x.value("d_v"));
        e.epochs=(qint64)x.value("epochs").toDouble();
        e.fixed=(qint64)x.value("fixed").toDouble();
        e.floated=(qint64)x.value("floated").toDouble();
        e.first_fix=num(x.value("first_fix"));
    }
    if(o.contains("nmea_tcp"))
    {
        const QJsonObject x=o.value("nmea_tcp").toObject();
        NmeaTcpInfo &n=s.nmea_tcp;
        n.have=true;
        n.listen=x.value("listen").toString();
        n.port=x.value("port").toInt();
        n.clients=x.value("clients").toInt();
        n.served=(qint64)x.value("served").toDouble();
        n.dropped=(qint64)x.value("dropped").toDouble();
    }
    if(o.contains("radio_out"))
    {
        const QJsonObject x=o.value("radio_out").toObject();
        RadioInfo &r=s.radio;
        r.out=true;
        r.out_link=x.value("link").toString();
        r.out_state=x.value("state").toString();
        r.rate=x.value("rate").toDouble();
        r.every=x.value("every").toInt();
        r.whole=x.value("whole").toBool();
        r.fits=x.value("fits").toBool(true);
        r.refresh=x.value("refresh").toDouble();
        r.bytes_per_s=x.value("bytes_per_s").toDouble();
        r.out_packets=(qint64)x.value("packets").toDouble();
        r.out_bytes=(qint64)x.value("bytes").toDouble();
        r.epochs_in=(qint64)x.value("epochs_in").toDouble();
        r.epochs_sent=(qint64)x.value("epochs_sent").toDouble();
        r.queued=(qint64)x.value("queued").toDouble();
        r.source=x.value("source").toString("base");
        r.from=x.value("from").toString();
        r.signal_set=x.value("signals").toString();
    }
    if(o.contains("radio_in"))
    {
        const QJsonObject x=o.value("radio_in").toObject();
        RadioInfo &r=s.radio;
        r.in=true;
        r.in_link=x.value("link").toString();
        r.in_state=x.value("state").toString();
        r.connected=x.value("connected").toBool();
        r.in_bytes=(qint64)x.value("bytes").toDouble();
        r.packets=(qint64)x.value("packets").toDouble();
        r.lost=(qint64)x.value("lost").toDouble();
        r.bad_crc=(qint64)x.value("bad_crc").toDouble();
        r.age=x.value("age").isDouble()?x.value("age").toDouble():qQNaN();
        if(r.age<0)r.age=qQNaN();
        r.joined=x.value("joined").toBool();
        r.in_every=x.value("every").toInt();
        r.epochs=(qint64)x.value("epochs").toDouble();
        r.partial=(qint64)x.value("partial").toDouble();
        r.cells_pct=x.value("cells_pct").toDouble();
    }
    if(o.contains("ntrip_caster"))
    {
        const QJsonObject x=o.value("ntrip_caster").toObject();
        CasterInfo &c=s.caster;
        c.have=true;
        c.port=x.value("port").toInt();
        for(const QJsonValue &v:x.value("mounts").toArray())
        {
            const QJsonObject mo=v.toObject();
            CasterInfo::Mount m;
            m.name=mo.value("name").toString();
            m.clients=mo.value("clients").toInt();
            m.served=(qint64)mo.value("served").toDouble();
            if(mo.contains("relay"))
            {
                const QJsonObject r=mo.value("relay").toObject();
                m.relay=true;
                c.upstream=r.value("from").toString();
                c.upstream_connected=r.value("connected").toBool();
                c.upstream_bytes=(qint64)r.value("bytes").toDouble();
                c.upstream_state=r.value("state").toString();
                c.relay_frames=(qint64)r.value("frames").toDouble();
            }
            c.mounts.push_back(m);
        }
    }
    if(o.contains("state"))
    {
        const QJsonObject st=o.value("state").toObject();
        s.state.have=true;
        s.state.from_receiver=true;
        s.state.dir=st.value("dir").toString();
        for(const QJsonValue &x:st.value("learned").toArray())
        {
            const QJsonObject a=x.toObject();
            StateInfo::Learned l;
            l.key=a.value("key").toString();
            l.value=num(a.value("value"));
            l.this_run=a.value("this_run").toBool();
            l.week=a.value("week").toInt();
            l.tow=num(a.value("tow"));
            l.n=a.value("n").toInt();
            l.now=num(a.value("now"));
            s.state.learned.push_back(l);
        }
        for(const QJsonValue &x:st.value("held").toArray())
        {
            const QJsonObject a=x.toObject();
            StateInfo::Held h;
            const QString c=a.value("sys").toString();
            h.sys=c.isEmpty()?QChar('?'):c.at(0);
            h.eph=a.value("eph").toInt();
            h.eph_age=num(a.value("eph_age"));
            h.alm=a.value("alm").toInt();
            h.alm_age=num(a.value("alm_age"));
            s.state.held.push_back(h);
        }
    }
    return s;
}

//(the folder's files, as the receiver writes them: last_fix.txt's lines
//"key value [tuner] [week seconds n]", the ephemerides' records (RINEX 3 or 4:
//a line starting with the satellite and its epoch), the almanacs' YUMA
//blocks)
StateInfo StateInfo::from_folder(const QString &dir,int week_now,double tow_now)
{
    StateInfo st;
    st.dir=dir;
    QDir d(dir);
    if(!d.exists())return st;
    for(const QFileInfo &fi:d.entryInfoList(QDir::Files))st.saved_ms=std::max(st.saved_ms,fi.lastModified().toMSecsSinceEpoch());
    const bool now_known=(week_now>0)&&std::isfinite(tow_now);
    QFile lf(dir+"/last_fix.txt");
    if(lf.open(QIODevice::ReadOnly|QIODevice::Text))
    {
        st.have=true;
        while(!lf.atEnd())
        {
            const QStringList w=QString::fromUtf8(lf.readLine()).simplified().split(' ',Qt::SkipEmptyParts);
            if(w.isEmpty())continue;
            const QString k=w[0];
            if((k=="position")&&(w.size()>=4))
            {
                st.lat=w[1].toDouble();
                st.lon=w[2].toDouble();
                st.height=w[3].toDouble();
            }
            else if((k=="time")&&(w.size()>=3))
            {
                st.fix_week=w[1].toInt();
                st.fix_tow=w[2].toDouble();
            }
            else if((k=="oscillator_offset_hz")||(k=="galileo_minus_gps_m")||(k=="beidou_minus_gps_m")||(k=="qzss_minus_gps_m")||(k=="l1c_minus_ca_m"))
            {
                if(w.size()<2)continue;
                Learned l;
                l.key=k;
                l.value=w[1].toDouble();
                //(the tuner offset after the value for these, then when and how many)
                const int at=((k=="oscillator_offset_hz")||(k=="qzss_minus_gps_m"))?2:3;
                if(w.size()>=at+2)
                {
                    l.week=w[at].toInt();
                    l.tow=w[at+1].toDouble();
                    if(w.size()>=at+3)l.n=w[at+2].toInt();
                }
                st.learned.push_back(l);
            }
        }
    }
    st.base=QFileInfo(dir+"/base_position.txt").isFile()?1:0;
    //(each system's satellites with an ephemeris, and the newest's epoch)
    struct Count
    {
        QSet<QString> sats;
        double newest=qQNaN();//(GPS week*604800+seconds)
    };
    QMap<QChar,Count> ce,ca;
    auto gps_seconds=[](int y,int mo,int da,int h,int mi,double se)->double
    {
        //(GPS time's seconds since 1980 January 6 of a calendar time in it)
        const QDate d0(1980,1,6),dd(y,mo,da);
        return (double)d0.daysTo(dd)*86400.0+h*3600.0+mi*60.0+se;
    };
    QFile ef(dir+"/ephemerides.rnx");
    if(ef.open(QIODevice::ReadOnly|QIODevice::Text))
    {
        st.have=true;
        bool header=true;
        while(!ef.atEnd())
        {
            const QString l=QString::fromUtf8(ef.readLine());
            if(header)
            {
                if(l.contains("END OF HEADER"))header=false;
                continue;
            }
            //(a record's first line: "G01 2026 11 30 08 00 00 ...")
            if((l.size()<23)||!l.at(0).isLetter()||!l.at(1).isDigit()||!l.at(2).isDigit()||(l.at(3)!=' '))continue;
            const QChar c=l.at(0);
            if(QString("GECJ").indexOf(c)<0)continue;
            const QStringList f=l.mid(4,19).simplified().split(' ',Qt::SkipEmptyParts);
            if(f.size()<6)continue;
            Count &x=ce[c];
            x.sats.insert(l.left(3));
            //(BeiDou's epochs are BDT, 14 s behind: near enough here)
            const double g=gps_seconds(f[0].toInt(),f[1].toInt(),f[2].toInt(),f[3].toInt(),f[4].toInt(),f[5].toDouble());
            if(!std::isfinite(x.newest)||(g>x.newest))x.newest=g;
        }
    }
    const QStringList alm_files={"almanac_gps.txt","almanac_gal.txt","almanac_bds.txt"};
    const QString alm_sys="GEC";
    for(int i=0;i<alm_files.size();i++)
    {
        QFile af(dir+"/"+alm_files[i]);
        if(!af.open(QIODevice::ReadOnly|QIODevice::Text))continue;
        st.have=true;
        Count &x=ca[alm_sys.at(i)];
        QString prn;
        double toa=qQNaN();
        while(!af.atEnd())
        {
            const QString l=QString::fromUtf8(af.readLine()).trimmed();
            if(l.contains("almanac for PRN-"))
            {
                prn=l.section("PRN-",1).section(' ',0,0);
                toa=qQNaN();
            }
            else if(l.startsWith("Time of Applicability"))toa=l.section(':',1).trimmed().toDouble();
            else if(l.startsWith("week:")&&!prn.isEmpty())
            {
                const int wk=l.section(':',1).trimmed().toInt();
                //(an almanac's toa within the week, as the receiver keeps them)
                if(std::isfinite(toa)&&(toa>=0)&&(toa<604800))
                {
                    x.sats.insert(prn);
                    const double g=wk*604800.0+toa;
                    if(!std::isfinite(x.newest)||(g>x.newest))x.newest=g;
                }
                prn.clear();
            }
        }
    }
    for(const QChar c:QString("GECJ"))
    {
        Held h;
        h.sys=c;
        if(ce.contains(c))
        {
            h.eph=ce[c].sats.size();
            if(now_known&&std::isfinite(ce[c].newest))h.eph_age=(week_now*604800.0+tow_now)-ce[c].newest;
        }
        if(ca.contains(c))
        {
            h.alm=ca[c].sats.size();
            if(now_known&&std::isfinite(ca[c].newest))h.alm_age=(week_now*604800.0+tow_now)-ca[c].newest;
        }
        st.held.push_back(h);
    }
    return st;
}

QString RadioInfo::in_words() const
{
    const QString port=in_link.startsWith("serial:")?in_link.mid(7):in_link;
    if(packets==0)return QString("Radio (%1): %2: nothing heard yet").arg(port,in_state.isEmpty()?QString("listening"):in_state);
    const double pct=(packets+lost>0)?100.0*lost/(double)(packets+lost):0;
    QString t=QString("Radio (%1): %2 packets, %3 lost (%4%), %5 bad").arg(port).arg(packets).arg(lost).arg(pct,0,'f',1).arg(bad_crc);
    if(std::isfinite(age))t+=QString(", the last %1 s ago").arg(age,0,'f',(age<10)?1:0);
    t+=joined?QString("; joined"):QString("; joining (the base's position and a whole epoch to come)");
    if(in_every>1)t+=QString("; an epoch every %1 s").arg(in_every);
    return t;
}

QString RadioInfo::out_words() const
{
    const QString port=out_link.startsWith("serial:")?out_link.mid(7):out_link;
    QString t=QString("Radio (%1): ").arg(port);
    //(the NTRIP client's corrections passed on, not our own base's)
    if(source=="corrections")t+=QString("%1's corrections%2, ").arg(from.isEmpty()?QString("the caster"):from,(signal_set=="all")?QString(" (all signals)"):QString());
    t+=QString("%1 B/s").arg(bytes_per_s,0,'f',0);
    if(rate>0)t+=QString(" of %1").arg(rate,0,'f',0);
    t+=(every<=1)?QString(", an epoch a second"):QString(", an epoch every %1 s").arg(every);
    if(whole)t+=" (each whole)";
    t+=QString(", %1 packets").arg(out_packets);
    if(!fits)t+="; more than the link carries";
    return t;
}

QString CasterInfo::words() const
{
    QStringList l;
    for(const Mount &m:mounts)
        l<<QString("%1%2: %3 client%4").arg(m.name,m.relay?QString(" (passed on)"):QString()).arg(m.clients).arg((m.clients==1)?"":"s");
    QString t=QString("This receiver's NTRIP caster, port %1: ").arg(port)+l.join(" · ");
    if(!upstream.isEmpty())
        t+=QString("; passing on %1 (%2, %3 frames)").arg(upstream,upstream_connected?QString("connected"):(upstream_state.isEmpty()?QString("not connected"):upstream_state))
                                                       .arg(relay_frames);
    return t;
}

QString Position::mode_name(int mode)
{
    switch(mode)
    {
    case 4:return "fixed";
    case 5:return "float";
    case 2:return "code only";
    case 3:return "sbas";
    case 1:return "standalone";
    case 6:return "map";
    case 7:return "ppp";
    case 8:return "design";
    case 9:return "linz";
    case 10:return "base";
    default:return "none";
    }
}

QString Position::kind(int mode)
{
    switch(mode)
    {
    case 4:return "RTK fixed";
    case 5:return "RTK float";
    case 2:return "RTK code only";
    case 3:return "SBAS";
    case 1:return "Standalone";
    case 6:return "On the map";
    case 7:return "PPP";
    case 8:return "Design";
    case 9:return "LINZ mark";
    case 10:return "RTK base";
    default:return "none";
    }
}

int Position::rank(int mode)
{
    switch(mode)
    {
    case 4:return 5;
    case 5:return 4;
    case 2:return 3;
    case 3:return 2;
    case 1:return 1;
    default:return 0;
    }
}

void Snapshot::apply_fix(const QJsonObject &o)
{
    t=o.value("t").toDouble();
    gps_week=o.value("gps_week").toInt();
    gps_tow=num(o.value("gps_tow"));
    utc=o.value("utc").toString();
    leap_seconds=o.value("leap_seconds").toInt(leap_seconds);
    read_fix(o.value("fix").toObject(),fix);
    if(rtk.have&&o.contains("rtk"))
    {
        const QJsonObject r=o.value("rtk").toObject();
        read_rtk_solution(r,rtk);
        if(r.contains("datum"))rtk.datum=r.value("datum").toString();
    }
}

Position Snapshot::position() const
{
    Position p;
    p.utc=utc;
    const RtkInfo &r=rtk;
    //(RTK's height above sea level with the fix's geoid height)
    const double geoid=(fix.ok&&std::isfinite(fix.height)&&std::isfinite(fix.height_msl))?fix.height-fix.height_msl:qQNaN();
    if(r.have&&r.recent()&&std::isfinite(r.lat)&&std::isfinite(r.lon))
    {
        p.ok=true;
        p.mode=(r.mode=="fixed")?4:((r.mode=="float")?5:2);
        p.t=r.t;
        p.lat=r.lat;
        p.lon=r.lon;
        p.h=r.height;
        p.h_msl=std::isfinite(geoid)?r.height-geoid:qQNaN();
        if(std::isfinite(r.sigma_enu[0])&&std::isfinite(r.sigma_enu[1]))p.sigma_h=std::hypot(r.sigma_enu[0],r.sigma_enu[1]);
        p.sigma_v=r.sigma_enu[2];
        p.datum=r.datum;
        p.base=r.base_name;
        return p;
    }
    if(!fix.ok||!std::isfinite(fix.lat)||!std::isfinite(fix.lon))return p;
    p.ok=true;
    p.mode=fix.sbas?3:1;
    p.t=t;
    p.lat=fix.lat;
    p.lon=fix.lon;
    p.h=fix.height;
    p.h_msl=std::isfinite(fix.height_msl)?fix.height_msl:qQNaN();
    if(std::isfinite(fix.sigma[0])&&std::isfinite(fix.sigma[1]))p.sigma_h=std::hypot(fix.sigma[0],fix.sigma[1]);
    p.sigma_v=fix.sigma[2];
    p.datum="WGS84";
    return p;
}

QString RtkInfo::far_words(bool short_form) const
{
    if(!says_limit||!too_far)return QString();
    const QString km=std::isfinite(base_km)?QString::number(base_km,'f',1):QString("-");
    if(short_form)return QString("the base %1 km away: too far to fix").arg(km);
    QString t=QString("float only: the base %1 km away, over the %2 km limit for %3").arg(km).arg(limit_km,0,'g',3)
              .arg((bands==2)?QString("two bands"):QString("one band"));
    //(inside the limit but not yet back past where it fixes again)
    if(std::isfinite(base_km)&&std::isfinite(limit_km)&&(base_km<=limit_km)&&std::isfinite(resume_km))
        t=QString("float only: the base %1 km away, not yet back within %2 km (the limit %3 km for %4)").arg(km).arg(resume_km,0,'g',3)
          .arg(limit_km,0,'g',3).arg((bands==2)?QString("two bands"):QString("one band"));
    return t;
}

QString RtkInfo::kinematic_advice() const
{
    //(float only, by choice: nothing to wait for, and never a fix)
    if(says_float_only&&float_only)return "floating by choice: the integer fix is off (Settings, Corrections)";
    //(float only, the base too far: standing still won't fix it)
    if(too_far&&says_limit)return far_words()+": a nearer base fixes (Settings, Corrections)";
    if(!kinematic||!says_still)return QString();
    if(rechecking)return "keep still while it fixes again";
    //(a known place's hold not checked yet: not one to move on)
    if((mode=="fixed")&&holding&&known_unchecked)return "held at the known place, not checked yet: keep still";
    if(mode=="fixed")return holding?QString("fixed and held: you can move (stop short of trees and walls)"):
                                    QString("fixed, not held: keep still until it's held");
    if(still)return "keep still: it's fixing (as a still antenna does: minutes)";
    return "stand still a minute or two to fix: moving, it takes much longer";
}

QString RtkInfo::hold_word() const
{
    if(!recent()||!says_still)return QString();
    if((mode=="fixed")&&holding)return "held";
    if(rechecking&&((mode=="fixed")||(mode=="float")))return "re-checking";
    return (mode=="fixed")?QString("not held"):QString();
}

QString RtkInfo::state_text() const
{
    QString s=hold_word();
    if((s=="held")&&says_held)s+=QString(" (%1%2 DDs, %3 s)").arg(known_unchecked?QString("the known place, unchecked; "):QString()).arg(held_dd)
                                  .arg(std::isfinite(held_s)?QString::number(held_s,'f',0):QString("-"));
    const double c=carried_s();
    if(recent()&&std::isfinite(c))s+=QString(s.isEmpty()?"carried %1 s":", carried %1 s").arg(c,0,'f',0);
    return s;
}

QString RtkInfo::state_short() const
{
    QString s=hold_word();
    if((s=="held")&&says_held)s+=QString(" %1 DDs").arg(held_dd)+(known_unchecked?QString(" · unchecked"):QString());
    if(recent()&&std::isfinite(carried_s()))s+=s.isEmpty()?QString("carried"):QString(" \u00b7 carried");
    return s;
}

QString RtkInfo::state_note() const
{
    if(!recent())return QString();
    QString n;
    const QString w=hold_word();
    if(w=="held")
    {
        if(says_held)n=QString("held on %1 double differences for %2 s").arg(held_dd).arg(std::isfinite(held_s)?QString::number(held_s,'f',0):QString("-"));
        if(known_unchecked)n+=QString(n.isEmpty()?"":"\n")+"held at the known place (--rtk-known): a filter that holds nothing hasn't fixed there yet";
    }
    //(not held: no promise of a hold, which may not come (too few DDs, holds
    //off); kinematic, its advice says it already)
    else if((w=="not held")&&kinematic_advice().isEmpty())
    {
        n="not held: its integers aren't constraints in the filter";
        if(says_held&&(held_dd>0))n+=QString(" (%1 DD%2 held, too few)").arg(held_dd).arg((held_dd==1)?"":"s");
    }
    else if(w=="re-checking")n=QString("a held fix failed its check and was dropped (%1 this run)").arg(dropped);
    const double c=carried_s();
    //(no limit given: carry_max is a setting)
    if(std::isfinite(c))n+=QString(n.isEmpty()?"":"\n")+QString("carried on: the last epoch solved %1 s ago").arg(c,0,'f',0);
    return n;
}
