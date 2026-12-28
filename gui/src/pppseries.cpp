#include "pppseries.h"
#include "geodesy.h"
#include "heights.h"
#include "points.h"
#include "timeshown.h"

#include "../../src/gnss/datums.h"

#include <QFileInfo>
#include <QJsonArray>
#include <QJsonObject>
#include <QTimeZone>

#include <algorithm>
#include <cmath>

namespace pppseries {

namespace {

double median_of(QVector<double> v)
{
    if(v.isEmpty())return qQNaN();
    std::sort(v.begin(),v.end());
    const int n=v.size();
    return (n%2)?v[n/2]:0.5*(v[n/2-1]+v[n/2]);
}

//(a length in the units a surveyor reads it in: mm to a metre, else m)
QString mm_text(double m)
{
    const double a=std::fabs(m);
    if(!std::isfinite(a))return "-";
    if(a<0.01)return QString("%1 mm").arg(a*1e3,0,'f',1);
    if(a<1.0)return QString("%1 mm").arg(a*1e3,0,'f',0);
    return QString("%1 m").arg(a,0,'f',2);
}

//(which way an offset is, in a sentence: "north of", "below")
QString way(int c,double v)
{
    if(c==0)return (v>=0)?"east of":"west of";
    if(c==1)return (v>=0)?"north of":"south of";
    return (v>=0)?"above":"below";
}

//(a few phrases joined: "a, b and c")
QString join_and(const QStringList &l)
{
    if(l.size()<=1)return l.value(0);
    return QStringList(l.mid(0,l.size()-1)).join(", ")+" and "+l.last();
}

//(an MJD as a UTC instant)
QDateTime from_mjd(double mjd)
{
    if(!std::isfinite(mjd))return QDateTime();
    return QDateTime::fromMSecsSinceEpoch((qint64)std::llround((mjd-40587.0)*86400000.0),QTimeZone::utc());
}

//(east, north and up of a position from an origin, m)
void offsets(double lat0,double lon0,double h0,double lat,double lon,double h,double &e,double &n,double &u)
{
    double x=0,y=0,z=0;
    geodesy::lla_to_ecef(lat,lon,h,x,y,z);
    geodesy::ecef_to_enu(x,y,z,lat0,lon0,h0,e,n,u);
}

//(the sigma a weight is made from: a result's are always finite, but one of
//nothing can't weigh a day infinitely)
double usable_sigma(double s)
{
    return (std::isfinite(s)&&(s>1e-4))?s:1e-4;
}

}

double mad_factor(int n)
{
    //(Croux and Rousseeuw 1992: the median absolute deviation's small-sample
    //correction, with 1.4826 for the normal's consistency)
    switch(n)
    {
    case 2:return 1.196;
    case 3:return 1.495;
    case 4:return 1.363;
    case 5:return 1.206;
    case 6:return 1.200;
    case 7:return 1.140;
    case 8:return 1.129;
    case 9:return 1.107;
    default:break;
    }
    return (n>9)?n/(n-0.8):1.0;
}

QStringList missing_parts(const pppjob::Result &r,bool has_bia)
{
    QStringList m;
    for(const QString &d:r.degraded)
    {
        const QString l=d.toLower();
        if(l.contains("antenna"))m<<"the antenna file";
        else if(l.contains("gpt3"))m<<"the troposphere grid (GPT3)";
        else if(l=="no code biases")m<<"the satellites' code biases (BIA)";
        else if(l.contains("signal delays"))m<<"the signal delays (CAS)";
        else m<<d;
    }
    if(r.erp_said&&r.erp.trimmed().isEmpty())m<<"the Earth rotation file (ERP)";
    if(has_bia&&r.bia_said&&r.bia.trimmed().isEmpty())m<<"the satellites' code biases (BIA)";
    m.removeDuplicates();
    return m;
}

bool missing_in_cache(const pppjob::Result &r,const QStringList &missing,const QString &cache)
{
    if(missing.isEmpty())return false;
    auto there=[](const QString &p){const QFileInfo f(p);return !p.isEmpty()&&f.isFile()&&(f.size()>0);};
    //(a run that went without one writes its path empty: where it looked,
    //the cache's own, is where it'll be)
    const QString atx=r.antex.trimmed().isEmpty()?pppjob::cache_antex(cache):r.antex;
    const QString gpt3=r.gpt3.trimmed().isEmpty()?pppjob::cache_gpt3(cache):r.gpt3;
    for(const QString &m:missing)
    {
        if(m=="the antenna file"){if(!there(atx))return false;}
        else if(m=="the troposphere grid (GPT3)"){if(!there(gpt3))return false;}
        else if(m=="the signal delays (CAS)"){if(!pppjob::cached_dcb(cache,pppjob::result_epoch(r).date()))return false;}
        else return false;
    }
    return true;
}

// ---------------------------------------------------------------- combine

Fit combine(const QVector<Sample> &s,double k,int min_days)
{
    Fit f;
    const int n=s.size();
    f.used.fill(true,n);
    f.why.fill(QString(),n);
    if(n==0)return f;
    QVector<Sample> v=s;
    for(Sample &x:v)for(int c=0;c<3;c++)x.s[c]=usable_sigma(x.s[c]);
    //(the weighted mean and scatter (WRMS) of the days in USED; the scatter
    //NaN with fewer than two)
    auto stats=[&](const QVector<bool> &used,double mean[3],double wrms[3],double formal[3],double factor[3],int &m)
    {
        m=0;
        for(int i=0;i<n;i++)if(used[i])m++;
        for(int c=0;c<3;c++)
        {
            double sw=0,swx=0;
            for(int i=0;i<n;i++)if(used[i])
            {
                const double w=1.0/(v[i].s[c]*v[i].s[c]);
                sw+=w;
                swx+=w*v[i].x[c];
            }
            mean[c]=(sw>0)?swx/sw:qQNaN();
            formal[c]=(sw>0)?1.0/std::sqrt(sw):qQNaN();
            double v2=0;
            for(int i=0;i<n;i++)if(used[i])
            {
                const double w=1.0/(v[i].s[c]*v[i].s[c]);
                const double r=v[i].x[c]-mean[c];
                v2+=w*r*r;
            }
            wrms[c]=(m>=2)?std::sqrt(m/(m-1.0)*v2/sw):qQNaN();
            factor[c]=(m>=2)?std::sqrt(v2/(m-1.0)):qQNaN();
        }
    };
    //(a day's worst way from CENTRE against SCALE: the component, and how
    //many times the larger of its own sigma and the scale)
    auto worst=[&](int i,const double centre[3],const double scale[3],int &comp)
    {
        double z=0;
        comp=0;
        for(int c=0;c<3;c++)
        {
            const double sc=std::max(v[i].s[c],std::isfinite(scale[c])?scale[c]:0.0);
            const double t=std::fabs(v[i].x[c]-centre[c])/sc;
            if(t>z){z=t;comp=c;}
        }
        return z;
    };
    if(n>=min_days)
    {
        f.judged=true;
        //1: the median and the robust scatter (1.4826 MAD, small-sample
        //corrected): an outlier doesn't move them
        double centre[3],scale[3];
        for(int c=0;c<3;c++)
        {
            QVector<double> xs,ds;
            for(const Sample &x:v)xs<<x.x[c];
            centre[c]=median_of(xs);
            for(const Sample &x:v)ds<<std::fabs(x.x[c]-centre[c]);
            scale[c]=1.4826*mad_factor(n)*median_of(ds);
        }
        QVector<bool> used(n,true);
        int kept=0;
        for(int i=0;i<n;i++)
        {
            int comp=0;
            used[i]=(worst(i,centre,scale,comp)<=k);
            if(used[i])kept++;
        }
        //(more than half far off isn't a few outliers: the days disagree,
        //and none is dropped)
        if(2*kept<n)used.fill(true);
        //2: the weighted mean and scatter of the days kept judge every day
        //again (a more efficient scale than the MAD's), until it settles;
        //never fewer than half kept
        for(int it=0;it<10;it++)
        {
            double mean[3],wrms[3],formal[3],factor[3];
            int m=0;
            stats(used,mean,wrms,formal,factor,m);
            QVector<bool> again(n,true);
            int k2=0;
            for(int i=0;i<n;i++)
            {
                int comp=0;
                again[i]=(worst(i,mean,wrms,comp)<=k);
                if(again[i])k2++;
            }
            if((2*k2<n)||(again==used))break;
            used=again;
        }
        f.used=used;
    }
    double mean[3],wrms[3],formal[3],factor[3];
    int m=0;
    stats(f.used,mean,wrms,formal,factor,m);
    f.n=m;
    for(int c=0;c<3;c++)
    {
        f.mean[c]=mean[c];
        f.sigma_formal[c]=formal[c];
        f.scatter[c]=wrms[c];
        //(the mean's sigma from the scatter: the formal one times the
        //variance factor, never below the formal one)
        f.sigma[c]=std::isfinite(factor[c])?formal[c]*std::max(1.0,factor[c]):formal[c];
    }
    //(why each dropped day went: its worst way from the rest's mean, against
    //the larger of its own sigma and the rest's day-to-day scatter)
    for(int i=0;i<n;i++)
    {
        if(f.used[i])continue;
        int c=0;
        const double z=worst(i,mean,wrms,c);
        const double d=v[i].x[c]-mean[c];
        const bool own=!(std::isfinite(wrms[c])&&(wrms[c]>v[i].s[c]));
        f.why[i]=QString("%1 %2 the rest's mean: %3 times %4 (%5)")
            .arg(mm_text(d),way(c,d)).arg(z,0,'f',1)
            .arg(own?QString("its own sigma"):QString("their day-to-day scatter"),
                 mm_text(own?v[i].s[c]:wrms[c]));
    }
    return f;
}

// ------------------------------------------------------------------ build

namespace {

//(why a day's result will change, each in a phrase; and whether it will)
void judge(Row &r,bool auto_rerun)
{
    const pppjob::Result &res=r.in.result;
    QStringList why;
    if((r.tier==pppjob::Tier::Nrt)||(r.tier==pppjob::Tier::Rapid))
        why<<pppjob::tier_word(r.tier)+" products; "+pppjob::day_outlook(res.set,r.in.day,r.in.found,r.in.full_out,pppjob::PartlyOut(),r.in.utc_date);
    else if((r.tier==pppjob::Tier::None)&&res.set.trimmed().isEmpty())
        why<<"its products aren't recorded";
    if(!r.missing.isEmpty())why<<"made without "+join_and(r.missing);
    //(the run's own: a near-real-time run's predicted part left out (or
    //used, --allow-predicted): processed again when a run observing all of
    //the data is out)
    why<<res.provisional_notes;
    //(a sigma of the older kind weighs the day more than the days' own
    //weigh them: processed again, it has its own; one from too few blocks
    //(the builds of 8 Dec morning) can be far too small)
    if(pppjob::sigma_from_too_few(res))
        why<<QString("its 1 sigma is from %1 hour block%2, too few to tell").arg(res.sigma_blocks).arg((res.sigma_blocks==1)?"":"s");
    else if(pppjob::sigma_outdated(res))why<<"its 1 sigma is from before 8 Dec 2026 (smaller than its own, so it weighs too much)";
    if(r.in.today)why<<"its day is still being written";
    else if(r.in.file_end.isValid()&&res.last_epoch.isValid())
    {
        //(the file reaches past what the run used: data written since; a
        //near-real-time run's cut is the run's own reason above, so the
        //file's last epoch then is the one it read)
        const QDateTime used=res.data_last_epoch.isValid()?res.data_last_epoch:res.last_epoch;
        const qint64 gap=used.secsTo(r.in.file_end);
        const qint64 allow=std::max<qint64>(300,2LL*std::max(r.in.interval,1));
        if(gap>allow)why<<QString("the file has %1 h more data than was processed").arg(gap/3600.0,0,'f',1);
    }
    r.provisional=!why.isEmpty();
    r.provisional_why=why;
    (void)auto_rerun;
}

void fill(Row &r,const MapDatum &md,bool auto_rerun)
{
    const pppjob::Result &res=r.in.result;
    r.tier=pppjob::set_tier(res.set);
    r.hours=pppjob::hours_used(res.n_epochs,r.in.interval);
    if((r.hours<0)&&res.first_epoch.isValid()&&res.last_epoch.isValid()&&(res.last_epoch>res.first_epoch))
        r.hours=res.first_epoch.secsTo(res.last_epoch)/3600.0;
    if(res.have_systems)
    {
        int n=0;
        for(int x:res.systems)n+=x;
        r.satellites=n;
    }
    r.missing=missing_parts(res,r.in.has_bia);
    judge(r,auto_rerun);
    geodesy::ecef_to_lla(res.xyz[0],res.xyz[1],res.xyz[2],r.lat,r.lon,r.h);
    r.epoch=pppjob::result_epoch(res);
    r.mjd=MapDatum::mjd_of(r.epoch);
    for(int c=0;c<3;c++)r.sigma[c]=res.sigma_enu[c];
    pppjob::weight_sigma(res,r.weight_sigma);
    //(in the default datum, from its ITRF2020 at its epoch, as the map puts it)
    const MapDatum::Display d=md.display();
    r.shown=md.place(MapDatum::Itrf2020,r.lat,r.lon,r.h,r.mjd,d);
    //(its NZGD2000: the map's model's, else the run's own (the same method
    //and LINZ's file, at the same epoch))
    const bool nz_shown=(d==MapDatum::ShowNzgd2000)||(d==MapDatum::ShowNztm2000);
    const MapDatum::Placed nz=nz_shown?r.shown:md.place(MapDatum::Itrf2020,r.lat,r.lon,r.h,r.mjd,MapDatum::ShowNzgd2000);
    if(nz.in_datum)
    {
        r.have_nz=true;
        r.nz_lat=nz.lat;
        r.nz_lon=nz.lon;
        r.nz_h=nz.h;
    }
    else if(res.have_nzgd2000)
    {
        r.have_nz=true;
        r.nz_lat=res.nz_lat;
        r.nz_lon=res.nz_lon;
        r.nz_h=res.nz_h;
        //(shown in NZGD2000 as the run converted it, the map having no
        //model of its own to)
        if(nz_shown)
        {
            double me=0,mn=0;
            offsets(r.lat,r.lon,r.h,res.nz_lat,res.nz_lon,res.nz_h,me,mn,r.shown.du);
            r.shown.de=me;
            r.shown.dn=mn;
            r.shown.lat=res.nz_lat;
            r.shown.lon=res.nz_lon;
            r.shown.h=res.nz_h;
            r.shown.in_datum=true;
            r.shown.moved=true;
            r.shown.note.clear();
            r.shown_from_result=true;
        }
    }
}

}

Series build(const QVector<Input> &in,const MapDatum &md,const Options &o,bool auto_rerun)
{
    Series s;
    s.display=md.display();
    QSet<QDate> seen;
    for(const Input &x:in)
    {
        //(one row a day: two files of one day share its RESULT)
        if(!x.day.isValid()||seen.contains(x.day))continue;
        seen.insert(x.day);
        Row r;
        r.in=x;
        fill(r,md,auto_rerun);
        s.rows.push_back(r);
    }
    std::stable_sort(s.rows.begin(),s.rows.end(),[](const Row &a,const Row &b){return a.in.day>b.in.day;});

    Combined &c=s.combined;
    //(what's left out by choice)
    for(Row &r:s.rows)
    {
        r.use=Row::Use::Used;
        r.use_why.clear();
        if(o.excluded.contains(r.in.day))
        {
            r.use=Row::Use::LeftOut;
            r.use_why="left out by you";
        }
        else if(o.finals_only&&r.provisional)
        {
            r.use=Row::Use::LeftOut;
            r.use_why="left out: not final yet (Final days only)";
        }
    }
    //(where they're compared: NZGD2000 when every day to combine has it,
    //epoch-free, the plate's motion taken out; else ITRF2020 at each one's
    //own epoch)
    int candidates=0;
    bool all_nz=true;
    for(const Row &r:s.rows)
    {
        if(r.use!=Row::Use::Used)continue;
        candidates++;
        if(!r.have_nz)all_nz=false;
    }
    c.epoch_free=(candidates>0)&&all_nz;
    c.frame=c.epoch_free?"NZGD2000":"ITRF2020";
    auto pos=[&](const Row &r,double &la,double &lo,double &hh)
    {
        if(c.epoch_free)
        {
            if(!r.have_nz)return false;
            la=r.nz_lat;
            lo=r.nz_lon;
            hh=r.nz_h;
        }
        else
        {
            la=r.lat;
            lo=r.lon;
            hh=r.h;
        }
        return std::isfinite(la)&&std::isfinite(lo)&&std::isfinite(hh);
    };
    //(the origin: the days' median, so the offsets are small)
    QVector<double> las,los,hs;
    for(const Row &r:s.rows)
    {
        double la=0,lo=0,hh=0;
        if((r.use==Row::Use::Used)&&pos(r,la,lo,hh))
        {
            las<<la;
            los<<lo;
            hs<<hh;
        }
    }
    for(Row &r:s.rows)
        if(r.use==Row::Use::LeftOut)c.left_out++;
    if(las.isEmpty())
    {
        c.ok=false;
        c.note=s.rows.isEmpty()?QString("No processed days yet."):
                                QString("Every day is left out: none to combine.");
        return s;
    }
    const double lat0=median_of(las),lon0=median_of(los),h0=median_of(hs);
    QVector<int> idx;
    QVector<Sample> smp;
    for(int i=0;i<s.rows.size();i++)
    {
        Row &r=s.rows[i];
        double la=0,lo=0,hh=0;
        if(!pos(r,la,lo,hh))
        {
            if(r.use==Row::Use::Used)
            {
                r.use=Row::Use::NotPlaced;
                r.use_why="not compared: no NZGD2000 for it";
                c.not_placed++;
            }
            continue;
        }
        offsets(lat0,lon0,h0,la,lo,hh,r.d[0],r.d[1],r.d[2]);
        if(r.use!=Row::Use::Used)continue;
        idx<<i;
        Sample sm;
        for(int k=0;k<3;k++)
        {
            sm.x[k]=r.d[k];
            sm.s[k]=r.weight_sigma[k];
        }
        smp<<sm;
    }
    const Fit f=combine(smp,o.k,o.min_days);
    for(int j=0;j<idx.size();j++)
    {
        if(f.used[j])continue;
        Row &r=s.rows[idx[j]];
        r.use=Row::Use::Dropped;
        r.use_why="dropped: "+f.why[j];
        c.dropped++;
    }
    c.ok=(f.n>0);
    c.days=f.n;
    c.judged=f.judged;
    for(int k=0;k<3;k++)
    {
        c.sigma[k]=f.sigma[k];
        c.sigma_formal[k]=f.sigma_formal[k];
        c.scatter[k]=f.scatter[k];
    }
    //(the combined position: the origin moved by the mean)
    {
        double x=0,y=0,z=0;
        geodesy::enu_to_ecef(f.mean[0],f.mean[1],f.mean[2],lat0,lon0,h0,x,y,z);
        geodesy::ecef_to_lla(x,y,z,c.lat,c.lon,c.h);
    }
    //(each day's offsets from it)
    for(Row &r:s.rows)
        if(std::isfinite(r.d[0]))for(int k=0;k<3;k++)r.d[k]-=f.mean[k];
    //(the days used: their span, data and mean epoch, each weighted as its
    //horizontal position; how many provisional; the geoid there, from the
    //runs)
    QDateTime t0;
    double sw=0,st=0;
    QVector<double> geoid;
    for(const Row &r:s.rows)
    {
        if(r.use!=Row::Use::Used)continue;
        if(!c.first.isValid()||(r.in.day<c.first))c.first=r.in.day;
        if(!c.last.isValid()||(r.in.day>c.last))c.last=r.in.day;
        if(r.hours>0)c.hours+=r.hours;
        if(r.provisional)c.provisional++;
        if(std::isfinite(r.in.result.geoid_height))geoid<<r.in.result.geoid_height;
        if(!r.epoch.isValid())continue;
        if(!t0.isValid())t0=r.epoch;
        const double se=usable_sigma(r.weight_sigma[0]),sn=usable_sigma(r.weight_sigma[1]);
        const double w=1.0/(se*se+sn*sn);
        sw+=w;
        st+=w*(double)t0.msecsTo(r.epoch);
    }
    if(t0.isValid()&&(sw>0))c.mean_epoch=t0.addMSecs((qint64)std::llround(st/sw)).toUTC();
    c.geoid_n=median_of(geoid);
    //(in the default datum, from the frame at the mean epoch)
    c.shown=md.place(c.epoch_free?MapDatum::Nzgd2000:MapDatum::Itrf2020,c.lat,c.lon,c.h,
                     MapDatum::mjd_of(c.mean_epoch),md.display());
    //(how the plate's motion is dealt with: taken out in NZGD2000, which is
    //fixed to the ground, whatever the default datum; elsewhere it stays in
    //the scatter, said with how much it can be over the days' span)
    const MapDatum::Display d=md.display();
    const bool nz_default=(d==MapDatum::ShowNzgd2000)||(d==MapDatum::ShowNztm2000);
    if(c.epoch_free)
    {
        c.note="The days are compared in NZGD2000, fixed to the ground, each from its ITRF2020 at its epoch by LINZ's "
               "deformation model: the plate's motion (about 40 mm a year here) is taken out, so what's left is the days' "
               "own scatter.";
        if(!nz_default)
            c.note+=QString(" The combined position is then shown in the default datum, %1, from that NZGD2000 at the "
                            "days' mean epoch, as the map converts a point.").arg(md.display_name(d));
    }
    else
    {
        const int span=(c.first.isValid()&&c.last.isValid())?(int)c.first.daysTo(c.last):0;
        c.note=QString("Not every day has an NZGD2000 position (outside LINZ's deformation model, or no model), so the days "
                       "are compared in ITRF2020 at each one's own epoch, which moves with the plate: its motion over the "
                       "days (%1 day%2 apart: %3 to %4 mm at a plate's usual 20 to 70 mm a year) stays in the scatter, not "
                       "taken out, and the combined position is at the days' mean epoch, from which the default datum, "
                       "%5, is converted as the map converts a point.")
                    .arg(span).arg(span==1?"":"s").arg(span*0.02/365.25*1e3,0,'f',1).arg(span*0.07/365.25*1e3,0,'f',1)
                    .arg(md.display_name(d));
    }
    return s;
}

// ------------------------------------------------------------- the point

EpochKind epoch_kind(MapDatum::Display d)
{
    const gnss::DatumView *v=MapDatum::view_of(d);
    if(!v)return EpochKind::Fixed;
    if(v->epoch=="own")return EpochKind::Own;
    if(v->epoch=="today")return EpochKind::Today;
    return EpochKind::Fixed;
}

bool combined_point(const Series &s,const MapDatum &md,SurveyPoint &p,QString &why)
{
    const Combined &c=s.combined;
    if(!c.ok)
    {
        why=c.note.isEmpty()?QString("No days to combine."):c.note;
        return false;
    }
    p=SurveyPoint();
    const MapDatum::Display d=s.display;
    const MapDatum::Frame from=c.epoch_free?MapDatum::Nzgd2000:MapDatum::Itrf2020;
    //(the datum it's kept in, its coordinates there and the epoch they're
    //at; and why not the default's, when it can't be)
    const Kept k=kept_in(md,d,from,c.frame,c.lat,c.lon,c.h,c.mean_epoch,c.shown);
    const QString datum=k.datum,kept_note=k.note;
    const double lat=k.lat,lon=k.lon,h=k.h;
    const QDateTime epoch=k.epoch;
    //(its days UTC's, said: "PPP 5 days to 6 Dec 2026 UTC"; until 9 Dec 2026
    //afternoon without "UTC")
    p.name=QString("PPP %1 day%2 to %3").arg(c.days).arg(c.days==1?"":"s").arg(pppjob::day_short(c.last));
    p.mode=7;
    p.datum=datum;
    p.lat=lat;
    p.lon=lon;
    p.h=h;
    //(above sea level in NZGD2000: NZVD2016, its height less NZGeoid2016's
    //N there, as the runs had it)
    p.h_msl=((datum=="NZGD2000")&&std::isfinite(c.geoid_n)&&std::isfinite(h))?h-c.geoid_n:qQNaN();
    p.height_system=std::isfinite(p.h_msl)?QString("nzvd2016"):QString();
    p.epoch=epoch.isValid()?epoch.toUTC().toString(Qt::ISODate):QString();
    p.utc=p.epoch.isEmpty()?QDateTime::currentDateTimeUtc().toString(Qt::ISODate):p.epoch;
    p.n=c.days;
    p.seen=c.days+c.dropped+c.left_out+c.not_placed;
    p.seconds=(c.first.isValid()&&c.last.isValid())?86400.0*(c.first.daysTo(c.last)+1):0.0;
    p.sd_e=c.scatter[0];
    p.sd_n=c.scatter[1];
    p.sd_u=c.scatter[2];
    p.sigma_h=std::hypot(c.sigma[0],c.sigma[1]);
    p.sigma_v=c.sigma[2];
    //(what it's made of: the days, their sets and tiers, those dropped, the
    //scatter and the sigmas, the frame they were compared in)
    QJsonObject pi;
    pi["combined"]=true;
    pi["days"]=c.days;
    pi["from"]=c.first.toString(Qt::ISODate);
    pi["to"]=c.last.toString(Qt::ISODate);
    pi["hours"]=std::round(c.hours*10)/10;
    pi["mean_epoch"]=c.mean_epoch.toUTC().toString(Qt::ISODate);
    pi["compared_in"]=c.frame;
    QStringList sets;
    bool all_final=true;
    int fixed=0;
    QString frame;
    QJsonArray dropped;
    for(const Row &r:s.rows)
    {
        if(r.use==Row::Use::Dropped)dropped.append(r.in.day.toString(Qt::ISODate));
        if(r.use!=Row::Use::Used)continue;
        if(!r.in.result.set.isEmpty()&&!sets.contains(r.in.result.set))sets<<r.in.result.set;
        if(r.tier!=pppjob::Tier::Final)all_final=false;
        if(r.in.result.ar_state=="fixed")fixed++;
        if(frame.isEmpty())frame=r.in.result.frame;
    }
    if(!sets.isEmpty())pi["set"]=sets.join(",");
    pi["tier"]=all_final?QString("final"):QString("provisional");
    if(c.provisional>0)pi["provisional"]=c.provisional;
    pi["ar_fixed"]=fixed;
    if(!frame.isEmpty())pi["frame"]=frame;
    if(!dropped.isEmpty())pi["dropped"]=dropped;
    auto mm3=[](const double v[3])
    {
        QJsonArray a;
        for(int k=0;k<3;k++)a.append(std::isfinite(v[k])?QJsonValue(std::round(v[k]*1e4)/10.0):QJsonValue());
        return a;
    };
    pi["scatter_mm"]=mm3(c.scatter);
    pi["sigma_mm"]=mm3(c.sigma);
    pi["sigma_formal_mm"]=mm3(c.sigma_formal);
    p.ppp=pi;
    //(UTC's days, said, as the tab's: "2 Dec 2026 to 6 Dec 2026 UTC")
    const QString span=(c.first==c.last)?pppjob::day_short(c.first)
        :QString("%1 to %2 UTC").arg(c.first.toString("d MMM yyyy"),c.last.toString("d MMM yyyy"));
    QString note=QString("PPP, the weighted mean of %1 day%2 (%3)").arg(c.days).arg(c.days==1?"":"s").arg(span);
    if(c.dropped>0)note+=QString(", %1 dropped as far off").arg(c.dropped);
    if(c.provisional>0)note+=QString(", %1 not final yet").arg(c.provisional);
    note+=QString("; compared in %1").arg(c.frame);
    if(std::isfinite(c.scatter[0]))
        note+=QString("; day-to-day scatter E %1, N %2, U %3 mm").arg(c.scatter[0]*1e3,0,'f',1)
              .arg(c.scatter[1]*1e3,0,'f',1).arg(c.scatter[2]*1e3,0,'f',1);
    if(std::isfinite(p.h_msl))note+="; heights above sea level NZVD2016";
    if(!kept_note.isEmpty())note+="; "+kept_note;
    p.note=note;
    why.clear();
    return true;
}

Kept kept_in(const MapDatum &md,MapDatum::Display d,MapDatum::Frame from,const QString &from_name,
             double lat,double lon,double h,const QDateTime &epoch,const MapDatum::Placed &shown)
{
    Kept k;
    auto as_frame=[&](const QString &note)
    {
        k.datum=from_name;
        k.lat=lat;
        k.lon=lon;
        k.h=h;
        k.epoch=epoch;
        k.note=note;
    };
    auto as_shown=[&](const QString &datum,const MapDatum::Placed &p)
    {
        k.datum=datum;
        k.lat=p.lat;
        k.lon=p.lon;
        k.h=p.h;
        k.epoch=epoch;
    };
    if((d==MapDatum::ShowNzgd2000)||(d==MapDatum::ShowNztm2000))
    {
        //(NZTM2000 is NZGD2000's grid: the point keeps NZGD2000)
        if(shown.in_datum)as_shown("NZGD2000",shown);
        else as_frame("not in NZGD2000: "+shown.note);
    }
    else if(epoch_kind(d)==EpochKind::Own)
    {
        //(ITRF2020 at its own epoch)
        if(shown.in_datum)as_shown("ITRF2020",shown);
        else as_frame("not in ITRF2020 at the mean epoch: "+shown.note);
    }
    else
    {
        //(as at today, today's noon (the map's "today"), or a plate's fixed
        //frame. Points keep ITRF2020 and WGS84, UTM being WGS84 now's grid;
        //any other (ITRF2014 and older, a plate's frame) is kept as ITRF2020
        //as at today, which the map shows in it again as it does any)
        const bool utm=MapDatum::grid_display(d)&&(d!=MapDatum::ShowNztm2000);
        const bool wgs=(d==MapDatum::ShowWgs84Today)||utm;
        const bool itself=(d==MapDatum::ShowItrf2020Today)||wgs;
        const MapDatum::Placed t=itself?shown:md.place(from,lat,lon,h,MapDatum::mjd_of(epoch),MapDatum::ShowItrf2020Today);
        if(t.in_datum)
        {
            as_shown(wgs?"WGS84":"ITRF2020",t);
            k.epoch=from_mjd(md.today());
            if(!itself)
                k.note=QString("kept in ITRF2020 as at today: survey points don't keep %1, and the map shows it in it")
                       .arg(md.display_name(d));
        }
        else as_frame("not moved to today: "+t.note);
    }
    return k;
}

Row day_row(const pppjob::Result &r,const MapDatum &md)
{
    Row row;
    row.in.result=r;
    row.in.day=r.date;
    fill(row,md,false);
    return row;
}

DayText day_text(const Row &row,const MapDatum &md)
{
    DayText t;
    const pppjob::Result &res=row.in.result;
    const MapDatum::Display d=md.display();
    const MapDatum::Placed &p=row.shown;
    const gnss::DatumView *v=MapDatum::view_of(d);
    const gnss::DatumDef *dd=v?gnss::datum_find(v->datum):nullptr;
    const QString ellipsoid=(dd&&!dd->ellipsoid.empty())?QString::fromStdString(dd->ellipsoid):QString("GRS80");
    //(the heading: the default datum, UTM's with its zone; when the result
    //can't be put there, said under the table)
    QString zone;
    double east=0,north=0;
    t.grid=p.in_datum&&MapDatum::grid_xy(d,p.lat,p.lon,east,north,&zone);
    if(!p.in_datum)
    {
        t.heading=md.display_name(d)+": not available";
        t.note=QString("Not shown in %1 (the default datum, Settings, Map): %2.").arg(md.display_name(d),md.how(p,row.mjd,d));
        t.lat=t.lon=t.height="-";
    }
    else
    {
        t.heading=md.display_name(d);
        if(!zone.isEmpty()&&(d!=MapDatum::ShowNztm2000))
            t.heading=QString("WGS84 now (as ITRF2020 at %1), UTM zone %2").arg(MapDatum::mjd_text(md.today(),false),zone);
        if(t.grid)
        {
            t.lat=QString("N %1 m").arg(north,0,'f',3);
            t.lon=QString("E %1 m").arg(east,0,'f',3);
        }
        else
        {
            t.lat=QString::fromUtf8("%1°").arg(p.lat,0,'f',9);
            t.lon=QString::fromUtf8("%1°").arg(p.lon,0,'f',9);
        }
        t.height=std::isfinite(p.h)?QString("%1 m").arg(p.h,0,'f',4):QString("-");
        t.height_tip=QString("above the %1 ellipsoid, in %2").arg(ellipsoid,md.display_name(d));
    }
    t.heading_tip=row.shown_from_result
        ?QString("the default datum (Settings, Map): NZGD2000 as gnss_ppp converted it (LINZ's deformation model%1), "
                 "the map having no model loaded to convert it with")
             .arg(res.model_version.isEmpty()?QString():" "+res.model_version)
        :QString("the default datum (Settings, Map), as the map, the Points tab and the status bar show positions: %1")
             .arg(md.how(p,row.mjd,d));
    //(above sea level in the GUI's one system (heights.h): NZVD2016 from
    //the NZGD2000 height where NZGeoid2016 covers, else EGM96's; the run's
    //NZVD2016 when the GUI's geoid isn't loaded)
    heights::Height hs;
    if(row.have_nz&&std::isfinite(row.nz_h))hs=heights::sea_level_at(row.nz_lat,row.nz_lon,row.nz_h);
    if((hs.system!=heights::Nzvd2016)&&std::isfinite(res.nzvd2016))
    {
        hs.value=res.nzvd2016;
        hs.system=heights::Nzvd2016;
        hs.note=std::isfinite(res.geoid_height)
            ?QString("NZVD2016, the run's: its NZGD2000 height less NZGeoid2016's %1 m there").arg(res.geoid_height,0,'f',4)
            :QString("NZVD2016, the run's");
    }
    if(!hs.ok()&&std::isfinite(row.h))
    {
        //(outside New Zealand: EGM96's at the place, from the ITRF2020
        //height, which WGS84's is within a few cm)
        hs.value=row.h-heights::egm96_n(row.lat,row.lon);
        hs.system=heights::Egm96;
        hs.note="EGM96: its ellipsoidal height less EGM96's geoid there (outside NZGeoid2016's grid, or no NZGD2000 for it)";
    }
    if(hs.ok())
    {
        t.msl_value=hs.value;
        t.msl_system=heights::name(hs.system);
        t.msl=QString("%1 m (%2)").arg(hs.value,0,'f',4).arg(t.msl_system);
        t.msl_tip=hs.note+". Heights above sea level are in one system everywhere in the GUI (NZVD2016 where "
                  "NZGeoid2016 covers, else EGM96), whatever the default datum";
    }
    else t.msl="-";
    return t;
}

RefOffset compare_reference(const Row &row,const SurveyPoint &ref,const MapDatum &md)
{
    RefOffset o;
    const MapDatum::Display d=md.comparison();
    //(the result from its ITRF2020 at its epoch; the reference from its own
    //datum and epoch: both where the map compares)
    MapDatum::Placed a=md.place(MapDatum::Itrf2020,row.lat,row.lon,row.h,row.mjd,d);
    if(!a.in_datum&&row.have_nz&&((d==MapDatum::ShowNzgd2000)||(d==MapDatum::ShowNztm2000)))
    {
        //(the run's own NZGD2000, the map having no model)
        a.lat=row.nz_lat;
        a.lon=row.nz_lon;
        a.h=row.nz_h;
        a.in_datum=true;
        a.moved=true;
        a.note.clear();
    }
    const MapDatum::Placed b=md.place(ref,d);
    if(!a.in_datum||!b.in_datum||!std::isfinite(a.lat)||!std::isfinite(b.lat))return o;
    double e=0,n=0,u=0;
    const bool both_h=std::isfinite(a.h)&&std::isfinite(b.h);
    offsets(b.lat,b.lon,both_h?b.h:0.0,a.lat,a.lon,both_h?a.h:0.0,e,n,u);
    o.ok=true;
    o.east=e;
    o.north=n;
    o.up=both_h?u:qQNaN();
    o.datum=md.display_name(d);
    o.tip=QString("Compared in %1: one frame at one epoch, as the map and the Points tab compare (Settings, Map).\n"
                  "The result: %2.\nThe reference: %3.")
              .arg(o.datum,md.how(a,row.mjd,d),md.how(b,MapDatum::epoch_of(ref),d));
    return o;
}

// ------------------------------------------------------------ re-running

QString held(const RerunRules &r)
{
    if(!r.auto_upgrade)return "Process again automatically is off (Settings, PPP)";
    if(!r.auto_set)return "the product set isn't Auto (Settings, PPP): its products are your choice";
    if(r.busy)return "a run or a look for products is going";
    if(r.now_ms<r.hold_until_ms)
        return "held after Stop until "+TimeShown::when(QDateTime::fromMSecsSinceEpoch(r.hold_until_ms,QTimeZone::utc()));
    return QString();
}

Rerun pick_rerun(const QVector<RerunDay> &days,const RerunRules &r)
{
    Rerun out;
    if(!held(r).isEmpty())return out;
    auto newer=[&](int i,int j)
    {
        return (j<0)||(days[i].day.isValid()&&days[j].day.isValid()&&(days[i].day>days[j].day));
    };
    //1: a better tier out: the best tier found, then the newest day
    int best=-1;
    pppjob::Tier best_tier=pppjob::Tier::None;
    for(int i=0;i<days.size();i++)
    {
        const RerunDay &d=days[i];
        if(!d.processed||d.deleted_hold||(d.found==pppjob::Tier::None))continue;
        if(!pppjob::tier_is_better(d.found,d.tier))continue;
        if(d.upgrade_failures>=r.max_tries)continue;
        if((best<0)||pppjob::tier_is_better(d.found,best_tier)||((d.found==best_tier)&&newer(i,best)))
        {
            best=i;
            best_tier=d.found;
        }
    }
    if(best>=0)
    {
        out.index=best;
        out.why=Why::Upgrade;
        out.tier=best_tier;
        return out;
    }
    //2: a near-real-time day whose fully observed run is out
    for(int i=0;i<days.size();i++)
    {
        const RerunDay &d=days[i];
        if(!d.processed||d.deleted_hold||!d.full_mark||(d.tier!=pppjob::Tier::Nrt)||d.fully_observed)continue;
        if(d.full_failures>=r.max_tries)continue;
        if(newer(i,best))best=i;
    }
    if(best>=0)
    {
        out.index=best;
        out.why=Why::FullyObserved;
        out.tier=pppjob::Tier::Nrt;
        return out;
    }
    //3 and 4: what a day was made without, to be had now: from the cache
    //(any tier), else by downloading it (a final day's: a lesser one goes
    //again with its better tier); a try each hour at most, max_tries a
    //session; never a day still being written
    auto due=[&](const RerunDay &d)
    {
        if(!d.processed||d.deleted_hold||d.today||d.missing.isEmpty()||(d.repair_tries>=r.max_tries))return false;
        return (d.last_repair_ms<=0)||(r.now_ms-d.last_repair_ms>=r.repair_every_ms);
    };
    for(int i=0;i<days.size();i++)
        if(due(days[i])&&days[i].missing_in_cache&&newer(i,best))best=i;
    if(best>=0)
    {
        out.index=best;
        out.why=Why::RepairFromCache;
        return out;
    }
    if(!r.cache_only)
    {
        for(int i=0;i<days.size();i++)
            if(due(days[i])&&(days[i].tier==pppjob::Tier::Final)&&newer(i,best))best=i;
        if(best>=0)
        {
            out.index=best;
            out.why=Why::Repair;
            return out;
        }
    }
    //5: a day whose 1 sigma is from before its own (8 Dec 2026): processed
    //again for it, one an hour of all such days (they may be every day
    //processed before: never back to back on the user's PC), the newest
    //first, never a day being written, max_tries a session each; with the
    //cache only too, its products being its own. Not a final one: a day
    //that's final is left alone (the user, 29 Dec 2026)
    if((r.last_sigma_ms<=0)||(r.now_ms-r.last_sigma_ms>=r.sigma_every_ms))
        for(int i=0;i<days.size();i++)
        {
            const RerunDay &d=days[i];
            if(!d.processed||d.deleted_hold||d.today||!d.old_sigma||(d.tier==pppjob::Tier::Final)||(d.sigma_tries>=r.max_tries))continue;
            if(newer(i,best))best=i;
        }
    if(best>=0)
    {
        out.index=best;
        out.why=Why::NewSigma;
    }
    return out;
}

QString why_text(Why w,pppjob::Tier tier)
{
    switch(w)
    {
    case Why::Upgrade:return pppjob::tier_word(tier)+" now out";
    case Why::FullyObserved:return "the preliminary run observing all of its data is out";
    case Why::RepairFromCache:return "what it was made without is in the cache now";
    case Why::Repair:return "it was made without something the run should have had: fetching it again";
    case Why::NewSigma:return "its 1 sigma is of an older kind: for the one gnss_ppp gives now";
    case Why::None:break;
    }
    return QString();
}

}
