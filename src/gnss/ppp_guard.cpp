#include "ppp_guard.h"
#include "gps_time.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <utility>

namespace gnss {

//(a run stamp's start, YYYYDDDhhmm, as GPS seconds; false when it isn't one)
static bool stamp_seconds(const std::string &stamp,double &t)
{
    if(stamp.size()!=11)return false;
    int year=0,doy=0,hh=0,mm=0;
    if(std::sscanf(stamp.c_str(),"%4d%3d%2d%2d",&year,&doy,&hh,&mm)!=4)return false;
    if((year<1980)||(doy<1)||(doy>366)||(hh>23)||(mm>59))return false;
    int week=0;
    double sow=0;
    gps_time_from_calendar(year,1,1,0,0,0.0,week,sow);
    t=(double)week*604800.0+sow+(double)(doy-1)*86400.0+(double)hh*3600.0+(double)mm*60.0;
    return true;
}

bool ppp_products_observed_until(ProductSet set,const std::string &sp3_path,const std::string &clk_path,
                                 double &gps_seconds)
{
    if((set!=ProductSet::WumUltra)&&(set!=ProductSet::IgsUltraRapid))return false;
    double t_sp3=0,t_clk=0;
    const bool a=stamp_seconds(product_run_stamp(sp3_path),t_sp3);
    const bool b=stamp_seconds(product_run_stamp(clk_path),t_clk);
    if(!a&&!b)return false;
    const double start=(a&&b)?std::min(t_sp3,t_clk):(a?t_sp3:t_clk);
    gps_seconds=start+ppp_nrt_observed_hours*3600.0;
    return true;
}

PppCut ppp_cut_after(std::vector<PppEpoch> &epochs,double until,bool remove)
{
    PppCut c;
    if(epochs.empty())return c;
    auto t_of=[](const PppEpoch &e){return (double)e.week*604800.0+e.tow;};
    c.data_first=t_of(epochs.front());
    c.data_last=t_of(epochs.back());
    double kept_last=c.data_first,first_out=0;
    for(const PppEpoch &e:epochs)
    {
        const double t=t_of(e);
        if(t<=until)
        {
            c.kept++;
            kept_last=t;
        }
        else
        {
            if(c.left_out==0)first_out=t;
            c.left_out++;
        }
    }
    if(c.kept>0)c.hours_kept=(kept_last-c.data_first)/3600.0;
    //(from the observed end when the data runs on past it (an epoch within
    //5 minutes of it), else from the first epoch left out)
    if(c.left_out>0)
    {
        const double start=((c.kept>0)&&(first_out-until<=300.0))?until:first_out;
        c.hours_left_out=(c.data_last-start)/3600.0;
    }
    c.more_than_half=(c.left_out>c.kept);
    if(remove&&(c.left_out>0))
    {
        std::vector<PppEpoch> keep;
        keep.reserve((size_t)c.kept);
        bool restart_pending=false;
        for(PppEpoch &e:epochs)
        {
            if(t_of(e)>until)
            {
                if(e.restart)restart_pending=true;
                continue;
            }
            if(restart_pending){e.restart=true;restart_pending=false;}
            keep.push_back(std::move(e));
        }
        epochs.swap(keep);
    }
    return c;
}

PppNrtWindow ppp_nrt_window(std::vector<PppEpoch> &epochs,double observed_until,double window_h,bool remove)
{
    PppNrtWindow w;
    w.window_h=window_h;
    if(epochs.empty())return w;
    auto t_of=[](const PppEpoch &e){return (double)e.week*604800.0+e.tow;};
    const double last=t_of(epochs.back());
    w.until=(window_h<0)?std::max(last,observed_until):observed_until+window_h*3600.0;
    //(the observed and predicted parts of what the window keeps, before
    //the cut takes the rest out)
    const double first=t_of(epochs.front());
    double obs_last=0,pred_first=0,pred_last=0;
    bool any_obs=false,any_pred=false;
    for(const PppEpoch &e:epochs)
    {
        const double t=t_of(e);
        if(t>w.until)break;
        if(t<=observed_until){obs_last=t;any_obs=true;}
        else
        {
            if(!any_pred)pred_first=t;
            pred_last=t;
            any_pred=true;
        }
    }
    if(any_obs)w.hours_observed=(obs_last-first)/3600.0;
    if(any_pred)
    {
        //(from the observed end when the data runs on through it (an epoch
        //within 5 minutes of it), else from the first epoch past it: as
        //ppp_cut_after counts the hours left out)
        const double start=(any_obs&&(pred_first-observed_until<=300.0))?observed_until:pred_first;
        w.hours_predicted=(pred_last-start)/3600.0;
        w.past_end_h=(pred_last-observed_until)/3600.0;
    }
    w.all_predicted=any_pred&&!any_obs;
    w.cut=ppp_cut_after(epochs,w.until,remove);
    if(w.hours_predicted>0)
    {
        w.predicted_share=(w.cut.hours_kept>0)?std::min(1.0,w.hours_predicted/w.cut.hours_kept):1.0;
        w.less_sure=(w.predicted_share>ppp_predicted_share_less_sure+1e-9);
    }
    return w;
}

int ppp_break_arcs_at(std::vector<PppEpoch> &epochs,double t_break,double min_arc_seconds)
{
    auto t_of=[](const PppEpoch &e){return (double)e.week*604800.0+e.tow;};
    int next_id=0;
    std::map<int,char> before;
    for(const PppEpoch &e:epochs)
        for(const PppObs &o:e.obs)
        {
            next_id=std::max(next_id,o.arc+1);
            if((o.arc>=0)&&(t_of(e)<=t_break))before[o.arc]=1;
        }
    std::map<int,int> renumber;
    int broken=0;
    for(PppEpoch &e:epochs)
    {
        if(t_of(e)<=t_break)continue;
        for(PppObs &o:e.obs)
        {
            if((o.arc<0)||!before.count(o.arc))continue;
            auto it=renumber.find(o.arc);
            if(it==renumber.end())
            {
                it=renumber.emplace(o.arc,next_id++).first;
                broken++;
            }
            o.arc=it->second;
        }
    }
    if(broken==0)return 0;
    //(the pieces under min_arc_seconds go, their restarts kept as
    //ppp_read_day keeps them)
    std::map<int,double> first_t,last_t;
    for(const PppEpoch &e:epochs)
        for(const PppObs &o:e.obs)
        {
            if(o.arc<0)continue;
            const double t=t_of(e);
            if(!first_t.count(o.arc))first_t[o.arc]=t;
            last_t[o.arc]=t;
        }
    bool restart_pending=false;
    for(PppEpoch &e:epochs)
    {
        std::vector<PppObs> keep;
        keep.reserve(e.obs.size());
        for(PppObs &o:e.obs)
            if((o.arc<0)||(last_t[o.arc]-first_t[o.arc]>=min_arc_seconds))keep.push_back(std::move(o));
        e.obs.swap(keep);
        if(e.restart&&e.obs.empty())restart_pending=true;
        else if(restart_pending&&!e.obs.empty()){e.restart=true;restart_pending=false;}
    }
    epochs.erase(std::remove_if(epochs.begin(),epochs.end(),[](const PppEpoch &e){return e.obs.empty();}),epochs.end());
    return broken;
}

bool ppp_window_enough(const PppNrtWindow &w,bool &data_short,double &newer_run_from)
{
    data_short=false;
    newer_run_from=0;
    //(a hundredth of a second's slack: 30 minutes of 30 s epochs is 0.5 h)
    const double need=ppp_min_hours-1e-6;
    if((w.cut.kept>0)&&(w.cut.hours_kept>=need))return true;
    if((w.cut.data_last-w.cut.data_first)/3600.0<need)
    {
        data_short=true;
        return false;
    }
    newer_run_from=std::ceil((w.cut.data_last-ppp_nrt_observed_hours*3600.0)/3600.0-1e-9)*3600.0;
    return false;
}

bool ppp_has_gps(const std::vector<PppEpoch> &epochs)
{
    for(const PppEpoch &e:epochs)
        for(const PppObs &o:e.obs)
            if((o.sat.system==System::GPS)&&!o.sat.qzss())return true;
    return false;
}

bool ppp_solution_sane(const double xyz[3],const double sigma[3],const double ref[3],double bound,
                       const char *ref_name,std::string &why)
{
    char b[320];
    for(int i=0;i<3;i++)
        if(!std::isfinite(xyz[i]))
        {
            why="the solution diverged: its position isn't a number";
            return false;
        }
    for(int i=0;i<3;i++)
        if(!std::isfinite(sigma[i])||!(sigma[i]<=bound))
        {
            std::snprintf(b,sizeof b,"the solution diverged: its 1-sigma (x %.3g, y %.3g, z %.3g m) is "
                          "over %.0f m, so the adjustment didn't determine the position",
                          sigma[0],sigma[1],sigma[2],bound);
            why=b;
            return false;
        }
    const double d[3]={xyz[0]-ref[0],xyz[1]-ref[1],xyz[2]-ref[2]};
    const double dist=std::sqrt(d[0]*d[0]+d[1]*d[1]+d[2]*d[2]);
    if(!std::isfinite(dist)||!(dist<=bound))
    {
        std::snprintf(b,sizeof b,"the solution diverged: it is %.3g m from %s, more than the %.0f m a converged "
                      "PPP solution can be",dist,ref_name,bound);
        why=b;
        return false;
    }
    return true;
}

}
