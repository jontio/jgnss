#ifndef GNSS_THREAD_POOL_H
#define GNSS_THREAD_POOL_H

#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace gnss {

//runs f(0)..f(count-1) in parallel and waits for them all. the calling thread
//helps out
class ParallelFor
{
public:
    //(low: its threads below the others' priority: the live searches', so
    //the tracking, which must keep up with the samples, comes first when the
    //CPU's short, as on a slow laptop. The calling thread is as it is)
    explicit ParallelFor(int threads,bool low=false);
    ~ParallelFor();
    void run(int count,const std::function<void(int)> &f);
    int threads() const {return (int)workers.size()+1;}

private:
    std::vector<std::thread> workers;
    std::mutex mutex;
    std::condition_variable cv_work;
    std::condition_variable cv_done;
    const std::function<void(int)> *job=nullptr;
    int job_count=0;
    int next_index=0;
    int done_count=0;
    long long generation=0;
    bool quit=false;
    void worker();
    void do_work(std::unique_lock<std::mutex> &lock);
};

//a queue of jobs done one at a time on background threads (for searches)
class BackgroundQueue
{
public:
    explicit BackgroundQueue(int threads=1,bool low=false);
    ~BackgroundQueue();
    void post(std::function<void()> job);
    size_t pending();
    //drops the jobs not started, takes no more, and waits for those running
    //to end: before what they use goes (the destructor only joins its
    //threads, so a job running then could outlive what it writes to)
    void drain();

private:
    std::vector<std::thread> workers;
    std::mutex mutex;
    std::condition_variable cv;
    std::condition_variable cv_idle;//(running down to 0)
    std::deque<std::function<void()>> jobs;
    int running=0;
    bool quit=false;
    bool closed=false;//(drain: no more jobs)
};

}

#endif
