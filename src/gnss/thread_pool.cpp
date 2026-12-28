#include "thread_pool.h"

#include <algorithm>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#elif defined(__linux__)
#include <cerrno>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif

namespace gnss {

//(the calling thread below the others: Linux, 5 nicer, which still gets its
//share; Windows, below normal, which runs when the normal ones leave room)
static void lower_this_thread()
{
#ifdef _WIN32
    SetThreadPriority(GetCurrentThread(),THREAD_PRIORITY_BELOW_NORMAL);
#elif defined(__linux__)
    const id_t tid=(id_t)syscall(SYS_gettid);
    errno=0;
    const int p=getpriority(PRIO_PROCESS,tid);
    if(errno==0)setpriority(PRIO_PROCESS,tid,std::min(19,p+5));
#endif
}

ParallelFor::ParallelFor(int threads,bool low)
{
    for(int i=1;i<threads;i++)workers.emplace_back([this,low]
    {
        if(low)lower_this_thread();
        worker();
    });
}

ParallelFor::~ParallelFor()
{
    {
        std::lock_guard<std::mutex> lock(mutex);
        quit=true;
    }
    cv_work.notify_all();
    for(auto &t:workers)t.join();
}

void ParallelFor::do_work(std::unique_lock<std::mutex> &lock)
{
    while(job&&(next_index<job_count))
    {
        int i=next_index++;
        const std::function<void(int)> *f=job;
        lock.unlock();
        (*f)(i);
        lock.lock();
        done_count++;
        if(done_count==job_count)cv_done.notify_all();
    }
}

void ParallelFor::worker()
{
    std::unique_lock<std::mutex> lock(mutex);
    long long seen=0;
    while(true)
    {
        cv_work.wait(lock,[&]{return quit||(generation!=seen);});
        if(quit)return;
        seen=generation;
        do_work(lock);
    }
}

void ParallelFor::run(int count,const std::function<void(int)> &f)
{
    if(count<=0)return;
    if(workers.empty()||(count==1))
    {
        for(int i=0;i<count;i++)f(i);
        return;
    }
    std::unique_lock<std::mutex> lock(mutex);
    job=&f;
    job_count=count;
    next_index=0;
    done_count=0;
    generation++;
    cv_work.notify_all();
    do_work(lock);
    cv_done.wait(lock,[&]{return done_count==job_count;});
    job=nullptr;
}

BackgroundQueue::BackgroundQueue(int threads,bool low)
{
    for(int i=0;i<threads;i++)workers.emplace_back([this,low]
    {
        if(low)lower_this_thread();
        std::unique_lock<std::mutex> lock(mutex);
        while(true)
        {
            cv.wait(lock,[&]{return quit||!jobs.empty();});
            if(quit)return;
            std::function<void()> job=std::move(jobs.front());
            jobs.pop_front();
            running++;
            lock.unlock();
            job();
            //(the job's captures go before it counts as done: drain()'s
            //caller may free what they hold references to)
            job=nullptr;
            lock.lock();
            running--;
            if(running==0)cv_idle.notify_all();
        }
    });
}

BackgroundQueue::~BackgroundQueue()
{
    {
        std::lock_guard<std::mutex> lock(mutex);
        quit=true;
        jobs.clear();
    }
    cv.notify_all();
    for(auto &t:workers)t.join();
}

void BackgroundQueue::post(std::function<void()> job)
{
    {
        std::lock_guard<std::mutex> lock(mutex);
        if(closed)return;
        jobs.push_back(std::move(job));
    }
    cv.notify_one();
}

void BackgroundQueue::drain()
{
    std::deque<std::function<void()>> dropped;
    std::unique_lock<std::mutex> lock(mutex);
    closed=true;
    dropped.swap(jobs);
    cv_idle.wait(lock,[&]{return running==0;});
}

size_t BackgroundQueue::pending()
{
    std::lock_guard<std::mutex> lock(mutex);
    return jobs.size()+running;
}

}
