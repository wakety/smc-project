#ifndef TIMER_H
#define TIMER_H

#include <thread>
#include <chrono>
#include <atomic>
#include <functional>
#include <iostream>

// 定时器类：按指定毫秒间隔，在独立线程中周期调用回调函数
// 每次触发时 detach 一个线程执行任务，因此任务可以超过间隔时间而不会堆积
class Timer
{
public:
    // interval_ms: 回调间隔（毫秒）
    // task: 要周期执行的回调函数（std::function<void()> 类型）
    Timer(int interval_ms, std::function<void()> task);
    ~Timer();                                  // 析构时自动停止定时器

    void start();                              // 启动定时器，创建内部线程开始周期调度
    void stop();                               // 停止定时器，等待线程退出

private:
    void run();                                // 内部线程函数：循环 sleep + 执行任务

    int interval;                              // 定时触发间隔（毫秒）
    std::function<void()> task;                // 周期执行的回调函数
    std::atomic<bool> running;                 // 线程安全运行标志：true→运行，false→停止
    std::thread worker;                        // 工作线程
};

#endif // TIMER_H
