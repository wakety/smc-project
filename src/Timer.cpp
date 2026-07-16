#include "Timer.h"

// 构造函数：保存间隔时间和回调函数，初始化 running 为 false
Timer::Timer(int interval_ms, std::function<void()> task)
    : interval(interval_ms), task(task), running(false) {}

// 析构函数：确保定时器停止，防止线程泄漏
Timer::~Timer()
{
    stop();
}

// 启动定时器：设置运行标志并创建工作线程
void Timer::start()
{
    running = true;
    worker = std::thread(&Timer::run, this);   // 在新线程中执行 run() 循环
}

// 停止定时器：设置停止标志，等待工作线程退出
void Timer::stop()
{
    running = false;                           // 通知 run() 退出循环
    if (worker.joinable())
    {
        worker.join();                         // 等待线程结束
    }
}

// 定时器核心循环：每隔 interval 毫秒触发一次回调
void Timer::run()
{
    while (running)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(interval)); // 等待指定间隔
        if (running)                           // 再次检查，避免停止后仍触发
        {
            std::thread(task).detach();        // detach 执行任务：任务不阻塞下一次定时触发
        }
    }
}
