#include <iostream>      // 标准输入输出流，用于 std::cout、std::cerr 打印日志
#include <fstream>       // 文件读写流（本文件中未直接使用，由 global.h 中的 readDoubleFromFile 内部使用）
#include <opencv2/opencv.hpp> // OpenCV 计算机视觉库，用于图像处理
#include <string>        // std::string 字符串类
#include <csignal>       // C 信号处理，用于捕获 Ctrl+C（SIGINT）
#include <atomic>        // 原子操作库，std::atomic<bool> 保证跨线程安全读写

#include "global.h"      // 全局变量声明 + readDoubleFromFile 工具函数
#include "camera.h"      // 摄像头模块：CameraInit / cameraDeInit / streamCapture / CameraHandler
#include "control.h"     // 控制模块：ControlInit / ControlExit / ControlMain
#include "Timer.h"       // 定时器模块：按指定毫秒间隔周期调用回调函数
#include "serial.h"      // 串口通信模块
#include "encoder.h"     // 编码器模块：读取电机转速脉冲
#include "video.h"       // 视频/帧缓冲显示模块
#include "wonderEcho.h"  // WonderEcho 超声波传感器模块
#include "MotorController.h" // 电机控制模块（封装 PID + 编码器 + PWM）
#include "control.h"     // 控制模块（重复引用，可删除）
#include "vl53l0x.hpp"   // VL53L0X ToF 激光测距传感器模块

std::atomic<bool> running(true); // 原子布尔变量，控制主循环运行状态，线程安全
void signalHandler(int signal) { // Ctrl+C 信号处理函数
    running.store(false);        // 收到信号时将 running 置为 false，通知主循环退出
}

int main(void) {
    std::signal(SIGINT, signalHandler); // 注册 SIGINT（Ctrl+C）信号处理器

    double dest_fps = readDoubleFromFile(destfps_file);         // 从文件读取目标帧率（如 30.0）
    int dest_frame_duration = CameraInit(0, dest_fps, 320, 240); // 初始化摄像头：设备0、目标帧率、分辨率 320x240，返回帧间隔(ms)
    printf("%d\n", dest_frame_duration);                         // 打印帧间隔，若为 -1 表示初始化失败

    vl53l0xInit();  // 初始化 VL53L0X 激光测距传感器

    if (dest_frame_duration != -1) { // 摄像头初始化成功才继续
        // 初始化语音模块
        if (wonderEchoInit() == -1) {                           // 初始化超声波传感器
            std::cerr << "Failed to initialize wonderEcho module!" << std::endl; // 初始化失败打印错误
        }

        streamCaptureRunning = true;                            // 设置摄像头流捕获标志为 true
        std::thread camworker = std::thread(streamCapture);     // 启动独立线程持续从摄像头抓取图像帧
        std::cout << "Stream Capture Service started!\n";
        ControlInit();                                          // 初始化控制模块（GPIO/PWM/电机等）
        std::cout << "Control Initialized!\n";

        Timer CameraTimer(dest_frame_duration, std::bind(CameraHandler)); // 创建摄像头定时器：按帧间隔周期调用图像处理回调
        Timer MortorTimer(8, std::bind(ControlMain));                     // 创建电机控制定时器：每 8ms 调用一次控制主逻辑

        CameraTimer.start();                                    // 启动摄像头定时器，开始周期处理图像
        std::cout << "Camera Service started!\n";
        MortorTimer.start();                                    // 启动电机控制定时器，开始周期控制电机
        std::cout << "Control Service started!\n";


        while (running.load()) {                                // 主循环：检查 running 标志，为 false 时退出
            std::this_thread::sleep_for(std::chrono::milliseconds(500)); // 休眠 500ms，降低文件读取频率

            mortor_kp = readDoubleFromFile(mortor_kp_file);     // 热加载：从文件读取电机 PID 比例系数 Kp
            mortor_ki = readDoubleFromFile(mortor_ki_file);     // 热加载：从文件读取电机 PID 积分系数 Ki
            mortor_kd = readDoubleFromFile(mortor_kd_file);     // 热加载：从文件读取电机 PID 微分系数 Kd

            stop_kp = readDoubleFromFile(stop_kp_file);         // 热加载：从文件读取停车 PID 比例系数 Kp
            stop_ki = readDoubleFromFile(stop_ki_file);         // 热加载：从文件读取停车 PID 积分系数 Ki
            stop_kd = readDoubleFromFile(stop_kd_file);         // 热加载：从文件读取停车 PID 微分系数 Kd

            kp = readDoubleFromFile(kp_file);                   // 热加载：从文件读取通用 PID 比例系数 Kp
            ki = readDoubleFromFile(ki_file);                   // 热加载：从文件读取通用 PID 积分系数 Ki
            kd = readDoubleFromFile(kd_file);                   // 热加载：从文件读取通用 PID 微分系数 Kd


        }

        std::cout << "Stopping!\n";                             // 收到退出信号，开始清理
        std::this_thread::sleep_for(std::chrono::milliseconds(500)); // 等待 500ms 让各定时器回调执行完毕

        CameraTimer.stop();                                     // 停止摄像头定时器
        std::cout << "Camera Timer stopped!\n";
        MortorTimer.stop();                                     // 停止电机控制定时器
        std::cout << "Control Timer stopped!\n";

        ControlExit();                                          // 退出控制模块，释放 GPIO/PWM 资源
        std::cout << "Control Service stopped!\n";

        streamCaptureRunning = false;                           // 设置抓图标志为 false，通知抓图线程退出
        if (camworker.joinable()) {                             // 检查抓图线程是否可 join（避免重复 join 崩溃）
            camworker.join();                                   // 等待抓图线程结束
        }

        cameraDeInit();                                         // 反初始化摄像头，释放资源
        std::cout << "Camera Service stopped!\n";
    }
    return 0;                                                   // 程序正常退出
}