#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H

#include "PwmController.h"    // PWM 输出控制
#include "PIDController.h"    // PID 速度环控制器
#include "GPIO.h"             // GPIO 方向控制
#include "encoder.h"          // 编码器读数（脉冲计数）
#include <chrono>
#include <memory>

using namespace std;

// 电机控制器类：封装 PWM + GPIO + 编码器 + PID，实现单个电机的完整控制
// 每个电机 = 1 路 PWM（调速） + 1 路 GPIO（方向） + 1 路编码器（反馈）
class MotorController
{
public:
    // pwmchip/pwmnum: PWM 控制器芯片号和通道号
    // gpioNum: 方向控制 GPIO 引脚号
    // period_ns/duty_cycle_ns: PWM 周期和初始占空比（纳秒）
    // kp/ki/kd: 速度环 PID 初始参数
    // targetSpeed: 初始目标速度
    // encoder_pwmchip/encoder_gpioNum: 编码器引脚配置
    // encoder_dir_: 编码器方向校正（1 或 -1）
    MotorController(int pwmchip, int pwmnum, int gpioNum, unsigned int period_ns,unsigned int duty_cycle_ns,
                    double kp, double ki, double kd, double targetSpeed,
                    int encoder_pwmchip, int encoder_gpioNum, int encoder_dir_);
    ~MotorController(void);

    double getCurrentSpeed();          // 获取当前速度（m/s），含低通滤波
    double encoderSpeed();             // 获取编码器原始脉冲计数（含方向校正）

    void updateSpeed(void);            // 用 PID 根据编码器反馈自动调节 PWM（旧版控制方式）
    void updateTarget(int speed);      // 运行时修改目标速度
    void updateduty(double dutyCycle); // 直接设置 PWM 占空比（百分比，正值=前进，负值=后退）

private:
    GPIO directionGPIO;                // 方向控制 GPIO 对象
    PwmController pwmController;       // PWM 输出对象
    PIDController pidController;       // 速度环 PID 控制器
    std::unique_ptr<ENCODER> encoder;  // 编码器对象（智能指针管理生命周期）
    int encoder_dir;                   // 编码器方向校正系数（1 或 -1）
    double last_speed;                 // 上次速度值（低通滤波用）
    std::chrono::steady_clock::time_point last_update; // 上次速度更新时间
};

#endif // MOTOR_CONTROLLER_H
