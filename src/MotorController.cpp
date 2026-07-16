#include "MotorController.h"
#include <global.h>

// 构造函数：初始化 PWM、GPIO、PID、编码器
MotorController::MotorController(int pwmchip, int pwmnum, int gpioNum, unsigned int period_ns,unsigned int duty_cycle_ns,
                                 double kp, double ki, double kd, double targetSpeed,
                                 int encoder_pwmchip, int encoder_gpioNum, int encoder_dir_)
    : directionGPIO(gpioNum),                               // 初始化方向 GPIO
    pwmController(pwmchip, pwmnum, period_ns,duty_cycle_ns), // 初始化 PWM 控制器
    pidController(kp, ki, kd, targetSpeed),                  // 初始化速度环 PID
    encoder(std::make_unique<ENCODER>(encoder_pwmchip, encoder_gpioNum)), // 创建编码器实例
    encoder_dir(encoder_dir_),                               // 编码器方向校正
    last_speed(0.0),
    last_update(std::chrono::steady_clock::now())
{
    pwmController.setPeriod(period_ns);      // 设置 PWM 周期
    directionGPIO.setDirection("out");       // 配置方向 GPIO 为输出模式
    pwmController.enable();                  // 使能 PWM 输出
    last_update = std::chrono::steady_clock::now();
}

// 析构：关闭 PWM 输出，停止电机
MotorController::~MotorController(void)
{
    pwmController.disable();
}

// 获取当前速度（m/s），带低通滤波平滑
double MotorController::getCurrentSpeed()
{
    auto now = std::chrono::steady_clock::now();
    last_update = now;

    double pulse_count = encoder->pulse_counter_update() * encoder_dir; // 带方向校正的脉冲计数

    const double pulse_per_rev = 1024.0;         // 每转脉冲数（编码器线数）
    const double wheel_circumference = 0.2;       // 轮周长（米）

    double speed_rps = pulse_count / pulse_per_rev; // 转/秒
    double speed_mps = speed_rps * wheel_circumference; // 米/秒

    last_speed = 0.8 * last_speed + 0.2 * speed_mps; // 一阶低通滤波：80%旧值 + 20%新值，平滑速度

    return last_speed;
}

// 获取编码器原始脉冲计数（带方向校正，未转换单位）
double MotorController::encoderSpeed()
{
    double pulse_count = encoder->pulse_counter_update() * encoder_dir;
    return pulse_count;
}

// 直接设置 PWM 占空比：正值=前进，负值=后退，绝对值=占空比百分比
void MotorController::updateduty(double dutyCycle)
{
    // 将百分比占空比转为 PWM 纳秒值
    int newduty = pwmController.readPeriod() * abs(dutyCycle) / 100.0;
    if (newduty != pwmController.readDutyCycle())
    {
        pwmController.setDutyCycle(newduty);     // 更新 PWM 占空比
    }

    // 根据占空比正负设置电机转动方向
    if (dutyCycle > 0)
    {
        directionGPIO.setValue(1);               // GPIO 高电平 → 正向
    }
    else
    {
        directionGPIO.setValue(0);               // GPIO 低电平 → 反向
    }
}

// 更新速度控制（旧版 control.cpp 的 ControlMain 中通过 motorcontrol() 调用）
// 用 PID 根据编码器反馈计算并设置 PWM
void MotorController::updateSpeed(void)
{
    double encoderReading = encoder->pulse_counter_update() * encoder_dir;
    double output = pidController.updateservo(encoderReading); // PID 计算
    std::cout << "  " << output << std::endl;

    if(output >= 10)
    {
        output = 10;                             // 限幅最大占空比 10%
    }

    std::cout << encoderReading << "  " << output << std::endl;
}

// 运行时更新 PID 的目标速度
void MotorController::updateTarget(int speed)
{
    pidController.setTarget(speed);
}
