#include "PIDController.h"

// 构造函数：保存 PID 参数、模式及限幅值，初始化误差/积分/输出状态为 0
PIDController::PIDController(double kp, double ki, double kd, double target, PIDMode mode,
                             double output_limit, double integral_limit)
    : kp_(kp), ki_(ki), kd_(kd), target_(target),
      prev_error_(0.0), prev_prev_error_(0.0), integral_(0.0),
      mode_(mode), prev_output_(0.0), output_limit_(output_limit), integral_limit_(integral_limit) {}

// ── 舵机用更新函数：输入测量值，内部计算误差 ──
double PIDController::updateservo(double measured_value)
{
    double error = target_ - measured_value;     // 误差 = 目标 - 实际测量值

    if (mode_ == POSITION)
        return positionPID(error);               // 位置式：返回绝对控制量
    else
        return incrementalPID(error);            // 增量式：返回 上次输出+增量
}

// ── 电机用更新函数：直接传入已经算好的误差值 ──
double PIDController::updatemortor(double error)
{
    if (mode_ == POSITION)
        return positionPID(error);
    else
        return incrementalPID(error);
}

void PIDController::setTarget(double target)  { target_ = target; }
void PIDController::setPID(double kp, double ki, double kd) { kp_ = kp; ki_ = ki; kd_ = kd; }
void PIDController::setMode(PIDMode mode)     { mode_ = mode; }
void PIDController::setLimits(double output_limit, double integral_limit)
{
    output_limit_ = output_limit;
    integral_limit_ = integral_limit;
}

// ── 位置式 PID 算法 ──
// 公式: u = Kp*e + Ki*∫e + Kd*(e - e_prev)
// 每次输出是最终控制量的绝对值
// 适用于：舵机转向控制（需要直接给定角度/占空比）
double PIDController::positionPID(double error)
{
    integral_ += error;                          // 累加积分项
    integral_ = std::clamp(integral_, -integral_limit_, integral_limit_); // 积分限幅防饱和

    double derivative = (error - prev_error_);   // 微分 = 误差变化率

    double output = kp_ * error + ki_ * integral_ + kd_ * derivative; // 位置式公式

    output = std::clamp(output, -output_limit_, output_limit_); // 输出限幅

    prev_error_ = error;                         // 保存本次误差供下次计算
    return output;
}

// ── 增量式 PID 算法 ──
// 公式: Δu = Kp*(e - e_prev) + Ki*e + Kd*(e - 2*e_prev + e_prev_prev)
// u = u_prev + Δu
// 输出是增量叠加，变化平缓，适合电机速度控制
double PIDController::incrementalPID(double error)
{
    // 计算本次增量
    double delta_output = kp_ * (error - prev_error_)
                        + ki_ * error
                        + kd_ * (error - 2 * prev_error_ + prev_prev_error_);

    // 滑动窗口：更新两次历史误差
    prev_prev_error_ = prev_error_;
    prev_error_ = error;

    prev_output_ += delta_output;                // 累加增量得到新的绝对输出

    prev_output_ = std::clamp(prev_output_, -output_limit_, output_limit_); // 输出限幅

    return prev_output_;
}
