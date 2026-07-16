#ifndef PIDCONTROLLER_H
#define PIDCONTROLLER_H

#include <algorithm> // 用于 std::clamp 输出限幅

// PID 控制模式枚举
enum PIDMode
{
    POSITION,   // 位置式 PID：输出 = Kp*e + Ki*∫e + Kd*de/dt，输出是绝对控制量
    INCREMENTAL // 增量式 PID：输出 = 上次输出 + Δu，输出平滑适合电机速度控制
};

// PID 控制器类，支持位置式和增量式两种模式
class PIDController
{
public:
    // kp/ki/kd: PID 系数
    // target: 目标值（setpoint）
    // mode: POSITION（位置式）或 INCREMENTAL（增量式）
    // output_limit: 输出限幅绝对值（默认 ±100），防止输出过大
    // integral_limit: 积分限幅绝对值（默认 ±100），防止积分饱和
    PIDController(double kp, double ki, double kd, double target, PIDMode mode = POSITION,
                  double output_limit = 100.0, double integral_limit = 100.0);

    // 更新 PID 并返回控制量——舵机用（输入 = 测量值，内部计算 error = target - measured_value）
    double updateservo(double measured_value);

    // 更新 PID 并返回控制量——电机用（输入 = 已经算好的误差值）
    double updatemortor(double error);

    void setTarget(double target);               // 运行时修改目标值
    void setPID(double kp, double ki, double kd);  // 运行时修改 PID 参数（热加载调参用）
    void setMode(PIDMode mode);                  // 切换位置式/增量式模式
    void setLimits(double output_limit, double integral_limit); // 修改输出和积分限幅

private:
    double positionPID(double error);            // 位置式 PID 算法实现
    double incrementalPID(double error);         // 增量式 PID 算法实现

    double kp_;     // 比例增益
    double ki_;     // 积分增益
    double kd_;     // 微分增益
    double target_; // 目标值（setpoint）

    double prev_error_;      // 上一次误差 e[k-1]
    double prev_prev_error_; // 上上次误差 e[k-2]（增量式需要用到）
    double integral_;        // 积分累加值（位置式用）
    double prev_output_;     // 上一次输出 u[k-1]（增量式用）

    PIDMode mode_;            // 当前 PID 模式
    double output_limit_;     // 输出限幅（±值），防止 PWM 占空比过大
    double integral_limit_;   // 积分限幅（±值），防止积分饱和 windup
};

#endif // PIDCONTROLLER_H
