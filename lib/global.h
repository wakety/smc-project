#ifndef GLOBAL_H
#define GLOBAL_H

#include <string>
#include <iostream>
#include <fstream>
#include <atomic>

// ── PID 参数文件路径 ──
const std::string kp_file = "./kp";                    // 舵机转向 PID 的比例系数 Kp 文件
const std::string ki_file = "./ki";                    // 舵机转向 PID 的积分系数 Ki 文件
const std::string kd_file = "./kd";                    // 舵机转向 PID 的微分系数 Kd 文件

const std::string servo_median_file = "./servo_median";// 舵机中位 PWM 值文件

const std::string mortor_kp_file = "./mortor_kp";      // 电机速度环 PID 的比例系数 Kp 文件
const std::string mortor_ki_file = "./mortor_ki";      // 电机速度环 PID 的积分系数 Ki 文件
const std::string mortor_kd_file = "./mortor_kd";      // 电机速度环 PID 的微分系数 Kd 文件

const std::string stop_kp_file = "./stop_kp";          // 刹车 PID 的比例系数 Kp 文件
const std::string stop_ki_file = "./stop_ki";          // 刹车 PID 的积分系数 Ki 文件
const std::string stop_kd_file = "./stop_kd";          // 刹车 PID 的微分系数 Kd 文件

// ── 控制标志文件路径 ──
const std::string start_file = "./start";              // 启停标志文件：存在且非0 → 小车开始行驶
const std::string showImg_file = "./showImg";          // 图像显示标志：控制是否在 LCD 上显示处理后的图像
const std::string destfps_file = "./destfps";          // 目标帧率文件（如 30.0）
const std::string foresee_file = "./foresee";          // 前瞻距离文件：决定取 mid_line 多远处的中线作为舵机输入
const std::string saveImg_file = "./saveImg";          // 图像保存标志：非0 时每帧保存图像到 ./image 目录
const std::string speed_file = "./speed";              // 目标速度文件
const std::string servo_mid_file = "./servo_mid";      // 舵机中位 PWM 值文件（ns）
const std::string limit_file = "limit";                // 限幅参数文件
const std::string target_file = "taeget";              // 电机目标转速文件（注意：文件名拼写为 taeget）
const std::string wide_bias_file = "./wide_bias";      // 宽赛道中线左偏像素数，赛道宽度超过阈值时生效

// 从文件读取一个 double 值（文件不存在或格式错误时返回 0.0）
double readDoubleFromFile(const std::string &filename);

// 从文件读取一个标志位（返回 true/false，文件内容为 0 则 false）
bool readFlag(const std::string &filename);

extern std::atomic<double> PID_rotate;  // PID 转向输出（弧度或其他角度单位）
extern double target_speed;             // 全局目标速度，由斑马线检测等逻辑修改

#endif
