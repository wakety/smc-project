#ifndef CONTROL_H
#define CONTROL_H

#include <unistd.h>
#include <chrono>
#include <iostream>

#include "MotorController.h"
#include "PIDController.h"
#include "global.h"
#include "serial.h"
#include "GPIO.h"
#include "camera.h"
#include "encoder.h"

#define SERVO_MID_DUTY  1500000  // 舵机中位 PWM 值（1.5ms = 1500000ns），车轮打正

extern MotorController* motorController[2]; // 左右两个电机控制器指针数组 [0]=左轮, [1]=右轮
static PIDController SpeedPID(0, 0, 0, 0, INCREMENTAL);  // 速度环 PID（增量式），运行时热加载参数
extern int target;                       // 目标速度
extern double last_duty;                 // 上次占空比（状态记录）
extern int target_stop_speed;            // 停车目标速度（通常为 0）

void ControlInit();                      // 初始化控制模块：创建电机控制器、使能 GPIO
void ControlMain();                      // 控制主逻辑：避障检测 + 停车/行驶控制（每 8ms 调用一次）
void ControlExit();                      // 退出控制模块：释放电机控制器、关闭 GPIO
void DetermineBarrierPosition();         // 判断挡板在左侧还是右侧
void AvoidObstacle();                    // 避障状态机：检测→后退→转向→完成
void motorcontrol();                     // 手动触发两个电机的速度更新（旧接口）
double Turn_Out_Filter(float turn_out);  // 舵机输出滑动平均滤波器（6 阶），防止转向抖动


#endif
