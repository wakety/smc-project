#ifndef CAMERA_H_
#define CAMERA_H_

#include <opencv2/opencv.hpp>
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <mutex>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/ioctl.h>
#include <linux/fb.h>
#include <algorithm>
#include <chrono>

#include "control.h"
#include "image_cv.h"
#include "PIDController.h"
#include "PwmController.h"
#include "global.h"
#include "frame_buffer.h"
#include "serial.h"
#include "wonderEcho.h"

using namespace std;

// ── 白线/斑马线检测参数 ──
#define WHITE_LINE_THRESHOLD 240     // 白线灰度阈值：像素灰度 > 240 判定为白线
#define DETECTION_ROI_HEIGHT 30      // 检测区域高度（图像底部像素行数）
#define STOP_DISTANCE_PX 20          // 距离白线多少像素时触发停车
#define STOP_DURATION 3.0            // 停车持续时间（秒）

// ── 函数声明 ──
bool saveCameraImage(const cv::Mat& frame, const std::string& directory);
extern int saved_frame_count;        // 已保存图像的全局计数器

int CameraInit(uint8_t camera_id, double dest_fps, int width, int height); // 初始化摄像头+帧缓冲
int CameraHandler(void);             // 图像处理主回调：边缘提取 → 舵机转向 + 电机速度控制
void streamCapture(void);            // 图像抓取线程：从摄像头持续读取帧到全局 pubframe
void cameraDeInit(void);             // 反初始化：释放摄像头和帧缓冲资源
std::string getCurrentTime();        // 获取当前时间字符串（日志用）

// ── 全局变量 extern 声明 ──
extern bool streamCaptureRunning;    // 抓图线程运行标志
extern std::mutex speedMutex;        // 速度变量互斥锁
extern int sign;                     // 停车标志：0=正常行驶，1=斑马线触发停车
extern int stop_sign;                // 白线停车标志（已弃用）
extern double start_time;            // 斑马线冷却起始时间

// PID 参数（全局变量，运行时从文件热加载）
extern double kp;                    // 舵机转向 PID Kp
extern double ki;
extern double kd;
extern double mortor_kp;             // 电机速度环 PID Kp
extern double mortor_ki;
extern double mortor_kd;
extern double stop_kp;               // 刹车 PID Kp
extern double stop_ki;
extern double stop_kd;

#endif
