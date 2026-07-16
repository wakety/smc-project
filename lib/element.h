#pragma once

#include <opencv2/core.hpp>
#include <atomic>

class Element
{
public:
    // 检测红绿灯：在图像顶部 ROI 中检测红色圆形区域
    // 返回 true 表示检测到红灯，false 表示绿灯/无灯
    // 为降低算力占用，内部会对 ROI 进行降采样后处理
    bool detectRedLight(const cv::Mat &frame);
};

// 红灯检测状态标志：true=当前检测到红灯，false=无红灯
extern std::atomic<bool> red_light_active;
