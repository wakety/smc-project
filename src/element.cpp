#include "element.h"
#include <opencv2/opencv.hpp>

std::atomic<bool> red_light_active{false};

bool Element::detectRedLight(const cv::Mat &frame)
{
    if (frame.empty()) return false;

    const int x0 = frame.cols / 4;
    const int x1 = frame.cols - 10;
    const int y0 = frame.rows / 6;
    const int y1 = frame.rows - 10;
    const int STEP = 4;
    const int BRIGHT_MIN = 180;
    const int GRAY_MAX   = 12;
    const int COLOR_MIN  = 10;

    int gray = 0, red = 0, total = 0;

    for (int y = y0; y < y1; y += STEP)
    {
        for (int x = x0; x < x1; x += STEP)
        {
            const cv::Vec3b &p = frame.at<cv::Vec3b>(y, x);
            int sum = p[0] + p[1] + p[2];
            total++;

            if (sum < BRIGHT_MIN) continue;

            int rg = std::abs(p[2] - p[1]);
            int rb = std::abs(p[2] - p[0]);
            int gb = std::abs(p[1] - p[0]);

            if (rg <= GRAY_MAX && rb <= GRAY_MAX && gb <= GRAY_MAX)
                gray++;
            else if (p[2] > p[1] + COLOR_MIN && p[2] > p[0] + COLOR_MIN &&
                     p[1] <= p[0] + COLOR_MIN)
                red++;
        }
    }

    int red_pct  = total ? red  * 100 / total : 0;
    int gray_pct = total ? gray * 100 / total : 0;

    bool is_red = (red > 170 && gray_pct < 60);

    static bool prev = false;
    if (is_red != prev)
    {
        printf("[红绿灯] %s (red=%d/%d%% gray=%d%% total=%d)\n",
               is_red ? "红灯" : "绿灯", red, red_pct, gray_pct, total);
        prev = is_red;
    }

    return is_red;
}
