#include "global.h"

double target_speed;                        // 全局目标速度变量定义，供 camera.cpp 和 control.cpp 共用

// 从文件读取一个 double 值，用于 PID 参数和速度等热加载
double readDoubleFromFile(const std::string &filename)
{
    std::ifstream file(filename);
    double value = 0.0;
    if (file.is_open())
    {
        file >> value;                     // 从文件读取浮点数
        file.close();
    }
    else
    {
        std::cerr << "Failed to open " << filename << std::endl; // 文件不存在时打印错误并返回默认值 0
    }
    return value;
}

// 从文件读取一个整数标志位（0→false，非0→true），用于启停和图像保存等开关
bool readFlag(const std::string &filename)
{
    std::ifstream file(filename);
    int flag = 0;
    if (file.is_open())
    {
        file >> flag;                      // 读取整数值
        file.close();
    }
    else
    {
        std::cerr << "Failed to open " << filename << std::endl;
    }
    return flag;                           // 0 返回 false，非0 返回 true
}
