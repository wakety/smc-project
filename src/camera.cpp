#include "camera.h"
#include "GPIO.h"
#include "element.h"

cv::VideoCapture cap;
std::mutex speedMutex;
double kp = 0;
double ki = 0;
double kd = 0;
int screenWidth, screenHeight;
int newWidth, newHeight;
int fb;
uint16_t *fb_buffer;
PwmController servo(1, 0);
bool streamCaptureRunning = false;
int saved_frame_count = 0;
std::mutex frameMutex;
cv::Mat pubframe;

double mortor_kp = 0;
double mortor_ki = 0.1;
double mortor_kd = 0;
double stop_kp = 0;
double stop_ki = 0.1;
double stop_kd = 0;
int sign = 0;
int stop_sign = 0;
double start_time = -15;

std::atomic<int> banmaxian_num(0);
std::atomic<bool> is_stopped{false};
std::atomic<double> stop_start_time{0.0};
std::atomic<bool> last_zebra_detected{false};
std::atomic<double> zebra_cooldown_end{25.0};

#define calc_scale 2

static const unsigned char ascii8x8[36][8] = {
    {0b00111000,0b01000100,0b01000100,0b01111100,0b01000100,0b01000100,0b01000100,0b00000000}, // A
    {0b01111000,0b01000100,0b01000100,0b01111000,0b01000100,0b01000100,0b01111000,0b00000000}, // B
    {0b00111100,0b01000010,0b01000000,0b01000000,0b01000000,0b01000010,0b00111100,0b00000000}, // C
    {0b01111000,0b01000100,0b01000100,0b01000100,0b01000100,0b01000100,0b01111000,0b00000000}, // D
    {0b01111110,0b01000000,0b01000000,0b01111000,0b01000000,0b01000000,0b01111110,0b00000000}, // E
    {0b01111110,0b01000000,0b01000000,0b01111000,0b01000000,0b01000000,0b01000000,0b00000000}, // F
    {0b00111100,0b01000010,0b01000000,0b01001110,0b01000010,0b01000010,0b00111100,0b00000000}, // G
    {0b01000100,0b01000100,0b01000100,0b01111100,0b01000100,0b01000100,0b01000100,0b00000000}, // H
    {0b00111000,0b00010000,0b00010000,0b00010000,0b00010000,0b00010000,0b00111000,0b00000000}, // I
    {0b00011110,0b00001000,0b00001000,0b00001000,0b00001000,0b01001000,0b00110000,0b00000000}, // J
    {0b01000100,0b01001000,0b01010000,0b01100000,0b01010000,0b01001000,0b01000100,0b00000000}, // K
    {0b01000000,0b01000000,0b01000000,0b01000000,0b01000000,0b01000000,0b01111110,0b00000000}, // L
    {0b01000100,0b01101100,0b01010100,0b01010100,0b01000100,0b01000100,0b01000100,0b00000000}, // M
    {0b01000100,0b01100100,0b01010100,0b01001100,0b01000100,0b01000100,0b01000100,0b00000000}, // N
    {0b00111000,0b01000100,0b01000100,0b01000100,0b01000100,0b01000100,0b00111000,0b00000000}, // O
    {0b01111000,0b01000100,0b01000100,0b01111000,0b01000000,0b01000000,0b01000000,0b00000000}, // P
    {0b00111000,0b01000100,0b01000100,0b01000100,0b01010100,0b01001000,0b00110100,0b00000000}, // Q
    {0b01111000,0b01000100,0b01000100,0b01111000,0b01010000,0b01001000,0b01000100,0b00000000}, // R
    {0b00111100,0b01000010,0b01000000,0b00111000,0b00000100,0b01000010,0b00111100,0b00000000}, // S
    {0b01111100,0b00010000,0b00010000,0b00010000,0b00010000,0b00010000,0b00010000,0b00000000}, // T
    {0b01000100,0b01000100,0b01000100,0b01000100,0b01000100,0b01000100,0b00111000,0b00000000}, // U
    {0b01000100,0b01000100,0b01000100,0b01000100,0b01000100,0b00101000,0b00010000,0b00000000}, // V
    {0b01000100,0b01000100,0b01000100,0b01010100,0b01010100,0b01101100,0b01000100,0b00000000}, // W
    {0b01000100,0b01000100,0b00101000,0b00010000,0b00101000,0b01000100,0b01000100,0b00000000}, // X
    {0b01000100,0b01000100,0b00101000,0b00010000,0b00010000,0b00010000,0b00010000,0b00000000}, // Y
    {0b01111100,0b00000100,0b00001000,0b00010000,0b00100000,0b01000000,0b01111100,0b00000000}, // Z
    {0b00111000,0b01000100,0b01001100,0b01010100,0b01100100,0b01000100,0b00111000,0b00000000}, // 0
    {0b00010000,0b00110000,0b00010000,0b00010000,0b00010000,0b00010000,0b00111000,0b00000000}, // 1
    {0b00111000,0b01000100,0b00000100,0b00001000,0b00010000,0b00100000,0b01111100,0b00000000}, // 2
    {0b00111000,0b01000100,0b00000100,0b00011000,0b00000100,0b01000100,0b00111000,0b00000000}, // 3
    {0b00001000,0b00011000,0b00101000,0b01001000,0b01111100,0b00001000,0b00001000,0b00000000}, // 4
    {0b01111100,0b01000000,0b01111000,0b00000100,0b00000100,0b01000100,0b00111000,0b00000000}, // 5
    {0b00111000,0b01000100,0b01000000,0b01111000,0b01000100,0b01000100,0b00111000,0b00000000}, // 6
    {0b01111100,0b00000100,0b00001000,0b00010000,0b00100000,0b00100000,0b00100000,0b00000000}, // 7
    {0b00111000,0b01000100,0b01000100,0b00111000,0b01000100,0b01000100,0b00111000,0b00000000}, // 8
    {0b00111000,0b01000100,0b01000100,0b00111100,0b00000100,0b01000100,0b00111000,0b00000000}, // 9
};

static inline void fb_pixel(int x, int y, uint16_t color) {
    if ((unsigned)x < (unsigned)screenWidth && (unsigned)y < (unsigned)screenHeight)
        fb_buffer[y * screenWidth + x] = color;
}

static inline uint16_t rgb565(int r, int g, int b) {
    return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);
}

static void fb_fill(int x, int y, int w, int h, uint16_t color) {
    int x2 = x + w, y2 = y + h;
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (x2 > screenWidth)  x2 = screenWidth;
    if (y2 > screenHeight) y2 = screenHeight;
    for (int j = y; j < y2; j++)
        for (int i = x; i < x2; i++)
            fb_buffer[j * screenWidth + i] = color;
}

static int fb_char_index(char c) {
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a';
    if (c >= '0' && c <= '9') return c - '0' + 26;
    return -1;
}

static void fb_char(int x, int y, char c, uint16_t color, int scale) {
    int idx = fb_char_index(c);
    if (idx < 0) return;
    for (int row = 0; row < 8; row++)
        for (int col = 0; col < 8; col++)
            if (ascii8x8[idx][row] & (1 << (7 - col)))
                fb_fill(x + col * scale, y + row * scale, scale, scale, color);
}

static int fb_str_width(const char *s, int scale) {
    int w = 0;
    while (*s) { w += (*s == ' ') ? 4 * scale : 9 * scale; s++; }
    return w > 0 ? w - scale : 0;
}

static void fb_str(int x, int y, const char *s, uint16_t color, int scale) {
    while (*s) {
        if (*s == ' ') { x += 4 * scale; s++; }
        else { fb_char(x, y, *s, color, scale); x += 9 * scale; s++; }
    }
}

static void drawYieldLcd(int remaining_sec) {
    uint16_t black  = rgb565(0,   0,   0);
    uint16_t red    = rgb565(180, 0,   0);
    uint16_t white  = rgb565(255, 255, 255);
    uint16_t yellow = rgb565(255, 255, 200);

    memset(fb_buffer, 0, screenWidth * screenHeight * 2);

    fb_fill(0, 0, screenWidth, 24, red);
    const char *title = "YIELD";
    int tw = fb_str_width(title, 1);
    fb_str((screenWidth - tw) / 2, 4, title, white, 1);

    const char *l1 = "YIELD TO";
    int l1w = fb_str_width(l1, 2);
    fb_str((screenWidth - l1w) / 2, 34, l1, white, 2);

    const char *l2 = "PEDESTRIAN";
    int l2w = fb_str_width(l2, 1);
    fb_str((screenWidth - l2w) / 2, 56, l2, yellow, 1);

    char buf[4];
    snprintf(buf, sizeof(buf), "%d", remaining_sec);
    int dw = fb_str_width(buf, 2);
    fb_str((screenWidth - dw) / 2, 82, buf, white, 2);

    fb_char((screenWidth - dw) / 2 + dw, 82, 'S', yellow, 1);
}

bool detectZebraCrossing(const cv::Mat& inputImage) {
    const cv::Scalar lowerWhite(0, 0, 200);
    const cv::Scalar upperWhite(180, 30, 255);
    const int MIN_STRIPE_COUNT = 3;
    const int MIN_AREA = 50;
    const float MIN_ASPECT_RATIO = 3.0f;
    const int MIN_WIDTH = 30;
    const float SPACING_VARIANCE = 0.3f;

    cv::Mat hsvImage;
    cvtColor(inputImage, hsvImage, cv::COLOR_BGR2HSV);

    cv::Mat whiteMask;
    inRange(hsvImage, lowerWhite, upperWhite, whiteMask);

    cv::Mat kernelH = getStructuringElement(cv::MORPH_RECT, cv::Size(15, 1));
    morphologyEx(whiteMask, whiteMask, cv::MORPH_CLOSE, kernelH);

    std::vector<std::vector<cv::Point>> contours;
    findContours(whiteMask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    int stripeCount = 0;
    std::vector<cv::Rect> stripeRects;

    for (const auto& contour : contours) {
        double area = contourArea(contour);
        if (area < MIN_AREA) continue;

        cv::Rect rect = boundingRect(contour);
        float aspectRatio = (float)rect.width / rect.height;

        if (aspectRatio > MIN_ASPECT_RATIO && rect.width > MIN_WIDTH) {
            stripeCount++;
            stripeRects.push_back(rect);
        }
    }

    if (stripeCount >= MIN_STRIPE_COUNT) {
        std::sort(stripeRects.begin(), stripeRects.end(),
            [](const cv::Rect& a, const cv::Rect& b) { return a.y < b.y; });

        float avgGap = 0;
        for (size_t i = 1; i < stripeRects.size(); ++i) {
            avgGap += (stripeRects[i].y - stripeRects[i-1].y);
        }
        avgGap /= (stripeRects.size() - 1);

        bool isZebra = true;
        for (size_t i = 1; i < stripeRects.size(); ++i) {
            float gap = stripeRects[i].y - stripeRects[i-1].y;
            if (fabs(gap - avgGap) > avgGap * SPACING_VARIANCE) {
                isZebra = false;
                break;
            }
        }
        return isZebra;
    }

    return false;
}

void handleZebraCrossing(const cv::Mat& frame) {
    bool current_zebra = detectZebraCrossing(frame);
    bool new_zebra_detected = current_zebra && !last_zebra_detected.load();
    const int STOP_TIME_SECONDS = 3;

    if (new_zebra_detected && !is_stopped) {
        is_stopped = true;
        stop_start_time = cv::getTickCount() / cv::getTickFrequency();

        std::lock_guard<std::mutex> lock(speedMutex);
        target_speed = 0.0;
        sign = 1;

        printf("[%s] 检测到斑马线，停车%d秒\n",
              getCurrentTime().c_str(), STOP_TIME_SECONDS);
    }

    last_zebra_detected = current_zebra;

    if (is_stopped) {
        const double current_time = cv::getTickCount() / cv::getTickFrequency();
        if (current_time - stop_start_time >= STOP_TIME_SECONDS) {
            is_stopped = false;
            sign = 0;
            banmaxian_num++;

            const double new_speed = readDoubleFromFile(speed_file);
            {
                std::lock_guard<std::mutex> lock(speedMutex);
                target_speed = new_speed;
            }
            printf("[%s] 停车结束，恢复速度至%.1f\n",
                  getCurrentTime().c_str(), new_speed);
        }
    }
}

int CameraInit(uint8_t camera_id, double dest_fps, int width, int height) {
    servo.setPeriod(3000000);
    servo.setDutyCycle(1500000);
    servo.enable();

    fb = open("/dev/fb0", O_RDWR);
    if (fb == -1) {
        std::cerr << "无法打开帧缓冲区设备" << std::endl;
        return -1;
    }

    struct fb_var_screeninfo vinfo;
    if (ioctl(fb, FBIOGET_VSCREENINFO, &vinfo) == -1) {
        std::cerr << "无法获取帧缓冲区信息" << std::endl;
        close(fb);
        return -1;
    }

    screenWidth = vinfo.xres;
    screenHeight = vinfo.yres;
    size_t fb_size = vinfo.yres_virtual * vinfo.xres_virtual * vinfo.bits_per_pixel / 8;

    fb_buffer = (uint16_t *)mmap(NULL, fb_size, PROT_READ | PROT_WRITE, MAP_SHARED, fb, 0);
    if (fb_buffer == MAP_FAILED) {
        std::cerr << "无法映射帧缓冲区到内存" << std::endl;
        close(fb);
        return -1;
    }

    cap.open(camera_id);
    if (!cap.isOpened()) {
        printf("无法打开摄像头\n");
        munmap(fb_buffer, fb_size);
        close(fb);
        return -1;
    }

    cap.set(cv::CAP_PROP_FRAME_WIDTH, width);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, height);
    cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    cap.set(cv::CAP_PROP_AUTO_EXPOSURE, -1);

    int cameraWidth = cap.get(cv::CAP_PROP_FRAME_WIDTH);
    int cameraHeight = cap.get(cv::CAP_PROP_FRAME_HEIGHT);
    printf("摄像头分辨率: %d x %d\n", cameraWidth, cameraHeight);

    double widthRatio = static_cast<double>(screenWidth) / cameraWidth;
    double heightRatio = static_cast<double>(screenHeight) / cameraHeight;
    double scale = std::min(widthRatio, heightRatio);

    newWidth = static_cast<int>(cameraWidth * scale);
    newHeight = static_cast<int>(cameraHeight * scale);
    printf("自适应分辨率: %d x %d\n", newWidth, newHeight);

    double fps = cap.get(cv::CAP_PROP_FPS);
    printf("Camera fps:%lf\n", fps);

    line_tracking_width = newWidth / calc_scale;
    line_tracking_height = newHeight / calc_scale;

    return static_cast<int>(1000.0 / std::min(fps, dest_fps));
}

void cameraDeInit(void) {
    cap.release();

    struct fb_var_screeninfo vinfo;
    if (ioctl(fb, FBIOGET_VSCREENINFO, &vinfo) == -1) {
        std::cerr << "无法获取帧缓冲区信息" << std::endl;
    } else {
        size_t fb_size = vinfo.yres_virtual * vinfo.xres_virtual * vinfo.bits_per_pixel / 8;
        munmap(fb_buffer, fb_size);
    }
    close(fb);
}

bool saveCameraImage(const cv::Mat& frame, const std::string &directory) {
    if (frame.empty()) {
        std::cerr << "Save Error: Frame is empty." << std::endl;
        return false;
    }

    std::ostringstream filename;
    filename << directory << "/image_" << std::setw(5) << std::setfill('0') << saved_frame_count << ".jpg";
    saved_frame_count++;
    return cv::imwrite(filename.str(), frame);
}

void streamCapture(void) {
    cv::Mat frame;
    while (streamCaptureRunning) {
        cap.read(frame);
        frameMutex.lock();
        pubframe = frame;
        frameMutex.unlock();
    }
}

PIDController ServoControl(1.0, 0.0, 2.0, 0.0, POSITION, 1250000);

int CameraHandler(void) {
    cv::Mat resizedFrame;

    static double last_time = cv::getTickCount() / cv::getTickFrequency();
    static int frame_count = 0;
    static double fps = 0.0;

    frameMutex.lock();
    raw_frame = pubframe.clone();
    frameMutex.unlock();

    if (raw_frame.empty()) {
        printf("无法捕获图像\n");
        return -1;
    }

    frame_count++;
    if (frame_count >= 10) {
        double current_time = cv::getTickCount() / cv::getTickFrequency();
        fps = frame_count / (current_time - last_time);
        printf("当前帧率: %.2f FPS\n", fps);
        frame_count = 0;
        last_time = current_time;
    }

    if (readFlag(saveImg_file)) {
        if (saveCameraImage(raw_frame, std::string("./image"))) {
            printf("图像%d已保存\n", saved_frame_count);
        } else {
            printf("图像保存失败\n");
            return -1;
        }
    }

    { image_main(); }

    static bool traffic_light_enabled = false;

    cv::Mat gray, binary;
    cvtColor(raw_frame, gray, cv::COLOR_BGR2GRAY);

    double current_time = cv::getTickCount() / cv::getTickFrequency();

    bool in_cooldown = current_time - start_time < zebra_cooldown_end.load();

    static bool first_run = true;
    if (first_run) {
        const int debug_y = gray.rows - std::max(20, gray.rows/8);
        const int debug_x1 = gray.cols * 0.15;
        const int debug_x2 = debug_x1 + 50;
        printf("[调试] 跑道灰度：%d，白线灰度：%d\n",
               gray.at<uchar>(debug_y, debug_x1),
               gray.at<uchar>(debug_y, debug_x2));
        first_run = false;
    }

    const int height = gray.rows;
    const int width = gray.cols;
    const int scan_y = height - std::max(20, height/2);
    const int x_start = width * 0.1;
    const int x_end = width * 0.9;
    const int GRAY_THRESHOLD = 160;
    const int MIN_TRANSITIONS = 12;
    const int STOP_TIME_SECONDS = 3;

    if (!in_cooldown)
    {
        int total_transitions = 0;
        const int scan_lines = 5;

        for (int i = 0; i < scan_lines; ++i)
        {
            int current_y = scan_y - i * 5;
            bool current_white = gray.at<uchar>(current_y, x_start) > GRAY_THRESHOLD;
            int line_transitions = 0;

            for (int x = x_start; x < x_end; x += 3) {
                bool pixel_white = gray.at<uchar>(current_y, x) > GRAY_THRESHOLD;
                if (pixel_white != current_white)
                {
                    line_transitions++;
                    current_white = pixel_white;
                }
            }
            total_transitions += line_transitions;
        }

        const bool current_zebra = (total_transitions/scan_lines >= MIN_TRANSITIONS);
        const bool new_zebra_detected = current_zebra && !last_zebra_detected.load();

        if (new_zebra_detected && !is_stopped)
        {
            is_stopped = true;
            stop_start_time = cv::getTickCount() / cv::getTickFrequency();

            std::lock_guard<std::mutex> lock(speedMutex);
            target_speed = 0.0;
            sign = 1;
            printf("[%s] 检测到斑马线（跳变次数：%d），停车%d秒\n",
                  getCurrentTime().c_str(), total_transitions/scan_lines, STOP_TIME_SECONDS);
            traffic_light_enabled = true;
        }
        last_zebra_detected = current_zebra;
    }

    if (is_stopped)
    {
        if (current_time - stop_start_time >= STOP_TIME_SECONDS)
        {
            is_stopped = false;
            sign = 0;
            const double new_speed = readDoubleFromFile(speed_file);
            {
                std::lock_guard<std::mutex> lock(speedMutex);
                target_speed = new_speed;
            }
            printf("[%s] 停车结束，恢复速度至%.1f\n", getCurrentTime().c_str(), new_speed);
            start_time = cv::getTickCount() / cv::getTickFrequency();
            banmaxian_num++;
            memset(fb_buffer, 0, screenWidth * screenHeight * 2);
        } else {
            int remain = STOP_TIME_SECONDS - (int)(current_time - stop_start_time);
            if (remain < 0) remain = 0;
            drawYieldLcd(remain);
            return 0;
        }
    }

    if (traffic_light_enabled)
    {
        static Element element;
        static int traffic_light_skip = 0;
        static double red_stop_start = 0;
        const double RED_STOP_MIN = 5.5;

        if (++traffic_light_skip >= 3)
        {
            traffic_light_skip = 0;

            if (element.detectRedLight(raw_frame))
            {
                if (!red_light_active)
                    red_stop_start = current_time;
                red_light_active = true;
                sign = 1;
            }
            else if (red_light_active.load())
            {
                if (current_time - red_stop_start >= RED_STOP_MIN)
                {
                    red_light_active = false;
                    traffic_light_enabled = false;
                    if (!is_stopped) sign = 0;
                }
            }
        }
    }

    if (readFlag(start_file))
    {
        int foresee = readDoubleFromFile(foresee_file);
        if (mid_line[foresee] != 255) {

            ServoControl.setPID(kp, ki, kd);

            const double servo_input = mid_line[foresee / calc_scale] * calc_scale - newWidth / 2;

            double servo_duty = -ServoControl.updateservo(servo_input);

            servo_duty = std::clamp(servo_duty, -7.0, 7.0);
            int servo_mid = readDoubleFromFile(servo_mid_file);
            double servoduty_ns = (servo_duty/100) * servo.readPeriod() + servo_mid;

            servo.setDutyCycle(servoduty_ns);

            if(sign == 0)
            {
                for (int i = 0; i < 2; ++i)
                {
                    target_speed = readDoubleFromFile(speed_file);
                    double edcoder_speed = -motorController[i]->encoderSpeed();
                    double speed_error = target_speed - edcoder_speed;

                    SpeedPID.setPID(mortor_kp, mortor_ki, mortor_kd);
                    double duty_adjustment = SpeedPID.updatemortor(speed_error);

                    motorController[i]->updateduty(duty_adjustment);
                }
            }
        }
    }
    return 0;
}

std::string getCurrentTime()
{
    auto now = std::chrono::system_clock::now();
    auto in_time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d %X");
    return ss.str();
}
