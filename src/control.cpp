#include "control.h"
#include "vl53l0x.hpp"
#include "GPIO.h"
#include <iostream>
#include <chrono>

MotorController *motorController[2] = {nullptr, nullptr};
GPIO mortorEN(73);
static PIDController BrakePID(2.0, 0.5, 1.0, 0.0, INCREMENTAL, 100.0);

int target = 0;
double last_duty = 0;
int target_stop_speed = 0;

const int TRACK_WIDTH = 900;
const int BARRIER_WIDTH = 400;
const int BARRIER_GAP = 900;
const int OBSTACLE_DISTANCE = 700;
const int AVOIDANCE_DURATION = 800;
const int AVOIDANCE_SPEED = 6;
const int TURN_ANGLE = 6;
const int AVOIDANCE_COOLDOWN = 30000; // 避障冷静期 30 秒

enum AvoidanceState {
    NO_AVOIDANCE,
    DETECTING,
    BACKING,
    TURNING,
    COMPLETED
};

static AvoidanceState avoidance_state = NO_AVOIDANCE;
static std::chrono::steady_clock::time_point avoidance_start_time;
static std::chrono::steady_clock::time_point avoidance_cooldown_start = std::chrono::steady_clock::now() - std::chrono::hours(1);
static int last_barrier_position = 0;

void ControlInit()
{
    mortorEN.setDirection("out");
    mortorEN.setValue(1);

    const int pwmchip[2] = {8, 8};
    const int pwmnum[2] = {2, 1};
    const int gpioNum[2] = {12, 13};
    const int encoder_pwmchip[2] = {0, 3};
    const int encoder_gpioNum[2] = {75, 72};
    const int encoder_dir[2] = {1, -1};
    const unsigned int duty_cycle_ns = 0;
    const unsigned int period_ns = 100000;

    target = readDoubleFromFile(target_file);

    for (int i = 0; i < 2; ++i)
    {
        motorController[i] = new MotorController(pwmchip[i], pwmnum[i], gpioNum[i], period_ns, duty_cycle_ns,
                                               mortor_kp, mortor_ki, mortor_kd, target,
                                               encoder_pwmchip[i], encoder_gpioNum[i], encoder_dir[i]);
    }
}

void DetermineBarrierPosition() {
    last_barrier_position = (last_barrier_position == 1) ? -1 : 1;
}

void AvoidObstacle() {
    auto current_time = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - avoidance_start_time).count();

    switch (avoidance_state)
    {
        case DETECTING:
            DetermineBarrierPosition();
            avoidance_state = BACKING;
            avoidance_start_time = current_time;
            break;

        case BACKING:
            if (elapsed < AVOIDANCE_DURATION / 3)
            {
                motorController[0]->updateduty(-AVOIDANCE_SPEED);
                motorController[1]->updateduty(-AVOIDANCE_SPEED);
            } else {
                avoidance_state = TURNING;
                avoidance_start_time = current_time;
            }
            break;

        case TURNING:
            if (elapsed < AVOIDANCE_DURATION * 2 / 3)
            {
                if (last_barrier_position == -1)
                {
                    motorController[0]->updateduty(AVOIDANCE_SPEED + TURN_ANGLE);
                    motorController[1]->updateduty(AVOIDANCE_SPEED - TURN_ANGLE);
                } else
                {
                    motorController[0]->updateduty(AVOIDANCE_SPEED - TURN_ANGLE);
                    motorController[1]->updateduty(AVOIDANCE_SPEED + TURN_ANGLE);
                }
            } else
            {
                avoidance_state = COMPLETED;
            }
            break;

        case COMPLETED:
            if (elapsed > AVOIDANCE_DURATION) {
                avoidance_state = NO_AVOIDANCE;
                avoidance_cooldown_start = std::chrono::steady_clock::now();
            }
            break;

        default:
            break;
    }
}

void ControlMain()
{
    static int print_count = 0;
    if (++print_count >= 100) {
        std::cout << "latest_range_mm : " << latest_range_mm << std::endl;
        print_count = 0;
    }

    if (latest_range_mm > 0 && latest_range_mm < OBSTACLE_DISTANCE)
    {
        auto now = std::chrono::steady_clock::now();
        auto cooldown_elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - avoidance_cooldown_start).count();

        if (avoidance_state == NO_AVOIDANCE && cooldown_elapsed > AVOIDANCE_COOLDOWN) {
            avoidance_state = DETECTING;
            avoidance_start_time = now;
        }
    }

    if (avoidance_state != NO_AVOIDANCE)
    {
        AvoidObstacle();
    }
    else if (readFlag(start_file))
    {
        if(sign == 1)
        {
            target_stop_speed = 0;
            for (int i = 0; i < 2; ++i)
            {
                double edcoder_speed = -motorController[i]->encoderSpeed();
                double speed_error = target_stop_speed - edcoder_speed;

                BrakePID.setPID(stop_kp, stop_ki, stop_kd);
                double duty_stop = BrakePID.updatemortor(speed_error);

                motorController[i]->updateduty(duty_stop);
            }
        }
    }
    else {
        for (int i = 0; i < 2; ++i) {
            motorController[i]->updateduty(0);
        }
        mortorEN.setValue(0);
    }
}

void ControlExit()
{
    for (int i = 0; i < 2; ++i) {
        delete motorController[i];
        std::cout << "motor" << i << "deleted\n";
    }
    mortorEN.setValue(0);
}

void motorcontrol()
{
    motorController[0]->updateSpeed();
    motorController[1]->updateSpeed();
}

double Turn_Out_Filter(float turn_out)
{
  float Turn_Out_Filtered = 0;

  static float Pre1_Error[6] = {SERVO_MID_DUTY ,SERVO_MID_DUTY ,SERVO_MID_DUTY ,SERVO_MID_DUTY ,SERVO_MID_DUTY ,SERVO_MID_DUTY};
  Pre1_Error[5] = Pre1_Error[4];
  Pre1_Error[4] = Pre1_Error[3];
  Pre1_Error[3] = Pre1_Error[2];
  Pre1_Error[2] = Pre1_Error[1];
  Pre1_Error[1] = Pre1_Error[0];
  Pre1_Error[0] = turn_out;
  Turn_Out_Filtered = Pre1_Error[0]*0.2+Pre1_Error[1]*0.2+Pre1_Error[2]*0.2+Pre1_Error[3]*0.2+Pre1_Error[4]*0.1+Pre1_Error[5]*0.1;
  return Turn_Out_Filtered;
}
