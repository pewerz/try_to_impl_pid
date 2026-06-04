#include "pid.hpp"
#include "pid_testing_and_visualization/pid_test_utils.hpp"
#include <cmath>

// 需要实现的 update 函数
float PID::update(float setpoint, float measurement, float dt) {
    float error = setpoint - measurement;

    // 比例项
    float p_out = config_.Kp * error;

    // 积分项（含限幅）
    integral_ += error * dt;
    integral_ = std::clamp(integral_, -config_.IntegralLimit, config_.IntegralLimit);
    float i_out = config_.Ki * integral_;

    // 微分项
    float derivative = (error - prev_error_) / dt;
    float d_out = config_.Kd * derivative;

    prev_error_ = error;

    // 输出限幅
    float output = p_out + i_out + d_out;
    output = std::clamp(output, -config_.OutputLimit, config_.OutputLimit);

    return output;
}

int main() {
    testPID();
    return 0;
}
