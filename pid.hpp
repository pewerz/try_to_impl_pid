#pragma once

#include <algorithm>
#include <cmath>
#include "pid_testing_and_visualization/pid_test_utils.hpp"
struct pid_config {
    float Kp;            // 比例系数
    float Ki;            // 积分系数
    float Kd;            // 微分系数
    float IntegralLimit; // 积分限幅
    float OutputLimit;   // 输出限幅
};

class PID {
public:
    PID(const pid_config& config)
        : config_(config), prev_error_(0.0f), integral_(0.0f) {}

    void setConfig(const pid_config& config) {
        config_ = config;
    }

    float update(float setpoint, float measurement, float dt = 0.01f);

private:
    pid_config config_; 
    float prev_error_;    
    float integral_;      
};

inline void testPID() {
    pid_config cfg;
    cfg.Kp = 1.0f;
    cfg.Ki = 0.1f;
    cfg.Kd = 0.05f;
    cfg.IntegralLimit = 5.0f;
    cfg.OutputLimit = 10.0f;

    PID pid(cfg);

    float setpoint = 1.0f;
    float measurement = 0.0f;
    float dt = 0.1f;
    int steps = 100;

    // 收集仿真数据
    std::vector<float> step_vec;
    std::vector<float> setpoint_vec;
    std::vector<float> measurement_vec;
    std::vector<float> output_vec;

    for (int i = 0; i < steps; ++i) {
        float output = pid.update(setpoint, measurement, dt);
        measurement += output * dt;

        step_vec.push_back(static_cast<float>(i));
        setpoint_vec.push_back(setpoint);
        measurement_vec.push_back(measurement);
        output_vec.push_back(output);
    }

    float final_error = std::fabs(setpoint - measurement);

    // 生成图表 HTML
    generatePlotHTML(step_vec, setpoint_vec, measurement_vec, output_vec,
                     cfg.Kp, cfg.Ki, cfg.Kd, final_error);

    // setConfig 测试
    pid_config cfg2;
    cfg2.Kp = 2.0f;
    cfg2.Ki = 0.0f;
    cfg2.Kd = 0.0f;
    cfg2.IntegralLimit = 0.0f;
    cfg2.OutputLimit = 5.0f;

    pid.setConfig(cfg2);
    float test_out = pid.update(setpoint, measurement, dt);
}