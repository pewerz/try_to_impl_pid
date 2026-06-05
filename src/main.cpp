#include "pid.hpp"
#include "../pid_testing_and_visualization/pid_test_utils.hpp"
#include "pid.cpp"
#include <cmath>

void testPID() {
    pid_config cfg;
    cfg.Kp = 1.0f;
    cfg.Ki = 0.0f;
    cfg.Kd = 0.0f;
    cfg.IntegralLimit = 5.0f;
    cfg.OutputLimit = 10.0f;

    PID pid(cfg);

    float setpoint = 1.0f;
    float measurement = 0.0f;
    float dt = 0.01f;
    int steps = 100;
    float converge_threshold = 0.0001f; 

    // 收集仿真数据（从初始值开始）
    std::vector<float> step_vec;
    std::vector<float> setpoint_vec;
    std::vector<float> measurement_vec;
    std::vector<float> output_vec;

    step_vec.push_back(0.0f);
    setpoint_vec.push_back(setpoint);
    measurement_vec.push_back(measurement);
    output_vec.push_back(0.0f);

    for (int i = 0; i < steps; ++i) {
        float output = pid.update(setpoint, measurement, dt);
        measurement += output;

        step_vec.push_back(static_cast<float>(i + 1));
        setpoint_vec.push_back(setpoint);
        measurement_vec.push_back(measurement);
        output_vec.push_back(output);

        // 提前收敛判断
        if (std::fabs(1.0 * (setpoint - measurement)/setpoint) < converge_threshold) {
            break;
        }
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

int main() {
    testPID();
    return 0;
}
