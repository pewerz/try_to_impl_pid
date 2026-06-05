#include "pid.cpp"
#include "pid.hpp"
#include "../pid_testing_and_visualization/pid_test_utils.hpp"
#include <cmath>

void testPID() {
    pid_config cfg;
    cfg.Kp = 5.0f;
    cfg.Ki = 0.0f;
    cfg.Kd = 0.0f;

    PID pid(cfg);

    float setpoint = 50.0f;
    float measurement = 0.0f;  // 位置
    float velocity = 0.0f;      // 速度
    float dt = 0.01f;
    int steps = 500;
    constexpr float R  = 0.8f;    // 电枢电阻 (Ω)
    constexpr float Kt = 0.3f;    // 转矩常数 (N·m/A)
    constexpr float Ke = 0.3f;    // 反电动势常数 (V·s/rad)
    constexpr float J  = 0.02f;   // 转动惯量 (kg·m²)
    constexpr float B  = 0.05f;   // 粘性摩擦系数 (N·m·s/rad)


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

        // 电机物理模型:
        //   电枢电流: i = (u - Ke*ω) / R
        //   电磁转矩: T = Kt*i
        //   角加速度: dω/dt = (T - B*ω) / J
        //   位置积分: dθ/dt = ω
        float back_emf = Ke * velocity;
        float current = (output - back_emf) / R;
        float torque = Kt * current;
        float friction = B * velocity;
        velocity += (torque - friction) / J * dt;
        measurement += velocity * dt;

        step_vec.push_back(static_cast<float>(i + 1));
        setpoint_vec.push_back(setpoint);
        measurement_vec.push_back(measurement);
        output_vec.push_back(output);

        // 提前收敛判断
        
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

    pid.setConfig(cfg2);
    float test_out = pid.update(setpoint, measurement, dt);
}

int main() {
    testPID();
    return 0;
}