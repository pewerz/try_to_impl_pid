#include "pid.cpp"
#include "pid.hpp"
#include "test.cpp"
#include "../pid_testing_and_visualization/pid_test_utils.hpp"
#include <cmath>

pid_config cfg{
    // PID 参数 (可调)
    0.0f,   // 比例系数
    0.0f,   // 积分系数
    0.0f   // 微分系数
};

int main() {
    testPID(cfg);
    return 0;
}
