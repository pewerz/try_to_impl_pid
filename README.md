# try_to_impl_pid
# 这是一个尝试实现 PID 控制器的项目，你只需要实现 src/pid.cpp 中的 update 函数,然后对src/main.cpp 中的cfg对象进行参数调节即可。
# 运行后会生成一个可视化html文件，可以用来检查你的实现与调参是否正确
# 项目结构
- pid.hpp: PID 控制器的头文件
- pid.cpp: PID 控制器的实现文件
- test.cpp : PID 测试工具的实现文件
- pid_test_utils.hpp: PID 测试工具可视化的头文件
- pid_test_utils.cpp: PID 测试工具可视化的实现文件
- main.cpp: 主程序，用于测试 PID 控制器
- pid_testing_and_visualization: 子模块，包含 PID 可视化代码