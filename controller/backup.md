systemctl start ethercat
ethercat sl

find . -type f -print0 | xargs -0 touch

git push --force-with-lease origin



# 可用，必须使用x86-64架构
"CMAKE_AUTOUIC_EXECUTABLE": "/home/fan/software/wanghuo/sysroots/x86_64-ucassdk-linux/usr/bin/uic",
"CMAKE_AUTOMOC_EXECUTABLE": "/home/fan/software/wanghuo/sysroots/x86_64-ucassdk-linux/usr/bin/moc",
"CMAKE_AUTORCC_EXECUTABLE": "/home/fan/software/wanghuo/sysroots/x86_64-ucassdk-linux/usr/bin/rcc",

# 不可用: ARM aarch64, AutoUic subprocess error, AutoMoc subprocess error
"CMAKE_AUTOUIC_EXECUTABLE": "/home/root/software/qtbase5.15.7_install/bin/uic",
"CMAKE_AUTOMOC_EXECUTABLE": "/home/root/software/qtbase5.15.7_install/bin/moc",
"CMAKE_AUTORCC_EXECUTABLE": "/home/root/software/qtbase5.15.7_install/bin/rcc",

# 不可用: symbolic link to qtchooser, AutoUic subprocess error, AutoMoc subprocess error
"CMAKE_AUTOUIC_EXECUTABLE": "/usr/bin/uic",
"CMAKE_AUTOMOC_EXECUTABLE": "/usr/bin/moc",
"CMAKE_AUTORCC_EXECUTABLE": "/usr/bin/rcc",

```cpp
cd your_workspace
cmake --list-presets
// 显示：
// Available configure presets:
// "armv8a-cross" - ARMv8a Cross Compile
mkdir build-armv8a && cd build-armv8a
cmake --preset=armv8a-cross ..
make -j
```

// const bool isThreadRunning() const { return controller_->isThreadRunning(); }

// const MODE currentControlMode() const { return controller_->currentControlMode(); }

// const bool setControlMode(MODE mode) const { return controller_->setControlMode(mode); }

// 4.关节力位混合运动(PT-J)(未实现)
// void runCycleJointMotion(std::function<Torques(const RobotState&, Duration)> control_callback,
//                          std::function<JointPositions(const RobotState&, Duration)> motion_generator_callback);

// 5.关节力速混合运动(VT-J)(未实现)
// void runCycleJointVelocities(std::function<Torques(const RobotState&, Duration)> control_callback,
//                              std::function<JointVelocities(const RobotState&, Duration)> vel_generator_callback);

// 6.末端目标位置运动(PP-E)(未实现)
// void runTargetEndEffectorMotion(const std::array<double, 16> o_t_ee_goal, const double vel);

// 7.末端周期位置运动(CSP-E)(未实现)
// void runCycleEndEffectorMotion(std::function<CartesianPose(const RobotState&, Duration)>
// motion_generator_callback);

// 8.末端周期速度运动(CSV-E)(未实现)
// void runCycleEndEffectorVelocities(
//     std::function<CartesianVelocities(const RobotState&, Duration)> vel_generator_callback);

// 9.末端力位混合运动(PT-E)(未实现)
// void runCycleEndEffectorMotion(std::function<Torques(const RobotState&, Duration)> control_callback,
//                                std::function<CartesianPose(const RobotState&, Duration)>
//                                motion_generator_callback);

// 10.末端力速混合运动(VT-E)(未实现)
// void runCycleEndEffectorVelocities(
//     std::function<Torques(const RobotState&, Duration)> control_callback,
//     std::function<CartesianVelocities(const RobotState&, Duration)> vel_generator_callback);

// 关节导纳
// void runJointAdmittance();