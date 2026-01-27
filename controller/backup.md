systemctl start ethercat
ethercat sl

find . -type f -print0 | xargs -0 touch

git push --force-with-lease origin



# CmakePresets
   "CMAKE_SYSTEM_NAME": "Linux",
                "CMAKE_SYSTEM_PROCESSOR": "aarch64",
                "CMAKE_SYSROOT": "/home/fan/software/wanghuo/sysroots/armv8a-ucas-linux",
                "CMAKE_C_COMPILER": "/home/fan/software/wanghuo/sysroots/x86_64-ucassdk-linux/usr/bin/aarch64-ucas-linux/aarch64-ucas-linux-gcc",
                "CMAKE_CXX_COMPILER": "/home/fan/software/wanghuo/sysroots/x86_64-ucassdk-linux/usr/bin/aarch64-ucas-linux/aarch64-ucas-linux-g++",
                "CMAKE_C_FLAGS": "-march=armv8-a+crc -fstack-protector-strong -O2 -D_FORTIFY_SOURCE=2 -Wformat -Wformat-security -Werror=format-security --sysroot=/home/fan/software/wanghuo/sysroots/armv8a-ucas-linux",
                "CMAKE_CXX_FLAGS": "-march=armv8-a+crc -fstack-protector-strong -O2 -D_FORTIFY_SOURCE=2 -Wformat -Wformat-security -Werror=format-security --sysroot=/home/fan/software/wanghuo/sysroots/armv8a-ucas-linux",
                "CMAKE_EXE_LINKER_FLAGS": "-Wl,-O1 -Wl,--hash-style=gnu -Wl,--as-needed -Wl,-z,relro,-z,now -Wl,-rpath-link,/home/root/software/boost_1.85.0_install/lib -Wl,-rpath-link,/home/root/software/console_bridge1.0.2_install/lib64",
                "CMAKE_MODULE_LINKER_FLAGS": "-Wl,-O1 -Wl,--hash-style=gnu -Wl,--as-needed -Wl,-z,relro,-z,now -Wl,-rpath-link,/home/root/software/boost_1.85.0_install/lib -Wl,-rpath-link,/home/root/software/console_bridge1.0.2_install/lib64",
                "CMAKE_SHARED_LINKER_FLAGS": "-Wl,-O1 -Wl,--hash-style=gnu -Wl,--as-needed -Wl,-z,relro,-z,now -Wl,-rpath-link,/home/root/software/boost_1.85.0_install/lib -Wl,-rpath-link,/home/root/software/console_bridge1.0.2_install/lib64",
                "CMAKE_PREFIX_PATH": "/home/root/software/boost_1.85.0_install;/home/root/software/console_bridge1.0.2_install;/home/root/software/urdfdom5.0.4_install",
                "CMAKE_FIND_ROOT_PATH": "/home/fan/software/wanghuo/sysroots/armv8a-ucas-linux",
                "CMAKE_FIND_ROOT_PATH_MODE_PROGRAM": "NEVER",
                "CMAKE_FIND_ROOT_PATH_MODE_LIBRARY": "ONLY",
                "CMAKE_FIND_ROOT_PATH_MODE_INCLUDE": "ONLY",
                "CMAKE_FIND_ROOT_PATH_MODE_PACKAGE": "ONLY",
                "CMAKE_AUTOUIC_EXECUTABLE": "/home/fan/software/wanghuo/sysroots/x86_64-ucassdk-linux/usr/bin/uic",
                "CMAKE_AUTOMOC_EXECUTABLE": "/home/fan/software/wanghuo/sysroots/x86_64-ucassdk-linux/usr/bin/moc",
                "CMAKE_AUTORCC_EXECUTABLE": "/home/fan/software/wanghuo/sysroots/x86_64-ucassdk-linux/usr/bin/rcc",
                "Qt5_DIR": "/home/root/software/qtbase5.15.7_install/lib/cmake/Qt5",
                "Qt5Core_DIR": "/home/root/software/qtbase5.15.7_install/lib/cmake/Qt5Core",
                "Qt5Widgets_DIR": "/home/root/software/qtbase5.15.7_install/lib/cmake/Qt5Widgets",
                "Qt5Gui_DIR": "/home/root/software/qtbase5.15.7_install/lib/cmake/Qt5Gui",
: ENV:
            // "ARCH": "arm64",
            // "CONFIG_SITE": "/home/fan/software/wanghuo/site-config-armv8a-ucas-linux",
            // "CROSS_COMPILE": "aarch64-ucas-linux-",
            // "LD_LIBRARY_PATH": "",
            // "OECORE_NATIVE_SYSROOT": "/home/fan/software/wanghuo/sysroots/x86_64-ucassdk-linux",
            // "OECORE_TARGET_ARCH": "aarch64",
            // "OECORE_TARGET_SYSROOT": "/home/fan/software/wanghuo/sysroots/armv8a-ucas-linux",
            // "SDKTARGETSYSROOT": "/home/fan/software/wanghuo/sysroots/armv8a-ucas-linux",
            // "PATH": "/home/fan/software/wanghuo/sysroots/x86_64-ucassdk-linux/usr/bin:/home/fan/software/wanghuo/sysroots/x86_64-ucassdk-linux/usr/sbin:/usr/bin:/bin:/usr/local/bin"
            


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