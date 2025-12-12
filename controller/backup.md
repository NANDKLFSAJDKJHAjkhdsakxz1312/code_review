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