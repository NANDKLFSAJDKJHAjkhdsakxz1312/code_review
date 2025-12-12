#!/bin/bash
# 获取脚本所在绝对路径
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"

# 请求管理员权限并执行操作
pkexec env DISPLAY=$DISPLAY XAUTHORITY=$XAUTHORITY bash -c '
    # 停止EtherCAT服务
    ethercatctl stop
    sleep 1
    
    # 启动EtherCAT服务
    ethercatctl start
    sleep 1
    
    # 运行主程序（使用绝对路径）
    "$0/build/ws_ZDL_EC_MoveCapture"
' "$SCRIPT_DIR"
