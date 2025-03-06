#!/bin/bash

# 查找包含 "/Tools/autotest/sim_vehicle.py -f" 的进程并杀死
ps aux | grep '/Tools/autotest/sim_vehicle.py -f' | grep -v 'grep' | awk '{print $2}' | while read pid; do
    if [ -z "$pid" ]; then
        continue
    fi
    
    # 杀死进程
    echo "正在终止进程 $pid..."
    kill $pid
    if [ $? -eq 0 ]; then
        echo "进程 $pid 已被终止"
    else
        echo "无法终止进程 $pid"
    fi
done

# 查找包含 "ArduCopter -name ArduCopter -T ArduCopter -hold -e" 的进程并杀死
ps aux | grep 'ArduCopter -name ArduCopter -T ArduCopter -hold -e' | grep -v 'grep' | awk '{print $2}' | while read pid; do
    if [ -z "$pid" ]; then
        continue
    fi
    
    # 杀死进程
    echo "正在终止进程 $pid..."
    kill $pid
    if [ $? -eq 0 ]; then
        echo "进程 $pid 已被终止"
    else
        echo "无法终止进程 $pid"
    fi
done

# 查找包含 "ArduCopter -name ArduCopter -T ArduCopter -hold -e" 的进程并杀死
ps aux | grep 'ArduPlane -name ArduPlane -T ArduPlane -hold -e' | grep -v 'grep' | awk '{print $2}' | while read pid; do
    if [ -z "$pid" ]; then
        continue
    fi
    
    # 杀死进程
    echo "正在终止进程 $pid..."
    kill $pid
    if [ $? -eq 0 ]; then
        echo "进程 $pid 已被终止"
    else
        echo "无法终止进程 $pid"
    fi
done



