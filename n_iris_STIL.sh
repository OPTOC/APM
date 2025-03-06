#!/bin/bash

cd ArduCopter

# 获取循环次数（假设第一个参数是循环次数）
num_params=$1
extend=$2
# 遍历所有传入的参数
for ((i=0; i<num_params; i++))
do
    # 在新的终端窗口中运行命令
    xterm -hold -e "../Tools/autotest/sim_vehicle.py -f copter -I$i --sysid=$((i+1))"  $extend &
    sleep 3
done
