#! /bin/sh

sleep 1
gazebo --verbose /home/zjh/APM/ardupilot_gazebo/worlds/zephyr_ardupilot_demo.world &
sleep 1
cd ArduPlane
../Tools/autotest/sim_vehicle.py -f gazebo-zephyr --console --map -I0
