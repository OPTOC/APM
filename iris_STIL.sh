#! /bin/sh

sleep 1
gazebo --verbose /home/zjh/APM/ardupilot_gazebo/worlds/iris_ardupilot.world &
sleep 1
cd ArduCopter
../Tools/autotest/sim_vehicle.py -f gazebo-iris --console --map 
