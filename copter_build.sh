#! /bin/bash

if [ "$1" = "F405" ]; then
    ./waf configure --board SpeedyBeeF405WING plane $2
elif [ "$1" = "6C" ]; then
    ./waf configure --board Pixhawk6C plane $2
elif [ "$1" = "V5" ]; then
    ./waf configure --board CUAVv5 plane $2
elif [ "$1" = "MTK" ]; then
    ./waf configure --board MatekH743 plane $2
elif [ "$1" = "F405V2" ]; then
    ./waf configure --board SpeedyBeeF405WINGV2 plane $2
elif [ "$1" = "CF405V2" ]; then
    ./waf configure --board CoreWingF405WingV2 plane $2
else
    echo "Unknown board: $1"
    exit 1
fi