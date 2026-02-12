#!/usr/bin/env bash
# 각 명령을 개별 터미널로 실행 (alias 사용 가능하도록 -i)

open_term() { gnome-terminal --title="$1" -- bash -ic "$2; exec bash"; }

open_term "APM Link" "ros2 launch mission apm.launch fcu_url:=/dev/ttyUSB0:57600"

sleep 3
open_term "Intel_D435" "cam_launch_2"
sleep 1
open_term "Yolo_Downward_Cam" "yolo_test"
sleep 1
open_term "rc_in"      "rc_in"
sleep 1
open_term "rc_out"     "rc_out"
sleep 1
open_term "battery"    "battery"
sleep 1
open_term "rel_alt"    "rel_alt"

