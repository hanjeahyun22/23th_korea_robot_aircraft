#!/usr/bin/env bash
open_term() { gnome-terminal --title="$1" -- bash -ic "$2; exec bash"; }

# 1) transition_test_real 먼저 실행
open_term "Transition Mission" "ros2 run mission transition_test_real"

# 2) 10초 후 FCU 연결
sleep 10
open_term "APM Link" "ros2 launch mission apm.launch fcu_url:=/dev/ttyUSB0:57600"

# 3) 3초 뒤 모니터링 동시 실행
sleep 3
#open_term "rc_in"      "rc_in"
#sleep 1
#open_term "rc_out"     "rc_out"
#sleep 1
open_term "accel"      "accel"
#sleep 1
#open_term "battery"    "battery"
sleep 1
open_term "rel_alt"    "rel_alt"
sleep 1
open_term "mode"       "mode"

