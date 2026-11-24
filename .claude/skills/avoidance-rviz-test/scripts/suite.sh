#!/bin/bash
# Avoidance test suite - one summary line per case. Run inside table_sim_jazzy
# with the matching sim config up (see SKILL.md):
#   default : normal launch (opponent brakes too, beacon estimate)
#   hostile : launched with sim_file:=/tmp/sim_nobrake.yaml (opponent never brakes)
#   lidar   : hostile sim + opponent_node restarted with use_beacon:=false
# usage: suite.sh default|hostile|lidar
source /opt/ros/jazzy/setup.bash; source /ws/install/setup.bash
run() { # name gx gy dur phases [pre=px:py]
  out=$(python3 /tmp/avcase.py "$@" 2>&1 | grep -v "^\[INFO")
  gap=$(echo "$out" | grep -o "min edge gap [-0-9.]*" | awk '{print $4}')
  con=$(echo "$out" | grep -o "contacts us=[0-9]*" | cut -d= -f2)
  nav=$(echo "$out" | grep -o "nav=[^ ]* [^ (]*" | head -1)
  at=$(echo "$out" | grep -o "at [0-9.]*s  final" | awk '{print $2}')
  fin=$(echo "$out" | grep -o "final us([0-9.,]*)")
  w=$(echo "$out" | grep -o "loop-rate warnings: [0-9]*" | awk '{print $3}')
  printf "%-22s gap %6s  contacts %s  %-18s %-6s %-20s warn %s\n" "$1" "$gap" "$con" "$nav" "$at" "$fin" "$w"
  sleep 1
}
case $1 in
default)
  run head_on 2.4 1.0 20 "0:-0.4:0"
  run diagonal 2.4 0.3 20 "2.4:-0.3:-0.3,8:0:0"
  run crossing 2.4 1.0 20 "0.3:0:-0.4,4.5:0:0" pre=1.4:1.8
  run park_near_goal 1.5 1.0 20 "0:-0.4:0,2.0:0:0"
  run stop_reverse 2.4 1.0 20 "0:-0.5:0,2.2:0:0,3.2:0.4:0,6:0:0"
  for pred in true false; do
    ros2 param set /controller_server FollowPath.opponent_prediction_enabled $pred >/dev/null
    for v in 0.2 0.4 0.6 0.8; do run "sweep_v${v}_pred_${pred}" 2.4 1.0 20 "0:-$v:0"; done
  done
  ros2 param set /controller_server FollowPath.opponent_prediction_enabled true >/dev/null ;;
hostile)
  run H_diagonal 2.4 0.3 20 "2.4:-0.3:-0.3,8:0:0"
  run H_crossing 2.4 1.0 20 "0.3:0:-0.4,4.5:0:0" pre=1.4:1.8
  run H_head_on_v0.6 2.4 1.0 20 "0:-0.6:0"
  run H_head_on_v0.8 2.4 1.0 20 "0:-0.8:0" ;;
lidar)
  run L_head_on_v0.4 2.4 1.0 20 "0:-0.4:0"
  run L_head_on_v0.8 2.4 1.0 20 "0:-0.8:0"
  run L_crossing 2.4 1.0 20 "0.3:0:-0.4,4.5:0:0" pre=1.4:1.8 ;;
*) echo "usage: $0 default|hostile|lidar"; exit 1 ;;
esac
