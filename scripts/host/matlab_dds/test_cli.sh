#!/bin/bash
set -eu
cd "$(dirname "$0")"
bash -n matlab-dds
./matlab-dds --help |grep -q 'Receive only'
reject() {
    if ./matlab-dds "$@" >/dev/null 2>&1; then return 1; else test "$?" = 2; fi
}
reject
reject 88
reject 88 abc
reject 88 5 /odom
reject 88 1 --peer
reject 88 1 'a/../b' nav_msgs/Odometry
reject 88 1 /odom 'nav_msgs/Odometry;exit'
reject 88 1 --resume
reject 88 1 --history --live-only
reject 88 1 --resume /missing/history.mat
reject 88 1 --peer 100.64.1.2 --peer 100.64.1.3
./matlab-dds --help |grep -q -- '--history'
./matlab-dds --help |grep -q -- '--resume'
echo 'CLI tests passed'
