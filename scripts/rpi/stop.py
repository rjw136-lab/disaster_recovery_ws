#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
=================================================================================================
Project: Disaster Recovery TurtleBot3 Burger System
File: stop.py
Description:
  재난구조로봇 올인원 원클릭 프로세스 종료 스크립트.
  같은 폴더의 stop_all.sh를 실행한다. 모든 노드를 끄고 정말 꺼졌는지 확인하며, 확인하지 못하면 1로 끝난다 (#124).
=================================================================================================
"""

import os
import subprocess
import sys

STOP_ALL = os.path.join(os.path.dirname(os.path.realpath(__file__)), "stop_all.sh")

if __name__ == '__main__':
    sys.exit(subprocess.call(["bash", STOP_ALL]))
