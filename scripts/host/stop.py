#!/usr/bin/env python3
"""
Convenience script to stop all Disaster Recovery robot and host processes.
"""
import os
import sys
import subprocess

START = os.path.join(os.path.dirname(os.path.realpath(__file__)), "start.py")     # not a copy from before #124

if __name__ == "__main__":
    sys.exit(subprocess.call([sys.executable, START, "--stop"] + sys.argv[1:]))
