#!/usr/bin/env python3
"""Convenience wrapper: write BIG letters Y M H with the BT5 robotic arm."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from draw_shapes import run_cli

if __name__ == "__main__":
    run_cli("ymh")
