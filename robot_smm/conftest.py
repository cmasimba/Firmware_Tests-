"""
Pytest configuration for robot_smm tests.
Adds robot_smm directory to Python path so tests can import useful_files module.
"""
import sys
import os

# Add the robot_smm directory to sys.path so that useful_files can be imported
robot_smm_dir = os.path.dirname(os.path.abspath(__file__))
if robot_smm_dir not in sys.path:
    sys.path.insert(0, robot_smm_dir)
