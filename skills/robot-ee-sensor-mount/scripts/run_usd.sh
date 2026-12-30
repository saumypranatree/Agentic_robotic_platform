#!/bin/bash
# Run a python script with the USD libraries (pxr) from Isaac Sim's extension cache: no app, no GPU.
# Use inside the sim container:  docker exec agentic_robotics-isaac-sim-1 <this file> <script.py> [args]
D=$(ls -d /isaac-sim/extscache/omni.usd.libs*/ | head -1)
PYTHONPATH=$D LD_LIBRARY_PATH=$D/bin:$LD_LIBRARY_PATH exec /isaac-sim/python.sh "$@"
