#!/bin/bash

echo "Forcing total shutdown of all previous simulation layers..."
pkill -f renode 2>/dev/null
pkill -f Renode.exe 2>/dev/null
killall -9 mono 2>/dev/null
pkill -9 -f renode; pkill -9 -f mono; sudo fuser -k 5555/tcp 4444/tcp 2003/tcp 2002/tcp 2001/tcp 2005/tcp 2>/dev/null
# ---------------------------------------------------------------------
# RESUME STARTUP
# ---------------------------------------------------------------------
# 1. Launch Renode FIRST (Let it run through its scripts and the 3-second sleep)
#echo "Launching Renode Board 1 Simulation..."
#renode /home/josh/Documents/USRI_2026/test_multiboard_2.resc &

echo "Launching Renode Board 2 Simulation..."
renode /home/josh/Documents/USRI_2026/test_multiboard_2.resc &

