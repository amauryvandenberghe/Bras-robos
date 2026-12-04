#!/bin/bash
# 04/12 : vibrations du kart quand le bras bouge (mission simulee). Resultats : sim_vibrations.log, vibrations_mission.png
cd "$(dirname "$0")"
nice -n 10 ~/venv_cao/bin/python -u sim_vibrations.py "$@" 2>&1 | tee sim_vibrations.log
