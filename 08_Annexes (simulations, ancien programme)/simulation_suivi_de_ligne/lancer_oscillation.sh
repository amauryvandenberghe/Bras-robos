#!/bin/bash
# 04/12 : etude du zigzag du suivi de ligne (robot actuel). Resultats : etude_oscillation.log
cd "$(dirname "$0")"
nice -n 10 python3 -u etude_oscillation.py 2>&1 | tee etude_oscillation.log
