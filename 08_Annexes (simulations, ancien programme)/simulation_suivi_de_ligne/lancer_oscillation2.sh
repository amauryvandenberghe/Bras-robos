#!/bin/bash
# 04/12 : 2e serie (oscillation 1-8 Hz, lissage adaptatif, anti-zigzag automatique). Resultats : etude_oscillation2.log
cd "$(dirname "$0")"
nice -n 10 python3 -u etude_oscillation.py 2 2>&1 | tee etude_oscillation2.log
