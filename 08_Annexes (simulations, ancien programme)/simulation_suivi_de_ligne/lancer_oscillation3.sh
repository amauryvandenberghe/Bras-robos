#!/bin/bash
# 04/12 : 3e serie (lissage adaptatif + vitesse du servo adaptative). Resultats : etude_oscillation3.log
cd "$(dirname "$0")"
nice -n 10 python3 -u etude_oscillation.py 3 2>&1 | tee etude_oscillation3.log
