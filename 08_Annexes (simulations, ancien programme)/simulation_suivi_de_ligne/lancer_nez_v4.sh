#!/bin/bash
cd "$(dirname "$0")" && LS=160.6 VOIE=156.5 nice -n 10 python3 etude_nez.py 2>&1 | tee etude_nez_v4.log
