#!/bin/bash
# Regenere la CAO de la pince compacte (pieces/, impression/, json, vues) depuis WSL :  wsl bash cao.sh
cd "$(dirname "$0")"
nice -n 10 ~/venv_cao/bin/python pince_compacte.py 2>&1 | tee pince_compacte.log
echo FIN
