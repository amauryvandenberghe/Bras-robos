#!/bin/bash
# Regenere la pince compacte puis lance la simulation de prise (WSL). Ecrit pince_compacte.log et sim_prise_compacte.log.
cd "$(dirname "$0")"
nice -n 10 ~/venv_cao/bin/python pince_compacte.py 2>&1 | grep -v '^$' | tee pince_compacte.log
nice -n 10 ~/venv_cao/bin/python sim_prise_compacte.py 2>&1 | tee sim_prise_compacte.log
echo FIN
