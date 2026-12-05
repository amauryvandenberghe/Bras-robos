"""01/12/2026 : kart v3 final (V 15/30 5/12, capteurs a L 166,6 mm) : jusqu'ou peut-on RELEVER les capteurs ?
Hauteur des elements au-dessus du sol h = 8 (actuel), 10, 12, 14, 16 mm ; cas PESSIMISTE d'etude_pessimiste ; 18 trajets.
ATTENTION : la tache vue par le capteur (sigma_tache) et la baisse du signal avec la hauteur (amplitude, maximum a 3 mm) sont des
HYPOTHESES du simulateur (sim_ligne2.py), pas des mesures : a verifier avec la commande L sur le vrai capteur.
Usage : python3 etude_kart_H.py   (resultats : etude_kart_H.log)
"""
import itertools
import sys
from multiprocessing import Pool

sys.path.insert(0, '.')
import sim_ligne2 as S
import etude_complete as E
import etude_robustesse as R

PESSIMISTE = dict(desaccord=0.10, seuil=0.25, retard=4, tau=0.15)
L, GEO = 166.6, (15.2, 30.4, 5.0, 12.0)
HS = (8.0, 10.0, 12.0, 14.0, 16.0)
PIDS = list(itertools.product((0.008, 0.015, 0.025), (0.0,), (0.002, 0.004), (1.0, 2.0)))
_sig, _amp = S.sigma_tache, S.amplitude


def tache(a):
    h, v, pid = a
    S.sigma_tache = lambda hh, m: _sig(h, m)          # R.kart demande la hauteur 8 : on lui donne h
    S.amplitude = lambda hh: _amp(h)
    b1, b2, r1, r2 = GEO
    R.L = L
    R.CAPT = [(L - r2, b2), (L - r1, b1), (L, 0.0), (L - r1, -b1), (L - r2, -b2)]
    r = E.bilan([R.kart(pid, v, g, ra, m, **PESSIMISTE) for g in E.GRAINES2 for ra in E.RAYONS for m in E.MODELES])
    r.update(robot='kart', geo='h %.0f mm' % h, L=L, v=v, pid=pid)
    return r


if __name__ == '__main__':
    vs = (0.8, 1.0)
    taches = [(h, v, p) for h in HS for v in vs for p in PIDS]
    print('%d hauteurs x %d vitesses x %d PID, 18 trajets (cas pessimiste), L %.1f' % (len(HS), len(vs), len(PIDS), L), flush=True)
    with Pool(5) as pool:
        res = pool.map(tache, taches, chunksize=2)
    for v in vs:
        print('\n=== %.2f m/s : meilleur reglage pour chaque hauteur (signal relatif : amplitude du modele) ===' % v)
        for h in HS:
            r = E.meilleurs([x for x in res if x['v'] == v and x['geo'] == 'h %.0f mm' % h], 1)[0]
            print('signal %4.2f  ' % _amp(h) + E.ligne(r).replace('kart    ', ''))
