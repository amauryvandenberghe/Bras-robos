"""SUITE (V2) : paire 1 aussi EN TRAVERS (seule la carte du milieu est le long du robot) : la roulette se rapproche, L 136 au lieu de 141.
29/11/2026 : kart, capteurs PLUS EN V et le plus en avant possible (roulette passee derriere les capteurs, demande de l'utilisateur).
5 capteurs : milieu en pointe a L de l'essieu, paire 1 a +-b1 en retrait r1, paire 2 a +-b2 en retrait r2.
Cas PESSIMISTE d'etude_pessimiste (moteurs lents 150 ms, 20 ms de retard, 10 % d'ecart, seuil 0,25 m/s) : c'est lui qui departage.
18 trajets par reglage (3 rayons x 2 modeles x 3 tirages), 0,8 et 1 m/s, petite grille de PID.
Usage : python3 etude_kart_V.py   (resultats : etude_kart_V2.log)
"""
import itertools
import sys
from multiprocessing import Pool

sys.path.insert(0, '.')
import etude_complete as E
import etude_robustesse as R

PESSIMISTE = dict(desaccord=0.10, seuil=0.25, retard=4, tau=0.15)
GEOS = {'V travers (15/30, 4/20)': (15.2, 30.4, 4.0, 20.0),
        'V travers (15/30, 6/22)': (15.2, 30.4, 6.0, 22.0),
        'V travers (15/33, 3/19)': (15.2, 33.2, 3.0, 19.0)}
LS = (136.0, 141.0)
PIDS = list(itertools.product((0.008, 0.015, 0.025), (0.0,), (0.002, 0.004), (1.0, 2.0)))


def capteurs(L, g):
    b1, b2, r1, r2 = g
    return [(L - r2, b2), (L - r1, b1), (L, 0.0), (L - r1, -b1), (L - r2, -b2)]


def tache(a):
    nom, L, v, pid = a
    R.L = L
    R.CAPT = capteurs(L, GEOS[nom])
    r = E.bilan([R.kart(pid, v, g, ra, m, **PESSIMISTE) for g in E.GRAINES2 for ra in E.RAYONS for m in E.MODELES])
    r.update(robot='kart', geo=nom, L=L, v=v, pid=pid)
    return r


if __name__ == '__main__':
    vs = (0.8, 1.0)
    taches = [(g, L, v, p) for g in GEOS for L in LS for v in vs for p in PIDS]
    print('%d geometries x %d distances x %d vitesses x %d PID, 18 trajets chacun (cas pessimiste)' % (len(GEOS), len(LS), len(vs), len(PIDS)), flush=True)
    with Pool(5) as pool:
        res = pool.map(tache, taches, chunksize=2)
    for v in vs:
        print('\n=== %.2f m/s : meilleur reglage de chaque disposition ===' % v)
        lignes = []
        for g in GEOS:
            for L in LS:
                lignes.append(E.meilleurs([r for r in res if r['v'] == v and r['geo'] == g and r['L'] == L], 1)[0])
        for r in sorted(lignes, key=E.cle):
            print(E.ligne(r).replace('kart    ', ''))
