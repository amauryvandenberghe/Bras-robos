"""05/12/2026 : PRISE SIMULEE de la PINCE COMPACTE, comparee a la pince VERSION FINALE (coquille relevee de 6 mm).

Meme methode et meme scene que 04_Simulation_Gazebo/bras_50cm/sim_prise.py (serie 2) : balle de 23 mm sur son anneau, ecarts de
-10 a +10 mm en travers et le long de la reglette, erreur de hauteur h de -8 a +4 mm (h < 0 : pince trop BASSE, bras affaisse),
reglette droite ou tournee de 15 deg ; quasi statique sans frottement ; reussite = balle tenue par les 2 machoires a moins de 6 mm
du centre du berceau, sans toucher reglette, sol ni balles voisines, sans se poser sur la balle ni la coincer.
Seule difference avec sim_prise.py : chaque pince a ses propres pivots (la compacte les a 2 fois plus pres de la balle).
Usage (WSL) : ~/venv_cao/bin/python sim_prise_compacte.py  -> sim_prise_compacte.log (copie de l'ecran), .png, profils_*.png
"""
import os
import sys
from multiprocessing import Pool

import numpy as np

ICI = os.path.dirname(os.path.abspath(__file__))
BRAS = os.path.expanduser('~/ros2_ws/src/mon_bras_robot/bras_50cm')
sys.path.insert(0, BRAS)
sys.path.insert(0, ICI)
sys.argv = sys.argv[:1] + ['2']                 # sim_prise lit la serie dans la ligne de commande : hauteurs de la serie 2
import sim_prise as SP                          # noqa: E402

SP.STL = os.path.expanduser('~/sim_prise_compacte_stl')
GEOS = {}


def construire():
    import cadquery as cq
    import cao_bras as C
    import pince_compacte as PC
    os.makedirs(SP.STL, exist_ok=True)
    for f in os.listdir(SP.STL):
        os.remove(os.path.join(SP.STL, f))
    variantes = [
        ('VERSION FINALE (coquilles 31 mm, pivots a 45 mm)', C._machoire_plan_coquille, (-C.DEMI_ENTRAXE, C.DEMI_ENTRAXE), 0.0, (0.50,)),
        ('COMPACTE (coquilles 25 mm, pivots a 25 mm)', PC.machoire_plan, (PC.E1, PC.E2), PC.NP, (0.50, 0.75, 1.00)),
        ('COMPACTE, coquilles 31 mm', lambda k: PC.machoire_plan(k, l_s=15.5), (PC.E1, PC.E2), PC.NP, (0.75,)),
    ]
    info = {}
    for i, (nom, f, ex, n_piv, ouvs) in enumerate(variantes):
        vols = []
        for k in (1, 2):
            s = f(k).translate(cq.Vector(0, -n_piv, 0))       # sim_prise fait tourner les machoires autour de (ex, 0)
            vols.append(s.Volume())
            cq.exporters.export(cq.Workplane().add(s), os.path.join(SP.STL, 'p%d_%d.stl' % (i, k)), tolerance=0.05, angularTolerance=0.2)
        info[nom] = dict(i=i, volume=sum(vols) / 1000.0, releve=C.COQ_RELEVE, ouvertures=ouvs)
        GEOS[i] = dict(ex=ex, balle=np.array([C.BALLE_E, C.BALLE_N - n_piv, -C.BALLE_S]))
    return info


def essai(args):
    SP.GEO = GEOS[args[0]]
    return SP.essai(args)


def bas(i, phi):
    SP.GEO = GEOS[i]
    return SP.bas_machoires(i, phi, GEOS[i])


if __name__ == '__main__':
    info = construire()
    SP.init(GEOS[0])
    noms = sorted(info, key=lambda n: info[n]['i'])
    print('Pinces : ' + ' ; '.join('%s %.1f cm3 (les 2 machoires)' % (n, info[n]['volume']) for n in noms), flush=True)
    for n in noms:
        i = info[n]['i']
        SP.GEO = GEOS[i]
        P = np.vstack([SP.points(i, 1, 0.0), SP.points(i, 2, 0.0)])
        print('  %-48s bout : %4.1f mm du sol fermee, au plus bas %4.1f en s\'ouvrant jusqu\'a 1 rad ; largeur fermee %4.1f x %4.1f mm' % (
            n, bas(i, 0.0), min(bas(i, p) for p in np.arange(0.0, 1.01, 0.05)), np.ptp(P[:, 0]), np.ptp(P[:, 2])), flush=True)
    lignes = [(n, ouv) for n in noms for ouv in info[n]['ouvertures']]
    taches = [(info[n]['i'], info[n]['releve'], ouv, dx, dz, h, ang) for n, ouv in lignes for h in SP.HAUTEURS
              for ang in ((0, 15) if h == 0 else (0,)) for dx in SP.GRILLE_X for dz in SP.GRILLE_Z]
    print('%d essais...' % len(taches), flush=True)
    with Pool(5, initializer=SP.init, initargs=(GEOS[0],)) as pool:
        res = pool.map(essai, taches, chunksize=4)
    print('\nReussite selon l erreur de hauteur h de la pince (h < 0 : trop BASSE ; ecarts -10 a +10 mm en travers et le long) :')
    for n, ouv in lignes:
        i = info[n]['i']
        R_ = [r for r in res if r['i'] == i and r['ouv'] == ouv]
        lig = ' '.join('h%+d:%3.0f%%' % (h, 100.0 * np.mean([r['ok'] for r in R_ if r['h'] == h and r['ang'] == 0])) for h in SP.HAUTEURS)
        echec = lambda cle: 100.0 * np.mean([(r[cle] > 0.3) if not isinstance(r[cle], bool) else r[cle] for r in R_])
        print('  %-48s ouverture %.2f rad | %s | moyenne %3.0f %% | reglette tournee 15 deg (h 0) %3.0f %% | touche reglette %3.0f %%, '
              'sol %3.0f %%, se pose sur la balle %3.0f %%, coince %3.0f %%' % (
                  n, ouv, lig, 100.0 * np.mean([r['ok'] for r in R_ if r['ang'] == 0]),
                  100.0 * np.mean([r['ok'] for r in R_ if r['ang'] == 15]), echec('reg'), echec('sol'), echec('sur_balle'), echec('coince')),
              flush=True)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(len(lignes), len(SP.HAUTEURS), figsize=(2.1 * len(SP.HAUTEURS), 1.9 * len(lignes)), squeeze=False)
    for a, (n, ouv) in enumerate(lignes):
        i = info[n]['i']
        for b, h in enumerate(SP.HAUTEURS):
            ax = axs[a][b]
            for r in res:
                if r['i'] == i and r['ouv'] == ouv and r['h'] == h and r['ang'] == 0:
                    coul = ('tab:green' if r['ok'] else 'tab:red' if (r['reg'] > 0.3 or r['sol'] > 0.3) else
                            'tab:purple' if (r['sur_balle'] or r['coince']) else 'tab:orange')
                    ax.add_patch(plt.Rectangle((r['dx'] - 1.4, r['dz'] - 2.3), 2.8, 4.6, color=coul))
            ax.set_xlim(-12, 12); ax.set_ylim(-12.5, 12.5); ax.set_aspect('equal'); ax.tick_params(labelsize=6)
            if a == 0:
                ax.set_title('trop %s de %d mm' % ('basse' if h < 0 else 'haute', abs(h)) if h else 'hauteur prevue', fontsize=8)
            if b == 0:
                ax.set_ylabel('%s\n%.2f rad\nle long (mm)' % (n.split(' (')[0].split(',')[0] + (' 31' if '31 mm' in n and 'COMPACTE' in n else ''), ouv), fontsize=6.5)
            if a == len(lignes) - 1:
                ax.set_xlabel('en travers (mm)', fontsize=7)
    fig.suptitle('Prise simulee : vert = prise ; rouge = touche reglette/sol ; violet = se pose sur la balle ou la coince ; orange = ratee',
                 fontsize=9)
    fig.tight_layout(); fig.savefig(os.path.join(ICI, 'sim_prise_compacte.png'), dpi=90)
    for n in noms:
        i = info[n]['i']
        SP.GEO = GEOS[i]
        SP.profils([n], info, GEOS[i], os.path.join(ICI, 'profil_%d.png' % i))
    print('Images : sim_prise_compacte.png, profil_0.png (version finale), profil_1.png (compacte), profil_2.png')
