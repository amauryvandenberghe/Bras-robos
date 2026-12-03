"""03/12 : la pince "entonnoir" vaut-elle le coup ? Reseau actuel (politique_finale.pt) dans le simulateur rapide, balle vue
avec une erreur constante de E mm (direction horizontale au hasard, comme tolerance_vision.py), pour 2 pinces :
  actuelle  : prise si l'outil est a moins de 6 mm de la balle (TOLERANCE_PRISE, cale sur Gazebo)
  entonnoir : prise jusqu'a 10 mm (capture estimee de la CAO du 03/12 : +-10 mm a l'ouverture, +-8 mm le long des axes)
Usage (WSL, ia_50cm) : nice -n 10 python3 tolerance_pince.py [n essais par niveau] [modele, defaut politique_finale.pt]"""
import multiprocessing
import os
import sys
import torch

ICI = os.path.expanduser('~/ros2_ws/src/mon_bras_robot/ia_50cm')
sys.path.insert(0, ICI)
import tolerance_vision as tv  # noqa: E402
import sim_cinematique  # noqa: E402

ERREURS_MM = (0, 3, 5, 8, 10)
PINCES = (('actuelle 6 mm', 0.006), ('entonnoir 10 mm', 0.010))


def _init(poids, tol):
    sim_cinematique.TOLERANCE_PRISE = tol
    tv._init(poids)


if __name__ == '__main__':
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 60
    modele = sys.argv[2] if len(sys.argv) > 2 else os.path.join(ICI, 'modeles', 'politique_finale.pt')
    poids = torch.load(modele)
    print('modele :', modele, flush=True)
    lignes = []
    for nom, tol in PINCES:
        taches = [(30_000_000 + i, e) for e in ERREURS_MM for i in range(n)]
        with multiprocessing.get_context('spawn').Pool(5, initializer=_init, initargs=(poids, tol)) as pool:
            res = pool.map(tv._essai, taches, chunksize=2)
        for e in ERREURS_MM:
            r = [x for ee, x in res if ee == e]
            echecs = {k: r.count(k) for k in set(r) if k != 'reussite'}
            lignes.append(f'pince {nom} | erreur {e} mm : {100 * r.count("reussite") / len(r):.0f} % deposees ({len(r)}) {echecs}')
            print(lignes[-1], flush=True)
    sortie = os.path.join(ICI, 'modeles', 'tolerance_pince_' + os.path.basename(modele)[:-3] + '.txt')
    open(sortie, 'w').write(modele + '\n' + '\n'.join(lignes) + '\n')
    print('FINI')
