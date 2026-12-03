"""03/12/2026 : complement d'apprentissage "balle mal localisee" pour la pince ENTONNOIR (validee le 03/12).

Demande de l'utilisateur : le robot ne sera jamais exactement au bon endroit (servos, suivi de ligne) ; apprendre au
reseau a prendre la balle sans connaitre precisement sa position. Meme methode que entrainer_mission.py (DAgger, memes
scenes, part du reseau final politique_finale.pt), avec 2 differences dans le simulateur rapide :
  - la balle est VUE avec une erreur constante pendant tout l'essai jusqu'a la prise : 0 a 8 mm (tirage uniforme),
    direction horizontale au hasard (l'expert, lui, connait la vraie position : il corrige le reseau) ;
    une fois la balle tenue, elle est vue a sa vraie place (l'ESP32 la fait suivre la pince) ;
  - prise reussie si la pince arrive a moins de 10 mm de la balle (pince entonnoir) au lieu de 6 mm.
Usage (ia_50cm) : OUVRIERS=5 nice -n 10 python3 -u -W ignore entrainer_tolerance.py [tours]   (~1 h 15 pour 5 tours)
Sortie : modeles/tolerance/politique_tolerance.pt (meilleur), mission.log, historique.json
Ensuite : python3 tolerance_pince.py 60 modeles/tolerance/politique_tolerance.pt  (comparaison avec le reseau final)
"""
import os
import sys

import numpy as np
import torch

ICI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ICI)
import sim_cinematique  # noqa: E402
import entrainer_mission as em  # noqa: E402
from expert import Expert  # noqa: E402
from politique import Reseau, observation  # noqa: E402

ERREUR_MAX = 0.008
TOLERANCE_ENTONNOIR = 0.010
em.DOSSIER = os.path.join(ICI, 'modeles', 'tolerance') + ('_rapide' if os.environ.get('RAPIDE') else '')   # journal : mission.log


class SimTolerance(sim_cinematique.SimReceptacles):
    biais = np.zeros(3)

    def reset(self, *a, **k):
        obs = super().reset(*a, **k)
        ang = self.rng.uniform(0, 2 * np.pi)
        self.biais = self.rng.uniform(0, ERREUR_MAX) * np.array([np.cos(ang), np.sin(ang), 0.0])
        return self.obs()

    def obs(self):
        vue = self.balle + (0 if self.tenue else self.biais) + self.rng.normal(0, sim_cinematique.BRUIT_VUE, 3)
        return observation(self.q, self.servo, vue, self.cible, self.outil(), self.grand)


def _init_ouvrier(poids):
    sim_cinematique.TOLERANCE_PRISE = TOLERANCE_ENTONNOIR
    torch.set_num_threads(1)
    em._sim = SimTolerance()
    em._expert = Expert(em._sim.cine)
    em._reseau = None
    if poids is not None:
        em._reseau = Reseau(cache=poids['couches.0.weight'].shape[0])
        em._reseau.load_state_dict(poids)
        em._reseau.eval()


em._init_ouvrier = _init_ouvrier

if __name__ == '__main__':
    em.main()
    m = os.path.join(em.DOSSIER, 'politique_mission.pt')
    if os.path.exists(m):
        os.replace(m, os.path.join(em.DOSSIER, 'politique_tolerance.pt'))
        print('meilleur reseau : modeles/tolerance/politique_tolerance.pt')
