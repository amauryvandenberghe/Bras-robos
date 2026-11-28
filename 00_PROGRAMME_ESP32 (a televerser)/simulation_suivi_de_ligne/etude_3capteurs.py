"""29/11/2026 : retour au robot ACTUEL avec ses 3 capteurs en ligne (27 / 15 / 34) : quel ecartement et quel PID ?
L'utilisateur les a ecartes a ~22 mm (estime sur photo) ; on compare a 13, 15,2 et 18 mm (cartes de 14,1 mm : 15,2 = cote a cote).
Meme simulateur que le programme (sim_ligne2 : servo a 50 Hz, retard, zone morte ; barycentre 'bary2' comme estimer()).
Trajets : 0,30 et 0,45 m/s x 2 modeles de capteur x servo normal / lent x rayons 230 et 200 mm = 16 par reglage.
Usage : python3 etude_3capteurs.py   (resultats : etude_3capteurs.log)
"""
import itertools
import sys
from multiprocessing import Pool

import numpy as np

sys.path.insert(0, '.')
import sim_ligne2 as S

A0 = 39.8
LENT = dict(sv_retard=0.04, sv_tau=0.08, sv_vmax=250.0)


def evaluer(args):
    p, pid = args
    kp, ki, kd, tau = pid
    capt = [(A0, p), (A0, 0.0), (A0, -p)]
    res = []
    for v in (0.30, 0.45):
        P = dict(S.P_DEFAUT, loi='pid', avant_seul=True, kp=kp, ki=ki, kd=kd, tau=tau, vitesse_servo=257.0, v_max=255.0, v_min=255.0, v255_estime=v)
        for m in ('etroite', 'large'):
            for sv in ({}, LENT):
                for r in (230.0, 200.0):
                    conf = dict(n=3, pas=p, h=8.0, methode='bary2', avant_seul=True, modele=m, capteurs=capt, **sv)
                    x = S.simuler(conf, P, 10, r, v, tmax=90.0)
                    x['v'] = v
                    res.append(x)
    ok = sum(x['ok'] for x in res)
    d = dict(p=p, pid=pid, ok=ok, n=len(res), rms=float(np.mean([x['rms'] for x in res])), emax=float(max(x['emax'] for x in res)),
             servo=float(np.mean([x['vit_servo'] for x in res])), pertes=float(np.mean([x['pertes'] for x in res])),
             progres=float(np.mean([x['progres'] for x in res])),
             rms045=float(np.mean([x['rms'] for x in res if x['v'] == 0.45])))
    d['score'] = (1000 - 500 * d['progres'] - 10 * ok) if ok < len(res) else d['rms'] + d['servo'] / 50 + 0.5 * d['pertes'] + 0.05 * d['emax']
    return d


if __name__ == '__main__':
    ecarts = (13.0, 15.2, 18.0, 22.0)
    pids = list(itertools.product((1.0, 1.3, 1.6, 2.0, 2.5, 3.5), (0.0, 1.0, 2.0), (0.03, 0.06), (0.06, 0.1)))
    taches = [(p, pid) for p in ecarts for pid in pids]
    print('%d ecartements x %d PID x 16 trajets' % (len(ecarts), len(pids)), flush=True)
    with Pool(5) as pool:
        out = pool.map(evaluer, taches, chunksize=2)
    for p in ecarts:
        rs = sorted([d for d in out if d['p'] == p], key=lambda d: d['score'])
        print('\n=== ecart %.1f mm entre capteurs voisins : 3 meilleurs PID (kp, ki, kd, tau) ===' % p)
        for d in rs[:3]:
            print('  %2d/%2d  ecart RMS %4.1f mm (a 0,45 m/s %4.1f)  max %5.1f  servo %4.0f deg/s  pertes de ligne %5.1f  PID %s' % (
                d['ok'], d['n'], d['rms'], d['rms045'], d['emax'], d['servo'], d['pertes'], d['pid']))
        a = [d for d in rs if d['pid'] == (1.3, 2.0, 0.06, 0.1)]
        if a:
            d = a[0]
            print('  reglage actuel du robot (1,3 2 ~0,05 0,1) : %2d/%2d  RMS %4.1f  servo %4.0f  pertes %5.1f' % (d['ok'], d['n'], d['rms'], d['servo'], d['pertes']))
