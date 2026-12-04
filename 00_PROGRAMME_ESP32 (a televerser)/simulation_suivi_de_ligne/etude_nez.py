"""04/12/2026 : LONGUEUR DU NEZ DU KART (distance essieu -> capteurs), facon suiveurs de ligne de competition.
Differences avec etude_kart_L.py (29/11) :
  - rayons du REGLEMENT (mini 200 mm, p. 4) : 200 / 230 / 260 (avant 170 / 200 / 230 : 170 est interdit, et avec L > 170
    la pointe ne peut geometriquement pas rester sur un cercle de 170 -> L 176 « decrochait » a cause de ce rayon) ;
  - echec = la POINTE (capteur du milieu) a plus de 45 mm de la ligne pendant 0,3 s, ou ligne perdue 1,5 s.
    Avant : l'ESSIEU a plus de 45 mm. Or un robot a long nez coupe l'interieur du virage avec l'essieu
    (R - racine(R^2 - L^2) : 89 mm pour L 166 dans un virage de 200), c'est normal et ce n'est pas une sortie de ligne.
    On garde l'ecart de l'essieu pour information (il compte pour poser le bras au bon endroit en ligne droite).
  - meme cas PESSIMISTE (moteurs lents 150 ms, 20 ms de retard, 10 % d'ecart entre moteurs, seuil 0,25 m/s).
Usage : python3 etude_nez.py   (resultats : etude_nez.log)
"""
import itertools
import math
import os
import random
import sys
from multiprocessing import Pool

import numpy as np

sys.path.insert(0, '.')
import sim_ligne2 as S
import sim_differentiel as D
import etude_complete as E

PESSIMISTE = dict(desaccord=0.10, seuil=0.25, retard=4, tau=0.15)
RAYONS = (200.0, 230.0, 260.0)
GEO = (15.2, 30.4, 5.0, 12.0)              # V retenu le 29/11 : b1, b2, r1, r2
LS = tuple(float(v) for v in os.environ.get('LS', '146,156,166,176,186').split(','))
VOIE = float(os.environ.get('VOIE', 136.0))     # 04/12 : kart v4 = 156,5 (voie elargie)
VS = (0.8, 1.0, 1.2)
PIDS = list(itertools.product((0.012, 0.018, 0.025, 0.035), (0.0, 0.02), (0.001, 0.002, 0.004), (0.5, 1.0, 2.0)))


def capteurs(L):
    b1, b2, r1, r2 = GEO
    return [(L - r2, b2), (L - r1, b1), (L, 0.0), (L - r1, -b1), (L - r2, -b2)]


def kart(pid, v, graine, rayon, modele, L, desaccord, seuil, retard, tau, voie=None, tmax=60.0):
    voie = VOIE if voie is None else voie
    CAPT = capteurs(L)
    kp, ki, kd, k_lent = pid
    rnd = random.Random(graine * 7919 + int(rayon))
    pts, arbre = S.get_piste(rayon); npts = len(pts)
    sig = S.sigma_tache(8.0, modele); amp = S.amplitude(8.0)
    nrnd = np.random.default_rng(graine)
    gains = 1.0 + 0.05 * nrnd.standard_normal(len(CAPT))
    sgn = 1 if rnd.random() < 0.5 else -1
    g_mot = (1.0 + sgn * desaccord / 2, 1.0 - sgn * desaccord / 2)
    bruit_n = 18.0 / (3000.0 * amp)
    est = S.Estimateur(CAPT, 'bary2'); dt = 0.005
    e0 = rnd.uniform(-6, 6); psi = math.radians(rnd.uniform(-5, 5))
    x, y = float(pts[0][0]) + 100.0 - L, float(pts[0][1]) + e0
    vl = vr = 0.0; I = 0.0; e_prec = 0.0; Dd = 0.0; cote = 1; t_vue = 0.0; vu_prec = True; pertes = 0
    t = 0.0; idx = 0; hors = 0.0; err_axe = []; err_pte = []; ok = False; v_cmd = 0.0; file_cmd = [(0.0, 0.0)] * max(1, retard)
    roue_int_min = 9.9
    while t < tmax:
        c, s = math.cos(psi), math.sin(psi)
        q = np.array([(x + a * c - b * s, y + a * s + b * c) for a, b in CAPT])
        dist, _ = arbre.query(q)
        n = np.clip(gains * S.F(dist, sig) + bruit_n * nrnd.standard_normal(len(CAPT)), 0.0, 1.0)
        vu, e = est(n)
        if vu:
            t_vue = t
            if abs(e) > 4.0:
                cote = 1 if e > 0 else -1
            if not vu_prec:
                e_prec = e
            Dd += ((e - e_prec) / dt - Dd) * (1.0 - math.exp(-dt / 0.02)); e_prec = e
            brut = kp * e + ki * I + kd * Dd
            if abs(brut) < 1.0 or brut * e < 0:
                I += e * dt
            dv = kp * e + ki * I + kd * Dd
        else:
            dv = 0.6 * cote
            if t - t_vue > 1.5:
                break
        if not vu and vu_prec:
            pertes += 1
        vu_prec = vu
        dv = max(-1.0, min(1.0, dv))
        vc = v / (1.0 + k_lent * abs(dv) / max(v, 1e-3))
        v_cmd = min(vc, v_cmd + 2.0 * dt) if vc > v_cmd else vc
        file_cmd.append((v_cmd - dv / 2, v_cmd + dv / 2)); appl = file_cmd.pop(0)
        for k, cm in enumerate(appl):
            cm = 0.0 if abs(cm) < seuil else cm * g_mot[k]
            w = vl if k == 0 else vr
            dw = max(-D.ACC_MAX * dt, min(D.ACC_MAX * dt, (cm - w) * (1.0 - math.exp(-dt / tau))))
            if k == 0:
                vl += dw
            else:
                vr += dw
        vm = (vl + vr) / 2 * 1000.0
        if vm > 300.0:
            roue_int_min = min(roue_int_min, min(vl, vr) / (vm / 1000.0))
        psi += (vr - vl) * 1000.0 / voie * dt
        x += vm * math.cos(psi) * dt; y += vm * math.sin(psi) * dt; t += dt
        de, j = arbre.query((x, y))
        if abs(j - idx) < 400:
            idx = max(idx, j)
        err_axe.append(de)
        dp, jc = arbre.query((x + L * math.cos(psi), y + L * math.sin(psi)))
        err_pte.append(dp)
        if dp > 45.0:                       # c'est la POINTE qui doit rester sur la ligne
            hors += dt
            if hors > 0.3:
                break
        else:
            hors = 0.0
        if idx >= npts - 10 or (jc >= npts - 10 and abs(jc - idx) < 400 + int(L)):
            ok = True; t += L / 1000.0 / max(vm / 1000.0, 0.05); break
    ea = np.array(err_axe) if err_axe else np.zeros(1)
    ep = np.array(err_pte) if err_pte else np.zeros(1)
    return dict(ok=ok, temps=t, progres=idx / npts, rms=float(np.sqrt((ep ** 2).mean())), emax=float(ep.max()),
                rms_axe=float(np.sqrt((ea ** 2).mean())), max_axe=float(ea.max()), pertes=pertes, roue_int=roue_int_min)


def tache(a):
    L, v, pid = a
    rs = [kart(pid, v, g, ra, m, L, **PESSIMISTE) for g in E.GRAINES2 for ra in RAYONS for m in E.MODELES]
    r = E.bilan(rs)
    r.update(robot='kart', geo='V', L=L, v=v, pid=pid, rms_axe=float(np.mean([x['rms_axe'] for x in rs])),
             max_axe=float(max(x['max_axe'] for x in rs)), roue_int=float(min(x['roue_int'] for x in rs)))
    return r


if __name__ == '__main__':
    taches = [(L, v, p) for L in LS for v in VS for p in PIDS]
    print('%d distances x %d vitesses x %d PID, %d trajets chacun (rayons %s, cas pessimiste)' % (
        len(LS), len(VS), len(PIDS), len(E.GRAINES2) * len(RAYONS) * len(E.MODELES), RAYONS), flush=True)
    with Pool(5) as pool:
        res = pool.map(tache, taches, chunksize=2)
    for v in VS:
        print('\n=== %.2f m/s : meilleur reglage pour chaque longueur de nez ===' % v)
        for L in LS:
            b = E.meilleurs([r for r in res if r['v'] == v and r['L'] == L], 1)[0]
            print('L %3.0f | %2d/%2d  temps %5.2f s  pointe RMS %5.1f max %5.1f | essieu RMS %5.1f max %5.1f | pertes %4.1f | roue int. mini %4.2f v | %s' % (
                L, b['ok'], b['n'], b['temps'], b['rms'], b['emax'], b['rms_axe'], b['max_axe'], b['pertes'], b['roue_int'], b['pid']))
