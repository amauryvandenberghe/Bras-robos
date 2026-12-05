"""04/12/2026 : OSCILLATION (ZIGZAG) DU SUIVI DE LIGNE du robot ACTUEL (roue directrice + servo, 4 capteurs en V sur le bloc de
direction, qui tournent avec la roue). Reproduit pas_suivi() de bras_robot.ino tel que televerse le 03/12, avec les reglages de
l'appli lus sur l'ESP32 le 03/12 au soir (R 1.2 1.4 0 0.15 100 0.80 0.50 35 20 0.50 50 170 60 300 0 0 100 0.12), puis essaie des
modifications du CODE qui gardent les memes cases dans l'application.

Robot, piste, capteurs, servo : ceux de sim_ligne2 (geometrie SolidWorks du 22/11, servo rafraichi a 50 Hz avec retard et zone morte,
2 modeles de tache optique, bruit, etalonnage imparfait), servo normal ET servo lent (etude_fleche.LENT).
Vitesse : PWM 170 (v255 0,5 dans l'appli -> toujours au plafond pwm_max), vitesse reelle inconnue : 2 hypotheses (v255 reel 0,5 et 0,8).
Mesures : zigzag = ecart-type du braquage REEL de la roue une fois enlevee sa moyenne glissante sur 0,5 s (deg) ; frequence du zigzag ;
  ecart RMS du contact de la roue (mm) ; temps ; trajets reussis.
Usage : python3 etude_oscillation.py   (resultats : etude_oscillation.log)
"""
import math
import random
import sys
from multiprocessing import Pool

import numpy as np

sys.path.insert(0, '.')
import sim_ligne2 as S
import etude_fleche as EF

CAPT = EF.capteurs(7.6, 19.5, 5.5, 8.0)        # [(a devant le pivot, b + = gauche)] : (31.8, 19.5) (39.8, 7.6) ...
A_CAPT = 37.0                                  # distance moyenne pivot -> capteurs (mm), ponderee vers les interieurs
APPLI = dict(kp=1.2, ki=1.4, kd=0.0, tau=0.15, vit_servo=100.0, v_max=0.80, v_min=0.50, braq_lent=35.0, ecart_lent=20.0,
             v255=0.50, braq_max=50.0, pwm_max=170.0, pwm_mini=60.0, coup_ms=300.0, zone=0.0, loi=0.0, braq_perdu=100.0, v_perdu=0.12)
RAYONS = (200.0, 230.0, 260.0)
MODELES = ('etroite', 'large')
SERVOS = ({}, EF.LENT)
GRAINES = (1, 2)
V255_REELS = (0.5, 0.8)


class Programme:
    """pas_suivi() de bras_robot.ino (CONFIG_CAPTEURS 4). Conventions de la simulation : e et braquage + = a GAUCHE.
    Options (modifications du code a l'essai) :
      aw_vit  : l'integrale ne grossit plus quand le servo est limite par vit_servo (anti-emballement sur la VITESSE, pas
                seulement sur la butee)
      i_lent  : l'integrale integre l'ecart MOYEN (filtre 0,4 s) : elle suit les virages, pas le zigzag
      pred    : (0..1) l'ecart utilise tient compte du braquage DEMANDE mais pas encore fait par le servo (capteurs sur la roue :
                quand la roue aura tourne, les capteurs auront bouge de A x sin(braquage))
      modele  : position de la ligne par ajustement d'un modele de reponse des capteurs au lieu du barycentre
      zone    : zone douce (mm) imposee
      lp_e    : filtre de l'ecart (s) avant le PID
      euro    : lissage ADAPTATIF (filtre « 1 euro ») : au repos, le lissage de l'appli ; quand la consigne bouge franchement
                (virage), le filtre s'ouvre (euro = Hz ajoutes par deg/s de variation) -> moins de retard, meme anti-tremblement
      osc     : anti-zigzag automatique : si le braquage oscille (bande 0,7-6 Hz) de plus de osc degres en moyenne, P et D
                baissent (jusqu'a 40 %), puis remontent doucement quand ca se calme"""

    def __init__(self, R, opt):
        self.R = R; self.o = opt
        self.b = np.array([c[1] for c in CAPT])
        self.est_modele = S.Estimateur(CAPT, 'modele') if opt.get('modele') else None
        self.noir = np.zeros(len(CAPT), bool)
        self.braq = self.braq_envoye = self.braq_est = self.braq_f = self.braq_moy = 0.0
        self.v_cmd = self.v_est = 0.0
        self.integ = self.e_prec = self.deriv = 0.0
        self.e_moy = 0.0; self.e_f = 0.0
        self.cote = 1; self.pertes = 0; self.vu_prec = True; self.t_vue = 0.0; self.t_servo = -1.0
        self.demarre = False; self.t_depart = 0.0; self.arret = False; self.frein = False; self.e = 0.0
        self.g = 1.0; self.bp1 = self.bp2 = self.env = 0.0; self.cible_prec = 0.0; self.euro_dx = 0.0

    def estimer(self, n):
        self.noir = np.where(self.noir, n >= 0.35, n >= 0.5)
        vu = bool(self.noir.any())
        w = np.clip((n - 0.2) / 0.8, 0.0, 1.0)
        if not vu or w.sum() <= 0:
            return False, self.e
        if self.est_modele is not None:
            return True, self.est_modele(n)[1]
        return True, float((self.b * w).sum() / w.sum())

    def pwm_pour(self, v):
        R = self.R
        return 0.0 if v <= 0 else min(R['pwm_max'], round(R['pwm_mini'] + v / R['v255'] * (255 - R['pwm_mini'])))

    def pas(self, t, dt, n):
        R, o = self.R, self.o
        vu, e = self.estimer(n)
        if not self.demarre:
            if not vu:
                return 0.0, 0.0, False
            self.demarre = True; self.t_vue = t; self.t_depart = t
        if vu:
            self.e = e
            if o.get('pred'):
                e = e - o['pred'] * A_CAPT * (math.sin(math.radians(self.braq)) - math.sin(math.radians(self.braq_est)))
            if o.get('lp_e'):
                self.e_f += (e - self.e_f) * (1.0 - math.exp(-dt / o['lp_e'])); e = self.e_f
            self.t_vue = t
            if abs(e) > 4.0:
                self.cote = 1 if e > 0 else -1
            if not self.vu_prec:
                self.e_prec = e
            self.deriv += ((e - self.e_prec) / dt - self.deriv) * (1.0 - math.exp(-dt / 0.02)); self.e_prec = e
            self.e_moy += (e - self.e_moy) * (1.0 - math.exp(-dt / 0.4))
            zone = o.get('zone', R['zone'])
            ae = abs(e)
            e_p = e * ae / zone if (zone > 0 and ae < zone) else e
            e_i = self.e_moy if o.get('i_lent') else e
            pid = R['kp'] * e_p + R['ki'] * self.integ + R['kd'] * self.deriv
            bloque = abs(pid) >= R['braq_max'] and pid * e_i > 0
            if o.get('aw_vit') and getattr(self, 'limite', 0) * e_i > 0:
                bloque = True
            if not bloque:
                self.integ += e_i * dt
            if R['ki'] > 0:
                lim = R['braq_max'] / R['ki']; self.integ = max(-lim, min(lim, self.integ))
            cible = self.g * (R['kp'] * e_p + R['kd'] * self.deriv) + R['ki'] * self.integ
            if o.get('osc'):
                self.bp1 += (cible - self.bp1) * (1.0 - math.exp(-dt / 0.025))
                self.bp2 += (cible - self.bp2) * (1.0 - math.exp(-dt / 0.25))
                self.env += (abs(self.bp1 - self.bp2) - self.env) * (1.0 - math.exp(-dt / 0.5))
                self.g = max(0.4, self.g - 0.8 * dt) if self.env > o['osc'] else min(1.0, self.g + 0.2 * dt)
        else:
            cible = R['braq_max'] * R['braq_perdu'] / 100.0 * self.cote
            if t - self.t_vue > 1.5:
                self.arret = True
                return 0.0, 0.0, False
        if not vu and self.vu_prec:
            self.pertes += 1
        self.vu_prec = vu
        cible = max(-R['braq_max'], min(R['braq_max'], cible))
        tau = R['tau']
        if o.get('euro') or o.get('vit_ad'):
            self.euro_dx += ((cible - self.cible_prec) / dt - self.euro_dx) * (1.0 - math.exp(-dt / 0.05))
        if o.get('euro'):
            tau = 1.0 / (2.0 * math.pi * (1.0 / (2.0 * math.pi * R['tau']) + o['euro'] * abs(self.euro_dx)))
        self.cible_prec = cible
        d = (cible - self.braq) * (1.0 - math.exp(-dt / tau))
        lim = R['vit_servo'] * dt
        if o.get('vit_ad'):                  # vitesse du servo adaptative : la limite suit la vitesse de la consigne
            lim = max(lim, o['vit_ad'] * abs(self.euro_dx) * dt)
        self.limite = (1 if d > lim else -1) if abs(d) > lim else 0
        self.braq += max(-lim, min(lim, d))
        if t - self.t_servo >= 0.0199:
            self.t_servo = t; self.braq_envoye = self.braq
        de = (self.braq_envoye - self.braq_est) * (1.0 - math.exp(-dt / 0.05))
        self.braq_est += max(-350.0 * dt, min(350.0 * dt, de))
        self.braq_f += (self.braq_est - self.braq_f) * (1.0 - math.exp(-dt / 0.08))
        self.braq_moy += (self.braq_est - self.braq_moy) * (1.0 - math.exp(-dt / 0.4))
        if vu:
            if R['loi'] >= 0.5:
                gene = abs(self.braq_moy) / R['braq_lent'] + abs(self.e) / R['ecart_lent']
            else:
                gene = abs(self.braq_f) / R['braq_lent'] + abs(self.e) / R['ecart_lent'] + 0.3
            vc = R['v_max'] - (R['v_max'] - R['v_min']) * min(1.0, gene)
        else:
            vc = R['v_perdu']
        self.v_cmd = min(vc, self.v_cmd + 2.5 * dt) if vc > self.v_cmd else vc
        self.frein = self.v_est > self.v_cmd + 0.08
        self.v_est += (self.v_cmd - self.v_est) * (1.0 - math.exp(-dt / (0.05 if self.frein else 0.15)))
        if t - self.t_depart < R['coup_ms'] / 1000.0:
            return self.braq_envoye, R['pwm_max'], False
        return self.braq_envoye, self.pwm_pour(self.v_cmd), self.frein


def simuler(R, opt, graine, rayon, modele, servo, v255_reel, tmax=60.0):
    rnd = random.Random(graine * 31 + int(rayon))
    pts, arbre = S.get_piste(rayon); npts = len(pts)
    sig = S.sigma_tache(8.0, modele); amp = S.amplitude(8.0)
    nrnd = np.random.default_rng(graine * 1000 + int(rayon))
    gains = 1.0 + 0.05 * nrnd.standard_normal(len(CAPT))
    bruit_n = 18.0 / (3000.0 * amp)
    prog = Programme(R, opt)
    v255r = v255_reel * (1.0 + rnd.gauss(0, 0.05))
    dt = 0.005
    e0 = rnd.uniform(-6, 6); c0 = math.radians(rnd.uniform(-5, 5))
    x, y = float(pts[0][0]) + 100.0 - S.S_PIVOT, float(pts[0][1]) + e0
    psi = c0; v = 0.0; sv = 0.0
    file_cmd = [0.0] * max(1, int(round(servo.get('sv_retard', 0.005) / 0.005)))
    t = 0.0; idx = 0; hors = 0.0; errs = []; braqs = []; ok = False
    while t < tmax:
        c, s = math.cos(psi), math.sin(psi)
        pxv, pyv = x + S.S_PIVOT * c, y + S.S_PIVOT * s
        pb = psi + math.radians(sv); cb, sb = math.cos(pb), math.sin(pb)
        q = np.array([(pxv + a * cb - b * sb, pyv + a * sb + b * cb) for a, b in CAPT])
        dist, _ = arbre.query(q)
        n = np.clip(gains * S.F(dist, sig) + bruit_n * nrnd.standard_normal(len(CAPT)), 0.0, 1.0)
        cmd, pwm, frein = prog.pas(t, dt, n)
        if prog.arret:
            break
        sc = file_cmd.pop(0); file_cmd.append(cmd)
        if abs(sc - sv) > 0.4:
            dsv = (sc - sv) * (1 - math.exp(-dt / servo.get('sv_tau', 0.04)))
            vm = servo.get('sv_vmax', 350.0)
            sv += max(-vm * dt, min(vm * dt, dsv))
        vcible = v255r * 1000.0 * max(0.0, (pwm - 60.0) / 195.0) if prog.demarre else 0.0
        v += (vcible - v) * (1 - math.exp(-dt / (0.05 if (frein and v > vcible) else 0.15)))
        dl = math.radians(sv)
        psi += v * math.sin(dl) / S.L_EMP * dt
        x += v * math.cos(dl) * math.cos(psi) * dt; y += v * math.cos(dl) * math.sin(psi) * dt
        t += dt
        fx, fy = x + S.L_EMP * math.cos(psi), y + S.L_EMP * math.sin(psi)
        de, j = arbre.query((fx, fy))
        if abs(j - idx) < 400:
            idx = max(idx, j)
        errs.append(de); braqs.append(sv)
        if de > 45.0:
            hors += dt
            if hors > 0.3:
                break
        else:
            hors = 0.0
        if idx >= npts - 10:
            ok = True
            break
    b = np.array(braqs) if braqs else np.zeros(10)
    k = 100                                                   # 0,5 s
    hp = b[k:] - np.convolve(b, np.ones(k) / k, mode='valid')[:-1] if len(b) > 2 * k else np.zeros(10)
    hp = hp[200:] if len(hp) > 400 else hp                    # sans le depart
    sgn = np.signbit(hp - 0.0)
    passages = int(np.count_nonzero(sgn[1:] != sgn[:-1]))
    e = np.array(errs) if errs else np.zeros(1)
    # oscillation proprement dite : braquage reel filtre passe-bande 1-8 Hz (RMS, deg) et sa frequence dominante
    osc, fosc = 0.0, 0.0
    if len(b) > 800:
        bb = b[400:] - b[400:].mean()
        F = np.fft.rfft(bb * np.hanning(len(bb))); f = np.fft.rfftfreq(len(bb), dt)
        bande = (f >= 1.0) & (f <= 8.0)
        F2 = np.where(bande, np.fft.rfft(bb), 0.0)
        osc = float(np.fft.irfft(F2, len(bb)).std())
        fosc = float(f[bande][np.argmax(np.abs(F[bande]))])
    return dict(ok=ok, temps=t, progres=idx / npts, rms=float(np.sqrt((e ** 2).mean())), emax=float(e.max()),
                zz=float(hp.std()), freq=passages / 2.0 / max(len(hp) * dt, 1e-3), pertes=prog.pertes, osc=osc, fosc=fosc)


def tache(a):
    nom, R, opt = a
    res = [simuler(R, opt, g, ra, m, sv, v5) for g in GRAINES for ra in RAYONS for m in MODELES for sv in SERVOS for v5 in V255_REELS]
    out = dict(nom=nom, ok=sum(r['ok'] for r in res), n=len(res))
    for k in ('temps', 'rms', 'emax', 'zz', 'freq', 'pertes', 'osc', 'fosc'):
        out[k] = float(np.mean([r[k] for r in res]))
    for v5 in V255_REELS:   # zigzag selon la vitesse reelle
        i = V255_REELS.index(v5)
        out['zz%d' % i] = float(np.mean([r['zz'] for j, r in enumerate(res) if j % len(V255_REELS) == i]))
        out['osc%d' % i] = float(np.mean([r['osc'] for j, r in enumerate(res) if j % len(V255_REELS) == i]))
    return out


def ligne(r):
    if ESSAIS2:
        return '%-50s | %2d/%2d | oscillation 1-8 Hz %4.1f deg (lent %4.1f / rapide %4.1f) a %3.1f Hz | zigzag %4.1f | ecart RMS %4.1f max %4.1f | pertes %4.1f | %5.1f s' % (
            r['nom'], r['ok'], r['n'], r['osc'], r['osc0'], r['osc1'], r['fosc'], r['zz'], r['rms'], r['emax'], r['pertes'], r['temps'])
    return '%-58s | %2d/%2d  zigzag %4.1f deg (lent %4.1f / rapide %4.1f) %4.1f Hz | ecart RMS %4.1f max %4.1f | pertes %3.1f | %5.1f s' % (
        r['nom'], r['ok'], r['n'], r['zz'], r['zz0'], r['zz1'], r['freq'], r['rms'], r['emax'], r['pertes'], r['temps'])


ESSAIS2 = len(sys.argv) > 1 and sys.argv[1] in ('2', '3')


if __name__ == '__main__':
    A = APPLI
    essais = [
        ('PROGRAMME ACTUEL, reglages de l appli (03/12)', A, {}),
        # --- pour comprendre : quel reglage fait le zigzag ?
        ('  diag : ki 0', dict(A, ki=0.0), {}),
        ('  diag : lissage 0,05', dict(A, tau=0.05), {}),
        ('  diag : vit_servo 257', dict(A, vit_servo=257.0), {}),
        ('  diag : vit_servo 400', dict(A, vit_servo=400.0), {}),
        ('  diag : kp 0,8', dict(A, kp=0.8), {}),
        ('  diag : kd 0,05', dict(A, kd=0.05), {}),
        ('  diag : zone douce 3', dict(A, zone=3.0), {}),
        # --- modifications du CODE (memes reglages)
        ('CODE anti-emballement sur vit_servo', A, dict(aw_vit=1)),
        ('CODE integrale sur l ecart moyen 0,4 s', A, dict(i_lent=1)),
        ('CODE prediction capteurs-roue 50 %', A, dict(pred=0.5)),
        ('CODE prediction capteurs-roue 100 %', A, dict(pred=1.0)),
        ('CODE position par modele des capteurs', A, dict(modele=1)),
        ('CODE aw_vit + i_lent', A, dict(aw_vit=1, i_lent=1)),
        ('CODE aw_vit + i_lent + pred 50 %', A, dict(aw_vit=1, i_lent=1, pred=0.5)),
        ('CODE aw_vit + i_lent + pred 100 %', A, dict(aw_vit=1, i_lent=1, pred=1.0)),
        ('CODE aw_vit + i_lent + modele', A, dict(aw_vit=1, i_lent=1, modele=1)),
    ]
    if ESSAIS2:   # 2e serie (04/12) : mesure de l'oscillation 1-8 Hz, lissage adaptatif, anti-zigzag automatique
        C = dict(A, vit_servo=257.0, tau=0.05, kd=0.05)
        essais = [
            ('PROGRAMME ACTUEL, reglages de l appli (03/12)', A, {}),
            ('  diag : lissage 0,05', dict(A, tau=0.05), {}),
            ('  diag : vit_servo 257', dict(A, vit_servo=257.0), {}),
            ('  diag : kd 0,05', dict(A, kd=0.05), {}),
            ('  diag : ki 0,7', dict(A, ki=0.7), {}),
            ('  REGLAGES vit 257 + lissage 0,05 + kd 0,05', C, {}),
            ('  REGLAGES idem + ki 0,7', dict(C, ki=0.7), {}),
            ('CODE lissage adaptatif 0,02', A, dict(euro=0.02)),
            ('CODE lissage adaptatif 0,05', A, dict(euro=0.05)),
            ('CODE lissage adaptatif 0,1', A, dict(euro=0.1)),
            ('CODE anti-zigzag auto 2 deg', A, dict(osc=2.0)),
            ('CODE anti-zigzag auto 3 deg', A, dict(osc=3.0)),
            ('CODE aw_vit + adaptatif 0,05', A, dict(aw_vit=1, euro=0.05)),
            ('CODE aw_vit + adaptatif 0,05 + anti-zigzag 3', A, dict(aw_vit=1, euro=0.05, osc=3.0)),
            ('REGLAGES + CODE aw_vit + adaptatif 0,05', C, dict(aw_vit=1, euro=0.05)),
            ('REGLAGES + CODE aw_vit + adaptatif + anti-zigzag 3', C, dict(aw_vit=1, euro=0.05, osc=3.0)),
        ]
    if len(sys.argv) > 1 and sys.argv[1] == '3':   # 3e serie (04/12) : lissage adaptatif + vitesse du servo adaptative
        C = dict(A, vit_servo=257.0, tau=0.05, kd=0.05)
        essais = [
            ('PROGRAMME ACTUEL, reglages de l appli (03/12)', A, {}),
            ('CODE adaptatif 0,1', A, dict(euro=0.1)),
            ('CODE adaptatif 0,2', A, dict(euro=0.2)),
            ('CODE adaptatif 0,1 + vitesse adaptative x1', A, dict(euro=0.1, vit_ad=1.0)),
            ('CODE adaptatif 0,1 + vitesse adaptative x2', A, dict(euro=0.1, vit_ad=2.0)),
            ('CODE adaptatif 0,1 + aw_vit', A, dict(euro=0.1, aw_vit=1)),
            ('CODE adaptatif 0,1 + aw_vit + vitesse adapt. x1', A, dict(euro=0.1, aw_vit=1, vit_ad=1.0)),
            ('CODE adaptatif 0,2 + aw_vit + vitesse adapt. x1', A, dict(euro=0.2, aw_vit=1, vit_ad=1.0)),
            ('REGLAGES C + adaptatif 0,1', C, dict(euro=0.1)),
            ('REGLAGES C + adaptatif 0,1 + aw_vit + vit. adapt. x1', C, dict(euro=0.1, aw_vit=1, vit_ad=1.0)),
        ]
    print('%d essais x %d trajets (rayons %s, 2 taches, servo normal/lent, v255 reel %s)' % (
        len(essais), len(GRAINES) * len(RAYONS) * len(MODELES) * len(SERVOS) * len(V255_REELS), RAYONS, V255_REELS), flush=True)
    with Pool(5) as pool:
        for r in pool.imap(tache, essais):
            print(ligne(r), flush=True)
