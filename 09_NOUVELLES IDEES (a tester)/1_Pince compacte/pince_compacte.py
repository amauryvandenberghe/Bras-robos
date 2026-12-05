"""05/12/2026 : PINCE COMPACTE (proposition, A TESTER ; la pince de la VERSION FINALE n'est pas touchee).

Pourquoi : la pince actuelle (corps 45 x 73 mm, machoires de 50 a 64 mm, roues de 30 dents, pignon, flasque) pese ~55 g avec son
MG90S pour une balle de 23 mm et 2 g. Elle fait l'essentiel de la charge du coude (servo le plus faible du bras).

Principe :
  - le MG90S entraine DIRECTEMENT la machoire 1 (son palonnier "broche" est encastre dans le moyeu de la machoire, comme au coude) ;
  - la machoire 2 tourne sur une vis M3 x 16 et suit par 2 roues IDENTIQUES de 20 dents (module 1, entraxe 20) : rapport 1:1,
    plus de pignon, plus de flasque, plus de jeu d'engrenage en serie ;
  - les pivots sont 2 fois plus pres de la balle (23 mm au lieu de 45) : machoires courtes et legeres ;
  - les COQUILLES qui touchent la balle sont celles de la version finale (coquille relevee de 6 mm, 31 mm le long de la reglette) ;
  - la plaque qui se visse sur le palonnier du poignet est EXACTEMENT celle d'aujourd'hui (decoupee dans l'ancien corps) :
    meme poignet, memes vis, rien a changer a l'avant-bras ;
  - le centre de la balle visee (point de prise du reseau, cinematique.OUTIL) ne bouge pas : RIEN A REENTRAINER.

Reperes : tout est dessine dans le repere plan de cao_bras.py (e = sens de fermeture, n = vers la balle, Z = -s le long des axes
des machoires), puis exporte dans le repere du lien "bras quatre" (celui de l'ancien corps_pince).
Usage (WSL) : ~/venv_cao/bin/python pince_compacte.py   -> pieces/ (STEP, STL), impression/ (STL orientes), pince_compacte.json,
              vues_pince_compacte.png
"""
import json
import os
import sys

import numpy as np

BRAS = os.path.expanduser('~/ros2_ws/src/mon_bras_robot/bras_50cm')
sys.path.insert(0, BRAS)
import cadquery as cq          # noqa: E402
import cao_bras as C           # noqa: E402

ICI = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------ cotes (mm, repere plan)
BE, BN, BZ = C.BALLE_E, C.BALLE_N, -C.BALLE_S      # point de prise du reseau (centre de la balle visee) : (-3,8 ; 44,8 ; -6,2)
RELEVE = C.COQ_RELEVE                               # 6 : berceau releve (la pince arrive 6 mm plus haut et souleve la balle)
HN = BN - RELEVE                                    # centre de la balle tenue
A = 10.0                                            # demi-entraxe des pivots (2 roues de 20 dents, module 1)
DENTS = 20
NP = 14.0                                           # ligne des pivots (n) : 24,8 mm au-dessus de la balle tenue (44,8 avant)
E1, E2 = BE - A, BE + A                             # pivot 1 = axe du MG90S, pivot 2 = vis M3
ZT = 4.5                                            # dessus de la tour du MG90S
ZH = ZT + 3.0                                       # repere du palonnier "broche" (son moyeu se pose 0,2 mm au-dessus de la tour)
ZB0, ZB1 = ZH - 0.8, ZH + 3.7                       # bande des moyeux, roues et bras des machoires (4,5 mm)
L_S = 15.5                                          # demi-longueur des coquilles le long de la reglette = version finale (31 mm)
# (12,5 essaye d'abord : sim_prise_compacte.log, pince trop basse de 2 mm -> 60 % de prises au lieu de 71 % avec 31 mm, pour 0,5 g)
Z_VOILE, N_VOILE = 2.0, 26.5                        # voile qui relie le bras (bande des roues) au haut de la coquille
N_BRAS = 33.0                                       # bas du bras (dans la coquille)
JEU_SERVO = 0.35
# corps
E_PLAQUE = (7.2, 12.2)                              # plaque du poignet (ancien corps, inchangee)
Z_SEMELLE = (ZT - 8.7, ZT - 8.7 + 4.0)              # semelle : les pattes du MG90S s'appuient dessous (face cote sortie a ZT - 8,7)
N_SEMELLE = (NP - 23.5, NP + 12.0)                  # -9,5 .. 26
E_SEMELLE = (-21.0, E_PLAQUE[1])
R_BOSSAGE = 5.0
R_DOUILLE = 2.9                                     # douille venue du corps : la machoire libre tourne dessus (jeu 0,2 au rayon)
Z_DOUILLE = ZB1 + 0.2                               # dessus de la douille, 0,2 au-dessus du moyeu : la vis serre la douille, pas la machoire


def P_palonnier():
    """Repere du palonnier broche -> plan : axe +Z, bras du palonnier vers la balle (+n)."""
    P = np.eye(4)
    P[:3, :3] = np.column_stack([(0, 1, 0), (-1, 0, 0), (0, 0, 1)])
    P[:3, 3] = (E1, NP, ZH)
    return P


def P_servo():
    """Modele MG90S -> plan : sortie +Z, boitier vers le poignet (-n), axe sur le pivot 1."""
    return C._pose([(0, -1, 0), (1, 0, 0), (0, 0, 1)], C.SG_REF, (E1, NP, ZT))


def _boite_servo(xs, ys, zs, jeu=0.0):
    T = P_servo()
    coins = np.array([T[:3, :3] @ np.array((x, y, z), float) + T[:3, 3] for x in xs for y in ys for z in zs])
    a, b = coins.min(0) - jeu, coins.max(0) + jeu
    return C.boite(a[0], b[0], a[1], b[1], a[2], b[2])


def enveloppe_servo():
    return C.unir(_boite_servo(C.SG_X, C.SG_Y, (C.SG_FOND, C.SG_DESSUS)),
                  _boite_servo(C.SG_PATTE_X, C.SG_Y, (C.SG_PATTE_BAS, C.SG_PATTE_HAUT)),
                  _boite_servo((-6, 8.2), (-6, 6), (C.SG_DESSUS, C.SG_REF_Z)))


# ------------------------------------------------------------------ machoires
def machoire_plan(k, l_s=L_S, np_=NP, a_=A):
    """Machoire k (1 : sur le servo, cote e < balle ; 2 : sur la vis M3), fermee sur la balle tenue (repere plan)."""
    sg = -1 if k == 1 else 1
    ex = BE + sg * a_
    a = np.radians(C.DEMI_ANGLE_ENT)
    ep, n_haut, n_bas = C.COQ_EP, C.COQ_N_HAUT, C.COQ_N_BAS
    d_out = C.D_APEX_ENT + ep / np.sin(a)
    # coquille : celle de la version finale (cone de centrage 40 deg, 2,4 mm), centree sur la balle tenue
    e0, e1 = sorted((BE + sg * C.JEU_CENTRE_ENT, BE + sg * d_out))
    bloc = C.boite(e0, e1, HN - n_bas, HN + n_haut, BZ - l_s, BZ + l_s)
    cone_out = cq.Solid.makeCone(0.0, (d_out + 3.0) * np.tan(a), d_out + 3.0,
                                 pnt=cq.Vector(BE + sg * d_out, HN, BZ), dir=cq.Vector(-sg, 0, 0))
    coquille = bloc.intersect(cone_out)
    x_in = BE + sg * (C.D_APEX_ENT - n_haut / np.tan(a))          # bord interieur du bout : rien ne descend plus bas en s'ouvrant
    r_rog = float(np.hypot(ex - x_in, HN + n_haut - np_))
    coquille = coquille.intersect(C.cylindre(r_rog, (ex, np_, BZ - l_s - 1), (ex, np_, ZB1 + 1)))
    # roue de 20 dents (dent vers l'autre machoire pour la 1, creux pour la 2) + bras + voile
    roue = C.engrenage(ex, np_, 0.0 if k == 1 else 180.0 / DENTS, ZB0, ZB1, dents=DENTS)
    eb_in, eb_out = BE + sg * 3.0, BE + sg * (d_out - 2.0)
    pts = [(ex - 5.5, np_), (ex + 5.5, np_), (max(eb_in, eb_out), N_BRAS), (min(eb_in, eb_out), N_BRAS)]   # quadrilatere convexe
    bras = cq.Workplane('XY').workplane(offset=ZB0).polyline(pts).close().extrude(ZB1 - ZB0).val()
    voile = C.boite(min(eb_in, eb_out), max(eb_in, eb_out), N_VOILE, N_BRAS, Z_VOILE, ZB1)
    s = C.unir(roue, bras, voile, coquille)
    h = C.D_APEX_ENT + 3.0
    cone = cq.Solid.makeCone(0.0, h * np.tan(a), h, pnt=cq.Vector(BE + sg * C.D_APEX_ENT, HN, BZ), dir=cq.Vector(-sg, 0, 0))
    s = C.oter(s, cone)
    if k == 1:   # moyeu sur le servo : empreinte du palonnier broche (comme au coude), 2 vis de 2 mm par-dessus, acces a la vis centrale
        d = C.PALONNIER['broche']
        P = P_palonnier()
        z0, z1 = d['plaque']
        trous = [C._prisme(C._contour(d, C.JEU_EMPREINTE), z0 - 1.5, z1, P),
                 C._dans(P, C.cylindre(d['moyeu'] + 0.2, (0, 0, z1 - 0.1), (0, 0, d['moyeu_haut'] + 0.3))),
                 C._dans(P, C.boite(d['nervure'][0], d['nervure'][1], -d['nervure'][2], d['nervure'][2], z1 - 0.1, d['moyeu_haut'] + 0.3)),
                 C._dans(P, C.cylindre(2.6, (0, 0, 0), (0, 0, 10)))]
        trous += [C._dans(P, C.cylindre(C.VIS_PAL / 2, (x, 0, z1 - 0.1), (x, 0, 10))) for x in (7.9, 12.9)]
    else:        # moyeu qui tourne sur la DOUILLE du corps (vis M3 + rondelle par-dessus) + 3 allegements
        trous = [C.cylindre(R_DOUILLE + 0.2, (ex, np_, ZB0 - 1), (ex, np_, ZB1 + 1))]
        trous += [C.cylindre(1.4, (ex + 5.8 * np.cos(np.radians(t)), np_ + 5.8 * np.sin(np.radians(t)), ZB0 - 1),
                             (ex + 5.8 * np.cos(np.radians(t)), np_ + 5.8 * np.sin(np.radians(t)), ZB1 + 1)) for t in (200, 270, 340)]
    return C.oter(s, *trous)


# ------------------------------------------------------------------ corps
def ancienne_plaque():
    """Plaque du poignet = l'ancien corps de pince coupe a n < -35 (empreinte et vis du palonnier du poignet comprises)."""
    Pi = np.linalg.inv(C._plan_vers(0))
    return C._dans(Pi, C.corps_pince()).intersect(C.boite(-60, 60, -90, -35, -60, 60))


def corps_plan():
    e0, e1 = E_PLAQUE
    z0, z1 = Z_SEMELLE
    poutre = C.boite(e0, e1, -36.0, N_SEMELLE[0] + 1, -14.0, z1)
    gousset = cq.Workplane('YZ').workplane(offset=e0).polyline([(-36, -22), (-36, 2), (-28, z1), (-28, -14)]).close().extrude(e1 - e0).val()
    nervure = C.boite(1.0, e1, -36.0, N_SEMELLE[0] + 1, z0, z1)
    semelle = C.boite(E_SEMELLE[0], E_SEMELLE[1], N_SEMELLE[0], N_SEMELLE[1], z0, z1)
    bossage = C.cylindre(R_BOSSAGE, (E2, NP, z0), (E2, NP, ZB0 - 0.5))
    douille = C.cylindre(R_DOUILLE, (E2, NP, ZB0 - 1.0), (E2, NP, Z_DOUILLE))
    s = C.unir(ancienne_plaque(), poutre, gousset, nervure, semelle, bossage, douille)
    fenetre = C.boite(E_SEMELLE[0] - 1, E1 + 6 + JEU_SERVO, NP - 16.6 - JEU_SERVO, NP + 6 + JEU_SERVO, z0 - 1, z1 + 1)
    pres_balle = C.boite(E1 + 6 + 0.35 + 0.3, E_SEMELLE[1] + 1, NP + 10.0, N_SEMELLE[1] + 1, z0 - 1, z1 + 1)  # 3 mm de la balle tenue
    axe = C.cylindre(1.75, (E2, NP, z0 - 1), (E2, NP, Z_DOUILLE + 1))
    ecrou = C.ecrou((E2, NP, z0), 'z', 2.6)
    avant_trous = [C.cylindre(0.85, (E1, NP - x, z0 - 1), (E1, NP - x, z1 + 1)) for x in C.PINCE_TROUS_PATTES]
    return C.oter(s, fenetre, pres_balle, axe, ecrou, *avant_trous)


def visserie_plan():
    """Visserie du commerce (repere plan) : M3x16 + rondelle sur la douille, ecrou dans la semelle, 2 vis 2x8 des pattes du MG90S."""
    z_tete = Z_DOUILLE + 0.5                                     # la tete s'appuie sur la rondelle (0,5 mm) posee sur la douille
    v = {'vis M3x16': C._dans(C._axe((E2, NP, z_tete), (0, 0, -1)), C._vis(16)),
         'rondelle M3': C._dans(C._axe((E2, NP, Z_DOUILLE), (0, 0, 1)), C._rondelle()),
         'ecrou M3': C._ecrou_m3().translate(cq.Vector(E2, NP, Z_SEMELLE[0] + 1.2))}   # meme orientation que son empreinte
    z_patte = ZT - 8.7 - 2.45                                    # dessous des pattes du MG90S (vis par en dessous, dans la semelle)
    for k, x in enumerate(C.PINCE_TROUS_PATTES):
        v['vis 2x8 patte %d' % (k + 1)] = C._dans(C._axe((E1, NP - x, z_patte), (0, 0, 1)), C._vis(8, 2.0, 4.0, 1.5))
    return v


def tourner(s, k, phi):
    """Machoire k ouverte de phi (rad) : 1 tourne de +phi autour de son pivot, 2 de -phi (roues 1:1)."""
    ex = E1 if k == 1 else E2
    return s.rotate(cq.Vector(ex, NP, 0), cq.Vector(ex, NP, 1), np.degrees(phi if k == 1 else -phi))


def vol(a, b):
    try:
        return a.intersect(b).Volume()
    except Exception:
        return float('nan')


if __name__ == '__main__':
    P = C._plan_vers(0)                      # plan -> "bras quatre"
    m1, m2, corps = machoire_plan(1), machoire_plan(2), corps_plan()
    servo = C._dans(P_servo(), C.modele_servo('mg90s'))
    palonnier = C._dans(P_palonnier(), cq.Compound.makeCompound(
        [s for s in cq.importers.importStep(os.path.join(C.DOSSIER_SERVOS, 'broche.step')).val().Solids() if s.Volume() > 0.5]))
    env = enveloppe_servo()
    vis = visserie_plan()
    sortie, impr = os.path.join(ICI, 'pieces'), os.path.join(ICI, 'impression')
    os.makedirs(sortie, exist_ok=True); os.makedirs(impr, exist_ok=True)
    infos = {}
    pieces = {'pince_compacte_corps': corps, 'pince_compacte_machoire_servo': m1, 'pince_compacte_machoire_libre': m2}
    commerce = [('MG90S_pince (modele)', servo), ('palonnier_broche (modele)', palonnier)] + list(vis.items())
    for nom, s in list(pieces.items()) + commerce:
        sq = C._dans(P, s)
        cq.exporters.export(cq.Workplane().add(sq), os.path.join(sortie, nom + '.step'))
        if nom in pieces:
            cq.exporters.export(cq.Workplane().add(sq), os.path.join(sortie, nom + '.stl'), tolerance=0.05, angularTolerance=0.2)
            bb, cdg = s.BoundingBox(), s.Center()
            infos[nom] = dict(volume_cm3=round(s.Volume() / 1000, 2), masse_g=round(s.Volume() * C.DENSITE_PLA * C.TAUX_REMPLI, 1),
                              centre_plan_mm=[round(v, 1) for v in (cdg.x, cdg.y, cdg.z)], valide=s.isValid(),
                              boite_plan_mm=[round(v, 1) for v in (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax)])
            print(nom, infos[nom], flush=True)
    # impression : machoires posees sur le dessus de leur bande (face plane), corps pose sur la face exterieure de la plaque
    rx = lambda s, ang, axe: s.rotate(cq.Vector(0, 0, 0), cq.Vector(*axe), ang)
    for nom, s in (('pince_compacte_machoire_servo', rx(m1, 180, (1, 0, 0))), ('pince_compacte_machoire_libre', rx(m2, 180, (1, 0, 0))),
                   ('pince_compacte_corps', rx(corps, -90, (0, 1, 0)))):
        bb = s.BoundingBox()
        s = s.translate(cq.Vector(-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))
        cq.exporters.export(cq.Workplane().add(s), os.path.join(impr, nom + '.stl'), tolerance=0.05, angularTolerance=0.2)
    # collisions sur toute la course (rad d'ouverture par machoire ; le reseau va de -0,13 a +0,25, x OUVERTURE dans servo.cpp)
    col = []
    tout_vis = C.unir(*vis.values())
    for phi in (-0.13, -0.039, 0.0, 0.25, 0.5, 0.75, 1.0):     # -0,039 = fermeture commandee avec SERRAGE_PINCE 0,3 (servo.cpp)
        a, b = tourner(m1, 1, phi), tourner(m2, 2, phi)
        col.append(dict(ouverture=phi, m1_corps=round(vol(a, corps), 2), m2_corps=round(vol(b, corps), 2),
                        m1_servo=round(vol(a, env), 2), m2_servo=round(vol(b, env), 2), m1_m2=round(vol(a, b), 2),
                        m1_vis=round(vol(a, tout_vis), 2), m2_vis=round(vol(b, tout_vis), 2),
                        palonnier_corps=round(vol(palonnier, corps), 2)))
        print('collisions (mm3)', col[-1], flush=True)
    # comparaison avec la pince de la version finale (memes reperes)
    Pi = np.linalg.inv(P)
    anc = {'corps_pince': C._dans(Pi, C.corps_pince()), 'machoire_a': C._machoire_plan_coquille(1),
           'machoire_b': C._machoire_plan_coquille(2), 'flasque_pince': C._flasque_plan()}
    MG90S_G, PALONNIER_G, VIS_G = 13.4, 0.8, 2.5          # servo, palonnier, vis (ancienne : 2 M3x20 + vis 2 mm ; nouvelle : M3x16 + ecrou + vis 2 mm)

    def bilan(solides, servo_pose, extra_g):
        m, mom, tout = 0.0, np.zeros(3), []
        for s in solides:
            mi = s.Volume() * C.DENSITE_PLA * C.TAUX_REMPLI
            c = s.Center(); m += mi; mom += mi * np.array((c.x, c.y, c.z)); tout.append(s)
        cs = servo_pose.Center(); m += MG90S_G; mom += MG90S_G * np.array((cs.x, cs.y, cs.z))
        m += extra_g; mom += extra_g * np.array((cs.x, cs.y, cs.z))
        bbs = [s.BoundingBox() for s in tout + [servo_pose]]
        boite = [min(b.xmin for b in bbs), max(b.xmax for b in bbs), min(b.ymin for b in bbs), max(b.ymax for b in bbs),
                 min(b.zmin for b in bbs), max(b.zmax for b in bbs)]
        return m, mom / m, boite
    servo_anc = C._dans(Pi, C._dans(C.pose_servo_pince(), C.modele_servo('mg90s')))
    m_old, g_old, bb_old = bilan(list(anc.values()), servo_anc, VIS_G + 0.3)
    m_new, g_new, bb_new = bilan([corps, m1, m2], servo, VIS_G + PALONNIER_G)
    # couple de la pince sur le coude : pire cas (avant-bras horizontal), sur toute la plage du poignet
    T4 = C.T_joint('joint_base_bras_4')                     # "bras trois" (axe du coude = z, origine sur l'axe) <- "bras quatre"

    def levier(g_plan):
        g4 = P @ np.r_[g_plan, 1.0]
        best = 0.0
        for q in np.linspace(-1.2, 1.94, 64):
            R = np.eye(4); c, s_ = np.cos(-q), np.sin(-q)     # axe du poignet = -z de "bras quatre"
            R[:2, :2] = [[c, -s_], [s_, c]]
            g3 = T4 @ R @ g4
            best = max(best, float(np.hypot(g3[0], g3[1])))
        return best
    l_old, l_new = levier(g_old), levier(g_new)
    res = dict(ancienne=dict(masse_g=round(m_old, 1), cdg_plan=[round(v, 1) for v in g_old], boite_plan=[round(v, 1) for v in bb_old],
                             couple_coude_max_Nmm=round(m_old * 9.81e-3 * l_old, 1), levier_mm=round(l_old, 1)),
               compacte=dict(masse_g=round(m_new, 1), cdg_plan=[round(v, 1) for v in g_new], boite_plan=[round(v, 1) for v in bb_new],
                             couple_coude_max_Nmm=round(m_new * 9.81e-3 * l_new, 1), levier_mm=round(l_new, 1)),
               pieces=infos, collisions=col,
               cotes=dict(NP=NP, A=A, DENTS=DENTS, ZT=ZT, ZB=(ZB0, ZB1), L_S=L_S, RELEVE=RELEVE, balle_tenue=(BE, HN, BZ)))
    json.dump(res, open(os.path.join(ICI, 'pince_compacte.json'), 'w'), indent=1)
    print(json.dumps({k: res[k] for k in ('ancienne', 'compacte')}, indent=1))
    # 3 vues : ancienne (gris) et compacte (couleurs), balle tenue, axe du poignet
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection

    def tri(s):
        v, t = s.tessellate(0.3, 0.3)
        V = np.array([(p.x, p.y, p.z) for p in v])
        return V[np.array(t)]
    fig, axs = plt.subplots(1, 3, figsize=(17, 8))
    couches = [(s, '#bbbbbb', 0.35) for s in list(anc.values()) + [servo_anc]] + \
              [(corps, 'tab:blue', 0.45), (m1, 'tab:orange', 0.55), (m2, 'tab:green', 0.55), (servo, 'tab:purple', 0.3)]
    for s, coul, al in couches:
        T_ = tri(s)
        for ax, (i, j) in zip(axs, [(0, 1), (2, 1), (0, 2)]):
            ax.add_collection(PolyCollection(T_[:, :, [i, j]], facecolor=coul, alpha=al, edgecolor='none'))
    titres = ['face (fermeture en travers)', 'cote (le long de la reglette)', 'dessus']
    for ax, (i, j), (li, lj), t in zip(axs, [(0, 1), (2, 1), (0, 2)], [('e', 'n'), ('Z', 'n'), ('e', 'Z')], titres):
        bh = (BE, HN, BZ)
        ax.add_patch(plt.Circle((bh[i], bh[j]), 11.5, color='#f0a030', alpha=0.8))
        w = (7.2, -53.0, -13.0)
        ax.plot(w[i], w[j], 'k+', ms=16)
        ax.autoscale(); ax.set_aspect('equal'); ax.grid(alpha=0.3); ax.set_title(t)
        if j == 1:
            ax.invert_yaxis()
        ax.set_xlabel(li + ' (mm)'); ax.set_ylabel(lj + ' (mm)')
    fig.suptitle('Gris : pince VERSION FINALE (%.0f g). Couleurs : pince COMPACTE (%.0f g) : corps bleu, machoire sur le servo orange, '
                 'machoire libre verte, MG90S violet. Balle tenue orange, + = axe du poignet.' % (m_old, m_new), fontsize=10)
    fig.tight_layout(); fig.savefig(os.path.join(ICI, 'vues_pince_compacte.png'), dpi=80)
