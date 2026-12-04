"""ROBOT "KART" COMPACT, version 3 (29/11/2026, demandes de l'utilisateur) :
- batteries tenues par 2 simples supports EN M (par dessous, des 2 cotes, une petite levre a chaque bout), visses sous la platine :
  plus de grand berceau (41 cm3 -> ~2 x 6 cm3) ;
- capteurs PLUS EN V et TOUT DEVANT : la roulette passe DERRIERE les capteurs (juste devant les batteries) ;
- platine plus petite (plus etroite, avant effile) et ajouree (alveoles hexagonales) pour etre plus legere.
01/12 soir (demande de l'utilisateur) : la PLATINE est DECOUPEE DANS LE BOIS (plaque plate, seulement des trous) ;
  tout ce qui s'y accroche est une piece imprimee a part, VISSEE (vis + ecrou) : les flasques des moteurs deviennent
  2 "supports moteurs" (flasque + semelle sous la platine, 3 vis M3 x 10 chacun) ; plus d'ecrous captifs dans la platine
  (ecrous simplement poses dessous). Fichier de decoupe : platine kart (bois).dxf (repere : essieu, axe du robot).
(v2 du 28/11 : roulette devant les capteurs, 5 capteurs 15/27 0/4, grand berceau : historique git.)
5 capteurs : milieu en pointe a L_CAPT devant l'essieu (carte le long du robot), paire 1 a +-B1 recul R1, paire 2 a +-B2 recul R2
(cartes en travers ; paire 1 en travers si TRAVERS1). L_CAPT n'est pas choisi : c'est la place qu'il faut derriere (batteries,
roulette, queue des cartes) qui le donne.
Roulette : PAS de modele ni de reference -> roulette standard dessinee (cotes R_* et H_ROUL a remplacer par la vraie).
Repere : celui d'Assemblage1v2 (mm ; x vers l'avant, y vers le haut, z en travers ; sol y 449,6 ; axe du bras x 164,25 z 512,72).
Usage : ~/venv_cao/bin/python chassis_kart.py <dossier>
"""
import json
import math
import os
import sys
import cadquery as cq
from chassis_differentiel import boite, cyl_y, cyl_z, cyl_x, B_MOT, A_MOT, TROUS_MOT, BOSSAGE, C_MOT, R_ROUE, L_ROUE, L_MOYEU

XA, ZM, YS = 164.25, 512.72, 449.6
YT = 529.69                                  # dessus de la tour = socle du bras (80,1 mm du sol, comme aujourd'hui)
XE = XA - 10.0                               # essieu
YE = YS + R_ROUE
W_ROUE_EXT = 85.0                            # 04/12 : voie elargie de 20 mm (75 avant) : equilibre du bras +4 a 5 mm ; largeur 170 <= 200
W_ROUE = W_ROUE_EXT - L_ROUE / 2             # 68,25
W_FACE_MOT = W_ROUE_EXT - L_MOYEU - 1.0      # 61,2
W_MOT = W_FACE_MOT - C_MOT                   # 51,7
W_MOT_INT = W_MOT - C_MOT                    # 42,2
M3, M3_ECROU, H_ECROU = 3.4, 6.4, 2.6        # trou, logement d'ecrou (5,5 sur plats + jeu), profondeur
# ---------------------------------------------------------------- platine
EP = 5.0                                     # 01/12 : platine en BOIS (contreplaque 5 mm, decoupe laser) ; changer ici si autre epaisseur
RHO_BOIS = 0.65                              # g/cm3 (contreplaque ; peuplier ~0,45, bouleau ~0,68)
X_VIS_SEM = (1.0, 31.0, 40.0)                # 3 vis M3 x 10 par support moteur (x depuis l'essieu), a W_VIS_SEM du milieu
W_VIS_SEM = 31.0                             # dans la tour (murs a 34,5) : tetes a 2,75 mm de rayon
YP0 = YE + B_MOT + 0.25                      # dessous (pose sur les moteurs) : 41,4 mm du sol
YP1 = YP0 + EP
W_PL = 62.0                                  # demi-largeur a l'arriere (04/12 : 62 car voie elargie ; 52 avant, 59 en v2)
# ---------------------------------------------------------------- tour du bras
T_MUR, T_EXT, T_HAUT, EP_HAUT = 3.5, 38.0, 40.0, 4.0     # 04/12 : plateau +-40 (48 avant) : rien ne depasse derriere les roues ;     # murs 3,5 mm (3 avant) ; plateau 4 mm (5 : il toucherait le L298N)
PATTES_TOUR = ((-31.0, -42.0), (-31.0, 42.0), (43.0, -22.0), (43.0, 22.0))   # 04/12 : pattes arriere rentrees (-43, +-43 avant)
X_L298N, H_PLOT = XA - 12.0, 2.5             # L298N (43 x 43, trous a +-18,75) sur 4 plots de 2,5 mm ; abaisseur devant lui
X_ABAISSEUR = XA + 22.5
# ---------------------------------------------------------------- batteries : 2 supports en M (par dessous)
L_BAT, R_BATT, W_BAT = 113.0, 10.4, 11.0     # longueur, rayon du siege (batterie <= 20,8 mm), demi-ecart des 2 batteries
DX_KART = float(os.environ.get('DX_KART', 0.0))   # 04/12 : 0 (15 avant) : longueur totale 198 mm <= 200 (reglement) ;
                                                  # avant 15  # ALLONGEMENT (equilibre) : roulette, nez et capteurs avancent (batteries fixes) ;
                                                  # 15 avec la vraie roulette (plus grosse) = capteurs toujours a ~167 mm de l'essieu
X_BAT_AR = XE - 27.9                         # bout arriere des batteries (04/12 : avancees de 8 mm, -35,9 avant : dans les 200 mm)
X_BAT_AV = X_BAT_AR + L_BAT
XC_BAT = (X_BAT_AR + X_BAT_AV) / 2
Y_BAT = YP0 - 3.5 - R_BATT                   # 3,5 mm sous la platine (bossages des ecrous du L298N et de l'abaisseur)
EP_M, EP_JAMBE, LEVRE = 3.0, 3.0, 2.0        # fond, jambes, levre de bout (empeche la batterie de glisser)
Z_BAT_EXT = W_BAT + R_BATT                   # 21,4 : cote exterieur des batteries
Z_TROU_M = 28.7                              # vis M3 x 8 depuis le dessus de la platine
L_M = 11.0                                   # largeur d'un support (le long du robot)
SUPPORTS_M = ((X_BAT_AR - LEVRE, X_BAT_AR + L_M - LEVRE, 'ar'), (X_BAT_AV - L_M + LEVRE, X_BAT_AV + LEVRE, 'av'))
# ---------------------------------------------------------------- roulette a bille (cotes a remplacer par la vraie), DERRIERE les capteurs
# 01/12 : LA VRAIE ROULETTE (photo de l'utilisateur) : roulette a bille emboutie type CY-15A, bille nylon, platine en losange,
#   2 trous de 5 mm a 36,5 mm (MESURES) ; bille 15,9, boitier ~28, platine ~32 x 47, hauteur ~20 (fiches du CY-15A : A MESURER)
R_BILLE, R_BOITIER, H_ROUL = 7.95, 14.0, 19.35              # rayon de la bille, rayon du boitier, sol -> dessus de la platine (MESUREE 01/12 : 19,35)
R_PLAT, R_PLAT_EP, R_ENTRAXE = (32.0, 47.0), 1.5, 36.5      # platine de la roulette (x, z), epaisseur, entraxe des 2 trous (en z)
R_TROU_ROUL = 2.5                                           # trous de 5 mm : vis M3 + rondelle (ou M4)
R_EMPRISE = max(R_BOITIER, R_PLAT[0] / 2)                   # demi-encombrement de la roulette le long du robot
X_ROUL = X_BAT_AV + LEVRE + 0.5 + R_EMPRISE + 0.6 + DX_KART  # devant les batteries (+ allongement)
Y_ROUL = YS + H_ROUL                          # dessus de la platine de la roulette = dessous des 2 poteaux du nez
# ---------------------------------------------------------------- capteurs (5 en V)
B1, R1, B2, R2 = 15.2, 5.0, 30.4, 12.0       # 29/11 : etude_kart_V.log (cas pessimiste, 1 m/s : 18/18, 9,4 s, 1,7 perte de ligne) ;
                                             # V plus marque (8/18, 12/26) ou paire 1 en travers (4/20) : plus de pertes de ligne
TRAVERS1 = False                             # paire 1 le long du robot, collee a la carte du milieu ; paire 2 en travers
H_ELEM = float(os.environ.get('H_ELEM', 10.0))  # face des elements a 10 mm du sol (8 avant ; 01/12 : a relever ; etude_kart_H.log : 10 = 8, 12 un peu moins bon, 14 ne suit plus)
EP_PL, H_NERV, EP_NERV = 6.0, 3.5, 3.0       # plaque des cartes 6 mm (4 avant : elle cassait), nervures dessous 3,5 x 3 mm (8,5 mm du sol)
Y_PL = (YS + H_ELEM + 10.0 - EP_PL, YS + H_ELEM + 10.0)      # plaque des cartes (la carte repose dessus) : dessous a 12 mm du sol
CARTE_L, CARTE_AV, CARTE_AR, TROU_CARTE, PIQUES = 14.1, 3.8, 27.4, 20.3, (23.4, 26.2)
JEU = 1.0
EP_MUR, Z_MUR, EP_JOUE = 6.0, 22.0, 4.0      # 04/12 : nez renforce (mur 5 -> 6, joues 3 -> 4) ;      # mur arriere du nez (plaque -> platine), demi-largeur, joues laterales (caisson)
X_AR_PLAQUE = X_ROUL + R_EMPRISE + 1.0 + EP_MUR    # face avant du mur = arriere des cartes qui sont au-dessus de la roulette
X_C = X_AR_PLAQUE + CARTE_AR + JEU + (0.0 if TRAVERS1 else R1)
L_CAPT = X_C - XE
ELEMENTS = [(X_C - R2, B2), (X_C - R1, B1), (X_C, 0.0), (X_C - R1, -B1), (X_C - R2, -B2)]     # (x, w)
# ---------------------------------------------------------------- fixations du nez (3 vis M3 x 8 depuis le dessus de la platine)
NEZ_VIS = ((X_ROUL + 5.0, 0.0), (X_AR_PLAQUE - EP_MUR - 3.5, 13.0), (X_AR_PLAQUE - EP_MUR - 3.5, -13.0))
X_SEMELLE_NEZ = X_ROUL - 8.0                  # semelle du nez sous la platine : de la roulette au mur
# ---------------------------------------------------------------- ESP32 DevKit V1 30 broches (sans PCB), RETOURNE : broches en haut
# carte 51,8 x 28,2 (mesures publiees, a verifier), 4 trous ~2,8 dans les coins : 43,9 x 23,4 (a verifier) -> vis M2 x 8
X_ESP = XE + 76.0                            # juste devant le plateau de la tour (qui deborde jusqu'a l'essieu + 58)
ESP_TROUS = (11.7, 21.95)                    # demi-entraxes (x, z)
H_SUP, H_PLOT_ESP = 2.5, 5.0                 # semelle du support, plots (les composants de la carte pendent entre les plots)
DX_VIS_ESP, W_VIS_ESP = -12.0, 30.0          # 2 vis M3 du support (04/12 : a l'ARRIERE du support, -12 ; +12 tombait sur le support de batteries avant)
# ---------------------------------------------------------------- contour de la platine (x depuis l'essieu, demi-largeur)
X_AV_PLATINE = X_AR_PLAQUE + 2.0 - XE
X_AR = -R_ROUE                               # 04/12 : arriere de la platine = arriere des roues (-40 avant)
CONTOUR = [(X_AR, W_PL), (57.0, W_PL), (95.0 + DX_KART / 2, 36.0), (X_AV_PLATINE, Z_MUR + 4.0)]
XP0, XP1 = XE + X_AR, XE + X_AV_PLATINE
H_ALV, PAS_ALV = 7.0, 10.5                   # alveoles hexagonales de la platine : 7 mm sur plats, parois de 3,5 mm


def wz(sg, a):
    return ZM + sg * a


def travers(w):
    return abs(w) > 1.0 and (TRAVERS1 or abs(w) > B1 + 1.0)


def ecrou_y(x, z, y_face, sens):
    """Logement d'ecrou hexagonal d'axe y, de profondeur H_ECROU, depuis la face y_face vers le haut (sens +1) ou le bas (-1)."""
    e = cq.Workplane('XZ').polygon(6, M3_ECROU).extrude(-H_ECROU)       # de 0 a +H_ECROU en y
    return e.translate((x, y_face if sens > 0 else y_face - H_ECROU, z))


def fente(x, z, y_bas, dx0, dx1, dz0, dz1):
    """Fente pour glisser un ecrou M3 (axe y) : y_bas..y_bas+2,6, ouverte du cote des grands debords."""
    return boite(x + dx0, x + dx1, y_bas - 0.1, y_bas + 2.5, z + dz0, z + dz1)


def trous_platine():
    t = []
    for dx in (-18.75, 18.75):
        for dw in (-18.75, 18.75):
            t.append((X_L298N + dx, dw, 'L298N'))
    for dw in (-15.0, 15.0):
        t.append((X_ABAISSEUR, dw, 'abaisseur'))
    for dx, dw in PATTES_TOUR:
        t.append((XA + dx, dw, 'tour'))
    for x0, x1, _ in SUPPORTS_M:
        for sg in (-1, 1):
            t.append(((x0 + x1) / 2, sg * Z_TROU_M, 'batteries'))
    for x, w in NEZ_VIS:
        t.append((x, w, 'nez'))
    for sg in (-1, 1):
        t.append((X_ESP + DX_VIS_ESP, sg * W_VIS_ESP, 'ESP32'))
    for dx in X_VIS_SEM:
        for sg in (-1, 1):
            t.append((XE + dx, sg * W_VIS_SEM, 'support moteur'))
    return t


def trous_fils():
    """(x, w, rayon) : fils des 2 moteurs, fils des batteries (les capteurs sont devant la platine : fils libres)."""
    return [(XE - 18.0, 54.0, 4.0), (XE - 18.0, -54.0, 4.0), (XE - 17.0, -28.0, 5.0)]     # 04/12 : fils moteurs a +-54 (46 avant ; voie elargie)     # 01/12 : fils des batteries derriere le support moteur


def connecteurs():
    """(x, w) du connecteur de chaque carte."""
    m = (PIQUES[0] + PIQUES[1]) / 2
    return [((x, math.copysign(abs(w) + m, w)) if travers(w) else (x - m, w)) for x, w in ELEMENTS]


def contour_points():
    pts = [(XE + x, ZM + w) for x, w in CONTOUR] + [(XE + x, ZM - w) for x, w in reversed(CONTOUR)]
    return pts


# ------------------------------------------------------------------------------------------------ platine (+ flasques moteur)
def dist_segment(p, a, b):
    ax, az = a; bx, bz = b; px, pz = p
    dx, dz = bx - ax, bz - az
    t = max(0.0, min(1.0, ((px - ax) * dx + (pz - az) * dz) / (dx * dx + dz * dz)))
    return math.hypot(px - ax - t * dx, pz - az - t * dz)


def dedans(p, poly):
    x, z = p; c = False
    for i in range(len(poly)):
        (x1, z1), (x2, z2) = poly[i], poly[(i + 1) % len(poly)]
        if (z1 > z) != (z2 > z) and x < x1 + (z - z1) * (x2 - x1) / (z2 - z1):
            c = not c
    return c


def alveoles():
    """Centres des alveoles hexagonales (H_ALV sur plats, pas PAS_ALV) qui ne touchent a rien d'utile."""
    rc = H_ALV / math.sqrt(3.0)
    poly = contour_points()
    gardes = [(x, ZM + w, 5.0 + 2.5) for x, w, _ in trous_platine()] + [(x, ZM + w, r + 2.5) for x, w, r in trous_fils()]
    res = []
    pas = PAS_ALV
    for i in range(-2, 60):
        for k in range(-16, 17):
            x = XP0 + i * pas * math.sqrt(3.0) / 2
            z = ZM + k * pas + (pas / 2 if i % 2 else 0.0)
            if not dedans((x, z), poly) or min(dist_segment((x, z), poly[j], poly[(j + 1) % len(poly)]) for j in range(len(poly))) < rc + 3.0:
                continue
            if any(math.hypot(x - gx, z - gz) < r + rc for gx, gz, r in gardes):
                continue
            w = abs(z - ZM)
            if XE - 13.0 < x < XE + A_MOT[1] + 4.0 and 26.5 - rc < w < 42.5 + rc:         # flasques et goussets des moteurs
                continue
            if abs(abs(x - XA) - (T_EXT - T_MUR / 2)) < rc + 2.5 and w < T_EXT + 2:       # murs de la tour (ils portent le bras)
                continue
            if abs(w - (T_EXT - T_MUR / 2)) < rc + 2.5 and abs(x - XA) < T_EXT + 2:
                continue
            if any(x0 - rc - 2 < x < x1 + rc + 2 and Z_BAT_EXT - rc < w < Z_TROU_M + 5 + rc for x0, x1, _ in SUPPORTS_M):   # pattes des M
                continue
            if X_SEMELLE_NEZ - rc - 2 < x and w < Z_MUR + rc + 2:                         # semelle du nez
                continue
            res.append((x, z))
    return res


def platine():
    """Platine en BOIS : contour + trous traversants (M3, fils, alveoles), rien d'autre (decoupe laser 2D)."""
    pts = contour_points()
    p = cq.Workplane('XZ').polyline([(x, z) for x, z in pts]).close().extrude(-EP).translate((0, YP0, 0)).edges('|Y').fillet(6.0)
    for x, w, r in trous_platine():
        p = p.cut(cyl_y(x, ZM + w, YP0 - 1, YP1 + 1, M3 / 2))
    for x, w, r in trous_fils():
        p = p.cut(cyl_y(x, ZM + w, YP0 - 1, YP1 + 1, r))
    for x, z in alveoles():                                                                    # alveoles d'allegement (hexagones)
        p = p.cut(cq.Workplane('XZ').polygon(6, H_ALV / math.cos(math.pi / 6)).extrude(-(EP + 2)).translate((x, YP0 - 1, z)))
    return p.val().clean()


def platine_dxf(pl, chemin):
    """Profil 2D de la platine (face du dessus) pour la decoupe laser, en mm, origine = milieu de l'essieu, x vers l'avant."""
    f = cq.Workplane().add(pl).faces('>Y').val().translate(cq.Vector(-XE, -YP1, -ZM))
    f = f.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 90)                                    # plan XZ -> plan XY
    cq.exporters.export(cq.Workplane('XY').add(f), chemin, 'DXF')
    return f.BoundingBox()


# ------------------------------------------------------------------------------------------- 2 supports moteurs (imprimes)
def supports_moteurs():
    """Un par moteur : flasque verticale (2 vis M3 x 30 a travers le moteur, ecrou loge cote interieur) + semelle sous la
    platine (3 vis M3 x 10 depuis le dessus de la platine, ecrous loges dans la semelle) + 2 goussets."""
    w_in1 = W_MOT_INT - BOSSAGE - 0.2
    w_in0 = w_in1 - 4.0
    w_sem = W_VIS_SEM - 4.5
    xa, xb = XE - 10.0, XE + A_MOT[1] + 1.0
    s = None
    for sg in (-1, 1):
        f = boite(xa, xb, YE - B_MOT - 2.0, YP0, *sorted((wz(sg, w_in0), wz(sg, w_in1))))
        f = f.union(boite(xa, xb, YP0 - 4.0, YP0, *sorted((wz(sg, w_sem), wz(sg, w_in1)))).edges('|Y').fillet(2.0))     # semelle
        for x0 in (xa, xb - 6.0):                                                                  # goussets aux 2 bouts
            f = f.union(boite(x0, x0 + 6.0, YP0 - 8.0, YP0, *sorted((wz(sg, w_sem), wz(sg, w_in1)))))
        f = f.cut(cyl_z(XE, YE, wz(sg, w_in0 - 9), wz(sg, w_in1 + 1), 4.0))                       # bout d'arbre interieur
        for a, b in TROUS_MOT:
            f = f.cut(cyl_z(XE + a, YE + b, wz(sg, w_in0 - 9), wz(sg, w_in1 + 1), M3 / 2))
            z_e = ZM + w_in0 if sg > 0 else ZM - w_in0 - H_ECROU
            f = f.cut(cq.Workplane('XY').polygon(6, M3_ECROU).extrude(H_ECROU).translate((XE + a, YE + b, z_e)))
            if b > 0:                                                                             # passage de l'ecrou du haut
                f = f.cut(boite(XE + a - 4.5, XE + a + 4.5, YP0 - 4.1, YP0 + 0.1, *sorted((wz(sg, w_sem - 1), wz(sg, w_in0 + 0.01)))))
        for dx in X_VIS_SEM:
            f = f.cut(cyl_y(XE + dx, wz(sg, W_VIS_SEM), YP0 - 9, YP0 + 1, M3 / 2))
            f = f.cut(ecrou_y(XE + dx, wz(sg, W_VIS_SEM), YP0 - 4.0, +1))
        s = f if s is None else s.union(f)
    return s.val().clean()


# ------------------------------------------------------------------------------------------------------------ tour du bras
def tour():
    y0, y1 = YP1, YT
    t = boite(XA - T_EXT, XA + T_EXT, y0, y1 - EP_HAUT + 0.1, ZM - T_EXT, ZM + T_EXT)
    t = t.cut(boite(XA - T_EXT + T_MUR, XA + T_EXT - T_MUR, y0 - 1, y1, ZM - T_EXT + T_MUR, ZM + T_EXT - T_MUR))
    h0, h1 = y0 + 5.0, y1 - EP_HAUT - 4.0                                     # grandes fenetres : air du L298N, fils, montage
    t = t.cut(boite(XA - 26, XA + 26, h0, h1, ZM - T_EXT - 1, ZM + T_EXT + 1))
    t = t.cut(boite(XA - T_EXT - 1, XA + T_EXT + 1, h0, h1, ZM - 26, ZM + 26))
    t = t.union(boite(XA - T_HAUT, XA + T_HAUT, y1 - EP_HAUT, y1, ZM - T_HAUT, ZM + T_HAUT).edges('|Y').fillet(8.0))
    for dx, dw in PATTES_TOUR:
        t = t.union(boite(XA + dx - 6, XA + dx + 6, y0, y0 + 4.0, ZM + dw - 6, ZM + dw + 6).edges('|Y').fillet(3.0))
        t = t.cut(cyl_y(XA + dx, ZM + dw, y0 - 1, y0 + 5, M3 / 2))
    for dx in (-33.0, 33.0):
        for dw in (-33.0, 33.0):
            t = t.cut(cyl_y(XA + dx, ZM + dw, y1 - EP_HAUT - 1, y1 + 1, M3 / 2))
            t = t.cut(ecrou_y(XA + dx, ZM + dw, y1 - EP_HAUT, +1))
    for x, w, r in trous_platine():                                           # 04/12 : tetes des vis du support de batteries arriere
        if r == 'batteries' and abs(x - XA) < T_EXT + 4.0 and abs(w) < T_EXT + 4.0:   # (sous la paroi arriere) : degagement
            t = t.cut(cyl_y(x, ZM + w, y0 - 1, y0 + 4.0, 3.6))
    t = t.cut(cyl_y(XA + 10.2, ZM, y1 - EP_HAUT - 1, y1 + 1, 17.0))              # passage des cables du bras
    for sx in (-1, 1):                                                            # 29/11 : plateau allege (coins, hors vis et socle)
        for sz in (-1, 1):
            t = t.cut(cyl_y(XA + sx * 41.0, ZM + sz * 41.0, y1 - EP_HAUT - 1, y1 + 1, 3.5))
    return t.val().clean()


# ------------------------------------------------------------------------------- nez : 5 cartes capteurs en V + poteaux de la roulette
def rect_carte(x, w, marge=0.0):
    """(x0, x1, z0, z1) de la carte dont l'element est en (x, w)."""
    if travers(w):
        sg = 1 if w > 0 else -1
        z0, z1 = sorted((w - sg * CARTE_AV, w + sg * CARTE_AR))
        return (x - CARTE_L / 2 - marge, x + CARTE_L / 2 + marge, ZM + z0 - marge, ZM + z1 + marge)
    return (x - CARTE_AR - marge, x + CARTE_AV + marge, ZM + w - CARTE_L / 2 - marge, ZM + w + CARTE_L / 2 + marge)


def cartes_volumes():
    y1 = Y_PL[1]
    return [boite(x0, x1, y1, y1 + 1.6, z0, z1) for x0, x1, z0, z1 in (rect_carte(x, w) for x, w in ELEMENTS)]


def nez():
    y0, y1 = Y_PL
    s = None
    for x, w in ELEMENTS:                                                                     # plaque : la place des 5 cartes + 2,5 mm
        x0, x1, z0, z1 = rect_carte(x, w, JEU + 2.5)
        b = boite(max(x0, X_AR_PLAQUE - EP_MUR), x1, y0, y1, z0, z1).edges('|Y').fillet(2.0)
        s = b if s is None else s.union(b)
        if travers(w):                                                                        # nervures sous les ailes
            for xx in (x0, x1 - EP_NERV):
                s = s.union(boite(xx, xx + EP_NERV, y0 - H_NERV, y0 + 0.1, z0 + 1.0, z1 - 1.0))
            zb = z1 - 1.0 - EP_NERV if w > 0 else z0 + 1.0                                     # nervure du bout de l'aile
            s = s.union(boite(x0, x1, y0 - H_NERV, y0 + 0.1, zb, zb + EP_NERV))
    xa, xb = X_AR_PLAQUE - EP_MUR, X_C + CARTE_AV + JEU + 2.5                                  # nervure sous l'axe du nez
    for zz in (ZM - 10.5, ZM + 10.5 - EP_NERV):
        s = s.union(boite(xa, xb - 2.0, y0 - H_NERV, y0 + 0.1, zz, zz + EP_NERV))
    s = s.union(boite(X_AR_PLAQUE - EP_MUR, X_AR_PLAQUE, y0, YP0, ZM - Z_MUR, ZM + Z_MUR))       # mur arriere (jusqu'a la platine)
    s = s.union(boite(X_SEMELLE_NEZ, X_AR_PLAQUE, YP0 - 4.0, YP0, ZM - Z_MUR, ZM + Z_MUR).edges('|Y').fillet(3.0))   # semelle
    for sg in (-1, 1):                                                                        # joues : mur + semelle + poteaux = caisson
        za, zb = sorted((wz(sg, Z_MUR - EP_JOUE), wz(sg, Z_MUR)))
        s = s.union(boite(X_SEMELLE_NEZ, X_AR_PLAQUE, Y_ROUL + 0.5, YP0 - 3.9, za, zb))
        za, zb = sorted((wz(sg, Z_MUR - EP_JOUE), wz(sg, Z_MUR)))
        if y0 < Y_ROUL:
            s = s.union(boite(X_ROUL + R_EMPRISE + 0.8, X_AR_PLAQUE, y0, Y_ROUL + 0.6, za, zb))      # bas de la joue jusqu'a la plaque
    for sg in (-1, 1):                                                                        # 2 poteaux de la roulette
        s = s.union(boite(X_ROUL - 4.0, X_ROUL + 4.0, Y_ROUL, YP0 - 3.9, wz(sg, R_ENTRAXE / 2) - 4.0, wz(sg, R_ENTRAXE / 2) + 4.0))
    # cartes : fenetre de l'element, trou de la vis M3 (ecrou dessous), encoche des picots
    for x, w in ELEMENTS:
        z = ZM + w
        if travers(w):
            sg = 1 if w > 0 else -1
            s = s.cut(boite(x - 5.5, x + 5.5, y0 - 4, y1 + 1, z - 3.9, z + 3.9))
            s = s.cut(cyl_y(x, z + sg * TROU_CARTE, y0 - 5, y1 + 1, M3 / 2))
            s = s.cut(ecrou_y(x, z + sg * TROU_CARTE, y0 - 0.01, +1))
            s = s.cut(boite(x - 6.5, x + 6.5, y1 - 1.3, y1 + 1, z + sg * PIQUES[0], z + sg * PIQUES[1]))
        else:
            s = s.cut(boite(x - 3.9, x + 3.9, y0 - 4, y1 + 1, z - 5.5, z + 5.5))
            s = s.cut(cyl_y(x - TROU_CARTE, z, y0 - 5, y1 + 1, M3 / 2))
            s = s.cut(ecrou_y(x - TROU_CARTE, z, y0 - 0.01, +1))
            s = s.cut(boite(x - PIQUES[1], x - PIQUES[0], y1 - 1.3, y1 + 1, z - 6.5, z + 6.5))
    # 3 vis M3 x 8 depuis le dessus de la platine ; ecrous dans des logements sous la semelle
    for x, w in NEZ_VIS:
        s = s.cut(cyl_y(x, ZM + w, YP0 - 6, YP0 + 1, M3 / 2))
        s = s.cut(ecrou_y(x, ZM + w, YP0 - 4.0, +1))
    # roulette : 2 vis M3 x 10 par dessous, ecrous glisses par l'interieur des poteaux
    for sg in (-1, 1):
        z = wz(sg, R_ENTRAXE / 2)
        s = s.cut(cyl_y(X_ROUL, z, Y_ROUL - 1, Y_ROUL + 12, M3 / 2))
        s = s.cut(fente(X_ROUL, z, Y_ROUL + 4.6, -3.2, 3.2, *((-9.0, 3.2) if sg > 0 else (-3.2, 9.0))))
    return s.val().clean()


def entretoises_l298n():
    """4 entretoises de H_PLOT sous le L298N (une piece a 4 solides ; imprimer debout)."""
    e = None
    for x, w, r in trous_platine():
        if r == 'L298N':
            c = cyl_y(x, ZM + w, YP1, YP1 + H_PLOT, 3.5).cut(cyl_y(x, ZM + w, YP1 - 1, YP1 + H_PLOT + 1, M3 / 2))
            e = c if e is None else e.union(c)
    return e.val()


def support_esp32():
    """Semelle + 4 plots (trous de 1,8 pour vis M2 x 8 autotaraudeuses) ; l'ESP32 est pose retourne sur les plots."""
    y0 = YP1
    s = boite(X_ESP - 16.0, X_ESP + 16.0, y0, y0 + H_SUP, ZM - 33.5, ZM + 33.5).edges('|Y').fillet(4.0)
    s = s.cut(boite(X_ESP - 8.0, X_ESP + 8.0, y0 - 1, y0 + H_SUP + 1, ZM - 15.0, ZM + 15.0).edges('|Y').fillet(3.0))   # allegement
    for sx in (-1, 1):
        for sz in (-1, 1):
            x, z = X_ESP + sx * ESP_TROUS[0], ZM + sz * ESP_TROUS[1]
            s = s.union(cyl_y(x, z, y0 + H_SUP - 0.1, y0 + H_SUP + H_PLOT_ESP, 2.5))
            s = s.cut(cyl_y(x, z, y0 + 1.0, y0 + H_SUP + H_PLOT_ESP + 1, 0.9))
    for sg in (-1, 1):
        s = s.cut(cyl_y(X_ESP + DX_VIS_ESP, wz(sg, W_VIS_ESP), y0 - 1, y0 + H_SUP + 1, M3 / 2))
    for x, w, r in trous_platine():                                         # degagement des tetes de vis du support de batteries avant
        if r == 'batteries' and abs(x - X_ESP) < 16.0 + 3.5:
            s = s.cut(cyl_y(x, ZM + w, y0 - 1, y0 + H_SUP + 1, 3.4))
    return s.val().clean()


def roulette():
    """Roulette a bille standard (encombrement, cotes a remplacer par celles de la vraie)."""
    yb = YS + R_BILLE
    r = boite(X_ROUL - R_PLAT[0] / 2, X_ROUL + R_PLAT[0] / 2, Y_ROUL - R_PLAT_EP, Y_ROUL, ZM - R_PLAT[1] / 2, ZM + R_PLAT[1] / 2).edges('|Y').fillet(7.0)
    r = r.union(cyl_y(X_ROUL, ZM, yb, Y_ROUL - R_PLAT_EP + 0.1, R_BOITIER))
    r = r.cut(cq.Workplane('XY').sphere(R_BILLE + 0.3).translate((X_ROUL, yb, ZM)))
    for sg in (-1, 1):
        r = r.cut(cyl_y(X_ROUL, wz(sg, R_ENTRAXE / 2), Y_ROUL - 5, Y_ROUL + 1, R_TROU_ROUL))
    r = r.union(cq.Workplane('XY').sphere(R_BILLE).translate((X_ROUL, yb, ZM)))
    return r.val().clean()


# --------------------------------------------------------------------------------------- 2 supports de batteries en M
def support_m(x0, x1, bout):
    """Un M vu de face : fond sous les 2 batteries (2 creux), une jambe de chaque cote jusqu'a la platine, une patte visee
    sous la platine de chaque cote ; levre au bout des batteries (bout 'ar' ou 'av')."""
    yb0 = Y_BAT - R_BATT - EP_M
    zj = Z_BAT_EXT + 0.4 + EP_JAMBE
    m = boite(x0, x1, yb0, Y_BAT - 3.0, ZM - zj, ZM + zj)
    for sg in (-1, 1):
        m = m.cut(cyl_x(Y_BAT, wz(sg, W_BAT), x0 - 1, x1 + 1, R_BATT + 0.2))                 # les 2 creux du M
    for sg in (-1, 1):
        za, zb = sorted((wz(sg, Z_BAT_EXT + 0.4), wz(sg, zj)))
        m = m.union(boite(x0, x1, yb0, YP0 - 3.9, za, zb))                                      # jambe
        za, zb = sorted((wz(sg, Z_BAT_EXT + 0.4), wz(sg, Z_TROU_M + 4.5)))
        m = m.union(boite(x0, x1, YP0 - 4.0, YP0, za, zb).edges('|X').fillet(1.0))              # patte sous la platine
    xl0, xl1 = (x0, x0 + LEVRE) if bout == 'ar' else (x1 - LEVRE, x1)
    m = m.union(boite(xl0, xl1, yb0, Y_BAT - 4.0, ZM - zj, ZM + zj))                           # levre de bout
    for x, w, r in trous_platine():                                          # degagement des bossages d'ecrous sous la platine
        if r in ('L298N', 'abaisseur', 'tour'):
            m = m.cut(cyl_y(x, ZM + w, YP0 - 3.6, YP0 + 1, 5.6))
    xm = (x0 + x1) / 2
    for sg in (-1, 1):
        m = m.cut(cyl_y(xm, wz(sg, Z_TROU_M), YP0 - 6, YP0 + 1, M3 / 2))
        m = m.cut(ecrou_y(xm, wz(sg, Z_TROU_M), YP0 - 4.0, +1))
    return m


def supports_batteries():
    s = None
    for x0, x1, bout in SUPPORTS_M:
        m = support_m(x0, x1, bout)
        s = m if s is None else s.union(m)
    return s.val()


# ------------------------------------------------------------------------------------------------------------ visserie
def vis_modele(L):
    """Vis CHC M3 x L : dessous de la tete en y = 0, tete vers +y, tige vers -y."""
    v = cq.Workplane('XZ').circle(2.75).extrude(-3.0)
    v = v.cut(cq.Workplane('XZ').polygon(6, 2.5 * 1.1547).extrude(-2.0).translate((0, 1.0, 0)))
    v = v.union(cq.Workplane('XZ').circle(1.5).extrude(L))
    return v.val().clean()


def vis_m2():
    """Vis M2 x 8 (tete 3,8 x 2)."""
    v = cq.Workplane('XZ').circle(1.9).extrude(-2.0)
    v = v.union(cq.Workplane('XZ').circle(1.0).extrude(8.0))
    return v.val().clean()


def ecrou_modele():
    """Ecrou M3 (5,5 sur plats, 2,4 d'epaisseur) : y 0..2,4."""
    e = cq.Workplane('XZ').polygon(6, 5.5 * 1.1547).extrude(-2.4)
    return e.cut(cq.Workplane('XZ').circle(1.55).extrude(-2.4)).val().clean()     # 1,55 : pas d'interference affichee avec la tige


# rotations (lignes ; assemblage = R . local) : la tige (local -y) part dans la direction voulue
R_BAS = (1, 0, 0, 0, 1, 0, 0, 0, 1)
R_HAUT = (1, 0, 0, 0, -1, 0, 0, 0, -1)
R_VERS_MZ = (1, 0, 0, 0, 0, -1, 0, 1, 0)
R_VERS_PZ = (1, 0, 0, 0, 0, 1, 0, -1, 0)


def visserie():
    """(fichier, R, point, role) : point = dessous de la tete (vis) ou face de l'ecrou (local y = 0)."""
    v = []
    def vis(L, x, y, z, role, R=R_BAS):
        v.append(('kart vis M3x%d' % L, R, (x, y, z), role))
    def ecr(x, y, z, role, R=R_BAS):
        v.append(('kart ecrou M3', R, (x, y, z), role))
    w_in0 = W_MOT_INT - BOSSAGE - 0.2 - 4.0
    for sg in (-1, 1):
        R = R_VERS_MZ if sg > 0 else R_VERS_PZ
        for a, b in TROUS_MOT:
            vis(30, XE + a, YE + b, wz(sg, W_FACE_MOT), 'moteur', R)
            ecr(XE + a, YE + b, wz(sg, w_in0), 'moteur', R)
    for x, w, r in trous_platine():
        z = ZM + w
        if r == 'tour':                                 # platine en bois : ecrous simplement poses sous la platine
            vis(12, x, YP1 + 4.0, z, r); ecr(x, YP0 - 2.4, z, r)
        elif r == 'L298N':
            vis(12, x, YP1 + H_PLOT + 1.6, z, r); ecr(x, YP0 - 2.4, z, r)
        elif r in ('batteries', 'nez', 'support moteur'):
            vis(10, x, YP1, z, r); ecr(x, YP0 - 3.95, z, r)          # platine 5 + patte 4 : M3 x 10
    for dx in (-33.0, 33.0):                     # bras : ecrous captifs sous le plateau de la tour (vis du socle : reprises du robot)
        for dw in (-33.0, 33.0):
            ecr(XA + dx, YT - EP_HAUT + 0.1, ZM + dw, 'bras')
    for x, w in ELEMENTS:
        p = (x, ZM + math.copysign(abs(w) + TROU_CARTE, w)) if travers(w) else (x - TROU_CARTE, ZM + w)
        vis(8, p[0], Y_PL[1] + 1.6, p[1], 'capteur'); ecr(p[0], Y_PL[0] + 0.05, p[1], 'capteur')     # ecrou dans la plaque
    for sg in (-1, 1):                           # support de l'ESP32 : M3 x 12, ecrou sous la platine (bois)
        vis(12, X_ESP + DX_VIS_ESP, YP1 + H_SUP, wz(sg, W_VIS_ESP), 'ESP32'); ecr(X_ESP + DX_VIS_ESP, YP0 - 2.4, wz(sg, W_VIS_ESP), 'ESP32')
    for sx in (-1, 1):                           # ESP32 : 4 vis M2 x 8 dans les plots (carte 1,6 mm)
        for sz in (-1, 1):
            v.append(('kart vis M2x8', R_BAS, (X_ESP + sx * ESP_TROUS[0], YP1 + H_SUP + H_PLOT_ESP + 1.6, ZM + sz * ESP_TROUS[1]), 'ESP32'))
    for sg in (-1, 1):
        vis(10, X_ROUL, Y_ROUL - R_PLAT_EP, wz(sg, R_ENTRAXE / 2), 'roulette', R_HAUT)
        ecr(X_ROUL, Y_ROUL + 4.7, wz(sg, R_ENTRAXE / 2), 'roulette')
    return v


NOM_NEZ, NOM_BAT, NOM_MOT = 'nez 5 capteurs en V et roulette', 'supports batteries en M x2', 'supports moteurs x2'


def pieces():
    return [('platine kart', platine()), ('tour du bras', tour()), (NOM_NEZ, nez()),
            (NOM_BAT, supports_batteries()), (NOM_MOT, supports_moteurs()), ('roulette a bille (encombrement)', roulette()), ('support ESP32', support_esp32()), ('entretoises L298N', entretoises_l298n())]


def positions():
    return dict(XA=XA, ZM=ZM, YS=YS, YT=YT, XE=XE, YE=YE, W_ROUE=W_ROUE, W_MOT=W_MOT, A_MOT=A_MOT, Y_BAT=Y_BAT, W_BAT=W_BAT,
                XC_BAT=XC_BAT, YP0=YP0, YP1=YP1, L_CAPT=L_CAPT, X_ROUL=X_ROUL, Y_PL=list(Y_PL), X_ESP=X_ESP, X_L298N=X_L298N, H_PLOT=H_PLOT,
                H_SUP=H_SUP, H_PLOT_ESP=H_PLOT_ESP, NOM_NEZ=NOM_NEZ, NOM_BAT=NOM_BAT, NOM_MOT=NOM_MOT, EP=EP, RHO_BOIS=RHO_BOIS, H_ELEM=H_ELEM,
                cartes=[[x, w, 'travers' if travers(w) else 'long'] for x, w in ELEMENTS],
                appui=[[XE, ZM + W_ROUE], [X_ROUL, ZM], [XE, ZM - W_ROUE]],
                L298N=[X_L298N, YP1 + H_PLOT, ZM], esp32=[X_ESP, YP1 + H_SUP + H_PLOT_ESP, ZM], abaisseur=[X_ABAISSEUR, YP1, ZM], trous_platine=trous_platine(),
                visserie=[[f, list(R), list(p), r] for f, R, p, r in visserie()], longueur=[XP0, XP1])


if __name__ == '__main__':
    out = sys.argv[1]
    os.makedirs(out, exist_ok=True)
    vol = {}
    pcs = pieces()
    bb = platine_dxf(pcs[0][1], os.path.join(out, 'platine kart (bois).dxf'))
    print('DXF de la platine : %.1f x %.1f mm' % (bb.xlen, bb.ylen))
    for nom, s in pcs + [('kart vis M3x%d' % L, vis_modele(L)) for L in (8, 10, 12, 30)] + [('kart vis M2x8', vis_m2())] + [('kart ecrou M3', ecrou_modele())]:
        b = s.BoundingBox()
        vol[nom] = s.Volume() / 1000
        print('%-34s valide %s solides %d  volume %6.1f cm3  x %.1f..%.1f y %.1f..%.1f z %.1f..%.1f' % (
            nom, s.isValid(), len(s.Solids()), s.Volume() / 1000, b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax))
        cq.exporters.export(cq.Workplane().add(s), os.path.join(out, nom + '.step'))
        if not nom.startswith('kart '):
            cq.exporters.export(cq.Workplane().add(s), os.path.join(out, nom + '.stl'), tolerance=0.05, angularTolerance=0.2)
    cs = cartes_volumes()
    for i in range(len(cs)):
        for j in range(i + 1, len(cs)):
            k = cs[i].intersect(cs[j])
            if k.vals() and k.val().Volume() > 1e-6:
                print('ATTENTION cartes %d et %d se chevauchent' % (i, j))
    P = positions()
    json.dump(P, open(os.path.join(out, 'chassis_kart.json'), 'w'), indent=1)
    imp = sum(v for n, v in vol.items() if not n.startswith('kart ') and not n.startswith('roulette') and n != 'platine kart')
    print('PLA imprime %.1f cm3 (~%.0f g a 50 %% de matiere) ; platine en bois %.1f cm3 (~%.0f g) ; alveoles : %d' % (
        imp, imp * 1.24 * 0.5, vol['platine kart'], vol['platine kart'] * RHO_BOIS, len(alveoles())))
    xs = [x for x, _ in ELEMENTS]
    print('longueur platine %.1f mm (essieu %+.1f..%+.1f) ; capteurs : milieu essieu %+.1f, avant des cartes %+.1f ; roulette essieu %+.1f ; '
          'batteries %+.1f..%+.1f' % (XP1 - XP0, XP0 - XE, XP1 - XE, L_CAPT, X_C + CARTE_AV - XE, X_ROUL - XE, X_BAT_AR - XE, X_BAT_AV - XE))
    print('elements (x depuis l essieu, w) :', [(round(x - XE, 1), w, 'travers' if travers(w) else 'long') for x, w in ELEMENTS])
    from collections import Counter
    print('visserie :', dict(Counter(f for f, _, _, _ in P['visserie'])), dict(Counter(r for _, _, _, r in P['visserie'])))
