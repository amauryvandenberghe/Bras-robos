"""04/12/2026 : VIBRATIONS DU ROBOT KART QUAND LE BRAS BOUGE (simulation dynamique 3D, sans Gazebo).

Modele
- chassis du kart v4 = corps rigide LIBRE (6 degres de liberte) : masses de stabilite_kart.py (pieces imprimees : volume x
  densite, platine en bois ; composants : valeurs typiques NON pesees), pose sur ses 2 roues et sa roulette a bille par des
  contacts elastiques UNILATERAUX (ils peuvent decoller) avec adherence / glissement ;
- roues motrices non alimentees pendant la mission (arreter_conduite : PWM 0) : seul le frottement du reducteur les retient.
  (Le « frein » du L298N n'agit pas a l'arret : la force contre-electromotrice est trop faible devant les chutes de tension
  de ses transistors.)
- bras = 4 corps de l'URDF (masses, centres, inerties de SolidWorks), dynamique complete (Newton-Euler recursif) ;
- servos : moteur + reducteur (inertie ramenee), regulateur proportionnel interne avec zone morte, couple et vitesse limites
  (MG996R pour lacet et epaule, petit servo ~0,25 N.m pour coude et poignet) ; lacet et epaule : souplesse (pignons, palonnier,
  bras en PLA) entre le moteur et le bras ;
- ESP32 : consignes envoyees toutes les 20 ms (trames de 50 Hz), lissage de servo.cpp (ressort amorti critique) et variantes,
  trajets de pas_trajet (smoothstep), reseau toutes les 100 ms (pas <= 0,06 rad par servo, petit bruit), interpolation 20 ms.
Mission simulee : Home -> depart reseau (2,5 s) -> balle (25 cm, 40 deg a gauche) -> prise -> panier (25 cm, 60 deg a droite,
  18 cm de haut) -> lacher -> retour au depart reseau -> Home (2,5 s).
VALEURS INCERTAINES (non mesurees) : raideur des contacts, souplesse des servos, frottement des reducteurs, inertie des
  moteurs : tout est rejoue avec des valeurs basses (« souple ») et hautes (« raide »).
Usage (WSL) : ~/venv_cao/bin/python sim_vibrations.py      (resultats : sim_vibrations.log, courbes .png)
"""
import json
import math
import os
import sys
import xml.etree.ElementTree as ET
from multiprocessing import Pool

import numpy as np

ICI = os.path.dirname(os.path.abspath(__file__))
HOME = os.path.expanduser('~')
URDF = HOME + '/ros2_ws/src/mon_bras_robot/urdf/bras_50cm.urdf'
OUT = HOME + '/kart_out3'
G = 9.81
DT = 2.5e-4
OUTIL = np.array([-0.0430, 0.0881, -0.01102])          # point de prise dans le repere « bras quatre » (cinematique.py)
Q_HOME = np.array([0.0, 0.69, 2.46, 1.1704])
Q_REPOS = np.array([-0.000239537083, -0.189490005, 2.28597784, 1.17042136])


# ------------------------------------------------------------------ algebre spatiale (Featherstone)
def sk(v):
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def rot(a, t):
    a = np.asarray(a, float) / np.linalg.norm(a); K = sk(a)
    return np.eye(3) + math.sin(t) * K + (1.0 - math.cos(t)) * K @ K


def rpy(r, p, y):
    return rot([0, 0, 1], y) @ rot([0, 1, 0], p) @ rot([1, 0, 0], r)


def T4(R, p):
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = p; return M


def Xf(E, r):
    """Transformation de Plucker : E = rotation (coordonnees A -> B), r = origine de B dans A (coordonnees A)."""
    X = np.zeros((6, 6)); X[:3, :3] = E; X[3:, 3:] = E; X[3:, :3] = -E @ sk(r); return X


def X_de_T(T):
    return Xf(T[:3, :3].T, T[:3, 3])


def crm(v):
    M = np.zeros((6, 6)); W = sk(v[:3]); M[:3, :3] = W; M[3:, 3:] = W; M[3:, :3] = sk(v[3:]); return M


def Isp(m, c, Ic):
    C = sk(c); I = np.zeros((6, 6))
    I[:3, :3] = Ic + m * C @ C.T; I[:3, 3:] = m * C; I[3:, :3] = m * C.T; I[3:, 3:] = m * np.eye(3)
    return I


class Arbre:
    """Arbre de corps : 0-2 translations x y z, 3-5 lacet / tangage / roulis (chassis = corps 5), 6-9 bras."""

    def __init__(self, corps):
        self.c = corps; self.n = len(corps)
        self.S = [np.r_[np.zeros(3), c['axe']] if c['type'] == 'P' else np.r_[c['axe'], np.zeros(3)] for c in corps]

    def XJ(self, i, qi):
        c = self.c[i]
        if c['type'] == 'P':
            X = np.eye(6); X[3:, :3] = -sk(c['axe'] * qi); return X
        E = rot(c['axe'], qi).T; X = np.zeros((6, 6)); X[:3, :3] = E; X[3:, 3:] = E; return X

    def rnea(self, q, qd, qdd, grav=True):
        n = self.n; X = [None] * n; v = [None] * n; a = [None] * n; f = [None] * n
        a0 = np.array([0, 0, 0, 0, 0, G]) if grav else np.zeros(6)
        for i in range(n):
            Xi = self.XJ(i, q[i]) @ self.c[i]['XT']; X[i] = Xi
            S = self.S[i]; vJ = S * qd[i]; p = self.c[i]['parent']
            if p < 0:
                v[i] = vJ; a[i] = Xi @ a0 + S * qdd[i]
            else:
                v[i] = Xi @ v[p] + vJ; a[i] = Xi @ a[p] + S * qdd[i] + crm(v[i]) @ vJ
            I = self.c[i]['I']
            f[i] = I @ a[i] - crm(v[i]).T @ (I @ v[i])
        tau = np.zeros(n)
        for i in range(n - 1, -1, -1):
            tau[i] = self.S[i] @ f[i]
            p = self.c[i]['parent']
            if p >= 0:
                f[p] = f[p] + X[i].T @ f[i]
        return tau

    def masse(self, q):
        z = np.zeros(self.n); M = np.zeros((self.n, self.n))
        for k in range(self.n):
            e = np.zeros(self.n); e[k] = 1.0
            M[:, k] = self.rnea(q, z, e, grav=False)
        return M


# ------------------------------------------------------------------ modele du kart + bras
def modele():
    import trimesh
    P = json.load(open(OUT + '/chassis_kart.json'))
    XE, YE, YS, ZM, XA = P['XE'], P['YE'], P['YS'], P['ZM'], P['XA']
    A = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])            # assemblage (x avant, y haut, z droite) -> X avant, Y gauche, Z haut

    def pt(p):
        return np.array([p[0] - XE, -(p[2] - ZM), p[1] - YS]) / 1000.0

    Ich = np.zeros((6, 6)); m_ch = 0.0; detail = []
    for nom in ('platine kart', 'tour du bras', P['NOM_NEZ'], P['NOM_BAT'], P['NOM_MOT']):
        me = trimesh.load(OUT + '/' + nom + '.stl')
        rho = P['RHO_BOIS'] if nom == 'platine kart' else 1.24 * 0.5
        m = me.volume * rho * 1e-6
        Ich += Isp(m, pt(me.center_mass), A @ me.moment_inertia @ A.T * rho * 1e-12); m_ch += m; detail.append((nom, m))
    pts = []
    for sg in (-1, 1):
        pts += [(29.0, [XE + 21.9, YE, ZM + sg * P['W_MOT']]), (12.0, [XE, YE, ZM + sg * P['W_ROUE']]),
                (45.0, [P['XC_BAT'], P['Y_BAT'], ZM + sg * P['W_BAT']])]
    pts += [(20.0, [P['esp32'][0], P['esp32'][1] + 4.0, ZM]), (15.0, [P['X_ROUL'], YS + 10.0, ZM]),
            (26.0, [P['L298N'][0], P['L298N'][1] + 12.0, ZM]), (15.0, [P['abaisseur'][0], P['abaisseur'][1] + 8.0, ZM]),
            (15.0, [XE + P['L_CAPT'] - 12.0, YS + 19.0, ZM]), (25.0, [XA, P['YP1'], ZM]), (15.0, [XA, P['YP1'] + 5.0, ZM])]
    for g, p in pts:
        Ich += Isp(g / 1000.0, pt(p), np.zeros((3, 3))); m_ch += g / 1000.0

    # --- URDF
    U = ET.parse(URDF).getroot()
    L = {}
    for l in U.findall('link'):
        i = l.find('inertial')
        if i is None:
            continue
        o = i.find('origin'); I = {k: float(v) for k, v in i.find('inertia').attrib.items()}
        Ic = np.array([[I['ixx'], I['ixy'], I['ixz']], [I['ixy'], I['iyy'], I['iyz']], [I['ixz'], I['iyz'], I['izz']]])
        Rr = rpy(*[float(v) for v in o.get('rpy', '0 0 0').split()])
        L[l.get('name')] = Isp(float(i.find('mass').get('value')), np.array([float(v) for v in o.get('xyz').split()]), Rr @ Ic @ Rr.T)
    J = {}
    for j in U.findall('joint'):
        o = j.find('origin'); ax = j.find('axis')
        J[j.get('name')] = dict(parent=j.find('parent').get('link'), enfant=j.find('child').get('link'),
                                T=T4(rpy(*[float(v) for v in o.get('rpy').split()]), [float(v) for v in o.get('xyz').split()]),
                                axe=np.array([float(v) for v in ax.get('xyz').split()]) if ax is not None else np.array([0, 0, 1.0]))
    T_ch_monde = T4(np.eye(3), [(XA - XE) / 1000.0, 0.0, 0.0])      # repere URDF « world » (au sol, sous l'axe du bras)
    T_ch_base = T_ch_monde @ J['robot_socle']['T']
    Ich += X_de_T(T_ch_base).T @ L['base_link'] @ X_de_T(T_ch_base); m_ch += L['base_link'][5, 5]
    I4 = L['bras quatre'].copy()
    for n in ('joint_base_bras_44', 'joint_base_bras_45', 'joint_base_bras_46'):
        X = X_de_T(J[n]['T']); I4 += X.T @ L[J[n]['enfant']] @ X
    Z6 = np.zeros((6, 6))
    corps = [dict(type='P', axe=np.array([1.0, 0, 0]), parent=-1, XT=np.eye(6), I=Z6),
             dict(type='P', axe=np.array([0, 1.0, 0]), parent=0, XT=np.eye(6), I=Z6),
             dict(type='P', axe=np.array([0, 0, 1.0]), parent=1, XT=np.eye(6), I=Z6),
             dict(type='R', axe=np.array([0, 0, 1.0]), parent=2, XT=np.eye(6), I=Z6),
             dict(type='R', axe=np.array([0, 1.0, 0]), parent=3, XT=np.eye(6), I=Z6),
             dict(type='R', axe=np.array([1.0, 0, 0]), parent=4, XT=np.eye(6), I=Ich)]
    Torig = []
    for k, (nj, nl) in enumerate((('joint_base_bras_1', 'bras un'), ('joint_base_bras_2', 'bras deux'),
                                   ('joint_base_bras_3', 'bras trois'), ('joint_base_bras_4', 'bras quatre'))):
        T = (T_ch_base @ J[nj]['T']) if k == 0 else J[nj]['T']
        Torig.append(T)
        corps.append(dict(type='R', axe=J[nj]['axe'] / np.linalg.norm(J[nj]['axe']), parent=5 + k, XT=X_de_T(T),
                          I=I4 if nl == 'bras quatre' else L[nl]))
    r_roue = (YE - YS) / 1000.0
    contacts = [dict(nom='roue G', roue=True, p=np.array([0.0, P['W_ROUE'] / 1000.0, r_roue]), r=r_roue),
                dict(nom='roue D', roue=True, p=np.array([0.0, -P['W_ROUE'] / 1000.0, r_roue]), r=r_roue),
                dict(nom='roulette', roue=False, p=pt([P['X_ROUL'], YS, ZM]), r=0.0)]
    return dict(arbre=Arbre(corps), Torig=Torig, axes=[c['axe'] for c in corps[6:]], contacts=contacts, m_ch=m_ch, detail=detail)


def fk_outil(mdl, q):
    """Point de prise (monde) pour l'etat complet q (10)."""
    T = T4(rot([0, 0, 1], q[3]) @ rot([0, 1, 0], q[4]) @ rot([1, 0, 0], q[5]), q[:3])
    for k in range(4):
        T = T @ mdl['Torig'][k] @ T4(rot(mdl['axes'][k], q[6 + k]), np.zeros(3))
    return (T @ np.r_[OUTIL, 1.0])[:3]


# ------------------------------------------------------------------ servos, lissage de l'ESP32, mission
SERVOS = [dict(nom='lacet', ts=1.0, w0=7.0, Jm=3e-3, souple=True), dict(nom='epaule', ts=1.0, w0=7.0, Jm=3e-3, souple=True),
          dict(nom='coude', ts=0.25, w0=10.0, Jm=6e-4, souple=False), dict(nom='poignet', ts=0.25, w0=10.0, Jm=6e-4, souple=False)]
KS, ZONE_MORTE = 19.0, 0.009          # pleine puissance a ~3 deg d'ecart ; zone morte ~0,5 deg
PARAMS = dict(nominal=dict(kn=30e3, kg=25.0, Fc=0.5, tf=0.02),
              souple=dict(kn=10e3, kg=12.0, Fc=0.2, tf=0.01),
              raide=dict(kn=80e3, kg=50.0, Fc=1.0, tf=0.03))


class Lissage:
    """servos_lisser() de servo.cpp (appele toutes les 20 ms) et variantes.
    'critique' : ressort amorti critique omega, vitesse <= vmax (= programme actuel avec omega 14, vmax 4)
    'double'   : deux etages critiques en cascade (acceleration continue, pas de a-coup au depart)
    'amax'     : critique + acceleration limitee
    'zv'       : critique + mise en forme « ZV » : la consigne envoyee = moyenne de la consigne lissee maintenant et il y a
                 h trames (annule la vibration a la frequence 1 / (2 h x 20 ms))"""

    def __init__(self, q0, genre='critique', w=14.0, vmax=4.0, amax=None, h=0):
        self.g, self.w, self.vmax, self.amax, self.h = genre, w, vmax, amax, h
        self.x = q0.copy(); self.v = np.zeros_like(q0); self.x2 = q0.copy(); self.v2 = np.zeros_like(q0)
        self.hist = [q0.copy()] * (h + 1)

    def pas(self, c, dt=0.02):
        w = self.w
        a = w * w * (c - self.x) - 2.0 * w * self.v
        if self.amax:
            a = np.clip(a, -self.amax, self.amax)
        self.v = np.clip(self.v + a * dt, -self.vmax, self.vmax); self.x = self.x + self.v * dt
        out = self.x
        if self.g == 'double':
            a2 = w * w * (self.x - self.x2) - 2.0 * w * self.v2
            self.v2 = np.clip(self.v2 + a2 * dt, -self.vmax, self.vmax); self.x2 = self.x2 + self.v2 * dt
            out = self.x2
        if self.h:
            self.hist = self.hist[1:] + [out.copy()]
            out = 0.5 * (self.hist[-1] + self.hist[0])
        return out


def cibles_mission():
    sys.path.insert(0, HOME + '/ros2_ws/src/mon_bras_robot/ia_50cm')
    from cinematique import Bras
    B = Bras()
    D = math.pi / 180.0
    qb, eb = B.ik([0.25 * math.cos(40 * D), 0.25 * math.sin(40 * D), 0.0148], Q_REPOS)
    qp, ep = B.ik([0.25 * math.cos(-60 * D), 0.25 * math.sin(-60 * D), 0.18], qb)
    return np.array(qb), np.array(qp)


class Mission:
    """Consigne des 4 servos toutes les 20 ms : pas_trajet (smoothstep), reseau (100 ms, pas <= 0,06 rad, bruit), attente."""

    def __init__(self, qb, qp, graine=1):
        self.etapes = [('attente', None, 0.6), ('trajet', Q_REPOS, 2.5), ('reseau', qb, 8.0), ('attente', None, 0.6),
                       ('reseau', qp, 8.0), ('attente', None, 0.6), ('reseau', Q_REPOS, 8.0), ('trajet', Q_HOME, 2.5),
                       ('attente', None, 1.2)]
        self.k = 0; self.t0 = 0.0; self.dep = Q_HOME.copy(); self.c = Q_HOME.copy()
        self.rng = np.random.default_rng(graine); self.fini = False
        self.qn = self.prec = self.suiv = None; self.t_pas = 0.0

    def nom(self):
        return self.etapes[min(self.k, len(self.etapes) - 1)][0]

    def consigne(self, t):
        if self.fini:
            return self.c
        genre, cible, duree = self.etapes[self.k]
        tt = t - self.t0
        fin = False
        if genre == 'attente':
            fin = tt >= duree
        elif genre == 'trajet':
            s = min(1.0, tt / duree); s = s * s * (3 - 2 * s)
            self.c = self.dep + (cible - self.dep) * s; fin = tt >= duree
        else:
            if self.qn is None:
                self.qn = self.c.copy(); self.prec = self.c.copy(); self.suiv = self.c.copy(); self.t_pas = t - 0.1
            if t - self.t_pas >= 0.1 - 1e-9:
                pas = np.clip(0.6 * (cible - self.qn), -0.06, 0.06) + self.rng.normal(0.0, 0.003, 4)
                self.qn = self.qn + pas; self.prec = self.suiv.copy(); self.suiv = self.qn.copy(); self.t_pas = t
                if np.abs(cible - self.qn).max() < 0.008 or tt >= duree:
                    fin = True
            s = min(1.0, (t - self.t_pas) / 0.1)
            self.c = self.prec + (self.suiv - self.prec) * s
        if fin:
            self.k += 1; self.t0 = t; self.dep = self.c.copy(); self.qn = None
            if self.k >= len(self.etapes):
                self.fini = True
        return self.c


# ------------------------------------------------------------------ simulation
MDL = None


def init_proc():
    global MDL
    MDL = modele()


def simuler(arg):
    nom, liss, pnom, graine, traces = arg
    mdl = MDL; P = PARAMS[pnom]; arb = mdl['arbre']
    qb, qp = CIBLES
    n = 10
    q = np.zeros(n); q[6:] = Q_HOME; qd = np.zeros(n)
    phi = Q_HOME.copy(); phid = np.zeros(4)
    lis = Lissage(Q_HOME, **liss); mis = Mission(qb, qp, graine)
    cmd = Q_HOME.copy()
    kn = P['kn']; cn = 2 * 0.3 * math.sqrt(kn * 0.25); kt = 20e3; ct = 2 * 0.5 * math.sqrt(kt * 0.25)
    kg = P['kg']; cg = 2 * 0.08 * math.sqrt(kg * 6e-3)
    fr = [dict(sl=0.0, st=0.0) for _ in mdl['contacts']]
    Minv = None; h = None
    t = 0.0; k = 0
    S = dict(t=[], pince=[], tangage=[], roulis=[], lacet=[], x=[], y=[], Fn=[], ecart=[], sat=np.zeros(4), tmax=np.zeros(4), phase=[])
    while not mis.fini:
        if k % 80 == 0:                              # ESP32 : nouvelle consigne lissee toutes les 20 ms (trame 50 Hz)
            cmd = lis.pas(mis.consigne(t))
        if k % 16 == 0:
            M = arb.masse(q)
            for j, s in enumerate(SERVOS):
                if not s['souple']:
                    M[6 + j, 6 + j] += s['Jm']
            Minv = np.linalg.inv(M)
        if k % 4 == 0:
            h = arb.rnea(q, qd, np.zeros(n))
        Q = -h.copy()
        # --- contacts
        cy, sy, cp, sp, cr, sr = math.cos(q[3]), math.sin(q[3]), math.cos(q[4]), math.sin(q[4]), math.cos(q[5]), math.sin(q[5])
        Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1.0]]); Ry = np.array([[cp, 0, sp], [0, 1.0, 0], [-sp, 0, cp]])
        Rx = np.array([[1.0, 0, 0], [0, cr, -sr], [0, sr, cr]]); R = Rz @ Ry @ Rx
        ez = np.array([0, 0, 1.0]); ay = Rz[:, 1]; ax = (Rz @ Ry)[:, 0]
        w = qd[3] * ez + qd[4] * ay + qd[5] * ax
        tl = np.array([R[0, 0], R[1, 0], 0.0]); tl /= np.linalg.norm(tl); tt = np.array([-tl[1], tl[0], 0.0])
        Fns = []
        for c, f in zip(mdl['contacts'], fr):
            pc = q[:3] + R @ c['p'] - np.array([0, 0, c['r']])
            d = pc - q[:3]
            vc = qd[:3] + np.cross(w, d)
            pen = -pc[2]
            Fn = max(0.0, kn * pen - cn * vc[2]) if pen > 0 else 0.0
            vl, vt = vc @ tl, vc @ tt
            if c['roue']:
                lim_l, lim_t = min(0.8 * Fn, P['Fc']), 0.8 * Fn
            else:
                lim_l = lim_t = 0.03 * Fn
            F = np.array([0, 0, Fn])
            for cle, vv, lim, tv in (('sl', vl, lim_l, tl), ('st', vt, lim_t, tt)):
                f[cle] += vv * DT
                Ft = -kt * f[cle] - ct * vv
                if abs(Ft) > lim:
                    Ft = math.copysign(lim, Ft); f[cle] = -Ft / kt
                F = F + Ft * tv
            tau = np.cross(d, F)
            Q[:3] += F; Q[3] += tau @ ez; Q[4] += tau @ ay; Q[5] += tau @ ax
            Fns.append(Fn)
        # --- servos
        th, thd = q[6:], qd[6:]
        for j, s in enumerate(SERVOS):
            pos, vit = (phi[j], phid[j]) if s['souple'] else (th[j], thd[j])
            e = cmd[j] - pos
            bm = s['ts'] / s['w0']
            if abs(e) < ZONE_MORTE:
                tm = -bm * vit; u = 0.0
            else:
                u = max(-1.0, min(1.0, KS * (e - math.copysign(ZONE_MORTE, e))))
                tm = u * s['ts'] - bm * vit
            tm -= s['ts'] * P['tf'] / 1.0 * math.tanh(vit / 0.02)
            if abs(u) >= 1.0:
                S['sat'][j] += DT
            if s['souple']:
                tc = kg * (phi[j] - th[j]) + cg * (phid[j] - thd[j])
                phid[j] += (tm - tc) / s['Jm'] * DT
                Q[6 + j] += tc
                S['tmax'][j] = max(S['tmax'][j], abs(tc))
            else:
                Q[6 + j] += tm
                S['tmax'][j] = max(S['tmax'][j], abs(tm))
        qdd = Minv @ Q
        qd += qdd * DT; q += qd * DT
        phi += phid * DT
        if k % 8 == 0:                                 # releves toutes les 2 ms
            S['t'].append(t); S['pince'].append(fk_outil(mdl, q)); S['tangage'].append(q[4]); S['roulis'].append(q[5])
            S['lacet'].append(q[3]); S['x'].append(q[0]); S['y'].append(q[1]); S['Fn'].append(Fns); S['phase'].append(mis.k)
            qi = np.r_[np.zeros(6), cmd]; S['ecart'].append(fk_outil(mdl, qi))
        t += DT; k += 1
    return resume(nom, pnom, S, traces)


def resume(nom, pnom, S, traces):
    from scipy.signal import butter, filtfilt
    t = np.array(S['t']); pince = np.array(S['pince']); Fn = np.array(S['Fn'])
    i0 = np.searchsorted(t, 0.5)
    b, a = butter(2, 3.0 / 250.0, 'high')
    hp = filtfilt(b, a, pince[i0:], axis=0) * 1000.0                 # mm, au-dessus de 3 Hz
    vib = np.linalg.norm(hp, axis=1)
    ph = np.array(S['phase'][i0:])
    att = np.isin(ph, [3, 5, 8])                                    # attentes (prise, lacher, fin), bras cense etre immobile
    ideal = np.array(S['ecart'][i0:])                               # pince si robot et bras etaient rigides et immobiles
    prise = ph == 3
    err_prise = float(np.linalg.norm(pince[i0:][prise] - ideal[prise], axis=1).mean() * 1000.0) if prise.any() else 0.0
    tg = np.degrees(np.array(S['tangage'][i0:]) - S['tangage'][i0]); rl = np.degrees(np.array(S['roulis'][i0:]) - S['roulis'][i0])
    nez = Fn[i0:, 2]; roues = Fn[i0:, :2]
    dx = (S['x'][-1] - S['x'][i0]) * 1000.0; dy = (S['y'][-1] - S['y'][i0]) * 1000.0
    dl = math.degrees(S['lacet'][-1] - S['lacet'][i0])
    dep_max = 1000.0 * max(math.hypot(x - S['x'][i0], y - S['y'][i0]) for x, y in zip(S['x'][i0:], S['y'][i0:]))
    r = dict(nom=nom, p=pnom, vib_rms=float(np.sqrt((vib ** 2).mean())), vib_max=float(vib.max()),
             vib_arret=float(np.sqrt((vib[att] ** 2).mean())) if att.any() else 0.0,
             tangage=float(np.abs(tg).max()), roulis=float(np.abs(rl).max()),
             nez_min=float(nez.min()), nez_air=float((nez <= 0).sum() * 2.0), roue_air=float((roues <= 0).any(axis=1).sum() * 2.0),
             dep=math.hypot(dx, dy), dep_max=dep_max, dlacet=dl, sat=S['sat'] / max(t[-1], 1e-3) * 100.0, tmax=S['tmax'],
             duree=float(t[-1]), nez_statique=float(Fn[i0, 2]), roues_statique=float(Fn[i0, :2].sum()), err_prise=err_prise)
    if traces:
        r['traces'] = dict(t=t[i0:], vib=vib, nez=nez, tangage=tg, phase=ph)
    return r


def ligne(r):
    return ('%-34s %-7s | pince : vib %4.2f mm RMS, max %5.2f, a l arret %4.2f | nez : min %4.2f N, en l air %4.0f ms | roues en l air %4.0f ms'
            ' | tangage %4.2f roulis %4.2f deg | robot bouge %4.1f mm (max %4.1f), tourne %5.2f deg | ecart a la prise %4.1f mm | servos satures %s %% | %4.1f s') % (
        r['nom'], r['p'], r['vib_rms'], r['vib_max'], r['vib_arret'], r['nez_min'], r['nez_air'], r['roue_air'], r['tangage'], r['roulis'],
        r['dep'], r['dep_max'], r['dlacet'], r['err_prise'], '/'.join('%.0f' % s for s in r['sat']), r['duree'])


VARIANTES = [('ACTUEL (critique 14, 4 rad/s)', dict(genre='critique', w=14.0, vmax=4.0)),
             ('critique 8', dict(genre='critique', w=8.0, vmax=4.0)),
             ('critique 14, acceleration <= 6', dict(genre='critique', w=14.0, vmax=4.0, amax=6.0)),
             ('double 24', dict(genre='double', w=24.0, vmax=4.0)),
             ('double 16', dict(genre='double', w=16.0, vmax=4.0)),
             ('critique 14 + ZV 60 ms', dict(genre='critique', w=14.0, vmax=4.0, h=3)),
             ('critique 14 + ZV 40 ms', dict(genre='critique', w=14.0, vmax=4.0, h=2))]

if __name__ == '__main__':
    CIBLES = cibles_mission()
    init_proc()
    m = MDL
    print('Chassis + bras fixe (socle) : %.0f g ; pieces imprimees : %s' % (m['m_ch'] * 1000, ', '.join('%s %.0f g' % (a, b * 1000) for a, b in m['detail'])))
    print('Cibles : balle q = %s ; panier q = %s' % (np.round(CIBLES[0], 3), np.round(CIBLES[1], 3)), flush=True)
    if len(sys.argv) > 1 and sys.argv[1] == 'test':                 # controle : repos 1 s, appuis, duree de calcul
        import time
        Mission.__init__.__defaults__ = (1,)
        t0 = time.time()
        mis_etapes = [('attente', None, 1.0)]
        _orig = Mission.__init__

        def _init(self, qb, qp, graine=1):
            _orig(self, qb, qp, graine); self.etapes = mis_etapes
        Mission.__init__ = _init
        r = simuler(('test repos', VARIANTES[0][1], 'nominal', 1, True))
        T = r['traces']
        print('repos 1 s : %.1f s de calcul ; nez %.2f N, roues %.2f N (total %.2f, poids %.2f N) ; tangage final %.3f deg ; pince bouge %.3f mm' % (
            time.time() - t0, T['nez'][-1], r['roues_statique'], T['nez'][-1] + r['roues_statique'], (m['m_ch'] + 0.2382) * G, T['tangage'][-1], r['vib_max']))
        sys.exit(0)
    essais = [(n, l, p, 1, p == 'nominal' and n.startswith(('ACTUEL', 'double 16', 'critique 8'))) for n, l in VARIANTES for p in PARAMS]
    with Pool(5, initializer=init_proc) as pool:
        res = []
        for r in pool.imap(simuler, essais):
            print(ligne(r), flush=True); res.append(r)
    r0 = res[0]
    print('\nAppuis au repos (Home) : nez %.2f N, roues %.2f N (total %.2f N)' % (r0['nez_statique'], r0['roues_statique'], r0['nez_statique'] + r0['roues_statique']))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    tr = [r for r in res if 'traces' in r]
    fig, axs = plt.subplots(3, 1, figsize=(13, 9), sharex=True)
    for r in tr:
        T = r['traces']
        axs[0].plot(T['t'], T['vib'], lw=0.7, label=r['nom'])
        axs[1].plot(T['t'], T['nez'], lw=0.7, label=r['nom'])
        axs[2].plot(T['t'], T['tangage'], lw=0.7, label=r['nom'])
    axs[0].set_ylabel('vibration de la pince\n(> 3 Hz, mm)'); axs[1].set_ylabel('appui de la roulette (N)'); axs[2].set_ylabel('tangage du robot (deg)')
    axs[2].set_xlabel('temps (s) : Home -> depart reseau -> balle -> prise -> panier -> lacher -> retour -> Home')
    for a in axs:
        a.grid(alpha=0.3); a.legend(fontsize=8)
    fig.suptitle('Kart v4 + bras : mission simulee (valeurs nominales)')
    fig.tight_layout(); fig.savefig(os.path.join(ICI, 'vibrations_mission.png'), dpi=110)
    print('Courbes : vibrations_mission.png')
