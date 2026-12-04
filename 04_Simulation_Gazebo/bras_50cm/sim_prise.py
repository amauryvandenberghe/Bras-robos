"""04/12/2026 : PRISE DE LA BALLE PAR LES MACHOIRES, simulation quasi statique (sans Gazebo, qui ejecte une balle de 2 g).

Pince verticale au-dessus de la reglette (comme a la prise), repere plan de cao_bras.py : X = e (sens de fermeture, en travers),
Y = n (vers le bas), Z = -s (le long des axes des machoires = le long de la reglette, dirigee vers le robot).
Scene (creer_scene.py) : sol ; reglette = plaque 270 x 30 x 2 mm ; anneaux de 15 mm (rayon 6 a 7,5 mm, 5 mm de haut) au pas de
50 mm ; balle de 23 mm posee sur son anneau (centre a 14,8 mm) ; balles voisines a +-50 mm (reglette droite ou tournee de 15 deg).
Pour chaque ecart de position de la pince (dx en travers, dz le long, h en hauteur : h > 0 = pince trop HAUTE, h < 0 = trop BASSE,
par exemple bras qui s'affaisse sous son poids) et chaque ouverture (0,25 rad = SERVO_OUVERT actuel, 0,50 rad = ouverture large) :
  1. descente verticale pince ouverte : se pose-t-elle sur la balle en chemin ? touche-t-elle la reglette, le sol ?
  2. fermeture par pas de 0,015 rad (les 2 machoires tournent en sens inverse, engrenage 1:1) ; a chaque pas, la balle se place
     sans frottement (poussee hors des machoires, retenue par l'anneau, la plaque et le sol, tiree vers le bas) ; le servo cale
     quand la balle ne peut plus s'echapper. Si UNE SEULE machoire touche la balle a ce moment, elle la coince contre son anneau
     avec toute la force du servo (~4 N) : en vrai, c'est la reglette ou la balle qui part (pince qui "chamboule") ;
  3. levage : la reglette reste en bas, le servo continue de serrer, la balle se replace sous son poids (sans frottement) ;
  4. reussite = balle tenue par les 2 machoires a moins de 6 mm de la place prevue DANS LA PINCE (centre du berceau), sans
     avoir touche reglette, sol ni voisines, sans s'etre posee sur la balle ni l'avoir coincee.
Serie 1 : formes comparees (entonnoir compact actuel, berceau ancien, coquilles), ouvertures 0,25 et 0,50, h de -8 a +8.
  -> la pince doit arriver 3 a 5 mm AU-DESSUS du centre de la balle (le bas des cones passe sous la balle et la souleve hors de
     son anneau ; a la bonne hauteur, 3 mm d'ecart en travers suffisent pour qu'une machoire coince la balle contre l'anneau).
Serie 2 : berceaux RELEVES (centre du berceau remonte de 4, 6 ou 8 mm par rapport au point de prise du reseau, qui vise le centre
  de la balle : la pince arrive donc plus haut sans rien changer au reseau), bas rogne en arc ; h = erreur REELLE (affaissement).
Usage (WSL) : ~/venv_cao/bin/python sim_prise.py [1|2]   (resultats : sim_prise_<serie>.log/.png, sim_prise_<serie>_profils.png)
"""
import math
import os
import sys
from multiprocessing import Pool

import numpy as np

ICI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ICI)
R = 11.5
Z_CENTRE_SOL = 14.8
FERME = -0.13
PAS_REG = 50.0
GRILLE_X = (-10, -6, -3, 0, 3, 6, 10)
GRILLE_Z = (-10, -5, 0, 5, 10)
SERIE = sys.argv[1] if len(sys.argv) > 1 else '2'
HAUTEURS = (-8, -5, -3, 0, 3, 5, 8) if SERIE == '1' else (-8, -6, -4, -2, 0, 2, 4)
STL = os.path.expanduser('~/sim_prise_stl')


def pinces():
    """nom -> (fonction machoire k, releve du berceau en mm, ouvertures essayees)."""
    import cao_bras as C
    if SERIE == '1':
        coq = lambda n_haut, l_s: (lambda k: C._machoire_plan_coquille(k, n_haut=n_haut, l_s=l_s, releve=0.0, rogner=False))
        return {'entonnoir compact (actuelle)': (C._machoire_plan, 0.0, (0.25, 0.50)),
                'berceau (ancienne)': (C._machoire_plan_berceau, 0.0, (0.25, 0.50)),
                'coquille 25 mm, bout 5 sous le centre': (coq(5.0, 12.5), 0.0, (0.25, 0.50)),
                'coquille 31 mm, bout 6,5 sous le centre': (coq(6.5, 15.5), 0.0, (0.25, 0.50)),
                'coquille 31 mm, bout 8,5 sous le centre': (coq(8.5, 15.5), 0.0, (0.25, 0.50))}
    coq = lambda rel: (lambda k: C._machoire_plan_coquille(k, n_haut=8.5, l_s=15.5, releve=rel, rogner=True))
    return {'entonnoir actuel (reference)': (C._machoire_plan, 0.0, (0.25,)),
            'entonnoir releve de 6 mm': (lambda k: C._machoire_plan(k, releve=6.0), 6.0, (0.50,)),
            'coquille 31 mm releve de 4 mm': (coq(4.0), 4.0, (0.50,)),
            'coquille 31 mm releve de 6 mm': (coq(6.0), 6.0, (0.25, 0.50)),
            'coquille 31 mm releve de 8 mm': (coq(8.0), 8.0, (0.50,))}


def construire():
    import cadquery as cq
    import cao_bras as C
    os.makedirs(STL, exist_ok=True)
    for f in os.listdir(STL):
        os.remove(os.path.join(STL, f))
    info = {}
    for i, (nom, (f, rel, ouvs)) in enumerate(pinces().items()):
        vols = []
        for k in (1, 2):
            s = f(k)
            vols.append(s.Volume())
            cq.exporters.export(cq.Workplane().add(s), os.path.join(STL, 'p%d_%d.stl' % (i, k)), tolerance=0.05, angularTolerance=0.2)
        info[nom] = dict(i=i, volume=sum(vols) / 1000.0, releve=rel, ouvertures=ouvs)
    geo = dict(ex=(-C.DEMI_ENTRAXE, C.DEMI_ENTRAXE), balle=np.array([C.BALLE_E, C.BALLE_N, -C.BALLE_S]))
    return info, geo


# ------------------------------------------------------------------ geometrie de la scene
class Scene:
    def __init__(self, geo, dx, dz, h, angle_reg):
        self.b0 = geo['balle']                                       # place prevue de la balle (repere pince)
        self.sol = self.b0[1] + Z_CENTRE_SOL + h                    # Y du sol
        self.axe = np.array([self.b0[0] + dx, self.b0[2] + dz])     # (X, Z) de l'anneau de la balle visee
        a = math.radians(angle_reg)
        self.u = np.array([math.sin(a), math.cos(a)])               # direction de la reglette dans (X, Z)
        self.anneaux = [self.axe + k * PAS_REG * self.u for k in (-2, -1, 0, 1, 2)]
        self.voisines = [np.array([c[0], self.sol - Z_CENTRE_SOL, c[1]]) for c in self.anneaux if np.linalg.norm(c - self.axe) > 1]

    def plancher(self, c):
        """Y du plancher sous le centre c : dessus de la plaque (2 mm) au-dessus d'elle, sinon le sol."""
        rel = np.array([c[0] - self.axe[0], c[2] - self.axe[1]])
        le_long, travers = rel @ self.u, rel @ np.array([self.u[1], -self.u[0]])
        return self.sol - (2.0 if (abs(le_long) < 135.0 and abs(travers) < 15.0) else 0.0)

    def pousser_anneau(self, c):
        """Ecarte le centre de balle c (3) de l'anneau vise, de la plaque et du sol. Renvoie c corrige et la penetration."""
        rel = np.array([c[0] - self.axe[0], c[2] - self.axe[1]])
        rho = float(np.linalg.norm(rel)); haut = self.sol - c[1]
        rq, hq = min(max(rho, 6.0), 7.5), min(max(haut, 0.0), 5.0)
        d = math.hypot(rho - rq, haut - hq)
        pen = 0.0
        if d < R:
            pen = R - d
            ur = rel / rho if rho > 1e-9 else np.array([1.0, 0.0])
            vr, vh = (rho - rq) / max(d, 1e-9), (haut - hq) / max(d, 1e-9)
            c = c + pen * np.array([ur[0] * vr, -vh, ur[1] * vr])
        p = self.plancher(c)
        if p - c[1] < R:
            pen = max(pen, R - (p - c[1]))
            c = c.copy(); c[1] = p - R
        return c, pen

    def collisions(self, P):
        """Points P (n x 3) de la surface des machoires : penetrations (mm) dans le sol, la reglette, les voisines."""
        haut = self.sol - P[:, 1]
        sol = max(0.0, -float(haut.min()))
        reg = 0.0
        XZ = P[:, [0, 2]]
        for c in self.anneaux:
            rho = np.linalg.norm(XZ - c, axis=1)
            dedans = (rho >= 6.0) & (rho <= 7.5) & (haut < 5.0)
            if dedans.any():
                reg = max(reg, float((5.0 - haut[dedans]).max()))
        rel = XZ - self.axe
        le_long = rel @ self.u; travers = rel @ np.array([self.u[1], -self.u[0]])
        dans_plaque = (np.abs(le_long) < 135.0) & (np.abs(travers) < 15.0) & (haut < 2.0)
        if dans_plaque.any():
            reg = max(reg, float((2.0 - haut[dans_plaque]).max()))
        vois = 0.0
        for v in self.voisines:
            d = np.linalg.norm(P - v, axis=1)
            vois = max(vois, float(R - d.min()))
        return sol, reg, max(0.0, vois)


# ------------------------------------------------------------------ machoires
MACH = None


def init(geo):
    global MACH, GEO
    import trimesh
    GEO = geo
    MACH = {}
    for f in os.listdir(STL):
        if f.endswith('.stl'):
            i, k = (int(v) for v in f[1:-4].split('_'))
            m = trimesh.load(os.path.join(STL, f))
            pts, _ = trimesh.sample.sample_surface_even(m, 2500, seed=1)
            MACH[(i, k)] = dict(m=m, q=trimesh.proximity.ProximityQuery(m), pts=np.vstack([pts, m.vertices]))


def rot(k, phi):
    """Rotation de la machoire k d'un angle d'ouverture phi (rad) autour de son axe (Z), en (X, Y)."""
    a = phi if k == 1 else -phi
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1.0]])


def sdf(i, k, phi, c):
    """Distance (mm) du CENTRE de la balle c a la machoire k ouverte de phi, et direction pour s'en eloigner.
    04/12 : distance NON signee. Le signe tire de la normale d'une seule face est faux pres des aretes (balle projetee a travers
    la machoire, ecarts de 130 mm) ; le centre de la balle reste toujours hors des machoires (pas de 1 mm a la descente, de
    0,015 rad a la fermeture, machoires de 2,4 mm au moins) : la distance non signee suffit."""
    ex = GEO['ex'][k - 1]
    Rm = rot(k, phi)
    p = Rm.T @ (c - np.array([ex, 0, 0])) + np.array([ex, 0, 0])
    M = MACH[(i, k)]
    cp, d, tri = M['q'].on_surface([p])
    v = p - cp[0]
    nv = float(np.linalg.norm(v))
    n = v / nv if nv > 1e-6 else M['m'].face_normals[tri[0]]
    return float(d[0]), Rm @ n


def points(i, k, phi):
    ex = GEO['ex'][k - 1]
    P = MACH[(i, k)]['pts'] - np.array([ex, 0, 0])
    return P @ rot(k, phi).T + np.array([ex, 0, 0])


def placer(i, phi, c, sc, avec_scene=True, iters=20, grav=0.4):
    """La balle se place (sans frottement) : hors des machoires, sur l'anneau, tiree vers le bas. Renvoie c et la penetration
    qui reste dans les machoires (> 0 : la balle est coincee, le servo cale). 04/12 : la pesanteur (0,4 mm par iteration)
    repoussee par l'anneau etait comptee comme un serrage (calage au 1er pas, 0 % partout) : seule compte la penetration
    finale dans les machoires, apres une derniere passe sans pesanteur."""
    for it in range(iters):
        if it < iters - 3:
            c = c + np.array([0.0, grav, 0.0])                    # pesanteur
        for k in (1, 2):
            d, n = sdf(i, k, phi, c)
            if d < R:
                c = c + n * (R - d)
        if avec_scene:
            c, _ = sc.pousser_anneau(c)
    pen = max(R - sdf(i, k, phi, c)[0] for k in (1, 2))
    return c, max(pen, 0.0)


def fermer(i, phi, c, sc, pas, avec_scene, col=None, grav=0.4):
    """Ferme la pince depuis phi jusqu'au calage (ou jusqu'a FERME). Renvoie phi, c, cale."""
    while phi > FERME + 1e-9:
        nphi = max(round(phi - pas, 4), FERME)
        c2, pen = placer(i, nphi, c, sc, avec_scene, iters=20 if avec_scene else 10, grav=grav)
        if col is not None:
            col.append(sc.collisions(np.vstack([points(i, 1, nphi), points(i, 2, nphi)])))
        if pen > 0.3:
            return phi, c, True
        phi, c = nphi, c2
    return phi, c, False


def essai(args):
    i, rel, ouv, dx, dz, h, ang = args
    sc = Scene(GEO, dx, dz, h, ang)
    c = np.array([sc.axe[0], sc.sol - Z_CENTRE_SOL, sc.axe[1]])
    tenue_prevue = sc.b0 - np.array([0.0, rel, 0.0])               # centre du berceau (releve de rel mm vers les axes)
    out = dict(i=i, ouv=ouv, dx=dx, dz=dz, h=h, ang=ang)
    # 1. descente verticale pince ouverte (depuis 30 mm plus haut) : se pose-t-elle sur la balle en chemin ?
    out['sur_balle'] = False
    for dh in np.arange(0.0, 30.0, 1.0):
        cc = c + np.array([0.0, dh, 0.0])                           # pince dh plus haut = balle dh plus bas dans son repere
        if min(sdf(i, 1, ouv, cc)[0], sdf(i, 2, ouv, cc)[0]) < R - 0.5:
            out['sur_balle'] = True
            break
    col = [sc.collisions(np.vstack([points(i, 1, ouv), points(i, 2, ouv)]))]
    # 2. fermeture sur la reglette
    phi, c, cale = fermer(i, ouv, c, sc, 0.015, True, col)
    sol, reg, vois = (max(v[j] for v in col) for j in range(3))
    dd = [sdf(i, k, phi, c)[0] for k in (1, 2)]
    out['coince'] = bool(cale and max(dd) > R + 0.5)               # une seule machoire touche : elle pousse balle et reglette
    out.update(cale=cale, angle=phi, sol=sol, reg=reg, vois=vois)
    # 3. levage : l'anneau ne retient plus la balle, le servo continue de serrer (plusieurs N contre 0,02 N de poids : la
    #    pesanteur ne fait que choisir l'equilibre le plus bas, d'ou 0,05 mm par iteration au lieu de 0,4)
    tenue, ecart = False, float('nan')
    if cale and not out['coince']:
        c0 = c.copy()
        for t in range(12):
            c, _ = placer(i, phi, c, sc, avec_scene=False, iters=10, grav=0.05)
            phi, c, bloque = fermer(i, phi, c, sc, 0.005, False, grav=0.05)
            if not bloque or np.linalg.norm(c - c0) > 15.0:
                break
        dd = [sdf(i, k, phi, c)[0] for k in (1, 2)]
        tenue = bool(bloque and max(dd) < R + 0.5 and np.linalg.norm(c - c0) <= 15.0)
        ecart = float(np.linalg.norm(c - tenue_prevue))
    out.update(tenue=tenue, ecart=ecart, angle_tenue=phi)
    out['ok'] = bool(tenue and ecart < 6.0 and sol < 0.3 and reg < 0.3 and vois < 0.3 and not out['sur_balle'])
    return out


def bas_machoires(i, phi, geo):
    """Hauteur (mm) du point le plus bas des machoires au-dessus du sol, pince exactement en place."""
    P = np.vstack([points(i, 1, phi), points(i, 2, phi)])
    return geo['balle'][1] + Z_CENTRE_SOL - float(P[:, 1].max())


def profils(noms, info, geo, fichier):
    """Vues de face (plan de fermeture) et de cote de chaque pince fermee et ouverte, avec balle, anneau, plaque et sol."""
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    b = geo['balle']; sol = b[1] + Z_CENTRE_SOL
    fig, axs = plt.subplots(2, len(noms), figsize=(4.2 * len(noms), 8.4), squeeze=False)
    for a, n in enumerate(noms):
        i = info[n]['i']
        for v, (cx, titre) in enumerate(((0, 'face (fermeture en travers)'), (2, 'cote (le long de la reglette)'))):
            ax = axs[v][a]
            for phi, coul, al in ((0.50, '#c9d6e8', 0.6), (0.25, '#8fb0d8', 0.7), (0.0, '#2a5590', 0.9)):
                if v == 1 and phi:
                    continue
                for k in (1, 2):
                    m = MACH[(i, k)]['m']
                    ex = geo['ex'][k - 1]
                    V = (m.vertices - np.array([ex, 0, 0])) @ rot(k, phi).T + np.array([ex, 0, 0])
                    tri = V[m.faces][:, :, [cx, 1]]
                    ax.add_collection(PolyCollection(tri, facecolor=coul, edgecolor='none', alpha=al))
            t = np.linspace(0, 2 * np.pi, 80)
            ax.fill(b[cx] + R * np.cos(t), b[1] + R * np.sin(t), color='#f0a030', alpha=0.85)
            if info[n]['releve']:   # balle tenue, remontee dans le berceau releve
                ax.plot(b[cx] + R * np.cos(t), b[1] - info[n]['releve'] + R * np.sin(t), color='#b06000', lw=1, ls='--')
            for s_ in (-1, 1):
                ax.add_patch(plt.Rectangle((b[cx] + s_ * 6.0 - (1.5 if s_ > 0 else 0), sol - 5.0), 1.5, 5.0, color='#555555'))
            ax.add_patch(plt.Rectangle((b[cx] - (15 if cx == 0 else 60), sol - 2.0), 30 if cx == 0 else 120, 2.0, color='#999999'))
            ax.axhline(sol, color='k', lw=1)
            ax.set_xlim(b[cx] - 40, b[cx] + 40); ax.set_ylim(sol + 3, b[1] - 65); ax.set_aspect('equal')
            ax.set_title('%s\n%s, bout a %.1f mm du sol (fermee)' % (n, titre, bas_machoires(i, 0.0, geo)) if v == 0 else titre, fontsize=8)
            ax.tick_params(labelsize=7)
    fig.suptitle('Pince a la hauteur prevue. Machoires fermees (bleu fonce), ouvertes 0,25 rad (actuel) et 0,50 rad (clair) ; balle '
                 '23 mm sur son anneau (orange ; pointilles : balle tenue, remontee dans un berceau releve), anneau 5 mm, plaque 2 mm, sol',
                 fontsize=9)
    fig.tight_layout(); fig.savefig(fichier, dpi=90)


if __name__ == '__main__':
    info, geo = construire()
    init(geo)
    noms = sorted(info, key=lambda n: info[n]['i'])
    print('Serie %s. Pinces : ' % SERIE + ' ; '.join('%s %.1f cm3 (les 2)' % (n, info[n]['volume']) for n in noms), flush=True)
    for n in noms:
        i = info[n]['i']
        P = np.vstack([points(i, 1, 0.0), points(i, 2, 0.0)])
        print('  %-36s bout des machoires (pince a la hauteur prevue) : %4.1f mm du sol fermees, %4.1f ouvertes 0,25, %4.1f ouvertes '
              '0,50 ; largeur fermees %4.1f mm (travers) x %4.1f (le long)' % (
                  n, bas_machoires(i, 0.0, geo), min(bas_machoires(i, p, geo) for p in np.arange(0.0, 0.26, 0.025)),
                  min(bas_machoires(i, p, geo) for p in np.arange(0.0, 0.51, 0.025)), np.ptp(P[:, 0]), np.ptp(P[:, 2])), flush=True)
    lignes = [(n, ouv) for n in noms for ouv in info[n]['ouvertures']]
    taches = [(info[n]['i'], info[n]['releve'], ouv, dx, dz, h, ang) for n, ouv in lignes for h in HAUTEURS
              for ang in ((0, 15) if h == 0 else (0,)) for dx in GRILLE_X for dz in GRILLE_Z]
    with Pool(5, initializer=init, initargs=(geo,)) as pool:
        res = pool.map(essai, taches, chunksize=4)
    print('\nReussite (balle tenue a < 6 mm du centre du berceau, rien touche, rien coince) selon l erreur de hauteur de la pince '
          '(h < 0 : trop BASSE, bras affaisse ; h > 0 : trop haute) ; ecarts en travers -10 a +10 mm et le long -10 a +10 mm :')
    for n, ouv in lignes:
        i = info[n]['i']
        R_ = [r for r in res if r['i'] == i and r['ouv'] == ouv]
        lig = ' '.join('h%+d:%3.0f%%' % (h, 100.0 * np.mean([r['ok'] for r in R_ if r['h'] == h and r['ang'] == 0])) for h in HAUTEURS)
        echec = lambda cle: 100.0 * np.mean([(r[cle] > 0.3) if not isinstance(r[cle], bool) else r[cle] for r in R_])
        r0 = [r for r in R_ if r['h'] == 0 and r['ang'] == 0]
        portee = lambda cle, autre: max([abs(r[cle]) for r in r0 if r[autre] == 0 and all(
            rr['ok'] for rr in r0 if rr[autre] == 0 and abs(rr[cle]) <= abs(r[cle]))] + [-1])
        px, pz = portee('dx', 'dz'), portee('dz', 'dx')
        print('  %-36s ouverture %.2f | %s | moyenne %3.0f %% | a h 0 : %s en travers, %s le long, reglette tournee de 15 deg %3.0f %% '
              '| touche reglette %3.0f %%, sol %3.0f %%, se pose sur la balle %3.0f %%, coince la balle %3.0f %% | ecart moyen tenue %.1f mm' % (
                  n, ouv, lig, 100.0 * np.mean([r['ok'] for r in R_ if r['ang'] == 0]),
                  ('+-%d mm' % px) if px >= 0 else 'rien', ('+-%d mm' % pz) if pz >= 0 else 'rien',
                  100.0 * np.mean([r['ok'] for r in R_ if r['ang'] == 15]), echec('reg'), echec('sol'), echec('sur_balle'),
                  echec('coince'), float(np.nanmean([r['ecart'] for r in R_ if r['tenue']] or [np.nan]))), flush=True)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(len(lignes), len(HAUTEURS), figsize=(2.1 * len(HAUTEURS), 1.9 * len(lignes)), squeeze=False)
    for a, (n, ouv) in enumerate(lignes):
        i = info[n]['i']
        for b, h in enumerate(HAUTEURS):
            ax = axs[a][b]
            for r in res:
                if r['i'] == i and r['ouv'] == ouv and r['h'] == h and r['ang'] == 0:
                    if r['ok']:
                        coul = 'tab:green'
                    elif r['reg'] > 0.3 or r['sol'] > 0.3:
                        coul = 'tab:red'
                    elif r['sur_balle'] or r['coince']:
                        coul = 'tab:purple'
                    else:
                        coul = 'tab:orange'
                    ax.add_patch(plt.Rectangle((r['dx'] - 1.4, r['dz'] - 2.3), 2.8, 4.6, color=coul))
            ax.set_xlim(-12, 12); ax.set_ylim(-12.5, 12.5); ax.set_aspect('equal'); ax.tick_params(labelsize=6)
            if a == 0:
                ax.set_title('pince %s de %d mm' % ('trop basse' if h < 0 else 'trop haute', abs(h)) if h else 'hauteur prevue', fontsize=8)
            if b == 0:
                ax.set_ylabel('%s\nouverture %.2f rad\nle long (mm)' % (n, ouv), fontsize=6.5)
            if a == len(lignes) - 1:
                ax.set_xlabel('en travers (mm)', fontsize=7)
    fig.suptitle('Prise simulee (serie %s) : vert = balle prise ; rouge = touche la reglette ou le sol ; violet = se pose sur la balle '
                 'ou la coince contre son anneau (la pousse) ; orange = ratee' % SERIE, fontsize=9)
    fig.tight_layout(); fig.savefig(os.path.join(ICI, 'sim_prise_%s.png' % SERIE), dpi=90)
    profils(noms, info, geo, os.path.join(ICI, 'sim_prise_%s_profils.png' % SERIE))
    print('Cartes : sim_prise_%s.png, sim_prise_%s_profils.png' % (SERIE, SERIE))
