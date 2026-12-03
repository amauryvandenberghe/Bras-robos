"""Proposition 03/12 : machoires "ENTONNOIR" (memes axes, meme engrenage, meme point de prise OUTIL).
Chaque machoire porte un cone creux a 45 degres face a la balle : en se fermant, les 2 cones poussent la balle vers leur axe
commun -> la balle se centre toute seule dans les 2 directions perpendiculaires a la fermeture, et la grande ouverture
la capture dans la direction de fermeture. Seules les 2 machoires changent (corps, flasque, servo : inchanges).
Usage (WSL) : ~/venv_cao/bin/python pince_entonnoir.py"""
import os
import sys
import numpy as np
import cadquery as cq
import trimesh

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/mon_bras_robot/bras_50cm'))
import cao_bras as cb
from cao_bras import boite, cylindre, unir, oter, engrenage, _dans, _plan_vers

OUT = os.path.expanduser('~/pince_entonnoir')
os.makedirs(OUT, exist_ok=True)
R = cb.R_BERCEAU                       # 11,5
BE, BN, BS = cb.BALLE_E, cb.BALLE_N, cb.BALLE_S
A = cb.DEMI_ENTRAXE
DEMI_ANGLE = 40.0                      # cone a 40 degres (demi-angle)
D_APEX = R / np.sin(np.radians(DEMI_ANGLE))   # 16,3 mm du centre de la balle
L_S = 16.0                             # demi-largeur le long des axes (32 mm : 12 avant)
N_BAS, N_HAUT = 17.0, 13.0              # vers les axes / vers le bout (13 : 1,5 mm sous le bas de la balle ; 8,5 avant)
JEU_CENTRE = 1.0                       # les 2 faces s'arretent a 1 mm du plan median quand la balle est tenue


def machoire_plan(k):
    sg = -1 if k == 1 else 1
    ex = sg * A
    zs = (-cb.MACH_S[1], -cb.MACH_S[0])
    roue = engrenage(ex, 0.0, 0.0 if k == 1 else 6.0, *zs)
    face = BE + sg * JEU_CENTRE
    dos = BE + sg * (D_APEX - 2.0)     # le sommet du cone deborde un peu : petit trou d'air au dos
    e0, e1 = sorted((face, dos))
    bloc = boite(e0, e1, BN - N_BAS, BN + N_HAUT, -(BS + L_S), -(BS - L_S))
    # bras : de l'engrenage au bloc, epaisseur des anciennes machoires + nervure
    e_b0, e_b1 = sorted((ex + sg * -4.5, ex + sg * 4.5))
    pied = [(e_b0, 6), (e_b1, 6)]
    tete = sorted((e0, e1))
    bras_ = cq.Workplane('XY').workplane(offset=zs[0]).polyline(
        pied + [(tete[1], BN - N_BAS + 1), (tete[0], BN - N_BAS + 1)]).close().extrude(zs[1] - zs[0]).val()
    s = unir(roue, bras_, bloc)
    # cone creux : sommet a D_APEX du centre (cote machoire), ouvert vers l'autre machoire
    apex = cq.Vector(BE + sg * D_APEX, BN, -BS)
    h = D_APEX + 3.0
    cone = cq.Solid.makeCone(0.0, h * np.tan(np.radians(DEMI_ANGLE)), h, pnt=apex, dir=cq.Vector(-sg, 0, 0))
    trous = [cylindre(cb.TROU_MACH_R, (ex, 0, zs[0] - 1), (ex, 0, zs[1] + 1))]
    trous += [cylindre(2.8, (ex + 9 * np.cos(np.radians(a)), 9 * np.sin(np.radians(a)), zs[0] - 1),
                       (ex + 9 * np.cos(np.radians(a)), 9 * np.sin(np.radians(a)), zs[1] + 1)) for a in (210, 270, 330)]
    return oter(s, cone, *trous)


def tourner(forme, k, deg):
    """Ouvre la machoire k de deg degres autour de son axe (repere plan)."""
    sg = -1 if k == 1 else 1
    return forme.rotate(cq.Vector(sg * A, 0, 0), cq.Vector(sg * A, 0, 1), -sg * deg)


def mesh(forme):
    v, f = forme.tessellate(0.1)
    return trimesh.Trimesh([(p.x, p.y, p.z) for p in v], f)


if __name__ == '__main__':
    P0 = _plan_vers(0)
    corps = cb.corps_pince()
    flasque = cb.flasque_pince()
    res = {}
    for k, nom in ((1, 'machoire_a'), (2, 'machoire_b')):
        m = machoire_plan(k)
        cq.exporters.export(cq.Workplane().add(_dans(_plan_vers(k), m)), os.path.join(OUT, nom + '_entonnoir.stl'))
        cq.exporters.export(cq.Workplane().add(_dans(_plan_vers(k), m)), os.path.join(OUT, nom + '_entonnoir.step'))
        for deg in (0, 15, 25, 35):
            mm = _dans(P0, tourner(m, k, deg))
            res[(nom, deg)] = (mm.intersect(corps).Volume(), mm.intersect(flasque).Volume())
        print(nom, 'volume %.1f cm3 (ancienne %.1f)' % (m.Volume() / 1000, cb._machoire_plan(k).Volume() / 1000))
    for k_, v in res.items():
        print('collision', k_, 'corps %.2f mm3, flasque %.2f mm3' % v)
    # capture : ecart entre les 2 faces selon l'ouverture (chaque machoire ouverte de deg)
    for deg in (15, 25, 35):
        f1 = tourner(machoire_plan(1), 1, deg); f2 = tourner(machoire_plan(2), 2, deg)
        d = f1.distance(f2) if hasattr(f1, 'distance') else None
        bb1, bb2 = f1.BoundingBox(), f2.BoundingBox()
        print('ouverture %d deg : faces a e = %.1f / %.1f (balle %.1f +- %.1f)' % (deg, bb1.xmax, bb2.xmin, BE, R))
    # images
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    balle = mesh(cq.Solid.makeSphere(R, cq.Vector(BE, BN, -BS), angleDegrees1=-90, angleDegrees2=90))
    fig = plt.figure(figsize=(18, 11))
    vieux = [cb._machoire_plan(1), cb._machoire_plan(2)]
    neuf = [machoire_plan(1), machoire_plan(2)]
    ouv = [tourner(neuf[0], 1, 30), tourner(neuf[1], 2, 30)]
    cas = [('ANCIENNE pince - fermee', vieux), ('NOUVELLE "entonnoir" - fermee sur la balle', neuf),
           ('NOUVELLE - ouverte (30 deg par machoire)', ouv)]
    for i, (titre, ms) in enumerate(cas):
        ax = fig.add_subplot(2, 3, i + 1, projection='3d')
        for mm_, c in ((mesh(ms[0]), '#e07b39'), (mesh(ms[1]), '#3b82c4'), (balle, '#f5d142')):
            t = mm_.triangles
            n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]); n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
            lum = 0.45 + 0.55 * np.abs(n @ np.array([0.3, -0.5, 0.8]))
            base = np.array(matplotlib.colors.to_rgb(c))
            ax.add_collection3d(Poly3DCollection(t, facecolors=np.clip(lum[:, None] * base, 0, 1), edgecolor='none'))
        ax.set_xlim(-40, 40); ax.set_ylim(-5, 75); ax.set_zlim(-46, 34)
        ax.view_init(30, -65)
        ax.set_title(titre); ax.set_xlabel('fermeture (mm)'); ax.set_ylabel('vers la balle (mm)'); ax.set_zlabel('le long des axes')
    # coupes dans le plan de la balle (perpendiculaire aux axes) et dans le plan median (le long des axes)
    def coupe(ax, ms, origine, normale, ix, iy, titre, decal):
        for m_, c in zip(ms, ('#e07b39', '#3b82c4')):
            sec = mesh(m_).section(plane_origin=origine, plane_normal=normale)
            if sec is None:
                continue
            for e in sec.discrete:
                ax.fill(e[:, ix], e[:, iy], color=c, alpha=0.85)
        for d, st in decal:
            cx, cy = (BE, BN, -BS)[ix] + d[0], (BE, BN, -BS)[iy] + d[1]
            ax.add_patch(plt.Circle((cx, cy), R, fill=False, ls=st, lw=2, color='#c9a400'))
        ax.set_aspect('equal'); ax.grid(alpha=0.3); ax.set_title(titre)
    ax = fig.add_subplot(2, 3, 4)
    coupe(ax, ouv, (0, 0, -BS), (0, 0, 1), 0, 1, 'COUPE ouverte 30 deg : balle decalee de -10 / 0 / +10 mm - (les machoires la ramenent au centre)',
          [((0, 0), '-'), ((-10, 0), '--'), ((10, 0), '--')])
    ax.set_xlim(-45, 40); ax.set_ylim(0, 75); ax.set_xlabel('fermeture (mm)'); ax.set_ylabel('vers la balle (mm)')
    ax = fig.add_subplot(2, 3, 5)
    coupe(ax, neuf, (0, 0, -BS), (0, 0, 1), 0, 1, 'COUPE fermee : cones a 40 deg (balle tenue au centre)', [((0, 0), '-')])
    ax.set_xlim(-45, 40); ax.set_ylim(0, 75); ax.set_xlabel('fermeture (mm)'); ax.set_ylabel('vers la balle (mm)')
    ax = fig.add_subplot(2, 3, 6)
    coupe(ax, neuf, (BE - 6, 0, 0), (1, 0, 0), 2, 1, 'COUPE dans une machoire (vue depuis la balle) : entonnoir, balle decalee de +-8 mm le long des axes',
          [((0, 0), '-'), ((8, 0), '--'), ((-8, 0), '--')])
    ax.set_xlabel('le long des axes (mm)'); ax.set_ylabel('vers la balle (mm)')
    plt.tight_layout()
    plt.savefig(os.path.join(OUT, 'pince_entonnoir.png'), dpi=85)
    print('ok', OUT)
