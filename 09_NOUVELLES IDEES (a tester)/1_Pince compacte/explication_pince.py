"""Image d'explication de la pince compacte (06/12/2026) : vue de face annotee + vue 3D, la pince seule (sans l'ancienne).
WSL : ~/venv_cao/bin/python explication_pince.py   -> pince_compacte_explication.png
Lit pieces/*.stl (ecrits par pince_compacte.py) et reconstruit le servo, le palonnier et la visserie."""
import os
import sys

import numpy as np

ICI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ICI)
import pince_compacte as PC      # noqa: E402  (importe aussi cao_bras)
import cadquery as cq            # noqa: E402
import trimesh                   # noqa: E402
import matplotlib                # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.collections import PolyCollection            # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection      # noqa: E402

C = PC.C
Pi = np.linalg.inv(C._plan_vers(0))          # repere "bras quatre" -> repere plan (e, n, Z)


def stl(nom):
    m = trimesh.load(os.path.join(ICI, 'pieces', nom + '.stl'))
    V = m.vertices @ Pi[:3, :3].T + Pi[:3, 3]
    return V[m.faces]


def cqtri(s):
    v, t = s.tessellate(0.15, 0.3)
    V = np.array([(p.x, p.y, p.z) for p in v])
    return V[np.array(t)]


def ouvrir(T, k, phi):
    """Machoire k ouverte de phi rad (1 : +phi autour de son pivot, 2 : -phi), comme pince_compacte.tourner."""
    ex, a = (PC.E1, phi) if k == 1 else (PC.E2, -phi)
    c, s = np.cos(a), np.sin(a)
    x, y = T[..., 0] - ex, T[..., 1] - PC.NP
    R = T.copy()
    R[..., 0], R[..., 1] = ex + c * x - s * y, PC.NP + s * x + c * y
    return R


corps, m1, m2 = stl('pince_compacte_corps'), stl('pince_compacte_machoire_servo'), stl('pince_compacte_machoire_libre')
servo = cqtri(C._dans(PC.P_servo(), C.modele_servo('mg90s')))
pal = cqtri(C._dans(PC.P_palonnier(), cq.Compound.makeCompound(
    [s for s in cq.importers.importStep(os.path.join(C.DOSSIER_SERVOS, 'broche.step')).val().Solids() if s.Volume() > 0.5])))
vis = np.concatenate([cqtri(s) for s in PC.visserie_plan().values()])
b = trimesh.creation.icosphere(subdivisions=3, radius=11.5)
b.apply_translation((PC.BE, PC.HN, PC.BZ))
balle = b.vertices[b.faces]

COUL = {'corps': (0.29, 0.50, 0.71), 'servo': (0.61, 0.50, 0.78), 'pal': (0.85, 0.85, 0.85), 'vis': (0.35, 0.35, 0.35),
        'm1': (0.94, 0.54, 0.14), 'm2': (0.23, 0.63, 0.29), 'balle': (1.0, 0.78, 0.25)}
pieces = [('corps', corps), ('servo', servo), ('pal', pal), ('vis', vis), ('m1', m1), ('m2', m2)]


def ombre(T, rgb, L):
    n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    k = 0.45 + 0.55 * np.abs(n @ L)
    return np.clip(np.outer(k, rgb), 0, 1)


fig = plt.figure(figsize=(17, 9.5))
# ------------------------------------------------------------ vue de face (vue depuis +Z : les roues dentees devant)
ax = fig.add_subplot(1, 2, 1)
L2 = np.array((0.0, 0.0, 1.0))


def dessiner(liste, alpha=1.0):
    T = np.concatenate([t for _, t in liste])
    cols = np.concatenate([ombre(t, COUL[k], L2) for k, t in liste])
    o = np.argsort(T[:, :, 2].mean(1))           # du plus bas (Z) au plus haut : le plus haut recouvre
    ax.add_collection(PolyCollection(T[o][:, :, :2], facecolors=cols[o], edgecolors='none', alpha=alpha))


dessiner([('m1', ouvrir(m1, 1, 0.75)), ('m2', ouvrir(m2, 2, 0.75))], alpha=0.22)
dessiner(pieces)
ax.add_patch(plt.Circle((PC.BE, PC.HN), 11.5, color=COUL['balle'], alpha=0.85, zorder=5))
for ex in (PC.E1, PC.E2):
    ax.add_patch(plt.Circle((ex, PC.NP), 10.0, fill=False, ls='--', lw=0.8, color='k', zorder=6))
ax.plot([-2, 24], [-53, -53], 'k-.', lw=1)
kw = dict(fontsize=10, arrowprops=dict(arrowstyle='->', lw=1), zorder=7)
ax.annotate("Plaque du poignet : la MEME qu'avant\n(memes vis, rien a changer au bras)", (9.7, -60), (68, -72), **kw)
ax.annotate("axe du poignet", (20, -53), (68, -50), **kw)
ax.annotate("Poutre : garde la meme distance\npoignet -> balle (~10 cm) :\nle reseau reste valable", (9, -22), (68, -28), **kw)
ax.annotate("Servo MG90S\n(celui de l'ancienne pince)\nvisse sous le corps", (-14, -1), (-32, -42), **kw)
ax.annotate("Machoire 1 : vissee sur le\npalonnier du servo (il la tourne)", (-13, 24), (-32, 2), **kw)
ax.annotate("Machoire 2 : tourne libre\nsur une vis M3", (PC.E2 + 2, PC.NP + 2), (68, 6), **kw)
ax.annotate("2 roues de 20 dents (pointilles) :\nla machoire 2 suit la 1 en miroir", (PC.BE, PC.NP), (68, 22), **kw)
ax.annotate("Balle 23 mm, tenue par les\nmemes coquilles qu'avant", (PC.BE + 6, PC.HN + 6), (68, 50), **kw)
ax.text(-32, 58, "En clair : machoires ouvertes\n(0,75 rad) pour attraper la balle", fontsize=9, color='0.35')
ax.set_xlim(70, -90)          # vue depuis +Z
ax.set_ylim(66, -80)          # la balle en bas
ax.set_aspect('equal')
ax.axis('off')
ax.set_title('Vue de face : le principe', fontsize=13)
# ------------------------------------------------------------ vue 3D (X = e, Y = Z, Z = -n : la balle en bas)
ax3 = fig.add_subplot(1, 2, 2, projection='3d')
M = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)
L3 = np.array((0.35, -0.55, 0.75)); L3 /= np.linalg.norm(L3)
tout = pieces + [('balle', balle)]
T3 = np.concatenate([t @ M.T for _, t in tout])
cols3 = np.concatenate([ombre(t @ M.T, COUL[k], L3) for k, t in tout])
ax3.add_collection3d(Poly3DCollection(T3, facecolors=cols3, edgecolors='none'))
lo, hi = T3.reshape(-1, 3).min(0), T3.reshape(-1, 3).max(0)
ax3.set_xlim(lo[0], hi[0]); ax3.set_ylim(lo[1], hi[1]); ax3.set_zlim(lo[2], hi[2])
ax3.set_box_aspect(hi - lo)
ax3.view_init(elev=22, azim=-60)
ax3.axis('off')
ax3.set_title('Vue 3D : pince fermee sur la balle', fontsize=13)
fig.suptitle("PINCE COMPACTE (proposition, a tester) : 3 pieces imprimees (corps bleu, machoires orange et verte) + le servo de "
             "l'ancienne pince + quelques vis.\n34,5 g au lieu de 54 g, 43 mm de large au lieu de 62. Le servo tourne la machoire 1 ; "
             "sa roue dentee tourne la machoire 2 en sens inverse : les 2 se ferment ensemble et centrent la balle.", fontsize=11.5)
fig.tight_layout(rect=(0, 0, 1, 0.93))
fig.savefig(os.path.join(ICI, 'pince_compacte_explication.png'), dpi=80)
print('ecrit pince_compacte_explication.png', len(T3), 'triangles')
