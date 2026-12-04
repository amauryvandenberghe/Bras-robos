"""Vues de dessus / de cote du kart (projection des STL), PNG."""
import sys, os, json, numpy as np, trimesh
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
src, sortie = sys.argv[1], sys.argv[2]
P = json.load(open(os.path.join(src, 'chassis_kart.json')))
XE, ZM, YS = P['XE'], P['ZM'], P['YS']
COUL = [('platine kart', '#c8a165'), ('tour du bras', '#bbbbbb'), (P['NOM_BAT'], '#e45756'), (P['NOM_MOT'], '#b279a2'), (P['NOM_NEZ'], '#54a24b'),
        ('roulette a bille (encombrement)', '#222222'), ('support ESP32', '#f58518'), ('entretoises L298N', '#999999')]
fig, ax = plt.subplots(1, 2, figsize=(16, 7), gridspec_kw=dict(width_ratios=[1.3, 1]))
for k, (vue, a, b) in enumerate((('dessus', 0, 2), ('cote', 0, 1))):
    ordre = COUL if vue == 'dessus' else COUL
    for nom, c in (reversed(ordre) if vue == 'dessus' else ordre):
        if vue == 'dessus' and nom == 'tour du bras':
            continue
        m = trimesh.load(os.path.join(src, nom + '.stl'))
        tri = m.vertices[m.faces]
        pol = np.stack([tri[:, :, a] - XE, (tri[:, :, b] - (ZM if b == 2 else YS))], axis=-1)
        ax[k].add_collection(PolyCollection(pol, facecolors=c, edgecolors='none', alpha=0.9 if vue == 'dessus' else 0.6))
        ax[k].plot([], [], color=c, lw=8, label=nom)
    if vue == 'dessus':
        for x, w, t in P['cartes']:
            ax[k].plot(x - XE, w, 'k+', ms=10)
        for q in P['appui']:
            ax[k].plot(q[0] - XE, q[1] - ZM, 'mo', ms=9)
        for s in (-1, 1):
            ax[k].add_patch(plt.Rectangle((-30, s * P['W_ROUE'] - 6.75), 60, 13.5, color='k', alpha=0.25))
    ax[k].autoscale(); ax[k].set_aspect('equal'); ax[k].grid(alpha=0.3)
    ax[k].set_title('vue de %s (mm depuis l\'essieu)%s' % (vue, ' : tour du bras cachee ; + = capteurs, o = appuis' if vue == 'dessus' else ''))
ax[0].legend(loc='lower left', fontsize=8)
plt.tight_layout(); plt.savefig(sortie, dpi=110)
print(sortie)
