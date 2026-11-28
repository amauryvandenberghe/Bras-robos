"""STL du kart orientes pour l'impression (z vers le haut, pose sur le plateau, centres)."""
import sys, os, numpy as np, trimesh
src, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
# repere de l'assemblage : y vers le haut -> rotation de +90 deg autour de x (y -> z) ; 'retourne' = encore 180 deg autour de x
PIECES = [('platine kart', True, 'kart - platine (retournee, dessus sur le plateau).stl'),
          ('entretoises L298N', False, 'kart - 4 entretoises L298N (3 mm).stl'),
          ('tour du bras', True, 'kart - tour du bras (plateau sur le plateau).stl'),
          ('nez 5 capteurs et roulette', True, 'kart - nez 5 capteurs et roulette (a l envers, supports).stl'),
          ('berceau batteries kart', False, 'kart - berceau batteries.stl'),
          ('support ESP32', False, 'kart - support ESP32.stl')]
R = trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0])
F = trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0])
for nom, retourne, sortie in PIECES:
    m = trimesh.load(os.path.join(src, nom + '.stl'))
    m.apply_transform(R)
    if retourne:
        m.apply_transform(F)
    b = m.bounds
    m.apply_translation([-(b[0][0] + b[1][0]) / 2, -(b[0][1] + b[1][1]) / 2, -b[0][2]])
    m.export(os.path.join(out, sortie))
    e = m.extents
    print('%-75s %5.1f x %5.1f x %5.1f mm  etanche %s  %5.1f cm3' % (sortie, e[0], e[1], e[2], m.is_watertight, m.volume / 1000))
