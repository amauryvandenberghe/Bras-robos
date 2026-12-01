"""STL du kart orientes pour l'impression (z vers le haut, pose sur le plateau, centres). 29/11 : version 3 (supports en M, nez en V).
Usage : ~/venv_cao/bin/python kart_impression.py <dossier de chassis_kart.py> <dossier de sortie>"""
import sys, os, json, numpy as np, trimesh
src, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
P = json.load(open(os.path.join(src, 'chassis_kart.json')))
# repere de l'assemblage : y vers le haut -> rotation de +90 deg autour de x (y -> z) ; 'retourne' = encore 180 deg autour de x ;
# 'debout' = le M pose sur sa face avant (profil du M sur le plateau, sans support)
# 01/12 : la platine est en BOIS (decoupe laser, fichier DXF) : plus imprimee ; supports moteurs imprimes a part
PIECES = [(P['NOM_MOT'], 'retourne', 'kart - 2 supports moteurs (semelle sur le plateau).stl'),
          ('entretoises L298N', '', 'kart - 4 entretoises L298N (2,5 mm).stl'),
          ('tour du bras', 'retourne', 'kart - tour du bras (plateau sur le plateau).stl'),
          (P['NOM_NEZ'], 'retourne', 'kart - nez 5 capteurs en V et roulette (a l envers, supports).stl'),
          (P['NOM_BAT'], 'debout', 'kart - 2 supports de batteries en M (debout, sans support).stl'),
          ('support ESP32', '', 'kart - support ESP32.stl')]
R = trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0])
F = trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0])
D = trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0])
for nom, pose, sortie in PIECES:
    m = trimesh.load(os.path.join(src, nom + '.stl'))
    if pose == 'debout':                       # les 2 M, chacun pose sur sa face, l'un a cote de l'autre
        morceaux = []
        for i, c in enumerate(m.split(only_watertight=False)):
            c.apply_transform(D)
            bb = c.bounds
            c.apply_translation([-(bb[0][0] + bb[1][0]) / 2, -bb[0][1] + i * (bb[1][1] - bb[0][1] + 8.0), -bb[0][2]])
            morceaux.append(c)
        m = trimesh.util.concatenate(morceaux)
    else:
        m.apply_transform(R)
    if pose == 'retourne':
        m.apply_transform(F)
    b = m.bounds
    m.apply_translation([-(b[0][0] + b[1][0]) / 2, -(b[0][1] + b[1][1]) / 2, -b[0][2]])
    m.export(os.path.join(out, sortie))
    e = m.extents
    print('%-75s %5.1f x %5.1f x %5.1f mm  etanche %s  %5.1f cm3' % (sortie, e[0], e[1], e[2], m.is_watertight, m.volume / 1000))
