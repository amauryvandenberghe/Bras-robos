"""29/11/2026 : equilibre du kart dans les SEULES positions de la mission (stabilite_kart.py balaie tout le domaine du bras,
y compris des positions que la mission n'utilise jamais, bras tendu a l'horizontale).
Mission (bras_robot.ino) : balle au sol a 21-29 cm de l'axe du bras, a moins de 50 deg de l'axe du robot ; panier a 22-28 cm,
a moins de 70 deg, lacher a 18 cm du sol. Bout de la pince ~ milieu des liens 'vis * 4' (approximation).
Usage : ~/venv_cao/bin/python stabilite_kart_mission.py <dossier chassis_kart.json> <urdf>
"""
import os
import sys
import numpy as np
ICI = os.path.dirname(os.path.abspath(__file__))
src = open(os.path.join(ICI, 'stabilite_kart.py'), encoding='utf8').read()
src = src[:src.index('# domaine du bras')]
import io, contextlib
with contextlib.redirect_stdout(io.StringIO()):
    exec(compile(src, 'stabilite_kart.py', 'exec'))


def bras_pince(q):
    """(masse g, centre de gravite, bout de la pince) dans le repere de l'assemblage, lacet nul."""
    pose = {'world': np.eye(4)}; reste = list(ART)
    while reste:
        for a in list(reste):
            if a['parent'] in pose:
                t = 0.0
                if a['type'] == 'revolute':
                    t = q.get(a['nom'], 0.0) if a['mimic'] is None else q.get(a['mimic'][0], 0.0) * a['mimic'][1] + a['mimic'][2]
                pose[a['enfant']] = pose[a['parent']] @ T(rpy(*a['rpy']), a['xyz']) @ T(axang(a['axe'], t), np.zeros(3))
                reste.remove(a)
    Mb, S = 0.0, np.zeros(3)
    for n, (m, c) in LIENS.items():
        if n in pose:
            Mb += m; S += m * (pose[n] @ np.r_[c, 1])[:3]
    c = S / Mb * 1000.0
    pts = [pose[n][:3, 3] * 1000.0 for n in pose if n.startswith('vis') and n.endswith('4')]
    p = np.mean(pts, axis=0)
    return Mb * 1000.0, np.array([XA + c[0], YS + c[2], ZM - c[1]]), np.array([XA + p[0], YS + p[2], ZM - p[1]])


PIRE = {}
res = {'balle au sol': [0, 0, 1e9], 'panier (18 cm)': [0, 0, 1e9]}
for q2 in np.linspace(-0.95, 2.19, 41):
    for q3 in np.linspace(-0.05, 3.09, 41):
        for q4 in np.linspace(-1.2, 1.94, 13):
            mb, cb0, pb = bras_pince({'joint_base_bras_2': q2, 'joint_base_bras_3': q3, 'joint_base_bras_4': q4})
            r = np.hypot(pb[0] - XA, pb[2] - ZM); h = pb[1] - YS
            if 210 <= r <= float(os.environ.get('R_MAX', 290)) and h < 40:
                cas, lac = 'balle au sol', float(os.environ.get('LAC_MAX', 50))
            elif 220 <= r <= 280 and 150 <= h <= 210:
                cas, lac = 'panier (18 cm)', 70
            else:
                continue
            d = cb0 - np.array([XA, 0, ZM]); dp = pb - np.array([XA, 0, ZM])
            ang0 = np.degrees(np.arctan2(dp[2], dp[0]))          # direction de la pince a lacet nul
            for q1 in np.radians(np.arange(-90, 91, 5)):
                ca, sa = np.cos(q1), np.sin(q1)
                if abs(np.degrees(np.arctan2(dp[0] * sa + dp[2] * ca, dp[0] * ca - dp[2] * sa))) > lac:
                    continue
                cbx, cbz = XA + d[0] * ca - d[2] * sa, ZM + d[0] * sa + d[2] * ca
                cx = (m_robot * c_robot[0] + mb * cbx) / M; cz = (m_robot * c_robot[2] + mb * cbz) / M
                mg = marge((cx, cz), APPUI)
                res[cas][0] += 1; res[cas][1] += mg < 0
                if mg < res[cas][2]:
                    res[cas][2] = mg; PIRE[cas] = (round(np.degrees(q1)), round(q2, 2), round(q3, 2), round(q4, 2), round(r), round(h), round(cx - XE, 1), round(cz - ZM, 1))
for cas, (n, nb, pire) in res.items():
    print('%-16s : %5d positions, %4d basculent (%.1f %%), pire marge %.1f mm' % (cas, n, nb, 100.0 * nb / max(n, 1), pire))
    print('   pire : lacet, q2, q3, q4, rayon, hauteur de la pince, centre de gravite (x essieu, z) =', PIRE.get(cas))
