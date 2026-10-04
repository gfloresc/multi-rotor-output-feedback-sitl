#!/usr/bin/env python3
"""Vehicle variants of the model-error test (the controllers keep their nominal parameters): copies of x500_blf_base /
x500_blf_tw35 with a different base_link inertial; geometry, rotors (thrust, drag, dynamics) and sensors unchanged.

  m080, m130   total mass x0.8 / x1.3: a load at the centre of mass (base_link mass +- dm, base_link inertia
               unchanged: a point mass at the CoM adds no inertia about it)
  j080, j120   total inertia about the CoM x0.8 / x1.2 (composite of base_link and the 4 rotors, parallel-axis terms
               included): base_link inertia set so that the composite scales by the factor, rotors unchanged
  m130j120     both

Output: PX4-Autopilot/Tools/simulation/gz/models/x500_blf_base_<tag>/ and x500_blf_tw35_<tag>/ (fly with
BLF_SIM_MODEL=gz_x500_blf_tw35_<tag>, scripts/sitl_multi.sh), and results/model_error/variants.json (mass, inertia,
thrust-to-weight of every variant).

usage: make_model_variants.py
"""
import json
import os
import re
import xml.etree.ElementTree as ET

import numpy as np

from paths import PX4, ROOT

MODELS = os.path.join(PX4, 'Tools', 'simulation', 'gz', 'models')
VARIANTS = {'m080': (0.8, 1.0), 'm130': (1.3, 1.0), 'j080': (1.0, 0.8), 'j120': (1.0, 1.2), 'm130j120': (1.3, 1.2)}
F_MAX_ROTOR = 17.713     # N, max thrust of one rotor of x500_blf_tw35 (model.sdf comment)
G = 9.80665


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def link_inertial(link):
    """mass, CoM position in the model frame, inertia about the CoM in the model frame"""
    pose = np.array([float(v) for v in (link.findtext('pose') or '0 0 0 0 0 0').split()])
    ine = link.find('inertial')
    ipose = np.array([float(v) for v in (ine.findtext('pose') or '0 0 0 0 0 0').split()])
    m = float(ine.findtext('mass'))
    I = ine.find('inertia')
    g = lambda k: float(I.findtext(k) or 0.0)
    Il = np.array([[g('ixx'), g('ixy'), g('ixz')], [g('ixy'), g('iyy'), g('iyz')], [g('ixz'), g('iyz'), g('izz')]])
    R = rpy_matrix(*pose[3:]) @ rpy_matrix(*ipose[3:])
    c = pose[:3] + rpy_matrix(*pose[3:]) @ ipose[:3]
    return m, c, R @ Il @ R.T


def composite(links):
    M = sum(m for m, _, _ in links)
    c = sum(m * p for m, p, _ in links) / M
    I = np.zeros((3, 3))
    for m, p, Ic in links:
        d = p - c
        I += Ic + m * (d @ d * np.eye(3) - np.outer(d, d))
    return M, c, I


def main():
    base_src = open(os.path.join(MODELS, 'x500_blf_base', 'model.sdf')).read()
    tw_src = open(os.path.join(MODELS, 'x500_blf_tw35', 'model.sdf')).read()
    root = ET.fromstring(base_src)
    model = root.find('model')
    links = {l.get('name'): link_inertial(l) for l in model.findall('link') if l.find('inertial') is not None}
    M0, c0, I0 = composite(list(links.values()))
    mb, cb, Ib = links['base_link']
    rotors = [v for k, v in links.items() if k != 'base_link']
    Mr, cr, Ir = composite(rotors) if rotors else (0.0, np.zeros(3), np.zeros((3, 3)))
    out = {'nominal': dict(mass=M0, inertia=np.diag(I0).tolist(), base_link_mass=mb, base_link_inertia=np.diag(Ib).tolist(),
                           thrust_to_weight=4 * F_MAX_ROTOR / (M0 * G), model='gz_x500_blf_tw35')}
    for tag, (km, kj) in VARIANTS.items():
        mb_new = mb + (km - 1.0) * M0                                   # load at the CoM
        # composite inertia of the nominal mass distribution scaled by kj; the rotors (and the load at the CoM, no
        # inertia about it) unchanged: base_link inertia = kj * I0 - (I0 - Ib) (Ib is about base_link's CoM, which is
        # within 2 mm of the composite CoM: the base_link parallel-axis term is < 1e-5 kg m^2 and kept as in I0)
        Ib_new = kj * I0 - (I0 - Ib)
        assert np.all(np.diag(Ib_new) > 0)
        src = base_src.replace("<model name='x500_blf_base'>", f"<model name='x500_blf_base_{tag}'>", 1)
        blk = re.search(r'(<link name="base_link">\s*<inertial>)(.*?)(</inertial>)', src, re.S)
        new_in = (f'\n        <!-- model-error variant {tag}: mass x{km}, inertia x{kj} (scripts/make_model_variants.py) -->'
                  f'\n        <mass>{mb_new:.6f}</mass>\n        <inertia>\n'
                  f'          <ixx>{Ib_new[0, 0]:.8f}</ixx>\n          <ixy>0</ixy>\n          <ixz>0</ixz>\n'
                  f'          <iyy>{Ib_new[1, 1]:.8f}</iyy>\n          <iyz>0</iyz>\n          <izz>{Ib_new[2, 2]:.8f}</izz>\n'
                  f'        </inertia>\n      ')
        src = src[:blk.start(2)] + new_in + src[blk.end(2):]
        d = os.path.join(MODELS, f'x500_blf_base_{tag}')
        os.makedirs(d, exist_ok=True)
        open(os.path.join(d, 'model.sdf'), 'w').write(src)
        open(os.path.join(d, 'model.config'), 'w').write(
            f'<?xml version="1.0"?>\n<model>\n  <name>x500_blf_base_{tag}</name>\n  <version>1.0</version>\n'
            f'  <sdf version="1.9">model.sdf</sdf>\n  <description>x500_blf_base, model-error variant {tag} '
            f'(mass x{km}, inertia x{kj}).</description>\n</model>\n')
        tw = tw_src.replace("<model name='x500_blf_tw35'>", f"<model name='x500_blf_tw35_{tag}'>", 1) \
                   .replace('<uri>model://x500_blf_base</uri>', f'<uri>model://x500_blf_base_{tag}</uri>', 1)
        assert tw != tw_src
        d = os.path.join(MODELS, f'x500_blf_tw35_{tag}')
        os.makedirs(d, exist_ok=True)
        open(os.path.join(d, 'model.sdf'), 'w').write(tw)
        open(os.path.join(d, 'model.config'), 'w').write(
            f'<?xml version="1.0"?>\n<model>\n  <name>x500_blf_tw35_{tag}</name>\n  <version>1.0</version>\n'
            f'  <sdf version="1.9">model.sdf</sdf>\n  <description>x500_blf_tw35, model-error variant {tag} '
            f'(mass x{km}, inertia x{kj}).</description>\n</model>\n')
        # check: composite of the variant
        links_v = dict(links)
        links_v['base_link'] = (mb_new, cb, Ib_new)
        Mv, _, Iv = composite(list(links_v.values()))
        out[tag] = dict(mass_factor=km, inertia_factor=kj, mass=Mv, inertia=np.diag(Iv).tolist(), base_link_mass=mb_new,
                        base_link_inertia=np.diag(Ib_new).tolist(), thrust_to_weight=4 * F_MAX_ROTOR / (Mv * G),
                        model=f'gz_x500_blf_tw35_{tag}')
    os.makedirs(os.path.join(ROOT, 'results', 'model_error'), exist_ok=True)
    json.dump(out, open(os.path.join(ROOT, 'results', 'model_error', 'variants.json'), 'w'), indent=1)
    for k, v in out.items():
        print(f"{k:9s} m {v['mass']:.4f} kg  J {np.round(v['inertia'], 5)}  T/W {v['thrust_to_weight']:.2f}")


if __name__ == '__main__':
    main()
