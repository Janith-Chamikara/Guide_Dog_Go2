"""People in the worlds: Gazebo Fuel models (config/fuel_people.yaml).

A walking person is an actor with a walk animation, a person who never
walks a static standing model, a seated person the sitting actor. The
TrajectoryMover moves them all along their paths in paths.csv (the ground
truth): the models by their pose, the actors by their trajectory pose and
animation time.
"""

import functools
import os
from xml.sax.saxutils import escape

import numpy as np
import yaml



@functools.lru_cache(maxsize=None)
def catalog(path=None):
    """{kind: [entries]} from config/fuel_people.yaml."""
    if path is None:
        here = os.path.dirname(os.path.abspath(__file__))
        path = os.path.join(here, '..', 'config', 'fuel_people.yaml')
        if not os.path.exists(path):
            from ament_index_python.packages import get_package_share_directory
            path = os.path.join(get_package_share_directory('guide_dog_sim_eval'), 'config', 'fuel_people.yaml')
    with open(path) as f:
        entries = yaml.safe_load(f) or []
    out = {}
    for e in entries:
        out.setdefault(e['kind'], []).append(e)
    return out


def choose(rng, kind, child=False):
    """A catalogue entry of `kind` (walk, sit, stand); a child walks as the child model."""
    options = catalog()[kind]
    if kind == 'walk':
        options = [e for e in options if bool(e.get('child')) == bool(child)] or options
    return options[int(rng.integers(len(options)))]


def actor_sdf(name, e):
    """An actor with one animation and no script: the TrajectoryMover sets its
    trajectory pose from paths.csv and advances its animation with the
    distance walked. Its own pose is just the model's height offset."""
    f = escape(f'{e["uri"]}/files/{e["mesh"]}')
    interp = '<interpolate_x>true</interpolate_x>' if e['kind'] == 'walk' else ''
    return (f'<actor name="{escape(name)}"><pose>0 0 {float(e.get("z_offset", 0.0)):.3f} 0 0 0</pose>'
            f'<skin><filename>{f}</filename><scale>1.0</scale></skin>'
            f'<animation name="a"><filename>{f}</filename><scale>1.0</scale>{interp}</animation></actor>')


def standing_sdf(name, e, x, y, yaw):
    """A standing person's static model (moved by the TrajectoryMover if it has a path)."""
    return (f'<include><uri>{escape(e["uri"])}</uri><name>{escape(name)}</name>'
            f'<pose>{x:.4f} {y:.4f} 0 0 0 {yaw:.5f}</pose><static>false</static></include>')


def person_sdf(name, role, t, xy, yaw, rng, child=False, still=None):
    """(sdf, entry) for one person. role 'seated' sits; still=True (or a path
    that never moves 0.3 m) stands; otherwise the person walks."""
    xy = np.asarray(xy, float)
    if role == 'seated':
        e = choose(rng, 'sit')
        return actor_sdf(name, e), e
    if still is None:
        still = len(xy) == 1 or float(np.max(np.hypot(xy[:, 0] - xy[0, 0], xy[:, 1] - xy[0, 1]))) < 0.3
    if still:
        e = choose(rng, 'stand')
        return standing_sdf(name, e, xy[0, 0], xy[0, 1], float(yaw[0])), e
    e = choose(rng, 'walk', child=child)
    return actor_sdf(name, e), e


def licenses(entries):
    """Attribution strings of the people models used."""
    return sorted({e['attribution'] for e in entries})
