"""Open (third-party) buildings: the manifest and where their files are.

config/open_buildings.yaml lists, per building, how to fetch it, its
licence, the SDF snippet that puts it in a world, the GZ_SIM_RESOURCE_PATH
entries it needs (relative to the assets root), its walkable region and a
seed point inside. The assets root holds the downloads (default
~/sim_eval/assets, or $GUIDE_DOG_SIM_ASSETS); fetch_assets fills it.
"""

import os

import yaml


def assets_root(explicit=None):
    root = explicit or os.environ.get('GUIDE_DOG_SIM_ASSETS') or '~/sim_eval/assets'
    return os.path.abspath(os.path.expanduser(root))


def assets_for_world(world_dir, explicit=None):
    """Assets root for a world folder: --assets, $GUIDE_DOG_SIM_ASSETS, an
    `assets` folder next to the worlds folder, else ~/sim_eval/assets."""
    if explicit or os.environ.get('GUIDE_DOG_SIM_ASSETS'):
        return assets_root(explicit)
    near = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(world_dir))), 'assets')
    return near if os.path.isdir(near) else assets_root()


def resolve(paths, root):
    return [p if os.path.isabs(p) else os.path.join(root, p) for p in paths]


def load(manifest, assets=None):
    """{name: entry}, with resource_paths_abs and {assets} substituted."""
    root = assets_root(assets)
    with open(manifest) as f:
        entries = yaml.safe_load(f) or []
    out = {}
    for e in entries:
        e = dict(e)
        e['resource_paths_abs'] = [p if os.path.isabs(p) else os.path.join(root, p)
                                   for p in e.get('resource_paths', [])]
        e['include_sdf'] = e['include_sdf'].replace('{assets}', root)
        out[e['name']] = e
    return out
