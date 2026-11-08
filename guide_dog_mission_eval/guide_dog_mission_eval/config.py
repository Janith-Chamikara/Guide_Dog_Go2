"""The evaluation's settings (config/mission.yaml) and the worlds' files (guide_dog_sim_worlds)."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory


def load_config(path=None):
    path = path or os.path.join(get_package_share_directory('guide_dog_mission_eval'), 'config', 'mission.yaml')
    with open(path) as f:
        return yaml.safe_load(f)


def world_files(name):
    """(world file, map yaml) of a guide_dog_sim_worlds world."""
    share = get_package_share_directory('guide_dog_sim_worlds')
    for ext in ('.sdf', '.world'):
        world = os.path.join(share, 'worlds', name + ext)
        if os.path.exists(world):
            return world, os.path.join(share, 'maps', name + '.yaml')
    raise FileNotFoundError(f'no world {name} in {share}/worlds')


def person_of(cfg, world):
    """The person's fixed point in a world, or None (a walking actor)."""
    people = cfg['person']
    return people[world] if world in people else people['default']
