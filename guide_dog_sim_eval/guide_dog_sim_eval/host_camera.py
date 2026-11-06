"""A simulated front camera with face recognition, from the ground truth.

The people in the worlds are shapes, so the real detectors (YOLO, InsightFace)
cannot run on rendered images. This gives what guide_dog_perception_extended's
face_recognition_node (branch feat/host_mode) would publish on /detected_face,
from where everyone is:

- person boxes: people in the field of view (35 deg each side, as
  guide_dog_host's tan_half_fov 0.70), not behind a wall (map cells) or a
  nearer person, detected with a probability falling with range; YOLO-like
  scores, best first. Person-like objects (plants, coat racks) now and then.
- faces: a person facing the camera within face_max_range (min_face_px 32
  at ~3 m) and not too close (the camera is low and cuts the head off);
  an enrolled person's face gives their name with p_recognize, anyone
  else's "Unknown".
- per frame, as the node does: a recognised person (a track, kept while
  they are seen, for hold_sec without) first; else the first face among the
  best max_candidates boxes (a name starts a track; "Unknown" only if no
  name); else, with publish_people, the best box as "Person".
At most one message per frame. center_offset_x is the box centre in [-1, 1],
positive to the right.
"""

import math

DEFAULTS = dict(
    rate_hz=6.0,  # frames processed per second
    latency_s=0.25,  # capture to message
    half_fov_deg=35.0,
    camera_x=0.30,  # m ahead of base_link
    min_range=0.4, max_range=8.0,
    p_detect_near=0.97, p_detect_far=0.5, near_range=4.0,  # person box, linear between near_range and max_range
    person_threshold=0.5,
    face_min_range=0.8, face_max_range=3.2, face_max_angle_deg=60.0, p_face=0.9,
    p_recognize=0.85, p_wrong_name=0.005,
    max_candidates=2, hold_sec=2.0,
    false_person_rate=0.02, false_person_range=5.0,  # per frame and person-like object in view
    person_width=0.45,
)


class FaceCamera:
    def __init__(self, rng, occupied=None, params=None):
        """occupied(x, y) -> True for a wall or mapped furniture (blocks the view)."""
        self.p = dict(DEFAULTS, **(params or {}))
        self.rng = rng
        self.occupied = occupied
        self.track = None  # (person name, face name, last seen t)
        self.tan_half = math.tan(math.radians(self.p['half_fov_deg']))

    def _visible(self, cx, cy, x, y):
        if self.occupied is None:
            return True
        d = math.hypot(x - cx, y - cy)
        n = max(2, int(d / 0.05))
        for k in range(1, n - 3):  # the last 0.15 m is the person
            f = k / n
            if self.occupied(cx + f * (x - cx), cy + f * (y - cy)):
                return False
        return True

    def frame(self, t, robot, people, objects=()):
        """robot (x, y, yaw); people: dicts name, x, y, yaw, face_name ('' = not enrolled);
        objects: (x, y) of person-like objects. Returns None or dict(name, confidence, offset, person)."""
        p, rng = self.p, self.rng
        cx = robot[0] + p['camera_x'] * math.cos(robot[2])
        cy = robot[1] + p['camera_x'] * math.sin(robot[2])
        half = math.radians(p['half_fov_deg'])
        seen = []
        for q in people:
            r = math.hypot(q['x'] - cx, q['y'] - cy)
            rel = math.remainder(math.atan2(q['y'] - cy, q['x'] - cx) - robot[2], 2 * math.pi)
            if abs(rel) <= half and p['min_range'] <= r <= p['max_range']:
                seen.append((r, rel, q))
        seen.sort(key=lambda s: s[0])
        boxes = []
        for i, (r, rel, q) in enumerate(seen):
            # Hidden behind a nearer person, or a wall
            if any(abs(rel - rel2) < math.atan2(p['person_width'] / 2, r2) * 0.8 for r2, rel2, _ in seen[:i]):
                continue
            if not self._visible(cx, cy, q['x'], q['y']):
                continue
            f = min(1.0, max(0.0, (r - p['near_range']) / (p['max_range'] - p['near_range'])))
            if rng.random() > p['p_detect_near'] + f * (p['p_detect_far'] - p['p_detect_near']):
                continue
            score = min(0.99, max(0.3, 0.93 - 0.035 * r + rng.normal(0.0, 0.03)))
            if score >= p['person_threshold']:
                boxes.append(dict(score=score, rel=rel, r=r, person=q,
                                  to_camera=math.atan2(cy - q['y'], cx - q['x'])))
        for k, (ox, oy) in enumerate(objects):
            r = math.hypot(ox - cx, oy - cy)
            rel = math.remainder(math.atan2(oy - cy, ox - cx) - robot[2], 2 * math.pi)
            if abs(rel) <= half and r <= p['false_person_range'] and rng.random() < p['false_person_rate'] \
                    and self._visible(cx, cy, ox, oy):
                boxes.append(dict(score=rng.uniform(0.5, 0.65), rel=rel, r=r, person=None, obj=k))
        boxes.sort(key=lambda b: -b['score'])

        target = None
        if self.track is not None and t - self.track[2] > p['hold_sec']:
            self.track = None
        if self.track is not None:
            mine = [b for b in boxes if b['person'] is not None and b['person']['name'] == self.track[0]]
            if mine:
                self.track = (self.track[0], self.track[1], t)
                target = (self.track[1], mine[0])
        unknown = None
        if self.track is None:
            for b in boxes[:p['max_candidates']]:
                name = self._face(b)
                if name is None:
                    continue
                if name != 'Unknown':
                    self.track = (b['person']['name'], name, t)
                    target = (name, b)
                    break
                if unknown is None:
                    unknown = ('Unknown', b)
        published = target or unknown or (('Person', boxes[0]) if boxes else None)
        if published is None:
            return None
        name, b = published
        offset = max(-1.0, min(1.0, -math.tan(b['rel']) / self.tan_half))
        who = b['person']['name'] if b['person'] is not None else f'object_{b["obj"]}'
        return dict(name=name, confidence=round(b['score'], 3), offset=offset, person=who)

    def _face(self, b):
        """The face node's identify(): a name, 'Unknown', or None (no face found)."""
        p, q = self.p, b['person']
        if q is None or not p['face_min_range'] <= b['r'] <= p['face_max_range']:
            return None
        # Facing the camera: their heading against the direction from them to the camera
        facing = abs(math.remainder(q['yaw'] - b['to_camera'], 2 * math.pi))
        if facing > math.radians(p['face_max_angle_deg']) or self.rng.random() > p['p_face']:
            return None
        if q.get('face_name'):
            return q['face_name'] if self.rng.random() < p['p_recognize'] else 'Unknown'
        return 'Unknown' if self.rng.random() >= p['p_wrong_name'] else 'Guest999'
