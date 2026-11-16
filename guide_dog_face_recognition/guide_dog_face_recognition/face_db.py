"""Enrolled faces: every sample embedding with its person's name, saved as .npz."""

import os

import numpy as np

DEFAULT_DB_PATH = '~/.ros/guide_dog_face_db.npz'
RECOGNIZER_ID = 'buffalo_l/w600k_r50'
UNKNOWN = 'Unknown'


def check_name(name):
    """Return the name stripped, or raise ValueError if it cannot be enrolled."""
    name = name.strip()
    if not name or len(name) > 64 or not name.isprintable():
        raise ValueError(f'Invalid name {name!r}: 1-64 printable characters')
    if name.lower() == UNKNOWN.lower():
        raise ValueError(f'"{UNKNOWN}" is reserved: the FSM ignores detections with that name')
    return name


class FaceDatabase:
    """
    Sample embeddings (L2-normalized, from RECOGNIZER_ID) and their owners.

    A face is compared with each person's mean embedding (cosine similarity),
    as in the dev-randil version. Saved with numpy only, no pickle, so
    loading a file cannot run code.
    """

    def __init__(self, names=(), embeddings=None, model=RECOGNIZER_ID):
        self.names = list(names)
        self.embeddings = (np.zeros((0, 512), np.float32) if embeddings is None
                           else np.asarray(embeddings, np.float32).reshape(-1, 512))
        self.model = model
        self._update_templates()

    @classmethod
    def load(cls, path):
        """Load the file at path; ValueError if it is not a face DB for RECOGNIZER_ID."""
        with np.load(os.path.expanduser(path), allow_pickle=False) as data:
            db = cls(data['names'].tolist(), data['embeddings'], str(data['model']))
        if db.model != RECOGNIZER_ID:
            raise ValueError(f'{path} holds {db.model} embeddings, this code uses {RECOGNIZER_ID}')
        if len(db.names) != len(db.embeddings):
            raise ValueError(f'{path}: {len(db.names)} names for {len(db.embeddings)} embeddings')
        return db

    def save(self, path):
        """Write atomically (a running node may reload it any time), readable by the owner only."""
        path = os.path.expanduser(path)
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        tmp = path + '.tmp'
        fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with os.fdopen(fd, 'wb') as f:
            np.savez(f, names=np.array(self.names, dtype=str).reshape(-1),
                     embeddings=self.embeddings, model=np.array(self.model))
        os.replace(tmp, path)

    def add(self, name, embeddings):
        embeddings = np.asarray(embeddings, np.float32).reshape(-1, 512)
        self.names += [check_name(name)] * len(embeddings)
        self.embeddings = np.concatenate([self.embeddings, embeddings])
        self._update_templates()

    def remove(self, name):
        """Drop all samples of name; return how many there were."""
        keep = [i for i, n in enumerate(self.names) if n != name]
        removed = len(self.names) - len(keep)
        self.names = [self.names[i] for i in keep]
        self.embeddings = self.embeddings[keep]
        self._update_templates()
        return removed

    def people(self):
        """Return {name: number of samples}."""
        counts = {}
        for n in self.names:
            counts[n] = counts.get(n, 0) + 1
        return counts

    def similarities(self, embedding):
        """Return {name: cosine similarity of embedding to that person's template}."""
        return dict(zip(self.template_names, (self.templates @ embedding).tolist()))

    def match(self, embedding):
        """
        Return (name, similarity) of the most similar person, (None, 0.0) with no one enrolled.

        The caller decides whether the similarity is high enough.
        """
        if not self.template_names:
            return None, 0.0
        sims = self.templates @ embedding
        best = int(np.argmax(sims))
        return self.template_names[best], float(sims[best])

    def _update_templates(self):
        self.template_names = sorted(set(self.names))
        templates = []
        for name in self.template_names:
            mean = self.embeddings[[n == name for n in self.names]].mean(axis=0)
            templates.append(mean / max(np.linalg.norm(mean), 1e-12))
        self.templates = (np.array(templates, np.float32) if templates
                          else np.zeros((0, 512), np.float32))
