"""
Build the face database that face_recognition_node matches against.

  enroll_faces photos DIR          one subfolder of photos per person: DIR/<name>/*.jpg
  enroll_faces camera NAME         samples from the robot's camera while NAME faces it
  enroll_faces list
  enroll_faces remove NAME
  enroll_faces import-pickle PATH  {name: embedding} pickle (~/oxy_face_db.pkl)

New samples are added to the person's existing ones (--replace drops those
first). The node compares a face with each person's mean embedding, so
camera samples (low camera looking up, 2-4 m) next to photos help it
recognize people the way the robot sees them. A running node reloads the
file within 2 s.

Face embeddings are biometric data: enroll only people who agreed to it,
and remove them when they no longer use the robot.
"""

import argparse
import os
import sys
import time

import numpy as np

from .face_db import check_name, DEFAULT_DB_PATH, FaceDatabase

IMAGE_EXTENSIONS = ('.jpg', '.jpeg', '.png')


def parse_args(argv):
    parser = argparse.ArgumentParser(
        prog='enroll_faces', description=__doc__.strip().split('\n\n')[0],
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__.strip().split('\n\n', 1)[1])
    parser.add_argument('--db', default=DEFAULT_DB_PATH,
                        help=f'face database file (default {DEFAULT_DB_PATH})')
    parser.add_argument('--models', default=None,
                        help='InsightFace buffalo_l directory '
                             '(default ~/.insightface/models/buffalo_l)')
    parser.add_argument('--threads', type=int, default=4, help='ONNX Runtime threads (default 4)')
    parser.add_argument('--threshold', type=float, default=0.45,
                        help='similarity at which a face counts as a person, used for the '
                             'warnings (the node\'s similarity_threshold, default 0.45)')
    sub = parser.add_subparsers(dest='command', required=True)

    p = sub.add_parser('photos', help='enroll everyone in DIR/<name>/*.jpg|jpeg|png')
    p.add_argument('dir')
    p.add_argument('--replace', action='store_true', help="drop each person's earlier samples")

    p = sub.add_parser('camera', help='enroll NAME from the camera topic (camera must be running)')
    p.add_argument('name')
    p.add_argument('--topic', default='/camera/camera/color/image_raw')
    p.add_argument('--samples', type=int, default=10, help='samples to take (default 10)')
    p.add_argument('--interval', type=float, default=0.7,
                   help='seconds between samples, to turn the head a little (default 0.7)')
    p.add_argument('--timeout', type=float, default=60.0, help='give up after this (default 60 s)')
    p.add_argument('--min-face-px', type=int, default=40,
                   help='smallest face width to sample (default 40 px)')
    p.add_argument('--replace', action='store_true', help="drop the person's earlier samples")

    sub.add_parser('list', help='show who is enrolled')

    p = sub.add_parser('remove', help='delete everything stored for NAME')
    p.add_argument('name')

    p = sub.add_parser('import-pickle',
                       help='import a dev-randil {name: embedding} pickle. Unpickling can run '
                            'code: only import a file you made or trust.')
    p.add_argument('path')
    p.add_argument('--replace', action='store_true', help="drop each person's earlier samples")
    return parser.parse_args(argv)


def make_engine(args):
    # Imported here: loading insightface takes a few seconds that list/remove do not need
    from .vision import DEFAULT_FACE_MODEL_DIR, FaceEngine
    print('Loading InsightFace models...')
    return FaceEngine(args.models or DEFAULT_FACE_MODEL_DIR, args.threads)


def add_person(db, name, embeddings, args):
    """Add the samples to db under name, after warning about likely mistakes."""
    embeddings = np.asarray(embeddings, np.float32)
    mean = embeddings.mean(axis=0)
    mean /= max(np.linalg.norm(mean), 1e-12)
    spread = embeddings @ mean
    print(f'  {name}: {len(embeddings)} samples, similarity to their mean '
          f'{spread.min():.2f}-{spread.max():.2f}')
    for other, sim in sorted(db.similarities(mean).items(), key=lambda x: -x[1]):
        if other == name and not args.replace and sim < args.threshold:
            print(f'  [warn] differs from the {name} already enrolled (similarity {sim:.2f}): '
                  'same person? (--replace to start over)')
        elif other != name and sim >= args.threshold:
            print(f'  [warn] also matches {other} (similarity {sim:.2f}): wrong name or '
                  'photos, or the two may be confused')
    if args.replace:
        db.remove(name)
    db.add(name, embeddings)


def enroll_photos(args, db):
    root = os.path.expanduser(args.dir)
    if not os.path.isdir(root):
        sys.exit(f'{root} is not a directory')
    folders = sorted(d for d in os.listdir(root) if os.path.isdir(os.path.join(root, d)))
    if not folders:
        sys.exit(f'No person folders in {root} (expected {root}/<name>/*.jpg)')

    import cv2
    engine = make_engine(args)
    enrolled = 0
    for folder in folders:
        try:
            name = check_name(folder)
        except ValueError as e:
            print(f'  [skip] {folder}: {e}')
            continue
        files = sorted(f for f in os.listdir(os.path.join(root, folder))
                       if f.lower().endswith(IMAGE_EXTENSIONS))
        embeddings = []
        for f in files:
            image = cv2.imread(os.path.join(root, folder, f))
            if image is None:
                print(f'  [skip] {folder}/{f}: cannot read the image')
                continue
            faces = engine.detect(image)
            if not faces:
                print(f'  [skip] {folder}/{f}: no face found')
                continue
            if len(faces) > 1:
                print(f'  [warn] {folder}/{f}: {len(faces)} faces, using the largest')
            embedding = engine.embed(image, faces[0])
            if embedding is not None:
                embeddings.append(embedding)
        if not embeddings:
            print(f'  [skip] {name}: no usable photos')
            continue
        add_person(db, name, embeddings, args)
        enrolled += 1
    return enrolled > 0


def enroll_camera(args, db):
    name = check_name(args.name)
    from cv_bridge import CvBridge
    import rclpy
    from sensor_msgs.msg import Image

    engine = make_engine(args)
    rclpy.init()
    node = rclpy.create_node('enroll_faces')
    bridge = CvBridge()
    latest = [None]

    def on_image(msg):
        latest[0] = msg

    node.create_subscription(Image, args.topic, on_image, 1)
    print(f'Waiting for {args.topic}...\n{name}: stand alone in front of the robot, 1.5-4 m away, '
          'looking at the camera. Turn your head a little between samples. '
          'If your head is cut off at the top of the image, step back.')
    embeddings = []
    status = None
    last_sample = 0.0
    deadline = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and len(embeddings) < args.samples and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            msg, latest[0] = latest[0], None
            if msg is None or time.monotonic() - last_sample < args.interval:
                continue
            image = bridge.imgmsg_to_cv2(msg, 'bgr8')
            faces = [f for f in engine.detect(image) if f.size >= args.min_face_px]
            if len(faces) != 1:
                new_status = (f'{len(faces)} faces in view: only {name} may face the camera'
                              if faces else f'no face of {args.min_face_px} px or more')
                if new_status != status:
                    print(f'  ... {new_status}')
                    status = new_status
                continue
            embedding = engine.embed(image, faces[0])
            if embedding is None:
                continue
            embeddings.append(embedding)
            last_sample = time.monotonic()
            status = None
            print(f'  sample {len(embeddings)}/{args.samples}: face {faces[0].size:.0f} px, '
                  f'detector score {faces[0].score:.2f}')
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if len(embeddings) < min(3, args.samples):
        print(f'Only {len(embeddings)} samples: {name} not enrolled')
        return False
    add_person(db, name, embeddings, args)
    return True


def import_pickle(args, db):
    import pickle
    path = os.path.expanduser(args.path)
    with open(path, 'rb') as f:
        legacy = pickle.load(f)  # trusted file only (see --help)
    if not isinstance(legacy, dict):
        sys.exit(f'{path} does not hold a {{name: embedding}} dict')
    imported = 0
    for name, embedding in legacy.items():
        embedding = np.asarray(embedding, np.float32).reshape(-1)
        if embedding.shape != (512,) or not np.linalg.norm(embedding) > 0:
            print(f'  [skip] {name}: not a 512-d embedding')
            continue
        try:
            add_person(db, check_name(str(name)), [embedding / np.linalg.norm(embedding)], args)
        except ValueError as e:
            print(f'  [skip] {name}: {e}')
            continue
        imported += 1
    return imported > 0


def main(argv=None):
    if argv is None:
        from rclpy.utilities import remove_ros_args
        argv = remove_ros_args(sys.argv)[1:]
    args = parse_args(argv)
    db_path = os.path.expanduser(args.db)
    try:
        db = FaceDatabase.load(db_path) if os.path.exists(db_path) else FaceDatabase()
    except (OSError, ValueError, KeyError) as e:
        sys.exit(f'Cannot read {db_path}: {e}')

    if args.command == 'list':
        people = db.people()
        print(f'{db_path}: {len(people)} people')
        for name, count in sorted(people.items()):
            print(f'  {name}: {count} samples')
        return

    if args.command == 'remove':
        removed = db.remove(args.name)
        if not removed:
            sys.exit(f'{args.name} is not enrolled')
        print(f'Removed {args.name} ({removed} samples)')
    else:
        try:
            changed = {'photos': enroll_photos, 'camera': enroll_camera,
                       'import-pickle': import_pickle}[args.command](args, db)
        except ValueError as e:
            sys.exit(str(e))
        if not changed:
            sys.exit('Nothing enrolled, database not changed')

    db.save(db_path)
    people = db.people()
    print(f'Saved {db_path}: {len(people)} people ({", ".join(sorted(people))})')


if __name__ == '__main__':
    main()
