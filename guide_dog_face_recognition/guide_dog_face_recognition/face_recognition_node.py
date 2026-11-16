"""
Face recognition for the mission FSM: publishes the recognized person on /detected_face.

Each frame, YOLOv8n finds the people, SCRFD looks for a face in the top of a
person box (a 192 px head region: ~50 ms on the Jetson CPU, against ~550 ms
for the whole frame), ArcFace turns it into an embedding, and the face DB
names it.

Once someone is recognized, their person box is followed from frame to frame
and keeps the name (the track). The FSM then gets a named detection at the
person-detector rate even while the face is blurred, turned away or out of
the frame (the camera is low, so close up the head is often cut off). The
face is checked again every reverify_sec. The track ends when the person is
not seen for hold_sec, or when two checks in a row find a face that is not
theirs.

The output keeps guide_dog_person_detector's DetectedFace contract, so main_fsm
runs unchanged: name = the enrolled name, or "Unknown" for a face that
matches no one (the FSM ignores those); confidence = the YOLO person score
(SCAN also wants > 0.75); center_offset_x = person box center in [-1, 1];
header = the camera image's. A person whose face has not been seen is not
published at all, unless publish_people is on (host mode): then the best
person box goes out as "Person" in frames with no face.

With use_gpu the three models run on the GPU (TensorRT engines from
build_trt_engines.sh, see GPU.md), each falling back to the CPU on its own;
max_rate caps the frames processed per second.
"""

import csv
from datetime import datetime
import os
import time

from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge, CvBridgeError
import cv2
from guide_dog_interfaces.msg import DetectedFace
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

from .face_db import DEFAULT_DB_PATH, FaceDatabase, UNKNOWN
from .vision import DEFAULT_FACE_MODEL_DIR, describe, FaceEngine, head_region, PersonDetector

# A tracked person's box may move this fraction of the image width between
# frames (SCAN turns ~15° between two frames at 1 rad/s, ~0.2 of the width)
FOLLOW_GATE = 0.3
# Checks in a row that must find someone else's face before a track ends
MAX_MISMATCHES = 2
# Name for a person whose face was not found (publish_people): perception_node's name
PERSON = 'Person'
# Where build_trt_engines.sh puts the TensorRT engines (a folder per TensorRT version)
DEFAULT_ENGINE_ROOT = '~/.cache/guide_dog_trt'


class Track:
    """The recognized person being followed."""

    def __init__(self, name, similarity, box, now):
        self.name = name
        self.similarity = similarity
        self.box = box  # (score, x0, y0, x1, y1) in the latest frame
        self.last_seen = now
        self.last_check = now
        self.mismatches = 0


class FaceRecognitionNode(Node):

    def __init__(self):
        super().__init__('face_recognition_node')

        self.bridge = CvBridge()

        camera_topic = self.declare_parameter(
            'camera_topic', '/camera/camera/color/image_raw').value
        self.db_path = os.path.expanduser(
            self.declare_parameter('face_db_path', DEFAULT_DB_PATH).value)
        face_model_dir = self.declare_parameter('face_model_dir', DEFAULT_FACE_MODEL_DIR).value
        person_model = self.declare_parameter(
            'person_model_path',
            os.path.join(get_package_share_directory('guide_dog_person_detector'),
                         'models', 'yolov8n_384x640.onnx')).value
        # Per model; the models run one after the other. 2 leaves the other
        # cores to Nav2, like perception_node.
        num_threads = self.declare_parameter('num_threads', 2).value
        # Lower than perception_node's 0.80: a box only becomes a target once
        # its face matches someone, and chairs have no faces
        self.person_threshold = self.declare_parameter('person_threshold', 0.5).value
        face_threshold = self.declare_parameter('face_threshold', 0.5).value
        # Cosine similarity to a person's mean embedding to call it them.
        # 0.45 is the dev-randil starting value, not yet tuned on this robot:
        # check the similarity column of the frame log.
        self.similarity_threshold = self.declare_parameter('similarity_threshold', 0.45).value
        # Smaller faces are not identified: ArcFace gets unreliable below ~30 px
        self.min_face_px = self.declare_parameter('min_face_px', 32).value
        # Person boxes whose head region is searched per frame while no one
        # is tracked (more people are taken in turns)
        self.max_candidates = self.declare_parameter('max_candidates', 2).value
        self.reverify_sec = self.declare_parameter('reverify_sec', 2.0).value
        self.hold_sec = self.declare_parameter('hold_sec', 2.0).value
        # Also publish the best person box when no face was found in the
        # frame, as name "Person". Host mode (guide_dog_host) needs every
        # person to confirm a LiDAR candidate, also one facing away. Off by
        # default: main_fsm treats any name but "Unknown" as a target.
        self.publish_people = self.declare_parameter('publish_people', False).value
        # The models on the GPU (TensorRT engines), each falling back to the
        # CPU when its engines are missing or do not load
        use_gpu = self.declare_parameter('use_gpu', True).value
        engine_root = self.declare_parameter('trt_engine_dir', DEFAULT_ENGINE_ROOT).value
        # Frames processed per second at most (0: every frame). On the GPU
        # the node could take every camera frame, but each one still costs CPU
        # (image conversion, resizing, box sorting), and ORIENT/ALIGN need far
        # fewer than the camera's 30
        max_rate = self.declare_parameter('max_rate', 10.0).value
        self.min_period = 1.0 / max_rate if max_rate > 0 else 0.0
        self.last_frame = -1e9

        self.get_logger().info(
            f'Loading YOLOv8n ({person_model}) and InsightFace ({face_model_dir})...')
        engines = engine_root if use_gpu else None
        self.persons = PersonDetector(person_model, num_threads, engines, self.get_logger().warn)
        self.faces = FaceEngine(face_model_dir, num_threads, face_threshold,
                                engine_root=engines, log=self.get_logger().warn)
        rate = f'at most {max_rate:g} frames per second' if max_rate > 0 else 'every frame'
        self.get_logger().info(
            f'People on {describe(self.persons.session)}; faces on '
            f'{describe(self.faces.detector.session)}; names on '
            f'{describe(self.faces.recognizer.session)}; {rate}')

        self.track = None
        self.candidate_start = 0
        # Per frame: time spent on faces, and the face attempt to log
        self.face_ms = 0.0
        self.face_log, self.face_log_sim = None, -2.0

        # Reloaded when the file changes, so enroll_faces takes effect without a restart
        self.db = FaceDatabase()
        self.db_stamp = None
        self.reload_db()
        self.create_timer(2.0, self.reload_db)

        # Depth 1: always the newest frame (on the CPU inference is slower
        # than the 30 fps camera). A deeper queue makes ALIGN steer on stale
        # offsets.
        self.image_sub = self.create_subscription(Image, camera_topic, self.image_callback, 1)
        self.face_pub = self.create_publisher(DetectedFace, '/detected_face', 10)
        # Annotated 640 px wide frames, only drawn while something subscribes
        # (rqt_image_view on the laptop)
        self.debug_pub = None
        if self.declare_parameter('debug_image', False).value:
            self.debug_pub = self.create_publisher(Image, '/face_recognition/debug_image', 1)

        # One CSV row per processed frame in the ROS log directory, for tuning
        # the thresholds. It holds names with times: delete it after use.
        self.frame_log = None
        if self.declare_parameter('frame_log', True).value:
            log_root = os.environ.get('ROS_LOG_DIR') or os.path.join(
                os.environ.get('ROS_HOME') or os.path.expanduser('~/.ros'), 'log')
            log_dir = os.path.join(
                log_root, 'face_recognition_' + datetime.now().strftime('%Y-%m-%d-%H-%M-%S'))
            os.makedirs(log_dir, exist_ok=True)
            self.frame_log_file = open(os.path.join(log_dir, 'frames.csv'), 'w', newline='')
            self.frame_log = csv.writer(self.frame_log_file)
            self.frame_log.writerow([
                'recv_time', 'frame_stamp', 'person_ms', 'face_ms', 'persons', 'person_score',
                'tracking', 'published', 'face_px', 'face_score', 'best_name', 'similarity'])
            self.get_logger().info(f'Logging every frame to {log_dir}')

        self.get_logger().info(
            f'Face recognition online ({camera_topic} -> /detected_face). Waiting for frames...')

    def reload_db(self):
        try:
            stamp = os.stat(self.db_path).st_mtime_ns
        except OSError:
            stamp = 'missing'
        if stamp == self.db_stamp:
            return
        self.db_stamp = stamp
        if stamp == 'missing':
            self.db = FaceDatabase()
            self.get_logger().warn(
                f'No face DB at {self.db_path}: every face is "{UNKNOWN}". '
                'Enroll people with: ros2 run guide_dog_face_recognition enroll_faces')
        else:
            try:
                self.db = FaceDatabase.load(self.db_path)
            except (OSError, ValueError, KeyError) as e:
                self.db = FaceDatabase()
                self.get_logger().error(f'Cannot load face DB: {e}. Every face is "{UNKNOWN}".')
            else:
                people = self.db.people()
                self.get_logger().info(
                    f'Face DB {self.db_path}: {len(people)} people, {len(self.db.names)} samples')
        if self.track is not None and self.track.name not in self.db.template_names:
            self.track = None

    def image_callback(self, data):
        # max_rate: skip frames before any work (5 ms early is fine: the
        # camera's frames are 33 ms apart)
        start = time.monotonic()
        if start - self.last_frame < self.min_period - 0.005:
            return
        self.last_frame = start
        try:
            image = self.bridge.imgmsg_to_cv2(data, 'bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f'cv_bridge error: {e}')
            return

        recv_time = self.get_clock().now().nanoseconds * 1e-9
        now = time.monotonic()
        persons = self.persons.detect(image, self.person_threshold)
        person_ms = (time.monotonic() - now) * 1000.0
        self.face_ms = 0.0
        self.face_log, self.face_log_sim = None, -2.0

        track = self.track
        if track is not None and now - track.last_seen > self.hold_sec:
            self.get_logger().info(f'Lost {track.name} (not seen for {self.hold_sec:.1f} s)')
            track = None
        target = None
        if track is not None:
            box = self.follow(track, persons, image.shape[1])
            if box is not None:
                track.box, track.last_seen = box, now
                if now - track.last_check >= self.reverify_sec:
                    track = self.reverify(track, image, persons, now)
                if track is not None:
                    target = (track.name, track.box)

        unknown = None
        if track is None:
            for box in self.candidates(persons):
                result = self.identify(image, box, persons)
                if result is None:
                    continue
                name, sim, face = result
                if name is not None:
                    track = Track(name, sim, box, now)
                    target = (name, box)
                    self.get_logger().info(
                        f'Recognized {name} (similarity {sim:.2f}, face {face.size:.0f} px, '
                        f'person {box[0]:.2f})')
                    break
                if unknown is None:
                    unknown = (UNKNOWN, box)
        self.track = track

        published = target or unknown
        if published is None and self.publish_people and persons:
            published = (PERSON, persons[0])
        if published is not None:
            self.publish(data.header, published[0], published[1], image.shape[1])

        # After publishing, so the log adds no delay to /detected_face
        if self.frame_log is not None:
            face_px, face_score, best_name, sim = self.face_log or ('', '', '', '')
            self.frame_log.writerow([
                f'{recv_time:.3f}',
                f'{data.header.stamp.sec + data.header.stamp.nanosec * 1e-9:.3f}',
                f'{person_ms:.0f}', f'{self.face_ms:.0f}', len(persons),
                f'{persons[0][0]:.3f}' if persons else '',
                track.name if track is not None else '',
                published[0] if published is not None else '',
                face_px, face_score, best_name, sim])
            self.frame_log_file.flush()
        if self.debug_pub is not None and self.debug_pub.get_subscription_count() > 0:
            self.publish_debug_image(data.header, image, persons, target, unknown)

    def candidates(self, persons):
        """
        Pick the person boxes to search for a face this frame, at most max_candidates.

        With more people than that, start one block further each frame, so
        everyone is tried within a few frames, not only the highest scores.
        """
        if len(persons) <= self.max_candidates:
            return persons
        start = self.candidate_start % len(persons)
        self.candidate_start = start + self.max_candidates
        return (persons[start:] + persons[:start])[:self.max_candidates]

    def follow(self, track, persons, width):
        """Find the box in this frame that continues the track: nearest center, similar height."""
        _, x0, y0, x1, y1 = track.box
        cx, h = (x0 + x1) / 2.0, max(y1 - y0, 1.0)
        best, best_dx = None, FOLLOW_GATE * width
        for box in persons:
            dx = abs((box[1] + box[3]) / 2.0 - cx)
            if dx <= best_dx and 0.5 <= (box[4] - box[2]) / h <= 2.0:
                best, best_dx = box, dx
        return best

    def reverify(self, track, image, persons, now):
        """Check the tracked box's face again; return the track to keep (None = ended)."""
        track.last_check = now
        result = self.identify(image, track.box, persons)
        if result is None:
            return track  # no usable face (turned away, blurred, cut off): keep the name
        name, sim, _ = result
        if name == track.name:
            track.similarity, track.mismatches = sim, 0
            return track
        track.mismatches += 1
        if track.mismatches < MAX_MISMATCHES:
            return track
        self.get_logger().info(
            f'{track.name} ended: the face matched {name or UNKNOWN} '
            f'(similarity {sim:.2f}) {MAX_MISMATCHES} checks in a row')
        if name is None:
            return None
        self.get_logger().info(f'Recognized {name} (similarity {sim:.2f})')
        return Track(name, sim, track.box, now)

    def identify(self, image, box, persons):
        """
        Identify the face in the box's head region: (name or None, similarity, face).

        None when there is no face big enough to identify.
        """
        start = time.monotonic()
        faces = self.faces.detect(image, head_region(box, image.shape))
        result = None
        if faces:
            face = self.own_face(faces, box, persons)
            log = (f'{face.size:.0f}', f'{face.score:.2f}', '', '')
            sim = -2.0  # below any cosine similarity: not identified
            if face.size >= self.min_face_px:
                embedding = self.faces.embed(image, face)
                if embedding is not None:
                    best, sim = self.db.match(embedding)
                    result = (best if sim >= self.similarity_threshold else None, sim, face)
                    log = log[:2] + (best or '', f'{sim:.3f}')
            # Log the most telling attempt of the frame: the highest similarity
            if self.face_log is None or sim > self.face_log_sim:
                self.face_log, self.face_log_sim = log, sim
        self.face_ms += (time.monotonic() - start) * 1000.0
        return result

    @staticmethod
    def own_face(faces, box, persons):
        """
        Pick the face (of a head region's faces, largest first) that belongs to box.

        Next to someone else, their face can be in the region too: a face
        belongs to the person box whose center is horizontally nearest.
        Without such a face, take the one nearest the box's center.
        """
        def center(x0, x1):
            return (x0 + x1) / 2.0

        def owner(face):
            fx = center(face.bbox[0], face.bbox[2])
            return min(persons, key=lambda p: abs(center(p[1], p[3]) - fx))

        for face in faces:
            if owner(face) is box:
                return face
        box_cx = center(box[1], box[3])
        return min(faces, key=lambda f: abs(center(f.bbox[0], f.bbox[2]) - box_cx))

    def publish(self, header, name, box, width):
        msg = DetectedFace()
        # The image's capture stamp: ALIGN turns by where the robot pointed
        # when the frame was taken, not when this message arrives
        msg.header = header
        msg.name = name
        msg.confidence = box[0]
        # Normalized offset (-1.0 to 1.0) of the person box, positive = right of center
        center = width / 2.0
        msg.center_offset_x = float(((box[1] + box[3]) / 2.0 - center) / center)
        msg.center_offset_y = 0.0
        self.face_pub.publish(msg)

    def publish_debug_image(self, header, image, persons, target, unknown):
        k = 640.0 / image.shape[1]
        small = cv2.resize(image, (640, round(image.shape[0] * k)), interpolation=cv2.INTER_AREA)
        labels = [(target, (0, 200, 0)), (unknown, (0, 0, 220))]
        for box in persons:
            color, text = (160, 160, 160), f'{box[0]:.2f}'
            for item, item_color in labels:
                if item is not None and item[1] is box:
                    color, text = item_color, f'{item[0]} {box[0]:.2f}'
            p0, p1 = (int(box[1] * k), int(box[2] * k)), (int(box[3] * k), int(box[4] * k))
            cv2.rectangle(small, p0, p1, color, 2)
            cv2.putText(small, text, (p0[0], max(p0[1] - 6, 14)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
        msg = self.bridge.cv2_to_imgmsg(small, encoding='bgr8')
        msg.header = header
        self.debug_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FaceRecognitionNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.frame_log is not None:
            node.frame_log_file.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
