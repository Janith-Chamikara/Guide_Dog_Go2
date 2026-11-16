"""
Person boxes (YOLOv8n) and face detection / recognition (InsightFace buffalo_l).

Each model runs on the GPU when TensorRT engines for it were built
(build_trt_engines.sh, see GPU.md), else on the CPU with ONNX Runtime.
"""

import os

# insightface imports albumentations, which otherwise asks PyPI for a newer
# version on every import
os.environ.setdefault('NO_ALBUMENTATIONS_UPDATE', '1')

import cv2  # noqa: E402
from insightface.model_zoo.arcface_onnx import ArcFaceONNX  # noqa: E402
from insightface.model_zoo.scrfd import SCRFD  # noqa: E402
from insightface.utils import face_align  # noqa: E402
import numpy as np  # noqa: E402
import onnxruntime as ort  # noqa: E402

PERSON_CLASS = 0  # COCO 'person'
DEFAULT_FACE_MODEL_DIR = '~/.insightface/models/buffalo_l'
DETECTOR_FILE = 'det_10g.onnx'      # SCRFD-10G face detector with 5 landmarks
RECOGNIZER_FILE = 'w600k_r50.onnx'  # ArcFace ResNet-50, 512-d embeddings (face_db.RECOGNIZER_ID)


def make_session(path, num_threads, engine_root=None, log=None):
    """
    Return the session for one model.

    With engine_root (use_gpu), TensorRT engines on the GPU if
    build_trt_engines.sh made them for this model and this TensorRT version;
    otherwise, or if they do not load, ONNX Runtime on the CPU. log gets a
    message whenever the GPU is not used.
    """
    if not os.path.isfile(path):
        raise FileNotFoundError(f'Model not found: {path}')

    def cpu():
        return _cpu_session(path, num_threads)

    if engine_root:
        try:
            # Imported here: without TensorRT the CPU path still works
            from .trt_session import engine_dir, find_engines, TrtSession
            return TrtSession(path, find_engines(engine_dir(engine_root), path), cpu, log)
        except Exception as e:  # anything on the GPU side: the CPU still works
            if log:
                log(f'{os.path.basename(path)}: GPU not used ({e}); running on the CPU')
    return cpu()


def describe(session):
    """Where a session runs, for the log."""
    return session.describe() if hasattr(session, 'describe') else 'CPU (ONNX Runtime)'


def _cpu_session(path, num_threads):
    opts = ort.SessionOptions()
    if num_threads > 0:
        opts.intra_op_num_threads = num_threads
    opts.inter_op_num_threads = 1
    # det_10g's output shapes are annotated for a 640x640 input. Other sizes
    # work, but ONNX Runtime then warns for every output on every run.
    opts.log_severity_level = 3
    return ort.InferenceSession(path, opts, providers=['CPUExecutionProvider'])


class PersonDetector:
    """YOLOv8n ONNX export (the model guide_dog_person_detector installs): every person box."""

    def __init__(self, model_path, num_threads=2, engine_root=None, log=None):
        self.session = make_session(model_path, num_threads, engine_root, log)
        self.input_name = self.session.get_inputs()[0].name
        # Fixed input size (H, W), set when the model was exported
        self.input_hw = tuple(self.session.get_inputs()[0].shape[2:])

    def detect(self, image, min_score, nms_iou=0.45):
        """Person boxes [(score, x0, y0, x1, y1)] in image pixels, best first."""
        # Letterbox to the model input, like ultralytics (and perception_node) does
        in_h, in_w = self.input_hw
        h, w = image.shape[:2]
        scale = min(in_h / h, in_w / w)
        new_h, new_w = round(h * scale), round(w * scale)
        top, left = (in_h - new_h) // 2, (in_w - new_w) // 2
        padded = cv2.copyMakeBorder(
            cv2.resize(image, (new_w, new_h), interpolation=cv2.INTER_LINEAR),
            top, in_h - new_h - top, left, in_w - new_w - left,
            cv2.BORDER_CONSTANT, value=(114, 114, 114))
        blob = cv2.dnn.blobFromImage(padded, 1.0 / 255.0, swapRB=True)

        # Output (1, 84, N): rows 0-3 box cx, cy, w, h in input pixels, then
        # one score row per COCO class
        pred = self.session.run(None, {self.input_name: blob})[0][0]
        scores = pred[4 + PERSON_CLASS]
        keep = np.flatnonzero(scores >= min_score)
        if keep.size == 0:
            return []
        cx = (pred[0, keep] - left) / scale
        cy = (pred[1, keep] - top) / scale
        bw = pred[2, keep] / scale
        bh = pred[3, keep] / scale
        rects = np.stack([cx - bw / 2, cy - bh / 2, bw, bh], axis=1)
        picked = cv2.dnn.NMSBoxes(rects.tolist(), scores[keep].tolist(), min_score, nms_iou)
        boxes = []
        for i in np.array(picked).reshape(-1):
            x0, y0, rw, rh = rects[i]
            boxes.append((float(scores[keep[i]]), max(float(x0), 0.0), max(float(y0), 0.0),
                          min(float(x0 + rw), w - 1.0), min(float(y0 + rh), h - 1.0)))
        boxes.sort(key=lambda b: -b[0])
        return boxes


def head_region(box, image_shape):
    """Square (x0, y0, x1, y1) around where the head is in a person box: the top of it."""
    _, x0, y0, x1, y1 = box
    w, h = x1 - x0, y1 - y0
    # A standing person's box is ~0.35 h wide and the head ~0.13 h tall, so a
    # square of the box width (at least 0.3 h, at most h) from the top holds
    # head and shoulders; 10 % margin above for hair the box may cut off
    side = min(max(w, 0.3 * h), h)
    cx = (x0 + x1) / 2.0
    img_h, img_w = image_shape[:2]
    return (max(int(cx - side / 2), 0), max(int(y0 - 0.1 * side), 0),
            min(int(cx + side / 2), img_w), min(int(y0 + side), img_h))


class Face:
    """One detected face, in full-image pixels."""

    def __init__(self, bbox, kps, score):
        self.bbox = bbox    # x0, y0, x1, y1
        self.kps = kps      # 5 landmarks (eyes, nose, mouth corners), shape (5, 2)
        self.score = score  # detector confidence

    @property
    def size(self):
        """Face box width in pixels (recognition gets unreliable below ~30)."""
        return float(self.bbox[2] - self.bbox[0])


class FaceEngine:
    """SCRFD face detector + ArcFace recognizer from an InsightFace model pack (buffalo_l)."""

    def __init__(self, model_dir=DEFAULT_FACE_MODEL_DIR, num_threads=2, det_threshold=0.5,
                 frame_input=640, region_input=192, engine_root=None, log=None):
        model_dir = os.path.expanduser(model_dir)
        det_path = os.path.join(model_dir, DETECTOR_FILE)
        rec_path = os.path.join(model_dir, RECOGNIZER_FILE)
        # The GPU engines are built for exactly these two detector sizes
        self.detector = SCRFD(det_path, make_session(det_path, num_threads, engine_root, log))
        self.detector.det_thresh = det_threshold
        self.recognizer = ArcFaceONNX(
            rec_path, make_session(rec_path, num_threads, engine_root, log))
        # Detector input (square, multiple of 32) for a whole frame / a head
        # region. On the Jetson CPU with 2 threads: 640 ~550 ms, 192 ~50 ms.
        self.frame_input = frame_input
        self.region_input = region_input

    def detect(self, image, region=None):
        """Faces in the image, or only in region (x0, y0, x1, y1); largest first."""
        x0, y0 = 0, 0
        size = self.frame_input
        if region is not None:
            x0, y0, x1, y1 = region
            image = image[y0:y1, x0:x1]
            size = self.region_input
        if image.shape[0] < 8 or image.shape[1] < 8:
            return []
        bboxes, kpss = self.detector.detect(image, input_size=(size, size))
        offset = np.array([x0, y0], dtype=np.float32)
        faces = [Face(np.concatenate([b[:2] + offset, b[2:4] + offset]), k + offset, float(b[4]))
                 for b, k in zip(bboxes, kpss)]
        faces.sort(key=lambda f: -f.size)
        return faces

    def embed(self, image, face):
        """L2-normalized 512-d embedding of the face (aligned 112x112 crop of the full image)."""
        aligned = face_align.norm_crop(image, landmark=face.kps,
                                       image_size=self.recognizer.input_size[0])
        embedding = self.recognizer.get_feat(aligned).flatten().astype(np.float32)
        norm = np.linalg.norm(embedding)
        return embedding / norm if norm > 0 else None
