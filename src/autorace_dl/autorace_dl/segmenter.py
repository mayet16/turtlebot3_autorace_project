"""P2.4: lane-line masks from the U-Net (ONNX file, no PyTorch), for the ROS node.

The ONNX file and its sidecar JSON come from export_onnx.py. The network runs with ONNX Runtime
if it is installed (laptop, 8 threads: 19 ms at 512x192, 8 ms at 320x128), else with OpenCV
cv2.dnn (OpenCV 4.6: 40 / 20 ms). Per frame:
  1. crop the bottom part of the camera image (crop_top of the JSON, the P2.1b ROI), resize it
     to the network input, ImageNet normalisation (as in training, data.py)
  2. the network gives 3 class scores (logits) per pixel at the network size
  3a. top_masks: the scores are warped straight into the Part I bird's-eye view (bilinear, one
      cv2.remap with the bird's-eye map rescaled to the network grid), then the best class per
      top-view cell -> the white / yellow masks the Part I line walker uses
  3b. camera_classes: the scores upsampled to the crop size, best class per camera pixel
      (rows above the crop = background), for the offline scoring (evaluate_dl.py)
Only the top-view cells are classified in 3a (about 22 000 instead of 150 000 camera pixels).
"""
from importlib.util import find_spec
import json
from pathlib import Path

from autorace_dl.data import normalise
import cv2
import numpy as np

WHITE, YELLOW = 1, 2


class Segmenter:

    def __init__(self, onnx_file, threads=0, backend='auto'):
        """backend: 'auto' (onnxruntime if installed, else opencv), 'onnxruntime' or 'opencv'."""
        info = json.loads(Path(onnx_file).with_suffix('.json').read_text())
        self.size = tuple(info['size'])            # network input (w, h)
        self.crop_top = float(info['crop_top'])
        self.info = info
        if backend == 'auto':
            backend = 'onnxruntime' if find_spec('onnxruntime') else 'opencv'
        self.backend = backend
        if backend == 'onnxruntime':
            import onnxruntime
            options = onnxruntime.SessionOptions()
            options.intra_op_num_threads = threads
            self.session = onnxruntime.InferenceSession(
                str(onnx_file), options, providers=['CPUExecutionProvider'])
            self.input = self.session.get_inputs()[0].name
        else:
            if threads:
                cv2.setNumThreads(threads)
            self.net = cv2.dnn.readNetFromONNX(str(onnx_file))
            self.net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
            self.net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
        self.maps = None                           # (birdseye, map_x, map_y, valid) cache

    def crop_row(self, height):
        return int(round(self.crop_top * height))

    def blob(self, image):
        """BGR camera image -> 1 x 3 x H x W network input."""
        crop = image[self.crop_row(image.shape[0]):]
        rgb = cv2.resize(cv2.cvtColor(crop, cv2.COLOR_BGR2RGB), self.size,
                         interpolation=cv2.INTER_AREA)
        return normalise(rgb[None])

    def logits(self, image):
        """1 x 3 x H x W class scores at the network size."""
        if self.backend == 'onnxruntime':
            return self.session.run(None, {self.input: self.blob(image)})[0]
        self.net.setInput(self.blob(image))
        return self.net.forward()

    def camera_classes(self, image):
        """Class map of the full camera frame (0 background, 1 white, 2 yellow)."""
        r0 = self.crop_row(image.shape[0])
        scores = self.logits(image)[0].transpose(1, 2, 0)
        up = cv2.resize(scores, (image.shape[1], image.shape[0] - r0),
                        interpolation=cv2.INTER_LINEAR)
        out = np.zeros(image.shape[:2], np.uint8)
        out[r0:] = up.argmax(axis=2)
        return out

    def top_maps(self, birdseye):
        """Bird's-eye map (camera pixels) rescaled to the network grid, built once per map."""
        if self.maps is None or self.maps[0] is not birdseye:
            cam = birdseye.camera
            r0 = self.crop_row(cam.height)
            sx = self.size[0] / cam.width
            sy = self.size[1] / (cam.height - r0)
            # pixel centres: x_net + 0.5 = (x_cam + 0.5) * scale (as cv2.resize)
            mx = ((birdseye.map_x + 0.5) * sx - 0.5).astype(np.float32)
            my = ((birdseye.map_y - r0 + 0.5) * sy - 0.5).astype(np.float32)
            valid = birdseye.valid & (birdseye.map_y >= r0)
            self.maps = (birdseye, mx, my, valid)
        return self.maps[1:]

    def top_masks(self, image, birdseye):
        """{'white', 'yellow'}: uint8 0 / 255 masks in the bird's-eye view."""
        mx, my, valid = self.top_maps(birdseye)
        scores = np.ascontiguousarray(self.logits(image)[0].transpose(1, 2, 0))
        top = cv2.remap(scores, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        classes = top.argmax(axis=2)
        classes[~valid] = 0
        return {'white': (classes == WHITE).astype(np.uint8) * 255,
                'yellow': (classes == YELLOW).astype(np.uint8) * 255}
