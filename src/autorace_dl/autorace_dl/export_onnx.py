"""P2.4: export a train.py checkpoint to ONNX for OpenCV (cv2.dnn), no PyTorch on the robot PC.

Usage (PyTorch environment, from the workspace):
  PYTHONPATH=src/autorace_dl python3 -m autorace_dl.export_onnx <checkpoint best.pt>
      [--out models/lane_unet.onnx] [--opset 11]
Writes the network (input 1 x 3 x H x W, ImageNet-normalised RGB; output 1 x 3 x H x W logits)
and a sidecar JSON with what segmenter.py needs: input size, crop, class names, the checkpoint
epoch and validation scores. Checks that cv2.dnn gives the same logits as PyTorch.
"""
import argparse
import json
import os
from pathlib import Path

from autorace_dl.baseline_classic import CROP_TOP
from autorace_dl.evaluate_dl import load_model
from autorace_dl.segmenter import Segmenter
import cv2
import numpy as np
import torch

WS = os.path.expanduser('~/autorace_ws')


def main():
    a = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    a.add_argument('checkpoint')
    a.add_argument('--out', default=os.path.join(WS, 'models', 'lane_unet.onnx'))
    a.add_argument('--opset', type=int, default=11)
    args = a.parse_args()
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)

    model, size, ck = load_model(args.checkpoint)
    x = torch.zeros(1, 3, size[1], size[0])
    torch.onnx.export(model, (x,), str(out), input_names=['image'], output_names=['logits'],
                      opset_version=args.opset, dynamo=False)
    info = {'size': list(size), 'crop_top': CROP_TOP, 'classes': ['background', 'white_line',
                                                                  'yellow_line'],
            'encoder': ck['encoder'], 'epoch': ck['epoch'], 'checkpoint': str(args.checkpoint),
            'val': {k: round(float(v), 4) for k, v in ck['val'].items()}}
    out.with_suffix('.json').write_text(json.dumps(info, indent=2) + '\n')

    # same logits from cv2.dnn and PyTorch on a random image
    image = np.random.default_rng(0).integers(0, 256, (480, 640, 3), np.uint8)
    seg = Segmenter(str(out))
    blob = seg.blob(image)
    with torch.no_grad():
        ref = model(torch.from_numpy(blob)).numpy()
    diff = np.abs(seg.logits(image) - ref).max()
    print(f'written {out} ({out.stat().st_size / 1e6:.1f} MB) and {out.with_suffix(".json")}; '
          f'OpenCV {cv2.__version__}: largest logit difference to PyTorch {diff:.2e}')


if __name__ == '__main__':
    main()
