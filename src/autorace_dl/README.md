# autorace_dl (Part II)

Deep-learning lane detector and its evaluation against the Part I classic detector.

- `prepare_dataset.py`: the labelled dataset (X-AnyLabeling polygons / PNG masks) → image / mask
  pairs with class values, an index of the conditions and check sheets; `--crop 0.5` = the ROI crop
  of the DL input (`docs/DATASET.md`).
- `metrics.py`: segmentation metrics, the same code for both detectors: IoU, Dice, precision,
  recall per class (white_line, yellow_line) and mean, pixel accuracy; label 255 is ignored and the
  counts are summed over the images of a group.
- `baseline_classic.py`: the Part I masks (`autorace_lane` detection, parameters of the real robot)
  scored on the labelled images, per split and condition (lights on / off, track, ground, inverse,
  bag), in the bird's-eye view region and in the whole DL input crop.

- `model.py`: U-Net with a ResNet-18 / 34 encoder (torchvision, ImageNet weights), decoder
  256-128-64-32-16, 1x1 head to 3 classes; 14.3 M parameters with ResNet-18.
- `data.py`: loads the cropped pairs (`datasets/autorace_seg_crop`), resizes to the network input
  (masks with nearest neighbour), augmentation (flip, small rotation, hue / saturation /
  brightness, contrast, noise, blur; geometry applied to image and mask alike).
- `train.py`: weighted cross-entropy + Dice loss, Adam (encoder 1e-4, decoder 1e-3), cosine decay,
  validation IoU each epoch, best epoch kept; curves and history in `results/part2_train/`.
- `evaluate_dl.py`: the U-Net against the classic detector on the test split: same images, labels,
  regions and metrics as the baseline, per condition, time per frame, example sheets.
- `export_onnx.py`: checkpoint → ONNX (`models/lane_unet_<w>x<h>.onnx` + `.json` with input size
  and crop); checks that OpenCV gives the same scores as PyTorch.
- `segmenter.py`: the U-Net with ONNX Runtime if installed, else OpenCV `cv2.dnn` (no PyTorch):
  ROI crop → network → class scores warped straight into the Part I bird's-eye view → white /
  yellow masks.
- `lane_detector_dl_node.py`: the Part I `lane_detector` node with these masks instead of the colour
  masks (same name, topics and parameters; the line walker and lane follower are unchanged).
  Started by `detector:=dl` in the `autorace_lane` launch files (`model:=`, `threads:=8`).

```bash
ros2 run autorace_dl prepare_dataset <dataset folder> --crop 0.5   # -> datasets/autorace_seg_crop
ros2 run autorace_dl baseline_classic        # ~/autorace_ws/datasets/autorace_seg -> results/part2_baseline
# training needs PyTorch + torchvision (not part of ROS), e.g. in a venv:
PYTHONPATH=src/autorace_dl python3 -m autorace_dl.train --epochs 40 --width 512 --height 192
# test comparison (ROS sourced for autorace_lane):
PYTHONPATH=src/autorace_dl:$PYTHONPATH python3 -m autorace_dl.evaluate_dl \
    results/part2_train/<run>/best.pt --out results/part2_eval/<run>
# ONNX for the ROS node (PyTorch environment, ROS sourced):
PYTHONPATH=src/autorace_dl:$PYTHONPATH python3 -m autorace_dl.export_onnx \
    results/part2_train/<run>/best.pt --out models/lane_unet_512x192.onnx
ros2 launch autorace_lane lane_following.launch.py profile:=real detector:=dl drive:=false
```
ONNX Runtime is not part of ROS; without it the node uses `cv2.dnn` (about 2x slower). Install it
into its own folder so that ROS's numpy is not changed, and add that folder to `PYTHONPATH`:
`pip3 install --no-deps --target ~/onnxruntime_py onnxruntime` (Humble / Python 3.10: version
1.22.1, tested with numpy 1.21.5).
Dataset and masks: `docs/DATASET.md`. Results: `docs/REPORT_NOTES.md`.
