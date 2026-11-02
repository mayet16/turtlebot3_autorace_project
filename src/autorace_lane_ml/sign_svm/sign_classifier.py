"""T08.1: sign plate classifier (HOG + colour layout, SVM), trained from the templates.

Plain template correlation is weak on the rendered signs (blurred, darker, seen at an angle):
about 73 % of the candidate plates get the right name. So a classifier is trained instead:

Features of a candidate box (resized to 32 x 32)
  HOG of the grey image (cells 8 px, blocks 16 px, 9 bins: 324 values): the shape and symbol
  colour layout: in a 4 x 4 grid, the fraction of red, blue, yellow, white and dark pixels
  (80 values): what makes a STOP different from a no-entry sign of the same shape
Training data
  synthetic  each template, warped as the camera sees it: turned by up to +-65 deg about the
             vertical axis, rolled +-8 deg, 9-70 px high, blurred, darker or brighter, noisy,
             on random backgrounds, with a loose box (like the candidate step)
  sim crops  (optional) candidate boxes from sign_dataset images, named by the ground truth
  negatives  the class 'none': candidate boxes with no sign in the sim crops, and the
             candidate boxes found on warped views of the images in <templates>/negatives
             (traffic light lamps, level-crossing bar)
Classifier: OpenCV SVM (RBF, parameters by cross-validation), works on Humble and Jazzy.
For the real arena the same script is run with photos of the arena signs (T10).

  ros2 run autorace_missions train_signs --sim results/signs/tune_right
"""
import argparse
import json
import os

import cv2
import numpy as np

PATCH = 32
HOG = cv2.HOGDescriptor((PATCH, PATCH), (16, 16), (8, 8), (8, 8), 9)


def colour_layout(patch_bgr):
    hsv = cv2.cvtColor(patch_bgr, cv2.COLOR_BGR2HSV)
    h, s, v = [hsv[:, :, i].astype(np.int32) for i in range(3)]
    sat = (s > 80) & (v > 50)
    classes = [sat & ((h <= 10) | (h >= 170)),        # red
               sat & (h >= 95) & (h <= 130),          # blue
               sat & (h >= 15) & (h <= 35),           # yellow
               (s < 60) & (v > 150),                  # white / light grey
               v < 60]                                # dark
    cells = PATCH // 4
    out = []
    for c in classes:
        out.append(c.reshape(4, cells, 4, cells).mean(axis=(1, 3)).ravel())
    return np.concatenate(out)


def features(crop_bgr):
    patch = cv2.resize(crop_bgr, (PATCH, PATCH), interpolation=cv2.INTER_AREA)
    hog = HOG.compute(cv2.cvtColor(patch, cv2.COLOR_BGR2GRAY)).ravel()
    return np.concatenate([hog, 0.5 * colour_layout(patch)]).astype(np.float32)


def synthetic(template, mask, rng, background=None):
    """One warped view of a template, cropped like a candidate box (BGR)."""
    h, w = template.shape[:2]
    turn = np.radians(rng.uniform(-65, 65))
    squeeze = max(np.cos(turn), 0.35)
    height = rng.uniform(9, 70)
    scale = height / h
    out_w, out_h = max(4, int(w * scale * squeeze)), max(4, int(height))
    # perspective: the far vertical edge is a bit shorter
    k = rng.uniform(0, 0.12) * np.sign(turn)
    src = np.float32([[0, 0], [w, 0], [w, h], [0, h]])
    dst = np.float32([[0, out_h * max(k, 0)], [out_w, out_h * max(-k, 0)],
                      [out_w, out_h * (1 - max(-k, 0))], [0, out_h * (1 - max(k, 0))]])
    roll = cv2.getRotationMatrix2D((out_w / 2, out_h / 2), rng.uniform(-8, 8), 1.0)
    M = np.vstack([roll, [0, 0, 1]]) @ cv2.getPerspectiveTransform(src, dst)
    pad = int(0.25 * max(out_w, out_h)) + 2
    M[:2, 2] += pad
    size = (out_w + 2 * pad, out_h + 2 * pad)
    if background is None:
        bg = np.full((size[1], size[0], 3), rng.integers(40, 235), np.uint8)
        bg = bg + rng.integers(-20, 20, 3).astype(np.int16)
    else:
        y = rng.integers(0, max(1, background.shape[0] - size[1]))
        x = rng.integers(0, max(1, background.shape[1] - size[0]))
        bg = cv2.resize(background[y:y + size[1], x:x + size[0]], size).astype(np.int16)
    plate = cv2.warpPerspective(template, M, size, flags=cv2.INTER_AREA)
    alpha = cv2.warpPerspective(mask, M, size, flags=cv2.INTER_AREA)[:, :, None] / 255.0
    img = alpha * plate + (1 - alpha) * np.clip(bg, 0, 255)
    img = img * rng.uniform(0.35, 1.2) + rng.uniform(-20, 20)
    sigma = rng.uniform(0, 1.2) * height / 30
    if sigma > 0.3:
        img = cv2.GaussianBlur(img, (0, 0), sigma)
    img = np.clip(img + rng.normal(0, rng.uniform(0, 6), img.shape), 0, 255).astype(np.uint8)
    # loose box around the plate, as the candidate step gives
    ys, xs = np.nonzero(alpha[:, :, 0] > 0.5)
    x0, x1, y0, y1 = xs.min(), xs.max() + 1, ys.min(), ys.max() + 1
    jx, jy = (x1 - x0) * 0.08, (y1 - y0) * 0.08
    x0 = int(np.clip(x0 + rng.uniform(-jx, jx), 0, size[0] - 2))
    x1 = int(np.clip(x1 + rng.uniform(-jx, jx), x0 + 2, size[0]))
    y0 = int(np.clip(y0 + rng.uniform(-jy, jy), 0, size[1] - 2))
    y1 = int(np.clip(y1 + rng.uniform(-jy, jy), y0 + 2, size[1]))
    if rng.random() < 0.1:                       # partly outside the image
        cut = rng.uniform(0.6, 0.85)
        if rng.random() < 0.5:
            x1 = x0 + max(2, int((x1 - x0) * cut))
        else:
            x0 = x1 - max(2, int((x1 - x0) * cut))
    return img[y0:y1, x0:x1]


class SignClassifier:

    def __init__(self, svm=None, names=None):
        self.svm, self.names = svm, names

    @classmethod
    def load(cls, path):
        svm = cv2.ml.SVM_load(path)
        with open(path + '.json') as f:
            names = json.load(f)['names']
        return cls(svm, names)

    def save(self, path):
        self.svm.save(path)
        with open(path + '.json', 'w') as f:
            json.dump({'names': self.names}, f)

    def train(self, X, labels):
        self.names = sorted(set(labels))
        y = np.array([self.names.index(n) for n in labels], np.int32)
        self.svm = cv2.ml.SVM_create()
        self.svm.setType(cv2.ml.SVM_C_SVC)
        self.svm.setKernel(cv2.ml.SVM_RBF)
        self.svm.trainAuto(np.asarray(X, np.float32), cv2.ml.ROW_SAMPLE, y, kFold=5)

    def predict(self, crops):
        """Return the class names of a list of BGR crops ('none' = not a sign)."""
        if not crops:
            return []
        X = np.stack([features(c) for c in crops])
        _, y = self.svm.predict(X)
        return [self.names[int(i)] for i in y.ravel()]


def negative_crops(image, rng, params):
    """Candidate boxes found on a warped, scaled view of a non-sign image (e.g. a lamp)."""
    from autorace_missions.signs import candidates
    h, w = image.shape[:2]
    view = synthetic(image, np.full((h, w), 255, np.uint8), rng)
    view = cv2.resize(view, None, fx=rng.uniform(1.0, 3.0), fy=rng.uniform(1.0, 3.0))
    canvas = np.full((view.shape[0] + 20, view.shape[1] + 20, 3), rng.integers(40, 235),
                     np.uint8)
    canvas[10:-10, 10:-10] = view
    p = type(params)(**{**params.__dict__, 'roi_top': 0.0, 'roi_bottom': 1.0, 'max_size': 1.0})
    return [canvas[y:y + bh, x:x + bw] for x, y, bw, bh in candidates(canvas, p)]


def sim_crops(folder, params):
    """(crop, name) of the candidate boxes in a sign_dataset folder; 'none' = no sign there.

    Boxes around signs that are further than 1.5 m, or unsure, are left out.
    """
    from autorace_missions.signs import candidates
    with open(os.path.join(folder, 'labels.json')) as f:
        data = json.load(f)
    out = []
    for row in data['rows']:
        image = cv2.imread(os.path.join(folder, 'images', row['image']))
        for box in candidates(image, params):
            x, y, w, h = box
            inside = [s for s in row['signs']
                      if x - 2 <= s['u'] <= x + w + 2 and y - 2 <= s['v'] <= y + h + 2]
            crop = image[y:y + h, x:x + w]
            if not inside:
                out.append((crop, 'none'))
            elif len(inside) == 1 and inside[0]['distance'] <= 1.5:
                out.append((crop, inside[0]['name']))
    return out


def main():
    from ament_index_python.packages import get_package_share_directory
    from autorace_missions.signs import load_templates, SignParams
    parser = argparse.ArgumentParser(description='Train the sign classifier (T08.1).')
    parser.add_argument('--templates', default='sim')
    parser.add_argument('--sim', nargs='*', default=[], help='sign_dataset folders')
    parser.add_argument('--per-class', type=int, default=400, help='synthetic samples')
    parser.add_argument('--output', help='model file (default: <templates>/classifier.yml)')
    parser.add_argument('--seed', type=int, default=0)
    args = parser.parse_args()
    folder = args.templates
    if not os.path.isabs(folder):
        src = os.path.join(os.path.dirname(__file__), '..', 'templates', folder)
        folder = src if os.path.isdir(src) else os.path.join(
            get_package_share_directory('autorace_missions'), 'templates', folder)
    templates, _ = load_templates(folder)
    rng = np.random.default_rng(args.seed)
    X, labels = [], []
    sim = [c for f in args.sim for c in sim_crops(os.path.expanduser(f), SignParams())]
    backgrounds = [c for c, n in sim if n == 'none' and min(c.shape[:2]) >= 8]
    for name, (image, mask) in templates.items():
        for _ in range(args.per_class):
            bg = backgrounds[rng.integers(len(backgrounds))] if backgrounds and \
                rng.random() < 0.5 else None
            X.append(features(synthetic(image, mask, rng, bg)))
            labels.append(name)
    negatives = os.path.join(folder, 'negatives')
    if os.path.isdir(negatives):
        images = [cv2.imread(os.path.join(negatives, f)) for f in sorted(os.listdir(negatives))]
        count = 0
        while count < args.per_class:
            for crop in negative_crops(images[rng.integers(len(images))], rng, SignParams()):
                X.append(features(crop))
                labels.append('none')
                count += 1
    for crop, name in sim:
        X.append(features(crop))
        labels.append(name)
    counts = {n: labels.count(n) for n in sorted(set(labels))}
    print('training samples:', counts)
    clf = SignClassifier()
    clf.train(X, labels)
    pred = clf.predict([c for c, _ in sim]) if sim else []
    if sim:
        print('accuracy on the sim training crops:',
              round(float(np.mean([p == n for p, (_, n) in zip(pred, sim)])), 3))
    out = args.output or os.path.join(folder, 'classifier.yml')
    clf.save(out)
    print('saved', out)


if __name__ == '__main__':
    main()
