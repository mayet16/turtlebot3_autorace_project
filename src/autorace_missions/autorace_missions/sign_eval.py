"""Score the sign detector on datasets made by sign_dataset (offline, T08.1).

A ground-truth sign counts if it is closer than `max_distance` and seen within 60 deg of its
face. Signs further away (up to 3 m) or seen more from the side (up to 85 deg) are "don't
care": finding them is fine, missing them is not an error. Occlusion is not modelled.
  hit             a detection with the right name whose box contains the true plate centre
  confusion       a detection with another name at a true sign
  false alarm     a detection that is not at any visible sign
Results: recall per sign and per distance bin, precision, confusions, time per image.

  ros2 run autorace_missions sign_eval ~/autorace_ws/results/signs/test_left \
      ~/autorace_ws/results/signs/test_right --method rules --examples /tmp/signs
"""
import argparse
from collections import Counter, defaultdict
import json
import os
import time

from ament_index_python.packages import get_package_share_directory
from autorace_missions.sign_truth import visible_signs
from autorace_missions.signs import draw, load_templates, SignDetector, SignParams
import cv2
import numpy as np

BINS = ((0.15, 0.4), (0.4, 0.7), (0.7, 1.0))


def contains(box, u, v, pad=2):
    x, y, w, h = box
    return x - pad <= u <= x + w + pad and y - pad <= v <= y + h + pad


def evaluate(folders, detector, max_distance=1.0, examples=None):
    hits, misses = Counter(), Counter()
    bin_hits, bin_total = Counter(), Counter()
    confusions, false_alarms = Counter(), Counter()
    detections = 0
    images = 0
    times = []
    for folder in folders:
        with open(os.path.join(folder, 'labels.json')) as f:
            data = json.load(f)
        K = data['K']
        world_signs = data.get('world_signs')
        for row in data['rows']:
            image = cv2.imread(os.path.join(folder, 'images', row['image']))
            t0 = time.perf_counter()
            found = detector.detect(image, K)
            times.append(time.perf_counter() - t0)
            images += 1
            detections += len(found)
            truth = row['signs']
            dont_care = truth
            if world_signs:
                dont_care = [dict(zip(('name', 'distance', 'u', 'v', 'w', 'h'), s)) for s in
                             visible_signs(world_signs, (row['x'], row['y'], row['yaw']), K,
                                           data['size'], data['mount'], max_distance=3.0,
                                           max_angle_deg=85.0)]
            used = set()
            errors = False
            for s in truth:
                if s['distance'] > max_distance:
                    continue
                b = next(k for k, (lo, hi) in enumerate(BINS + ((1.0, 9.9),))
                         if lo <= s['distance'] < hi)
                bin_total[(s['name'], b)] += 1
                match = [i for i, d in enumerate(found) if contains(d.box, s['u'], s['v'])]
                right = [i for i in match if found[i].name == s['name']]
                if right:
                    hits[s['name']] += 1
                    bin_hits[(s['name'], b)] += 1
                    used.add(right[0])
                else:
                    misses[s['name']] += 1
                    errors = True
                    for i in match:
                        confusions[(s['name'], found[i].name)] += 1
                        used.add(i)
            for i, d in enumerate(found):
                if i in used:
                    continue
                if any(contains(d.box, s['u'], s['v'], pad=6) for s in dont_care):
                    continue                   # a far / side sign (don't care) or the same again
                false_alarms[d.name] += 1
                errors = True
            if examples and errors:
                os.makedirs(examples, exist_ok=True)
                out = draw(image, found)
                for s in truth:
                    cv2.circle(out, (int(s['u']), int(s['v'])), 3, (0, 0, 255), -1)
                    cv2.putText(out, f"{s['name']} {s['distance']:.2f}",
                                (int(s['u']) + 4, int(s['v']) + 12), cv2.FONT_HERSHEY_SIMPLEX,
                                0.35, (0, 0, 255), 1)
                cv2.imwrite(os.path.join(examples, os.path.basename(folder) + '_' +
                                         row['image']), out)
    names = sorted(set(hits) | set(misses))
    per_sign = {n: {'found': hits[n], 'total': hits[n] + misses[n],
                    'recall': round(hits[n] / max(1, hits[n] + misses[n]), 3),
                    'by_distance': {f'{lo}-{hi} m': f'{bin_hits[(n, b)]}/{bin_total[(n, b)]}'
                                    for b, (lo, hi) in enumerate(BINS)}}
                for n in names}
    total_hits, total = sum(hits.values()), sum(hits.values()) + sum(misses.values())
    by_bin = defaultdict(lambda: [0, 0])
    for (n, b), c in bin_total.items():
        by_bin[b][1] += c
        by_bin[b][0] += bin_hits[(n, b)]
    return {
        'method': detector.p.method,
        'images': images,
        'signs_within_m': max_distance,
        'recall': round(total_hits / max(1, total), 3),
        'recall_by_distance': {f'{lo}-{hi} m': round(by_bin[b][0] / max(1, by_bin[b][1]), 3)
                               for b, (lo, hi) in enumerate(BINS)},
        'precision': round((detections - sum(false_alarms.values())
                            - sum(confusions.values())) / max(1, detections), 3),
        'false_alarms': sum(false_alarms.values()),
        'false_alarms_by_name': dict(false_alarms),
        'confusions': {f'{a} -> {b}': c for (a, b), c in confusions.items()},
        'time_ms_median': round(1000 * float(np.median(times)), 2) if times else None,
        'per_sign': per_sign,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('folders', nargs='+')
    parser.add_argument('--method', default='rules', choices=['rules', 'template', 'sift'])
    parser.add_argument('--templates', default=os.path.join(
        get_package_share_directory('autorace_missions'), 'templates', 'sim'))
    parser.add_argument('--max-distance', type=float, default=1.0)
    parser.add_argument('--examples', help='folder for images with errors')
    parser.add_argument('--set', nargs='*', default=[], metavar='NAME=VALUE',
                        help='detector parameters, e.g. min_score=0.6')
    parser.add_argument('--output', help='JSON file for the results')
    args = parser.parse_args()
    params = SignParams(method=args.method)
    for item in args.set:
        key, value = item.split('=')
        setattr(params, key, type(getattr(params, key))(value))
    templates, sizes = load_templates(args.templates)
    detector = SignDetector(templates, sizes, params)
    result = evaluate([os.path.expanduser(f) for f in args.folders], detector,
                      args.max_distance, args.examples)
    result['params'] = params.__dict__
    text = json.dumps(result, indent=2)
    print(text)
    if args.output:
        with open(args.output, 'w') as f:
            f.write(text)


if __name__ == '__main__':
    main()
