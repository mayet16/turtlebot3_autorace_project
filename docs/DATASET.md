# AutoRace dataset (from the professor, for Part II)

Source: message from the professor to the M2 class (24 Oct 2026); zip link on the university
cloud (cloud.ube.fr, link in the course message). Unlabelled set downloaded 27 Oct
(`Robotics Project/other docs/turtlebot3_autorace_dataset_unlabeled/`, course folder, not in git);
the set labelled by the class arrived on 23 Nov (see "Labelled set" below).

## Content
- About 340 real TurtleBot3 camera images of the AutoRace track (the spreadsheet counts 371),
  reduced from the camera stream, labelled by the class (polygons, 2 classes).
- Acquisition conditions, visible in the folder names:
  | Factor | Values |
  |---|---|
  | lights | `lights_on`, `lights_off` |
  | track shape | current AutoRace track, `circle` (circular track) |
  | support | track on the table (no tag), `ground` (on the floor) |
  | direction | normal, `inverse` (other driving direction, **so the yellow line can be on the right**) |
  | source | `bag` (rosbag recordings) |
- **Split fixed by the professor:** train / validation / test. Keep it as is, so our results can be
  compared with the other groups' methods in the same way. Counts from the assignment sheet:
  train ≈ 249, validation ≈ 61, test ≈ 61 images.
- The professor says every image is valid for training, even if it is out of focus or shows
  only part of the track.

## Labelling (agreed by the class)
- Tool: **X-AnyLabeling v4.2.0** (official GitHub release, Linux CPU build), with the
  AI-assisted **Segment Anything 2.1 (Small)** model. Output: **polygons**.
- Classes, exact spelling: `white_line`, `yellow_line`, and `track` (drivable area) if the class
  agrees to add it.
- Folder layout: create a `seg/` folder inside each image folder, then *File → Open Dir* (the
  images) and *File → Change Output Dir* (`seg/`). One JSON per image (LabelMe-style), e.g.
  `seg/000012.json` for image `000012`.
- Keys: Q = positive point, E = negative point, F = finish and give the label; D / A = next /
  previous image.
- Full guide: `Robotics Project/X-AnyLabeling_Student_Installation_and_Labeling_Manual.pdf`
  (course folder, outside the repo). The manual names a classmate to contact for help.

## Our assignment (sheet `Robotics Project/Assigned_folders.xlsx`)
| Who | Split | Folder(s) | Images |
|---|---|---|---|
| Mayet | train | `tb3_autorace_lights_off_inverse` | 22 |
| Haroon | validation | `tb3_autorace_circle_lights_off_inverse` (4), `circle_lights_on` (5), `circle_lights_on_inverse` (5), `lights_off_inverse` (6), `lights_on_inverse` (5) | 25 |

Status (28 Oct 2026): **Mayet's 22 train images done** (`seg/*.json`, 50 polygons in total,
label check passes; far thin lines added in 000021–23, the far yellow piece in 000004
redone). Haroon's 25 validation images: delivered, lines correct (some extra polygons, see "Labelled
set"). Class decision: no `track`.

## Labelled set (23 Nov 2026)
Zip `Robotics Project/turtlebot3_autorace_dataset_to_fill.zip` (kept as received), unzipped next to it
and fixed in place: `<split>/images/<folder>/*.png`, `<split>/labels/<folder>/*.json`.
**334 images, all labelled** (train 229, validation 61, test 44); **2 classes: `white_line`,
`yellow_line`** (no `track`). Line pixels: white ~1.4 %, yellow ~1.9 % of an image.

Fixes made after the review of all labels (contact sheets + colour check of every polygon):
- 39 images missing from the zip (their labels present) copied from the unlabelled set;
  38 label files moved out of `seg/` subfolders (one layout).
- Label names unified (`White_Line`, `White_line`, `white` → `white_line`; `Yellow_Line`, `Yellow` →
  `yellow_line`); `track` polygons removed (only some folders had them).
- Test split: `bag_lights_on_2/000002` and `000008` carried the labels of
  `circle_ground_lights_off/000002` / `000008` (drawn on the wrong image) → relabelled;
  `circle_ground_lights_on_inverse/000005`: the yellow polygon also covered the white line → corrected.
- Two missed line pieces at the image edge added (train `bag_lights_off/000019`,
  `circle_ground_lights_on/000017`).
- Train `lights_on_inverse` (20 images) has one-channel PNG masks instead of JSON (1 yellow, 2 white):
  used directly.
- Left as they are: some extra `white_line` polygons on an ArUco marker / wall foot in 5 validation
  folders, tiny far line pieces, distant lines labelled by some labellers only.

Our converter `prepare_dataset.py <dataset folder>` writes the training pairs to
`datasets/autorace_seg/` (not in git): `<split>/images|masks/<folder>__<n>.png` (palette PNG masks:
0 background, 1 white_line, 2 yellow_line, 255 ignore = pixels in both classes; read with PIL),
`index.csv` (conditions per image: lights, track, ground, inverse, bag; label source; class shares)
and `sheet_<split>.jpg` for checking.
With `--crop 0.5` it writes the same pairs cropped to the region of interest of the DL input to
`datasets/autorace_seg_crop/`: the bottom half of the frame, full width (800x300 here, 640x240 for our
640x480 camera), the same crop for the images and the masks; `crop.json` records it. The crop cuts
0.06 % of the label pixels on average (5.8 % at most, far line pieces only); the lines then cover
2.8 % (white) and 3.8 % (yellow) of the pixels instead of 1.4 / 1.9 %.

## Review of the images (27 Oct 2026, all 334 viewed)
- **Counts on disk:** 334 PNG, 800 × 600 (no labels at the time): train 229,
  validation 61, test 44 (the sheet's 249 / 61 / 61 were estimates). 13 folders in each split.
- **What is in them:** the real arena seen by the TB3 camera (wide angle, strong barrel
  distortion, low and level): black floor, white and yellow lane lines, black walls 0.3 m high
  with blue posts, a black **covered passage** (tunnel portal; the lines go on through it, and it
  is dark inside with a bright exit), ArUco markers on some walls, people, lab furniture, the
  bright windows above the walls (often overexposed). `circle_ground` = tape lines on the lab
  floor (grey / black tiles), with robots and furniture around.
- **Not in them:** traffic signs, traffic light, level-crossing bar, construction barriers,
  parking area or parked robot, intersection arrows. Checked by eye on all thumbnails and with
  our rule-based detectors (tuned on the simulator): they fired on 180 images, and every hit
  checked was a false alarm (red tags, lab equipment, blue posts, people).
- **So the model learns** only the lane lines: segmentation of `white_line` and `yellow_line`
  under lights on / off, glare, the dark passage, two floor types, both driving directions
  (`inverse`: yellow on the right), tight curves and lines far away, with walls, people and
  markers as distractors.
- **Our folder `train/tb3_autorace_lights_off_inverse` (22 images, 000001–000031):** yellow on the
  right; lights off but bright windows; 000004 and 000006 inside / at the covered passage (dark,
  glossy floor reflections: label the lines only, not the reflections); 000027 and 000028 with an
  ArUco marker; 000021, 000022, 000029–000031 with a person; 000014–000016 with thin lines far
  away. Easy cases: 000009–000012, 000019, 000023, 000025.

## What this means for our tasks
- **T12:** use this dataset plus our own sim images (auto-labelled from the track texture, as in
  `track_truth.py`) and arena recordings. Convert the X-AnyLabeling polygons to masks
  (`white_line`, `yellow_line`, `track`) with a small script.
- **T13:** the model must not assume that yellow is on the left (`inverse` folders). Segment the
  classes; the side logic stays in the lane-centre step. Augment brightness heavily
  (`lights_off`), and also the colours.
- **T14:** report the results on the professor's **test split** (standard comparison), per
  condition (lights on/off, circle/track, inverse), for both the classic detector (T05) and
  the deep learning one. The classic detector can be scored on these images too, once they are
  labelled.
- **T10:** the images show what the real camera sees in the arena (exposure, blur), which helps
  to tune the real profile before lab day.
