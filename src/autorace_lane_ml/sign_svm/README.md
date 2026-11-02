# Sign classifier with learning (moved out of Part I)

HOG + colour-layout features with an OpenCV SVM, trained on warped sign templates, sim crops
and non-sign negatives. Written in T08.1, then **removed from Part I** (25 Oct 2026): Part I
uses only hand-written algorithms, and learning belongs to Part II. Kept here as a possible
Part II comparison. It is not built or used by any package.

Result in T08.1 (sim test sets, 344 images): recall 0.85 (0.92 at 0.4–1.0 m), precision 0.99.
To use it again, it needs `autorace_missions.signs.candidates` and the templates in
`autorace_missions/templates/sim`; `negatives/` holds the lamp and bar textures.
