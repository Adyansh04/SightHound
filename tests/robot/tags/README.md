# Tags for the venue's ladders

One printed tag per ladder, after the labels on nesseler's ladders (`data/nesseler-data`): the
round inspection sticker (a ring of months around the year, the due month cut away), the site's
number as nesseler writes it ("Nr. 1") and an EAN-13 of that number. Our label reader
(`sighthound_labels`) reads all three: the number by OCR, the barcode with zxing-cpp, the sticker
by its geometry.

## Printing

`assets/markers/make.py` writes the sheet beside the simulator's textures:

```bash
python3 assets/markers/make.py data/assets/labels
```

Print `data/assets/labels/print_tags.pdf` on A4 landscape at **100 % (actual size)**, never "fit
to page", then check that the bar at the top measures 100 mm. Cut along the grey outlines. Plain
paper with clear tape over it works; matt sticker paper is better (no glare on the barcode).

## Where each tag goes

Centred along the front face of one step or rung, about 0.4 to 0.7 m up, on the side the robot
inspects from:

| Tag | Ladder | Place | Strip |
|---|---|---|---|
| Nr. 1 | Layher step ladder | front of the 3rd step from the bottom (0.67 m up), one climbing side | 285 x 34 mm |
| Nr. 2 | HACA combination ladder, as an A-frame | front of the 3rd rung of the wide base section (0.70 m up), outer side | 285 x 42 mm |
| Nr. 3 | Two-step ladder | front of the top step (0.43 m up), its inspection side | 285 x 31 mm |

Why a step's front:
- A ladder falls over about its front-to-back axis, so a face that looks along that axis still
  faces sideways when the ladder lies on its side. The label view (`ladder_index.yaml`,
  `label_gap_m`) can then stand in front of the tag in both cases. A tag on a stile's side, where
  the makers put theirs, faces the ceiling or the floor once the ladder has fallen.
- The strip fits the step's face: the heights above are the faces' heights less a few millimetres.
- It is not a fiducial and not where labels usually sit: our pipeline finds it because the
  ladder's model names the spot (`label_at` in `assets/ladders/build.py`), not because it stands
  out.

## Type plates

Page 2 of the sheet holds the makers' type plates after nesseler's photos, for the stiles' outer
faces where makers put theirs: Layher's orange label on the Layher ladder (its real article,
1041.007), and the white plate under the maker's name on the others. Fields we do not know (the
HACA's and the two-step's article numbers) are left off rather than made up. The plates are for
the protocol's master data and for people; the robot is sent to the strip, which a fallen ladder
still shows.

## Read where

| Part | Size | In the label view (D455, 643 px, 0.5 m) | Reader needs |
|---|---|---|---|
| "Nr. N" | 18 to 25 mm tall | about 20 px | 20 px (`min_text_px`) |
| EAN-13 | 1.6 mm modules | about 2 px a module | 1.6 px (zxing-cpp) |
| Sticker | 27 to 38 mm | 35 to 49 px | 28 px for the month |

A low tag (a fallen ladder's, or the two-step's) is looked at nose down
(`label_look_down_below_m`), where the D455 sees it.
