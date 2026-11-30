# sighthound_labels

Reads the labels on inspected ladders: the maker, type, material, article and serial numbers,
step count, length, barcode and a handwritten inventory number, for the data page of nesseler's
control sheet (`data/nesseler-data`). Two OCR engines and a barcode reader run on every evidence
frame, and each field records which sources agree. A separate reader finds the round inspection
sticker and gives the next inspection date. The label only ever informs the verdict.

## Running

After an inspection, and after its review when the models' own readings should count too:

```bash
ros2 run sighthound_labels read_labels /sighthound/data/runs/<run> --object L1
```

Per object it writes, beside the frames in `evidence/<object>/`:

| File | What |
|---|---|
| `label.json` | Each field read, with its value, status and sources; NervROS's form shows it |
| `label_log.json` | Every text box each engine read, its height in pixels, whether it lay on the ladder and whether it counted, the barcodes, the models' readings, and `engines`: an engine that could not run, with why (an empty object when all ran), so a run replays offline |

Both files are written in one rename, so NervROS never reads half of one. Tesseract needs the
`tesseract-ocr` and `tesseract-ocr-deu` packages (the stack image installs both); when it does not
run, the reader logs it once and records it in `engines` instead of reading no text.

A field's status:

| Status | Meaning |
|---|---|
| `confirmed` | Two sources read the same value: RapidOCR, Tesseract, the barcode or the review's models |
| `single` | One source read it |
| `conflict` | Sources read different values: every value is kept for a person |

## How it reads

1. RapidOCR (PaddleOCR's PP-OCRv5 detection and Latin recognition, on ONNX Runtime) finds and reads
   every text box in the frame.
2. A box counts only when its centre lies inside the ladder's box in the frame (the frame's
   `box_px` in `index.json`, grown by `box_margin`) and its text is at least `min_text_px` tall.
   Smaller text reads as not read rather than guessed, and a neighbour's label is not this
   ladder's. Barcodes outside the box are dropped the same way.
3. Each counted box is cut out, scaled with Lanczos, given local contrast (CLAHE) and a mild
   sharpening, and read again by Tesseract (German) in both orientations, keeping the likelier.
4. zxing-cpp decodes barcodes; an EAN-13 counts only with a valid check digit.
5. A parser turns the text into the form's fields; the review's model readings (`verdict.json`)
   are parsed the same way.

## The inspection sticker

Every ladder carries a round sticker (40 mm across): a ring of months 1 to 12 around the year, with
the due month's sector punched out. In an evidence frame it is 20 to 60 px across, too small for
the month numbers, so `sighthound_labels/sticker.py` reads it geometrically:

1. The year-coloured centre is found as a saturated round blob; a ring, light-band, coloured-centre
   profile check keeps only real stickers. The blob's shape undoes perspective squash.
2. The punched sector is the 30 degree window of the month band that is least paper-like. Its angle
   against "up" gives the month. The search region and "up" come from the frame's `index.json`:
   the ladder's box in the frame (`box_px`) and the world's up vector projected into the image. A
   frame with no box is not searched. On a ladder flagged `lying` world up says nothing of the
   sticker's up and the rail's two directions cannot be told apart, so no month and no digits are
   read; only the ring colour is.
3. A rail leans 10 to 15 degrees from up, so the straight edges around the disc give the rail's
   direction, which is taken as the sticker's up when it lies within 30 degrees of the projected
   up. Without clear edges, a gap within `up_uncertainty_deg` of a sector boundary gives no month.
4. The year is read from the centre digits (Tesseract, digits only) on discs 48 px or wider, and
   from the ring colour through the table `year_colours`. The venue's colours are unknown: the
   table ships empty, so the year comes from the digits alone; a simulator run fills it from its
   own config.
5. Frames combine per ladder. A month is `confirmed` when two frames agree, `single` with one, and
   `conflict` when they tie. A year is `confirmed` when digits and colour agree or two frames' digits
   agree, and `conflict` when sources differ. `next_due` (`MM/YYYY`) appears only from a month and
   a year that are not in conflict, so a year from the colour alone gives a `single` date.

A value that is not clear is not returned. `label.json` gains `due_month`, `due_year` and
`next_due` (sources `sticker-gap`, `sticker-digits`, `sticker-colour`); `label_log.json` keeps per
frame the disc's centre and radius, the gap angle and its depth, the rail direction, the digits
and why a part was not read.

The sticker code is split by step: `sticker_discs.py` (finding discs), `sticker_month.py` (gap and
rail), `sticker_year.py` (digits and colour), `sticker_geometry.py` (region and up),
`sticker_aggregate.py` (the frames of a ladder), with `sticker.py` as the entry point and
`tesseract.py` as the one call to the binary.

Not handled: stickers without a saturated year colour (white or grey), layouts other than the
simulator's (the real one has the year at the bottom and a logo in the centre), a sticker more
than 30 degrees off the rail, and discs under about 25 px across.

## Parameters

`config/labels.yaml`:

| Parameter | Meaning |
|---|---|
| `min_text_px` | The least text height, px, that counts (20: what OCR reads reliably) |
| `min_score` | RapidOCR's least recognition score |
| `upscale` | The scale a box is cut out at for Tesseract |
| `clahe_clip` | CLAHE's clip limit |
| `box_margin` | The share of the ladder's box a text box or barcode may lie outside it and still count |
| `tesseract_lang` | Tesseract's language model |
| `model_dir` | Where RapidOCR's models are kept; the first run fetches them from ModelScope |
| `sticker` | The sticker reader's thresholds, each with how it was tuned, and `year_colours` (empty: the venue's colours are unknown) |

## Tests

```bash
colcon test --packages-select sighthound_labels
```

The parser and the agreement of sources, on text from nesseler's label photos; the sticker reader
on synthetic stickers 20 to 140 px across, turned, squashed, blurred, noisy and JPEG-compressed
(no wrong month or year allowed), and the combination of frames.

## Why Python

The OCR engines and the barcode reader are Python libraries, and the reader runs once per
inspected ladder, not in a loop. The sticker reader is Python with it: it runs in the same offline
pass, on a few small crops per frame (about 0.1 s a frame), and shares its settings and logs with
the text reader; a C++ port would gain nothing the pass is waiting for.

## Credits

- [RapidOCR](https://github.com/RapidAI/RapidOCR) with
  [PaddleOCR's PP-OCRv5](https://github.com/PaddlePaddle/PaddleOCR) models (Apache-2.0)
- [Tesseract](https://github.com/tesseract-ocr/tesseract) (Apache-2.0)
- [zxing-cpp](https://github.com/zxing-cpp/zxing-cpp) (Apache-2.0)
