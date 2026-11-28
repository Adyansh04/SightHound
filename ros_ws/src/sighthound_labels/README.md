# sighthound_labels

Reads the labels on inspected ladders: the maker, type, material, article and serial numbers,
step count, length, barcode and a handwritten inventory number, for the data page of nesseler's
control sheet (`data/nesseler-data`). Two OCR engines and a barcode reader run on every evidence
frame, and each field records which sources agree. The label only ever informs the verdict.

## Running

After an inspection, and after its review when the models' own readings should count too:

```bash
ros2 run sighthound_labels read_labels /sighthound/data/runs/<run> --object L1
```

Per object it writes, beside the frames in `evidence/<object>/`:

| File | What |
|---|---|
| `label.json` | Each field read, with its value, status and sources; NervROS's form shows it |
| `label_log.json` | Every text box each engine read, its height in pixels and whether it counted, the barcodes and the models' readings, so a run replays offline |

A field's status:

| Status | Meaning |
|---|---|
| `confirmed` | Two sources read the same value: RapidOCR, Tesseract, the barcode or the review's models |
| `single` | One source read it |
| `conflict` | Sources read different values: every value is kept for a person |

## How it reads

1. RapidOCR (PaddleOCR's PP-OCRv5 detection and Latin recognition, on ONNX Runtime) finds and reads
   every text box in the frame.
2. A box counts only when its text is at least `min_text_px` tall. Smaller text reads as not read
   rather than guessed.
3. Each counted box is cut out, scaled with Lanczos, given local contrast (CLAHE) and a mild
   sharpening, and read again by Tesseract (German) in both orientations, keeping the likelier.
4. zxing-cpp decodes barcodes; an EAN-13 counts only with a valid check digit.
5. A parser turns the text into the form's fields; the review's model readings (`verdict.json`)
   are parsed the same way.

## Parameters

`config/labels.yaml`:

| Parameter | Meaning |
|---|---|
| `min_text_px` | The least text height, px, that counts (20: what OCR reads reliably) |
| `min_score` | RapidOCR's least recognition score |
| `upscale` | The scale a box is cut out at for Tesseract |
| `clahe_clip` | CLAHE's clip limit |
| `tesseract_lang` | Tesseract's language model |
| `model_dir` | Where RapidOCR's models are kept; the first run fetches them from ModelScope |

## Tests

```bash
colcon test --packages-select sighthound_labels
```

The parser and the agreement of sources, on text from nesseler's label photos.

## Why Python

The OCR engines and the barcode reader are Python libraries, and the reader runs once per
inspected ladder, not in a loop.

## Credits

- [RapidOCR](https://github.com/RapidAI/RapidOCR) with
  [PaddleOCR's PP-OCRv5](https://github.com/PaddlePaddle/PaddleOCR) models (Apache-2.0)
- [Tesseract](https://github.com/tesseract-ocr/tesseract) (Apache-2.0)
- [zxing-cpp](https://github.com/zxing-cpp/zxing-cpp) (Apache-2.0)
