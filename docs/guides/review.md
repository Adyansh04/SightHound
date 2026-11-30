# The review: from photos to a verdict


The review is NervROS's generic `review` module (Rust), set up for ladders in
`sighthound_bringup/config/nervros/review/`: the checklist after DGUV Information 208-016 (17
items, 12 of them mandatory), the rules, the prompts and the inspection form. It starts when a
ladder's inspection ends.

![The review of one ladder: the photos split into two image sets, an overview and a screening of each height band by gpt-6.2-sol with closer looks at crops, a confirmation by gpt-6.1-terra, then fixed rules; the verdict feeds verdict.json, the protocol and the site report, and the label reader fills the protocol](../media/review.svg)

| Step | Model | Asks and returns |
|---|---|---|
| Overview | `gpt-6.2-sol` | Per image set: the ladder type (Stehleiter, Anlegeleiter, ...) and any text in view |
| Screen each band | `gpt-6.2-sol` | Bottom, middle and top, set A and set B apart: each checklist item of that band as `ok`, `defect`, `cannot_see` or `not_applicable`, with a confidence, the images that show it and a region |
| Look closer | `gpt-6.2-sol` | The crops the model asked for, at most 3 turns and 8 crops per ladder |
| Confirm | `gpt-6.1-terra` | Only when no defect was found: the type and the mandatory items over up to 6 photos; a defect only this model sees is asked again on each set |
| Rules | none | Code: a pure function of the answers, below |
| Label | none | After the verdict: OCR (RapidOCR, Tesseract), EAN barcodes and the round inspection sticker; fills the form, never decides |

- Both models are OpenAI's (`sighthound_bringup/config/nervros/models.toml`), and no model sits in both chains. The
  models only describe what they see: every answer is JSON checked against a schema, and an
  unusable reply is asked once more with the reason.
- Limits: 30 calls and 0.50 USD per ladder. Items left unanswered at a limit keep the ladder at
  NEEDS_REVIEW.
- Every call is logged in `review/<id>/calls/` (prompt, image hashes, raw reply, tokens, cost):
  `nervros-cli review --replay` re-runs a review offline, without the network.

![The rules: each checklist item is DEFECT, OK or UNCERTAIN; any defect or a ladder on the floor makes FAIL, every mandatory item OK with the type confirmed makes PASS, anything else NEEDS_REVIEW; the inspection form turns these into take out of use, repair, a competent person's check, or fit for use](../media/verdict.svg)

What a review writes, per run in `data/runs/<run>/review/`:

- `<id>/verdict.json`: the verdict and the operator's final word, the agreed type, every checklist
  item's state with its reason, confidence, models and evidence photo ids, the conditions a PASS
  still lacks, and the hashes of the checklist, rules and prompt it ran with.
- `site.json`: every ladder with its verdict, pose, size and defects, FAIL first; a ladder found
  but never inspected is NEEDS_REVIEW.
- The protocol: nesseler's inspection form (after BGI 694) per ladder, in German and English, as
  HTML and PDF, each row marked in order, defect, could not be judged, by hand or not applicable,
  sealed by `evidence.sha256`.
- Live: verdicts on `/inspection/verdicts`, pins on `/inspection/markers` (red, amber, green), and
  the review window and site report in the NervROS app.

```json
{
  "object": "L2",
  "outcome": {
    "verdict": "FAIL",
    "agreed_type": "stehleiter",
    "criteria": [
      {"item": "rungs", "state": "DEFECT", "confidence": 0.857, "models": ["gpt-6.2-sol"],
       "evidence": ["L2-001", "L2-002", "L2-003", "L2-004"],
       "reason": "On the left-hand climbing face, two rungs are visible from the bottom, followed by a gap about twice the normal rung spacing."},
      {"item": "stiles", "state": "UNCERTAIN", "reason": "gpt-6.2-sol was only medium sure"}
    ]
  },
  "calls": 16,
  "usd": 0.337
}
```

## The review offline

On a saved run (`data/runs/<run>`, as the evidence recorder wrote it), in the stack container. It
needs the OpenAI key for a fresh review; `--replay` needs no network:

```bash
nervros-cli --profile ros_ws/src/sighthound_bringup/config/nervros/nervros.toml review data/runs/<run> --object L3
nervros-cli --profile ros_ws/src/sighthound_bringup/config/nervros/nervros.toml review data/runs/<run> --replay
nervros-cli --profile ros_ws/src/sighthound_bringup/config/nervros/nervros.toml review data/runs/<run> --export --lang de
nervros-cli --profile ros_ws/src/sighthound_bringup/config/nervros/nervros.toml review data/runs/<run> --export --lang en
```

`--replay` re-runs the verdict rules from each call's log. `--export` writes one printable sheet
per ladder to `<run>/review/protocol-de/` (or `protocol-en/`) and seals the evidence in
`review/evidence.sha256`; `--verify` names any file changed since. A verdict is PASS, FAIL or
NEEDS_REVIEW, and anything uncertain is NEEDS_REVIEW.
