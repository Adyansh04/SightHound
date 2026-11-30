"""The ladder-label fields in text that OCR or a model read, and how several readings agree.

A reading is one source's text (an OCR engine, a barcode, a model) from one frame; `parse` turns its
lines into fields of nesseler's control sheet (data/nesseler-data), and `agree` decides each field's
status: confirmed when two independent sources give the same value, single when only one does,
conflict when they differ (every value kept for a person). A label only ever informs the verdict.
"""

from __future__ import annotations

import difflib
import re
from dataclasses import dataclass, field

#: Ladder makers whose names appear on labels, as printed: matched case-insensitively.
MAKERS = (
    'Layher',
    'euroline',
    'Hymer',
    'Zarges',
    'Krause',
    'Günzburger',
    'Hailo',
    'Werner',
    'Little Giant',
    'Svelt',
    'Facal',
    'Altrex',
)

#: How alike an OCR'd word and a maker's name must be to count as it (difflib's ratio): one slip
#: in six letters ("Lavher") passes at 0.83, a different word of five ("Hallo", "Hailo") does not.
MAKER_LIKENESS = 0.83

#: Words of a ladder's type on a label, longest first, to the form's type ids (form.toml).
TYPES = (
    ('stufenstehleiter', 'stehleiter'),
    ('stufenanlegeleiter', 'anlegeleiter'),
    ('sprossenstehleiter', 'stehleiter'),
    ('sprossenanlegeleiter', 'anlegeleiter'),
    ('mehrzweckleiter', 'mehrzweckleiter'),
    ('doppelleiter', 'stehleiter'),
    ('schiebeleiter', 'schiebeleiter'),
    ('seilzugleiter', 'seilzugleiter'),
    ('podestleiter', 'podestleiter'),
    ('steckleiter', 'steckleiter'),
    ('stehleiter', 'stehleiter'),
    ('anlegeleiter', 'anlegeleiter'),
    ('tritt', 'tritt'),
)

#: Material words to the form's material ids.
MATERIALS = (
    ('alu', 'aluminium'),
    ('aluminium', 'aluminium'),
    ('gfk', 'kunststoff'),
    ('kunststoff', 'kunststoff'),
    ('fiberglas', 'kunststoff'),
    ('edelstahl', 'edelstahl'),
    ('stahl', 'stahl'),
    ('holz', 'holz'),
)

# "Stufen 8", "Stufen Anzahl 10" (Layher's table), "Anzahl der Sprossen: 12", "8 Stufen".
_STEPS = re.compile(
    r'(?:anzahl\s*(?:der\s*)?)?(?:stufen|sprossen)(?:\s*anzahl)?\s*:?\s*(\d{1,2})\b'
    r'|\b(\d{1,2})\s*(?:stufen|sprossen)\b',
    re.IGNORECASE,
)
# OCR often drops the umlaut: "Leiternlange 2,65 m".
_LENGTH = re.compile(r'l(?:ä|ae|a)nge\D{0,12}(\d{1,2}[.,]\d{1,2})\s*m', re.IGNORECASE)
_SERIAL = re.compile(r'serien\s*-?\s*nr\.?\s*:?\s*(\d{4,10})', re.IGNORECASE)
# A handwritten "Nr. 1" often reads "Nt. 1".
_INVENTORY = re.compile(r'\bn[rt]\.?\s*(\d{1,4})\b', re.IGNORECASE)
_LAYHER_ARTICLE = re.compile(r'\b(\d{4}\.\d{3})\b')
_ARTICLE_AFTER_TYPE = re.compile(r'leiter\s+(\d{6,8})\b', re.IGNORECASE)
_BOUGHT = re.compile(r'kaufdatum\s*:?\s*(\d{1,2}[./]\d{1,2}[./]\d{2,4})', re.IGNORECASE)


@dataclass(frozen=True, slots=True)
class Reading:
    """One source's text from one frame.

    Args:
        source: What read it: an OCR engine (`rapidocr`, `tesseract`), `barcode` or `model`.
        lines: The text, line by line.
        frame: The evidence id of the frame it was read in.
    """

    source: str
    lines: tuple[str, ...]
    frame: str


@dataclass(slots=True)
class FieldValue:
    """A field as the label reading reports it (`label.json`, read by NervROS's form).

    Args:
        value: The value, or every value read when the sources disagree.
        status: `confirmed`, `single` or `conflict`.
        sources: The sources that read it.
        evidence: The frames it was read in.
        others: Values a single source read against a confirmed value, kept for a person.
    """

    value: str
    status: str
    sources: list[str] = field(default_factory=list)
    evidence: list[str] = field(default_factory=list)
    others: list[str] = field(default_factory=list)


def ean13_valid(digits: str) -> bool:
    """Return whether `digits` is an EAN-13 with a correct check digit."""
    if len(digits) != 13 or not digits.isdigit():
        return False
    total = sum(int(d) * (3 if i % 2 else 1) for i, d in enumerate(digits[:12]))
    return (10 - total % 10) % 10 == int(digits[12])


def parse(lines: tuple[str, ...] | list[str]) -> dict[str, str]:
    """Return the fields a label's text names, by the form's field ids.

    Values are normalised so that two sources compare: makers as listed, numbers without spaces,
    lengths with a decimal point and the unit (`2.05 m`), types and materials as the form's ids.

    Args:
        lines: The text, line by line, as one source read it.
    """
    text = ' '.join(lines)
    low = text.lower()
    found: dict[str, str] = {}
    for maker in MAKERS:
        if maker.lower() in low:
            found['maker'] = maker
            break
    else:
        # OCR often misreads one letter of a printed name.
        names = {m.lower(): m for m in MAKERS if len(m) >= 5}
        for word in re.findall(r'[a-zäöüß]{5,}', low):
            close = difflib.get_close_matches(word, names, n=1, cutoff=MAKER_LIKENESS)
            if close:
                found['maker'] = names[close[0]]
                break
    for word, type_id in TYPES:
        if word in low.replace('-', '').replace(' ', ''):
            found['type'] = type_id
            break
    for word, material in MATERIALS:
        if re.search(rf'\b{word}', low):
            found['material'] = material
            break
    if m := _STEPS.search(text):
        found['steps'] = m.group(1) or m.group(2)
    if m := _LENGTH.search(text):
        found['length'] = f'{m.group(1).replace(",", ".")} m'
    if m := _SERIAL.search(text):
        found['serial'] = m.group(1)
    if m := _LAYHER_ARTICLE.search(text):
        found['article'] = m.group(1)
    elif m := _ARTICLE_AFTER_TYPE.search(text):
        found['article'] = m.group(1)
    if m := _BOUGHT.search(text):
        found['bought'] = m.group(1)
    # A site's own number: "Nr. 1" written on the rail; not the serial's "Serien-Nr.".
    for m in _INVENTORY.finditer(text):
        before = low[max(0, m.start() - 8) : m.start()]
        if 'serien' not in before:
            found['inventory'] = m.group(1)
            break
    return found


def agree(
    readings: list[Reading], barcodes: list[tuple[str, str]] | None = None
) -> dict[str, FieldValue]:
    """Return each field's value and status over every source's readings.

    A field is confirmed when two different sources give the same value, single when one source
    alone read it, a conflict when sources give different values: then every value is kept, most
    often read first, for a person. A disagreement is settled for the value the review's model read
    with an OCR engine or the barcode when every other value has a single source: the model makes
    the call only where the code agrees with it.

    Args:
        readings: Every source's text, frame by frame.
        barcodes: Decoded barcodes as (text, frame); a valid EAN-13 becomes the `ean` field.
    """
    # value -> (sources, frames), per field.
    votes: dict[str, dict[str, tuple[set[str], list[str]]]] = {}
    for r in readings:
        for name, value in parse(r.lines).items():
            sources, frames = votes.setdefault(name, {}).setdefault(value, (set(), []))
            sources.add(r.source)
            if r.frame not in frames:
                frames.append(r.frame)
    for text, frame in barcodes or []:
        if ean13_valid(text):
            sources, frames = votes.setdefault('ean', {}).setdefault(text, (set(), []))
            sources.add('barcode')
            if frame not in frames:
                frames.append(frame)
    out: dict[str, FieldValue] = {}
    for name, values in votes.items():
        ranked = sorted(values.items(), key=lambda kv: (-len(kv[1][0]), -len(kv[1][1]), kv[0]))
        top_sources = ranked[0][1][0]
        settled = (
            len(ranked) > 1
            and 'model' in top_sources
            and len(top_sources) > 1
            and all(len(srcs) == 1 for _, (srcs, _) in ranked[1:])
        )
        if settled:
            value, (sources, frames) = ranked[0]
            out[name] = FieldValue(
                value=value,
                status='confirmed',
                sources=sorted(sources),
                evidence=frames,
                others=[v for v, _ in ranked[1:]],
            )
            continue
        if len(ranked) > 1:
            out[name] = FieldValue(
                value=' / '.join(v for v, _ in ranked),
                status='conflict',
                sources=sorted({s for _, (srcs, _) in ranked for s in srcs}),
                evidence=[f for _, (_, frames) in ranked for f in frames],
            )
            continue
        value, (sources, frames) = ranked[0]
        out[name] = FieldValue(
            value=value,
            status='confirmed' if len(sources) > 1 else 'single',
            sources=sorted(sources),
            evidence=frames,
        )
    return out
