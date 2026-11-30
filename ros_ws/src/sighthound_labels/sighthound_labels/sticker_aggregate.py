"""Combines a ladder's frames into the sticker's due month, year and next date."""

from __future__ import annotations

from typing import TYPE_CHECKING

from sighthound_labels.fields import FieldValue

if TYPE_CHECKING:
    from sighthound_labels.sticker import StickerReading


def aggregate(readings: list[tuple[str, StickerReading]]) -> dict[str, FieldValue]:
    """Combine a ladder's frames into the fields `due_month`, `due_year` and `next_due`.

    The month is confirmed when two frames agree and none ties it, single when one frame read it,
    a conflict when the frames' months tie. The year votes come from the digits (per frame) and the
    colour: confirmed when digits and colour agree or two frames' digits agree, a conflict when
    the sources disagree. `next_due` ("MM/YYYY") appears only from a month and a year that are not
    in conflict.

    Args:
        readings: (frame id, reading) for every frame with a disc.
    """

    def vote(votes: dict[int, list[str]]) -> tuple[int | None, bool, list[int]]:
        ranked = sorted(votes.items(), key=lambda kv: (-len(kv[1]), kv[0]))
        if not ranked:
            return None, False, []
        tied = len(ranked) > 1 and len(ranked[0][1]) == len(ranked[1][1])
        return ranked[0][0], tied, [v for v, _ in ranked[1:]]

    months: dict[int, list[str]] = {}
    digits: dict[int, list[str]] = {}
    colours: dict[int, list[str]] = {}
    for frame, r in readings:
        for table, value in ((months, r.month), (digits, r.year_digits), (colours, r.year_colour)):
            if value is not None:
                table.setdefault(value, []).append(frame)
    out: dict[str, FieldValue] = {}
    month_val: int | None = None
    month_status = ''
    if months:
        top, tied, others = vote(months)
        if tied:
            out['due_month'] = FieldValue(
                value=' / '.join(str(m) for m in sorted(months)),
                status='conflict',
                sources=['sticker-gap'],
                evidence=sorted({f for v in months.values() for f in v}),
            )
        else:
            month_val = top
            month_status = 'confirmed' if len(months[top]) >= 2 else 'single'
            out['due_month'] = FieldValue(
                value=str(top),
                status=month_status,
                sources=['sticker-gap'],
                evidence=months[top],
                others=[str(o) for o in others],
            )
    year_val: int | None = None
    year_status = ''
    d_top, d_tied, d_others = vote(digits)
    c_top, c_tied, c_others = vote(colours)
    if digits or colours:
        sources: list[str] = []
        evidence: list[str] = []
        conflict = d_tied or c_tied or (d_top is not None and c_top is not None and d_top != c_top)
        if d_top is not None and not d_tied:
            sources.append('sticker-digits')
            evidence += digits[d_top]
        if c_top is not None and not c_tied:
            sources.append('sticker-colour')
            evidence += [f for f in colours[c_top] if f not in evidence]
        if conflict:
            values = sorted({*digits, *colours})
            out['due_year'] = FieldValue(
                value=' / '.join(str(v) for v in values),
                status='conflict',
                sources=['sticker-digits'] * bool(digits) + ['sticker-colour'] * bool(colours),
                evidence=sorted({f for t in (digits, colours) for v in t.values() for f in v}),
            )
        else:
            year_val = d_top if d_top is not None else c_top
            digit_frames = len(digits.get(year_val, []))
            agreed = 'sticker-digits' in sources and 'sticker-colour' in sources
            year_status = 'confirmed' if agreed or digit_frames >= 2 else 'single'
            out['due_year'] = FieldValue(
                value=str(year_val),
                status=year_status,
                sources=sources,
                evidence=evidence,
                others=[str(o) for o in d_others + c_others],
            )
    if month_val is not None and year_val is not None:
        status = 'confirmed' if month_status == year_status == 'confirmed' else 'single'
        out['next_due'] = FieldValue(
            value=f'{month_val:02d}/{year_val}',
            status=status,
            sources=sorted({*out['due_month'].sources, *out['due_year'].sources}),
            evidence=sorted({*out['due_month'].evidence, *out['due_year'].evidence}),
        )
    return out
