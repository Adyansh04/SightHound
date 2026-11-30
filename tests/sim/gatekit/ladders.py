"""How a simulated ladder stands, read from the truth the simulator publishes."""

from __future__ import annotations


def is_lying(ladder: dict) -> bool:
    """Return whether a truth entry's ladder has fallen: it has no climbing side (`face_deg`); an
    entry without the key counts as fallen, so a verdict never reads safer than it is."""
    return ladder.get('face_deg') is None


def category(ladder: dict) -> str:
    """Return how a truth entry's ladder stands: lying, folded, leaning or standing.

    Lying comes from the ladder's pose; the rest from its world entry's placement text.
    """
    if is_lying(ladder):
        return 'lying'
    text = ladder['placement'].lower()
    if 'folded' in text:
        return 'folded'
    if any(word in text for word in ('leaning', 'against')):
        return 'leaning'
    return 'standing'
