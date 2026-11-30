"""One call to the `tesseract` binary, shared by the text reader and the sticker's year digits."""

from __future__ import annotations

import subprocess

import cv2
import numpy as np

#: The seconds one Tesseract call may take.
TIMEOUT_S = 10


class TesseractError(RuntimeError):
    """Tesseract could not run: no binary, a timeout, or a non-zero exit (no language data)."""


def read_words(
    image: np.ndarray, lang: str, whitelist: str | None = None
) -> list[tuple[str, float]]:
    """Return the words Tesseract reads in one line of text and their confidences, 0 to 100.

    Args:
        image: The line, grey or BGR.
        lang: Tesseract's language model.
        whitelist: The only characters it may read, or None.

    Raises:
        TesseractError: When Tesseract does not run or exits with an error.
    """
    ok, png = cv2.imencode('.png', image)
    if not ok:
        raise TesseractError('could not encode the image')
    cmd = ['tesseract', 'stdin', 'stdout', '-l', lang, '--psm', '7']
    if whitelist is not None:
        cmd += ['-c', f'tessedit_char_whitelist={whitelist}']
    try:
        done = subprocess.run(
            cmd + ['tsv'], input=png.tobytes(), capture_output=True, timeout=TIMEOUT_S, check=False
        )
    except (FileNotFoundError, subprocess.TimeoutExpired) as error:
        raise TesseractError(f'tesseract did not run: {error}') from error
    if done.returncode != 0:
        message = done.stderr.decode('utf-8', 'replace').strip()
        raise TesseractError(f'tesseract exited {done.returncode}: {message}')
    words = []
    for line in done.stdout.decode('utf-8', 'replace').splitlines()[1:]:
        cols = line.split('\t')
        if len(cols) != 12 or not cols[11].strip():
            continue
        try:
            conf = float(cols[10])
        except ValueError:
            continue
        if conf >= 0:
            words.append((cols[11].strip(), conf))
    return words
