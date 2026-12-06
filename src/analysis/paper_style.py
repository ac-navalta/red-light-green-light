"""Shared display conventions for journal figures (labels and export only; never touches data).

Controller ids stay unchanged everywhere in the data; only rendered text goes through `display()`.
PDFs are written with TrueType (Type 42) embedded fonts, as IEEE PDF eXpress requires.
"""

from __future__ import annotations

import re
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

DISPLAY_NAME: dict[str, str] = {"GW_RTOS": "TRIAGE"}
_ID_RE = re.compile("|".join(re.escape(k) for k in DISPLAY_NAME))

IEEE_TEXT_WIDTH_IN = 7.16  # two-column text width
IEEE_COLUMN_WIDTH_IN = 3.5  # one-column width
MIN_FONT_PT = 8.0

PDF_RC: dict[str, object] = {"pdf.fonttype": 42, "ps.fonttype": 42}


def display(text: str) -> str:
    """Replace data ids (e.g. GW_RTOS) by their display names inside any label string."""
    return _ID_RE.sub(lambda m: DISPLAY_NAME[m.group(0)], text)


def save_pdf(fig: plt.Figure, path: Path, tight: bool = False) -> Path:
    """Vector PDF with embedded TrueType fonts and no timestamp (unchanged data gives unchanged file)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with plt.rc_context(PDF_RC):
        fig.savefig(path, format="pdf", bbox_inches="tight" if tight else None,
                    metadata={"CreationDate": None, "ModDate": None})
    return path
