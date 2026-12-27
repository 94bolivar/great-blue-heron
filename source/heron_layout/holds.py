"""Project holds, independent of all input data (design/ADJUDICATION.md K2).

Lifting a hold needs a new dated user decision in requirements/06-decisions.md
and an edit to PROJECT_HOLDS that cites it. There is deliberately no argument,
flag, file or environment variable that can clear one.
"""

from __future__ import annotations

from typing import Final

from .model import ApprovalError

# No hold stands. dt6_pin6 was lifted on 26 Dec 2026 by the user's decision D-20: the cavity is empty and plugged.
PROJECT_HOLDS: Final[tuple[str, ...]] = ()


def require_clear() -> None:
    """Raise ApprovalError while any project hold stands."""
    if PROJECT_HOLDS:
        raise ApprovalError(f"project hold: {', '.join(PROJECT_HOLDS)}")
