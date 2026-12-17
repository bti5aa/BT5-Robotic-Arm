"""Safe, normalized single-line letter paths for the BT5 arm.

Coordinates are unit-square points (x right, y up). They are NOT robot
coordinates and must be calibrated before any hardware motion is enabled.
Each inner list is one continuous pen-down stroke; moving between lists is
a pen-up reposition that requires the arm to lift in Z.
"""

from __future__ import annotations

from typing import Iterable

# Hand-authored paths in a normalized 0..1 drawing cell.
LETTER_STROKES = {
    "Y": [
        [(0.08, 0.92), (0.50, 0.52), (0.92, 0.92)],
        [(0.50, 0.52), (0.50, 0.08)],
    ],
    "M": [
        [(0.08, 0.08), (0.08, 0.92), (0.50, 0.48),
         (0.92, 0.92), (0.92, 0.08)],
    ],
    "J": [
        [(0.18, 0.92), (0.88, 0.92), (0.88, 0.28),
         (0.84, 0.16), (0.72, 0.08), (0.48, 0.08),
         (0.28, 0.16), (0.18, 0.32)],
    ],
    "S": [
        [(0.88, 0.82), (0.74, 0.94), (0.42, 0.94),
         (0.18, 0.78), (0.18, 0.62), (0.34, 0.52),
         (0.72, 0.46), (0.88, 0.34), (0.82, 0.18),
         (0.62, 0.08), (0.30, 0.08), (0.12, 0.20)],
    ],
    "H": [
        [(0.12, 0.08), (0.12, 0.92)],
        [(0.88, 0.08), (0.88, 0.92)],
        [(0.12, 0.50), (0.88, 0.50)],
    ],
}


def validate_text(text: str) -> str:
    """Return normalized text or raise ValueError for unsupported characters."""
    normalized = "".join(text.upper().split())
    unsupported = sorted(set(normalized) - set(LETTER_STROKES))
    if unsupported:
        raise ValueError(
            "Only these letters are supported: Y, M, J, S, H. "
            f"Unsupported: {', '.join(unsupported)}"
        )
    if not normalized:
        raise ValueError("Enter at least one letter: Y, M, J, S, or H.")
    return normalized


def generate_strokes(
    text: str,
    letter_width: float = 20.0,
    letter_height: float = 30.0,
    spacing: float = 8.0,
    origin_x: float = 0.0,
    origin_y: float = 0.0,
) -> list[list[tuple[float, float]]]:
    """Generate 2-D drawing strokes in millimetres, not robot-frame poses.

    Each returned list is one pen-down stroke. Separate lists require a
    pen-up/lift move before repositioning to the next stroke.
    """
    if letter_width <= 0 or letter_height <= 0 or spacing < 0:
        raise ValueError("Letter dimensions must be positive and spacing non-negative.")

    normalized = validate_text(text)
    result = []
    for index, char in enumerate(normalized):
        x_offset = origin_x + index * (letter_width + spacing)
        for stroke in LETTER_STROKES[char]:
            result.append([
                (
                    round(x_offset + x * letter_width, 3),
                    round(origin_y + y * letter_height, 3),
                )
                for x, y in stroke
            ])
    return result


def flatten_strokes(strokes: Iterable[Iterable[tuple[float, float]]]):
    """Yield (x_mm, y_mm, pen_down); pen_down=False marks stroke changes."""
    first_stroke = True
    for stroke in strokes:
        points = list(stroke)
        if not points:
            continue
        if not first_stroke:
            yield (points[0][0], points[0][1], False)
        for x, y in points:
            yield (x, y, True)
        first_stroke = False
