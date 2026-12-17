#!/usr/bin/env python3
"""Print a dry-run preview of the requested letter strokes."""

import argparse
import json

from arm_drawing.letter_paths import generate_strokes, validate_text


def main(args=None):
    parser = argparse.ArgumentParser(
        description="Preview Y/M/J/S/H drawing paths (dry-run; no robot commands)."
    )
    parser.add_argument("text", help="A sequence containing only Y, M, J, S, H")
    parser.add_argument("--width", type=float, default=20.0, help="Letter width in mm")
    parser.add_argument("--height", type=float, default=30.0, help="Letter height in mm")
    parser.add_argument("--spacing", type=float, default=8.0, help="Spacing in mm")
    parsed = parser.parse_args(args)

    text = validate_text(parsed.text)
    strokes = generate_strokes(
        text,
        letter_width=parsed.width,
        letter_height=parsed.height,
        spacing=parsed.spacing,
    )
    output = {
        "mode": "DRY_RUN_ONLY",
        "text": text,
        "units": "millimetres in a 2-D drawing plane; not robot coordinates",
        "stroke_count": len(strokes),
        "strokes": [
            {"pen_down": True, "points_xy_mm": stroke}
            for stroke in strokes
        ],
        "safety_note": (
            "No robot motion is sent. Calibrate the paper plane, tool tip, "
            "workspace and joint limits before hardware integration."
        ),
    }
    print(json.dumps(output, indent=2))


if __name__ == "__main__":
    main()
