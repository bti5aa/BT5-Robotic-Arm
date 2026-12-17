import pytest

from arm_drawing.letter_paths import generate_strokes, validate_text


def test_supported_letters_are_generated():
    strokes = generate_strokes("YMJSH")
    assert len(strokes) > 0
    assert all(len(stroke) >= 2 for stroke in strokes)


def test_text_is_case_insensitive_and_ignores_spaces():
    assert validate_text("y m j s h") == "YMJSH"


def test_unsupported_letter_is_rejected():
    with pytest.raises(ValueError):
        generate_strokes("HELLO")


def test_dimensions_and_spacing_are_applied():
    strokes = generate_strokes("Y", letter_width=20, letter_height=30, spacing=5)
    all_points = [point for stroke in strokes for point in stroke]
    assert max(x for x, _ in all_points) == pytest.approx(18.4)
    assert max(y for _, y in all_points) == pytest.approx(27.6)


def test_invalid_dimensions_are_rejected():
    with pytest.raises(ValueError):
        generate_strokes("Y", letter_width=0)
