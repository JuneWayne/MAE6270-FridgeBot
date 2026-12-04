"""Validate servo commands and map WASD keys to bounded target angles."""

import re

MIN_ANGLE = 0
MAX_ANGLE = 180
STEP_DEGREES = 2


def normalize_command(text):
    """Reject malformed commands and angles outside the configured limits."""
    text = text.strip().upper()
    if text == 'X':
        return text
    match = re.fullmatch(r'([UL])\s+(\d{1,3})', text)
    if match is None:
        raise ValueError('Use U 90, L 95, or X; angles must be 0–180.')
    angle = int(match.group(2))
    if not MIN_ANGLE <= angle <= MAX_ANGLE:
        raise ValueError('Angles must be 0–180.')
    return f'{match.group(1)} {angle}'


def target_for_key(key, targets):
    """Return the axis and next angle without modifying the last targets."""
    mapping = {'w': ('U', 1), 's': ('U', -1),
               'a': ('L', -1), 'd': ('L', 1)}
    action = mapping.get(key.lower())
    if action is None:
        return None
    axis, direction = action
    requested = targets[axis] + direction * STEP_DEGREES
    angle = max(MIN_ANGLE, min(MAX_ANGLE, requested))
    return axis, angle
