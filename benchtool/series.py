"""Pure delta and rollover math for cumulative counter series."""

from __future__ import annotations

_U32_MAX = (1 << 32) - 1
_U32_ROLLOVER_HIGH_WATER = 0xF0000000
_U32_ROLLOVER_LOW_WATER = 0x0FFFFFFF


def _reset_aware_delta(
    samples: list[dict], excluded: set[str] | frozenset[str] = frozenset()
) -> tuple[dict[str, int], dict[str, int]]:
    """Sum cumulative-counter increments without spanning counter resets."""
    if len(samples) < 2:
        return {}, {}
    out: dict[str, int] = {}
    resets: dict[str, int] = {}
    keys = set.union(*(set(sample) for sample in samples)) - excluded
    for key in sorted(keys):
        try:
            values = [int(sample[key]) for sample in samples if key in sample]
        except (TypeError, ValueError):
            continue
        if len(values) < 2:
            continue
        total = 0
        reset_count = 0
        for previous, current in zip(values, values[1:]):
            if current >= previous:
                total += current - previous
            else:
                # The new epoch starts at zero; count only its observed value.
                total += current
                reset_count += 1
        out[key] = total
        if reset_count:
            resets[key] = reset_count
    return out, resets


def _rate_per_min(value: int | None, duration_s: int) -> float | None:
    if value is None or duration_s <= 0:
        return None
    return round((value * 60.0) / float(duration_s), 2)


def _pct(numerator: float, denominator: float) -> float | None:
    """Safe percentage: returns None when denominator is non-positive."""
    try:
        d = float(denominator)
        return round(float(numerator) * 100.0 / d, 2) if d > 0 else None
    except (TypeError, ValueError, ZeroDivisionError):
        return None
