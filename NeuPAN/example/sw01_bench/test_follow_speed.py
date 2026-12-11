#!/usr/bin/env python3
"""Behaviour checks for neupan.util.follow_speed.effective_ref_speed.

Run: python3 test_follow_speed.py   (or pytest)
"""
import importlib.util
from pathlib import Path

# loaded by path: the module has no dependencies, and importing the neupan package would need torch
_spec = importlib.util.spec_from_file_location(
    "follow_speed", Path(__file__).resolve().parents[2] / "neupan" / "util" / "follow_speed.py")
_mod = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_mod)
eff = _mod.effective_ref_speed

BASE, STALE, VMIN, VMAX = 0.5, 1.5, 0.2, 0.6


def test_no_request_keeps_the_planner_speed():
    assert eff(BASE, None, None, STALE, VMIN, VMAX) == BASE


def test_a_fresh_request_is_used_and_clamped_to_the_planner_limits():
    assert eff(BASE, 0.3, 0.2, STALE, VMIN, VMAX) == 0.3
    assert eff(BASE, 0.1, 0.2, STALE, VMIN, VMAX) == VMIN          # not below the minimum
    assert eff(BASE, 0.9, 0.2, STALE, VMIN, VMAX) == VMAX          # never above max_speed


def test_a_stale_or_invalid_request_is_ignored():
    assert eff(BASE, 0.3, STALE + 0.1, STALE, VMIN, VMAX) == BASE   # the follow ended or its sender died
    assert eff(BASE, 0.3, -1.0, STALE, VMIN, VMAX) == BASE          # a timestamp from the future
    assert eff(BASE, float("nan"), 0.2, STALE, VMIN, VMAX) == BASE


def test_the_curvature_governor_still_wins_when_lower():
    assert eff(BASE, 0.5, 0.2, STALE, VMIN, VMAX, governed=0.25) == 0.25
    assert eff(BASE, 0.3, 0.2, STALE, VMIN, VMAX, governed=0.55) == 0.3
    assert eff(BASE, None, None, STALE, VMIN, VMAX, governed=0.3) == 0.3


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
