"""Smoke-import the published competition diagnostics package.

`terrain_nav/diagnostics/competition/` is the tracked copy of the isolated
controller chain used by `REPRODUCE.md`; these tests fail fast if a rename or
import-prefix change breaks the package.
"""

import importlib

MODULES = (
    "audit_stair_roundtrip_phase1",
    "audit_stair_second_tread",
    "audit_stair_front_entry",
    "audit_stair_static_stances",
    "audit_stair_rear_swing_dynamics",
    "stair_support_allocator",
    "audit_stair_measured_support",
    "audit_competition_platform",
    "audit_competition_platform_center",
    "audit_competition_platform_turn",
    "audit_competition_wood_descent",
    "run_holdout_20_full",
)


def test_diagnostics_modules_import():
    for name in MODULES:
        importlib.import_module(f"terrain_nav.diagnostics.competition.{name}")


def test_entry_points_exist():
    from terrain_nav.diagnostics.competition.audit_competition_platform_center import center
    from terrain_nav.diagnostics.competition.audit_competition_platform_turn import turn_from_state
    from terrain_nav.diagnostics.competition.audit_competition_wood_descent import descend
    from terrain_nav.diagnostics.competition.audit_stair_roundtrip_phase1 import first_descent

    for function in (center, turn_from_state, descend, first_descent):
        assert callable(function)
