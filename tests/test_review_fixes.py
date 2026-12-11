"""Regression tests for the turnback.voloaltro.tech review fixes.

Covers: (1) the LEFT/RIGHT "into the wind" message, (2) overrun = failure,
(3) the data card / brief using the recommended side's trajectory, and
(6) a wind from due north in the winds-aloft table.
"""
import logging

import pytest

from analysis.data_card import (
    build_takeoff_data_card, into_wind_direction, select_recommended_result,
)
from analysis.turnback_simulator import (
    TOUCHDOWN_AIM_ALLOWANCE_FT, summarize_overruns,
)
from engine.wind_input import (
    editor_direction_for_surface, normalize_direction, parse_wind_rows,
)


# --------------------------------------------------------------------------
# Helpers: run the real app headlessly (default case, optionally other wind)
# --------------------------------------------------------------------------
def _run_app(wind_from=None):
    from pathlib import Path
    from streamlit.testing.v1 import AppTest
    logging.disable(logging.CRITICAL)
    script = str(Path(__file__).resolve().parent.parent / "turnback_app.py")
    at = AppTest.from_file(script, default_timeout=240)
    at.run()
    if wind_from is not None:
        at.number_input(key="tb_wind_from_true").set_value(wind_from)
        at.run()
    assert not at.exception, [e.value for e in at.exception]
    return at


@pytest.fixture(scope="module")
def default_app():
    return _run_app()


@pytest.fixture(scope="module")
def left_wind_app():
    # Default runway heading is ~226 deg true, so 181 is a wind from the LEFT.
    return _run_app(wind_from=181)


def _lr_messages(at):
    out = []
    for group in (at.info, at.success, at.warning):
        out += [el.value for el in group if "LEFT vs RIGHT" in el.value]
    return out


# --------------------------------------------------------------------------
# 1. Into-the-wind message
# --------------------------------------------------------------------------
def test_into_wind_direction_helper():
    assert into_wind_direction(+7.0) == "RIGHT"   # wind from the right
    assert into_wind_direction(-7.0) == "LEFT"
    assert into_wind_direction(0.4) is None
    assert into_wind_direction(None) is None


def test_right_crosswind_right_turn_matches_teaching(default_app):
    res = default_app.session_state["turnback_result"]
    assert res["crosswind_kt"] > 1                      # wind from the right
    assert res["critical_alt_right"] < res["critical_alt_left"]
    msgs = _lr_messages(default_app)
    assert msgs, "no LEFT vs RIGHT message rendered"
    assert "RIGHT" in msgs[0] and "matches the standard teaching" in msgs[0]
    assert "disagrees" not in msgs[0] and "contradicts" not in msgs[0]


def test_left_crosswind_message_names_left_as_into_wind(left_wind_app):
    res = left_wind_app.session_state["turnback_result"]
    assert res["crosswind_kt"] < -1                     # wind from the left
    msgs = _lr_messages(left_wind_app)
    assert msgs
    text = msgs[0]
    assert res["critical_alt_left"] < res["critical_alt_right"]
    # LEFT is both the winner and the into-the-wind turn, so it matches teaching.
    assert "**LEFT** turn wins" in text
    assert "matches the standard teaching" in text


# --------------------------------------------------------------------------
# 2. Overrun counts as failure
# --------------------------------------------------------------------------
def test_overrun_rows_are_never_successes(default_app):
    res = default_app.session_state["turnback_result"]
    overrun_rows = 0
    for row in res["envelope"]:
        for side in ("left", "right"):
            r = row[side]
            if r.get("runway_overrun"):
                overrun_rows += 1
                assert r["success"] is False, (row["alt_agl"], side)
                assert r["overrun_failure"] is True
                assert r["overrun_ft"] > 0
            if r["success"]:
                assert not r.get("runway_overrun")
                assert not r.get("overrun_failure")
    assert overrun_rows > 0, "default case should still contain too-high-to-stop rows"


def test_critical_altitudes_are_non_overrun_successes(default_app):
    res = default_app.session_state["turnback_result"]
    for side in ("left", "right"):
        crit = res["critical_alt_" + side]
        row = next(r for r in res["envelope"] if r.get("is_critical_" + side))
        r = row[side]
        assert r["success"] is True and not r.get("runway_overrun")
        assert abs(row["alt_agl"] - crit) <= 25
    # Safety-factor numbers shown in the UI are derived from the same critical.
    labels = {m.label: m.value for m in default_app.metric}
    left_shown = labels["Critical Alt (LEFT)"].split(" ft")[0].replace(",", "")
    assert float(left_shown) == pytest.approx(res["critical_alt_left"] * 1.25, abs=1.0)


def test_default_case_numbers(default_app):
    res = default_app.session_state["turnback_result"]
    assert round(res["critical_alt_left"]) == 507
    assert round(res["critical_alt_right"]) == 272
    assert round(res["straight_ahead_max_alt"]) == 351


def test_aim_point_leaves_room_to_stop(default_app):
    assert TOUCHDOWN_AIM_ALLOWANCE_FT >= 50.0
    res = default_app.session_state["turnback_result"]
    row = next(r for r in res["envelope"] if r.get("is_critical_right"))
    r = row["right"]
    assert r["success"] and r["computed_aim_y"] > 0


def test_summarize_overruns_synthetic():
    def row(alt, l_over, r_over):
        mk = lambda o: {"runway_overrun": o > 0, "overrun_ft": o, "overrun_failure": o > 0,
                        "success": o == 0, "ground_impact": None}
        return {"alt_agl": alt, "left": mk(l_over), "right": mk(r_over)}
    env = [row(100, 0, 0), row(200, 0, 0), row(300, 40, 0), row(400, 90, 0),
           row(500, 0, 25), row(600, 0, 0)]
    out = summarize_overruns(env, 100, 100)
    assert out["left"]["bands"][0][:2] == (300, 400)
    assert out["left"]["max_overrun_ft"] == 90
    assert out["right"]["bands"][0][:2] == (500, 500)


# --------------------------------------------------------------------------
# 3. Data card / brief use the recommended side
# --------------------------------------------------------------------------
def _card_inputs(res):
    cfg = res["config"]
    card_res = {
        "config": cfg, "ac_key": res["ac_key"], "weight": res["weight"],
        "airport_ident": "KSEZ", "runway_ident": "21", "field_elev": res["field_elev"],
        "isa_dev": 0, "altimeter_inhg": 29.92,
        "wind_speed": res["wind_speed"], "wind_from_deg": res["wind_from_deg"],
        "wind_profile": res.get("wind_profile") or [], "airspeed": 68,
        "bank_angle": 45, "takeoff_flap_setting": 0, "flap_setting": 0,
        "reaction_time": 5.0, "speed_mode": "fixed",
        "runway_length": res["runway_length"], "liftoff_distance": res["liftoff_distance"],
        "critical_alt_left": res["critical_alt_left"],
        "critical_alt_right": res["critical_alt_right"],
        "straight_ahead_max_alt": res["straight_ahead_max_alt"],
    }
    return card_res


def test_select_recommended_result_picks_lower_critical_side(default_app):
    res = default_app.session_state["turnback_result"]
    side, r = select_recommended_result(
        res["envelope"], res["critical_alt_left"], res["critical_alt_right"],
        res["wind_from_deg"], res["wind_speed"])
    assert side == "right"                       # right is the lower critical
    crit_row = next(i for i in res["envelope"] if i.get("is_critical_right"))
    assert r is crit_row["right"]
    assert r["success"] is True                  # not the failed left turn
    # The old behaviour: first critical row's LEFT result at the RIGHT altitude.
    failed_left = next(i for i in res["envelope"] if i.get("is_critical_right"))["left"]
    assert failed_left["success"] is False


def test_select_recommended_result_prefers_left_when_left_is_lower():
    ok = {"success": True, "phase_summary": []}
    env = [{"alt_agl": 300, "is_critical_left": True, "left": dict(ok, tag="L"), "right": {"success": False}},
           {"alt_agl": 500, "is_critical_right": True, "left": dict(ok), "right": dict(ok, tag="R")}]
    side, r = select_recommended_result(env, 300, 500, 0, 0)
    assert side == "left" and r["tag"] == "L"


def test_select_recommended_result_none_without_solution():
    assert select_recommended_result([], 0, 0, 0, 0) == (None, None)


def test_data_card_sequence_uses_recommended_side(default_app):
    res = default_app.session_state["turnback_result"]
    side, crit = select_recommended_result(
        res["envelope"], res["critical_alt_left"], res["critical_alt_right"],
        res["wind_from_deg"], res["wind_speed"])
    html = build_takeoff_data_card(_card_inputs(res), crit)
    import re
    text = re.sub(r"<[^>]+>", " ", html)
    seq = text[text.index("Sequence of Events"):]
    crit_r = int(round(res["critical_alt_right"]))
    crit_l = int(round(res["critical_alt_left"]))
    # Reaction phase starts at the RECOMMENDED (right) critical altitude, and
    # the failed left row at that altitude is not what is described.
    assert f"({crit_r:,} \u2192" in seq
    assert f"({crit_l:,} \u2192" not in seq
    assert "Last-abort point" not in html
    assert "ISA 0" in text and "ISA0" not in text
    assert crit["success"] is True


# --------------------------------------------------------------------------
# 6. Wind from due north in the winds-aloft table
# --------------------------------------------------------------------------
def test_normalize_direction_north_and_blank():
    assert normalize_direction(360) == 360
    assert normalize_direction(0) is None            # legacy: speed only
    assert normalize_direction(None) is None
    assert normalize_direction(float("nan")) is None
    assert normalize_direction(720) == 360
    assert normalize_direction(361) == pytest.approx(1)
    assert normalize_direction(271) == 271


def test_parse_wind_rows_north_is_a_direction():
    rows = [{"Alt (ft)": 1000, "Dir (°)": 360, "Kt": 12},
            {"Alt (ft)": 3000, "Dir (°)": 0, "Kt": 20},      # speed only
            {"Alt (ft)": 0, "Dir (°)": 90, "Kt": 5},         # ignored (alt<=0)
            {"Alt (ft)": 5000, "Dir (°)": 90, "Kt": None}]   # ignored (no speed)
    prof, dirs = parse_wind_rows(rows, runway_heading_true=226.0)
    assert prof == [(1000, 12), (3000, 20)]
    assert dirs == [(1000, pytest.approx((360 - 226) % 360))]


def test_parse_wind_rows_all_speed_only_gives_none():
    prof, dirs = parse_wind_rows([{"Alt (ft)": 1000, "Dir (°)": 0, "Kt": 12}], 90.0)
    assert prof == [(1000, 12)] and dirs is None


def test_parse_wind_rows_without_airport_db_uses_runway_relative():
    _, dirs = parse_wind_rows([{"Alt (ft)": 1000, "Dir (°)": 360, "Kt": 12}],
                              runway_heading_true=226.0, use_airport_db=False)
    assert dirs == [(1000, 0.0)]


def test_editor_direction_for_surface():
    assert editor_direction_for_surface(0, 10) == 360     # north, with wind
    assert editor_direction_for_surface(360, 10) == 360
    assert editor_direction_for_surface(0, 0) == 0        # calm: speed-only
    assert editor_direction_for_surface(271, 10) == 271
    assert editor_direction_for_surface(None, 10) == 0
