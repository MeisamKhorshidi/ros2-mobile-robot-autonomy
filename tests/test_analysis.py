"""Offline checks for the archived cohorts and geometry; no ROS dependencies."""
import json
import math
import statistics
import sys
from pathlib import Path

import unittest
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import analyze_results as analysis


class AnalysisTests(unittest.TestCase):
    def test_polyline_clearance(self):
        assert analysis.clearance([], (0, 0)) is None
        assert analysis.clearance([(0, 0)], (3, 4)) == 5
        assert analysis.clearance([(0, 0), (0, 0)], (3, 4)) == 5
        assert analysis.clearance([(0, 0), (2, 0)], (1, 1)) == 1
        assert math.isclose(analysis.clearance([(0, 0), (2, 0)], (3, 1)), math.sqrt(2))


    def test_detour_selection_filters_plans(self):
        plans = {
            0: {"phase": "before_spawn", "points": [(0, 0), (2, 0)]},
            1: {"phase": "after_spawn", "points": [(0, 0), (2, 0)]},
            2: {"phase": "after_spawn", "points": [(1.5, 0), (2, 0)]},
            3: {"phase": "after_spawn", "points": [(0, 0), (0, 1), (2, 1), (2, 0)]},
        }
        assert analysis.select_detour(plans, (1, 0)) == (3, 1.0)
        assert analysis.select_detour(plans, None) == (None, None)
        assert analysis.select_detour(plans, (1, 0), threshold=1.1) == (None, None)


    def test_square_archive(self):
        rows = analysis.square_data()
        assert len(rows) == 10
        means = {}
        for mode in ("open_loop", "feedback"):
            subset = [r for r in rows if r["mode"] == mode]
            assert len(subset) == 5
            assert all(r["status"] == "completed" and r["side_length_m"] == .5 for r in subset)
            means[mode] = statistics.mean(r["closing_error_m"] for r in subset)
        assert math.isclose(100 * (1 - means["feedback"] / means["open_loop"]), 86.7407661691)


    def test_mission_denominators(self):
        missions, goals = analysis.mission_data()
        cohort = [r for r in missions if r["cohort"] == "benchmark"]
        assert len(cohort) == 6
        assert sum(r["status"] == "COMPLETED" for r in cohort) == 5
        assert sum(r["attempted_goals_with_result"] for r in cohort) == 15
        assert sum(r["successful_waypoints"] for r in cohort) == 15
        assert len([g for g in goals if g["cohort"] == "commissioning"]) == 3


    def test_obstacle_outcomes_and_metrics(self):
        rows = analysis.obstacle_data()
        inserted = [r for r in rows if r["obstacle_spawned"]]
        assert len(rows) == 6
        assert len(inserted) == 3
        assert sum(r["status"] == "SUCCEEDED" for r in inserted) == 2
        assert sum(r["status"] == "TIMEOUT" for r in inserted) == 1
        assert sum(r["status"] == "PREPARATION_FAILED" for r in rows) == 1
        assert all(r["initial_plan_obstacle_distance_m"] == 0 for r in inserted)
        assert all(r["duration_sim_s"] is None for r in rows if r["status"] == "TIMEOUT")
        interior = next(r for r in inserted if r["route"] == "Interior")
        assert math.isclose(interior["selected_detour_center_distance_m"], .5295419294)


    def test_map_and_config(self):
        cfg = yaml.safe_load(analysis.MAP.read_text())
        assert cfg["resolution"] == .05
        with Image.open(analysis.MAP.parent / cfg["image"]) as img:
            assert img.size == (286, 262)
        mission = yaml.safe_load((analysis.MAP.parents[1] / "config" / "mission.yaml").read_text())
        assert [w["name"] for w in mission["waypoints"]] == ["WP1", "WP2", "WP3"]


    def test_derived_summary_matches_archive(self):
        metrics = json.loads((ROOT / "data" / "derived" / "metrics.json").read_text())
        assert math.isclose(metrics["closing_error_reduction_percent"], 86.7407661691)
        assert metrics["mission_benchmark"]["successful_waypoints"] == 15
        assert metrics["obstacle_trials"] == analysis.obstacle_data()
