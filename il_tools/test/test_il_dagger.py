#!/usr/bin/env python3
"""DAgger labels (il_dataset.operator_pick / dagger_labels): the operator's cursor pick on
model-driven ticks, by the planner's manual selection rule. Runs without ROS."""

import math
import os
import sys
import unittest
from types import SimpleNamespace as NS

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), ".."))
import il_bags  # noqa: E402
import il_dataset  # noqa: E402

CONE = math.radians(60.0)


def cand(left, right, dist, bearing_diff=0.0, feasible=True):
    return NS(left_model_id=left, right_model_id=right, feasible=feasible,
              cursor_dist=dist if feasible else float("nan"),
              cursor_bearing_diff=bearing_diff if feasible else float("nan"))


def tick(cands, source=il_bags.SOURCE_MODEL, live=True, status=il_bags.STATUS_PLANNED, reset=False, selected=0):
    return NS(candidates=cands, source=source, cursor_live=live, status=status,
              in_reset_window=reset, selected_idx=selected)


class OperatorPickTest(unittest.TestCase):

    def test_nearest_in_cone(self):
        t = tick([cand(1, 2, 3.0), cand(3, 4, 1.0), cand(5, 6, 2.0)])
        self.assertEqual(il_dataset.operator_pick(t, -1, CONE, 0.7), 1)

    def test_outside_cone_not_selectable(self):
        t = tick([cand(1, 2, 3.0), cand(3, 4, 0.5, bearing_diff=math.radians(90))])
        self.assertEqual(il_dataset.operator_pick(t, -1, CONE, 0.7), 0)

    def test_none_selectable(self):
        t = tick([cand(1, 2, 1.0, bearing_diff=math.radians(120)), cand(3, 4, 1.0, feasible=False)])
        self.assertEqual(il_dataset.operator_pick(t, -1, CONE, 0.7), -1)

    def test_holds_current_unless_clearly_nearer(self):
        t = tick([cand(1, 2, 1.0), cand(3, 4, 0.8)])       # 0.8 < 0.7 * 1.0? no: keep current
        self.assertEqual(il_dataset.operator_pick(t, 0, CONE, 0.7), 0)
        t = tick([cand(1, 2, 1.0), cand(3, 4, 0.6)])       # 0.6 < 0.7: switch
        self.assertEqual(il_dataset.operator_pick(t, 0, CONE, 0.7), 1)

    def test_current_outside_cone_is_dropped(self):
        t = tick([cand(1, 2, 0.5, bearing_diff=math.radians(80)), cand(3, 4, 2.0)])
        self.assertEqual(il_dataset.operator_pick(t, 0, CONE, 0.7), 1)


class DaggerLabelsTest(unittest.TestCase):

    def test_hysteresis_follows_identity_across_ticks(self):
        # the operator's gap (3,4) moves to another index; a slightly nearer gap does not take over
        ticks = [tick([cand(1, 2, 2.0), cand(3, 4, 1.0)]),
                 tick([cand(3, 4, 1.0), cand(1, 2, 0.9)]),
                 tick([cand(3, 4, 1.0), cand(1, 2, 0.5)])]
        self.assertEqual(il_dataset.dagger_labels(ticks, CONE, 0.7), {0: 1, 1: 0, 2: 1})

    def test_only_live_planned_model_ticks_outside_reset(self):
        c = [cand(1, 2, 1.0)]
        ticks = [tick(c, source=il_bags.SOURCE_GAP_CURSOR),   # operator drove: not DAgger
                 tick(c, live=False),
                 tick(c, status=2),                          # colliding
                 tick(c, reset=True),
                 tick(c)]
        self.assertEqual(il_dataset.dagger_labels(ticks, CONE, 0.7), {4: 0})

    def test_no_pick_forgets_previous(self):
        ticks = [tick([cand(1, 2, 1.0), cand(3, 4, 0.9)]),
                 tick([cand(1, 2, 1.0, bearing_diff=math.radians(170)), cand(3, 4, 1.0, bearing_diff=math.radians(170))]),
                 tick([cand(1, 2, 1.0), cand(3, 4, 0.9)])]
        self.assertEqual(il_dataset.dagger_labels(ticks, CONE, 0.7), {0: 1, 2: 1})


if __name__ == "__main__":
    unittest.main()
