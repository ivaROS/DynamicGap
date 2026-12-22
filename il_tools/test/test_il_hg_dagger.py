#!/usr/bin/env python3
"""HG-DAgger session stats (il_bags.takeovers) and takeover pairs
(il_dataset.takeover_rejections). Runs without ROS."""

import os
import sys
import unittest
from types import SimpleNamespace as NS

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), ".."))
import il_bags  # noqa: E402
import il_dataset  # noqa: E402

M, C, N = il_bags.SOURCE_MODEL, il_bags.SOURCE_GAP_CURSOR, il_bags.SOURCE_NONE


def ticks(sources, episodes=None):
    episodes = episodes or [0] * len(sources)
    return [NS(source=s, episode_id=e) for s, e in zip(sources, episodes)]


class TakeoversTest(unittest.TestCase):

    def test_manual_session_has_no_rate(self):
        self.assertEqual(il_bags.takeovers(ticks([C, C, N, C])), (0, None))

    def test_no_takeover(self):
        self.assertEqual(il_bags.takeovers(ticks([M, M, M])), (0, 0.0))

    def test_two_takeovers(self):
        self.assertEqual(il_bags.takeovers(ticks([M, C, C, M, M, C, M, M])), (2, 0.375))

    def test_episode_start_is_not_a_takeover(self):
        self.assertEqual(il_bags.takeovers(ticks([M, C, C], [0, 1, 1])), (0, 0.667))


def tick(source, t, gap=None):
    """A tick at wall time t (s); gap: the selected gap's model ids, or None."""
    left, right = gap if gap else (-1, -1)
    return NS(source=source, wall_stamp=NS(secs=int(t), nsecs=int(round((t % 1) * 1e9))),
              selected_idx=0 if gap else -1, selected_left_model_id=left, selected_right_model_id=right)


class TakeoverRejectionsTest(unittest.TestCase):

    def test_start_of_takeover_paired_with_models_gap(self):
        ticks = [tick(M, 0.0, (1, 2)), tick(M, 0.1, (3, 4)),
                 tick(C, 0.2, (5, 6)), tick(C, 0.5, (5, 6)), tick(C, 0.8, (5, 6))]
        # the model followed (3, 4) when the operator took over; 0.8 s is past the 0.5 s window
        self.assertEqual(il_dataset.takeover_rejections(ticks, 0.5), {2: (3, 4), 3: (3, 4)})

    def test_each_takeover_paired_with_its_own_model_gap(self):
        ticks = [tick(M, 0.0, (1, 2)), tick(C, 0.1, (5, 6)), tick(M, 1.0, (7, 8)), tick(C, 1.1, (9, 10))]
        self.assertEqual(il_dataset.takeover_rejections(ticks, 0.5), {1: (1, 2), 3: (7, 8)})

    def test_no_model_gap_no_pair(self):
        ticks = [tick(M, 0.0), tick(C, 0.1, (5, 6)), tick(N, 0.2), tick(C, 0.3, (5, 6))]
        self.assertEqual(il_dataset.takeover_rejections(ticks, 0.5), {})

    def test_manual_session_has_no_pairs(self):
        ticks = [tick(C, 0.0, (1, 2)), tick(C, 0.1, (3, 4))]
        self.assertEqual(il_dataset.takeover_rejections(ticks, 0.5), {})


def ex_with(*costs, shown=True):
    """An example whose candidates have these DynamicGap costs (None: no gap there)."""
    return {"candidates": [{"feasible": k is not None, "shown": shown, "dg_cost": k} for k in costs]}


class HopelessTest(unittest.TestCase):
    INF = float("inf")

    def test_one_gap_is_no_choice(self):
        self.assertTrue(il_dataset.is_hopeless(ex_with(1.0, None)))

    def test_every_gap_collides(self):
        self.assertTrue(il_dataset.is_hopeless(ex_with(self.INF, self.INF, None)))

    def test_one_safe_gap_is_a_choice(self):
        self.assertFalse(il_dataset.is_hopeless(ex_with(self.INF, 2.0)))

    def test_costs_unknown_are_not_hopeless(self):
        self.assertFalse(il_dataset.is_hopeless(ex_with(None, None) | {"candidates": [
            {"feasible": True, "shown": True, "dg_cost": None}, {"feasible": True, "shown": True}]}))


if __name__ == "__main__":
    unittest.main()
