#!/usr/bin/env python3
"""HG-DAgger session stats (il_bags.takeovers). Runs without ROS."""

import os
import sys
import unittest
from types import SimpleNamespace as NS

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), ".."))
import il_bags  # noqa: E402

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


if __name__ == "__main__":
    unittest.main()
