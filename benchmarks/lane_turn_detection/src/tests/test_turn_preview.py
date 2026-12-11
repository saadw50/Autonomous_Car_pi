"""Check bend signs, one-edge behavior and fresh-frame confirmation."""

from unittest import TestCase
from unittest.mock import patch

import numpy as np

from perception.ipm_lane_review import Observation, Tape
from perception.turn_preview import TurnPreview, fit_tape_pair


def tapes(curve, *, yaw=0, anchor=98, left_curve=None, right_curve=None):
    rows = list(range(anchor + 190, anchor - 91, -10))

    def make(base, bend):
        def x(y):
            forward = (rows[0] - y) / (rows[0] - rows[-1])
            return base + yaw * forward + bend * forward**2

        d_x_per_y = -(yaw + 2 * bend * (rows[0] - anchor) / 280) / 280
        return Tape({y: x(y) for y in rows}, x(anchor), d_x_per_y)

    return make(176, curve if left_curve is None else left_curve), make(336, curve if right_curve is None else right_curve)


class TurnPreviewTests(TestCase):
    def test_curve_direction_survives_heading_offset(self):
        for bend, yaw, expected in ((45, -65, 'RIGHT'), (-45, 65, 'LEFT'), (0, 62, 'STRAIGHT')):
            with self.subTest(bend=bend, yaw=yaw):
                self.assertEqual(fit_tape_pair(*tapes(bend, yaw=yaw), 160).label, expected)

    def test_disagreeing_curves_do_not_make_a_turn(self):
        result = fit_tape_pair(*tapes(0, left_curve=-22, right_curve=22), 160)
        self.assertEqual(result.label if result is not None else 'UNCLEAR', 'UNCLEAR')

    def test_needs_fresh_agreement_and_an_estimate_does_not_confirm_a_turn(self):
        preview = TurnPreview()
        left, right = tapes(50, anchor=preview.geometry.anchor_y)
        pair = Observation([left, right], True, 0, .10, .4)
        one = Observation([left], True, 0, .05, .4)
        image = np.zeros((480, 640, 3), np.uint8)
        with patch.object(preview.geometry, 'inspect', side_effect=[pair] * 5 + [one] * 2):
            self.assertEqual(preview.process(image, 0.).label, 'UNCLEAR')
            with self.assertRaises(ValueError):
                preview.process(image, 0.)
            self.assertEqual(preview.process(image, .1).label, 'UNCLEAR')
            self.assertEqual(preview.process(image, .2).label, 'RIGHT')
            preview.process(image, .3)
            preview.process(image, .4)
            estimated = preview.process(image, .5)
            self.assertIsNotNone(estimated.lane.guess_x)
            self.assertEqual(estimated.label, 'UNCLEAR')
            self.assertIsNone(preview.process(image, .91).lane.guess_x)
