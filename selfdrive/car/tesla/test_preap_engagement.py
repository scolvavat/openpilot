import unittest

try:
  from openpilot.selfdrive.car.tesla.preap_engagement import PreAPStalkController
except ModuleNotFoundError:
  from preap_engagement import PreAPStalkController


class TestPreAPStalkController(unittest.TestCase):
  def setUp(self):
    self.fsm = PreAPStalkController()

  def update(self, button, now, can_engage=True, counter=0, crc=0,
             can_stay_engaged=True, brake_pressed=False,
             steering_disengage=False, epas_active=True,
             epas_active_expected=True):
    return self.fsm.update(button, counter, crc, now, can_engage,
                           can_stay_engaged, brake_pressed,
                           steering_disengage, epas_active,
                           epas_active_expected)

  def arm(self):
    self.assertEqual(self.update(0, 0.0), [])

  def pull(self, now):
    pressed = self.update(2, now)
    released = self.update(0, now + 0.05)
    return pressed, released

  def test_startup_pull_cannot_enable(self):
    self.assertEqual(self.update(2, 0.0), [])
    self.assertFalse(self.fsm.enabled)

  def test_single_pull_enables_openpilot_and_cancels_stock_cruise(self):
    self.arm()
    self.assertEqual(self.update(2, 1.0), [('enable', True)])
    self.assertTrue(self.fsm.enabled)
    self.assertTrue(self.fsm.cancel_stock_cruise)
    self.assertFalse(self.fsm.normal_cruise)
    self.assertEqual(self.update(0, 1.05), [('enable', False)])

  def test_double_pull_keeps_openpilot_and_allows_normal_cruise(self):
    self.arm()
    self.pull(1.0)
    self.assertEqual(self.pull(1.4), ([('enable', True)], [('enable', False)]))
    self.assertTrue(self.fsm.enabled)
    self.assertFalse(self.fsm.cancel_stock_cruise)
    self.assertTrue(self.fsm.normal_cruise)

  def test_push_cancels_everything_on_press(self):
    self.arm()
    self.pull(1.0)
    self.assertEqual(self.update(1, 2.0), [('cancel', True)])
    self.assertFalse(self.fsm.enabled)
    self.assertFalse(self.fsm.normal_cruise)
    self.assertEqual(self.update(0, 2.05), [('cancel', False)])

  def test_exact_spoof_echo_and_release_are_ignored(self):
    self.arm()
    self.pull(1.0)
    self.fsm.note_spoofed_cancel(counter=7, crc=99, deadline=1.3)
    self.assertEqual(self.update(1, 1.2, counter=7, crc=99), [])
    self.assertEqual(self.update(0, 1.21), [])
    self.assertTrue(self.fsm.enabled)

  def test_driver_push_is_not_confused_with_spoof(self):
    self.arm()
    self.pull(1.0)
    self.fsm.note_spoofed_cancel(counter=7, crc=99, deadline=1.3)
    self.assertEqual(self.update(1, 1.2, counter=8, crc=100), [('cancel', True)])
    self.assertFalse(self.fsm.enabled)

  def test_out_of_drive_cannot_enable_and_drops_active_state(self):
    self.arm()
    self.assertEqual(self.update(2, 1.0, can_engage=False, can_stay_engaged=False), [])
    self.assertFalse(self.fsm.enabled)
    self.update(0, 1.1)
    self.pull(2.0)
    self.assertTrue(self.fsm.enabled)
    self.update(0, 2.2, can_engage=False, can_stay_engaged=False)
    self.assertFalse(self.fsm.enabled)

  def test_brake_cancels_stock_cruise_but_preserves_lateral(self):
    self.arm()
    self.pull(1.0)
    self.pull(1.4)
    self.assertTrue(self.fsm.normal_cruise)

    self.assertEqual(self.update(0, 2.0, can_engage=False, brake_pressed=True,
                                 epas_active=False, epas_active_expected=False), [])
    self.assertTrue(self.fsm.enabled)
    self.assertFalse(self.fsm.normal_cruise)
    self.assertTrue(self.fsm.cancel_stock_cruise)

    self.update(0, 3.0, brake_pressed=False, epas_active=False,
                epas_active_expected=False)
    self.assertTrue(self.fsm.enabled)

  def test_epas_timeout_pauses_while_stationary(self):
    self.arm()
    self.pull(1.0)
    self.assertEqual(self.update(0, 5.0, epas_active=False,
                                 epas_active_expected=False), [])
    self.assertTrue(self.fsm.enabled)
    self.update(0, 5.1, epas_active=False, epas_active_expected=True)
    self.assertEqual(self.update(0, 5.86, epas_active=False,
                                 epas_active_expected=True), [('cancel', True)])
    self.assertFalse(self.fsm.enabled)

  def test_brake_held_blocks_new_engagement(self):
    self.arm()
    self.assertEqual(self.update(2, 1.0, can_engage=False, brake_pressed=True), [])
    self.assertFalse(self.fsm.enabled)

  def test_steering_disengage_is_mirrored_as_cancel(self):
    self.arm()
    self.pull(1.0)
    self.assertEqual(self.update(0, 2.0, steering_disengage=True), [('cancel', True)])
    self.assertFalse(self.fsm.enabled)

  def test_epas_that_never_becomes_active_cancels(self):
    self.arm()
    self.assertEqual(self.update(2, 1.0, epas_active=False), [('enable', True)])
    self.update(0, 1.05, epas_active=False)
    self.assertEqual(self.update(0, 1.76, epas_active=False), [('cancel', True)])
    self.assertFalse(self.fsm.enabled)

  def test_epas_dropout_cancels_after_timeout(self):
    self.arm()
    self.pull(1.0)
    self.update(0, 2.0, epas_active=False)
    self.assertEqual(self.update(0, 2.76, epas_active=False), [('cancel', True)])
    self.assertFalse(self.fsm.enabled)


if __name__ == "__main__":
  unittest.main()
