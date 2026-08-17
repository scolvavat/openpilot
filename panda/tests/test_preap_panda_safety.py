import unittest

from panda.tests.libpanda.libpanda_py import libpanda, make_CANPacket


SAFETY_TESLA = 10
TESLA_FLAG_PREAP = 8


def msg(addr, length, *, byte0=0, byte1=0, byte5=0, byte6=0, byte7=0):
  data = bytearray(length)
  data[0] = byte0
  if length > 1:
    data[1] = byte1
  if length > 5:
    data[5] = byte5
  if length > 6:
    data[6] = byte6
  if length > 7:
    data[7] = byte7
  return make_CANPacket(addr, 0, data)


def epas_status(status):
  return msg(0x370, 8, byte6=status << 5)


class TestPreAPPandaSafety(unittest.TestCase):
  def setUp(self):
    self.assertEqual(libpanda.set_safety_hooks(SAFETY_TESLA, TESLA_FLAG_PREAP), 0)
    libpanda.init_tests()

  def rx(self, packet):
    self.assertTrue(libpanda.safety_rx_hook(packet))

  def prepare_to_engage(self):
    self.rx(msg(0x118, 6, byte1=0x40))  # Drive
    self.rx(msg(0x318, 8))              # Doors closed
    self.rx(msg(0x155, 8, byte5=0x03, byte6=0xE8))  # Moving at 10 km/h
    self.rx(msg(0x45, 8))               # Stalk idle/armed

  def engage(self):
    self.prepare_to_engage()
    self.rx(msg(0x45, 8, byte0=2))      # Pull toward driver
    self.assertTrue(libpanda.get_controls_allowed())

  def test_startup_pull_is_ignored_until_idle_seen(self):
    self.rx(msg(0x118, 6, byte1=0x40))
    self.rx(msg(0x318, 8))
    self.rx(msg(0x45, 8, byte0=2))
    self.assertFalse(libpanda.get_controls_allowed())

  def test_pull_enables_and_push_disables(self):
    self.engage()
    self.rx(msg(0x45, 8, byte0=1))
    self.assertFalse(libpanda.get_controls_allowed())

  def test_brake_held_blocks_engagement(self):
    self.prepare_to_engage()
    self.rx(msg(0x20A, 8, byte0=0x08))
    self.rx(msg(0x45, 8, byte0=2))
    self.assertFalse(libpanda.get_controls_allowed())

  def test_brake_preserves_active_lateral_authorization(self):
    self.engage()
    self.rx(msg(0x20A, 8, byte0=0x08))  # Brake pressed
    libpanda.set_timer(1_000_000)
    self.rx(epas_status(1))              # EPAS may become available while braking
    self.assertTrue(libpanda.get_controls_allowed())
    self.rx(msg(0x20A, 8, byte0=0x04))  # Brake released
    self.assertTrue(libpanda.get_controls_allowed())
    self.rx(msg(0x45, 8, byte0=1))      # Push still cancels
    self.assertFalse(libpanda.get_controls_allowed())

  def test_gas_still_disables_after_brake_exception(self):
    self.engage()
    self.rx(msg(0x20A, 8, byte0=0x08))
    self.assertTrue(libpanda.get_controls_allowed())
    self.rx(msg(0x108, 8, byte6=1))
    self.assertFalse(libpanda.get_controls_allowed())

  def test_standstill_pauses_epas_timeout(self):
    self.engage()
    self.rx(msg(0x155, 8))
    libpanda.set_timer(1_000_000)
    self.rx(epas_status(1))
    self.assertTrue(libpanda.get_controls_allowed())

  def test_epas_that_never_becomes_active_disables(self):
    self.engage()
    libpanda.set_timer(749_999)
    self.rx(epas_status(1))
    self.assertTrue(libpanda.get_controls_allowed())
    libpanda.set_timer(750_000)
    self.rx(epas_status(1))
    self.assertFalse(libpanda.get_controls_allowed())

  def test_epas_active_clears_timeout_and_dropout_restarts_it(self):
    self.engage()
    libpanda.set_timer(500_000)
    self.rx(epas_status(2))
    libpanda.set_timer(2_000_000)
    self.rx(epas_status(2))
    self.assertTrue(libpanda.get_controls_allowed())

    self.rx(epas_status(1))
    libpanda.set_timer(2_749_999)
    self.rx(epas_status(1))
    self.assertTrue(libpanda.get_controls_allowed())
    libpanda.set_timer(2_750_000)
    self.rx(epas_status(1))
    self.assertFalse(libpanda.get_controls_allowed())

  def test_out_of_drive_disables(self):
    self.engage()
    self.rx(msg(0x118, 6, byte1=0x00))
    self.assertFalse(libpanda.get_controls_allowed())

  def test_open_door_disables(self):
    self.engage()
    self.rx(msg(0x318, 8, byte1=0x10))
    self.assertFalse(libpanda.get_controls_allowed())

  def test_exact_synthetic_cancel_echo_is_ignored_once(self):
    self.engage()
    cancel = msg(0x45, 8, byte0=1, byte6=0x70, byte7=99)
    self.assertTrue(libpanda.safety_tx_hook(cancel))
    self.rx(cancel)
    self.assertTrue(libpanda.get_controls_allowed())
    self.rx(cancel)
    self.assertFalse(libpanda.get_controls_allowed())

  def test_driver_push_different_from_synthetic_cancel_is_not_ignored(self):
    self.engage()
    synthetic = msg(0x45, 8, byte0=1, byte6=0x70, byte7=99)
    self.assertTrue(libpanda.safety_tx_hook(synthetic))
    self.rx(msg(0x45, 8, byte0=1, byte6=0x80, byte7=100))
    self.assertFalse(libpanda.get_controls_allowed())

  def test_preap_does_not_raise_false_relay_malfunction(self):
    self.engage()
    self.rx(msg(0x488, 4))
    self.assertFalse(libpanda.get_relay_malfunction())

  def test_invalid_epas_mode_is_blocked(self):
    self.assertTrue(libpanda.safety_tx_hook(msg(0x214, 3, byte0=1)))
    self.assertFalse(libpanda.safety_tx_hook(msg(0x214, 3, byte0=2)))

  def test_no_pedal_rx_configuration_is_valid(self):
    for packet in (
      msg(0x370, 8), msg(0x108, 8), msg(0x118, 6, byte1=0x40),
      msg(0x20A, 8, byte0=4), msg(0x368, 8), msg(0x318, 8),
      msg(0x45, 8), msg(0x155, 8),
    ):
      self.rx(packet)
    libpanda.set_timer(500_000)
    libpanda.safety_tick_current_safety_config()
    self.assertTrue(libpanda.safety_config_valid())


if __name__ == "__main__":
  unittest.main()
