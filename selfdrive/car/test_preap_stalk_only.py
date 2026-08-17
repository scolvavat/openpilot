import unittest
from types import SimpleNamespace

from panda import ALTERNATIVE_EXPERIENCE
from openpilot.selfdrive.car.tesla.preap_engagement import enforce_preap_stalk_only


def toggles():
  return SimpleNamespace(
    always_on_lateral=True,
    always_on_lateral_set=True,
    always_on_lateral_lkas=True,
    always_on_lateral_main=True,
  )


class TestPreAPStalkOnly(unittest.TestCase):
  def test_preap_disables_all_always_on_lateral_paths(self):
    cp = SimpleNamespace(
      carFingerprint="TESLA_MODEL_S_PREAP",
      alternativeExperience=(ALTERNATIVE_EXPERIENCE.DISABLE_DISENGAGE_ON_GAS |
                             ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL),
    )
    fp_toggles = toggles()

    enforce_preap_stalk_only(cp, fp_toggles)

    self.assertEqual(cp.alternativeExperience, ALTERNATIVE_EXPERIENCE.DISABLE_DISENGAGE_ON_GAS)
    self.assertFalse(fp_toggles.always_on_lateral)
    self.assertFalse(fp_toggles.always_on_lateral_set)
    self.assertFalse(fp_toggles.always_on_lateral_lkas)
    self.assertFalse(fp_toggles.always_on_lateral_main)

  def test_other_cars_are_unchanged(self):
    cp = SimpleNamespace(
      carFingerprint="TOYOTA_RAV4",
      alternativeExperience=ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL,
    )
    fp_toggles = toggles()

    enforce_preap_stalk_only(cp, fp_toggles)

    self.assertEqual(cp.alternativeExperience, ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)
    self.assertTrue(fp_toggles.always_on_lateral)
    self.assertTrue(fp_toggles.always_on_lateral_set)


if __name__ == "__main__":
  unittest.main()
