import unittest

from opendbc.safety.tests.common import state_buffer
from opendbc.safety.tests.libsafety import libsafety_py


class FiskerSafetyTestCase(unittest.TestCase):
  """The Fisker mode keeps its own state outside the safety copies (see fisker.h), so every Fisker test also checks
  that both copies still decided alike and ended up equal."""

  def tearDown(self):
    self.assertFalse(libsafety_py.libsafety.safety_redundancy_fault)
    self.assertEqual(state_buffer("safety_a")[:], state_buffer("safety_b")[:])
