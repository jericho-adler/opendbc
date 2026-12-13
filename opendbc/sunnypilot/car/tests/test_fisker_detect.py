import itertools
import unittest
from unittest import mock

from opendbc.car import car_helpers
from opendbc.car.can_definitions import CanData
from opendbc.car.fisker.fingerprints import FINGERPRINTS
from opendbc.car.fisker.values import CAR
from opendbc.sunnypilot.car.fisker.detect import fisker_on_bus

FISKER_BUS = sorted(FINGERPRINTS[CAR.FISKER_OCEAN][0].items())
# a few of a Hyundai CAN FD car's bus 0 messages (Kia Niro EV 2nd gen)
HYUNDAI_CANFD_BUS = [(0x35, 32), (0x65, 32), (0xa0, 24), (0xea, 24), (0x160, 16), (0x1cf, 8), (0x1aa, 16)]


def can_recv_from(msgs: list[tuple[int, int]], bus: int = 0, per_frame: int = 10):
  """A can_recv that hands out the messages in turn, per_frame at a time, forever."""
  cycle = itertools.cycle(msgs)

  def can_recv(wait_for_one: bool = False) -> list[list[CanData]]:
    return [[CanData(addr, bytes(length), bus) for addr, length in itertools.islice(cycle, per_frame)]]
  return can_recv


def silent_can_recv(wait_for_one: bool = False) -> list[list[CanData]]:
  return []


class TestFiskerOnBus(unittest.TestCase):
  def test_fisker_bus(self):
    for fp in FINGERPRINTS[CAR.FISKER_OCEAN]:
      self.assertTrue(fisker_on_bus(can_recv_from(sorted(fp.items()))))

  def test_other_car(self):
    self.assertFalse(fisker_on_bus(can_recv_from(HYUNDAI_CANFD_BUS)))

  def test_other_car_among_fisker_addresses(self):
    # one message the Ocean never sends is enough
    self.assertFalse(fisker_on_bus(can_recv_from(FISKER_BUS + [(0x1cf, 8)])))

  def test_fisker_address_other_length(self):
    self.assertFalse(fisker_on_bus(can_recv_from([(addr, 64 if length == 8 else 8) for addr, length in FISKER_BUS])))

  def test_silent_or_nearly_silent_bus(self):
    self.assertFalse(fisker_on_bus(silent_can_recv))
    self.assertFalse(fisker_on_bus(can_recv_from(FISKER_BUS, per_frame=1)))

  def test_other_buses_and_vin_query_ignored(self):
    self.assertFalse(fisker_on_bus(can_recv_from(HYUNDAI_CANFD_BUS, bus=2)))

    def can_recv(wait_for_one: bool = False):
      return [[CanData(0x7e8, bytes(8), 0), CanData(0x7df, bytes(8), 0)] +
              [CanData(addr, bytes(length), 0) for addr, length in FISKER_BUS[:10]]]
    self.assertTrue(fisker_on_bus(can_recv))


class TestFingerprintSkipsFwQuery(unittest.TestCase):
  def _fingerprint(self, can_recv, cached_params=None, fixed_fingerprint=None):
    with mock.patch.object(car_helpers, "get_vin", return_value=(-1, -1, "0" * 17)) as get_vin, \
         mock.patch.object(car_helpers, "get_present_ecus", return_value=set()), \
         mock.patch.object(car_helpers, "get_fw_versions_ordered", return_value=[]), \
         mock.patch.object(car_helpers, "can_fingerprint", return_value=(None, {})):
      car_helpers.fingerprint(can_recv, lambda msgs: None, lambda obd: None, cached_params, fixed_fingerprint)
      return get_vin.called

  def test_fisker_skips_fw_query(self):
    self.assertFalse(self._fingerprint(can_recv_from(FISKER_BUS)))

  def test_other_car_queries_fw(self):
    self.assertTrue(self._fingerprint(can_recv_from(HYUNDAI_CANFD_BUS)))
    self.assertTrue(self._fingerprint(silent_can_recv))

  def test_fixed_fisker_fingerprint_skips_fw_query(self):
    self.assertFalse(self._fingerprint(silent_can_recv, fixed_fingerprint="FISKER_OCEAN"))


if __name__ == "__main__":
  unittest.main()
