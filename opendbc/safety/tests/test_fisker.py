#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py

ICC_SETTINGS = 0x52A
ICC_FRAME = bytes.fromhex("BE2026A043008220")
TIMEOUT_US = 500_000


class TestFiskerIccSettings(unittest.TestCase):
  """ICC_0x52A: openpilot re-sends the ICC's frame on bus 2; panda drops the ICC's original
  (bus 0 -> 2) only while openpilot's copies keep arriving."""

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.set_timer(0)  # init_tests() also resets the timer to 0; keep init's timestamp consistent
    self.safety.set_safety_hooks(CarParams.SafetyModel.fisker, 0)
    self.safety.init_tests()

  def _tx(self, bus):
    return self.safety.safety_tx_hook(common.make_msg(bus, ICC_SETTINGS, dat=ICC_FRAME))

  def _fwd(self, bus):
    return self.safety.safety_fwd_hook(bus, ICC_SETTINGS)

  def test_tx_allowed_on_adas_bus_only(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(2))
      self.assertFalse(self._tx(0))
      self.assertFalse(self._tx(1))

  def test_tx_allowed_with_long_flag(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.fisker, 1)
    self.assertTrue(self._tx(2))

  def test_blocked_at_init(self):
    # openpilot is already sending when the safety mode starts: block from the first ICC frame
    self.assertEqual(self._fwd(0), -1)
    self.safety.set_timer(TIMEOUT_US - 1)
    self.assertEqual(self._fwd(0), -1)

  def test_forwarded_if_openpilot_never_sends(self):
    self.safety.set_timer(TIMEOUT_US)
    self.assertEqual(self._fwd(0), 2)

  def test_blocked_while_openpilot_sends(self):
    # each of our frames extends the window past the init window
    for t in range(0, 5_000_000, 200_000):
      self.safety.set_timer(t)
      self.assertTrue(self._tx(2))
      self.assertEqual(self._fwd(0), -1)
    self.safety.set_timer(t + TIMEOUT_US - 1)
    self.assertEqual(self._fwd(0), -1)
    self.safety.set_timer(t + TIMEOUT_US)
    self.assertEqual(self._fwd(0), 2)

  def test_fallback_to_icc_when_openpilot_stops(self):
    self.assertTrue(self._tx(2))
    self.safety.set_timer(TIMEOUT_US)
    self.assertEqual(self._fwd(0), 2)

    # resumes blocking as soon as openpilot sends again
    self.assertTrue(self._tx(2))
    self.assertEqual(self._fwd(0), -1)

  def test_window_restarts_on_safety_mode_init(self):
    self.safety.set_timer(2 * TIMEOUT_US)
    self.assertEqual(self._fwd(0), 2)
    self.safety.set_safety_hooks(CarParams.SafetyModel.fisker, 0)
    self.assertEqual(self._fwd(0), -1)

  def test_adas_side_not_blocked(self):
    # only the ICC -> ADAS direction is intercepted
    self.assertTrue(self._tx(2))
    self.assertEqual(self._fwd(2), 0)

  def test_no_relay_malfunction(self):
    # 0x52A on bus 2 must not trip relay malfunction (that would stop all forwarding)
    self.safety.safety_rx_hook(common.make_msg(2, ICC_SETTINGS, dat=ICC_FRAME))
    self.assertFalse(self.safety.get_relay_malfunction())


class TestFiskerIcc0x35B(unittest.TestCase):
  """ICC_0x35B: optional relay — the ICC's original is only blocked once openpilot's copies are
  actually arriving on bus 2, and forwarding resumes if they stop."""

  ADDR = 0x35B

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.set_timer(0)  # init_tests() also resets the timer to 0; keep init's timestamp consistent
    self.safety.set_safety_hooks(CarParams.SafetyModel.fisker, 0)
    self.safety.init_tests()

  def _tx(self, bus):
    return self.safety.safety_tx_hook(common.make_msg(bus, self.ADDR, 8))

  def _fwd(self, bus):
    return self.safety.safety_fwd_hook(bus, self.ADDR)

  def test_tx_allowed_on_adas_bus_only(self):
    for param in (0, 1):
      self.safety.set_safety_hooks(CarParams.SafetyModel.fisker, param)
      self.assertTrue(self._tx(2))
      self.assertFalse(self._tx(0))
      self.assertFalse(self._tx(1))

  def test_forwarded_while_openpilot_not_relaying(self):
    # no overrides configured -> openpilot never sends 0x35B -> ICC's frame always forwarded
    for t in (0, TIMEOUT_US, 10 * TIMEOUT_US):
      self.safety.set_timer(t)
      self.assertEqual(self._fwd(0), 2)

  def test_blocked_while_openpilot_relays(self):
    for t in range(0, 5_000_000, 200_000):
      self.safety.set_timer(t)
      self.assertTrue(self._tx(2))
      self.assertEqual(self._fwd(0), -1)
    self.safety.set_timer(t + TIMEOUT_US - 1)
    self.assertEqual(self._fwd(0), -1)
    self.safety.set_timer(t + TIMEOUT_US)
    self.assertEqual(self._fwd(0), 2)

  def test_reset_on_safety_mode_init(self):
    self.assertTrue(self._tx(2))
    self.assertEqual(self._fwd(0), -1)
    self.safety.set_safety_hooks(CarParams.SafetyModel.fisker, 0)
    self.assertEqual(self._fwd(0), 2)

  def test_independent_of_0x52a(self):
    # relaying 0x52A doesn't block 0x35B, and vice versa
    self.assertTrue(self.safety.safety_tx_hook(common.make_msg(2, ICC_SETTINGS, dat=ICC_FRAME)))
    self.assertEqual(self._fwd(0), 2)
    self.safety.set_timer(TIMEOUT_US)
    self.assertTrue(self._tx(2))
    self.assertEqual(self._fwd(0), -1)
    self.assertEqual(self.safety.safety_fwd_hook(0, ICC_SETTINGS), 2)

  def test_adas_side_not_blocked(self):
    self.assertTrue(self._tx(2))
    self.assertEqual(self._fwd(2), 0)


class TestFiskerCruiseState(unittest.TestCase):
  """Cruise engagement follows the ADAS module's ACC state (ADAS_0x313, bus 2), and with the
  FiskerBasicCruise SP param also the VCU's basic cruise (VCU_0x358, bus 0)."""

  # ADAS_Sts_ACC_ICC: Active, Override, Standstill_active, Standstill_wait, Standstill_GoNotification
  ENGAGED_STATES = {3, 4, 5, 6, 11}
  FISKER_PARAM_SP_VCU_BASIC_CRUISE = 1

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self._init(vcu_basic_cruise=False)

  def tearDown(self):
    self.safety.set_current_safety_param_sp(0)   # libsafety is shared: leave the other tests the default

  def _init(self, vcu_basic_cruise):
    self.safety.set_current_safety_param_sp(self.FISKER_PARAM_SP_VCU_BASIC_CRUISE if vcu_basic_cruise else 0)
    self.safety.set_safety_hooks(CarParams.SafetyModel.fisker, 0)
    self.safety.init_tests()

  def _state_msg(self, addr, bus, acc_state):
    dat = bytearray(8)
    dat[4] = acc_state & 0x0F  # 4-bit @ Motorola start 35 -> data[4] low nibble
    return common.make_msg(bus, addr, dat=bytes(dat))

  def _rx_acc_state(self, acc_state, addr=0x313, bus=2):
    self.safety.safety_rx_hook(self._state_msg(addr, bus, acc_state))

  def test_engaged_states(self):
    for acc_state in range(16):
      with self.subTest(acc_state=acc_state):
        self._rx_acc_state(0)
        self.assertFalse(self.safety.get_controls_allowed())
        self._rx_acc_state(acc_state)
        self.assertEqual(self.safety.get_controls_allowed(), acc_state in self.ENGAGED_STATES)

  def test_disengage_on_acc_exit(self):
    for acc_state in set(range(16)) - self.ENGAGED_STATES:
      with self.subTest(acc_state=acc_state):
        self._rx_acc_state(0)
        self._rx_acc_state(3)
        self.assertTrue(self.safety.get_controls_allowed())
        self._rx_acc_state(acc_state)
        self.assertFalse(self.safety.get_controls_allowed())

  def test_stays_engaged_through_standstill(self):
    self._rx_acc_state(0)
    for acc_state in (3, 5, 6, 11, 3, 4):
      self._rx_acc_state(acc_state)
      self.assertTrue(self.safety.get_controls_allowed())

  def test_other_sources_ignored(self):
    # 0x313 only counts from the ADAS side (bus 2), 0x358 only from the vehicle side (bus 0)
    for addr, bus in ((0x358, 2), (0x313, 0)):
      with self.subTest(addr=hex(addr), bus=bus):
        self._rx_acc_state(0)
        self._rx_acc_state(3, addr=addr, bus=bus)
        self.assertFalse(self.safety.get_controls_allowed())

  def test_vcu_basic_cruise_ignored_by_default(self):
    # with ACC coded the VCU's basic cruise means nothing (0x358 isn't even an rx check)
    for vcu_state in (3, 4):
      with self.subTest(vcu_state=vcu_state):
        self._rx_acc_state(0)
        self._rx_acc_state(vcu_state, addr=0x358, bus=0)
        self.assertFalse(self.safety.get_controls_allowed())

  def test_vcu_basic_cruise_engages(self):
    # Cars without ACC coded (FiskerBasicCruise): ADAS stays Off, VCU basic cruise (0x358, bus 0) engages
    self._init(vcu_basic_cruise=True)
    for vcu_state in range(16):
      with self.subTest(vcu_state=vcu_state):
        self._rx_acc_state(0)
        self._rx_acc_state(0, addr=0x358, bus=0)
        self.assertFalse(self.safety.get_controls_allowed())
        self._rx_acc_state(vcu_state, addr=0x358, bus=0)
        self.assertEqual(self.safety.get_controls_allowed(), vcu_state in (3, 4))

  def test_acc_main_never_set(self):
    # MADS falling-edges on acc_main_on, so neither cruise source sets it (see fisker_rx_hook)
    self._init(vcu_basic_cruise=True)
    for addr, bus in ((0x313, 2), (0x358, 0)):
      for state in range(16):
        with self.subTest(addr=hex(addr), state=state):
          self._rx_acc_state(state, addr=addr, bus=bus)
          self.assertFalse(self.safety.get_acc_main_on())

  def test_adas_off_does_not_drop_vcu_cruise(self):
    self._init(vcu_basic_cruise=True)
    self._rx_acc_state(3, addr=0x358, bus=0)
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx_acc_state(0)  # ADAS ACC (not coded) keeps reporting Off
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx_acc_state(2, addr=0x358, bus=0)  # brake -> Standby
    self.assertFalse(self.safety.get_controls_allowed())


class TestFiskerSteerBaselineResync(unittest.TestCase):
  """While not injecting (OEM 0x1D0 passing through), the angle rate-limiter baseline
  (desired_angle_last) must track the measured wheel angle. Cruise stays on through the
  not-steering window, so the generic not-controls-allowed reset never fires; without the
  fisker-specific resync, a re-engage after the wheel moved crawls from a stale baseline and
  rejects frames until it catches up, and the EPS aborts (observed on-vehicle 2026-10-25)."""

  TX_MSGS = None
  ANGLE_ZERO = 12480

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.fisker, 0)
    self.safety.init_tests()

  def _meas(self, deg):
    raw = int(deg * 16) + self.ANGLE_ZERO
    dat = bytearray(8)
    dat[2] = (raw >> 8) & 0xFF
    dat[3] = raw & 0xFF
    self.safety.safety_rx_hook(common.make_msg(0, 0x1C2, dat=bytes(dat)))

  def test_baseline_tracks_measured_while_not_armed(self):
    # Engage cruise so controls ARE allowed (the generic reset would not fire here).
    dat = bytearray(8)
    dat[4] = 3
    self.safety.safety_rx_hook(common.make_msg(2, 0x313, dat=bytes(dat)))
    self.assertTrue(self.safety.get_controls_allowed())
    # Advance past the candidate-arm timeout so we count as "not injecting" (no 0x5D0 recently).
    self.safety.set_timer(1_000_000)
    # Driver turns the wheel to +40 deg while openpilot is not steering (no candidates).
    for _ in range(5):
      self._meas(40.0)
    # Baseline now sits at the measured angle, not a stale 0, so a re-engage near +40 passes.
    self.assertEqual(self.safety.get_desired_angle_last(), int(40.0 * 16))


class TestFiskerCanIgnition(unittest.TestCase):
  """The panda's voltage ignition line is never used on the Ocean (it reads high permanently),
  so CAN ignition from BCM_0x333.BCM_PwrMod (bus 0) is the only thing that starts openpilot."""

  PWR_MOD_RUN = 4
  COUNTER_MOD = 15  # BCM_333_AliveCounter, E2E P01: 0-14

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.init_tests()

  def _msg(self, pwr_mod, counter, bus=0, other_bits=0x00, other_byte1=0x00, length=8):
    dat = bytearray(length)
    dat[1] = other_byte1 | (counter & 0xF)  # 4-bit @ Motorola start 11 -> data[1] bits 3..0
    dat[2] = other_bits | ((pwr_mod & 0x7) << 3)  # 3-bit @ Motorola start 21 -> data[2] bits 5..3
    return common.make_msg(bus, 0x333, dat=bytes(dat))

  def _rx(self, pwr_mod, counter, read=True, **kwargs) -> bool:
    # ignition_can_cnt is panda's ignition timeout: each msg read resets it, an ignored one leaves it be
    self.safety.set_ignition_can_cnt(1234)
    self.safety.ignition_can_hook(self._msg(pwr_mod, counter, **kwargs))
    self.assertEqual(read, self.safety.get_ignition_can_cnt() == 0, "msg read" if read else "msg ignored")
    return self.safety.get_ignition_can()

  def test_ignition_on(self):
    for pwr_mod in range(8):
      with self.subTest(pwr_mod=pwr_mod):
        self.safety.init_tests()
        self.assertFalse(self._rx(pwr_mod, 0, read=False))
        self.assertEqual(self._rx(pwr_mod, 1), pwr_mod == self.PWR_MOD_RUN)

  def test_ignition_off(self):
    for pwr_mod in set(range(8)) - {self.PWR_MOD_RUN}:
      with self.subTest(pwr_mod=pwr_mod):
        self.safety.init_tests()
        self._rx(self.PWR_MOD_RUN, 0, read=False)
        self.assertTrue(self._rx(self.PWR_MOD_RUN, 1))
        self.assertFalse(self._rx(pwr_mod, 2))

  def test_counter_wrap(self):
    for counter in range(self.COUNTER_MOD):
      with self.subTest(counter=counter):
        self.safety.init_tests()
        self.assertFalse(self._rx(self.PWR_MOD_RUN, counter, read=False))
        self.assertTrue(self._rx(self.PWR_MOD_RUN, (counter + 1) % self.COUNTER_MOD))

  def test_counter_skipped_or_repeated(self):
    # a skipped or repeated counter isn't read, and the next consecutive one is
    for counter in range(self.COUNTER_MOD):
      with self.subTest(counter=counter):
        self.safety.init_tests()
        self._rx(self.PWR_MOD_RUN, counter, read=False)
        self.assertTrue(self._rx(self.PWR_MOD_RUN, (counter + 1) % self.COUNTER_MOD))
        self.assertTrue(self._rx(0, (counter + 3) % self.COUNTER_MOD, read=False))
        self.assertTrue(self._rx(0, (counter + 3) % self.COUNTER_MOD, read=False))
        self.assertFalse(self._rx(0, (counter + 4) % self.COUNTER_MOD))

  def test_counter_15_never_follows(self):
    # E2E P01 never sends 15, so 14 -> 15 and 15 -> 0 are both breaks in the sequence
    self._rx(self.PWR_MOD_RUN, 13, read=False)
    self.assertTrue(self._rx(self.PWR_MOD_RUN, 14))
    self.assertTrue(self._rx(0, 15, read=False))
    self.assertTrue(self._rx(0, 0, read=False))
    self.assertFalse(self._rx(0, 1))

  def test_init_resets_counter(self):
    self._rx(self.PWR_MOD_RUN, 0, read=False)
    self.safety.init_tests()
    self.assertFalse(self._rx(self.PWR_MOD_RUN, 1, read=False))

  def test_neighboring_signals_ignored(self):
    # BCM_PwrModVld (data[2] bits 7..6) and BCM_IG1Sts (bits 2..1) share the byte with BCM_PwrMod, and
    # BCM_KL15_Off_Announcement (data[1] bits 5..4) shares the byte with the counter
    for counter, (pwr_mod, on) in enumerate(((self.PWR_MOD_RUN, False), (self.PWR_MOD_RUN, True), (3, False))):
      self.assertEqual(on, self._rx(pwr_mod, counter, read=counter > 0, other_bits=0xC7, other_byte1=0xF0))

  def test_other_buses_and_lengths_ignored(self):
    # ignored outright: neither latched nor counted, so the next good msg still follows the last good one
    for bus, length in ((1, 8), (2, 8), (0, 16)):
      with self.subTest(bus=bus, length=length):
        self.safety.init_tests()
        self._rx(self.PWR_MOD_RUN, 0, read=False)
        self.assertTrue(self._rx(self.PWR_MOD_RUN, 1))
        self.assertTrue(self._rx(0, 2, read=False, bus=bus, length=length))
        self.assertFalse(self._rx(0, 2))


class TestIgnitionLineTrusted(unittest.TestCase):
  """The panda only believes the harness ignition line once bus 0 shows messages a Fisker never sends, and never once
  the Fisker's BCM has been seen, so one device can move between the Ocean (line always high) and another car."""

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.init_tests()

  def _trusted(self) -> bool:
    return bool(self.safety.get_ignition_line_trusted())

  def _rx(self, addr, length=8, bus=0):
    self.safety.ignition_can_hook(common.make_msg(bus, addr, dat=bytes(length)))

  def test_untrusted_at_start(self):
    self.assertFalse(self._trusted())

  def test_other_car_trusts_line(self):
    # five different addresses the Ocean never sends
    for i, addr in enumerate((0x100, 0x101, 0x103, 0x104, 0x105)):
      self.assertFalse(self._trusted(), addr)
      self._rx(addr)
      self.assertEqual(self._trusted(), i == 4)

  def test_repeats_count_once(self):
    for _ in range(10):
      self._rx(0x100)
    self.assertFalse(self._trusted())
    for addr in (0x101, 0x103, 0x101, 0x103, 0x101, 0x103):
      self._rx(addr)
    self.assertFalse(self._trusted())

  def test_fisker_traffic_keeps_line_untrusted(self):
    for addr, length in ((0x115, 8), (0x214, 16), (0x24C, 32), (0x318, 8), (0x6FC, 64), (0x6FD, 64), (0x020, 8)):
      self._rx(addr, length)
    self.assertFalse(self._trusted())

  def test_fisker_address_other_length_is_foreign(self):
    for addr in (0x115, 0x116, 0x117, 0x118, 0x119):
      self._rx(addr, 16)
    self.assertTrue(self._trusted())

  def test_addresses_past_the_fisker_table(self):
    # above the Ocean's highest bus 0 address (0x6FD), still below the diagnostics
    for addr in (0x6FE, 0x6FF, 0x6F0, 0x6F1, 0x6F2):
      self._rx(addr)
    self.assertTrue(self._trusted())

  def test_diagnostics_start_at_0x700(self):
    for addr in (0x100, 0x101, 0x103, 0x104, 0x700):
      self._rx(addr)
    self.assertFalse(self._trusted())
    self._rx(0x6FF)
    self.assertTrue(self._trusted())

  def test_diagnostics_other_buses_and_extended_ignored(self):
    for addr in range(0x7E0, 0x7E8):
      self._rx(addr)
    for bus in (1, 2):
      for addr in (0x100, 0x101, 0x103, 0x104, 0x105):
        self._rx(addr, bus=bus)
    for addr in (0x18DAF110, 0x18DAF111, 0x18DAF112, 0x18DAF113, 0x18DAF114):
      self._rx(addr)
    self.assertFalse(self._trusted())

  def test_fisker_bcm_untrusts_for_good(self):
    for addr in (0x100, 0x101, 0x103, 0x104, 0x105):
      self._rx(addr)
    self.assertTrue(self._trusted())
    self._rx(0x333)
    self.assertFalse(self._trusted())
    for addr in (0x106, 0x107, 0x108, 0x109, 0x10A):
      self._rx(addr)
    self.assertFalse(self._trusted())

  def test_fisker_bcm_other_bus_or_length(self):
    self._rx(0x333, bus=2)
    self._rx(0x333, length=16)
    for addr in (0x100, 0x101, 0x103, 0x104, 0x105):
      self._rx(addr)
    self.assertTrue(self._trusted())

  def test_can_ignition_unchanged_on_the_ocean(self):
    # the Ocean still starts from BCM_0x333 alone, whatever came before it
    for addr in (0x100, 0x101, 0x103, 0x104, 0x105):
      self._rx(addr)
    for counter in (0, 1):
      dat = bytearray(8)
      dat[1] = counter
      dat[2] = 4 << 3
      self.safety.ignition_can_hook(common.make_msg(0, 0x333, dat=bytes(dat)))
    self.assertTrue(self.safety.get_ignition_can())
    self.assertFalse(self._trusted())


class TestFiskerHooks(unittest.TestCase):
  """Signal decoding in the rx hook, actuator checks in the tx hook, and the forwarding blocks."""

  ANGLE_ZERO = 12480
  ACCEL_INACTIVE = 32773
  ACCEL_MAX = 36870
  LAT_RELAY_TIMEOUT_US = 60_000

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self._init(0)

  def _init(self, param):
    self.safety.set_timer(0)
    self.safety.set_safety_hooks(CarParams.SafetyModel.fisker, param)
    self.safety.init_tests()

  def _rx(self, addr, dat, bus=0):
    self.safety.safety_rx_hook(common.make_msg(bus, addr, dat=bytes(dat)))

  def _tx(self, addr, dat, bus=0):
    return self.safety.safety_tx_hook(common.make_msg(bus, addr, dat=bytes(dat)))

  def _u16_msg(self, raw):
    # angle (0x1D0) and accel (0x121) are both big-endian 16-bit in bytes 2,3
    dat = bytearray(8)
    dat[2], dat[3] = (raw >> 8) & 0xFF, raw & 0xFF
    return dat

  def test_driver_torque(self):
    for torque in (0, 100, 0xFFF):
      with self.subTest(torque=torque):
        dat = bytearray(8)
        dat[2], dat[3] = torque >> 4, (torque & 0xF) << 4
        self.safety.set_torque_driver(0, 0)
        self._rx(0x1C4, dat)
        self.assertEqual(self.safety.get_torque_driver_max(), torque)

  def test_vehicle_speed_and_brake(self):
    for brake in (False, True):
      with self.subTest(brake=brake):
        dat = bytearray(8)
        dat[1] = 0x40 if brake else 0xBF  # ESP_BrkPedlSts is bit 6; the others mustn't matter
        dat[5], dat[6] = 0x03, 0xE8       # 1000 * 0.1 km/h = 100 km/h
        self._rx(0x318, dat)
        self.assertEqual(self.safety.get_brake_pressed_prev(), brake)
        self.assertAlmostEqual(self.safety.get_vehicle_speed_max(), 100 / 3.6, places=3)

  def test_vehicle_moving(self):
    for whl, moving in ((0, False), (1, True), (0x3FFF, True)):
      with self.subTest(whl=whl):
        dat = bytearray(8)
        dat[1], dat[2] = 0xC0 | (whl >> 8), whl & 0xFF  # top two bits of byte 1 aren't the wheel speed
        self._rx(0x115, dat)
        self.assertEqual(self.safety.get_vehicle_moving(), moving)

  def test_mads_button_long_press_only(self):
    for value in range(4):
      with self.subTest(value=value):
        dat = bytearray(8)
        dat[4] = 0xFC | value
        self._rx(0x514, dat)
        self.assertEqual(self.safety.get_mads_button_press(), int(value == 2))

  def test_steer_angle(self):
    self.safety.set_controls_allowed(True)
    self.safety.set_desired_angle_last(0)
    self.assertTrue(self._tx(0x1D0, self._u16_msg(self.ANGLE_ZERO)))
    # a 90 deg jump in one frame is far past the rate limit
    self.assertFalse(self._tx(0x1D0, self._u16_msg(self.ANGLE_ZERO + 90 * 16)))

  def test_lateral_activation(self):
    for allowed in (False, True):
      for lat_req in range(4):
        with self.subTest(allowed=allowed, lat_req=lat_req):
          self.safety.set_controls_allowed(allowed)
          dat = bytearray(8)
          dat[3] = lat_req << 6
          self.assertEqual(self._tx(0x1C0, dat), allowed or lat_req == 0)

  def test_oem_lateral_activation_blocked_while_sending(self):
    self.safety.set_timer(1_000_000)
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x1C0), 0)  # idle until openpilot sends
    self.assertTrue(self._tx(0x1C0, bytearray(8)))
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x1C0), -1)
    self.safety.set_timer(1_000_000 + self.LAT_RELAY_TIMEOUT_US - 1)
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x1C0), -1)
    self.safety.set_timer(1_000_000 + self.LAT_RELAY_TIMEOUT_US)
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x1C0), 0)

  def test_accel(self):
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(0x121, self._u16_msg(self.ACCEL_INACTIVE)))  # only in the TX list with long
    self._init(1)
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(0x121, self._u16_msg(self.ACCEL_INACTIVE)))
    self.assertTrue(self._tx(0x121, self._u16_msg(self.ACCEL_MAX)))
    self.assertFalse(self._tx(0x121, self._u16_msg(self.ACCEL_MAX + 1)))
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(0x121, self._u16_msg(self.ACCEL_INACTIVE)))
    self.assertFalse(self._tx(0x121, self._u16_msg(self.ACCEL_MAX)))

  def test_injected_frames_kept_off_adas_bus(self):
    for long in (0, 1):
      self._init(long)
      for addr in (0x1D0, 0x1C0, 0x121, 0x117, 0x118):
        with self.subTest(long=long, addr=hex(addr)):
          blocked = addr in (0x1D0, 0x1C0) or bool(long)
          self.assertEqual(self.safety.safety_fwd_hook(0, addr), -1 if blocked else 2)

  def test_oem_accel_blocked_only_when_long_engaged(self):
    for long in (0, 1):
      for allowed in (False, True):
        with self.subTest(long=long, allowed=allowed):
          self._init(long)
          self.safety.set_controls_allowed(allowed)
          self.assertEqual(self.safety.safety_fwd_hook(2, 0x121), -1 if (long and allowed) else 0)


if __name__ == "__main__":
  unittest.main()
