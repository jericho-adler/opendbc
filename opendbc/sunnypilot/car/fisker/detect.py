"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Telling a Fisker Ocean's bus apart before the FW query.

The Ocean is identified by its CAN fingerprint alone and has nothing to FW query, and the query's requests (sent to
every brand's ECU addresses, with OBD multiplexing) only slow its start. A device that moves between an Ocean and
another car can't skip the query everywhere, since many cars (the Hyundai CAN FD ones included) are only identified
by FW. So card's fingerprinting skips it only when a short look at bus 0 shows nothing but the Ocean's own messages.
"""
from opendbc.car.can_definitions import CanRecvCallable
from opendbc.car.fisker.fingerprints import FINGERPRINTS
from opendbc.car.fisker.values import CAR

# 0.2 s of CAN; any other car's bus fails at its first message the Ocean never sends
DETECT_FRAMES = 20
# at least this many messages must match, so an empty or nearly silent bus isn't taken for an Ocean
MIN_MSGS = 50


def fisker_on_bus(can_recv: CanRecvCallable, frames: int = DETECT_FRAMES) -> bool:
  candidates = list(FINGERPRINTS[CAR.FISKER_OCEAN])
  seen = 0
  for _ in range(frames):
    for packet in can_recv(wait_for_one=True):
      for can in packet:
        # like can_fingerprint: bus 0, standard addresses, no VIN query traffic
        if can.src != 0 or can.address >= 0x800 or can.address in (0x7df, 0x7e0, 0x7e8):
          continue
        candidates = [fp for fp in candidates if fp.get(can.address) == len(can.dat)]
        if not candidates:
          return False
        seen += 1
  return seen >= MIN_MSGS
