#ifndef SAFETY_IGNITION_H
#define SAFETY_IGNITION_H

#include <stdbool.h>
#include <stdint.h>

#include "opendbc/safety/can.h"
#include "opendbc/safety/helpers.h"

// read and reset by panda's firmware
extern bool ignition_can;
extern uint32_t ignition_can_cnt;
void ignition_can_reset(void);
void ignition_can_hook(const CANPacket_t *msg);
// read by panda's firmware: whether to believe the harness ignition line (see ignition_line_check)
extern bool ignition_line_trusted;

// the counters are at most 4 bits, so this marks that no previous counter was seen
#define IGNITION_NO_COUNTER 0xFFU

bool ignition_can = false;
uint32_t ignition_can_cnt = 0U;

// previous message counter per ignition message, IGNITION_NO_COUNTER if none was seen yet
static uint8_t prev_counter_rivian = IGNITION_NO_COUNTER;
static uint8_t prev_counter_tesla = IGNITION_NO_COUNTER;
static uint8_t prev_counter_vw_meb = IGNITION_NO_COUNTER;
static uint8_t prev_counter_psa[3] = {IGNITION_NO_COUNTER, IGNITION_NO_COUNTER, IGNITION_NO_COUNTER};
static uint8_t prev_counter_fisker = IGNITION_NO_COUNTER;

// ---- Whether the harness ignition line can be believed (sunnypilot fork, Fisker Ocean) ----
// The Fisker Ocean's harness holds the ignition line high all the time, so on that car the BCM's power mode on CAN
// (BCM_0x333, below) is the only ignition source, and a line that's always on would keep the device up and the panda
// awake. A device that moves between a Fisker and another car can't know ahead of time which one it's plugged into,
// so the line only counts once bus 0 has carried IGNITION_FOREIGN_MSGS different messages that the Fisker never sends,
// and never once the Fisker's BCM has been seen. Both latch until the panda resets; unplugging the device to move it
// power cycles the panda. On a sleeping Fisker bus nothing arrives, so the line stays untrusted there as well.
#define IGNITION_FOREIGN_MSGS 5U
bool ignition_line_trusted = false;
static bool ignition_fisker_seen = false;
static uint8_t ignition_foreign_cnt = 0U;

// every message the Fisker Ocean sends on bus 0, from its CAN fingerprints (opendbc/car/fisker/fingerprints.py), by address
#define FISKER_BUS0_MSGS 164
static bool fisker_bus0_msg(uint32_t addr, uint32_t len) {
  static const uint16_t fisker_bus0_addrs[FISKER_BUS0_MSGS] = {
    0x020U, 0x036U, 0x053U, 0x059U, 0x0EDU, 0x102U, 0x112U, 0x113U, 0x114U, 0x115U, 0x116U, 0x117U,
    0x118U, 0x119U, 0x120U, 0x121U, 0x125U, 0x12AU, 0x150U, 0x151U, 0x159U, 0x170U, 0x174U, 0x175U,
    0x176U, 0x177U, 0x178U, 0x179U, 0x1B6U, 0x1B8U, 0x1BAU, 0x1C0U, 0x1C2U, 0x1C4U, 0x1D0U, 0x1FEU,
    0x20AU, 0x20BU, 0x20CU, 0x20DU, 0x20EU, 0x20FU, 0x210U, 0x214U, 0x219U, 0x225U, 0x24CU, 0x250U,
    0x251U, 0x252U, 0x255U, 0x268U, 0x2A6U, 0x2ACU, 0x2C7U, 0x2CAU, 0x2CDU, 0x2D0U, 0x2D3U, 0x2D6U,
    0x2D9U, 0x2DCU, 0x2DFU, 0x2E2U, 0x2E5U, 0x2E8U, 0x2E9U, 0x2EAU, 0x2FFU, 0x30AU, 0x310U, 0x311U,
    0x313U, 0x314U, 0x315U, 0x316U, 0x317U, 0x318U, 0x31AU, 0x31BU, 0x31CU, 0x321U, 0x32BU, 0x32DU,
    0x32FU, 0x331U, 0x332U, 0x333U, 0x334U, 0x335U, 0x336U, 0x339U, 0x33BU, 0x33DU, 0x33FU, 0x340U,
    0x342U, 0x343U, 0x345U, 0x348U, 0x34BU, 0x34DU, 0x34FU, 0x350U, 0x351U, 0x352U, 0x353U, 0x356U,
    0x357U, 0x358U, 0x359U, 0x35BU, 0x361U, 0x362U, 0x364U, 0x369U, 0x36BU, 0x36DU, 0x373U, 0x37BU,
    0x380U, 0x383U, 0x387U, 0x3DDU, 0x429U, 0x42DU, 0x42EU, 0x43EU, 0x471U, 0x475U, 0x481U, 0x482U,
    0x487U, 0x492U, 0x4F0U, 0x4F4U, 0x507U, 0x511U, 0x513U, 0x514U, 0x51EU, 0x525U, 0x526U, 0x527U,
    0x529U, 0x52AU, 0x531U, 0x582U, 0x5C4U, 0x610U, 0x62FU, 0x659U, 0x676U, 0x67EU, 0x680U, 0x687U,
    0x689U, 0x68AU, 0x6E0U, 0x6E5U, 0x6E6U, 0x6E7U, 0x6FCU, 0x6FDU,
  };
  static const uint8_t fisker_bus0_lens[FISKER_BUS0_MSGS] = {
    8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U,
    8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U,
    8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 16U, 8U, 8U, 32U, 8U,
    8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U,
    8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U,
    8U, 8U, 8U, 8U, 8U, 16U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U,
    8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U,
    8U, 8U, 8U, 8U, 8U, 8U, 8U, 16U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U,
    8U, 8U, 8U, 8U, 8U, 8U, 8U, 16U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U,
    8U, 8U, 8U, 8U, 16U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U, 8U,
    8U, 8U, 64U, 64U,
  };

  int lo = 0;
  int hi = FISKER_BUS0_MSGS - 1;
  bool found = false;
  while ((lo <= hi) && !found) {
    const int mid = (lo + hi) / 2;
    const uint32_t mid_addr = fisker_bus0_addrs[mid];
    if (mid_addr == addr) {
      found = fisker_bus0_lens[mid] == len;
      lo = hi + 1;
    } else if (mid_addr < addr) {
      lo = mid + 1;
    } else {
      hi = mid - 1;
    }
  }
  return found;
}

static void ignition_line_check(const CANPacket_t *msg) {
  if (msg->bus == 0U) {
    const uint32_t len = dlc_to_len[msg->data_len_code];
    if ((msg->addr == 0x333U) && (len == 8U)) {
      ignition_fisker_seen = true;
    }
    // diagnostics (0x700 and up) and extended addresses can show up on any car
    if (!ignition_fisker_seen && (ignition_foreign_cnt < IGNITION_FOREIGN_MSGS) && (msg->extended == 0U) && (msg->addr < 0x700U) &&
        !fisker_bus0_msg(msg->addr, len)) {
      static uint32_t ignition_foreign_addrs[IGNITION_FOREIGN_MSGS];
      bool counted = false;
      for (uint8_t i = 0U; i < ignition_foreign_cnt; i++) {
        if (ignition_foreign_addrs[i] == msg->addr) {
          counted = true;
        }
      }
      if (!counted) {
        ignition_foreign_addrs[ignition_foreign_cnt] = msg->addr;
        ignition_foreign_cnt += 1U;
      }
    }
  }
  ignition_line_trusted = (ignition_foreign_cnt >= IGNITION_FOREIGN_MSGS) && !ignition_fisker_seen;
}

void ignition_can_reset(void) {
  ignition_can = false;
  ignition_can_cnt = 0U;
  prev_counter_rivian = IGNITION_NO_COUNTER;
  prev_counter_tesla = IGNITION_NO_COUNTER;
  prev_counter_vw_meb = IGNITION_NO_COUNTER;
  for (int i = 0; i < 3; i++) {
    prev_counter_psa[i] = IGNITION_NO_COUNTER;
  }
  prev_counter_fisker = IGNITION_NO_COUNTER;
  // the panda never calls this (its latches only reset with it), the tests do
  ignition_line_trusted = false;
  ignition_fisker_seen = false;
  ignition_foreign_cnt = 0U;
}

void ignition_can_hook(const CANPacket_t *msg) {
  ignition_line_check(msg);

  // GM exception
  if (msg_matches(msg, 0x1F1U, 0U, 8U)) {
    // SystemPowerMode (2=Run, 3=Crank Request)
    ignition_can = GET_BIT(msg, 1U);
    ignition_can_cnt = 0U;
  }

  // Rivian R1S/T GEN1 exception
  if (msg_matches(msg, 0x152U, 0U, 8U)) {
    // 0x152 overlaps with Subaru pre-global which has this bit as the high beam
    uint8_t counter = msg->data[1] & 0xFU;  // max is only 14

    if ((prev_counter_rivian != IGNITION_NO_COUNTER) && (counter == ((prev_counter_rivian + 1U) % 15U))) {
      // VDM_OutputSignals->VDM_EpasPowerMode
      ignition_can = ((msg->data[7] >> 4U) & 0x3U) == 1U;  // VDM_EpasPowerMode_Drive_On=1
      ignition_can_cnt = 0U;
    }
    prev_counter_rivian = counter;
  }

  // Tesla Model 3/Y exception
  if (msg_matches(msg, 0x221U, 0U, 8U)) {
    // 0x221 overlaps with Rivian which has random data on byte 0
    uint8_t counter = msg->data[6] >> 4;

    if ((prev_counter_tesla != IGNITION_NO_COUNTER) && (counter == ((prev_counter_tesla + 1U) % 16U))) {
      // VCFRONT_LVPowerState->VCFRONT_vehiclePowerState
      uint8_t power_state = (msg->data[0] >> 5U) & 0x3U;
      ignition_can = power_state == 0x3U;  // VEHICLE_POWER_STATE_DRIVE=3
      ignition_can_cnt = 0U;
    }
    prev_counter_tesla = counter;
  }

  // Mazda exception
  if (msg_matches(msg, 0x9EU, 0U, 8U)) {
    ignition_can = (msg->data[0] >> 5) == 0x6U;
    ignition_can_cnt = 0U;
  }

  // Volkswagen MEB exception
  if (msg_matches(msg, 0x3C0U, 0U, 4U)) {
    uint8_t counter = msg->data[1] & 0xFU;

    if ((prev_counter_vw_meb != IGNITION_NO_COUNTER) && (counter == ((prev_counter_vw_meb + 1U) % 16U))) {
      // Klemmen_Status_01->ZAS_Kl_15
      ignition_can = GET_BIT(msg, 17U);
      ignition_can_cnt = 0U;
    }
    prev_counter_vw_meb = counter;
  }

  // PSA exception, the BSI is on bus 2 and only reaches bus 0 while the relay is open
  if (msg_matches(msg, 0x432U, 0U, 8U) || msg_matches(msg, 0x432U, 2U, 8U)) {
    uint8_t counter = msg->data[1] & 0xFU;

    if ((prev_counter_psa[msg->bus] != IGNITION_NO_COUNTER) && (counter == ((prev_counter_psa[msg->bus] + 1U) % 16U))) {
      // IS_DAT_BSI_432->ETAT_PRINCIP_SEV (0=stop, 1=ignition on, 2=cranking)
      ignition_can = (msg->data[6] & 0x3U) != 0U;
      ignition_can_cnt = 0U;
    }
    prev_counter_psa[msg->bus] = counter;
  }

  // Fisker Ocean exception (sunnypilot fork): no switched ignition line on its harness, see ignition_line_check
  if (msg_matches(msg, 0x333U, 0U, 8U)) {
    // 0x333 is also a Ford address, so only read it while its E2E AliveCounter (BCM_333_AliveCounter, data[1] low
    // nibble) counts up by one, 0-14 like every E2E P01 message on the Ocean
    uint8_t counter = msg->data[1] & 0xFU;

    if ((prev_counter_fisker != IGNITION_NO_COUNTER) && (counter == ((prev_counter_fisker + 1U) % 15U))) {
      // BCM_0x333->BCM_PwrMod (21|3: data[2] bits 5..3), 4=Run. A steady 20 Hz, well inside panda's 2 s ignition timeout
      ignition_can = ((msg->data[2] >> 3) & 0x7U) == 4U;
      ignition_can_cnt = 0U;
    }
    prev_counter_fisker = counter;
  }
}

#endif  // SAFETY_IGNITION_H
