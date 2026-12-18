#ifndef BOARD_DRIVERS_CAN_COMMON_H
#define BOARD_DRIVERS_CAN_COMMON_H

#include "board/drivers/drivers.h"
#include "opendbc/safety/ignition.h"

uint32_t safety_tx_blocked = 0;
uint32_t safety_rx_invalid = 0;
uint32_t tx_buffer_overflow = 0;
uint32_t rx_buffer_overflow = 0;

// Per TX queue (indexed by bus number) since boot, read with control request 0xc7 (can_tx_stats_t)
static uint32_t can_tx_fwd_drop[PANDA_CAN_CNT];   // forwarded frames dropped to keep the host reserve free
static uint32_t can_tx_host_drop[PANDA_CAN_CNT];  // host frames dropped because their queue was full
static uint16_t can_tx_max_depth[PANDA_CAN_CNT];  // most frames queued since the last 0xc7 read
static uint32_t can_tx_age_drop[PANDA_CAN_CNT];   // host frames dropped because they waited too long in the queue

can_health_t can_health[PANDA_CAN_CNT] = {{0}, {0}, {0}};

bool can_silent = true;
bool can_loopback = false;

// ********************* instantiate queues *********************
#define can_buffer(x, size) \
  static CANPacket_t elems_##x[size]; \
  extern can_ring can_##x; \
  can_ring can_##x = { .w_ptr = 0, .r_ptr = 0, .fifo_size = (size), .elems = (CANPacket_t *)&(elems_##x) };

#define CAN_RX_BUFFER_SIZE 4096U
#define CAN_TX_BUFFER_SIZE 416U

#ifdef STM32H7
// ITCM RAM and DTCM RAM are the fastest for Cortex-M7 core access
__attribute__((section(".axisram"))) can_buffer(rx_q, CAN_RX_BUFFER_SIZE)
__attribute__((section(".itcmram"))) can_buffer(tx1_q, CAN_TX_BUFFER_SIZE)
__attribute__((section(".itcmram"))) can_buffer(tx2_q, CAN_TX_BUFFER_SIZE)
#else  // kept for PC
can_buffer(rx_q, CAN_RX_BUFFER_SIZE)
can_buffer(tx1_q, CAN_TX_BUFFER_SIZE)
can_buffer(tx2_q, CAN_TX_BUFFER_SIZE)
#endif
can_buffer(tx3_q, CAN_TX_BUFFER_SIZE)

// FIXME:
// cppcheck-suppress misra-c2012-9.3
can_ring *can_queues[PANDA_CAN_CNT] = {&can_tx1_q, &can_tx2_q, &can_tx3_q};

// ********************* interrupt safe queue *********************
bool can_pop(can_ring *q, CANPacket_t *elem) {
  bool ret = false;

  ENTER_CRITICAL();
  if (q->w_ptr != q->r_ptr) {
    *elem = q->elems[q->r_ptr];
    if ((q->r_ptr + 1U) == q->fifo_size) {
      q->r_ptr = 0;
    } else {
      q->r_ptr += 1U;
    }
    ret = true;
  }
  EXIT_CRITICAL();

  return ret;
}

bool can_push(can_ring *q, const CANPacket_t *elem) {
  bool ret = false;
  uint32_t next_w_ptr;

  ENTER_CRITICAL();
  if ((q->w_ptr + 1U) == q->fifo_size) {
    next_w_ptr = 0;
  } else {
    next_w_ptr = q->w_ptr + 1U;
  }
  if (next_w_ptr != q->r_ptr) {
    q->elems[q->w_ptr] = *elem;
    q->w_ptr = next_w_ptr;
    ret = true;
  }
  EXIT_CRITICAL();
  if (!ret) {
    print("can_push failed!\n");
  }
  return ret;
}

uint32_t can_slots_empty(const can_ring *q) {
  uint32_t ret = 0;

  ENTER_CRITICAL();
  if (q->w_ptr >= q->r_ptr) {
    ret = q->fifo_size - 1U - q->w_ptr + q->r_ptr;
  } else {
    ret = q->r_ptr - q->w_ptr - 1U;
  }
  EXIT_CRITICAL();

  return ret;
}

void can_clear(can_ring *q) {
  ENTER_CRITICAL();
  q->w_ptr = 0;
  q->r_ptr = 0;
  EXIT_CRITICAL();
  // handle TX buffer full with zero ECUs awake on the bus
  refresh_can_tx_slots_available();
}

// assign CAN numbering
// bus num: CAN Bus numbers in panda, sent to/from USB
//    Min: 0; Max: 127; Bit 7 marks message as receipt (bus 129 is receipt for but 1)
// cans: Look up MCU can interface from bus number
// can number: numeric lookup for MCU CAN interfaces (0 = CAN1, 1 = CAN2, etc);
// bus_lookup: Translates from 'can number' to 'bus number'.
// can_num_lookup: Translates from 'bus number' to 'can number'.
// forwarding bus: If >= 0, forward all messages from this bus to the specified bus.

// Helpers
// Panda:       Bus 0=CAN1   Bus 1=CAN2   Bus 2=CAN3
bus_config_t bus_config[PANDA_CAN_CNT] = {
  { .bus_lookup = 0U, .can_num_lookup = 0U, .can_speed = 5000U, .can_data_speed = 20000U, .canfd_auto = false, .canfd_enabled = false, .brs_enabled = false, .canfd_non_iso = false },
  { .bus_lookup = 1U, .can_num_lookup = 1U, .can_speed = 5000U, .can_data_speed = 20000U, .canfd_auto = false, .canfd_enabled = false, .brs_enabled = false, .canfd_non_iso = false },
  { .bus_lookup = 2U, .can_num_lookup = 2U, .can_speed = 5000U, .can_data_speed = 20000U, .canfd_auto = false, .canfd_enabled = false, .brs_enabled = false, .canfd_non_iso = false },
};

void can_init_all(void) {
  for (uint8_t i=0U; i < PANDA_CAN_CNT; i++) {
    bus_config[i].canfd_enabled = false;
    can_clear(can_queues[i]);
    (void)can_init(i);
  }
}

void can_set_orientation(bool flipped) {
  bus_config[0].bus_lookup = flipped ? 2U : 0U;
  bus_config[0].can_num_lookup = flipped ? 2U : 0U;
  bus_config[2].bus_lookup = flipped ? 0U : 2U;
  bus_config[2].can_num_lookup = flipped ? 0U : 2U;
}

// A host write is refused until there's room for it: over SPI (NACK) until each bus it has frames for can take them all,
// over USB (NAK) until every TX queue can take a full write. Forwarded frames must never be what leaves no room: a
// backed-up bus (bus 2 forwarding behind a slow camera bus) would then stop host TX, the car's control frames on the
// other buses included, since each write carries frames for several. So forwarding never fills the last
// CAN_TX_HOST_RESERVE slots of a queue: past
// that depth a forwarded frame is dropped and counted (can_tx_fwd_drop), and the host keeps a full SPI write plus one
// control cycle of its own frames.
#define CAN_TX_HOST_RESERVE (MAX_CAN_MSGS_PER_SPI_BULK_TRANSFER + 16U)

// A host frame leaves its TX queue no later than this after it went in, or it is dropped (can_tx_pop). The host gives
// a write up 40 ms after card made the message (pandad sendcan_age.h), so a frame reaches the TX FIFO at most 50 ms
// after card made it. Normally a host frame waits well under 1 ms: bus 0 has no forwarded backlog, and pandad's sendcan
// to TX echo, RX batching included, is at most 18 ms in clean driving. 10 ms is a 100 Hz control cycle: by then the
// next message has a newer copy of the frame, and the panda's MDPS copy window (40 ms) would refuse a copy that old.
// Only host frames are bounded: forwarded frames keep their order and are limited by CAN_TX_HOST_RESERVE instead.
#define CAN_TX_MAX_QUEUE_AGE_US 10000U

// when each queued frame went in, by queue slot, and whether it came from the host
static uint32_t can_tx_queued_us[PANDA_CAN_CNT][CAN_TX_BUFFER_SIZE];
static bool can_tx_queued_host[PANDA_CAN_CNT][CAN_TX_BUFFER_SIZE];

// push to a TX queue and note the slot's time and origin, as one step. Call with interrupts disabled
static bool can_tx_push(uint8_t bus_number, const CANPacket_t *to_push, bool from_host) {
  can_ring *q = can_queues[bus_number];
  uint32_t slot = q->w_ptr;
  bool pushed = can_push(q, to_push);
  if (pushed) {
    can_tx_queued_us[bus_number][slot] = microsecond_timer_get();
    can_tx_queued_host[bus_number][slot] = from_host;
  }
  return pushed;
}

// The next frame to send from a TX queue (the TX interrupt). A host frame that waited past CAN_TX_MAX_QUEUE_AGE_US is
// dropped and counted instead, and the one after it is tried; a dropped frame is never echoed to the host
bool can_tx_pop(uint8_t bus_number, CANPacket_t *to_send) {
  bool found = false;
  bool more = true;
  ENTER_CRITICAL();
  uint32_t now = microsecond_timer_get();
  while (more) {
    can_ring *q = can_queues[bus_number];
    uint32_t slot = q->r_ptr;
    more = can_pop(q, to_send);
    if (more) {
      if (can_tx_queued_host[bus_number][slot] && ((now - can_tx_queued_us[bus_number][slot]) > CAN_TX_MAX_QUEUE_AGE_US)) {
        can_tx_age_drop[bus_number] += 1U;
      } else {
        found = true;
        more = false;
      }
    }
  }
  EXIT_CRITICAL();
  return found;
}

static void can_tx_note_depth(uint8_t bus_number, uint32_t slots_empty) {
  uint32_t depth = can_queues[bus_number]->fifo_size - 1U - slots_empty;
  if (depth > can_tx_max_depth[bus_number]) {
    can_tx_max_depth[bus_number] = (uint16_t)depth;
  }
}

// Forward a received frame to bus_number (already checksummed). Called from the RX interrupt.
void can_forward(const CANPacket_t *to_send, uint8_t bus_number) {
  if (bus_number < PANDA_CAN_CNT) {
    const can_ring *q = can_queues[bus_number];
    bool queued = false;
    ENTER_CRITICAL();  // the host (USB/SPI) also pushes: check and push as one
    uint32_t empty = can_slots_empty(q);
    if (empty > CAN_TX_HOST_RESERVE) {
      queued = can_tx_push(bus_number, to_send, false);
      can_tx_note_depth(bus_number, empty - 1U);
    } else {
      can_tx_fwd_drop[bus_number] += 1U;
    }
    EXIT_CRITICAL();
    if (queued) {
      process_can(CAN_NUM_FROM_BUS_NUM(bus_number));
    }
  }
}

void can_tx_stats_take(can_tx_stats_t *stats) {
  ENTER_CRITICAL();
  for (uint8_t i = 0U; i < PANDA_CAN_CNT; i++) {
    stats->depth[i] = (uint16_t)(can_queues[i]->fifo_size - 1U - can_slots_empty(can_queues[i]));
    stats->max_depth[i] = can_tx_max_depth[i];
    stats->fwd_drop[i] = can_tx_fwd_drop[i];
    stats->host_drop[i] = can_tx_host_drop[i];
    stats->age_drop[i] = can_tx_age_drop[i];
    can_tx_max_depth[i] = stats->depth[i];
  }
  EXIT_CRITICAL();
}

bool can_tx_check_min_slots_free(uint32_t min) {
  return
    (can_slots_empty(&can_tx1_q) >= min) &&
    (can_slots_empty(&can_tx2_q) >= min) &&
    (can_slots_empty(&can_tx3_q) >= min);
}

static uint8_t calculate_checksum(const uint8_t *dat, uint32_t len) {
  uint8_t checksum = 0U;
  for (uint32_t i = 0U; i < len; i++) {
    checksum ^= dat[i];
  }
  return checksum;
}

void can_set_checksum(CANPacket_t *packet) {
  packet->checksum = 0U;
  packet->checksum = calculate_checksum((uint8_t *) packet, CANPACKET_HEAD_SIZE + GET_LEN(packet));
}

bool can_check_checksum(CANPacket_t *packet) {
  return (calculate_checksum((uint8_t *) packet, CANPACKET_HEAD_SIZE + GET_LEN(packet)) == 0U);
}

void can_send(CANPacket_t *to_push, uint8_t bus_number, bool skip_tx_hook) {
  // a host frame for a full queue is dropped before the safety hook sees it, so safety state never runs ahead of the
  // wire. Forwarding leaves the host CAN_TX_HOST_RESERVE slots, so a slot found free here is still free at the push.
  bool host_queue_full = !skip_tx_hook && (bus_number < PANDA_CAN_CNT) && (can_slots_empty(can_queues[bus_number]) == 0U);
  if (host_queue_full) {
    can_tx_host_drop[bus_number] += 1U;
    tx_buffer_overflow += 1U;
  } else {
    bool tx_allowed = skip_tx_hook;
    bool held = false;
    if (!tx_allowed) {
      mpu_safety_open();
      tx_allowed = safety_tx_hook(to_push) != 0;
      held = tx_allowed && safety_tx_held(to_push);
      mpu_safety_close();
    }
    if (tx_allowed) {
      // a held frame stays with the safety mode, which sends it itself (safety_rx_tx_hook)
      if (!held && (bus_number < PANDA_CAN_CNT)) {
        // add CAN packet to send queue
        ENTER_CRITICAL();
        tx_buffer_overflow += can_tx_push(bus_number, to_push, !skip_tx_hook) ? 0U : 1U;
        can_tx_note_depth(bus_number, can_slots_empty(can_queues[bus_number]));
        EXIT_CRITICAL();
        process_can(CAN_NUM_FROM_BUS_NUM(bus_number));
      }
    } else {
      safety_tx_blocked += 1U;
      to_push->returned = 0U;
      to_push->rejected = 1U;

      // data changed
      can_set_checksum(to_push);
      rx_buffer_overflow += can_push(&can_rx_q, to_push) ? 0U : 1U;
    }
  }
}

bool is_speed_valid(uint32_t speed, const uint32_t *all_speeds, uint8_t len) {
  bool ret = false;
  for (uint8_t i = 0U; i < len; i++) {
    if (all_speeds[i] == speed) {
      ret = true;
    }
  }
  return ret;
}

#endif  // BOARD_DRIVERS_CAN_COMMON_H
