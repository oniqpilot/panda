#ifndef BOARD_DRIVERS_CAN_COMMON_H
#define BOARD_DRIVERS_CAN_COMMON_H

#include "board/drivers/drivers.h"
#include "opendbc/safety/ignition.h"

uint32_t safety_tx_blocked = 0;
uint32_t safety_rx_invalid = 0;
uint32_t tx_buffer_overflow = 0;
uint32_t rx_buffer_overflow = 0;

// Per TX queue (indexed by bus number) since boot, read with control request 0xc7 (can_tx_stats_t)
static uint32_t can_tx_fwd_drop[PANDA_CAN_CNT];   // forwarded frames dropped because the forwarding lane was full
static uint32_t can_tx_host_drop[PANDA_CAN_CNT];  // host frames dropped because their queue was full
static uint16_t can_tx_max_depth[PANDA_CAN_CNT];  // most frames queued (both lanes) since the last 0xc7 read
static uint32_t can_tx_wait_nack[PANDA_CAN_CNT];  // SPI writes refused because the queue's head frame waited too long
static uint32_t can_tx_age_drop[PANDA_CAN_CNT];   // stateless host frames dropped when taken too late (can_tx_next)

can_health_t can_health[PANDA_CAN_CNT] = {{0}, {0}, {0}};

bool can_silent = true;
bool can_loopback = false;

// ********************* instantiate queues *********************
#define can_buffer(x, size) \
  static CANPacket_t elems_##x[size]; \
  extern can_ring can_##x; \
  can_ring can_##x = { .w_ptr = 0, .r_ptr = 0, .fifo_size = (size), .elems = (CANPacket_t *)&(elems_##x) };

#define CAN_RX_BUFFER_SIZE 4096U

// Each bus has two TX lanes, sent host lane first (can_tx_next): the host's frames (and the panda's own held frame) and
// frames forwarded from another bus. A host frame therefore never waits behind forwarded frames, only behind the one
// frame in the FDCAN TX FIFO (FDCAN_TX_FIFO_EL_CNT is 1) and the host frames before it: a slow bus that backs up with
// forwarding (seg 30: bus 0 -> 2 behind a slow camera bus) no longer delays openpilot's MDPS copy to the camera.
// The two lanes split the 416 slots the single queue had. The host lane holds a full SPI write plus one control cycle
// (MAX_CAN_MSGS_PER_SPI_BULK_TRANSFER + 16); forwarding is capped at the 229 frames it could queue before, past which a
// forwarded frame is dropped and counted (can_tx_fwd_drop). Forwarding can never leave the host without room.
#define CAN_TX_HOST_SIZE (MAX_CAN_MSGS_PER_SPI_BULK_TRANSFER + 16U + 1U)  // 187: 186 usable
#define CAN_TX_FWD_SIZE 230U                                               // 229 usable

#ifdef STM32H7
// ITCM RAM and DTCM RAM are the fastest for Cortex-M7 core access
__attribute__((section(".axisram"))) can_buffer(rx_q, CAN_RX_BUFFER_SIZE)
__attribute__((section(".itcmram"))) can_buffer(tx1_q, CAN_TX_HOST_SIZE)
__attribute__((section(".itcmram"))) can_buffer(tx2_q, CAN_TX_HOST_SIZE)
__attribute__((section(".itcmram"))) can_buffer(fwd1_q, CAN_TX_FWD_SIZE)
__attribute__((section(".itcmram"))) can_buffer(fwd2_q, CAN_TX_FWD_SIZE)
#else  // kept for PC
can_buffer(rx_q, CAN_RX_BUFFER_SIZE)
can_buffer(tx1_q, CAN_TX_HOST_SIZE)
can_buffer(tx2_q, CAN_TX_HOST_SIZE)
can_buffer(fwd1_q, CAN_TX_FWD_SIZE)
can_buffer(fwd2_q, CAN_TX_FWD_SIZE)
#endif
can_buffer(tx3_q, CAN_TX_HOST_SIZE)
can_buffer(fwd3_q, CAN_TX_FWD_SIZE)

// the host lanes, by bus number (what host writes are admitted into)
// FIXME:
// cppcheck-suppress misra-c2012-9.3
can_ring *can_queues[PANDA_CAN_CNT] = {&can_tx1_q, &can_tx2_q, &can_tx3_q};
// the forwarding lanes, by bus number
// cppcheck-suppress misra-c2012-9.3
static can_ring *can_fwd_queues[PANDA_CAN_CNT] = {&can_fwd1_q, &can_fwd2_q, &can_fwd3_q};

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

// empty both TX lanes of a bus
static bool can_tx_after_stall[PANDA_CAN_CNT];

void can_tx_clear(uint8_t bus_number) {
  can_clear(can_fwd_queues[bus_number]);
  can_clear(can_queues[bus_number]);
  can_tx_after_stall[bus_number] = false;
}

// true if neither TX lane of bus_number holds a frame
bool can_tx_lanes_empty(uint8_t bus_number) {
  const can_ring *h = can_queues[bus_number];
  const can_ring *f = can_fwd_queues[bus_number];
  return (h->w_ptr == h->r_ptr) && (f->w_ptr == f->r_ptr);
}

// frames in both TX lanes of bus_number
static uint32_t can_tx_depth(uint8_t bus_number) {
  return (can_queues[bus_number]->fifo_size - 1U - can_slots_empty(can_queues[bus_number])) +
         (can_fwd_queues[bus_number]->fifo_size - 1U - can_slots_empty(can_fwd_queues[bus_number]));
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
    can_tx_clear(i);
    (void)can_init(i);
  }
}

void can_set_orientation(bool flipped) {
  bus_config[0].bus_lookup = flipped ? 2U : 0U;
  bus_config[0].can_num_lookup = flipped ? 2U : 0U;
  bus_config[2].bus_lookup = flipped ? 0U : 2U;
  bus_config[2].can_num_lookup = flipped ? 0U : 2U;
}

// A host write is refused until there's room for it in the host lane: over SPI (NACK) until each bus it has frames
// for can take them all, over USB (NAK) until every host lane can take a full write. Forwarded frames have their own
// lane, so they never leave the host without room.

// Over SPI a host write is also refused (NACK) while a queue it has frames for has a head frame that has waited more
// than this: that host lane is backed up (the bus stalled, or the host's own frames pile up), so a frame queued now would
// leave late. The host gives a write up 5 ms into a refusal, or 40 ms after card made the message (pandad
// sendcan_age.h), so control frames are refused rather than queued behind a backlog. The check is at admission, before
// safety_tx_hook. At most ~10 ms of frames sit behind a stalled head before refusals start; of those, the ones whose
// acceptance changed no safety state are dropped when taken late (can_tx_next), the others go out late, as a frame the
// safety hook accepted and relied on must (an accepted Hyundai MDPS or cluster copy keeps the real frame from its
// receiver).
// Forwarded frames don't count: the host lane goes first, so they never hold it up.
// 10 ms: a 100 Hz control cycle. Normally the head waits well under 1 ms.
#define CAN_TX_MAX_HEAD_WAIT_US 10000U

// when each host-lane frame went in, and whether it may be dropped when taken late, by slot
static uint32_t can_tx_queued_us[PANDA_CAN_CNT][CAN_TX_HOST_SIZE];
static bool can_tx_droppable[PANDA_CAN_CNT][CAN_TX_HOST_SIZE];

// push to bus_number's host lane and note when, as one step. Call with interrupts disabled
static bool can_tx_push(uint8_t bus_number, const CANPacket_t *to_push, bool droppable) {
  can_ring *q = can_queues[bus_number];
  uint32_t slot = q->w_ptr;
  bool pushed = can_push(q, to_push);
  if (pushed) {
    can_tx_queued_us[bus_number][slot] = microsecond_timer_get();
    can_tx_droppable[bus_number][slot] = droppable;
  }
  return pushed;
}

// The next frame for bus_number's TX FIFO (process_can): the host lane first, then the forwarding lane.
// A stall is a host-lane head that waited more than CAN_TX_MAX_HEAD_WAIT_US at the head (since it went in or since the
// last frame left, whichever is later): the bus sent nothing meanwhile. Admission stops new frames only once the head
// has waited that long, so the frames admitted at the start of a stall would otherwise go out after it, late. A frame
// of that backlog (in the host lane when the stall ended) taken more than CAN_TX_MAX_HEAD_WAIT_US after it went in is
// dropped and counted in can_tx_age_drop if, and only if, safety_tx_hook accepting it changed no safety state (can_send:
// can_tx_droppable). A deep queue on a bus that keeps sending is no stall: its frames all go, in order. Dropping such a frame leaves the safety mode exactly where refusing it at
// admission would have: its view of what reached the bus stays true. A frame whose acceptance changed state always goes,
// however late: a Hyundai MDPS or cluster copy (it keeps the OEM frame from its receiver), a steering command (it moved
// the rate-limit baseline the next command is checked against: dropped, the actuator would see a step larger than the
// limit), a button whose state the mode tracks. The panda's own frames (no safety hook) are never dropped either.
bool can_tx_next(uint8_t bus_number, CANPacket_t *to_send) {
  // per bus: when a frame last left for the TX FIFO, and (can_tx_after_stall) the host-lane slot where the backlog a
  // stall left behind ends
  static uint32_t last_pop_us[PANDA_CAN_CNT];
  static uint32_t backlog_end[PANDA_CAN_CNT];
  can_ring *q = can_queues[bus_number];
  bool found = false;
  bool more = true;
  bool dropped = false;
  while (!found && more) {
    ENTER_CRITICAL();
    uint32_t slot = q->r_ptr;
    bool late = false;
    if (slot != q->w_ptr) {
      uint32_t now = microsecond_timer_get();
      uint32_t age = now - can_tx_queued_us[bus_number][slot];
      uint32_t since_pop = now - last_pop_us[bus_number];
      uint32_t at_head = (age < since_pop) ? age : since_pop;
      if (at_head > CAN_TX_MAX_HEAD_WAIT_US) {
        can_tx_after_stall[bus_number] = true;
        backlog_end[bus_number] = q->w_ptr;
      }
      late = can_tx_after_stall[bus_number] && can_tx_droppable[bus_number][slot] && (age > CAN_TX_MAX_HEAD_WAIT_US);
    }
    more = can_pop(q, to_send);
    if (more && (q->r_ptr == backlog_end[bus_number])) {
      can_tx_after_stall[bus_number] = false;
    }
    if (more && late) {
      can_tx_age_drop[bus_number] += 1U;
      dropped = true;
    } else {
      found = more;
    }
    EXIT_CRITICAL();
  }
  if (!found) {
    found = can_pop(can_fwd_queues[bus_number], to_send);
  }
  if (found) {
    ENTER_CRITICAL();
    last_pop_us[bus_number] = microsecond_timer_get();
    EXIT_CRITICAL();
  }
  if (dropped) {
    // the dropped frames freed slots: USB endpoint 3 may be NAKing for room, and if nothing was found process_can
    // won't refresh it, nor will a TX completion on a bus left quiet
    refresh_can_tx_slots_available();
  }
  return found;
}

// true if the frame at the head of bus_number's host lane has waited more than CAN_TX_MAX_HEAD_WAIT_US (SPI admission)
bool can_tx_head_waited_too_long(uint8_t bus_number) {
  bool waited = false;
  ENTER_CRITICAL();
  const can_ring *q = can_queues[bus_number];
  if (q->r_ptr != q->w_ptr) {
    waited = (microsecond_timer_get() - can_tx_queued_us[bus_number][q->r_ptr]) > CAN_TX_MAX_HEAD_WAIT_US;
  }
  EXIT_CRITICAL();
  return waited;
}

// an SPI write refused for bus_number because its head frame waited too long
void can_tx_note_wait_nack(uint8_t bus_number) {
  can_tx_wait_nack[bus_number] += 1U;
}

static void can_tx_note_depth(uint8_t bus_number) {
  uint32_t depth = can_tx_depth(bus_number);
  if (depth > can_tx_max_depth[bus_number]) {
    can_tx_max_depth[bus_number] = (uint16_t)depth;
  }
}

// Forward a received frame to bus_number (already checksummed). Called from the RX interrupt.
void can_forward(const CANPacket_t *to_send, uint8_t bus_number) {
  if (bus_number < PANDA_CAN_CNT) {
    bool queued = false;
    ENTER_CRITICAL();
    if (can_slots_empty(can_fwd_queues[bus_number]) > 0U) {  // checked first: can_push prints when full
      queued = can_push(can_fwd_queues[bus_number], to_send);
    }
    if (queued) {
      can_tx_note_depth(bus_number);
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
    stats->depth[i] = (uint16_t)can_tx_depth(i);
    stats->max_depth[i] = can_tx_max_depth[i];
    stats->fwd_drop[i] = can_tx_fwd_drop[i];
    stats->host_drop[i] = can_tx_host_drop[i];
    stats->wait_nack[i] = can_tx_wait_nack[i];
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

// A host frame safety_tx_hook just accepted can stop the safety mode forwarding its address to the bus it goes to: a
// Hyundai MDPS copy (0xEA, bus 2) keeps the real MDPS from the camera, a cluster copy (0x161, bus 0) keeps the camera's
// next 0x161 from the cluster. Frames of that address already in the bus's forwarding lane were let through before, and
// the host lane goes first (can_tx_next): left there they would reach the receiver after the copy, an older counter
// after a newer one. So they are removed, each one the safety mode no longer forwards from the bus it came from (its bus
// field, set by can_rx) to this bus. Only forwarded frames are removed: nothing safety_tx_hook accepted is dropped.
// Only frames of the accepted address are checked, so an empty lane or a lane without that address costs one scan.
// Call with the safety memory open (mpu_safety_open): it asks safety_fwd_hook.
static void can_tx_purge_forwarded(uint8_t bus_number, uint32_t addr) {
  can_ring *q = can_fwd_queues[bus_number];
  ENTER_CRITICAL();
  uint32_t keep = q->r_ptr;
  uint32_t i = q->r_ptr;
  while (i != q->w_ptr) {
    const CANPacket_t *f = &q->elems[i];
    bool purge = (f->addr == addr) && (safety_fwd_hook((int)f->bus, (int)addr) != (int)bus_number);
    if (!purge) {
      if (keep != i) {
        q->elems[keep] = q->elems[i];
      }
      keep = (keep + 1U) % q->fifo_size;
    }
    i = (i + 1U) % q->fifo_size;
  }
  q->w_ptr = keep;
  EXIT_CRITICAL();
}

// the safety state before safety_tx_hook ran on the frame can_send is taking (copy a; the hook runs the same code on
// copy b, and safety_redundancy_check keeps b equal to a), to see whether accepting the frame changed it
static SafetyState can_tx_state_before;

static bool can_tx_state_unchanged(void) {
  const uint8_t *before = (const uint8_t *)&can_tx_state_before;
  const uint8_t *now = (const uint8_t *)&safety_a.state;
  bool same = true;
  for (uint32_t i = 0U; i < sizeof(SafetyState); i++) {
    if (before[i] != now[i]) {
      same = false;
    }
  }
  return same;
}

void can_send(CANPacket_t *to_push, uint8_t bus_number, bool skip_tx_hook) {
  // a host frame for a full host lane is dropped before the safety hook sees it, so safety state never runs ahead of
  // the wire. Only host frames go in the host lane, so a slot found free here is still free at the push.
  bool host_queue_full = !skip_tx_hook && (bus_number < PANDA_CAN_CNT) && (can_slots_empty(can_queues[bus_number]) == 0U);
  if (host_queue_full) {
    can_tx_host_drop[bus_number] += 1U;
    tx_buffer_overflow += 1U;
  } else {
    bool tx_allowed = skip_tx_hook;
    bool held = false;
    bool droppable = false;
    if (!tx_allowed) {
      mpu_safety_open();
      can_tx_state_before = safety_a.state;
      tx_allowed = safety_tx_hook(to_push) != 0;
      held = tx_allowed && safety_tx_held(to_push);
      droppable = tx_allowed && can_tx_state_unchanged();
      if (tx_allowed && !held && (bus_number < PANDA_CAN_CNT)) {
        can_tx_purge_forwarded(bus_number, to_push->addr);
      }
      mpu_safety_close();
    }
    if (tx_allowed) {
      // a held frame stays with the safety mode, which sends it itself (safety_rx_tx_hook)
      if (!held && (bus_number < PANDA_CAN_CNT)) {
        // add CAN packet to send queue
        ENTER_CRITICAL();
        tx_buffer_overflow += can_tx_push(bus_number, to_push, droppable) ? 0U : 1U;
        can_tx_note_depth(bus_number);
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
