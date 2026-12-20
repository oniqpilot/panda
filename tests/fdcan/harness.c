// Host harness for board/drivers/fdcan.h: the real can_rx (RX interrupt) and process_can (TX interrupt) run against the
// FDCAN registers and message RAM mapped at their STM32H725 addresses, with the real can_common queues and the real
// opendbc safety (Hyundai CAN-FD, Ioniq 9 camera-SCC harness). Linux only (mmap MAP_FIXED at 0x40000000).
// The core is modelled only as far as the driver reads it: received frames sit in RX FIFO 0 until can_rx takes them, a
// frame written to the TX FIFO is logged and stays pending (TXFQS full, TXBRP) until the test completes it, and a
// completion drops a frame whose TXBCR bit is set (cancelled, TXBCF) or sends it (TXBTO). A TXBCR bit stays set until
// a completion (the pessimistic reading), so a cancel written to an idle element would drop the next frame written to it.
// cancel_ignored models the TX FIFO ignoring TXBCR ("not intended for Tx FIFO operation") or a frame already on the
// wire: the frame goes out anyway. TIM2, the microsecond timer, sets its compare flags as time passes; advance() runs
// the handler fdcan.h registered, in_another_irq() does not (an interrupt at the same priority is running).
// Interrupts: ENTER_CRITICAL / EXIT_CRITICAL keep a depth; a test can arm one "interrupt" that runs at the first
// preemption point with interrupts enabled (ENTER_CRITICAL at depth 0, EXIT_CRITICAL back to 0, a timer read), so code
// missing a critical section is preempted between its check and its write.
// Each scenario prints "PASS <name>" or "FAIL <name>: <why>"; test_fdcan_rx.py runs this program.
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>

#define STM32H7
#include "stm32h725xx.h"

#define CAN_INTERRUPT_RATE 16000U
#define NUM_INTERRUPTS 163U
#define LED_BLUE 2U
#define MICROSECOND_TIMER TIM2
#define MICROSECOND_TIMER_IRQ TIM2_IRQn
#define MAX_CAN_MSGS_PER_SPI_BULK_TRANSFER 170U  // as board/config.h: the host's full write

static uint32_t crit_depth;
static void (*irq_armed)(void);
static bool (*irq_when)(void);  // NULL: the first preemption point
static void preempt_point(void) {
  if ((crit_depth == 0U) && (irq_armed != NULL) && ((irq_when == NULL) || irq_when())) {
    void (*irq)(void) = irq_armed;
    irq_armed = NULL;
    irq();
  }
}
#define ENTER_CRITICAL() do { preempt_point(); crit_depth++; } while (0)
#define EXIT_CRITICAL() do { crit_depth--; preempt_point(); } while (0)

static uint32_t fake_us = 1000000U;
uint32_t microsecond_timer_get(void) { preempt_point(); return fake_us; }
static bool nvic_on[NUM_INTERRUPTS];
void nvic_enable(IRQn_Type irq) { nvic_on[irq] = true; }
void print(const char *a) { printf("%s", a); }
void puth(unsigned int i) { printf("%u", i); }

#include "board/utils.h"
#include "board/can.h"
#include "board/health.h"
#include "board/sys/faults.h"
#include "board/libc.h"
#include "board/drivers/drivers.h"
#include "board/stm32h7/llfdcan_declarations.h"

void fault_safe_state(void) { }
void mpu_safety_open(void) { }
void mpu_safety_close(void) { }
void can_tx_comms_resume_usb(void) { }
bool llcan_set_speed(FDCAN_GlobalTypeDef *FDCANx, uint32_t speed, uint32_t data_speed, bool non_iso, bool loopback, bool silent) {
  (void)FDCANx; (void)speed; (void)data_speed; (void)non_iso; (void)loopback; (void)silent;
  return true;
}
bool llcan_init(FDCAN_GlobalTypeDef *FDCANx) { (void)FDCANx; return true; }
void llcan_clear_send(FDCAN_GlobalTypeDef *FDCANx) { (void)FDCANx; }
interrupt interrupts[NUM_INTERRUPTS];

#include "opendbc/safety/safety.h"
#include "board/main_definitions.h"
#include "board/drivers/can_common.h"

static void rx_taken(void);
void led_set(uint8_t color, bool enabled) { (void)color; (void)enabled; rx_taken(); }  // called once per received frame

#include "board/drivers/fdcan.h"

// ***************************** the modelled core *****************************

#define RAM_BASE 0x40000000UL
#define RAM_SIZE 0x10000UL

typedef struct {
  uint8_t bus;
  uint32_t addr;
  uint8_t len;
  uint8_t data[64];
} frame_t;

#define LOG_MAX 256
static frame_t tx_log[LOG_MAX];
static int tx_n;
static frame_t done_log[LOG_MAX];  // frames that completed on the bus
static int done_n;

static void rx_taken(void) {
  for (uint8_t c = 0U; c < PANDA_CAN_CNT; c++) {
    uint32_t fill = cans[c]->RXF0S & FDCAN_RXF0S_F0FL;
    if (fill > 0U) {  // the core drops the fill level and moves the get index when the frame is acknowledged
      uint32_t gi = (cans[c]->RXF0S >> FDCAN_RXF0S_F0GI_Pos) & 0x3FU;
      cans[c]->RXF0S = (fill - 1U) | (((gi + 1U) % FDCAN_RX_FIFO_0_EL_CNT) << FDCAN_RXF0S_F0GI_Pos);
    }
  }
}

static canfd_fifo *element(uint8_t can_number, uint32_t offset) {
  return (canfd_fifo *)(FDCAN_START_ADDRESS + (can_number * FDCAN_OFFSET) + offset);
}

// process_can calls this right after it writes a frame to the TX FIFO: log the frame, the element is now pending.
// Every call is counted: it is what lets USB endpoint 3 take writes again once slots are free
static int refresh_n;
void refresh_can_tx_slots_available(void) {
  refresh_n++;
  for (uint8_t c = 0U; c < PANDA_CAN_CNT; c++) {
    FDCAN_GlobalTypeDef *F = cans[c];
    if (F->TXBAR != 0U) {
      const canfd_fifo *el = element(c, FDCAN_RX_FIFO_0_EL_CNT * FDCAN_RX_FIFO_0_EL_SIZE);
      if (tx_n >= LOG_MAX) {
        printf("FAIL tx_log: more than %d frames written\n", LOG_MAX);
        exit(3);
      }
      frame_t *f = &tx_log[tx_n++];
      f->bus = BUS_NUM_FROM_CAN_NUM(c);
      f->addr = (el->header[0] >> 18) & 0x7FFU;
      f->len = dlc_to_len[(el->header[1] >> 16) & 0xFU];
      for (uint32_t i = 0U; i < ((f->len + 3U) / 4U); i++) {
        WORD_TO_BYTE_ARRAY(&f->data[i * 4U], el->data_word[i]);
      }
      F->TXBAR = 0U;
      F->TXBRP |= 1U;
      F->TXBTO &= ~1U;  // a new request resets them
      F->TXBCF &= ~1U;
      F->TXFQS |= FDCAN_TXFQS_TFQF;
    }
  }
}

// the pending TX FIFO element went out, or was dropped if its cancel was requested: the TX FIFO empty interrupt
static bool cancel_ignored;
// ... with the TX FIFO empty interrupt still to run
static void tx_complete(uint8_t can_number) {
  FDCAN_GlobalTypeDef *F = cans[can_number];
  bool cancelled = ((F->TXBCR & 1U) != 0U) && !cancel_ignored;
  if (((F->TXFQS & FDCAN_TXFQS_TFQF) != 0U) && !cancelled) {
    F->TXBTO |= 1U;
    for (int i = tx_n - 1; i >= 0; i--) {
      if (tx_log[i].bus == BUS_NUM_FROM_CAN_NUM(can_number)) {
        done_log[done_n++] = tx_log[i];
        break;
      }
    }
  }
  F->TXBCF |= cancelled ? 1U : 0U;
  F->TXBCR = 0U;
  F->TXBRP = 0U;
  F->TXFQS &= ~FDCAN_TXFQS_TFQF;
}

static void tx_done(uint8_t can_number) {
  tx_complete(can_number);
  process_can(can_number);
}

// time passes with no frame received: TIM2 sets a compare flag when the time reaches an armed channel
static void timer_runs(uint32_t us, bool irq) {
  for (uint32_t step = 0U; step < us; step += 100U) {
    fake_us += (us - step) < 100U ? (us - step) : 100U;
    volatile uint32_t *ccr[3] = {&TIM2->CCR1, &TIM2->CCR2, &TIM2->CCR3};
    for (uint32_t ch = 0U; ch < 3U; ch++) {
      uint32_t bit = TIM_SR_CC1IF << ch;
      if (((TIM2->SR & bit) == 0U) && ((int32_t)(fake_us - *ccr[ch]) >= 0) && ((int32_t)(fake_us - *ccr[ch]) < 100)) {
        TIM2->SR |= bit;
      }
    }
    if (irq && ((TIM2->SR & TIM2->DIER & (7U << 1)) != 0U) && nvic_on[TIM2_IRQn] && (interrupts[TIM2_IRQn].handler != NULL)) {
      interrupts[TIM2_IRQn].handler();
    }
  }
}

// ... and its interrupt runs as soon as it is raised
static void advance(uint32_t us) {
  timer_runs(us, true);
}

// ... while another interrupt at the same priority runs, so TIM2's waits
static void in_another_irq(uint32_t us) {
  timer_runs(us, false);
}

static const char *fail_why;  // the first failed check of the running scenario (defined with the scenarios)

// every queued frame goes out (bounded: a frame that never leaves fails the scenario instead of hanging the harness)
static void tx_done_all(void) {
  bool busy = true;
  for (uint32_t n = 0U; busy; n++) {
    if (n > 10000U) {
      if (fail_why == NULL) {
        fail_why = "tx_done_all: TX lanes never emptied";
      }
      break;
    }
    busy = false;
    for (uint8_t c = 0U; c < PANDA_CAN_CNT; c++) {
      if (((cans[c]->TXFQS & FDCAN_TXFQS_TFQF) != 0U) || !can_tx_lanes_empty(BUS_NUM_FROM_CAN_NUM(c))) {
        tx_done(c);
        busy = true;
      }
    }
  }
}

static void put(uint8_t can_number, uint32_t index, uint32_t addr, const uint8_t *data, uint8_t dlc) {
  canfd_fifo *el = element(can_number, index * FDCAN_RX_FIFO_0_EL_SIZE);
  el->header[0] = addr << 18;
  el->header[1] = ((uint32_t)dlc << 16) | (1UL << 21);  // CAN-FD
  for (uint32_t i = 0U; i < ((dlc_to_len[dlc] + 3U) / 4U); i++) {
    BYTE_ARRAY_TO_WORD(el->data_word[i], &data[i * 4U]);
  }
}

static void rx(uint8_t can_number, uint32_t addr, const uint8_t *data, uint8_t dlc) {
  put(can_number, 0U, addr, data, dlc);
  cans[can_number]->RXF0S = 1U;  // one frame, get index 0
  can_rx(can_number);
}

// two frames received before the interrupt runs
static void rx2(uint8_t can_number, uint32_t addr, const uint8_t *data, uint8_t dlc, uint32_t addr2, const uint8_t *data2, uint8_t dlc2) {
  put(can_number, 0U, addr, data, dlc);
  put(can_number, 1U, addr2, data2, dlc2);
  cans[can_number]->RXF0S = 2U;
  can_rx(can_number);
}

// ***************************** frames *****************************

#define SPAS2 0x16AU
#define SPAS2_DLC 13U  // 32 bytes
#define LEFT 3U
#define PERIOD_US 20000U
#define IONIQ_9 (1U | 8U | 1024U)  // EV_GAS | CAMERA_SCC | CANFD_ANGLE_STEERING
#define PIGGYBACK 8192U

static const uint8_t IDLE_A[29] = {0x01, 0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x03, 0x03, 0, 0, 0, 0, 0x10, 0};

static void set_checksum(uint8_t *dat) {
  CANPacket_t p = {0};
  p.addr = SPAS2;
  p.data_len_code = SPAS2_DLC;
  (void)memcpy(p.data, dat, 32U);
  uint32_t crc = hyundai_common_canfd_compute_checksum(&p);
  dat[0] = crc & 0xFFU;
  dat[1] = crc >> 8;
}

static uint8_t counter;
static uint8_t car_can;  // the FDCAN core of logical bus 0: FDCAN3 (2) on a flipped harness

static void stock_frame(uint8_t *dat) {
  (void)memset(dat, 0, 32U);
  (void)memcpy(&dat[3], IDLE_A, sizeof(IDLE_A));
  dat[2] = counter;
  set_checksum(dat);
}

// the next stock SPAS2 on bus 0, PERIOD_US after the last
static void stock(uint8_t *dat) {
  fake_us += PERIOD_US;
  counter++;
  stock_frame(dat);
  rx(car_can, SPAS2, dat, SPAS2_DLC);
}

static void warm_up(void) {
  uint8_t dat[32];
  for (int i = 0; i < 10; i++) {
    stock(dat);
    tx_done_all();
  }
}

// openpilot's request as it comes from USB (can_send with the tx hook)
static void request(uint8_t blink) {
  CANPacket_t p = {0};
  p.addr = SPAS2;
  p.bus = 0U;
  p.fd = 1U;
  p.data_len_code = SPAS2_DLC;
  p.data[16] = (uint8_t)(blink << 5);
  set_checksum(p.data);
  can_set_checksum(&p);
  can_send(&p, 0U, false);
}

static void other(uint8_t can_number, uint32_t addr, uint8_t seed) {
  uint8_t dat[8];
  for (uint8_t i = 0U; i < 8U; i++) {
    dat[i] = (uint8_t)(seed + i);
  }
  rx(can_number, addr, dat, 8U);
}

static void reset(uint16_t param) {
  (void)memset((void *)RAM_BASE, 0, RAM_SIZE);
  for (uint8_t i = 0U; i < PANDA_CAN_CNT; i++) {
    can_tx_clear(i);
  }
  can_clear(&can_rx_q);
  (void)memset(can_behind, 0, sizeof(can_behind));
  can_behind_late = false;
  cancel_ignored = false;
  (void)memset(tx_log, 0, sizeof(tx_log));
  tx_n = 0;
  done_n = 0;
  (void)memset(interrupts, 0, sizeof(interrupts));
  (void)memset(nvic_on, 0, sizeof(nvic_on));
  irq_armed = NULL;
  irq_when = NULL;
  crit_depth = 0U;
  counter = 0U;
  car_can = 0U;
  can_set_orientation(false);
  fake_us = 1000000U;
  safety_redundancy_fault = false;
  (void)set_safety_hooks(SAFETY_HYUNDAI_CANFD, param);
  for (uint8_t c = 0U; c < PANDA_CAN_CNT; c++) {
    (void)can_init(c);
  }
}

// ***************************** checks *****************************

static int failed;
static const char *fail_why;

#define CHECK(cond) do { if (!(cond) && (fail_why == NULL)) { fail_why = #cond; } } while (0)

static void report(const char *name) {
  if (fail_why == NULL) {
    printf("PASS %s\n", name);
  } else {
    printf("FAIL %s: %s\n", name, fail_why);
    failed++;
  }
  fail_why = NULL;
}

static int completed(uint8_t bus, uint32_t addr) {
  int n = 0;
  for (int i = 0; i < done_n; i++) {
    n += ((done_log[i].bus == bus) && (done_log[i].addr == addr)) ? 1 : 0;
  }
  return n;
}

static int count(uint8_t bus, uint32_t addr) {
  int n = 0;
  for (int i = 0; i < tx_n; i++) {
    n += ((tx_log[i].bus == bus) && (tx_log[i].addr == addr)) ? 1 : 0;
  }
  return n;
}

static bool same(const frame_t *f, uint8_t bus, uint32_t addr, const uint8_t *dat, uint8_t len) {
  return (f->bus == bus) && (f->addr == addr) && (f->len == len) && (memcmp(f->data, dat, len) == 0);
}

// stock frames and unrelated frames both ways: the TX output, which must not depend on the piggyback
static void traffic(void) {
  uint8_t dat[32];
  for (int i = 0; i < 12; i++) {
    stock(dat);
    other(0U, 0x1A0U, (uint8_t)i);        // bus 0 -> 2
    other(2U, 0x1A0U, (uint8_t)(i + 50)); // bus 2 -> 0
    other(2U, 0x12AU, (uint8_t)(i + 90)); // camera LFA, blocked from bus 0
    tx_done_all();
  }
}

static void forwarding_unchanged(void) {
  static frame_t off_log[LOG_MAX];
  reset(IONIQ_9);
  traffic();
  int off_n = tx_n;
  (void)memcpy(off_log, tx_log, sizeof(tx_log));
  CHECK(TIM2->DIER == 0U);  // off: the deadline compare is never armed

  reset(IONIQ_9 | PIGGYBACK);
  traffic();
  CHECK(off_n == tx_n);
  CHECK(memcmp(off_log, tx_log, sizeof(tx_log)) == 0);
  CHECK(count(0U, SPAS2) == 0);
  CHECK(count(2U, SPAS2) == 12);
  CHECK(count(2U, 0x1A0U) == 12);
  CHECK(count(0U, 0x1A0U) == 12);
  // stock SPAS2 forwarded unchanged
  uint8_t dat[32];
  counter = 12U;
  stock_frame(dat);
  bool found = false;
  for (int i = 0; i < tx_n; i++) {
    found = found || same(&tx_log[i], 2U, SPAS2, dat, 32U);
  }
  CHECK(found);
  CHECK(TIM2->DIER == 0U);  // on, no request: never armed
  report("forwarding_unchanged");
}

static void released_on_the_same_bus(void) {
  reset(IONIQ_9 | PIGGYBACK);
  warm_up();
  int before = tx_n;
  request(LEFT);
  CHECK(tx_n == before);                       // held, never queued
  CHECK(can_slots_empty(&can_tx1_q) == (can_tx1_q.fifo_size - 1U));
  uint8_t dat[32];
  stock(dat);
  CHECK(tx_n == (before + 2));
  if (tx_n == (before + 2)) {
    CHECK(same(&tx_log[before], 2U, SPAS2, dat, 32U));  // the stock frame forwarded
    uint8_t want[32];
    (void)memcpy(want, dat, 32U);
    want[2] = (uint8_t)(counter + 1U);
    want[16] = (uint8_t)((want[16] & 0x1FU) | (LEFT << 5));
    set_checksum(want);
    CHECK(same(&tx_log[before + 1], 0U, SPAS2, want, 32U));  // right behind it on its own bus
  }
  tx_done_all();
  stock(dat);
  CHECK(count(0U, SPAS2) == 1);  // one request, one frame
  report("released_on_the_same_bus");
}

// review r1 B1: the TX FIFO is busy when the stock frame releases the request
static void busy_fifo_drops_it(void) {
  reset(IONIQ_9 | PIGGYBACK);
  warm_up();
  request(LEFT);
  cans[0]->TXFQS |= FDCAN_TXFQS_TFQF;  // another frame is pending on bus 0
  uint8_t dat[32];
  stock(dat);
  CHECK(count(0U, SPAS2) == 0);
  CHECK(can_slots_empty(&can_tx1_q) == (can_tx1_q.fifo_size - 1U));
  tx_done(0U);  // the slot frees after the stock frame: nothing stale goes out
  for (int i = 0; i < 5; i++) {
    stock(dat);
    tx_done_all();
  }
  CHECK(count(0U, SPAS2) == 0);
  report("busy_fifo_drops_it");
}

static void backlog_drops_it(void) {
  reset(IONIQ_9 | PIGGYBACK);
  warm_up();
  request(LEFT);
  cans[0]->TXFQS |= FDCAN_TXFQS_TFQF;
  CANPacket_t queued = {0};
  queued.addr = 0x1A0U;
  queued.data_len_code = 8U;
  can_set_checksum(&queued);
  can_send(&queued, 0U, true);  // waits in the bus 0 queue
  cans[0]->TXFQS &= ~FDCAN_TXFQS_TFQF;  // TX FIFO free, the queue not yet drained
  uint8_t dat[32];
  stock(dat);
  CHECK(count(0U, SPAS2) == 0);
  tx_done_all();
  CHECK(count(0U, 0x1A0U) == 1);
  CHECK(count(0U, SPAS2) == 0);
  report("backlog_drops_it");
}

static void newer_frame_received_drops_it(void) {
  const uint8_t other8[8] = {1, 2, 3, 4, 5, 6, 7, 8};
  uint8_t dat[32];
  uint8_t dat2[32];
  for (int next_stock = 0; next_stock < 2; next_stock++) {
    reset(IONIQ_9 | PIGGYBACK);
    warm_up();
    request(LEFT);
    fake_us += PERIOD_US;
    counter++;
    stock_frame(dat);
    if (next_stock == 1) {
      counter++;
      stock_frame(dat2);
      rx2(0U, SPAS2, dat, SPAS2_DLC, SPAS2, dat2, SPAS2_DLC);
    } else {
      rx2(0U, SPAS2, dat, SPAS2_DLC, 0x1A0U, other8, 8U);
    }
    tx_done_all();
    CHECK(count(0U, SPAS2) == 0);
    CHECK(count(2U, SPAS2) == (11 + next_stock));  // all stock frames still forwarded
  }
  report("newer_frame_received_drops_it");
}

static void pending(void) {
  reset(IONIQ_9 | PIGGYBACK);
  warm_up();
  request(LEFT);
  uint8_t dat[32];
  stock(dat);  // released, then stays pending (never completed)
}

static void cancelled_at_the_next_stock_frame(void) {
  pending();
  CHECK(count(0U, SPAS2) == 1);
  CHECK(cans[0]->TXBCR == 0U);
  fake_us += 1000U;
  other(0U, 0x1A0U, 0U);  // lost arbitration: still allowed to go
  CHECK(cans[0]->TXBCR == 0U);
  uint8_t dat[32];
  counter++;
  stock_frame(dat);
  rx(0U, SPAS2, dat, SPAS2_DLC);  // the next stock frame, however soon
  CHECK(cans[0]->TXBCR == 1U);
  cans[0]->TXBCR = 0U;
  fake_us += CAN_BEHIND_DEADLINE_US;
  other(0U, 0x1A0U, 1U);
  CHECK(cans[0]->TXBCR == 0U);  // cancelled once
  report("cancelled_at_the_next_stock_frame");
}

static void cancelled_after_the_deadline(void) {
  pending();
  fake_us += CAN_BEHIND_DEADLINE_US - 1U;
  other(0U, 0x1A0U, 0U);
  CHECK(cans[0]->TXBCR == 0U);
  fake_us += 1U;
  other(2U, 0x1A0U, 0U);  // other buses do not check it
  CHECK(cans[0]->TXBCR == 0U);
  other(0U, 0x1A0U, 1U);
  CHECK(cans[0]->TXBCR == 1U);
  report("cancelled_after_the_deadline");
}

static void never_cancels_a_later_frame(void) {
  pending();
  tx_done(0U);  // went out
  CANPacket_t p = {0};
  p.addr = 0x1A0U;
  p.data_len_code = 8U;
  can_set_checksum(&p);
  can_send(&p, 0U, true);  // the next frame takes the same TX FIFO element, pending
  CHECK(count(0U, 0x1A0U) == 1);
  uint8_t dat[32];
  stock(dat);
  fake_us += CAN_BEHIND_DEADLINE_US;
  other(0U, 0x1A0U, 0U);
  CHECK(cans[0]->TXBCR == 0U);
  report("never_cancels_a_later_frame");
}

// review r2 B1: bus 0 receives nothing for over the deadline (a disturbance), then the controller completes the frame
static void deadline_without_a_received_frame(void) {
  reset(IONIQ_9 | PIGGYBACK);
  warm_up();
  TIM2->SR = TIM_SR_CC1IF;  // stale: the free-running counter passed an old compare value while the channel was off
  request(LEFT);
  uint8_t dat[32];
  stock(dat);
  advance(CAN_BEHIND_DEADLINE_US - 100U);
  CHECK(cans[0]->TXBCR == 0U);
  advance(200U);  // no frame received on any bus
  CHECK(cans[0]->TXBCR == 1U);
  tx_done(0U);    // the bus recovers: the controller would send what is still pending
  CHECK(completed(0U, SPAS2) == 0);
  CHECK((TIM2->DIER & TIM_DIER_CC1IE) == 0U);  // one shot
  CHECK(!can_behind_late);  // cancelled: nothing stale went out
  request(LEFT);
  stock(dat);
  CHECK(count(0U, SPAS2) == 2);  // the next stock frame releases again
  tx_done(0U);                   // and that one goes out in time: no latch
  request(LEFT);
  stock(dat);
  CHECK(!can_behind_late);
  CHECK(count(0U, SPAS2) == 3);
  report("deadline_without_a_received_frame");
}

// the frame went out in time: the deadline cancels nothing, not the frame that took its element
static void deadline_spares_a_later_frame(void) {
  pending();
  tx_done(0U);
  CHECK(completed(0U, SPAS2) == 1);
  CANPacket_t p = {0};
  p.addr = 0x1A0U;
  p.data_len_code = 8U;
  can_set_checksum(&p);
  can_send(&p, 0U, true);
  advance(2U * CAN_BEHIND_DEADLINE_US);
  CHECK(cans[0]->TXBCR == 0U);
  tx_done(0U);
  CHECK(completed(0U, 0x1A0U) == 1);
  report("deadline_spares_a_later_frame");
}

// review r2 B4: an interrupt between the release check and the send takes the TX FIFO element
static void usb_frame_on_bus_0(void) {
  CANPacket_t p = {0};
  p.addr = 0x1A0U;
  p.data_len_code = 8U;
  can_set_checksum(&p);
  can_send(&p, 0U, true);
}

static int forwarded_before;
static int points_after_forward;
// the stock frame's forward to bus 2 is logged inside process_can; its EXIT_CRITICAL is the first point after that, the
// next one is in the release
static bool in_the_release(void) {
  if (count(2U, SPAS2) <= forwarded_before) {
    return false;
  }
  points_after_forward++;
  return points_after_forward >= 2;
}

static void release_is_not_split(void) {
  reset(IONIQ_9 | PIGGYBACK);
  warm_up();
  request(LEFT);
  uint8_t dat[32];
  fake_us += PERIOD_US;
  counter++;
  stock_frame(dat);
  put(0U, 0U, SPAS2, dat, SPAS2_DLC);
  cans[0]->RXF0S = 1U;
  forwarded_before = count(2U, SPAS2);
  points_after_forward = 0;
  irq_when = in_the_release;
  irq_armed = usb_frame_on_bus_0;
  can_rx(0U);
  CHECK(irq_armed == NULL);  // it ran
  tx_done_all();
  // our frame is either sent first, right behind the stock frame, or not at all: never after the USB frame
  bool ours_after_usb = false;
  bool usb_seen = false;
  for (int i = 0; i < done_n; i++) {
    usb_seen = usb_seen || ((done_log[i].bus == 0U) && (done_log[i].addr == 0x1A0U));
    ours_after_usb = ours_after_usb || (usb_seen && (done_log[i].bus == 0U) && (done_log[i].addr == SPAS2));
  }
  CHECK(usb_seen);
  CHECK(!ours_after_usb);
  report("release_is_not_split");
}

// review r2 B4: our frame completes and the next frame takes its element between the cancel check and the cancel
static void our_frame_completes_and_the_next_one_is_written(void) {
  tx_done(0U);  // with the USB frame queued behind ours, process_can writes it
}

static void cancel_is_not_split(void) {
  pending();
  usb_frame_on_bus_0();  // queued behind our pending frame
  fake_us += CAN_BEHIND_DEADLINE_US;
  irq_armed = our_frame_completes_and_the_next_one_is_written;
  other(0U, 0x1A0U, 0U);  // the deadline check on a received frame
  tx_done_all();
  CHECK(completed(0U, 0x1A0U) == 1);  // the USB frame is never cancelled
  report("cancel_is_not_split");
}

// review r2 follow-up: our frame went out and the element is idle; the next stock frame and the deadline must not
// write a cancel that the element would carry into the frame forwarded next
static void nothing_cancelled_once_it_went_out(void) {
  pending();
  tx_done(0U);  // went out, nothing queued behind it
  CHECK(completed(0U, SPAS2) == 1);
  other(0U, 0x1A0U, 0U);  // a stock frame for bus 2 on bus 0
  CHECK(cans[0]->TXBCR == 0U);
  advance(2U * CAN_BEHIND_DEADLINE_US);
  CHECK(cans[0]->TXBCR == 0U);
  usb_frame_on_bus_0();
  uint8_t dat[32];
  counter++;
  stock_frame(dat);
  rx(0U, SPAS2, dat, SPAS2_DLC);  // the next stock frame: checks the followed address
  CHECK(cans[0]->TXBCR == 0U);
  tx_done_all();
  CHECK(completed(0U, 0x1A0U) == 1);
  CHECK(completed(2U, 0x1A0U) == 1);
  report("nothing_cancelled_once_it_went_out");
}

// review r3: on a flipped harness logical bus 0 is FDCAN3, so the deadline is compare channel 3 (CCR3, CC3IE)
static void deadline_on_a_flipped_harness(void) {
  reset(IONIQ_9 | PIGGYBACK);
  can_set_orientation(true);
  car_can = 2U;
  warm_up();
  CHECK(completed(2U, SPAS2) == 10);  // FDCAN3 receives the car side, forwarded to logical bus 2 on FDCAN1
  TIM2->SR = TIM_SR_CC3IF;  // stale
  request(LEFT);
  uint8_t dat[32];
  stock(dat);
  CHECK(count(0U, SPAS2) == 1);  // released on FDCAN3 (logical bus 0)
  CHECK((TIM2->DIER & (TIM_DIER_CC1IE | TIM_DIER_CC2IE | TIM_DIER_CC3IE)) == TIM_DIER_CC3IE);
  advance(CAN_BEHIND_DEADLINE_US - 100U);
  CHECK(cans[2]->TXBCR == 0U);
  advance(200U);  // nothing received on any bus
  CHECK(cans[2]->TXBCR == 1U);
  CHECK(cans[0]->TXBCR == 0U);
  tx_done(2U);
  CHECK(completed(0U, SPAS2) == 0);
  CHECK((TIM2->DIER & TIM_DIER_CC3IE) == 0U);
  report("deadline_on_a_flipped_harness");
}

// review r3 B1: the TX FIFO ignores the cancel. The stale frame goes out once, then nothing is released again
static void ignored_cancel_goes_out_once(void) {
  pending();
  cancel_ignored = true;
  advance(CAN_BEHIND_DEADLINE_US + 100U);
  CHECK(cans[0]->TXBCR == 1U);
  usb_frame_on_bus_0();  // queued behind it: process_can looks while it is still pending
  CHECK(!can_behind_late);
  tx_done(0U);  // the controller sends it anyway (old payload and counter), then the USB frame is written
  CHECK(completed(0U, SPAS2) == 1);
  CHECK(can_behind_late);  // read before the USB frame's TXBAR reset TXBTO
  tx_done_all();
  CHECK(completed(0U, 0x1A0U) == 1);
  uint8_t dat[32];
  for (int i = 0; i < 5; i++) {
    request(LEFT);
    stock(dat);
    tx_done_all();
  }
  CHECK(count(0U, SPAS2) == 1);    // latched: never released again
  CHECK(count(2U, SPAS2) == 16);   // forwarding unchanged (10 warm-up, 1 pending, 5 since)
  report("ignored_cancel_goes_out_once");
}

// review r3 B1: an unrelated interrupt at the same priority spans the compare and the controller starts the frame before
// TIM2's handler runs; the cancel cannot take it off the wire
static void late_deadline_frame_on_the_wire(void) {
  pending();
  advance(CAN_BEHIND_DEADLINE_US - 100U);
  in_another_irq(300U);  // the compare passes, its handler waits
  CHECK(cans[0]->TXBCR == 0U);
  cancel_ignored = true;  // the bus is free: our frame is on the wire
  advance(1U);            // the other interrupt returns: TIM2's runs
  CHECK(cans[0]->TXBCR == 1U);
  tx_complete(0U);  // it went out; the TX FIFO empty interrupt waits behind the next RX interrupt
  CHECK(completed(0U, SPAS2) == 1);
  uint8_t dat[32];
  request(LEFT);
  stock(dat);  // the release reads the outcome first
  CHECK(can_behind_late);
  CHECK(count(0U, SPAS2) == 1);
  process_can(0U);
  report("late_deadline_frame_on_the_wire");
}

// review r3 follow-up: the frame starts and completes while another interrupt holds TIM2's handler past the deadline;
// the TX FIFO empty interrupt is the first to see it gone
static void late_frame_done_before_the_deadline_runs(void) {
  pending();
  advance(CAN_BEHIND_DEADLINE_US - 100U);
  in_another_irq(100U);  // the compare passes, its handler waits
  tx_complete(0U);       // out and done exactly at the deadline, before any cancel
  process_can(0U);       // TX FIFO empty interrupt
  advance(1U);           // TIM2's handler: nothing left to cancel
  CHECK(cans[0]->TXBCR == 0U);
  CHECK(can_behind_late);
  uint8_t dat[32];
  request(LEFT);
  stock(dat);
  CHECK(count(0U, SPAS2) == 1);
  report("late_frame_done_before_the_deadline_runs");
}

// review r5: a cancelled copy stays pending through the next stock frame's cancel check, then completes (TXBTO) before
// the release checks the TX FIFO, with the TX FIFO empty interrupt still pending: the release must see the latch, not
// put a second copy behind it
static void our_cancelled_frame_completes(void) {
  tx_complete(0U);  // the controller, not an interrupt: no process_can
}

static void no_second_copy_after_a_late_one(void) {
  pending();
  cancel_ignored = true;
  advance(CAN_BEHIND_DEADLINE_US + 100U);  // cancel requested, ignored: still pending
  CHECK(cans[0]->TXBCR == 1U);
  tx_done(2U);  // the last stock frame's forward went out on bus 2
  request(LEFT);
  fake_us += PERIOD_US - (CAN_BEHIND_DEADLINE_US + 100U);
  counter++;
  uint8_t dat[32];
  stock_frame(dat);
  put(0U, 0U, SPAS2, dat, SPAS2_DLC);
  cans[0]->RXF0S = 1U;
  forwarded_before = count(2U, SPAS2);
  points_after_forward = 0;
  irq_when = in_the_release;
  irq_armed = our_cancelled_frame_completes;
  can_rx(0U);
  CHECK(irq_armed == NULL);  // it completed between the cancel check and the release
  CHECK(completed(0U, SPAS2) == 1);  // the late one
  CHECK(can_behind_late);
  CHECK(count(0U, SPAS2) == 1);      // no second copy written
  process_can(0U);                   // the TX FIFO empty interrupt
  tx_done_all();
  CHECK(count(0U, SPAS2) == 1);
  report("no_second_copy_after_a_late_one");
}

// review r5: accepted false latch. A copy that completes in time but is first seen after the deadline (both the TX FIFO
// empty and TIM2 interrupts held by another interrupt) latches: the controller keeps no completion time in the TX FIFO
// configuration (that needs a Tx event FIFO, and the message RAM is full), so it fails closed
static void in_time_frame_seen_late_latches(void) {
  pending();
  usb_frame_on_bus_0();  // queued behind it
  advance(CAN_BEHIND_DEADLINE_US - 100U);
  tx_complete(0U);       // went out in time
  in_another_irq(200U);  // both interrupts held past the deadline
  // TIM2's handler can run before the TX FIFO empty one (FDCAN3's interrupt numbers are above TIM2's): it must see the
  // element free and write no cancel, which would drop the next frame written to it
  advance(1U);
  CHECK(cans[0]->TXBCR == 0U);
  CHECK(can_behind_late);  // pinned: piggyback off until the panda restarts
  process_can(0U);
  tx_done_all();
  CHECK(completed(0U, SPAS2) == 1);
  CHECK(completed(0U, 0x1A0U) == 1);  // the USB frame went out
  report("in_time_frame_seen_late_latches");
}

// P0 2026-12-18 (seg 30): bus 0 -> 2 forwarding fell behind a slow camera bus, the bus-2 queue filled, and the host's
// writes were refused on every bus (can_tx_check_min_slots_free) for ~1 s. Here bus 2 never completes a frame.
static void forwarding_backlog_leaves_host_room(void) {
  reset(IONIQ_9);
  can_tx_stats_t before = {0};
  can_tx_stats_take(&before);
  uint32_t fwd_capacity = CAN_TX_FWD_SIZE - 1U;
  for (int i = 0; i < 600; i++) {
    other(car_can, 0x100U, (uint8_t)i);  // the RX interrupt forwards it to bus 2
  }
  CHECK(count(2U, 0x100U) == 1);  // the first one sits in the TX FIFO, the rest queue behind it
  CHECK(can_slots_empty(can_queues[2]) == (CAN_TX_HOST_SIZE - 1U));  // the host lane is untouched
  CHECK(can_tx_check_min_slots_free(MAX_CAN_MSGS_PER_SPI_BULK_TRANSFER));  // the host's write still goes in
  can_tx_stats_t after = {0};
  can_tx_stats_take(&after);
  CHECK((after.fwd_drop[2] - before.fwd_drop[2]) == (600U - 1U - fwd_capacity));
  CHECK(after.max_depth[2] == fwd_capacity);
  CHECK((after.fwd_drop[0] - before.fwd_drop[0]) == 0U);
  // the host's frames: an LFA frame for the car goes out on bus 0
  CANPacket_t lfa = {0};
  lfa.addr = 0x12AU;
  lfa.data_len_code = 10U;  // 16 bytes, no steer request: allowed while not engaged
  can_set_checksum(&lfa);
  int blocked = (int)safety_tx_blocked;
  can_send(&lfa, 0U, false);
  CHECK((int)safety_tx_blocked == blocked);
  tx_done(0U);
  CHECK(completed(0U, 0x12AU) == 1);
  // camera -> car forwarding is unaffected
  other(2U, 0x1A0U, 7U);
  tx_done(0U);
  CHECK(completed(0U, 0x1A0U) == 1);
  // bus 2 recovers: the backlog drains and forwarding takes the freed slots again (drains only a capped backlog,
  // so tx_log holds it)
  if (fail_why == NULL) {
    for (uint32_t i = 0U; i < (fwd_capacity + 1U); i++) {
      tx_done(2U);
    }
    CHECK(can_tx_lanes_empty(2U));
    other(car_can, 0x101U, 1U);
    CHECK(count(2U, 0x101U) == 1);
  }
  report("forwarding_backlog_leaves_host_room");
}

// A frame the safety hook accepted always goes out, however long its queue was held (the bus-0 TX FIFO held through
// arbitration): nothing is dropped after safety_tx_hook, and each is echoed to the host once sent. The held queue's head
// is what SPI admission refuses on (can_tx_head_waited_too_long), and only while it is held.
static int returned(uint32_t addr) {
  int n = 0;
  CANPacket_t p;
  while (can_pop(&can_rx_q, &p)) {
    n += ((p.returned == 1U) && (p.addr == addr)) ? 1 : 0;
  }
  return n;
}

// review op-r2 B1 / PM (d): bus 0 held 110 ms. The frames queued before admission closed are taken late through the real
// process_can; LFA (0x12A) without a steer request changes no safety state when accepted, so they are dropped then
// (age_drop), not sent late. A frame whose acceptance changed state goes however late (accepted_mdps_copy_sent_however_late)
static void stateless_host_frame_dropped_when_late(void) {
  reset(IONIQ_9);
  CANPacket_t lfa = {0};
  lfa.addr = 0x12AU;
  lfa.data_len_code = 10U;  // 16 bytes, no steer request: allowed while not engaged
  can_set_checksum(&lfa);
  CANPacket_t p = lfa;
  can_send(&p, 0U, false);     // goes into the TX FIFO and stays there: the bus is busy
  CHECK(count(0U, 0x12AU) == 1);
  CHECK(!can_tx_head_waited_too_long(0U));  // empty queue
  p = lfa;
  can_send(&p, 0U, false);     // queues behind it
  p = lfa;
  can_send(&p, 0U, false);
  CHECK(returned(0x12AU) == 1);  // only the frame in the TX FIFO is echoed so far
  advance(CAN_TX_MAX_HEAD_WAIT_US);
  CHECK(!can_tx_head_waited_too_long(0U));  // right at the bound
  advance(1U);
  CHECK(can_tx_head_waited_too_long(0U));   // the head has waited too long: SPI admission refuses bus-0 writes now
  CHECK(!can_tx_head_waited_too_long(2U));
  advance(CAN_TX_MAX_HEAD_WAIT_US * 10U);   // held for 110 ms in all
  can_tx_stats_t before;
  can_tx_stats_take(&before);
  const int refreshed = refresh_n;
  tx_done(0U);
  CHECK(refresh_n == refreshed + 1);  // the queue emptied by drops, nothing sent: slots freed, USB endpoint 3 resumed
  tx_done(0U);
  can_tx_stats_t after;
  can_tx_stats_take(&after);
  CHECK(completed(0U, 0x12AU) == 1);  // the one in the TX FIFO
  CHECK(count(0U, 0x12AU) == 1);      // the two queued ones were not sent late
  CHECK((after.age_drop[0] - before.age_drop[0]) == 2U);
  CHECK(returned(0x12AU) == 0);       // and not echoed (the first one's echo was read above)
  CHECK(can_queues[0]->w_ptr == can_queues[0]->r_ptr);
  CHECK(!can_tx_head_waited_too_long(0U));  // drained: admission opens again
  // a held forwarded frame doesn't hold up host admission: host frames go ahead of it (round 4)
  other(car_can, 0x100U, 1U);   // into bus 2's TX FIFO
  other(car_can, 0x100U, 2U);   // queued in the forwarding lane
  advance(CAN_TX_MAX_HEAD_WAIT_US + 1U);
  CHECK(!can_tx_head_waited_too_long(2U));
  tx_done(2U);
  CHECK(count(2U, 0x100U) == 2);
  CHECK(!can_tx_head_waited_too_long(2U));
  report("stateless_host_frame_dropped_when_late");
}

// PM ruling (2), through the real RX interrupt, safety hooks and process_can: an MDPS copy the safety hook accepted
// (which keeps the real MDPS from the camera) goes out on bus 2 however long bus 2 is held, never dropped
static void canfd24(uint32_t addr, uint8_t *dat) {
  CANPacket_t p = {0};
  p.addr = addr;
  p.data_len_code = 12U;  // 24 bytes
  (void)memcpy(p.data, dat, 24U);
  uint32_t crc = hyundai_common_canfd_compute_checksum(&p);
  dat[0] = crc & 0xFFU;
  dat[1] = crc >> 8;
}

// the camera asks for Lv2 1 and the real MDPS arrives: openpilot's copy of it, which the safety hook accepts
static CANPacket_t mdps_copy(void) {
  uint8_t cam[24] = {0};
  cam[2] = 1U;          // counter
  cam[3] = 1U << 4;     // ADAS_ActvACILvl2Sta 1: the camera's request
  canfd24(0xCBU, cam);
  rx(2U, 0xCBU, cam, 12U);
  uint8_t mdps[24] = {0};
  mdps[2] = 1U;
  mdps[18] = 1U;        // MDPS_ADASAciActvSta_Lv2 1
  canfd24(0xEAU, mdps);
  rx(car_can, 0xEAU, mdps, 12U);
  CANPacket_t copy = {0};
  copy.addr = 0xEAU;
  copy.bus = 2U;
  copy.fd = 1U;
  copy.data_len_code = 12U;
  (void)memcpy(copy.data, mdps, 24U);  // the real frame, the camera's request (1) in the Lv2 nibble
  can_set_checksum(&copy);
  return copy;
}

static void accepted_mdps_copy_sent_however_late(void) {
  reset(IONIQ_9);
  CANPacket_t copy = mdps_copy();
  other(car_can, 0x100U, 1U);  // forwarded to bus 2: sits in its TX FIFO, bus 2 is busy
  int blocked = (int)safety_tx_blocked;
  can_send(&copy, 2U, false);
  CHECK((int)safety_tx_blocked == blocked);       // the hook accepted it
  CHECK(safety_fwd_hook(0, 0xEA) == -1);           // so the real MDPS is kept from the camera
  CHECK(count(2U, 0xEAU) == 0);                    // queued behind the busy FIFO
  advance(200000U);                                // bus 2 held 200 ms
  CHECK(can_tx_head_waited_too_long(2U));          // new bus-2 writes are refused now
  tx_done(2U);
  CHECK(count(2U, 0xEAU) == 1);                    // the accepted copy still goes
  tx_done(2U);
  CHECK(completed(2U, 0xEAU) == 1);
  report("accepted_mdps_copy_sent_however_late");
}

// PM round 4: a host frame goes out ahead of a forwarded backlog on its bus. Behind 229 forwarded frames, an accepted
// MDPS copy waits only for the frame already in the TX FIFO, then the backlog resumes in order.
static void host_copy_ahead_of_forwarding_backlog(void) {
  reset(IONIQ_9);
  CANPacket_t copy = mdps_copy();
  for (int i = 0; i < 300; i++) {
    other(car_can, 0x100U + ((uint32_t)i % 0x80U), (uint8_t)i);  // bus 2 backs up: 1 in the TX FIFO, 229 queued
  }
  int forwarded = count(2U, 0x100U);
  CHECK(forwarded == 1);
  int blocked = (int)safety_tx_blocked;
  can_send(&copy, 2U, false);
  CHECK((int)safety_tx_blocked == blocked);   // accepted
  advance(CAN_TX_MAX_HEAD_WAIT_US * 5U);       // the forwarded backlog has waited 50 ms: host admission doesn't care
  CHECK(can_tx_depth(2U) == (CAN_TX_FWD_SIZE - 1U + 1U));
  int before = tx_n;
  tx_done(2U);                                 // the forwarded frame in the TX FIFO completes
  CHECK(tx_n == (before + 1));
  if (tx_n == (before + 1)) {
    CHECK(tx_log[before].addr == 0xEAU);       // the copy is next, one frame slot later
  }
  tx_done(2U);
  CHECK(completed(2U, 0xEAU) == 1);
  CHECK(tx_log[tx_n - 1].addr == 0x101U);      // then the backlog resumes in order
  report("host_copy_ahead_of_forwarding_backlog");
}

// round 5: the real MDPS frames forwarded to the backed-up bus 2 before the first copy are removed when the copy is
// accepted, so the camera never gets an older counter after the copy (the copy keeps the real frame's counter)
static void copy_removes_queued_real_mdps(void) {
  reset(IONIQ_9);
  other(car_can, 0x100U, 0U);  // bus 2 busy: this one sits in its TX FIFO
  uint8_t cam[24] = {0};
  cam[3] = 1U << 4;            // ADAS_ActvACILvl2Sta 1
  uint8_t mdps[24] = {0};
  mdps[18] = 1U;               // MDPS_ADASAciActvSta_Lv2 1
  for (uint8_t n = 1U; n <= 12U; n++) {
    cam[2] = n;
    canfd24(0xCBU, cam);
    rx(2U, 0xCBU, cam, 12U);
    mdps[2] = n;
    canfd24(0xEAU, mdps);
    rx(car_can, 0xEAU, mdps, 12U);  // forwarded to the camera once the real MDPS has run copy-free
    other(car_can, 0x110U + n, n);
  }
  CHECK(safety_fwd_hook(0, 0xEA) == 2);  // the real MDPS still reaches the camera: some of it is queued
  int real_queued = 0;
  for (uint32_t i = can_fwd3_q.r_ptr; i != can_fwd3_q.w_ptr; i = (i + 1U) % can_fwd3_q.fifo_size) {
    real_queued += (can_fwd3_q.elems[i].addr == 0xEAU) ? 1 : 0;
  }
  CHECK(real_queued >= 5);
  CANPacket_t copy = {0};
  copy.addr = 0xEAU;
  copy.bus = 2U;
  copy.fd = 1U;
  copy.data_len_code = 12U;
  (void)memcpy(copy.data, mdps, 24U);    // the copy of real frame 12
  can_set_checksum(&copy);
  int blocked = (int)safety_tx_blocked;
  can_send(&copy, 2U, false);
  CHECK((int)safety_tx_blocked == blocked);  // accepted
  CHECK(safety_fwd_hook(0, 0xEA) == -1);
  int first = tx_n;
  tx_done_all();
  int copies = 0;
  int others = 0;
  for (int i = first; i < tx_n; i++) {
    if ((tx_log[i].bus == 2U) && (tx_log[i].addr == 0xEAU)) {
      CHECK(tx_log[i].data[2] == 12U);   // only the copy: no real frame with an older counter after it
      copies++;
    } else if ((tx_log[i].bus == 2U) && (tx_log[i].addr > 0x110U) && (tx_log[i].addr <= 0x11CU)) {
      others++;
    }
  }
  CHECK(copies == 1);
  CHECK(others == 12);                    // the other forwarded frames all go
  report("copy_removes_queued_real_mdps");
}

static void cluster_cars_checksum(CANPacket_t *p) {
  const uint32_t crc = hyundai_common_canfd_compute_checksum(p);
  p->data[0] = crc & 0xFFU;
  p->data[1] = crc >> 8;
  can_set_checksum(p);
}

static void cluster_cars_replaces_only_the_forward(void) {
  reset(IONIQ_9 | 16384U);
  CANPacket_t camera = {0};
  camera.addr = 0x162U;
  camera.bus = 2U;
  camera.fd = 1U;
  camera.data_len_code = 13U;
  camera.data[2] = 255U;
  camera.data[8] = 2U;
  cluster_cars_checksum(&camera);
  rx(2U, camera.addr, camera.data, camera.data_len_code);
  tx_done_all();
  CHECK((tx_n == 1) && (tx_log[0].bus == 0U) && (memcmp(tx_log[0].data, camera.data, 32U) == 0));

  CANPacket_t host = camera;
  host.bus = 0U;
  host.data[8] = 4U;
  cluster_cars_checksum(&host);
  const int blocked = (int)safety_tx_blocked;
  can_send(&host, 0U, false);
  tx_done_all();
  CHECK((tx_n == 1) && ((int)safety_tx_blocked == blocked));  // host copy is accepted and held

  fake_us += 50000U;
  camera.data[2] = 0U;
  camera.data[27] = 5U;  // the new camera frame carries a different FCA fault
  cluster_cars_checksum(&camera);
  rx(2U, camera.addr, camera.data, camera.data_len_code);
  tx_done_all();
  CANPacket_t expected = camera;
  expected.data[8] = 4U;
  cluster_cars_checksum(&expected);
  CHECK((tx_n == 2) && (tx_log[1].bus == 0U) && (memcmp(tx_log[1].data, expected.data, 32U) == 0));

  fake_us += 100000U;
  camera.data[2] = 1U;
  cluster_cars_checksum(&camera);
  rx(2U, camera.addr, camera.data, camera.data_len_code);
  tx_done_all();
  CHECK((tx_n == 3) && (tx_log[2].bus == 0U) && (memcmp(tx_log[2].data, camera.data, 32U) == 0));
  report("cluster_cars_replaces_only_the_forward");
}

int main(void) {
  void *ram = mmap((void *)RAM_BASE, RAM_SIZE, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0);
  if (ram != (void *)RAM_BASE) {
    printf("FAIL mmap: cannot map the FDCAN registers and message RAM at 0x%lx\n", RAM_BASE);
    return 2;
  }
  forwarding_unchanged();
  released_on_the_same_bus();
  busy_fifo_drops_it();
  backlog_drops_it();
  newer_frame_received_drops_it();
  cancelled_at_the_next_stock_frame();
  cancelled_after_the_deadline();
  never_cancels_a_later_frame();
  deadline_without_a_received_frame();
  deadline_spares_a_later_frame();
  release_is_not_split();
  cancel_is_not_split();
  nothing_cancelled_once_it_went_out();
  deadline_on_a_flipped_harness();
  ignored_cancel_goes_out_once();
  late_deadline_frame_on_the_wire();
  late_frame_done_before_the_deadline_runs();
  no_second_copy_after_a_late_one();
  in_time_frame_seen_late_latches();
  forwarding_backlog_leaves_host_room();
  stateless_host_frame_dropped_when_late();
  accepted_mdps_copy_sent_however_late();
  host_copy_ahead_of_forwarding_backlog();
  copy_removes_queued_real_mdps();
  cluster_cars_replaces_only_the_forward();
  return (failed == 0) ? 0 : 1;
}
