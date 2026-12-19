// Host harness for board/main_comms.h: the real comms_control_handler, compiled for the host with the board's own
// headers (STM32H725 register definitions, no ALLOW_DEBUG), answers control requests the way the firmware does.
// Only the requests a scenario sends run, so the hardware the other requests touch is declared but never reached.
// Linux only, like tests/fdcan (the same alpine container elsewhere). Prints "PASS <name>" or "FAIL <name>: <why>".
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#define STM32H7
#include "stm32h725xx.h"

#define CAN_INTERRUPT_RATE 16000U
#define NUM_INTERRUPTS 163U
#define MAX_CAN_MSGS_PER_SPI_BULK_TRANSFER 170U
#define MAX_CAN_MSGS_PER_USB_BULK_TRANSFER 51U
#define USBPACKET_MAX_SIZE 0x40U
#define ENTER_CRITICAL() do { } while (0)
#define EXIT_CRITICAL() do { } while (0)

static uint32_t fake_us = 1000000U;
uint32_t microsecond_timer_get(void) { return fake_us; }
void print(const char *a) { printf("%s", a); }
void puth(unsigned int i) { printf("%u", i); }

#include "board/utils.h"
#include "board/can.h"
#include "board/health.h"
#include "board/sys/faults.h"
#include "board/libc.h"
#include "board/drivers/drivers.h"
#include "board/stm32h7/llfdcan_declarations.h"
typedef struct harness_configuration harness_configuration;
#include "board/boards/board_declarations.h"
#include "board/comms_definitions.h"
float dts_get_temperature(void);
#define GITVERSION "harness"
#define HEALTH_PACKET_VERSION 0U
#define CAN_PACKET_VERSION_HASH 0U
#define DEVICE_SERIAL_NUMBER_ADDRESS 0x080FFFC0U
#define PROVISION_CHUNK_LEN 0x20
void get_provision_chunk(uint8_t *resp);
#define ENTER_BOOTLOADER_MAGIC 0xdeadbeefU
#define ENTER_SOFTLOADER_MAGIC 0xdeadc0deU
uint32_t enter_bootloader_mode;

#include "opendbc/safety/safety.h"
#include "board/main_definitions.h"
#include "board/drivers/can_common.h"

uint32_t spi_can_tx_nack_count = 0U;
#include "board/can_comms.h"
#include "board/main_comms.h"

// ***************************** what the handler links against *****************************
// The requests the scenarios send don't reach these; they only have to exist.
void set_safety_mode(uint16_t mode, uint16_t param) { (void)mode; (void)param; }
void fan_set_power(uint8_t percentage) { (void)percentage; }
bool harness_check_ignition(void) { return false; }
void can_tx_comms_resume_usb(void) { }
void mpu_safety_open(void) { }
void mpu_safety_close(void) { }
void process_can(uint8_t can_number) { (void)can_number; }  // no TX interrupt: queued frames stay queued
bool can_init(uint8_t can_number) { (void)can_number; return true; }
bool is_car_safety_mode(uint16_t mode) { (void)mode; return false; }
void set_power_save_state(bool enable) { (void)enable; }
void clock_source_set_timer_params(uint16_t param1, uint16_t param2) { (void)param1; (void)param2; }
void set_intercept_relay(bool intercept, bool ignition_relay) { (void)intercept; (void)ignition_relay; }
void update_can_health_pkt(uint8_t can_number, uint32_t ir_reg) { (void)can_number; (void)ir_reg; }
bool debug_get_char(char *elem) { (void)elem; return false; }
void get_provision_chunk(uint8_t *resp) { (void)resp; }
float dts_get_temperature(void) { return 25.0f; }
struct fan_state_t fan_state;
struct harness_t harness;
interrupt interrupts[NUM_INTERRUPTS];
const uint32_t speeds[SPEEDS_ARRAY_SIZE] = {0};
const uint32_t data_speeds[DATA_SPEEDS_ARRAY_SIZE] = {0};
float interrupt_load;
uint16_t spi_error_count;
bool bootkick_reset_triggered;
bool power_save_enabled;
uint16_t sound_output_level;
int app_start[0xc000];

// ***************************** scenarios *****************************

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

static int control_read(uint8_t request, uint8_t *resp) {
  ControlPacket_t req = {0};
  req.request = request;
  req.length = USBPACKET_MAX_SIZE;
  return comms_control_handler(&req, resp);
}

// 0xc7 answers can_tx_stats_t, all of it, through the real switch. The reply is printed for the Python side, which
// decodes it with Panda.can_tx_stats()
static void can_tx_stats_request(void) {
  CANPacket_t pkt = {0};
  pkt.addr = 0x100U;
  can_set_checksum(&pkt);
  CANPacket_t diag = {0};
  diag.addr = 0x7E0U;
  diag.data_len_code = 8U;
  can_set_checksum(&diag);
  CHECK(set_safety_hooks(SAFETY_ELM327, 0U) == 0);  // its hook keeps no state: a late frame may be dropped
  for (int i = 0; i < 3; i++) {
    CANPacket_t p = diag;
    can_send(&p, 1U, false);           // bus 1: 3 host frames accepted
  }
  CHECK(can_tx_depth(1U) == 3U);
  fake_us += 20000U;                   // and taken 20 ms later: dropped (age_drop)
  CANPacket_t out;
  CHECK(!can_tx_next(1U, &out));
  for (uint32_t i = 0U; i < (CAN_TX_HOST_SIZE - 1U); i++) {
    CANPacket_t p = pkt;
    can_send(&p, 0U, true);            // bus 0: the host lane full of the panda's own frames
  }
  for (int i = 0; i < 5; i++) {
    CANPacket_t p = pkt;
    can_send(&p, 0U, false);           // 5 host frames dropped for a full host lane (host_drop)
  }
  for (int i = 0; i < 40; i++) {
    can_forward(&pkt, 1U);   // bus 1: 40 queued
  }
  for (int i = 0; i < 300; i++) {
    can_forward(&pkt, 2U);   // bus 2: the forwarding lane's 229 queued, 71 dropped
  }
  can_tx_note_wait_nack(1U);  // two bus-1 writes refused behind a held head
  can_tx_note_wait_nack(1U);
  spi_can_tx_nack_count = 7U;
  uint8_t resp[USBPACKET_MAX_SIZE] = {0};
  int len = control_read(0xc7U, resp);
  CHECK(len == (int)sizeof(can_tx_stats_t));
  can_tx_stats_t s;
  (void)memcpy(&s, resp, sizeof(s));
  CHECK((s.depth[0] == 186U) && (s.depth[1] == 40U) && (s.depth[2] == 229U));
  CHECK((s.max_depth[0] == 186U) && (s.max_depth[1] == 40U) && (s.max_depth[2] == 229U));
  CHECK((s.fwd_drop[0] == 0U) && (s.fwd_drop[1] == 0U) && (s.fwd_drop[2] == 71U));
  CHECK((s.host_drop[0] == 5U) && (s.host_drop[1] == 0U) && (s.host_drop[2] == 0U));
  CHECK((s.wait_nack[0] == 0U) && (s.wait_nack[1] == 2U) && (s.wait_nack[2] == 0U));
  CHECK((s.age_drop[0] == 0U) && (s.age_drop[1] == 3U) && (s.age_drop[2] == 0U));
  CHECK(s.spi_nack == 7U);
  printf("RESP 0xc7 %d ", len);
  for (int i = 0; i < len; i++) {
    printf("%02x", resp[i]);
  }
  printf("\n");
  report("can_tx_stats_request");
}

// 0xf1 with a bus number empties both of that bus's TX lanes, the forwarding lane included, and no other bus's
static void clear_request_empties_both_lanes(void) {
  CANPacket_t pkt = {0};
  pkt.addr = 0x100U;
  can_set_checksum(&pkt);
  can_tx_clear(1U);
  can_tx_clear(2U);
  for (int i = 0; i < 5; i++) {
    can_forward(&pkt, 1U);            // bus 1 forwarding lane
    can_forward(&pkt, 2U);
    can_send(&pkt, 1U, true);         // bus 1 host lane
  }
  ControlPacket_t req = {0};
  req.request = 0xf1U;
  req.param1 = 1U;
  (void)comms_control_handler(&req, NULL);
  CHECK(can_tx_lanes_empty(1U));
  CHECK(!can_tx_lanes_empty(2U));
  uint8_t resp[USBPACKET_MAX_SIZE] = {0};
  (void)control_read(0xc7U, resp);
  can_tx_stats_t s;
  (void)memcpy(&s, resp, sizeof(s));
  CHECK((s.depth[1] == 0U) && (s.depth[2] == 5U));
  report("clear_request_empties_both_lanes");
}

int main(void) {
  can_tx_stats_request();
  clear_request_empties_both_lanes();
  return (failed == 0) ? 0 : 1;
}
