#include "config.h"
#include "can.h"

bool can_init(uint8_t can_number) { return true; }
void process_can(uint8_t can_number) { }
//int safety_tx_hook(CANPacket_t *to_send) { return 1; }

typedef struct harness_configuration harness_configuration;
// counted: USB endpoint 3 is let take writes again (can_comms.h refresh_can_tx_slots_available, once there is room)
static int resume_usb_n = 0;
void can_tx_comms_resume_usb(void) { resume_usb_n++; }
int test_resume_usb_count(void) { return resume_usb_n; }
void fault_safe_state(void) { }
void mpu_safety_open(void) { }
void mpu_safety_close(void) { }

#include "health.h"
#include "sys/faults.h"
#include "libc.h"
#include "boards/board_declarations.h"
#include "opendbc/safety/safety.h"
#include "main_definitions.h"
#include "drivers/can_common.h"

// test only: openpilot engaged, on both safety copies (opendbc's libsafety has set_controls_allowed; libpanda does not)
void test_set_controls_allowed(bool c) {
  safety_a.state.controls_allowed = c;
  safety_b.state.controls_allowed = c;
}

can_ring *rx_q = &can_rx_q;
can_ring *tx1_q = &can_tx1_q;
can_ring *tx2_q = &can_tx2_q;
can_ring *tx3_q = &can_tx3_q;
can_ring *fwd1_q = &can_fwd1_q;
can_ring *fwd2_q = &can_fwd2_q;
can_ring *fwd3_q = &can_fwd3_q;

#include "comms_definitions.h"
extern uint32_t spi_can_tx_nack_count;  // drivers/spi.h, included below
#include "can_comms.h"

// the real SPI endpoint handler (board/drivers/spi.h): only endpoint 3, the host's CAN TX writes, is driven here
static uint8_t fake_uid[12];
#define UID_BASE (fake_uid)
void llspi_init(void) { }
void llspi_queue(const uint8_t *tx, uint16_t tx_len) { (void)tx; (void)tx_len; }
uint16_t llspi_rx_count(void) { return 0U; }
int comms_control_handler(ControlPacket_t *req, uint8_t *resp) { (void)req; (void)resp; return 0; }
void comms_endpoint2_write(const uint8_t *data, uint32_t len) { (void)data; (void)len; }
#include "drivers/spi.h"

// a host CAN TX write as SPI endpoint 3 handles it: true = ACK (written), false = NACK (the host retries)
bool spi_can_tx_write(const uint8_t *data, uint16_t len) {
  uint8_t resp[1];
  uint16_t resp_len = 0U;
  return spi_handle_endpoint(3U, data, len, 0U, resp, &resp_len);
}
