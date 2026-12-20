#ifndef BOARD_DRIVERS_FDCAN_H
#define BOARD_DRIVERS_FDCAN_H

#include "board/drivers/drivers.h"

FDCAN_GlobalTypeDef *cans[PANDA_CAN_CNT] = {FDCAN1, FDCAN2, FDCAN3};

// The frame a safety mode sends right behind a received frame (safety_rx_tx_hook: the Hyundai CAN-FD SPAS2 blinker
// piggyback) is built from that frame and is stale once a later one is on the bus. So it goes out only when that frame is
// the newest received (alone in RX FIFO 0) and into an idle transmitter (no frame queued for the bus, a free TX FIFO
// element), else it is dropped, and a copy still pending in the TX FIFO is cancelled when the next frame with the
// followed address arrives or CAN_BEHIND_DEADLINE_US after the release. The deadline needs no received frame: compare
// channel (can_number + 1) of the free-running microsecond timer fires it (can_behind_deadline), and every received
// frame checks it too. A cancel is a TXBCR request, written only while the element is still pending (TXBRP), so an
// idle element never carries a cancel into the next frame. Cancellation is "not intended for Tx FIFO operation"
// (M_CAN user manual 3.5.7, quoted at llcan_clear_send, which resets the core instead), and a frame already on the wire
// still completes, so the cancel is not trusted. Once the element frees (can_behind_outcome, before the next TXBAR write
// resets TXBTO), a frame went out late if its cancel was requested and TXBTO says it went out anyway, or if it is first
// seen gone at or after the deadline (it finished before the deadline's handler ran; the TX FIFO empty interrupt sees an
// in-time one at once). Then no piggyback frame is released again until the panda restarts (can_behind_late): at most
// one late frame per boot. The completion time is not kept (that needs a Tx event FIFO; the message RAM is full), so a
// frame that went out in time but is first seen after the deadline (both interrupts held by another) also latches: an
// accepted false latch, fail closed.
// Every path that changes a bus's TX FIFO (process_can from the TX interrupt, can_send from the RX interrupt and from
// USB/SPI) can preempt the others, so the check and the write each run inside one critical section.
#define CAN_BEHIND_DEADLINE_US 5000U
#define CAN_BEHIND_NO_ADDR 0xFFFFFFFFU  // no CAN address: the deadline only
typedef struct {
  bool pending;     // the frame was put in the TX FIFO and nothing has seen it leave (can_behind_outcome)
  bool cancelled;   // a cancel was requested while it was pending: its outcome is read when the element frees
  uint32_t addr;    // address of the frame it follows
  uint32_t ts;      // release time
  uint32_t tx_bit;  // its TX FIFO element
} can_behind_t;
static can_behind_t can_behind[PANDA_CAN_CNT];
static bool can_behind_late = false;  // a piggyback frame went out late; never cleared

// called with interrupts disabled, before anything writes TXBAR (which resets TXBTO)
static void can_behind_outcome(uint8_t can_number) {
  const FDCAN_GlobalTypeDef *FDCANx = CANIF_FROM_CAN_NUM(can_number);
  uint32_t tx_bit = can_behind[can_number].tx_bit;
  if ((FDCANx->TXBRP & tx_bit) == 0U) {
    bool sent_anyway = can_behind[can_number].cancelled && ((FDCANx->TXBTO & tx_bit) != 0U);
    bool seen_late = can_behind[can_number].pending &&
                     (get_ts_elapsed(microsecond_timer_get(), can_behind[can_number].ts) >= CAN_BEHIND_DEADLINE_US);
    if (sent_anyway || seen_late) {
      can_behind_late = true;
    }
    can_behind[can_number].cancelled = false;
    can_behind[can_number].pending = false;
  }
}

static bool can_set_speed(uint8_t can_number) {
  bool ret = true;
  FDCAN_GlobalTypeDef *FDCANx = CANIF_FROM_CAN_NUM(can_number);
  uint8_t bus_number = BUS_NUM_FROM_CAN_NUM(can_number);

  ret &= llcan_set_speed(
    FDCANx,
    bus_config[bus_number].can_speed,
    bus_config[bus_number].can_data_speed,
    bus_config[bus_number].canfd_non_iso,
    can_loopback,
    can_silent
  );
  return ret;
}

void can_clear_send(FDCAN_GlobalTypeDef *FDCANx, uint8_t can_number) {
  static uint32_t last_reset = 0U;
  uint32_t time = microsecond_timer_get();

  // Resetting CAN core is a slow blocking operation, limit frequency
  if (get_ts_elapsed(time, last_reset) > 100000U) {  // 10 Hz
    can_health[can_number].can_core_reset_cnt += 1U;
    can_health[can_number].total_tx_lost_cnt += (FDCAN_TX_FIFO_EL_CNT - (FDCANx->TXFQS & FDCAN_TXFQS_TFFL)); // TX FIFO msgs will be lost after reset
    llcan_clear_send(FDCANx);
    last_reset = time;
  }
}

void update_can_health_pkt(uint8_t can_number, uint32_t ir_reg) {
  uint8_t can_irq_number[PANDA_CAN_CNT][2] = {
    { FDCAN1_IT0_IRQn, FDCAN1_IT1_IRQn },
    { FDCAN2_IT0_IRQn, FDCAN2_IT1_IRQn },
    { FDCAN3_IT0_IRQn, FDCAN3_IT1_IRQn },
  };

  FDCAN_GlobalTypeDef *FDCANx = CANIF_FROM_CAN_NUM(can_number);
  uint32_t psr_reg = FDCANx->PSR;
  uint32_t ecr_reg = FDCANx->ECR;

  can_health[can_number].bus_off = ((psr_reg & FDCAN_PSR_BO) >> FDCAN_PSR_BO_Pos);
  can_health[can_number].bus_off_cnt += can_health[can_number].bus_off;
  can_health[can_number].error_warning = ((psr_reg & FDCAN_PSR_EW) >> FDCAN_PSR_EW_Pos);
  can_health[can_number].error_passive = ((psr_reg & FDCAN_PSR_EP) >> FDCAN_PSR_EP_Pos);

  can_health[can_number].last_error = ((psr_reg & FDCAN_PSR_LEC) >> FDCAN_PSR_LEC_Pos);
  if ((can_health[can_number].last_error != 0U) && (can_health[can_number].last_error != 7U)) {
    can_health[can_number].last_stored_error = can_health[can_number].last_error;
  }

  can_health[can_number].last_data_error = ((psr_reg & FDCAN_PSR_DLEC) >> FDCAN_PSR_DLEC_Pos);
  if ((can_health[can_number].last_data_error != 0U) && (can_health[can_number].last_data_error != 7U)) {
    can_health[can_number].last_data_stored_error = can_health[can_number].last_data_error;
  }

  can_health[can_number].receive_error_cnt = ((ecr_reg & FDCAN_ECR_REC) >> FDCAN_ECR_REC_Pos);
  can_health[can_number].transmit_error_cnt = ((ecr_reg & FDCAN_ECR_TEC) >> FDCAN_ECR_TEC_Pos);

  can_health[can_number].irq0_call_rate = interrupts[can_irq_number[can_number][0]].call_rate;
  can_health[can_number].irq1_call_rate = interrupts[can_irq_number[can_number][1]].call_rate;

  if (ir_reg != 0U) {
    // Clear error interrupts
    FDCANx->IR |= (FDCAN_IR_PED | FDCAN_IR_PEA | FDCAN_IR_EP | FDCAN_IR_BO | FDCAN_IR_RF0L);
    can_health[can_number].total_error_cnt += 1U;
    // Check for RX FIFO overflow
    if ((ir_reg & (FDCAN_IR_RF0L)) != 0U) {
      can_health[can_number].total_rx_lost_cnt += 1U;
    }
    // Cases:
    // 1. while multiplexing between buses 1 and 3 we are getting ACK errors that overwhelm CAN core, by resetting it recovers faster
    // 2. H7 gets stuck in bus off recovery state indefinitely
    if ((((can_health[can_number].last_error == CAN_ACK_ERROR) || (can_health[can_number].last_data_error == CAN_ACK_ERROR)) && (can_health[can_number].transmit_error_cnt > 127U)) ||
     ((ir_reg & FDCAN_IR_BO) != 0U)) {
      can_clear_send(FDCANx, can_number);
    }
  }
}

// ***************************** CAN *****************************
// FDFDCANx_IT1 IRQ Handler (TX)
void process_can(uint8_t can_number) {
  if (can_number != 0xffU) {
    ENTER_CRITICAL();

    FDCAN_GlobalTypeDef *FDCANx = CANIF_FROM_CAN_NUM(can_number);
    uint8_t bus_number = BUS_NUM_FROM_CAN_NUM(can_number);

    FDCANx->IR |= FDCAN_IR_TFE; // Clear Tx FIFO Empty flag
    can_behind_outcome(can_number);

    if ((FDCANx->TXFQS & FDCAN_TXFQS_TFQF) == 0U) {
      CANPacket_t to_send;
      if (can_tx_next(bus_number, &to_send)) {  // host lane first
        if (can_check_checksum(&to_send)) {
          can_health[can_number].total_tx_cnt += 1U;

          uint32_t TxFIFOSA = FDCAN_START_ADDRESS + (can_number * FDCAN_OFFSET) + (FDCAN_RX_FIFO_0_EL_CNT * FDCAN_RX_FIFO_0_EL_SIZE);
          // get the index of the next TX FIFO element (0 to FDCAN_TX_FIFO_EL_CNT - 1)
          uint32_t tx_index = (FDCANx->TXFQS >> FDCAN_TXFQS_TFQPI_Pos) & 0x1FU;
          // only send if we have received a packet
          canfd_fifo *fifo;
          fifo = (canfd_fifo *)(TxFIFOSA + (tx_index * FDCAN_TX_FIFO_EL_SIZE));

          fifo->header[0] = (to_send.extended << 30) | ((to_send.extended != 0U) ? (to_send.addr) : (to_send.addr << 18));

          // If canfd_auto is set, outgoing packets will be automatically sent as CAN-FD if an incoming CAN-FD packet was seen
          bool fd = bus_config[can_number].canfd_auto ? bus_config[can_number].canfd_enabled : (bool)(to_send.fd > 0U);
          uint32_t canfd_enabled_header = fd ? (1UL << 21) : 0UL;

          uint32_t brs_enabled_header = bus_config[can_number].brs_enabled ? (1UL << 20) : 0UL;
          fifo->header[1] = (to_send.data_len_code << 16) | canfd_enabled_header | brs_enabled_header;

          uint8_t data_len_w = (dlc_to_len[to_send.data_len_code] / 4U);
          data_len_w += ((dlc_to_len[to_send.data_len_code] % 4U) > 0U) ? 1U : 0U;
          for (unsigned int i = 0; i < data_len_w; i++) {
            BYTE_ARRAY_TO_WORD(fifo->data_word[i], &to_send.data[i*4U]);
          }

          FDCANx->TXBAR = (1UL << tx_index);

          // Send back to USB
          CANPacket_t to_push;

          to_push.fd = fd;
          to_push.returned = 1U;
          to_push.rejected = 0U;
          to_push.extended = to_send.extended;
          to_push.addr = to_send.addr;
          to_push.bus = bus_number;
          to_push.data_len_code = to_send.data_len_code;
          (void)memcpy(to_push.data, to_send.data, dlc_to_len[to_push.data_len_code]);
          can_set_checksum(&to_push);

          rx_buffer_overflow += can_push(&can_rx_q, &to_push) ? 0U : 1U;
        } else {
          can_health[can_number].total_tx_checksum_error_cnt += 1U;
        }

        refresh_can_tx_slots_available();
      }
    }
    EXIT_CRITICAL();
  }
}

static void can_behind_cancel(uint8_t can_number, uint32_t addr) {
  FDCAN_GlobalTypeDef *FDCANx = CANIF_FROM_CAN_NUM(can_number);
  ENTER_CRITICAL();  // process_can must not put another frame in the element between the check and the cancel
  can_behind_outcome(can_number);  // pending from here on: still in the element (TXBRP)
  if (can_behind[can_number].pending &&
      ((addr == can_behind[can_number].addr) || (get_ts_elapsed(microsecond_timer_get(), can_behind[can_number].ts) >= CAN_BEHIND_DEADLINE_US))) {
    FDCANx->TXBCR = can_behind[can_number].tx_bit;
    can_behind[can_number].cancelled = true;
    can_behind[can_number].pending = false;
  }
  EXIT_CRITICAL();
}

// TIM_DIER_CCxIE and TIM_SR_CCxIF of compare channel (can_number + 1): both are this bit
static uint32_t can_behind_channel(uint8_t can_number) {
  uint32_t cc1 = TIM_SR_CC1IF;
  return cc1 << can_number;
}

static void can_behind_deadline(void) {
  for (uint8_t can_number = 0U; can_number < PANDA_CAN_CNT; can_number++) {
    uint32_t ch = can_behind_channel(can_number);
    if (((MICROSECOND_TIMER->DIER & ch) != 0U) && ((MICROSECOND_TIMER->SR & ch) != 0U)) {
      MICROSECOND_TIMER->DIER &= ~ch;
      MICROSECOND_TIMER->SR = ~ch;
      can_behind_cancel(can_number, CAN_BEHIND_NO_ADDR);
    }
  }
}

static void can_behind_arm(uint8_t can_number, uint32_t ts) {
  volatile uint32_t *ccr[PANDA_CAN_CNT] = {&(MICROSECOND_TIMER->CCR1), &(MICROSECOND_TIMER->CCR2), &(MICROSECOND_TIMER->CCR3)};
  *ccr[can_number] = ts + CAN_BEHIND_DEADLINE_US;
  MICROSECOND_TIMER->SR = ~can_behind_channel(can_number);
  MICROSECOND_TIMER->DIER |= can_behind_channel(can_number);
}

static void can_send_behind(uint8_t can_number, CANPacket_t *to_send, uint32_t addr) {
  const FDCAN_GlobalTypeDef *FDCANx = CANIF_FROM_CAN_NUM(can_number);
  uint8_t bus_number = BUS_NUM_FROM_CAN_NUM(can_number);

  ENTER_CRITICAL();
  bool lanes_empty = can_tx_lanes_empty(bus_number);
  if (((FDCANx->RXF0S & FDCAN_RXF0S_F0FL) == 1U) && lanes_empty && ((FDCANx->TXFQS & FDCAN_TXFQS_TFQF) == 0U)) {
    // the element is free and only a TXBAR write makes it pending again, so the outcome of its last frame is final now:
    // read it before deciding (the copy before this one may have completed late since can_behind_cancel looked)
    can_behind_outcome(can_number);
    if (!can_behind_late) {
      uint32_t tx_bit = 1UL << ((FDCANx->TXFQS >> FDCAN_TXFQS_TFQPI_Pos) & 0x1FU);
      can_set_checksum(to_send);
      can_send(to_send, bus_number, true);  // process_can writes it to tx_bit now
      can_behind[can_number].pending = true;
      can_behind[can_number].addr = addr;
      can_behind[can_number].ts = microsecond_timer_get();
      can_behind[can_number].tx_bit = tx_bit;
      can_behind_arm(can_number, can_behind[can_number].ts);
    }
  }
  EXIT_CRITICAL();
}

// FDFDCANx_IT0 IRQ Handler (RX and errors)
// blink blue when we are receiving CAN messages
static void can_rx(uint8_t can_number) {
  FDCAN_GlobalTypeDef *FDCANx = CANIF_FROM_CAN_NUM(can_number);
  uint8_t bus_number = BUS_NUM_FROM_CAN_NUM(can_number);

  uint32_t ir_reg = FDCANx->IR;

  // Clear all new messages from Rx FIFO 0
  FDCANx->IR |= FDCAN_IR_RF0N;
  while ((FDCANx->RXF0S & FDCAN_RXF0S_F0FL) != 0U) {
    can_health[can_number].total_rx_cnt += 1U;
    // get the index of the next RX FIFO element (0 to FDCAN_RX_FIFO_0_EL_CNT - 1)
    uint32_t rx_fifo_idx = (uint8_t)((FDCANx->RXF0S >> FDCAN_RXF0S_F0GI_Pos) & 0x3FU);

    // Recommended to offset get index by at least +1 if RX FIFO is in overwrite mode and full (datasheet)
    if ((FDCANx->RXF0S & FDCAN_RXF0S_F0F) == FDCAN_RXF0S_F0F) {
      rx_fifo_idx = ((rx_fifo_idx + 1U) >= FDCAN_RX_FIFO_0_EL_CNT) ? 0U : (rx_fifo_idx + 1U);
      can_health[can_number].total_rx_lost_cnt += 1U; // At least one message was lost
    }

    uint32_t RxFIFO0SA = FDCAN_START_ADDRESS + (can_number * FDCAN_OFFSET);
    CANPacket_t to_push;
    const canfd_fifo *fifo;

    // getting address
    fifo = (const canfd_fifo *)(RxFIFO0SA + (rx_fifo_idx * FDCAN_RX_FIFO_0_EL_SIZE));

    bool canfd_frame = ((fifo->header[1] >> 21) & 0x1U);
    bool brs_frame = ((fifo->header[1] >> 20) & 0x1U);

    to_push.fd = canfd_frame;
    to_push.returned = 0U;
    to_push.rejected = 0U;
    to_push.extended = (fifo->header[0] >> 30) & 0x1U;
    to_push.addr = ((to_push.extended != 0U) ? (fifo->header[0] & 0x1FFFFFFFU) : ((fifo->header[0] >> 18) & 0x7FFU));
    to_push.bus = bus_number;
    to_push.data_len_code = ((fifo->header[1] >> 16) & 0xFU);

    uint8_t data_len_w = (dlc_to_len[to_push.data_len_code] / 4U);
    data_len_w += ((dlc_to_len[to_push.data_len_code] % 4U) > 0U) ? 1U : 0U;
    for (unsigned int i = 0; i < data_len_w; i++) {
      WORD_TO_BYTE_ARRAY(&to_push.data[i*4U], fifo->data_word[i]);
    }
    can_set_checksum(&to_push);

    can_behind_cancel(can_number, to_push.addr);

    // forwarding
    mpu_safety_open();
    int bus_fwd_num = safety_fwd_hook(bus_number, to_push.addr);
    safety_rx_invalid += safety_rx_hook(&to_push) ? 0U : 1U;
    // Safety may send behind this frame on the same bus or replace its allowed forward.
    CANPacket_t to_send_behind;
    bool send_behind = safety_rx_tx_hook(&to_push, &to_send_behind);
    mpu_safety_close();
    if (bus_fwd_num >= 0) {
      CANPacket_t to_send;

      to_send.fd = to_push.fd;
      to_send.returned = 0U;
      to_send.rejected = 0U;
      to_send.extended = to_push.extended;
      to_send.addr = to_push.addr;
      to_send.bus = to_push.bus;
      to_send.data_len_code = to_push.data_len_code;
      const bool replace = send_behind && (to_send_behind.bus == (uint8_t)bus_fwd_num);
      (void)memcpy(to_send.data, replace ? to_send_behind.data : to_push.data, GET_LEN(&to_push));
      can_set_checksum(&to_send);

      can_forward(&to_send, (uint8_t)bus_fwd_num);
      can_health[can_number].total_fwd_cnt += 1U;
    }

    if (send_behind && (to_send_behind.bus == bus_number)) {
      can_send_behind(can_number, &to_send_behind, to_push.addr);
    }

    #ifdef PANDA_BODY
    body_can_rx(&to_push);
    #endif

    ignition_can_hook(&to_push);

    led_set(LED_BLUE, true);
    rx_buffer_overflow += can_push(&can_rx_q, &to_push) ? 0U : 1U;

    // Enable CAN FD and BRS if CAN FD message was received
    if (!(bus_config[can_number].canfd_enabled) && (canfd_frame)) {
      bus_config[can_number].canfd_enabled = true;
    }
    if (!(bus_config[can_number].brs_enabled) && (brs_frame)) {
      bus_config[can_number].brs_enabled = true;
    }

    // update read index
    FDCANx->RXF0A = rx_fifo_idx;
  }

  // Error handling
  if ((ir_reg & (FDCAN_IR_PED | FDCAN_IR_PEA | FDCAN_IR_EP | FDCAN_IR_BO | FDCAN_IR_RF0L)) != 0U) {
    update_can_health_pkt(can_number, ir_reg);
  }
}

static void FDCAN1_IT0_IRQ_Handler(void) { can_rx(0); }
static void FDCAN1_IT1_IRQ_Handler(void) { process_can(0); }

static void FDCAN2_IT0_IRQ_Handler(void) { can_rx(1); }
static void FDCAN2_IT1_IRQ_Handler(void) { process_can(1); }

static void FDCAN3_IT0_IRQ_Handler(void) { can_rx(2);  }
static void FDCAN3_IT1_IRQ_Handler(void) { process_can(2); }

bool can_init(uint8_t can_number) {
  bool ret = false;

  REGISTER_INTERRUPT(FDCAN1_IT0_IRQn, FDCAN1_IT0_IRQ_Handler, CAN_INTERRUPT_RATE, FAULT_INTERRUPT_RATE_CAN_1)
  REGISTER_INTERRUPT(FDCAN1_IT1_IRQn, FDCAN1_IT1_IRQ_Handler, CAN_INTERRUPT_RATE, FAULT_INTERRUPT_RATE_CAN_1)
  REGISTER_INTERRUPT(FDCAN2_IT0_IRQn, FDCAN2_IT0_IRQ_Handler, CAN_INTERRUPT_RATE, FAULT_INTERRUPT_RATE_CAN_2)
  REGISTER_INTERRUPT(FDCAN2_IT1_IRQn, FDCAN2_IT1_IRQ_Handler, CAN_INTERRUPT_RATE, FAULT_INTERRUPT_RATE_CAN_2)
  REGISTER_INTERRUPT(FDCAN3_IT0_IRQn, FDCAN3_IT0_IRQ_Handler, CAN_INTERRUPT_RATE, FAULT_INTERRUPT_RATE_CAN_3)
  REGISTER_INTERRUPT(FDCAN3_IT1_IRQn, FDCAN3_IT1_IRQ_Handler, CAN_INTERRUPT_RATE, FAULT_INTERRUPT_RATE_CAN_3)
  // at most one per piggyback frame (50 Hz per bus); disabled compare channels raise none
  REGISTER_INTERRUPT(MICROSECOND_TIMER_IRQ, can_behind_deadline, 1000U, FAULT_INTERRUPT_RATE_CAN_1)
  nvic_enable(MICROSECOND_TIMER_IRQ);

  if (can_number != 0xffU) {
    FDCAN_GlobalTypeDef *FDCANx = CANIF_FROM_CAN_NUM(can_number);
    ret &= can_set_speed(can_number);
    ret &= llcan_init(FDCANx);
    // in case there are queued up messages
    process_can(can_number);
  }
  return ret;
}

#endif  // BOARD_DRIVERS_FDCAN_H
