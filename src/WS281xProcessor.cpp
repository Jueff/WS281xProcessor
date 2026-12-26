/*
 * SPDX-FileCopyrightText: 2025-2026 Juergen Winkler <MobaLedLib@gmx.at>
 * SPDX-License-Identifier: CC-BY-NC-4.0
 *
 * WS281xProcessor: Class for processing WS281x LED signals on RP2040 microcontrollers.
 * It handles signal reception and repetition using PIO state machines, manages DMA transfers
 * for efficient data gathering, and provides callback mechanisms for data reception and error handling.
*/

#include <stdio.h>
#include <array>
#include <cmath>
#include <functional>
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "hardware/structs/iobank0.h"
#include "WS281xProcessor.h"
#include "WS281xBase.h"
#include "ws281xReceiver.pio.h"
#include "ws281xRepeater.pio.h"
#include "WS2812Sender.h"
#include "rp2040_pio.h"
#include <Arduino.h>

// Globale Variablen
void* ws281xProcessor_instance = NULL;
uint32_t resetCnt = 0;
static volatile uint32_t ws281xRepeater_repeater_led_val = 0;
static volatile uint32_t ws281xRepeater_bits_to_write = 0;

// IRQ Handler Implementierungen
void ws281xRepeater_pio_irq0_handler()
{
  // this handler is also called to fill the tx fifo, an empty rx fifo would return an old, undefined value
  if (!pio_sm_is_rx_fifo_empty(pio0, 0))
  {
    // Number of bits which are missing for the following modules. This doesn't affect the receiver,
    // it detects incomplete data for this module on its own
    ws281xRepeater_bits_to_write = pio0->rxf[0];
    if (ws281xRepeater_bits_to_write != 0 && WS281xProcessor_ReceiveError) WS281xProcessor_ReceiveError();
  }

  if (!pio_sm_is_tx_fifo_full(pio0, 0))
  {
    pio_sm_put(pio0, 0, ws281xRepeater_repeater_led_val);
  }
}

void ws281xReceiver_pio1_irq0_handler()
{
  resetCnt = millis();

  // clear the flags before they are processed, otherwise an event which occurs meanwhile is lost
  const uint32_t flags = pio1->irq & 0x0e;
  pio1->irq = flags;

  auto proc = (WS281xProcessor*)ws281xProcessor_instance;
  if (flags & (1u << 2))   // reset detected before all bits have been read
  {
    if (proc != NULL)
    {
      proc->reset();
      proc->notifyReceiveError();
    }
    if (WS281xProcessor_ReceiveError) WS281xProcessor_ReceiveError();
  }
  else if (flags & (1u << 1))
  {
    if (proc != NULL)
    {
      if (!proc->takeFrame()) return;
      proc->notifyDataReceived();
    }
    if (WS281xProcessor_DataReceived) WS281xProcessor_DataReceived();
  }
}

// Methodenimplementierungen
WS281xProcessor::WS281xProcessor()
  : offset_receiver(0), sm_receiver(-1), offset_repeater(0), sm_repeater(0), dma_ctrl_chan(0), dma_gather_chan(0),
    led_state_address(nullptr), led_state_complete(nullptr), initialized(false), synchronized(false),
    ledsToSkip(0), ledsToRead(0), color_mapping(GRB), statusLEDActive(false)
{
}

WS281xProcessor::~WS281xProcessor() {
  if (!initialized) return;

  // no interrupt handler must use this instance any longer
  irq_set_enabled(PIO1_IRQ_0, false);
  pio_sm_set_enabled(pio1, sm_receiver, false);
  stopRepeaterSM();
  if (ws281xProcessor_instance == this) ws281xProcessor_instance = NULL;

  stopDMA();

  dma_channel_unclaim(dma_ctrl_chan);
  dma_channel_unclaim(dma_gather_chan);

  pio_remove_program(pio1, &ws281xReceiver_program, offset_receiver);
  pio_sm_unclaim(pio1, sm_receiver);

  pio_remove_program(pio0, &ws281xRepeater_program, offset_repeater);
  pio_sm_unclaim(pio0, sm_repeater);

  free((void*)led_state_address);
  free(led_state_complete);
  // TODO: Deinit GPIO
}

void WS281xProcessor::init(uint8_t dataInPin, uint8_t sidesetPin, uint8_t dataOutPin, uint8_t ledsToRead, uint8_t ledsToSkip, WS281xColorMapping mapping, bool statusLEDActive)
{
  if (this->ledsToSkip != 0 || this->ledsToRead != 0)
  {
    panic("Cannot init WS281x processor twice!");
    return;
  }
  if (!isSupportedLedCount(ledsToRead))
  {
    panic("WS281x processor: unsupported number of LEDs to read");
    return;
  }
  this->ledsToSkip = ledsToSkip;
  this->ledsToRead = ledsToRead;
  this->statusLEDActive = statusLEDActive;
  this->led_state_address = (uint32_t*)calloc(ledsToRead, sizeof(uint32_t));
  this->led_state_complete = (uint32_t*)calloc(ledsToRead, sizeof(uint32_t));
  if (led_state_address == nullptr || led_state_complete == nullptr)
  {
    panic("WS281x processor: out of memory");
    return;
  }
  this->color_mapping = mapping;
  ws281xProcessor_instance = this;

  if (!pio_can_add_program(pio1, &ws281xReceiver_program)) {
    panic("Cannot start WS281x client because PIOs do not have enough space.");
  }

  if (!pio_can_add_program(pio0, &ws281xRepeater_program))
  {
    panic("Cannot start WS281x Repeater because PIOs do not have enough space.");
  }

  offset_repeater = pio_add_program(pio0, &ws281xRepeater_program);
  pio0->instr_mem[offset_repeater + ws281xRepeater_offset_num_bits_emulate] = pio_encode_set(pio_y, statusLEDActive ? 24 : 0);
  pio0->instr_mem[offset_repeater + ws281xRepeater_offset_wait_sideset_reset] = pio_encode_wait_gpio(1, sidesetPin);
  pio0->instr_mem[offset_repeater + ws281xRepeater_offset_wait_sideset_bit] = pio_encode_wait_gpio(1, sidesetPin);

  sm_repeater = pio_claim_unused_sm(pio0, true);
  initGPIO_repeater(dataInPin, dataOutPin);
  initSMConfig_repeater(dataInPin, sidesetPin, dataOutPin);

  if (!pio_can_add_program(pio0, &ws2812sender_program))
  {
    panic("Cannot start WS2812 sender because PIOs do not have enough space.");
  }
  auto sender = new WS2812Sender();
  if (sender->init(dataOutPin)) {
    sender->setStatusLEDColor(10, 0, 0);
    delayMicroseconds(100);
  }
  delete sender;

  runRepeaterSM();

  offset_receiver = pio_add_program(pio1, &ws281xReceiver_program);
  auto parts = getBitOffsets(this->ledsToRead);

  pio1->instr_mem[offset_receiver + ws281xReceiver_offset_num_bits_const_1] = pio_encode_set(pio_x, parts.first);
  pio1->instr_mem[offset_receiver + ws281xReceiver_offset_num_bits_const_2] = pio_encode_set(pio_y, parts.first);
  pio1->instr_mem[offset_receiver + ws281xReceiver_offset_num_bits_shift_1] = pio_encode_in(pio_null, parts.second);
  pio1->instr_mem[offset_receiver + ws281xReceiver_offset_num_bits_shift_2] = pio_encode_in(pio_null, parts.second);

  sm_receiver = pio_claim_unused_sm(pio1, true);
  dma_gather_chan = dma_claim_unused_channel(true);
  dma_ctrl_chan = dma_claim_unused_channel(true);

  init_receiverGPIO(dataInPin, sidesetPin);
  initSMConfig(dataInPin, sidesetPin, dataOutPin);
  initDMA();
  restartDMA();
  synchronized = true;    // the state machine waits for the start of a frame
  initialized = true;

  pio1->irq = 0x0e;       // clear old events
  irq_set_exclusive_handler(PIO1_IRQ_0, ws281xReceiver_pio1_irq0_handler);
  pio_set_irq0_source_enabled(pio1, pis_interrupt1, true);
  pio_set_irq0_source_enabled(pio1, pis_interrupt2, true);
  pio_set_irq0_source_enabled(pio1, pis_interrupt3, true);

  irq_set_enabled(PIO1_IRQ_0, true);
  runSM(dataInPin);
}

const WS281xBase::RGBLED WS281xProcessor::getLED(uint8_t idx) const {
  if (idx >= ledsToRead) return ledStateToLED(0);
  return ledStateToLED(led_state_complete[idx]);
}

const void WS281xProcessor::startGatherDma() {
  resetRxBuffer();
}

inline const WS281xBase::RGBLED WS281xProcessor::ledStateToLED(const uint32_t val) const
{
  RGBLED result;
  switch (color_mapping) {
  case RGB:
    result.colors = {
        .r = (uint8_t)((val >> 16) & 0xFF),
        .g = (uint8_t)((val >> 8) & 0xFF),
        .b = (uint8_t)((val >> 0) & 0xFF)
    };
    break;
  case GRB:
  default:
    result.colors = {
        .r = (uint8_t)((val >> 8) & 0xFF),
        .g = (uint8_t)((val >> 16) & 0xFF),
        .b = (uint8_t)((val >> 0) & 0xFF)
    };
    break;
  }
  return result;
}

void WS281xProcessor::registerDataReceivedCallback(std::function<void()> cb)
{
  dataReceivedCallback = cb;
}

void WS281xProcessor::registerReceiveErrorCallback(std::function<void()> cb)
{
  receiveErrorCallback = cb;
}

void WS281xProcessor::notifyDataReceived()
{
  if (dataReceivedCallback) dataReceivedCallback();
}

void WS281xProcessor::notifyReceiveError()
{
  if (receiveErrorCallback) receiveErrorCallback();
}

constexpr const uint WS281xProcessor::shift(const uint val)
{
  switch (val)
  {
  case 2: return 1;
  case 4: return 2;
  case 8: return 3;
  case 16: return 4;
  case 32: return 5;
  case 64: return 6;
  case 128: return 7;
  }
  return 0;
}

// constPart << shiftPart = numLeds * 24, constPart has max. 5 bits. The shift must not be 0, the pio would shift 32 bits
constexpr std::pair<uint, uint> WS281xProcessor::getBitOffsets(uint numLeds) {
  if (!isSupportedLedCount(numLeds)) return std::make_pair(0u, 1u);
  uint constPart = numLeds * 12;
  uint shiftPart = 1;
  while (constPart > 31)
  {
    constPart >>= 1;
    shiftPart++;
  }
  return std::make_pair(constPart, shiftPart);
}

const void WS281xProcessor::getLEDs(RGBLED* leds)
{
  // all LEDs have to be from the same frame
  const uint32_t irq = save_and_disable_interrupts();
  for (uint i = 0; i < this->ledsToRead; i++)
  {
    leds[i] = this->ledStateToLED(led_state_complete[i]);
  }
  restore_interrupts(irq);
}

const uint WS281xProcessor::getLedsToRead() const
{
  return this->ledsToRead;
}

const int WS281xProcessor::getResetCnt() const
{
  return resetCnt;
}

bool WS281xProcessor::notEnoughData()
{
  return ws281xRepeater_bits_to_write != 0;
}

void WS281xProcessor::setRepeaterLEDColor(RGBLED led)
{
  setRepeaterLEDColor(led.colors.r, led.colors.g, led.colors.b);
}

void WS281xProcessor::setRepeaterLEDHSV(uint8_t hue, uint8_t sat, uint8_t bright)
{
  setRepeaterLEDColor(HsvToRgb(hue, sat, bright));
}

void WS281xProcessor::setRepeaterLEDColor(uint8_t r, uint8_t g, uint8_t b)
{
  uint32_t newVal;
  switch (color_mapping) {
  case RGB:
    newVal = (r << 16) + (g << 8) + b;
    break;
  case GRB:
    newVal = (g << 16) + (r << 8) + b;
    break;
  }
  ws281xRepeater_repeater_led_val = newVal * 256;
}

void WS281xProcessor::resetRxBuffer()
{
  if (!initialized) return;
  const uint32_t irq = save_and_disable_interrupts();
  synchronized = synchronize();
  restore_interrupts(irq);
}

// Stops both DMA channels. They restart each other, so they have to be disabled before they are aborted.
// Otherwise the abort waits endlessly for a channel which has just been started again.
void WS281xProcessor::stopDMA()
{
  const uint32_t mask = (1u << dma_ctrl_chan) | (1u << dma_gather_chan);
  hw_clear_bits(&dma_hw->ch[dma_ctrl_chan].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
  hw_clear_bits(&dma_hw->ch[dma_gather_chan].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
  dma_hw->abort = mask;
  while (dma_hw->abort & mask) tight_loop_contents();
  while (dma_channel_is_busy(dma_ctrl_chan) || dma_channel_is_busy(dma_gather_chan)) tight_loop_contents();
}

// The next received LED is stored as the first one
void WS281xProcessor::restartDMA()
{
  stopDMA();
  while (!pio_sm_is_rx_fifo_empty(pio1, sm_receiver)) pio_sm_get(pio1, sm_receiver);
  dma_channel_set_trans_count(dma_ctrl_chan, 1, false);
  dma_channel_set_config(dma_ctrl_chan, &dma_ctrl_conf, false);
  dma_channel_set_write_addr(dma_gather_chan, led_state_address, false);
  dma_channel_set_trans_count(dma_gather_chan, ledsToRead, false);
  dma_channel_set_config(dma_gather_chan, &dma_gather_conf, true);
}

// True if all LEDs of this module have been read and the state machine waits for the end of the frame
bool WS281xProcessor::isBetweenFrames() const
{
  const uint pc = pio_sm_get_pc(pio1, sm_receiver) - offset_receiver;
  return pc < ws281xReceiver_offset_num_bits_const_1 || pc >= ws281xReceiver_program.length - 2u;
}

// Restarts the DMA transfer. Returns false if a frame was received meanwhile. The interrupt handler can be delayed, e.g. by
// flash accesses, then the restart may happen within the next frame and the data would be assigned to the wrong LEDs.
bool WS281xProcessor::synchronize()
{
  if (isBetweenFrames())
  {
    restartDMA();
    if (isBetweenFrames())
    {
      pio1->irq = 1u << 1;    // a frame which was completed before the restart must not be used
      return true;
    }
  }
  const uint dataInPin = (sm_conf.execctrl & PIO_SM0_EXECCTRL_JMP_PIN_BITS) >> PIO_SM0_EXECCTRL_JMP_PIN_LSB;
  const uint32_t edge = GPIO_IRQ_EDGE_RISE << (4 * (dataInPin % 8));
  iobank0_hw->intr[dataInPin / 8] = edge;
  restartDMA();
  busy_wait_us_32(12);    // longer than the pause which is detected as end of a frame
  if (iobank0_hw->intr[dataInPin / 8] & edge) return false;
  pio1->irq = 1u << 1;
  return true;
}

// Called if all LEDs of a frame have been read. Returns false if the data can't be used
bool WS281xProcessor::takeFrame()
{
  if (!synchronized)
  {
    // The transfer was restarted while a frame was received, so this frame is only used to synchronize. The DMA counter
    // has its start value if the next LED is stored as the first one. It doesn't tell whether no or all LEDs have been
    // stored since the restart, therefore the buffer may still contain old data.
    const bool aligned = isBetweenFrames() && pio_sm_is_rx_fifo_empty(pio1, sm_receiver)
                         && dma_hw->ch[dma_gather_chan].transfer_count == ledsToRead;
    synchronized = aligned || synchronize();
    return false;
  }
  for (uint i = 0; i < ledsToRead; i++) led_state_complete[i] = led_state_address[i];
  return true;
}

void WS281xProcessor::reset()
{
  resetRxBuffer();
}

// Inline Methoden (aus dem Header, jetzt als normale Methoden)
void WS281xProcessor::init_receiverGPIO(uint8_t dataInPin, uint8_t sidesetPin) {
  pio_sm_set_consecutive_pindirs(pio1, sm_receiver, dataInPin, 1, GPIO_IN);
  pinMode(dataInPin, INPUT_PULLDOWN);
  pio_gpio_init(pio1, dataInPin);
  pio_sm_set_consecutive_pindirs(pio1, sm_receiver, sidesetPin, 1, GPIO_OUT);
  pio_gpio_init(pio1, sidesetPin);
}

void WS281xProcessor::initSMConfig(uint8_t dataInPin, uint8_t sidesetPin, uint8_t dataOutPin) {
  sm_conf = ws281xReceiver_program_get_default_config(offset_receiver);

  sm_config_set_in_pins(&sm_conf, dataInPin);
  sm_config_set_jmp_pin(&sm_conf, dataInPin);
  sm_config_set_sideset_pins(&sm_conf, sidesetPin);

  sm_config_set_in_shift(&sm_conf, false, true, 24);
  sm_config_set_out_shift(&sm_conf, false, false, 0);
  sm_config_set_fifo_join(&sm_conf, PIO_FIFO_JOIN_RX);

  sm_config_set_clkdiv(&sm_conf, 1);
}

void WS281xProcessor::initDMA() {
  dma_ctrl_conf = dma_channel_get_default_config(dma_ctrl_chan);
  dma_gather_conf = dma_channel_get_default_config(dma_gather_chan);

  channel_config_set_transfer_data_size(&dma_ctrl_conf, DMA_SIZE_32);
  channel_config_set_read_increment(&dma_ctrl_conf, false);
  channel_config_set_write_increment(&dma_ctrl_conf, false);
  dma_channel_configure(
    dma_ctrl_chan,
    &dma_ctrl_conf,
    &dma_hw->ch[dma_gather_chan].al2_write_addr_trig,
    &led_state_address,
    1,
    false
  );

  channel_config_set_transfer_data_size(&dma_gather_conf, DMA_SIZE_32);
  channel_config_set_read_increment(&dma_gather_conf, false);
  channel_config_set_write_increment(&dma_gather_conf, true);
  channel_config_set_dreq(&dma_gather_conf, pio_get_dreq(pio1, sm_receiver, false));
  channel_config_set_chain_to(&dma_gather_conf, dma_ctrl_chan);
  dma_channel_configure(
    dma_gather_chan,
    &dma_gather_conf,
    led_state_address,
    &pio1->rxf[sm_receiver],
    this->ledsToRead,
    false
  );
}

void WS281xProcessor::runSM(uint8_t dataInPin)
{
  pio_sm_clear_fifos(pio1, sm_receiver);
  pio_sm_init(pio1, sm_receiver, offset_receiver, &sm_conf);

  pio_sm_exec_wait_blocking(pio1, sm_receiver, pio_encode_set(pio_y, 20));
  pio_sm_exec_wait_blocking(pio1, sm_receiver, pio_encode_mov(pio_osr, pio_y));
  pio_sm_exec_wait_blocking(pio1, sm_receiver, pio_encode_out(pio_null, 5));

  pio_sm_set_enabled(pio1, sm_receiver, true);
}

void WS281xProcessor::initGPIO_repeater(uint8_t dataInPin, uint8_t dataOutPin)
{
  pio_sm_set_consecutive_pindirs(pio0, sm_repeater, dataInPin, 1, GPIO_IN);
  pio_gpio_init(pio0, dataInPin);

  pio_sm_set_consecutive_pindirs(pio0, sm_repeater, dataOutPin, 1, GPIO_OUT);
  pio_gpio_init(pio0, dataOutPin);
}

void WS281xProcessor::initSMConfig_repeater(uint8_t dataInPin, uint8_t sidesetPin, uint8_t dataOutPin)
{
  sm_conf_repeater = ws281xRepeater_program_get_default_config(offset_repeater);

  sm_config_set_in_pins(&sm_conf_repeater, dataInPin);
  sm_config_set_jmp_pin(&sm_conf_repeater, dataInPin);
  sm_config_set_out_pins(&sm_conf_repeater, dataOutPin, 1);
  sm_config_set_set_pins(&sm_conf_repeater, dataOutPin, 1);
  sm_config_set_sideset_pins(&sm_conf_repeater, sidesetPin);

  sm_config_set_in_shift(&sm_conf_repeater, false, false, 0);
  sm_config_set_out_shift(&sm_conf_repeater, false, true, 32);
  sm_config_set_fifo_join(&sm_conf_repeater, PIO_FIFO_JOIN_NONE);

  sm_config_set_clkdiv(&sm_conf_repeater, 2);

  irq_set_exclusive_handler(PIO0_IRQ_0, ws281xRepeater_pio_irq0_handler);

  pio_set_irq0_source_enabled(pio0, pis_sm0_tx_fifo_not_full, true);
  pio_set_irq0_source_enabled(pio0, pis_sm0_rx_fifo_not_empty, true);
}

void WS281xProcessor::runRepeaterSM() {
  pio_sm_clear_fifos(pio0, sm_repeater);
  pio_sm_init(pio0, sm_repeater, offset_repeater, &sm_conf_repeater);

  pio_sm_put(pio0, 0, ledsToSkip * 24);

  pio_sm_exec_wait_blocking(pio0, sm_repeater, pio_encode_pull(false, false));
  pio_sm_exec_wait_blocking(pio0, sm_repeater, pio_encode_mov(pio_x, pio_osr));
  pio_sm_exec_wait_blocking(pio0, sm_repeater, pio_encode_mov(pio_isr, pio_x));

  ws281xRepeater_bits_to_write = 0;
  irq_set_enabled(PIO0_IRQ_0, true);

  pio_sm_set_enabled(pio0, sm_repeater, true);
}

void WS281xProcessor::stopRepeaterSM() {
  irq_set_enabled(PIO0_IRQ_0, false);
  pio_sm_set_enabled(pio0, sm_repeater, false);
}