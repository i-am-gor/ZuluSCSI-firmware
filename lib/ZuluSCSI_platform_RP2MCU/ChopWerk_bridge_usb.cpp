/**
 * ChopWerk bridge mode - Copyright (c) 2026 I Am Gor
 *
 * This file is part of a GPL fork of ZuluSCSI firmware, licensed under the
 * GNU General Public License version 3 or any later version.
 *
 * https://www.gnu.org/licenses/gpl-3.0.html
 * ----
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
**/

#ifdef CHOPWERK_BRIDGE

#include "ChopWerk_bridge_usb.h"
#include "ZuluSCSI_log.h"
#include <Arduino.h>
#include <USB.h>
#include <device/usbd_pvt.h>
#include <hardware/sync.h>
#include <hardware/structs/usb.h>
#include <hardware/regs/usb.h>
#include <pico/mutex.h>

// ---------------------------------------------------------------------------
// Context rule (design F10)
//
// TinyUSB class-driver callbacks run inside tud_task(). tud_task() is called
// from a 1 ms alarm (through a user IRQ, only if USB.mutex is free), from
// Serial calls in the main loop, and from the watchdog alarm's log push. So a
// callback may run in IRQ context, and may run while the main loop is between
// two statements.
//
//  - Callbacks only write the small records below. Every shared field is a
//    single volatile 32-bit word (atomic on Cortex-M); nothing needs a
//    multi-field snapshot. A completion is packed into one word
//    (valid, failed, generation, byte count) for exactly that reason; the
//    alternative, a struct guarded by interrupts-off, was rejected because the
//    packed word is simpler to reason about.
//  - Read-modify-write on a shared word (take-and-clear, arm tag set-and-clear)
//    is done by the main loop with interrupts off, so a callback in IRQ
//    context cannot interleave.
//  - Callbacks make no endpoint calls. The firmware never stalls a bulk
//    endpoint and never cancels a transfer: a transfer armed before a LINK
//    RESYNC stays armed until the host completes it, and its completion is
//    dropped by generation. The only stack call from a callback is the reply
//    to a control request (tud_control_xfer), which is the stack's own context.
//  - The main loop takes USB.mutex around every call into the stack, runs
//    tud_task() itself to drain queued events, then (with interrupts off)
//    re-checks "configured", the generation, and that no event is queued
//    before it touches an endpoint. See stackEnter().
// ---------------------------------------------------------------------------

// Packed words. ARM tag: bit 31 valid, bits 13..0 link generation. Completion
// record: bit 31 valid, bit 30 failed, bits 29..16 link generation, bits 15..0
// bytes. 14 bits of generation: a stale record could only be mistaken for a
// current one after exactly 16384 invalidating events without the main loop
// looking.
#define TAG_VALID   0x80000000u
#define REC_VALID   0x80000000u
#define REC_FAILED  0x40000000u
#define GEN_MASK    0x3FFFu

// Hardware generation: the stack tore the endpoints down (bus reset,
// deconfiguration, interface opened); armed transfers no longer exist.
// Link generation: also bumped by LINK RESYNC; transfers armed under an older
// link generation still exist and will complete, and their completions are dropped.
static volatile uint32_t g_hwGen = 0;
static volatile uint32_t g_linkGen = 0;
static volatile bool g_configured = false;
static volatile uint32_t g_sessions = 0;
// Nonzero when the host sent clear-halt or set-halt on a bulk endpoint in this
// session (the data toggle may be out of step). Cleared when a session opens.
static volatile uint32_t g_seqSuspect = 0;
// Bulk OUT data-sequence errors seen by the poll; written by the main loop only.
static volatile uint32_t g_seqErrors = 0;
static volatile uint32_t g_abort = BRIDGE_ABORT_NONE;
static volatile uint32_t g_armTag[2] = {0, 0};
static volatile uint32_t g_rec[2] = {0, 0};

// Written once at registration (before connect) and in open(); read by callbacks.
static uint8_t g_epOut = 0;
static uint8_t g_epIn = 0;
static volatile uint8_t g_itfNum = 0;
static bool g_usbInitialised = false;

// Design 4.2: 9-byte interface descriptor + two 7-byte endpoint descriptors
#define BRIDGE_DESC_LEN (9 + 7 + 7)
#define BRIDGE_PACKET_SIZE 64

// Class definitions from the USB Bulk-Only Transport specification
#define BOT_REQ_GET_MAX_LUN 0xFE
#define BRIDGE_MAX_LUN      7

// ChopWerk class request: LINK RESYNC (device to host, 8 bytes reply). Only
// changes software state; nothing is stalled or cancelled.
#define BRIDGE_REQ_LINK_RESYNC     0xFD
// Contract revision: 3 = SCSI CHECK CONDITION passed to the host as CSW failed;
// bridge sense carries the CWBR mark. Same value as BRIDGE_CONTRACT_REVISION_REPLY
// in ChopWerk_bridge.cpp (GET BUS STATUS byte 2).
#define BRIDGE_CONTRACT_REVISION   3

static int epIndex(uint8_t ep_addr)
{
  if (ep_addr == g_epOut) return BRIDGE_EP_OUT;
  if (ep_addr == g_epIn) return BRIDGE_EP_IN;
  return -1;
}

// ---------------------------------------------------------------------------
// Callbacks (inside tud_task; no logging, no blocking)
// ---------------------------------------------------------------------------

static void bridgeDrvInit(void)
{
}

static void bridgeDrvReset(uint8_t rhport)
{
  (void) rhport;
  // Called for every bus reset / deconfiguration, whether or not we were open.
  if (g_configured)
  {
    g_configured = false;
    g_hwGen = g_hwGen + 1;
    g_linkGen = g_linkGen + 1;
    g_abort = BRIDGE_ABORT_USB_UNCONFIGURED;
  }
}

static uint16_t bridgeDrvOpen(uint8_t rhport, tusb_desc_interface_t const *itf, uint16_t max_len)
{
  // Claim only our own class triple; everything else (CDC, ...) is left to the
  // built-in drivers.
  TU_VERIFY(TUSB_CLASS_VENDOR_SPECIFIC == itf->bInterfaceClass &&
            0x06 == itf->bInterfaceSubClass &&
            0x50 == itf->bInterfaceProtocol, 0);
  TU_VERIFY(itf->bNumEndpoints == 2, 0);

  uint16_t const drv_len = sizeof(tusb_desc_interface_t) + 2 * sizeof(tusb_desc_endpoint_t);
  TU_VERIFY(max_len >= drv_len, 0);

  uint8_t ep_out = 0, ep_in = 0;
  TU_ASSERT(usbd_open_edpt_pair(rhport, tu_desc_next(itf), 2, TUSB_XFER_BULK, &ep_out, &ep_in), 0);
  TU_VERIFY(ep_out == g_epOut && ep_in == g_epIn, 0);

  // Opening does not arm a transfer; the state machine does that.
  g_itfNum = itf->bInterfaceNumber;
  g_hwGen = g_hwGen + 1;
  g_linkGen = g_linkGen + 1;
  g_seqSuspect = 0; // a new session re-initialises the endpoints
  g_sessions = g_sessions + 1;
  g_configured = true;
  return drv_len;
}

static bool bridgeDrvControl(uint8_t rhport, uint8_t stage, tusb_control_request_t const *req)
{
  // Only the SETUP stage is acted on: once per request. The stack calls us
  // again for the data/ACK stages of requests whose complete-callback it set;
  // for a forwarded CLEAR_FEATURE it clears that callback straight after the
  // single SETUP-stage call (usbd.c, endpoint-request branch), and it has
  // already changed the endpoint before calling us.
  if (stage != CONTROL_STAGE_SETUP) return true;

  if (req->bmRequestType_bit.type == TUSB_REQ_TYPE_CLASS &&
      req->bmRequestType_bit.recipient == TUSB_REQ_RCPT_INTERFACE)
  {
    if ((req->wIndex & 0xFF) != g_itfNum) return false;

    if (req->bRequest == BOT_REQ_GET_MAX_LUN &&
        req->bmRequestType_bit.direction == TUSB_DIR_IN &&
        req->wValue == 0 && req->wLength >= 1)
    {
      static uint8_t max_lun = BRIDGE_MAX_LUN;
      return tud_control_xfer(rhport, req, &max_lun, 1);
    }

    if (req->bRequest == BRIDGE_REQ_LINK_RESYNC &&
        req->bmRequestType_bit.direction == TUSB_DIR_IN &&
        req->wValue == 0 && req->wLength >= 8)
    {
      // Reply describes the state at arrival, before this request changes it.
      static uint8_t reply[8];
      uint8_t const botState = (uint8_t) g_bridgeBotState;
      uint8_t flags = 0;
      if (g_armTag[BRIDGE_EP_OUT] & TAG_VALID) flags |= 1u << 0;
      if (g_armTag[BRIDGE_EP_IN] & TAG_VALID) flags |= 1u << 1;
      if (botState == BRIDGE_BOT_EXECUTE || botState == BRIDGE_BOT_ABORTING) flags |= 1u << 2;
      if (g_seqSuspect) flags |= 1u << 3;
      if (usb_dpram->ep_buf_ctrl[g_epOut & 0x0F].out & USB_BUF_CTRL_DATA1_PID) flags |= 1u << 4;
      if (usb_dpram->ep_buf_ctrl[g_epIn & 0x0F].in & USB_BUF_CTRL_DATA1_PID) flags |= 1u << 5;
      uint32_t const seqErrors = g_seqErrors;
      reply[0] = BRIDGE_CONTRACT_REVISION;
      reply[1] = botState;
      reply[2] = flags;
      reply[3] = 0;
      reply[4] = seqErrors;
      reply[5] = seqErrors >> 8;
      reply[6] = seqErrors >> 16;
      reply[7] = seqErrors >> 24;

      g_linkGen = g_linkGen + 1;
      g_abort = BRIDGE_ABORT_HOST_RESET;
      return tud_control_xfer(rhport, req, reply, 8);
    }

    return false;
  }

  if (req->bmRequestType_bit.type == TUSB_REQ_TYPE_STANDARD &&
      req->bmRequestType_bit.recipient == TUSB_REQ_RCPT_ENDPOINT &&
      (req->bRequest == TUSB_REQ_CLEAR_FEATURE || req->bRequest == TUSB_REQ_SET_FEATURE) &&
      req->wValue == TUSB_REQ_FEATURE_EDPT_HALT)
  {
    // The stack has already changed the endpoint (clear resets the data
    // toggle) before this callback runs, so all the bridge can do is record
    // it; the host must start a new USB session.
    if (epIndex(req->wIndex & 0xFF) >= 0) g_seqSuspect = 1;
    // The stack always ACKs a standard endpoint request, whatever we return.
    return true;
  }

  return false;
}

static bool bridgeDrvXfer(uint8_t rhport, uint8_t ep_addr, xfer_result_t result, uint32_t xferred_bytes)
{
  (void) rhport;
  int const ep = epIndex(ep_addr);
  if (ep < 0) return true;

  // Not armed as far as the main loop knows (forgotten after a hardware
  // generation change): nothing to record. A transfer armed under an older
  // link generation is still recorded here; the generation in the tag makes
  // the main loop drop it.
  uint32_t const tag = g_armTag[ep];
  if (!(tag & TAG_VALID)) return true;

  uint32_t rec = REC_VALID | ((tag & GEN_MASK) << 16);
  if (result != XFER_RESULT_SUCCESS) rec |= REC_FAILED;
  rec |= (xferred_bytes > 0xFFFF) ? 0xFFFF : xferred_bytes;
  g_rec[ep] = rec;
  return true;
}

static usbd_class_driver_t const g_bridgeDriver = {
  .name            = "ChopWerkBridge",
  .init            = bridgeDrvInit,
  .deinit          = nullptr,
  .reset           = bridgeDrvReset,
  .open            = bridgeDrvOpen,
  .control_xfer_cb = bridgeDrvControl,
  .xfer_cb         = bridgeDrvXfer,
  .sof             = nullptr,
};

// A declaration of usbd_app_driver_get_cb in <device/usbd_pvt.h> carries
// attribute((weak)), and a later definition inherits it. Define under another
// name and give it the real symbol through an asm label so that the linked
// definition is strong.
extern "C" usbd_class_driver_t const *chopwerk_bridge_app_driver_get_cb(uint8_t *driver_count)
    __asm__("usbd_app_driver_get_cb");

extern "C" usbd_class_driver_t const *chopwerk_bridge_app_driver_get_cb(uint8_t *driver_count)
{
  *driver_count = 1;
  return &g_bridgeDriver;
}

// Design F23: the controller driver forces VBUS detect, so pulling the cable
// from a sampler-powered board shows up as suspend, not as a reset. The weak
// default in usbd.c is the only other definition in the build (checked in
// libpico.a and the core sources).
extern "C" void tud_suspend_cb(bool remote_wakeup_en)
{
  (void) remote_wakeup_en;
  if (g_usbInitialised) g_abort = BRIDGE_ABORT_USB_SUSPEND;
}

// ---------------------------------------------------------------------------
// Registration
// ---------------------------------------------------------------------------

static void bridgeInterfaceCb(int itf, uint8_t *dst, int len, void *param)
{
  (void) param;
  if (len != BRIDGE_DESC_LEN) return;

  uint8_t const desc[BRIDGE_DESC_LEN] = {
    // Interface: length, type, number, alt, endpoints, class, subclass, protocol, string
    9, TUSB_DESC_INTERFACE, (uint8_t)itf, 0, 2, TUSB_CLASS_VENDOR_SPECIFIC, 0x06, 0x50, 0,
    // Bulk OUT: length, type, address, attributes, max packet (LE), interval
    7, TUSB_DESC_ENDPOINT, g_epOut, TUSB_XFER_BULK, BRIDGE_PACKET_SIZE, 0, 0,
    // Bulk IN
    7, TUSB_DESC_ENDPOINT, g_epIn, TUSB_XFER_BULK, BRIDGE_PACKET_SIZE, 0, 0,
  };
  memcpy(dst, desc, sizeof(desc));
}

void bridgeUsbInit(void)
{
  if (g_usbInitialised) return;

  USB.disconnect();

  // Endpoints and interface are registered once and never unregistered: the
  // core's endpoint release functions free the wrong slot (design F11).
  g_epIn = USB.registerEndpointIn();
  g_epOut = USB.registerEndpointOut();
  if (g_epIn == 0 || g_epOut == 0)
  {
    logmsg("ChopWerk bridge: no free USB endpoints, bridge interface not registered");
    USB.connect();
    return;
  }

  // Same call shape as the CDC interface in SerialUSB::begin(): number of
  // interface numbers used, descriptor callback, its parameter, descriptor
  // length, ordering (CDC is 1; 2 puts us after it), pidMask 0 so the stock
  // PID is kept.
  USB.registerInterface(1, bridgeInterfaceCb, nullptr, BRIDGE_DESC_LEN, 2, 0);

  g_usbInitialised = true;
  USB.connect();
  logmsg("ChopWerk bridge: USB vendor interface registered (class ff/06/50), endpoints OUT ",
         (uint8_t)g_epOut, " IN ", (uint8_t)g_epIn);
}

// ---------------------------------------------------------------------------
// Main-loop API
// ---------------------------------------------------------------------------

bool bridgeUsbConfigured(void) { return g_configured; }
uint32_t bridgeUsbHwGeneration(void) { return g_hwGen; }
uint32_t bridgeUsbLinkGeneration(void) { return g_linkGen; }
uint32_t bridgeUsbSessionCount(void) { return g_sessions; }
bool bridgeUsbSequenceSuspect(void) { return g_seqSuspect != 0; }
uint32_t bridgeUsbSeqErrorCount(void) { return g_seqErrors; }

void bridgeUsbSeqErrorPoll(void)
{
  // Plain register reads and clears, no USB.mutex: write-1-to-clear fields only.
  bool seen = false;
#if PICO_RP2350
  uint32_t const rx = usb_hw->ep_rx_error;
  if (rx)
  {
    usb_hw->ep_rx_error = rx; // write back to clear
    // SEQ bit of endpoint n is bit 2n+1
    if (rx & (1u << (2 * (g_epOut & 0x0F) + 1))) seen = true;
  }
  if (usb_hw->sie_status & USB_SIE_STATUS_DATA_SEQ_ERROR_BITS)
    usb_hw->sie_status = USB_SIE_STATUS_DATA_SEQ_ERROR_BITS;
#else
  // This chip has no per-endpoint error register: the bit covers every endpoint.
  if (usb_hw->sie_status & USB_SIE_STATUS_DATA_SEQ_ERROR_BITS)
  {
    usb_hw->sie_status = USB_SIE_STATUS_DATA_SEQ_ERROR_BITS;
    seen = true;
  }
#endif
  if (!seen) return;

  uint32_t const count = g_seqErrors + 1;
  g_seqErrors = count;

  static uint32_t lastLog = 0;
  static bool logged = false;
  uint32_t const now = millis();
  if (!logged || (uint32_t)(now - lastLog) >= 1000)
  {
    logged = true;
    lastLog = now;
    logmsg("ChopWerk bridge USB: sequence error on bulk OUT, total ", (int)count);
  }
}

void bridgeUsbAbortRequest(BridgeAbortReason reason)
{
  g_abort = reason;
}

BridgeAbortReason bridgeUsbAbortTake(void)
{
  uint32_t irq = save_and_disable_interrupts();
  uint32_t r = g_abort;
  g_abort = BRIDGE_ABORT_NONE;
  restore_interrupts(irq);
  return (BridgeAbortReason) r;
}

const volatile uint32_t *bridgeUsbAbortWord(void)
{
  return &g_abort;
}

void bridgeUsbDropArmed(void)
{
  uint32_t irq = save_and_disable_interrupts();
  g_armTag[0] = g_armTag[1] = 0;
  g_rec[0] = g_rec[1] = 0;
  restore_interrupts(irq);
}

bool bridgeUsbArmed(int ep)
{
  return (g_armTag[ep] & TAG_VALID) != 0;
}

// Enter the stack for an endpoint operation. On true the caller holds
// USB.mutex with interrupts off and may call usbd_edpt_* on our endpoints
// (at most a handful of microseconds of work); it must call stackLeave().
// On false nothing is held and nothing may be touched this pass.
//
// Why this is enough: the dcd clears its endpoint tables in the USB IRQ at bus
// reset (reset_non_control_endpoints, dcd_rp2040.c) *before* it queues the
// event that makes our reset callback run. Between those two moments the
// "configured" flag is still true but the endpoints no longer exist. Draining
// with tud_task() first processes every event already queued; the check with
// interrupts off then guarantees no IRQ can add one between the check and the
// call, so an empty queue means the tables and our flags agree.
static bool stackEnter(uint32_t *irq)
{
  mutex_enter_blocking(&USB.mutex);
  tud_task();
  *irq = save_and_disable_interrupts();
  if (!g_configured || tud_task_event_ready())
  {
    restore_interrupts(*irq);
    mutex_exit(&USB.mutex);
    return false;
  }
  return true;
}

static void stackLeave(uint32_t irq)
{
  restore_interrupts(irq);
  mutex_exit(&USB.mutex);
}

BridgeUsbResult bridgeUsbArm(int ep, void *buf, uint16_t len, uint32_t gen)
{
  uint32_t irq;
  if (!stackEnter(&irq)) return BRIDGE_USB_RETRY;

  if (g_linkGen != gen || (g_armTag[ep] & TAG_VALID))
  {
    // Link generation moved on (the caller will notice), or the caller
    // tried to arm an armed endpoint. Never arm: design F19.
    stackLeave(irq);
    return BRIDGE_USB_RETRY;
  }

  uint8_t const ep_addr = (ep == BRIDGE_EP_OUT) ? g_epOut : g_epIn;

  // Tag first: the completion callback may run the instant the transfer is
  // armed (interrupts come back on in stackLeave, but the tag must be
  // consistent for any later tud_task()).
  g_armTag[ep] = TAG_VALID | (gen & GEN_MASK);
  g_rec[ep] = 0;
  bool ok = usbd_edpt_xfer(0, ep_addr, (uint8_t *) buf, len);
  if (!ok) g_armTag[ep] = 0;

  stackLeave(irq);
  return ok ? BRIDGE_USB_OK : BRIDGE_USB_FAIL;
}

bool bridgeUsbTakeCompletion(int ep, BridgeCompletion *out)
{
  uint32_t irq = save_and_disable_interrupts();
  uint32_t rec = g_rec[ep];
  bool ok = false;
  if (rec & REC_VALID)
  {
    g_rec[ep] = 0;
    g_armTag[ep] = 0;
    if (((rec >> 16) & GEN_MASK) == (g_linkGen & GEN_MASK))
    {
      out->bytes = rec & 0xFFFF;
      out->failed = (rec & REC_FAILED) != 0;
      ok = true;
    }
  }
  restore_interrupts(irq);
  return ok;
}

#endif // CHOPWERK_BRIDGE
