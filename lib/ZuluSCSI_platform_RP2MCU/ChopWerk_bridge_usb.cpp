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
//  - The only stack calls made from callbacks are the two the BOT
//    specification requires to happen before the next control request is
//    processed: stalling both bulk endpoints on Bulk-Only Reset, and
//    re-stalling an endpoint on a forwarded clear-halt while HALTED. They run
//    inside tud_task() itself, which is the stack's own context.
//  - The main loop takes USB.mutex around every call into the stack, runs
//    tud_task() itself to drain queued events, then (with interrupts off)
//    re-checks "configured", the generation, and that no event is queued
//    before it touches an endpoint. See stackEnter().
// ---------------------------------------------------------------------------

// Packed words. ARM tag: bit 31 valid, bits 13..0 generation. Completion
// record: bit 31 valid, bit 30 failed, bits 29..16 generation, bits 15..0 bytes.
// 14 bits of generation: a stale record could only be mistaken for a current
// one after exactly 16384 invalidating events without the main loop looking.
#define TAG_VALID   0x80000000u
#define REC_VALID   0x80000000u
#define REC_FAILED  0x40000000u
#define GEN_MASK    0x3FFFu

static volatile uint32_t g_gen = 0;
static volatile bool g_configured = false;
static volatile uint32_t g_sessions = 0;
static volatile uint32_t g_inputs = 0;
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
#define BOT_REQ_RESET       0xFF
#define BRIDGE_MAX_LUN      7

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
    g_gen = g_gen + 1;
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
  g_gen = g_gen + 1;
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
  // already called usbd_edpt_clear_stall() before calling us.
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

    if (req->bRequest == BOT_REQ_RESET &&
        req->bmRequestType_bit.direction == TUSB_DIR_OUT &&
        req->wValue == 0 && req->wLength == 0)
    {
      // This must happen now, before the host's clear-halt requests are
      // processed: the stall cancels any armed transfer (design F19), and the
      // clear-halts that follow then find a quiet endpoint.
      usbd_edpt_stall(rhport, g_epOut);
      usbd_edpt_stall(rhport, g_epIn);
      g_gen = g_gen + 1;
      g_inputs = BRIDGE_IN_BOT_RESET; // assignment: wipes older clear records
      g_abort = BRIDGE_ABORT_HOST_RESET;
      return tud_control_status(rhport, req);
    }

    return false;
  }

  if (req->bmRequestType_bit.type == TUSB_REQ_TYPE_STANDARD &&
      req->bmRequestType_bit.recipient == TUSB_REQ_RCPT_ENDPOINT &&
      req->bRequest == TUSB_REQ_CLEAR_FEATURE &&
      req->wValue == TUSB_REQ_FEATURE_EDPT_HALT)
  {
    uint8_t const ep_addr = req->wIndex & 0xFF;
    int const ep = epIndex(ep_addr);
    if (ep < 0) return true;

    g_inputs = g_inputs | (ep == BRIDGE_EP_OUT ? BRIDGE_IN_OUT_CLEARED : BRIDGE_IN_IN_CLEARED);

    // BOT: while HALTED, a clear-halt not preceded by a Bulk-Only Reset must
    // leave the endpoint stalled.
    if (g_bridgeBotState == BRIDGE_BOT_HALTED && !(g_inputs & BRIDGE_IN_BOT_RESET))
    {
      usbd_edpt_stall(rhport, ep_addr);
    }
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

  // Not armed as far as the main loop knows (cancelled by a stall, or a
  // completion that outlived its generation): nothing to record.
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
uint32_t bridgeUsbGeneration(void) { return g_gen; }
uint32_t bridgeUsbSessionCount(void) { return g_sessions; }
uint32_t bridgeUsbInputs(void) { return g_inputs; }

void bridgeUsbInputsClear(uint32_t mask)
{
  uint32_t irq = save_and_disable_interrupts();
  g_inputs = g_inputs & ~mask;
  restore_interrupts(irq);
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

  if (g_gen != gen || (g_armTag[ep] & TAG_VALID))
  {
    // Generation moved on (the caller will notice and drop), or the caller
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
    if (((rec >> 16) & GEN_MASK) == (g_gen & GEN_MASK))
    {
      out->bytes = rec & 0xFFFF;
      out->failed = (rec & REC_FAILED) != 0;
      ok = true;
    }
  }
  restore_interrupts(irq);
  return ok;
}

bool bridgeUsbEnsureStalled(uint32_t gen)
{
  uint32_t irq;
  if (!stackEnter(&irq)) return false;

  // A Bulk-Only Reset (which bumps the generation) may have arrived, and the
  // host may already have cleared both halts, since the caller last looked.
  // Stalling now would undo the host's reset recovery.
  if (g_gen != gen)
  {
    stackLeave(irq);
    return false;
  }

  bool did = false;
  uint8_t const addrs[2] = {g_epOut, g_epIn};
  for (int ep = 0; ep < 2; ep++)
  {
    if (!usbd_edpt_stalled(0, addrs[ep]))
    {
      usbd_edpt_stall(0, addrs[ep]);
      g_armTag[ep] = 0;
      g_rec[ep] = 0;
      did = true;
    }
  }

  stackLeave(irq);
  return did;
}

#endif // CHOPWERK_BRIDGE
