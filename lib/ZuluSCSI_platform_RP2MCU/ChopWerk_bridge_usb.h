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

// ChopWerk bridge mode: USB vendor-class interface (class 0xFF, subclass 0x06,
// protocol 0x50) with one bulk IN and one bulk OUT endpoint, as a TinyUSB
// application class driver. This layer only records what the stack tells it
// (see the context rule in ChopWerk_bridge_usb.cpp) and offers guarded
// arm/stall calls to the BOT state machine in ChopWerk_bridge.cpp.
// Everything here except bridgeUsbInit() is for the main loop only.

#pragma once

#ifdef CHOPWERK_BRIDGE

#include <stdint.h>
#include <stdbool.h>
#include "ChopWerk_bridge.h"

// Endpoint index used by the arm/take calls
enum { BRIDGE_EP_OUT = 0, BRIDGE_EP_IN = 1 };

// Inputs recorded by the USB callbacks and consumed by the state machine.
// Level bits, not events: the state machine clears the ones it has acted on.
enum : uint32_t
{
  // A Bulk-Only Reset class request was received (both endpoints were stalled
  // by the callback, the generation was bumped). Cleared by the state machine
  // when it enters RESET_RECOVERY.
  BRIDGE_IN_BOT_RESET   = 1u << 0,
  // CLEAR_FEATURE(ENDPOINT_HALT) was forwarded for the bulk OUT / IN endpoint
  // (the stack has already cleared its stall by the time this is recorded).
  // Wiped by a Bulk-Only Reset so only clears that follow the reset count.
  BRIDGE_IN_OUT_CLEARED = 1u << 1,
  BRIDGE_IN_IN_CLEARED  = 1u << 2,
};

// Register the interface and endpoints and re-enumerate. Once per boot, from
// bridgeInit(). Drops an open console for about half a second.
void bridgeUsbInit(void);

// True between the host selecting the configuration and a bus reset /
// deconfiguration.
bool bridgeUsbConfigured(void);

// Bumped by every callback that invalidates in-flight transfers: interface
// opened, bus reset / deconfiguration, Bulk-Only Reset.
uint32_t bridgeUsbGeneration(void);

// Counts opens of the interface (each new configuration by a host)
uint32_t bridgeUsbSessionCount(void);

uint32_t bridgeUsbInputs(void);
void bridgeUsbInputsClear(uint32_t mask);

// Abort reason: written by callbacks (and by the main loop for the watchdog),
// taken (read and cleared) by the main loop.
void bridgeUsbAbortRequest(BridgeAbortReason reason);
BridgeAbortReason bridgeUsbAbortTake(void);

// The abort word itself, for the SCSI handshake loops to watch (nonzero means
// stop). Read-only for them; only bridgeUsbAbortTake() clears it.
const volatile uint32_t *bridgeUsbAbortWord(void);

// The main loop calls this after it observes a generation change: forgets
// every armed transfer and every completion record.
void bridgeUsbDropArmed(void);

// True while a transfer is armed on this endpoint, or has completed and the
// completion has not been taken yet.
bool bridgeUsbArmed(int ep);

enum BridgeUsbResult
{
  BRIDGE_USB_OK,     // done
  BRIDGE_USB_RETRY,  // not safe this pass (stack events pending, generation or configuration changed); try again
  BRIDGE_USB_FAIL    // the stack refused the transfer
};

// Arm one transfer (len <= 65535; the caller keeps it <= 65472). The endpoint
// must not be armed. gen is the generation the caller last observed.
BridgeUsbResult bridgeUsbArm(int ep, void *buf, uint16_t len, uint32_t gen);

struct BridgeCompletion
{
  uint16_t bytes;
  bool failed;
};

// Take the completion of the armed transfer. Returns false if there is none,
// or it belongs to an older generation (then it is dropped and the arm is
// forgotten). After a true return the endpoint is no longer armed.
bool bridgeUsbTakeCompletion(int ep, BridgeCompletion *out);

// Stall both bulk endpoints that are not already stalled. A stall cancels an
// armed transfer, so the arm bookkeeping is forgotten for stalled endpoints.
// Returns true if at least one endpoint was stalled by this call.
bool bridgeUsbEnsureStalled(uint32_t gen);

#endif // CHOPWERK_BRIDGE
