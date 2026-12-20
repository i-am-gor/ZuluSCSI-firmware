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
// arm calls to the BOT state machine in ChopWerk_bridge.cpp.
// Everything here except bridgeUsbInit() is for the main loop only.

#pragma once

#ifdef CHOPWERK_BRIDGE

#include <stdint.h>
#include <stdbool.h>
#include "ChopWerk_bridge.h"

// Endpoint index used by the arm/take calls
enum { BRIDGE_EP_OUT = 0, BRIDGE_EP_IN = 1 };

// Register the interface and endpoints and re-enumerate. Once per boot, from
// bridgeInit(). Drops an open console for about half a second.
void bridgeUsbInit(void);

// True between the host selecting the configuration and a bus reset /
// deconfiguration.
bool bridgeUsbConfigured(void);

// Hardware generation: the stack tore the endpoints down (bus reset,
// deconfiguration, interface opened); armed transfers no longer exist.
uint32_t bridgeUsbHwGeneration(void);

// Link generation: also bumped by LINK RESYNC; transfers armed under an older
// link generation still exist and will complete, and their completions are dropped.
uint32_t bridgeUsbLinkGeneration(void);

// Counts opens of the interface (each new configuration by a host)
uint32_t bridgeUsbSessionCount(void);

// True once the host has sent clear-halt or set-halt on a bulk endpoint in this
// USB session (the stack changed the endpoint; packet sequence is suspect).
bool bridgeUsbSequenceSuspect(void);

// Bulk OUT data-sequence errors seen so far. The poll watches the controller's
// error bits (main loop only) and logs at most once per second.
void bridgeUsbSeqErrorPoll(void);
uint32_t bridgeUsbSeqErrorCount(void);

// Abort reason: written by callbacks (and by the main loop for the watchdog),
// taken (read and cleared) by the main loop.
void bridgeUsbAbortRequest(BridgeAbortReason reason);
BridgeAbortReason bridgeUsbAbortTake(void);

// The abort word itself, for the SCSI handshake loops to watch (nonzero means
// stop). Read-only for them; only bridgeUsbAbortTake() clears it.
const volatile uint32_t *bridgeUsbAbortWord(void);

// The main loop calls this after it observes a hardware generation change:
// forgets every armed transfer and every completion record.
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
// must not be armed. gen is the caller's copy of the link generation.
BridgeUsbResult bridgeUsbArm(int ep, void *buf, uint16_t len, uint32_t gen);

struct BridgeCompletion
{
  uint16_t bytes;
  bool failed;
};

// Take the completion of the armed transfer. Returns false if there is none,
// or it belongs to an older link generation (then it is dropped and the arm is
// forgotten). After a true return the endpoint is no longer armed.
bool bridgeUsbTakeCompletion(int ep, BridgeCompletion *out);

#endif // CHOPWERK_BRIDGE
