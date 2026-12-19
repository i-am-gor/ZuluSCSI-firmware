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

// ChopWerk bridge mode: initiator role that never drives SCSI RST, selected
// by the INITIATOR DIP switch. USB vendor interface, Bulk-Only Transport
// state machine and the SCSI command runner.

#pragma once

#ifdef CHOPWERK_BRIDGE

#include <stdint.h>

// Why a running command must be abandoned (design 4.6). Written from the USB
// callbacks (and, for the watchdog, by the main loop); consumed by the main loop.
enum BridgeAbortReason : uint8_t
{
  BRIDGE_ABORT_NONE = 0,
  BRIDGE_ABORT_HOST_RESET,       // Bulk-Only Reset
  BRIDGE_ABORT_USB_UNCONFIGURED, // bus reset or deconfiguration
  BRIDGE_ABORT_USB_SUSPEND,      // cable pulled or host suspended
  BRIDGE_ABORT_DEADLINE,
  BRIDGE_ABORT_WATCHDOG,         // platform watchdog set g_scsiHostPhyReset
  BRIDGE_ABORT_OVERRUN,
  BRIDGE_ABORT_PROTOCOL          // unexpected phase or message from the target
};

// The one Bulk-Only Transport state field (design 4.3). Written only by the
// transition function in ChopWerk_bridge.cpp, from the main loop. The USB
// callbacks may read it (a single byte).
enum BridgeBotState : uint8_t
{
  BRIDGE_BOT_UNCONFIGURED,
  BRIDGE_BOT_IDLE,
  BRIDGE_BOT_DATA_OUT,
  BRIDGE_BOT_EXECUTE,
  BRIDGE_BOT_ABORTING,
  BRIDGE_BOT_DATA_IN,
  BRIDGE_BOT_STATUS,
  BRIDGE_BOT_HALTED,
  BRIDGE_BOT_RESET_RECOVERY
};
extern volatile BridgeBotState g_bridgeBotState;

// Bridge's own SCSI ID (decision D3). A command addressed to it never goes anywhere.
#define BRIDGE_SCSI_ID 6

// Initialize the initiator PHY without a bus reset and start RST observation
void bridgeInit(void);

// Called from the main loop in place of scsiInitiatorMainLoop()
void bridgeMainLoop(void);

#endif // CHOPWERK_BRIDGE
