/** 
 * ZuluSCSI™ - Copyright (c) 2022-2026 Rabbit Hole Computing™
 * 
 * ZuluSCSI™ firmware is licensed under the GPL version 3 or any later version. 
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
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details. 
 * 
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
**/

// Host side SCSI physical interface.
// Used in initiator to interface to an SCSI drive.

#pragma once

#include <stdint.h>
#include <stdbool.h>

// Request to stop activity and reset the bus
extern volatile int g_scsiHostPhyReset;

// Release bus and pulse RST signal, initialize PHY to host mode.
void scsiHostPhyReset(void);

#ifdef CHOPWERK_BRIDGE
// Initialize PHY to host mode without pulsing RST, for ChopWerk bridge mode.
void scsiHostPhyInitNoReset(void);

// Count falling edges on the SCSI RST input (bus reset asserted by anyone).
void scsiHostPhyRstObserveInit(void);
uint32_t scsiHostPhyRstSeenCount(void);

#ifdef __cplusplus
// ---- ChopWerk bridge: polite select and byte-wise handshake primitives ----
// None of these use the PIO accelerated path or g_scsiHostPhyReset, and none
// ever drive RST. Pin facts (design F6): the BSY / SEL inputs share pins with
// MSG / CD. They read BSY / SEL only while the board is NOT driving BSY, and
// MSG / CD only while it IS. So during a connection the board drives BSY, and
// "is the target still there" needs a short release of BSY to look.

enum BridgeSelectResult
{
    BRIDGE_SELECT_SELECTED,       // target answered; board drives BSY, ATN asserted
    BRIDGE_SELECT_BUS_BUSY,       // BSY or SEL seen asserted; nothing was driven
    BRIDGE_SELECT_YIELDED,        // other activity seen after our BSY; released again
    BRIDGE_SELECT_TIMEOUT,        // nobody answered; all outputs released
    BRIDGE_SELECT_SELECTED_LATE   // answered during the abort procedure; connected, caller must unwind
};

enum BridgeXferResult
{
    BRIDGE_XFER_DONE,
    BRIDGE_XFER_PHASE_CHANGED,    // REQ seen in another phase; no ACK was given
    BRIDGE_XFER_DEADLINE,
    BRIDGE_XFER_ABORTED,          // *abortWord became nonzero
    BRIDGE_XFER_BUS_FREE          // RST seen on the bus since select; everything released, drive nothing more
};

// Polite select of target_id with ATN asserted. No logging with interrupts off.
BridgeSelectResult scsiHostPhySelectPolite(uint8_t target_id, uint8_t initiator_id);

// Longest time interrupts were off in scsiHostPhySelectPolite(), microseconds
uint32_t scsiHostPhyBridgeIrqOffMaxUs(void);

// Wait for REQ, then report the phase (SCSI_PHASE values, 0..7).
BridgeXferResult scsiHostPhyBridgeWaitPhase(int *phase, uint64_t deadlineUs, const volatile uint32_t *abortWord);

// Read up to max bytes in the expected phase (target to initiator). *count is
// the exact number of bytes acknowledged. Parity errors are counted, the byte
// is still delivered. atnBeforeLastAck asserts ATN after ACK is asserted and
// before it is released on the last byte. ACK is released on every return.
BridgeXferResult scsiHostPhyBridgeRead(uint8_t *buf, uint32_t max, uint32_t *count, int expectedPhase,
                                       uint64_t deadlineUs, const volatile uint32_t *abortWord,
                                       uint32_t *parityErrors, bool atnBeforeLastAck);

// Write n bytes in the expected phase (initiator to target). releaseAtnBeforeLastAck
// releases ATN before ACK is asserted on the last byte. ACK and the data lines
// are released on every return.
BridgeXferResult scsiHostPhyBridgeWrite(const uint8_t *buf, uint32_t n, uint32_t *count, int expectedPhase,
                                        uint64_t deadlineUs, const volatile uint32_t *abortWord,
                                        bool releaseAtnBeforeLastAck);

// Only valid while the board is NOT driving BSY: is anyone asserting BSY?
bool scsiHostPhyBridgeBsyAsserted(void);

// Has RST been seen on the bus since the start of the last select? If so the
// connection is over and nothing may be driven for it again.
bool scsiHostPhyBridgeRstSinceSelect(void);

// Drive BSY (needed to read the phase lines)
void scsiHostPhyBridgeDriveBsy(void);

// Release every output this board drives: data, parity, ATN, ACK, SEL, BSY (REQ, RST lines are only set inactive)
void scsiHostPhyBridgeRelease(void);
#endif // __cplusplus
#endif // CHOPWERK_BRIDGE

// Number of bus resets done by scsiHostPhyReset().
// A bus reset returns all targets to 8-bit asynchronous transfers.
uint32_t scsiHostPhyResetCount(void);

// Select a device, id 0-7.
// target_id - target device id 0-7
// initiator_id - host device id 0-7
// Returns true if the target answers to selection request.
bool scsiHostPhySelect(int target_id, uint8_t initiator_id);

// Set SCSI ATN signal to request MESSAGE_OUT phase
void scsiHostPhySetATN(bool atn);

// Set wide (16-bit) bus mode
// busWidth - 0 for 8-bit, 1 for 16-bit
void scsiHostSetBusWidth(int busWidth);

// Largest REQ/ACK offset supported for synchronous transfers
int scsiHostPhyMaxSyncOffset();

// Store the synchronous transfer agreement negotiated with a target.
// It is used for the data phases of all following commands to that target,
// until changed or until the next bus reset. If the target is selected, it
// also applies to the rest of the connection: set it before the last byte of
// the message exchange is transferred.
// syncPeriod - transfer period factor (period / 4 ns) from the SDTR message
// syncOffset - REQ/ACK offset, 0 for asynchronous transfers
void scsiHostPhySetSyncAgreement(int target_id, int syncPeriod, int syncOffset);

// Read the current communication phase as signaled by the target
// Matches SCSI_PHASE enumeration from scsi.h.
int scsiHostPhyGetPhase();

// Returns true if the device has asserted REQ signal, i.e. data waiting
bool scsiHostRequestWaiting();

// Blocking data transfer
// These return the actual number of bytes transferred.
uint32_t scsiHostWrite(const uint8_t *data, uint32_t count);
uint32_t scsiHostRead(uint8_t *data, uint32_t count);

// Read the last byte of a message from the target in MESSAGE IN phase, and
// assert ATN before releasing ACK on it, to answer the message in MESSAGE OUT
// phase. ATN must not be asserted before the byte has been transferred, or the
// target may change to MESSAGE OUT phase without sending it.
// Returns the number of bytes received, 0 or 1.
uint32_t scsiHostReadMessageByteWithATN(uint8_t *data);

// Release bus signals and expect the target to do the same.
// Cycles ACK in case target still holds BSY and REQ.
void scsiHostWaitBusFree();

// Release all bus signals
void scsiHostPhyRelease();
