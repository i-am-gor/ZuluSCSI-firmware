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

#include "ChopWerk_bridge.h"
#include "ChopWerk_bridge_usb.h"
#include "ZuluSCSI_config.h"
#include "ZuluSCSI_log.h"
#include <ZuluSCSI_platform.h>
#include <scsiHostPhy.h>
#include <scsi.h>
#include <Arduino.h>
#include <string.h>

// ---------------------------------------------------------------------------
// Constants (design 4.3, 4.7)
// ---------------------------------------------------------------------------

// 1,023 full packets. The USB controller driver takes a 16-bit length and
// copies whatever length arrives into the buffer (design F18); scsiDev.data
// is 65,536 bytes so even a final over-long packet cannot leave it.
#define BRIDGE_MAX_DATA 65472u

#define CBW_LEN 31
#define CSW_LEN 13
#define CBW_SIGNATURE 0x43425355u // "USBC", little endian
#define CSW_STATUS_GOOD 0
#define CSW_STATUS_FAILED 1

// Bridge sense (design 4.3): key ABORTED COMMAND, vendor ASC 0x80, ASCQ below.
// Bytes 8..11 are always "CWBR" (the mark of bridge sense); when the target
// ended the command with a status other than GOOD or CHECK CONDITION, that
// status byte is in the information field (byte 6) with the valid bit set.
#define SENSE_KEY_ABORTED_COMMAND 0x0B
#define SENSE_ASC_BRIDGE 0x80
#define ASCQ_ABORTED_BY_HOST 0x05
#define ASCQ_DEADLINE 0x04
#define ASCQ_TOO_LARGE 0x07
#define ASCQ_NOT_ALLOWED 0x08
#define ASCQ_BUS_BUSY 0x01
#define ASCQ_YIELDED 0x02
#define ASCQ_SEL_TIMEOUT 0x03
#define ASCQ_BUS_FREE 0x09
#define ASCQ_TARGET_STUCK 0x0A
#define ASCQ_PROTOCOL 0x0B // addition to the design's table: unexpected phase or message from the target
#define ASCQ_TARGET_STATUS 0x0C // target ended the command with a status other than GOOD or CHECK CONDITION
// Contract revision, same value as BRIDGE_CONTRACT_REVISION in ChopWerk_bridge_usb.cpp
#define BRIDGE_CONTRACT_REVISION_REPLY 3

// Whole-command deadline including selection (design 4.4 item 6). Fixed: a
// bridge board runs without an SD card, so there is no ini key. Below the Mac's 5 s.
#define BRIDGE_COMMAND_TIMEOUT_MS 4000
// Waits that end a connection (design 4.4, 4.6)
#define BRIDGE_BUS_FREE_WAIT_US 250000
// Unwind bounds (design 4.6 step 2, widened in step 4). A data phase can be as
// long as BRIDGE_MAX_DATA and a target may be able to leave it only by having
// it completed, so the unwind keeps answering while the target keeps asking:
// the target gets BRIDGE_UNWIND_PHASE_US to assert each REQ, and the whole
// answering loop is capped by time and by bytes.
#define BRIDGE_UNWIND_PHASE_US 250000
#define BRIDGE_UNWIND_TOTAL_US 4000000
#define BRIDGE_UNWIND_MAX_BYTES (BRIDGE_MAX_DATA + 4096u)

static_assert(sizeof(scsiDev.data) >= 65536, "bridge data buffer is scsiDev.data");

// ---------------------------------------------------------------------------
// BOT state machine (design 4.3)
//
// One status field, g_bridgeBotState. Every change goes through botGo(), which
// checks kAllowed below and refuses (logs, stays put) otherwise. Transitions
// happen only here, from bridgeMainLoop().
//
// Allowed transitions as implemented:
//
//   from \ to        UNCONF IDLE DATA_OUT EXEC ABORT DATA_IN STATUS HALTED RESYNC
//   UNCONFIGURED       .     .      .      .     .      .      .      .     x
//   IDLE               x     .      x      x     .      .      .      x     x
//   DATA_OUT           x     .      .      x     .      .      x      x     x
//   EXECUTE            .     .      .      .     x      x      x      .     .
//   ABORTING           x     .      .      .     .      .      x      .     x
//   DATA_IN            x     .      .      .     .      .      x      x     x
//   STATUS             x     x      .      .     .      .      .      x     x
//   HALTED             x     .      .      .     .      .      .      .     x
//   RESYNC             x     .      x      x     .      .      .      x     .
//
// From the design table: everything except the HALTED column of DATA_OUT,
// DATA_IN and STATUS. Those three edges are an addition (see report): the
// stack refusing to arm a transfer, or a transfer that completed failed, must
// be able to end in a state the host can recover from (LINK RESYNC).
// EXECUTE reaches UNCONFIGURED / RESYNC only through ABORTING. A new USB
// session starts in RESYNC, not IDLE.
//
// Inputs recorded by callbacks (ChopWerk_bridge_usb.cpp) and consumed here:
//  - "configured" (level): false -> UNCONFIGURED.
//  - link generation: when it moves (LINK RESYNC request, or a new session)
//    the machine goes to RESYNC, through ABORTING if a command is executing.
//    Transfers armed before the request are not cancelled; their completions
//    are dropped by generation.
//  - hardware generation: when it changes the armed transfers and completion
//    records are forgotten (the stack has torn the endpoints down).
//  - abort reason (taken once per pass): only acted on in EXECUTE.
//  - sequence suspect (level): the host sent clear-halt or set-halt on a bulk
//    endpoint; logged only, once per USB session.
// ---------------------------------------------------------------------------

volatile BridgeBotState g_bridgeBotState = BRIDGE_BOT_UNCONFIGURED;

#define B(s) (1u << (s))
static const uint16_t kAllowed[9] = {
  /* UNCONFIGURED   */ B(BRIDGE_BOT_RESYNC),
  /* IDLE           */ B(BRIDGE_BOT_DATA_OUT) | B(BRIDGE_BOT_EXECUTE) | B(BRIDGE_BOT_HALTED) | B(BRIDGE_BOT_UNCONFIGURED) | B(BRIDGE_BOT_RESYNC),
  /* DATA_OUT       */ B(BRIDGE_BOT_EXECUTE) | B(BRIDGE_BOT_STATUS) | B(BRIDGE_BOT_HALTED) | B(BRIDGE_BOT_UNCONFIGURED) | B(BRIDGE_BOT_RESYNC),
  /* EXECUTE        */ B(BRIDGE_BOT_DATA_IN) | B(BRIDGE_BOT_STATUS) | B(BRIDGE_BOT_ABORTING),
  /* ABORTING       */ B(BRIDGE_BOT_STATUS) | B(BRIDGE_BOT_RESYNC) | B(BRIDGE_BOT_UNCONFIGURED),
  /* DATA_IN        */ B(BRIDGE_BOT_STATUS) | B(BRIDGE_BOT_HALTED) | B(BRIDGE_BOT_UNCONFIGURED) | B(BRIDGE_BOT_RESYNC),
  /* STATUS         */ B(BRIDGE_BOT_IDLE) | B(BRIDGE_BOT_HALTED) | B(BRIDGE_BOT_UNCONFIGURED) | B(BRIDGE_BOT_RESYNC),
  /* HALTED         */ B(BRIDGE_BOT_RESYNC) | B(BRIDGE_BOT_UNCONFIGURED),
  /* RESYNC         */ B(BRIDGE_BOT_DATA_OUT) | B(BRIDGE_BOT_EXECUTE) | B(BRIDGE_BOT_HALTED) | B(BRIDGE_BOT_UNCONFIGURED),
};

static const char *botName(BridgeBotState s)
{
  static const char *const names[9] = {
    "UNCONFIGURED", "IDLE", "DATA_OUT", "EXECUTE", "ABORTING",
    "DATA_IN", "STATUS", "HALTED", "RESYNC"
  };
  return ((unsigned)s < 9) ? names[s] : "?";
}

static const char *abortName(BridgeAbortReason r)
{
  static const char *const names[8] = {
    "none", "host_reset", "usb_unconfigured", "usb_suspend", "deadline", "watchdog", "overrun", "protocol"
  };
  return ((unsigned)r < 8) ? names[r] : "?";
}

static bool botGo(BridgeBotState to, const char *why)
{
  BridgeBotState from = g_bridgeBotState;
  if (!(kAllowed[from] & B(to)))
  {
    logmsg("ChopWerk bridge BOT: refused transition ", botName(from), " -> ", botName(to), " (", why, ")");
    return false;
  }

  g_bridgeBotState = to;

  if (to == BRIDGE_BOT_HALTED)
    logmsg("ChopWerk bridge BOT: HALTED from ", botName(from), ": ", why);
  else if (to == BRIDGE_BOT_RESYNC)
    logmsg("ChopWerk bridge BOT: RESYNC entered from ", botName(from), ": ", why);
  else if (from == BRIDGE_BOT_RESYNC)
    logmsg("ChopWerk bridge BOT: RESYNC left to ", botName(to), ": ", why);
  else
    dbgmsg("ChopWerk bridge BOT: ", botName(from), " -> ", botName(to), " (", why, ")");
  return true;
}

// ---------------------------------------------------------------------------
// Command context. Describes the one command being handled; it is data, not
// a state: BOT progress is only ever g_bridgeBotState (plus the two-value
// DATA_IN step below, which has its own checked setter).
// ---------------------------------------------------------------------------

enum InStep : uint8_t { STEP_DATA, STEP_ZLP };

static struct
{
  uint32_t tag;
  uint32_t length;      // dCBWDataTransferLength, 32 bits
  uint8_t lun;          // SCSI target ID
  uint8_t cdbLen;
  uint8_t cdb[16];
  bool dirIn;           // device to host
  bool refused;         // length above BRIDGE_MAX_DATA
  uint32_t outRemaining;// bytes of host data still to receive
  uint32_t outChunk;    // length of the OUT transfer currently armed
  uint8_t status;       // CSW_STATUS_*
  uint32_t residue;
  uint16_t inCount;     // bytes of scsiDev.data to send
  uint32_t inSent;
  InStep inStep;
} cmd;

// DATA_IN has at most two transfers: the data, then a zero-length packet when
// a short reply ends on a packet boundary. Allowed: set at entry to either
// value; STEP_DATA -> STEP_ZLP. Nothing else.
static void inStepToZlp(void)
{
  if (cmd.inStep != STEP_DATA)
  {
    logmsg("ChopWerk bridge BOT: refused DATA_IN step change to ZLP");
    return;
  }
  cmd.inStep = STEP_ZLP;
}

// Bridge-generated sense, one slot per target ID. 0 = nothing pending (ASCQ 0
// is never used). Cleared when read, or when another command to that ID that
// is not REQUEST SENSE is accepted.
static uint8_t g_senseAscq[8];
// The target's SCSI status byte for ASCQ_TARGET_STATUS, per target ID; 0 for every other bridge sense
static uint8_t g_senseInfo[8];

// Non-GOOD SCSI statuses seen from targets, for the bench log
static uint32_t g_statusCheckCount, g_statusOtherCount;
static uint32_t g_statusLogMs = 0;

// Counters reported by GET BUS STATUS. The yield count counts "bus busy" and "yielded".
static uint32_t g_yieldCount = 0;

// Target allow-list (design 4.3). Device type per target ID, taken from the
// last standard INQUIRY that completed through the bridge. Unknown until then,
// and again after an INQUIRY to that ID fails or a selection to it times out.
#define TARGET_TYPE_UNKNOWN 0xFF
#define TARGET_TYPE_PROCESSOR 0x03
static uint8_t g_targetType[8] = {TARGET_TYPE_UNKNOWN, TARGET_TYPE_UNKNOWN, TARGET_TYPE_UNKNOWN, TARGET_TYPE_UNKNOWN,
                                  TARGET_TYPE_UNKNOWN, TARGET_TYPE_UNKNOWN, TARGET_TYPE_UNKNOWN, TARGET_TYPE_UNKNOWN};

// Largest data phase completed so far, for the bench log
static uint32_t g_largestTransfer = 0;

// Bit per target ID: parity errors from that target already logged
static uint8_t g_parityLogged = 0;

// Forget every cached device type. Data commands are refused until the host
// sends INQUIRY again.
static void targetTypesForget(const char *why)
{
  bool any = false;
  for (int i = 0; i < 8; i++)
  {
    if (g_targetType[i] != TARGET_TYPE_UNKNOWN)
      any = true;
    g_targetType[i] = TARGET_TYPE_UNKNOWN;
  }
  if (any)
    logmsg("ChopWerk bridge: device types forgotten (", why, "), data commands refused until the next INQUIRY");
}

static uint8_t g_cbw[64] __attribute__((aligned(4)));
static uint8_t g_csw[16] __attribute__((aligned(4)));

static uint32_t g_loopHwGen = 0;
static uint32_t g_loopLinkGen = 0;
// Bytes and transfers thrown away since entry to RESYNC; reset on every entry.
static uint32_t g_resyncDiscardXfers = 0;
static uint32_t g_resyncDiscardBytes = 0;
static BridgeAbortReason g_abortReason = BRIDGE_ABORT_NONE;

static uint32_t le32(const uint8_t *p)
{
  return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void putLe32(uint8_t *p, uint32_t v)
{
  p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24;
}

static void fillSense(uint8_t key, uint8_t asc, uint8_t ascq, uint8_t info)
{
  uint8_t *d = scsiDev.data;
  memset(d, 0, 18);
  d[0] = info ? 0xF0 : 0x70; // valid bit only when the information field is set
  d[2] = key;
  d[6] = info;
  d[7] = 10;
  d[8] = 'C'; d[9] = 'W'; d[10] = 'B'; d[11] = 'R'; // mark of bridge sense
  d[12] = asc;
  d[13] = ascq;
}

// Fail the current command: CSW failed, full residue, pending sense for its target
// (a target's own CHECK CONDITION is not made here; see botRunOnBus)
static void botFail(uint8_t ascq)
{
  cmd.status = CSW_STATUS_FAILED;
  cmd.residue = cmd.length;
  cmd.inCount = 0;
  g_senseAscq[cmd.lun & 7] = ascq;
  g_senseInfo[cmd.lun & 7] = 0;
}

static uint8_t abortAscq(BridgeAbortReason r)
{
  switch (r)
  {
    case BRIDGE_ABORT_DEADLINE:
    case BRIDGE_ABORT_WATCHDOG:
      return ASCQ_DEADLINE;
    case BRIDGE_ABORT_OVERRUN:
      return ASCQ_TOO_LARGE;
    case BRIDGE_ABORT_PROTOCOL:
      return ASCQ_PROTOCOL;
    default:
      return ASCQ_ABORTED_BY_HOST;
  }
}

// Sense for the failure that sent the command to ABORTING. Set together with
// g_abortReason by botEnterAborting() and by the EXECUTE step.
static uint8_t g_abortAscq = ASCQ_ABORTED_BY_HOST;

// ---------------------------------------------------------------------------
// SCSI connection and bus hold (explicit state, one setter each)
//
// g_conn: is a target connected to us, i.e. may this board be driving BSY,
// ATN, ACK or data on the bus?
//   CONN_NONE -> CONN_SELECTED   scsiHostPhySelectPolite() returned selected (or late)
//   CONN_SELECTED -> CONN_NONE   all outputs released and the bus is free or
//                                abandoned: bus free seen, command complete and
//                                bus free, or the end of botUnwindScsi()
// Every other change is refused. While CONN_NONE nothing is driven.
//
// g_busHold: is a target known to be holding the bus after an unwind failed?
//   BUS_HOLD_NONE -> BUS_HOLD_STUCK   botUnwindScsi() ended with the target still
//                                     asserting BSY (outputs all released, no reset)
//   BUS_HOLD_STUCK -> BUS_HOLD_NONE   busHoldRefresh() saw BSY released
// Reported as busy-while-idle (GET BUS STATUS byte 0 bit 0) while STUCK; commands
// fail at once with ASCQ 0A while it is STUCK and BSY is still seen.
// ---------------------------------------------------------------------------

enum BridgeConn : uint8_t { CONN_NONE, CONN_SELECTED };
enum BridgeBusHold : uint8_t { BUS_HOLD_NONE, BUS_HOLD_STUCK };

static BridgeConn g_conn = CONN_NONE;
static BridgeBusHold g_busHold = BUS_HOLD_NONE;

static void connSet(BridgeConn to, const char *why)
{
  if (to == g_conn)
    return;
  g_conn = to; // both directions of the two-state table are allowed
  dbgmsg("ChopWerk bridge: bus connection ", to == CONN_SELECTED ? "selected" : "none", " (", why, ")");
}

static void busHoldSet(BridgeBusHold to, const char *why)
{
  if (to == g_busHold)
    return;
  g_busHold = to;
  if (to == BUS_HOLD_STUCK)
    logmsg("ChopWerk bridge: target stuck on bus: ", why);
  else
    logmsg("ChopWerk bridge: target no longer holding the bus: ", why);
}

// Passive: only valid with nothing driven (CONN_NONE). Returns true while stuck.
static bool busHoldRefresh(void)
{
  if (g_busHold == BUS_HOLD_NONE)
    return false;
  if (g_conn != CONN_NONE || scsiHostPhyBridgeBsyAsserted())
    return true;
  busHoldSet(BUS_HOLD_NONE, "BSY seen released");
  return false;
}

// Wait for BSY to be released. The board drives nothing and never drives again
// on the strength of what this returns. Feeds the watchdog.
static bool bridgeWaitBusFree(uint32_t timeoutUs)
{
  uint64_t end = time_us_64() + timeoutUs;
  uint64_t lastFeed = 0;
  for (;;)
  {
    if (!scsiHostPhyBridgeBsyAsserted())
      return true;
    uint64_t now = time_us_64();
    if (now >= end)
      return false;
    if (now - lastFeed >= 1000)
    {
      platform_reset_watchdog();
      lastFeed = now;
    }
  }
}

// ---------------------------------------------------------------------------
// SCSI command runner (design 4.4 items 2, 3, 5, 6)
// ---------------------------------------------------------------------------

enum BridgeCmdOutcome : uint8_t
{
  CMD_DONE,          // STATUS phase reached, COMMAND COMPLETE, bus free
  CMD_FAILED,        // failed; every output is already released
  CMD_NEEDS_UNWIND   // failed with a target connected; outputs left as they are, botUnwindScsi() must run
};

struct BridgeCmdResult
{
  BridgeCmdOutcome outcome;
  BridgeAbortReason reason; // NEEDS_UNWIND
  uint8_t ascq;             // FAILED, NEEDS_UNWIND
  bool yielded;             // counts as a yield
  bool haveStatus;
  uint8_t scsiStatus;
  uint32_t dataIn;
  uint32_t dataOut;
  uint32_t parityErrors;
  int lastPhase;            // last phase seen, -1 none
  const char *what;
};

static void cmdUnwind(BridgeCmdResult *r, BridgeAbortReason reason, uint8_t ascq, const char *what)
{
  r->outcome = CMD_NEEDS_UNWIND;
  r->reason = reason;
  r->ascq = ascq;
  r->what = what;
}

static void cmdFailReleased(BridgeCmdResult *r, uint8_t ascq, const char *what)
{
  scsiHostPhyBridgeRelease();
  connSet(CONN_NONE, what);
  r->outcome = CMD_FAILED;
  r->ascq = ascq;
  r->what = what;
}

// Returns true if the transfer result ends the command (r is filled in).
static bool cmdXferEnded(BridgeXferResult xr, const volatile uint32_t *abortWord, BridgeCmdResult *r)
{
  switch (xr)
  {
    case BRIDGE_XFER_DONE:
    case BRIDGE_XFER_PHASE_CHANGED:
      return false;
    case BRIDGE_XFER_DEADLINE:
      cmdUnwind(r, BRIDGE_ABORT_DEADLINE, ASCQ_DEADLINE, "deadline");
      return true;
    case BRIDGE_XFER_ABORTED:
    {
      BridgeAbortReason reason = (BridgeAbortReason)*abortWord;
      if (reason == BRIDGE_ABORT_NONE)
        reason = BRIDGE_ABORT_HOST_RESET;
      cmdUnwind(r, reason, abortAscq(reason), "aborted by host side");
      return true;
    }
    case BRIDGE_XFER_BUS_FREE:
    default:
      // RST was seen on the bus: the PHY has released everything
      cmdFailReleased(r, ASCQ_BUS_FREE, "bus reset seen during the command");
      return true;
  }
}

// Run one command. Never drives RST. On return either nothing is driven
// (DONE, FAILED) or a target is connected and botUnwindScsi() must run
// (NEEDS_UNWIND, g_conn == CONN_SELECTED, or nothing connected for a pre-select abort).
static void bridgeRunCommand(uint8_t target, const uint8_t *cdb, uint8_t cdbLen,
                             uint8_t *buf, uint32_t bufMax, const uint8_t *outBuf, uint32_t outLen,
                             uint32_t timeoutMs, BridgeCmdResult *r)
{
  memset(r, 0, sizeof(*r));
  r->lastPhase = -1;

  if (busHoldRefresh())
  {
    r->outcome = CMD_FAILED;
    r->ascq = ASCQ_TARGET_STUCK;
    r->what = "target stuck on bus";
    return;
  }

  // Start from a clean abort word, then look at the level inputs. The USB
  // callbacks set the level (configured / link generation) BEFORE the abort
  // word, so an event is seen either by the levels below or by the word the
  // handshake loops watch; none is lost between the take and the first select.
  bridgeUsbAbortTake();
  const volatile uint32_t *abortWord = bridgeUsbAbortWord();
  if (!bridgeUsbConfigured())
  {
    cmdUnwind(r, BRIDGE_ABORT_USB_UNCONFIGURED, ASCQ_ABORTED_BY_HOST, "usb deconfigured before select");
    return;
  }
  if (bridgeUsbLinkGeneration() != g_loopLinkGen)
  {
    cmdUnwind(r, BRIDGE_ABORT_HOST_RESET, ASCQ_ABORTED_BY_HOST, "link resync before select");
    return;
  }

  uint64_t const deadline = time_us_64() + (uint64_t)timeoutMs * 1000;

  switch (scsiHostPhySelectPolite(target, BRIDGE_SCSI_ID))
  {
    case BRIDGE_SELECT_BUS_BUSY:
      r->outcome = CMD_FAILED; r->ascq = ASCQ_BUS_BUSY; r->yielded = true; r->what = "bus busy";
      return;
    case BRIDGE_SELECT_YIELDED:
      r->outcome = CMD_FAILED; r->ascq = ASCQ_YIELDED; r->yielded = true; r->what = "yielded";
      return;
    case BRIDGE_SELECT_TIMEOUT:
      r->outcome = CMD_FAILED; r->ascq = ASCQ_SEL_TIMEOUT; r->what = "selection timeout";
      return;
    case BRIDGE_SELECT_SELECTED_LATE:
      connSet(CONN_SELECTED, "selected late");
      cmdUnwind(r, BRIDGE_ABORT_DEADLINE, ASCQ_SEL_TIMEOUT, "target answered after the selection timeout");
      return;
    case BRIDGE_SELECT_SELECTED:
    default:
      connSet(CONN_SELECTED, "selected");
      break;
  }

  bool atn = true;           // ATN asserted by the select
  bool identSent = false;
  bool cmdSent = false;
  bool rejectPending = false;

  for (;;)
  {
    int phase = 0;
    BridgeXferResult xr = scsiHostPhyBridgeWaitPhase(&phase, deadline, abortWord);
    if (xr != BRIDGE_XFER_DONE)
    {
      cmdXferEnded(xr, abortWord, r);
      return;
    }
    r->lastPhase = phase;
    uint32_t n = 0;

    switch (phase)
    {
      case MESSAGE_OUT:
      {
        uint8_t m;
        if (rejectPending) { m = MSG_REJECT; rejectPending = false; }
        else if (!identSent) { m = 0x80; identSent = true; } // IDENTIFY, no disconnect privilege
        else m = 0x08;                                       // NO OPERATION
        xr = scsiHostPhyBridgeWrite(&m, 1, &n, MESSAGE_OUT, deadline, abortWord, true);
        if (n == 1) atn = false;
        if (cmdXferEnded(xr, abortWord, r)) return;
        break;
      }

      case COMMAND:
        if (cmdSent)
        {
          cmdUnwind(r, BRIDGE_ABORT_PROTOCOL, ASCQ_PROTOCOL, "target asked for COMMAND twice");
          return;
        }
        if (atn && !identSent)
        {
          // Target went straight to COMMAND, it does not take messages
          scsiHostPhySetATN(false);
          atn = false;
        }
        xr = scsiHostPhyBridgeWrite(cdb, cdbLen, &n, COMMAND, deadline, abortWord, false);
        if (cmdXferEnded(xr, abortWord, r)) return;
        if (xr == BRIDGE_XFER_PHASE_CHANGED)
        {
          cmdUnwind(r, BRIDGE_ABORT_PROTOCOL, ASCQ_PROTOCOL, "phase changed inside COMMAND");
          return;
        }
        cmdSent = true;
        break;

      case DATA_IN:
        if (!cmdSent)
        {
          cmdUnwind(r, BRIDGE_ABORT_PROTOCOL, ASCQ_PROTOCOL, "data phase before COMMAND");
          return;
        }
        if (r->dataIn >= bufMax)
        {
          // More data on offer than we may take: no ACK, unwind
          cmdUnwind(r, BRIDGE_ABORT_OVERRUN, ASCQ_TOO_LARGE, "data in overrun");
          return;
        }
        xr = scsiHostPhyBridgeRead(buf + r->dataIn, bufMax - r->dataIn, &n, DATA_IN, deadline, abortWord,
                                   &r->parityErrors, false);
        r->dataIn += n;
        if (cmdXferEnded(xr, abortWord, r)) return;
        break;

      case STATUS:
      {
        uint8_t st = 0;
        xr = scsiHostPhyBridgeRead(&st, 1, &n, STATUS, deadline, abortWord, &r->parityErrors, false);
        if (n == 1) { r->scsiStatus = st; r->haveStatus = true; }
        if (cmdXferEnded(xr, abortWord, r)) return;
        break;
      }

      case MESSAGE_IN:
      {
        uint8_t m = 0;
        xr = scsiHostPhyBridgeRead(&m, 1, &n, MESSAGE_IN, deadline, abortWord, &r->parityErrors, false);
        if (cmdXferEnded(xr, abortWord, r)) return;
        if (n == 0) break;

        if (m == MSG_COMMAND_COMPLETE)
        {
          // The connection is over. Release everything and never drive again for
          // this command: whoever holds BSY from here on may be another initiator.
          scsiHostPhyBridgeRelease();
          bool const free = bridgeWaitBusFree(BRIDGE_BUS_FREE_WAIT_US);
          connSet(CONN_NONE, free ? "command complete, bus free" : "command complete, BSY still asserted");
          if (!free)
            busHoldSet(BUS_HOLD_STUCK, "BSY still asserted after command complete");
          if (r->haveStatus)
            r->outcome = CMD_DONE;
          else
          {
            r->outcome = CMD_FAILED;
            r->ascq = ASCQ_PROTOCOL;
            r->what = "command complete without a STATUS phase";
          }
          return;
        }
        else if (m == 0x01)
        {
          // Extended message: read it and reject it. ATN goes up with the ACK of its last byte.
          uint8_t len = 0;
          xr = scsiHostPhyBridgeRead(&len, 1, &n, MESSAGE_IN, deadline, abortWord, &r->parityErrors, false);
          if (cmdXferEnded(xr, abortWord, r)) return;
          if (n != 1)
          {
            cmdUnwind(r, BRIDGE_ABORT_PROTOCOL, ASCQ_PROTOCOL, "phase changed inside extended message");
            return;
          }
          uint8_t tmp[256];
          uint32_t want = (len == 0) ? 256 : len;
          xr = scsiHostPhyBridgeRead(tmp, want, &n, MESSAGE_IN, deadline, abortWord, &r->parityErrors, true);
          if (cmdXferEnded(xr, abortWord, r)) return;
          if (n != want)
          {
            cmdUnwind(r, BRIDGE_ABORT_PROTOCOL, ASCQ_PROTOCOL, "phase changed inside extended message");
            return;
          }
          atn = true;
          rejectPending = true;
        }
        else if (m == 0x03 && (r->dataIn > 0 || r->dataOut > 0))
        {
          // RESTORE POINTERS after data has moved asks for a resend; the bridge cannot give one
          cmdUnwind(r, BRIDGE_ABORT_PROTOCOL, ASCQ_PROTOCOL, "restore pointers after data moved");
          return;
        }
        else if (m == 0x02 || m == 0x03 || m == 0x08)
        {
          // SAVE DATA POINTER, RESTORE POINTERS, NO OPERATION: ignored
        }
        else
        {
          // DISCONNECT (no privilege was granted) or anything else
          cmdUnwind(r, BRIDGE_ABORT_PROTOCOL, ASCQ_PROTOCOL, "unexpected message");
          return;
        }
        break;
      }

      case DATA_OUT:
        if (!cmdSent)
        {
          cmdUnwind(r, BRIDGE_ABORT_PROTOCOL, ASCQ_PROTOCOL, "data phase before COMMAND");
          return;
        }
        if (r->dataOut >= outLen)
        {
          // The target wants more data than the host sent: nothing driven, no ACK, unwind
          cmdUnwind(r, BRIDGE_ABORT_OVERRUN, ASCQ_TOO_LARGE, "target wants more data than the host sent");
          return;
        }
        xr = scsiHostPhyBridgeWrite(outBuf + r->dataOut, outLen - r->dataOut, &n, DATA_OUT, deadline, abortWord,
                                    false);
        r->dataOut += n;
        if (cmdXferEnded(xr, abortWord, r)) return;
        break;

      default: // a reserved phase
        cmdUnwind(r, BRIDGE_ABORT_PROTOCOL, ASCQ_PROTOCOL, "unexpected phase");
        return;
    }
  }
}

// ---------------------------------------------------------------------------
// Unwind (design 4.6 steps 1-5). Runs from ABORTING and from RESYNC.
// Ignores the abort word: it is the abort. It keeps answering REQ while the
// target keeps asking, within BRIDGE_UNWIND_PHASE_US per REQ and
// BRIDGE_UNWIND_TOTAL_US / BRIDGE_UNWIND_MAX_BYTES overall, then lets go of
// everything and waits 250 ms for bus free. No RST.
//
// BSY has been driven without a break since selection (invariant of
// CONN_SELECTED unless RST was seen), so the target is still the one that was
// selected. This function never drives BSY itself. Returns true if BSY is still asserted at the end.
// ---------------------------------------------------------------------------
static bool botUnwindScsi(void)
{
  if (g_conn == CONN_NONE)
  {
    scsiHostPhyBridgeRelease();
    return false;
  }

  bool sentAbort = false;
  bool complete = false;
  bool lastWasStatus = false;
  uint32_t bytes = 0;
  uint64_t const hardEnd = time_us_64() + BRIDGE_UNWIND_TOTAL_US;

  if (!scsiHostPhyBridgeRstSinceSelect())
  {
    scsiHostPhySetATN(true); // step 1

    // Steps 2 and 3
    while (!sentAbort && !complete && bytes < BRIDGE_UNWIND_MAX_BYTES)
    {
      uint64_t const now = time_us_64();
      if (now >= hardEnd)
        break;
      uint64_t const phaseEnd = (hardEnd - now < BRIDGE_UNWIND_PHASE_US) ? hardEnd : now + BRIDGE_UNWIND_PHASE_US;

      int phase = 0;
      uint32_t n = 0;
      BridgeXferResult xr = scsiHostPhyBridgeWaitPhase(&phase, phaseEnd, nullptr);
      if (xr == BRIDGE_XFER_DONE)
      {
        uint8_t b = 0;
        if (phase == DATA_IN || phase == STATUS || phase == MESSAGE_IN)
        {
          xr = scsiHostPhyBridgeRead(&b, 1, &n, phase, phaseEnd, nullptr, nullptr, false); // discard
          // The target ignored ATN and finished the command: the connection is
          // over. Only the message byte straight after the status byte counts;
          // a zero inside some other message does not.
          if (phase == MESSAGE_IN && n == 1 && b == MSG_COMMAND_COMPLETE && lastWasStatus)
            complete = true;
        }
        else if (phase == DATA_OUT || phase == COMMAND)
        {
          // Pad. DATA OUT with 0xFF, so that the ID and length fields of a cut-off
          // message go out of range instead of to zero; COMMAND with zeros (a zero
          // CDB is TEST UNIT READY).
          b = (phase == DATA_OUT) ? 0xFF : 0x00;
          xr = scsiHostPhyBridgeWrite(&b, 1, &n, phase, phaseEnd, nullptr, false);
        }
        else if (phase == MESSAGE_OUT)
        {
          b = 0x06; // ABORT, ATN released before its ACK
          xr = scsiHostPhyBridgeWrite(&b, 1, &n, MESSAGE_OUT, phaseEnd, nullptr, true);
          if (n == 1) sentAbort = true;
        }
        else
        {
          break; // reserved phase: nothing to answer
        }
        bytes += n;
        if (n == 1)
          lastWasStatus = (phase == STATUS);
      }

      // Deadline (no REQ within the window) or RST seen: stop answering
      if (xr != BRIDGE_XFER_DONE && xr != BRIDGE_XFER_PHASE_CHANGED)
        break;
    }
  }

  // Step 4: let go of everything and wait for BSY to be released. Nothing is
  // driven after this point.
  scsiHostPhyBridgeRelease();
  bool const freed = bridgeWaitBusFree(BRIDGE_BUS_FREE_WAIT_US);

  // Step 5
  connSet(CONN_NONE, "unwind finished");
  if (!freed)
    busHoldSet(BUS_HOLD_STUCK, "BSY still asserted after the abort sequence");
  logmsg("ChopWerk bridge: unwound SCSI connection, ", (int)bytes, " bytes answered, abort message ",
         sentAbort ? "sent" : "not sent", complete ? ", target completed the command" : "", ", ",
         freed ? "bus free" : "BSY STILL ASSERTED");
  return !freed;
}

static const char *phaseName(int p)
{
  switch (p)
  {
    case DATA_OUT: return "DATA_OUT";
    case DATA_IN: return "DATA_IN";
    case COMMAND: return "COMMAND";
    case STATUS: return "STATUS";
    case MESSAGE_OUT: return "MESSAGE_OUT";
    case MESSAGE_IN: return "MESSAGE_IN";
    case -1: return "none";
    default: return "reserved";
  }
}

// Bit per target ID: first successful INQUIRY already logged
static uint8_t g_inquiryLogged = 0;

// Run a command on the bus. Returns true if the BOT machine must go to ABORTING
// (g_abortReason / g_abortAscq are set); otherwise cmd.* holds the outcome.
static bool botRunOnBus(void)
{
  uint8_t const id = cmd.lun & 7;
  uint8_t const op = cmd.cdb[0];
  // Host data, if any, is already in scsiDev.data (received in DATA_OUT). A
  // command moves data one way only: device to host into the buffer, or host
  // to device out of it, never both.
  bool const out = !cmd.dirIn && cmd.length > 0;
  uint32_t const maxIn = out ? 0 : ((cmd.length < BRIDGE_MAX_DATA) ? cmd.length : BRIDGE_MAX_DATA);
  uint32_t const outLen = out ? cmd.length : 0;

  BridgeCmdResult r;
  uint32_t t0 = millis();
  bridgeRunCommand(id, cmd.cdb, cmd.cdbLen, scsiDev.data, maxIn, scsiDev.data, outLen, BRIDGE_COMMAND_TIMEOUT_MS, &r);
  uint32_t ms = millis() - t0;

  if (r.yielded)
    g_yieldCount++;

  dbgmsg("ChopWerk bridge: target ", (int)id, " opcode ", (int)op, " outcome ", (int)r.outcome,
         " scsi status ", r.haveStatus ? (int)r.scsiStatus : -1, " bytes in ", r.dataIn, " out ", r.dataOut,
         " parity errors ", r.parityErrors, " ", ms, " ms, interrupts-off max ",
         scsiHostPhyBridgeIrqOffMaxUs(), " us");

  if (r.parityErrors > 0 && !(g_parityLogged & (1u << id)))
  {
    g_parityLogged |= (1u << id);
    logmsg("ChopWerk bridge: ", r.parityErrors, " parity error(s) from target ", (int)id,
           " in one command, data delivered anyway (logged once per target)");
  }

  // Allow-list bookkeeping. A standard INQUIRY (EVPD clear) sets the type when it
  // completes with GOOD status and peripheral qualifier 0; any other ending of
  // it, or a selection timeout or a bus reset during any command, makes the type unknown again.
  uint8_t const oldType = g_targetType[id];
  if (op == 0x12 && (cmd.cdb[1] & 0x01) == 0)
  {
    if (r.outcome == CMD_DONE && r.scsiStatus == 0 && r.dataIn >= 1 && (scsiDev.data[0] & 0xE0) == 0)
      g_targetType[id] = scsiDev.data[0] & 0x1F;
    else
      g_targetType[id] = TARGET_TYPE_UNKNOWN;
  }
  else if (r.outcome != CMD_DONE && (r.ascq == ASCQ_SEL_TIMEOUT || r.ascq == ASCQ_BUS_FREE))
  {
    g_targetType[id] = TARGET_TYPE_UNKNOWN;
  }
  if (g_targetType[id] != oldType)
  {
    if (g_targetType[id] == TARGET_TYPE_UNKNOWN)
      logmsg("ChopWerk bridge: target ", (int)id, " device type no longer known, data commands refused");
    else
      logmsg("ChopWerk bridge: target ", (int)id, " device type ", (int)g_targetType[id],
             (g_targetType[id] == TARGET_TYPE_PROCESSOR) ? ", data commands allowed" : ", data commands refused");
  }

  if (r.outcome == CMD_DONE)
  {
    uint32_t const moved = out ? r.dataOut : r.dataIn;
    cmd.status = CSW_STATUS_GOOD; // the SCSI status decides below
    cmd.inCount = r.dataIn;
    cmd.residue = cmd.length - moved;
    if (op == 0x12 && r.dataIn > 0 && !(g_inquiryLogged & (1u << id)))
    {
      g_inquiryLogged |= (1u << id);
      logmsg("ChopWerk bridge: first INQUIRY to target ", (int)id, ": device type ", (int)(scsiDev.data[0] & 0x1F),
             " parity errors ", r.parityErrors);
    }
    if (moved > g_largestTransfer)
    {
      g_largestTransfer = moved;
      logmsg("ChopWerk bridge: largest transfer so far ", moved, " bytes, opcode ", (int)op, out ? " OUT" : " IN", ", ", ms, " ms");
    }

    if (r.haveStatus && (r.scsiStatus & 0x3E) != 0x00)
    {
      uint32_t const nowMs = millis();
      if ((r.scsiStatus & 0x3E) == 0x02)
        g_statusCheckCount++;
      else
        g_statusOtherCount++;
      if (g_statusLogMs == 0 || (uint32_t)(nowMs - g_statusLogMs) >= 1000)
      {
        g_statusLogMs = nowMs ? nowMs : 1;
        logmsg("ChopWerk bridge: target ", (int)id, " opcode ", (int)op, " ended with scsi status ", (int)r.scsiStatus,
               " (check condition total ", g_statusCheckCount, ", other ", g_statusOtherCount, ")");
      }

      if ((r.scsiStatus & 0x3E) == 0x02)
      {
        // CHECK CONDITION: CSW failed, but no bridge sense (g_senseAscq stays 0),
        // so the host's REQUEST SENSE goes to the target, which holds the sense data.
        // inCount and residue stay as computed above.
        cmd.status = CSW_STATUS_FAILED;
      }
      else
      {
        // BUSY, RESERVATION CONFLICT, ...: bridge sense, with the status byte in it
        botFail(ASCQ_TARGET_STATUS);
        g_senseInfo[id] = r.scsiStatus;
      }
    }
    return false;
  }

  logmsg("ChopWerk bridge: command failed: target ", (int)id, " opcode ", (int)op, " ", r.what,
         " (ASCQ ", (int)r.ascq, ") last phase ", phaseName(r.lastPhase));

  if (r.outcome == CMD_NEEDS_UNWIND)
  {
    g_abortReason = r.reason;
    g_abortAscq = r.ascq;
    return true;
  }
  botFail(r.ascq);
  return false;
}

// Enter ABORTING for a reason that arrived outside the runner (nothing connected).
static bool botEnterAborting(BridgeAbortReason reason, const char *why)
{
  g_abortReason = reason;
  g_abortAscq = abortAscq(reason);
  return botGo(BRIDGE_BOT_ABORTING, why);
}

// EXECUTE. Returns true if the machine must go to ABORTING.
static bool botExecute(void)
{
  uint8_t const id = cmd.lun & 7;
  uint8_t const op = cmd.cdb[0];

  cmd.status = CSW_STATUS_GOOD;
  cmd.residue = cmd.length;
  cmd.inCount = 0;

  if (cmd.refused)
  {
    botFail(ASCQ_TOO_LARGE);
    return false;
  }

  // Local replies are device to host
  bool const inOk = cmd.dirIn || cmd.length == 0;

  if (op == 0xF0 && inOk)
  {
    // GET BUS STATUS (design F15, 4.7). Nothing is driven here, so the bus can be looked at.
    uint8_t *d = scsiDev.data;
    memset(d, 0, 8);
    d[0] = busHoldRefresh() ? 0x01 : 0x00; // bit 0 busy-while-idle; bit 1 comes in a later step
    uint32_t rst = scsiHostPhyRstSeenCount();
    d[1] = (rst > 255) ? 255 : rst;
    d[2] = BRIDGE_CONTRACT_REVISION_REPLY; // contract revision, same value as the LINK RESYNC reply
    putLe32(d + 4, g_yieldCount);
    cmd.inCount = (cmd.length < 8) ? cmd.length : 8;
    return false;
  }

  // GET BUS STATUS is the bridge's own command and never reaches the bus
  if (op == 0xF0)
  {
    botFail(ASCQ_NOT_ALLOWED);
    return false;
  }

  if (op == 0x03 && inOk && g_senseAscq[id] != 0)
  {
    fillSense(SENSE_KEY_ABORTED_COMMAND, SENSE_ASC_BRIDGE, g_senseAscq[id], g_senseInfo[id]);
    g_senseAscq[id] = 0;
    g_senseInfo[id] = 0;
    cmd.inCount = (cmd.length < 18) ? cmd.length : 18;
    return false;
  }

  // A standard INQUIRY (6-byte CDB, device to host or no data) goes to any ID
  // but the bridge's own. Every other command goes only to a target whose
  // INQUIRY, seen through the bridge, reported device type processor (design
  // 4.3 allow-list: no disk I/O in this phase; SMDI SEND and RECEIVE share
  // opcodes with disk WRITE and READ, so an opcode filter cannot do it).
  // Anything else fails without touching the bus; host data, if any, was
  // received and is discarded.
  if (id == BRIDGE_SCSI_ID)
  {
    logmsg("ChopWerk bridge: command to the bridge's own ID refused");
    botFail(ASCQ_NOT_ALLOWED);
    return false;
  }

  // To an ID whose device type is not known to be processor, only a standard
  // 6-byte INQUIRY (EVPD clear) goes to the bus. TEST UNIT READY and REQUEST SENSE can
  // consume sense data that a disk holds for another initiator, so they are
  // treated like every other command.
  bool const inquiry = (op == 0x12) && inOk && cmd.cdbLen == 6 && (cmd.cdb[1] & 0x01) == 0;
  if (!inquiry && g_targetType[id] != TARGET_TYPE_PROCESSOR)
  {
    logmsg("ChopWerk bridge: target ", (int)id, " opcode ", (int)op, " refused: ",
           (g_targetType[id] == TARGET_TYPE_UNKNOWN) ? "device type not known, send INQUIRY first"
                                                     : "device type is not processor");
    botFail(ASCQ_NOT_ALLOWED);
    return false;
  }

  // SEND (0x0A) and RECEIVE (0x08) must be 6-byte CDBs, and the 24-bit length in the CDB
  // must equal the USB transfer length, and the direction must fit, so the
  // target never asks for more data than the host sent nor offers more than
  // the host will take.
  if (op == 0x0A || op == 0x08)
  {
    uint32_t const cdbLength = ((uint32_t)cmd.cdb[2] << 16) | ((uint32_t)cmd.cdb[3] << 8) | cmd.cdb[4];
    bool const dirOk = (cmd.length == 0) || ((op == 0x0A) ? !cmd.dirIn : cmd.dirIn);
    if (cmd.cdbLen != 6 || cdbLength != cmd.length || !dirOk)
    {
      logmsg("ChopWerk bridge: target ", (int)id, " opcode ", (int)op, " refused: CDB length ", cdbLength,
             " against USB transfer length ", cmd.length, cmd.dirIn ? " IN" : " OUT");
      botFail(ASCQ_NOT_ALLOWED);
      return false;
    }
  }

  return botRunOnBus();
}

// ---------------------------------------------------------------------------
// BOT steps. Each returns true if it made progress (so the caller loops).
// ---------------------------------------------------------------------------

// Arm a transfer; a refusal by the stack halts the endpoints.
static bool botArm(int ep, void *buf, uint16_t len)
{
  BridgeUsbResult r = bridgeUsbArm(ep, buf, len, g_loopLinkGen);
  if (r == BRIDGE_USB_FAIL)
  {
    botGo(BRIDGE_BOT_HALTED, "usb stack refused to arm a transfer");
    return true;
  }
  return r == BRIDGE_USB_OK;
}

// The validity checks of a CBW, without side effects or logging
static bool botCbwWellFormed(const BridgeCompletion &c)
{
  if (c.failed || c.bytes != CBW_LEN)
    return false;
  if (le32(g_cbw) != CBW_SIGNATURE)
    return false;
  uint8_t const cdbLen = g_cbw[14];
  if (cdbLen < 1 || cdbLen > 16)
    return false;
  return g_cbw[13] <= 7;
}

static void resyncCountersReset(void)
{
  g_resyncDiscardXfers = 0;
  g_resyncDiscardBytes = 0;
}

static bool botAcceptCbw(const BridgeCompletion &c)
{
  if (c.failed)
    return botGo(BRIDGE_BOT_HALTED, "CBW transfer failed");

  if (c.bytes != CBW_LEN)
  {
    logmsg("ChopWerk bridge BOT: invalid CBW, ", (int)c.bytes, " bytes received");
    return botGo(BRIDGE_BOT_HALTED, "CBW length not 31");
  }
  if (le32(g_cbw) != CBW_SIGNATURE)
    return botGo(BRIDGE_BOT_HALTED, "CBW signature not USBC");

  uint8_t const lun = g_cbw[13];
  uint8_t const cdbLen = g_cbw[14];
  if (cdbLen < 1 || cdbLen > 16)
    return botGo(BRIDGE_BOT_HALTED, "CBW CDB length out of range");
  if (lun > 7)
    return botGo(BRIDGE_BOT_HALTED, "CBW LUN out of range");

  cmd.tag = le32(g_cbw + 4);
  cmd.length = le32(g_cbw + 8);   // compared as 32 bits, never narrowed first
  cmd.dirIn = (g_cbw[12] & 0x80) != 0;
  cmd.lun = lun;
  cmd.cdbLen = cdbLen;
  memset(cmd.cdb, 0, sizeof(cmd.cdb));
  memcpy(cmd.cdb, g_cbw + 15, cdbLen);
  cmd.refused = cmd.length > BRIDGE_MAX_DATA;
  cmd.outRemaining = cmd.length;
  cmd.outChunk = 0;
  cmd.status = CSW_STATUS_GOOD;
  cmd.residue = cmd.length;
  cmd.inCount = 0;
  cmd.inSent = 0;

  // Pending sense is cleared by any other command to that ID
  if (cmd.cdb[0] != 0x03)
  {
    g_senseAscq[lun] = 0;
    g_senseInfo[lun] = 0;
  }

  dbgmsg("ChopWerk bridge CBW tag ", cmd.tag, " LUN ", (int)lun, " CDB[0] ", cmd.cdb[0],
         " len ", cmd.length, cmd.dirIn ? " IN" : " OUT");
  if (cmd.refused)
    logmsg("ChopWerk bridge: refusing transfer length ", cmd.length, " (limit ", (uint32_t)BRIDGE_MAX_DATA, ")");

  if (cmd.length > 0 && !cmd.dirIn)
    return botGo(BRIDGE_BOT_DATA_OUT, "host data follows");
  return botGo(BRIDGE_BOT_EXECUTE, "CBW accepted");
}

static void buildCsw(void)
{
  putLe32(g_csw, 0x53425355u); // "USBS"
  putLe32(g_csw + 4, cmd.tag);
  putLe32(g_csw + 8, cmd.residue);
  g_csw[12] = cmd.status;
}

static bool botStep(void)
{
  BridgeBotState st = g_bridgeBotState;

  uint32_t const linkGen = bridgeUsbLinkGeneration();

  // The stack has torn down our endpoints since we last looked: everything we
  // believed armed is gone. The link generation is left alone here.
  uint32_t const hwGen = bridgeUsbHwGeneration();
  if (hwGen != g_loopHwGen)
  {
    g_loopHwGen = hwGen;
    bridgeUsbDropArmed();
    return true;
  }

  BridgeAbortReason reason = bridgeUsbAbortTake();
  if (reason != BRIDGE_ABORT_NONE)
  {
    if (st == BRIDGE_BOT_EXECUTE)
      return botEnterAborting(reason, abortName(reason));
    dbgmsg("ChopWerk bridge: abort request '", abortName(reason), "' with no command running");
  }

  bool const configured = bridgeUsbConfigured();
  if (!configured && st != BRIDGE_BOT_ABORTING)
  {
    if (st == BRIDGE_BOT_UNCONFIGURED)
      return false;
    if (st == BRIDGE_BOT_EXECUTE)
    {
      return botEnterAborting(BRIDGE_ABORT_USB_UNCONFIGURED, "usb deconfigured");
    }
    return botGo(BRIDGE_BOT_UNCONFIGURED, "usb deconfigured");
  }
  if (configured && st == BRIDGE_BOT_UNCONFIGURED)
  {
    // A new USB session starts in RESYNC, so the first thing accepted is a
    // well-formed CBW and anything else is discarded.
    g_loopLinkGen = linkGen;
    resyncCountersReset();
    return botGo(BRIDGE_BOT_RESYNC, "usb configured");
  }

  if (configured && linkGen != g_loopLinkGen && st != BRIDGE_BOT_ABORTING)
  {
    if (st == BRIDGE_BOT_EXECUTE)
      return botEnterAborting(BRIDGE_ABORT_HOST_RESET, "link resync");
    if (st == BRIDGE_BOT_RESYNC)
    {
      g_loopLinkGen = linkGen;
      logmsg("ChopWerk bridge BOT: LINK RESYNC again during RESYNC");
      return true;
    }
    logmsg("ChopWerk bridge BOT: LINK RESYNC in ", botName(st), ", OUT transfer ",
           bridgeUsbArmed(BRIDGE_EP_OUT) ? "armed" : "not armed", ", IN transfer ",
           bridgeUsbArmed(BRIDGE_EP_IN) ? "armed" : "not armed");
    botUnwindScsi(); // cheap when no target is connected
    g_loopLinkGen = linkGen;
    resyncCountersReset();
    return botGo(BRIDGE_BOT_RESYNC, "link resync");
  }

  BridgeCompletion c;

  switch (st)
  {
    case BRIDGE_BOT_UNCONFIGURED:
      return false;

    case BRIDGE_BOT_IDLE:
      if (bridgeUsbTakeCompletion(BRIDGE_EP_OUT, &c))
        return botAcceptCbw(c);
      if (!bridgeUsbArmed(BRIDGE_EP_OUT))
        return botArm(BRIDGE_EP_OUT, g_cbw, sizeof(g_cbw));
      return false;

    case BRIDGE_BOT_DATA_OUT:
      if (bridgeUsbTakeCompletion(BRIDGE_EP_OUT, &c))
      {
        if (c.failed)
          return botGo(BRIDGE_BOT_HALTED, "host data transfer failed");
        if (cmd.refused)
        {
          // Accept and discard in whole packets; no stall (design 4.3)
          if (c.bytes >= cmd.outRemaining || c.bytes < cmd.outChunk)
            cmd.outRemaining = 0;
          else
            cmd.outRemaining -= c.bytes;
          if (cmd.outRemaining == 0)
            return botGo(BRIDGE_BOT_EXECUTE, "oversize host data discarded");
          return true;
        }
        if (c.bytes == cmd.length)
          return botGo(BRIDGE_BOT_EXECUTE, "host data received");
        // Short or over-long: fail without running the command
        logmsg("ChopWerk bridge BOT: host data ", (int)c.bytes, " bytes, expected ", cmd.length);
        botFail(ASCQ_ABORTED_BY_HOST);
        cmd.residue = (c.bytes < cmd.length) ? (cmd.length - c.bytes) : 0;
        return botGo(BRIDGE_BOT_STATUS, "host data length mismatch");
      }
      if (!bridgeUsbArmed(BRIDGE_EP_OUT))
      {
        cmd.outChunk = cmd.refused ? ((cmd.outRemaining > BRIDGE_MAX_DATA) ? BRIDGE_MAX_DATA : cmd.outRemaining)
                                   : cmd.length;
        return botArm(BRIDGE_EP_OUT, scsiDev.data, (uint16_t)cmd.outChunk);
      }
      return false;

    case BRIDGE_BOT_EXECUTE:
      if (botExecute())
        return botGo(BRIDGE_BOT_ABORTING, abortName(g_abortReason));
      if (cmd.dirIn && cmd.length > 0)
      {
        cmd.inSent = 0;
        cmd.inStep = (cmd.inCount > 0) ? STEP_DATA : STEP_ZLP;
        return botGo(BRIDGE_BOT_DATA_IN, "reply ready");
      }
      return botGo(BRIDGE_BOT_STATUS, "no data to send");

    case BRIDGE_BOT_ABORTING:
      {
      bool const stuck = botUnwindScsi();
      if (stuck)
        g_abortAscq = ASCQ_TARGET_STUCK;
      }
      if (!configured)
        return botGo(BRIDGE_BOT_UNCONFIGURED, "abort: usb deconfigured");
      if (linkGen != g_loopLinkGen)
      {
        g_loopLinkGen = linkGen;
        resyncCountersReset();
        return botGo(BRIDGE_BOT_RESYNC, "abort: link resync");
      }
      botFail(g_abortAscq);
      return botGo(BRIDGE_BOT_STATUS, abortName(g_abortReason));

    case BRIDGE_BOT_DATA_IN:
      if (bridgeUsbTakeCompletion(BRIDGE_EP_IN, &c))
      {
        if (c.failed)
          return botGo(BRIDGE_BOT_HALTED, "IN transfer failed");
        if (cmd.inStep == STEP_DATA)
        {
          cmd.inSent += c.bytes;
          cmd.residue = cmd.length - cmd.inSent;
          // Short reply ending on a packet boundary needs a zero-length packet
          if (cmd.inSent < cmd.length && (cmd.inSent % 64) == 0)
          {
            inStepToZlp();
            return true;
          }
        }
        return botGo(BRIDGE_BOT_STATUS, "data sent");
      }
      if (!bridgeUsbArmed(BRIDGE_EP_IN))
        return botArm(BRIDGE_EP_IN, scsiDev.data, (cmd.inStep == STEP_DATA) ? cmd.inCount : 0);
      return false;

    case BRIDGE_BOT_STATUS:
      if (bridgeUsbTakeCompletion(BRIDGE_EP_IN, &c))
      {
        if (c.failed)
          return botGo(BRIDGE_BOT_HALTED, "CSW transfer failed");
        return botGo(BRIDGE_BOT_IDLE, "CSW sent");
      }
      if (!bridgeUsbArmed(BRIDGE_EP_IN))
      {
        buildCsw();
        return botArm(BRIDGE_EP_IN, g_csw, CSW_LEN);
      }
      return false;

    case BRIDGE_BOT_HALTED:
      // Nothing is armed and nothing is stalled; the host's command times out
      // and it sends LINK RESYNC.
      return false;

    case BRIDGE_BOT_RESYNC:
      // A transfer armed before the request is completed by the host's flush
      // byte and dropped by generation inside bridgeUsbTakeCompletion, so it
      // never reaches this code. An IN transfer left armed is collected by the
      // host and its completion is dropped the same way when STATUS / DATA_IN
      // next call bridgeUsbTakeCompletion. Nothing is ever armed on IN here.
      if (bridgeUsbTakeCompletion(BRIDGE_EP_OUT, &c))
      {
        if (botCbwWellFormed(c))
        {
          logmsg("ChopWerk bridge BOT: RESYNC done, discarded ", (int)g_resyncDiscardXfers, " transfers, ",
                 (int)g_resyncDiscardBytes, " bytes");
          return botAcceptCbw(c);
        }
        g_resyncDiscardXfers++;
        g_resyncDiscardBytes += c.bytes;
        return true;
      }
      if (!bridgeUsbArmed(BRIDGE_EP_OUT))
        return botArm(BRIDGE_EP_OUT, g_cbw, sizeof(g_cbw));
      return false;
  }
  return false;
}

static void botPoll(void)
{
  bridgeUsbSeqErrorPoll();

  // Bounded: a pass never blocks, and does at most this many steps.
  for (int i = 0; i < 8; i++)
  {
    if (!botStep())
      break;
  }
}

// ---------------------------------------------------------------------------
// Init and main loop
// ---------------------------------------------------------------------------

static bool g_bridgeInitialised = false;

// Runs once per boot. It is called from setup, and again from reinitSCSI()
// when an SD card is mounted or hot-inserted; the later calls must not touch
// the PHY, because a command may be using it.
void bridgeInit(void)
{
  if (g_bridgeInitialised)
    return;
  g_bridgeInitialised = true;

  scsiHostPhyInitNoReset();
  scsiHostPhyRstObserveInit();
  logmsg("ChopWerk bridge: initiator PHY initialised without bus reset");

  bridgeUsbInit();
}

void bridgeMainLoop(void)
{
  static uint32_t last_rst_count = 0;
  static uint32_t last_sessions = 0;
  static uint32_t last_idle_log = 0;

  // The platform watchdog sets this after 15 s without a feed. Convert it to
  // an abort reason; it is never used to reset the bus.
  if (g_scsiHostPhyReset)
  {
    logmsg("ChopWerk bridge: watchdog abort request (reason watchdog)");
    bridgeUsbAbortRequest(BRIDGE_ABORT_WATCHDOG);
    g_scsiHostPhyReset = false;
  }

  uint32_t rst_count = scsiHostPhyRstSeenCount();
  if (rst_count != last_rst_count)
  {
    last_rst_count = rst_count;
    logmsg("ChopWerk bridge: RST seen on bus, count ", (int)rst_count);
    targetTypesForget("RST seen on the bus");
  }

  uint32_t const sessions = bridgeUsbSessionCount();
  if (sessions != last_sessions)
  {
    // A new USB session starts with no device types known
    last_sessions = sessions;
    targetTypesForget("new USB session");
  }

  static bool seqSuspectLogged = false;
  bool const suspect = bridgeUsbSequenceSuspect();
  if (suspect && !seqSuspectLogged)
    logmsg("ChopWerk bridge USB: host sent clear-halt or set-halt on a bulk endpoint; packet sequence is suspect until the next USB session");
  seqSuspectLogged = suspect;

  if (g_bridgeInitialised)
    botPoll();

  uint32_t now = millis();
  if ((uint32_t)(now - last_idle_log) >= 10000)
  {
    last_idle_log = now;
    dbgmsg("ChopWerk bridge idle, RST count ", (int)rst_count, " state ", botName(g_bridgeBotState));
  }
}

#endif // CHOPWERK_BRIDGE
