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

// Bridge's own SCSI ID (decision D3). A command addressed to it never goes anywhere.
#define BRIDGE_SCSI_ID 6

// 1,023 full packets. The USB controller driver takes a 16-bit length and
// copies whatever length arrives into the buffer (design F18); scsiDev.data
// is 65,536 bytes so even a final over-long packet cannot leave it.
#define BRIDGE_MAX_DATA 65472u

#define CBW_LEN 31
#define CSW_LEN 13
#define CBW_SIGNATURE 0x43425355u // "USBC", little endian
#define CSW_STATUS_GOOD 0
#define CSW_STATUS_FAILED 1

// Bridge sense (design 4.3): key ABORTED COMMAND, vendor ASC 0x80, ASCQ below
#define SENSE_KEY_ABORTED_COMMAND 0x0B
#define SENSE_ASC_BRIDGE 0x80
#define ASCQ_ABORTED_BY_HOST 0x05
#define ASCQ_DEADLINE 0x04
#define ASCQ_TOO_LARGE 0x07
#define ASCQ_NOT_ALLOWED 0x08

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
//   from \ to        UNCONF IDLE DATA_OUT EXEC ABORT DATA_IN STATUS HALTED RECOV
//   UNCONFIGURED       .     x      .      .     .      .      .      .     .
//   IDLE               x     .      x      x     .      .      .      x     x
//   DATA_OUT           x     .      .      x     .      .      x      x     x
//   EXECUTE            .     .      .      .     x      x      x      .     .
//   ABORTING           x     .      .      .     .      .      x      .     x
//   DATA_IN            x     .      .      .     .      .      x      x     x
//   STATUS             x     x      .      .     .      .      .      x     x
//   HALTED             x     .      .      .     .      .      .      .     x
//   RESET_RECOVERY     x     x      .      .     .      .      .      .     .
//
// From the design table: everything except the HALTED column of DATA_OUT,
// DATA_IN and STATUS. Those three edges are an addition (see report): the
// stack refusing to arm a transfer, or a clear-halt arriving on an armed
// endpoint, must be able to end in a state the host can recover from.
// EXECUTE reaches UNCONFIGURED / RESET_RECOVERY only through ABORTING.
//
// Inputs recorded by callbacks (ChopWerk_bridge_usb.cpp) and consumed here:
//  - "configured" (level): false -> UNCONFIGURED.
//  - BRIDGE_IN_BOT_RESET (level, cleared on entry to RESET_RECOVERY): a
//    Bulk-Only Reset was received; the callback already stalled both endpoints.
//  - BRIDGE_IN_OUT_CLEARED / BRIDGE_IN_IN_CLEARED (levels): a clear-halt was
//    forwarded for that endpoint. In RESET_RECOVERY, both set -> IDLE. In
//    HALTED they are consumed (the callback re-stalled). Elsewhere a clear on
//    an armed endpoint is a protocol violation -> HALTED, otherwise ignored.
//  - abort reason (taken once per pass): only acted on in EXECUTE.
//  - generation: when it changes the armed transfers and completion records
//    are forgotten (they belong to endpoints the stack has reset or stalled).
// ---------------------------------------------------------------------------

volatile BridgeBotState g_bridgeBotState = BRIDGE_BOT_UNCONFIGURED;

#define B(s) (1u << (s))
static const uint16_t kAllowed[9] = {
  /* UNCONFIGURED   */ B(BRIDGE_BOT_IDLE),
  /* IDLE           */ B(BRIDGE_BOT_DATA_OUT) | B(BRIDGE_BOT_EXECUTE) | B(BRIDGE_BOT_HALTED) | B(BRIDGE_BOT_UNCONFIGURED) | B(BRIDGE_BOT_RESET_RECOVERY),
  /* DATA_OUT       */ B(BRIDGE_BOT_EXECUTE) | B(BRIDGE_BOT_STATUS) | B(BRIDGE_BOT_HALTED) | B(BRIDGE_BOT_UNCONFIGURED) | B(BRIDGE_BOT_RESET_RECOVERY),
  /* EXECUTE        */ B(BRIDGE_BOT_DATA_IN) | B(BRIDGE_BOT_STATUS) | B(BRIDGE_BOT_ABORTING),
  /* ABORTING       */ B(BRIDGE_BOT_STATUS) | B(BRIDGE_BOT_RESET_RECOVERY) | B(BRIDGE_BOT_UNCONFIGURED),
  /* DATA_IN        */ B(BRIDGE_BOT_STATUS) | B(BRIDGE_BOT_HALTED) | B(BRIDGE_BOT_UNCONFIGURED) | B(BRIDGE_BOT_RESET_RECOVERY),
  /* STATUS         */ B(BRIDGE_BOT_IDLE) | B(BRIDGE_BOT_HALTED) | B(BRIDGE_BOT_UNCONFIGURED) | B(BRIDGE_BOT_RESET_RECOVERY),
  /* HALTED         */ B(BRIDGE_BOT_RESET_RECOVERY) | B(BRIDGE_BOT_UNCONFIGURED),
  /* RESET_RECOVERY */ B(BRIDGE_BOT_IDLE) | B(BRIDGE_BOT_UNCONFIGURED),
};

static const char *botName(BridgeBotState s)
{
  static const char *const names[9] = {
    "UNCONFIGURED", "IDLE", "DATA_OUT", "EXECUTE", "ABORTING",
    "DATA_IN", "STATUS", "HALTED", "RESET_RECOVERY"
  };
  return ((unsigned)s < 9) ? names[s] : "?";
}

static const char *abortName(BridgeAbortReason r)
{
  static const char *const names[7] = {
    "none", "host_reset", "usb_unconfigured", "usb_suspend", "deadline", "watchdog", "overrun"
  };
  return ((unsigned)r < 7) ? names[r] : "?";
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
  else if (to == BRIDGE_BOT_RESET_RECOVERY)
    logmsg("ChopWerk bridge BOT: RESET_RECOVERY entered from ", botName(from), ": ", why);
  else if (from == BRIDGE_BOT_RESET_RECOVERY)
    logmsg("ChopWerk bridge BOT: RESET_RECOVERY left to ", botName(to), ": ", why);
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

// Counters reported by GET BUS STATUS. The yield count stays 0 until the
// polite select exists (step 3).
static uint32_t g_yieldCount = 0;

static uint8_t g_cbw[64] __attribute__((aligned(4)));
static uint8_t g_csw[16] __attribute__((aligned(4)));

static uint32_t g_loopGen = 0;
static BridgeAbortReason g_abortReason = BRIDGE_ABORT_NONE;

static uint32_t le32(const uint8_t *p)
{
  return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void putLe32(uint8_t *p, uint32_t v)
{
  p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24;
}

static void fillSense(uint8_t key, uint8_t asc, uint8_t ascq)
{
  uint8_t *d = scsiDev.data;
  memset(d, 0, 18);
  d[0] = 0x70;
  d[2] = key;
  d[7] = 10;
  d[12] = asc;
  d[13] = ascq;
}

// Fail the current command: CSW failed, full residue, pending sense for its target
static void botFail(uint8_t ascq)
{
  cmd.status = CSW_STATUS_FAILED;
  cmd.residue = cmd.length;
  cmd.inCount = 0;
  g_senseAscq[cmd.lun & 7] = ascq;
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
    default:
      return ASCQ_ABORTED_BY_HOST;
  }
}

// Step 2: no SCSI command ever runs, so there is nothing on the bus to unwind.
// Step 3 puts the ATN / MESSAGE OUT ABORT / bus-free sequence (design 4.6) here.
static void botUnwindScsi(void)
{
}

// EXECUTE for step 2. No SCSI bus activity at all.
static void botExecute(void)
{
  uint8_t const id = cmd.lun & 7;
  uint8_t const op = cmd.cdb[0];

  cmd.status = CSW_STATUS_GOOD;
  cmd.residue = cmd.length;
  cmd.inCount = 0;

  if (cmd.refused)
  {
    botFail(ASCQ_TOO_LARGE);
    return;
  }

  // Local replies are device to host
  bool const inOk = cmd.dirIn || cmd.length == 0;

  if (op == 0xF0 && inOk)
  {
    // GET BUS STATUS (design F15, 4.7)
    uint8_t *d = scsiDev.data;
    memset(d, 0, 8);
    d[0] = 0; // flags: busy-while-idle and command-active bits come in later steps
    uint32_t rst = scsiHostPhyRstSeenCount();
    d[1] = (rst > 255) ? 255 : rst;
    putLe32(d + 4, g_yieldCount);
    cmd.inCount = (cmd.length < 8) ? cmd.length : 8;
    return;
  }

  if (op == 0x03 && inOk)
  {
    if (g_senseAscq[id] != 0)
    {
      fillSense(SENSE_KEY_ABORTED_COMMAND, SENSE_ASC_BRIDGE, g_senseAscq[id]);
      g_senseAscq[id] = 0;
    }
    else
    {
      // STEP-2-ONLY STUB: with no bridge sense pending, REQUEST SENSE must go
      // to the target on the bus. Step 3 replaces this branch with that; until
      // then answer NO SENSE locally.
      fillSense(0x00, 0x00, 0x00);
    }
    cmd.inCount = (cmd.length < 18) ? cmd.length : 18;
    return;
  }

  // STEP-2 BEHAVIOUR: everything else, including any command addressed to the
  // bridge's own ID, fails without touching the bus. Host data, if any, was
  // already received and is discarded.
  botFail(ASCQ_NOT_ALLOWED);
}

// ---------------------------------------------------------------------------
// BOT steps. Each returns true if it made progress (so the caller loops).
// ---------------------------------------------------------------------------

// Arm a transfer; a refusal by the stack halts the endpoints.
static bool botArm(int ep, void *buf, uint16_t len)
{
  BridgeUsbResult r = bridgeUsbArm(ep, buf, len, g_loopGen);
  if (r == BRIDGE_USB_FAIL)
  {
    botGo(BRIDGE_BOT_HALTED, "usb stack refused to arm a transfer");
    return true;
  }
  return r == BRIDGE_USB_OK;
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
    g_senseAscq[lun] = 0;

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

  // The stack has reset or stalled our endpoints since we last looked:
  // everything we believed armed is gone.
  uint32_t gen = bridgeUsbGeneration();
  if (gen != g_loopGen)
  {
    g_loopGen = gen;
    bridgeUsbDropArmed();
    return true;
  }

  BridgeAbortReason reason = bridgeUsbAbortTake();
  if (reason != BRIDGE_ABORT_NONE)
  {
    if (st == BRIDGE_BOT_EXECUTE)
    {
      g_abortReason = reason;
      return botGo(BRIDGE_BOT_ABORTING, abortName(reason));
    }
    dbgmsg("ChopWerk bridge: abort request '", abortName(reason), "' with no command running");
  }

  bool const configured = bridgeUsbConfigured();
  if (!configured && st != BRIDGE_BOT_ABORTING)
  {
    if (st == BRIDGE_BOT_UNCONFIGURED)
      return false;
    if (st == BRIDGE_BOT_EXECUTE)
    {
      g_abortReason = BRIDGE_ABORT_USB_UNCONFIGURED;
      return botGo(BRIDGE_BOT_ABORTING, "usb deconfigured");
    }
    return botGo(BRIDGE_BOT_UNCONFIGURED, "usb deconfigured");
  }
  if (configured && st == BRIDGE_BOT_UNCONFIGURED)
    return botGo(BRIDGE_BOT_IDLE, "usb configured");

  uint32_t const in = bridgeUsbInputs();

  if (configured && (in & BRIDGE_IN_BOT_RESET) && st != BRIDGE_BOT_ABORTING)
  {
    if (st == BRIDGE_BOT_EXECUTE)
    {
      g_abortReason = BRIDGE_ABORT_HOST_RESET;
      return botGo(BRIDGE_BOT_ABORTING, "bulk-only reset");
    }
    if (st == BRIDGE_BOT_RESET_RECOVERY)
    {
      bridgeUsbInputsClear(BRIDGE_IN_BOT_RESET);
      logmsg("ChopWerk bridge BOT: Bulk-Only Reset again during RESET_RECOVERY, waiting for clear-halts");
      return true;
    }
    // State first, flag second: the clear-halt callback re-stalls an endpoint
    // when it sees HALTED with no reset flag, so the flag must outlive HALTED.
    botGo(BRIDGE_BOT_RESET_RECOVERY, "bulk-only reset");
    bridgeUsbInputsClear(BRIDGE_IN_BOT_RESET);
    return true;
  }

  uint32_t const cleared = in & (BRIDGE_IN_OUT_CLEARED | BRIDGE_IN_IN_CLEARED);
  if (cleared && st != BRIDGE_BOT_RESET_RECOVERY && st != BRIDGE_BOT_ABORTING)
  {
    bridgeUsbInputsClear(cleared);
    if (st == BRIDGE_BOT_HALTED)
      return true; // the callback has already stalled the endpoint again
    bool const armedClear = ((cleared & BRIDGE_IN_OUT_CLEARED) && bridgeUsbArmed(BRIDGE_EP_OUT)) ||
                            ((cleared & BRIDGE_IN_IN_CLEARED) && bridgeUsbArmed(BRIDGE_EP_IN));
    if (armedClear)
      return botGo(BRIDGE_BOT_HALTED, "clear-halt on an armed endpoint without a Bulk-Only Reset");
    dbgmsg("ChopWerk bridge BOT: clear-halt ignored in ", botName(st));
    return true;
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
      botExecute();
      if (cmd.dirIn && cmd.length > 0)
      {
        cmd.inSent = 0;
        cmd.inStep = (cmd.inCount > 0) ? STEP_DATA : STEP_ZLP;
        return botGo(BRIDGE_BOT_DATA_IN, "reply ready");
      }
      return botGo(BRIDGE_BOT_STATUS, "no data to send");

    case BRIDGE_BOT_ABORTING:
      botUnwindScsi();
      if (!configured)
        return botGo(BRIDGE_BOT_UNCONFIGURED, "abort: usb deconfigured");
      if (in & BRIDGE_IN_BOT_RESET)
      {
        bridgeUsbInputsClear(BRIDGE_IN_BOT_RESET);
        return botGo(BRIDGE_BOT_RESET_RECOVERY, "abort: bulk-only reset");
      }
      botFail(abortAscq(g_abortReason));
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
      // Keep both endpoints stalled until a Bulk-Only Reset arrives. The state
      // is the only memory: stalled-ness is read back from the stack, so a
      // stall that had to be postponed is simply retried on the next pass.
      return bridgeUsbEnsureStalled(g_loopGen);

    case BRIDGE_BOT_RESET_RECOVERY:
      if ((in & (BRIDGE_IN_OUT_CLEARED | BRIDGE_IN_IN_CLEARED)) == (BRIDGE_IN_OUT_CLEARED | BRIDGE_IN_IN_CLEARED))
      {
        bridgeUsbInputsClear(BRIDGE_IN_OUT_CLEARED | BRIDGE_IN_IN_CLEARED);
        botUnwindScsi();
        return botGo(BRIDGE_BOT_IDLE, "both endpoints cleared");
      }
      return false;
  }
  return false;
}

static void botPoll(void)
{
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
  }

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
