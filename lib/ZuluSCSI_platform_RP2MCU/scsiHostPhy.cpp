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

#include "scsiHostPhy.h"
#include "ZuluSCSI_platform.h"
#include "ZuluSCSI_log.h"
#include "ZuluSCSI_log_trace.h"
#include "scsi_accel_host.h"
#include <assert.h>
#include <string.h>
#ifdef CHOPWERK_BRIDGE
#include <hardware/sync.h>
#include <pico/time.h>
#endif

#include <scsi2sd.h>
extern "C" {
#include <scsi.h>
}

volatile int g_scsiHostPhyReset;
int g_scsiHostBusWidth;
static uint32_t g_scsiHostPhyResetCount;

uint32_t scsiHostPhyResetCount(void)
{
    return g_scsiHostPhyResetCount;
}

#ifndef PLATFORM_HAS_INITIATOR_MODE

// Dummy functions for platforms without hardware support for
// SCSI initiator mode.
void scsiHostPhyReset(void) {}
bool scsiHostPhySelect(int target_id) { return false; }
int scsiHostPhyGetPhase() { return 0; }
bool scsiHostRequestWaiting() { return false; }
uint32_t scsiHostWrite(const uint8_t *data, uint32_t count) { return 0; }
uint32_t scsiHostRead(uint8_t *data, uint32_t count) { return 0; }
uint32_t scsiHostReadMessageByteWithATN(uint8_t *data) { return 0; }
void scsiHostPhyRelease();
int scsiHostPhyMaxSyncOffset() { return 0; }
void scsiHostPhySetSyncAgreement(int target_id, int syncPeriod, int syncOffset) {}

#else

// Synchronous transfer agreements negotiated with each target.
// Bus reset returns all targets to asynchronous mode.
static struct {
    uint8_t period;
    uint8_t offset;
} g_scsiHostSyncAgreement[S2S_MAX_TARGETS];

// With synchronous transfers, the bus has to be idle this long before checking
// for bus free, see scsiHostPhyGetPhase().
#define SCSIHOST_SYNC_BUS_FREE_CHECK_US 500000

// Last time the target was seen on line, for detecting bus free
static absolute_time_t g_scsiHostLastOnlineTime;

// Does the currently selected target use synchronous data phases?
static bool g_scsiHostSyncActive;

// Target that is currently selected, -1 if none
static int g_scsiHostSelectedTarget = -1;

static void scsiHostSyncStop()
{
    g_scsiHostSyncActive = false;
    scsi_accel_host_set_sync_mode(0, 0);
}

// In synchronous mode, the target can send REQ pulses as soon as it enters a data phase.
// Restart REQ capture before negating ACK on each asynchronous transfer, so that pulses
// in the following phase are not missed, and those from this transfer are discarded.
static inline void scsiHostSyncRearm()
{
    if (g_scsiHostSyncActive)
    {
        scsi_accel_host_sync_arm();
    }
}

#ifdef CHOPWERK_BRIDGE
// Same as scsiHostPhyReset() but never drives the RST line, for ChopWerk bridge mode.
void scsiHostPhyInitNoReset(void)
{
    SCSI_RELEASE_OUTPUTS();
    SCSI_ENABLE_INITIATOR();

    g_scsiHostSyncActive = false;
    g_scsiHostSelectedTarget = -1;
    memset(g_scsiHostSyncAgreement, 0, sizeof(g_scsiHostSyncAgreement));
    scsi_accel_host_init();

    g_scsiHostPhyReset = false;
}

// Count RST assertions seen on SCSI_IN_RST (falling edge, still asserted 2 us later).
static volatile uint32_t g_scsiHostRstSeenCount;

static void scsiHostRstIRQ(void)
{
    if (gpio_get_irq_event_mask(SCSI_IN_RST) & GPIO_IRQ_EDGE_FALL)
    {
        gpio_acknowledge_irq(SCSI_IN_RST, GPIO_IRQ_EDGE_FALL);
        // A real RST lasts at least 25 us. Count the edge only if the line is
        // still asserted shortly after it, so that a glitch does not end a
        // connection (see bridgeWaitReq).
        busy_wait_us(2);
        if (SCSI_IN(RST))
            g_scsiHostRstSeenCount++;
    }
}

void scsiHostPhyRstObserveInit(void)
{
    static bool initialized = false;
    if (initialized)
        return;
    initialized = true;

    gpio_add_raw_irq_handler(SCSI_IN_RST, scsiHostRstIRQ);
    gpio_set_irq_enabled(SCSI_IN_RST, GPIO_IRQ_EDGE_FALL, true);
    irq_set_enabled(IO_IRQ_BANK0, true);
}

uint32_t scsiHostPhyRstSeenCount(void)
{
    return g_scsiHostRstSeenCount;
}
#endif // CHOPWERK_BRIDGE

// Release bus and pulse RST signal, initialize PHY to host mode.
void scsiHostPhyReset(void)
{
#ifdef CHOPWERK_BRIDGE
    // A ChopWerk bridge build never drives RST, whoever calls this
    logmsg("RST suppressed in ChopWerk bridge build");
    scsiHostPhyInitNoReset();
#else
    SCSI_RELEASE_OUTPUTS();
    SCSI_ENABLE_INITIATOR();

    g_scsiHostSyncActive = false;
    g_scsiHostSelectedTarget = -1;
    memset(g_scsiHostSyncAgreement, 0, sizeof(g_scsiHostSyncAgreement));
    scsi_accel_host_init();

    SCSI_OUT(RST, 1);
    delay(2);
    SCSI_OUT(RST, 0);
    delay(250);
    g_scsiHostPhyReset = false;
    g_scsiHostPhyResetCount++;
#endif
}

// Select a device and an initiator, ids 0-7.
// Returns true if the target answers to selection request.
bool scsiHostPhySelect(int target_id, uint8_t initiator_id)
{
    // Command phase always happens in 8-bit mode
    scsiHostSetBusWidth(0);
    scsiHostSyncStop();

    // We can't write individual data bus bits, so use a bit modified
    // arbitration scheme. We always yield to any other initiator on
    // the bus.
    scsiLogInitiatorPhaseChange(BUS_BUSY);
    SCSI_OUT(BSY, 1);
    for (int wait = 0; wait < 10; wait++)
    {
        delayMicroseconds(1);
#ifdef ZULUSCSI_WIDE
        if (SCSI_IN_DATA() == 0)
        {
#else
        if (SCSI_IN_DATA() != 0)
        {
#endif
            dbgmsg("scsiHostPhySelect: bus is busy");
            scsiLogInitiatorPhaseChange(BUS_FREE);
            SCSI_RELEASE_OUTPUTS();
            return false;
        }
    }

    // Selection phase
    scsiLogInitiatorPhaseChange(SELECTION);
    dbgmsg("------ SELECTING ", target_id, " with initiator ID ", (int)initiator_id);
    SCSI_OUT(SEL, 1);
    delayMicroseconds(5);
    SCSI_OUT_DATA((1 << target_id) | (1 << initiator_id));
    delayMicroseconds(5);
    SCSI_OUT(BSY, 0);

    // Wait for target to respond
    for (int wait = 0; wait < 2500; wait++)
    {
        delayMicroseconds(100);
        if (SCSI_IN(BSY))
        {
            break;
        }
    }

    if (!SCSI_IN(BSY))
    {
        // No response
        SCSI_RELEASE_OUTPUTS();
        return false;
    }

    // We need to assert OUT_BSY to enable IO buffer U105 to read status signals.
    SCSI_RELEASE_DATA_REQ();
    SCSI_OUT(BSY, 1);
    SCSI_OUT(SEL, 0);
    g_scsiHostLastOnlineTime = get_absolute_time();
    g_scsiHostSelectedTarget = target_id;

    // Data phases with this target use the negotiated transfer agreement.
    // A data phase can only follow some other phase, and REQ capture is
    // started at the end of each asynchronous transfer.
    if (target_id >= 0 && target_id < S2S_MAX_TARGETS && g_scsiHostSyncAgreement[target_id].offset > 0)
    {
        scsi_accel_host_set_sync_mode(g_scsiHostSyncAgreement[target_id].period,
                                      g_scsiHostSyncAgreement[target_id].offset);
        g_scsiHostSyncActive = true;
    }

    return true;
}

void scsiHostPhySetATN(bool atn)
{
    SCSI_OUT(ATN, atn);
}

int scsiHostPhyMaxSyncOffset()
{
    return SCSI_HOST_MAX_SYNC_OFFSET;
}

void scsiHostPhySetSyncAgreement(int target_id, int syncPeriod, int syncOffset)
{
    if (target_id < 0 || target_id >= S2S_MAX_TARGETS) return;

    if (syncPeriod <= 0 || syncPeriod > 255 || syncOffset <= 0)
    {
        syncPeriod = 0;
        syncOffset = 0;
    }
    else if (syncOffset > SCSI_HOST_MAX_SYNC_OFFSET)
    {
        syncOffset = SCSI_HOST_MAX_SYNC_OFFSET;
    }

    g_scsiHostSyncAgreement[target_id].period = syncPeriod;
    g_scsiHostSyncAgreement[target_id].offset = syncOffset;

    // An agreement made by messages while the target is selected applies to
    // the data phases of the same connection. REQ capture is started by the
    // asynchronous transfer of the last message byte.
    if (target_id == g_scsiHostSelectedTarget)
    {
        if (syncOffset > 0)
        {
            scsi_accel_host_set_sync_mode(syncPeriod, syncOffset);
            g_scsiHostSyncActive = true;
        }
        else
        {
            scsiHostSyncStop();
        }
    }
}

void scsiHostSetBusWidth(int busWidth)
{
#ifdef ZULUSCSI_WIDE
    g_scsiHostBusWidth = busWidth;
#else
    assert(busWidth == 0);
#endif
}

// Read the current communication phase as signaled by the target
int scsiHostPhyGetPhase()
{
    if (g_scsiHostPhyReset)
    {
        // Reset request from watchdog timer
        scsiHostPhyRelease();
        return BUS_FREE;
    }

    // In synchronous data phases REQ is a short pulse, and once the target has sent
    // REQ/ACK offset pulses it keeps REQ negated until it gets ACKs. Pulses that have
    // been captured but not yet processed count as REQ being asserted.
    //
    // REQ must be checked before the phase signals are read. The target changes
    // them before asserting REQ and keeps them until it gets an ACK, so after REQ
    // they are stable. Otherwise a REQ pulse that comes after reading them would
    // confirm signals read in the middle of a phase change, such as C/D already
    // negated and I/O not yet asserted between COMMAND and DATA IN, read as DATA OUT.
    bool req_in = SCSI_IN(REQ);
    if (!req_in && g_scsiHostSyncActive && scsi_accel_host_sync_req_pending())
    {
        req_in = true;
    }

    int phase = 0;
    if (SCSI_IN(CD)) phase |= __scsiphase_cd;
    if (SCSI_IN(IO)) phase |= __scsiphase_io;
    if (SCSI_IN(MSG)) phase |= __scsiphase_msg;

    if (phase == 0 && req_in && g_scsiHostSyncActive)
    {
        // Target is clearly still on line in DATA OUT phase.
        // Avoid the BSY check below, as disabling the status input buffer
        // could make the REQ capture miss or double count pulses.
        g_scsiHostLastOnlineTime = get_absolute_time();
    }
    else if (phase == 0 && absolute_time_diff_us(g_scsiHostLastOnlineTime, get_absolute_time()) >
                           (g_scsiHostSyncActive ? SCSIHOST_SYNC_BUS_FREE_CHECK_US : 100))
    {
        // Disabling the status input buffer makes REQ read as asserted, which the
        // REQ capture would count as a synchronous REQ pulse. That made the target
        // seem to be in DATA OUT phase while it was still processing a command.
        // Pause the capture until the buffer is enabled again.
        //
        // REQ pulses that the target sends during the pause are lost, and the
        // transfer would then hang. With synchronous transfers the check is only
        // done after the bus has been idle for long, so that it does not happen
        // while the target is processing a command or seeking.
        bool syncPaused = g_scsiHostSyncActive && scsi_accel_host_sync_pause();

        // Disable OUT_BSY for a short time to see if the target is still on line
        SCSI_OUT(BSY, 0);
        delayMicroseconds(1);

        if (!SCSI_IN(BSY))
        {
            scsiLogInitiatorPhaseChange(BUS_FREE);
            return BUS_FREE;
        }

        // Still online, re-enable OUT_BSY to enable IO buffers
        SCSI_OUT(BSY, 1);
        g_scsiHostLastOnlineTime = get_absolute_time();

        if (syncPaused)
        {
            delayMicroseconds(1);
            scsi_accel_host_sync_resume();
        }
    }
    else if (phase != 0)
    {
        g_scsiHostLastOnlineTime = get_absolute_time();
    }

    if (!req_in)
    {
        // Don't act on phase changes until target asserts request signal.
        // This filters out any spurious changes on control signals.
        return BUS_BUSY;
    }
    else
    {
        scsiLogInitiatorPhaseChange(phase);
        return phase;
    }
}

bool scsiHostRequestWaiting()
{
    return SCSI_IN(REQ) || (g_scsiHostSyncActive && scsi_accel_host_sync_req_pending());
}

// Blocking data transfer
#define SCSIHOST_WAIT_ACTIVE(pin) \
  if (!SCSI_IN(pin)) { \
    if (!SCSI_IN(pin)) { \
      while(!SCSI_IN(pin) && !g_scsiHostPhyReset); \
    } \
  }

#define SCSIHOST_WAIT_INACTIVE(pin) \
  if (SCSI_IN(pin)) { \
    if (SCSI_IN(pin)) { \
      while(SCSI_IN(pin) && !g_scsiHostPhyReset); \
    } \
  }

// Write one byte to SCSI target using the handshake mechanism
static inline void scsiHostWriteOneByte(uint8_t value)
{
    SCSIHOST_WAIT_ACTIVE(REQ);
    SCSI_OUT_DATA(value);
    delay_100ns(); // DB setup time before ACK
    SCSI_OUT(ACK, 1);
    SCSIHOST_WAIT_INACTIVE(REQ);
    SCSI_RELEASE_DATA_REQ();
    scsiHostSyncRearm();
    SCSI_OUT(ACK, 0);
}

// Read one byte from SCSI target using the handshake mechanism.
static inline uint8_t scsiHostReadOneByte(int* parityError)
{
    SCSIHOST_WAIT_ACTIVE(REQ);
    uint32_t r = SCSI_IN_DATA();
    SCSI_OUT(ACK, 1);
    SCSIHOST_WAIT_INACTIVE(REQ);
    scsiHostSyncRearm();
    SCSI_OUT(ACK, 0);

#ifdef ZULUSCSI_WIDE // wide keeps data signals inverted
    if (parityError && !scsi_check_parity(~r))
#else
    if (parityError && !scsi_check_parity(r))
#endif
    {

        logmsg("Parity error in scsiReadOneByte(): ", (uint32_t)r);
        *parityError = 1;
    }

    return (uint8_t)r;
}

#ifdef ZULUSCSI_WIDE
static inline void scsiHostWriteOneWord(uint16_t value)
{
    SCSIHOST_WAIT_ACTIVE(REQ);
    SCSI_OUT_DATA(value);
    delay_100ns(); // DB setup time before ACK
    SCSI_OUT(ACK, 1);
    SCSIHOST_WAIT_INACTIVE(REQ);
    SCSI_RELEASE_DATA_REQ();
    scsiHostSyncRearm();
    SCSI_OUT(ACK, 0);
}

// Read one byte from SCSI target using the handshake mechanism.
static inline uint16_t scsiHostReadOneWord(int* parityError)
{
    SCSIHOST_WAIT_ACTIVE(REQ);
    uint32_t r = SCSI_IN_DATA();
    SCSI_OUT(ACK, 1);
    SCSIHOST_WAIT_INACTIVE(REQ);
    scsiHostSyncRearm();
    SCSI_OUT(ACK, 0);

    if (parityError && !scsi_check_parity_16bit(~r))
    {
        logmsg("Parity error in scsiHostReadOneWord(): ", (uint32_t)r);
        *parityError = 1;
    }

    return (uint16_t)r;
}
#endif

uint32_t scsiHostWrite(const uint8_t *data, uint32_t count)
{
    scsiLogDataOut(data, count);

    int cd_start = SCSI_IN(CD);
    int msg_start = SCSI_IN(MSG);

    if (g_scsiHostSyncActive && !SCSI_IN(IO) && !cd_start && !msg_start)
    {
        // Synchronous DATA OUT phase
        uint32_t sent = scsi_accel_host_sync_write(data, count, g_scsiHostBusWidth, &g_scsiHostPhyReset);
        if (sent < count)
        {
            logmsg("scsiHostWrite: sent ", (int)sent, " bytes, expected ", (int)count);
        }
        return sent;
    }

    for (uint32_t i = 0; i < count; i++)
    {
        while (!SCSI_IN(REQ))
        {
            if (g_scsiHostPhyReset || SCSI_IN(IO) || SCSI_IN(CD) != cd_start || SCSI_IN(MSG) != msg_start)
            {
                // Target switched out of DATA_OUT mode
                logmsg("scsiHostWrite: sent ", (int)i, " bytes, expected ", (int)count);
                return i;
            }
        }

        if (g_scsiHostBusWidth == 0)
        {
            scsiHostWriteOneByte(data[i]);
        }
#ifdef ZULUSCSI_WIDE
        else if (g_scsiHostBusWidth == 1)
        {
            uint16_t word = data[i++];
            if (i < count) word |= (uint16_t)data[i] << 8;
            scsiHostWriteOneWord(word);
        }
#endif
        else
        {
            logmsg("Invalid bus width ", g_scsiHostBusWidth);
            return 0;
        }
    }

    return count;
}

uint32_t scsiHostRead(uint8_t *data, uint32_t count)
{
    int parityErrorValue = 0;
    int* parityError = nullptr;
    if (g_scsi_settings.getSystem()->initiatorParity)
    {
        parityError = &parityErrorValue;
    }
    uint32_t fullcount = count;

    int cd_start = SCSI_IN(CD);
    int msg_start = SCSI_IN(MSG);

    if (g_scsiHostSyncActive && SCSI_IN(IO) && !cd_start && !msg_start)
    {
        // Synchronous DATA IN phase
        count = scsi_accel_host_sync_read(data, count, parityError, g_scsiHostBusWidth, &g_scsiHostPhyReset);
    }
    else if (!g_scsiHostSyncActive && (count & 1) == 0 && ((uint32_t)data & 1) == 0)
    {
        // Even number of bytes, use accelerated routine.
        // Not used when synchronous mode is active, because the PIO negates ACK
        // on the last byte before REQ capture could be restarted.
        count = scsi_accel_host_read(data, count, parityError, g_scsiHostBusWidth, &g_scsiHostPhyReset);
    }
    else
    {
        for (uint32_t i = 0; i < count; i++)
        {
            uint32_t start = millis();
            while (!SCSI_IN(REQ) && (millis() - start) < 10000)
            {
                // Wait for REQ asserted
            }

            int io = SCSI_IN(IO);
            int cd = SCSI_IN(CD);
            int msg = SCSI_IN(MSG);

            if (g_scsiHostPhyReset)
            {
                dbgmsg("sciHostRead: aborting due to reset request");
                count = i;
                break;
            }
            else if (!io || cd != cd_start || msg != msg_start)
            {
                dbgmsg("scsiHostRead: aborting because target switched transfer phase (IO: ", io, ", CD: ", cd, ", MSG: ", msg, ")");
                count = i;
                break;
            }

            if (g_scsiHostBusWidth == 0)
            {
                data[i] = scsiHostReadOneByte(parityError);
            }
#ifdef ZULUSCSI_WIDE
            else if (g_scsiHostBusWidth == 1)
            {
                uint16_t word = scsiHostReadOneWord(parityError);
                data[i++] = word & 0xFF;
                if (i < count) data[i] = word >> 8;
            }
#endif
            else
            {
                logmsg("Invalid bus width ", g_scsiHostBusWidth);
                return 0;
            }
        }
    }

    scsiLogDataIn(data, count);

    if (g_scsiHostPhyReset || (parityError && *parityError))
    {
        return 0;
    }
    else
    {
        if (count < fullcount)
        {
            logmsg("scsiHostRead: received ", (int)count, " bytes, expected ", (int)fullcount);
        }

        return count;
    }
}

uint32_t scsiHostReadMessageByteWithATN(uint8_t *data)
{
    uint32_t start = millis();
    while (!SCSI_IN(REQ) && !g_scsiHostPhyReset && (millis() - start) < 10000)
    {
        // Wait for REQ asserted
    }

    if (g_scsiHostPhyReset || !SCSI_IN(REQ) || !SCSI_IN(IO) || !SCSI_IN(CD) || !SCSI_IN(MSG))
    {
        logmsg("scsiHostReadMessageByteWithATN: target left MESSAGE IN phase");
        return 0;
    }

    uint32_t r = SCSI_IN_DATA();
    SCSI_OUT(ACK, 1);
    SCSI_OUT(ATN, 1);
    SCSIHOST_WAIT_INACTIVE(REQ);
    scsiHostSyncRearm();
    SCSI_OUT(ACK, 0);

    *data = (uint8_t)r;
    scsiLogDataIn(data, 1);
    return 1;
}

// Release bus signals and expect the target to do the same.
// Cycles ACK in case target still holds BSY and REQ.
void scsiHostWaitBusFree()
{
    // Any extra bytes below are transferred with the asynchronous handshake
    scsiHostSyncStop();
    SCSI_RELEASE_OUTPUTS();

    sleep_us(2);

    // Wait for the target to release BSY signal.
    // If the target is expecting more data, transfer dummy bytes.
    // This happens for some reason with READ6 command on IBM H3171-S2.
    // A dead target holds BSY and REQ forever, so both loops need the deadline
    // and the watchdog reset request or the drain below never returns.
    uint32_t start = millis();
    int extra_bytes = 0;
    while (SCSI_IN(BSY) && !g_scsiHostPhyReset)
    {
        platform_poll();

        if (SCSI_IN(REQ))
        {
            // Target is expecting something more
            // Transfer dummy bytes
             SCSI_OUT(BSY, 1);
             sleep_us(1);

             while (SCSI_IN(REQ) && !g_scsiHostPhyReset &&
                    (uint32_t)(millis() - start) <= 10000)
             {
                scsiHostReadOneByte(nullptr);
                extra_bytes++;
                sleep_us(1);
             }

             SCSI_OUT(BSY, 0);
             sleep_us(1);
        }

        if ((uint32_t)(millis() - start) > 10000)
        {
            logmsg("Target is holding BSY for unexpectedly long, running reset.");
            scsiHostPhyReset();
            break;
        }
    }

    if (extra_bytes > 0)
    {
        dbgmsg("---- Target requested ", extra_bytes, " extra bytes after command complete");
    }

    scsiHostPhyRelease();
}

// Release all bus signals
void scsiHostPhyRelease()
{
    scsiLogInitiatorPhaseChange(BUS_FREE);
    scsiHostSyncStop();
    g_scsiHostSelectedTarget = -1;
    SCSI_RELEASE_OUTPUTS();
}

#ifdef CHOPWERK_BRIDGE
// ---------------------------------------------------------------------------
// ChopWerk bridge: polite select and byte-wise asynchronous handshake.
// Plain GPIO only. scsiHostPhyInitNoReset() leaves every SCSI pin as a SIO
// GPIO, the PIO state machines stopped and g_scsi_host_state IDLE
// (scsi_accel_host_init), which is the state the stock byte loop runs in.
// Nothing here calls scsi_accel_*, and nothing drives RST.
// ---------------------------------------------------------------------------

static uint32_t g_bridgeIrqOffMaxUs;
static uint64_t g_bridgeLastFeedUs;
// RST count at the start of the current select. A different count later means
// the bus was reset during the connection.
static uint32_t g_bridgeRstAtSelect;

uint32_t scsiHostPhyBridgeIrqOffMaxUs(void)
{
    return g_bridgeIrqOffMaxUs;
}

// Driving BSY enables the status input buffer. While that buffer is disabled
// REQ reads as asserted (see scsiHostPhyGetPhase), so nothing may read REQ or
// the phase lines until the buffer has settled. Releasing BSY turns the same
// pins back to reading BSY and SEL, which needs the same time.
#define BRIDGE_BSY_SETTLE_US 2

void scsiHostPhyBridgeRelease(void)
{
    SCSI_RELEASE_OUTPUTS();
    busy_wait_us(BRIDGE_BSY_SETTLE_US);
}

void scsiHostPhyBridgeDriveBsy(void)
{
    SCSI_OUT(BSY, 1);
    busy_wait_us(BRIDGE_BSY_SETTLE_US);
}

bool scsiHostPhyBridgeBsyAsserted(void)
{
    return SCSI_IN(BSY) && SCSI_IN(BSY);
}

bool scsiHostPhyBridgeRstSinceSelect(void)
{
    return g_scsiHostRstSeenCount != g_bridgeRstAtSelect;
}

static inline int bridgePhaseNow(void)
{
    int phase = 0;
    if (SCSI_IN(CD)) phase |= 2;
    if (SCSI_IN(IO)) phase |= 4;
    if (SCSI_IN(MSG)) phase |= 1;
    return phase;
}

BridgeSelectResult scsiHostPhySelectPolite(uint8_t target_id, uint8_t initiator_id)
{
    static bool selfTestLogged = false;
    uint32_t const idmask = (1u << target_id) | (1u << initiator_id);
    bool busy = false;
    bool yielded = false;
    bool selfTestFailed = false;
    uint32_t yieldWhy = 0, yieldData = 0;
    int yieldAt = 0;

    g_bridgeRstAtSelect = g_scsiHostRstSeenCount;

    // Step 1: nothing driven (defensive; also makes the BSY / SEL pins read BSY / SEL)
    SCSI_RELEASE_OUTPUTS();

    // Steps 2-5: no logging from here to restore_interrupts()
    uint32_t irq = save_and_disable_interrupts();
    uint32_t t0 = time_us_32();

    // Step 3: bus free for 20 us. The last sample is immediately followed by the BSY assertion.
    for (int i = 0; ; i++)
    {
        if (SCSI_IN(BSY) || SCSI_IN(SEL))
        {
            busy = true;
            break;
        }
        if (i >= 20) break;
        busy_wait_us(1);
    }

    if (!busy)
    {
        // Step 4: assert BSY and listen. With BSY driven the shared pins read MSG / CD.
        SCSI_OUT(BSY, 1);
        // the status input buffer must settle before REQ and the phase lines are read
        busy_wait_us(BRIDGE_BSY_SETTLE_US);
        for (int i = 0; i < 10; i++)
        {
            uint32_t d = SCSI_IN_DATA();
            uint32_t why = (d != 0 ? 1 : 0) | (SCSI_IN(IO) ? 2 : 0) | (SCSI_IN(CD) ? 4 : 0) |
                           (SCSI_IN(MSG) ? 8 : 0) | (SCSI_IN(REQ) ? 16 : 0);
            if (why != 0)
            {
                yielded = true;
                yieldWhy = why;
                yieldData = d;
                yieldAt = i;
                break;
            }
            if (i < 9) busy_wait_us(1); // no unobserved wait between the last sample and SEL
        }

        if (yielded)
        {
            SCSI_RELEASE_OUTPUTS();
        }
        else
        {
            // Step 5: SEL, ATN, both ID bits, then release BSY
            SCSI_OUT(SEL, 1);
            busy_wait_us(3); // bus clear + bus settle delay (1.2 us) before the ID bits; busy_wait_us(n) guarantees more than n-1 us
            SCSI_OUT(ATN, 1);
            SCSI_OUT_DATA(idmask);
            busy_wait_us(2);
            SCSI_OUT(BSY, 0);
            busy_wait_us(BRIDGE_BSY_SETTLE_US);
            // Step 7: BSY is released, so the shared pin reads SEL, which we assert
            selfTestFailed = !SCSI_IN(SEL);
        }
    }

    uint32_t irqOff = time_us_32() - t0;
    restore_interrupts(irq);

    if (irqOff > g_bridgeIrqOffMaxUs)
        g_bridgeIrqOffMaxUs = irqOff;

    if (busy)
        return BRIDGE_SELECT_BUS_BUSY;
    if (yielded)
    {
        // Which signal made us yield: bit 0 data lines, 1 IO, 2 CD, 3 MSG, 4 REQ
        logmsg("ChopWerk bridge: select yielded at sample ", yieldAt, ": signals ", yieldWhy, " data ", yieldData);
        return BRIDGE_SELECT_YIELDED;
    }

    if (selfTestFailed && !selfTestLogged)
    {
        selfTestLogged = true;
        logmsg("ChopWerk bridge: SEL self-test failed, SEL does not read back asserted after select");
    }

    // Step 6: wait up to 250 ms for the target to assert BSY
    uint64_t start = time_us_64();
    g_bridgeLastFeedUs = start;
    bool answered = false;
    for (;;)
    {
        if (g_scsiHostRstSeenCount != g_bridgeRstAtSelect)
        {
            // Bus reset during selection: let go at once. Reported as nobody answering.
            SCSI_RELEASE_OUTPUTS();
            return BRIDGE_SELECT_TIMEOUT;
        }
        if (SCSI_IN(BSY) && SCSI_IN(BSY))
        {
            answered = true;
            break;
        }
        uint64_t now = time_us_64();
        if (now - start >= 250000)
            break;
        if (now - g_bridgeLastFeedUs >= 1000)
        {
            platform_reset_watchdog();
            g_bridgeLastFeedUs = now;
        }
    }

    if (answered)
    {
        // Release the ID bits, drive BSY (enables the phase inputs), then drop SEL
        SCSI_RELEASE_DATA_REQ();
        scsiHostPhyBridgeDriveBsy();
        SCSI_OUT(SEL, 0);
        return BRIDGE_SELECT_SELECTED;
    }

    // SCSI-2 selection abort: release the data lines, keep SEL for 200 us, look at BSY again
    SCSI_RELEASE_DATA_REQ();
    busy_wait_us(200);
    if (g_scsiHostRstSeenCount != g_bridgeRstAtSelect)
    {
        SCSI_RELEASE_OUTPUTS();
        return BRIDGE_SELECT_TIMEOUT;
    }
    if (scsiHostPhyBridgeBsyAsserted())
    {
        scsiHostPhyBridgeDriveBsy();
        SCSI_OUT(SEL, 0);
        return BRIDGE_SELECT_SELECTED_LATE;
    }
    SCSI_RELEASE_OUTPUTS();
    return BRIDGE_SELECT_TIMEOUT;
}

// Wait for REQ to reach the wanted level. Checks, in this order: RST seen on
// the bus since select (everything is released at once and nothing may be
// driven again), abort word, deadline. BSY stays driven throughout: the board
// never releases it mid-connection to look for the target, because after such
// a release it could not tell the target's BSY from another initiator's. A
// target that has gone is found by the deadline. The watchdog is fed only
// while under the deadline.
static BridgeXferResult bridgeWaitReq(bool want, uint64_t deadlineUs, const volatile uint32_t *abortWord)
{
    uint32_t spins = 0;
    for (;;)
    {
        if (g_scsiHostRstSeenCount != g_bridgeRstAtSelect)
        {
            SCSI_RELEASE_OUTPUTS();
            return BRIDGE_XFER_BUS_FREE;
        }

        if (abortWord && *abortWord != 0)
            return BRIDGE_XFER_ABORTED;

        if ((bool)SCSI_IN(REQ) == want && (bool)SCSI_IN(REQ) == want)
            return BRIDGE_XFER_DONE;

        if ((++spins & 15) == 0)
        {
            uint64_t now = time_us_64();
            if (now >= deadlineUs)
                return BRIDGE_XFER_DEADLINE;
            if (now - g_bridgeLastFeedUs >= 1000)
            {
                platform_reset_watchdog();
                g_bridgeLastFeedUs = now;
            }
        }
    }
}

BridgeXferResult scsiHostPhyBridgeWaitPhase(int *phase, uint64_t deadlineUs, const volatile uint32_t *abortWord)
{
    if (time_us_64() >= deadlineUs)
        return BRIDGE_XFER_DEADLINE;
    BridgeXferResult r = bridgeWaitReq(true, deadlineUs, abortWord);
    if (r != BRIDGE_XFER_DONE)
        return r;
    // REQ asserted: the phase lines are valid and stable now
    *phase = bridgePhaseNow();
    return BRIDGE_XFER_DONE;
}

BridgeXferResult scsiHostPhyBridgeRead(uint8_t *buf, uint32_t max, uint32_t *count, int expectedPhase,
                                       uint64_t deadlineUs, const volatile uint32_t *abortWord,
                                       uint32_t *parityErrors, bool atnBeforeLastAck)
{
    *count = 0;
    for (uint32_t i = 0; i < max; i++)
    {
        if (time_us_64() >= deadlineUs)
            return BRIDGE_XFER_DEADLINE;

        BridgeXferResult r = bridgeWaitReq(true, deadlineUs, abortWord);
        if (r != BRIDGE_XFER_DONE)
            return r;

        if (bridgePhaseNow() != expectedPhase)
            return BRIDGE_XFER_PHASE_CHANGED; // no ACK

        uint32_t d = SCSI_IN_DATA();
        SCSI_OUT(ACK, 1);
        if (atnBeforeLastAck && i + 1 == max)
            SCSI_OUT(ATN, 1);
        buf[i] = (uint8_t)d;
        *count = i + 1;
        if (parityErrors && !scsi_check_parity(d))
            (*parityErrors)++;

        r = bridgeWaitReq(false, deadlineUs, abortWord);
        SCSI_OUT(ACK, 0);
        if (r != BRIDGE_XFER_DONE)
            return r;
    }
    return BRIDGE_XFER_DONE;
}

BridgeXferResult scsiHostPhyBridgeWrite(const uint8_t *buf, uint32_t n, uint32_t *count, int expectedPhase,
                                        uint64_t deadlineUs, const volatile uint32_t *abortWord,
                                        bool releaseAtnBeforeLastAck)
{
    *count = 0;
    for (uint32_t i = 0; i < n; i++)
    {
        if (time_us_64() >= deadlineUs)
            return BRIDGE_XFER_DEADLINE;

        BridgeXferResult r = bridgeWaitReq(true, deadlineUs, abortWord);
        if (r != BRIDGE_XFER_DONE)
            return r;

        if (bridgePhaseNow() != expectedPhase)
            return BRIDGE_XFER_PHASE_CHANGED; // no data driven, no ACK

        SCSI_OUT_DATA(buf[i]);
        delay_100ns(); // DB setup time before ACK
        if (releaseAtnBeforeLastAck && i + 1 == n)
        {
            SCSI_OUT(ATN, 0);
            busy_wait_us(1);
        }
        SCSI_OUT(ACK, 1);
        *count = i + 1;

        r = bridgeWaitReq(false, deadlineUs, abortWord);
        SCSI_RELEASE_DATA_REQ();
        SCSI_OUT(ACK, 0);
        if (r != BRIDGE_XFER_DONE)
            return r;
    }
    return BRIDGE_XFER_DONE;
}
#endif // CHOPWERK_BRIDGE

#endif
