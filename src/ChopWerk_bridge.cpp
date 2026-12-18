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
#include "ZuluSCSI_config.h"
#include "ZuluSCSI_log.h"
#include <ZuluSCSI_platform.h>
#include <scsiHostPhy.h>
#include <Arduino.h>

// Runs once per boot. It is called from setup, and again from reinitSCSI()
// when an SD card is mounted or hot-inserted; the later calls must not touch
// the PHY, because a command may be using it.
void bridgeInit(void)
{
  static bool initialised = false;
  if (initialised)
    return;
  initialised = true;

  scsiHostPhyInitNoReset();
  scsiHostPhyRstObserveInit();
  logmsg("ChopWerk bridge: initiator PHY initialised without bus reset");
}

void bridgeMainLoop(void)
{
  static uint32_t last_rst_count = 0;
  static uint32_t last_idle_log = 0;

  // The platform watchdog sets this after 15 s without a feed. No command can
  // be running, so there is nothing to abort: clear it and do not reset the bus.
  if (g_scsiHostPhyReset)
  {
    logmsg("ChopWerk bridge: watchdog abort request ignored (no command running)");
    g_scsiHostPhyReset = false;
  }

  uint32_t rst_count = scsiHostPhyRstSeenCount();
  if (rst_count != last_rst_count)
  {
    last_rst_count = rst_count;
    logmsg("ChopWerk bridge: RST seen on bus, count ", (int)rst_count);
  }

  uint32_t now = millis();
  if ((uint32_t)(now - last_idle_log) >= 10000)
  {
    last_idle_log = now;
    dbgmsg("ChopWerk bridge idle, RST count ", (int)rst_count);
  }
}

#endif // CHOPWERK_BRIDGE
