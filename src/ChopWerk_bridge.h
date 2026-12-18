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

// ChopWerk bridge mode: initiator role that never drives SCSI RST.
// Step 1 only observes the bus.

#pragma once

#ifdef CHOPWERK_BRIDGE

// Initialize the initiator PHY without a bus reset and start RST observation
void bridgeInit(void);

// Called from the main loop in place of scsiInitiatorMainLoop()
void bridgeMainLoop(void);

#endif // CHOPWERK_BRIDGE
