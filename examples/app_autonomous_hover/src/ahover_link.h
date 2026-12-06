/**
 * ahover_link.h - App channel command task (STATUS / INSP / LIVE / LAND over
 * Bluetooth LE or USB). See ahover_proto.h for the protocol and
 * tools/ahover_ble.py for the Mac client.
 *
 * The flight does not depend on this link in any way: nothing here is needed
 * for takeoff, the inspection or landing, and losing the link has no effect.
 */
#pragma once

/** Create the task. Called from appInit(). */
void ahoverLinkInit(void);
