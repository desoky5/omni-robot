/**
 * @file comms.h
 * @brief Commands from the Pi, feedback to the Pi, and the safety timeouts (owner: Omar).
 *
 * The robot drives only after a HELLO with the right version. CMD_STOP, or
 * losing the link, needs a new HELLO before it drives again.
 */
#ifndef COMMS_H
#define COMMS_H
#include <stdbool.h>

#define COMMS_CMD_TIMEOUT_MS   200u   /* no speed command: stop the motors */
#define COMMS_LINK_TIMEOUT_MS 1000u   /* no valid frame at all: go silent */
#define COMMS_FEEDBACK_MS       10u   /* 100 Hz */
#define COMMS_STATUS_MS       1000u

/* STATUS flags */
#define COMMS_FLAG_STOPPED  0x01u     /* CMD_STOP received, needs HELLO */
#define COMMS_FLAG_TIMEOUT  0x02u     /* no speed command for 200 ms */

/** Call once after wheel_control_init(). */
bool comms_init(void);
/** Call every main loop. Never blocks. */
void comms_poll(void);
#endif
