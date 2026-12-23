#ifndef XDR_CONTROL_LINK_H
#define XDR_CONTROL_LINK_H

#include "comm.h"

#define COMM_HOST_TIMEOUT_MS 1000U

// Owned by main-loop command dispatch. Internal calibration has its own watchdog.
typedef struct {
    uint32_t last_ms;
    ePort port;
    bool active;
} tControlLink;

static inline bool control_owns(const tControlLink *link, ePort port) {
    return link->active && link->port == port;
}

// Expire before accepting another packet, including a late heartbeat.
static inline bool control_expired(tControlLink *link, bool idle, uint32_t now) {
    if (idle) link->active = false;
    if (!link->active) return false;
    uint32_t limit = link->port == PORT_CAN ? COMM_CAN_TIMEOUT_MS : COMM_HOST_TIMEOUT_MS;
    if (now - link->last_ms < limit) return false;
    link->active = false;
    return true;
}

static inline void control_heartbeat(tControlLink *link, ePort port, uint32_t now) {
    if (port != PORT_CAN && control_owns(link, port))
        link->last_ms = now;
}

#endif
