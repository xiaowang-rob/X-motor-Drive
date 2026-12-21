#include "af_monitor.h"
#include <stdatomic.h>
#include <math.h>

enum { DEPTH=16, BUDGET=4 };
_Static_assert(ATOMIC_INT_LOCK_FREE==2,"ISR must not wait on an atomic lock");
static tAfPacket queue[DEPTH];
static atomic_uint written, read_count, dropped;
static tActiveFlux observer;
volatile tAfTelemetry af_telemetry;

void af_monitor_submit(const tAfPacket *p) {
    unsigned w=atomic_load_explicit(&written,memory_order_relaxed);
    if(w-atomic_load_explicit(&read_count,memory_order_acquire)>=DEPTH) {
        atomic_fetch_add_explicit(&dropped,1,memory_order_release);
        return;
    }
    queue[w%DEPTH]=*p;
    atomic_store_explicit(&written,w+1,memory_order_release);
}

static void publish(const tAfPacket *p,tAfResult r,unsigned drops) {
    ++af_telemetry.version;
    atomic_thread_fence(memory_order_release);
    af_telemetry.sequence=p->sample.sequence;
    af_telemetry.current_tick=p->sample.current_tick;
    af_telemetry.dropped=drops;
    af_telemetry.losses+=r.lost;
    ++af_telemetry.processed;
    af_telemetry.result=r;
    af_telemetry.encoder_error=af_encoder_error(&r,p->encoder_angle);
    atomic_thread_fence(memory_order_release);
    ++af_telemetry.version;
}

void af_monitor_poll(void) {
    for(unsigned n=0;n<BUDGET;n++) {
        unsigned rd=atomic_load_explicit(&read_count,memory_order_relaxed);
        unsigned w=atomic_load_explicit(&written,memory_order_acquire);
        unsigned drops=atomic_load_explicit(&dropped,memory_order_acquire);
        if(rd==w) break;
        if(drops!=af_telemetry.dropped) {
            // Discard the backlog. Do not report pre-gap results as live.
            tAfPacket last=queue[(w-1)%DEPTH];
            atomic_store_explicit(&read_count,w,memory_order_release);
            tAfResult lost={.status=AF_GAP,.angle=NAN,.lost=observer.tracking};
            af_reset(&observer);
            publish(&last,lost,drops);
            break;
        }
        tAfPacket p=queue[rd%DEPTH];
        atomic_store_explicit(&read_count,rd+1,memory_order_release);
        const tAfConfig *c=&p.config;
        bool changed=!observer.configured || observer.cfg.rs!=c->rs ||
            observer.cfg.lq!=c->lq || observer.cfg.psif!=c->psif ||
            observer.cfg.max_bus_age_ticks!=c->max_bus_age_ticks;
        bool lost=changed && observer.tracking;
        if(changed) af_init(&observer,c);
        tAfResult result=af_update(&observer,&p.sample);
        result.lost |= lost;
        publish(&p,result,drops);
    }
}
