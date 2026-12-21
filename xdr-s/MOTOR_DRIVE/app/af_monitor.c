#include "af_monitor.h"
#include "bsp_math.h"
#include <stdatomic.h>
#include <math.h>

enum { DEPTH=16, BUDGET=4 };
_Static_assert(ATOMIC_INT_LOCK_FREE==2,"ISR must not wait on an atomic lock");
static tAfPacket queue[DEPTH];
static atomic_uint written, read_count, dropped;
static tActiveFlux observer;
static tSlidingObserver sliding;
static tDpHistory dp_history;
static float candidate_id;
static tAngleChoice choice;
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

static void publish(const tAfPacket *p,tAfResult r,unsigned drops,bool changed) {
    bool lost=changed && sliding.tracking;
    if(changed || !observer.primed) {
        choice=(tAngleChoice){0};
        candidate_id=0;
        dp_history=(tDpHistory){0};
    }
    if(changed) sliding=(tSlidingObserver){0};
    tSlidingResult y=sliding_step(&sliding,&observer);
    y.lost |= lost;
    float error=y.tracking && isfinite(p->encoder_angle) && fabsf(p->encoder_angle)<=MATH_2PI ?
        MATH_ANGLE_PI(y.angle-p->encoder_angle) : NAN;
    float cross=y.tracking ? af_encoder_error(&r,y.angle) : NAN;
    // No synchronized applied pulses on the live path. Never substitute
    // encoder feedback or unmodulated current for a qualified HFI angle.
    float high=isfinite(cross) && fabsf(cross)<.174533f ? y.angle : NAN;
    angle_choice(&choice,p->sample.sequence,NAN,high,y.speed,false);
    tAb pulse={0};
    const tBoostInput *b=&p->boost;
    float lq=p->config.lq;
    bool room=observer.primed && !b->weakening && !b->saturated &&
        isfinite(p->ld) && p->ld>0 && fabsf(p->ld-lq)>=.05f*(p->ld+lq) &&
        hfi_candidate(p->sample.sequence,(tAb){b->vd,b->vq},b->vmax,.25f,&pulse);
    tDpCandidate dp={0};
    if(observer.primed) {
        // Evaluation assumptions only: 0.5 A, 100 timer ticks, 40 carrier periods.
        candidate_id=boost_step(candidate_id,.5f,p->boost);
        dp=dpwm1_step(&dp_history,p->sample.compare,p->sample.period,p->margin,100,40);
    }
    ++af_telemetry.version;
    atomic_thread_fence(memory_order_release);
    af_telemetry.sequence=p->sample.sequence;
    af_telemetry.current_tick=p->sample.current_tick;
    af_telemetry.dropped=drops;
    af_telemetry.losses+=r.lost;
    ++af_telemetry.processed;
    af_telemetry.result=r;
    af_telemetry.injection_room=room;
    af_telemetry.candidate_pulse=pulse;
    af_telemetry.source=choice.source;
    af_telemetry.selected_angle=choice.angle;
    af_telemetry.sliding=y;
    af_telemetry.sliding_error=error;
    af_telemetry.flux_minus_sliding=cross;
    af_telemetry.sliding_losses+=y.lost;
    af_telemetry.paired+=isfinite(cross)!=0;
    af_telemetry.candidate_id=candidate_id;
    af_telemetry.candidate_pwm=dp;
    if(observer.primed) {
        ++af_telemetry.modes[dp.mode];
        if(dp.mode==DP_LOW || dp.mode==DP_HIGH)
            for(int j=0;j<3;j++)
                if(!dp.compare[j] || dp.compare[j]>p->sample.period) ++af_telemetry.clamped[j];
    }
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
            publish(&last,lost,drops,true);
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
        publish(&p,result,drops,changed);
    }
}
