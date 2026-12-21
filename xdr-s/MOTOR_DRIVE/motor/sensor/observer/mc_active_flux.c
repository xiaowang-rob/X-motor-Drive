#include "mc_active_flux.h"
#include "bsp_math.h"

static bool positive(float v) { return isfinite(v) && v > 0.f; }
static bool finite_ab(tAb a) { return isfinite(a.alpha) && isfinite(a.beta); }

void af_reset(tActiveFlux *o) {
    // No history is read until the first 40 entries have been replaced.
    o->age = o->good = o->index = 0;
    o->primed = o->tracking = false;
    o->last_tick = o->last_sequence = 0;
    o->integral = o->flux = o->sum = o->block = (tAb){0};
}

bool af_init(tActiveFlux *o, const tAfConfig *cfg) {
    if (!o) return false;
    af_reset(o);
    o->configured = cfg && positive(cfg->rs) && positive(cfg->lq) &&
        positive(cfg->psif) && cfg->max_bus_age_ticks && cfg->max_bus_age_ticks < 0x80000000u;
    if (o->configured) o->cfg = *cfg;
    return o->configured;
}

static tAfResult reject(tActiveFlux *o, eAfStatus status) {
    bool lost = o && o->tracking;
    if (o) af_reset(o);
    return (tAfResult){.status=status, .angle=NAN, .lost=lost};
}

static float integrate(float inc, float *state, float flux) {
    // Bilinear leakage followed by a high-pass, both 20 rad/s.
    const float b = 1.f / 1.0005f, a = .9995f / 1.0005f;
    float old = *state;
    *state = a * old + b * inc;
    return a * flux + b * (*state - old);
}

tAfResult af_update(tActiveFlux *o, const tAfSample *s) {
    if (!o || !o->configured) return reject(o, AF_BAD_CONFIG);
    if (!s || !s->valid || !s->period || !positive(s->bus) ||
        !finite_ab(s->current) || !finite_ab(s->correction) ||
        s->sequence != s->pwm_sequence ||
        s->current_tick - s->bus_tick > o->cfg.max_bus_age_ticks)
        return reject(o, AF_BAD_SAMPLE);
    const uint16_t *c = s->compare;
    if (c[0]>s->period || c[1]>s->period || c[2]>s->period)
        return reject(o, AF_BAD_SAMPLE);
    // 170 MHz DWT. Allow one percent timestamp jitter; never bridge missing frames.
    uint32_t ticks = s->current_tick - o->last_tick;
    if (o->primed && (s->sequence != o->last_sequence+1u || ticks<8415u || ticks>8585u))
        return reject(o, AF_GAP);
    float scale = s->bus / s->period;
    tAb i=s->current;
    tAb e = {
        (2.f*c[0]-c[1]-c[2])*(scale/3.f)+s->correction.alpha-o->cfg.rs*i.alpha,
        ((float)c[1]-c[2])*(scale*MATH_INSQRT3)+s->correction.beta-o->cfg.rs*i.beta
    };
    if (!finite_ab(e)) return reject(o, AF_BAD_SAMPLE);
    o->last_tick=s->current_tick;
    o->last_sequence=s->sequence;
    tAfResult r={.status=AF_WARMING,.angle=NAN,.lost=o->tracking};
    o->tracking=false;
    if (!o->primed) {
        o->primed=true;
        o->current=i;
        o->emf=e;
        return r;
    }
    tAb d = {
        25e-6f*(e.alpha+o->emf.alpha)-o->cfg.lq*(i.alpha-o->current.alpha),
        25e-6f*(e.beta+o->emf.beta)-o->cfg.lq*(i.beta-o->current.beta)
    };
    o->current=i;
    o->emf=e;
    tAb f = {
        integrate(d.alpha,&o->integral.alpha,o->flux.alpha),
        integrate(d.beta,&o->integral.beta,o->flux.beta)
    };
    if (!finite_ab(f)) return reject(o,AF_BAD_SAMPLE);
    o->flux=r.flux=f;
    r.magnitude=MATH_HYPOT(f.alpha,f.beta);
    unsigned k=o->index;
    tAb old={0};
    if (o->age>=AF_WINDOW) {
        old=o->history[k].flux;
        o->sum.alpha-=o->history[k].delta.alpha;
        o->sum.beta-=o->history[k].delta.beta;
    }
    o->history[k].flux=f;
    o->history[k].delta=d;
    o->sum.alpha+=d.alpha;
    o->sum.beta+=d.beta;
    o->block.alpha+=d.alpha;
    o->block.beta+=d.beta;
    if (++o->index==AF_WINDOW) {
        // Rebase once per block to bound round-off in the sliding sum.
        o->index=0;
        o->sum=o->block;
        o->block=(tAb){0};
    }
    if (o->age<AF_WARMUP) ++o->age;
    if (o->age<AF_WARMUP) return r;
    float psi=o->cfg.psif;
    if (!(r.magnitude>.6f*psi && r.magnitude<1.4f*psi)) {
        r.status=AF_MAGNITUDE;
    } else {
        float w=500.f*MATH_ATAN2(f.beta*old.alpha-f.alpha*old.beta,
                                 f.alpha*old.alpha+f.beta*old.beta);
        // A 2 ms phase difference wraps above pi/2ms. Reject a direction
        // or rate incompatible with the shorter 0.5 ms baseline.
        tAb recent=o->history[(k+AF_WINDOW-10u)%AF_WINDOW].flux;
        float fast=2000.f*MATH_ATAN2(f.beta*recent.alpha-f.alpha*recent.beta,
                                     f.alpha*recent.alpha+f.beta*recent.beta);
        if (!(fabsf(fast-w)<500.f)) {
            o->good=0;
            r.status=AF_INCONSISTENT;
            return r;
        }
        r.speed=w;
        if (!(fabsf(w)>=60.f && fabsf(w)<=1200.f)) {
            r.status=AF_SPEED;
        } else {
            float phase=MATH_ATAN2(f.beta,f.alpha)-2.f*MATH_ATAN2(20.f/w,1.f);
            float check=MATH_ATAN2(o->sum.beta,o->sum.alpha)
                -copysignf(.5f*MATH_PI,w)+.001f*w;
            if (MATH_HYPOT(o->sum.alpha,o->sum.beta)>.06f*psi &&
                fabsf(MATH_ANGLE_PI(check-phase))<7.f*MATH_PI/180.f) {
                if (o->good<AF_ACQUIRE) ++o->good;
                r.confidence=(float)o->good/AF_ACQUIRE;
                o->tracking=o->good==AF_ACQUIRE;
                r.status=o->tracking ? AF_TRACKING : AF_ACQUIRING;
                if (o->tracking) r.angle=MATH_ANGLE_PI(phase);
                r.lost=false;
                return r;
            }
            r.status=AF_INCONSISTENT;
        }
    }
    o->good=0;
    return r;
}

float af_encoder_error(const tAfResult *r, float enc) {
    if (!r || r->status!=AF_TRACKING || !isfinite(enc) || fabsf(enc)>MATH_2PI)
        return NAN;
    return MATH_ANGLE_PI(r->angle-enc);
}
