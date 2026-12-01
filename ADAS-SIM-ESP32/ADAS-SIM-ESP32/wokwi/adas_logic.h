/*
 * adas_logic.h  -  Portable ADAS ECU logic: Forward Collision Warning (FCW)
 *                  + Automatic Emergency Braking (AEB).
 *
 * No Arduino / ESP32 dependencies, so the exact same file runs
 *   - on the ESP32 inside Wokwi (float),
 *   - on a PC for unit tests (compile with -DADAS_REAL=double).
 * A line-by-line JavaScript port lives in web/core.js and is cross-checked
 * against this file by tests/ (same inputs -> same outputs).
 *
 * Inputs  (from the radar, every step):
 *   ok   radar frame is healthy        tgt  an object is in the ego lane
 *   d    gap to object        [m]      vr   closing speed (+ = closing) [m/s]
 *   ve   ego speed            [m/s]    dt   time since last step        [s]
 *
 * Output: mode + requested deceleration [m/s^2] (+ warning flag, TTC, filtered d/vr)
 */
#pragma once
#include <math.h>

#ifndef ADAS_REAL
#define ADAS_REAL float
#endif
typedef ADAS_REAL adas_real;

enum AdasMode {
  ADAS_OFF = 0,         /* disabled by the driver (button)               */
  ADAS_READY = 1,       /* monitoring, nothing to do                     */
  ADAS_WARN = 2,        /* FCW: alert the driver                         */
  ADAS_BRAKE_PART = 3,  /* AEB stage 1: partial braking                  */
  ADAS_BRAKE_FULL = 4,  /* AEB stage 2: full braking                     */
  ADAS_HOLD = 5,        /* threat resolved: keep the car held briefly    */
  ADAS_FAULT = 6        /* radar lost: AEB unavailable, driver informed  */
};

struct AdasParams {
  adas_real a_part;     /* stage-1 braking deceleration       [m/s^2] */
  adas_real a_full;     /* stage-2 braking deceleration       [m/s^2] */
  adas_real a_hold;     /* hold-brake after the event         [m/s^2] */
  adas_real a_lead;     /* assumed hard-braking of the lead car [m/s^2] */
  adas_real t_lag;      /* brake system latency allowance     [s]     */
  adas_real margin;     /* safety margin kept to the object   [m]     */
  adas_real ttc_warn;   /* FCW when time-to-collision below   [s]     */
  adas_real v_min;      /* below this ego speed AEB is inactive [m/s] */
  adas_real rel_min;    /* closing speed that counts as a threat [m/s]*/
  adas_real hold_time;  /* how long to hold after the event   [s]     */
  adas_real timeout;    /* radar silence before FAULT         [s]     */
  adas_real recover;    /* healthy time needed to leave FAULT [s]     */
  adas_real alpha;      /* range filter gain  (0..1)                  */
  adas_real gamma;      /* speed filter gain  (0..1)                  */
  adas_real jump;       /* range jump that re-initialises the track [m]*/
};

struct AdasInput  { bool enabled; bool ok; bool tgt; adas_real d, vr, ve, dt; };
struct AdasOutput { int mode; adas_real brake, ttc, d, vr; bool fcw; };

struct AdasState {
  bool init;            /* track initialised                           */
  adas_real d, vr;      /* filtered gap and closing speed              */
  adas_real lost_t;     /* time since the last healthy frame           */
  adas_real ok_t;       /* time of continuous healthy frames           */
  adas_real hold_t;     /* remaining hold time                         */
  int level;            /* 0 none, 1 warn, 2 partial, 3 full (latched) */
  bool fault;
  AdasOutput last;
};

static inline AdasParams adasDefaultParams() {
  AdasParams p;
  p.a_part = 4.0;  p.a_full = 8.0;  p.a_hold = 3.0;
  p.a_lead = 4.0;  p.t_lag = 0.25;  p.margin = 2.0;  p.ttc_warn = 2.7;
  p.v_min = 1.4;   p.rel_min = 0.5; p.hold_time = 2.0;
  p.timeout = 0.3; p.recover = 0.5;
  p.alpha = 0.6;   p.gamma = 0.5;   p.jump = 4.0;
  return p;
}

static inline void adasReset(AdasState *s) {
  s->init = false; s->d = 0; s->vr = 0;
  s->lost_t = 0; s->ok_t = 0; s->hold_t = 0;
  s->level = 0; s->fault = false;
  s->last.mode = ADAS_READY; s->last.brake = 0; s->last.ttc = -1;
  s->last.d = 0; s->last.vr = 0; s->last.fcw = false;
}

/* Distance needed to stop with deceleration a.
 *   rel : lead keeps its speed             -> remove the closing speed vr
 *   abs : lead may brake at p->a_lead (RSS) -> ego stopping path minus lead stopping path
 * Partial braking (worst = false) only reacts to rel; full braking (worst = true)
 * also protects against a lead car that starts braking hard. */
static inline adas_real adasStopDist(const AdasParams *p, adas_real ve, adas_real vr,
                                     adas_real a, bool worst) {
  const adas_real rel = vr * vr / (2 * a) + vr * p->t_lag + p->margin;
  if (!worst) return rel;
  adas_real vl = ve - vr; if (vl < 0) vl = 0;
  const adas_real abs_ = ve * ve / (2 * a) + ve * p->t_lag + p->margin - vl * vl / (2 * p->a_lead);
  return abs_ > rel ? abs_ : rel;
}

static inline AdasOutput adasStep(AdasState *s, const AdasInput *in, const AdasParams *p) {
  AdasOutput o;
  o.mode = ADAS_READY; o.brake = 0; o.ttc = -1; o.d = 0; o.vr = 0; o.fcw = false;
  const adas_real dt = in->dt;

  /* 1. driver switched the system off */
  if (!in->enabled) {
    adasReset(s);
    o.mode = ADAS_OFF;
    s->last = o;
    return o;
  }

  /* 2. radar health supervision (watchdog) */
  if (!in->ok) { s->lost_t += dt; s->ok_t = 0; }
  else         { s->lost_t = 0;   s->ok_t += dt; }
  if (s->lost_t > p->timeout) s->fault = true;
  if (s->fault && s->ok_t > p->recover) s->fault = false;
  if (s->fault) {
    s->init = false; s->level = 0; s->hold_t = 0;
    o.mode = ADAS_FAULT;
    s->last = o;
    return o;
  }
  if (!in->ok) return s->last;   /* short glitch: keep the previous decision */

  /* 3. target tracking + threat assessment */
  bool closing = false;
  const bool valid = in->tgt && in->ve > p->v_min;
  if (!valid) {
    s->init = false;
    if (s->level >= 2) { s->level = 0; s->hold_t = p->hold_time; }
    else               { s->level = 0; }
  } else {
    const adas_real dp = s->d - s->vr * dt;           /* predicted gap */
    const adas_real r  = in->d - dp;                  /* innovation    */
    if (!s->init || fabs(r) > p->jump) {              /* new target    */
      s->d = in->d; s->vr = in->vr; s->init = true;
    } else {
      s->d  = dp + p->alpha * r;
      s->vr = s->vr + p->gamma * (in->vr - s->vr);
    }
    o.d = s->d; o.vr = s->vr;
    closing = s->vr > p->rel_min;

    int nl = 0;
    if (closing) {
      o.ttc = s->d / s->vr;
      if (o.ttc < p->ttc_warn) nl = 1;
      if (s->d <= adasStopDist(p, in->ve, s->vr, p->a_part, false)) nl = 2;
      if (s->d <= adasStopDist(p, in->ve, s->vr, p->a_full, true)) nl = 3;
    }
    if (s->level >= 2) {                              /* braking is latched */
      if (!closing) { s->level = 0; s->hold_t = p->hold_time; }
      else if (nl > s->level) s->level = nl;
    } else {
      s->level = nl;
    }
  }

  /* 4. decision */
  if (s->level == 3)      { o.mode = ADAS_BRAKE_FULL; o.brake = p->a_full; o.fcw = true; }
  else if (s->level == 2) { o.mode = ADAS_BRAKE_PART; o.brake = p->a_part; o.fcw = true; }
  else if (s->hold_t > 0) { o.mode = ADAS_HOLD;       o.brake = p->a_hold; }
  else if (s->level == 1) { o.mode = ADAS_WARN;       o.fcw = true; }
  else                    { o.mode = ADAS_READY; }

  if (s->hold_t > 0) { s->hold_t -= dt; if (s->hold_t < 0) s->hold_t = 0; }

  s->last = o;
  return o;
}
