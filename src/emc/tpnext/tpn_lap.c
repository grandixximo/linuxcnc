/********************************************************************
* Description: tpn_lap.c
*   Overlap of a stop with the move after it. At a sharp corner a stop is
*   often faster than any blend: a brake that ends at some speed takes
*   hardly less time than one to rest. The end of a brake covers little
*   way though, and so does the start of the next move, so the two may
*   run at the same time with the corner still passed within G64 P. Once
*   that holds the next move begins, at rest, and what is left of the
*   brake, known cycle by cycle, is added to it. The brake is run to its
*   end whatever comes next.
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#include <rtapi.h>
#include <rtapi_math.h>
#include <rtapi_string.h>
#include <motion_types.h>
#include "../motion/motion.h"
#include "../tp/tp.h"
#include "tpn.h"

/* cycles an overlap may take, two of them at rest */
#define TPN_LAP_MAX 64
/* moves a brake may reach over when the overlap begins */
#define TPN_LAP_MOVES 6
/* an overlap that leaves the next move less than this share of its
 * acceleration and jerk waits, or is not worth it */
#define TPN_LAP_LEAST 0.1
/* the next move is slowed down in these steps, to this share at least */
#define TPN_LAP_STEP 0.8
#define TPN_LAP_KEEP 0.5

static struct {
    int n, i;
    /* what is left of the brake after each cycle, and the limits of the
     * next move from each cycle on */
    tpn_vec r[TPN_LAP_MAX + 1];
    tpn_lap_lim lim[TPN_LAP_MAX];
} lap;

/* of tpnLapStart(), kept off the stack */
static double rest[TPN_LAP_MAX + 1];
static tpn_vec left[TPN_LAP_MAX + 3];
static tpn_lap_lim lims[TPN_LAP_MAX];

void tpnLapReset(void)
{
    lap.n = lap.i = 0;
}

int tpnLapOn(void)
{
    return lap.i < lap.n;
}

tpn_lap_lim const *tpnLapLim(void)
{
    return lap.i < lap.n ? &lap.lim[lap.i] : 0;
}

/* whether the limits of both moves are those of the axes alone, and
 * neither follows the spindle */
static int lapFits(tpn_seg const *prev, tpn_seg const *sg)
{
    /* motion hands over its kinematics for the identity too */
    return (!tpn.kins.inverse || (tpn.kins.identity && tpn.kins.identity()))
        && !prev->joint && !sg->joint && !sg->tap
        && prev->sync == TC_SYNC_NONE && sg->sync == TC_SYNC_NONE;
}

static void axisLimits(int i, double *V, double *A, double *J)
{
    *V = tpn.axis_get_vel_limit(i);
    *A = tpn.axis_get_acc_limit(i);
    *J = tpn.emcmotStatus->planner_type == 1 ? tpn.axis_get_jerk_limit(i) : TPN_BIG;
}

/* one over the tolerance of each axis, 0 for none */
static void weights(tpn_seg const *prev, tpn_vec *w)
{
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        double t = (tpn.ang_mask & (1u << i)) ? prev->ang_tolerance : prev->tolerance;
        w->v[i] = t > 0.0 ? 1.0 / (t * TPN_TOL_SCALE) : 0.0;
    }
}

/* weighted length of a + x b */
static double norm(tpn_vec const *w, tpn_vec const *a, double x, tpn_vec const *b)
{
    double d = 0.0;
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        double e = w->v[i] * (a->v[i] + x * b->v[i]);
        d += e * e;
    }
    return sqrt(d);
}

static double dot(tpn_vec const *a, tpn_vec const *b)
{
    double d = 0.0;
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        d += a->v[i] * b->v[i];
    }
    return d;
}

static double share(double lim, double used, double c)
{
    return tpnMax(0.0, lim - used) / c;
}

/* Lower l to what one axis leaves the next move, which has the part c of
 * its speed there, while the brake runs at up to v there, accelerates by
 * ap the same way and an the other way, and with a jerk of jp and jn. */
static void leave(tpn_lap_lim *l, double c, double V, double A, double J, double v, double ap,
        double an, double jp, double jn)
{
    l->V = tpnMin(l->V, share(V, v, c));
    l->A = tpnMin(l->A, share(A, ap, c));
    l->Ad = tpnMin(l->Ad, share(A, an, c));
    l->J = tpnMin(l->J, share(J, jp, c));
    l->Jd = tpnMin(l->Jd, share(J, jn, c));
}

static void lapLimits(tpn_lap_lim *l, tpn_lim const *lim)
{
    l->V = lim->V;
    l->A = l->Ad = lim->A;
    l->J = l->Jd = lim->J;
}

/* speeding up from rest for T: the acceleration and, in v, the speed at
 * its end */
static double rise(double J, double A, double T, double *v)
{
    double t = tpnMin(T, A / J), a = J * t;
    *v = a * (T - 0.5 * t);
    return a;
}

/*
 * Estimated time a stop between prev and sg gains by the overlap. Where
 * the two moves share an axis the brake has to leave some of it to the
 * next move: soft is the share of its jerk, or with no jerk limit of its
 * acceleration, it is best run at.
 */
double tpnLapGain(tpn_seg const *prev, tpn_seg const *sg, double *soft)
{
    static double const f[] = { 1.0, 0.97, 0.94, 0.9, 0.85 };
    tpn_lim const *li = tpnEndLim(prev, 1, 0), *lo = tpnEndLim(sg, 0, 0);
    int type0 = tpn.emcmotStatus->planner_type != 1;
    double best = 0.0;
    tpn_vec w, p, g1, g2;
    unsigned k;
    int i, pass;
    *soft = 1.0;
    if (!lapFits(prev, sg)) {
        return 0.0;
    }
    tpnGeomEval(&prev->geom, prev->geom.L, &p, &g1, 0);
    tpnGeomEval(&sg->geom, 0.0, &p, &g2, 0);
    weights(prev, &w);
    /* half way through the overlap both are 1 / n from the corner */
    double n = tpnMax(norm(&w, &g2, -1.0, &g1), 8.0 / tpnMin(prev->geom.L, sg->geom.L));
    double vr = tpnMin(tpnMin(prev->vreq, li->V),
            tpnRampReach(0.0, li->A, li->J, 0.5 * prev->geom.L));
    for (k = 0; k < sizeof(f) / sizeof(f[0]); k++) {
        double Jb = li->J * f[k], Ab = type0 ? li->A * f[k] : li->A;
        double T = 0.0, a = 0.0, v;
        tpn_lap_lim l;
        lapLimits(&l, lo);
        /* the deceleration an overlap begins at comes with its length */
        for (pass = 0; pass < 2; pass++) {
            for (i = 0; i < TPN_NAX; i++) {
                double V, A, J, b = fabs(g1.v[i]), c = fabs(g2.v[i]);
                int same = g1.v[i] * g2.v[i] > 0.0;
                if (b < 1e-9 || c < 1e-9) {
                    continue;
                }
                axisLimits(i, &V, &A, &J);
                leave(&l, c, V, A, J, 0.0, same ? 0.0 : a * b, same ? a * b : 0.0, Jb * b, Jb * b);
            }
            if (l.J <= 0.0 || l.A <= 0.0) {
                break;
            }
            T = tpnMax(cbrt(48.0 / (sqrt(Jb * l.J) * n)), sqrt(8.0 / (sqrt(Ab * l.A) * n)));
            T = tpnMin(T, (TPN_LAP_MAX - 2) * tpn.dt);
            /* the brake ramps out for no longer */
            T = tpnMin(T, type0 ? vr / Ab : tpnMin(Ab, sqrt(Jb * vr)) / Jb);
            a = tpnMin(Ab, Jb * T);
        }
        if (pass < 2 || (type0 ? l.A / lo->A : l.J / lo->J) < TPN_LAP_LEAST) {
            continue;
        }
        /* the next move is ahead by the time it takes to get to the
         * acceleration and the speed it has at the end of the overlap */
        a = rise(l.J, l.A, T, &v);
        double t = a / lo->J + (v - 0.5 * a * a / lo->J) / lo->A
            - 0.5 * (tpnRampTime(vr, Ab, Jb) - tpnRampTime(vr, li->A, li->J));
        if (t > best) {
            best = t;
            *soft = f[k];
        }
    }
    return best;
}

/* the path at S, from the moves in the queue */
static void pathAt(double S, tpn_vec *p)
{
    tpn_seg const *sg;
    int i = 0;
    while (i < tpn.q_len - 1 && S >= ownedEnd(seg(i))) {
        i++;
    }
    sg = seg(i);
    if (sg->h_in > 0.0 && S < sg->S0 + sg->h_in) {
        tpnBlendEval(&sg->bin, tpnMax(S - ownedStart(sg), 0.0), p, 0);
    } else {
        tpnGeomEval(&sg->geom, tpnMax(S - sg->S0, 0.0), p, 0, 0);
    }
}

/* What the brake leaves the move sg of each axis over its n cycles: the
 * limits from a cycle on are those of the most the brake uses from there
 * on, so they only rise. */
static void leftLimits(tpn_seg const *sg, tpn_vec const *g, int n)
{
    tpn_lim const *lo = tpnEndLim(sg, 0, 0);
    double dt = tpn.dt, T = n * dt, yt = 0.0, vt = 0.0;
    int arc = sg->geom.type == TPN_ARC;
    tpn_vec G, G1, G2;
    int i, k;
    for (k = 0; k < n; k++) {
        lapLimits(&lims[k], lo);
    }
    if (arc) {
        /* it turns on its way, by no more than over this way at this speed */
        vt = tpnMin(lo->J * T, lo->A) * T;
        yt = tpnMin(0.5 * vt * T, ownedEnd(sg) - sg->S0);
        tpnGeomBounds(&sg->geom, &G, &G1, &G2);
    }
    for (i = 0; i < TPN_NAX; i++) {
        double V, A, J, v = 0.0, ap = 0.0, an = 0.0, jp = 0.0, jn = 0.0;
        double c = fabs(g->v[i]), e = g->v[i] < 0.0 ? -1.0 : 1.0;
        if (arc) {
            c += yt * G1.v[i];
        }
        if (c < 1e-9) {
            continue;
        }
        axisLimits(i, &V, &A, &J);
        if (arc) {
            A -= vt * vt * G1.v[i];
            J -= 3.0 * vt * lo->A * G1.v[i] + vt * vt * vt * G2.v[i];
        }
        for (k = n - 1; k >= 0; k--) {
            double x0 = e * left[k].v[i], x1 = e * left[k + 1].v[i];
            double x2 = e * left[k + 2].v[i], x3 = e * left[k + 3].v[i];
            double a = (x2 - 2.0 * x1 + x0) / (dt * dt);
            double j = (x3 - 3.0 * x2 + 3.0 * x1 - x0) / (dt * dt * dt);
            v = tpnMax(v, (x1 - x0) / dt);
            ap = tpnMax(ap, a);
            an = tpnMax(an, -a);
            jp = tpnMax(jp, j);
            jn = tpnMax(jn, -j);
            leave(&lims[k], c, V, A, J, v, ap, an, jp, jn);
        }
    }
}

static int tooLittle(tpn_lim const *lo)
{
    return lims[0].V <= 0.0 || lims[0].A < 0.9 * TPN_LAP_LEAST * lo->A
        || lims[0].J < 0.9 * TPN_LAP_LEAST * lo->J;
}

/* Whether sg, begun now at up to the limits left to it, passes the corner
 * within the tolerance and stays within its own straight or arc until the
 * brake is over; a slower start passes the corner closer. Nonzero in
 * *ends if its speed-up is over by then or may be ended before. */
static int passes(tpn_seg const *prev, tpn_seg const *sg, tpn_vec const *g1, tpn_vec const *g2,
        int n, int *ends)
{
    tpn_lim const *lo = tpnEndLim(sg, 0, 0);
    double dt = tpn.dt, y = 0.0, v = 0.0, a = 0.0, near = TPN_BIG;
    double L = ownedEnd(sg) - sg->S0, vtop = sg->vreq * tpn.emcmotStatus->net_feed_scale;
    tpn_vec const zero = { { 0.0 } };
    tpn_vec w, p, q;
    int i, k, any = 1;
    weights(prev, &w);
    for (k = 0; k <= n; k++) {
        /* the one move is r from the corner, the other q */
        tpn_vec const *r = &left[k + 2];
        tpnGeomEval(&sg->geom, tpnMin(y, sg->geom.L), &q, 0, 0);
        for (i = 0; i < TPN_NAX; i++) {
            q.v[i] -= sg->geom.p0.v[i];
            p.v[i] = r->v[i] + q.v[i];
        }
        near = tpnMin(near, norm(&w, &p, 0.0, &zero));
        /* from the path no further than from a point on either of them */
        double d = tpnMin(norm(&w, r, 0.0, &zero), norm(&w, &q, 0.0, &zero));
        if (prev->geom.type == TPN_LINE) {
            d = tpnMin(d, norm(&w, &p, -tpnMin(dot(&p, g1), 0.0), g1));
        }
        if (sg->geom.type == TPN_LINE) {
            d = tpnMin(d, norm(&w, &p, -tpnMax(dot(&p, g2), 0.0), g2));
        }
        if (d > 1.0) {
            return 0;
        }
        if (k < n) {
            double a1 = tpnMin(a + lims[k].J * dt, lims[k].A);
            y += v * dt + (2.0 * a + a1) * dt * dt / 6.0;
            v += 0.5 * (a + a1) * dt;
            a = a1;
            vtop = tpnMin(vtop, lims[k].V);
            any = any && lims[k].Jd >= lims[k].J && lims[k].Ad >= lims[k].A;
        }
    }
    *ends = any || (v + 0.5 * a * a / lo->J <= vtop && y + tpnBrakeDist(v, a, 0.0,
                lo->A * TPN_BRAKE_SCALE, lo->J * TPN_BRAKE_SCALE) <= 0.9 * L);
    return near <= 1.0 && y <= L;
}

/* Whether the move after the next stop may begin now, and the overlap is
 * set up: returns how many moves the motion leaves by it, 0 if not. */
int tpnLapStart(void)
{
    double dt = tpn.dt, f;
    int m = 1, n, i, k, ends;
    tpn_vec p, g1, g2;
    if (tpn.track || tpn.cur_a >= 0.0 || tpnLapOn()) {
        return 0;
    }
    while (m < tpn.q_len && !seg(m)->stop_in) {
        if (++m > TPN_LAP_MOVES) {
            return 0;
        }
    }
    if (m >= tpn.q_len || !seg(m)->lap_in || !lapFits(seg(m - 1), seg(m))) {
        return 0;
    }
    tpn_seg const *prev = seg(m - 1), *sg = seg(m);
    tpn_lim const *lo = tpnEndLim(sg, 0, 0);
    double S = sg->S0;
    n = tpnStopRest(S, rest, TPN_LAP_MAX - 2);
    if (n < 2) {
        return 0;
    }
    /* two cycles at rest and, before the first one, the last two: the
     * acceleration and jerk of the first and last cycles reach there */
    rest[n + 1] = rest[n + 2] = 0.0;
    n += 2;
    for (k = 0; k < n + 3; k++) {
        double t = (2 - k) * dt;
        double x = k == n + 2 ? 0.0 : k >= 2 ? rest[k - 2]
            : rest[0] + t * (tpn.cur_v - t * (0.5 * tpn.cur_a - t * tpn.cur_j / 6.0));
        if (x <= 0.0) {
            memset(&left[k], 0, sizeof(left[k]));
            continue;
        }
        pathAt(S - x, &left[k]);
        for (i = 0; i < TPN_NAX; i++) {
            left[k].v[i] -= prev->geom.p1.v[i];
        }
    }
    tpnGeomEval(&prev->geom, prev->geom.L, &p, &g1, 0);
    tpnGeomEval(&sg->geom, 0.0, &p, &g2, 0);
    leftLimits(sg, &g2, n);
    for (f = 1.0; ; f *= TPN_LAP_STEP) {
        if (f < TPN_LAP_KEEP || tooLittle(lo) || !passes(prev, sg, &g1, &g2, n, &ends)) {
            return 0;
        }
        if (ends) {
            break;
        }
        /* slower, as far down as where it can be ended at any time */
        for (k = 0; k < n; k++) {
            tpn_lap_lim *l = &lims[k];
            l->A = tpnMax(TPN_LAP_STEP * l->A, tpnMin(l->A, l->Ad));
            l->J = tpnMax(TPN_LAP_STEP * l->J, tpnMin(l->J, l->Jd));
        }
    }
    memcpy(lap.r, &left[2], (n + 1) * sizeof(left[0]));
    memcpy(lap.lim, lims, n * sizeof(lims[0]));
    lap.n = n;
    lap.i = 0;
    return m;
}

/* the next cycle of the brake: what is left of it is added to p; returns
 * its speed */
double tpnLapCycle(tpn_vec *p)
{
    double d = 0.0;
    int i;
    lap.i++;
    for (i = 0; i < TPN_NAX; i++) {
        double e = lap.r[lap.i].v[i] - lap.r[lap.i - 1].v[i];
        p->v[i] += lap.r[lap.i].v[i];
        d += e * e;
    }
    return sqrt(d) / tpn.dt;
}
