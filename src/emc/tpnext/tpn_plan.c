/********************************************************************
* Description: tpn_plan.c
*   Queue build of the tpnext trajectory planner: per piece limits,
*   corner blends sized to G64 P and E, and the backward envelope.
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#include <rtapi.h>
#include <rtapi_math.h>
#include <emcpose.h>
#include <motion_types.h>
#include "../motion/motion.h"
#include "../tp/tp.h"
#include "tpn.h"

/* fraction of the INI limits the planner aims at where its bounds of a
 * piece are approximate: curved pieces, blends, and any the joints bound */
#define TPN_LIMIT_SCALE 0.99
/* fraction of the blend tolerance the blend may use */
#define TPN_DEV_SAMPLES 16
#define TPN_DEV_REFINE 14
/* blend sizes tried below the tolerance, each half the one before, down
 * to one crossed in TPN_BLEND_CYCLES cycles */
#define TPN_SIZE_TRIES 6
#define TPN_BLEND_CYCLES 4.0
/* a blend slower than this many of the smallest steps of the speed a
 * brake into it can make is not landed on, joinMoves() */
#define TPN_BLEND_STEPS 4.0

/* A position synchronized move takes the trapezoid jerk whatever the
 * planner: it must follow the spindle, and a lower jerk only delays the
 * catch-up and the turns of a thread chain. */
static void readAxisLimits(TP_STRUCT const *tp, double scale, tpn_axlim *ax)
{
    int i;
    int trapezoid = tpn.emcmotStatus->planner_type != 1
            || tp->synchronized == TC_SYNC_POSITION;
    for (i = 0; i < TPN_NAX; i++) {
        double v = tpn.axis_get_vel_limit ? tpn.axis_get_vel_limit(i) : 0.0;
        double a = tpn.axis_get_acc_limit ? tpn.axis_get_acc_limit(i) : 0.0;
        double j = tpn.axis_get_jerk_limit ? tpn.axis_get_jerk_limit(i) : 0.0;
        /* an axis without limits is not part of the machine; it can
         * only appear in a move with zero displacement */
        ax->vel[i] = v > 0.0 ? v * scale : TPN_BIG;
        ax->acc[i] = a > 0.0 ? a * scale : TPN_BIG;
        /* acceleration may change within two cycles, and no faster:
         * a higher jerk cannot be shaped at this cycle time */
        double jtrap = ax->acc[i] / (2.0 * tp->cycleTime);
        ax->jerk[i] = trapezoid || j <= 0.0 ? jtrap : tpnMin(j * scale, jtrap);
    }
    if (tpn.axis_is_angular) {
        tpn.lin_mask = tpn.ang_mask = 0;
        for (i = 0; i < TPN_NAX; i++) {
            if (tpn.axis_is_angular(i)) {
                tpn.ang_mask |= 1u << i;
            } else {
                tpn.lin_mask |= 1u << i;
            }
        }
    }
}

/* no axis bends along the piece */
static int straight(tpn_vec const *G1, tpn_vec const *G2)
{
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        if (G1->v[i] > TPN_TINY || G2->v[i] > TPN_TINY) {
            return 0;
        }
    }
    return 1;
}

static double speedFactor(TP_STRUCT const *tp)
{
    (void)tp;
    return tpnMax(tpn.emcmotConfig->maxFeedScale, 1.0);
}

/* x > 0 rounded down to 28 significant bits, for the acceleration and
 * jerk limits of the ramp to rest at the end of the queue: limits that
 * differ by rounding alone count as the same, so a move added with a limit
 * lower by rounding leaves the pieces from the end of the queue as they
 * are */
static double limRound(double x)
{
    union {
        double d;
        unsigned long long u;
    } v;
    v.d = x;
    v.u &= ~0xffffffULL;
    return v.d;
}

/* where the queue ends, which the ramp to rest there ends at */
static double g_end;

/* Ramps the backward envelope keeps besides the one from the next piece */
#define TPN_ENV_RAMPS 3
/* the ramps are worked out again once this fraction of the longest is
 * passed */
#define TPN_ENV_STEP 0.05

typedef struct {
    tpn_ramp r[TPN_ENV_RAMPS + 1];
    /* the ramp starts from an envelope that came from the end of the queue */
    int dep[TPN_ENV_RAMPS + 1];
    int nr;
    int capped;     /* the last piece took its own speed cap */
    double P, E;    /* where the ramps were last worked out, and to what */
    double Smax;    /* the furthest end of the ramps */
    tpn_lim m;      /* limits of the pieces since, not yet in the ramps */
    tpn_ramp def;   /* the ramp the last envelope comes from, J = 0: own cap */
    int ddep;       /* and whether it starts from the end of the queue */
} tpn_env;

static void envStart(tpn_env *ev, double S, double E, int dep)
{
    ev->r[0].S = S;
    ev->r[0].E = E;
    ev->r[0].A = ev->r[0].J = ev->r[0].V = TPN_BIG;
    ev->dep[0] = dep;
    ev->nr = 1;
    ev->P = S;
    ev->E = E;
    ev->Smax = S;
    ev->m.V = ev->m.A = ev->m.J = TPN_BIG;
    ev->def.J = 0.0;
    ev->ddep = dep;
}

/* Envelope at the entry Pa of a piece with limits lim: the fastest start
 * with no acceleration from which one of the ramps ends where it should
 * and keeps under the caps it crosses. The ramp ending in the speed of
 * the next piece is the plain backward step; a longer one is not cut
 * into a ramp per piece, which with short pieces would lose most of the
 * speed. Where a piece takes its own cap, every older ramp stays under
 * that cap and the one starting there is above them all: they go. */
static double envPiece(tpn_env *ev, tpn_lim const *lim, double Pa)
{
    double c[TPN_ENV_RAMPS + 1], E = 0.0;
    int k, m;
    /* close to where they were last worked out: the speed there, lower
     * than here, held at no acceleration up to there. The furthest ramp
     * is always kept, so the furthest end only moves on a cap. */
    if (ev->E < lim->V && ev->P - Pa < TPN_ENV_STEP * (tpnMax(ev->Smax, Pa) - Pa)) {
        ev->capped = 0;
        ev->m.A = tpnMin(ev->m.A, lim->A);
        ev->m.J = tpnMin(ev->m.J, lim->J);
        ev->m.V = tpnMin(ev->m.V, lim->V);
        if (ev->def.J > 0.0) {
            int end = ev->def.S == g_end;
            ev->def.A = tpnMin(ev->def.A, (end ? limRound(lim->A) : lim->A) * TPN_BRAKE_SCALE);
            ev->def.J = tpnMin(ev->def.J, (end ? limRound(lim->J) : lim->J) * TPN_BRAKE_SCALE);
            ev->def.V = tpnMin(ev->def.V, lim->V);
        }
        return ev->E;
    }
    int best = 0;
    double mA = tpnMin(ev->m.A, lim->A), mJ = tpnMin(ev->m.J, lim->J);
    for (k = 0; k < ev->nr; k++) {
        tpn_ramp *r = &ev->r[k];
        int end = r->S == g_end;
        r->A = tpnMin(r->A, end ? limRound(mA) : mA);
        r->J = tpnMin(r->J, end ? limRound(mJ) : mJ);
        r->V = tpnMin(r->V, ev->m.V);
        double D = tpnMax(r->S - Pa, 0.0);
        c[k] = r->E > 0.0 ? r->E + tpnRampReach(r->E, r->A * TPN_BRAKE_SCALE,
                r->J * TPN_BRAKE_SCALE, D)
            : tpnRestReach(r->A * TPN_BRAKE_SCALE, r->J * TPN_BRAKE_SCALE, D);
        c[k] = tpnMin(r->V, c[k]);
        if (c[k] > E) {
            E = c[k];
            best = k;
        }
    }
    ev->m.V = ev->m.A = ev->m.J = TPN_BIG;
    ev->capped = E >= lim->V;
    if (ev->capped) {
        /* no ramp: J = 0, with S where the one that allows the cap ends */
        double S = ev->r[best].S;
        envStart(ev, Pa, lim->V, ev->dep[best]);
        ev->def.S = S;
        return lim->V;
    }
    ev->def = ev->r[best];
    ev->def.A *= TPN_BRAKE_SCALE;
    ev->def.J *= TPN_BRAKE_SCALE;
    ev->def.V = tpnMin(ev->def.V, lim->V);
    ev->ddep = ev->dep[best];
    /* Keep the best, then start one here. A ramp started further on is
     * already speeding up where a new one starts from no acceleration:
     * the furthest is always kept, and of two close ones the further. */
    int far = 0;
    for (k = 0; k < ev->nr; k++) {
        ev->r[k].V = tpnMin(ev->r[k].V, lim->V);
        if (ev->r[k].S > ev->r[far].S) {
            far = k;
        }
    }
    m = ev->nr;
    while (m > TPN_ENV_RAMPS) {
        int w = -1;
        for (k = 0; k < m; k++) {
            if (k != far && (w < 0 || c[k] < c[w] - 1e-9 * c[w]
                        || (c[k] <= c[w] + 1e-9 * c[w] && ev->r[k].S < ev->r[w].S))) {
                w = k;
            }
        }
        m--;
        if (far == m) {
            far = w;
        }
        c[w] = c[m];
        ev->r[w] = ev->r[m];
        ev->dep[w] = ev->dep[m];
    }
    ev->r[m].S = Pa;
    ev->r[m].E = E;
    ev->r[m].A = ev->r[m].J = ev->r[m].V = TPN_BIG;
    ev->dep[m] = ev->ddep;
    ev->nr = m + 1;
    ev->P = Pa;
    ev->E = E;
    return E;
}

/* The same for a reverse run, in x = -s, over the pieces the controller
 * gathered, last first: a stop, or the entry of a piece and in r the ramp
 * its envelope comes from. */
static tpn_env rev_env;

void tpnRevEnvStart(double x, double E)
{
    envStart(&rev_env, x, E, 0);
}

double tpnRevEnvPiece(tpn_lim const *lim, double x, tpn_ramp *r)
{
    double E = envPiece(&rev_env, lim, x);
    *r = rev_env.def;
    return E;
}

/* the envelope at Pa came out as E from dep instead: start from that */
static void envRaise(tpn_env *ev, double Pa, double E, int dep)
{
    tpn_ramp *r = &ev->r[ev->nr - 1];
    if (r->S == Pa && r->E < E) {
        r->E = E;
        ev->dep[ev->nr - 1] = dep;
    }
    if (ev->P == Pa && ev->E < E) {
        ev->E = E;
    }
}

/* the envelope at Pa is the one from the end of the queue: so is what
 * starts from it */
static void envFromEnd(tpn_env *ev, double Pa)
{
    if (ev->r[ev->nr - 1].S == Pa) {
        ev->dep[ev->nr - 1] = 1;
    }
}

/* where the blend with the move just added starts: pieces from here on
 * changed, and a ramp across them no longer holds */
static double g_chg;
/* the nearest piece start this pass has lowered the envelope of, or
 * g_chg: a ramp that ends there or further on no longer holds either;
 * the same without the envelopes from the end of the queue */
static double g_low, g_lowfix;
/* the start of the interior of the last move, and the nearest own cap or
 * stop the envelope started over at */
static double g_cut, g_rst;
/* the furthest piece start back with a ramp from the interior of the last
 * move, which the next move cuts the end of: this pass's, and the last */
static double g_tail = TPN_BIG, g_tail_last;
/* the furthest piece start back with a ramp that starts from an envelope
 * from the end of the queue, which may come out lower: this pass's, and
 * the last */
static double g_dep = TPN_BIG, g_dep_last;
/* how many of the envelopes of a piece came out as before from the ramp to
 * rest at the end of the queue */
static int g_same_end;
/* the smallest limits from the end of the queue to the piece, while no
 * stop or own cap of a piece stored as such lies between (g_eok), and of
 * the move just added; whether this pass has noted those as lowering the
 * end of the queue */
static tpn_lim g_em[2], g_new[2];
static int g_eok, g_gen, g_drops;
/* an envelope from the end of the queue may have come out lower, for
 * what starts from it */
static int g_lzdrop;
/* envelopes from the end of the queue worked out again for lower limits
 * before the limits go to tpn.gen */
#define TPN_GEN_AFTER 64

/* set or clear dependency bit of piece k in envelope h, counting them */
static void depSet(tpn_seg *sg, int h, int k, int on)
{
    unsigned bit = 1u << k;
    if (on && !(sg->dep[h] & bit)) {
        sg->dep[h] |= bit;
        tpn.ndep++;
    } else if (!on && (sg->dep[h] & bit)) {
        sg->dep[h] &= ~bit;
        tpn.ndep--;
    }
}

static double *envSlot(tpn_seg *sg, int k, int hi)
{
    if (k < TPN_NSUB) {
        return hi ? &sg->E_sub_hi[k] : &sg->E_sub[k];
    }
    if (sg->nint == 1) {
        return hi ? &sg->E_int_hi : &sg->E_int;
    }
    return hi ? &sg->E_ip_hi[k - TPN_NSUB] : &sg->E_ip[k - TPN_NSUB];
}

/* the limits of the moves since are lower than the end of the queue had */
static void genAdd(void)
{
    int h;
    if (tpn.ngen == TPN_GENS) {
        /* the oldest two as one: the older stays lower than it was */
        int k;
        for (h = 0; h < 2; h++) {
            tpn.gen[1].A[h] = tpnMin(tpn.gen[1].A[h], tpn.gen[0].A[h]);
            tpn.gen[1].J[h] = tpnMin(tpn.gen[1].J[h], tpn.gen[0].J[h]);
            tpn.gen[1].V[h] = tpnMin(tpn.gen[1].V[h], tpn.gen[0].V[h]);
        }
        for (k = 1; k < tpn.ngen; k++) {
            tpn.gen[k - 1] = tpn.gen[k];
        }
        tpn.ngen--;
    }
    tpn.gen[tpn.ngen].s = tpn.epoch;
    for (h = 0; h < 2; h++) {
        tpn.gen[tpn.ngen].A[h] = g_new[h].A * TPN_BRAKE_SCALE;
        tpn.gen[tpn.ngen].J[h] = g_new[h].J * TPN_BRAKE_SCALE;
        tpn.gen[tpn.ngen].V[h] = g_new[h].V;
    }
    tpn.ngen++;
    g_gen = 1;
    g_lzdrop = 1;
}

/* Store envelope h of piece k of sg, starting at Pa, from ev, counting it
 * unchanged; *dep tells whether the value stored comes from the end of the
 * queue. A move further back than the last two keeps the higher of the
 * old and new values while the ramp of the old one still holds: the ramps
 * kept are picked from where the queue ends, so the new value may come
 * out lower where the controller has already gone by the old one. A
 * blend added with lower limits than the end of the queue had lowers it
 * for real. The ramp to rest at the end of the queue is stored as such,
 * also where it gives no less than the others, and the runtime works it
 * out where the queue ends then: with the same limits as before, the
 * piece is left as it is. A piece at its own cap is stored as such: the
 * pass ends there, where a value from the end would send it to the start
 * of the queue on every add with lower limits. Returns nonzero if stored
 * from the end. */
static int envStore(tpn_seg *sg, int k, int h, double *E, tpn_env const *ev, double Pa,
        int keep, int *same, int *dep)
{
    double *dst = envSlot(sg, k, h);
    tpn_ramp *rdst = h ? &sg->R_hi[k] : &sg->R[k];
    tpn_ramp const *r = &ev->def;
    unsigned bit = 1u << k;
    tpn_ramp lz;
    int end = r->J > 0.0 && r->S == g_end;
    if (end) {
        lz = *r;
    } else if (g_eok && ev->ddep && !ev->capped && *E <= g_em[h].V) {
        lz.A = g_em[h].A * TPN_BRAKE_SCALE;
        lz.J = g_em[h].J * TPN_BRAKE_SCALE;
        lz.V = g_em[h].V;
        end = tpnMin(lz.V, tpnRestReach(lz.A, lz.J, g_end - Pa)) >= *E;
    }
    if (end && keep && tpnRampToEnd(rdst)) {
        tpn_ramp now;
        tpnEndRamp(rdst, h, g_end, &now);
        /* the move added lowered the limits: past a few pieces worked out
         * again, the rest takes them from tpn.gen */
        if (!g_gen && (lz.A < now.A || lz.J < now.J || lz.V < now.V)
                && ++g_drops > TPN_GEN_AFTER) {
            genAdd();
            tpnEndRamp(rdst, h, g_end, &now);
        }
        if (now.A == lz.A && now.J == lz.J && now.V == lz.V) {
            /* the highest value what starts from it may count on, but
             * where the limits came down for every older piece */
            if (*E >= *dst) {
                *dst = *E;
            } else if (g_gen) {
                g_low = tpnMin(g_low, Pa);
                *dst = *E;
            }
            *dep = 1;
            g_same_end++;
            return 1;
        }
    }
    /* a ramp from the end of the queue across an own cap or a stop is not
     * kept: the pass may end at that cap, and what is behind it starts
     * from there */
    if (keep && *dst >= *E && rdst->S < g_low && !tpnRampToEnd(rdst)
            && !((sg->dep[h] & bit) && rdst->S > g_rst)) {
        *E = *dst;
        *dep = (sg->dep[h] & bit) != 0;
        if (*dep && Pa < g_dep) {
            g_dep = Pa;
        }
        return 0;
    }
    if (*E < *dst) {
        if (Pa < g_low) {
            g_low = Pa;
        }
        if (Pa < g_lowfix) {
            g_lowfix = Pa;
        }
        if (keep && tpnRampToEnd(rdst)) {
            g_lzdrop = 1;
        }
    }
    if (end && keep && !tpnRampToEnd(rdst) && !(sg->dep[h] & bit) && Pa < g_lowfix) {
        /* what starts from it counted it as not from the end of the queue */
        g_low = tpnMin(g_low, Pa);
        g_lowfix = Pa;
    }
    *same = 0;
    *dst = *E;
    if (end) {
        *rdst = lz;
        rdst->S = tpn.epoch;
        rdst->E = -1.0;
        depSet(sg, h, k, 0);
        *dep = 1;
        return 1;
    }
    *rdst = *r;
    *dep = ev->ddep;
    depSet(sg, h, k, *dep);
    if (*dep && Pa < g_dep) {
        g_dep = Pa;
    }
    if (r->S >= g_cut && r->S != g_end && Pa < g_tail) {
        g_tail = Pa;
    }
    return 0;
}

static void tpnEnvFix(tpn_seg *sg)
{
    double S = tpnQueueEnd();
    int k, h;
    for (k = 0; k < tpnPieces(sg); k++) {
        double Pa, Pb, E, E_hi;
        tpn_lim const *lim, *hi;
        if (!tpnPiece(sg, k, &Pa, &Pb, &lim, &hi, &E, &E_hi)) {
            continue;
        }
        for (h = 0; h < 2; h++) {
            tpn_ramp *r = h ? &sg->R_hi[k] : &sg->R[k];
            if (tpnRampToEnd(r)) {
                tpnEndRamp(r, h, S, r);
                *envSlot(sg, k, h) = tpnEndAt(r, Pa);
            }
        }
    }
}

/* the move sg leaves the queue: the queue builds before the one that
 * added the next no longer matter */
static void genTrim(void)
{
    int k, n = 0;
    if (tpn.q_len <= 1) {
        return;
    }
    while (n < tpn.ngen && tpn.gen[n].s <= seg(1)->epoch) {
        n++;
    }
    for (k = n; k < tpn.ngen; k++) {
        tpn.gen[k - n] = tpn.gen[k];
    }
    tpn.ngen -= n;
}

static int depCount(tpn_seg const *sg)
{
    return __builtin_popcount(sg->dep[0]) + __builtin_popcount(sg->dep[1]);
}

void tpnEnvLeave(tpn_seg *sg)
{
    tpnEnvFix(sg);
    genTrim();
    /* the dependent piece furthest back may leave: the next one is no
     * nearer than the end of the move */
    tpn.ndep -= depCount(sg);
    if (tpn.ndep <= 0) {
        tpn.ndep = 0;
        g_dep = TPN_BIG;
    } else if (g_dep < ownedEnd(sg)) {
        g_dep = ownedEnd(sg);
    }
}

void tpnEnvBack(tpn_seg *sg)
{
    if (depCount(sg)) {
        tpn.ndep += depCount(sg);
        g_dep = tpnMin(g_dep, ownedStart(sg));
    }
}

void tpnEnvReset(void)
{
    g_dep = g_tail = TPN_BIG;
    tpn.ndep = 0;
    tpn.ngen = 0;
}

/* Backward envelope from zero speed at the end of the queue and at every
 * stop, for both sets of limits, under the tangential jerk limits: from
 * the envelope at its entry with no acceleration every speed cap and stop
 * after a piece can be met. The runtime checks the caps inside its
 * braking horizon against it; beyond the horizon the envelope carries
 * everything. Before a piece that takes its own cap nothing after it
 * counts: the pass ends at the first such piece left unchanged. */
static void backwardPass(void)
{
    tpn_env lo, hi;
    int i, h;
    /* while the opened caps are the caps, one envelope serves both */
    int one = 1;
    if (tpn.q_len == 0) {
        return;
    }
    tpn_seg *last = seg(tpn.q_len - 1);
    tpn.epoch += 1.0;
    last->epoch = tpn.epoch;
    last->dep[0] = last->dep[1] = 0;
    g_end = tpnQueueEnd();
    g_cut = last->S0 + last->h_in;
    g_tail_last = g_tail;
    g_tail = TPN_BIG;
    g_dep_last = g_dep;
    g_dep = TPN_BIG;
    envStart(&lo, g_end, 0.0, 1);
    envStart(&hi, g_end, 0.0, 1);
    g_chg = tpn.q_len > 1 ? ownedEnd(seg(tpn.q_len - 2)) : TPN_BIG;
    g_low = g_lowfix = g_chg;
    g_eok = 1;
    g_gen = g_drops = g_lzdrop = 0;
    g_rst = TPN_BIG;
    for (h = 0; h < 2; h++) {
        g_em[h].A = g_em[h].J = g_em[h].V = TPN_BIG;
        g_new[h] = g_em[h];
    }
    for (i = 0; i < tpnPieces(last); i++) {
        double Pa, Pb, e, e_hi;
        tpn_lim const *L[2];
        if (tpnPiece(last, i, &Pa, &Pb, &L[0], &L[1], &e, &e_hi)) {
            for (h = 0; h < 2; h++) {
                g_new[h].A = tpnMin(g_new[h].A, limRound(L[h]->A));
                g_new[h].J = tpnMin(g_new[h].J, limRound(L[h]->J));
                g_new[h].V = tpnMin(g_new[h].V, L[h]->V);
            }
        }
    }
    for (i = tpn.q_len - 1; i >= 0; i--) {
        tpn_seg *sg = seg(i);
        int k;
        for (k = tpnPieces(sg) - 1; k >= 0; k--) {
            double Pa, Pb, e, e_hi;
            tpn_lim const *lim, *lh;
            int same = i < tpn.q_len - 2;
            if (!tpnPiece(sg, k, &Pa, &Pb, &lim, &lh, &e, &e_hi)) {
                continue;
            }
            if (one && (lh->V != lim->V || lh->A != lim->A || lh->J != lim->J)) {
                hi = lo;
                one = 0;
            }
            g_em[0].A = tpnMin(g_em[0].A, limRound(lim->A));
            g_em[0].J = tpnMin(g_em[0].J, limRound(lim->J));
            g_em[0].V = tpnMin(g_em[0].V, lim->V);
            g_em[1].A = tpnMin(g_em[1].A, limRound(lh->A));
            g_em[1].J = tpnMin(g_em[1].J, limRound(lh->J));
            g_em[1].V = tpnMin(g_em[1].V, lh->V);
            double E = envPiece(&lo, lim, Pa);
            double E_hi = one ? E : envPiece(&hi, lh, Pa);
            if (one) {
                hi.capped = lo.capped;
            }
            int keep = i < tpn.q_len - 2;
            int dlo, dhi;
            g_same_end = 0;
            int zlo = envStore(sg, k, 0, &E, &lo, Pa, keep, &same, &dlo);
            int zhi = envStore(sg, k, 1, &E_hi, one ? &lo : &hi, Pa, keep, &same, &dhi);
            if (keep) {
                if (one && E_hi != E) {
                    hi = lo;
                    one = 0;
                }
                envRaise(&lo, Pa, E, dlo);
                if (!one) {
                    envRaise(&hi, Pa, E_hi, dhi);
                }
            }
            if (zlo) {
                envFromEnd(&lo, Pa);
            }
            if (zhi && !one) {
                envFromEnd(&hi, Pa);
            }
            /* behind an own cap stored as such the queue end no longer
             * counts for itself */
            if ((lo.capped && !zlo) || (hi.capped && !zhi)) {
                g_eok = 0;
            }
            if (lo.capped || hi.capped) {
                g_rst = Pa;
            }
            /* The pass ends at an own cap stored and left as it was, or
             * where both come from the ramp to rest at the end of the queue
             * as before: so do the pieces before that did, and the others
             * hold as they are while nothing they start from was lowered
             * and none of their ramps starts where the last move was cut.
             * What starts from an envelope from the end of the queue holds
             * while none came out lower, else the pass goes on past it. */
            int dep_ok = !g_lzdrop || Pa < g_dep_last;
            int cap = lo.capped && hi.capped && !zlo && !zhi;
            if (same && ((lo.capped && hi.capped && (cap || dep_ok))
                        || (g_same_end == 2 && g_lowfix == g_chg && Pa < g_tail_last
                            && dep_ok))) {
                /* those further back stay as they are, but behind an own
                 * cap stored as such, which they all start from */
                if (!cap && g_dep_last <= Pa) {
                    g_dep = tpnMin(g_dep, g_dep_last);
                }
                return;
            }
        }
        if (sg->stop_in) {
            envStart(&lo, sg->S0, 0.0, 0);
            envStart(&hi, sg->S0, 0.0, 0);
            one = 1;
            g_eok = 0;
            g_rst = sg->S0;
        }
    }
}

static void blendBuild(tpn_seg const *prev, tpn_seg const *sg, double h, tpn_blend *b)
{
    tpn_vec p0, d0, dd0, p1, d1, dd1;
    tpnGeomEval(&prev->geom, prev->geom.L - h, &p0, &d0, &dd0);
    tpnGeomEval(&sg->geom, h, &p1, &d1, &dd1);
    tpnBlendInit(b, 2.0 * h, &p0, &d0, &dd0, &p1, &d1, &dd1);
}

/* Distance of the blend point at sigma from the path. Once the distance
 * to the nearer move is no more than floor, the other one cannot lift
 * the result above floor, and is skipped. */
static double blendDevAt(tpn_seg const *prev, tpn_seg const *sg, tpn_blend const *b,
        double sigma, tpn_vec const *w, double floor)
{
    tpn_vec p;
    tpnBlendEval(b, sigma, &p, 0);
    int first_prev = sigma < 0.5 * b->H;
    /* the blend leaves prev and joins sg within H of the corner */
    double plo = prev->geom.L - b->H, phx = prev->geom.L;
    double d = first_prev ? tpnGeomDist(&prev->geom, &p, w, plo, phx)
                          : tpnGeomDist(&sg->geom, &p, w, 0.0, b->H);
    if (d <= floor) {
        return d;
    }
    return tpnMin(d, first_prev ? tpnGeomDist(&sg->geom, &p, w, 0.0, b->H)
                                : tpnGeomDist(&prev->geom, &p, w, plo, phx));
}

/* Weighted distance of the blend point at sigma from the corner. */
static double blendCornerAt(tpn_blend const *b, double sigma, tpn_vec const *c,
        tpn_vec const *w)
{
    tpn_vec p;
    double d2 = 0.0;
    int i;
    tpnBlendEval(b, sigma, &p, 0);
    for (i = 0; i < TPN_NAX; i++) {
        double d = w->v[i] * (p.v[i] - c->v[i]);
        d2 += d * d;
    }
    return sqrt(d2);
}

/* How far the blend passes from the programmed corner, weighted as
 * blendDeviation(): G64 P bounds the distance from the corner point, as
 * tpmod and Fanuc take it, which also catches a reversal the blend runs
 * short of along the line. Sampled, then refined around the nearest
 * sample. */
static double blendCornerReach(tpn_seg const *prev, tpn_blend const *b, tpn_vec const *w)
{
    tpn_vec const *c = &prev->geom.p1;
    double best = TPN_BIG, h = b->H / TPN_DEV_SAMPLES;
    int k, kmin = 0;
    for (k = 0; k <= TPN_DEV_SAMPLES; k++) {
        double d = blendCornerAt(b, h * k, c, w);
        if (d < best) {
            best = d;
            kmin = k;
        }
    }
    double const g = 0.6180339887498949;
    double lo = h * tpnMax(0, kmin - 1), hi = h * tpnMin(TPN_DEV_SAMPLES, kmin + 1);
    double m1 = hi - g * (hi - lo), m2 = lo + g * (hi - lo);
    double d1 = blendCornerAt(b, m1, c, w);
    double d2 = blendCornerAt(b, m2, c, w);
    for (k = 0; k < TPN_DEV_REFINE; k++) {
        if (d1 < d2) {
            hi = m2;
            m2 = m1;
            d2 = d1;
            m1 = hi - g * (hi - lo);
            d1 = blendCornerAt(b, m1, c, w);
        } else {
            lo = m1;
            m1 = m2;
            d1 = d2;
            m2 = lo + g * (hi - lo);
            d2 = blendCornerAt(b, m2, c, w);
        }
    }
    return tpnMin(best, tpnMin(d1, d2));
}

/* Largest distance of the blend from the programmed path, the linear
 * axes in units of G64 P and the angular ones in units of G64 E, so a
 * value up to 1 keeps every blend point within P and E of one point of
 * the path, and the corner within P and E of the blend. Sampled, then
 * refined around the worst sample; a sample past enough is returned as
 * it is. */
static double blendDeviation(tpn_seg const *prev, tpn_seg const *sg, tpn_blend const *b,
        tpn_vec const *w, double enough)
{
    double dev = 0.0, h = b->H / TPN_DEV_SAMPLES;
    int k, kmax = 1;
    for (k = 1; k < TPN_DEV_SAMPLES; k++) {
        double d = blendDevAt(prev, sg, b, h * k, w, dev);
        if (d > dev) {
            dev = d;
            kmax = k;
        }
        if (dev > enough) {
            return dev;
        }
    }
    /* golden section, one new point per step */
    double const g = 0.6180339887498949;
    double lo = h * (kmax - 1), hi = h * (kmax + 1);
    double m1 = hi - g * (hi - lo), m2 = lo + g * (hi - lo);
    double d1 = blendDevAt(prev, sg, b, m1, w, -1.0);
    double d2 = blendDevAt(prev, sg, b, m2, w, -1.0);
    for (k = 0; k < TPN_DEV_REFINE; k++) {
        if (d1 > d2) {
            hi = m2;
            m2 = m1;
            d2 = d1;
            m1 = hi - g * (hi - lo);
            d1 = blendDevAt(prev, sg, b, m1, w, -1.0);
        } else {
            lo = m1;
            m1 = m2;
            d1 = d2;
            m2 = lo + g * (hi - lo);
            d2 = blendDevAt(prev, sg, b, m2, w, -1.0);
        }
    }
    return tpnMax(tpnMax(dev, tpnMax(d1, d2)), blendCornerReach(prev, b, w));
}

/* ---------------------------------------------------------------- joints
 *
 * With kinematics other than the identity each joint is one more channel
 * of the limits, with its own derivative bounds per piece. The
 * kinematics is asked only at anchors along each move: the joints and
 * the Jacobian there, so q' = J P' is exact at every anchor; q'' and q'''
 * come from how q' changes between anchors. A blend asks nothing: near
 * the corner J is the corner's plus its rate along each move, and the
 * blend's own polynomial gives the rest. */

#define TPN_JANCH_MAX 32
/* anchors per degree of rotary travel and per unit of length */
#define TPN_JANCH_DEG 0.5
#define TPN_JANCH_LEN 0.05
#define TPN_JPART_SAMPLES 5
/* for the peaks of q''' between anchors or samples */
#define TPN_JMARGIN 1.1
/* for the peaks between the samples of a blend part */
#define TPN_JPART_MARGIN 1.03

static int jointsOn(tpn_seg const *sg)
{
    if (!tpn.kins.inverse || !tpn.kins.identity || !tpn.kins.joints) {
        return 0;
    }
    if (sg->sync == TC_SYNC_POSITION || tpn.kins.identity()) {
        return 0;
    }
    return tpn.kins.joints() > 0;
}

static void readJointLimits(TP_STRUCT const *tp, tpn_jlim *jl)
{
    int trapezoid = tpn.emcmotStatus->planner_type != 1;
    int j;
    jl->n = tpn.kins.joints();
    if (jl->n > TPN_NJ) {
        jl->n = TPN_NJ;
    }
    for (j = 0; j < jl->n; j++) {
        double v = tpn.kins.joint_vel_limit ? tpn.kins.joint_vel_limit(j) : 0.0;
        double a = tpn.kins.joint_acc_limit ? tpn.kins.joint_acc_limit(j) : 0.0;
        double k = tpn.kins.joint_jerk_limit ? tpn.kins.joint_jerk_limit(j) : 0.0;
        jl->vel[j] = v > 0.0 ? v * TPN_LIMIT_SCALE : TPN_BIG;
        jl->acc[j] = a > 0.0 ? a * TPN_LIMIT_SCALE : TPN_BIG;
        double jtrap = jl->acc[j] / (2.0 * tp->cycleTime);
        jl->jerk[j] = trapezoid || k <= 0.0 ? jtrap : tpnMin(k * TPN_LIMIT_SCALE, jtrap);
    }
}

/* the Jacobian at the joints q of pose p, differenced from the inverse
 * where the module has none */
static int jacobianAt(double const *q, tpn_vec const *p, double J[][TPN_NAX])
{
    EmcPose pose;
    int a, j, n = tpn.jl.n;
    tpnPoseFromVec(&pose, p);
    if (tpn.kins.jacobian && tpn.kins.jacobian(q, &pose, J) == 0) {
        return 0;
    }
    for (a = 0; a < TPN_NAX; a++) {
        double qp[TPN_NJ], qm[TPN_NJ];
        double h = 1e-4;
        tpn_vec pp = *p, pm = *p;
        pp.v[a] += h;
        pm.v[a] -= h;
        for (j = 0; j < n; j++) {
            qp[j] = qm[j] = q[j];
        }
        tpnPoseFromVec(&pose, &pp);
        if (tpn.kins.inverse(&pose, qp) != 0) {
            return -1;
        }
        tpnPoseFromVec(&pose, &pm);
        if (tpn.kins.inverse(&pose, qm) != 0) {
            return -1;
        }
        for (j = 0; j < n; j++) {
            J[j][a] = (qp[j] - qm[j]) / (2.0 * h);
        }
    }
    return 0;
}

/* Where a joint turns faster than the anchors follow (near a singular
 * pose) an interval between two points is halved, at most
 * TPN_JHALVE_DEPTH times, the joints carried to the new point by the
 * Jacobian; at most TPN_JHALVE_CALLS Jacobians per move go to it. */
#define TPN_JHALVE_DEPTH 5
#define TPN_JHALVE_CALLS 24
#define TPN_JPTS (TPN_JANCH_MAX + 2 + TPN_JHALVE_CALLS)
/* A joint's rate that bends between three points is followed to its peak:
 * from this share of the joint's limit at the move's speed, in at most
 * this many halvings, and the move is sampled again through at most this
 * many peaks the points did not show. */
#define TPN_JPEAK_FLOOR 1e-5
#define TPN_JPEAK_STEPS 32
#define TPN_JPEAK_MAX 2

/* the points along a move where q' is known, in order */
static struct {
    int n, calls;
    double u[TPN_JPTS];
    double qd[TPN_JPTS][TPN_NJ];
    /* joints and Jacobian at the last point, for carrying on */
    double q[TPN_NJ], J[TPN_NJ][TPN_NAX];
    tpn_vec p;
    /* q' is read from the inverse along the path, see pathPoint() */
    int path;
    /* the Jacobian did not tell the joints' rates: read them that way */
    int doubt;
    /* the step q' is differenced over along the path */
    double h;
    /* 1 + the joint whose rate between point i - 1 and point i the points
     * do not tell, 0 for none; and the same for the next point added */
    int lost[TPN_JPTS], lost_next;
    /* the joints at each point, to seed the inverse from */
    double qs[TPN_JPTS][TPN_NJ];
    /* where a joint's rate peaks between the points, and the joint */
    double peak[TPN_JPEAK_MAX];
    int peak_j[TPN_JPEAK_MAX], npeak;
    /* the move sampled, when it is steered through a pole */
    tpn_seg const *steer;
} jp;

static void jpAdd(double u, double const *qd, double const *q, double J[][TPN_NAX],
        tpn_vec const *p)
{
    int j, a;
    jp.u[jp.n] = u;
    for (j = 0; j < tpn.jl.n; j++) {
        jp.qd[jp.n][j] = qd[j];
        jp.q[j] = jp.qs[jp.n][j] = q[j];
        for (a = 0; a < TPN_NAX; a++) {
            jp.J[j][a] = J[j][a];
        }
    }
    jp.p = *p;
    jp.lost[jp.n] = jp.lost_next;
    jp.lost_next = 0;
    jp.n++;
}

/* A Jacobian differenced from the inverse across each pose axis steps
 * over a pole that is nearer than its step and reads a joint turning half
 * round, and on the pole it reads that of every pose axis; and a joint
 * that peaks between two points, however many are put between, is not in
 * the rates at the points. Where the Jacobian does not give the rate the
 * joints have along the move at one of its ends, or the points run out
 * with a joint still turning fast, the move is read again from the
 * inverse along the path itself: seeded from point to point, so that it
 * stays on the solution the joints follow, q' the difference either side
 * of a point and at an end of the move the one on the inside, so that a
 * move onto or off a pole has the rate it arrives or leaves with. A line
 * run by the angle of a swing is always read so. */
static int inverseAt(tpn_geom const *g, double u, double *q)
{
    tpn_vec p;
    EmcPose pose;
    tpnGeomEval(g, u, &p, 0, 0);
    tpnPoseFromVec(&pose, &p);
    if (jp.steer) {
        /* the tip on the line, the tool where the steered joints point
         * it, as motion runs it */
        tpn_seg const *sg = jp.steer;
        double qs[TP_KINS_MAX_JOINTS], f = g->L > 0.0 ? u / g->L : 1.0;
        EmcPose dir;
        int i;
        for (i = 0; i < TPN_NJ; i++) {
            qs[i] = q[i];
        }
        for (i = 0; i < sg->steer_n; i++) {
            qs[sg->steer_joint[i]] = sg->steer_from[i] + f * (sg->steer_to[i] - sg->steer_from[i]);
        }
        if (tpn.kins.forward(qs, &dir) != 0) {
            return -1;
        }
        pose.a = dir.a;
        pose.b = dir.b;
        pose.c = dir.c;
    }
    return tpn.kins.inverse(&pose, q);
}

/* q' at u; q holds the joints at the last point, or with have those at u
 * already, and is left with those at u. The difference stops short of the
 * end of the move: on a pole the inverse leaves the joint that turns
 * there where its seed has it, which is not where it was heading. At the
 * start that is a turn the joints do make. */
static int pathPoint(tpn_geom const *g, double u, int have, double *q, double *qd)
{
    double h = jp.h, ua = tpnMax(u - h, 0.0), ub = tpnMin(u + h, g->L - 0.25 * h);
    double qa[TPN_NJ], qb[TPN_NJ];
    int j;
    if (ub <= ua) {
        return -1;
    }
    if (have) {
        for (j = 0; j < TPN_NJ; j++) {
            qa[j] = q[j];
        }
        if (ua != u && inverseAt(g, ua, qa) != 0) {
            return -1;
        }
        for (j = 0; j < TPN_NJ; j++) {
            qb[j] = ub > u ? q[j] : qa[j];
        }
        if (inverseAt(g, ub, qb) != 0) {
            return -1;
        }
    } else {
        /* on the way from the last point: ua, then u and ub in order */
        if (inverseAt(g, ua, q) != 0) {
            return -1;
        }
        for (j = 0; j < TPN_NJ; j++) {
            qa[j] = qb[j] = q[j];
        }
        if (ub < u && inverseAt(g, ub, qb) != 0) {
            return -1;
        }
        if (ub < u) {
            for (j = 0; j < TPN_NJ; j++) {
                q[j] = qb[j];
            }
        }
        if (inverseAt(g, u, q) != 0) {
            return -1;
        }
        if (ub >= u) {
            for (j = 0; j < TPN_NJ; j++) {
                qb[j] = q[j];
            }
            if (ub > u && inverseAt(g, ub, qb) != 0) {
                return -1;
            }
        }
    }
    for (j = 0; j < tpn.jl.n; j++) {
        qd[j] = (qb[j] - qa[j]) / (ub - ua);
    }
    return 0;
}

/* Does a joint that matters at the feed vmax move over the interval du,
 * from qa to qb, other than its rates at both ends say (a and b): it
 * peaks or jumps between them. Its number + 1, or 0. */
static int jointStray(double const *qa, double const *qb, double const *a, double const *b,
        double du, double vmax)
{
    int j;
    for (j = 0; j < tpn.jl.n; j++) {
        double moved = qb[j] - qa[j], told = 0.5 * (a[j] + b[j]) * du;
        double m = tpnMax(fabs(moved), fabs(told));
        if (m * vmax < 0.5 * tpn.jl.vel[j] * du) {
            continue;
        }
        if (fabs(moved - told) > 0.25 * m) {
            return j + 1;
        }
    }
    return 0;
}

/* q' = J P' at u, the joints carried from the last point by the mean of
 * the Jacobians at both ends (Heun), the one here taken at the joints the
 * last one alone gives */
static int jointPoint(tpn_geom const *g, double u, double *q, double J[][TPN_NAX], double *qd,
        tpn_vec *p)
{
    tpn_vec d1;
    int j, a;
    tpnGeomEval(g, u, p, &d1, 0);
    for (j = 0; j < tpn.jl.n; j++) {
        double s = 0.0;
        for (a = 0; a < TPN_NAX; a++) {
            s += jp.J[j][a] * (p->v[a] - jp.p.v[a]);
        }
        q[j] = jp.q[j] + s;
    }
    if (jacobianAt(q, p, J) != 0) {
        return -1;
    }
    jp.calls++;
    for (j = 0; j < tpn.jl.n; j++) {
        double s = 0.0;
        for (a = 0; a < TPN_NAX; a++) {
            s += (J[j][a] - jp.J[j][a]) * (p->v[a] - jp.p.v[a]);
        }
        q[j] += 0.5 * s;
    }
    for (j = 0; j < tpn.jl.n; j++) {
        double s = 0.0;
        for (a = 0; a < TPN_NAX; a++) {
            s += J[j][a] * d1.v[a];
        }
        qd[j] = s;
    }
    return 0;
}

/* Does the interval of length du from the last point, q' = a, to q' = b
 * need a point between: a joint that matters at the feed vmax changes
 * its rate by half, or its q'' changes enough from the interval before
 * (slope c) that q' could peak a quarter above the points. */
static int jointFast(double const *a, double const *b, double du, double vmax)
{
    int j;
    double const *c = jp.n > 1 ? jp.qd[jp.n - 2] : 0;
    double dc = jp.n > 1 ? jp.u[jp.n - 1] - jp.u[jp.n - 2] : 0.0;
    for (j = 0; j < tpn.jl.n; j++) {
        double m = tpnMax(fabs(a[j]), fabs(b[j]));
        if (m * vmax < 0.5 * tpn.jl.vel[j]) {
            continue;
        }
        if (fabs(b[j] - a[j]) > 0.5 * m) {
            return 1;
        }
        if (c && 0.125 * fabs(b[j] - a[j] - (a[j] - c[j]) * du / dc) > 0.25 * m) {
            return 1;
        }
    }
    return 0;
}

/* The points between the last one and ub (q' = qdb, joints qb where q'
 * is read along the path) the joints need. Where the points run out with
 * a joint still moving other than its rates say, the interval is marked:
 * its rate there is not known, and jointParts() takes it for singular. */
static int jointHalve(tpn_geom const *g, double ub, double const *qdb, double const *qb,
        double vmax, int depth)
{
    static double qs[TPN_JHALVE_DEPTH][TPN_NJ], qds[TPN_JHALVE_DEPTH][TPN_NJ];
    static double Js[TPN_JHALVE_DEPTH][TPN_NJ][TPN_NAX];
    double ua = jp.u[jp.n - 1];
    double qe[TPN_NJ], qde[TPN_NJ];
    tpn_vec p;
    int j, stray = jp.path ? jointStray(jp.q, qb, jp.qd[jp.n - 1], qdb, ub - ua, vmax) : 0;
    int peak = 0;
    double um = 0.5 * (ua + ub);
    for (j = 0; j < jp.npeak; j++) {
        /* a peak the points did not show becomes a point */
        if (jp.peak[j] > ua + 1e-9 * g->L && jp.peak[j] < ub - 1e-9 * g->L) {
            peak = jp.peak_j[j] + 1;
            um = jp.peak[j];
            break;
        }
    }
    if (!stray && !peak && !jointFast(jp.qd[jp.n - 1], qdb, ub - ua, vmax)) {
        return 0;
    }
    if (depth >= TPN_JHALVE_DEPTH || jp.calls >= TPN_JHALVE_CALLS) {
        jp.lost_next = stray ? stray : peak;
        jp.doubt = 1;
        return 0;
    }
    if (jp.path) {
        int had = jp.n;
        for (j = 0; j < TPN_NJ; j++) {
            qs[depth][j] = jp.q[j];
        }
        if (pathPoint(g, um, 0, qs[depth], qds[depth]) != 0) {
            return -1;
        }
        jp.calls++;
        if (jointHalve(g, um, qds[depth], qs[depth], vmax, depth + 1) != 0) {
            return -1;
        }
        if (jp.n > had) {
            /* again from the nearest point: the joints here may be on
             * another solution seen from there */
            for (j = 0; j < TPN_NJ; j++) {
                qs[depth][j] = jp.q[j];
            }
            if (pathPoint(g, um, 0, qs[depth], qds[depth]) != 0) {
                return -1;
            }
        }
        tpnGeomEval(g, um, &p, 0, 0);
        jpAdd(um, qds[depth], qs[depth], Js[depth], &p);
        /* and the end of the interval from the point just added */
        for (j = 0; j < TPN_NJ; j++) {
            qe[j] = jp.q[j];
        }
        if (pathPoint(g, ub, 0, qe, qde) != 0) {
            return -1;
        }
        return jointHalve(g, ub, qde, qe, vmax, depth + 1);
    }
    if (jointPoint(g, um, qs[depth], Js[depth], qds[depth], &p) != 0) {
        return -1;
    }
    if (jointHalve(g, um, qds[depth], 0, vmax, depth + 1) != 0) {
        return -1;
    }
    jpAdd(um, qds[depth], qs[depth], Js[depth], &p);
    return jointHalve(g, ub, qdb, 0, vmax, depth + 1);
}

/* at most TPN_NINT parts, each a run of the intervals between points */
static void jointParts(tpn_seg const *sg, double vmax, tpn_jb *jb, tpn_jb *jbp, int *nint,
        double *u_int)
{
    static double m1[TPN_JPTS][TPN_NJ], m2[TPN_JPTS][TPN_NJ], m3[TPN_JPTS][TPN_NJ];
    static double t[TPN_JPTS], v[TPN_JPTS];
    static int end[TPN_JPTS], nxt[TPN_JPTS];
    int N = jp.n - 1, n = tpn.jl.n, i, j, k;
    double ttot = 0.0;
    /* q''' at each inner point, from the slopes on either side */
    for (j = 0; j < n; j++) {
        double d3[TPN_JPTS];
        d3[0] = d3[N] = 0.0;
        for (i = 1; i < N; i++) {
            double h0 = jp.u[i] - jp.u[i - 1], h1 = jp.u[i + 1] - jp.u[i];
            double s0 = (jp.qd[i][j] - jp.qd[i - 1][j]) / h0;
            double s1 = (jp.qd[i + 1][j] - jp.qd[i][j]) / h1;
            d3[i] = (s1 - s0) / (0.5 * (h0 + h1));
        }
        tpn.jhead.G2[j] = fabs(d3[1]) * TPN_JMARGIN;
        for (i = 0; i < N; i++) {
            /* q' strays from the line through two points by at most h^2/8
             * of its curvature, and away from zero only where it bends
             * that way: q''' from the points at both ends */
            double h = jp.u[i + 1] - jp.u[i];
            double c3 = tpnMax(fabs(d3[i]), fabs(d3[i + 1])) * TPN_JMARGIN;
            double sg = jp.qd[i][j] + jp.qd[i + 1][j] >= 0.0 ? -1.0 : 1.0;
            double out = tpnMax(0.0, tpnMax(sg * d3[i], sg * d3[i + 1])) * TPN_JMARGIN;
            m3[i][j] = c3;
            m1[i][j] = tpnMax(fabs(jp.qd[i][j]), fabs(jp.qd[i + 1][j])) + 0.125 * h * h * out;
            m2[i][j] = fabs(jp.qd[i + 1][j] - jp.qd[i][j]) / h + 0.5 * h * c3;
            if (jp.lost[i + 1] == j + 1) {
                /* no speed is known to be slow enough for it here */
                m1[i][j] = TPN_BIG;
            }
        }
    }
    /* the speed each interval allows its joints, and its time at it */
    for (i = 0; i < N; i++) {
        double vi = vmax;
        for (j = 0; j < n; j++) {
            if (m1[i][j] > TPN_TINY) {
                vi = tpnMin(vi, tpn.jl.vel[j] / m1[i][j]);
            }
            if (m2[i][j] > TPN_TINY) {
                vi = tpnMin(vi, sqrt(0.5 * tpn.jl.acc[j] / m2[i][j]));
            }
            if (m3[i][j] > TPN_TINY) {
                vi = tpnMin(vi, cbrt(0.25 * tpn.jl.jerk[j] / m3[i][j]));
            }
        }
        v[i] = tpnMax(vi, TPN_TINY);
        t[i] = (jp.u[i + 1] - jp.u[i]) / v[i];
        ttot += t[i];
        end[i] = i + 1;
        nxt[i] = i + 1;
    }
    /* join the neighbours that lose the least time by it, down to
     * TPN_NINT parts, and any whose join costs less than a tenth of a
     * percent of the move */
    int parts = N;
    for (;;) {
        int best = -1;
        double dbest = TPN_BIG;
        for (i = 0; nxt[i] < N; i = nxt[i]) {
            int b = nxt[i];
            double d = (jp.u[end[b]] - jp.u[i]) / tpnMin(v[i], v[b]) - t[i] - t[b];
            if (d < dbest) {
                dbest = d;
                best = i;
            }
        }
        if (best < 0 || (parts <= TPN_NINT && dbest > 1e-3 * ttot)) {
            break;
        }
        int b = nxt[best];
        v[best] = tpnMin(v[best], v[b]);
        t[best] = (jp.u[end[b]] - jp.u[best]) / v[best];
        end[best] = end[b];
        nxt[best] = nxt[b];
        parts--;
    }
    for (j = 0; j < TPN_NJ; j++) {
        jb->G[j] = jb->G1s[j] = jb->G1u[j] = jb->G2s[j] = jb->G2m[j] = jb->G2u[j] = 0.0;
    }
    *nint = 0;
    for (i = 0; i < N; i = nxt[i]) {
        tpn_jb *b = &jbp[*nint];
        u_int[*nint] = *nint == 0 ? 0.0 : jp.u[i];
        for (j = 0; j < TPN_NJ; j++) {
            b->G[j] = b->G1s[j] = b->G1u[j] = b->G2s[j] = b->G2m[j] = b->G2u[j] = 0.0;
        }
        for (k = i; k < end[i]; k++) {
            for (j = 0; j < n; j++) {
                b->G[j] = tpnMax(b->G[j], m1[k][j]);
                b->G1s[j] = tpnMax(b->G1s[j], m2[k][j]);
                b->G2s[j] = tpnMax(b->G2s[j], m3[k][j]);
            }
        }
        for (j = 0; j < n; j++) {
            jb->G[j] = tpnMax(jb->G[j], b->G[j]);
            jb->G1s[j] = tpnMax(jb->G1s[j], b->G1s[j]);
            jb->G2s[j] = tpnMax(jb->G2s[j], b->G2s[j]);
        }
        (*nint)++;
    }
    u_int[*nint] = sg->geom.L;
}

/* A blend takes the Jacobian at the corner plus its rate along each move
 * there. Walking in from each end, the points where q' strays from what
 * that model gives by more than TPN_JMODEL_TOL of the move's largest q'
 * bound how far a blend may reach: hin from the start, hout from the end. */
#define TPN_JMODEL_TOL 0.03

static void jointReach(tpn_geom const *g, tpn_jend const *head, tpn_jend const *tail,
        double vmax, double *hin, double *hout)
{
    double r0[TPN_NJ], r1[TPN_NJ], sc[TPN_NJ];
    tpn_vec p, d1, d2;
    int N = jp.n - 1, n = tpn.jl.n, i, j, a;
    for (j = 0; j < n; j++) {
        sc[j] = 0.0;
        for (i = 0; i <= N; i++) {
            sc[j] = tpnMax(sc[j], fabs(jp.qd[i][j]));
        }
        /* joints that stay far from their limit at the feed do not count */
        if (4.0 * sc[j] * vmax < tpn.jl.vel[j]) {
            sc[j] = -1.0;
        }
    }
    /* d/du of q' = J P' is J' P' + J P'' */
    tpnGeomEval(g, 0.0, &p, &d1, &d2);
    for (j = 0; j < n; j++) {
        double s = 0.0;
        for (a = 0; a < TPN_NAX; a++) {
            s += head->D[j][a] * d1.v[a] + head->J[j][a] * d2.v[a];
        }
        r0[j] = s;
    }
    tpnGeomEval(g, g->L, &p, &d1, &d2);
    for (j = 0; j < n; j++) {
        double s = 0.0;
        for (a = 0; a < TPN_NAX; a++) {
            s += tail->D[j][a] * d1.v[a] + tail->J[j][a] * d2.v[a];
        }
        r1[j] = s;
    }
    *hin = *hout = TPN_BIG;
    for (i = 1; i <= N && *hin >= TPN_BIG; i++) {
        for (j = 0; j < n; j++) {
            double m = jp.qd[0][j] + r0[j] * jp.u[i];
            double off = fabs(m - jp.qd[i][j]);
            if (sc[j] > 0.0 && off > TPN_JMODEL_TOL * sc[j]) {
                /* the model strays with the square of the distance */
                *hin = tpnMin(*hin, tpnMax(jp.u[i - 1],
                        jp.u[i] * sqrt(TPN_JMODEL_TOL * sc[j] / off)));
            }
        }
    }
    for (i = N - 1; i >= 0 && *hout >= TPN_BIG; i--) {
        for (j = 0; j < n; j++) {
            double m = jp.qd[N][j] + r1[j] * (jp.u[i] - g->L);
            double off = fabs(m - jp.qd[i][j]);
            if (sc[j] > 0.0 && off > TPN_JMODEL_TOL * sc[j]) {
                *hout = tpnMin(*hout, tpnMax(g->L - jp.u[i + 1],
                        (g->L - jp.u[i]) * sqrt(TPN_JMODEL_TOL * sc[j] / off)));
            }
        }
    }
}

/* jointAnchors() with q' from the Jacobian, or with path from the inverse
 * along the path; 1 where the Jacobian is asked for and does not tell the
 * joints' rates. */
/* The fastest joint j goes near point i, which its rate bends at: 1 and
 * the place in us if that is faster than the points show and fast enough
 * to count. The rate of a joint that swings past a pole climbs toward it
 * from far off, and the points may all lie on the slopes. */
static int jointPeak(tpn_geom const *g, int i, int j, double vmax, double *us)
{
    double l = jp.u[i - 1], b = jp.u[i], r = jp.u[i + 1];
    double rb = fabs(jp.qd[i][j]), m0, tol = 1e-9 * g->L;
    int step, k;
    if (fabs(jp.qd[i - 1][j]) > rb) {
        rb = fabs(jp.qd[i - 1][j]);
        r = b;
        b = l;
    }
    if (fabs(jp.qd[i + 1][j]) > rb) {
        rb = fabs(jp.qd[i + 1][j]);
        l = jp.u[i];
        b = r = jp.u[i + 1];
    }
    m0 = rb;
    for (step = 0; step < TPN_JPEAK_STEPS; step++) {
        double um[2] = { 0.5 * (l + b), 0.5 * (b + r) }, best = rb;
        int which = -1;
        for (k = 0; k < 2; k++) {
            double q[TPN_NJ], qd[TPN_NJ];
            int a;
            if (k == 0 ? b - l < tol : r - b < tol) {
                continue;
            }
            for (a = 0; a < TPN_NJ; a++) {
                q[a] = jp.qs[i - 1][a];
            }
            if (pathPoint(g, um[k], 0, q, qd) != 0) {
                return 0;
            }
            if (fabs(qd[j]) > best) {
                best = fabs(qd[j]);
                which = k;
            }
        }
        if (which < 0 || best < rb * (1.0 + 1e-3)) {
            return 0;
        }
        if (which == 0) {
            r = b;
        } else {
            l = b;
        }
        b = um[which];
        rb = best;
        if (rb > 1.5 * m0 && rb * vmax > 0.1 * tpn.jl.vel[j]) {
            *us = b;
            return 1;
        }
    }
    return 0;
}

/* Nonzero if a joint's rate peaks between the points sampled, higher than
 * they show: the peak is noted for the next sampling. */
static int jointHidden(tpn_geom const *g, double vmax)
{
    int i, j, N = jp.n - 1;
    if (jp.npeak >= TPN_JPEAK_MAX) {
        return 0;
    }
    for (i = 1; i < N; i++) {
        double t = (jp.u[i] - jp.u[i - 1]) / (jp.u[i + 1] - jp.u[i - 1]);
        for (j = 0; j < tpn.jl.n; j++) {
            double a = jp.qd[i - 1][j], b = jp.qd[i][j], c = jp.qd[i + 1][j];
            double m = tpnMax(fabs(b), tpnMax(fabs(a), fabs(c))), us;
            if (m * vmax < TPN_JPEAK_FLOOR * tpn.jl.vel[j]
                    || fabs(b - a - (c - a) * t) < 0.1 * m) {
                continue;
            }
            if (jointPeak(g, i, j, vmax, &us)) {
                jp.peak[jp.npeak] = us;
                jp.peak_j[jp.npeak++] = j;
                return 1;
            }
        }
    }
    return 0;
}

static int jointSample(tpn_seg const *sg, double vmax, int path, tpn_jb *jb, tpn_jb *jbp,
        int *nint, double *u_int, double *hin, double *hout, tpn_jend *tail, double *qend)
{
    static double Jh[3][TPN_NJ][TPN_NAX], Jt[3][TPN_NJ][TPN_NAX];
    tpn_geom const *g = &sg->geom;
    double q[TPN_NJ], qd[TPN_NJ], rot = 0.0;
    int n = tpn.jl.n, K, k, j, a;
    int warped = tpnWarped(g);
    int seeded = tpn.jseed_valid && tpn.q_len > 0;
    jp.steer = sg->steer_n ? sg : 0;

    for (a = 0; a < TPN_NAX; a++) {
        if (tpn.ang_mask & (1u << a)) {
            rot = tpnMax(rot, fabs(g->p1.v[a] - g->p0.v[a]));
        }
    }
    K = 3 + (int)ceil(rot * TPN_JANCH_DEG + g->L * TPN_JANCH_LEN);
    if (warped) {
        /* an anchor every few degrees of the swing */
        K = 3 + (int)ceil((g->wto - g->wfrom) * 36.0 / M_PI);
    }
    if (K > TPN_JANCH_MAX) {
        K = TPN_JANCH_MAX;
    }
    double du = g->L / K;
    for (j = 0; j < TPN_NJ; j++) {
        q[j] = 0.0;
    }
    if (seeded) {
        for (j = 0; j < n; j++) {
            q[j] = tpn.jseed[j];
        }
    } else if (tpn.kins.joint_pos) {
        tpn.kins.joint_pos(q);
    }
    jp.n = jp.calls = 0;
    jp.lost_next = 0;
    jp.doubt = 0;
    jp.path = path;
    /* a share of the angle along a line run by the angle of a swing, and
     * of the gap between anchors on a short move */
    jp.h = warped ? 1e-4 * g->L : tpnMin(1e-4, 0.25 * du);
    for (k = 0; k <= K; k++) {
        tpn_vec p, d1;
        EmcPose pose;
        double (*Jk)[TPN_NAX] = k < 3 ? Jh[k] : Jt[k % 3];
        double u = k == K ? g->L : du * k;
        int exact = 1;
        tpnGeomEval(g, u, &p, &d1, 0);
        tpnPoseFromVec(&pose, &p);
        if (k == 0) {
            /* the previous move ended here, or the machine stands here */
            if (!seeded && tpn.kins.inverse(&pose, q) != 0) {
                return -1;
            }
        }
        if (jp.path) {
            /* the joints follow the path from point to point */
            int had = jp.n;
            if (pathPoint(g, u, k == 0, q, qd) != 0) {
                return -1;
            }
            if (k > 0) {
                if (jointHalve(g, u, qd, q, vmax, 0) != 0) {
                    return -1;
                }
                if (jp.n > had) {
                    for (j = 0; j < TPN_NJ; j++) {
                        q[j] = jp.q[j];
                    }
                    if (pathPoint(g, u, 0, q, qd) != 0) {
                        return -1;
                    }
                }
            }
            /* the Jacobian only for the blends at the ends, which a line
             * run by the angle of a swing or steered has none of */
            if (!warped && !jp.steer && (k < 3 || k >= K - 2)) {
                if (k == 0 && seeded && tpn.jtail.valid) {
                    for (j = 0; j < n; j++) {
                        for (a = 0; a < TPN_NAX; a++) {
                            Jk[j][a] = tpn.jtail.J[j][a];
                        }
                    }
                } else if (jacobianAt(q, &p, Jk) != 0) {
                    return -1;
                }
            }
            jpAdd(u, qd, q, Jk, &p);
            if (k == K && tpn.kins.end_joints) {
                /* motion checked this endpoint against the joint limits
                 * and kept the joints: the next move is seeded from them */
                double qm[TP_KINS_MAX_JOINTS];
                if (tpn.kins.end_joints(&pose, qm)) {
                    for (j = 0; j < n; j++) {
                        q[j] = qm[j];
                    }
                }
            }
        } else {
            if (k == 0) {
                /* above */
            } else if (k == K && tpn.kins.end_joints) {
                /* motion checked this endpoint against the joint limits and
                 * kept the joints, seeded from the queue end as here */
                double qm[TP_KINS_MAX_JOINTS];
                if (tpn.kins.end_joints(&pose, qm)) {
                    for (j = 0; j < n; j++) {
                        q[j] = qm[j];
                    }
                } else if (tpn.kins.inverse(&pose, q) != 0) {
                    return -1;
                }
            } else if (k < K) {
                /* between the ends q only places the Jacobian: carry it along
                 * the path instead of paying an inverse, which may iterate */
                exact = 0;
            } else if (tpn.kins.inverse(&pose, q) != 0) {
                return -1;
            }
            if (k == 0 && seeded && tpn.jtail.valid) {
                /* and left its Jacobian there */
                for (j = 0; j < n; j++) {
                    for (a = 0; a < TPN_NAX; a++) {
                        Jk[j][a] = tpn.jtail.J[j][a];
                    }
                }
            } else if (!exact) {
                if (jointPoint(g, u, q, Jk, qd, &p) != 0) {
                    return -1;
                }
                jp.calls--;
            } else if (jacobianAt(q, &p, Jk) != 0) {
                return -1;
            }
            if (exact) {
                for (j = 0; j < n; j++) {
                    double s = 0.0;
                    for (a = 0; a < TPN_NAX; a++) {
                        s += Jk[j][a] * d1.v[a];
                    }
                    qd[j] = s;
                }
            }
            if (k == 0 || k == K) {
                /* the joints are known here: do they leave or arrive at
                 * the rate the Jacobian gives, but for what one cycle at
                 * the jerk limit makes up for over the move: on a sliver
                 * of a move the inverse gives little but its rounding */
                double qp[TPN_NJ], qdp[TPN_NJ];
                for (j = 0; j < TPN_NJ; j++) {
                    qp[j] = q[j];
                }
                if (pathPoint(g, u, 1, qp, qdp) != 0) {
                    return -1;
                }
                for (j = 0; j < n; j++) {
                    double m = tpnMax(fabs(qd[j]), fabs(qdp[j]));
                    double slack = tpn.jl.jerk[j] * tpn.dt * tpn.dt * tpn.dt / g->L;
                    if (m * vmax > 0.1 * tpn.jl.vel[j]
                            && fabs(qd[j] - qdp[j]) > tpnMax(0.05 * m, slack)) {
                        return 1;
                    }
                }
            }
            if (k > 0) {
                int had = jp.n;
                if (jointHalve(g, u, qd, 0, vmax, 0) != 0) {
                    return -1;
                }
                if (jp.n > had && !exact) {
                    /* the joints turned fast on the way: carried here from
                     * the last point, then set right by the inverse */
                    if (jointPoint(g, u, q, Jk, qd, &p) != 0) {
                        return -1;
                    }
                    if (tpn.kins.inverse(&pose, q) != 0 || jacobianAt(q, &p, Jk) != 0) {
                        return -1;
                    }
                    for (j = 0; j < n; j++) {
                        double s = 0.0;
                        for (a = 0; a < TPN_NAX; a++) {
                            s += Jk[j][a] * d1.v[a];
                        }
                        qd[j] = s;
                    }
                }
            }
            if (jp.doubt) {
                return 1;
            }
            jpAdd(u, qd, q, Jk, &p);
        }
        if (k >= K - 2 && k < 3) {
            /* a short move: its first anchors are also its last */
            for (j = 0; j < n; j++) {
                for (a = 0; a < TPN_NAX; a++) {
                    Jt[k % 3][j][a] = Jk[j][a];
                }
            }
        }
        if (k == 0) {
            for (a = 0; a < TPN_NAX; a++) {
                tpn.jhead.t[a] = d1.v[a];
            }
        }
        if (k == K) {
            for (a = 0; a < TPN_NAX; a++) {
                tail->t[a] = d1.v[a];
            }
        }
    }
    if (jointHidden(g, vmax)) {
        return 2;
    }
    jointParts(sg, vmax, jb, jbp, nint, u_int);
    for (j = 0; j < n; j++) {
        /* q''' near the end, as jointParts() took it near the start */
        int N = jp.n - 1;
        double h0 = jp.u[N - 1] - jp.u[N - 2], h1 = jp.u[N] - jp.u[N - 1];
        double s0 = (jp.qd[N - 1][j] - jp.qd[N - 2][j]) / h0;
        double s1 = (jp.qd[N][j] - jp.qd[N - 1][j]) / h1;
        tail->G2[j] = fabs(s1 - s0) / (0.5 * (h0 + h1)) * TPN_JMARGIN;
        qend[j] = q[j];
    }
    if (warped) {
        /* it blends with nothing, and leaves no model of its ends */
        tpn.jhead.valid = 0;
        tail->valid = 0;
        *hin = *hout = 0.0;
        return 0;
    }
    /* the Jacobian at both ends and its rate along the move there, to
     * second order */
    for (j = 0; j < n; j++) {
        for (a = 0; a < TPN_NAX; a++) {
            double t0 = Jt[K % 3][j][a], t1 = Jt[(K - 1) % 3][j][a], t2 = Jt[(K - 2) % 3][j][a];
            tpn.jhead.J[j][a] = Jh[0][j][a];
            tpn.jhead.D[j][a] = (-3.0 * Jh[0][j][a] + 4.0 * Jh[1][j][a] - Jh[2][j][a]) / (2.0 * du);
            tail->J[j][a] = t0;
            tail->D[j][a] = (3.0 * t0 - 4.0 * t1 + t2) / (2.0 * du);
        }
    }
    tpn.jhead.valid = 1;
    tail->valid = 1;
    jointReach(g, &tpn.jhead, tail, vmax, hin, hout);
    return 0;
}

/* Joint bounds over the whole move sg in jb and over each of its nint
 * parts in jbp, from u_int[k] to u_int[k + 1], and the joint model at its
 * start (tpn.jhead) and end (tail). Nonzero if the kinematics cannot
 * answer somewhere along it. */
static int jointAnchors(tpn_seg const *sg, double vmax, tpn_jb *jb, tpn_jb *jbp, int *nint,
        double *u_int, double *hin, double *hout, tpn_jend *tail, double *qend)
{
    int path = tpnWarped(&sg->geom) || sg->steer_n, r;
    jp.npeak = 0;
    do {
        /* again along the path if the Jacobian is in doubt, or through a
         * peak the points did not show */
        r = jointSample(sg, vmax, path, jb, jbp, nint, u_int, hin, hout, tail, qend);
        path = 1;
    } while (r > 0);
    return r;
}

/* position and first three derivatives of a blend at tau, per unit sigma */
static void blendDerivs(tpn_blend const *b, double t, double *p, double *d1, double *d2, double *d3)
{
    double H = b->H;
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        double c0 = b->c[0][i], c1 = b->c[1][i], c2 = b->c[2][i];
        double c3 = b->c[3][i], c4 = b->c[4][i], c5 = b->c[5][i];
        p[i] = c0 + t * (c1 + t * (c2 + t * (c3 + t * (c4 + t * c5))));
        d1[i] = (c1 + t * (2.0 * c2 + t * (3.0 * c3 + t * (4.0 * c4 + t * 5.0 * c5)))) / H;
        d2[i] = (2.0 * c2 + t * (6.0 * c3 + t * (12.0 * c4 + t * 20.0 * c5))) / (H * H);
        d3[i] = (6.0 * c3 + t * (24.0 * c4 + t * 60.0 * c5)) / (H * H * H);
    }
}

/* Joint bounds of each part of the blend b between the move ending with
 * the joint model in and the one starting with out, at the corner pc.
 * The blend runs near the plane of the two tangents: each point and
 * derivative of it is split into its parts x, y along them, and J there
 * is in->J + x in->D + y out->D. */
static void jointBlendParts(tpn_blend const *b, tpn_jend const *in, tpn_jend const *out,
        tpn_vec const *pc, tpn_jb *jb)
{
    double const *ti = in->t, *to = out->t;
    double g11 = 0.0, g12 = 0.0, g22 = 0.0;
    int ax[TPN_NAX], na = 0;
    int n = tpn.jl.n, k, i, j, a, d;
    int const M = TPN_JPART_SAMPLES - 1;
    for (a = 0; a < TPN_NAX; a++) {
        g11 += ti[a] * ti[a];
        g12 += ti[a] * to[a];
        g22 += to[a] * to[a];
        /* an axis the blend does not move adds nothing to any sum */
        if (b->c[1][a] != 0.0 || b->c[2][a] != 0.0 || b->c[3][a] != 0.0
                || b->c[4][a] != 0.0 || b->c[5][a] != 0.0) {
            ax[na++] = a;
        }
    }
    double det = g11 * g22 - g12 * g12;
    int flat = det <= 1e-9 * g11 * g22;
    for (k = 0; k < TPN_NSUB; k++) {
        for (j = 0; j < n; j++) {
            jb[k].G[j] = jb[k].G1s[j] = jb[k].G1u[j] = 0.0;
            jb[k].G2s[j] = jb[k].G2m[j] = 0.0;
            jb[k].G2u[j] = tpnMax(in->G2[j], out->G2[j]);
        }
    }
    /* the samples of each part, the ends shared with its neighbours */
    for (i = 0; i <= TPN_NSUB * M; i++) {
        double tau = (double)i / (TPN_NSUB * M);
        double p[TPN_NAX], d1[TPN_NAX], d2[TPN_NAX], d3[TPN_NAX];
        double x[3], y[3];
        double const *w[3] = {p, d1, d2};
        int k1 = i / M < TPN_NSUB ? i / M : TPN_NSUB - 1;
        int k0 = i % M == 0 && i > 0 && i < TPN_NSUB * M ? k1 - 1 : k1;
        blendDerivs(b, tau, p, d1, d2, d3);
        for (d = 0; d < 3; d++) {
            double r1 = 0.0, r2 = 0.0;
            for (a = 0; a < na; a++) {
                double v = d == 0 ? w[0][ax[a]] - pc->v[ax[a]] : w[d][ax[a]];
                r1 += v * ti[ax[a]];
                r2 += v * to[ax[a]];
            }
            if (flat) {
                x[d] = y[d] = g11 > 0.0 ? 0.5 * r1 / g11 : 0.0;
            } else {
                x[d] = (g22 * r1 - g12 * r2) / det;
                y[d] = (g11 * r2 - g12 * r1) / det;
            }
        }
        for (j = 0; j < n; j++) {
            double jp = 0.0, s1 = 0.0, u1 = 0.0, s2 = 0.0, m2 = 0.0;
            for (a = 0; a < na; a++) {
                int c = ax[a];
                double Di = in->D[j][c], Do = out->D[j][c];
                double J0 = in->J[j][c] + x[0] * Di + y[0] * Do;
                double J1 = x[1] * Di + y[1] * Do;
                double J2 = x[2] * Di + y[2] * Do;
                jp += J0 * d1[c];
                s1 += J0 * d2[c];
                u1 += J1 * d1[c];
                s2 += J0 * d3[c];
                m2 += 2.0 * J1 * d2[c] + J2 * d1[c];
            }
            for (k = k0; k <= k1; k++) {
                jb[k].G[j] = tpnMax(jb[k].G[j], fabs(jp));
                jb[k].G1s[j] = tpnMax(jb[k].G1s[j], fabs(s1));
                jb[k].G1u[j] = tpnMax(jb[k].G1u[j], fabs(u1));
                jb[k].G2s[j] = tpnMax(jb[k].G2s[j], fabs(s2));
                jb[k].G2m[j] = tpnMax(jb[k].G2m[j], fabs(m2));
            }
        }
    }
    for (k = 0; k < TPN_NSUB; k++) {
        for (j = 0; j < n; j++) {
            jb[k].G[j] *= TPN_JPART_MARGIN;
            jb[k].G1s[j] *= TPN_JPART_MARGIN;
            jb[k].G1u[j] *= TPN_JPART_MARGIN;
            jb[k].G2s[j] *= TPN_JPART_MARGIN;
            jb[k].G2m[j] *= TPN_JPART_MARGIN;
        }
    }
}

/* derivative bounds and speed caps of each part of the blend */
typedef struct {
    tpn_vec G[TPN_NSUB], G1[TPN_NSUB], G2[TPN_NSUB];
    tpn_caps caps[TPN_NSUB];
    double vcap[TPN_NSUB];
    double vwant;           /* programmed feed through the blend */
    double vtop;            /* the higher cap of the two moves */
    int jon;                /* the joints are bounded too, by jb */
    tpn_jb jb[TPN_NSUB];
} tpn_parts;

/* G64 R0.1 to R1 (or [TRAJ]SCURVE_PEAK_SCALE): the share of the speed
 * the curvature of a corner allows that the S-curve planner takes, as
 * tpmod does */
static double cornerScale(TP_STRUCT const *tp)
{
    double r = tpn.emcmotStatus->scurve_peak_scale;
    if (tpn.emcmotStatus->planner_type != 1 || tp->synchronized == TC_SYNC_POSITION
            || !(r >= 0.1 && r <= 1.0)) {
        return 1.0;
    }
    return r;
}

static void blendParts(TP_STRUCT const *tp, tpn_axlim const *ax, tpn_seg const *prev,
        tpn_seg const *sg, tpn_blend const *b, tpn_parts *pt)
{
    double vcap = tpnMin(prev->vreq, sg->vreq) * speedFactor(tp);
    int k;
    pt->vwant = tpnMin(prev->vreq, sg->vreq);
    /* a blend part between two arcs may bound the curvature closer than
     * the arcs do, but a speed above both only makes the S-curve
     * controller speed up and slow down again */
    pt->vtop = tpn.emcmotStatus->planner_type == 1
        && prev->geom.type == TPN_ARC && sg->geom.type == TPN_ARC
        ? tpnMax(tpnEndLim(prev, 1, 0)->V, tpnEndLim(sg, 0, 0)->V) : TPN_BIG;
    for (k = 0; k < TPN_NSUB; k++) {
        tpn_blend part;
        tpnBlendPart(b, (double)k / TPN_NSUB, (double)(k + 1) / TPN_NSUB, &part);
        tpnBlendBounds(&part, &pt->G[k], &pt->G1[k], &pt->G2[k]);
        tpnLimitCaps(ax, &pt->G[k], &pt->G1[k], &pt->G2[k], &pt->caps[k]);
        pt->caps[k].scale = cornerScale(tp);
        pt->vcap[k] = tpnMin(vcap, pt->caps[k].Vg);
    }
    pt->jon = tpn.jtail.valid && tpn.jhead.valid;
    if (pt->jon) {
        jointBlendParts(b, &tpn.jtail, &tpn.jhead, &prev->geom.p1, pt->jb);
    }
}

/* limits of each part of the blend, with its second and third derivative
 * bounds scaled by r and r^2, and the smallest of them in lim */
static void partLimits(tpn_axlim const *ax, tpn_parts const *pt, double r, tpn_lim *lim,
        tpn_lim *sub)
{
    int k;
    lim->V = lim->A = lim->J = TPN_BIG;
    for (k = 0; k < TPN_NSUB; k++) {
        tpn_lim l;
        if (pt->jon) {
            tpn_caps c;
            tpnLimitCapsJ(&pt->caps[k], r, &tpn.jl, &pt->jb[k], &c);
            double V = tpnMin(tpnMin(tpnMin(pt->vcap[k], c.Vg), pt->vtop), tpnCurveCap(&c, 1.0, pt->vwant));
            tpnLimitsAt(ax, &pt->G[k], &pt->G1[k], &pt->G2[k], r, V, c.curved, &l);
            tpnJointLimitsAt(&tpn.jl, &pt->jb[k], r, V, c.curved, &l);
        } else {
            double V = tpnMin(tpnMin(pt->vcap[k], pt->vtop), tpnCurveCap(&pt->caps[k], r, pt->vwant));
            tpnLimitsAt(ax, &pt->G[k], &pt->G1[k], &pt->G2[k], r, V, pt->caps[k].curved, &l);
        }
        lim->V = tpnMin(lim->V, l.V);
        lim->A = tpnMin(lim->A, l.A);
        lim->J = tpnMin(lim->J, l.J);
        if (sub) {
            sub[k] = l;
        }
    }
}

/* Smallest acceleration and jerk limits of the pieces between from and
 * S, scanned back from the end of the queue. */
static void runLimits(double from, double S, double *A, double *J)
{
    int i, k;
    *A = TPN_BIG;
    *J = TPN_BIG;
    for (i = tpn.q_len - 1; i >= 0; i--) {
        tpn_seg *sg = seg(i);
        if (ownedEnd(sg) <= from) {
            break;
        }
        if (ownedStart(sg) >= S) {
            continue;
        }
        if (sg->h_in > 0.0 && sg->S0 + sg->h_in > from) {
            *A = tpnMin(*A, sg->lim_bin.A);
            *J = tpnMin(*J, sg->lim_bin.J);
        }
        if (sg->nint == 1) {
            if (sg->S0 + sg->h_in < S) {
                *A = tpnMin(*A, sg->lim_int.A);
                *J = tpnMin(*J, sg->lim_int.J);
            }
            continue;
        }
        for (k = 0; k < sg->nint; k++) {
            double Pa, Pb, E, E_hi;
            tpn_lim const *lim, *hi;
            if (tpnIntPart(sg, k, &Pa, &Pb, &lim, &hi, &E, &E_hi)
                    && Pa < S && Pb > from) {
                *A = tpnMin(*A, lim->A);
                *J = tpnMin(*J, lim->J);
            }
        }
    }
}

#define TPN_SLOW_POINTS 8

/* The last TPN_SLOW_POINTS pieces or stops that start between the
 * controller and S with a speed cap no higher than V, latest first: start
 * P, cap Vp and acceleration limit Ap. Returns how many. */
static int slowPoints(double S, double V, double *P, double *Vp, double *Ap)
{
    int i, k, n = 0;
    for (i = tpn.q_len - 1; i >= 0 && n < TPN_SLOW_POINTS; i--) {
        tpn_seg const *sg = seg(i);
        if (ownedEnd(sg) <= tpn.cur_s) {
            break;
        }
        if (ownedStart(sg) >= S) {
            continue;
        }
        /* the interior, the parts of the blend and the stop, last first */
        for (k = tpnPieces(sg) - 1; k >= -1 && n < TPN_SLOW_POINTS; k--) {
            double p, vp, ap;
            if (k >= 0) {
                double Pb, E, E_hi;
                tpn_lim const *lim, *hi;
                if (!tpnPiece(sg, k, &p, &Pb, &lim, &hi, &E, &E_hi)) {
                    continue;
                }
                vp = lim->V;
                ap = lim->A;
            } else {
                if (!sg->stop_in) {
                    continue;
                }
                p = sg->S0;
                vp = ap = 0.0;
            }
            if (p > tpn.cur_s && p < S && vp <= V) {
                P[n] = p;
                Vp[n] = vp;
                Ap[n] = ap;
                n++;
            }
        }
    }
    return n;
}

/* Can the controller, from its current state, reach the new blend with a
 * speed at most V? */
static int reachable(double S, double V)
{
    double A, J;
    if (tpn.q_len == 0) {
        return 1;
    }
    /* one cycle of margin for the step that is about to be taken */
    double d = S - tpn.cur_s - 2.0 * tpn.cur_v * 0.001 - 1e-9;
    /* The limits of every queued piece bound those between the controller
     * and S from below, and a smaller limit only brakes longer: when the
     * bounds suffice the scan of the queue would agree. */
    if (tpn.A_lo < TPN_BIG && tpnBrakeDist(tpn.cur_v, tpn.cur_a, V, tpn.A_lo * TPN_BRAKE_SCALE,
                tpn.J_lo * TPN_BRAKE_SCALE) <= d) {
        return 1;
    }
    /* the controller may already have to slow down to V or below on the
     * way: then only the rest of the way counts. Past P the controller
     * keeps v + a^2 / 2J within Vp, so it brakes as from (Vp, 0) after
     * ramping its acceleration out. The slow point found last time is
     * tried first, with the bounds kept of the pieces after it, which
     * spares the scan of a long queue behind one slow piece. */
    if (tpn.slow_A < TPN_BIG && tpn.slow_P > tpn.cur_s && tpn.slow_V <= V) {
        A = tpn.slow_A * TPN_BRAKE_SCALE;
        J = tpn.slow_J * TPN_BRAKE_SCALE;
        double ramp = tpn.slow_V * tpnMin(tpn.slow_Ap, sqrt(2.0 * J * tpn.slow_V)) / J;
        if (ramp + tpnBrakeDist(tpn.slow_V, 0.0, V, A, J) <= S - tpn.slow_P - 1e-9) {
            return 1;
        }
    }
    double P[TPN_SLOW_POINTS], Vp[TPN_SLOW_POINTS], Ap[TPN_SLOW_POINTS];
    int i, n = slowPoints(S, V, P, Vp, Ap);
    for (i = 0; i < n; i++) {
        runLimits(P[i], S, &A, &J);
        double Ab = A, Jb = J;
        A *= TPN_BRAKE_SCALE;
        J *= TPN_BRAKE_SCALE;
        double ramp = Vp[i] * tpnMin(Ap[i], sqrt(2.0 * J * Vp[i])) / J;
        if (ramp + tpnBrakeDist(Vp[i], 0.0, V, A, J) <= S - P[i] - 1e-9) {
            tpn.slow_P = P[i];
            tpn.slow_V = Vp[i];
            tpn.slow_Ap = Ap[i];
            tpn.slow_A = Ab;
            tpn.slow_J = Jb;
            return 1;
        }
    }
    runLimits(tpn.cur_s, S, &A, &J);
    if (A >= TPN_BIG) {
        return 1;
    }
    /* the scan may stop short of the last move, later ones will not */
    tpn_seg const *last = seg(tpn.q_len - 1);
    tpn.A_lo = tpnMin(A, last->lim_int.A);
    tpn.J_lo = tpnMin(J, last->lim_int.J);
    if (last->h_in > 0.0) {
        tpn.A_lo = tpnMin(tpn.A_lo, last->lim_bin.A);
        tpn.J_lo = tpnMin(tpn.J_lo, last->lim_bin.J);
    }
    if (tpnBrakeDist(tpn.cur_v, tpn.cur_a, V, A * TPN_BRAKE_SCALE, J * TPN_BRAKE_SCALE) <= d) {
        return 1;
    }
    return 0;
}

/* Time to cover D from speed V, speeding up to at most vr under A and J */
static double sideTime(double V, double vr, double A, double J, double D)
{
    if (D <= 0.0) {
        return 0.0;
    }
    if (V >= vr) {
        return D / vr;
    }
    double T = tpnRampTime(vr - V, A, J);
    double d = 0.5 * (V + vr) * T;
    if (d <= D) {
        return T + (D - d) / vr;
    }
    /* D ends before vr */
    return tpnRampTime(tpnRampReach(V, A, J, D), A, J);
}

/* Estimated time over the half of the move before the corner, the blend
 * of half length h with the limits sub of its parts (none for a stop) and
 * half of the next move, speeding up on the interiors on both sides. In
 * the blend the speed at each boundary of its parts is at most the caps on
 * both sides and what one jerk limited ramp reaches from any boundary
 * before or after it, as the controller follows the caps; in a part the
 * speed rises from both boundaries towards its cap. */
static double cornerTime(tpn_seg const *prev, tpn_seg const *sg, double h, tpn_lim const *sub,
        double vr)
{
    tpn_lim const *li = tpnEndLim(prev, 1, 0), *lo = tpnEndLim(sg, 0, 0);
    double A = tpnMin(li->A, lo->A) * TPN_BRAKE_SCALE;
    double J = tpnMin(li->J, lo->J) * TPN_BRAKE_SCALE;
    double Vin = 0.0, Vout = 0.0, tb = 0.0;
    int k, m;
    if (sub) {
        double vb[TPN_NSUB + 1], part = 2.0 * h / TPN_NSUB;
        for (k = 0; k <= TPN_NSUB; k++) {
            vb[k] = vr;
            if (k > 0) {
                vb[k] = tpnMin(vb[k], sub[k - 1].V);
            }
            if (k < TPN_NSUB) {
                vb[k] = tpnMin(vb[k], sub[k].V);
            }
        }
        /* one ramp from each boundary before, under the lowest limits on
         * the way, then the same backwards */
        for (k = 1; k <= TPN_NSUB; k++) {
            double a = A, j = J;
            for (m = k - 1; m >= 0; m--) {
                a = tpnMin(a, sub[m].A);
                j = tpnMin(j, sub[m].J);
                vb[k] = tpnMin(vb[k], vb[m] + tpnRampReach(vb[m], a, j, (k - m) * part));
            }
        }
        for (k = TPN_NSUB - 1; k >= 0; k--) {
            double a = A, j = J;
            for (m = k + 1; m <= TPN_NSUB; m++) {
                a = tpnMin(a, sub[m - 1].A);
                j = tpnMin(j, sub[m - 1].J);
                vb[k] = tpnMin(vb[k], vb[m] + tpnRampReach(vb[m], a, j, (m - k) * part));
            }
        }
        /* in a part the speed rises from both ends towards its cap */
        for (k = 0; k < TPN_NSUB; k++) {
            double a = tpnMin(A, sub[k].A), j = tpnMin(J, sub[k].J), v = tpnMin(sub[k].V, vr);
            tb += sideTime(vb[k], v, a, j, 0.5 * part) + sideTime(vb[k + 1], v, a, j, 0.5 * part);
        }
        Vin = vb[0];
        Vout = vb[TPN_NSUB];
    }
    /* the half of each move next to the corner, the other corners of
     * both taken alike: judged on what the previous corner chose, one
     * stop would make the next corner stop too, along a whole chain of
     * corners that would all be passed sooner blended */
    double Din = 0.5 * prev->geom.L - h;
    double Dout = 0.5 * sg->geom.L - h;
    return tb + sideTime(Vin, vr, A, J, Din) + sideTime(Vout, vr, A, J, Dout);
}

/* do two moves meet with one tangent, at one rate along it */
static int runsOn(tpn_seg const *prev, tpn_seg const *sg)
{
    tpn_vec p, a, b;
    double d2 = 0.0, m2 = 0.0;
    int i;
    tpnGeomEval(&prev->geom, prev->geom.L, &p, &a, 0);
    tpnGeomEval(&sg->geom, 0.0, &p, &b, 0);
    for (i = 0; i < TPN_NAX; i++) {
        d2 += (b.v[i] - a.v[i]) * (b.v[i] - a.v[i]);
        m2 += a.v[i] * a.v[i];
    }
    return d2 <= 1e-12 * m2;
}

/* a stop for want of a faster blend, which sg may overlap with */
static void stopAt(tpn_seg *sg, tpn_seg const *prev)
{
    sg->stop_in = sg->lap_in = 1;
    tpnLapGain(prev, sg, &sg->lap_soft);
}

/* blend sg with the move before it, or have it stop there; hard is set
 * where the stop is asked for, not chosen */
static void joinBlend(TP_STRUCT const *tp, tpn_axlim const *ax, tpn_seg *prev, tpn_seg *sg,
        int *hard)
{
    int stop = 0;
    sg->S0 = segEnd(prev);
    sg->h_in = 0.0;
    prev->h_out = 0.0;
    sg->stop_in = sg->lap_in = 0;
    *hard = 0;

    if (prev->term_cond == TC_TERM_COND_STOP || prev->term_cond == TC_TERM_COND_EXACT) {
        stop = 1;
    }
    if ((prev->canon_type == EMC_MOTION_TYPE_TRAVERSE) ^ (sg->canon_type == EMC_MOTION_TYPE_TRAVERSE)) {
        stop = 1;
    }
    if (sg->atspeed || sg->indexer_jnum != -1 || prev->indexer_jnum != -1) {
        stop = 1;
    }
    if (prev->sync != sg->sync || prev->tap || prev->joint || sg->joint) {
        stop = 1;
    }
    *hard = stop;
    if (tpnWarped(&prev->geom) || tpnWarped(&sg->geom) || prev->steer_n || sg->steer_n) {
        /* a line run by the angle of a swing, or steered through a pole,
         * blends with nothing */
        sg->stop_in = 1;
        return;
    }
    if (!stop && tpn.jhead.valid && tpn.jtail.valid && runsOn(prev, sg)) {
        /* Pieces of one line: a blend would be the line again, and its
         * joints bounded by a model of them at the cut, where the parts
         * of the pieces have them as they are along the line. */
        sg->stop_in = 1;
        return;
    }
    double hmax = tpnMin(prev->geom.L - prev->h_in, 0.5 * sg->geom.L);
    /* no further than the joint model of the blend holds */
    hmax = tpnMin(hmax, tpnMin(prev->hj_out, sg->hj_in));
    if (prev == seg(0) || prev->active) {
        /* the blend has to start ahead of the controller */
        hmax = tpnMin(hmax, segEnd(prev) - tpn.cur_s - 4.0 * tpn.cur_v * tp->cycleTime - 1e-6);
    }
    if (hmax < 1e-6) {
        stop = 1;
    }
    if (stop) {
        sg->stop_in = 1;
        return;
    }

    double tol = prev->tolerance * TPN_TOL_SCALE;
    double atol = prev->ang_tolerance * TPN_TOL_SCALE;
    double h = hmax;
    tpn_blend b;
    tpn_lim lim, sub[TPN_NSUB];
    int k, i;
    int lines = prev->geom.type == TPN_LINE && sg->geom.type == TPN_LINE
        && !prev->geom.oshape && !sg->geom.oshape;
    blendBuild(prev, sg, h, &b);
    if (tol > 0.0 || atol > 0.0) {
        tpn_vec w;
        for (k = 0; k < TPN_NAX; k++) {
            double t = (tpn.ang_mask & (1u << k)) ? atol : tol;
            w.v[k] = t > 0.0 ? 1.0 / t : 0.0;
        }
        /* between two lines the blend only scales about the corner, and
         * its deviation with it */
        for (k = 0; k < 40; k++) {
            /* past 10 the step below is 0.1 however far past */
            double r = blendDeviation(prev, sg, &b, &w, lines ? TPN_BIG : 10.0);
            if (r <= 1.0) {
                break;
            }
            if (lines) {
                h /= r;
                blendBuild(prev, sg, h, &b);
                break;
            }
            /* aim a little inside so a nearly linear corner ends here */
            h *= tpnMax(0.1, 0.99 / r);
            blendBuild(prev, sg, h, &b);
        }
        if (k == 40) {
            stopAt(sg, prev);
            return;
        }
    }
    /* A longer blend is faster where it turns hardest, but only with
     * about the cube root of its length when the jerk limits it, and it
     * takes longer to cross: a sharp corner is often passed sooner with a
     * shorter blend, or a stop. Take the fastest of a few sizes inside
     * the tolerance and a stop, among those the controller can reach. */
    double vwant = tpnMin(prev->vreq, sg->vreq) * speedFactor(tp);
    /* judged at the programmed feed */
    double vr = tpnMin(tpnMin(prev->vreq, sg->vreq),
            tpnMin(tpnEndLim(prev, 1, 0)->V, tpnEndLim(sg, 0, 0)->V));
    /* The candidates are judged on the bounds of this blend scaled to
     * their size: exact between two lines, where the blend only scales
     * about the corner, an estimate elsewhere. The one taken gets its own
     * bounds. */
    tpn_parts pt;
    double h0 = h;
    blendParts(tp, ax, prev, sg, &b, &pt);
    partLimits(ax, &pt, 1.0, &lim, sub);
    /* the spindle sets the speed along a thread, and a stop there would
     * lose it: take the blend the tolerance allows */
    if (vr > 1e-6 && sg->sync != TC_SYNC_POSITION) {
        double best = TPN_BIG, hc = h;
        int found = 0, worse = 0;
        /* A brake changes the speed by J dt^2 from one cycle to the next:
         * it cannot end on a speed much lower than that, and would take
         * what is left of its acceleration into the blend, where a rotary
         * axis may turn many degrees a unit. A stop is met on the cycle. */
        double least = TPN_BLEND_STEPS * tp->cycleTime * tp->cycleTime
            * tpnMax(tpnEndLim(prev, 1, 0)->J, tpnEndLim(sg, 0, 0)->J);
        least = tpnMin(least, 0.5 * vr);
        for (k = 0; k <= TPN_SIZE_TRIES; k++, hc *= 0.5) {
            tpn_lim lc = lim, subc[TPN_NSUB];
            if (hc < 1e-6) {
                break;
            }
            if (k > 0) {
                partLimits(ax, &pt, h0 / hc, &lc, subc);
                if (2.0 * hc < TPN_BLEND_CYCLES * tpnMin(lc.V, vr) * tp->cycleTime) {
                    break;
                }
            } else {
                for (i = 0; i < TPN_NSUB; i++) {
                    subc[i] = sub[i];
                }
            }
            if (lc.V < tpnMax(least, 1e-6) || lc.A < 1e-9 || !reachable(segEnd(prev) - hc, lc.V)) {
                continue;
            }
            double t = cornerTime(prev, sg, hc, subc, vr);
            /* the time has one valley over the sizes: two sizes in a row
             * slower than the best end the search */
            if (found && t >= best && ++worse >= 2) {
                break;
            }
            if (!found || t < 0.99 * best) {
                worse = 0;
                found = 1;
                best = t;
                h = hc;
                lim = lc;
                for (i = 0; i < TPN_NSUB; i++) {
                    sub[i] = subc[i];
                }
            }
        }
        /* and a stop at the corner, which is also all that is left when no
         * blend can be reached */
        double soft;
        if (!found || cornerTime(prev, sg, 0.0, 0, vr) - tpnLapGain(prev, sg, &soft) < 0.99 * best) {
            stopAt(sg, prev);
            return;
        }
    }
    /* no longer than needed for the requested speed */
    if (lim.V >= vwant) {
        double lo = h * 1e-3, hi = h;
        for (k = 0; k < 14; k++) {
            double mid = 0.5 * (lo + hi);
            tpn_lim lm;
            partLimits(ax, &pt, h0 / mid, &lm, 0);
            if (lm.V >= vwant) {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        h = hi;
        partLimits(ax, &pt, h0 / h, &lim, sub);
    }
    if (h != h0) {
        blendBuild(prev, sg, h, &b);
        if (!lines) {
            /* the bounds of the blend taken, for the limits at the
             * highest override below as well */
            blendParts(tp, ax, prev, sg, &b, &pt);
            h0 = h;
            partLimits(ax, &pt, 1.0, &lim, sub);
        } else if (pt.jon) {
            /* the axes scale with a blend between two lines, the joints
             * only roughly: their bounds from the blend taken, put back to
             * the scale of pt */
            double r = h0 / h;
            jointBlendParts(&b, &tpn.jtail, &tpn.jhead, &prev->geom.p1, pt.jb);
            for (k = 0; k < TPN_NSUB; k++) {
                for (i = 0; i < tpn.jl.n; i++) {
                    pt.jb[k].G1s[i] /= r;
                    pt.jb[k].G2s[i] /= r * r;
                    pt.jb[k].G2m[i] /= r;
                }
            }
            partLimits(ax, &pt, r, &lim, sub);
        }
    }
    if (lim.V < 1e-6 || lim.A < 1e-9 || !reachable(segEnd(prev) - h, lim.V)) {
        stopAt(sg, prev);
        return;
    }
    sg->h_in = h;
    prev->h_out = h;
    sg->bin = b;
    sg->lim_bin = lim;
    for (k = 0; k < TPN_NSUB; k++) {
        sg->lim_sub[k] = sub[k];
    }
    /* pt holds the bounds of the blend of half length h0, which between
     * two lines is this one scaled about the corner */
    pt.vwant *= speedFactor(tp);
    if (pt.vtop < TPN_BIG) {
        pt.vtop = tpnMax(tpnEndLim(prev, 1, 1)->V, tpnEndLim(sg, 0, 1)->V);
    }
    partLimits(ax, &pt, h0 / h, &lim, sg->lim_sub_hi);
    sg->vreq_bin = tpnMin(prev->vreq, sg->vreq);
    /* the lower of the two caps, where 0 is none */
    sg->vlimit_bin = prev->vlimit_scale <= 0.0 ? sg->vlimit_scale
        : sg->vlimit_scale <= 0.0 ? prev->vlimit_scale
        : tpnMin(prev->vlimit_scale, sg->vlimit_scale);
}

/* Two moves that meet with one tangent at one rate need no blend to run
 * on into one another, as the pieces canon cuts a line into beside a pole
 * do: where there is none, for a line run by the angle of a swing or for
 * want of room, they do not stop there either. A line steered through a
 * pole stops at both ends. */
static void joinMoves(TP_STRUCT const *tp, tpn_axlim const *ax, tpn_seg *prev, tpn_seg *sg)
{
    int hard;
    joinBlend(tp, ax, prev, sg, &hard);
    if (sg->stop_in && !hard && !prev->steer_n && !sg->steer_n && runsOn(prev, sg)) {
        sg->stop_in = 0;
    }
}

void tpnJointRebase(TP_STRUCT const *tp, tpn_seg *sg, const double *start, double vel,
        double ini_maxvel, double acc, double ini_maxjerk)
{
    double d = 0.0, r = 1.0;
    int j, h;
    for (j = 0; j < sg->joint && j < TPN_NJ; j++) {
        sg->jq0[j] = start[j];
        d += (sg->jq1[j] - start[j]) * (sg->jq1[j] - start[j]);
    }
    d = sqrt(d);
    /* a feed asked for a time: keep it, the limits still cap it */
    if (sg->jseconds > 0.0 && d / sg->jseconds < vel) {
        vel = d / sg->jseconds;
    }
    /* the limits are per unit of the joint space distance, which the
     * length of the move stood for when it was queued */
    if (d > TPN_TINY) {
        r = sg->geom.L / d;
    }
    sg->vreq = tpnMin(vel, ini_maxvel > 0.0 ? ini_maxvel : vel) * r;
    double vmax = sg->vreq * speedFactor(tp);
    double A = acc * r * TPN_LIMIT_SCALE;
    double jtrap = A / (2.0 * tp->cycleTime);
    sg->lim_int.A = A;
    sg->lim_int.J = tpn.emcmotStatus->planner_type != 1 || ini_maxjerk <= 0.0
        ? jtrap : tpnMin(ini_maxjerk * r * TPN_LIMIT_SCALE, jtrap);
    sg->lim_int.V = ini_maxvel > 0.0 ? tpnMin(vmax, ini_maxvel * r * TPN_LIMIT_SCALE) : vmax;
    sg->lim_int_hi = sg->lim_int;
    /* it stops at its end whatever comes after it */
    sg->E_int = sg->E_int_hi = tpnMin(sg->lim_int.V, tpnRampReach(0.0,
                sg->lim_int.A * TPN_BRAKE_SCALE, sg->lim_int.J * TPN_BRAKE_SCALE, sg->geom.L));
    for (h = 0; h < 2; h++) {
        depSet(sg, h, TPN_NSUB, 0);
    }
    sg->R[TPN_NSUB].J = sg->R_hi[TPN_NSUB].J = 0.0;
    tpn.A_lo = tpnMin(tpn.A_lo, sg->lim_int.A);
    tpn.J_lo = tpnMin(tpn.J_lo, sg->lim_int.J);
    if (tpn.slow_A < TPN_BIG) {
        tpn.slow_A = tpnMin(tpn.slow_A, sg->lim_int.A);
        tpn.slow_J = tpnMin(tpn.slow_J, sg->lim_int.J);
    }
}

/* Near a singular pose a joint may ask for any low speed. Below
 * [TRAJ]SINGULAR_FLOOR of its feed the move is refused, with
 * SINGULAR_MODE = STOP, or goes on at that fraction there, over that
 * joint's limits, rather than crawl: dropping it would take the next move
 * along another path. Nonzero if lim was raised to the floor vfloor. */
#define TPN_SING_FLOOR 0.001

static double singularFraction(void)
{
    double f = tpn.emcmotConfig->singularFloor;
    return f > 0.0 && f <= 1.0 ? f : TPN_SING_FLOOR;
}

static int singularFloor(tpn_lim *lim, tpn_lim const *axl, double vfloor)
{
    if (lim->V >= vfloor) {
        return 0;
    }
    lim->V = vfloor;
    lim->A = tpnMax(lim->A, singularFraction() * axl->A);
    lim->J = tpnMax(lim->J, singularFraction() * axl->J);
    return 1;
}

/* the limits of an arc at no speed, for tpnSlowLim() */
static void arcAtRest(tpn_axlim const *ax, tpn_vec const *G, tpn_vec const *G1,
        tpn_jb const *jb, tpn_seg *sg)
{
    double A = TPN_BIG, C = TPN_BIG, J = TPN_BIG;
    int i;
    if (sg->geom.type != TPN_ARC || sg->sync == TC_SYNC_POSITION) {
        return;
    }
    for (i = 0; i < TPN_NAX; i++) {
        if (G->v[i] > TPN_TINY) {
            A = tpnMin(A, ax->acc[i] / G->v[i]);
            J = tpnMin(J, ax->jerk[i] / G->v[i]);
        }
        if (G1->v[i] > TPN_TINY) {
            C = tpnMin(C, ax->jerk[i] / (9.0 * G1->v[i]));
        }
    }
    for (i = 0; jb && i < tpn.jl.n; i++) {
        if (jb->G[i] > TPN_TINY) {
            A = tpnMin(A, tpn.jl.acc[i] / jb->G[i]);
            J = tpnMin(J, tpn.jl.jerk[i] / jb->G[i]);
        }
        double g1 = jb->G1s[i] + jb->G1u[i];
        if (g1 > TPN_TINY) {
            C = tpnMin(C, tpn.jl.jerk[i] / (9.0 * g1));
        }
    }
    sg->A0 = A;
    sg->C0 = C;
    sg->J0 = tpn.emcmotStatus->planner_type == 1 ? 2.0 / 3.0 * J : 0.0;
}

/* The middle of a long arc runs at a steady speed and needs little of
 * the limits for speed changes: it gets a part of its own with a higher
 * speed cap, far enough from both ends to come up to it and back. */
static void steadyMiddle(tpn_axlim const *ax, tpn_vec const *G, tpn_vec const *G1,
        tpn_vec const *G2, tpn_jb const *jb, double vmax, tpn_seg *sg)
{
    tpn_lim lo = sg->lim_int, hi = sg->lim_int_hi, m, mh;
    double D, L = sg->geom.L;
    if (sg->nint != 1 || sg->geom.type != TPN_ARC) {
        return;
    }
    tpnLimitsSteady(ax, G, G1, G2, &tpn.jl, jb, vmax, sg->vreq, &m);
    tpnLimitsSteady(ax, G, G1, G2, &tpn.jl, jb, vmax, vmax, &mh);
    if (mh.V < 1.02 * hi.V || mh.A <= 0.0 || mh.J <= 0.0) {
        return;
    }
    D = tpnRampDist(0.0, hi.V, hi.A * TPN_BRAKE_SCALE, hi.J * TPN_BRAKE_SCALE);
    if (L < 2.0 * D + 4.0 * tpnRampDist(hi.V, mh.V, mh.A * TPN_BRAKE_SCALE, mh.J * TPN_BRAKE_SCALE)) {
        return;
    }
    sg->nint = 3;
    sg->u_int[0] = 0.0;
    sg->u_int[1] = D;
    sg->u_int[2] = L - D;
    sg->u_int[3] = L;
    sg->lim_ip[0] = sg->lim_ip[2] = lo;
    sg->lim_ip_hi[0] = sg->lim_ip_hi[2] = hi;
    sg->lim_ip[1] = m;
    sg->lim_ip_hi[1] = mh;
    sg->lim_int.A = tpnMin(lo.A, m.A);
    sg->lim_int.J = tpnMin(lo.J, m.J);
    sg->lim_int_hi.A = tpnMin(hi.A, mh.A);
    sg->lim_int_hi.J = tpnMin(hi.J, mh.J);
}

int tpnAddSegment(TP_STRUCT * const tp, tpn_seg *sg, int canon_type, double vel,
        double ini_maxvel, double vlimit_scale, unsigned char enables, char atspeed,
        int indexer_jnum, struct state_tag_t tag)
{
    tpn_axlim ax;
    tpn_vec G, G1, G2;
    tpn_jb jb, jbp[TPN_NINT];
    tpn_jend tail;
    double qend[TPN_NJ];
    int jon;

    if (!tp || tp->aborting) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tpnext: cannot queue a move while aborting\n");
        return TP_ERR_FAIL;
    }
    if (tpn.q_len >= TPN_QSIZE) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tpnext: queue full\n");
        return TP_ERR_FAIL;
    }
    readAxisLimits(tp, TPN_LIMIT_SCALE, &ax);

    sg->id = tp->nextId;
    sg->tag = tag;
    sg->canon_type = canon_type;
    sg->enables = enables;
    sg->atspeed = atspeed;
    sg->indexer_jnum = indexer_jnum;
    sg->term_cond = sg->joint ? TC_TERM_COND_STOP : tp->termCond;
    sg->tolerance = tp->tolerance;
    sg->ang_tolerance = tpn.ang_tolerance;
    /* a point-to-point move has no path to follow a spindle along */
    sg->sync = sg->joint ? TC_SYNC_NONE : tp->synchronized;
    sg->spindle = tp->spindle.spindle_num;
    sg->uu_per_rev = sg->joint ? 0.0 : tp->uu_per_rev;
    sg->sync_angle = sg->sync == TC_SYNC_POSITION ? tp->spindle.pending_offset : 0.0;
    sg->vreq = tpnMin(vel, ini_maxvel > 0.0 ? ini_maxvel : vel);
    if (sg->vreq <= 0.0 || (sg->sync != TC_SYNC_NONE && ini_maxvel > 0.0)) {
        /* the spindle sets the speed of a synchronized move; under G95
         * canon's vel is the feed per revolution, not a speed */
        sg->vreq = ini_maxvel;
    }
    /* the max velocity slider caps the length canon measures, which is
     * vlimit_scale times ours, 0 for a move canon measures in degrees; a
     * position synchronized move follows the spindle instead */
    sg->vlimit_scale = sg->sync == TC_SYNC_POSITION ? 0.0 : vlimit_scale;
    sg->vlimit_bin = 0.0;
    sg->h_in = sg->h_out = 0.0;
    sg->stop_in = sg->lap_in = 0;
    sg->active = 0;
    sg->exact = 0;
    sg->A0 = sg->C0 = sg->J0 = 0.0;
    sg->tap = 0;
    if (tp->syncdio.anychanged) {
        sg->syncdio = tp->syncdio;
        tpClearDIOs(tp);
    } else {
        sg->syncdio.anychanged = 0;
    }

    /* speed humps shorter than this are flattened, longer ones below
     * G64 R1 */
    sg->hump_t = tpn.emcmotStatus->planner_type == 1 && sg->sync != TC_SYNC_POSITION
        ? tpnMax(tpn.emcmotConfig->speedHumpTime, 0.0) / cornerScale(tp) : 0.0;

    double vmax = sg->vreq * speedFactor(tp);
    if (ini_maxvel > 0.0) {
        vmax = tpnMin(vmax, ini_maxvel);
    }
    jon = !sg->joint && jointsOn(sg);
    sg->nint = 1;
    sg->hj_in = sg->hj_out = TPN_BIG;
    tpn.jhead.valid = 0;
    tail.valid = 0;
    if (jon) {
        readJointLimits(tp, &tpn.jl);
        if (jointAnchors(sg, vmax, &jb, jbp, &sg->nint, sg->u_int, &sg->hj_in, &sg->hj_out,
                    &tail, qend) != 0) {
            rtapi_print_msg(RTAPI_MSG_ERR,
                    "tpnext: the kinematics cannot answer along move %d, its joints follow the axis limits only\n",
                    sg->id);
            jon = 0;
            sg->nint = 1;
            sg->hj_in = sg->hj_out = TPN_BIG;
            tpn.jhead.valid = 0;
            tail.valid = 0;
        }
    }

    tpnGeomBounds(&sg->geom, &G, &G1, &G2);
    if (sg->sync == TC_SYNC_POSITION) {
        /* a thread may run up to the axes' own speed, which the
         * interpreter allows; the controller never passes a speed cap */
        tpn_axlim axs = ax;
        int i;
        for (i = 0; i < TPN_NAX; i++) {
            axs.vel[i] /= TPN_LIMIT_SCALE;
        }
        tpnLimits(&axs, &G, &G1, &G2, vmax, sg->vreq, &sg->lim_int);
        tpnLimits(&axs, &G, &G1, &G2, vmax, vmax, &sg->lim_int_hi);
    } else if (sg->joint) {
        /* motion scaled the limits of the joints onto the joint space
         * distance, the slowest joint setting them, and the caller left
         * the acceleration and jerk in lim_int */
        double A = sg->lim_int.A * TPN_LIMIT_SCALE;
        double jtrap = A / (2.0 * tp->cycleTime);
        sg->lim_int.A = A;
        sg->lim_int.J = tpn.emcmotStatus->planner_type != 1 || sg->lim_int.J <= 0.0
            ? jtrap : tpnMin(sg->lim_int.J * TPN_LIMIT_SCALE, jtrap);
        sg->lim_int.V = ini_maxvel > 0.0 ? tpnMin(vmax, ini_maxvel * TPN_LIMIT_SCALE) : vmax;
        sg->lim_int_hi = sg->lim_int;
    } else if (jon) {
        tpn_lim axl;
        int k, low = 0, floored = 0;
        double vlow = TPN_BIG, alow = 0.0;
        tpnLimits(&ax, &G, &G1, &G2, vmax, sg->vreq, &axl);
        /* the feed of a line run by the angle of a swing is that of its
         * progress, not of the path: what its joints allow is no measure
         * of a crawl, only a rate that is not known is */
        int warped = tpnWarped(&sg->geom);
        /* nor is it a crawl where the move is too short for more */
        double vfloor = warped ? 1e-9 : tpnMin(singularFraction() * sg->vreq,
                tpnMin(axl.V, sqrt(axl.A * sg->geom.L)));
        tpnLimitsJ(&ax, &G, &G1, &G2, &tpn.jl, &jb, vmax, sg->vreq, &sg->lim_int);
        tpnLimitsJ(&ax, &G, &G1, &G2, &tpn.jl, &jb, vmax, vmax, &sg->lim_int_hi);
        singularFloor(&sg->lim_int, &axl, vfloor);
        singularFloor(&sg->lim_int_hi, &axl, vfloor);
        for (k = 0; k < sg->nint; k++) {
            tpn_vec Gk, G1k, G2k;
            /* a line run by the angle of a swing bends the axes more the
             * further from its middle */
            tpnGeomBoundsPart(&sg->geom, sg->u_int[k], sg->u_int[k + 1], &Gk, &G1k, &G2k);
            tpnLimitsJ(&ax, &Gk, &G1k, &G2k, &tpn.jl, &jbp[k], vmax, sg->vreq, &sg->lim_ip[k]);
            tpnLimitsJ(&ax, &Gk, &G1k, &G2k, &tpn.jl, &jbp[k], vmax, vmax, &sg->lim_ip_hi[k]);
            if (sg->lim_ip[k].V < vlow) {
                vlow = sg->lim_ip[k].V;
                low = k;
            }
            alow = tpnMax(alow, sg->lim_ip[k].A);
            floored |= singularFloor(&sg->lim_ip[k], &axl, vfloor);
            singularFloor(&sg->lim_ip_hi[k], &axl, vfloor);
        }
        /* slowed only where the move could go faster over its length:
         * a piece too short to get up to the joints' bound is not */
        if (floored || (!warped && vlow < 0.01 * sg->vreq && vlow * vlow < alow * sg->geom.L)) {
            /* the joint that asks the most speed along the path there */
            int j, jw = 0;
            for (j = 1; j < tpn.jl.n; j++) {
                if (jbp[low].G[j] * tpn.jl.vel[jw] > jbp[low].G[jw] * tpn.jl.vel[j]) {
                    jw = j;
                }
            }
            if (floored && tpn.emcmotConfig->singularStop) {
                rtapi_print_msg(RTAPI_MSG_ERR,
                        "tpnext: move %d passes a singular pose: joint %d cannot follow it at %g of its feed, the move is refused\n",
                        sg->id, jw, singularFraction());
                return TP_ERR_FAIL;
            }
            if (floored) {
                rtapi_print_msg(RTAPI_MSG_ERR,
                        "tpnext: move %d passes a singular pose: joint %d cannot follow it within its limits, the move goes on at %g there\n",
                        sg->id, jw, sg->lim_ip[low].V);
            } else {
                rtapi_print_msg(RTAPI_MSG_ERR,
                        "tpnext: move %d slowed to %g by joint %d, near a singular pose\n",
                        sg->id, sg->lim_ip[low].V, jw);
            }
        } else {
            steadyMiddle(&ax, &G, &G1, &G2, &jb, vmax, sg);
            arcAtRest(&ax, &G, &G1, &jb, sg);
        }
    } else if (straight(&G1, &G2)) {
        /* every axis moves in proportion to the path: the limits of the
         * axes are those of the path, with nothing to leave a margin for */
        tpn_axlim axf;
        readAxisLimits(tp, 1.0, &axf);
        tpnLimits(&axf, &G, &G1, &G2, vmax, sg->vreq, &sg->lim_int);
        tpnLimits(&axf, &G, &G1, &G2, vmax, vmax, &sg->lim_int_hi);
        sg->exact = 1;
    } else {
        tpnLimits(&ax, &G, &G1, &G2, vmax, sg->vreq, &sg->lim_int);
        tpnLimits(&ax, &G, &G1, &G2, vmax, vmax, &sg->lim_int_hi);
        steadyMiddle(&ax, &G, &G1, &G2, 0, vmax, sg);
        arcAtRest(&ax, &G, &G1, 0, sg);
    }

    if (tpn.q_len > 0) {
        joinMoves(tp, &ax, seg(tpn.q_len - 1), sg);
    } else {
        sg->S0 = tpn.cur_s;
        tpn.cur_s_lo = 0.0;
        sg->stop_in = 1;
        tpn.A_lo = tpn.J_lo = TPN_BIG;
        tpn.slow_A = tpn.slow_J = TPN_BIG;
    }
    tpn.jtail = tail;
    tpn.jseed_valid = jon;
    if (jon) {
        int j;
        for (j = 0; j < tpn.jl.n; j++) {
            tpn.jseed[j] = qend[j];
        }
    } else if (sg->joint) {
        /* the next move starts from the joint set this one ends on */
        int j;
        for (j = 0; j < sg->joint && j < TPN_NJ; j++) {
            tpn.jseed[j] = sg->jq1[j];
        }
        tpn.jseed_valid = 1;
        tpn.jmoves++;
    }
    if (sg->h_in > 0.0) {
        tpn.A_lo = tpnMin(tpn.A_lo, sg->lim_bin.A);
        tpn.J_lo = tpnMin(tpn.J_lo, sg->lim_bin.J);
    }
    tpn.A_lo = tpnMin(tpn.A_lo, sg->lim_int.A);
    tpn.J_lo = tpnMin(tpn.J_lo, sg->lim_int.J);
    if (tpn.slow_A < TPN_BIG) {
        if (sg->h_in > 0.0) {
            tpn.slow_A = tpnMin(tpn.slow_A, sg->lim_bin.A);
            tpn.slow_J = tpnMin(tpn.slow_J, sg->lim_bin.J);
        }
        tpn.slow_A = tpnMin(tpn.slow_A, sg->lim_int.A);
        tpn.slow_J = tpnMin(tpn.slow_J, sg->lim_int.J);
    }

    tpn.q_len++;
    tp->queue._len = tpn.q_len;
    tp->depth = tpn.q_len;
    tp->done = 0;
    tpn.emcmotStatus->tcqlen = tpn.q_len;
    backwardPass();
    return TP_ERR_OK;
}
