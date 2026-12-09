/********************************************************************
* Description: tpn.h
*   Internal types of the tpnext trajectory planner.
*
*   tpnext plans one path parameter s along the programmed nine axis
*   path. Corners are replaced by quintic blends inside the G64 P and E
*   tolerances, every piece of the path gets tangential limits projected
*   from the per axis velocity, acceleration and jerk limits, and a jerk
*   limited controller advances s every servo cycle.
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#ifndef TPN_H
#define TPN_H

#include <posemath.h>
#include "../tp/tp.h"

#define TPN_NAX 9
/* axes an orientation shape may bend: A, B, C, U, V and W */
#define TPN_NOSH TP_ORIENT_AXES

typedef struct {
    double v[TPN_NAX];
} tpn_vec;

/* hard limits of one piece, in path units: velocity cap, tangential
 * acceleration and tangential jerk */
typedef struct {
    double V, A, J;
} tpn_lim;

/* A ramp of the backward envelope: down to speed E at S with no
 * acceleration left, under limits A and J (braking scale applied) and
 * below the smallest speed cap V of the pieces it crosses. J = 0: none.
 * E < 0: down to rest at the end of the queue, wherever the queue ends
 * when it is read; S is then the queue build that stored it, and the
 * limits of the moves queued since are in tpn.gen, tpnEndRamp(). */
typedef struct {
    double S, E, A, J, V;
} tpn_ramp;

static inline int tpnRampToEnd(tpn_ramp const *r)
{
    return r->J > 0.0 && r->E < 0.0;
}

/* per axis limits */
typedef struct {
    double vel[TPN_NAX];
    double acc[TPN_NAX];
    double jerk[TPN_NAX];
} tpn_axlim;

/* per joint limits, for kinematics other than the identity */
#define TPN_NJ TP_KINS_MAX_JOINTS
typedef struct {
    int n;
    double vel[TPN_NJ];
    double acc[TPN_NJ];
    double jerk[TPN_NJ];
} tpn_jlim;

/* bounds of the joint derivatives per unit s over a piece: q' by G,
 * q'' by r G1s + G1u and q''' by r^2 G2s + r G2m + G2u, for a blend
 * part scaled by r (1 elsewhere) */
typedef struct {
    double G[TPN_NJ];
    double G1s[TPN_NJ], G1u[TPN_NJ];
    double G2s[TPN_NJ], G2m[TPN_NJ], G2u[TPN_NJ];
} tpn_jb;

/* the joints at one end of a move, for the blend there: the Jacobian,
 * its rate per unit s along the move, the tangent, and a bound of the
 * third derivative of the joints near the end */
typedef struct {
    int valid;
    double J[TPN_NJ][TPN_NAX];
    double D[TPN_NJ][TPN_NAX];
    double t[TPN_NAX];
    double G2[TPN_NJ];
} tpn_jend;

enum { TPN_LINE = 1, TPN_ARC = 2 };

typedef struct {
    int type;
    tpn_vec p0, p1;         /* start and end pose */
    double L;               /* length of the path parameter */
    tpn_vec g;              /* rate of the linearly moving axes per unit s */
    /* arc, xyz part */
    PmCartesian center, rTan, rPerp, rHelix;
    double radius, spiral, angle;
    int flat;               /* a circle, no spiral, helix or other axes */
    /* Orientation shape: rotary axis 3 + k with bit k of oshape set
     * follows the quintic oc[.][k] in t = u / L instead of the line from
     * p0 to p1, power basis, same ends. */
    unsigned oshape;
    double oc[6][TPN_NOSH];
    /* A line run by the angle of a swing beside a pole, wto > wfrom: the
     * point at u is the share (tan(th) - tan(wfrom)) / (tan(wto) -
     * tan(wfrom)) of the way from p0 to p1, th going evenly from wfrom to
     * wto with u; g is then the mean rate, and L the line's length times
     * the stretch canon measured its feed with, wlen without it. */
    double wfrom, wto, wlen;
} tpn_geom;

static inline int tpnWarped(tpn_geom const *g)
{
    return g->type == TPN_LINE && g->wto > g->wfrom;
}

/* a blend is followed in TPN_NSUB parts of equal length, each with its
 * own limits, so that only the sharpest part runs at the lowest speed */
#define TPN_NSUB 6

/* at most this many parts of the interior of a move with joints */
#define TPN_NINT 16

/* quintic blend, power basis in tau = sigma / H, sigma in [0, H] */
typedef struct {
    double c[6][TPN_NAX];
    double H;
} tpn_blend;

/* one queued move */
typedef struct {
    tpn_geom geom;
    double S0;              /* path parameter at the start of the move */
    int id;
    struct state_tag_t tag;
    int canon_type;
    unsigned char enables;
    char atspeed;
    int indexer_jnum;
    int term_cond;
    double tolerance;       /* G64 P, linear axes, 0 = none */
    double ang_tolerance;   /* G64 E, angular axes, 0 = none */
    int sync;               /* TC_SYNC_* */
    int spindle;            /* the spindle it follows */
    double uu_per_rev;
    double sync_angle;      /* revolutions past the index the thread starts at */
    double vreq;            /* requested feed, path units */
    double vlimit_scale;    /* max velocity slider scale canon sends, 0 = none */
    syncdio_t syncdio;

    double h_in;            /* blend half length at the start, 0 = none */
    double h_out;           /* blend half length at the end */
    int stop_in;            /* motion stops at the start */
    /* that stop may overlap with this move, and the share of its jerk the
     * brake is then run at, tpnLapGain() */
    int lap_in;
    double lap_soft;
    tpn_blend bin;          /* blend with the previous move */
    tpn_lim lim_bin;        /* smallest limits over the blend */
    tpn_lim lim_sub[TPN_NSUB];  /* limits of each part of the blend */
    double vreq_bin;
    double vlimit_bin;      /* slider scale of the blend, 0 = none */
    tpn_lim lim_int;        /* limits of the unblended interior */
    /* With joints the interior is followed in nint parts, from u_int[k]
     * to u_int[k + 1] from the start of the move, each with its own
     * limits, so a joint that peaks along the move (near a singular pose)
     * slows only the part it peaks in; lim_int is then the smallest of
     * them. nint = 1: lim_int alone. */
    int nint;
    double u_int[TPN_NINT + 1];
    /* how far from its start and end a blend may reach into the move
     * for the joint model of the blend to hold, TPN_BIG without joints */
    double hj_in, hj_out;
    tpn_lim lim_ip[TPN_NINT], lim_ip_hi[TPN_NINT];
    double E_ip[TPN_NINT], E_ip_hi[TPN_NINT];
    /* the same with the curvature caps opened up to the feed at the
     * highest feed override, which the runtime takes where the override
     * asks for more than the caps above allow */
    tpn_lim lim_sub_hi[TPN_NSUB], lim_int_hi;
    int tap;                /* a rigid tap (G33.1) still following the spindle */
    double tap_scale;       /* spindle speed factor of its way out */
    double E_sub[TPN_NSUB], E_int;  /* backward envelope at the entry of each piece */
    double E_sub_hi[TPN_NSUB], E_int_hi;
    /* the ramp each envelope comes from, by piece as tpnPiece() */
    tpn_ramp R[TPN_NSUB + TPN_NINT], R_hi[TPN_NSUB + TPN_NINT];
    /* bit k: the ramp of piece k starts from an envelope that came from
     * the end of the queue (lo, hi) */
    unsigned dep[2];
    double epoch;           /* the queue build that added it */
    int active;
    /* the interior is straight and bounded by the axes alone: its limits
     * are exact and taken in full */
    int exact;
    int rev_ok;             /* may be run backwards: no tap, sync or indexer */
    double hump_t;          /* speed humps shorter than this are flattened, s */
    /* what the limits of an arc allow along the path at no speed, where
     * its curvature takes nothing, see tpnSlowLim(); A0 = 0: not known,
     * J0 = 0: a trapezoidal profile, whose jerk is no limit to keep */
    double A0, C0, J0;
    /* A point-to-point move (G53.4 to G53.7) has its joint count here, 0
     * for any other move. Its joints run on the straight line from jq0
     * to jq1 and s is the joint space distance along it; geom is the
     * chord between the world ends, which only the status reads. It
     * stops at both ends and is not run backwards. */
    int joint;
    double jq0[TPN_NJ], jq1[TPN_NJ];
    double jseconds;        /* the time its feed asks for, 0 = none */
    /* Or a line on another kinematics type, jpath, -1 for none: the pose
     * runs straight from jp0 to jp1 as that type has them, s is the length
     * canon measured it with, and motion solves the joints with that
     * type's inverse every cycle, seeded from and kept in jnow. */
    int jpath;
    EmcPose jp0, jp1;
    double jnow[TPN_NJ];
    int jnow_valid;
    /* A line steered through a pole, steer_n > 0: the steer_n joints in
     * steer_joint go straight from steer_from to steer_to with the share
     * of the line, motion points the tool where they put it and solves
     * the tip on the line. It stops at both ends. */
    int steer_n;
    int steer_joint[EMCMOT_STEER_JOINTS];
    double steer_from[EMCMOT_STEER_JOINTS], steer_to[EMCMOT_STEER_JOINTS];
} tpn_seg;

/* geometry */
void tpnVecFromPose(tpn_vec *v, EmcPose const *p);
void tpnPoseFromVec(EmcPose *p, tpn_vec const *v);
int tpnLineInit(tpn_geom *g, EmcPose const *start, EmcPose const *end);
/* run the line g by the angle of a swing, from and to, its length
 * stretched */
void tpnLineWarp(tpn_geom *g, double from, double to, double stretch);
/* how far along its line a warped line is at u, 0 to 1, and how fast that
 * goes per unit u */
double tpnWarpShare(tpn_geom const *g, double u, double *rate);
/* the chord between the world ends of a point-to-point move whose joint
 * space distance is L */
void tpnChordInit(tpn_geom *g, EmcPose const *start, EmcPose const *end, double L);
int tpnArcInit(tpn_geom *g, EmcPose const *start, EmcPose const *end,
        PmCartesian const *center, PmCartesian const *normal, int turn);
void tpnGeomEval(tpn_geom const *g, double u, tpn_vec *p, tpn_vec *d1, tpn_vec *d2);
void tpnGeomBounds(tpn_geom const *g, tpn_vec *G, tpn_vec *G1, tpn_vec *G2);
/* the same over the part from ua to ub, where the move can tell */
void tpnGeomBoundsPart(tpn_geom const *g, double ua, double ub, tpn_vec *G, tpn_vec *G1,
        tpn_vec *G2);
/* bend the rotary axes of g to the quintic with rates d and second
 * derivatives dd per unit s at the start (0) and end (1), for axes in mask */
void tpnGeomShape(tpn_geom *g, unsigned mask, double const d0[TPN_NOSH],
        double const dd0[TPN_NOSH], double const d1[TPN_NOSH], double const dd1[TPN_NOSH]);
/* distance from q to the move, each axis scaled by its weight in w, the
 * turns of a helix searched within one turn of [lo, hi] only */
double tpnGeomDist(tpn_geom const *g, tpn_vec const *q, tpn_vec const *w,
        double lo, double hi);

void tpnBlendInit(tpn_blend *b, double H, tpn_vec const *p0, tpn_vec const *d0,
        tpn_vec const *dd0, tpn_vec const *p1, tpn_vec const *d1, tpn_vec const *dd1);
void tpnBlendEval(tpn_blend const *b, double sigma, tpn_vec *p, tpn_vec *d1);
void tpnBlendBounds(tpn_blend const *b, tpn_vec *G, tpn_vec *G1, tpn_vec *G2);
/* the part of b between tau = t0 and t1 as a blend of its own */
void tpnBlendPart(tpn_blend const *b, double t0, double t1, tpn_blend *part);

/* limits */
/* limits of a piece whose speed is also capped at vcap, for the
 * programmed feed vwant */
void tpnLimits(tpn_axlim const *ax, tpn_vec const *G, tpn_vec const *G1,
        tpn_vec const *G2, double vcap, double vwant, tpn_lim *lim);
/* the same in two steps, for pieces whose G1 and G2 scale by r and r^2:
 * the speed caps from the unscaled bounds, which scale by 1 / sqrt(r)
 * (V2) and r^(-2/3) (V3), then the limits at a speed V. V2 and V3 leave
 * the rest of the limits for speed changes along the path; V2max and
 * V3max leave less, taken only as far as the programmed feed needs. */
typedef struct {
    double Vg, V2, V3, V2max, V3max;
    double scale;           /* share of the curvature caps taken, 1 but at corners */
    int curved;
} tpn_caps;
void tpnLimitCaps(tpn_axlim const *ax, tpn_vec const *G, tpn_vec const *G1,
        tpn_vec const *G2, tpn_caps *caps);
/* speed cap of the curvature of a piece scaled by r, for the feed vwant */
double tpnCurveCap(tpn_caps const *caps, double r, double vwant);
void tpnLimitsAt(tpn_axlim const *ax, tpn_vec const *G, tpn_vec const *G1,
        tpn_vec const *G2, double r, double V, int curved, tpn_lim *lim);

/* the caps of the axes at r merged with those of the joints at r, as
 * caps of scale 1 */
void tpnLimitCapsJ(tpn_caps const *axcaps, double r, tpn_jlim const *jl, tpn_jb const *jb,
        tpn_caps *caps);
/* lower lim->A and lim->J to what the joints leave at V */
void tpnJointLimitsAt(tpn_jlim const *jl, tpn_jb const *jb, double r, double V, int curved,
        tpn_lim *lim);
/* tpnLimits() with the joints as well */
void tpnLimitsJ(tpn_axlim const *ax, tpn_vec const *G, tpn_vec const *G1, tpn_vec const *G2,
        tpn_jlim const *jl, tpn_jb const *jb, double vcap, double vwant, tpn_lim *lim);
/* either of them (jb NULL without joints) for a part of an arc run at a
 * steady speed, which leaves little for speed changes */
void tpnLimitsSteady(tpn_axlim const *ax, tpn_vec const *G, tpn_vec const *G1, tpn_vec const *G2,
        tpn_jlim const *jl, tpn_jb const *jb, double vcap, double vwant, tpn_lim *lim);

/* one dimensional jerk limited profile helpers */
double tpnBrakeDist(double v0, double a0, double vt, double A, double J);
/* the speed change a ramp from V with zero acceleration at both ends
 * makes over D, which is also how far above vt a stop at vt may start */
double tpnRampReach(double V, double A, double J, double D);
/* duration of the speed change dv with zero acceleration at both ends */
double tpnRampTime(double dv, double A, double J);
/* distance of that change from v0 to v1 */
double tpnRampDist(double v0, double v1, double A, double J);
/* how long a speed hump from va to vb over D, with zero acceleration at
 * both ends, stays above both, peaking at most at vtop, speeding up under
 * Aa and Ja and slowing down under Ab and Jb; 0 if it does not get above
 * them */
double tpnHumpTime(double va, double vb, double vtop, double D, double Aa, double Ja,
        double Ab, double Jb);

/* planner state, shared by tpnext.c (module API), tpn_plan.c (queue
 * build) and tpn_run.c (per cycle controller) */

#define TPN_QSIZE DEFAULT_TC_QUEUE_SIZE
/* moves already run that the queue keeps for a reverse run */
#define TPN_HIST 200
#define TPN_BIG 1e30
#define TPN_TINY 1e-12
/* braking is planned with this fraction of the tangential limits so the
 * cycle by cycle controller has headroom to follow the curve; a stop
 * inside a piece with exact limits is braked in full, see gridDist() */
#define TPN_BRAKE_SCALE 0.97
/* share of a tolerance that is used */
#define TPN_TOL_SCALE 0.98
/* queue builds kept that lowered the limits of the end of the queue */
#define TPN_GENS 32

/* fmin and fmax are library calls unless the math is fast, a cost in the
 * per piece and per cycle loops; these differ from them only on a NaN */
static inline double tpnMin(double a, double b)
{
    return b < a ? b : a;
}

static inline double tpnMax(double a, double b)
{
    return b > a ? b : a;
}

struct emcmot_status_t;
struct emcmot_config_t;

typedef struct {
    struct emcmot_status_t *emcmotStatus;
    struct emcmot_config_t *emcmotConfig;
    double (*axis_get_vel_limit)(int);
    double (*axis_get_acc_limit)(int);
    double (*axis_get_jerk_limit)(int);
    int (*axis_is_angular)(int);

    tpn_seg queue[TPN_QSIZE];
    int q_start, q_len;
    /* moves already run, kept before q_start for a reverse run */
    int h_len;
    /* G64 E for the moves queued next */
    double ang_tolerance;
    /* orientation shape of the next move added, see tpnGeomShape() */
    unsigned osh_mask;
    double osh[4][TPN_NOSH];
    /* axes of each type, bit n = axis n, from [AXIS_n]TYPE */
    unsigned lin_mask, ang_mask;
    /* controller state along the path parameter */
    double cur_s, cur_v, cur_a, cur_j;
    /* what cur_s lost to rounding: on a short move with a long swing the
     * last bit of a long path is a step of the rotary axes */
    double cur_s_lo;
    /* the servo cycle */
    double dt;
    /* lower bounds of the smallest acceleration and jerk limits of the
     * queued pieces, see reachable() */
    double A_lo, J_lo;
    /* the latest slow point reachable() found enough: its start, speed
     * cap and acceleration limit, and lower bounds of the limits of the
     * pieces from there to the end of the queue; valid while slow_A is
     * below TPN_BIG */
    double slow_P, slow_V, slow_Ap, slow_A, slow_J;
    /* spindle position sync: while track is set the controller follows
     * s_ref, v_ref and a_ref instead of the requested speed */
    int track;
    double s_ref, v_ref, a_ref, j_ref;
    /* velocity cap of the pieces the last step touched */
    double step_V;
    /* kinematics from motion, the joint limits at the last add, the
     * joints at the end of the queue, and the joint model at the end of
     * the last queued move (jtail) and at the start of the one being
     * added (jhead) */
    tp_kins_t kins;
    tpn_jlim jl;
    int jseed_valid;
    double jseed[TPN_NJ];
    tpn_jend jtail, jhead;
    /* point-to-point moves in the queue, and the joints the last one run
     * ended or was stopped on, until motion takes them */
    int jmoves;
    int jend_valid;
    double jend[TPN_NJ];
    int ndep;               /* pieces with a bit set in seg dep */
    /* queue builds so far, and the smallest limits of the moves added
     * by the builds since which ramps to rest at the end of the queue
     * have lower limits than they were stored with, oldest first */
    double epoch;
    int ngen;
    struct {
        double s;
        double A[2], J[2], V[2];
    } gen[TPN_GENS];
} tpn_state;

extern tpn_state tpn;

static inline tpn_seg *seg(int i)
{
    /* i < 0 for the moves already run */
    return &tpn.queue[(tpn.q_start + i + TPN_QSIZE) % TPN_QSIZE];
}

static inline double segEnd(tpn_seg const *sg)
{
    return sg->S0 + sg->geom.L;
}

/* the part of the path a move owns: from the start of its blend with the
 * previous move to the start of its blend with the next one */
static inline double ownedStart(tpn_seg const *sg)
{
    return sg->S0 - sg->h_in;
}

static inline double ownedEnd(tpn_seg const *sg)
{
    return sg->S0 + sg->geom.L - sg->h_out;
}

/* where the queue ends, with moves in it */
static inline double tpnQueueEnd(void)
{
    return ownedEnd(seg(tpn.q_len - 1));
}

/* r, a ramp to rest at the end of the queue (of the opened caps for hi),
 * as it ends now, at S */
static inline void tpnEndRamp(tpn_ramp const *r, int hi, double S, tpn_ramp *out)
{
    int k;
    *out = *r;
    for (k = tpn.ngen - 1; k >= 0 && tpn.gen[k].s > r->S; k--) {
        out->A = tpnMin(out->A, tpn.gen[k].A[hi]);
        out->J = tpnMin(out->J, tpn.gen[k].J[hi]);
        out->V = tpnMin(out->V, tpn.gen[k].V[hi]);
    }
    out->S = S;
    out->E = 0.0;
}

/* The speed a brake to rest over D under A and J is begun from, with a
 * cycle to spare: the controller begins it on a cycle, and is asked for
 * it a cycle early, rampOk(). Of a brake of few cycles that is much, and
 * the speed without it could not be stopped from in time. To first
 * order: the speed grows with no more than the 2/3 power of the
 * distance, taken as 3/4. */
static inline double tpnRestReach(double A, double J, double D)
{
    double v = tpnRampReach(0.0, A, J, D);
    double m = v * tpn.dt + 4.0 * J * tpn.dt * tpn.dt * tpn.dt;
    return D > m ? v * (1.0 - 0.75 * m / D) : 0.25 * v;
}

/* the envelope at Pa from such a ramp as it ends now */
static inline double tpnEndAt(tpn_ramp const *r, double Pa)
{
    return tpnMin(r->V, tpnRestReach(r->A, r->J, r->S - Pa));
}

/* the pieces of a move: the parts of its blend with the previous move,
 * then the parts of its interior */
static inline int tpnPieces(tpn_seg const *sg)
{
    return TPN_NSUB + sg->nint;
}

/* Part k of the interior of move sg from Pa to Pb along the path, with
 * its limits, the opened ones and their envelopes. Zero if it is empty. */
static inline int tpnIntPart(tpn_seg const *sg, int k, double *Pa, double *Pb,
        tpn_lim const **lim, tpn_lim const **hi, double *E, double *E_hi)
{
    if (sg->nint == 1) {
        *Pa = sg->S0 + sg->h_in;
        *Pb = ownedEnd(sg);
        *lim = &sg->lim_int;
        *hi = &sg->lim_int_hi;
        *E = sg->E_int;
        *E_hi = sg->E_int_hi;
        return 1;
    }
    double a = sg->u_int[k], b = sg->u_int[k + 1], end = sg->geom.L - sg->h_out;
    if (b <= sg->h_in || a >= end) {
        return 0;
    }
    *Pa = a <= sg->h_in ? sg->S0 + sg->h_in : sg->S0 + a;
    *Pb = b >= end ? ownedEnd(sg) : sg->S0 + b;
    *lim = &sg->lim_ip[k];
    *hi = &sg->lim_ip_hi[k];
    *E = sg->E_ip[k];
    *E_hi = sg->E_ip_hi[k];
    return 1;
}

/* Piece k of move sg: a part of the blend (k < TPN_NSUB) or of the
 * interior, as tpnIntPart(). */
static inline int tpnPiece(tpn_seg const *sg, int k, double *Pa, double *Pb,
        tpn_lim const **lim, tpn_lim const **hi, double *E, double *E_hi)
{
    if (k >= TPN_NSUB) {
        return tpnIntPart(sg, k - TPN_NSUB, Pa, Pb, lim, hi, E, E_hi);
    }
    if (sg->h_in <= 0.0) {
        return 0;
    }
    *Pa = ownedStart(sg) + 2.0 * sg->h_in * k / TPN_NSUB;
    *Pb = k == TPN_NSUB - 1 ? sg->S0 + sg->h_in
        : ownedStart(sg) + 2.0 * sg->h_in * (k + 1) / TPN_NSUB;
    *lim = &sg->lim_sub[k];
    *hi = &sg->lim_sub_hi[k];
    *E = sg->E_sub[k];
    *E_hi = sg->E_sub_hi[k];
    return 1;
}

/* limits of the interior part a move starts with (end 0) or ends with */
static inline tpn_lim const *tpnEndLim(tpn_seg const *sg, int end, int hi)
{
    if (sg->nint == 1) {
        return hi ? &sg->lim_int_hi : &sg->lim_int;
    }
    int k = end ? sg->nint - 1 : 0;
    return hi ? &sg->lim_ip_hi[k] : &sg->lim_ip[k];
}

/*
 * The limits A and J of an interior part at a speed v below its cap,
 * where the curvature leaves more than at the cap. With g, g1 and g2 the
 * bounds of the derivatives of an axis, tpnLimitsAt() allows
 *   (acc - v^2 g1) / g  and  (jerk - v^3 g2) / (9 v g1)
 * for A: the first is no less than the chord in v^2 from A0 to its value
 * at the cap, the second times v no less than the chord in v^3 from C0.
 * Two thirds of (jerk - v^3 g2) / g are left for J, no less than the
 * chord in v^3 from J0.
 */
static inline void tpnSlowLim(tpn_seg const *sg, tpn_lim const *lim, double v, double *A, double *J)
{
    double r, r3, Ar, Jr, Cr;
    *A = lim->A;
    *J = lim->J;
    if (sg->A0 <= 0.0 || v >= lim->V) {
        return;
    }
    r = v / lim->V;
    r3 = r * r * r;
    Jr = sg->J0 - (sg->J0 - 2.0 / 3.0 * lim->J) * r3;
    Ar = sg->A0 - (sg->A0 - lim->A) * r * r;
    Cr = sg->C0 - (sg->C0 - lim->A * lim->V) * r3;
    if (Ar * v > Cr) {
        Ar = Cr / v;
    }
    if (Ar > lim->A && (Jr > lim->J || sg->J0 <= 0.0)) {
        *A = Ar;
        *J = tpnMax(Jr, lim->J);
    }
}

/* queue build, tpn_plan.c */
int tpnAddSegment(TP_STRUCT * const tp, tpn_seg *sg, int canon_type, double vel,
        double ini_maxvel, double vlimit_scale, unsigned char enables, char atspeed,
        int indexer_jnum, struct state_tag_t tag);
/* The point-to-point move sg, at rest at its start, runs from the joints
 * start instead, under limits on its new joint space distance; its length
 * along the path parameter stays. */
void tpnJointRebase(TP_STRUCT const *tp, tpn_seg *sg, const double *start, double vel,
        double ini_maxvel, double acc, double ini_maxjerk);
/* the move sg leaves the queue: its envelopes from the ramp to rest at
 * the end of the queue, which the queue build keeps up to date no more,
 * are fixed where the queue ends now */
void tpnEnvLeave(tpn_seg *sg);
/* sg comes back into the queue, in a reverse run */
void tpnEnvBack(tpn_seg *sg);
/* the backward envelope of a reverse run, in x = -s */
void tpnRevEnvStart(double x, double E);
double tpnRevEnvPiece(tpn_lim const *lim, double x, tpn_ramp *r);
/* the queue was emptied */
void tpnEnvReset(void);

/* spindle synchronization, tpn_sync.c; a catch up to the spindle uses
 * this much of the acceleration and jerk limits, the rest is left for
 * following it */
#define TPN_SYNC_AMARGIN 0.9
#define TPN_SYNC_JMARGIN 0.8
/* bandwidth of the spindle estimate and of the tracking during a rigid
 * tap, rad/s: the reversals are acceleration steps it has to follow */
#define TPN_TAP_W 250.0
void tpnSyncReset(void);
int tpnSyncOn(void);
void tpnSpindleEstimate(TP_STRUCT const *tp);
/* returns nonzero while the move waits for the spindle */
int tpnSyncStart(TP_STRUCT * const tp, tpn_seg *sg);
void tpnSyncReference(TP_STRUCT const *tp);
void tpnSyncOverrun(TP_STRUCT * const tp);
/* rigid tap: one cycle of the move sg once it has started; returns one
 * of TPN_TAP_*, and the tap's position u from its start, speed and
 * acceleration */
enum { TPN_TAP_RUN, TPN_TAP_PLACE, TPN_TAP_STOPPED };
int tpnTapCycle(TP_STRUCT * const tp, tpn_seg *sg, double *u, double *v, double *a);
int tpnTapMoving(void);

/* overlap of a stop with the move after it, tpn_lap.c */
/* limits of the next move meanwhile: speed, acceleration and jerk, and
 * the deceleration and the jerk that ends a speed-up */
typedef struct {
    double V, A, Ad, J, Jd;
} tpn_lap_lim;
void tpnLapReset(void);
int tpnLapOn(void);
/* those of this cycle, 0 without an overlap */
tpn_lap_lim const *tpnLapLim(void);
double tpnLapGain(tpn_seg const *prev, tpn_seg const *sg, double *soft);
int tpnLapStart(void);
double tpnLapCycle(tpn_vec *p);
/* What is left to the stop at S now and after each cycle of the brake to
 * it, in d: returns how many cycles, 0 if it takes more than most or is
 * not settled yet; tpn_run.c */
int tpnStopRest(double S, double *d, int most);

/* per cycle controller, tpn_run.c */
void tpnRunReset(void);
/* advance cur_s, cur_v, cur_a and cur_j by one cycle, backwards along
 * the path while tp->reverse_run is set; cur_v and cur_a are then along
 * the direction of travel */
void tpnAdvance(TP_STRUCT const *tp, double scale, int stepping);
/* advance the signed state (s, v, a) of a rigid tap by one cycle,
 * following the spindle reference within the limits lim */
void tpnTapAdvance(TP_STRUCT const *tp, double *s, double *v, double *a, tpn_lim const *lim);

#endif
