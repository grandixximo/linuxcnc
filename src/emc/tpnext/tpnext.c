/********************************************************************
* Description: tpnext.c
*   Path parameter trajectory planner, loaded with [TRAJ]TPMOD=tpnextmod.
*
*   The queued moves form one path parameterised by s, the RS274NGC feed
*   length. Where two moves blend, the corner is replaced by a quintic
*   inside the G64 P and E tolerances. Every piece of the path (a blend or the
*   unblended interior of a move) gets a velocity cap and tangential
*   acceleration and jerk limits projected from the per axis limits, so
*   no axis can exceed its own limits whatever the path direction.
*
*   Every servo cycle a jerk limited controller picks the largest jerk
*   that still lets it meet every speed cap and stop ahead of it. Caps
*   beyond the braking horizon are folded into a backward envelope.
*   Feed override changes the requested speed only; the controller
*   follows it with the same jerk limits.
*
*   This file holds the module interface and the queue bookkeeping;
*   tpn_plan.c builds the queue, tpn_run.c is the per cycle controller,
*   tpn_sync.c follows the spindle for G33 and G33.1, tpn_lap.c begins a
*   move while the one before it still brakes to a stop, and tpn_geom.c
*   holds the geometry.
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#include <rtapi.h>
#include <rtapi_app.h>
#include <rtapi_math.h>
#include <rtapi_string.h>
#include <hal.h>
#include <posemath.h>
#include <emcpose.h>
#include <motion_types.h>
#include "../motion/motion.h"
#include "../tp/tp.h"
#include "tpn.h"

MODULE_LICENSE("GPL");

#define TPN_QMARGIN 20

tpn_state tpn = {
    .lin_mask = 0707,
    .ang_mask = 0070,
    .slow_A = TPN_BIG,
    .slow_J = TPN_BIG,
};

static void (*_DioWrite)(int, char);
static void (*_AioWrite)(int, double);
static void (*_SetRotaryUnlock)(int, int);
static int (*_GetRotaryIsUnlocked)(int);

void tpMotFunctions(void (*pDioWrite)(int, char)
                   ,void (*pAioWrite)(int, double)
                   ,void (*pSetRotaryUnlock)(int, int)
                   ,int (*pGetRotaryIsUnlocked)(int)
                   ,double (*paxis_get_vel_limit)(int)
                   ,double (*paxis_get_acc_limit)(int)
                   ,double (*paxis_get_jerk_limit)(int)
                   ,int (*paxis_is_angular)(int)
                   )
{
    _DioWrite = pDioWrite;
    _AioWrite = pAioWrite;
    _SetRotaryUnlock = pSetRotaryUnlock;
    _GetRotaryIsUnlocked = pGetRotaryIsUnlocked;
    tpn.axis_get_vel_limit = paxis_get_vel_limit;
    tpn.axis_get_acc_limit = paxis_get_acc_limit;
    tpn.axis_get_jerk_limit = paxis_get_jerk_limit;
    tpn.axis_is_angular = paxis_is_angular;
}

/* joint_limits is set while the planner bounds the joints itself, which
 * canon reads to leave its own per segment cap out; orient_shape tells
 * canon the planner follows the orientation shape of a move, see
 * tpSetOrientShape() */
static struct {
    hal_bool_t joint_limits;
    hal_bool_t orient_shape;
} *pins;

void tpMotKins(tp_kins_t const *kins)
{
    if (kins) {
        tpn.kins = *kins;
    } else {
        memset(&tpn.kins, 0, sizeof(tpn.kins));
    }
    if (pins) {
        hal_set_bool(pins->joint_limits, tpn.kins.inverse != 0);
    }
}

void tpMotData(emcmot_status_t *pstatus, emcmot_config_t *pconfig)
{
    tpn.emcmotStatus = pstatus;
    tpn.emcmotConfig = pconfig;
}

/* ------------------------------------------------------------ public API */

int tpCreate(TP_STRUCT * const tp, int _queueSize, int id)
{
    (void)_queueSize;
    (void)id;
    if (!tp) {
        return TP_ERR_FAIL;
    }
    tp->queueSize = TPN_QSIZE;
    return tpInit(tp);
}

int tpClearDIOs(TP_STRUCT * const tp)
{
    int i;
    tp->syncdio.anychanged = 0;
    tp->syncdio.dio_mask = 0;
    tp->syncdio.aio_mask = 0;
    for (i = 0; i < tpn.emcmotConfig->numDIO; i++) {
        tp->syncdio.dios[i] = 0;
    }
    for (i = 0; i < tpn.emcmotConfig->numAIO; i++) {
        tp->syncdio.aios[i] = 0;
    }
    return TP_ERR_OK;
}

static void statusIdle(TP_STRUCT * const tp)
{
    tpn.emcmotStatus->distance_to_go = 0;
    tpn.emcmotStatus->enables_queued = tpn.emcmotStatus->enables_new;
    tpn.emcmotStatus->requested_vel = 0;
    tpn.emcmotStatus->current_vel = 0;
    tpn.emcmotStatus->current_acc = 0;
    tpn.emcmotStatus->current_jerk = 0;
    tpn.emcmotStatus->spindleSync = 0;
    tpn.emcmotStatus->current_dir.x = 0;
    tpn.emcmotStatus->current_dir.y = 0;
    tpn.emcmotStatus->current_dir.z = 0;
    tpn.emcmotStatus->tcqlen = 0;
    ZERO_EMC_POSE(tpn.emcmotStatus->dtg);
    tp->motionType = 0;
    tp->activeDepth = 0;
}

static void queueReset(TP_STRUCT * const tp)
{
    tpn.q_start = 0;
    tpn.q_len = 0;
    tpn.h_len = 0;
    tpn.cur_s = tpn.cur_s_lo = tpn.cur_v = tpn.cur_a = tpn.cur_j = 0.0;
    tpn.jseed_valid = 0;
    tpn.jtail.valid = 0;
    tpn.jmoves = 0;
    tpnSyncReset();
    tpnRunReset();
    tpnLapReset();
    tpnEnvReset();
    tp->goalPos = tp->currentPos;
    tp->done = 1;
    tp->depth = tp->activeDepth = 0;
    tp->aborting = 0;
    tp->pausing = 0;
    tp->execId = 0;
    tp->motionType = 0;
    tp->queue._len = 0;
}

int tpClear(TP_STRUCT * const tp)
{
    queueReset(tp);
    tpn.jend_valid = 0;
    tp->nextId = 0;
    struct state_tag_t tag = {};
    tp->execTag = tag;
    tp->reverse_run = TC_DIR_FORWARD;
    tp->synchronized = 0;
    tp->uu_per_rev = 0.0;
    statusIdle(tp);
    tpn.emcmotStatus->motionFlag |= EMCMOT_MOTION_INPOS_BIT;
    return tpClearDIOs(tp);
}

int tpInit(TP_STRUCT * const tp)
{
    if (!tpn.emcmotStatus) {
        rtapi_print("tpnext: tpInit without motion data\n");
        return -1;
    }
    tp->cycleTime = 0.0;
    tp->vLimit = 0.0;
    tp->ini_maxvel = 0.0;
    tp->ini_maxjerk = 0.0;
    tp->aLimit = 0.0;
    tp->aMax = 0.0;
    tp->vMax = 0.0;
    tp->wMax = 0.0;
    tp->wDotMax = 0.0;
    tp->spindle.offset = 0.0;
    tp->spindle.revs = 0.0;
    tp->spindle.waiting_for_index = MOTION_INVALID_ID;
    tp->spindle.waiting_for_atspeed = MOTION_INVALID_ID;
    tp->reverse_run = TC_DIR_FORWARD;
    tp->termCond = TC_TERM_COND_PARABOLIC;
    tp->tolerance = 0.0;
    tp->queue.size = TPN_QSIZE;
    ZERO_EMC_POSE(tp->currentPos);
    return tpClear(tp);
}

int tpSetCycleTime(TP_STRUCT * const tp, double secs)
{
    if (!tp || secs <= 0.0) {
        return TP_ERR_FAIL;
    }
    tp->cycleTime = secs;
    tpn.dt = secs;
    return TP_ERR_OK;
}

int tpSetVmax(TP_STRUCT * const tp, double vMax, double ini_maxvel)
{
    if (!tp || vMax <= 0.0 || ini_maxvel <= 0.0) {
        return TP_ERR_FAIL;
    }
    tp->vMax = vMax;
    tp->ini_maxvel = ini_maxvel;
    return TP_ERR_OK;
}

int tpSetVlimit(TP_STRUCT * const tp, double vLimit)
{
    if (!tp) {
        return TP_ERR_FAIL;
    }
    tp->vLimit = vLimit < 0.0 ? 0.0 : vLimit;
    return TP_ERR_OK;
}

int tpSetAmax(TP_STRUCT * const tp, double aMax)
{
    if (!tp || aMax <= 0.0) {
        return TP_ERR_FAIL;
    }
    tp->aMax = aMax;
    return TP_ERR_OK;
}

int tpSetId(TP_STRUCT * const tp, int id)
{
    if (!MOTION_ID_VALID(id)) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tpSetId: invalid motion id %d\n", id);
        return TP_ERR_FAIL;
    }
    if (!tp) {
        return TP_ERR_FAIL;
    }
    tp->nextId = id;
    return TP_ERR_OK;
}

int tpGetExecId(TP_STRUCT * const tp)
{
    if (!tp) {
        return TP_ERR_FAIL;
    }
    return tp->execId;
}

struct state_tag_t tpGetExecTag(TP_STRUCT * const tp)
{
    if (!tp) {
        struct state_tag_t empty = {};
        return empty;
    }
    return tp->execTag;
}

int tpSetTermCond(TP_STRUCT * const tp, int cond, double tolerance, double angular_tolerance)
{
    if (!tp) {
        return TP_ERR_FAIL;
    }
    switch (cond) {
    case TC_TERM_COND_PARABOLIC:
    case TC_TERM_COND_TANGENT:
    case TC_TERM_COND_EXACT:
    case TC_TERM_COND_STOP:
        tp->termCond = cond;
        tp->tolerance = tolerance;
        tpn.ang_tolerance = tpnMax(0.0, angular_tolerance);
        break;
    default:
        return -1;
    }
    return TP_ERR_OK;
}

int tpSetCurrentPos(TP_STRUCT * const tp, EmcPose const * const pos)
{
    if (!tp) {
        return TP_ERR_FAIL;
    }
    if (!emcPoseValid(pos)) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tpnext: invalid pose in tpSetCurrentPos\n");
        return TP_ERR_INVALID;
    }
    tp->currentPos = *pos;
    return TP_ERR_OK;
}

int tpAddCurrentPos(TP_STRUCT * const tp, EmcPose const * const disp)
{
    if (!tp || !disp) {
        return TP_ERR_MISSING_INPUT;
    }
    if (!emcPoseValid(disp)) {
        return TP_ERR_INVALID;
    }
    emcPoseSelfAdd(&tp->currentPos, disp);
    return TP_ERR_OK;
}

int tpSetPos(TP_STRUCT * const tp, EmcPose const * const pos)
{
    if (!tp) {
        return TP_ERR_FAIL;
    }
    if (tpSetCurrentPos(tp, pos)) {
        return TP_ERR_FAIL;
    }
    tp->goalPos = *pos;
    return TP_ERR_OK;
}

int tpSetSpindleSync(TP_STRUCT * const tp, int spindle, double sync, int mode,
        double angular_offset_degrees)
{
    if (sync) {
        tp->synchronized = mode ? TC_SYNC_VELOCITY : TC_SYNC_POSITION;
        tp->uu_per_rev = sync;
        tp->spindle.spindle_num = spindle;
        /* the D word: a thread starting that angle past the index, which
         * has no direction */
        tp->spindle.pending_offset = fabs(angular_offset_degrees) / 360.0;
        /* each synchronized move may report again */
        tp->spindle.overrun_reported = 0;
    } else {
        tp->synchronized = 0;
        tp->spindle.pending_offset = 0.0;
    }
    return TP_ERR_OK;
}

int tpPause(TP_STRUCT * const tp)
{
    if (!tp) {
        return TP_ERR_FAIL;
    }
    tp->pausing = 1;
    return TP_ERR_OK;
}

int tpResume(TP_STRUCT * const tp)
{
    if (!tp) {
        return TP_ERR_FAIL;
    }
    tp->pausing = 0;
    return TP_ERR_OK;
}

int tpAbort(TP_STRUCT * const tp)
{
    if (!tp) {
        return TP_ERR_FAIL;
    }
    if (!tp->aborting) {
        tpPause(tp);
        tp->aborting = 1;
    }
    return tpClearDIOs(tp);
}

int tpGetMotionType(TP_STRUCT * const tp)
{
    return tp->motionType;
}

int tpGetPos(TP_STRUCT const * const tp, EmcPose * const pos)
{
    if (!tp) {
        ZERO_EMC_POSE((*pos));
        return TP_ERR_FAIL;
    }
    *pos = tp->currentPos;
    return TP_ERR_OK;
}

int tpGetGoalPos(TP_STRUCT const * const tp, EmcPose * const pos)
{
    if (!tp) {
        ZERO_EMC_POSE((*pos));
        return TP_ERR_FAIL;
    }
    *pos = tp->goalPos;
    return TP_ERR_OK;
}

int tpIsDone(TP_STRUCT * const tp)
{
    return tp ? tp->done : TP_ERR_OK;
}

int tpQueueDepth(TP_STRUCT * const tp)
{
    return tp ? tp->depth : TP_ERR_OK;
}

int tpActiveDepth(TP_STRUCT * const tp)
{
    return tp ? tp->activeDepth : TP_ERR_OK;
}

int tpSetAout(TP_STRUCT * const tp, unsigned char index, double start, double end)
{
    (void)end;
    if (!tp) {
        return TP_ERR_FAIL;
    }
    tp->syncdio.anychanged = 1;
    tp->syncdio.aio_mask |= (1 << index);
    tp->syncdio.aios[index] = start;
    return TP_ERR_OK;
}

int tpSetDout(TP_STRUCT * const tp, int index, unsigned char start, unsigned char end)
{
    (void)end;
    if (!tp) {
        return TP_ERR_FAIL;
    }
    tp->syncdio.anychanged = 1;
    tp->syncdio.dio_mask |= (1 << index);
    tp->syncdio.dios[index] = start > 0 ? 1 : -1;
    return TP_ERR_OK;
}

int tpIsMoving(TP_STRUCT const * const tp)
{
    (void)tp;
    return tpn.cur_v > 1e-9 || fabs(tpn.cur_a) > 1e-9 || tpnTapMoving() || tpnLapOn();
}

static void reown(TP_STRUCT * const tp, int rev);

/* The direction changes at rest only. A reverse run goes back along the
 * moves already run, as far as the queue keeps them and they may be run
 * backwards; at a move that may not it holds. At rest on a move boundary
 * the move ahead takes over at once, so that motion, stepping, sees the
 * move it is about to run. */
int tpSetRunDir(TP_STRUCT * const tp, tc_direction_t dir)
{
    if (dir != TC_DIR_FORWARD && dir != TC_DIR_REVERSE) {
        rtapi_print_msg(RTAPI_MSG_ERR, "Invalid direction flag in SetRunDir");
        return TP_ERR_FAIL;
    }
    if (dir == (tc_direction_t)tp->reverse_run) {
        return TP_ERR_OK;
    }
    if (tpIsMoving(tp)) {
        return TP_ERR_FAIL;
    }
    tp->reverse_run = dir;
    tpnRunReset();
    if (tpn.q_len > 0) {
        /* a stop on the boundary lands on the end of one move, which may
         * differ from the start of the next in the last bits */
        double b = dir == TC_DIR_REVERSE ? ownedStart(seg(0)) : ownedEnd(seg(0));
        if (fabs(tpn.cur_s - b) < 1e-9) {
            tpn.cur_s = b;
            tpn.cur_s_lo = 0.0;
        }
        reown(tp, dir == TC_DIR_REVERSE);
        tp->execId = seg(0)->id;
        tp->execTag = seg(0)->tag;
    }
    return TP_ERR_OK;
}

void tpToggleDIOs(TC_STRUCT * const tc)
{
    (void)tc;
}

int tcqFull(TC_QUEUE_STRUCT const * const tcq)
{
    (void)tcq;
    return tpn.q_len >= TPN_QSIZE - TPN_QMARGIN - TPN_HIST;
}

static void toggleDIOs(syncdio_t *io)
{
    int i;
    if (!io->anychanged) {
        return;
    }
    for (i = 0; i < tpn.emcmotConfig->numDIO; i++) {
        if (!(io->dio_mask & (1ULL << i))) {
            continue;
        }
        if (io->dios[i] > 0) {
            _DioWrite(i, 1);
        } else if (io->dios[i] < 0) {
            _DioWrite(i, 0);
        }
    }
    for (i = 0; i < tpn.emcmotConfig->numAIO; i++) {
        if (io->aio_mask & (1ULL << i)) {
            _AioWrite(i, io->aios[i]);
        }
    }
    io->anychanged = 0;
}

/* the slot of the next move, taken from the oldest move kept for a
 * reverse run if need be */
static tpn_seg *newSlot(void)
{
    if (tpn.q_len + tpn.h_len >= TPN_QSIZE) {
        tpn.h_len = TPN_QSIZE - tpn.q_len - 1;
    }
    return seg(tpn.q_len);
}

static void setReversible(tpn_seg *sg)
{
    sg->rev_ok = !sg->tap && !sg->joint && sg->sync == TC_SYNC_NONE && sg->indexer_jnum == -1;
}

int tpSetOrientShape(TP_STRUCT * const tp, unsigned mask, double const *shape)
{
    int k, m;
    if (!tp || !shape) {
        return TP_ERR_FAIL;
    }
    for (k = 0; k < TP_ORIENT_SHAPE_N; k++) {
        if (!isfinite(shape[k])) {
            return TP_ERR_FAIL;
        }
    }
    tpn.osh_mask = mask & ((1u << TPN_NOSH) - 1);
    for (m = 0; m < 4; m++) {
        for (k = 0; k < TPN_NOSH; k++) {
            tpn.osh[m][k] = shape[m * TPN_NOSH + k];
        }
    }
    return TP_ERR_OK;
}

/* The orientation shape set for the move being added, which it takes
 * whether or not the move makes it into the queue: 0 if none. */
static unsigned takeShape(void)
{
    unsigned m = tpn.osh_mask;
    tpn.osh_mask = 0;
    return m;
}

static void applyShape(tpn_geom *g, unsigned mask)
{
    if (mask) {
        tpnGeomShape(g, mask, tpn.osh[0], tpn.osh[1], tpn.osh[2], tpn.osh[3]);
    }
}

int tpAddLine(TP_STRUCT * const tp, EmcPose end, int canon_motion_type,
        double vel, double ini_maxvel, double acc, double ini_maxjerk,
        double vlimit_scale, const double *warp, const double *steer,
        unsigned char enables, char atspeed, int indexer_jnum, struct state_tag_t tag)
{
    (void)acc;
    (void)ini_maxjerk;
    unsigned shape = takeShape();
    if (!tp) {
        return TP_ERR_FAIL;
    }
    if (tpn.q_len >= TPN_QSIZE) {
        return TP_ERR_FAIL;
    }
    tpn_seg *sg = newSlot();
    sg->joint = 0;
    sg->steer_n = 0;
    if (tpnLineInit(&sg->geom, &tp->goalPos, &end)) {
        return TP_ERR_ZERO_LENGTH;
    }
    /* A line beside a pole that canon sends run by the angle of the
     * swing: its feed and its length are those of that progress. Not on a
     * move that follows the spindle, as tp. */
    if (warp && warp[2] > 0.0 && warp[1] > warp[0] && tp->synchronized == TC_SYNC_NONE
            && warp[0] > -0.5 * M_PI && warp[1] < 0.5 * M_PI) {
        tpnLineWarp(&sg->geom, warp[0], warp[1], warp[2]);
    } else if (steer && tp->synchronized == TC_SYNC_NONE && tpn.kins.forward) {
        /* steered through a pole: the joints, their start, their end */
        int i;
        for (i = 0; i < EMCMOT_STEER_JOINTS; i++) {
            int j = (int)steer[i];
            if (j < 0 || j >= TPN_NJ) {
                break;
            }
            sg->steer_joint[i] = j;
            sg->steer_from[i] = steer[EMCMOT_STEER_JOINTS + i];
            sg->steer_to[i] = steer[2 * EMCMOT_STEER_JOINTS + i];
            sg->steer_n = i + 1;
        }
    } else {
        applyShape(&sg->geom, shape);
    }
    int res = tpnAddSegment(tp, sg, canon_motion_type, vel, ini_maxvel, vlimit_scale,
            enables, atspeed, indexer_jnum, tag);
    if (res == TP_ERR_OK) {
        setReversible(sg);
        tp->goalPos = end;
    }
    return res;
}

int tpAddCircle(TP_STRUCT * const tp, EmcPose end, PmCartesian center,
        PmCartesian normal, int turn, int canon_motion_type, double vel,
        double ini_maxvel, double acc, double ini_maxjerk, double vlimit_scale,
        unsigned char enables, char atspeed, struct state_tag_t tag)
{
    (void)acc;
    (void)ini_maxjerk;
    unsigned shape = takeShape();
    if (!tp) {
        return TP_ERR_FAIL;
    }
    if (tpn.q_len >= TPN_QSIZE) {
        return TP_ERR_FAIL;
    }
    tpn_seg *sg = newSlot();
    sg->joint = 0;
    sg->steer_n = 0;
    if (tpnArcInit(&sg->geom, &tp->goalPos, &end, &center, &normal, turn)) {
        return TP_ERR_ZERO_LENGTH;
    }
    applyShape(&sg->geom, shape);
    int res = tpnAddSegment(tp, sg, canon_motion_type, vel, ini_maxvel, vlimit_scale,
            enables, atspeed, -1, tag);
    if (res == TP_ERR_OK) {
        setReversible(sg);
        tp->goalPos = end;
    }
    return res;
}

int tpAddRigidTap(TP_STRUCT * const tp, EmcPose end, double vel, double ini_maxvel,
        double acc, double ini_maxjerk, unsigned char enables, double scale,
        struct state_tag_t tag)
{
    (void)acc;
    (void)ini_maxjerk;
    if (!tp) {
        return TP_ERR_FAIL;
    }
    if (!tp->synchronized) {
        rtapi_print_msg(RTAPI_MSG_ERR, "Cannot add unsynchronized rigid tap move.\n");
        return TP_ERR_FAIL;
    }
    if (tpn.q_len >= TPN_QSIZE) {
        return TP_ERR_FAIL;
    }
    tpn_seg *sg = newSlot();
    sg->joint = 0;
    sg->steer_n = 0;
    /* only XYZ move */
    EmcPose bottom = tp->goalPos;
    bottom.tran = end.tran;
    if (tpnLineInit(&sg->geom, &tp->goalPos, &bottom)) {
        return TP_ERR_ZERO_LENGTH;
    }
    /* the spindle always has to be at speed */
    int res = tpnAddSegment(tp, sg, 0, vel, ini_maxvel, 0.0, enables, 1, -1, tag);
    if (res == TP_ERR_OK) {
        sg->tap = 1;
        sg->tap_scale = scale > 0.0 ? scale : 1.0;
        setReversible(sg);
    }
    /* the tap ends where it started, goalPos stays */
    return res;
}

/* the first n joints of point-to-point move sg at S; on a line on another
 * kinematics type the ones motion last solved, and the ends exact */
static void jointsAt(tpn_seg const *sg, double S, int n, double *q)
{
    double f = sg->geom.L > 0.0 ? (S - sg->S0) / sg->geom.L : 1.0;
    int j;
    f = tpnMin(tpnMax(f, 0.0), 1.0);
    for (j = 0; j < n; j++) {
        if (sg->jpath < 0) {
            q[j] = sg->jq0[j] + f * (sg->jq1[j] - sg->jq0[j]);
        } else if (f >= 1.0) {
            q[j] = sg->jq1[j];
        } else {
            q[j] = sg->jnow_valid ? sg->jnow[j] : sg->jq0[j];
        }
    }
}

/* A point-to-point move (G53.4 to G53.7): motion hands the joints at both
 * ends and the limits of the slowest joint scaled onto the joint space
 * distance, which is the path parameter along the move. With path_type a
 * kinematics type it is a line on that type from path_start to path_end,
 * path_length long as canon measured it, the path parameter instead. */
int tpAddJointLine(TP_STRUCT * const tp, const double *start, const double *end,
        int num_joints, EmcPose world_end, int path_type,
        const EmcPose *path_start, const EmcPose *path_end, double path_length,
        int canon_motion_type,
        double vel, double ini_maxvel, double acc, double ini_maxjerk,
        double seconds, unsigned char enables, struct state_tag_t tag)
{
    double L = 0.0;
    int j;
    if (!tp || !start || !end || num_joints <= 0 || num_joints > TPN_NJ
            || (path_type >= 0 && (!path_start || !path_end))) {
        return TP_ERR_MISSING_INPUT;
    }
    if (tpn.q_len >= TPN_QSIZE) {
        return TP_ERR_FAIL;
    }
    for (j = 0; j < num_joints; j++) {
        L += (end[j] - start[j]) * (end[j] - start[j]);
    }
    L = path_type >= 0 ? path_length : sqrt(L);
    if (L < TP_POS_EPSILON) {
        return TP_ERR_ZERO_LENGTH;
    }
    /* a feed asked for a time: keep it, the limits still cap it */
    if (seconds > 0.0 && L / seconds < vel) {
        vel = L / seconds;
    }
    tpn_seg *sg = newSlot();
    tpnChordInit(&sg->geom, &tp->goalPos, &world_end, L);
    sg->joint = num_joints;
    for (j = 0; j < TPN_NJ; j++) {
        sg->jq0[j] = j < num_joints ? start[j] : 0.0;
        sg->jq1[j] = j < num_joints ? end[j] : 0.0;
    }
    sg->jpath = path_type < 0 ? -1 : path_type;
    if (path_type >= 0) {
        sg->jp0 = *path_start;
        sg->jp1 = *path_end;
    }
    sg->jnow_valid = 0;
    sg->jseconds = seconds;
    sg->lim_int.A = acc;
    sg->lim_int.J = ini_maxjerk;
    /* the max velocity slider caps the tool as canon measures a straight
     * move, along the chord between the ends: X Y Z, else U V W, and not
     * at all when only the angular axes move; so the move takes at least
     * as long as the chord would at the slider's speed */
    double vls = 0.0;
    int tier;
    for (tier = 0; tier <= 6 && vls == 0.0; tier += 6) {
        double c2 = 0.0;
        for (j = tier; j < tier + 3; j++) {
            if (tpn.lin_mask & (1u << j)) {
                double d = sg->geom.p1.v[j] - sg->geom.p0.v[j];
                c2 += d * d;
            }
        }
        if (c2 > TP_POS_EPSILON * TP_POS_EPSILON) {
            vls = L / sqrt(c2);
        }
    }
    int res = tpnAddSegment(tp, sg, canon_motion_type, vel, ini_maxvel, vls, enables, 0, -1,
            tag);
    if (res == TP_ERR_OK) {
        sg->rev_ok = 0;
        tp->goalPos = world_end;
    }
    return res;
}

/* The point-to-point move at the front of the queue, not yet started and
 * the machine at rest at its start: 0, or its joint count, the joints it
 * was planned between and the pose it was planned from. Not a line on
 * another kinematics type, which starts where the interpreter solved it. */
static tpn_seg *jointAtStart(TP_STRUCT const * const tp)
{
    tpn_seg *sg = seg(0);
    if (!tp || tp->aborting || tp->reverse_run || tpn.q_len == 0 || !sg->joint || sg->active
            || sg->jpath >= 0 || tpn.cur_s > sg->S0 || tpn.cur_v != 0.0) {
        return 0;
    }
    return sg;
}

int tpPeekJointStart(TP_STRUCT const * const tp, double * const start,
        double * const end, EmcPose * const world_start)
{
    tpn_seg const *sg = jointAtStart(tp);
    int j;
    if (!sg || !start || !end || !world_start) {
        return 0;
    }
    for (j = 0; j < sg->joint; j++) {
        start[j] = sg->jq0[j];
        end[j] = sg->jq1[j];
    }
    tpnPoseFromVec(world_start, &sg->geom.p0);
    return sg->joint;
}

/* The joints arrived on another solution of the pose than the move was
 * planned from (beside a pole): it runs from them instead. Its length
 * along the path parameter stays, the moves behind it are planned along
 * it, and its limits are put on the joint space distance there is now. */
int tpRebaseJointStart(TP_STRUCT * const tp, const double *start,
        EmcPose world_start, double vel, double ini_maxvel, double acc,
        double ini_maxjerk)
{
    tpn_seg *sg = jointAtStart(tp);
    (void)world_start;
    if (!tp || !start) {
        return TP_ERR_MISSING_INPUT;
    }
    if (!sg) {
        return TP_ERR_FAIL;
    }
    tpnJointRebase(tp, sg, start, vel, ini_maxvel, acc, ini_maxjerk);
    return TP_ERR_OK;
}

int tpGetJointPos(TP_STRUCT const * const tp, double * const joints)
{
    tpn_seg const *sg = seg(0);
    if (!tp || !joints || tpn.q_len == 0 || !sg->joint || !sg->active) {
        return 0;
    }
    jointsAt(sg, tpn.cur_s, sg->joint, joints);
    return sg->joint;
}

/* the pose the active move is at, when it is a line on another kinematics
 * type and between its ends: motion solves the joints there with that
 * type's inverse. Returns the type, or -1. */
int tpGetJointPath(TP_STRUCT const * const tp, EmcPose * const pose)
{
    tpn_seg const *sg = seg(0);
    EmcPose d;
    double f;
    if (!tp || !pose || tpn.q_len == 0 || !sg->joint || !sg->active || sg->jpath < 0
            || sg->geom.L <= 0.0) {
        return -1;
    }
    f = (tpn.cur_s - sg->S0) / sg->geom.L;
    if (f <= 0.0 || f >= 1.0) {
        return -1;
    }
    emcPoseSub(&sg->jp1, &sg->jp0, &d);
    pose->tran.x = sg->jp0.tran.x + f * d.tran.x;
    pose->tran.y = sg->jp0.tran.y + f * d.tran.y;
    pose->tran.z = sg->jp0.tran.z + f * d.tran.z;
    pose->a = sg->jp0.a + f * d.a;
    pose->b = sg->jp0.b + f * d.b;
    pose->c = sg->jp0.c + f * d.c;
    pose->u = sg->jp0.u + f * d.u;
    pose->v = sg->jp0.v + f * d.v;
    pose->w = sg->jp0.w + f * d.w;
    return sg->jpath;
}

/* the joints motion solved for that pose, the next cycle's seed and where
 * an abort holds the joints */
void tpSetJointPos(TP_STRUCT * const tp, const double * const joints)
{
    tpn_seg *sg = seg(0);
    int j;
    if (!tp || !joints || tpn.q_len == 0 || !sg->joint || !sg->active) {
        return;
    }
    for (j = 0; j < sg->joint; j++) {
        sg->jnow[j] = joints[j];
    }
    sg->jnow_valid = 1;
}

int tpTakeJointEnd(TP_STRUCT * const tp, double * const joints)
{
    int j;
    if (!tp || !joints || !tpn.jend_valid) {
        return 0;
    }
    for (j = 0; j < TPN_NJ; j++) {
        joints[j] = tpn.jend[j];
    }
    tpn.jend_valid = 0;
    return 1;
}

int tpJointSegmentsQueued(TP_STRUCT const * const tp)
{
    return tp ? tpn.jmoves : 0;
}

int tpGetQueueEndJoints(TP_STRUCT const * const tp, double * const joints)
{
    tpn_seg const *sg = seg(tpn.q_len - 1);
    int j;
    if (!tp || !joints || tpn.q_len == 0 || !sg->joint) {
        return 0;
    }
    for (j = 0; j < TPN_NJ; j++) {
        joints[j] = sg->jq1[j];
    }
    return 1;
}

/* ------------------------------------------------------------ runtime */

/* pose at path parameter S, from the first move that owns it */
static void poseAt(double S, tpn_vec *p, tpn_vec *d1)
{
    int i;
    tpn_seg *sg = seg(0);
    for (i = 0; i < tpn.q_len; i++) {
        sg = seg(i);
        if (S < ownedEnd(sg) || i == tpn.q_len - 1) {
            break;
        }
    }
    double u = S - sg->S0 + tpn.cur_s_lo;
    if (sg->h_in > 0.0 && S < sg->S0 + sg->h_in) {
        tpnBlendEval(&sg->bin, tpnMax(u + sg->h_in, 0.0), p, d1);
        return;
    }
    if (u < 0.0) {
        u = 0.0;
    }
    tpnGeomEval(&sg->geom, u, p, d1, 0);
}

static void updateStatus(TP_STRUCT * const tp, tpn_vec const *d1)
{
    tpn_seg *sg = seg(0);
    EmcPose end;
    double m;
    /* a reverse run goes to the start of the move */
    int rev = tp->reverse_run == TC_DIR_REVERSE;
    tp->motionType = sg->canon_type;
    tp->execId = sg->id;
    tp->execTag = sg->tag;
    tp->activeDepth = (sg->h_in > 0.0 && tpn.cur_s < sg->S0 + sg->h_in) ? 2 : 1;
    tpn.emcmotStatus->distance_to_go = tpnMax(0.0, rev ? tpn.cur_s - sg->S0 : segEnd(sg) - tpn.cur_s);
    tpn.emcmotStatus->enables_queued = sg->enables;
    tpn.emcmotStatus->requested_vel = sg->vreq;
    tpn.emcmotStatus->current_vel = tpn.cur_v;
    if (tpnWarped(&sg->geom)) {
        /* along the line, as on any other */
        double rate, share = tpnWarpShare(&sg->geom, tpn.cur_s - sg->S0, &rate);
        tpn.emcmotStatus->distance_to_go = (rev ? share : 1.0 - share) * sg->geom.wlen;
        tpn.emcmotStatus->current_vel = tpn.cur_v * rate * sg->geom.wlen;
    }
    tpn.emcmotStatus->current_acc = tpn.cur_a;
    tpn.emcmotStatus->current_jerk = tpn.cur_j;
    tpn.emcmotStatus->spindleSync = tpnSyncOn();
    tpn.emcmotStatus->tcqlen = tpn.q_len;
    m = sqrt(d1->v[0] * d1->v[0] + d1->v[1] * d1->v[1] + d1->v[2] * d1->v[2]);
    if (rev) {
        m = -m;
    }
    if (fabs(m) > 1e-12) {
        tpn.emcmotStatus->current_dir.x = d1->v[0] / m;
        tpn.emcmotStatus->current_dir.y = d1->v[1] / m;
        tpn.emcmotStatus->current_dir.z = d1->v[2] / m;
    } else {
        tpn.emcmotStatus->current_dir.x = 0;
        tpn.emcmotStatus->current_dir.y = 0;
        tpn.emcmotStatus->current_dir.z = 0;
    }
    tpnPoseFromVec(&end, rev ? &sg->geom.p0 : &sg->geom.p1);
    emcPoseSub(&end, &tp->currentPos, &tpn.emcmotStatus->dtg);
}

/* what the start of the move after sg lost to rounding */
static double startLost(tpn_seg const *sg)
{
    return segEnd(sg) - sg->S0 - sg->geom.L;
}

static void popFront(TP_STRUCT * const tp)
{
    tpn_seg *sg = seg(0);
    tpn.cur_s_lo = tpn.cur_s == segEnd(sg) ? 0.0 : tpn.cur_s_lo + startLost(sg);
    tpnEnvLeave(sg);
    if (sg->joint) {
        /* the joints it ended on seed motion's inverse of the point it
         * left the machine at, which may have more than one joint set */
        jointsAt(sg, segEnd(sg), TPN_NJ, tpn.jend);
        tpn.jend_valid = 1;
        tpn.jmoves--;
    }
    tpn.q_start = (tpn.q_start + 1) % TPN_QSIZE;
    tpn.q_len--;
    if (tpn.h_len < TPN_QSIZE - tpn.q_len) {
        tpn.h_len++;
    }
    tp->queue._len = tpn.q_len;
    tp->depth = tpn.q_len;
    tpn.emcmotStatus->tcqlen = tpn.q_len;
}

/* take the last move run back into the queue, in a reverse run */
static void pushFront(TP_STRUCT * const tp)
{
    tpn.q_start = (tpn.q_start + TPN_QSIZE - 1) % TPN_QSIZE;
    tpn.q_len++;
    tpn.h_len--;
    tpnEnvBack(seg(0));
    tpn.cur_s_lo -= startLost(seg(0));
    tp->queue._len = tpn.q_len;
    tp->depth = tpn.q_len;
    tpn.emcmotStatus->tcqlen = tpn.q_len;
}

/* returns nonzero while the move has to wait before it may start */
static int activate(TP_STRUCT * const tp, tpn_seg *sg)
{
    int s;
    if (sg->active) {
        return 0;
    }
    if (sg->atspeed) {
        for (s = 0; s < tpn.emcmotConfig->numSpindles; s++) {
            if (!tpn.emcmotStatus->spindle_status[s].at_speed) {
                tp->spindle.waiting_for_atspeed = sg->id;
                return 1;
            }
        }
        tp->spindle.waiting_for_atspeed = MOTION_INVALID_ID;
    }
    if (sg->indexer_jnum != -1) {
        _SetRotaryUnlock(sg->indexer_jnum, 1);
        if (!_GetRotaryIsUnlocked(sg->indexer_jnum)) {
            return 1;
        }
    }
    if (sg->sync == TC_SYNC_POSITION && !tpnSyncOn() && tpnSyncStart(tp, sg)) {
        return 1;
    }
    sg->active = 1;
    toggleDIOs(&sg->syncdio);
    tp->execTag = sg->tag;
    return 0;
}

/* The tap has come to rest above its start: the rest of the move is a
 * plain line back down to the start, ending where the tap's length
 * ended so the moves after it keep their place along the path. */
static void tapToPath(tpn_seg *sg, double u, double v, double a)
{
    EmcPose from, to;
    tpn_vec q;
    int i;
    double end = segEnd(sg);
    for (i = 0; i < TPN_NAX; i++) {
        q.v[i] = sg->geom.p0.v[i] + sg->geom.g.v[i] * u;
    }
    tpnPoseFromVec(&from, &q);
    tpnPoseFromVec(&to, &sg->geom.p0);
    if (tpnLineInit(&sg->geom, &from, &to)) {
        /* already there */
        sg->geom.p1 = sg->geom.p0;
        sg->geom.L = 0.0;
        for (i = 0; i < TPN_NAX; i++) {
            sg->geom.g.v[i] = 0.0;
        }
        v = a = 0.0;
    }
    sg->S0 = end - sg->geom.L;
    sg->tap = 0;
    sg->sync = TC_SYNC_NONE;
    sg->vreq = sg->lim_int.V;
    sg->lim_int_hi = sg->lim_int;
    sg->E_int = sg->E_int_hi = tpnMin(sg->lim_int.V, tpnRestReach(
                sg->lim_int.A * TPN_BRAKE_SCALE, sg->lim_int.J * TPN_BRAKE_SCALE, sg->geom.L));
    sg->R[TPN_NSUB].J = sg->R_hi[TPN_NSUB].J = 0.0;
    tpnSyncReset();
    tpnRunReset();
    tpn.cur_s = sg->S0;
    tpn.cur_s_lo = 0.0;
    tpn.cur_v = tpnMax(v, 0.0);
    tpn.cur_a = a;
    tpn.cur_j = 0.0;
}

/* One cycle of a rigid tap that follows the spindle. On the cycle it
 * comes to rest above its start it hands over to the path controller,
 * which takes the next cycle. */
static int tapCycle(TP_STRUCT * const tp, tpn_seg *sg)
{
    double u, v, a;
    int i, r = tpnTapCycle(tp, sg, &u, &v, &a);
    tpn_vec p, d1;
    if (r == TPN_TAP_STOPPED) {
        queueReset(tp);
        statusIdle(tp);
        tp->spindle.waiting_for_index = MOTION_INVALID_ID;
        tp->spindle.waiting_for_atspeed = MOTION_INVALID_ID;
        return TP_ERR_STOPPED;
    }
    for (i = 0; i < TPN_NAX; i++) {
        p.v[i] = sg->geom.p0.v[i] + sg->geom.g.v[i] * u;
        d1.v[i] = v < 0.0 ? -sg->geom.g.v[i] : sg->geom.g.v[i];
    }
    double dtg = fabs(sg->geom.L - u);
    if (r == TPN_TAP_PLACE) {
        tapToPath(sg, u, v, a);
        dtg = sg->geom.L;
    }
    tpnPoseFromVec(&tp->currentPos, &p);
    updateStatus(tp, &d1);
    tpn.emcmotStatus->distance_to_go = dtg;
    tpn.emcmotStatus->current_vel = fabs(v);
    tpn.emcmotStatus->current_acc = a;
    return TP_ERR_OK;
}

/* in a reverse run, take back the moves s has gone back into */
static void takeBack(TP_STRUCT * const tp)
{
    while (tpn.h_len > 0 && tpn.cur_s <= ownedStart(seg(0)) && seg(-1)->rev_ok) {
        pushFront(tp);
    }
}

/* returns nonzero while a finished move still has to wait */
static int finish(tpn_seg *sg)
{
    if (sg->indexer_jnum != -1) {
        _SetRotaryUnlock(sg->indexer_jnum, 0);
        if (_GetRotaryIsUnlocked(sg->indexer_jnum)) {
            return 1;
        }
    }
    return 0;
}

/* the move that owns s along the direction of travel goes to the front:
 * the moves s has left, or in a reverse run gone back into */
static void reown(TP_STRUCT * const tp, int rev)
{
    if (rev) {
        takeBack(tp);
        return;
    }
    while (tpn.q_len > 1 && tpn.cur_s >= ownedEnd(seg(0)) && !finish(seg(0))) {
        popFront(tp);
    }
}

int tpRunCycle(TP_STRUCT * const tp, long period)
{
    (void)period;
    int stepping = tpn.emcmotStatus->stepping;

    tpnSpindleEstimate(tp);

    if (tpn.q_len == 0) {
        queueReset(tp);
        statusIdle(tp);
        tpResume(tp);
        return TP_ERR_WAITING;
    }

    if (tp->aborting && tpn.cur_v <= 0.0 && tpn.cur_a == 0.0 && !tpnTapMoving() && !tpnLapOn()) {
        /* stopped inside a point-to-point move: the machine is where the
         * joints put it, which motion found from them last cycle, not on
         * the chord, and the joints stay where they are */
        int jhold = seg(0)->joint && seg(0)->active;
        if (jhold) {
            jointsAt(seg(0), tpn.cur_s, TPN_NJ, tpn.jend);
            tp->currentPos = tpn.emcmotStatus->carte_pos_cmd;
        }
        tpn.jend_valid = jhold;
        if (seg(0)->steer_n && seg(0)->active) {
            /* stopped inside a line steered through a pole: the tool
             * points where the steered joints put it, off the line's own
             * pose, and the planner stays there, so that the servo
             * thread's inverse, seeded from those joints, keeps them */
            tp->currentPos = tpn.emcmotStatus->carte_pos_cmd;
        }
        queueReset(tp);
        statusIdle(tp);
        tp->reverse_run = TC_DIR_FORWARD;
        tp->spindle.waiting_for_index = MOTION_INVALID_ID;
        tp->spindle.waiting_for_atspeed = MOTION_INVALID_ID;
        return TP_ERR_STOPPED;
    }

    int rev = tp->reverse_run == TC_DIR_REVERSE;
    if (rev) {
        takeBack(tp);
        if (!seg(0)->rev_ok) {
            /* a move that may not be run backwards: hold */
            return TP_ERR_WAITING;
        }
    }
    if (!rev && !stepping && !tp->pausing && !tp->aborting && seg(0)->active
            && tpn.emcmotStatus->net_feed_scale > 0.0) {
        /* the next move begins while the last ones still brake */
        int m = tpnLapStart();
        if (m > 0) {
            tpn.cur_s = seg(m)->S0;
            tpn.cur_v = tpn.cur_a = tpn.cur_j = 0.0;
            for (; m > 0; m--) {
                activate(tp, seg(0));
                popFront(tp);
            }
            tpn.cur_s_lo = 0.0;
            tpnRunReset();
        }
    }
    /* moves the controller has left */
    while (!rev && tpn.q_len > 1 && tpn.cur_s >= ownedEnd(seg(0))) {
        if (finish(seg(0))) {
            return TP_ERR_WAITING;
        }
        popFront(tp);
    }
    if (!rev && tpn.q_len == 1 && tpn.cur_s >= segEnd(seg(0)) && tpn.cur_v <= 0.0 && !tpnLapOn()) {
        if (finish(seg(0))) {
            return TP_ERR_WAITING;
        }
        tpnPoseFromVec(&tp->currentPos, &seg(0)->geom.p1);
        popFront(tp);
        queueReset(tp);
        statusIdle(tp);
        return TP_ERR_OK;
    }
    if (seg(0)->tap) {
        /* a tap starts on the index even right after a thread */
        if (!seg(0)->active) {
            tpnSyncReset();
        }
        if (activate(tp, seg(0))) {
            return TP_ERR_WAITING;
        }
        return tapCycle(tp, seg(0));
    }
    if (seg(0)->sync != TC_SYNC_POSITION) {
        tpnSyncReset();
    }
    /* the moves taken back in a reverse run were activated on the way */
    if (!rev && activate(tp, seg(0))) {
        return TP_ERR_WAITING;
    }

    double scale = tpn.emcmotStatus->net_feed_scale;
    /* a thread runs at the spindle's pace, through feed hold and override */
    tpn.track = tpnSyncOn() && !tp->aborting;
    if (tpn.track) {
        tpnSyncReference(tp);
        scale = 1.0;
    } else if (tp->pausing || tp->aborting) {
        scale = 0.0;
    }
    if (scale < 0.0) {
        scale = 0.0;
    }
    tpnAdvance(tp, scale, stepping);
    if (tpn.track) {
        tpnSyncOverrun(tp);
    }
    /* on the cycle s gets there, so that a single step pauses before the
     * next move runs */
    reown(tp, rev);

    tpn_vec p, d1;
    poseAt(tpn.cur_s, &p, &d1);
    double vlap = tpnLapOn() ? tpnLapCycle(&p) : 0.0;
    tpnPoseFromVec(&tp->currentPos, &p);
    updateStatus(tp, &d1);
    tpn.emcmotStatus->current_vel = tpnMax(tpn.emcmotStatus->current_vel, vlap);
    return TP_ERR_OK;
}

/* The joints a line steered through a pole puts where they are now, as
 * tp: how many, 0 when the move at the head of the queue is no such line */
int tpGetSteer(TP_STRUCT const * const tp, int * const joint, double * const at)
{
    tpn_seg const *sg;
    double f;
    int i;
    if (!tp || !joint || !at || tpn.q_len == 0) {
        return 0;
    }
    sg = seg(0);
    if (!sg->steer_n) {
        return 0;
    }
    f = sg->geom.L > 0.0 ? (tpn.cur_s - sg->S0) / sg->geom.L : 1.0;
    f = tpnMin(tpnMax(f, 0.0), 1.0);
    for (i = 0; i < sg->steer_n; i++) {
        joint[i] = sg->steer_joint[i];
        at[i] = sg->steer_from[i] + f * (sg->steer_to[i] - sg->steer_from[i]);
    }
    return sg->steer_n;
}

/* ------------------------------------------------------------ module */

static int tpnext_id;

int rtapi_app_main(void)
{
    tpnext_id = hal_init("tpnextmod");
    if (tpnext_id < 0) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tpnextmod: hal_init() failed\n");
        return -1;
    }
    pins = hal_malloc(sizeof(*pins));
    if (!pins || hal_pin_new_bool(tpnext_id, HAL_OUT, &pins->joint_limits, 0,
                "tpnextmod.joint-limits") < 0
            || hal_pin_new_bool(tpnext_id, HAL_OUT, &pins->orient_shape, 0,
                "tpnextmod.orient-shape") < 0) {
        pins = 0;
        hal_exit(tpnext_id);
        return -1;
    }
    hal_set_bool(pins->orient_shape, 1);
    hal_ready(tpnext_id);
    return 0;
}

void rtapi_app_exit(void)
{
    hal_exit(tpnext_id);
}

EXPORT_SYMBOL(tpMotFunctions);
EXPORT_SYMBOL(tpMotData);
EXPORT_SYMBOL(tpMotKins);

EXPORT_SYMBOL(tpAbort);
EXPORT_SYMBOL(tpActiveDepth);
EXPORT_SYMBOL(tpAddCircle);
EXPORT_SYMBOL(tpAddJointLine);
EXPORT_SYMBOL(tpAddLine);
EXPORT_SYMBOL(tpAddRigidTap);
EXPORT_SYMBOL(tpClear);
EXPORT_SYMBOL(tpCreate);
EXPORT_SYMBOL(tpGetExecId);
EXPORT_SYMBOL(tpGetExecTag);
EXPORT_SYMBOL(tpGetGoalPos);
EXPORT_SYMBOL(tpGetJointPos);
EXPORT_SYMBOL(tpGetJointPath);
EXPORT_SYMBOL(tpGetMotionType);
EXPORT_SYMBOL(tpGetPos);
EXPORT_SYMBOL(tpGetQueueEndJoints);
EXPORT_SYMBOL(tpIsDone);
EXPORT_SYMBOL(tpPeekJointStart);
EXPORT_SYMBOL(tpGetSteer);
EXPORT_SYMBOL(tpRebaseJointStart);
EXPORT_SYMBOL(tpJointSegmentsQueued);
EXPORT_SYMBOL(tpPause);
EXPORT_SYMBOL(tpQueueDepth);
EXPORT_SYMBOL(tpResume);
EXPORT_SYMBOL(tpRunCycle);
EXPORT_SYMBOL(tpSetAmax);
EXPORT_SYMBOL(tpSetAout);
EXPORT_SYMBOL(tpSetCycleTime);
EXPORT_SYMBOL(tpSetDout);
EXPORT_SYMBOL(tpSetId);
EXPORT_SYMBOL(tpSetJointPos);
EXPORT_SYMBOL(tpSetPos);
EXPORT_SYMBOL(tpSetRunDir);
EXPORT_SYMBOL(tpSetSpindleSync);
EXPORT_SYMBOL(tpSetTermCond);
EXPORT_SYMBOL(tpSetOrientShape);
EXPORT_SYMBOL(tpSetVlimit);
EXPORT_SYMBOL(tpSetVmax);
EXPORT_SYMBOL(tpTakeJointEnd);

EXPORT_SYMBOL(tcqFull);
