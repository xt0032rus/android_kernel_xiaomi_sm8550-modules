/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2020, The Linux Foundation. All rights reserved.
 * Copyright (c) 2020 XiaoMi, Inc. All rights reserved.
 */

#define pr_fmt(fmt) "mi_sde_crtc:[%s:%d] " fmt, __func__, __LINE__

#include <linux/ktime.h>
#include <linux/moduleparam.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <drm/drm_crtc.h>
#include "sde_connector.h"
#include "sde_crtc.h"
#include "dsi_display.h"
#include "mi_disp_feature.h"
#include "mi_dsi_display.h"
#include "mi_sde_connector.h"
#include "mi_sde_crtc.h"

void mi_sde_crtc_check_layer_flags(struct drm_crtc *crtc)
{
	struct drm_connector *conn;
	struct drm_connector_list_iter conn_iter;

	drm_connector_list_iter_begin(crtc->dev, &conn_iter);
	drm_for_each_connector_iter(conn, &conn_iter) {
		if (conn->state && (conn->state->crtc == crtc)
				&& (conn->connector_type == DRM_MODE_CONNECTOR_DSI)) {
			mi_sde_connector_check_layer_flags(conn);
		}
	}
	drm_connector_list_iter_end(&conn_iter);
}


/*
 * MI_DISP_EVENT_FRAME_COMMIT
 *
 * Tells userspace (the under-display light sensor compensation service) that
 * new content was committed to a panel, so it can sample the pixels above the
 * sensor with concurrent writeback (CWB). Stock Xiaomi does this from inside
 * the display HAL, waking a helper thread on every composed frame.
 *
 * Timing matches the stock trigger:
 * - leading edge: a commit at least frame_commit_interval_ms after the last
 *   event is reported right away (stock ro.vendor.cwb.timeout, 300 ms);
 * - trailing edge: if commits were held back by that limit, one more event is
 *   sent once commits stop for frame_commit_settle_ms (stock: 150 ms), so the
 *   final frame of every animation is sampled. Stock skips this for bursts of
 *   five frames or fewer; here any held-back commit gets it.
 *
 * Cost:
 * - nobody registered: one atomic_read per commit;
 * - registered: a short spinlock per commit, and at most one event per
 *   interval, plus one at the end of a burst;
 * - commits that carry a writeback connector (the CWB capture itself) are
 *   ignored, so a capture never triggers another one.
 */
static uint frame_commit_interval_ms = 300;
module_param_named(mi_frame_commit_interval_ms, frame_commit_interval_ms, uint, 0644);
MODULE_PARM_DESC(mi_frame_commit_interval_ms, "Minimum gap between frame commit events (ms)");

static uint frame_commit_settle_ms = 150;
module_param_named(mi_frame_commit_settle_ms, frame_commit_settle_ms, uint, 0644);
MODULE_PARM_DESC(mi_frame_commit_settle_ms, "Quiet time before the trailing frame commit event (ms)");

struct mi_frame_commit {
	spinlock_t lock;
	struct delayed_work trailing_work;
	ktime_t last_event;
	ktime_t last_commit;
	bool pending;		/* a commit was held back since the last event */
	bool work_queued;
	u32 seq;
	int disp_id;
};

static void mi_frame_commit_trailing_work(struct work_struct *work);

#define MI_FRAME_COMMIT_INIT(i) [i] = { \
	.lock = __SPIN_LOCK_UNLOCKED(mi_frame_commit[i].lock), \
	.trailing_work = __DELAYED_WORK_INITIALIZER(mi_frame_commit[i].trailing_work, \
			mi_frame_commit_trailing_work, 0), \
	.disp_id = i, \
}

static struct mi_frame_commit mi_frame_commit[MI_DISP_MAX] = {
	MI_FRAME_COMMIT_INIT(MI_DISP_PRIMARY),
	MI_FRAME_COMMIT_INIT(MI_DISP_SECONDARY),
};
static_assert(MI_DISP_MAX == 2, "initialise mi_frame_commit for every display");

static void mi_frame_commit_send(int disp_id, u32 seq)
{
	if (mi_disp_feature_has_frame_listener(disp_id))
		mi_disp_feature_event_notify_by_type(disp_id,
				MI_DISP_EVENT_FRAME_COMMIT, sizeof(seq), seq);
}

static void mi_frame_commit_trailing_work(struct work_struct *work)
{
	struct mi_frame_commit *fc = container_of(to_delayed_work(work),
			struct mi_frame_commit, trailing_work);
	uint settle = READ_ONCE(frame_commit_settle_ms);
	ktime_t now = ktime_get();
	bool send = false;
	s64 quiet;
	u32 seq = 0;

	spin_lock(&fc->lock);
	if (!fc->pending) {
		/* a leading-edge event already covered the held-back commits */
		fc->work_queued = false;
	} else {
		quiet = ktime_ms_delta(now, fc->last_commit);
		if (quiet < settle) {
			/* still animating: the leading edge keeps sampling it */
			queue_delayed_work(system_power_efficient_wq, &fc->trailing_work,
					msecs_to_jiffies(settle - quiet));
		} else {
			fc->pending = false;
			fc->work_queued = false;
			fc->last_event = now;
			seq = ++fc->seq;
			send = true;
		}
	}
	spin_unlock(&fc->lock);

	if (send)
		mi_frame_commit_send(fc->disp_id, seq);
}

/* Panel this crtc drives, and whether this commit also feeds a writeback (CWB) output */
static int mi_sde_crtc_panel_disp_id(struct drm_crtc *crtc, bool *has_wb)
{
	struct sde_crtc_state *cstate = to_sde_crtc_state(crtc->state);
	struct drm_connector *conn;
	struct dsi_display *display;
	int i, disp_id = -1;

	*has_wb = false;
	for (i = 0; i < cstate->num_connectors; i++) {
		conn = cstate->connectors[i];
		if (!conn)
			continue;
		if (conn->connector_type == DRM_MODE_CONNECTOR_VIRTUAL) {
			*has_wb = true;
		} else if (conn->connector_type == DRM_MODE_CONNECTOR_DSI) {
			display = to_sde_connector(conn)->display;
			if (display && display->display_type)
				disp_id = mi_get_disp_id(display->display_type);
		}
	}

	return disp_id;
}

/* Called at the end of sde_crtc_commit_kickoff(), from the crtc commit thread */
void mi_sde_crtc_frame_commit_notify(struct drm_crtc *crtc)
{
	struct mi_frame_commit *fc;
	bool has_wb, send = false;
	ktime_t now;
	u32 seq = 0;
	int disp_id;

	if (!mi_disp_feature_has_any_frame_listener() || !crtc || !crtc->state)
		return;

	disp_id = mi_sde_crtc_panel_disp_id(crtc, &has_wb);
	if (has_wb || !is_support_disp_id(disp_id) ||
	    !mi_disp_feature_has_frame_listener(disp_id))
		return;

	fc = &mi_frame_commit[disp_id];
	now = ktime_get();

	spin_lock(&fc->lock);
	fc->last_commit = now;
	if (ktime_ms_delta(now, fc->last_event) >= READ_ONCE(frame_commit_interval_ms)) {
		fc->pending = false;
		fc->last_event = now;
		seq = ++fc->seq;
		send = true;
	} else {
		fc->pending = true;
		if (!fc->work_queued) {
			fc->work_queued = true;
			queue_delayed_work(system_power_efficient_wq, &fc->trailing_work,
					msecs_to_jiffies(READ_ONCE(frame_commit_settle_ms)));
		}
	}
	spin_unlock(&fc->lock);

	if (send)
		mi_frame_commit_send(disp_id, seq);
}

void mi_sde_crtc_frame_commit_deinit(void)
{
	int i;

	for (i = 0; i < MI_DISP_MAX; i++)
		cancel_delayed_work_sync(&mi_frame_commit[i].trailing_work);
}
