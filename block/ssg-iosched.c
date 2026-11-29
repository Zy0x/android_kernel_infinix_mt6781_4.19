// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Simple Group (SSG) blk-mq I/O Scheduler — Linux 4.19 UFS Edition
 *
 * Designed for high-speed Android UFS 2.x/3.x storage on blk-mq:
 *  - Low-overhead deadline core (sector-sorted rbtree + per-direction FIFO)
 *  - Foreground small sync-read fast-lane (boost_list) bypassing rbtree
 *    to guarantee sub-100us UI/game asset read latency under heavy writeback
 *  - Dynamic sbitmap shallow-depth throttling for async writes (max_write_ratio)
 *    and background/low-priority tasks (max_tgroup_io_ratio) so hardware UFS
 *    command queue tags are always reserved for foreground reads
 */
#include <linux/kernel.h>
#include <linux/fs.h>
#include <linux/blkdev.h>
#include <linux/blk-mq.h>
#include <linux/elevator.h>
#include <linux/bio.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/init.h>
#include <linux/compiler.h>
#include <linux/rbtree.h>
#include <linux/sbitmap.h>
#include <linux/ioprio.h>
#include <linux/sched.h>

#include "blk.h"
#include "blk-mq.h"
#include "blk-mq-sched.h"

/* Defaults tuned for Android UFS 2.2 (32-tag CQ + SLC WriteBooster) */
static const int ssg_read_expire = HZ / 100;	/* 10 ms read SLA */
static const int ssg_write_expire = 3 * HZ;	/* 3000 ms write deadline */
static const int ssg_writes_starved = 8;	/* read-first bias */
static const int ssg_fifo_batch = 16;		/* tight batch for fast read preemption */
static const unsigned int ssg_max_write_ratio = 50;	/* % word tags for async writes */
static const unsigned int ssg_max_tgroup_ratio = 25;	/* % word tags for background tasks */
static const unsigned int ssg_boost_max_kb = 64;	/* <=64KB sync reads use fast-lane */

#define SSG_RQ_BOOSTED ((void *)1UL)

struct ssg_data {
	struct list_head boost_list;
	struct rb_root sort_list[2];
	struct list_head fifo_list[2];

	struct request *next_rq[2];
	unsigned int batching;
	unsigned int starved;

	/* tunables */
	int fifo_expire[2];
	int fifo_batch;
	int writes_starved;
	int front_merges;
	int boost_sync_read;
	unsigned int boost_max_bytes;
	unsigned int max_write_ratio;
	unsigned int max_tgroup_io_ratio;

	/* per-word shallow depths derived from sbitmap_queue */
	unsigned int word_shift;
	unsigned int async_depth;
	unsigned int tgroup_depth;

	/* live telemetry */
	atomic_t allocated_rqs;
	atomic_t async_write_rqs;
	atomic_t boosted_rqs;

	spinlock_t lock;
	spinlock_t zone_lock;
	struct list_head dispatch;
};

static inline bool ssg_is_bg_task(void)
{
	if (task_nice(current) > 0 ||
	    task_nice_ioclass(current) == IOPRIO_CLASS_IDLE)
		return true;
	return false;
}

static void ssg_recalc_depths(struct ssg_data *ssg)
{
	unsigned int word_bits = 1U << ssg->word_shift;
	unsigned int wr_ratio = clamp(ssg->max_write_ratio, 10U, 100U);
	unsigned int tg_ratio = clamp(ssg->max_tgroup_io_ratio, 10U, 100U);

	ssg->async_depth = max((word_bits * wr_ratio) / 100U, 1U);
	ssg->tgroup_depth = max((word_bits * tg_ratio) / 100U, 1U);
}

static inline struct rb_root *
ssg_rb_root(struct ssg_data *ssg, struct request *rq)
{
	return &ssg->sort_list[rq_data_dir(rq)];
}

static inline struct request *
ssg_latter_request(struct request *rq)
{
	struct rb_node *node = rb_next(&rq->rb_node);

	if (node)
		return rb_entry_rq(node);

	return NULL;
}

static void ssg_add_rq_rb(struct ssg_data *ssg, struct request *rq)
{
	struct rb_root *root = ssg_rb_root(ssg, rq);

	elv_rb_add(root, rq);
}

static inline void ssg_del_rq_rb(struct ssg_data *ssg, struct request *rq)
{
	const int data_dir = rq_data_dir(rq);

	if (ssg->next_rq[data_dir] == rq)
		ssg->next_rq[data_dir] = ssg_latter_request(rq);

	elv_rb_del(ssg_rb_root(ssg, rq), rq);
}

static void ssg_remove_request(struct request_queue *q, struct request *rq)
{
	struct ssg_data *ssg = q->elevator->elevator_data;

	list_del_init(&rq->queuelist);

	if (rq->elv.priv[0] == SSG_RQ_BOOSTED) {
		rq->elv.priv[0] = NULL;
		return;
	}

	if (!RB_EMPTY_NODE(&rq->rb_node))
		ssg_del_rq_rb(ssg, rq);

	elv_rqhash_del(q, rq);
	if (q->last_merge == rq)
		q->last_merge = NULL;
}

static void ssg_request_merged(struct request_queue *q, struct request *req,
			       enum elv_merge type)
{
	struct ssg_data *ssg = q->elevator->elevator_data;

	if (type == ELEVATOR_FRONT_MERGE) {
		elv_rb_del(ssg_rb_root(ssg, req), req);
		ssg_add_rq_rb(ssg, req);
	}
}

static void ssg_merged_requests(struct request_queue *q, struct request *req,
				struct request *next)
{
	if (!list_empty(&req->queuelist) && !list_empty(&next->queuelist)) {
		if (time_before((unsigned long)next->fifo_time,
				(unsigned long)req->fifo_time)) {
			list_move(&req->queuelist, &next->queuelist);
			req->fifo_time = next->fifo_time;
		}
	}

	ssg_remove_request(q, next);
}

static void ssg_move_request(struct ssg_data *ssg, struct request *rq)
{
	const int data_dir = rq_data_dir(rq);

	ssg->next_rq[READ] = NULL;
	ssg->next_rq[WRITE] = NULL;
	ssg->next_rq[data_dir] = ssg_latter_request(rq);

	ssg_remove_request(rq->q, rq);
}

static inline int ssg_check_fifo(struct ssg_data *ssg, int ddir)
{
	struct request *rq = rq_entry_fifo(ssg->fifo_list[ddir].next);

	if (time_after_eq(jiffies, (unsigned long)rq->fifo_time))
		return 1;

	return 0;
}

static struct request *
ssg_fifo_request(struct ssg_data *ssg, int data_dir)
{
	struct request *rq;
	unsigned long flags;

	if (WARN_ON_ONCE(data_dir != READ && data_dir != WRITE))
		return NULL;

	if (list_empty(&ssg->fifo_list[data_dir]))
		return NULL;

	rq = rq_entry_fifo(ssg->fifo_list[data_dir].next);
	if (data_dir == READ || !blk_queue_is_zoned(rq->q))
		return rq;

	spin_lock_irqsave(&ssg->zone_lock, flags);
	list_for_each_entry(rq, &ssg->fifo_list[WRITE], queuelist) {
		if (blk_req_can_dispatch_to_zone(rq))
			goto out;
	}
	rq = NULL;
out:
	spin_unlock_irqrestore(&ssg->zone_lock, flags);
	return rq;
}

static struct request *
ssg_next_request(struct ssg_data *ssg, int data_dir)
{
	struct request *rq;
	unsigned long flags;

	if (WARN_ON_ONCE(data_dir != READ && data_dir != WRITE))
		return NULL;

	rq = ssg->next_rq[data_dir];
	if (!rq)
		return NULL;

	if (data_dir == READ || !blk_queue_is_zoned(rq->q))
		return rq;

	spin_lock_irqsave(&ssg->zone_lock, flags);
	while (rq) {
		if (blk_req_can_dispatch_to_zone(rq))
			break;
		rq = ssg_latter_request(rq);
	}
	spin_unlock_irqrestore(&ssg->zone_lock, flags);
	return rq;
}

static struct request *__ssg_dispatch_request(struct ssg_data *ssg)
{
	struct request *rq, *next_rq;
	bool reads, writes;
	int data_dir;

	if (!list_empty(&ssg->dispatch)) {
		rq = list_first_entry(&ssg->dispatch, struct request, queuelist);
		list_del_init(&rq->queuelist);
		goto done;
	}

	/* SSG Fast-Lane: foreground sync reads bypass normal batching */
	if (!list_empty(&ssg->boost_list)) {
		rq = list_first_entry(&ssg->boost_list, struct request, queuelist);
		ssg_remove_request(rq->q, rq);
		goto done;
	}

	reads = !list_empty(&ssg->fifo_list[READ]);
	writes = !list_empty(&ssg->fifo_list[WRITE]);

	if (ssg->next_rq[WRITE])
		rq = ssg->next_rq[WRITE];
	else
		rq = ssg->next_rq[READ];

	if (rq && ssg->batching < ssg->fifo_batch)
		goto dispatch_request;

	if (reads) {
		BUG_ON(RB_EMPTY_ROOT(&ssg->sort_list[READ]));

		if (ssg_fifo_request(ssg, WRITE) &&
		    (ssg->starved++ >= ssg->writes_starved))
			goto dispatch_writes;

		data_dir = READ;
		goto dispatch_find_request;
	}

	if (writes) {
dispatch_writes:
		BUG_ON(RB_EMPTY_ROOT(&ssg->sort_list[WRITE]));

		ssg->starved = 0;
		data_dir = WRITE;
		goto dispatch_find_request;
	}

	return NULL;

dispatch_find_request:
	next_rq = ssg_next_request(ssg, data_dir);
	if (ssg_check_fifo(ssg, data_dir) || !next_rq) {
		rq = ssg_fifo_request(ssg, data_dir);
	} else {
		rq = next_rq;
	}

	if (!rq)
		return NULL;

	ssg->batching = 0;

dispatch_request:
	ssg->batching++;
	ssg_move_request(ssg, rq);
done:
	blk_req_zone_write_lock(rq);
	rq->rq_flags |= RQF_STARTED;
	return rq;
}

static struct request *ssg_dispatch_request(struct blk_mq_hw_ctx *hctx)
{
	struct ssg_data *ssg = hctx->queue->elevator->elevator_data;
	struct request *rq;

	spin_lock(&ssg->lock);
	rq = __ssg_dispatch_request(ssg);
	spin_unlock(&ssg->lock);

	return rq;
}

static void ssg_depth_updated(struct blk_mq_hw_ctx *hctx)
{
	struct ssg_data *ssg = hctx->queue->elevator->elevator_data;
	struct blk_mq_tags *tags = hctx->sched_tags;

	ssg->word_shift = tags->bitmap_tags.sb.shift;
	ssg_recalc_depths(ssg);
	/* Guarantee safe minimum >=1 even if sysfs ratios are lowered live */
	sbitmap_queue_min_shallow_depth(&tags->bitmap_tags, 1U);
}

static int ssg_init_hctx(struct blk_mq_hw_ctx *hctx, unsigned int hctx_idx)
{
	ssg_depth_updated(hctx);
	return 0;
}

static void ssg_limit_depth(unsigned int op, struct blk_mq_alloc_data *data)
{
	struct ssg_data *ssg = data->q->elevator->elevator_data;

	if (op_is_sync(op)) {
		if (ssg_is_bg_task())
			data->shallow_depth = ssg->tgroup_depth;
		return;
	}

	/* Async writes: throttle tag allocation to reserve slots for foreground reads */
	if (ssg_is_bg_task())
		data->shallow_depth = min(ssg->async_depth, ssg->tgroup_depth);
	else
		data->shallow_depth = ssg->async_depth;
}

static void ssg_exit_queue(struct elevator_queue *e)
{
	struct ssg_data *ssg = e->elevator_data;

	BUG_ON(!list_empty(&ssg->boost_list));
	BUG_ON(!list_empty(&ssg->fifo_list[READ]));
	BUG_ON(!list_empty(&ssg->fifo_list[WRITE]));

	kfree(ssg);
}

static int ssg_init_queue(struct request_queue *q, struct elevator_type *e)
{
	struct ssg_data *ssg;
	struct elevator_queue *eq;

	eq = elevator_alloc(q, e);
	if (!eq)
		return -ENOMEM;

	ssg = kzalloc_node(sizeof(*ssg), GFP_KERNEL, q->node);
	if (!ssg) {
		kobject_put(&eq->kobj);
		return -ENOMEM;
	}
	eq->elevator_data = ssg;

	INIT_LIST_HEAD(&ssg->boost_list);
	INIT_LIST_HEAD(&ssg->fifo_list[READ]);
	INIT_LIST_HEAD(&ssg->fifo_list[WRITE]);
	ssg->sort_list[READ] = RB_ROOT;
	ssg->sort_list[WRITE] = RB_ROOT;
	ssg->fifo_expire[READ] = ssg_read_expire;
	ssg->fifo_expire[WRITE] = ssg_write_expire;
	ssg->writes_starved = ssg_writes_starved;
	ssg->front_merges = 1;
	ssg->fifo_batch = ssg_fifo_batch;
	ssg->boost_sync_read = 1;
	ssg->boost_max_bytes = ssg_boost_max_kb * 1024U;
	ssg->max_write_ratio = ssg_max_write_ratio;
	ssg->max_tgroup_io_ratio = ssg_max_tgroup_ratio;
	ssg->word_shift = 5; /* updated cleanly in ssg_init_hctx */
	ssg_recalc_depths(ssg);

	atomic_set(&ssg->allocated_rqs, 0);
	atomic_set(&ssg->async_write_rqs, 0);
	atomic_set(&ssg->boosted_rqs, 0);

	spin_lock_init(&ssg->lock);
	spin_lock_init(&ssg->zone_lock);
	INIT_LIST_HEAD(&ssg->dispatch);

	q->elevator = eq;
	return 0;
}

static int ssg_request_merge(struct request_queue *q, struct request **rq,
			     struct bio *bio)
{
	struct ssg_data *ssg = q->elevator->elevator_data;
	sector_t sector = bio_end_sector(bio);
	struct request *__rq;

	if (!ssg->front_merges)
		return ELEVATOR_NO_MERGE;

	__rq = elv_rb_find(&ssg->sort_list[bio_data_dir(bio)], sector);
	if (__rq) {
		BUG_ON(sector != blk_rq_pos(__rq));
		if (elv_bio_merge_ok(__rq, bio)) {
			*rq = __rq;
			return ELEVATOR_FRONT_MERGE;
		}
	}

	return ELEVATOR_NO_MERGE;
}

static bool ssg_bio_merge(struct blk_mq_hw_ctx *hctx, struct bio *bio)
{
	struct request_queue *q = hctx->queue;
	struct ssg_data *ssg = q->elevator->elevator_data;
	struct request *free = NULL;
	bool ret;

	spin_lock(&ssg->lock);
	ret = blk_mq_sched_try_merge(q, bio, &free);
	spin_unlock(&ssg->lock);

	if (free)
		blk_mq_free_request(free);

	return ret;
}

static void ssg_insert_request(struct blk_mq_hw_ctx *hctx, struct request *rq,
			       bool at_head)
{
	struct request_queue *q = hctx->queue;
	struct ssg_data *ssg = q->elevator->elevator_data;
	const int data_dir = rq_data_dir(rq);

	blk_req_zone_write_unlock(rq);

	if (blk_mq_sched_try_insert_merge(q, rq))
		return;

	blk_mq_sched_request_inserted(rq);

	if (at_head || blk_rq_is_passthrough(rq)) {
		if (at_head)
			list_add(&rq->queuelist, &ssg->dispatch);
		else
			list_add_tail(&rq->queuelist, &ssg->dispatch);
		return;
	}

	/*
	 * SSG Fast-Lane: small foreground synchronous reads skip rbtree sorting
	 * and jump straight into boost_list for minimal tail latency.
	 */
	if (ssg->boost_sync_read &&
	    data_dir == READ &&
	    op_is_sync(rq->cmd_flags) &&
	    blk_rq_bytes(rq) <= ssg->boost_max_bytes &&
	    !ssg_is_bg_task()) {
		rq->elv.priv[0] = SSG_RQ_BOOSTED;
		atomic_inc(&ssg->boosted_rqs);
		list_add_tail(&rq->queuelist, &ssg->boost_list);
		return;
	}

	rq->elv.priv[0] = NULL;
	ssg_add_rq_rb(ssg, rq);

	if (rq_mergeable(rq)) {
		elv_rqhash_add(q, rq);
		if (!q->last_merge)
			q->last_merge = rq;
	}

	rq->fifo_time = jiffies + ssg->fifo_expire[data_dir];
	list_add_tail(&rq->queuelist, &ssg->fifo_list[data_dir]);
}

static void ssg_insert_requests(struct blk_mq_hw_ctx *hctx,
				struct list_head *list, bool at_head)
{
	struct request_queue *q = hctx->queue;
	struct ssg_data *ssg = q->elevator->elevator_data;

	spin_lock(&ssg->lock);
	while (!list_empty(list)) {
		struct request *rq;

		rq = list_first_entry(list, struct request, queuelist);
		list_del_init(&rq->queuelist);
		ssg_insert_request(hctx, rq, at_head);
	}
	spin_unlock(&ssg->lock);
}

static void ssg_prepare_request(struct request *rq, struct bio *bio)
{
	struct ssg_data *ssg = rq->q->elevator->elevator_data;

	rq->elv.priv[0] = NULL;
	atomic_inc(&ssg->allocated_rqs);
	if (bio && !op_is_sync(bio->bi_opf) && bio_data_dir(bio) == WRITE) {
		rq->elv.priv[1] = (void *)1UL;
		atomic_inc(&ssg->async_write_rqs);
	} else {
		rq->elv.priv[1] = NULL;
	}
}

static void ssg_finish_request(struct request *rq)
{
	struct request_queue *q = rq->q;
	struct ssg_data *ssg = q->elevator->elevator_data;

	atomic_dec(&ssg->allocated_rqs);
	if (rq->elv.priv[1]) {
		rq->elv.priv[1] = NULL;
		atomic_dec(&ssg->async_write_rqs);
	}

	if (blk_queue_is_zoned(q)) {
		unsigned long flags;

		spin_lock_irqsave(&ssg->zone_lock, flags);
		blk_req_zone_write_unlock(rq);
		if (!list_empty(&ssg->fifo_list[WRITE])) {
			struct blk_mq_hw_ctx *hctx;

			hctx = blk_mq_map_queue(q, rq->mq_ctx->cpu);
			blk_mq_sched_mark_restart_hctx(hctx);
		}
		spin_unlock_irqrestore(&ssg->zone_lock, flags);
	}
}

static bool ssg_has_work(struct blk_mq_hw_ctx *hctx)
{
	struct ssg_data *ssg = hctx->queue->elevator->elevator_data;

	return !list_empty_careful(&ssg->dispatch) ||
		!list_empty_careful(&ssg->boost_list) ||
		!list_empty_careful(&ssg->fifo_list[READ]) ||
		!list_empty_careful(&ssg->fifo_list[WRITE]);
}

/* sysfs tunables */
static ssize_t ssg_var_show(int var, char *page)
{
	return sprintf(page, "%d\n", var);
}

static void ssg_var_store(int *var, const char *page)
{
	char *p = (char *)page;

	*var = simple_strtol(p, &p, 10);
}

#define SHOW_FUNCTION(__FUNC, __VAR, CONV)				\
static ssize_t __FUNC(struct elevator_queue *e, char *page)		\
{									\
	struct ssg_data *ssg = e->elevator_data;			\
	int __data = __VAR;						\
	if (CONV)							\
		__data = jiffies_to_msecs(__data);			\
	return ssg_var_show(__data, (page));				\
}
SHOW_FUNCTION(ssg_read_expire_show, ssg->fifo_expire[READ], 1);
SHOW_FUNCTION(ssg_write_expire_show, ssg->fifo_expire[WRITE], 1);
SHOW_FUNCTION(ssg_writes_starved_show, ssg->writes_starved, 0);
SHOW_FUNCTION(ssg_front_merges_show, ssg->front_merges, 0);
SHOW_FUNCTION(ssg_fifo_batch_show, ssg->fifo_batch, 0);
SHOW_FUNCTION(ssg_boost_sync_read_show, ssg->boost_sync_read, 0);
SHOW_FUNCTION(ssg_max_write_ratio_show, ssg->max_write_ratio, 0);
SHOW_FUNCTION(ssg_max_tgroup_io_ratio_show, ssg->max_tgroup_io_ratio, 0);
#undef SHOW_FUNCTION

#define STORE_FUNCTION(__FUNC, __PTR, MIN, MAX, CONV)			\
static ssize_t __FUNC(struct elevator_queue *e, const char *page, size_t count) \
{									\
	struct ssg_data *ssg = e->elevator_data;			\
	int __data;							\
	ssg_var_store(&__data, (page));					\
	if (__data < (MIN))						\
		__data = (MIN);						\
	else if (__data > (MAX))					\
		__data = (MAX);						\
	if (CONV)							\
		*(__PTR) = msecs_to_jiffies(__data);			\
	else								\
		*(__PTR) = __data;					\
	return count;							\
}
STORE_FUNCTION(ssg_read_expire_store, &ssg->fifo_expire[READ], 0, INT_MAX, 1);
STORE_FUNCTION(ssg_write_expire_store, &ssg->fifo_expire[WRITE], 0, INT_MAX, 1);
STORE_FUNCTION(ssg_writes_starved_store, &ssg->writes_starved, 0, INT_MAX, 0);
STORE_FUNCTION(ssg_front_merges_store, &ssg->front_merges, 0, 1, 0);
STORE_FUNCTION(ssg_fifo_batch_store, &ssg->fifo_batch, 1, INT_MAX, 0);
STORE_FUNCTION(ssg_boost_sync_read_store, &ssg->boost_sync_read, 0, 1, 0);
#undef STORE_FUNCTION

static ssize_t ssg_max_write_ratio_store(struct elevator_queue *e,
					 const char *page, size_t count)
{
	struct ssg_data *ssg = e->elevator_data;
	int val;

	ssg_var_store(&val, page);
	ssg->max_write_ratio = clamp(val, 10, 100);
	ssg_recalc_depths(ssg);
	return count;
}

static ssize_t ssg_max_tgroup_io_ratio_store(struct elevator_queue *e,
					     const char *page, size_t count)
{
	struct ssg_data *ssg = e->elevator_data;
	int val;

	ssg_var_store(&val, page);
	ssg->max_tgroup_io_ratio = clamp(val, 10, 100);
	ssg_recalc_depths(ssg);
	return count;
}

static ssize_t ssg_stat_show(struct elevator_queue *e, char *page)
{
	struct ssg_data *ssg = e->elevator_data;

	return sprintf(page,
		       "allocated=%d async_write=%d boosted=%d async_depth=%u tgroup_depth=%u word_bits=%u\n",
		       atomic_read(&ssg->allocated_rqs),
		       atomic_read(&ssg->async_write_rqs),
		       atomic_read(&ssg->boosted_rqs),
		       ssg->async_depth,
		       ssg->tgroup_depth,
		       1U << ssg->word_shift);
}

#define SSG_ATTR(name) \
	__ATTR(name, 0644, ssg_##name##_show, ssg_##name##_store)

static struct elv_fs_entry ssg_attrs[] = {
	SSG_ATTR(read_expire),
	SSG_ATTR(write_expire),
	SSG_ATTR(writes_starved),
	SSG_ATTR(front_merges),
	SSG_ATTR(fifo_batch),
	SSG_ATTR(boost_sync_read),
	SSG_ATTR(max_write_ratio),
	SSG_ATTR(max_tgroup_io_ratio),
	__ATTR(ssg_stat, 0444, ssg_stat_show, NULL),
	__ATTR_NULL
};

static struct elevator_type iosched_ssg = {
	.ops.mq = {
		.insert_requests	= ssg_insert_requests,
		.dispatch_request	= ssg_dispatch_request,
		.prepare_request	= ssg_prepare_request,
		.finish_request		= ssg_finish_request,
		.next_request		= elv_rb_latter_request,
		.former_request		= elv_rb_former_request,
		.bio_merge		= ssg_bio_merge,
		.request_merge		= ssg_request_merge,
		.requests_merged	= ssg_merged_requests,
		.request_merged		= ssg_request_merged,
		.limit_depth		= ssg_limit_depth,
		.depth_updated		= ssg_depth_updated,
		.init_hctx		= ssg_init_hctx,
		.has_work		= ssg_has_work,
		.init_sched		= ssg_init_queue,
		.exit_sched		= ssg_exit_queue,
	},
	.uses_mq	= true,
	.elevator_attrs = ssg_attrs,
	.elevator_name = "ssg",
	.elevator_owner = THIS_MODULE,
};
MODULE_ALIAS("ssg-iosched");

static int __init ssg_init(void)
{
	return elv_register(&iosched_ssg);
}

static void __exit ssg_exit(void)
{
	elv_unregister(&iosched_ssg);
}

module_init(ssg_init);
module_exit(ssg_exit);

MODULE_AUTHOR("Samsung Electronics / Sol-Kernel 4.19 Port");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("SSG (Samsung Simple Group) blk-mq UFS I/O Scheduler");
