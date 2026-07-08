// SPDX-License-Identifier: GPL-2.0
/*
 * rose_core.c — ROSE v2 kernel module: kernel-owned Topic Runtime.
  *
   * Each topic is materialized as a single kernel-owned virtual memory region
    * (VMA) that every participating process maps at the SAME virtual address.
	 * Message data lives in that region, so pointers inside it are valid across
	  * processes (the zero-copy invariant). The kernel owns the arena, the ring of
	   * slot descriptors, per-slot lifetime (ref_count), and synchronization.
	    *
		 * Phase 1 scope (see design doc section 7):
		  *   - topic create / subscribe, VMA reservation + mmap
		   *   - arena split into per-slot segments (in-segment bump)
		    *   - publish  : ALLOC_SLOT -> (userspace flatten) -> COMMIT_SLOT
			 *   - take     : TAKE -> (userspace restore) -> RETURN_SLOT
			  *   - ref_count lifetime, ring recycle
			   *   - fd-based ownership: fops->release drops a dead process's references
			    *
				 * Not in phase 1: LD_PRELOAD hooking, MMU-paging arena, reliable/durable QoS,
				  * services. The arena is reached only through arena_alloc()/arena_reset() so a
				   * phase-2 paging allocator can replace it without touching runtime logic.
				    */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/fs.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/uaccess.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/eventfd.h>
#include <linux/file.h>
#include <linux/mm.h>
#include <linux/vmalloc.h>
#include <linux/list.h>
#include <linux/sched.h>

#include "rose_ioctl.h"

MODULE_LICENSE("GPL");
MODULE_AUTHOR("ROSE");
MODULE_DESCRIPTION("ROSE v2: kernel-owned Topic Runtime for ROS 2");
MODULE_VERSION("2.0");

#define DEVICE_NAME   "rose"
#define MAX_NODES     256
#define MAX_TOPICS    ROSE_MAX_GRAPH_TOPICS   /* 1024 */

/*
 * ── Slot descriptor (design 4.4) ──
  *
   * One ring slot. Holds a single committed message plus its lifetime state.
    * The descriptor block is copied into the topic VMA (so userspace can read
	 * seq/offset without an ioctl on the hot path in phase 2); the kernel remains
	  * the sole writer. For phase 1 we keep the authoritative copy in kernel memory
	   * and mirror the minimum into the VMA as needed.
	    *
		 * msg_off/msg_size are VMA-relative; combined with the topic base vaddr they
		  * give the absolute address a subscriber uses directly.
		   *
		    * owner: the struct file * of the publisher that reserved this slot. Used by
			 * fops->release to reclaim slots when a process dies mid-publish.
			  */
			  struct rose_slot {
					u32   state;         /* enum rose_slot_state */
						u32   seq;           /* sequence number assigned at ALLOC */
							u64   seg_off;       /* this slot's arena segment start (VMA-relative) */
								u64   msg_off;       /* committed message start (VMA-relative) */
									u64   msg_size;      /* committed message size */
										atomic_t ref_count;  /* subscribers that took but haven't returned */
											u32   unrecv_subs;   /* subscribers that haven't yet taken (durability) */
												struct file *owner;  /* publisher fd that holds this slot while BORROWED */
			  };

			  /*
			   * ── Subscriber state ──
			    *
				 * Per-subscription cursor into the ring plus its wakeup eventfd. tail is the
				  * next sequence this subscriber will read; it advances on TAKE.
				   */
				   struct rose_sub {
						bool   valid;
							int    node_id;
								u32    tail;                 /* next seq to read */
									struct eventfd_ctx *efd;     /* wakeup */
										struct file *owner;          /* subscriber fd (fd-based cleanup) */
				   };

				   /*
				    * ── Topic Runtime (design 4.1) ──
					 *
					  * The kernel object behind a (topic name, message type) pair. Owns the VMA,
					   * the slot ring, the arena, and all lifetime/sync state.
					    *
						 * Memory reservation model (design 4.2): shm_base is a vmalloc'd region that
						  * userspace maps at base vaddr ROSE_TOPIC_BASE_ADDR(id). Phase 1 backs the
						   * whole VMA eagerly; ROSE_ARENA_EXPAND is a no-op fast path until the paging
						    * allocator arrives in phase 2.
							 *
							  * Layout inside shm_base:
							   *   [0            .. desc_off)   metadata (reserved; kernel-written)
							    *   [desc_off     .. arena_off)  slot descriptor mirror[ring_depth]
								 *   [arena_off    .. shm_size)   arena, split into ring_depth equal segments
								  */
								  struct rose_topic {
										bool   valid;
											int    id;
												char   name[ROSE_TOPIC_NAME_MAX];
													char   type_name[ROSE_MAX_TYPE_NAME];

														/* layout, fixed on first (publisher) create */
															struct rose_qos qos;
																u32    ring_depth;      /* slot count (= clamped qos.depth) */
																	u64    fixed_size;      /* message struct size */
																		u64    seg_size;        /* per-slot arena segment size */
																			u64    desc_off;        /* VMA offset of descriptor mirror */
																				u64    arena_off;       /* VMA offset of arena start */
																					u64    shm_size;        /* total VMA size */
																						void  *shm_base;        /* kernel virtual address (vmalloc_user) */
																							bool   layout_ready;    /* publisher has fixed the layout */

																								/* ring (dynamically sized to ring_depth) */
																									struct rose_slot *slots;
																										u32    head;            /* next slot to allocate (publisher side) */
																											u32    committed;       /* slots [.. committed) are READY for readers */

																												/* subscribers */
																													struct rose_sub subs[ROSE_MAX_SUBS];
																														int    pub_count;
																															int    sub_count;

																																struct mutex lock;      /* guards ring, subs, arena cursors */
								  };

								  /*
								   * ── Node ──
								    * A ROS 2 node registration. Kept for graph queries; the authoritative
									 * lifetime handle is the fd (see fops->release).
									  */
									  struct rose_node {
											bool   valid;
												int    id;
													char   name[ROSE_NODE_NAME_MAX];
														pid_t  pid;
															struct file *owner;
									  };

									  /* ── Global runtime state ── */
									  static struct rose_node  g_nodes[MAX_NODES];
									  static struct rose_topic g_topics[MAX_TOPICS];
									  static DEFINE_MUTEX(g_nodes_lock);
									  static DEFINE_MUTEX(g_topics_lock);

									  /* ── Character device ── */
									  static dev_t          g_devno;
									  static struct cdev    g_cdev;
									  static struct class  *g_class;
									  static struct device *g_device;

									  /* ─────────────────────────────────────────────────────────────
									   * Helpers: layout computation
									    * ───────────────────────────────────────────────────────────── */

										/*
										 * rose_compute_layout - fix a topic's VMA layout from (fixed_size, seg_size,
										  * ring_depth). Called once, when the publisher creates the topic.
										   *
										    * VMA layout:
											 *   [0            .. desc_off)   metadata (one page, reserved)
											  *   [desc_off     .. arena_off)  slot descriptor mirror[ring_depth]
											   *                                (reserved in phase 1; kernel is source of truth)
											    *   [arena_off    .. shm_size)   arena, ring_depth equal segments of seg_size
												 *
												  * Each slot's segment must hold the fixed struct plus its variable part, so the
												   * effective per-slot segment is max(seg_size, fixed_size) rounded up. shm_size
												    * is page-aligned and must not exceed the per-topic VA reservation.
													 */
													 static int rose_compute_layout(struct rose_topic *t)
													 {
															u64 desc_bytes, seg, arena_bytes, total;

																if (t->ring_depth == 0 || t->ring_depth > ROSE_MAX_RING_DEPTH) {
																			pr_err("ROSE: compute_layout bad ring_depth=%u (max=%d)\n",
																					       t->ring_depth, ROSE_MAX_RING_DEPTH);
																					return -EINVAL;
																						}

																							/*
																								 * per-slot segment: hold fixed struct + variable upper bound.
																									 * Align to 8 bytes only (not PAGE_SIZE): page-aligning every slot would
																										 * blow up small-message topics (e.g. 64B x depth 1000 -> 4MB) and wreck
																											 * cache locality. Only the arena base / total size need page alignment,
																												 * which is applied below. (review item 1)
																													 */
																														seg = t->seg_size;
																															if (seg < t->fixed_size)
																																		seg = t->fixed_size;
																																			if (seg == 0)
																																						seg = 8;
																																							seg = ALIGN(seg, 8);
																																								t->seg_size = seg;

																																									/* metadata: one page */
																																										t->desc_off = PAGE_SIZE;

																																											/* descriptor mirror: reserved (not written in phase 1) */
																																												desc_bytes = PAGE_ALIGN(t->ring_depth * sizeof(struct rose_slot));
																																													t->arena_off = t->desc_off + desc_bytes;

																																														/* arena */
																																															arena_bytes = seg * t->ring_depth;
																																																total = t->arena_off + arena_bytes;
																																																	total = PAGE_ALIGN(total);

																																																		if (total > ROSE_TOPIC_STRIDE) {
																																																					pr_err("ROSE: topic %d layout %llu exceeds VA reservation %llu\n",
																																																							       t->id, total, (u64)ROSE_TOPIC_STRIDE);
																																																							return -ENOMEM;
																																																								}

																																																									t->shm_size = total;
																																																										return 0;
													 }

													 /*
													  * rose_alloc_topic_shm - back the topic VMA with memory.
													   *
													    * Phase 1 backs the whole region eagerly via vmalloc_user (which is mappable to
														 * userspace via remap_vmalloc_range). Phase 2 will replace this with lazy paging
														  * behind ROSE_ARENA_EXPAND. Slots are allocated here too, sized to ring_depth.
														   */
														   static int rose_alloc_topic_shm(struct rose_topic *t)
														   {
																t->slots = kcalloc(t->ring_depth, sizeof(*t->slots), GFP_KERNEL);
																	if (!t->slots)
																				return -ENOMEM;

																					t->shm_base = vmalloc_user(t->shm_size);
																						if (!t->shm_base) {
																									kfree(t->slots);
																											t->slots = NULL;
																													pr_err("ROSE: vmalloc_user(%llu) failed for topic %d\n",
																															       t->shm_size, t->id);
																															return -ENOMEM;
																																}

																																	pr_info("ROSE: topic %d shm ready [depth=%u seg=%llu shm=%llu arena_off=%llu]\n",
																																			t->id, t->ring_depth, t->seg_size, t->shm_size, t->arena_off);
																																		return 0;
														   }

														   static void rose_free_topic_shm(struct rose_topic *t)
														   {
																if (t->shm_base) {
																			vfree(t->shm_base);
																					t->shm_base = NULL;
																						}
																							kfree(t->slots);
																								t->slots = NULL;
														   }

														   /* arena segment start (VMA-relative) for a given slot */
														   static inline u64 rose_seg_off(struct rose_topic *t, u32 slot_idx)
														   {
																return t->arena_off + (u64)slot_idx * t->seg_size;
														   }

														   /* ─────────────────────────────────────────────────────────────
														    * Node management
															 * ───────────────────────────────────────────────────────────── */
															 static int rose_create_node(struct file *f, struct rose_node_info __user *uinfo)
															 {
																	struct rose_node_info info;
																		int i, id = -1;

																			if (copy_from_user(&info, uinfo, sizeof(info)))
																						return -EFAULT;

																							mutex_lock(&g_nodes_lock);
																								for (i = 0; i < MAX_NODES; i++) {
																											if (!g_nodes[i].valid) {
																															id = i;
																																		break;
																																				}
																																					}
																																						if (id < 0) {
																																									mutex_unlock(&g_nodes_lock);
																																											return -ENOMEM;
																																												}

																																													g_nodes[id].valid = true;
																																														g_nodes[id].id    = id;
																																															g_nodes[id].pid   = current->pid;
																																																g_nodes[id].owner = f;
																																																	info.name[ROSE_NODE_NAME_MAX - 1] = '\0';
																																																		strscpy(g_nodes[id].name, info.name, ROSE_NODE_NAME_MAX);
																																																			mutex_unlock(&g_nodes_lock);

																																																				info.node_id = id;
																																																					if (copy_to_user(uinfo, &info, sizeof(info)))
																																																								return -EFAULT;

																																																									pr_info("ROSE: node created [id=%d name=%s pid=%d]\n",
																																																											id, g_nodes[id].name, current->pid);
																																																										return 0;
															 }

															 static int rose_destroy_node(int node_id)
															 {
																	if (node_id < 0 || node_id >= MAX_NODES)
																				return -EINVAL;
																					mutex_lock(&g_nodes_lock);
																						g_nodes[node_id].valid = false;
																							g_nodes[node_id].owner = NULL;
																								mutex_unlock(&g_nodes_lock);
																									return 0;
															 }

															 /* ─────────────────────────────────────────────────────────────
															  * Topic lookup / create
															   *
															    * find-or-create by exact name. The publisher path fixes the layout; a
																 * subscriber that arrives first creates the topic but leaves layout_ready=false
																  * until a publisher supplies the authoritative (fixed_size, seg_size).
																   * ───────────────────────────────────────────────────────────── */
																   static struct rose_topic *rose_find_topic_locked(const char *name)
																   {
																		int i;

																			for (i = 0; i < MAX_TOPICS; i++) {
																						if (g_topics[i].valid &&
																									    strncmp(g_topics[i].name, name, ROSE_TOPIC_NAME_MAX) == 0)
																										return &g_topics[i];
																											}
																												return NULL;
																   }

																   static struct rose_topic *rose_alloc_topic_locked(const char *name,
																						  const char *type_name)
																   {
																		int i;
																			struct rose_topic *t;

																				for (i = 0; i < MAX_TOPICS; i++) {
																							if (!g_topics[i].valid) {
																											t = &g_topics[i];
																														memset(t, 0, sizeof(*t));
																																	t->valid = true;
																																				t->id = i;
																																							mutex_init(&t->lock);
																																										strscpy(t->name, name, ROSE_TOPIC_NAME_MAX);
																																													strscpy(t->type_name, type_name, ROSE_MAX_TYPE_NAME);
																																																return t;
																																																		}
																																																			}
																																																				return NULL;
																   }

																   /*
																    * rose_finalize_layout_locked - apply publisher-supplied layout to a topic that
																	 * does not yet have one, allocate its shm. Idempotent: if already ready, keep
																	  * the existing (authoritative) layout.
																	   */
																	   static int rose_finalize_layout_locked(struct rose_topic *t,
																					       struct rose_topic_info *info)
																	   {
																			int ret;

																				if (t->layout_ready)
																							return 0;

																								t->fixed_size = info->fixed_size;
																									t->seg_size   = info->seg_size;
																										t->qos        = info->qos;

																											t->ring_depth = info->qos.depth;
																												if (t->ring_depth == 0)
																															t->ring_depth = 1;
																																if (t->ring_depth > ROSE_MAX_RING_DEPTH)
																																			t->ring_depth = ROSE_MAX_RING_DEPTH;

																																				ret = rose_compute_layout(t);
																																					if (ret)
																																								return ret;

																																									ret = rose_alloc_topic_shm(t);
																																										if (ret)
																																													return ret;

																																														t->layout_ready = true;
																																															return 0;
																	   }

																	   /* CREATE_TOPIC: publisher side */
																	   static int rose_create_topic(struct file *f, struct rose_topic_info __user *uinfo)
																	   {
																			struct rose_topic_info info;
																				struct rose_topic *t;
																					int ret = 0;

																						pr_info("ROSE: create_topic ENTER (uinfo=%px)\n", uinfo);
																							if (copy_from_user(&info, uinfo, sizeof(info))) {
																										pr_err("ROSE: create_topic copy_from_user FAILED (size=%zu)\n",
																												       sizeof(info));
																												return -EFAULT;
																													}
																														info.topic_name[ROSE_TOPIC_NAME_MAX - 1] = '\0';
																															info.type_name[ROSE_MAX_TYPE_NAME - 1] = '\0';
																																pr_info("ROSE: create_topic name='%s' after copy\n", info.topic_name);

																																	mutex_lock(&g_topics_lock);
																																		t = rose_find_topic_locked(info.topic_name);
																																			if (!t) {
																																						t = rose_alloc_topic_locked(info.topic_name, info.type_name);
																																								if (!t) {
																																												mutex_unlock(&g_topics_lock);
																																															return -ENOMEM;
																																																	}
																																																		}

																																																			mutex_lock(&t->lock);
																																																				ret = rose_finalize_layout_locked(t, &info);
																																																					if (ret) {
																																																								pr_err("ROSE: create_topic '%s' finalize failed ret=%d [fixed=%llu seg=%llu depth=%u]\n",
																																																										       info.topic_name, ret, info.fixed_size, info.seg_size,
																																																													       info.qos.depth);
																																																										mutex_unlock(&t->lock);
																																																												mutex_unlock(&g_topics_lock);
																																																														return ret;
																																																															}
																																																																t->pub_count++;
																																																																	mutex_unlock(&t->lock);
																																																																		mutex_unlock(&g_topics_lock);

																																																																			info.topic_id   = t->id;
																																																																				info.ring_depth = t->ring_depth;
																																																																					info.shm_size   = t->shm_size;
																																																																						info.base_vaddr = ROSE_TOPIC_BASE_ADDR(t->id);
																																																																							info.desc_off   = t->desc_off;
																																																																								info.arena_off  = t->arena_off;
																																																																									info.seg_size   = t->seg_size;

																																																																										if (copy_to_user(uinfo, &info, sizeof(info)))
																																																																													return -EFAULT;

																																																																														pr_info("ROSE: topic created [id=%d name=%s type=%s]\n",
																																																																																t->id, t->name, t->type_name);
																																																																															return 0;
																	   }

																	   /* SUBSCRIBE: subscriber side */
																	   static int rose_subscribe(struct file *f, struct rose_topic_info __user *uinfo)
																	   {
																			struct rose_topic_info info;
																				struct rose_topic *t;
																					struct eventfd_ctx *efd;
																						int i, sub_id = -1, ret = 0;

																							if (copy_from_user(&info, uinfo, sizeof(info)))
																										return -EFAULT;
																											info.topic_name[ROSE_TOPIC_NAME_MAX - 1] = '\0';
																												info.type_name[ROSE_MAX_TYPE_NAME - 1] = '\0';

																													efd = eventfd_ctx_fdget(info.eventfd);
																														if (IS_ERR(efd))
																																	return PTR_ERR(efd);

																																		mutex_lock(&g_topics_lock);
																																			t = rose_find_topic_locked(info.topic_name);
																																				if (!t) {
																																							/* subscriber-first: create topic, defer layout to publisher */
																																									t = rose_alloc_topic_locked(info.topic_name, info.type_name);
																																											if (!t) {
																																															mutex_unlock(&g_topics_lock);
																																																		eventfd_ctx_put(efd);
																																																					return -ENOMEM;
																																																							}
																																																								}

																																																									mutex_lock(&t->lock);
																																																										for (i = 0; i < ROSE_MAX_SUBS; i++) {
																																																													if (!t->subs[i].valid) {
																																																																	sub_id = i;
																																																																				break;
																																																																						}
																																																																							}
																																																																								if (sub_id < 0) {
																																																																											ret = -ENOMEM;
																																																																													goto out_unlock;
																																																																														}

																																																																															t->subs[sub_id].valid   = true;
																																																																																t->subs[sub_id].node_id = info.node_id;
																																																																																	t->subs[sub_id].tail    = t->committed;   /* only see future messages */
																																																																																		t->subs[sub_id].efd     = efd;
																																																																																			t->subs[sub_id].owner   = f;
																																																																																				t->sub_count++;

																																																																																					/* account this subscriber against slots not yet delivered */
																																																																																						efd = NULL; /* ownership moved into sub state */

																																																																																						out_unlock:
																																																																																							mutex_unlock(&t->lock);
																																																																																								mutex_unlock(&g_topics_lock);

																																																																																									if (ret) {
																																																																																												if (efd)
																																																																																																eventfd_ctx_put(efd);
																																																																																																		return ret;
																																																																																																			}

																																																																																																				info.topic_id   = t->id;
																																																																																																					info.sub_id     = sub_id;
																																																																																																						info.ring_depth = t->ring_depth;
																																																																																																							info.shm_size   = t->shm_size;
																																																																																																								info.base_vaddr = ROSE_TOPIC_BASE_ADDR(t->id);
																																																																																																									info.desc_off   = t->desc_off;
																																																																																																										info.arena_off  = t->arena_off;
																																																																																																											info.seg_size   = t->seg_size;

																																																																																																												if (copy_to_user(uinfo, &info, sizeof(info)))
																																																																																																															return -EFAULT;

																																																																																																																pr_info("ROSE: subscribed [topic=%d sub_id=%d]\n", t->id, sub_id);
																																																																																																																	return 0;
																	   }

																	   static int rose_unsubscribe(struct file *f, struct rose_topic_info __user *uinfo)
																	   {
																			struct rose_topic_info info;
																				struct rose_topic *t;
																					int sub_id;

																						if (copy_from_user(&info, uinfo, sizeof(info)))
																									return -EFAULT;

																										if (info.topic_id < 0 || info.topic_id >= MAX_TOPICS)
																													return -EINVAL;
																														t = &g_topics[info.topic_id];
																															if (!t->valid)
																																		return -EINVAL;

																																			sub_id = info.sub_id;
																																				if (sub_id < 0 || sub_id >= ROSE_MAX_SUBS)
																																							return -EINVAL;

																																								mutex_lock(&t->lock);
																																									if (t->subs[sub_id].valid) {
																																												if (t->subs[sub_id].efd)
																																																eventfd_ctx_put(t->subs[sub_id].efd);
																																																		t->subs[sub_id].valid = false;
																																																				t->subs[sub_id].efd = NULL;
																																																						t->subs[sub_id].owner = NULL;
																																																								t->sub_count--;
																																																									}
																																																										mutex_unlock(&t->lock);
																																																											return 0;
																	   }

																	   /* ─────────────────────────────────────────────────────────────
																	    * Publish: ALLOC_SLOT -> (userspace flatten) -> COMMIT_SLOT (design 5.1)
																		 * ───────────────────────────────────────────────────────────── */

																		 /* ALLOC: reserve a slot, return its segment location. No signal. */
																		 static int rose_alloc_slot(struct file *f, struct rose_publish_msg __user *umsg)
																		 {
																				struct rose_publish_msg msg;
																					struct rose_topic *t;
																						struct rose_slot *slot;
																							u32 idx;

																								if (copy_from_user(&msg, umsg, sizeof(msg)))
																											return -EFAULT;
																												if (msg.topic_id < 0 || msg.topic_id >= MAX_TOPICS)
																															return -EINVAL;
																																t = &g_topics[msg.topic_id];
																																	if (!t->valid || !t->layout_ready)
																																				return -EINVAL;

																																					mutex_lock(&t->lock);

																																						idx = t->head % t->ring_depth;
																																							slot = &t->slots[idx];

																																								/*
																																									 * Best-effort ring: reusing a slot whose readers haven't returned yet
																																										 * means the oldest in-flight message is dropped. Reliable QoS (phase 2)
																																											 * would block here instead.
																																												 */
																																													slot->state = ROSE_SLOT_BORROWED;
																																														slot->seq   = t->head;
																																															slot->seg_off = rose_seg_off(t, idx);
																																																slot->msg_off = slot->seg_off;
																																																	slot->msg_size = 0;
																																																		slot->owner = f;
																																																			atomic_set(&slot->ref_count, 0);

																																																				msg.slot_idx = idx;
																																																					msg.seq      = t->head;
																																																						msg.seg_off  = slot->seg_off;
																																																							msg.seg_size = t->seg_size;

																																																								t->head++;
																																																									mutex_unlock(&t->lock);

																																																										if (copy_to_user(umsg, &msg, sizeof(msg)))
																																																													return -EFAULT;
																																																														return 0;
																		 }

																		 /* COMMIT: mark slot READY, advance committed, signal subscribers. */
																		 static int rose_commit_slot(struct file *f, struct rose_publish_msg __user *umsg)
																		 {
																				struct rose_publish_msg msg;
																					struct rose_topic *t;
																						struct rose_slot *slot;
																							int i;

																								if (copy_from_user(&msg, umsg, sizeof(msg)))
																											return -EFAULT;
																												if (msg.topic_id < 0 || msg.topic_id >= MAX_TOPICS)
																															return -EINVAL;
																																t = &g_topics[msg.topic_id];
																																	if (!t->valid || !t->layout_ready)
																																				return -EINVAL;
																																					if (msg.slot_idx >= t->ring_depth)
																																								return -EINVAL;
																																									if (msg.msg_size > t->seg_size)
																																												return -ENOSPC;

																																													mutex_lock(&t->lock);
																																														slot = &t->slots[msg.slot_idx];

																																															/* record message metadata before making it visible (write-before-signal) */
																																																slot->msg_off  = msg.msg_off;
																																																	slot->msg_size = msg.msg_size;
																																																		slot->unrecv_subs = t->sub_count;
																																																			slot->state = ROSE_SLOT_READY;
																																																				slot->owner = NULL;

																																																					/*
																																																						 * Advance the committed cursor. head/committed are monotonic sequence
																																																							 * counters; slot index is (seq % ring_depth). A slot is committed iff its
																																																								 * stored seq matches the cursor AND it is READY. We do NOT compare against
																																																									 * the raw ring index, because after one wrap the same slot holds a newer
																																																										 * seq -- comparing index would stall the cursor forever (bug A).
																																																											 *
																																																												 * Publishes commit in-order in phase 1 (single logical writer per topic),
																																																													 * so at most this loop advances by one; the loop form also tolerates a
																																																														 * future multi-writer commit arriving slightly out of order.
																																																															 */
																																																																while (t->committed < t->head) {
																																																																			struct rose_slot *c = &t->slots[t->committed % t->ring_depth];

																																																																					if (c->state != ROSE_SLOT_READY || c->seq != t->committed)
																																																																									break;
																																																																											t->committed++;
																																																																												}

																																																																													for (i = 0; i < ROSE_MAX_SUBS; i++) {
																																																																																if (t->subs[i].valid && t->subs[i].efd)
																																																																																				eventfd_signal(t->subs[i].efd);
																																																																																					}
																																																																																						mutex_unlock(&t->lock);
																																																																																							return 0;
																		 }

																		 /* ─────────────────────────────────────────────────────────────
																		  * Take / Return (design 5.2)
																		   * ───────────────────────────────────────────────────────────── */
																		   static int rose_take(struct file *f, struct rose_take_msg __user *umsg)
																		   {
																				struct rose_take_msg msg;
																					struct rose_topic *t;
																						struct rose_slot *slot;
																							struct rose_sub *sub;
																								u32 idx, oldest;

																									if (copy_from_user(&msg, umsg, sizeof(msg)))
																												return -EFAULT;
																													if (msg.topic_id < 0 || msg.topic_id >= MAX_TOPICS)
																																return -EINVAL;
																																	t = &g_topics[msg.topic_id];
																																		if (!t->valid)
																																					return -EINVAL;
																																						if (msg.sub_id < 0 || msg.sub_id >= ROSE_MAX_SUBS)
																																									return -EINVAL;

																																										mutex_lock(&t->lock);
																																											sub = &t->subs[msg.sub_id];
																																												if (!sub->valid) {
																																															mutex_unlock(&t->lock);
																																																	return -EINVAL;
																																																		}

																																																			/*
																																																				 * Drop-oldest (best-effort). The ring physically holds only the most
																																																					 * recent ring_depth sequences: [head - depth, head - 1]. A reader that
																																																						 * fell behind that window has lost those messages; jump its cursor to the
																																																							 * oldest still-present sequence. (Reliable QoS in phase 2 would instead
																																																								 * block the publisher so nothing is dropped.)
																																																								 *
																																																									 * Note: the window is defined by head, not committed. Using committed here
																																																										 * was wrong -- when head > committed, committed - depth can point at a slot
																																																											 * already overwritten by a newer, not-yet-committed publish (bug B).
																																																												 */
																																																													oldest = (t->head > t->ring_depth) ? (t->head - t->ring_depth) : 0;
																																																														if (sub->tail < oldest)
																																																																	sub->tail = oldest;

																																																																		/* nothing readable yet: caught up to the committed frontier */
																																																																			if (sub->tail >= t->committed) {
																																																																						mutex_unlock(&t->lock);
																																																																								return -EAGAIN;
																																																																									}

																																																																										idx = sub->tail % t->ring_depth;
																																																																											slot = &t->slots[idx];

																																																																												/*
																																																																													 * After clamping, slots[tail % depth] must hold exactly seq == tail. If it
																																																																														 * is not READY (still BORROWED, i.e. reserved but uncommitted) there is
																																																																															 * nothing to hand out for this sequence yet.
																																																																																 */
																																																																																	if (slot->state != ROSE_SLOT_READY || slot->seq != sub->tail) {
																																																																																				mutex_unlock(&t->lock);
																																																																																						return -EAGAIN;
																																																																																							}

																																																																																								msg.slot_idx = idx;
																																																																																									msg.seq      = slot->seq;
																																																																																										msg.msg_off  = slot->msg_off;
																																																																																											msg.msg_size = slot->msg_size;

																																																																																												atomic_inc(&slot->ref_count);
																																																																																													if (slot->unrecv_subs > 0)
																																																																																																slot->unrecv_subs--;
																																																																																																	sub->tail++;
																																																																																																		mutex_unlock(&t->lock);

																																																																																																			if (copy_to_user(umsg, &msg, sizeof(msg)))
																																																																																																						return -EFAULT;
																																																																																																							return 0;
																		   }

																		   static int rose_return_slot(struct file *f, struct rose_take_msg __user *umsg)
																		   {
																				struct rose_take_msg msg;
																					struct rose_topic *t;
																						struct rose_slot *slot;

																							if (copy_from_user(&msg, umsg, sizeof(msg)))
																										return -EFAULT;
																											if (msg.topic_id < 0 || msg.topic_id >= MAX_TOPICS)
																														return -EINVAL;
																															t = &g_topics[msg.topic_id];
																																if (!t->valid)
																																			return -EINVAL;
																																				if (msg.slot_idx >= t->ring_depth)
																																							return -EINVAL;

																																								mutex_lock(&t->lock);
																																									slot = &t->slots[msg.slot_idx];
																																										if (atomic_read(&slot->ref_count) > 0)
																																													atomic_dec(&slot->ref_count);
																																														/*
																																															 * Phase 1 recycles slots implicitly when the ring wraps (best-effort).
																																																 * ref_count==0 && unrecv_subs==0 marks a slot as safe to reclaim; the
																																																	 * paging allocator in phase 2 will use this to free arena segments.
																																																		 */
																																																			mutex_unlock(&t->lock);
																																																				return 0;
																		   }

																		   /* ─────────────────────────────────────────────────────────────
																		    * Arena expand (design 4.2, method b)
																			 *
																			  * Phase 1 backs the whole VMA eagerly, so expansion is a no-op that simply
																			   * reports the full arena as committed. Phase 2 replaces this with real lazy
																			    * paging within the reserved VA range.
																				 * ───────────────────────────────────────────────────────────── */
																				 static int rose_arena_expand(struct file *f, struct rose_arena_expand __user *umsg)
																				 {
																						struct rose_arena_expand msg;
																							struct rose_topic *t;

																								if (copy_from_user(&msg, umsg, sizeof(msg)))
																											return -EFAULT;
																												if (msg.topic_id < 0 || msg.topic_id >= MAX_TOPICS)
																															return -EINVAL;
																																t = &g_topics[msg.topic_id];
																																	if (!t->valid || !t->layout_ready)
																																				return -EINVAL;

																																					if (msg.need_off > t->shm_size)
																																								return -ENOSPC;

																																									msg.committed_off = t->shm_size;   /* whole VMA already backed */
																																										if (copy_to_user(umsg, &msg, sizeof(msg)))
																																													return -EFAULT;
																																														return 0;
																				 }

																				 /* ─────────────────────────────────────────────────────────────
																				  * Graph queries
																				   * ───────────────────────────────────────────────────────────── */
																				   static int rose_get_nodes(struct rose_graph_nodes __user *uptr)
																				   {
																						struct rose_graph_nodes *g;
																							int i, count = 0;

																								g = kvzalloc(sizeof(*g), GFP_KERNEL);
																									if (!g)
																												return -ENOMEM;

																													mutex_lock(&g_nodes_lock);
																														for (i = 0; i < MAX_NODES && count < ROSE_MAX_GRAPH_NODES; i++) {
																																	if (!g_nodes[i].valid)
																																					continue;
																																							g->nodes[count].node_id = g_nodes[i].id;
																																									strscpy(g->nodes[count].name, g_nodes[i].name, ROSE_NODE_NAME_MAX);
																																											strscpy(g->nodes[count].ns, "/", ROSE_NODE_NAME_MAX);
																																													g->nodes[count].valid = 1;
																																															count++;
																																																}
																																																	g->count = count;
																																																		mutex_unlock(&g_nodes_lock);

																																																			if (copy_to_user(uptr, g, sizeof(*g))) {
																																																						kvfree(g);
																																																								return -EFAULT;
																																																									}
																																																										kvfree(g);
																																																											return 0;
																				   }

																				   static int rose_get_topics(struct rose_graph_topics __user *uptr)
																				   {
																						struct rose_graph_topics *g;
																							int i, count = 0;

																								g = kvzalloc(sizeof(*g), GFP_KERNEL);
																									if (!g)
																												return -ENOMEM;

																													mutex_lock(&g_topics_lock);
																														for (i = 0; i < MAX_TOPICS && count < ROSE_MAX_GRAPH_TOPICS; i++) {
																																	if (!g_topics[i].valid)
																																					continue;
																																							g->topics[count].topic_id = g_topics[i].id;
																																									strscpy(g->topics[count].name, g_topics[i].name, ROSE_TOPIC_NAME_MAX);
																																											strscpy(g->topics[count].type_name, g_topics[i].type_name,
																																														ROSE_MAX_TYPE_NAME);
																																													g->topics[count].publisher_count  = g_topics[i].pub_count;
																																															g->topics[count].subscriber_count = g_topics[i].sub_count;
																																																	g->topics[count].valid = 1;
																																																			count++;
																																																				}
																																																					g->count = count;
																																																						mutex_unlock(&g_topics_lock);

																																																							if (copy_to_user(uptr, g, sizeof(*g))) {
																																																										kvfree(g);
																																																												return -EFAULT;
																																																													}
																																																														kvfree(g);
																																																															return 0;
																				   }

																				   /* ─────────────────────────────────────────────────────────────
																				    * mmap: map a topic VMA at its fixed vaddr
																					 *
																					  * userspace: mmap(base_vaddr, shm_size, PROT_READ|PROT_WRITE,
																					   *                 MAP_SHARED|MAP_FIXED_NOREPLACE, fd,
																					    *                 ROSE_MMAP_OFFSET(topic_id))
																					   * The topic id is recovered from vm_pgoff.
																					    * ───────────────────────────────────────────────────────────── */
																						static int rose_mmap(struct file *f, struct vm_area_struct *vma)
																						{
																								int topic_id = (int)vma->vm_pgoff;
																									size_t vsize = vma->vm_end - vma->vm_start;
																										struct rose_topic *t;
																											int ret;

																												if (topic_id < 0 || topic_id >= MAX_TOPICS)
																															return -EINVAL;
																																t = &g_topics[topic_id];
																																	if (!t->valid || !t->shm_base)
																																				return -EINVAL;
																																					if (vsize > t->shm_size)
																																								return -EINVAL;

																																									vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);

																																										ret = remap_vmalloc_range(vma, t->shm_base, 0);
																																											if (ret) {
																																														pr_err("ROSE: remap_vmalloc_range failed [topic=%d ret=%d]\n",
																																																       topic_id, ret);
																																																return ret;
																																																	}

																																																		pr_info("ROSE: mmap [topic=%d vaddr=0x%lx size=%zu]\n",
																																																				topic_id, vma->vm_start, vsize);
																																																			return 0;
																						}

																						/* ─────────────────────────────────────────────────────────────
																						 * fd-based cleanup: drop everything owned by a dying process
																						  *
																						   * On the last close of a process's /dev/rose fd (crash, SIGKILL, normal exit),
																						    * release() reclaims that process's subscribers and any slots it still holds
																							 * BORROWED. This is the kernel-authoritative, publisher-independent lifecycle.
																							  * ───────────────────────────────────────────────────────────── */
																							  static void rose_release_owner(struct file *f)
																							  {
																									int i, s;

																										/* nodes */
																											mutex_lock(&g_nodes_lock);
																												for (i = 0; i < MAX_NODES; i++) {
																															if (g_nodes[i].valid && g_nodes[i].owner == f) {
																																			g_nodes[i].valid = false;
																																						g_nodes[i].owner = NULL;
																																								}
																																									}
																																										mutex_unlock(&g_nodes_lock);

																																											/* topics: subscribers and borrowed slots owned by this fd */
																																												mutex_lock(&g_topics_lock);
																																													for (i = 0; i < MAX_TOPICS; i++) {
																																																struct rose_topic *t = &g_topics[i];

																																																		if (!t->valid)
																																																						continue;

																																																								mutex_lock(&t->lock);
																																																										for (s = 0; s < ROSE_MAX_SUBS; s++) {
																																																														if (t->subs[s].valid && t->subs[s].owner == f) {
																																																																			if (t->subs[s].efd)
																																																																									eventfd_ctx_put(t->subs[s].efd);
																																																																													t->subs[s].valid = false;
																																																																																	t->subs[s].efd = NULL;
																																																																																					t->subs[s].owner = NULL;
																																																																																									t->sub_count--;
																																																																																												}
																																																																																														}
																																																																																																if (t->slots) {
																																																																																																				for (s = 0; s < (int)t->ring_depth; s++) {
																																																																																																									if (t->slots[s].owner == f &&
																																																																																																														    t->slots[s].state == ROSE_SLOT_BORROWED) {
																																																																																																															/* publisher died mid-publish: drop slot */
																																																																																																																				t->slots[s].state = ROSE_SLOT_FREE;
																																																																																																																									t->slots[s].owner = NULL;
																																																																																																																													}
																																																																																																																																}
																																																																																																																																		}
																																																																																																																																				mutex_unlock(&t->lock);
																																																																																																																																					}
																																																																																																																																						mutex_unlock(&g_topics_lock);
																							  }

																							  /* ─────────────────────────────────────────────────────────────
																							   * ioctl dispatch
																							    * ───────────────────────────────────────────────────────────── */
																								static long rose_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
																								{
																										void __user *uarg = (void __user *)arg;

																											switch (cmd) {
																													case ROSE_CREATE_NODE:   return rose_create_node(f, uarg);
																														case ROSE_DESTROY_NODE:  return rose_destroy_node((int)arg);
																															case ROSE_CREATE_TOPIC:  return rose_create_topic(f, uarg);
																																case ROSE_SUBSCRIBE:     return rose_subscribe(f, uarg);
																																	case ROSE_UNSUBSCRIBE:   return rose_unsubscribe(f, uarg);
																																		case ROSE_ALLOC_SLOT:    return rose_alloc_slot(f, uarg);
																																			case ROSE_COMMIT_SLOT:   return rose_commit_slot(f, uarg);
																																				case ROSE_TAKE:          return rose_take(f, uarg);
																																					case ROSE_RETURN_SLOT:   return rose_return_slot(f, uarg);
																																						case ROSE_ARENA_EXPAND:  return rose_arena_expand(f, uarg);
																																							default:
																																									break;
																																										}

																																											/* large-struct ioctls pass a userspace pointer via arg */
																																												if (cmd == ROSE_GET_NODES)
																																															return rose_get_nodes((struct rose_graph_nodes __user *)arg);
																																																if (cmd == ROSE_GET_TOPICS)
																																																			return rose_get_topics((struct rose_graph_topics __user *)arg);

																																																				return -ENOTTY;
																								}

																								static int rose_open(struct inode *ino, struct file *f)
																								{
																										return 0;
																								}

																								static int rose_release(struct inode *ino, struct file *f)
																								{
																										rose_release_owner(f);
																											return 0;
																								}

																								static const struct file_operations rose_fops = {
																										.owner          = THIS_MODULE,
																											.open           = rose_open,
																												.release        = rose_release,
																													.unlocked_ioctl = rose_ioctl,
																														.mmap           = rose_mmap,
																								};

																								/* ─────────────────────────────────────────────────────────────
																								 * Module init / exit
																								  * ───────────────────────────────────────────────────────────── */
																								  static int __init rose_init(void)
																								  {
																										int ret;

																											memset(g_nodes, 0, sizeof(g_nodes));
																												memset(g_topics, 0, sizeof(g_topics));

																													ret = alloc_chrdev_region(&g_devno, 0, 1, DEVICE_NAME);
																														if (ret < 0)
																																	return ret;

																																		cdev_init(&g_cdev, &rose_fops);
																																			g_cdev.owner = THIS_MODULE;
																																				ret = cdev_add(&g_cdev, g_devno, 1);
																																					if (ret < 0)
																																								goto err_cdev;

																																									g_class = class_create(DEVICE_NAME);
																																										if (IS_ERR(g_class)) {
																																													ret = PTR_ERR(g_class);
																																															goto err_class;
																																																}

																																																	g_device = device_create(g_class, NULL, g_devno, NULL, DEVICE_NAME);
																																																		if (IS_ERR(g_device)) {
																																																					ret = PTR_ERR(g_device);
																																																							goto err_device;
																																																								}

																																																									pr_info("ROSE: loaded [/dev/%s] max_topics=%d max_subs=%d base=0x%llx stride=0x%llx\n",
																																																											DEVICE_NAME, MAX_TOPICS, ROSE_MAX_SUBS,
																																																													(u64)ROSE_TOPIC_BASE, (u64)ROSE_TOPIC_STRIDE);
																																																										return 0;

																																																										err_device:
																																																											class_destroy(g_class);
																																																											err_class:
																																																												cdev_del(&g_cdev);
																																																												err_cdev:
																																																													unregister_chrdev_region(g_devno, 1);
																																																														return ret;
																								  }

																								  static void __exit rose_exit(void)
																								  {
																										int i, s;

																											for (i = 0; i < MAX_TOPICS; i++) {
																														struct rose_topic *t = &g_topics[i];

																																if (!t->valid)
																																				continue;
																																						for (s = 0; s < ROSE_MAX_SUBS; s++) {
																																										if (t->subs[s].valid && t->subs[s].efd)
																																															eventfd_ctx_put(t->subs[s].efd);
																																																	}
																																																			rose_free_topic_shm(t);
																																																				}

																																																					device_destroy(g_class, g_devno);
																																																						class_destroy(g_class);
																																																							cdev_del(&g_cdev);
																																																								unregister_chrdev_region(g_devno, 1);
																																																									pr_info("ROSE: unloaded\n");
																								  }

																								  module_init(rose_init);
																								  module_exit(rose_exit);
