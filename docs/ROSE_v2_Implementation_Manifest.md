# ROSE v2 — Implementation Manifest (rmw function → file → Phase-1 status)

Built fresh from the ROS 2 Jazzy `rmw` interface. **No reuse of v1 code.**
All source comments are in English.

Legend for Phase-1 status:
- **IMPL** — real implementation in Phase 1 (talker/listener path)
- **STUB** — signature present, returns `RMW_RET_UNSUPPORTED` (or benign default) in Phase 1
- **CONST** — returns a fixed identifier/format/bool

An rmw implementation must define *every* symbol or it fails to link. So we
provide all ~189, but only the IMPL set carries logic in Phase 1.

---

## File layout (mirrors rmw_fastrtps grouping; logic lives in the kernel)

```
rmw_rose_cpp/
  include/rmw_rose_cpp/
    rose_ioctl.h            # kernel/userspace contract (already drafted)
    identifier.hpp          # rmw implementation identifier string
    rose_context.hpp        # RoseContext / device fd, per-process state
    rose_types.hpp          # RosePublisher/RoseSubscription/RoseNode impl structs
    rose_introspection.hpp  # message flatten/restore helpers (Phase 1)
  src/
    identifier.cpp
    rmw_init.cpp            # init, shutdown, init_options, context
    rmw_node.cpp           # create/destroy node, graph guard condition
    rmw_publisher.cpp      # create/destroy publisher, qos, matched count, gid
    rmw_subscription.cpp   # create/destroy subscription, matched count, gid
    rmw_publish.cpp        # rmw_publish (ALLOC->flatten->COMMIT); loaned=STUB
    rmw_take.cpp           # rmw_take, take_with_info; sequence/loaned/serialized=STUB
    rmw_wait.cpp           # wait, create/destroy wait_set
    rmw_guard_condition.cpp
    rmw_event.cpp          # STUB set
    rmw_graph.cpp          # count_*, get_*_names_and_types, endpoint_info
    rmw_gid.cpp            # gid for publisher/subscription
    rmw_qos.cpp            # qos profile check/compatibility
    rmw_serialize.cpp      # serialize/deserialize/get_size = UNSUPPORTED
    rmw_service.cpp        # client/service create/destroy, send/take = STUB (Phase 2)
    rmw_features.cpp       # feature_supported, etc.
    rmw_dynamic.cpp        # dynamic type support = STUB
    rmw_network_flow.cpp   # network flow endpoints = STUB
```

---

## Phase-1 IMPL set (the minimum that makes talker/listener run)

### identifier.cpp
- `rmw_get_implementation_identifier` → CONST `"rmw_rose_cpp"`
- `rmw_get_serialization_format` → CONST `"rose"` (we never serialize, but a
  non-null format string is required by rcl)

### rmw_init.cpp
- `rmw_init_options_init` / `rmw_init_options_copy` / `rmw_init_options_fini` — IMPL
- `rmw_init` — IMPL (open `/dev/rose`, store fd in context impl)
- `rmw_shutdown` — IMPL (close fd)
- `rmw_context_fini` — IMPL

### rmw_node.cpp
- `rmw_create_node` — IMPL (ioctl CREATE_NODE; create graph guard condition)
- `rmw_destroy_node` — IMPL (ioctl DESTROY_NODE)
- `rmw_node_get_graph_guard_condition` — IMPL

### rmw_publisher.cpp
- `rmw_create_publisher` — IMPL
  - introspect type → `fixed_size` (`members->size_of_`), estimate `seg_size`
  - ioctl CREATE_TOPIC (name, type, fixed_size, seg_size, qos)
  - mmap topic VMA at `base_vaddr` with MAP_FIXED_NOREPLACE
- `rmw_destroy_publisher` — IMPL
- `rmw_publisher_get_actual_qos` — IMPL (echo requested qos)
- `rmw_publisher_count_matched_subscriptions` — IMPL (ioctl or 0)
- `rmw_publisher_assert_liveliness` — STUB OK
- `rmw_publisher_wait_for_all_acked` — STUB (return OK immediately, best-effort)
- `rmw_borrow_loaned_message` / `rmw_return_loaned_message_from_publisher` — STUB (Phase 2)
- `rmw_publish_loaned_message` — STUB (Phase 2)

### rmw_subscription.cpp
- `rmw_create_subscription` — IMPL
  - same topic resolution as publisher; create eventfd
  - ioctl SUBSCRIBE (eventfd), mmap topic VMA (same vaddr)
- `rmw_destroy_subscription` — IMPL (ioctl UNSUBSCRIBE, close eventfd)
- `rmw_subscription_count_matched_publishers` — IMPL
- `rmw_subscription_get_actual_qos` — IMPL
- `rmw_subscription_set_content_filter` / `get_content_filter` — STUB
- `rmw_return_loaned_message_from_subscription` — STUB (Phase 2)

### rmw_publish.cpp
- `rmw_publish` — IMPL: ioctl ALLOC_SLOT → flatten into segment → ioctl COMMIT_SLOT
- `rmw_publish_serialized_message` — UNSUPPORTED
- `rmw_publish_loaned_message` — STUB (Phase 2)

### rmw_take.cpp
- `rmw_take` — IMPL: ioctl TAKE → restore owned message from arena → ioctl RETURN_SLOT
- `rmw_take_with_info` — IMPL (fill message_info: seq, timestamps best-effort)
- `rmw_take_sequence` — STUB
- `rmw_take_serialized_message` / `_with_info` — UNSUPPORTED
- `rmw_take_loaned_message` / `_with_info` — STUB (Phase 2)
- `rmw_take_dynamic_message` / `_with_info` — STUB

### rmw_wait.cpp
- `rmw_create_wait_set` — IMPL
- `rmw_destroy_wait_set` — IMPL
- `rmw_wait` — IMPL (epoll over subscription eventfds + guard condition fds,
  translate wait timeout; null out entities that are not ready)

### rmw_guard_condition.cpp
- `rmw_create_guard_condition` — IMPL (eventfd-backed)
- `rmw_destroy_guard_condition` — IMPL
- `rmw_trigger_guard_condition` — IMPL (write eventfd)

### rmw_graph.cpp (discovery — must be at least minimally correct or pub/sub can't match)
- `rmw_count_publishers` — IMPL (ioctl GET_TOPICS filter)
- `rmw_count_subscribers` — IMPL
- `rmw_get_topic_names_and_types` — IMPL (ioctl GET_TOPICS)
- `rmw_get_node_names` / `_with_enclaves` — IMPL (ioctl GET_NODES)
- `rmw_get_publishers_info_by_topic` / `rmw_get_subscriptions_info_by_topic` — STUB/minimal
- `rmw_get_service_names_and_types` — STUB (empty)
- `rmw_service_server_is_available` — STUB

### rmw_qos.cpp
- `rmw_qos_profile_check_compatible` — IMPL (return compatible)
- `rmw_publisher_get_actual_qos` handled in publisher file

### rmw_gid.cpp
- `rmw_get_gid_for_publisher` — IMPL (derive gid from topic_id+node_id)
- `rmw_get_gid_for_client` — STUB
- `rmw_compare_gids_equal` — IMPL

### rmw_features.cpp
- `rmw_feature_supported` — IMPL (report loaned=false in Phase 1, etc.)

---

## Phase-1 STUB set (present, return UNSUPPORTED / benign)

- **rmw_event.cpp**: `rmw_publisher_event_init`, `rmw_subscription_event_init`,
  `rmw_take_event`, `rmw_event_set_callback`, `rmw_event_type_is_supported`,
  event fini — STUB
- **rmw_serialize.cpp**: `rmw_serialize`, `rmw_deserialize`,
  `rmw_get_serialized_message_size`, `rmw_serialized_message_*` — UNSUPPORTED
  (ROSE never serializes; this is permanent, not just Phase 1)
- **rmw_service.cpp**: `rmw_create_client`, `rmw_destroy_client`,
  `rmw_send_request`, `rmw_take_response`, `rmw_create_service`,
  `rmw_destroy_service`, `rmw_take_request`, `rmw_send_response`,
  client/service qos getters — STUB (Phase 2: services = pub/sub pair)
- **rmw_dynamic.cpp**: dynamic message type support (3) — STUB
- **rmw_network_flow.cpp**: network flow endpoints (2+array 4) — STUB
- **message_sequence / subscription content filter / listener callbacks**:
  present, STUB where not in IMPL set

---

## Kernel side (rose_core.c) — Topic Runtime

Implements the contract in `rose_ioctl.h`. Structure:

1. **Types**: `rose_topic` (name, type, qos, ring_depth, vaddr reservation,
   arena bump/segment table), `rose_slot` descriptor
   (state, seq, ref_count, unrecv_subs, msg_off, msg_size, owner_node),
   `rose_sub` (eventfd, tail, node).
2. **Topic vaddr reservation + lazy physical pages** (custom VMA; expand ioctl).
3. **Arena allocator (Phase 1: per-slot segment + in-segment bump)** behind
   `arena_alloc(topic, slot, size)` / `arena_free(topic, slot)` so Phase 2 can
   swap in paging without touching the runtime logic.
4. **Slot state machine + ref_count lifetime**; recycle on ref_count==0.
5. **ioctls**: node, topic(create/subscribe), ALLOC/COMMIT, TAKE/RETURN,
   ARENA_EXPAND, graph.
6. **`fops->release`**: on process/fd close, drop all slots/refs owned by that
   process (kernel-authoritative cleanup — the differentiator vs Agnocast).

---

## Build order (each step compiles + is testable)

1. `rose_ioctl.h` (done) — the contract.
2. `rose_core.c`: types + topic create + vaddr/mmap + arena segment (no data
   plane yet) → load module, verify topic creation via a tiny ioctl probe.
3. rmw skeleton: all files with STUBs + identifier/init/node → links, `ros2 run`
   starts a node without crashing.
4. publisher + subscription create (topic resolve + mmap).
5. publish (ALLOC→flatten→COMMIT) + take (TAKE→restore→RETURN).
6. wait + guard_condition → talker/listener end to end.
7. graph (count/names) as needed to satisfy discovery.

Validation gate (Phase-1 done): talker/listener unmodified, no crash, String
content correct, ref_count recycle observed, headers identical, clean
rmmod/insmod.
