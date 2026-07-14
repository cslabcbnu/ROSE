# A single resizable byte buffer — the minimal "large message" for testing
# ROSE Phase 2 zero-copy. `data` is a std::vector<uint8_t>; resize it past the
# hook threshold and its buffer is materialized directly in the node arena.
uint32 seq
uint8[] data
