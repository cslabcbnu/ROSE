# A single resizable byte buffer — the minimal "large message" for testing
# ROSE zero-copy. `data` is a std::vector<uint8_t>; resize it to the hook
# threshold or beyond and its buffer is materialized directly in the node arena.
uint32 seq
uint8[] data
