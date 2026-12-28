# Host 1 of run_pair.sh: every 397th fragment is thrown away, so about half the messages are given up
# part-way. "torn 0" is the pass; with vine_stage_shared=0 the held messages are left half old, half new.
echo ${STAGE:-1} > /sys/module/rose_core/parameters/vine_stage_shared
echo 397 > /sys/module/rose_core/parameters/vine_test_drop
VINE_REUSE_REF=1 /t/test_vine recv udp 7001 /v/reuse 48 22 4
