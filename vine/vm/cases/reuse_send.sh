# Host 0 of run_pair.sh: a publisher that fills one referenced buffer again for every message.
sleep 3
VINE_REUSE_REF=1 /t/test_vine send udp 10.9.0.2 7001 /v/reuse 24 256 2 262144; sleep 3
