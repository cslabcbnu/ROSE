# Host 0 of run_pair.sh: two topics on one link; the second one ends early.
/t/rose_vine --tcp --peer 10.9.0.2 --every 0 > /tool.log 2>&1 & VP=$!
VINE_PUB_DELAY=3 /t/test_vine pub /w/b 400 64 100 > /pb.log 2>&1 &
VINE_PUB_DELAY=3 /t/test_vine pub /w/a 1600 64 100
wait %2 2>/dev/null; sleep 2; kill $VP; wait $VP 2>/dev/null; cat /pb.log
