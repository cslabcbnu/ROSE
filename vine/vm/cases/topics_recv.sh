# Host 1 of run_pair.sh: a reader per topic. /w/b's reader leaves after 400 messages; from then on the link
# carries one topic again and /w/a's reader should place its own messages (the "inline" count of the link's
# closing line: about 1200 of /w/a's 1600 arrive after /w/b has gone).
/t/rose_vine --tcp --listen --every 0 > /tool.log 2>&1 & VP=$!
/t/test_vine sub /w/b 400 25 > /sb.log 2>&1 &
/t/test_vine sub /w/a 1600 25
wait %2 2>/dev/null; cat /sb.log; kill $VP; wait $VP 2>/dev/null; sleep 1
