#!/bin/sh
# test-rec.sh <empty folder>: builds rec.c and a made-up driver, records a client, checks the lines. Linux only, no card.
set -eu
H=$(cd "$(dirname "$0")" && pwd); T=$1; mkdir -p "$T/rec/made-up"
R=$H/rec.c; [ -f "$R" ] || R=$H/../rec.c
cc -O2 -Wall -Wextra -Werror -Wno-format-truncation -fPIC -shared -o "$T/rec.so" "$R" -ldl
cc -O2 -Wall -fPIC -shared -o "$T/fake.so" "$H/fake.c" -ldl
cc -O2 -Wall -o "$T/client" "$H/client.c" -ldl -pthread
: > "$T/nvidiactl"
P100_REC_DIR=$T/rec/made-up LD_PRELOAD="$T/rec.so $T/fake.so" "$T/client" "$T/nvidiactl" || { echo "client: $?"; exit 1; }
cd "$T/rec/made-up"
bad=0
want() { n=$(cat ./*.log | grep -cE "$2" || true); if [ "$n" = "$1" ]; then echo "ok    $3"; else echo "WRONG $3: $n in place of $1"; bad=1; fi; }
[ "$(ls | wc -l)" = 3 ] && echo "ok    one file for each of the three processes" || { echo "WRONG number of files"; bad=1; }
want 3 '^[0-9.]+ [0-9]+ proc pid [0-9]+ ppid [0-9]+ args ' "every file says whose it is"
want 1 ' alloc parent 00000000 new c1d00001 class 00000041 status 0 took [0-9.]+ psize 0 in - out -$' "the client, with the handle the driver chose"
want 1 ' alloc .* class 00000080 .* psize 56 in 0{112} out 0{112}$' "the device's parameters"
want 1 ' alloc .* class 00002080 .* psize 0 in [0-9a-f]{512} out [0-9a-f]{512}$' "no size: 256 bytes"
want 1 ' alloc .* class 0000fff0 status 22 ' "a refused class"
want 1 ' ctrl obj 00000001 cmd 00801401 .* ptr 8 0{20} 5a5a5a0{14}$' "what a pointer names, up to the end of the page"
want 1 ' ctrl obj 00000001 cmd 00801401 .* ptr 8 5a5a5a0{14} =$' "and = when it stays"
want 1 ' cmd 20800111 size 0 status 0 took [0-9.]+ in - out -$' "a control without parameters"
want 1 ' cmd 00000bad size 4 status e000000e ' "a failed ioctl, with its error number"
want 1 ' cmd 20809999 size 70000 .* in 0{131072} out 0{131072}$' "a long one is cut"
want 1 ' nr c8 size 64 rc 0 took [0-9.]+ on nvidiactl top 0{128} 070{126}$' "another ioctl"
want 3 ' cmd 20800142 size 4 status 0 took [0-9.]+ in 00000000 out 00410000$' "from a thread, a child and a second program"
want 1 ' free root c1d00001 parent c1d00001 old 00000001 status 0 ' "the free"
want 4 ' mark ' "the marks"
exit $bad
