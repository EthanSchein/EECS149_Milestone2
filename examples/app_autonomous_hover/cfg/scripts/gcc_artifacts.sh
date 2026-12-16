#!/bin/sh
# Re-run the exact Kbuild compile command of every app object (from its .o.cmd)
# inside the firmware build image, adding GCC's CFG / call-graph / stack dumps.
# Writes to cfg/gcc/. Also checks that the recompiled object's code is identical
# to the object linked into cf2.elf, so the graphs describe what flies.
# Usage (from the firmware root): sh examples/app_autonomous_hover/cfg/scripts/gcc_artifacts.sh
set -e
FW=$(cd "$(dirname "$0")/../../../.." && pwd)
docker run --rm -v "$FW":/module -w /module cf-arm-build:latest sh -c '
set -e
APP=examples/app_autonomous_hover
OUT=/module/$APP/cfg/gcc
rm -rf $OUT; mkdir -p $OUT/obj
for cmd in $(find $APP/src -name ".*.o.cmd" ! -name ".built-in.o.cmd" | sort); do
  line=$(sed -n "1s/^cmd_[^ ]* := //p" "$cmd")
  src=${line##* }
  base=$(basename "$src" .c)
  rel=${src#/module/$APP/src/}; tag=$(echo "${rel%.c}" | tr / _)
  orig=$(echo "$line" | sed -n "s/.* -o \([^ ]*\.o\) .*/\1/p")
  newcmd=$(echo "$line" | sed -e "s# -Wp,-MD,[^ ]*##" -e "s# -o [^ ]*\.o # -o $OUT/obj/$tag.o #")
  ( cd $OUT && eval "$newcmd -fdump-tree-cfg-graph-lineno=$OUT/$tag.cfg -fdump-tree-optimized-graph-lineno=$OUT/$tag.opt -fstack-usage -fcallgraph-info=su -dumpbase $tag" )
  a=$(arm-none-eabi-objdump -d --no-show-raw-insn "$orig" | sed 1,3d | md5sum | cut -c1-12)
  b=$(arm-none-eabi-objdump -d --no-show-raw-insn $OUT/obj/$tag.o | sed 1,3d | md5sum | cut -c1-12)
  [ "$a" = "$b" ] && echo "same-code $tag" || echo "DIFFERENT $tag ($a vs $b)"
done
arm-none-eabi-objdump -d -C $APP/build/cf2.elf > $OUT/cf2.elf.dis
arm-none-eabi-nm -S --size-sort -l $APP/build/cf2.elf > $OUT/cf2.elf.nm 2>/dev/null || arm-none-eabi-nm -S $APP/build/cf2.elf > $OUT/cf2.elf.nm
for o in $APP/src/*.o $APP/src/inspection/*.o; do case $o in *built-in.o) continue;; esac; echo "## $o"; arm-none-eabi-nm -u $o; done > $OUT/undefined_symbols.txt
'
