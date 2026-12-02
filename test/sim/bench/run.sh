#!/bin/sh
# Benchmarks for the firmware-in-the-loop simulator.
# Usage (from the repository root): sh test/sim/bench/run.sh <bench> [<bench> ...]
# Benches: line square circle_pairs hexagon circle_exit circles crossing avoid all
# Environment: SIM (simulator binary, default test/sim/robot_sim), JOBS (parallel runs, default 4),
#              CMD (parameter line applied before each run, e.g. "kp 14;vmax 90").
D=$(dirname "$0")/..
SIM=${SIM:-$D/robot_sim}
JOBS=${JOBS:-4}
T=$D/tracks
DEV="python3 $D/tools/line_deviation.py"
VARIANTS="N=0 TAU=0.15 SDLY=0.015 WSKEW=0.03 VMAXS=1000 TAU=0.08 TAU=0.12 SDLY=0.006 SDLY=0.011"
VARIANTS5="N=0 TAU=0.15 SDLY=0.011 WSKEW=0.03 VMAXS=1000"
export SIM CMD

summary() {  # NAME RESULTS_FILE
  n=$(wc -l < "$2"); ok=$(awk '$1==1' "$2" | wc -l)
  echo "$1: $ok/$n passed"
  awk '$1==0 {print "   failed:", $2, $3}' "$2" | head -10
}
bench_end() {  # NAME TMAX  (track list on stdin: "track endx")
  L=$(mktemp); R=$(mktemp); : > "$L"
  while read -r t e; do for v in $VARS; do echo "$t $e $v" >> "$L"; done; done
  xargs -P "$JOBS" -L 1 sh -c 'r=$(env $2 TMAX='"$2"' TRK=$0 ENDX=$1 TRACE=/dev/null "$SIM" 2>/dev/null | grep "@@"); x=$(echo "$r" | sed "s/.* X=\([-0-9]*\).*/\1/"); ok=0; [ "${x:-0}" -ge "$1" ] && ok=1; echo "$ok $(basename $0 .txt) $2"' < "$L" > "$R"
  summary "$1" "$R"; rm -f "$L" "$R"
}

line() {
  VARS=$VARIANTS; printf '%s\n' "$T/pulse_u.txt 1570" "$T/pulse_d.txt 1570" "$T/zig90.txt 1540" "$T/zig65.txt 946" "$T/sin.txt 1120" | bench_end line 30
}
square() {
  VARS=$VARIANTS
  for s in 0.85 1.0 1.15; do e=$(python3 -c "print(int(3*190*$s+400))")
    for dy in -40 -20 0 20 40; do for m in u d; do echo "$T/sqc_${s}_${dy}_${m}.txt $e"; done; done; done | bench_end square 30
}
circle_pairs() {
  VARS=$VARIANTS
  for s in 0.85 1.0 1.15; do e=$(python3 -c "print(int(4*113*$s+400))")
    for g in t o; do echo "$T/c5_${s}_${g}.txt $e"; done; done | bench_end circle_pairs 30
}
hexagon() {
  VARS=$VARIANTS5; while read -r t e; do echo "$T/$t.txt $e"; done < "$T/hex_list.txt" | bench_end hexagon 15
}
circle_exit() {  # circle (lollipop) entered from the north; pass = the robot gets within 80 mm of the exit target
  ok=0; n=0; fail=""
  for t in "$T"/lp*.txt; do set -- $(cat "${t%.txt}.tgt"); tx=$1; ty=$2
    for v in $VARIANTS5; do n=$((n+1)); tr=$(mktemp)
      env $v TRK="$t" X0=0 Y0=350 TH0=-90 ENDX=99999 TMAX=12 TRACE="$tr" "$SIM" > /dev/null 2>&1
      m=$(awk -v x="$tx" -v y="$ty" 'BEGIN{m=1e9} {d=sqrt(($2-x)^2+($3-y)^2); if(d<m)m=d} END{printf "%d", m}' "$tr"); rm -f "$tr"
      if [ "$m" -lt 80 ]; then ok=$((ok+1)); else fail="$fail $(basename "$t" .txt)/$v"; fi
    done; done
  echo "circle_exit: $ok/$n passed"; [ -n "$fail" ] && echo "   failed:$fail"
}
circles() {  # touching-circle cluster; pass = end reached AND the sensor bar stays within 15 mm of the line
  ok=0; n=0; fail=""
  for lhw in 8 10; do
    for t in c5r96 c5r105 c5r113 c5_1.15_t c5_1.0_o c5m96 c5m113 c5m_1.0_o; do
      r=$(echo "$t" | sed -n 's/^c5[rm]\([0-9]*\)$/\1/p'); [ -z "$r" ] && r=$(python3 -c "print(int(113*float('$t'.split('_')[1])))")
      for v in "N=0" "SDLY=0.015" "TAU=0.15" "WSKEW=0.03" "X0=-700" "X0=-700 SDLY=0.015"; do
        n=$((n+1)); e=$((4*r+400)); tr=$(mktemp)
        x=$(env $v LHW=$lhw TRK="$T/$t.txt" ENDX=$e TMAX=15 TRACE="$tr" "$SIM" 2>/dev/null | grep "@@" | sed "s/.* X=\([-0-9]*\).*/\1/")
        md=$($DEV "$T/$t.txt" "$tr" -30 $((4*r+30)) | sed 's/maxdev=\([0-9]*\).*/\1/'); rm -f "$tr"
        if [ "${x:-0}" -ge "$e" ] && [ "$md" -le 15 ]; then ok=$((ok+1)); else fail="$fail L$lhw/$t/$(echo $v | tr ' ' '+')"; fi
      done; done; done
  echo "circles: $ok/$n passed"; [ -n "$fail" ] && echo "   failed:$fail" | cut -c1-400
}
crossing() {  # self-crossing loop; pass = end reached AND the sensor bar went round the loop
  ok=0; n=0
  for lhw in 8 10; do for t in "$T"/xl_*.txt; do set -- $(cat "${t%.txt}.tgt"); cx=$1; cy=$2; x0=$3; y0=$4; h0=$5; ex=$6
    for v in N=0 SDLY=0.015 TAU=0.15 WSKEW=0.03 VMAXS=1000; do n=$((n+1)); tr=$(mktemp)
      x=$(env LHW=$lhw $v TRK="$t" X0=$x0 Y0=$y0 TH0=$h0 ENDX=$ex TMAX=20 TRACE="$tr" "$SIM" 2>/dev/null | grep "@@" | sed "s/.* X=\([-0-9]*\).*/\1/")
      l=$(awk -v x="$cx" -v y="$cy" 'BEGIN{m=1e9} {bx=$2+115*cos($4/57.2958); by=$3+115*sin($4/57.2958); d=sqrt((bx-x)^2+(by-y)^2); if(d<m)m=d} END{printf "%d", m}' "$tr"); rm -f "$tr"
      [ "${x:-0}" -ge "$ex" ] && [ "$l" -lt 40 ] && ok=$((ok+1))
    done; done; done
  echo "crossing: $ok/$n passed"
}
avoid() {  # brick on a straight line, placed along and across the line; prints avoidance time and contact samples
  for ori in along across; do
    if [ $ori = along ]; then len=205; wid=95; else len=95; wid=205; fi
    for v in "N=0" "TAU=0.15" "TAU=0.08" "SDLY=0.015" "WSKEW=0.03" "VMAXS=1000"; do for sp in "sp 58;vmax 70" "sp 80;vmax 100"; do
      out=$(env $v CMD="$CMD;$sp" TRK="$T/straight.txt" OBX=1200 OBL=$len OBW=$wid OBY=0 ENDX=2600 TMAX=14 TRACE=/dev/null DUMP=1 "$SIM" 2>&1)
      echo "$out" | awk -v n="$ori|$v|$sp" '$3=="mm" && NF>=5 && length($1)==1 {if($1=="O"&&!a)a=$4; if($1=="o"&&!b)b=$4} /@@/{c=$0; sub(/.*contact=/,"",c); sub(/ .*/,"",c)} END{printf "avoid %-34s time=%5.2fs contact=%s\n", n, (b?b-a:-1), c}'
    done; done; done
}

[ -x "$SIM" ] || { echo "simulator not found: $SIM (build it first, see test/sim/README.md)"; exit 1; }
[ $# -eq 0 ] && set -- all
for b in "$@"; do
  case $b in
    all) line; square; circle_pairs; hexagon; circle_exit; circles; crossing; avoid;;
    line|square|circle_pairs|hexagon|circle_exit|circles|crossing|avoid) $b;;
    *) echo "unknown bench: $b"; exit 1;;
  esac
done
