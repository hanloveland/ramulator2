#!/usr/bin/env bash
# MRDIMM vs DDR5-RDIMM energy/power comparison across per-workload traces.
# Run INSIDE the gem5_kvm container after building (build/ramulator2).
#   docker exec gem5_kvm bash -lc 'cd /home/mklee/sim_env/ramulator2_mrdimm && ./run_mrdimm_eval.sh'
#
# Args: optional list of trace files; default = all traces/workloads/baseline_*.txt
#       EXCEPT baseline_128K_GEMV.txt (2.9 GB / 134M accesses — pass it explicitly to run).
set -u
BIN=./build/ramulator2
OUT=./mrdimm_eval_out
mkdir -p "$OUT"

if [ "$#" -gt 0 ]; then
  TRACES=("$@")
else
  TRACES=()
  for t in traces/workloads/baseline_*.txt; do
    [ "$(basename "$t")" = "baseline_128K_GEMV.txt" ] && continue   # too large for default
    TRACES+=("$t")
  done
fi

num() { grep -oP "$2"'\s*:\s*\K[0-9.eE+-]+' "$1" | head -1; }

printf "%-26s | %10s %10s %7s | %12s %12s %6s | %10s %10s\n" \
  "workload" "BW_rdimm" "BW_mrdimm" "BWx" "E_rdimm(nJ)" "E_mrdimm(nJ)" "Ex" "P_rdimm(W)" "P_mrdimm(W)"
printf '%s\n' "-------------------------------------------------------------------------------------------------------------------------"

CSV="$OUT/summary.csv"
echo "workload,bw_rdimm,bw_mrdimm,bw_speedup,E_rdimm_nJ,E_mrdimm_nJ,E_ratio,P_rdimm_W,P_mrdimm_W,P_ratio,mdb_nJ,mrcd_nJ,pmic_nJ" > "$CSV"

for T in "${TRACES[@]}"; do
  wl=$(basename "$T" .txt | sed 's/^baseline_//')
  rl="$OUT/${wl}_rdimm.log"; ml="$OUT/${wl}_mrdimm.log"

  sed "s#^\(\s*path:\).*#\1 ${T}#" configuration/ddr5_rdimm_config.yaml > "$OUT/${wl}_rdimm.yaml"
  sed "s#^\(\s*path:\).*#\1 ${T}#" configuration/mrdimm_config.yaml      > "$OUT/${wl}_mrdimm.yaml"
  "$BIN" -f "$OUT/${wl}_rdimm.yaml"  > "$rl" 2>&1
  "$BIN" -f "$OUT/${wl}_mrdimm.yaml" > "$ml" 2>&1

  bw_r=$(num "$rl" "Total Bandwidth");          bw_m=$(num "$ml" "Total Bandwidth")
  e_r=$(num "$rl" "Total DRAM Energy \(nJ\)");   e_m=$(num "$ml" "Total DIMM Energy \(nJ\)")
  p_r=$(num "$rl" "Total DRAM Power \(W\)");     p_m=$(num "$ml" "Total DIMM Power \(W\)")
  mdb=$(num "$ml" "MDB Buffer Energy \(nJ\)");   mrcd=$(num "$ml" "MRCD Energy \(nJ\)"); pmic=$(num "$ml" "PMIC Loss Energy \(nJ\)")

  bwx=$(awk -v a="$bw_m" -v b="$bw_r" 'BEGIN{printf (b>0)?"%.2f":"NA",a/b}')
  ex=$(awk  -v a="$e_m"  -v b="$e_r"  'BEGIN{printf (b>0)?"%.2f":"NA",a/b}')
  printf "%-26s | %10s %10s %7s | %12s %12s %6s | %10s %10s\n" "$wl" "$bw_r" "$bw_m" "$bwx" "$e_r" "$e_m" "$ex" "$p_r" "$p_m"
  pr=$(awk -v a="$p_m" -v b="$p_r" 'BEGIN{printf (b>0)?"%.2f":"NA",a/b}')
  echo "$wl,$bw_r,$bw_m,$bwx,$e_r,$e_m,$ex,$p_r,$p_m,$pr,$mdb,$mrcd,$pmic" >> "$CSV"
done
echo
echo "Per-run logs + CSV in $OUT/  (summary.csv)"
