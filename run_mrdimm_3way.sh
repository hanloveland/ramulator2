#!/usr/bin/env bash
# Run DDR5-MRDIMM on every per-workload baseline trace with the matched ncore config.
# MRDIMM now uses the SAME energy model as baseline (DRAM bg+cmd + on/off-board DQ);
# only the host-bus-2x timing differs. So it reports baseline-style labels.
#   docker exec gem5_kvm bash -lc 'cd /home/mklee/sim_env/ramulator2_mrdimm && ./run_mrdimm_3way.sh'
set -u
BIN=./build/ramulator2
CFG=configuration/mrdimm_ncore_config.yaml
OUT=./mrdimm_3way_out
mkdir -p "$OUT"
CSV="$OUT/mrdimm_results.csv"
echo "workload,size,cycles,runtime_ns,E_total_nJ,P_total_W,bg_nJ,cmd_nJ,dq_nJ,bw_GBs" > "$CSV"

num() { grep -oP "$2"'\s*:\s*\K[0-9.eE+-]+' "$1" | head -1; }

order=(8K_COPY 128K_COPY 2M_COPY 8K_AXPY 128K_AXPY 2M_AXPY 8K_AXPBY 128K_AXPBY 2M_AXPBY \
       8K_AXPBYPCZ 128K_AXPBYPCZ 2M_AXPBYPCZ 8K_XMY 128K_XMY 2M_XMY 8K_DOT 128K_DOT 2M_DOT \
       8K_GEMV 32K_GEMV 128K_GEMV)

for key in "${order[@]}"; do
  T="./traces/workloads_mrdimm/mrdimm_${key}.txt"   # wide-rank 128B MRDIMM traces
  [ -f "$T" ] || { echo "MISSING $T"; continue; }
  size="${key%%_*}"; wl="${key#*_}"
  log="$OUT/mrdimm_${key}.log"
  sed "s#^\(\s*core0_trace:\).*#\1 \"${T}\"#" "$CFG" > "$OUT/${key}.yaml"
  echo "[run] $key ($(wc -l < "$T") lines)"
  "$BIN" -f "$OUT/${key}.yaml" > "$log" 2>&1

  cyc=$(num "$log" "Total simulation cycles")
  E=$(num "$log" "Total DRAM Energy \(nJ\)");  P=$(num "$log" "Total DRAM Power \(W\)")
  bg=$(num "$log" "DRAM Background Energy \(nJ\)")
  cmd=$(num "$log" "DRAM Command Energy \(nJ\)")
  dq=$(num "$log" "DRAM DQ Energy \(nJ\)")
  acc=$(num "$log" "Total Host Access")          # MRDIMM accesses (128B each)
  rt=$(awk -v e="$E" -v p="$P" 'BEGIN{printf (p>0)?"%.1f":"NA", e/p}')
  # True BW = accesses x 128B / runtime_ns (sim's printed BW hardcodes 64B -> 2x low for MRDIMM)
  bw=$(awk -v a="$acc" -v t="$rt" 'BEGIN{printf (t>0)?"%.2f":"NA", a*128/t}')
  echo "$wl,$size,$cyc,$rt,$E,$P,$bg,$cmd,$dq,$bw" >> "$CSV"
done
echo "DONE -> $CSV"
