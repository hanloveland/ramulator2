#!/usr/bin/env python3
"""
Exp3 GEMV DIMM-scaling test/verify/compare: DBX-DIMM vs AsyncDIMM (D1..D16).

For each (system, size, dimm) it:
  1. Locates the exp3 GEMV trace (D1 has no _dN suffix).
  2. Emits a YAML config (channel = 2 x dimm; trace_core NDP/NMA path).
  3. Runs ./ramulator2 -f <config> (LD_LIBRARY_PATH=. for libramulator.so).
  4. Verifies: exit 0, no error/terminate, channels == 2*dimm.
  5. Parses memory_system_cycles, avg_host_read_latency, read/write counts.

Then prints a DBX-vs-AsyncDIMM comparison table per size and writes a CSV.

Usage:
  python3 compare_exp3_gemv.py                         # all sizes, all DIMMs, both systems
  python3 compare_exp3_gemv.py --sizes 8K 32K --dimms 1 4 16
  python3 compare_exp3_gemv.py -o results_exp3_gemv    # output dir for configs/logs/csv
  python3 compare_exp3_gemv.py -j 4                     # parallel runs

Run from the ramulator2 project root (where ./ramulator2 and libramulator.so live).
"""
import argparse
import csv
import os
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

RAMULATOR_DIR = Path(__file__).resolve().parent
EXP3 = "generated_traces_p/exp3_scaling_dimm"

# Measurement mode: the NDP/NMA trace is fed through the FRONTEND (core0_trace)
# with core0_is_ndp_trace=true, so the frontend blocks until is_ndp_finished()
# (full NDP/NMA execution) before the sim ends. memory_system_cycles then equals
# the NDP/NMA execution time. (The trace_core path measures only host drain time
# and converges to a host-bound floor at high DIMM counts — wrong for scaling.)
MAX_INST = 500000000

# ---------------------------------------------------------------------------
# Config templates (cloned from the verified asyncdimm_config / dbxdimm_ndp_test)
# ---------------------------------------------------------------------------
DBX_TEMPLATE = """Frontend:
  impl: LoadStoreNCoreTrace
  clock_ratio: 1
  num_cores: 1
  debug_mode: false
  max_inst: {max_inst}
  core0_trace: "{trace_path}"
  core0_mshr_size: 32
  core0_is_ndp_trace: true
  core0_repeat: 1
  Translation:
    impl: NoTranslation
    max_addr: 2147483648
MemorySystem:
  impl: ndpDRAM
  clock_ratio: 1
  trace_core_enable: false
  trace_ndp_type: false
  trace_core_mshr_size: 32
  trace_path: "{trace_path}"
  DRAM:
    impl: DDR5-pCH
    org:
      preset: DDR5_16Gb_DBX_x4
      channel: {channel}
      pseudochannel: 4
      rank: 1
      dq: 4
      real_dq: 4
      io_boost: 1
    timing:
      preset: DDR5_4800B
    RFM:
      BRC: 0
    drampower_enable: true
    power_debug: false
    use_db_fetch: true
    ndp_inst_slot: 8
    voltage:
      preset: Default
    current:
      preset: DDR5_4800x4
  Controller:
    impl: ndpDRAMCtrl
    Scheduler:
      impl: NDPFRFCFS
    RefreshManager:
      impl: DR5CHAllBank
    RowPolicy:
      impl: ClosedRowPolicyPch
      cap: 128
    plugins:
    adaptive_row_cap: 8
    ndp_wr_max_age: 256
    ndp_wr_mode_min_time: 128
    dram_rd_mode_min_time: 128
    abs_ndp_high_threshold: 0.25
    ndp_read_high_threshold: 0.125
    ndp_write_high_threshold: 0.125
    ndp_read_low_threshold: 0
    ndp_write_low_threshold: 0
    ndp_req_per_bank: 1
    m_ndp_row_hit_low_cap: 1
    pre_rw_per_token: 1
    target_ndp_ratio: 2
    prefetch_buffer_size: 8
  AddrMapper:
    impl: RoRaBkBgCoPcCh
"""

ASYNC_TEMPLATE = """Frontend:
  impl: LoadStoreNCoreTrace
  clock_ratio: 1
  num_cores: 1
  debug_mode: false
  max_inst: {max_inst}
  core0_trace: "{trace_path}"
  core0_mshr_size: 32
  core0_is_ndp_trace: true
  core0_repeat: 1
  Translation:
    impl: NoTranslation
    max_addr: 2147483648
MemorySystem:
  impl: AsyncDIMM
  clock_ratio: 1
  debug_fsm_sync: false
  debug_mode: false
  concurrent_mode_enable: true
  hn_cmd_service_interval: 16
  hn_cmd_service_quota: 4
  hn_req_continuous_cap: 8
  trace_core_enable: false
  trace_nma_type: false
  trace_core_mshr_size: 32
  trace_repeat: 0
  trace_path: "{trace_path}"
  DRAM:
    impl: DDR5-AsyncDIMM
    org:
      preset: DDR5_16Gb_x4
      channel: {channel}
      rank: 4
      dq: 4
    timing:
      preset: DDR5_4800B
    RFM:
      BRC: 0
    drampower_enable: true
    voltage:
      preset: Default
    current:
      preset: DDR5_4800x4
  Controller:
    impl: AsyncDIMMHost
    Scheduler:
      impl: FRFCFS
    RefreshManager:
      impl: AllBank
    RowPolicy:
      impl: ClosedRowPolicy
      cap: 128
    plugins:
    adaptive_row_cap: 8
  AddrMapper:
    impl: RoBaCoRaCh
"""

SYSTEMS = {
    # name: (subdir, prefix, suffix-builder, template)
    "dbx":   {"subdir": "pch_ndp",       "tmpl": DBX_TEMPLATE,
              "fname": lambda d, s: (f"pch_ndp_x4_{s}_GEMV.txt" if d == 1
                                     else f"pch_ndp_x4_d{d}_{s}_GEMV.txt")},
    "async": {"subdir": "asyncdimm_nma", "tmpl": ASYNC_TEMPLATE,
              "fname": lambda d, s: (f"asyncdimm_nma_{s}_GEMV.txt" if d == 1
                                     else f"asyncdimm_nma_d{d}_{s}_GEMV.txt")},
}


def trace_rel_path(system, dimm, size):
    info = SYSTEMS[system]
    return f"{EXP3}/{info['subdir']}/{info['fname'](dimm, size)}"


def parse_metrics(text):
    def grab(pat, cast=int, default=None):
        m = re.search(pat, text)
        return cast(m.group(1)) if m else default
    return {
        "channels":   grab(r"# of Channels\s*:\s*(\d+)"),
        "mem_cycles": grab(r"memory_system_cycles:\s*(\d+)"),
        "avg_lat":    grab(r"avg_host_read_latency:\s*([\d.]+)", float),
        "reads":      grab(r"total_num_read_requests:\s*(\d+)"),
        "writes":     grab(r"total_num_write_requests:\s*(\d+)"),
    }


def run_one(system, size, dimm, outdir, binary, timeout):
    channel = 2 * dimm
    trace_rel = trace_rel_path(system, dimm, size)
    trace_abs = RAMULATOR_DIR / trace_rel
    tag = f"{system}_{size}_d{dimm}"
    log_path = outdir / f"{tag}.log"
    cfg_path = outdir / f"{tag}.yaml"

    result = {"system": system, "size": size, "dimm": dimm, "channel_cfg": channel,
              "status": "PENDING", "channels": None, "mem_cycles": None,
              "avg_lat": None, "reads": None, "writes": None, "note": ""}

    if not trace_abs.is_file():
        result["status"] = "MISSING_TRACE"
        result["note"] = str(trace_rel)
        return result

    cfg = SYSTEMS[system]["tmpl"].format(
        max_inst=MAX_INST, trace_path=trace_rel, channel=channel)
    cfg_path.write_text(cfg)

    env = dict(os.environ)
    env["LD_LIBRARY_PATH"] = f".:{env.get('LD_LIBRARY_PATH', '')}"
    try:
        proc = subprocess.run([binary, "-f", str(cfg_path)],
                              cwd=str(RAMULATOR_DIR), env=env,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              timeout=timeout)
    except subprocess.TimeoutExpired:
        result["status"] = "TIMEOUT"
        return result

    out = proc.stdout.decode(errors="replace")
    log_path.write_text(out)

    m = parse_metrics(out)
    result.update(m)

    # ---- verification ----
    problems = []
    if proc.returncode != 0:
        problems.append(f"exit={proc.returncode}")
    if re.search(r"terminate called|Segmentation|what\(\):|\[error\]", out):
        problems.append("runtime-error")
    if m["channels"] is None:
        problems.append("no-config-banner")
    elif m["channels"] != channel:
        problems.append(f"channels={m['channels']}!={channel}")
    if m["mem_cycles"] is None:
        problems.append("no-mem-cycles")

    result["status"] = "OK" if not problems else "FAIL"
    result["note"] = ";".join(problems)
    return result


def main():
    ap = argparse.ArgumentParser(description="Exp3 GEMV DBX-vs-AsyncDIMM DIMM-scaling comparison")
    ap.add_argument("--sizes", nargs="+", default=["8K", "32K", "128K"])
    ap.add_argument("--dimms", nargs="+", type=int, default=[1, 2, 4, 8, 16])
    ap.add_argument("--systems", nargs="+", default=["dbx", "async"], choices=["dbx", "async"])
    ap.add_argument("-o", "--output", default="results_exp3_gemv", help="output dir (configs/logs/csv)")
    ap.add_argument("-j", "--jobs", type=int, default=1, help="parallel ramulator runs")
    ap.add_argument("--binary", default="./ramulator2")
    ap.add_argument("--timeout", type=int, default=600, help="per-run timeout (s)")
    args = ap.parse_args()

    outdir = (RAMULATOR_DIR / args.output)
    outdir.mkdir(parents=True, exist_ok=True)

    tasks = [(sys_, sz, d) for sz in args.sizes for d in args.dimms for sys_ in args.systems]
    print(f"== Exp3 GEMV scaling: {len(tasks)} runs "
          f"(systems={args.systems}, sizes={args.sizes}, dimms={args.dimms}, jobs={args.jobs}) ==")
    print(f"   output dir: {outdir}\n")

    results = {}
    def submit(t):
        return run_one(t[0], t[1], t[2], outdir, args.binary, args.timeout)

    if args.jobs > 1:
        with ThreadPoolExecutor(max_workers=args.jobs) as ex:
            futs = {ex.submit(submit, t): t for t in tasks}
            for fut in as_completed(futs):
                r = fut.result()
                results[(r["system"], r["size"], r["dimm"])] = r
                print(f"   [{r['status']:>13}] {r['system']:>5} {r['size']:>4} d{r['dimm']:<2} "
                      f"ch={r['channels']} cycles={r['mem_cycles']} {r['note']}")
    else:
        for t in tasks:
            r = submit(t)
            results[(r["system"], r["size"], r["dimm"])] = r
            print(f"   [{r['status']:>13}] {r['system']:>5} {r['size']:>4} d{r['dimm']:<2} "
                  f"ch={r['channels']} cycles={r['mem_cycles']} {r['note']}")

    # ---- CSV ----
    csv_path = outdir / "exp3_gemv_compare.csv"
    with open(csv_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["system", "size", "dimm", "channel_cfg", "channels_seen",
                    "status", "mem_cycles", "avg_host_read_latency", "reads", "writes", "note"])
        for sz in args.sizes:
            for d in args.dimms:
                for sys_ in args.systems:
                    r = results.get((sys_, sz, d))
                    if r:
                        w.writerow([r["system"], r["size"], r["dimm"], r["channel_cfg"],
                                    r["channels"], r["status"], r["mem_cycles"],
                                    r["avg_lat"], r["reads"], r["writes"], r["note"]])

    # ---- comparison table (only if both systems requested) ----
    both = "dbx" in args.systems and "async" in args.systems
    print("\n" + "=" * 78)
    print(" Exp3 GEMV — memory_system_cycles (lower = faster)")
    print("=" * 78)
    for sz in args.sizes:
        print(f"\n GEMV {sz}")
        if both:
            print(f"   {'DIMM':>4} {'ch':>3} | {'DBX cycles':>12} {'Async cycles':>13} "
                  f"| {'Async/DBX':>9} | {'DBX d1/dN':>9} {'Asyncd1/dN':>10}")
            print("   " + "-" * 74)
            dbx1 = results.get(("dbx", sz, args.dimms[0]), {}).get("mem_cycles")
            asy1 = results.get(("async", sz, args.dimms[0]), {}).get("mem_cycles")
            for d in args.dimms:
                rd = results.get(("dbx", sz, d), {})
                ra = results.get(("async", sz, d), {})
                cd, ca = rd.get("mem_cycles"), ra.get("mem_cycles")
                ratio = f"{ca/cd:.3f}" if (cd and ca) else "-"
                sd = f"{dbx1/cd:.2f}x" if (cd and dbx1) else "-"
                sa = f"{asy1/ca:.2f}x" if (ca and asy1) else "-"
                print(f"   {d:>4} {2*d:>3} | {str(cd):>12} {str(ca):>13} "
                      f"| {ratio:>9} | {sd:>9} {sa:>10}")
        else:
            sys_ = args.systems[0]
            base = results.get((sys_, sz, args.dimms[0]), {}).get("mem_cycles")
            print(f"   {'DIMM':>4} {'ch':>3} | {'cycles':>12} | {'speedup d1/dN':>13}")
            print("   " + "-" * 40)
            for d in args.dimms:
                r = results.get((sys_, sz, d), {})
                c = r.get("mem_cycles")
                sp = f"{base/c:.2f}x" if (c and base) else "-"
                print(f"   {d:>4} {2*d:>3} | {str(c):>12} | {sp:>13}")

    # ---- verification summary ----
    n_ok = sum(1 for r in results.values() if r["status"] == "OK")
    fails = [r for r in results.values() if r["status"] != "OK"]
    print("\n" + "=" * 78)
    print(f" VERIFY: {n_ok}/{len(results)} runs OK")
    for r in fails:
        print(f"   FAIL: {r['system']} {r['size']} d{r['dimm']} -> {r['status']} ({r['note']})")
    print(f"\n CSV : {csv_path}")
    print(f" logs: {outdir}/<system>_<size>_d<N>.log")
    print("=" * 78)
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
