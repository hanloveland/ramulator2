#!/usr/bin/env python3
"""
Per-component Background / Command / DQ / NDP ENERGY and POWER for the
3-way comparison (Baseline / MRDIMM / DBX-N), per workload x size.

  Baseline, DBX-N : prior  ramulator2/run/energy_results/exp1_energy_breakdown.csv
  MRDIMM          : this    ramulator2_mrdimm/mrdimm_3way_out/mrdimm_results.csv

Per-component power = component_E / runtime, with runtime = Total_E / Total_Power
(so the component powers sum to the total power). Units: energy nJ, power W.

Column notes (all three use the SAME energy model: DRAM bg+cmd + on/off-board DQ):
  - DQ = socket(off-board)+on-board = 28.56 pJ/bit for all configs.
  - NDP = NDP-unit energy, DBX-N only. Baseline = 0; MRDIMM = 0 (no RCD/MDB/PMIC buffer
    power modeled). MRDIMM differs from Baseline only via host-bus-2x timing.
"""
import csv, os

HERE = os.path.dirname(os.path.abspath(__file__))
PRIOR = os.path.join(HERE, "..", "ramulator2", "run", "energy_results", "exp1_energy_breakdown.csv")
MRD   = os.path.join(HERE, "mrdimm_3way_out", "mrdimm_results.csv")

ORDER = [("COPY","8K"),("COPY","128K"),("COPY","2M"),
         ("AXPY","8K"),("AXPY","128K"),("AXPY","2M"),
         ("AXPBY","8K"),("AXPBY","128K"),("AXPBY","2M"),
         ("AXPBYPCZ","8K"),("AXPBYPCZ","128K"),("AXPBYPCZ","2M"),
         ("XMY","8K"),("XMY","128K"),("XMY","2M"),
         ("DOT","8K"),("DOT","128K"),("DOT","2M"),
         ("GEMV","8K"),("GEMV","32K"),("GEMV","128K")]

# prior breakdown -> {(wl,sz,cfg): {bg,cmd,dq,ndp,total,power}}
prior={}
for r in csv.DictReader(open(PRIOR)):
    if r["Config"] not in ("Baseline","DBX-N") or r["Background(nJ)"]=="N/A": continue
    prior[(r["Workload"],r["Size"],r["Config"])]=dict(
        bg=float(r["Background(nJ)"]), cmd=float(r["Command(nJ)"]),
        dq=float(r["DQ(nJ)"]), ndp=float(r["NDP(nJ)"]),
        total=float(r["Total(nJ)"]), power=float(r["Power(W)"]))

mrd={}
if os.path.exists(MRD):
    for r in csv.DictReader(open(MRD)):
        # MRDIMM uses the baseline energy model: DRAM bg+cmd + on/off-board DQ.
        # No buffer/NDP power modeled (same scope as baseline) -> NDP column = 0.
        mrd[(r["workload"],r["size"])]=dict(
            bg=float(r["bg_nJ"]), cmd=float(r["cmd_nJ"]), dq=float(r["dq_nJ"]), ndp=0.0,
            total=float(r["E_total_nJ"]), power=float(r["P_total_W"]))

def comp_powers(d):
    rt = d["total"]/d["power"]                # ns
    return {k: d[k]/rt for k in ("bg","cmd","dq","ndp")} | {"total":d["power"]}

# 4th bucket = NDP-unit energy (DBX-N only). Baseline=0, MRDIMM=0 (no buffer/NDP power
# modeled — same energy scope as baseline: DRAM bg+cmd + on/off-board DQ).
rows=[["workload","size","config",
       "bg_E_nJ","cmd_E_nJ","dq_E_nJ","ndp_E_nJ","total_E_nJ",
       "bg_P_W","cmd_P_W","dq_P_W","ndp_P_W","total_P_W"]]

def line(wl,sz,cfg,d):
    p=comp_powers(d)
    rows.append([wl,sz,cfg,f"{d['bg']:.6g}",f"{d['cmd']:.6g}",f"{d['dq']:.6g}",
                 f"{d['ndp']:.6g}",f"{d['total']:.6g}",
                 f"{p['bg']:.4g}",f"{p['cmd']:.4g}",f"{p['dq']:.4g}",f"{p['ndp']:.4g}",f"{p['total']:.4g}"])
    return p

# col4 = NDP (DBX-N only); Baseline=0, MRDIMM=0
H=(f"{'WL':<9}{'Sz':<5}{'Cfg':<9}|{'Bg_E':>11}{'Cmd_E':>11}{'DQ_E':>11}{'NDP_E':>11}{'Tot_E':>11} |"
   f"{'Bg_P':>7}{'Cmd_P':>7}{'DQ_P':>7}{'NDP_P':>7}{'Tot_P':>7}")
print(H); print("-"*len(H))
for wl,sz in ORDER:
    for cfg,src in (("Baseline",prior.get((wl,sz,"Baseline"))),
                    ("MRDIMM",  mrd.get((wl,sz))),
                    ("DBX-N",   prior.get((wl,sz,"DBX-N")))):
        if not src:
            print(f"{wl:<9}{sz:<5}{cfg:<9}| (n/a)"); continue
        p=line(wl,sz,cfg,src)
        print(f"{wl:<9}{sz:<5}{cfg:<9}|{src['bg']:>11.4g}{src['cmd']:>11.4g}{src['dq']:>11.4g}"
              f"{src['ndp']:>11.4g}{src['total']:>11.4g} |"
              f"{p['bg']:>7.2f}{p['cmd']:>7.2f}{p['dq']:>7.2f}{p['ndp']:>7.2f}{p['total']:>7.2f}")
    print()

outp=os.path.join(HERE,"breakdown_3way.csv")
with open(outp,"w",newline="") as f: csv.writer(f).writerows(rows)
print(f"CSV -> {outp}")
