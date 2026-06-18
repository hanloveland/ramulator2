#!/usr/bin/env python3
"""
Merge prior-session Baseline + DBX-N (NDP) data with the new MRDIMM results into a
single runtime / energy / power comparison table (per workload x size).

  prior  : ramulator2/run/energy_results/exp1_total_energy.csv  (Baseline, DBX-N)
  mrdimm : ramulator2_mrdimm/mrdimm_3way_out/mrdimm_results.csv

Runtime is the simulated time = Total_nJ / Total_Power_W (exact: P = E/(cycles*tCK)),
applied identically to all three configs.
"""
import csv, os

HERE = os.path.dirname(os.path.abspath(__file__))
PRIOR = os.path.join(HERE, "..", "ramulator2", "run", "energy_results", "exp1_total_energy.csv")
MRD   = os.path.join(HERE, "mrdimm_3way_out", "mrdimm_results.csv")

ORDER = [("COPY","8K"),("COPY","128K"),("COPY","2M"),
         ("AXPY","8K"),("AXPY","128K"),("AXPY","2M"),
         ("AXPBY","8K"),("AXPBY","128K"),("AXPBY","2M"),
         ("AXPBYPCZ","8K"),("AXPBYPCZ","128K"),("AXPBYPCZ","2M"),
         ("XMY","8K"),("XMY","128K"),("XMY","2M"),
         ("DOT","8K"),("DOT","128K"),("DOT","2M"),
         ("GEMV","8K"),("GEMV","32K"),("GEMV","128K")]

prior={}
for r in csv.DictReader(open(PRIOR)):
    if r["Baseline_Total(nJ)"]=="N/A": continue
    prior[(r["Workload"],r["Size"])]=r

mrd={}
if os.path.exists(MRD):
    for r in csv.DictReader(open(MRD)):
        mrd[(r["workload"],r["size"])]=r

def g(d,k):
    try: return float(d[k])
    except: return None

hdr=(f"{'Workload':<9}{'Size':<6}| {'Base_t(ns)':>12}{'MRD_t(ns)':>12}{'DBXN_t(ns)':>12} {'MRDx':>5}{'DBXNx':>6} | "
     f"{'Base_E(nJ)':>12}{'MRD_E(nJ)':>12}{'DBXN_E(nJ)':>12} {'MRDx':>5}{'DBXNx':>6} | "
     f"{'Base_P':>7}{'MRD_P':>7}{'DBXN_P':>7}")
print(hdr); print("-"*len(hdr))
csv_rows=[["workload","size",
           "base_runtime_ns","mrdimm_runtime_ns","dbxn_runtime_ns","mrdimm_speedup","dbxn_speedup",
           "base_E_nJ","mrdimm_E_nJ","dbxn_E_nJ","mrdimm_E_ratio","dbxn_E_ratio",
           "base_P_W","mrdimm_P_W","dbxn_P_W"]]
for wl,sz in ORDER:
    p=prior.get((wl,sz)); m=mrd.get((wl,sz))
    if not p: continue
    bE,bP=float(p["Baseline_Total(nJ)"]),float(p["Baseline_Power(W)"]); bt=bE/bP
    dE,dP=float(p["DBX-N_Total(nJ)"]),float(p["DBX-N_Power(W)"]);        dt=dE/dP
    if m:
        mE,mP=g(m,"E_total_nJ"),g(m,"P_total_W"); mt=mE/mP
    else:
        mE=mP=mt=None
    def r(x): return "n/a" if x is None else f"{x:.4g}"
    def sp(base,x): return "n/a" if x in (None,0) else f"{base/x:.2f}"
    def ra(x,base): return "n/a" if x is None else f"{x/base:.2f}"
    print(f"{wl:<9}{sz:<6}| {bt:>12.1f}{(mt if mt else 0):>12.1f}{dt:>12.1f} {sp(bt,mt):>5}{sp(bt,dt):>6} | "
          f"{bE:>12.4g}{(mE if mE else 0):>12.4g}{dE:>12.4g} {ra(mE,bE):>5}{ra(dE,bE):>6} | "
          f"{bP:>7.2f}{(mP if mP else 0):>7.2f}{dP:>7.2f}")
    csv_rows.append([wl,sz,f"{bt:.1f}",r(mt),f"{dt:.1f}",sp(bt,mt),sp(bt,dt),
                     f"{bE:.6g}",r(mE),f"{dE:.6g}",ra(mE,bE),ra(dE,bE),
                     f"{bP:.4g}",r(mP),f"{dP:.4g}"])

outp=os.path.join(HERE,"comparison_3way.csv")
with open(outp,"w",newline="") as f: csv.writer(f).writerows(csv_rows)
print(f"\nCSV -> {outp}")
