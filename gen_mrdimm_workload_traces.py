#!/usr/bin/env python3
"""
Generate per-workload MRDIMM traces by reusing the *baseline* (non-NDP, plain host
LD/ST) path of ndp_workload_trace_generator_parallel.py.

MRDIMM is plain DRAM (no NDP), so its trace == the generator's "baseline" normal
trace. These same files feed BOTH the DDR5-RDIMM baseline and the DDR5-MRDIMM
configs (only the DRAM standard differs).

Output: traces/workloads/baseline_<size>_<workload>.txt  (LD/ST 0x<addr>, hex)
Address scheme: RoBaCoRaCh — must match AddrMapper in the .yaml configs.
"""
import os

import ndp_workload_trace_generator_parallel as g

# Match the ramulator AddrMapper in configuration/{mrdimm,ddr5_rdimm}_config.yaml.
g.NORMAL_ADDRESS_SCHEME = "RoBaCoRaCh"

OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "traces", "workloads")

# Same workload/size matrix as the generator's Exp1 baseline.
BLAS_WORKLOADS = ["COPY", "AXPY", "AXPBY", "AXPBYPCZ", "XMY", "DOT"]
BLAS_SIZES = ["8K", "128K", "2M"]
GEMV_SIZES = ["8K", "32K", "128K"]


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    tasks = [(wl, sz) for wl in BLAS_WORKLOADS for sz in BLAS_SIZES]
    tasks += [("GEMV", sz) for sz in GEMV_SIZES]
    for wl, sz in tasks:
        # baseline: pch=False, is_ndp_ops=False, scaling_factor=1, num_dimm=1
        g.generate_trace(wl, sz, OUT_DIR, pch=False, is_ndp_ops=False,
                         scaling_factor=1, num_dimm=1)
    print(f"\nGenerated {len(tasks)} workload traces in {OUT_DIR}")


if __name__ == "__main__":
    main()
