#!/usr/bin/env python3
"""
Trace generator for the TFF-MRDIMM energy/power evaluation.

Produces LoadStoreTrace-format traces ("LD <addr>" / "ST <addr>", byte address)
that are used *identically* by both the DDR5-RDIMM baseline and the DDR5-MRDIMM
configs, so the only variable in the comparison is the DRAM standard.

Workloads:
  - stream : sequential cacheline walk (bandwidth-bound; exposes the MRDIMM 2x bus)
  - random : uniform-random cacheline accesses (latency-bound)
Each at a configurable read/write ratio (default R8W2 = 80% LD / 20% ST).

Address space is sized to the modeled device capacity and every address is
64B-aligned (one cacheline = the DDR5 x4 transaction granularity:
internal_prefetch(16) * channel_width(32b)/8 = 64 B).
"""
import os
import random

CACHELINE = 64                     # transaction granularity (bytes)
# DDR5_16Gb_x4, channel:2, rank:4  -> keep traces well inside Translation max_addr (2 GiB).
ADDR_SPAN = 1 << 30                # 1 GiB working set
NUM_LINES_STREAM = 500_000
NUM_LINES_RANDOM = 200_000
RD_FRAC = 0.8                      # R8W2
SEED = 1234
OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "traces")


def _op(rng):
    return "LD" if rng.random() < RD_FRAC else "ST"


def gen_stream(path, n):
    rng = random.Random(SEED)
    nlines = ADDR_SPAN // CACHELINE
    with open(path, "w") as f:
        for i in range(n):
            addr = (i % nlines) * CACHELINE          # sequential cacheline walk
            f.write(f"{_op(rng)} {addr}\n")


def gen_random(path, n):
    rng = random.Random(SEED + 1)
    nlines = ADDR_SPAN // CACHELINE
    with open(path, "w") as f:
        for _ in range(n):
            addr = rng.randrange(nlines) * CACHELINE  # 64B-aligned random
            f.write(f"{_op(rng)} {addr}\n")


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    stream_path = os.path.join(OUT_DIR, "stream_R8W2.trace")
    random_path = os.path.join(OUT_DIR, "random_R8W2.trace")
    gen_stream(stream_path, NUM_LINES_STREAM)
    gen_random(random_path, NUM_LINES_RANDOM)
    print(f"wrote {stream_path}  ({NUM_LINES_STREAM} lines)")
    print(f"wrote {random_path}  ({NUM_LINES_RANDOM} lines)")


if __name__ == "__main__":
    main()
