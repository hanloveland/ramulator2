#!/usr/bin/env python3
"""
Transform a baseline (LRDIMM, 4-rank, 64B) trace into a wide-rank-pair MRDIMM
(2-pair, 128B) trace.

Wide-rank model: baseline's 4 ranks fuse into 2 pairs; pair P = {rank 2P, rank 2P+1}.
One MRDIMM access reads 128B from a pair = the two 64B halves that baseline read as
two separate accesses to rank 2P and 2P+1 at the same (ch,bg,bank,row,col).

Per access we:
  1. decode baseline byte addr  (RoBaCoRaCh, gran 64B, rank=4 -> 2 bits)
  2. re-encode to MRDIMM addr    (RoBaCoRaCh, gran 128B, pair=rank//2 -> 1 bit)
  3. toggle-merge: the two halves of one pair-line map to the SAME MRDIMM addr;
     emit on the 1st occurrence, skip the 2nd (a `pending` set toggles per addr,
     which also handles re-reads correctly: N reads of a line -> ceil(N/2) accesses).

Both schemes must match the ramulator AddrMapper (RoBaCoRaCh). Org assumed:
  baseline : ch=2(1b) rank=4(2b) col=128(7b) bg=8(3b) bank=4(2b) row=65536(16b), 64B
  MRDIMM   : ch=2(1b) pair=2(1b) col=128(7b) bg=8(3b) bank=4(2b) row=65536(16b), 128B
"""
import os, glob

GR_BASE = 6   # log2(64B)
GR_MRD  = 7   # log2(128B)
CH_B, RK_B, CO_B, BG_B, BK_B, RO_B = 1, 2, 7, 3, 2, 16   # baseline field widths

def decode_base(addr):
    t = addr >> GR_BASE
    ch   =  t & ((1 << CH_B) - 1)
    rank = (t >> CH_B) & ((1 << RK_B) - 1)
    col  = (t >> (CH_B + RK_B)) & ((1 << CO_B) - 1)
    bg   = (t >> (CH_B + RK_B + CO_B)) & ((1 << BG_B) - 1)
    bank = (t >> (CH_B + RK_B + CO_B + BG_B)) & ((1 << BK_B) - 1)
    row  = (t >> (CH_B + RK_B + CO_B + BG_B + BK_B)) & ((1 << RO_B) - 1)
    return ch, rank, col, bg, bank, row

def encode_mrd(ch, pair, col, bg, bank, row):
    # RoBaCoRaCh, rank field = 1 bit (pair), then << GR_MRD (128B)
    t = (ch
         | (pair << CH_B)
         | (col  << (CH_B + 1))
         | (bg   << (CH_B + 1 + CO_B))
         | (bank << (CH_B + 1 + CO_B + BG_B))
         | (row  << (CH_B + 1 + CO_B + BG_B + BK_B)))
    return t << GR_MRD

def transform(in_path, out_path):
    pending = set()          # MRDIMM addrs awaiting their 2nd half (toggle)
    n_in = n_out = 0
    with open(in_path) as fi, open(out_path, "w") as fo:
        for line in fi:
            p = line.split()
            if len(p) != 2:
                continue
            op, a = p[0], int(p[1], 16) if p[1].lower().startswith("0x") else int(p[1])
            n_in += 1
            ch, rank, col, bg, bank, row = decode_base(a)
            maddr = encode_mrd(ch, rank >> 1, col, bg, bank, row)
            key = (op, maddr)            # keep LD/ST streams independent
            if key in pending:
                pending.discard(key)     # 2nd half -> already emitted, skip
            else:
                pending.add(key)
                fo.write(f"{op} 0x{maddr:016X}\n")
                n_out += 1
    return n_in, n_out

def main():
    src = os.path.join(os.path.dirname(os.path.abspath(__file__)), "traces", "workloads")
    dst = os.path.join(os.path.dirname(os.path.abspath(__file__)), "traces", "workloads_mrdimm")
    os.makedirs(dst, exist_ok=True)
    for f in sorted(glob.glob(os.path.join(src, "baseline_*.txt"))):
        out = os.path.join(dst, os.path.basename(f).replace("baseline_", "mrdimm_"))
        ni, no = transform(f, out)
        print(f"{os.path.basename(f):28s} {ni:>10} -> {no:>10}  ({100*no/ni:.1f}%)")

if __name__ == "__main__":
    main()
