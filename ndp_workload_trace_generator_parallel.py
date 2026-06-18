
import math
import os
import shutil
import random
from pathlib import Path

# 1 (x4), 2 (x8), 4 (x16)
DRAM_SCALING=1

# Default :  DRAM_SCALING=1
NUM_DIMM = 1
NUM_CHANNEL = int(2 * NUM_DIMM)
NUM_PSEUDOCHANNEL = 4

# Fixed total data size reference: 1 DIMM baseline
# input_size labels (8K, 32K, ...) represent per-PCH data for 1 DIMM.
# total_data = input_size_bytes × BASE_NUM_PCH_PER_DIMM
# When NUM_DIMM > 1, per-PCH data shrinks proportionally.
NUM_CH_PER_DIMM = 2
BASE_NUM_PCH_PER_DIMM = NUM_CH_PER_DIMM * NUM_PSEUDOCHANNEL  # 2 CH × 4 PCH = 8
NUM_RANK = 4 # Basline DRAM
NUM_BANKGROUP = 8
NUM_BANK = 4
NUM_ROW = 65536
NUM_COL = 128 # 1KB/8B    
NDP_ACC_GRA = 1 # Same with Normal Access
NUM_NORMAL_COL = 128 
# DBX Address Mapping 
CHANNEL_BITS    = int(math.log2(NUM_CHANNEL))                 # 2 Channel
PCHANNEL_BITS   = int(math.log2(NUM_PSEUDOCHANNEL))           # 4 Pseudo Channel  
RANK_BITS       = 0                                           # 1 Rank
BANKGROUP_BITS  = int(math.log2(NUM_BANKGROUP))               # 4 or 8 Bank Group  
BANK_BITS       = int(math.log2(NUM_BANK))                    # 4 Bank   
ROW_BITS        = int(math.log2(NUM_ROW))                     # 64K Row
COLUMN_BITS     = int(math.log2(NUM_COL))                     # 11 - 4 # 2K Column (1KB/8B=128)
BURST_SIZE      = 64                                          # Prefetch Size 64
GRANULARITY     = int(math.log2(BURST_SIZE))                  # 64B 

# Normal Addrss Mapping Not Change 
NORMAL_CHANNEL_BITS    = int(math.log2(NUM_CHANNEL))          # 2 Channel
NORMAL_RANK_BITS       = int(math.log2(NUM_RANK))             # 4 Rank
NORMAL_BANKGROUP_BITS  = int(math.log2(NUM_BANKGROUP))        # 8 Bank Group  
NORMAL_BANK_BITS       = int(math.log2(NUM_BANK))             # 4 Bank   
NORMAL_ROW_BITS        = int(math.log2(NUM_ROW))              # 64K Row
NORMAL_COLUMN_BITS     = int(math.log2(NUM_NORMAL_COL))       # 128 columns (log2(2048)-log2(prefetch=16)=7)
NORMAL_BURST_SIZE      = 64                                   # Prefetch Size 64
NORMAL_GRANULARITY     = int(math.log2(NORMAL_BURST_SIZE))    # 64B 

NORMAL_SCALE_FACTOR = 4 #  PCH per CH 

MAX_INST        = 1024 # 8K/8B
NDP_ROW         = 65535
# DRAM Spill: descriptor overflow → DRAM에 저장, HSNC가 prefetch
NDP_DESC_SPILL_ROW_BASE = 60000  # Reserved DRAM row for descriptor spill
NDP_DESC_SPILL_BG       = 0      # BG for descriptor spill region
PCH_DESC_BUFFER_SIZE    = 64     # On-chip pch_desc_buffer capacity

# DBX Addres Space 
# Host-side NDP Controller Address Space (BG,BK)
HSNU_CTR_REG_BK = 3
HSNU_CTR_REG_BG = 7
# Host-side NDP Access Information Buffer Address Space (BG,BK)
HSNU_CTR_BUF_BK = 3
HSNU_CTR_BUF_BG = 6
# DIMM-side NDP Contrller Address Space (BG,BK)
NDP_CTRL_BK     = 3
NDP_CTRL_BG     = 5
# Address Space of NDP Instruction Memory on NDP Unit  (BG,BK)
NDP_INS_MEM_BK  = 3 
NDP_INS_MEM_BG  = 4 
# Address Space of NDP Data Memory on NDP Unit  (BG,BK)
NDP_DAT0_MEM_BK = 3
NDP_DAT0_MEM_BG = 3 # BG0-BG3
NDP_DAT1_MEM_BK = -1 # Not Used when DRAM x4 
NDP_DAT1_MEM_BG = -1 # Not Used when DRAM x4 
NDP_DAT2_MEM_BK = -1 # Not Used when DRAM x4 
NDP_DAT2_MEM_BG = -1 # Not Used when DRAM x4 
NDP_DAT3_MEM_BK = -1 # Not Used when DRAM x4 
NDP_DAT3_MEM_BG = -1 # Not Used when DRAM x4 
NDP_TARGET_BK = 3    # To decoule host access and DRAM access

# NDPInst Wildcard: bit[42]=1 → match by id only, ignore bg/bk in matching
# Usage: inst(opcode, opsize, id, bg, bk, op1, op2, op3, wildcard=1)
NDP_INST_WILDCARD = 1

SPLIT_HIGH_BANK = False
LINEAR_ACCESS = False
GEN_BGCH = False
FIX_BANK=True
if SPLIT_HIGH_BANK:
    PCH_ADDRESS_SCHEME = "BhRoBlBgCoRaPcCH"
else:
    # PCH_ADDRESS_SCHEME = "RoCoBaBgRaPcCH"
    PCH_ADDRESS_SCHEME = "RoBaBgCoRaPcCH"
    # PCH_ADDRESS_SCHEME = "BaRoCoBgRaPcCH"
    # PCH_ADDRESS_SCHEME = "RoBaBgRaCoPcCH"
    
if SPLIT_HIGH_BANK:
    NORMAL_ADDRESS_SCHEME = "BhRoBlBgCoRaCh"
else:
    # NORMAL_ADDRESS_SCHEME = "RoCoBaRaCh"
    # NORMAL_ADDRESS_SCHEME = "RoBaRaCoCh"
    # NORMAL_ADDRESS_SCHEME = "RoRaCoBaCh"
    NORMAL_ADDRESS_SCHEME = "RoBaCoRaCh"

GEN_PCH_NORMAL_MODE = True

ndp_inst_opcode = {
    "LOAD"           :0,
    "LOAD_ADD"       :1,
    "LOAD_MUL"       :2,
    "ADD"            :3,
    "MUL"            :4,
    "V_RED"          :5,
    "S_RED"          :6,
    "MAC"            :7,
    "SCALE_ADD"      :8,
    "SUB_MUL_S_RED"  :9,
    "T_ADD"          :16,
    "T_MUL"          :17,
    "T_V_RED"        :18,
    "T_S_RED"        :19,
    "T_MAC"          :20,
    "T_MUL_REC"      :21,
    "WBD"            :32,
    "BARRIER"        :48,
    "EXIT"           :49,
    "SELF_EXEC_ON"   :50,
    "SELF_EXEC_OFF"  :51,
    "LOOP"           :52,
    "SET_BASE"       :53,
    "INC_BASE"       :54
}

ndp_acc_inst_opcode = {
    # Data access opcodes (mode applicable)
    "RD"         :0,
    "WR"         :1,
    # Control opcodes (mode not applicable)
    "BAR"        :2,
    "WAIT_RES"   :3,
    "LOOP_START" :4,   # Legacy (unused)
    "LOOP_END"   :5,   # Legacy (unused)
    "WAIT"       :6,
    "SET_BASE"   :8,   # NEW: base_reg[reg_idx] = base_value
    "INC_BASE"   :9,   # NEW: base_reg[reg_idx] += inc_value
    "SET_LOOP"   :10,  # NEW: loop_cnt_reg[cnt_reg_idx] = loop_count
    "LOOP"       :11,  # NEW: if loop_cnt_reg[cnt_reg_idx] > 0: cnt--, PC=jump_pc
    "DONE"       :15
}

input_size_byte_list = {
    "8K" :  8192,
    "32K":  32768,
    "128K": 131072,
    "512K": 524288,
    "2M": 2097152,
    "8M": 8388608
}

input_size_list = [
    "8K",
    "32K",
    "128K",
    "512K",
    "2M",
    "8M"
]

mat_input_size_byte_list = {
    "8K" :  8192,
    "16K":  16384,
    "32K": 32768,
    "64K": 65536,
    "128K": 131072,
}

mat_input_size_list = [
    "8K",
    "16K",
    "32K",
    "64K",
    "128K",
]

# =========================================================================
#  IVF (Inverted File) Scan — ANN search, L2 distance to inverted-list vectors
#  d_L2(x,y) = sum_i (x_i - y_i)^2   (squared L2, sqrt omitted)
#  IVF rule of thumb: nlist = sqrt(N), inverted list size = N/nlist = sqrt(N).
#  One inverted list is distributed across all DBX (PCH) units; 64 vectors/row.
# =========================================================================
ivf_dataset_list = ["1M", "10M", "100M", "1B"]
ivf_dataset_N = {
    "1M":   10**6,
    "10M":  10**7,
    "100M": 10**8,
    "1B":   10**9,
}
IVF_DIM             = 128   # vector dimensionality
IVF_VEC_BYTES       = 512   # 128 x FP32 (DRAM); NDP converts to FP16 (256B) on read
IVF_VECTORS_PER_ROW = 64    # vectors packed per DRAM row (per PV-group BG: {PVj,PVj+1} x 64 = 128 cols)
IVF_NUM_PV_GROUPS   = 4     # 8 partial vectors spread across 4 BG (2 PV per BG)
IVF_NPROBE          = 1     # inverted lists scanned (per-list unit reproduces design-doc loop counts)
IVF_NPROBE_EVAL     = 32    # nprobe for the Baseline/DBX_T eval traces (32 lists baked into one trace, no repeat)

# -------------------------------------------------------------------------
#  IVF FP16 variant — input vectors stored as FP16 in DRAM (vs FP32 above),
#  using the fused SUB_MUL_S_RED NDP instruction (sub → square → scalar-reduce).
#
#  Per inner-loop iteration (one full DRAM row per BG, 128 cols, opsize=127):
#    - SUB_MUL_S_RED on each of 4 BG: read X (list-vector slice) from DRAM,
#      subtract host-written query (VMA), square, then reduce every 4 FP16 → 1
#      → 32 partial-L2 per BG.
#    - SELF_EXEC: T_ADD tree across the 4 BG (BG0+BG1, BG2+BG3, then combine)
#      → 32 final-L2 per iteration.
#  Results accumulate in NMA data memory (VMA) across up to IVF_FP16_P_LOOP_MAX
#  iterations, then 4 batched WBD flush them (one per BG). The P_LOOP cap comes
#  from VMA budget: 4 input IPVs + 128 partial-L2 working set + 32 final-L2 per
#  iteration → at most 11 iterations buffered before write-back.
# -------------------------------------------------------------------------
IVF_FP16_VEC_BYTES        = 256   # 128 × FP16 (no FP32→FP16 conversion on read); HALF of FP32 512B
IVF_FP16_L2_PER_LOOP      = 128   # final-L2 per inner-loop iteration (128 vectors/loop)
IVF_FP16_OPSIZE_SMSR      = 127   # SUB_MUL_S_RED: 128 col-accesses per BG → 128 partial-L2/BG
                                  #   (each 64B col = one 32-dim partial vector → 1 scalar-reduced partial-L2)
IVF_FP16_OPSIZE_TADD      = 31    # T_ADD reduce over 128 partial-L2/BG, but NDP ALU computes
                                  #   FP16×4 per op → 128/4 = 32 ops → opsize=31.
                                  #   (was 127: counted 1 op/FP16 → reduce ran 4× too long →
                                  #    self_exec idle dominated → DQ BW capped ~77 → fix targets ~130)
IVF_FP16_WBD_COL_PER_LOOP = 1     # 128 final-L2 / 4 BG = 32 FP16 = 64B = exactly 1 col per BG per loop
IVF_FP16_P_LOOP_MAX       = 11    # max inner iterations buffered in VMA before WBD flush
# Per-vector reads: 4 PV (32-dim each = 1 col) over 4 BG = 4 col = 256B/vec = HALF of FP32 (8 col/512B).

workload_list = {
    "AXPBY",
    "AXPBYPCZ",
    "AXPY",
    "COPY",
    "XMY",
    "DOT",
    "SCAL",
    "GEMV"
}

# =========================================================================
#  SLS (SparseLengthsSum) — Recommendation System Workload
# =========================================================================
SLS_NUM_TABLES          = 128           # T: number of embedding tables
SLS_ENTRIES_PER_TABLE   = 1_000_000     # N: entries per table
SLS_EMBED_DIM           = 128           # D: embedding dimension (FP16)
SLS_VECTOR_BYTES        = 256           # D × 2 bytes (FP16)
SLS_COLS_PER_VECTOR     = 4             # 256B / 64B burst
SLS_VECTORS_PER_ROW     = 32            # 128 cols / 4 cols per vector (8KB row)
SLS_ZIPF_ALPHA          = 1.05          # Criteo empirical distribution
SLS_ZIPF_SEED           = 42            # Reproducibility

# Mapper-accurate bit widths for DDR5_16Gb_x4 (ch=2, rk=4) + RoBaCoRaCh
# Col bits = log2(2048) - log2(prefetch=16) = 11 - 4 = 7
SLS_CH_BITS  = 1    # log2(2 channels)
SLS_RA_BITS  = 2    # log2(4 ranks)
SLS_CO_BITS  = 7    # 128 columns after prefetch adjustment
SLS_BG_BITS  = 3    # log2(8 bank groups)
SLS_BK_BITS  = 2    # log2(4 banks)
SLS_RO_BITS  = 16   # log2(65536 rows)
SLS_TX_OFFSET = 6   # log2(prefetch=16 × channel_width=32 / 8) = log2(64)

sls_config_list = {
    "SLS-S": {"B": 1,  "L": 16},    # Single query
    "SLS-M": {"B": 16, "L": 16},    # Batched inference
    "SLS-L": {"B": 64, "L": 64},    # High-throughput serving
}
sls_config_names = ["SLS-S", "SLS-M", "SLS-L"]

def config_scale_factor(scaling_factor):
    global NUM_CHANNEL
    global NUM_PSEUDOCHANNEL
    global NUM_BANKGROUP
    global NUM_BANK
    global NUM_ROW
    global NUM_COL
    global NDP_ACC_GRA    
    if scaling_factor == 1:
        NUM_CHANNEL = int(2 * NUM_DIMM)
        NUM_PSEUDOCHANNEL = 4
        NUM_BANKGROUP = 8
        NUM_BANK = 4
        NUM_ROW = 65536
        NUM_COL = 128 # 1KB/8B    
        NDP_ACC_GRA = 1 # Same with Normal Access
    elif scaling_factor == 2:
        NUM_CHANNEL = int(2 * NUM_DIMM)
        NUM_PSEUDOCHANNEL = 4
        NUM_BANKGROUP = 8
        NUM_BANK = 4
        NUM_ROW = 65536
        NUM_COL = 128 # 1KB/128B
        NDP_ACC_GRA = 2 # 2x then normal access
    elif scaling_factor == 4:
        NUM_CHANNEL = int(2 * NUM_DIMM)
        NUM_PSEUDOCHANNEL = 4
        NUM_BANKGROUP = 4
        NUM_BANK = 4
        NUM_ROW = 65536
        NUM_COL = 256 # 2KB/8B
        NDP_ACC_GRA = 4 # 4x then normal access
    else:
        print(f"Error: Wrong DRAM Type {scaling_factor}")
        exit(1)    

    global CHANNEL_BITS
    global PCHANNEL_BITS
    global BANKGROUP_BITS
    global BANK_BITS
    global ROW_BITS
    global COLUMN_BITS

    CHANNEL_BITS    = int(math.log2(NUM_CHANNEL))                 
    PCHANNEL_BITS   = int(math.log2(NUM_PSEUDOCHANNEL))           
    BANKGROUP_BITS  = int(math.log2(NUM_BANKGROUP))               
    BANK_BITS       = int(math.log2(NUM_BANK))                    
    ROW_BITS        = int(math.log2(NUM_ROW))                     
    COLUMN_BITS     = int(math.log2(NUM_COL))             

    # Host-side NDP Controller Address Space (BG,BK)
    global HSNU_CTR_REG_BK
    global HSNU_CTR_REG_BG
    # Host-side NDP Access Information Buffer Address Space (BG,BK)
    global HSNU_CTR_BUF_BK
    global HSNU_CTR_BUF_BG
    # DIMM-side NDP Contrller Address Space (BG,BK)
    global NDP_CTRL_BK
    global NDP_CTRL_BG
    # Address Space of NDP Instruction Memory on NDP Unit  (BG,BK)
    global NDP_INS_MEM_BK
    global NDP_INS_MEM_BG
    # Address Space of NDP Data Memory on NDP Unit  (BG,BK)
    global NDP_DAT0_MEM_BK
    global NDP_DAT0_MEM_BG
    global NDP_DAT1_MEM_BK
    global NDP_DAT1_MEM_BG
    global NDP_DAT2_MEM_BK
    global NDP_DAT2_MEM_BG
    global NDP_DAT3_MEM_BK
    global NDP_DAT3_MEM_BG
    if scaling_factor == 1:
        # Host-side NDP Controller Address Space (BG,BK)
        HSNU_CTR_REG_BK = 3
        HSNU_CTR_REG_BG = 7
        # Host-side NDP Access Information Buffer Address Space (BG,BK)
        HSNU_CTR_BUF_BK = 3
        HSNU_CTR_BUF_BG = 6
        # DIMM-side NDP Contrller Address Space (BG,BK)
        NDP_CTRL_BK     = 3
        NDP_CTRL_BG     = 5
        # Address Space of NDP Instruction Memory on NDP Unit  (BG,BK)
        NDP_INS_MEM_BK  = 3 
        NDP_INS_MEM_BG  = 4 
        # Address Space of NDP Data Memory on NDP Unit  (BG,BK)
        NDP_DAT0_MEM_BK = 3
        NDP_DAT0_MEM_BG = 3 # BG0-BG3
        NDP_DAT1_MEM_BK = -1 # Not Used when DRAM x4 
        NDP_DAT1_MEM_BG = -1 # Not Used when DRAM x4 
        NDP_DAT2_MEM_BK = -1 # Not Used when DRAM x4 
        NDP_DAT2_MEM_BG = -1 # Not Used when DRAM x4 
        NDP_DAT3_MEM_BK = -1 # Not Used when DRAM x4 
        NDP_DAT3_MEM_BG = -1 # Not Used when DRAM x4 
    elif scaling_factor == 2:
        # Host-side NDP Controller Address Space (BG,BK)
        HSNU_CTR_REG_BK = 3
        HSNU_CTR_REG_BG = 7
        # Host-side NDP Access Information Buffer Address Space (BG,BK)
        HSNU_CTR_BUF_BK = 3
        HSNU_CTR_BUF_BG = 6
        # DIMM-side NDP Contrller Address Space (BG,BK)
        NDP_CTRL_BK     = 3
        NDP_CTRL_BG     = 5
        # Address Space of NDP Instruction Memory on NDP Unit  (BG,BK)
        NDP_INS_MEM_BK  = 3 
        NDP_INS_MEM_BG  = 4 
        # Address Space of NDP Data Memory on NDP Unit  (BG,BK)
        NDP_DAT0_MEM_BK = 3
        NDP_DAT0_MEM_BG = 3 # BG0-BG3
        NDP_DAT1_MEM_BK = 2 
        NDP_DAT1_MEM_BG = 3 # BG0-BG3
        NDP_DAT2_MEM_BK = -1 
        NDP_DAT2_MEM_BG = -1 
        NDP_DAT3_MEM_BK = -1 
        NDP_DAT3_MEM_BG = -1 
    elif scaling_factor == 4:
        # Host-side NDP Controller Address Space (BG,BK)
        HSNU_CTR_REG_BK = 3
        HSNU_CTR_REG_BG = 3
        # Host-side NDP Access Information Buffer Address Space (BG,BK)
        HSNU_CTR_BUF_BK = 3
        HSNU_CTR_BUF_BG = 2
        # DIMM-side NDP Contrller Address Space (BG,BK)
        NDP_CTRL_BK     = 3
        NDP_CTRL_BG     = 1
        # Address Space of NDP Instruction Memory on NDP Unit  (BG,BK)
        NDP_INS_MEM_BK  = 3 
        NDP_INS_MEM_BG  = 0 
        # Address Space of NDP Data Memory on NDP Unit  (BG,BK)
        NDP_DAT0_MEM_BK = 2
        NDP_DAT0_MEM_BG = 3 # BG0-BG3
        NDP_DAT1_MEM_BK = 2 
        NDP_DAT1_MEM_BG = 3 # BG0-BG3
        NDP_DAT2_MEM_BK = 1 
        NDP_DAT2_MEM_BG = 3 # BG0-BG3
        NDP_DAT3_MEM_BK = 1 
        NDP_DAT3_MEM_BG = 3 # BG0-BG3
    else:
        print("Error: Wrong DRAM Type")
        exit(1)


def calc_per_pch_bytes(input_size_label):
    """Calculate per-PCH byte size for fixed total data.

    input_size labels (8K, 32K, ...) represent per-PCH data for the 1-DIMM baseline.
    Total data is fixed: input_size_bytes × BASE_NUM_PCH_PER_DIMM (=8 for 1 DIMM).
    When NUM_DIMM > 1, more PCHs share the same total → per-PCH shrinks.

    Returns per_pch_bytes (int).

    Examples (input_size="8K", per-PCH base = 8192):
      1 DIMM (8 PCH):  8192 × 8 /  8 = 8192  (unchanged)
      2 DIMM (16 PCH): 8192 × 8 / 16 = 4096
      4 DIMM (32 PCH): 8192 × 8 / 32 = 2048
    """
    base_bytes = input_size_byte_list[input_size_label]
    total_data = base_bytes * BASE_NUM_PCH_PER_DIMM
    actual_num_pch = int(NUM_CHANNEL) * int(NUM_PSEUDOCHANNEL)
    per_pch_bytes = total_data // actual_num_pch
    if per_pch_bytes == 0:
        print(f"Error: per_pch_bytes=0 (total={total_data}, pch={actual_num_pch}). "
              f"Input size '{input_size_label}' too small for {NUM_DIMM} DIMMs.")
        exit(1)
    return per_pch_bytes


def encode_address(channel, pseudo_channel, rank, bg, bank, row, col):
    """
        ROCoBaBgRaPcCH
        RoBaBgRaCoPcCH
        BaRoCoBgRaPcCH
        RoBaBgCoRaPcCH
        BhRoBlBgCoRaPcCH
    """
    address = 0
    global PCH_ADDRESS_SCHEME
    if PCH_ADDRESS_SCHEME == "RoCoBaBgRaPcCH":
        address |= (channel          & ((1 << CHANNEL_BITS) - 1))
        address |= (pseudo_channel   & ((1 << PCHANNEL_BITS) - 1))      << (CHANNEL_BITS)
        address |= (rank             & ((1 << RANK_BITS) - 1))          << (CHANNEL_BITS+PCHANNEL_BITS)
        address |= (bg               & ((1 << BANKGROUP_BITS) - 1))     << (CHANNEL_BITS+PCHANNEL_BITS+RANK_BITS)
        address |= (bank             & ((1 << BANK_BITS) - 1))          << (CHANNEL_BITS+PCHANNEL_BITS+RANK_BITS+BANKGROUP_BITS)
        address |= (col              & ((1 << COLUMN_BITS) - 1))        << (CHANNEL_BITS+PCHANNEL_BITS+RANK_BITS+BANKGROUP_BITS+BANK_BITS)
        address |= (row              & ((1 << ROW_BITS) - 1))           << (CHANNEL_BITS+PCHANNEL_BITS+RANK_BITS+BANKGROUP_BITS+BANK_BITS+COLUMN_BITS)
        # Shift by DRAM Acccess Granularity (64B)
        address = address << GRANULARITY
    elif PCH_ADDRESS_SCHEME == "RoBaBgRaCoPcCH":
        address |= (channel          & ((1 << CHANNEL_BITS) - 1))
        address |= (pseudo_channel   & ((1 << PCHANNEL_BITS) - 1))      << (CHANNEL_BITS)
        address |= (col              & ((1 << COLUMN_BITS) - 1))        << (CHANNEL_BITS+PCHANNEL_BITS)
        address |= (rank             & ((1 << RANK_BITS) - 1))          << (CHANNEL_BITS+PCHANNEL_BITS+COLUMN_BITS)
        address |= (bg               & ((1 << BANKGROUP_BITS) - 1))     << (CHANNEL_BITS+PCHANNEL_BITS+COLUMN_BITS+RANK_BITS)
        address |= (bank             & ((1 << BANK_BITS) - 1))          << (CHANNEL_BITS+PCHANNEL_BITS+COLUMN_BITS+RANK_BITS+BANKGROUP_BITS)
        address |= (row              & ((1 << ROW_BITS) - 1))           << (CHANNEL_BITS+PCHANNEL_BITS+COLUMN_BITS+RANK_BITS+BANKGROUP_BITS+BANK_BITS)
        # Shift by DRAM Acccess Granularity (64B)
        address = address << GRANULARITY
    elif PCH_ADDRESS_SCHEME == "BaRoCoBgRaPcCH":
        address |= (channel          & ((1 << CHANNEL_BITS) - 1))
        address |= (pseudo_channel   & ((1 << PCHANNEL_BITS) - 1))      << (CHANNEL_BITS)
        address |= (rank             & ((1 << RANK_BITS) - 1))          << (CHANNEL_BITS+PCHANNEL_BITS)
        address |= (bg               & ((1 << BANKGROUP_BITS) - 1))     << (CHANNEL_BITS+PCHANNEL_BITS+RANK_BITS)
        address |= (col              & ((1 << COLUMN_BITS) - 1))        << (CHANNEL_BITS+PCHANNEL_BITS+RANK_BITS+BANKGROUP_BITS)
        address |= (row              & ((1 << ROW_BITS) - 1))           << (CHANNEL_BITS+PCHANNEL_BITS+RANK_BITS+BANKGROUP_BITS+COLUMN_BITS)
        address |= (bank             & ((1 << BANK_BITS) - 1))          << (CHANNEL_BITS+PCHANNEL_BITS+RANK_BITS+BANKGROUP_BITS+COLUMN_BITS+ROW_BITS)
        # Shift by DRAM Acccess Granularity (64B)
        address = address << GRANULARITY        
    elif PCH_ADDRESS_SCHEME == "RoBaBgCoRaPcCH":
        address |= (channel          & ((1 << CHANNEL_BITS) - 1))
        address |= (pseudo_channel   & ((1 << PCHANNEL_BITS) - 1))      << (CHANNEL_BITS)
        address |= (rank             & ((1 << RANK_BITS) - 1))          << (CHANNEL_BITS+PCHANNEL_BITS)
        address |= (col              & ((1 << COLUMN_BITS) - 1))        << (CHANNEL_BITS+PCHANNEL_BITS+RANK_BITS)
        address |= (bg               & ((1 << BANKGROUP_BITS) - 1))     << (CHANNEL_BITS+PCHANNEL_BITS+RANK_BITS+COLUMN_BITS)     
        address |= (bank             & ((1 << BANK_BITS) - 1))          << (CHANNEL_BITS+PCHANNEL_BITS+RANK_BITS+COLUMN_BITS+BANKGROUP_BITS)        
        address |= (row              & ((1 << ROW_BITS) - 1))           << (CHANNEL_BITS+PCHANNEL_BITS+RANK_BITS+COLUMN_BITS+BANKGROUP_BITS+BANK_BITS)
        # Shift by DRAM Acccess Granularity (64B)
        address = address << GRANULARITY          
    # print(f" Address Translate CH{channel},PCH{pseudo_channel},RK{rank},BG{bg},BK{bank},RO{row},CO{col} --> 0x{address:016X}\n")        
    elif PCH_ADDRESS_SCHEME == "BhRoBlBgCoRaPcCH":
        if BANK_BITS != 2:
            print("Bank Bits of BhRoBlBgCoRaPcCH must be 2!")
            exit(1)
        bank_low = bank & 1
        bank_high = (bank >> 1) & 1
        address |= (channel          & ((1 << CHANNEL_BITS) - 1))
        address |= (pseudo_channel   & ((1 << PCHANNEL_BITS) - 1))      << (CHANNEL_BITS)
        address |= (rank             & ((1 << RANK_BITS) - 1))          << (CHANNEL_BITS+PCHANNEL_BITS)
        address |= (col              & ((1 << COLUMN_BITS) - 1))        << (CHANNEL_BITS+PCHANNEL_BITS+RANK_BITS)
        address |= (bg               & ((1 << BANKGROUP_BITS) - 1))     << (CHANNEL_BITS+PCHANNEL_BITS+RANK_BITS+COLUMN_BITS)     
        address |= (bank_low         & (1))                             << (CHANNEL_BITS+PCHANNEL_BITS+RANK_BITS+COLUMN_BITS+BANKGROUP_BITS)        
        address |= (row              & ((1 << ROW_BITS) - 1))           << (CHANNEL_BITS+PCHANNEL_BITS+RANK_BITS+COLUMN_BITS+BANKGROUP_BITS+BANK_BITS + 1)
        address |= (bank_high        & (1))                             << (CHANNEL_BITS+PCHANNEL_BITS+RANK_BITS+COLUMN_BITS+BANKGROUP_BITS+BANK_BITS + 1 + ROW_BITS)
        # Shift by DRAM Acccess Granularity (64B)
        address = address << GRANULARITY          

    return address

def encode_normal_address(channel, rank, bg, bank, row, col):
    """
        RoCoBaRaCh
        RoBaRaCoCh
        RoRaCoBaCh        
        BhRoBlBgCoRaCh
    """
    address = 0
    global NORMAL_ADDRESS_SCHEME
    if NORMAL_ADDRESS_SCHEME == "RoCoBaRaCh":
        address |= (channel          & ((1 << NORMAL_CHANNEL_BITS) - 1))
        address |= (rank             & ((1 << NORMAL_RANK_BITS) - 1))      << (NORMAL_CHANNEL_BITS)
        address |= (bg               & ((1 << NORMAL_BANKGROUP_BITS) - 1)) << (NORMAL_CHANNEL_BITS+NORMAL_RANK_BITS)
        address |= (bank             & ((1 << NORMAL_BANK_BITS) - 1))      << (NORMAL_CHANNEL_BITS+NORMAL_RANK_BITS+NORMAL_BANKGROUP_BITS)
        address |= (col              & ((1 << NORMAL_COLUMN_BITS) - 1))    << (NORMAL_CHANNEL_BITS+NORMAL_RANK_BITS+NORMAL_BANKGROUP_BITS+NORMAL_BANK_BITS)
        address |= (row              & ((1 << NORMAL_ROW_BITS) - 1))       << (NORMAL_CHANNEL_BITS+NORMAL_RANK_BITS+NORMAL_BANKGROUP_BITS+NORMAL_BANK_BITS+NORMAL_COLUMN_BITS)
        # Shift by DRAM Acccess Granularity (64B)
        address = address << GRANULARITY
    elif NORMAL_ADDRESS_SCHEME == "RoBaRaCoCh":
        address |= (channel          & ((1 << NORMAL_CHANNEL_BITS) - 1))
        address |= (col              & ((1 << NORMAL_COLUMN_BITS) - 1))    << (NORMAL_CHANNEL_BITS)
        address |= (rank             & ((1 << NORMAL_RANK_BITS) - 1))      << (NORMAL_CHANNEL_BITS+NORMAL_COLUMN_BITS)
        address |= (bg               & ((1 << NORMAL_BANKGROUP_BITS) - 1)) << (NORMAL_CHANNEL_BITS+NORMAL_COLUMN_BITS+NORMAL_RANK_BITS)
        address |= (bank             & ((1 << NORMAL_BANK_BITS) - 1))      << (NORMAL_CHANNEL_BITS+NORMAL_COLUMN_BITS+NORMAL_RANK_BITS+NORMAL_BANKGROUP_BITS)
        address |= (row              & ((1 << NORMAL_ROW_BITS) - 1))       << (NORMAL_CHANNEL_BITS+NORMAL_COLUMN_BITS+NORMAL_RANK_BITS+NORMAL_BANKGROUP_BITS+NORMAL_BANK_BITS)
        # Shift by DRAM Acccess Granularity (64B)
        address = address << GRANULARITY
    elif NORMAL_ADDRESS_SCHEME == "RoRaCoBaCh":
        address |= (channel          & ((1 << NORMAL_CHANNEL_BITS) - 1))
        address |= (bg               & ((1 << NORMAL_BANKGROUP_BITS) - 1)) << (NORMAL_CHANNEL_BITS)
        address |= (bank             & ((1 << NORMAL_BANK_BITS) - 1))      << (NORMAL_CHANNEL_BITS+NORMAL_BANKGROUP_BITS)
        address |= (col              & ((1 << NORMAL_COLUMN_BITS) - 1))    << (NORMAL_CHANNEL_BITS+NORMAL_BANKGROUP_BITS+NORMAL_BANK_BITS)
        address |= (rank             & ((1 << NORMAL_RANK_BITS) - 1))      << (NORMAL_CHANNEL_BITS+NORMAL_BANKGROUP_BITS+NORMAL_BANK_BITS+NORMAL_COLUMN_BITS)
        address |= (row              & ((1 << NORMAL_ROW_BITS) - 1))       << (NORMAL_CHANNEL_BITS+NORMAL_BANKGROUP_BITS+NORMAL_BANK_BITS+NORMAL_COLUMN_BITS+NORMAL_RANK_BITS)
        # Shift by DRAM Acccess Granularity (64B)
        address = address << GRANULARITY        
    elif NORMAL_ADDRESS_SCHEME == "RoBaCoRaCh":
        address |= (channel          & ((1 << NORMAL_CHANNEL_BITS) - 1))
        address |= (rank             & ((1 << NORMAL_RANK_BITS) - 1))      << (NORMAL_CHANNEL_BITS)
        address |= (col              & ((1 << NORMAL_COLUMN_BITS) - 1))    << (NORMAL_CHANNEL_BITS+NORMAL_RANK_BITS)
        address |= (bg               & ((1 << NORMAL_BANKGROUP_BITS) - 1)) << (NORMAL_CHANNEL_BITS+NORMAL_RANK_BITS+NORMAL_COLUMN_BITS)
        address |= (bank             & ((1 << NORMAL_BANK_BITS) - 1))      << (NORMAL_CHANNEL_BITS+NORMAL_RANK_BITS+NORMAL_COLUMN_BITS+NORMAL_BANKGROUP_BITS)
        address |= (row              & ((1 << NORMAL_ROW_BITS) - 1))       << (NORMAL_CHANNEL_BITS+NORMAL_RANK_BITS+NORMAL_COLUMN_BITS+NORMAL_BANKGROUP_BITS+NORMAL_BANK_BITS)
        # Shift by DRAM Acccess Granularity (64B)
        address = address << GRANULARITY     
    elif NORMAL_ADDRESS_SCHEME == "BhRoBlBgCoRaCh":
        if BANK_BITS != 2:
            print("Bank Bits of BhRoBlBgCoRaCh must be 2!")
            exit(1)        
        bank_low = bank & 1
        bank_high = (bank >> 1) & 1                    
        address |= (channel          & ((1 << NORMAL_CHANNEL_BITS) - 1))
        address |= (rank             & ((1 << NORMAL_RANK_BITS) - 1))      << (NORMAL_CHANNEL_BITS)
        address |= (col              & ((1 << NORMAL_COLUMN_BITS) - 1))    << (NORMAL_CHANNEL_BITS+NORMAL_RANK_BITS)
        address |= (bg               & ((1 << NORMAL_BANKGROUP_BITS) - 1)) << (NORMAL_CHANNEL_BITS+NORMAL_RANK_BITS+NORMAL_COLUMN_BITS)
        address |= (bank_low         & (1))                                << (NORMAL_CHANNEL_BITS+NORMAL_RANK_BITS+NORMAL_COLUMN_BITS+NORMAL_BANKGROUP_BITS)
        address |= (row              & ((1 << NORMAL_ROW_BITS) - 1))       << (NORMAL_CHANNEL_BITS+NORMAL_RANK_BITS+NORMAL_COLUMN_BITS+NORMAL_BANKGROUP_BITS+1)
        address |= (bank_high        & (1))                                << (NORMAL_CHANNEL_BITS+NORMAL_RANK_BITS+NORMAL_COLUMN_BITS+NORMAL_BANKGROUP_BITS+1+NORMAL_ROW_BITS)

        # Shift by DRAM Acccess Granularity (64B)
        address = address << GRANULARITY     

    return address

def write_trace(f, instr_type, address, data_array):
    if instr_type == 'ST':
        f.write(f"{instr_type} 0x{address:016X} 0x{data_array[0]:016X} 0x{data_array[1]:016X} 0x{data_array[2]:016X} 0x{data_array[3]:016X} 0x{data_array[4]:016X} 0x{data_array[5]:016X} 0x{data_array[6]:016X} 0x{data_array[7]:016X}\n")
    else:
        f.write(f"{instr_type} 0x{address:016X}\n")

def write_normal_trace(f, instr_type, address):
    if instr_type == 'ST':
        f.write(f"{instr_type} 0x{address:016X}\n")
    else:
        f.write(f"{instr_type} 0x{address:016X}\n")

def write_wait_ndp(f):
    """Emit WAIT_NDP synchronization barrier.
    Blocks trace issuance until NDP execution completes and all outstanding reads drain."""
    f.write("WAIT_NDP\n")

# =========================================================================
#  SLS Helper Functions
# =========================================================================

def sls_table_to_bank(table_id):
    """Map table_id (0~127) -> (ch, rk, bg, bk).
    CH->RK->BG->BK placement for maximum parallelism.
    128 tables use BK=0,1 only (BK=2,3 reserved for output)."""
    ch = table_id % 2
    rk = (table_id // 2) % 4
    bg = (table_id // 8) % 8
    bk = (table_id // 64) % 4
    return ch, rk, bg, bk

def sls_entry_to_row_col(entry_idx):
    """Convert embedding entry index to (row, col_start) within a table's bank.
    16 vectors per row (8KB row / 512B vector), 8 columns per vector."""
    row = entry_idx // SLS_VECTORS_PER_ROW
    col_start = (entry_idx % SLS_VECTORS_PER_ROW) * SLS_COLS_PER_VECTOR
    return row, col_start

def encode_sls_address(channel, rank, bg, bank, row, col):
    """Encode address that exactly matches the RoBaCoRaCh mapper decoding.

    Mapper extraction order (after >> tx_offset=6):
      Ch(1b) | Ra(2b) | Col(7b) | BG(3b) | BK(2b) | Row(16b)

    Col = 7 bits (log2(2048) - log2(prefetch=16) = 11 - 4 = 7).
    """
    address = 0
    address |= (channel & ((1 << SLS_CH_BITS) - 1))
    address |= (rank    & ((1 << SLS_RA_BITS) - 1)) << SLS_CH_BITS
    address |= (col     & ((1 << SLS_CO_BITS) - 1)) << (SLS_CH_BITS + SLS_RA_BITS)
    address |= (bg      & ((1 << SLS_BG_BITS) - 1)) << (SLS_CH_BITS + SLS_RA_BITS + SLS_CO_BITS)
    address |= (bank    & ((1 << SLS_BK_BITS) - 1)) << (SLS_CH_BITS + SLS_RA_BITS + SLS_CO_BITS + SLS_BG_BITS)
    address |= (row     & ((1 << SLS_RO_BITS) - 1)) << (SLS_CH_BITS + SLS_RA_BITS + SLS_CO_BITS + SLS_BG_BITS + SLS_BK_BITS)
    address = address << SLS_TX_OFFSET
    return address

def sls_generate_zipf_indices(B, L, T, N, alpha, seed):
    """Generate Zipf-distributed embedding indices.
    Returns list of shape [T][B][L] with values in [0, N-1].
    Uses inverse CDF method (no numpy dependency)."""
    rng = random.Random(seed)

    # Pre-compute CDF for Zipf(alpha) over [1, N]
    # For large N, compute harmonic numbers incrementally
    H = 0.0
    pmf = [0.0] * (N + 1)  # pmf[k] = 1/k^alpha, k=1..N
    for k in range(1, N + 1):
        pmf[k] = 1.0 / (k ** alpha)
        H += pmf[k]

    # Build CDF table (sampled at checkpoints for memory efficiency)
    # For N=1M with alpha=1.05, most probability mass is in k<10000.
    # Use rejection sampling: generate uniform, binary search CDF.
    # Optimization: pre-compute cumulative sums
    cdf = [0.0] * (N + 1)
    for k in range(1, N + 1):
        cdf[k] = cdf[k - 1] + pmf[k] / H

    def sample_one():
        u = rng.random()
        # Binary search for smallest k where cdf[k] >= u
        lo, hi = 1, N
        while lo < hi:
            mid = (lo + hi) // 2
            if cdf[mid] < u:
                lo = mid + 1
            else:
                hi = mid
        return lo - 1  # 0-indexed

    # Generate all indices
    indices = [[[sample_one() for _ in range(L)] for _ in range(B)] for _ in range(T)]
    return indices

# NDP Instruction: Opcode, Opsize, ID, BG, BK, OP1, OP2, OP3, wildcard
# bit[42] = wildcard flag: 1 = match by id only (ignore bg/bk), 0 = exact 3-field match
def inst(opcode,opsize,id,bg,bk,op1,op2,op3,wildcard=0):
    inst_64bit = 0
    inst_64bit |= (opcode & 0x3f) << 58
    inst_64bit |= (opsize & 0x7f) << 51
    inst_64bit |= (id & 0x7) << 48
    inst_64bit |= (bg & 0x7) << 45
    inst_64bit |= (bk & 0x3) << 43
    inst_64bit |= (wildcard & 0x1) << 42       # Wildcard flag
    if opcode == ndp_inst_opcode["LOOP"]:
        inst_64bit |= (op1 & 0x3FF) << 16      # Iteration
        inst_64bit |= (op2 & 0x3FF)            # PC
    return inst_64bit

# Redefined AccInst_Slot (64-bit) with Direct/Undirect Mode
# [63:60] opcode(4b) [59] mode(1b) [58:52] opsize(7b) [51:46] ch(6b) [45:44] pch(2b)
# [43:41] bg(3b) [40:39] bk(2b) [38:21] row(18b) [20:14] col(7b) [13:11] id(3b) [10:0] etc(11b)
#
# mode=0: Direct (row = absolute row address)
# mode=1: Undirect (row[17:15]=base_reg_idx, row[14:0]=offset)
#
# SET_BASE: [63:60]=opcode [59]=dc [58:56]=reg_idx(3b) [55:38]=base_value(18b) [37:0]=dc
# INC_BASE: [63:60]=opcode [59]=dc [58:56]=reg_idx(3b) [55:38]=inc_value(18b) [37:0]=dc
# SET_LOOP: [63:60]=opcode [59]=dc [58:56]=cnt_reg_idx(3b) [55:40]=loop_count(16b) [39:0]=dc
# LOOP:     [63:60]=opcode [59]=dc [58:56]=cnt_reg_idx(3b) [55:40]=jump_pc(16b) [39:0]=dc
def acc_inst(opcode, opsize, ch, pch, bg, bk, row, col, id, etc, mode=0):
    inst_64bit = 0
    inst_64bit |= (opcode & 0xf)      << 60    # [63:60]
    inst_64bit |= (mode   & 0x1)      << 59    # [59]
    inst_64bit |= (opsize & 0x7f)     << 52    # [58:52]
    inst_64bit |= (ch     & 0x3f)     << 46    # [51:46]
    inst_64bit |= (pch    & 0x3)      << 44    # [45:44]
    inst_64bit |= (bg     & 0x7)      << 41    # [43:41]
    inst_64bit |= (bk     & 0x3)      << 39    # [40:39]
    inst_64bit |= (row    & 0x3FFFF)  << 21    # [38:21]
    inst_64bit |= (col    & 0x7F)     << 14    # [20:14]
    inst_64bit |= (id     & 0x7)      << 11    # [13:11]
    inst_64bit |= (etc    & 0x7FF)             # [10:0] 11b
    return inst_64bit

def acc_inst_set_base(reg_idx, base_value):
    """SET_BASE: base_reg[reg_idx] = base_value (18b row value)
    [63:60]=SET_BASE [58:56]=reg_idx(3b) [55:38]=base_value(18b)"""
    inst_64bit = 0
    inst_64bit |= (ndp_acc_inst_opcode["SET_BASE"] & 0xf) << 60  # [63:60]
    inst_64bit |= (reg_idx    & 0x7)    << 56    # [58:56]
    inst_64bit |= (base_value & 0x3FFFF) << 38   # [55:38]
    return inst_64bit

def acc_inst_inc_base(reg_idx, inc_value):
    """INC_BASE: base_reg[reg_idx] += inc_value (18b stride)
    [63:60]=INC_BASE [58:56]=reg_idx(3b) [55:38]=inc_value(18b)"""
    inst_64bit = 0
    inst_64bit |= (ndp_acc_inst_opcode["INC_BASE"] & 0xf) << 60  # [63:60]
    inst_64bit |= (reg_idx   & 0x7)    << 56     # [58:56]
    inst_64bit |= (inc_value & 0x3FFFF) << 38    # [55:38]
    return inst_64bit

def acc_inst_set_loop(cnt_reg_idx, loop_count):
    """SET_LOOP: loop_cnt_reg[cnt_reg_idx] = loop_count
    [63:60]=SET_LOOP [58:56]=cnt_reg_idx(3b) [55:40]=loop_count(16b)"""
    inst_64bit = 0
    inst_64bit |= (ndp_acc_inst_opcode["SET_LOOP"] & 0xf) << 60  # [63:60]
    inst_64bit |= (cnt_reg_idx & 0x7)    << 56    # [58:56]
    inst_64bit |= (loop_count  & 0xFFFF) << 40    # [55:40]
    return inst_64bit

def acc_inst_loop(cnt_reg_idx, jump_pc):
    """LOOP: if loop_cnt_reg[cnt_reg_idx] > 0: cnt--, PC=jump_pc; else: continue
    [63:60]=LOOP [58:56]=cnt_reg_idx(3b) [55:40]=jump_pc(16b)"""
    inst_64bit = 0
    inst_64bit |= (ndp_acc_inst_opcode["LOOP"] & 0xf) << 60  # [63:60]
    inst_64bit |= (cnt_reg_idx & 0x7)  << 56     # [58:56]
    inst_64bit |= (jump_pc    & 0xFFFF) << 40    # [55:40]
    return inst_64bit

def undirect_row(reg_idx, offset=0):
    """Encode Undirect mode row field: row[17:15]=base_reg_idx(3b), row[14:0]=offset(15b)
    Used with mode=1 in acc_inst() for Undirect addressing."""
    return ((reg_idx & 0x7) << 15) | (offset & 0x7FFF)


def dump_ndp_acc_inst(f, inst_list):
    # [UNUSED] Legacy 1D dump — replaced by dump_ndp_acc_inst_per_pch()
    # Generation Write Request for NDP Access Instruction
    num_inst = len(inst_list)
    it = int(num_inst/8)
    remain = int(num_inst)%8
    data_array = [0] * 8
    for i in range(it):
        for j in range(8):
            data_array[j] = inst_list[i*8+j]
        write_trace(f,'ST',encode_address(0, 0, 0, HSNU_CTR_BUF_BG, HSNU_CTR_BUF_BK, NDP_ROW, i),data_array)

    if remain != 0:
        data_array = [0] * 8
        for j in range(remain):
            data_array[j] = inst_list[it*8+j]       
        write_trace(f,'ST',encode_address(0, 0, 0, HSNU_CTR_BUF_BG, HSNU_CTR_BUF_BK, NDP_ROW, it),data_array)

def dump_ndp_acc_inst_2d(f, inst_list, start_col):
    # [UNUSED] Legacy 2D interleaved dump — replaced by dump_ndp_acc_inst_per_pch()
    # Generation Write Request for NDP Access Instruction
    all_acc_inst_empty = False
    col_addr = start_col
    while not all_acc_inst_empty:
        none_acc_inst = True
        for ch in range(int(NUM_CHANNEL)):
            for pch in range(int(NUM_PSEUDOCHANNEL)):  
                idx = ch * 4 + pch          
                # Check Each Inst List is Empty or not
                num_remain_inst = len(inst_list[idx])
                if num_remain_inst != 0:
                    none_acc_inst = False
                    data_array = [0] * 8
                    # Make 64B payload
                    if num_remain_inst >= 8:
                        for i in range(8):
                            data_array[i] = inst_list[idx].pop(0)
                    else :
                        for i in range(num_remain_inst):
                            data_array[i] = inst_list[idx].pop(0)  

                    # Write trace
                    write_trace(f,'ST',encode_address(ch, pch, 0, HSNU_CTR_BUF_BG, HSNU_CTR_BUF_BK, NDP_ROW, col_addr),data_array)

                    # Increase Column Address
                    col_addr+=1
                    if col_addr == 128 :
                        col_addr = 0

        if none_acc_inst:
            all_acc_inst_empty = True


def dump_ndp_acc_inst_to_dram(f, acc_inst_list):
    # [UNUSED] DRAM Spill mode dump — replaced by dump_ndp_acc_inst_per_pch() with desc_store
    """Write AccInst descriptors to DRAM for HSNC prefetch (DRAM Spill mode).

    When descriptor count exceeds PCH_DESC_BUFFER_SIZE (64), descriptors are
    written to reserved DRAM rows instead of the on-chip magic-path buffer.
    HSNC prefetches from DRAM into pch_desc_buffer during execution.

    DRAM layout per (ch, pch):
      row = NDP_DESC_SPILL_ROW_BASE, bg = NDP_DESC_SPILL_BG, bk = NDP_TARGET_BK
      col 0..N: 8 descriptors per 64B cache line (col)

    Returns desc_count_per_pch: list of descriptor counts per (ch*NUM_PCH+pch).
    """
    desc_count_per_pch = []
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            idx = ch * int(NUM_PSEUDOCHANNEL) + pch
            inst_list = acc_inst_list[idx]
            num_inst = len(inst_list)
            desc_count_per_pch.append(num_inst)
            if num_inst == 0:
                continue

            it = int(num_inst / 8)
            remain = num_inst % 8

            col_addr = 0
            row_addr = NDP_DESC_SPILL_ROW_BASE

            for i in range(it):
                data_array = [0] * 8
                for j in range(8):
                    data_array[j] = inst_list[i * 8 + j]
                write_trace(f, 'ST', encode_address(ch, pch, 0, NDP_DESC_SPILL_BG, NDP_TARGET_BK, row_addr, col_addr), data_array)
                col_addr += 1
                if col_addr >= 128:
                    col_addr = 0
                    row_addr += 1

            if remain > 0:
                data_array = [0] * 8
                for j in range(remain):
                    data_array[j] = inst_list[it * 8 + j]
                write_trace(f, 'ST', encode_address(ch, pch, 0, NDP_DESC_SPILL_BG, NDP_TARGET_BK, row_addr, col_addr), data_array)

            print(f"  DRAM Spill: ch={ch} pch={pch} desc_count={num_inst} rows={row_addr - NDP_DESC_SPILL_ROW_BASE + 1}")

    return desc_count_per_pch


def dump_ndp_acc_inst_per_pch(f, acc_inst_list):
    """Write AccInst descriptors with channel-interleaved ordering.

    Each PCH's descriptors written to DRAM magic-path address:
      (ch, pch, HSNU_CTR_BUF_BG, HSNU_CTR_BUF_BK, NDP_ROW, col=0..127)
    Max 128 cols × 8 entries/col = 1024 descriptors per PCH.
    HSNC intercepts all writes → desc_store[pch][col][idx] 저장.
    Col 0~7은 추가로 pch_desc_buffer (Descriptor Cache)에 적재.

    Write order: column-major, channel-first within each column.
    This distributes writes across Host MC write buffers, avoiding
    single-channel buffer stalls that block all subsequent writes.
      col0: ch0/pch0, ch1/pch0, ..., ch0/pch1, ch1/pch1, ...
      col1: ch0/pch0, ch1/pch0, ...

    Returns: list of descriptor counts per (ch*NUM_PCH+pch).
    """
    num_ch = int(NUM_CHANNEL)
    num_pch = int(NUM_PSEUDOCHANNEL)

    # Pre-compute per-PCH column layout
    desc_counts = []
    pch_info = []   # (full_cols, remainder, total_cols) per flat PCH index
    max_cols = 0
    for ch in range(num_ch):
        for pch in range(num_pch):
            idx = ch * num_pch + pch
            inst_list = acc_inst_list[idx]
            num_inst = len(inst_list)
            desc_counts.append(num_inst)

            if num_inst > 1024:
                print(f"Error: ch={ch} pch={pch} desc_count={num_inst} exceeds max 1024")
                exit(1)

            full = num_inst // 8
            rem = num_inst % 8
            total = full + (1 if rem > 0 else 0)
            pch_info.append((full, rem, total))
            if total > max_cols:
                max_cols = total

    # Interleaved write: iterate columns first, then channels, then PCHs
    for col_idx in range(max_cols):
        for ch in range(num_ch):
            for pch in range(num_pch):
                flat_idx = ch * num_pch + pch
                inst_list = acc_inst_list[flat_idx]
                full_cols, rem, total_cols = pch_info[flat_idx]

                if col_idx >= total_cols:
                    continue  # This PCH has no data at this column

                data_array = [0] * 8
                if col_idx < full_cols:
                    for j in range(8):
                        data_array[j] = inst_list[col_idx * 8 + j]
                else:
                    for j in range(rem):
                        data_array[j] = inst_list[col_idx * 8 + j]

                write_trace(f, 'ST', encode_address(ch, pch, 0, HSNU_CTR_BUF_BG, HSNU_CTR_BUF_BK, NDP_ROW, col_idx), data_array)

    return desc_counts


def write_ndp_start(f, desc_counts):
    """Write NDP Start control register with per-PCH start flag + descriptor count.

    Payload per PCH (64-bit): bit[16]=start_flag(1b), bits[15:0]=desc_count.
    Must be called AFTER all AccInst writes.

    Multi-DIMM: issues one NDP Start write per DIMM.
    C++ side: dimm_id = addr_vec[channel] / 2, so CH 0→DIMM 0, CH 2→DIMM 1, etc.
    Each DIMM has NUM_CH_PER_DIMM(2) × NUM_PSEUDOCHANNEL(4) = 8 PCHs.
    desc_counts is ordered as: [CH0_PCH0..3, CH1_PCH0..3, CH2_PCH0..3, ...].
    """
    num_pch_per_dimm = int(NUM_CH_PER_DIMM) * int(NUM_PSEUDOCHANNEL)  # 8
    for dimm_id in range(int(NUM_DIMM)):
        data_array = [0] * 8
        base_idx = dimm_id * num_pch_per_dimm
        for i in range(num_pch_per_dimm):
            if base_idx + i < len(desc_counts):
                count = desc_counts[base_idx + i]
                if count > 0:
                    data_array[i] = (1 << 16) | count   # bit[16]=start, [15:0]=count
        # Address with CH belonging to this DIMM (first CH of DIMM)
        ch_for_dimm = dimm_id * int(NUM_CH_PER_DIMM)
        write_trace(f, 'ST', encode_address(ch_for_dimm, 0, 0, HSNU_CTR_REG_BG, HSNU_CTR_REG_BK, NDP_ROW, 0), data_array)


def dump_ndp_inst(f, inst_list, ch, pch):
    # Generation Write Request for NDP Instruction (DIMM-side)
    num_inst = len(inst_list)
    it = int(num_inst/8)
    remain = int(num_inst)%8
    data_array = [0] * 8
    for i in range(it):
        for j in range(8):
            data_array[j] = inst_list[i*8+j]
        write_trace(f,'ST',encode_address(ch, pch, 0, NDP_INS_MEM_BG, NDP_INS_MEM_BK, NDP_ROW, i),data_array)

    if remain != 0:
        data_array = [0] * 8
        for j in range(remain):
            data_array[j] = inst_list[it*8+j]       
        write_trace(f,'ST',encode_address(ch, pch, 0, NDP_INS_MEM_BG, NDP_INS_MEM_BK, NDP_ROW, it),data_array)

def dump_ndp_inst_interleaved(f, all_inst_lists):
    """Write NDP Inst_Slot with channel-interleaved ordering.

    all_inst_lists: list indexed by [ch * NUM_PCH + pch], each element is an inst_list.
    Write order: column-major, channel-first within each column.
    """
    num_ch = int(NUM_CHANNEL)
    num_pch = int(NUM_PSEUDOCHANNEL)

    pch_info = []
    max_cols = 0
    for idx in range(num_ch * num_pch):
        inst_list = all_inst_lists[idx]
        num_inst = len(inst_list)
        full = num_inst // 8
        rem = num_inst % 8
        total = full + (1 if rem > 0 else 0)
        pch_info.append((full, rem, total))
        if total > max_cols:
            max_cols = total

    for col_idx in range(max_cols):
        for ch in range(num_ch):
            for pch in range(num_pch):
                flat_idx = ch * num_pch + pch
                inst_list = all_inst_lists[flat_idx]
                full_cols, rem, total_cols = pch_info[flat_idx]

                if col_idx >= total_cols:
                    continue

                data_array = [0] * 8
                count = 8 if col_idx < full_cols else rem
                for j in range(count):
                    data_array[j] = inst_list[col_idx * 8 + j]

                write_trace(f, 'ST', encode_address(ch, pch, 0, NDP_INS_MEM_BG, NDP_INS_MEM_BK, NDP_ROW, col_idx), data_array)


def gen_normal_req_from_row(f,start_row,num_req,req_type):
    cnt_req = 0
    done = False
    if SPLIT_HIGH_BANK:
        if LINEAR_ACCESS and NORMAL_ADDRESS_SCHEME == "BhRoBlBgCoRaCh":
            for ro in range(NUM_ROW):
                for ba in range(int(NUM_BANK/2),int(NUM_BANK-1)):
                    for bg in range(NUM_BANKGROUP):
                        for co in range(NUM_COL): 
                            for rk in range(NUM_RANK):        
                                for ch in range(NUM_CHANNEL):
                                    write_normal_trace(f,req_type,encode_normal_address(ch, rk, bg, ba, start_row+ro, co))
                                    cnt_req+=1
                                    if cnt_req == num_req:
                                        done = True
                                    
                                    if done == True:
                                        break
                                if done == True:
                                    break    
                            if done == True:
                                break 
                        if done == True:
                            break
                    if done == True:
                        break
                if done == True:
                    break       
        elif FIX_BANK:
            print("not supported FIX BANK with SPLIT_HIGH_BANK")
            exit(1)                            
        else:
            for ro in range(NUM_ROW):
                for ba in range(int(NUM_BANK/2),int(NUM_BANK-1)):
                    for co in range(NUM_COL): 
                        for bg in range(NUM_BANKGROUP):
                            for rk in range(NUM_RANK):        
                                for ch in range(NUM_CHANNEL):
                                    write_normal_trace(f,req_type,encode_normal_address(ch, rk, bg, ba, start_row+ro, co))
                                    cnt_req+=1
                                    if cnt_req == num_req:
                                        done = True
                                    
                                    if done == True:
                                        break
                                if done == True:
                                    break    
                            if done == True:
                                break 
                        if done == True:
                            break
                    if done == True:
                        break
                if done == True:
                    break        
    elif GEN_BGCH:
        if FIX_BANK:
            print("not supported FIX BANK with SPLIT_HIGH_BANK")
            exit(1)
        else:
            for ro in range(NUM_ROW):
                for ba in range(NUM_BANK):
                    for co in range(NUM_COL): 
                        for rk in range(NUM_RANK):        
                            for ch in range(NUM_CHANNEL):
                                for bg in range(NUM_BANKGROUP):
                                    write_normal_trace(f,req_type,encode_normal_address(ch, rk, bg, ba, start_row+ro, co))
                                    cnt_req+=1
                                    if cnt_req == num_req:
                                        done = True
                                    
                                    if done == True:
                                        break
                                if done == True:
                                    break    
                            if done == True:
                                break 
                        if done == True:
                            break
                    if done == True:
                        break
                if done == True:
                    break             
    else:
        if LINEAR_ACCESS and NORMAL_ADDRESS_SCHEME == "RoBaCoRaCh":
            for ro in range(NUM_ROW):
                for ba in range(NUM_BANK):
                    for bg in range(NUM_BANKGROUP):
                        for co in range(NUM_COL): 
                            for rk in range(NUM_RANK):        
                                for ch in range(NUM_CHANNEL):
                                    write_normal_trace(f,req_type,encode_normal_address(ch, rk, bg, ba, start_row+ro, co))
                                    cnt_req+=1
                                    if cnt_req == num_req:
                                        done = True
                                    
                                    if done == True:
                                        break
                                if done == True:
                                    break    
                            if done == True:
                                break 
                        if done == True:
                            break
                    if done == True:
                        break
                if done == True:
                    break        
        else:
            if FIX_BANK:
                for ro in range(NUM_ROW):
                    for co in range(NUM_COL): 
                        for bg in range(NUM_BANKGROUP):
                            for rk in range(NUM_RANK):        
                                for ch in range(NUM_CHANNEL):
                                    write_normal_trace(f,req_type,encode_normal_address(ch, rk, bg, NDP_TARGET_BK, start_row+ro, co))
                                    cnt_req+=1
                                    if cnt_req == num_req:
                                        done = True
                                    
                                    if done == True:
                                        break
                                if done == True:
                                    break    
                            if done == True:
                                break 
                        if done == True:
                            break
                    if done == True:
                        break                 
            else:
                for ro in range(NUM_ROW):
                    for ba in range(NUM_BANK):
                        for co in range(NUM_COL): 
                            for bg in range(NUM_BANKGROUP):
                                for rk in range(NUM_RANK):        
                                    for ch in range(NUM_CHANNEL):
                                        write_normal_trace(f,req_type,encode_normal_address(ch, rk, bg, ba, start_row+ro, co))
                                        cnt_req+=1
                                        if cnt_req == num_req:
                                            done = True
                                        
                                        if done == True:
                                            break
                                    if done == True:
                                        break    
                                if done == True:
                                    break 
                            if done == True:
                                break
                        if done == True:
                            break
                    if done == True:
                        break        

def gen_normal_req_from_row_pch(f,start_row,num_req,req_type):
    cnt_req = 0
    done = False
    if SPLIT_HIGH_BANK:    
        if LINEAR_ACCESS and PCH_ADDRESS_SCHEME == "BhRoBlBgCoRaPcCH":
            for ro in range(NUM_ROW):
                for ba in range(int(NUM_BANK/2),int(NUM_BANK-1)):
                    for bg in range(NUM_BANKGROUP):
                        for co in range(NUM_COL): 
                            for pch in range(int(NUM_PSEUDOCHANNEL)):        
                                for ch in range(NUM_CHANNEL):
                                    write_normal_trace(f,req_type,encode_address(ch, pch, 0, bg, ba, start_row+ro, co))                                                            
                                    cnt_req+=1
                                    if cnt_req == num_req:
                                        done = True
                                    
                                    if done == True:
                                        break
                                if done == True:
                                    break    
                            if done == True:
                                break 
                        if done == True:
                            break
                    if done == True:
                        break
                if done == True:
                    break    
        elif FIX_BANK:
            print("not supported FIX BANK with SPLIT_HIGH_BANK")
            exit(1)                                 
        else:
            for ro in range(NUM_ROW):
                for ba in range(int(NUM_BANK/2),int(NUM_BANK-1)):
                    for co in range(NUM_COL): 
                        for bg in range(NUM_BANKGROUP):
                            for pch in range(int(NUM_PSEUDOCHANNEL)):        
                                for ch in range(NUM_CHANNEL):
                                    write_normal_trace(f,req_type,encode_address(ch, pch, 0, bg, ba, start_row+ro, co))                                                            
                                    cnt_req+=1
                                    if cnt_req == num_req:
                                        done = True
                                    
                                    if done == True:
                                        break
                                if done == True:
                                    break    
                            if done == True:
                                break 
                        if done == True:
                            break
                    if done == True:
                        break
                if done == True:
                    break     
    elif GEN_BGCH:
        if FIX_BANK:
            print("not supported FIX BANK with SPLIT_HIGH_BANK")
            exit(1)
        else:
            for ro in range(NUM_ROW):
                for ba in range(NUM_BANK):
                    for co in range(NUM_COL): 
                        for pch in range(int(NUM_PSEUDOCHANNEL)):        
                            for ch in range(NUM_CHANNEL):
                                for bg in range(NUM_BANKGROUP):
                                    write_normal_trace(f,req_type,encode_address(ch, pch, 0, bg, ba, start_row+ro, co))                                                                
                                    cnt_req+=1
                                    if cnt_req == num_req:
                                        done = True
                                    
                                    if done == True:
                                        break
                                if done == True:
                                    break    
                            if done == True:
                                break 
                        if done == True:
                            break
                    if done == True:
                        break
                if done == True:
                    break   
    else:
        if LINEAR_ACCESS and PCH_ADDRESS_SCHEME == "RoBaBgCoRaPcCH":
            for ro in range(NUM_ROW):
                for ba in range(NUM_BANK):
                    for bg in range(NUM_BANKGROUP):
                        for co in range(NUM_COL): 
                            for pch in range(int(NUM_PSEUDOCHANNEL)):        
                                for ch in range(NUM_CHANNEL):
                                    write_normal_trace(f,req_type,encode_address(ch, pch, 0, bg, ba, start_row+ro, co))
                                                                
                                    cnt_req+=1
                                    if cnt_req == num_req:
                                        done = True
                                    
                                    if done == True:
                                        break
                                if done == True:
                                    break    
                            if done == True:
                                break 
                        if done == True:
                            break
                    if done == True:
                        break
                if done == True:
                    break       
        else:
            if FIX_BANK:
                for ro in range(NUM_ROW):
                    for co in range(NUM_COL): 
                        for bg in range(NUM_BANKGROUP):
                            for pch in range(int(NUM_PSEUDOCHANNEL)):        
                                for ch in range(NUM_CHANNEL):
                                    write_normal_trace(f,req_type,encode_address(ch, pch, 0, bg, NDP_TARGET_BK, start_row+ro, co))                                                                
                                    cnt_req+=1
                                    if cnt_req == num_req:
                                        done = True
                                    
                                    if done == True:
                                        break
                                if done == True:
                                    break    
                            if done == True:
                                break 
                        if done == True:
                            break
                    if done == True:
                        break                   
            else:
                for ro in range(NUM_ROW):
                    for ba in range(NUM_BANK):
                        for co in range(NUM_COL): 
                            for bg in range(NUM_BANKGROUP):
                                for pch in range(int(NUM_PSEUDOCHANNEL)):        
                                    for ch in range(NUM_CHANNEL):
                                        write_normal_trace(f,req_type,encode_address(ch, pch, 0, bg, ba, start_row+ro, co))                                                                
                                        cnt_req+=1
                                        if cnt_req == num_req:
                                            done = True
                                        
                                        if done == True:
                                            break
                                    if done == True:
                                        break    
                                if done == True:
                                    break 
                            if done == True:
                                break
                        if done == True:
                            break
                    if done == True:
                        break       
                          
def cal_it(input_size, scaling):
    # [UNUSED] Legacy iteration calculator — replaced by cal_it_v2()
    if scaling == 4:
        row_size = 8192 * 2
    else:
        row_size = 8192

    # Max opsize varies depending on the scaling factor
    if scaling == 1:
        opsize = 127
    else:
        opsize = 63

    # Input Size에 따라, 필요한 Row size 및 Working Bank Group이 다름. 
    num_row = int(input_size_byte_list[input_size]/row_size)
    if scaling == 1:
        # Data Memory 용량에 의해 최대 동작 가능한 Row Size 4
        if num_row > 4:
            num_working_bg = 4
            iteration = int(num_row / 4)
        else:
            num_working_bg = num_row
            iteration      = 1
    elif scaling == 2:
        # 최대 동작 가능한 Row size 8 (Data memory 증가로 인해 증가)
        if num_row > 4:
            num_working_bg = 4
            iteration = int(num_row / 4)
        else:
            num_working_bg = num_row
            iteration      = 1
    elif scaling == 4:
        # 최대 동작 가능한 Row size 4 (Bank Group 크기 4)
        if num_row > 4:
            num_working_bg = 4
            iteration = int(num_row / 4)
        elif num_row == 0:
            num_working_bg = 1
            iteration      = 1
            opsize         = 31           
        else:
            num_working_bg = num_row
            iteration      = 1   
    return iteration, num_working_bg, opsize

def cal_it_v2(input_size, scaling):
    if scaling == 4:
        row_size = 8192 * 2
    else:
        row_size = 8192

    # Max opsize varies depending on the scaling factor
    if scaling == 1:
        opsize = 128
    else:
        opsize = 64

    # Input Size에 따라, 필요한 Row size 및 Working Bank Group이 다름. 
    num_row = int(input_size_byte_list[input_size]/row_size)
    vec_size = int(input_size_byte_list[input_size])

    if scaling == 1:
        num_working_bg = 8
    elif scaling == 2:
        num_working_bg = 8
    elif scaling == 4:
        num_working_bg = 4

    if scaling == 1:
        # Data Memory 32KB
        # Max n_BG x ROW / 2
        max_size = num_working_bg * row_size / 2
        if vec_size > max_size:
            ratio     = int(vec_size / max_size)
            iteration = ratio
            opsize    = int(opsize / 2)
        else:
            ratio     = int(max_size / vec_size)
            iteration = 1
            opsize    = int(opsize / 2 / ratio)
    elif scaling == 2:
        # Data Memory 64KB
        # Max n_BG x ROW  
        max_size = num_working_bg * row_size 
        if vec_size > max_size:
            ratio     = int(vec_size / max_size)
            iteration = ratio
            opsize    = int(opsize)
        else:
            ratio     = int(max_size / vec_size)
            iteration = 1
            opsize    = int(opsize / ratio)
    elif scaling == 4:
        # Data Memory 128KB
        # Max n_BG x ROW x 2 (but, use 4 Row)
        max_size = num_working_bg * row_size 
        if vec_size > max_size:
            ratio     = int(vec_size / max_size)
            iteration = ratio
            opsize    = int(opsize)
        else:
            ratio     = int(max_size / vec_size)
            iteration = 1
            opsize    = int(opsize / ratio)        

    return iteration, num_working_bg, (opsize - 1)


def cal_it_v3(per_pch_bytes, scaling):
    """Compute iteration, num_working_bg, opsize from per-PCH byte size.

    Same logic as cal_it_v2 but accepts byte size directly instead of a label.
    This enables fixed total data across different DIMM counts.

    Args:
        per_pch_bytes: data size in bytes per PCH (from calc_per_pch_bytes)
        scaling: DRAM scaling factor (1=x4, 2=x8, 4=x16)

    Returns:
        (iteration, num_working_bg, opsize)
        opsize is 0-indexed: opsize=N means N+1 column accesses.
    """
    if scaling == 4:
        row_size = 8192 * 2   # x16: 16KB/row
    else:
        row_size = 8192        # x4/x8: 8KB/row

    # Max opsize (columns per row)
    if scaling == 1:
        opsize = 128           # x4: 128 cols × 64B = 8KB
    else:
        opsize = 64            # x8: 64 cols × 128B = 8KB, x16: 64 cols × 256B = 16KB

    vec_size = per_pch_bytes

    # num_working_bg: max BG count for NDP data memory
    if scaling == 1:
        num_working_bg = 8
    elif scaling == 2:
        num_working_bg = 8
    elif scaling == 4:
        num_working_bg = 4

    # Data memory capacity determines iteration vs opsize tradeoff
    if scaling == 1:
        # Data Memory 32KB = n_BG × ROW / 2
        max_size = num_working_bg * row_size // 2
        if vec_size > max_size:
            ratio     = vec_size // max_size
            iteration = ratio
            opsize    = opsize // 2
        else:
            ratio     = max_size // vec_size
            iteration = 1
            opsize    = opsize // 2 // ratio
    elif scaling == 2:
        # Data Memory 64KB = n_BG × ROW
        max_size = num_working_bg * row_size
        if vec_size > max_size:
            ratio     = vec_size // max_size
            iteration = ratio
            opsize    = opsize
        else:
            ratio     = max_size // vec_size
            iteration = 1
            opsize    = opsize // ratio
    elif scaling == 4:
        # Data Memory 64KB = n_BG × ROW (4 BG × 16KB)
        max_size = num_working_bg * row_size
        if vec_size > max_size:
            ratio     = vec_size // max_size
            iteration = ratio
            opsize    = opsize
        else:
            ratio     = max_size // vec_size
            iteration = 1
            opsize    = opsize // ratio

    # Clamp opsize minimum to 1 column access
    if opsize < 1:
        opsize = 1

    return iteration, num_working_bg, (opsize - 1)


'''
    AXPBY     : Z = aX + bY
    AXPBYPCZ  : W = aX + bB + zZ
    AXPY      : Y = aY + X
    COPY      : Y = X
    XMY       : Y = X ⨀ Y
    DOT       : c = X·Y
    SCAL      : X = aX
    GEMV      : y = AX

    size: 8KB/32KB/128KB/512KB/8MB per Pseudo-Channel 
    
'''

# Scaling Factor: 1 (x4), 2 (x8), 4 (x16)
def axpby_pch(f, per_pch_bytes, scaling):
    '''DBX-DIMM AXPBY: Z = aX + bY (BK interleaving)'''
    iteration, num_working_bg, opsize = cal_it_v3(per_pch_bytes, scaling)
    num_banks = int(NUM_BANK)
    if iteration >= num_banks:
        iterations_per_bk = iteration // num_banks
    else:
        iterations_per_bk = 1
        num_banks = iteration  # Use fewer banks when iteration < num_banks
    print(f"Working Bank Group: {num_working_bg}")
    print(f"Iteration: {iteration}, iter_per_bk: {iterations_per_bk}")

    # Inst (NDP Unit) — BK-unrolled, channel-interleaved
    all_ndp_inst_lists = []
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            ndp_inst_list = []
            for bk in range(num_banks):
                iters_this_bk = iterations_per_bk + (1 if bk < (iteration % num_banks) else 0)
                if iters_this_bk == 0: continue
                jump_pc = len(ndp_inst_list)
                for bg in range(num_working_bg):
                    ndp_inst_list.append(inst(ndp_inst_opcode["LOAD_MUL"],opsize,0,bg,bk,0,0,0))
                for bg in range(num_working_bg):
                    ndp_inst_list.append(inst(ndp_inst_opcode["SCALE_ADD"],opsize,1,bg,bk,0,0,0))
                for bg in range(num_working_bg):
                    ndp_inst_list.append(inst(ndp_inst_opcode["WBD"],opsize,2,bg,bk,0,0,0))
                if iters_this_bk > 1:
                    ndp_inst_list.append(inst(ndp_inst_opcode["LOOP"],0,0,0,0,(iters_this_bk-1),jump_pc,0))
            ndp_inst_list.append(inst(ndp_inst_opcode["EXIT"],0,0,0,0,0,0,0))
            if len(ndp_inst_list) >= 1024:
                print("Error: Over NDP Instruction Memory")
                exit(1)
            all_ndp_inst_lists.append(ndp_inst_list)
    dump_ndp_inst_interleaved(f, all_ndp_inst_lists)

    # AccInst (Host DRAM access) — BK-unrolled
    acc_inst_list = [[]]
    acc_inst_list_num = [[]]
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            acc_inst_list.append([])
            acc_inst_list_num.append(0)
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            idx = ch * int(NUM_PSEUDOCHANNEL) + pch
            for bk in range(num_banks):
                iters_this_bk = iterations_per_bk + (1 if bk < (iteration % num_banks) else 0)
                if iters_this_bk == 0: continue
                acc_inst_list[idx].append(acc_inst_set_base(0, 5000))
                acc_inst_list[idx].append(acc_inst_set_base(1, 6000))
                acc_inst_list[idx].append(acc_inst_set_base(2, 7000))
                acc_inst_list[idx].append(acc_inst_set_loop(0, max(0, iters_this_bk - 1)))
                jump_pc = len(acc_inst_list[idx])
                for bg in range(num_working_bg):
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["RD"],opsize,ch,pch,bg,bk,undirect_row(0,0),0,0,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                for bg in range(num_working_bg):
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["RD"],opsize,ch,pch,bg,bk,undirect_row(1,0),0,1,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                for bg in range(num_working_bg):
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["WR"],opsize,ch,pch,bg,bk,undirect_row(2,0),0,2,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                if iters_this_bk > 1:
                    acc_inst_list[idx].append(acc_inst_inc_base(0, 1))
                    acc_inst_list[idx].append(acc_inst_inc_base(1, 1))
                    acc_inst_list[idx].append(acc_inst_inc_base(2, 1))
                    acc_inst_list[idx].append(acc_inst_loop(0, jump_pc))
            acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["DONE"],0,0,0,0,0,0,0,0,0))
    desc_counts = dump_ndp_acc_inst_per_pch(f, acc_inst_list)
    write_ndp_start(f, desc_counts)
    return

# AXPBYPCZ  : W = aX + bB + zZ
def axpbypcz_pch(f, per_pch_bytes, scaling):
    '''DBX-DIMM AXPBYPCZ: W = aX + bB + cZ (BK interleaving)'''
    iteration, num_working_bg, opsize = cal_it_v3(per_pch_bytes, scaling)
    num_banks = int(NUM_BANK)
    if iteration >= num_banks:
        iterations_per_bk = iteration // num_banks
    else:
        iterations_per_bk = 1
        num_banks = iteration  # Use fewer banks when iteration < num_banks
    print(f"Working Bank Group: {num_working_bg}")
    print(f"Iteration: {iteration}, iter_per_bk: {iterations_per_bk}")

    all_ndp_inst_lists = []
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            ndp_inst_list = []
            for bk in range(num_banks):
                iters_this_bk = iterations_per_bk + (1 if bk < (iteration % num_banks) else 0)
                if iters_this_bk == 0: continue
                jump_pc = len(ndp_inst_list)
                for bg in range(num_working_bg):
                    ndp_inst_list.append(inst(ndp_inst_opcode["LOAD_MUL"],opsize,0,bg,bk,0,0,0))
                for bg in range(num_working_bg):
                    ndp_inst_list.append(inst(ndp_inst_opcode["SCALE_ADD"],opsize,1,bg,bk,0,0,0))
                for bg in range(num_working_bg):
                    ndp_inst_list.append(inst(ndp_inst_opcode["SCALE_ADD"],opsize,2,bg,bk,0,0,0))
                for bg in range(num_working_bg):
                    ndp_inst_list.append(inst(ndp_inst_opcode["WBD"],opsize,3,bg,bk,0,0,0))
                if iters_this_bk > 1:
                    ndp_inst_list.append(inst(ndp_inst_opcode["LOOP"],0,0,0,0,(iters_this_bk-1),jump_pc,0))
            ndp_inst_list.append(inst(ndp_inst_opcode["EXIT"],0,0,0,0,0,0,0))
            if len(ndp_inst_list) >= 1024:
                print("Error: Over NDP Instruction Memory")
                exit(1)
            all_ndp_inst_lists.append(ndp_inst_list)
    dump_ndp_inst_interleaved(f, all_ndp_inst_lists)

    acc_inst_list = [[]]
    acc_inst_list_num = [[]]
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            acc_inst_list.append([])
            acc_inst_list_num.append(0)
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            idx = ch * int(NUM_PSEUDOCHANNEL) + pch
            for bk in range(num_banks):
                iters_this_bk = iterations_per_bk + (1 if bk < (iteration % num_banks) else 0)
                if iters_this_bk == 0: continue
                acc_inst_list[idx].append(acc_inst_set_base(0, 5000))
                acc_inst_list[idx].append(acc_inst_set_base(1, 6000))
                acc_inst_list[idx].append(acc_inst_set_base(2, 7000))
                acc_inst_list[idx].append(acc_inst_set_base(3, 8000))
                acc_inst_list[idx].append(acc_inst_set_loop(0, max(0, iters_this_bk - 1)))
                jump_pc = len(acc_inst_list[idx])
                for bg in range(num_working_bg):
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["RD"],opsize,ch,pch,bg,bk,undirect_row(0,0),0,0,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                for bg in range(num_working_bg):
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["RD"],opsize,ch,pch,bg,bk,undirect_row(1,0),0,1,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                for bg in range(num_working_bg):
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["RD"],opsize,ch,pch,bg,bk,undirect_row(2,0),0,2,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                for bg in range(num_working_bg):
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["WR"],opsize,ch,pch,bg,bk,undirect_row(3,0),0,3,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                if iters_this_bk > 1:
                    acc_inst_list[idx].append(acc_inst_inc_base(0, 1))
                    acc_inst_list[idx].append(acc_inst_inc_base(1, 1))
                    acc_inst_list[idx].append(acc_inst_inc_base(2, 1))
                    acc_inst_list[idx].append(acc_inst_inc_base(3, 1))
                    acc_inst_list[idx].append(acc_inst_loop(0, jump_pc))
            acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["DONE"],0,0,0,0,0,0,0,0,0))
    desc_counts = dump_ndp_acc_inst_per_pch(f, acc_inst_list)
    write_ndp_start(f, desc_counts)
    return

# AXPY      : Y = aY + X
def axpy_pch(f, per_pch_bytes, scaling):
    '''DBX-DIMM AXPY: Z = aX + Y (BK interleaving)'''
    iteration, num_working_bg, opsize = cal_it_v3(per_pch_bytes, scaling)
    num_banks = int(NUM_BANK)
    if iteration >= num_banks:
        iterations_per_bk = iteration // num_banks
    else:
        iterations_per_bk = 1
        num_banks = iteration  # Use fewer banks when iteration < num_banks
    print(f"Working Bank Group: {num_working_bg}")
    print(f"Iteration: {iteration}, iter_per_bk: {iterations_per_bk}")

    all_ndp_inst_lists = []
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            ndp_inst_list = []
            for bk in range(num_banks):
                iters_this_bk = iterations_per_bk + (1 if bk < (iteration % num_banks) else 0)
                if iters_this_bk == 0: continue
                jump_pc = len(ndp_inst_list)
                for bg in range(num_working_bg):
                    ndp_inst_list.append(inst(ndp_inst_opcode["LOAD_MUL"],opsize,0,bg,bk,0,0,0))
                for bg in range(num_working_bg):
                    ndp_inst_list.append(inst(ndp_inst_opcode["ADD"],opsize,1,bg,bk,0,0,0))
                for bg in range(num_working_bg):
                    ndp_inst_list.append(inst(ndp_inst_opcode["WBD"],opsize,2,bg,bk,0,0,0))
                if iters_this_bk > 1:
                    ndp_inst_list.append(inst(ndp_inst_opcode["LOOP"],0,0,0,0,(iters_this_bk-1),jump_pc,0))
            ndp_inst_list.append(inst(ndp_inst_opcode["EXIT"],0,0,0,0,0,0,0))
            if len(ndp_inst_list) >= 1024:
                print("Error: Over NDP Instruction Memory")
                exit(1)
            all_ndp_inst_lists.append(ndp_inst_list)
    dump_ndp_inst_interleaved(f, all_ndp_inst_lists)

    acc_inst_list = [[]]
    acc_inst_list_num = [[]]
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            acc_inst_list.append([])
            acc_inst_list_num.append(0)
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            idx = ch * int(NUM_PSEUDOCHANNEL) + pch
            for bk in range(num_banks):
                iters_this_bk = iterations_per_bk + (1 if bk < (iteration % num_banks) else 0)
                if iters_this_bk == 0: continue
                acc_inst_list[idx].append(acc_inst_set_base(0, 5000))
                acc_inst_list[idx].append(acc_inst_set_base(1, 6000))
                acc_inst_list[idx].append(acc_inst_set_base(2, 7000))
                acc_inst_list[idx].append(acc_inst_set_loop(0, max(0, iters_this_bk - 1)))
                jump_pc = len(acc_inst_list[idx])
                for bg in range(num_working_bg):
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["RD"],opsize,ch,pch,bg,bk,undirect_row(0,0),0,0,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                for bg in range(num_working_bg):
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["RD"],opsize,ch,pch,bg,bk,undirect_row(1,0),0,1,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                for bg in range(num_working_bg):
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["WR"],opsize,ch,pch,bg,bk,undirect_row(2,0),0,2,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                if iters_this_bk > 1:
                    acc_inst_list[idx].append(acc_inst_inc_base(0, 1))
                    acc_inst_list[idx].append(acc_inst_inc_base(1, 1))
                    acc_inst_list[idx].append(acc_inst_inc_base(2, 1))
                    acc_inst_list[idx].append(acc_inst_loop(0, jump_pc))
            acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["DONE"],0,0,0,0,0,0,0,0,0))
    desc_counts = dump_ndp_acc_inst_per_pch(f, acc_inst_list)
    write_ndp_start(f, desc_counts)
    return

# COPY      : Y = X
def copy_pch(f, per_pch_bytes, scaling):
    '''DBX-DIMM COPY: Z = X (BK interleaving)'''
    iteration, num_working_bg, opsize = cal_it_v3(per_pch_bytes, scaling)
    num_banks = int(NUM_BANK)
    if iteration >= num_banks:
        iterations_per_bk = iteration // num_banks
    else:
        iterations_per_bk = 1
        num_banks = iteration  # Use fewer banks when iteration < num_banks
    print(f"Working Bank Group: {num_working_bg}")
    print(f"Iteration: {iteration}, iter_per_bk: {iterations_per_bk}")

    all_ndp_inst_lists = []
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            ndp_inst_list = []
            for bk in range(num_banks):
                iters_this_bk = iterations_per_bk + (1 if bk < (iteration % num_banks) else 0)
                if iters_this_bk == 0: continue
                jump_pc = len(ndp_inst_list)
                for bg in range(num_working_bg):
                    ndp_inst_list.append(inst(ndp_inst_opcode["LOAD"],opsize,0,bg,bk,0,0,0))
                for bg in range(num_working_bg):
                    ndp_inst_list.append(inst(ndp_inst_opcode["WBD"],opsize,2,bg,bk,0,0,0))
                if iters_this_bk > 1:
                    ndp_inst_list.append(inst(ndp_inst_opcode["LOOP"],0,0,0,0,(iters_this_bk-1),jump_pc,0))
            ndp_inst_list.append(inst(ndp_inst_opcode["EXIT"],0,0,0,0,0,0,0))
            if len(ndp_inst_list) >= 1024:
                print("Error: Over NDP Instruction Memory")
                exit(1)
            all_ndp_inst_lists.append(ndp_inst_list)
    dump_ndp_inst_interleaved(f, all_ndp_inst_lists)

    acc_inst_list = [[]]
    acc_inst_list_num = [[]]
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            acc_inst_list.append([])
            acc_inst_list_num.append(0)
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            idx = ch * int(NUM_PSEUDOCHANNEL) + pch
            for bk in range(num_banks):
                iters_this_bk = iterations_per_bk + (1 if bk < (iteration % num_banks) else 0)
                if iters_this_bk == 0: continue
                acc_inst_list[idx].append(acc_inst_set_base(0, 5000))
                acc_inst_list[idx].append(acc_inst_set_base(1, 7000))
                acc_inst_list[idx].append(acc_inst_set_loop(0, max(0, iters_this_bk - 1)))
                jump_pc = len(acc_inst_list[idx])
                for bg in range(num_working_bg):
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["RD"],opsize,ch,pch,bg,bk,undirect_row(0,0),0,0,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                for bg in range(num_working_bg):
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["WR"],opsize,ch,pch,bg,bk,undirect_row(1,0),0,2,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                if iters_this_bk > 1:
                    acc_inst_list[idx].append(acc_inst_inc_base(0, 1))
                    acc_inst_list[idx].append(acc_inst_inc_base(1, 1))
                    acc_inst_list[idx].append(acc_inst_loop(0, jump_pc))
            acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["DONE"],0,0,0,0,0,0,0,0,0))
    desc_counts = dump_ndp_acc_inst_per_pch(f, acc_inst_list)
    write_ndp_start(f, desc_counts)
    return


# XMY       : Y = X ⨀ Y
def xmy_pch(f, per_pch_bytes, scaling):
    '''DBX-DIMM XMY: Z = X ⨀ Y (BK interleaving)'''
    iteration, num_working_bg, opsize = cal_it_v3(per_pch_bytes, scaling)
    num_banks = int(NUM_BANK)
    if iteration >= num_banks:
        iterations_per_bk = iteration // num_banks
    else:
        iterations_per_bk = 1
        num_banks = iteration  # Use fewer banks when iteration < num_banks
    print(f"Working Bank Group: {num_working_bg}")
    print(f"Iteration: {iteration}, iter_per_bk: {iterations_per_bk}")

    all_ndp_inst_lists = []
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            ndp_inst_list = []
            for bk in range(num_banks):
                iters_this_bk = iterations_per_bk + (1 if bk < (iteration % num_banks) else 0)
                if iters_this_bk == 0: continue
                jump_pc = len(ndp_inst_list)
                for bg in range(num_working_bg):
                    ndp_inst_list.append(inst(ndp_inst_opcode["LOAD"],opsize,0,bg,bk,0,0,0))
                for bg in range(num_working_bg):
                    ndp_inst_list.append(inst(ndp_inst_opcode["MUL"],opsize,1,bg,bk,0,0,0))
                for bg in range(num_working_bg):
                    ndp_inst_list.append(inst(ndp_inst_opcode["WBD"],opsize,2,bg,bk,0,0,0))
                if iters_this_bk > 1:
                    ndp_inst_list.append(inst(ndp_inst_opcode["LOOP"],0,0,0,0,(iters_this_bk-1),jump_pc,0))
            ndp_inst_list.append(inst(ndp_inst_opcode["EXIT"],0,0,0,0,0,0,0))
            if len(ndp_inst_list) >= 1024:
                print("Error: Over NDP Instruction Memory")
                exit(1)
            all_ndp_inst_lists.append(ndp_inst_list)
    dump_ndp_inst_interleaved(f, all_ndp_inst_lists)

    acc_inst_list = [[]]
    acc_inst_list_num = [[]]
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            acc_inst_list.append([])
            acc_inst_list_num.append(0)
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            idx = ch * int(NUM_PSEUDOCHANNEL) + pch
            for bk in range(num_banks):
                iters_this_bk = iterations_per_bk + (1 if bk < (iteration % num_banks) else 0)
                if iters_this_bk == 0: continue
                acc_inst_list[idx].append(acc_inst_set_base(0, 5000))
                acc_inst_list[idx].append(acc_inst_set_base(1, 6000))
                acc_inst_list[idx].append(acc_inst_set_base(2, 7000))
                acc_inst_list[idx].append(acc_inst_set_loop(0, max(0, iters_this_bk - 1)))
                jump_pc = len(acc_inst_list[idx])
                for bg in range(num_working_bg):
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["RD"],opsize,ch,pch,bg,bk,undirect_row(0,0),0,0,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                for bg in range(num_working_bg):
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["RD"],opsize,ch,pch,bg,bk,undirect_row(1,0),0,1,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                for bg in range(num_working_bg):
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["WR"],opsize,ch,pch,bg,bk,undirect_row(2,0),0,2,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                if iters_this_bk > 1:
                    acc_inst_list[idx].append(acc_inst_inc_base(0, 1))
                    acc_inst_list[idx].append(acc_inst_inc_base(1, 1))
                    acc_inst_list[idx].append(acc_inst_inc_base(2, 1))
                    acc_inst_list[idx].append(acc_inst_loop(0, jump_pc))
            acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["DONE"],0,0,0,0,0,0,0,0,0))
    desc_counts = dump_ndp_acc_inst_per_pch(f, acc_inst_list)
    write_ndp_start(f, desc_counts)
    return

# DOT       : c = X·Y
def dot_pch(f, per_pch_bytes, scaling):
    '''DBX-DIMM DOT: c = X·Y (BK interleaving)'''
    iteration, num_working_bg, opsize = cal_it_v3(per_pch_bytes, scaling)
    num_banks = int(NUM_BANK)
    if iteration >= num_banks:
        iterations_per_bk = iteration // num_banks
    else:
        iterations_per_bk = 1
        num_banks = iteration  # Use fewer banks when iteration < num_banks
    print(f"Working Bank Group: {num_working_bg}")
    print(f"Iteration: {iteration}, iter_per_bk: {iterations_per_bk}")
    print(f"opsize: {opsize}")

    all_ndp_inst_lists = []
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            ndp_inst_list = []
            for bk in range(num_banks):
                iters_this_bk = iterations_per_bk + (1 if bk < (iteration % num_banks) else 0)
                if iters_this_bk == 0: continue
                jump_pc = len(ndp_inst_list)
                for bg in range(num_working_bg):
                    ndp_inst_list.append(inst(ndp_inst_opcode["LOAD"],opsize,0,bg,bk,0,0,0))
                for bg in range(num_working_bg):
                    ndp_inst_list.append(inst(ndp_inst_opcode["MAC"],opsize,1,bg,bk,0,0,0))
                ndp_inst_list.append(inst(ndp_inst_opcode["SELF_EXEC_ON"],0,0,0,0,0,0,0))
                if num_working_bg > 1:
                    ndp_inst_list.append(inst(ndp_inst_opcode["T_V_RED"],(2*num_working_bg),0,0,0,0,0,0))
                    ndp_inst_list.append(inst(ndp_inst_opcode["BARRIER"],0,0,0,0,0,0,0))
                ndp_inst_list.append(inst(ndp_inst_opcode["T_ADD"],0,0,0,0,0,0,0))
                ndp_inst_list.append(inst(ndp_inst_opcode["BARRIER"],0,0,0,0,0,0,0))
                ndp_inst_list.append(inst(ndp_inst_opcode["T_S_RED"],0,0,0,0,0,0,0))
                ndp_inst_list.append(inst(ndp_inst_opcode["BARRIER"],0,0,0,0,0,0,0))
                ndp_inst_list.append(inst(ndp_inst_opcode["SELF_EXEC_OFF"],0,0,0,0,0,0,0))
                ndp_inst_list.append(inst(ndp_inst_opcode["WBD"],0,2,0,bk,0,0,0))
                if iters_this_bk > 1:
                    ndp_inst_list.append(inst(ndp_inst_opcode["LOOP"],0,0,0,0,(iters_this_bk-1),jump_pc,0))
            ndp_inst_list.append(inst(ndp_inst_opcode["EXIT"],0,0,0,0,0,0,0))
            if len(ndp_inst_list) >= 1024:
                print("Error: Over NDP Instruction Memory")
                exit(1)
            all_ndp_inst_lists.append(ndp_inst_list)
    dump_ndp_inst_interleaved(f, all_ndp_inst_lists)

    acc_inst_list = [[]]
    acc_inst_list_num = [[]]
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            acc_inst_list.append([])
            acc_inst_list_num.append(0)
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            idx = ch * int(NUM_PSEUDOCHANNEL) + pch
            for bk in range(num_banks):
                iters_this_bk = iterations_per_bk + (1 if bk < (iteration % num_banks) else 0)
                if iters_this_bk == 0: continue
                acc_inst_list[idx].append(acc_inst_set_base(0, 5000))
                acc_inst_list[idx].append(acc_inst_set_base(1, 6000))
                acc_inst_list[idx].append(acc_inst_set_base(2, 7000))
                acc_inst_list[idx].append(acc_inst_set_loop(0, max(0, iters_this_bk - 1)))
                jump_pc = len(acc_inst_list[idx])
                for bg in range(num_working_bg):
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["RD"],opsize,ch,pch,bg,bk,undirect_row(0,0),0,0,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                for bg in range(num_working_bg):
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["RD"],opsize,ch,pch,bg,bk,undirect_row(1,0),0,1,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["WAIT"],0,0,0,0,0,0,0,0,100))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["WR"],0,ch,pch,0,bk,undirect_row(2,0),0,2,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                if iters_this_bk > 1:
                    acc_inst_list[idx].append(acc_inst_inc_base(0, 1))
                    acc_inst_list[idx].append(acc_inst_inc_base(1, 1))
                    acc_inst_list[idx].append(acc_inst_inc_base(2, 1))
                    acc_inst_list[idx].append(acc_inst_loop(0, jump_pc))
            acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["DONE"],0,0,0,0,0,0,0,0,0))
    desc_counts = dump_ndp_acc_inst_per_pch(f, acc_inst_list)
    write_ndp_start(f, desc_counts)
    return

def dump_ivf_query(f):
    """Host writes the Input Vector (query) into each NDP unit's data memory (VMA).

    Magic-path write: row=NDP_ROW (max row) routes to the NDP unit; bg<=ndp_dat_mem,
    bk=NDP_DAT0_MEM_BK lands in the NDP data memory region (timing-only, data not stored).
    The 128-dim query splits into 4 IPVs (32 FP16 = 64B each); IPV_j → BG_j, col 0.
    Written by the HOST (not an NDP LOAD), so the compute SUB reads only X (list vector) from DRAM.
    """
    payload = [0] * 8   # 64B = one IPV (32 FP16); values irrelevant to the timing model
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            for bg in range(IVF_NUM_PV_GROUPS):
                addr = encode_address(ch, pch, 0, bg, NDP_DAT0_MEM_BK, NDP_ROW, 0)
                write_trace(f, 'ST', addr, payload)


IVF_LOOP_MAX = 1024   # max body executions per single LOOP (10-bit iter field: 0..1023 → +1)

def ivf_factor_loop(n, cap=IVF_LOOP_MAX):
    """Factor a loop trip-count n into (inner, outer) with inner*outer == n and both <= cap,
    so it can be emitted as a 2-level nested loop (ramulator2 supports up to 8 nested
    loop counters). Returns (n, 1) when n <= cap (single loop). If no exact factorization
    fits in cap^2 (rare; only for prime n in (cap, cap^2)), rounds outer up (tiny overshoot)."""
    if n <= cap:
        return n, 1
    for inner in range(cap, 0, -1):
        if n % inner == 0 and n // inner <= cap:
            return inner, n // inner
    outer = math.ceil(n / cap)          # fallback: overshoot by outer*cap - n
    return cap, outer


# IVF Scan   : d_L2(query, list_vectors) = sum (x - y)^2
def ivf_scan_pch(f, dataset_label):
    '''
    DBX-DIMM IVF Scan: squared-L2 distance between a query and inverted-list vectors.

    Layout (per IVF_SCAN_NDP design):
      - 1 inverted list (~sqrt(N) vectors) distributed across all DBX (PCH) units.
      - Each vector: 128 dim, 8 PVs spread over 4 BG (2 PV/BG); 64 vectors per DRAM row
        → per BG-row = {PV(2j),PV(2j+1)} x 64 = 128 cols.
      - Input Vector (query) is WRITTEN BY THE HOST into the NDP data memory / VMA
        (dump_ivf_query) — not loaded by the NDP from DRAM.
      - Per row: SUB (= ADD with negated query) → T_MUL_REC (square + reduce, 64 partial-L2/BG)
                 → T_ADD (cross-BG reduce → 64 full L2) → WBD (write 64 distances).
    SUB is realized with ADD (opcode 3): X from DRAM, Y = -query from host-written VMA.
    '''
    N = ivf_dataset_N[dataset_label]
    nlist = round(math.sqrt(N))
    list_size = round(N / nlist)                       # ~ sqrt(N) vectors per inverted list
    num_pch = int(NUM_CHANNEL) * int(NUM_PSEUDOCHANNEL)

    total_vectors   = IVF_NPROBE * list_size
    vectors_per_pch = math.ceil(total_vectors / num_pch)
    rows            = max(1, math.ceil(vectors_per_pch / IVF_VECTORS_PER_ROW))

    bk         = NDP_TARGET_BK
    n_pv_grp   = IVF_NUM_PV_GROUPS                      # 4 BG hold the 8 PVs (2 PV/BG)
    opsize_sub = 2 * IVF_VECTORS_PER_ROW - 1           # 128 cols (64 vec x 2 cols) → 127
    opsize_red = IVF_VECTORS_PER_ROW - 1               # 64 partial-L2 outputs → 63
    opsize_wr  = 1                                      # 64 FP16 distances = 2 cols → 1

    # The LOOP iteration field is 10-bit (max body execs per LOOP = 1024). ramulator2
    # supports up to 8 nested loop counters (compute: loop_cnt_per_pch[pch*8+id];
    # AccInst: hsnc_loop_cnt_reg[8]); when rows > 1024 split into inner×outer.
    inner_r, outer_r = ivf_factor_loop(rows)

    print(f"  IVF Scan {dataset_label}: N={N}, nlist={nlist}, list_size={list_size}, "
          f"nprobe={IVF_NPROBE}, num_pch={num_pch}, vec/pch={vectors_per_pch}, rows={rows}"
          + (f"  [nested inner={inner_r}×outer={outer_r}]" if outer_r > 1 else ""))

    LIST_ROW, OUT_ROW = 5000, 7000

    # ---- Inst_Slot (compute) stream, per PCH ----
    all_ndp_inst_lists = []
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            il = []
            # Input Vector (query) is HOST-written into VMA (dump_ivf_query) — no NDP LOAD.
            jump_pc = len(il)   # loop start (PC 0)
            # SUB = ADD(X from DRAM, Y = -query from host-written VMA), id=1
            for bg in range(n_pv_grp):
                il.append(inst(ndp_inst_opcode["ADD"], opsize_sub, 1, bg, bk, 0, 0, 0))
            il.append(inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0, 0))
            il.append(inst(ndp_inst_opcode["SELF_EXEC_ON"], 0, 0, 0, 0, 0, 0, 0))
            # square + reduce per BG → 64 partial-L2 (id=2, self-exec)
            for bg in range(n_pv_grp):
                il.append(inst(ndp_inst_opcode["T_MUL_REC"], opsize_red, 2, bg, bk, 0, 0, 0))
            il.append(inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0, 0))
            # cross-BG reduction → 64 full L2 (one T_ADD per BG, per design doc)
            for bg in range(n_pv_grp):
                il.append(inst(ndp_inst_opcode["T_ADD"], opsize_red, 2, bg, bk, 0, 0, 0))
            il.append(inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0, 0))
            il.append(inst(ndp_inst_opcode["SELF_EXEC_OFF"], 0, 0, 0, 0, 0, 0, 0))
            # write 64 distances (id=3)
            il.append(inst(ndp_inst_opcode["WBD"], opsize_wr, 3, 0, bk, 0, 0, 0))
            # Loop the body `rows` times. Compute LOOP uses in-place counters indexed by id
            # (auto-reset on loop-end), so nesting = inner(id=0) then outer(id=1), both → jump_pc.
            if outer_r > 1:
                il.append(inst(ndp_inst_opcode["LOOP"], 0, 0, 0, 0, (inner_r - 1), jump_pc, 0))  # inner (id=0)
                il.append(inst(ndp_inst_opcode["LOOP"], 0, 1, 0, 0, (outer_r - 1), jump_pc, 0))  # outer (id=1)
            elif rows > 1:
                il.append(inst(ndp_inst_opcode["LOOP"], 0, 0, 0, 0, (rows - 1), jump_pc, 0))
            il.append(inst(ndp_inst_opcode["EXIT"], 0, 0, 0, 0, 0, 0, 0))
            if len(il) >= 1024:
                print("Error: Over NDP Instruction Memory")
                exit(1)
            all_ndp_inst_lists.append(il)

    # Host writes the Input Vector (query) into each NDP unit's data memory (VMA)
    dump_ivf_query(f)
    dump_ndp_inst_interleaved(f, all_ndp_inst_lists)

    # ---- AccInst (memory access) stream, per PCH ----
    acc = [[] for _ in range(num_pch)]
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            idx = ch * int(NUM_PSEUDOCHANNEL) + pch
            acc[idx].append(acc_inst_set_base(1, LIST_ROW))    # vector-list base
            acc[idx].append(acc_inst_set_base(2, OUT_ROW))     # output base
            # (Input Vector is host-written into VMA — no query RD here)
            def _emit_body():
                for bg in range(n_pv_grp):
                    acc[idx].append(acc_inst(ndp_acc_inst_opcode["RD"], opsize_sub, ch, pch, bg, bk, undirect_row(1, 0), 0, 1, 0, mode=1))
                acc[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"], 0, 0, 0, 0, 0, 0, 0, 0, 0))
                acc[idx].append(acc_inst(ndp_acc_inst_opcode["WAIT"], 0, 0, 0, 0, 0, 0, 0, 0, 100))
                acc[idx].append(acc_inst(ndp_acc_inst_opcode["WR"], opsize_wr, ch, pch, 0, bk, undirect_row(2, 0), 0, 3, 0, mode=1))
                acc[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"], 0, 0, 0, 0, 0, 0, 0, 0, 0))
                acc[idx].append(acc_inst_inc_base(1, 1))       # next row of 64 vectors
                acc[idx].append(acc_inst_inc_base(2, 1))       # next output slot
            if outer_r > 1:
                # 2-level nested loop (cnt_reg 1 = outer, cnt_reg 0 = inner). SET_LOOP(0) is
                # re-issued at the top of each outer iteration to reset the inner counter.
                acc[idx].append(acc_inst_set_loop(1, outer_r - 1))    # outer trip count
                outer_start = len(acc[idx])
                acc[idx].append(acc_inst_set_loop(0, inner_r - 1))    # inner trip count (reset per outer)
                inner_start = len(acc[idx])
                _emit_body()
                acc[idx].append(acc_inst_loop(0, inner_start))        # inner LOOP (cnt_reg 0)
                acc[idx].append(acc_inst_loop(1, outer_start))        # outer LOOP (cnt_reg 1)
            else:
                # single loop over `rows` rows of 64 vectors
                acc[idx].append(acc_inst_set_loop(0, max(0, rows - 1)))
                jump = len(acc[idx])
                _emit_body()
                if rows > 1:
                    acc[idx].append(acc_inst_loop(0, jump))
            acc[idx].append(acc_inst(ndp_acc_inst_opcode["DONE"], 0, 0, 0, 0, 0, 0, 0, 0, 0))
    desc_counts = dump_ndp_acc_inst_per_pch(f, acc)
    write_ndp_start(f, desc_counts)
    return


# IVF Scan (FP16 input + fused SUB_MUL_S_RED) : d_L2 = sum (x - y)^2
def ivf_scan_fp16_pch(f, dataset_label, num_dimm=1):
    '''
    FP16 IVF Scan using the fused SUB_MUL_S_RED NDP instruction.

    num_dimm scales the DBX channel count (NUM_CHANNEL = 2 CH/DIMM × num_dimm), so the
    fixed inverted list (~sqrt(N) vectors) is spread across more PCH units
    (num_pch = NUM_CHANNEL × NUM_PSEUDOCHANNEL = 8 × num_dimm) → fewer vec/pch and
    inner_iters per unit. Loop body / opsizes are unchanged; only the trip count scales.

    Differences vs ivf_scan_pch (FP32):
      - Input vectors are stored as FP16 (256B/vec) in DRAM — no FP32→FP16 conversion on read.
      - The SUB (X - query), square (MUL), and per-vector scalar-reduce are fused into a
        SINGLE compute op (SUB_MUL_S_RED) that reads X from DRAM. This replaces the FP32
        ADD(=SUB) + T_MUL_REC pair with one instruction.
      - Final-L2 results are buffered in NMA data memory (VMA) across up to P_LOOP (=11)
        inner iterations, then 4 batched WBD flush them (amortized write-back).

    FP16 vector = 256B = 4 col, split into 4 partial vectors (32-dim = 1 col each), 1 PV per BG.
    So each inner-loop iteration scans 128 vectors (one 128-col row per BG, 4 col/vec = 256B/vec).
    This is exactly HALF the per-vector DRAM reads of FP32 (8 col/vec = 512B/vec).

    Per inner-loop iteration (one full DRAM row per BG, 128 cols, opsize=127):
        SUB_MUL_S_RED  BGj/BK0 (id=1, opsize=127)  → 128 partial-L2 per BG (1 col=32-dim PV→1 partial)
        BARRIER                                     (drains the 4 reads, stays issuable for HSNC WAIT)
        SELF_EXEC_ON
        T_ADD          BG0/BK0 (id=2, opsize=127)   → BG0 += BG1
        T_ADD          BG2/BK0 (id=2, opsize=127)   → BG2 += BG3
        BARRIER
        T_ADD          BG0/BK0 (id=2, opsize=127)   → BG0 += BG2 = 128 final-L2
        SELF_EXEC_OFF                               (implicit barrier: drains the T_ADDs)
    After P_LOOP iterations (batched flush; 128 final-L2/loop ÷ 4 BG = 1 col/BG/loop):
        WBD            BGj/BK0 (id=3, opsize=P_LOOP-1)   one per BG (P_LOOP cols each)

    The query is host-written into VMA (dump_ivf_query); SUB_MUL_S_RED reads only X from DRAM.
    AccInst RD (id=1) / WR (id=3) are matched to the compute ops by (id, bg, bk).
    '''
    # DIMM scaling: set channel count from num_dimm so num_pch scales accordingly.
    global NUM_DIMM, NUM_CHANNEL
    NUM_DIMM = num_dimm
    NUM_CHANNEL = int(NUM_CH_PER_DIMM * NUM_DIMM)

    N = ivf_dataset_N[dataset_label]
    nlist = round(math.sqrt(N))
    list_size = round(N / nlist)                       # ~ sqrt(N) vectors per inverted list
    num_pch = int(NUM_CHANNEL) * int(NUM_PSEUDOCHANNEL)

    total_vectors   = IVF_NPROBE * list_size
    vectors_per_pch = math.ceil(total_vectors / num_pch)

    bk         = NDP_TARGET_BK
    n_pv_grp   = IVF_NUM_PV_GROUPS                      # 4 BG hold the partial vectors
    VPL          = IVF_FP16_L2_PER_LOOP                 # 128 vectors of DATA per full row (fixed)

    # DEVICE-WIDTH scaling (DBX_N x4/x8/x16 -> NDP_ACC_GRA = 1/2/4, set by config_scale_factor):
    # a wider DRAM die transfers NDP_ACC_GRA× more FP16 per column access, so the SAME 128-vec
    # row is scanned in 1/gra the column accesses. op_smsr/op_tadd (= #col accesses - 1) scale
    # DOWN with width: x4->(127,31), x8->(63,15), x16->(31,7). VPL (vectors of data per row) and
    # the DIMM-scaling/chunk structure are unchanged (work-conserving); only accesses-per-row drop.
    # This mirrors gemv_pch's x4/x8/x16 (opsize halves with width); IVF keeps all 4 PV-group BG
    # (the T_ADD tree needs 4) instead of gemv's BG-halving, so x16 reaches op_smsr=31.
    gra        = int(NDP_ACC_GRA)                       # 1 (x4) / 2 (x8) / 4 (x16)
    op_smsr    = (VPL // gra) - 1                       # 127 / 63 / 31 col accesses per BG
    op_tadd    = max(0, (VPL // gra) // 4 - 1)          # 31 / 15 / 7

    # WORK-CONSERVING across DIMM: each PCH scans EXACTLY vectors_per_pch vectors. Full 128-vec
    # rows use op_smsr above; the leftover (<128) is ONE partial row whose opsize is scaled down
    # (by vector count AND device width). num_pch × work stays ~constant per dataset per DIMM.
    n_full_rows  = vectors_per_pch // VPL               # full 128-vec rows
    rem_vecs     = vectors_per_pch %  VPL               # leftover vectors -> 1 partial row
    inner_iters  = n_full_rows + (1 if rem_vecs else 0) # informational

    def _opsizes(n_vec):
        """(SMSR, T_ADD) opsize = column accesses-1 for n_vec vectors at this device width
        (eff accesses = ceil(n_vec / gra); T_ADD keeps the /4 reduce ratio)."""
        eff = max(1, math.ceil(n_vec / gra))
        return eff - 1, max(0, eff // 4 - 1)

    # Full rows are chunked by P_LOOP_MAX (=11) for VMA-buffered batched WBD flush.
    P          = IVF_FP16_P_LOOP_MAX
    num_full   = n_full_rows // P
    remainder  = n_full_rows %  P
    chunks     = [P] * num_full + ([remainder] if remainder else [])

    # Guard: WBD/WR opsize (= P_LOOP-1 cols per BG) must fit the 7-bit opsize field (max 127).
    if IVF_FP16_WBD_COL_PER_LOOP * P - 1 > 127:
        print(f"Error: FP16 WBD opsize {IVF_FP16_WBD_COL_PER_LOOP * P - 1} exceeds 7-bit field (127). "
              f"Reduce IVF_FP16_P_LOOP_MAX.")
        exit(1)

    _rem_os = _opsizes(rem_vecs) if rem_vecs else (None, None)
    print(f"  IVF Scan FP16 {dataset_label} (x{4*gra}, gra={gra}): N={N}, nlist={nlist}, "
          f"list_size={list_size}, nprobe={IVF_NPROBE}, num_pch={num_pch}, vec/pch={vectors_per_pch}, "
          f"full_rows={n_full_rows}(op_smsr={op_smsr},op_tadd={op_tadd}; chunks={chunks}), partial_vecs={rem_vecs}"
          + (f" [partial op_smsr={_rem_os[0]}, op_tadd={_rem_os[1]}]" if rem_vecs else ""))

    LIST_ROW, OUT_ROW = 5000, 7000

    # When many chunks would overflow the 1024-entry inst memory (~16 insts/chunk → >64
    # chunks), collapse the uniform full (=P_LOOP) chunks into an outer LOOP (id=1) over a
    # single chunk body (ramulator2 supports nested loops); the remainder stays a tail chunk.
    nest_chunks = len(chunks) > 60

    # ---- Inst_Slot (compute) stream, per PCH ----
    all_ndp_inst_lists = []
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            il = []
            # Input Vector (query) is HOST-written into VMA (dump_ivf_query) — no NDP LOAD.
            def _emit_chunk_compute(citers, os=op_smsr, ot=op_tadd):
                inner_start = len(il)                  # inner loop body start PC
                for bg in range(n_pv_grp):
                    il.append(inst(ndp_inst_opcode["SUB_MUL_S_RED"], os, 1, bg, bk, 0, 0, 0))
                # BARRIER drains the 4 SUB_MUL_S_RED reads while staying in an "issuable" state.
                # (SELF_EXEC_ON's implicit drain sits in self_exec_wait, which is NOT issuable and
                #  deadlocks the HSNC's WAIT poll across loop iterations — same as FP32 ivf_scan_pch.)
                il.append(inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0, 0))
                il.append(inst(ndp_inst_opcode["SELF_EXEC_ON"], 0, 0, 0, 0, 0, 0, 0))
                il.append(inst(ndp_inst_opcode["T_ADD"], ot, 2, 0, bk, 0, 0, 0))   # BG0 += BG1
                il.append(inst(ndp_inst_opcode["T_ADD"], ot, 2, 2, bk, 0, 0, 0))   # BG2 += BG3
                il.append(inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0, 0))
                il.append(inst(ndp_inst_opcode["T_ADD"], ot, 2, 0, bk, 0, 0, 0))   # BG0 += BG2 = final
                il.append(inst(ndp_inst_opcode["SELF_EXEC_OFF"], 0, 0, 0, 0, 0, 0, 0))
                if citers > 1:                          # inner loop (id=0)
                    il.append(inst(ndp_inst_opcode["LOOP"], 0, 0, 0, 0, (citers - 1), inner_start, 0))
                # Batched write-back: 128 final/loop ÷ 4 BG = 1 col/BG/loop → citers cols/BG.
                wbd_opsize = IVF_FP16_WBD_COL_PER_LOOP * citers - 1
                for bg in range(n_pv_grp):
                    il.append(inst(ndp_inst_opcode["WBD"], wbd_opsize, 3, bg, bk, 0, 0, 0))
            if nest_chunks:
                chunk_start = len(il)
                _emit_chunk_compute(P)                  # one full (P_LOOP) chunk body
                if num_full > 1:                        # outer chunk loop (id=1)
                    il.append(inst(ndp_inst_opcode["LOOP"], 0, 1, 0, 0, (num_full - 1), chunk_start, 0))
                if remainder:
                    _emit_chunk_compute(remainder)      # tail chunk
            else:
                for chunk_iters in chunks:
                    _emit_chunk_compute(chunk_iters)
            # Partial row: leftover (<128) vectors with scaled-down opsize (work-conserving).
            if rem_vecs:
                os_p, ot_p = _opsizes(rem_vecs)
                _emit_chunk_compute(1, os_p, ot_p)
            il.append(inst(ndp_inst_opcode["EXIT"], 0, 0, 0, 0, 0, 0, 0))
            if len(il) >= 1024:
                print("Error: Over NDP Instruction Memory (FP16 IVF)")
                exit(1)
            all_ndp_inst_lists.append(il)

    # Host writes the Input Vector (query) into each NDP unit's data memory (VMA)
    dump_ivf_query(f)
    dump_ndp_inst_interleaved(f, all_ndp_inst_lists)

    # ---- AccInst (memory access) stream, per PCH ----
    acc = [[] for _ in range(num_pch)]
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            idx = ch * int(NUM_PSEUDOCHANNEL) + pch
            acc[idx].append(acc_inst_set_base(1, LIST_ROW))    # vector-list row base
            acc[idx].append(acc_inst_set_base(2, OUT_ROW))     # output row base
            def _emit_chunk_acc(citers, os=op_smsr):
                # Inner loop: one row (opsize=os) per BG, advance list row each iter.
                acc[idx].append(acc_inst_set_loop(0, max(0, citers - 1)))   # inner counter (reset per chunk)
                jump = len(acc[idx])
                for bg in range(n_pv_grp):
                    acc[idx].append(acc_inst(ndp_acc_inst_opcode["RD"], os, ch, pch, bg, bk, undirect_row(1, 0), 0, 1, 0, mode=1))
                acc[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"], 0, 0, 0, 0, 0, 0, 0, 0, 0))
                if citers > 1:
                    # Poll the NDP unit until it leaves self_exec (T_ADD done) before issuing the
                    # next iteration's reads (else SUB_MUL_S_RED slot id=1 is gone). Mirrors FP32 WAIT.
                    acc[idx].append(acc_inst(ndp_acc_inst_opcode["WAIT"], 0, 0, 0, 0, 0, 0, 0, 0, 100))
                    acc[idx].append(acc_inst_inc_base(1, 1))   # next row of vectors
                    acc[idx].append(acc_inst_loop(0, jump))    # inner LOOP (cnt_reg 0)
                # Batched write-back: citers cols per BG (1 col/loop) into the output region.
                acc[idx].append(acc_inst(ndp_acc_inst_opcode["WAIT"], 0, 0, 0, 0, 0, 0, 0, 0, 100))
                wbd_opsize = IVF_FP16_WBD_COL_PER_LOOP * citers - 1
                for bg in range(n_pv_grp):
                    acc[idx].append(acc_inst(ndp_acc_inst_opcode["WR"], wbd_opsize, ch, pch, bg, bk, undirect_row(2, 0), 0, 3, 0, mode=1))
                acc[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"], 0, 0, 0, 0, 0, 0, 0, 0, 0))
                acc[idx].append(acc_inst_inc_base(2, 1))       # next output row
            if nest_chunks:
                if num_full > 1:                               # outer chunk loop (cnt_reg 1)
                    acc[idx].append(acc_inst_set_loop(1, num_full - 1))
                    chunk_start = len(acc[idx])
                    _emit_chunk_acc(P)
                    acc[idx].append(acc_inst_loop(1, chunk_start))
                elif num_full == 1:
                    _emit_chunk_acc(P)
                if remainder:
                    _emit_chunk_acc(remainder)                 # tail chunk
            else:
                for chunk_iters in chunks:
                    _emit_chunk_acc(chunk_iters)
            # Partial row: leftover (<128) vectors, scaled RD opsize (work-conserving).
            if rem_vecs:
                os_p, _ = _opsizes(rem_vecs)
                _emit_chunk_acc(1, os_p)
            acc[idx].append(acc_inst(ndp_acc_inst_opcode["DONE"], 0, 0, 0, 0, 0, 0, 0, 0, 0))
    desc_counts = dump_ndp_acc_inst_per_pch(f, acc)
    write_ndp_start(f, desc_counts)
    return


# GEMV       : Z = GEMV

def gemv_pch(f, input_size, scaling):
    '''
        input_size (vector): 8KB(4K), 16KB(8K), 32KB(16K), 64KB(32K), 128KB(64K)
        Matrix Size(elements); 4K x 4K, 8K x 8K, 16K x 16K, ..
        Tile Size = ch x pch x BG?       
        Z = GEMV
        Scaling Factor 1, 2, 4
        row size: 8K or 16K
        Need Tiling 
        data memory: 32KB-> Max 4 Row
        --- Iteration (Big Tile)-------
        LOAD (Partial Vector)-> BARRIER -> 
        MAC (Partial Sum; 2 x num_working_bg) x # of Tiles (Vertical)

        WBD 1 
        ---
        Input: 8K
        BG0/ROW5000, BG0/ROW6000 -> BG0/ROW7000
        COL:0-127 or 0-63
        BG0-3/ROW5000, BG0-3/ROW6000 -> BG0/ROW7000
        COL:0-127 or 0-63                 
    '''
    print(f"Generating Memory Trace of GEMV Operation for NDP Ops")

    ndp_bk_idx = NDP_TARGET_BK

    # Based on the number of elements 
    # Each Element is FP16 (2B)
    if scaling == 4:
        row_size = 8192
        n_bg = 4
    else:
        row_size = 4096
        n_bg = 8

    print(f" - row_size: {row_size}") 
    # Data Memory Size: 32KB, 64KB, 128KB
    # elements per access 
    # x4:32, x8;64, x16; 128    
    if scaling == 1:
        max_p_vec_size  =  8192
        n_per_acc = 32
    elif scaling == 2:
        max_p_vec_size  =  8192 * 2
        n_per_acc = 64 
    else:
        max_p_vec_size  =  8192 * 4
        n_per_acc = 128 

    print(f" - max_p_vec_size: {max_p_vec_size}") 

    vec_size = int(mat_input_size_byte_list[input_size]/2)       
    print(f" - vec_size: {vec_size}") 

    if scaling == 1:
        opsize = 127
        max_opsize = 127
    else:
        opsize = 63
        max_opsize = 63


    # Partial Vector Size
    if max_p_vec_size > vec_size:
        p_vec_size = vec_size
        col_tile = 1
        if row_size > vec_size:
            row_vec_ratio = int(row_size/vec_size)
            opsize = int((opsize + 1)/row_vec_ratio) - 1
            print(f" - row_size {row_size} is larger then vec_size {vec_size}, so reduce opsize {max_opsize} -->  {opsize}")
    else:
        p_vec_size = max_p_vec_size
        col_tile = int(vec_size/p_vec_size)
    
    print(f" - opsize: {opsize}")

    print(f" - p_vec_size: {p_vec_size}")
    print(f" - col_tile: {col_tile}")
    # Require n_row for partial vector
    if row_size > p_vec_size:
            n_row_p_vec = 1
    else:
        n_row_p_vec = int(p_vec_size / row_size)

    print(f" - n_row_p_vec: {n_row_p_vec}")

    # each tile size 
    if scaling == 4:
        # BG x CH x PCH 
        n_tile_row = n_bg * int(NUM_CHANNEL) * int(NUM_PSEUDOCHANNEL)
    else: 
        # BG x CH x PCH
        n_tile_row = n_bg * int(NUM_CHANNEL) * int(NUM_PSEUDOCHANNEL)
    n_tile_col = p_vec_size

    print(f" - n_tile_row: {n_tile_row}")

    # Tile Block Row (nTile)
    tmp0 = n_row_p_vec * n_bg
    if col_tile > 1:
        tmp0 = tmp0 * 2
    tmp1 = int(1024/tmp0)
    if tmp1 >= 256:
        n_tile_block_row = 256
    elif tmp1 >= 128:
        n_tile_block_row = 128
    elif tmp1 >= 64:
        n_tile_block_row = 64
    elif tmp1 >= 32:
        n_tile_block_row = 32
    elif tmp1 >= 16:
        n_tile_block_row = 16
    elif tmp1 >= 8:
        n_tile_block_row = 8        
    elif tmp1 >= 4:
        n_tile_block_row = 4
    elif tmp1 >= 2:
        n_tile_block_row = 2             
    elif tmp1 >= 1:
        n_tile_block_row = 1        
    else:
        print("Error: too small n_tile_block_row")
        exit(1)      


    if col_tile > 1:
        tmp2 = n_tile_block_row * n_row_p_vec * n_bg * 2
    else:
        tmp2 = n_tile_block_row * n_row_p_vec * n_bg
    
    if tmp2 > 1000:
        n_tile_block_row = int(n_tile_block_row / 2)
        
    print(f" - n_tile_block_row: {n_tile_block_row}")
    # n_tile_block_row * n_row_p_vec * n_bg * 1 or 2 < 1024 
    # Iteration Tile Block 
    iteration_tile_block = int(vec_size/(n_tile_block_row*n_tile_row))
    if iteration_tile_block == 0:
        n_tile_block_row =  int(vec_size/n_tile_row)
        print(f" - resize n_tile_block_row to {n_tile_block_row}")    
        iteration_tile_block = int(vec_size/(n_tile_block_row*n_tile_row))
    print(f" - iteration_tile_block: {iteration_tile_block}")
    # results vector colum size (block)
    # n_tile_block_row*n_tile_row/(n_ch * n_pch)
    n_partial_y =  n_tile_block_row*n_bg
    # Vector Reduction --> 2 Partial Sum
    post_n_it = int(int(n_partial_y) / (max_opsize + 1))
    opsize_v_rec = max_opsize
    # if opsize_v_rec > 127:
    #     print(f"Error: {opsize_v_rec} Over Opsize (128)")
    #     exit(1)        
    # Scalare Reduction --> 32 or 64 or 128 --> 1
    opsize_s_rec = max_opsize
    if scaling == 1:
        opsize_follow_s_rec = -1
    else:
        opsize_follow_s_rec = opsize_s_rec
    
    opsize_wbd = int(n_partial_y / n_per_acc)

    # Tile Size 
    # iteration, num_working_bg, opsize = cal_it(input_size, scaling)
    extra_delay = 20
    self_exec_delay = post_n_it * (2 * opsize_v_rec)  + extra_delay + \
                      post_n_it * (2 * opsize_v_rec)  + extra_delay + \
                      post_n_it * (2 * opsize_s_rec) + extra_delay 
    if opsize_follow_s_rec != -1:
        self_exec_delay = post_n_it * (2 * opsize_follow_s_rec)  + extra_delay

    #  NDP clocks run four times slower than regular clocks.
    self_exec_delay = self_exec_delay * 4
    
    # Input_size x 8 pch 
    # print(f"vec_size:                {vec_size}")
    # print(f"max_p_vec_size:          {max_p_vec_size}")
    # print(f"p_vec_size:              {p_vec_size}")
    # print(f"col_tile:                {col_tile}")
    # print(f"n_row_p_vec:             {n_row_p_vec}")
    # print(f"n_tile_row:              {n_tile_row}")
    # print(f"n_tile_col:              {n_tile_col}")
    # print(f"iteration_tile_block:    {iteration_tile_block}")
    print(f"self_exec_delay:         {self_exec_delay}")
    print(f"post_n_it:               {post_n_it}")
    print(f"opsize_v_rec:            {opsize_v_rec}")    
    print(f"opsize_s_rec:            {opsize_s_rec}")    
    print(f"opsize_follow_s_rec:     {opsize_follow_s_rec}")    
    print(f"opsize_wbd:              {opsize_wbd}")
    
    # Write DRAM (Vector Data) — BK=0 (vector uses BK=0 in LOAD)
    n_wr_dram_row = int(vec_size/row_size)
    for ro in range(n_wr_dram_row):
        for co in range(int(NUM_COL)):
            for ch in range(int(NUM_CHANNEL)):
               for pch in range(int(NUM_PSEUDOCHANNEL)):
                   for bg in range(n_row_p_vec):
                       write_normal_trace(f,'ST',encode_address(ch, pch, 0, bg, 0, 1000 + ro, co))
    
    jump_pc0 = 0
    jump_pc1 = 0
    self_before_pc = 0
    self_after_pc = 0
    fianl_pc = 0
    # NDP Instruction: Opcode, Opsize, ID, BG, BK, OP1, OP2, OP3
    # BK interleaving: MAC uses bk = t_tile % NUM_BANK; vector LOAD/WBD use BK=0
    num_banks = int(NUM_BANK)
    all_ndp_inst_lists = []
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            ndp_inst_list = []
            jump_pc0 = len(ndp_inst_list)
            # Block-level GEMV
            # Load Partial Vector to Data Memory (BK=0, vector data)
            for bg in range(n_row_p_vec):
                ndp_inst_list.append(inst(ndp_inst_opcode["LOAD"],opsize,0,bg,0,0,0,0))
            ndp_inst_list.append(inst(ndp_inst_opcode["BARRIER"],0,0,0,0,0,0,0))
            # MAC Operation — BK rotates per t_tile
            for t_tile in range(n_tile_block_row):
                mac_bk = t_tile % num_banks
                for _ in range(n_row_p_vec):
                    for bg in range(n_bg):
                        ndp_inst_list.append(inst(ndp_inst_opcode["MAC"],opsize,0,bg,mac_bk,0,0,0))
                    ndp_inst_list.append(inst(ndp_inst_opcode["BARRIER"],0,0,0,0,0,0,0))
            # Column-wise gemv ops
            if col_tile > 1:
                jump_pc1 = len(ndp_inst_list)
                for bg in range(n_row_p_vec):
                    ndp_inst_list.append(inst(ndp_inst_opcode["LOAD"],opsize,0,bg,0,0,0,0))
                ndp_inst_list.append(inst(ndp_inst_opcode["BARRIER"],0,0,0,0,0,0,0))
                for t_tile in range(n_tile_block_row):
                    mac_bk = t_tile % num_banks
                    for _ in range(n_row_p_vec):
                        for bg in range(n_bg):
                            ndp_inst_list.append(inst(ndp_inst_opcode["MAC"],opsize,0,bg,mac_bk,0,0,0))
                        ndp_inst_list.append(inst(ndp_inst_opcode["BARRIER"],0,0,0,0,0,0,0))
                # ndp_inst_list.append(inst(ndp_inst_opcode["BARRIER"],0,0,0,0,0,0,0))
                ndp_inst_list.append(inst(ndp_inst_opcode["LOOP"],0,0,0,0,(col_tile - 2),jump_pc1,0))
            ndp_inst_list.append(inst(ndp_inst_opcode["BARRIER"],0,0,0,0,0,0,0))
            # Partial-Sum Vector
            self_before_pc = len(ndp_inst_list)
            ndp_inst_list.append(inst(ndp_inst_opcode["SELF_EXEC_ON"],0,0,0,0,0,0,0))
            if int(post_n_it/n_bg) > 0:
                for _ in range(int(post_n_it/n_bg)):
                    for bg in range(n_bg):
                        ndp_inst_list.append(inst(ndp_inst_opcode["T_ADD"],opsize_v_rec,0,bg,ndp_bk_idx,0,0,0))
                    ndp_inst_list.append(inst(ndp_inst_opcode["BARRIER"],0,0,0,0,0,0,0))
            if int(post_n_it%n_bg) != 0:
                for bg in range(int(post_n_it%n_bg)):
                    ndp_inst_list.append(inst(ndp_inst_opcode["T_ADD"],opsize_v_rec,0,bg,ndp_bk_idx,0,0,0))
                ndp_inst_list.append(inst(ndp_inst_opcode["BARRIER"],0,0,0,0,0,0,0))
            # Scalar Reduction
            if int(post_n_it/n_bg) > 0:
                for _ in range(int(post_n_it/n_bg)):
                    for bg in range(n_bg):
                        ndp_inst_list.append(inst(ndp_inst_opcode["T_S_RED"],opsize_s_rec,0,bg,ndp_bk_idx,0,0,0))
                    ndp_inst_list.append(inst(ndp_inst_opcode["BARRIER"],0,0,0,0,0,0,0))
            if int(post_n_it%n_bg) != 0:
                for bg in range(int(post_n_it%n_bg)):
                    ndp_inst_list.append(inst(ndp_inst_opcode["T_S_RED"],opsize_s_rec,0,bg,ndp_bk_idx,0,0,0))
                ndp_inst_list.append(inst(ndp_inst_opcode["BARRIER"],0,0,0,0,0,0,0))
            # Extra Reduction for x8 or x16 NDP Ops
            if opsize_follow_s_rec != -1:
                if int(post_n_it/n_bg) > 0:
                    for _ in range(int(post_n_it/n_bg)):
                        for bg in range(n_bg):
                            ndp_inst_list.append(inst(ndp_inst_opcode["T_S_RED"],opsize_follow_s_rec,0,bg,ndp_bk_idx,0,0,0))
                        ndp_inst_list.append(inst(ndp_inst_opcode["BARRIER"],0,0,0,0,0,0,0))
                if int(post_n_it%n_bg) != 0:
                    for bg in range(int(post_n_it%n_bg)):
                        ndp_inst_list.append(inst(ndp_inst_opcode["T_S_RED"],opsize_follow_s_rec,0,bg,ndp_bk_idx,0,0,0))
                    ndp_inst_list.append(inst(ndp_inst_opcode["BARRIER"],0,0,0,0,0,0,0))
            ndp_inst_list.append(inst(ndp_inst_opcode["SELF_EXEC_OFF"],0,0,0,0,0,0,0))
            self_after_pc = len(ndp_inst_list)
            # WBD (BK=0, output result)
            ndp_inst_list.append(inst(ndp_inst_opcode["WBD"],opsize_wbd,0,0,0,0,0,0))

            if iteration_tile_block > 1:
                ndp_inst_list.append(inst(ndp_inst_opcode["LOOP"],0,1,0,0,(iteration_tile_block - 1),jump_pc0,0))
            ndp_inst_list.append(inst(ndp_inst_opcode["EXIT"],0,0,0,0,0,0,0))
            fianl_pc = len(ndp_inst_list)

            if(len(ndp_inst_list) >= 1024):
                print(f"Error: Over NDP Instruction Memory {len(ndp_inst_list)}")
                exit(1)
            all_ndp_inst_lists.append(ndp_inst_list)
    dump_ndp_inst_interleaved(f, all_ndp_inst_lists)
    print(f"jump0 PC:              {jump_pc0}")
    print(f"jump1 PC:              {jump_pc1}")
    print(f"self_before_pc PC:     {self_before_pc}")
    print(f"self_after_pc PC:      {self_after_pc}")
    print(f"fianl_pc PC:           {fianl_pc}")



    # Make 2-D NDL-Launch Request Inst
    # BK interleaving: vector RD uses BK=0, matrix RD uses bk=t_tile%num_banks, WR uses BK=0
    acc_inst_list = [[ ]]
    acc_inst_list_num = [[ ]]
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            acc_inst_list.append([])
            acc_inst_list_num.append(0)
    for ch in range(int(NUM_CHANNEL)):
        for pch in range(int(NUM_PSEUDOCHANNEL)):
            idx = ch * int(NUM_PSEUDOCHANNEL) + pch
            acc_inst_list[idx].append(acc_inst_set_base(0, 1000))   # vector base
            acc_inst_list[idx].append(acc_inst_set_base(1, 3000))   # matrix base
            acc_inst_list[idx].append(acc_inst_set_base(2, 7000))   # output base
            acc_inst_list[idx].append(acc_inst_set_loop(0, max(0, iteration_tile_block - 1)))
            jump_pc = len(acc_inst_list[idx])
            # ① Load Partial Vector (BK=0)
            for bg in range(n_row_p_vec):
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["RD"],opsize,ch,pch,bg,0,undirect_row(0,0),0,0,0,mode=1))
            acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
            # ② Matrix MAC — BK rotates per t_tile
            for t_tile in range(n_tile_block_row):
                mac_bk = t_tile % num_banks
                for n_row in range(n_row_p_vec):
                    for bg in range(n_bg):
                        offset = t_tile * n_row_p_vec + n_row
                        acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["RD"],opsize,ch,pch,bg,mac_bk,undirect_row(1,offset),0,0,0,mode=1))
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
            # ③ col_tile > 1
            if col_tile > 1:
                if col_tile > 2:
                    acc_inst_list[idx].append(acc_inst_set_loop(1, col_tile - 2))
                col_jump_pc = len(acc_inst_list[idx])
                for bg in range(n_row_p_vec):
                    acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["RD"],opsize,ch,pch,bg,0,undirect_row(0,0),0,0,0,mode=1))
                acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                for t_tile in range(n_tile_block_row):
                    mac_bk = t_tile % num_banks
                    for n_row in range(n_row_p_vec):
                        for bg in range(n_bg):
                            offset = t_tile * n_row_p_vec + n_row
                            acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["RD"],opsize,ch,pch,bg,mac_bk,undirect_row(1,offset),0,0,0,mode=1))
                        acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
                if col_tile > 2:
                    acc_inst_list[idx].append(acc_inst_loop(1, col_jump_pc))
            # ④ Wait + WR (BK=0, output)
            acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["WAIT"],0,0,0,0,0,0,0,0,self_exec_delay))
            acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["WR"],opsize_wbd,ch,pch,0,0,undirect_row(2,0),0,0,0,mode=1))
            acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["BAR"],0,0,0,0,0,0,0,0,0))
            # ⑤ INC_BASE + LOOP
            if iteration_tile_block > 1:
                acc_inst_list[idx].append(acc_inst_inc_base(0, col_tile))
                acc_inst_list[idx].append(acc_inst_inc_base(1, n_tile_block_row * n_row_p_vec))
                acc_inst_list[idx].append(acc_inst_inc_base(2, 1))
                acc_inst_list[idx].append(acc_inst_loop(0, jump_pc))
            acc_inst_list[idx].append(acc_inst(ndp_acc_inst_opcode["DONE"],0,0,0,0,0,0,0,0,0))


    # Write AccInst per-PCH sequential streams → HSNC intercepts all writes
    desc_counts = dump_ndp_acc_inst_per_pch(f, acc_inst_list)

    # NDP Start (must be LAST — after all AccInst writes)
    write_ndp_start(f, desc_counts)
       
    return         

def axpby_normal(f, input_size):
    '''
        input_size: (8K, 32K, 64K, 128K, 512K, 8M)*NORMAL_SCALE_FACTOR*NUM_CHANNEL
        Z = aX + bY
        --- Iteration InputSize/8K -------
        Read X
        Read Y

        Vector X: Row 5000
        Vector Y: Row 6000
        Vector Z: Row 7000
        ROW5000        
    '''
    num_rd = int(input_size_byte_list[input_size]/8192) * NORMAL_SCALE_FACTOR * NUM_CHANNEL * NUM_NORMAL_COL
    # src_X_addr = encode_normal_address(0, 0, 0, 0, 5000, 0)
    # src_Y_addr = encode_normal_address(0, 0, 0, 0, 6000, 0)
    # des_Z_addr = encode_normal_address(0, 0, 0, 0, 7000, 0)
    # NUM_CHANNEL
    # NUM_RANK
    # NUM_BANKGROUP
    # NUM_BANK
    # NUM_COL
    # encode_normal_address(channel, rank, bg, bank, row, col)

    if GEN_PCH_NORMAL_MODE:
        gen_normal_req_from_row_pch(f,5000,num_rd,'LD')
        gen_normal_req_from_row_pch(f,6000,num_rd,'LD')
        gen_normal_req_from_row_pch(f,7000,num_rd,'ST')
    else:
        gen_normal_req_from_row(f,5000,num_rd,'LD')
        gen_normal_req_from_row(f,6000,num_rd,'LD')
        gen_normal_req_from_row(f,7000,num_rd,'ST')
 

# AXPBYPCZ  : W = aX + bB + zZ
def axpbypcz_normal(f, input_size):
    '''
        input_size: (8K, 32K, 64K, 128K, 512K, 8M)*NORMAL_SCALE_FACTOR*NUM_CHANNEL
        W = aX + bB + zZ
        --- Iteration InputSize/8K -------
        Read X
        Read Y
        Read Z

        Write W      
    ''' 
    num_rd = int(input_size_byte_list[input_size]/8192) * NORMAL_SCALE_FACTOR * NUM_CHANNEL * NUM_NORMAL_COL
    # src_X_addr = encode_normal_address(0, 0, 0, 0, 5000, 0)
    # src_B_addr = encode_normal_address(0, 0, 0, 0, 6000, 0)
    # src_Z_addr = encode_normal_address(0, 0, 0, 0, 7000, 0)
    # des_W_addr = encode_normal_address(0, 0, 0, 0, 8000, 0)

    if GEN_PCH_NORMAL_MODE:
        gen_normal_req_from_row_pch(f,5000,num_rd,'LD')
        gen_normal_req_from_row_pch(f,6000,num_rd,'LD')
        gen_normal_req_from_row_pch(f,7000,num_rd,'LD')
        gen_normal_req_from_row_pch(f,8000,num_rd,'ST')
    else:
        gen_normal_req_from_row(f,5000,num_rd,'LD')
        gen_normal_req_from_row(f,6000,num_rd,'LD')
        gen_normal_req_from_row(f,7000,num_rd,'LD')
        gen_normal_req_from_row(f,8000,num_rd,'ST')         

def axpy_normal(f, input_size):
    '''
        input_size: (8K, 32K, 64K, 128K, 512K, 8M)*NORMAL_SCALE_FACTOR*NUM_CHANNEL
        Z = aX + Y
        --- Iteration InputSize/8K -------
        Read X
        Read Y

        Vector X: Row 5000
        Vector Y: Row 6000
        Vector Z: Row 7000
        ROW5000        
    '''
    num_rd = int(input_size_byte_list[input_size]/8192) * NORMAL_SCALE_FACTOR * NUM_CHANNEL * NUM_NORMAL_COL

    if GEN_PCH_NORMAL_MODE:
        gen_normal_req_from_row_pch(f,5000,num_rd,'LD')
        gen_normal_req_from_row_pch(f,6000,num_rd,'LD')
        gen_normal_req_from_row_pch(f,7000,num_rd,'ST')        
    else:
        gen_normal_req_from_row(f,5000,num_rd,'LD')
        gen_normal_req_from_row(f,6000,num_rd,'LD')
        gen_normal_req_from_row(f,7000,num_rd,'ST')

def copy_normal(f, input_size):
    '''
        input_size: (8K, 32K, 64K, 128K, 512K, 8M)*NORMAL_SCALE_FACTOR*NUM_CHANNEL
        Y = X
        --- Iteration InputSize/8K -------
        Read X
        Write Y

        Vector X: Row 5000
        Vector Y: Row 6000
        ROW5000        
    '''
    num_rd = int(input_size_byte_list[input_size]/8192) * NORMAL_SCALE_FACTOR * NUM_CHANNEL * NUM_NORMAL_COL

    if GEN_PCH_NORMAL_MODE:
        gen_normal_req_from_row_pch(f,5000,num_rd,'LD')
        gen_normal_req_from_row_pch(f,6000,num_rd,'ST')    
    else:
        gen_normal_req_from_row(f,5000,num_rd,'LD')
        gen_normal_req_from_row(f,6000,num_rd,'ST')    

def xmy_normal(f, input_size):
    '''
        input_size: (8K, 32K, 64K, 128K, 512K, 8M)*NORMAL_SCALE_FACTOR*NUM_CHANNEL
        Z = X ⨀ Y
        --- Iteration InputSize/8K -------
        Read X
        Read Y
        Write Z

        Vector X: Row 5000
        Vector Y: Row 6000
        Vector Z: Row 7000
    '''
    num_rd = int(input_size_byte_list[input_size]/8192) * NORMAL_SCALE_FACTOR * NUM_CHANNEL * NUM_NORMAL_COL

    if GEN_PCH_NORMAL_MODE:
        gen_normal_req_from_row_pch(f,5000,num_rd,'LD')
        gen_normal_req_from_row_pch(f,6000,num_rd,'LD')
        gen_normal_req_from_row_pch(f,7000,num_rd,'ST')
    else:
        gen_normal_req_from_row(f,5000,num_rd,'LD')
        gen_normal_req_from_row(f,6000,num_rd,'LD')
        gen_normal_req_from_row(f,7000,num_rd,'ST')        

def dot_normal(f, input_size):
    '''
        input_size: (8K, 32K, 64K, 128K, 512K, 8M)*NORMAL_SCALE_FACTOR*NUM_CHANNEL
        c = X·Y
        --- Iteration InputSize/8K -------
        Read X
        Read Y
        Write c

        Vector X: Row 5000
        Vector Y: Row 6000
        Scalar C: Row 7000
    '''
    num_rd = int(input_size_byte_list[input_size]/8192) * NORMAL_SCALE_FACTOR * NUM_CHANNEL * NUM_NORMAL_COL

    if GEN_PCH_NORMAL_MODE:        
        gen_normal_req_from_row_pch(f,5000,num_rd,'LD')
        gen_normal_req_from_row_pch(f,6000,num_rd,'LD')
        gen_normal_req_from_row_pch(f,7000,1,'ST')     
    else:
        gen_normal_req_from_row(f,5000,num_rd,'LD')
        gen_normal_req_from_row(f,6000,num_rd,'LD')
        gen_normal_req_from_row(f,7000,1,'ST')             

def gemv_normal(f, input_size):
    '''
        input_size (vector): 8KB(4K), 16KB(8K), 32KB(16K), 64KB(32K), 128KB(64K)
        Matrix Size(elements); 4K x 4K, 8K x 8K, 16K x 16K, ..
        
        Read Vector 
        Read Matrix .. each Row.. 

        vec_size = int(mat_input_size_byte_list[input_size]/2)        

    '''
    # Require RD per Row
    num_rd = int(mat_input_size_byte_list[input_size]/2) / 32
    num_row = int(mat_input_size_byte_list[input_size]/2)
    # elements_per_row = 32 * NUM_COL * NUM_BANK * NUM_BANKGROUP * NUM_RANK * NUM_CHANNEL (-1M)

    if GEN_PCH_NORMAL_MODE:        
        gen_normal_req_from_row_pch(f,1000,num_rd,'LD')
        gen_normal_req_from_row_pch(f,2000,num_rd * num_row,'LD')
        gen_normal_req_from_row_pch(f,1001,num_rd,'ST')         
    else:
        gen_normal_req_from_row(f,1000,num_rd,'LD')
        gen_normal_req_from_row(f,2000,num_rd * num_row,'LD')
        gen_normal_req_from_row(f,1001,num_rd,'ST')         
    print(f"=======================================")
    print(f" GEMV Normal Mode - Size: {mat_input_size_byte_list[input_size]}")    
    print(f"  - RD Vecotr: {num_rd}")    
    print(f"  - RD Matrix: {num_rd * num_row}")    
    print(f"  - WR Vecotr: {num_rd}")    

###############################################################################
# SLS (SparseLengthsSum) Baseline Trace Generation
#
# Random access to T=128 embedding tables with Zipf(alpha=1.05) distribution.
# Each table occupies a dedicated bank (CH->RK->BG->BK placement).
# Access order: for b -> for l -> for t (lookup-interleaved for max BLP).
###############################################################################

def sls_normal(f, sls_config_name):
    """Generate baseline SLS trace for conventional DDR5.

    Read-only: B × L × T vectors fetched from DRAM (each 8 column accesses = 512B).
    CPU performs element-wise sum reduction in cache and consumes the result.
    No DRAM write-back — reduced vectors stay in CPU cache/registers.

    Access order: for b -> for l -> for t (table-interleaved per lookup)
    maximizes bank-level parallelism since consecutive tables map to
    different channels/ranks/bank groups.
    """
    config = sls_config_list[sls_config_name]
    B, L = config["B"], config["L"]
    T = SLS_NUM_TABLES
    N = SLS_ENTRIES_PER_TABLE

    # Pre-generate all Zipf indices: shape (T, B, L)
    indices = sls_generate_zipf_indices(B, L, T, N, SLS_ZIPF_ALPHA, SLS_ZIPF_SEED)

    # --- Read phase: fetch embedding vectors ---
    # Order: for b -> for l -> for t  (BLP maximized)
    # CPU accumulates in cache: Out_t += E_t[idx] for each lookup
    for b in range(B):
        for l in range(L):
            for t in range(T):
                entry_idx = indices[t][b][l]
                row, col_start = sls_entry_to_row_col(entry_idx)
                ch, rk, bg, bk = sls_table_to_bank(t)
                for c in range(SLS_COLS_PER_VECTOR):
                    addr = encode_sls_address(ch, rk, bg, bk, row, col_start + c)
                    write_normal_trace(f, 'LD', addr)

    # No write phase: reduction result consumed by host in cache

    total_rd = B * L * T * SLS_COLS_PER_VECTOR
    print(f"  SLS {sls_config_name}: B={B}, L={L}, T={T}, N={N}")
    print(f"    Reads:  {total_rd:>10,} lines ({total_rd * 64 / (1024*1024):.1f} MB)")
    print(f"    Total:  {total_rd:>10,} lines (read-only, no write-back)")


# =========================================================================
#  SLS DBX-DIMM NDP Trace — Wildcard + Intra-Table Bank Interleaving
# =========================================================================

def sls_table_to_pch_bank(table_id):
    """Map table_id (0~127) -> (ch, pch, bg, bk, local_t) for DBX-DIMM.
    16 tables per PCH. Within PCH: local_t 0~7 → BK=0, 8~15 → BK=1.
    bg = local_t % 8 for each pass."""
    pch_idx = table_id // 16                   # 0~7
    ch  = pch_idx // int(NUM_PSEUDOCHANNEL)
    pch = pch_idx %  int(NUM_PSEUDOCHANNEL)
    local_t = table_id % 16                    # 0~15 within this PCH
    bg = local_t % 8                           # BG for table-per-bank
    bk = local_t // 8                          # 0 or 1 (2 passes)
    return ch, pch, bg, bk, local_t


def sls_entry_to_row_col_interleaved(entry_idx):
    """Convert entry index to (row_in_bg, col_start, bg) with intra-table
    bank interleaving: entry-level round-robin across 8 BGs.

    Entry-level interleaving distributes consecutive entries across BGs,
    so Zipf hot entries (low indices) are spread evenly across all 8 BGs.

    Layout: entry_idx → bg = entry_idx % 8
            Within each BG, entries are packed sequentially:
              logical_pos_in_bg = entry_idx // 8
              row_in_bg = logical_pos_in_bg // vectors_per_row
              col_start = (logical_pos_in_bg % vectors_per_row) * cols_per_vector
    """
    bg = entry_idx % 8
    pos_in_bg = entry_idx // 8                          # entry's position within its BG
    row_in_bg = pos_in_bg // SLS_VECTORS_PER_ROW        # row within this BG
    col_start = (pos_in_bg % SLS_VECTORS_PER_ROW) * SLS_COLS_PER_VECTOR
    return row_in_bg, col_start, bg


def sls_pch_ndp(f, sls_config_name):
    """Generate DBX-DIMM NDP SLS trace with V_RED Partial Vector + Wildcard.

    V_RED partial vector approach:
      - 8 ids = 2 tables × 4 partial vectors (cols)
      - First LOAD initializes DM[id] with lookup 0's partial vector
      - V_RED accumulates remaining (L-1) lookups per partial vector
      - 8 V_REDs with distinct ids coexist → no BARRIER between them
      - DRAM pipeline stays full: (L-1) × 2 tables × 4 cols = reads per pass

    Pass structure: 2 tables per pass, 8 passes for 16 tables/PCH.
    LOOP for batch repetition within a tile.
    Batch tiling when descriptors exceed desc_store limit (1024).
    """
    config = sls_config_list[sls_config_name]
    B, L = config["B"], config["L"]
    T = SLS_NUM_TABLES
    N = SLS_ENTRIES_PER_TABLE
    cols_per_vec = SLS_COLS_PER_VECTOR        # 4

    num_pch = int(NUM_CHANNEL) * int(NUM_PSEUDOCHANNEL)  # 8
    tables_per_pch = T // num_pch                         # 16
    tables_per_pass = 2                                   # 2 tables × 4 cols = 8 ids
    passes = (tables_per_pch + tables_per_pass - 1) // tables_per_pass  # 8

    # Tiling: descriptors per batch per PCH
    # Per pass: 8 LOAD(opsize=0) + BAR + 8*(L-1) V_RED reads(opsize=0) + BAR
    #         = 8 + 1 + 8*(L-1) + 1 = 8*L + 2
    descs_per_pass = 8 * L + 2
    # Max passes that fit in desc_store (1024) per tile, leaving room for DONE(1)
    max_passes_per_tile = (1024 - 1) // descs_per_pass   # -1 for DONE
    if max_passes_per_tile < 1:
        print(f"  ERROR: SLS {sls_config_name} single pass descs={descs_per_pass} > 1023")
        return
    # If all passes fit in one tile per batch, use batch tiling
    # Otherwise, use pass tiling (split passes across tiles within same batch)
    if passes <= max_passes_per_tile:
        # All passes fit → batch tiling
        descs_per_batch = passes * descs_per_pass
        tile_size = (1024 - 1) // descs_per_batch   # batches per tile
        tile_size = max(tile_size, 1)
        tile_size = min(tile_size, B)
        num_tiles = (B + tile_size - 1) // tile_size
        pass_tiles = False  # batch-level tiling
    else:
        # Need pass tiling: split passes within each batch
        tile_size = 1  # 1 batch per tile group
        num_tiles = B
        pass_tiles = True  # pass-level tiling
    passes_per_launch = min(passes, max_passes_per_tile)

    num_pass_groups = (passes + passes_per_launch - 1) // passes_per_launch
    total_launches = num_tiles * num_pass_groups

    print(f"  SLS-DBX {sls_config_name}: B={B}, L={L}, T={T}, tables/PCH={tables_per_pch}")
    print(f"    V_RED partial vector: {tables_per_pass} tables/pass, {passes} passes")
    print(f"    descs/pass={descs_per_pass}, passes/launch={passes_per_launch}, pass_groups={num_pass_groups}")
    print(f"    tile={tile_size} batches, num_tiles={num_tiles}, total_launches={total_launches}")

    # Pre-generate Zipf indices: [T][B][L]
    indices = sls_generate_zipf_indices(B, L, T, N, SLS_ZIPF_ALPHA, SLS_ZIPF_SEED)

    # Build per-PCH table list
    pch_tables = [[] for _ in range(num_pch)]
    for t in range(T):
        pch_idx = t // tables_per_pch
        pch_tables[pch_idx].append(t)

    # === Helper: build Inst_Slot for given pass range and loop_count ===
    def build_inst_slot(pass_start, pass_end, loop_count):
        ndp_inst_list = []
        jump_pc = len(ndp_inst_list)
        for p in range(pass_start, pass_end):
            t_count = min(tables_per_pass, tables_per_pch - p * tables_per_pass)
            # LOAD: first lookup, opsize=0 (1 col each)
            for t in range(t_count):
                for c in range(cols_per_vec):
                    id_val = t * cols_per_vec + c
                    ndp_inst_list.append(inst(ndp_inst_opcode["LOAD"], 0, id_val, 0, 0, 0, 0, 0, wildcard=1))
            ndp_inst_list.append(inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0, 0))
            # V_RED: remaining (L-1) lookups, opsize=(L-2) means (L-1) reads
            for t in range(t_count):
                for c in range(cols_per_vec):
                    id_val = t * cols_per_vec + c
                    ndp_inst_list.append(inst(ndp_inst_opcode["V_RED"], L - 2, id_val, 0, 0, 0, 0, 0, wildcard=1))
            ndp_inst_list.append(inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0, 0))
        if loop_count > 0:
            ndp_inst_list.append(inst(ndp_inst_opcode["LOOP"], 0, 0, 0, 0, loop_count, jump_pc, 0))
        ndp_inst_list.append(inst(ndp_inst_opcode["EXIT"], 0, 0, 0, 0, 0, 0, 0))
        return ndp_inst_list

    # === Helper: build AccInst for given batch range and pass range ===
    def build_acc_inst(b_start, b_end, pass_start, pass_end):
        acc = [[] for _ in range(num_pch)]
        for b in range(b_start, b_end):
            for p in range(pass_start, pass_end):
                t_start_local = p * tables_per_pass
                t_count = min(tables_per_pass, tables_per_pch - t_start_local)

                # LOAD phase: first lookup (l=0), opsize=0 per column
                for t in range(t_count):
                    for c in range(cols_per_vec):
                        id_val = t * cols_per_vec + c
                        for pch_idx in range(num_pch):
                            global_t = pch_tables[pch_idx][t_start_local + t]
                            entry_idx = indices[global_t][b][0]
                            row_in_bg, col_start, bg = sls_entry_to_row_col_interleaved(entry_idx)
                            ch_t, pch_t, _, _, _ = sls_table_to_pch_bank(global_t)
                            bk = (t_start_local + t) // 8
                            acc[pch_idx].append(
                                acc_inst(ndp_acc_inst_opcode["RD"], 0,
                                         ch_t, pch_t, bg, bk, row_in_bg, col_start + c,
                                         id_val, 0, mode=0))
                for pch_idx in range(num_pch):
                    acc[pch_idx].append(
                        acc_inst(ndp_acc_inst_opcode["BAR"], 0, 0, 0, 0, 0, 0, 0, 0, 0))

                # V_RED phase: lookups 1~(L-1), opsize=0 per column
                for t in range(t_count):
                    for c in range(cols_per_vec):
                        id_val = t * cols_per_vec + c
                        for l in range(1, L):
                            for pch_idx in range(num_pch):
                                global_t = pch_tables[pch_idx][t_start_local + t]
                                entry_idx = indices[global_t][b][l]
                                row_in_bg, col_start, bg = sls_entry_to_row_col_interleaved(entry_idx)
                                ch_t, pch_t, _, _, _ = sls_table_to_pch_bank(global_t)
                                bk = (t_start_local + t) // 8
                                acc[pch_idx].append(
                                    acc_inst(ndp_acc_inst_opcode["RD"], 0,
                                             ch_t, pch_t, bg, bk, row_in_bg, col_start + c,
                                             id_val, 0, mode=0))
                for pch_idx in range(num_pch):
                    acc[pch_idx].append(
                        acc_inst(ndp_acc_inst_opcode["BAR"], 0, 0, 0, 0, 0, 0, 0, 0, 0))

        for pch_idx in range(num_pch):
            acc[pch_idx].append(
                acc_inst(ndp_acc_inst_opcode["DONE"], 0, 0, 0, 0, 0, 0, 0, 0, 0))
        return acc

    # === Emit: iterate over batch tiles × pass groups ===
    total_acc = 0
    first_launch = True
    for tile_idx in range(num_tiles):
        b_start = tile_idx * tile_size
        b_end = min(b_start + tile_size, B)
        actual_tile = b_end - b_start

        for pg in range(num_pass_groups):
            p_start = pg * passes_per_launch
            p_end = min(p_start + passes_per_launch, passes)
            actual_passes = p_end - p_start

            loop_count = actual_tile - 1

            # Inst_Slot: emit for first launch, or when loop_count/pass_range differs
            if first_launch or (pg == 0 and actual_tile != tile_size):
                inst_list = build_inst_slot(p_start, p_end, loop_count)
                if len(inst_list) > 1024:
                    print(f"  ERROR: Inst_Slot overflow: {len(inst_list)} > 1024")
                    return
                if first_launch:
                    print(f"    Inst_Slot count: {len(inst_list)}")
                for ch in range(int(NUM_CHANNEL)):
                    for pch in range(int(NUM_PSEUDOCHANNEL)):
                        dump_ndp_inst(f, inst_list, ch, pch)
                first_launch = False
            elif pg > 0:
                # Different pass range → re-emit Inst_Slot
                inst_list = build_inst_slot(p_start, p_end, loop_count)
                for ch in range(int(NUM_CHANNEL)):
                    for pch in range(int(NUM_PSEUDOCHANNEL)):
                        dump_ndp_inst(f, inst_list, ch, pch)

            # AccInst
            acc_inst_list = build_acc_inst(b_start, b_end, p_start, p_end)
            for pch_idx in range(num_pch):
                total_acc += len(acc_inst_list[pch_idx])

            desc_counts = dump_ndp_acc_inst_per_pch(f, acc_inst_list)
            write_ndp_start(f, desc_counts)

            # Phase sync: wait for NDP to complete before next tile/pass
            write_wait_ndp(f)

    print(f"    Total AccInst (all PCH, all launches): {total_acc:,}")
    print(f"    BARRIER per batch: {passes * 2} (LOAD + V_RED per pass)")


def generate_sls_pch_trace(sls_config_name, output_path=''):
    """Generate DBX-DIMM NDP SLS trace."""
    if sls_config_name not in sls_config_list:
        print(f"Error: Invalid SLS config '{sls_config_name}'. Available: {list(sls_config_list.keys())}")
        return

    config_scale_factor(1)  # x4

    file_name = f"pch_ndp_x4_{sls_config_name}.txt"
    file_name = output_path + "/" + file_name

    with open(file_name, 'w') as f:
        sls_pch_ndp(f, sls_config_name)

    print(f"-> Generated SLS DBX-DIMM trace in '{file_name}'.")


###############################################################################
# AsyncDIMM Trace Generation
#
# AsyncDIMM uses base DDR5 (no pseudo-channel), rank-level NMA MC.
# Address mapping: RoBaCoRaCh (same as NORMAL_ADDRESS_SCHEME = "RoBaCoRaCh")
# NMAInst: unified 64-bit encoding with embedded row/col (no separate AccInst)
#
# Magic-path addresses (per system init):
#   inst-buffer: row=MAX, bg=MAX-1, bk=MAX
#   ctrl-register: row=MAX, bg=MAX, bk=MAX
###############################################################################

# AsyncDIMM DRAM parameters
ASYNCDIMM_NUM_DIMM        = 1     # Scaled by generate_asyncdimm_trace(num_dimm=...)
ASYNCDIMM_NUM_CH_PER_DIMM = 2     # 2 channels per DIMM (same as DBX NUM_CH_PER_DIMM)
ASYNCDIMM_NUM_CHANNEL    = 2     # = ASYNCDIMM_NUM_CH_PER_DIMM * ASYNCDIMM_NUM_DIMM
ASYNCDIMM_NUM_RANK       = 4
ASYNCDIMM_NUM_BANKGROUP  = 8
ASYNCDIMM_NUM_BANK       = 4
ASYNCDIMM_NUM_ROW        = 65536
ASYNCDIMM_NUM_COL        = 128   # 1KB row / 8B
ASYNCDIMM_GRANULARITY    = 6     # 64B

# Fixed total-data reference (mirrors DBX BASE_NUM_PCH_PER_DIMM).
# NMA MC is rank-level: per-DIMM NMA units = CH_PER_DIMM(2) × RANK(4) = 8.
# input_size labels represent per-NMA-unit data for the 1-DIMM baseline;
# total_data = input_size × BASE_NMA_PER_DIMM is held fixed as DIMMs scale.
ASYNCDIMM_BASE_NMA_PER_DIMM = ASYNCDIMM_NUM_CH_PER_DIMM * ASYNCDIMM_NUM_RANK  # 8

# AsyncDIMM NMA control region
ASYNCDIMM_NMA_ROW     = ASYNCDIMM_NUM_ROW - 1      # 65535
ASYNCDIMM_NMA_CTRL_BG = ASYNCDIMM_NUM_BANKGROUP - 1  # 7
ASYNCDIMM_NMA_CTRL_BK = ASYNCDIMM_NUM_BANK - 1       # 3
ASYNCDIMM_NMA_BUF_BG  = ASYNCDIMM_NUM_BANKGROUP - 2  # 6
ASYNCDIMM_NMA_BUF_BK  = ASYNCDIMM_NUM_BANK - 1       # 3
ASYNCDIMM_NDP_TARGET_BK = 3

# NMAInst_Slot 64-bit encoding (matches request.h NMAInst_Slot)
# [63:58] comp_opcode(6b) [57:51] opsize(7b) [50:48] bg(3b) [47:46] bk(2b)
# [45:28] row(18b) [27:21] col(7b) [20:18] id(3b) [17:12] reserved(6b) [11:0] etc(12b)
def nma_inst(comp_opcode, opsize, bg, bk, row, col, id, etc=0):
    inst_64bit = 0
    inst_64bit |= (comp_opcode & 0x3F)  << 58
    inst_64bit |= (opsize      & 0x7F)  << 51
    inst_64bit |= (bg          & 0x7)   << 48
    inst_64bit |= (bk          & 0x3)   << 46
    inst_64bit |= (row         & 0x3FFFF) << 28
    inst_64bit |= (col         & 0x7F)  << 21
    inst_64bit |= (id          & 0x7)   << 18
    inst_64bit |= (etc         & 0xFFF)
    return inst_64bit

def nma_inst_loop(loop_cnt, jump_pc):
    """Encode LOOP NMAInst: row=loop_cnt(18b), etc=jump_pc(12b)"""
    return nma_inst(ndp_inst_opcode["LOOP"], 0, 0, 0, loop_cnt, 0, 0, jump_pc)

def nma_inst_set_base(reg_id, row_value):
    """SET_BASE: base_reg[reg_id] = row_value"""
    return nma_inst(ndp_inst_opcode["SET_BASE"], 0, 0, 0, row_value, 0, reg_id)

def nma_inst_inc_base(reg_id, stride):
    """INC_BASE: base_reg[reg_id] += stride (row field, 18-bit, max 262143)"""
    return nma_inst(ndp_inst_opcode["INC_BASE"], 0, 0, 0, stride, 0, reg_id)

def config_asyncdimm_dimm(num_dimm):
    """Set AsyncDIMM channel count for a given DIMM count (mirrors DBX scaling).
    Adding a DIMM adds ASYNCDIMM_NUM_CH_PER_DIMM(2) channels; rank count is fixed."""
    global ASYNCDIMM_NUM_DIMM
    global ASYNCDIMM_NUM_CHANNEL
    ASYNCDIMM_NUM_DIMM = num_dimm
    ASYNCDIMM_NUM_CHANNEL = int(ASYNCDIMM_NUM_CH_PER_DIMM * num_dimm)


def calc_per_nma_bytes(input_size_label):
    """Per-NMA-unit byte size for fixed total data (mirrors calc_per_pch_bytes).

    input_size labels represent per-NMA-unit data for the 1-DIMM baseline.
    Total data is fixed: input_size × BASE_NMA_PER_DIMM(=8 for 1 DIMM).
    When NUM_DIMM > 1, more NMA units (ch × rank) share the same total → per-unit shrinks.

    Examples (input_size="8K", per-unit base = 8192):
      1 DIMM  (8 units):  8192 × 8 /  8 = 8192  (unchanged)
      2 DIMM  (16 units): 8192 × 8 / 16 = 4096
      4 DIMM  (32 units): 8192 × 8 / 32 = 2048
    """
    base_bytes = input_size_byte_list[input_size_label]
    total_data = base_bytes * ASYNCDIMM_BASE_NMA_PER_DIMM
    actual_num_nma = int(ASYNCDIMM_NUM_CHANNEL) * int(ASYNCDIMM_NUM_RANK)
    per_nma_bytes = total_data // actual_num_nma
    if per_nma_bytes == 0:
        print(f"Error: per_nma_bytes=0 (total={total_data}, units={actual_num_nma}). "
              f"Input size '{input_size_label}' too small for {ASYNCDIMM_NUM_DIMM} DIMMs.")
        exit(1)
    return per_nma_bytes


def encode_asyncdimm_address(channel, rank, bg, bank, row, col):
    """Encode address for AsyncDIMM RoBaCoRaCh mapping (no pseudo-channel)."""
    ch_bits  = int(math.log2(ASYNCDIMM_NUM_CHANNEL))    # 1
    ra_bits  = int(math.log2(ASYNCDIMM_NUM_RANK))       # 2
    co_bits  = int(math.log2(ASYNCDIMM_NUM_COL))        # 7
    bg_bits  = int(math.log2(ASYNCDIMM_NUM_BANKGROUP))  # 3
    ba_bits  = int(math.log2(ASYNCDIMM_NUM_BANK))       # 2
    ro_bits  = int(math.log2(ASYNCDIMM_NUM_ROW))        # 16

    address = 0
    address |= (channel & ((1 << ch_bits) - 1))
    address |= (rank    & ((1 << ra_bits) - 1))  << (ch_bits)
    address |= (col     & ((1 << co_bits) - 1))  << (ch_bits + ra_bits)
    address |= (bg      & ((1 << bg_bits) - 1))  << (ch_bits + ra_bits + co_bits)
    address |= (bank    & ((1 << ba_bits) - 1))  << (ch_bits + ra_bits + co_bits + bg_bits)
    address |= (row     & ((1 << ro_bits) - 1))  << (ch_bits + ra_bits + co_bits + bg_bits + ba_bits)
    address = address << ASYNCDIMM_GRANULARITY
    return address

def dump_asyncdimm_nma_inst(f, inst_list, ch, rank):
    """Write NMAInst list to inst-buffer address for a specific channel/rank.
    Each WR carries 8 x 64-bit NMAInst as payload."""
    num_inst = len(inst_list)
    it = num_inst // 8
    remain = num_inst % 8
    data_array = [0] * 8
    for i in range(it):
        for j in range(8):
            data_array[j] = inst_list[i * 8 + j]
        addr = encode_asyncdimm_address(ch, rank, ASYNCDIMM_NMA_BUF_BG,
                                        ASYNCDIMM_NMA_BUF_BK, ASYNCDIMM_NMA_ROW, i)
        write_trace(f, 'ST', addr, data_array)
    if remain != 0:
        data_array = [0] * 8
        for j in range(remain):
            data_array[j] = inst_list[it * 8 + j]
        addr = encode_asyncdimm_address(ch, rank, ASYNCDIMM_NMA_BUF_BG,
                                        ASYNCDIMM_NMA_BUF_BK, ASYNCDIMM_NMA_ROW, it)
        write_trace(f, 'ST', addr, data_array)

def dump_asyncdimm_nma_inst_interleaved(f, all_inst_lists):
    """Write AsyncDIMM NMAInst with channel-interleaved ordering.

    all_inst_lists: list indexed by [ch * NUM_RANK + rk], each element is an inst_list.
    Write order: column-major, channel-first within each column.
    After all inst writes, call asyncdimm_start_nma for each (ch, rk).
    """
    num_ch = ASYNCDIMM_NUM_CHANNEL
    num_rk = ASYNCDIMM_NUM_RANK

    rk_info = []
    max_cols = 0
    for idx in range(num_ch * num_rk):
        inst_list = all_inst_lists[idx]
        num_inst = len(inst_list)
        full = num_inst // 8
        rem = num_inst % 8
        total = full + (1 if rem > 0 else 0)
        rk_info.append((full, rem, total))
        if total > max_cols:
            max_cols = total

    for col_idx in range(max_cols):
        for ch in range(num_ch):
            for rk in range(num_rk):
                flat_idx = ch * num_rk + rk
                inst_list = all_inst_lists[flat_idx]
                full_cols, rem, total_cols = rk_info[flat_idx]

                if col_idx >= total_cols:
                    continue

                data_array = [0] * 8
                count = 8 if col_idx < full_cols else rem
                for j in range(count):
                    data_array[j] = inst_list[col_idx * 8 + j]

                addr = encode_asyncdimm_address(ch, rk, ASYNCDIMM_NMA_BUF_BG,
                                                ASYNCDIMM_NMA_BUF_BK, ASYNCDIMM_NMA_ROW, col_idx)
                write_trace(f, 'ST', addr, data_array)

    # Start NMA for all ranks after all inst writes
    for ch in range(num_ch):
        for rk in range(num_rk):
            asyncdimm_start_nma(f, ch, rk)


def asyncdimm_start_nma(f, ch, rank):
    """Write ctrl-reg to trigger NMA start for a specific rank.
    payload[rank] = 1 signals start for that rank."""
    data_array = [0] * 8
    data_array[rank] = 1
    addr = encode_asyncdimm_address(ch, rank, ASYNCDIMM_NMA_CTRL_BG,
                                    ASYNCDIMM_NMA_CTRL_BK, ASYNCDIMM_NMA_ROW, 0)
    write_trace(f, 'ST', addr, data_array)

def asyncdimm_cal_it(input_size):
    """Calculate iteration count and working parameters for AsyncDIMM.
    AsyncDIMM: base DDR5, 8 BG, 4 BK, 128 col/row, no pCH.
    Same data memory constraint as DBX-DIMM cal_it_v2 (scaling=1, x4):
      Data memory = 32KB → max num_working_bg * row_size / 2 per iteration.
    Fixed total data: vec_size is the per-NMA-unit share (shrinks as DIMMs scale).
    opsize is 0-indexed (opsize=N means N+1 column accesses)."""
    row_size = 8192   # 128 cols × 64B = 8KB per row
    accesses = 128    # Initial column accesses per instruction (= cal_it_v2 opsize=128)
    num_working_bg = 8

    vec_size = calc_per_nma_bytes(input_size)
    # Data memory: 32KB (same as DBX-DIMM x4: num_working_bg * row_size / 2)
    max_size = num_working_bg * row_size // 2

    if vec_size > max_size:
        ratio     = vec_size // max_size
        iteration = ratio
        accesses  = accesses // 2
    else:
        ratio     = max_size // vec_size
        iteration = 1
        accesses  = accesses // 2 // ratio

    opsize = accesses - 1  # Convert to 0-indexed
    return iteration, num_working_bg, opsize

def copy_asyncdimm(f, input_size):
    '''
    AsyncDIMM COPY: Y = X (BK interleaving)
    Distributes iterations across all banks (BK0~3) for reduced bank contention.
    Each BK phase: SET_BASE → LOAD×BG → BARRIER → WBD×BG → INC_BASE → LOOP
    '''
    iteration, num_working_bg, opsize = asyncdimm_cal_it(input_size)
    num_banks = ASYNCDIMM_NUM_BANK
    if iteration >= num_banks:
        iterations_per_bk = iteration // num_banks
    else:
        iterations_per_bk = 1
        num_banks = iteration  # Use fewer banks when iteration < num_banks

    print(f"  AsyncDIMM COPY: size={input_size}, iteration={iteration}, "
          f"working_bg={num_working_bg}, opsize={opsize}, iter_per_bk={iterations_per_bk}")

    all_nma_inst_lists = []
    for ch in range(ASYNCDIMM_NUM_CHANNEL):
        for rk in range(ASYNCDIMM_NUM_RANK):
            nma_inst_list = []

            for bk in range(num_banks):
                iters_this_bk = iterations_per_bk + (1 if bk < (iteration % num_banks) else 0)
                if iters_this_bk == 0:
                    continue

                # Set base address registers (same base row for all BKs — different physical banks)
                nma_inst_list.append(nma_inst_set_base(0, 5000))  # src base
                nma_inst_list.append(nma_inst_set_base(1, 7000))  # dst base

                jump_pc = len(nma_inst_list)

                for bg in range(num_working_bg):
                    nma_inst_list.append(
                        nma_inst(ndp_inst_opcode["LOAD"], opsize, bg, bk, 0, 0, 0))

                nma_inst_list.append(nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))

                for bg in range(num_working_bg):
                    nma_inst_list.append(
                        nma_inst(ndp_inst_opcode["WBD"], opsize, bg, bk, 0, 0, 1))

                if iters_this_bk > 1:
                    nma_inst_list.append(nma_inst_inc_base(0, 1))
                    nma_inst_list.append(nma_inst_inc_base(1, 1))
                    nma_inst_list.append(nma_inst_loop(iters_this_bk - 1, jump_pc))

            nma_inst_list.append(
                nma_inst(ndp_inst_opcode["EXIT"], 0, 0, 0, 0, 0, 0))

            if len(nma_inst_list) >= MAX_INST:
                print(f"Error: NMAInst count ({len(nma_inst_list)}) exceeds MAX_INST ({MAX_INST})")
                exit(1)

            all_nma_inst_lists.append(nma_inst_list)
    dump_asyncdimm_nma_inst_interleaved(f, all_nma_inst_lists)


def axpy_asyncdimm(f, input_size):
    '''AsyncDIMM AXPY: Z = aX + Y (BK interleaving)'''
    iteration, num_working_bg, opsize = asyncdimm_cal_it(input_size)
    num_banks = ASYNCDIMM_NUM_BANK
    if iteration >= num_banks:
        iterations_per_bk = iteration // num_banks
    else:
        iterations_per_bk = 1
        num_banks = iteration  # Use fewer banks when iteration < num_banks
    print(f"  AsyncDIMM AXPY: size={input_size}, iteration={iteration}, "
          f"working_bg={num_working_bg}, opsize={opsize}, iter_per_bk={iterations_per_bk}")

    all_nma_inst_lists = []
    for ch in range(ASYNCDIMM_NUM_CHANNEL):
        for rk in range(ASYNCDIMM_NUM_RANK):
            nma_inst_list = []
            for bk in range(num_banks):
                iters_this_bk = iterations_per_bk + (1 if bk < (iteration % num_banks) else 0)
                if iters_this_bk == 0: continue
                nma_inst_list.append(nma_inst_set_base(0, 5000))
                nma_inst_list.append(nma_inst_set_base(1, 6000))
                nma_inst_list.append(nma_inst_set_base(2, 7000))
                jump_pc = len(nma_inst_list)
                for bg in range(num_working_bg):
                    nma_inst_list.append(nma_inst(ndp_inst_opcode["LOAD_MUL"], opsize, bg, bk, 0, 0, 0))
                nma_inst_list.append(nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
                for bg in range(num_working_bg):
                    nma_inst_list.append(nma_inst(ndp_inst_opcode["ADD"], opsize, bg, bk, 0, 0, 1))
                nma_inst_list.append(nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
                for bg in range(num_working_bg):
                    nma_inst_list.append(nma_inst(ndp_inst_opcode["WBD"], opsize, bg, bk, 0, 0, 2))
                if iters_this_bk > 1:
                    nma_inst_list.append(nma_inst_inc_base(0, 1))
                    nma_inst_list.append(nma_inst_inc_base(1, 1))
                    nma_inst_list.append(nma_inst_inc_base(2, 1))
                    nma_inst_list.append(nma_inst_loop(iters_this_bk - 1, jump_pc))
            nma_inst_list.append(nma_inst(ndp_inst_opcode["EXIT"], 0, 0, 0, 0, 0, 0))
            if len(nma_inst_list) >= MAX_INST:
                print(f"Error: NMAInst count ({len(nma_inst_list)}) exceeds MAX_INST ({MAX_INST})")
                exit(1)
            all_nma_inst_lists.append(nma_inst_list)
    dump_asyncdimm_nma_inst_interleaved(f, all_nma_inst_lists)


def axpby_asyncdimm(f, input_size):
    '''AsyncDIMM AXPBY: Z = aX + bY (BK interleaving)'''
    iteration, num_working_bg, opsize = asyncdimm_cal_it(input_size)
    num_banks = ASYNCDIMM_NUM_BANK
    if iteration >= num_banks:
        iterations_per_bk = iteration // num_banks
    else:
        iterations_per_bk = 1
        num_banks = iteration  # Use fewer banks when iteration < num_banks
    print(f"  AsyncDIMM AXPBY: size={input_size}, iteration={iteration}, "
          f"working_bg={num_working_bg}, opsize={opsize}, iter_per_bk={iterations_per_bk}")

    all_nma_inst_lists = []
    for ch in range(ASYNCDIMM_NUM_CHANNEL):
        for rk in range(ASYNCDIMM_NUM_RANK):
            nma_inst_list = []
            for bk in range(num_banks):
                iters_this_bk = iterations_per_bk + (1 if bk < (iteration % num_banks) else 0)
                if iters_this_bk == 0: continue
                nma_inst_list.append(nma_inst_set_base(0, 5000))
                nma_inst_list.append(nma_inst_set_base(1, 6000))
                nma_inst_list.append(nma_inst_set_base(2, 7000))
                jump_pc = len(nma_inst_list)
                for bg in range(num_working_bg):
                    nma_inst_list.append(nma_inst(ndp_inst_opcode["LOAD_MUL"], opsize, bg, bk, 0, 0, 0))
                nma_inst_list.append(nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
                for bg in range(num_working_bg):
                    nma_inst_list.append(nma_inst(ndp_inst_opcode["SCALE_ADD"], opsize, bg, bk, 0, 0, 1))
                nma_inst_list.append(nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
                for bg in range(num_working_bg):
                    nma_inst_list.append(nma_inst(ndp_inst_opcode["WBD"], opsize, bg, bk, 0, 0, 2))
                if iters_this_bk > 1:
                    nma_inst_list.append(nma_inst_inc_base(0, 1))
                    nma_inst_list.append(nma_inst_inc_base(1, 1))
                    nma_inst_list.append(nma_inst_inc_base(2, 1))
                    nma_inst_list.append(nma_inst_loop(iters_this_bk - 1, jump_pc))
            nma_inst_list.append(nma_inst(ndp_inst_opcode["EXIT"], 0, 0, 0, 0, 0, 0))
            if len(nma_inst_list) >= MAX_INST:
                print(f"Error: NMAInst count ({len(nma_inst_list)}) exceeds MAX_INST ({MAX_INST})")
                exit(1)
            all_nma_inst_lists.append(nma_inst_list)
    dump_asyncdimm_nma_inst_interleaved(f, all_nma_inst_lists)


def axpbypcz_asyncdimm(f, input_size):
    '''AsyncDIMM AXPBYPCZ: W = aX + bB + cZ (BK interleaving)'''
    iteration, num_working_bg, opsize = asyncdimm_cal_it(input_size)
    num_banks = ASYNCDIMM_NUM_BANK
    if iteration >= num_banks:
        iterations_per_bk = iteration // num_banks
    else:
        iterations_per_bk = 1
        num_banks = iteration  # Use fewer banks when iteration < num_banks
    print(f"  AsyncDIMM AXPBYPCZ: size={input_size}, iteration={iteration}, "
          f"working_bg={num_working_bg}, opsize={opsize}, iter_per_bk={iterations_per_bk}")

    all_nma_inst_lists = []
    for ch in range(ASYNCDIMM_NUM_CHANNEL):
        for rk in range(ASYNCDIMM_NUM_RANK):
            nma_inst_list = []
            for bk in range(num_banks):
                iters_this_bk = iterations_per_bk + (1 if bk < (iteration % num_banks) else 0)
                if iters_this_bk == 0: continue
                nma_inst_list.append(nma_inst_set_base(0, 5000))
                nma_inst_list.append(nma_inst_set_base(1, 6000))
                nma_inst_list.append(nma_inst_set_base(2, 7000))
                nma_inst_list.append(nma_inst_set_base(3, 8000))
                jump_pc = len(nma_inst_list)
                for bg in range(num_working_bg):
                    nma_inst_list.append(nma_inst(ndp_inst_opcode["LOAD_MUL"], opsize, bg, bk, 0, 0, 0))
                nma_inst_list.append(nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
                for bg in range(num_working_bg):
                    nma_inst_list.append(nma_inst(ndp_inst_opcode["SCALE_ADD"], opsize, bg, bk, 0, 0, 1))
                nma_inst_list.append(nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
                for bg in range(num_working_bg):
                    nma_inst_list.append(nma_inst(ndp_inst_opcode["SCALE_ADD"], opsize, bg, bk, 0, 0, 2))
                nma_inst_list.append(nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
                for bg in range(num_working_bg):
                    nma_inst_list.append(nma_inst(ndp_inst_opcode["WBD"], opsize, bg, bk, 0, 0, 3))
                if iters_this_bk > 1:
                    nma_inst_list.append(nma_inst_inc_base(0, 1))
                    nma_inst_list.append(nma_inst_inc_base(1, 1))
                    nma_inst_list.append(nma_inst_inc_base(2, 1))
                    nma_inst_list.append(nma_inst_inc_base(3, 1))
                    nma_inst_list.append(nma_inst_loop(iters_this_bk - 1, jump_pc))
            nma_inst_list.append(nma_inst(ndp_inst_opcode["EXIT"], 0, 0, 0, 0, 0, 0))
            if len(nma_inst_list) >= MAX_INST:
                print(f"Error: NMAInst count ({len(nma_inst_list)}) exceeds MAX_INST ({MAX_INST})")
                exit(1)
            all_nma_inst_lists.append(nma_inst_list)
    dump_asyncdimm_nma_inst_interleaved(f, all_nma_inst_lists)


def xmy_asyncdimm(f, input_size):
    '''AsyncDIMM XMY: Z = X ⊙ Y (BK interleaving)'''
    iteration, num_working_bg, opsize = asyncdimm_cal_it(input_size)
    num_banks = ASYNCDIMM_NUM_BANK
    if iteration >= num_banks:
        iterations_per_bk = iteration // num_banks
    else:
        iterations_per_bk = 1
        num_banks = iteration  # Use fewer banks when iteration < num_banks
    print(f"  AsyncDIMM XMY: size={input_size}, iteration={iteration}, "
          f"working_bg={num_working_bg}, opsize={opsize}, iter_per_bk={iterations_per_bk}")

    all_nma_inst_lists = []
    for ch in range(ASYNCDIMM_NUM_CHANNEL):
        for rk in range(ASYNCDIMM_NUM_RANK):
            nma_inst_list = []
            for bk in range(num_banks):
                iters_this_bk = iterations_per_bk + (1 if bk < (iteration % num_banks) else 0)
                if iters_this_bk == 0: continue
                nma_inst_list.append(nma_inst_set_base(0, 5000))
                nma_inst_list.append(nma_inst_set_base(1, 6000))
                nma_inst_list.append(nma_inst_set_base(2, 7000))
                jump_pc = len(nma_inst_list)
                for bg in range(num_working_bg):
                    nma_inst_list.append(nma_inst(ndp_inst_opcode["LOAD"], opsize, bg, bk, 0, 0, 0))
                nma_inst_list.append(nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
                for bg in range(num_working_bg):
                    nma_inst_list.append(nma_inst(ndp_inst_opcode["MUL"], opsize, bg, bk, 0, 0, 1))
                nma_inst_list.append(nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
                for bg in range(num_working_bg):
                    nma_inst_list.append(nma_inst(ndp_inst_opcode["WBD"], opsize, bg, bk, 0, 0, 2))
                if iters_this_bk > 1:
                    nma_inst_list.append(nma_inst_inc_base(0, 1))
                    nma_inst_list.append(nma_inst_inc_base(1, 1))
                    nma_inst_list.append(nma_inst_inc_base(2, 1))
                    nma_inst_list.append(nma_inst_loop(iters_this_bk - 1, jump_pc))
            nma_inst_list.append(nma_inst(ndp_inst_opcode["EXIT"], 0, 0, 0, 0, 0, 0))
            if len(nma_inst_list) >= MAX_INST:
                print(f"Error: NMAInst count ({len(nma_inst_list)}) exceeds MAX_INST ({MAX_INST})")
                exit(1)
            all_nma_inst_lists.append(nma_inst_list)
    dump_asyncdimm_nma_inst_interleaved(f, all_nma_inst_lists)


def dot_asyncdimm(f, input_size):
    '''AsyncDIMM DOT: c = X · Y (BK interleaving)'''
    iteration, num_working_bg, opsize = asyncdimm_cal_it(input_size)
    num_banks = ASYNCDIMM_NUM_BANK
    if iteration >= num_banks:
        iterations_per_bk = iteration // num_banks
    else:
        iterations_per_bk = 1
        num_banks = iteration  # Use fewer banks when iteration < num_banks
    print(f"  AsyncDIMM DOT: size={input_size}, iteration={iteration}, "
          f"working_bg={num_working_bg}, opsize={opsize}, iter_per_bk={iterations_per_bk}")

    all_nma_inst_lists = []
    for ch in range(ASYNCDIMM_NUM_CHANNEL):
        for rk in range(ASYNCDIMM_NUM_RANK):
            nma_inst_list = []
            for bk in range(num_banks):
                iters_this_bk = iterations_per_bk + (1 if bk < (iteration % num_banks) else 0)
                if iters_this_bk == 0: continue
                nma_inst_list.append(nma_inst_set_base(0, 5000))
                nma_inst_list.append(nma_inst_set_base(1, 6000))
                nma_inst_list.append(nma_inst_set_base(2, 7000))
                jump_pc = len(nma_inst_list)
                for bg in range(num_working_bg):
                    nma_inst_list.append(nma_inst(ndp_inst_opcode["LOAD"], opsize, bg, bk, 0, 0, 0))
                nma_inst_list.append(nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
                for bg in range(num_working_bg):
                    nma_inst_list.append(nma_inst(ndp_inst_opcode["MAC"], opsize, bg, bk, 0, 0, 1))
                nma_inst_list.append(nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
                if num_working_bg > 1:
                    nma_inst_list.append(
                        nma_inst(ndp_inst_opcode["T_V_RED"], (2 * num_working_bg) - 1, 0, 0, 0, 0, 0))
                nma_inst_list.append(nma_inst(ndp_inst_opcode["T_ADD"], 0, 0, 0, 0, 0, 0))
                nma_inst_list.append(nma_inst(ndp_inst_opcode["T_S_RED"], 0, 0, 0, 0, 0, 0))
                nma_inst_list.append(nma_inst(ndp_inst_opcode["WBD"], 0, 0, bk, 0, 0, 2))
                if iters_this_bk > 1:
                    nma_inst_list.append(nma_inst_inc_base(0, 1))
                    nma_inst_list.append(nma_inst_inc_base(1, 1))
                    nma_inst_list.append(nma_inst_loop(iters_this_bk - 1, jump_pc))
            nma_inst_list.append(nma_inst(ndp_inst_opcode["EXIT"], 0, 0, 0, 0, 0, 0))
            if len(nma_inst_list) >= MAX_INST:
                print(f"Error: NMAInst count ({len(nma_inst_list)}) exceeds MAX_INST ({MAX_INST})")
                exit(1)
            all_nma_inst_lists.append(nma_inst_list)
    dump_asyncdimm_nma_inst_interleaved(f, all_nma_inst_lists)


def gemv_asyncdimm(f, input_size):
    '''
    AsyncDIMM GEMV: y = Ax (matrix-vector multiply)
    Adapted from gemv_pch (scaling=1, x4).

    Tiling algorithm:
      - Partial vector loaded to VMA via LOAD
      - MAC across bank groups for each matrix tile row
      - T_ADD + T_S_RED reduction for partial sums
      - WBD writes result

    Base registers:
      id=0: vector base (row 1000)
      id=1: matrix base (row 3000)
      id=2: result base (row 7000)
    '''
    row_size = 4096       # elements per row (FP16, 8KB physical row = 128 cols × 64B)
    n_bg = 8              # bank groups per rank
    max_p_vec_size = 8192 # max partial vector size (elements)
    n_per_acc = 32        # elements per column access (x4)
    max_opsize = 127      # 128 column accesses (0-indexed)
    opsize = max_opsize
    ndp_bk = ASYNCDIMM_NDP_TARGET_BK

    vec_size = int(mat_input_size_byte_list[input_size] / 2)  # bytes→elements (FP16)

    # Partial vector sizing
    if max_p_vec_size > vec_size:
        p_vec_size = vec_size
        col_tile = 1
        if row_size > vec_size:
            row_vec_ratio = int(row_size / vec_size)
            opsize = int((opsize + 1) / row_vec_ratio) - 1
    else:
        p_vec_size = max_p_vec_size
        col_tile = int(vec_size / p_vec_size)

    # Rows needed for partial vector
    if row_size > p_vec_size:
        n_row_p_vec = 1
    else:
        n_row_p_vec = int(p_vec_size / row_size)

    # Total tile rows across all units (ch × rank × bg)
    n_tile_row = n_bg * ASYNCDIMM_NUM_CHANNEL * ASYNCDIMM_NUM_RANK

    # Tile block row sizing (same algorithm as gemv_pch)
    tmp0 = n_row_p_vec * n_bg
    if col_tile > 1:
        tmp0 = tmp0 * 2
    tmp1 = int(1024 / tmp0)
    if tmp1 >= 256:
        n_tile_block_row = 256
    elif tmp1 >= 128:
        n_tile_block_row = 128
    elif tmp1 >= 64:
        n_tile_block_row = 64
    elif tmp1 >= 32:
        n_tile_block_row = 32
    elif tmp1 >= 16:
        n_tile_block_row = 16
    elif tmp1 >= 8:
        n_tile_block_row = 8
    elif tmp1 >= 4:
        n_tile_block_row = 4
    elif tmp1 >= 2:
        n_tile_block_row = 2
    elif tmp1 >= 1:
        n_tile_block_row = 1
    else:
        print("Error: too small n_tile_block_row")
        exit(1)

    if col_tile > 1:
        tmp2 = n_tile_block_row * n_row_p_vec * n_bg * 2
    else:
        tmp2 = n_tile_block_row * n_row_p_vec * n_bg
    if tmp2 > 1000:
        n_tile_block_row = int(n_tile_block_row / 2)

    # Iteration count
    iteration_tile_block = int(vec_size / (n_tile_block_row * n_tile_row))
    if iteration_tile_block == 0:
        n_tile_block_row = int(vec_size / n_tile_row)
        iteration_tile_block = int(vec_size / (n_tile_block_row * n_tile_row))

    # Result vector parameters
    n_partial_y = n_tile_block_row * n_bg
    post_n_it = int(n_partial_y / (max_opsize + 1))
    opsize_v_rec = max_opsize
    opsize_s_rec = max_opsize
    opsize_wbd = int(n_partial_y / n_per_acc)

    print(f"  AsyncDIMM GEMV: size={input_size}, vec_size={vec_size}")
    print(f"    opsize={opsize}, p_vec_size={p_vec_size}, col_tile={col_tile}")
    print(f"    n_row_p_vec={n_row_p_vec}, n_tile_block_row={n_tile_block_row}")
    print(f"    iteration_tile_block={iteration_tile_block}, post_n_it={post_n_it}")
    print(f"    opsize_wbd={opsize_wbd}")

    n_mac_iterations = n_tile_block_row * n_row_p_vec

    # Write DRAM (Vector Data) — BK=0 (vector uses BK=0 in LOAD)
    num_banks = ASYNCDIMM_NUM_BANK
    n_wr_dram_row = int(vec_size / row_size)
    if n_wr_dram_row == 0:
        n_wr_dram_row = 1
    print(f"    Writing vector data to DRAM: {n_wr_dram_row} rows × {ASYNCDIMM_NUM_COL} cols × {ASYNCDIMM_NUM_CHANNEL} ch × {ASYNCDIMM_NUM_RANK} rk × {n_row_p_vec} bg")
    for ro in range(n_wr_dram_row):
        for co in range(ASYNCDIMM_NUM_COL):
            for ch in range(ASYNCDIMM_NUM_CHANNEL):
                for rk in range(ASYNCDIMM_NUM_RANK):
                    for bg in range(n_row_p_vec):
                        addr = encode_asyncdimm_address(ch, rk, bg, 0, 1000 + ro, co)
                        write_normal_trace(f, 'ST', addr)

    # BK interleaving: split MAC iterations into BK phases
    if n_mac_iterations >= num_banks:
        mac_iters_per_bk = n_mac_iterations // num_banks
    else:
        mac_iters_per_bk = 1
        num_banks = n_mac_iterations  # Use fewer banks for MAC phase

    all_nma_inst_lists = []
    for ch in range(ASYNCDIMM_NUM_CHANNEL):
        for rk in range(ASYNCDIMM_NUM_RANK):
            nma_inst_list = []

            nma_inst_list.append(nma_inst_set_base(1, 3000))  # matrix base
            nma_inst_list.append(nma_inst_set_base(2, 7000))  # result base

            if col_tile > 1:
                jump_outer = len(nma_inst_list)
                nma_inst_list.append(nma_inst_set_base(0, 1000))
            else:
                nma_inst_list.append(nma_inst_set_base(0, 1000))
                jump_outer = len(nma_inst_list)

            # Load partial vector (BK=0)
            for bg in range(n_row_p_vec):
                nma_inst_list.append(
                    nma_inst(ndp_inst_opcode["LOAD"], opsize, bg, 0, 0, 0, 0))
            nma_inst_list.append(
                nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))

            # MAC — split into BK phases
            for bk_phase in range(num_banks):
                iters_this_bk = mac_iters_per_bk + (1 if bk_phase < (n_mac_iterations % num_banks) else 0)
                if iters_this_bk == 0: continue
                jump_mac = len(nma_inst_list)
                for bg in range(n_bg):
                    # MAC bk FIXED to ndp_bk (=ASYNCDIMM_NDP_TARGET_BK=3): all MAC
                    # matrix reads target bank 3 (bk_phase no longer used as bank).
                    nma_inst_list.append(
                        nma_inst(ndp_inst_opcode["MAC"], opsize, bg, ndp_bk, 0, 0, 1))
                nma_inst_list.append(
                    nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
                nma_inst_list.append(nma_inst_inc_base(1, 1))
                if iters_this_bk > 1:
                    nma_inst_list.append(
                        nma_inst_loop(iters_this_bk - 1, jump_mac))

            # Column tile inner loop (col_tile > 1)
            if col_tile > 1:
                jump_col = len(nma_inst_list)
                nma_inst_list.append(nma_inst_inc_base(0, n_row_p_vec))

                for bg in range(n_row_p_vec):
                    nma_inst_list.append(
                        nma_inst(ndp_inst_opcode["LOAD"], opsize, bg, 0, 0, 0, 0))
                nma_inst_list.append(
                    nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))

                # MAC for col tile — same BK phase split
                for bk_phase in range(num_banks):
                    iters_this_bk = mac_iters_per_bk + (1 if bk_phase < (n_mac_iterations % num_banks) else 0)
                    if iters_this_bk == 0: continue
                    jump_mac2 = len(nma_inst_list)
                    for bg in range(n_bg):
                        # MAC bk FIXED to ndp_bk (=ASYNCDIMM_NDP_TARGET_BK=3).
                        nma_inst_list.append(
                            nma_inst(ndp_inst_opcode["MAC"], opsize, bg, ndp_bk, 0, 0, 1))
                    nma_inst_list.append(
                        nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
                    nma_inst_list.append(nma_inst_inc_base(1, 1))
                    if iters_this_bk > 1:
                        nma_inst_list.append(
                            nma_inst_loop(iters_this_bk - 1, jump_mac2))

                if col_tile > 2:
                    nma_inst_list.append(
                        nma_inst_loop(col_tile - 2, jump_col))

            # Final barrier before reduction
            nma_inst_list.append(
                nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))

            # Reduction: T_ADD (partial sum vector reduction)
            if post_n_it // n_bg > 0:
                for _ in range(post_n_it // n_bg):
                    for bg in range(n_bg):
                        nma_inst_list.append(
                            nma_inst(ndp_inst_opcode["T_ADD"], opsize_v_rec, bg, 0, 0, 0, 0))
                    nma_inst_list.append(
                        nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
            if post_n_it % n_bg != 0:
                for bg in range(post_n_it % n_bg):
                    nma_inst_list.append(
                        nma_inst(ndp_inst_opcode["T_ADD"], opsize_v_rec, bg, 0, 0, 0, 0))
                nma_inst_list.append(
                    nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))

            # Reduction: T_S_RED (scalar reduction)
            if post_n_it // n_bg > 0:
                for _ in range(post_n_it // n_bg):
                    for bg in range(n_bg):
                        nma_inst_list.append(
                            nma_inst(ndp_inst_opcode["T_S_RED"], opsize_s_rec, bg, 0, 0, 0, 0))
                    nma_inst_list.append(
                        nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
            if post_n_it % n_bg != 0:
                for bg in range(post_n_it % n_bg):
                    nma_inst_list.append(
                        nma_inst(ndp_inst_opcode["T_S_RED"], opsize_s_rec, bg, 0, 0, 0, 0))
                nma_inst_list.append(
                    nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))

            # WBD result (bg=0, BK=0, write to base[2])
            nma_inst_list.append(
                nma_inst(ndp_inst_opcode["WBD"], opsize_wbd, 0, 0, 0, 0, 2))

            # Outer loop: advance result base + repeat
            if iteration_tile_block > 1:
                nma_inst_list.append(nma_inst_inc_base(2, 1))
                nma_inst_list.append(
                    nma_inst_loop(iteration_tile_block - 1, jump_outer))

            nma_inst_list.append(
                nma_inst(ndp_inst_opcode["EXIT"], 0, 0, 0, 0, 0, 0))

            if len(nma_inst_list) >= MAX_INST:
                print(f"Error: NMAInst count ({len(nma_inst_list)}) exceeds MAX_INST ({MAX_INST})")
                exit(1)

            all_nma_inst_lists.append(nma_inst_list)
    dump_asyncdimm_nma_inst_interleaved(f, all_nma_inst_lists)


def gemv_asyncdimm_intv(f, input_size):
    '''
    AsyncDIMM GEMV (BANK-INTERLEAVED variant of gemv_asyncdimm).

    Identical tiling/parameters and total MAC work as gemv_asyncdimm, but the
    MAC matrix reads rotate the bank per row-tile (bk = tile % num_banks),
    DBX-style, instead of processing one bank fully at a time (phased).
    Compaction is preserved by emitting one num_banks-wide super-block (one
    tile per bank, advancing the matrix row between banks) and LOOPing it.

    Effect: at any instant the NMA has reads outstanding across all banks
    (1 BARRIER per num_banks tiles, vs 1 per tile in the phased version) ->
    higher bank-level parallelism. Matrix layout is round-robin (row 3000+t ->
    bank t % num_banks); matrix data is read-only/timing-only so layout is implicit.

    Base registers: id=0 vector(row1000), id=1 matrix(row3000), id=2 result(row7000)
    '''
    row_size = 4096
    n_bg = 8
    max_p_vec_size = 8192
    n_per_acc = 32
    max_opsize = 127
    opsize = max_opsize
    ndp_bk = ASYNCDIMM_NDP_TARGET_BK  # unused for MAC here (interleaved); kept for parity

    vec_size = int(mat_input_size_byte_list[input_size] / 2)

    # Partial vector sizing
    if max_p_vec_size > vec_size:
        p_vec_size = vec_size
        col_tile = 1
        if row_size > vec_size:
            row_vec_ratio = int(row_size / vec_size)
            opsize = int((opsize + 1) / row_vec_ratio) - 1
    else:
        p_vec_size = max_p_vec_size
        col_tile = int(vec_size / p_vec_size)

    if row_size > p_vec_size:
        n_row_p_vec = 1
    else:
        n_row_p_vec = int(p_vec_size / row_size)

    n_tile_row = n_bg * ASYNCDIMM_NUM_CHANNEL * ASYNCDIMM_NUM_RANK

    tmp0 = n_row_p_vec * n_bg
    if col_tile > 1:
        tmp0 = tmp0 * 2
    tmp1 = int(1024 / tmp0)
    if tmp1 >= 256:
        n_tile_block_row = 256
    elif tmp1 >= 128:
        n_tile_block_row = 128
    elif tmp1 >= 64:
        n_tile_block_row = 64
    elif tmp1 >= 32:
        n_tile_block_row = 32
    elif tmp1 >= 16:
        n_tile_block_row = 16
    elif tmp1 >= 8:
        n_tile_block_row = 8
    elif tmp1 >= 4:
        n_tile_block_row = 4
    elif tmp1 >= 2:
        n_tile_block_row = 2
    elif tmp1 >= 1:
        n_tile_block_row = 1
    else:
        print("Error: too small n_tile_block_row")
        exit(1)

    if col_tile > 1:
        tmp2 = n_tile_block_row * n_row_p_vec * n_bg * 2
    else:
        tmp2 = n_tile_block_row * n_row_p_vec * n_bg
    if tmp2 > 1000:
        n_tile_block_row = int(n_tile_block_row / 2)

    iteration_tile_block = int(vec_size / (n_tile_block_row * n_tile_row))
    if iteration_tile_block == 0:
        n_tile_block_row = int(vec_size / n_tile_row)
        iteration_tile_block = int(vec_size / (n_tile_block_row * n_tile_row))

    n_partial_y = n_tile_block_row * n_bg
    post_n_it = int(n_partial_y / (max_opsize + 1))
    opsize_v_rec = max_opsize
    opsize_s_rec = max_opsize
    opsize_wbd = int(n_partial_y / n_per_acc)

    print(f"  AsyncDIMM GEMV (INTERLEAVED): size={input_size}, vec_size={vec_size}")
    print(f"    opsize={opsize}, p_vec_size={p_vec_size}, col_tile={col_tile}")
    print(f"    n_row_p_vec={n_row_p_vec}, n_tile_block_row={n_tile_block_row}")
    print(f"    iteration_tile_block={iteration_tile_block}, post_n_it={post_n_it}")
    print(f"    opsize_wbd={opsize_wbd}")

    n_mac_iterations = n_tile_block_row * n_row_p_vec

    # Write DRAM (Vector Data) — BK=0
    num_banks = ASYNCDIMM_NUM_BANK
    n_wr_dram_row = int(vec_size / row_size)
    if n_wr_dram_row == 0:
        n_wr_dram_row = 1
    print(f"    Writing vector data to DRAM: {n_wr_dram_row} rows × {ASYNCDIMM_NUM_COL} cols × {ASYNCDIMM_NUM_CHANNEL} ch × {ASYNCDIMM_NUM_RANK} rk × {n_row_p_vec} bg")
    for ro in range(n_wr_dram_row):
        for co in range(ASYNCDIMM_NUM_COL):
            for ch in range(ASYNCDIMM_NUM_CHANNEL):
                for rk in range(ASYNCDIMM_NUM_RANK):
                    for bg in range(n_row_p_vec):
                        addr = encode_asyncdimm_address(ch, rk, bg, 0, 1000 + ro, co)
                        write_normal_trace(f, 'ST', addr)

    # For MAC phase the bank rotates; clamp super-block width to available tiles.
    if n_mac_iterations < num_banks:
        num_banks = n_mac_iterations

    def emit_interleaved_mac(lst):
        """Emit n_mac_iterations row-tiles, bk = tile % num_banks (interleaved),
        as a num_banks-wide super-block + LOOP, plus a remainder block."""
        rounds = n_mac_iterations // num_banks
        rem    = n_mac_iterations % num_banks
        if rounds > 0:
            jump_mac = len(lst)
            for bk in range(num_banks):            # one tile per bank, rotating
                for bg in range(n_bg):
                    lst.append(nma_inst(ndp_inst_opcode["MAC"], opsize, bg, bk, 0, 0, 1))
                lst.append(nma_inst_inc_base(1, 1))   # next matrix row tile
            lst.append(nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
            if rounds > 1:
                lst.append(nma_inst_loop(rounds - 1, jump_mac))
        for bk in range(rem):                      # leftover tiles
            for bg in range(n_bg):
                lst.append(nma_inst(ndp_inst_opcode["MAC"], opsize, bg, bk, 0, 0, 1))
            lst.append(nma_inst_inc_base(1, 1))
        if rem > 0:
            lst.append(nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))

    all_nma_inst_lists = []
    for ch in range(ASYNCDIMM_NUM_CHANNEL):
        for rk in range(ASYNCDIMM_NUM_RANK):
            nma_inst_list = []

            nma_inst_list.append(nma_inst_set_base(1, 3000))  # matrix base
            nma_inst_list.append(nma_inst_set_base(2, 7000))  # result base

            if col_tile > 1:
                jump_outer = len(nma_inst_list)
                nma_inst_list.append(nma_inst_set_base(0, 1000))
            else:
                nma_inst_list.append(nma_inst_set_base(0, 1000))
                jump_outer = len(nma_inst_list)

            # Load partial vector (BK=0)
            for bg in range(n_row_p_vec):
                nma_inst_list.append(
                    nma_inst(ndp_inst_opcode["LOAD"], opsize, bg, 0, 0, 0, 0))
            nma_inst_list.append(
                nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))

            # MAC — INTERLEAVED across banks
            emit_interleaved_mac(nma_inst_list)

            # Column tile inner loop (col_tile > 1)
            if col_tile > 1:
                jump_col = len(nma_inst_list)
                nma_inst_list.append(nma_inst_inc_base(0, n_row_p_vec))

                for bg in range(n_row_p_vec):
                    nma_inst_list.append(
                        nma_inst(ndp_inst_opcode["LOAD"], opsize, bg, 0, 0, 0, 0))
                nma_inst_list.append(
                    nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))

                # MAC for col tile — INTERLEAVED
                emit_interleaved_mac(nma_inst_list)

                if col_tile > 2:
                    nma_inst_list.append(
                        nma_inst_loop(col_tile - 2, jump_col))

            # Final barrier before reduction
            nma_inst_list.append(
                nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))

            # Reduction: T_ADD (partial sum vector reduction)
            if post_n_it // n_bg > 0:
                for _ in range(post_n_it // n_bg):
                    for bg in range(n_bg):
                        nma_inst_list.append(
                            nma_inst(ndp_inst_opcode["T_ADD"], opsize_v_rec, bg, 0, 0, 0, 0))
                    nma_inst_list.append(
                        nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
            if post_n_it % n_bg != 0:
                for bg in range(post_n_it % n_bg):
                    nma_inst_list.append(
                        nma_inst(ndp_inst_opcode["T_ADD"], opsize_v_rec, bg, 0, 0, 0, 0))
                nma_inst_list.append(
                    nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))

            # Reduction: T_S_RED (scalar reduction)
            if post_n_it // n_bg > 0:
                for _ in range(post_n_it // n_bg):
                    for bg in range(n_bg):
                        nma_inst_list.append(
                            nma_inst(ndp_inst_opcode["T_S_RED"], opsize_s_rec, bg, 0, 0, 0, 0))
                    nma_inst_list.append(
                        nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
            if post_n_it % n_bg != 0:
                for bg in range(post_n_it % n_bg):
                    nma_inst_list.append(
                        nma_inst(ndp_inst_opcode["T_S_RED"], opsize_s_rec, bg, 0, 0, 0, 0))
                nma_inst_list.append(
                    nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))

            # WBD result
            nma_inst_list.append(
                nma_inst(ndp_inst_opcode["WBD"], opsize_wbd, 0, 0, 0, 0, 2))

            # Outer loop
            if iteration_tile_block > 1:
                nma_inst_list.append(nma_inst_inc_base(2, 1))
                nma_inst_list.append(
                    nma_inst_loop(iteration_tile_block - 1, jump_outer))

            nma_inst_list.append(
                nma_inst(ndp_inst_opcode["EXIT"], 0, 0, 0, 0, 0, 0))

            if len(nma_inst_list) >= MAX_INST:
                print(f"Error: NMAInst count ({len(nma_inst_list)}) exceeds MAX_INST ({MAX_INST})")
                exit(1)

            all_nma_inst_lists.append(nma_inst_list)
    dump_asyncdimm_nma_inst_interleaved(f, all_nma_inst_lists)


def generate_trace(workload, size, output_path='', pch=True, is_ndp_ops=True, scaling_factor=-1, num_dimm=1):
    global GEN_PCH_NORMAL_MODE
    global NUM_DIMM
    global NUM_CHANNEL
    NUM_DIMM = num_dimm
    NUM_CHANNEL = int(NUM_CH_PER_DIMM * NUM_DIMM)
    if pch:
        GEN_PCH_NORMAL_MODE = True
    else:
        GEN_PCH_NORMAL_MODE = False

    file_name = "none.txt"
    if workload in workload_list:
        file_name = workload + ".txt"
    else:
        print("Error: Not Valid Workload")
        exit(1)

    if workload == "GEMV":
        if size in mat_input_size_list:
            file_name = size + "_" + file_name        
        else:
            print("Error: Wrong Input Size")
            exit(1)
    else:
        if size in input_size_list:
            file_name = size + "_" + file_name
        else:
            print("Error: Wrong Input Size")
            exit(1)

    # DIMM tag: only added when num_dimm > 1 (backward compatible)
    dimm_tag = f"_d{num_dimm}" if num_dimm > 1 else ""

    if is_ndp_ops:
        if scaling_factor == 1:
            file_name = f"pch_ndp_x4{dimm_tag}_" + file_name
        elif scaling_factor == 2:
            file_name = f"pch_ndp_x8{dimm_tag}_" + file_name
        elif scaling_factor == 4:
            file_name = f"pch_ndp_x16{dimm_tag}_" + file_name
        else:
            print("Error: Wrong Input Size")
            exit(1)
    else:
        if pch:
            if scaling_factor == 1:
                file_name = f"pch_non_ndp_x4{dimm_tag}_" + file_name
            elif scaling_factor == 2:
                file_name = f"pch_non_ndp_x8{dimm_tag}_" + file_name
            elif scaling_factor == 4:
                file_name = f"pch_non_ndp_x16{dimm_tag}_" + file_name
        else:
            file_name = f"baseline{dimm_tag}_" + file_name
    
    # Set Address Mapping Scheme 
    config_scale_factor(scaling_factor)

    file_name = output_path + "/" + file_name
    # Size: "8K","32K","128K","512K","2M","8M" (GEMV: 8K, 16K, 32K, 64K, 128K)
    # workload: "AXPBY", "AXPBYPCZ", "AXPY", "COPY", "XMY", "DOT", "SCAL", "GEMV"
    # Compute per-PCH byte size for BLAS 1-level (fixed total data)
    if workload != "GEMV":
        per_pch = calc_per_pch_bytes(size)
    with open(file_name, 'w') as f:
        if is_ndp_ops:
            if workload == "AXPBY":
                axpby_pch(f,per_pch,scaling_factor)
            elif workload == "AXPBYPCZ":
                axpbypcz_pch(f,per_pch,scaling_factor)
            elif workload == "AXPY":
                axpy_pch(f,per_pch,scaling_factor)
            elif workload == "COPY":
                copy_pch(f,per_pch,scaling_factor)
            elif workload == "XMY":
                xmy_pch(f,per_pch,scaling_factor)
            elif workload == "DOT":
                dot_pch(f,per_pch,scaling_factor)
            elif workload == "GEMV":
                gemv_pch(f,size,scaling_factor)                                            
            else:
                print("Error: Not Implemented Workload")
                exit(1)
        else:
            if workload == "AXPBY":
                axpby_normal(f,size)
            elif workload == "AXPBYPCZ":
                axpbypcz_normal(f,size)
            elif workload == "AXPY":
                axpy_normal(f,size)          
            elif workload == "COPY":
                copy_normal(f,size)          
            elif workload == "XMY":
                xmy_normal(f,size)                                    
            elif workload == "DOT":
                dot_normal(f,size)  
            elif workload == "GEMV":
                gemv_normal(f,size)                    
            else:
                print("Error: Not Implemented Workload")
                exit(1)

    print(f"-> Generated memory traces in '{file_name}'.")

def ivf_scan_fp16_asyncdimm(f, dataset_label, num_dimm=1):
    '''
    AsyncDIMM FP16 IVF Scan — NMA port of ivf_scan_fp16_pch (fused SUB_MUL_S_RED).

    Mirrors the DBX FP16 IVF (squared-L2 to ~sqrt(N) inverted-list vectors) but on the
    AsyncDIMM NMA model: ONE unified NMAInst stream per NMA unit (channel × rank), no
    SELF_EXEC (NMA MC always self-executes), BARRIER between phases. num_units scales as
    ASYNCDIMM_NUM_CHANNEL × ASYNCDIMM_NUM_RANK = 8 × num_dimm (same as DBX num_pch).

    WORK-CONSERVING across DIMM (same as DBX): each unit scans EXACTLY vec/unit vectors —
    full 128-vec rows (opsize 127/31) + one partial row (opsize n-1 / n//4-1), no over-read.

    Per iteration (1 col/BG per FP16 vector, X from DRAM, query Y from VMA):
        SUB_MUL_S_RED bg (id=1, reads X)  → BARRIER → T_ADD×3 (cross-BG, VMA) → BARRIER
    Batched WBD (id=2) flushes `citers` cols/BG after each chunk's inner loop.
    '''
    # DIMM scaling
    config_asyncdimm_dimm(num_dimm)
    N = ivf_dataset_N[dataset_label]
    nlist = round(math.sqrt(N))
    list_size = round(N / nlist)
    num_units = ASYNCDIMM_NUM_CHANNEL * ASYNCDIMM_NUM_RANK   # 8 × num_dimm

    total_vectors  = IVF_NPROBE * list_size
    vectors_per_u  = math.ceil(total_vectors / num_units)

    bk        = ASYNCDIMM_NDP_TARGET_BK
    n_pv_grp  = IVF_NUM_PV_GROUPS
    op_smsr   = IVF_FP16_OPSIZE_SMSR                  # 127 (full row)
    op_tadd   = IVF_FP16_OPSIZE_TADD                  # 31

    VPL         = IVF_FP16_L2_PER_LOOP                # 128 vec/full row
    n_full_rows = vectors_per_u // VPL
    rem_vecs    = vectors_per_u %  VPL

    def _opsizes(n_vec):
        return n_vec - 1, max(0, n_vec // 4 - 1)

    P         = IVF_FP16_P_LOOP_MAX
    num_full  = n_full_rows // P
    remainder = n_full_rows %  P
    chunks    = [P] * num_full + ([remainder] if remainder else [])

    print(f"  IVF Scan FP16 AsyncDIMM {dataset_label}: N={N}, list_size={list_size}, "
          f"num_units={num_units}, vec/unit={vectors_per_u}, "
          f"full_rows={n_full_rows}(chunks={chunks}), partial_vecs={rem_vecs}"
          + (f" [partial op_smsr={rem_vecs-1}, op_tadd={max(0, rem_vecs//4-1)}]" if rem_vecs else ""))

    LIST_ROW, OUT_ROW = 5000, 7000

    all_nma_inst_lists = []
    for ch in range(ASYNCDIMM_NUM_CHANNEL):
        for rk in range(ASYNCDIMM_NUM_RANK):
            il = []
            il.append(nma_inst_set_base(1, LIST_ROW))     # list-vector base (X)
            il.append(nma_inst_set_base(2, OUT_ROW))      # output base
            def _emit_chunk(citers, os, ot):
                jump = len(il)
                for bg in range(n_pv_grp):                # SUB_MUL_S_RED reads X from DRAM
                    il.append(nma_inst(ndp_inst_opcode["SUB_MUL_S_RED"], os, bg, bk, 0, 0, 1))
                il.append(nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
                il.append(nma_inst(ndp_inst_opcode["T_ADD"], ot, 0, bk, 0, 0, 2))   # BG0 += BG1
                il.append(nma_inst(ndp_inst_opcode["T_ADD"], ot, 2, bk, 0, 0, 2))   # BG2 += BG3
                il.append(nma_inst(ndp_inst_opcode["BARRIER"], 0, 0, 0, 0, 0, 0))
                il.append(nma_inst(ndp_inst_opcode["T_ADD"], ot, 0, bk, 0, 0, 2))   # BG0 += BG2 = final
                if citers > 1:
                    il.append(nma_inst_inc_base(1, 1))    # next list row
                    il.append(nma_inst_loop(citers - 1, jump))
                wbd_op = IVF_FP16_WBD_COL_PER_LOOP * citers - 1
                for bg in range(n_pv_grp):                # batched write-back of distances
                    il.append(nma_inst(ndp_inst_opcode["WBD"], wbd_op, bg, bk, 0, 0, 2))
                il.append(nma_inst_inc_base(2, 1))        # next output row
            for c in chunks:
                _emit_chunk(c, op_smsr, op_tadd)
            if rem_vecs:                                  # work-conserving partial row
                os_p, ot_p = _opsizes(rem_vecs)
                _emit_chunk(1, os_p, ot_p)
            il.append(nma_inst(ndp_inst_opcode["EXIT"], 0, 0, 0, 0, 0, 0))
            if len(il) >= MAX_INST:
                print(f"Error: NMAInst count ({len(il)}) exceeds MAX_INST ({MAX_INST})")
                exit(1)
            all_nma_inst_lists.append(il)
    dump_asyncdimm_nma_inst_interleaved(f, all_nma_inst_lists)


def generate_asyncdimm_trace(workload, size, output_path='', num_dimm=1):
    """Generate trace for AsyncDIMM NMA workload (base DDR5, rank-level NMA MC).

    num_dimm scales the channel count (2 CH/DIMM); fixed total-data model
    distributes the same total work across the larger NMA-unit pool."""
    asyncdimm_workloads = {"COPY", "AXPY", "AXPBY", "AXPBYPCZ", "XMY", "DOT", "GEMV", "GEMV_INTV"}

    if workload not in asyncdimm_workloads:
        print(f"Error: AsyncDIMM workload '{workload}' not implemented. Available: {asyncdimm_workloads}")
        return

    # GEMV / GEMV_INTV use mat_input_size_list; others use input_size_list
    if workload in ("GEMV", "GEMV_INTV"):
        if size not in mat_input_size_list:
            print(f"Error: Invalid GEMV size '{size}'")
            return
    else:
        if size not in input_size_list:
            print(f"Error: Invalid size '{size}'")
            return

    # Configure channel count for the requested DIMM count
    config_asyncdimm_dimm(num_dimm)

    # DIMM tag: only added when num_dimm > 1 (backward compatible)
    dimm_tag = f"_d{num_dimm}" if num_dimm > 1 else ""
    file_name = f"asyncdimm_nma{dimm_tag}_{size}_{workload}.txt"
    file_name = output_path + "/" + file_name

    workload_funcs = {
        "COPY":     copy_asyncdimm,
        "AXPY":     axpy_asyncdimm,
        "AXPBY":    axpby_asyncdimm,
        "AXPBYPCZ": axpbypcz_asyncdimm,
        "XMY":      xmy_asyncdimm,
        "DOT":      dot_asyncdimm,
        "GEMV":     gemv_asyncdimm,
        "GEMV_INTV": gemv_asyncdimm_intv,
    }

    with open(file_name, 'w') as f:
        workload_funcs[workload](f, size)

    print(f"-> Generated AsyncDIMM trace in '{file_name}'.")


def generate_sls_trace(sls_config_name, output_path=''):
    """Generate baseline SLS trace for conventional DDR5."""
    if sls_config_name not in sls_config_list:
        print(f"Error: Invalid SLS config '{sls_config_name}'. Available: {list(sls_config_list.keys())}")
        return

    file_name = f"baseline_{sls_config_name}.txt"
    file_name = output_path + "/" + file_name

    with open(file_name, 'w') as f:
        sls_normal(f, sls_config_name)

    print(f"-> Generated SLS trace in '{file_name}'.")


def generate_ivf_trace(dataset_label, output_path=''):
    """Generate DBX-DIMM IVF Scan trace for a dataset size (1M/10M/100M/1B), x4, 1 DIMM."""
    if dataset_label not in ivf_dataset_list:
        print(f"Error: Invalid IVF dataset '{dataset_label}'. Available: {ivf_dataset_list}")
        return
    config_scale_factor(1)   # x4, 1-DIMM baseline (FP32 in DRAM)
    file_name = output_path + "/" + f"ivf_scan_{dataset_label}.txt"
    with open(file_name, 'w') as f:
        ivf_scan_pch(f, dataset_label)
    print(f"-> Generated IVF Scan trace in '{file_name}'.")


def generate_ivf_trace_fp16(dataset_label, output_path='', num_dimm=1, scaling_factor=1):
    """Generate DBX-DIMM FP16 IVF Scan trace (fused SUB_MUL_S_RED) for a dataset size.

    num_dimm scales the channel count (2 CH/DIMM); the fixed inverted list is spread across
    more PCH units, shrinking per-PCH inner_iters. dimm_tag (_dN) added when num_dimm>1.
    scaling_factor 1/2/4 = DBX device width x4/x8/x16 (NDP_ACC_GRA 1/2/4): wider device packs
    more FP16 per column access -> op_smsr/op_tadd scale down (fewer/wider NDP reads, same data).
    Device tag: x4 keeps the legacy untagged name; x8/x16 get '_x8'/'_x16'."""
    if dataset_label not in ivf_dataset_list:
        print(f"Error: Invalid IVF dataset '{dataset_label}'. Available: {ivf_dataset_list}")
        return
    if scaling_factor not in (1, 2, 4):
        print(f"Error: scaling_factor must be 1(x4)/2(x8)/4(x16), got {scaling_factor}")
        return
    global NUM_DIMM
    NUM_DIMM = num_dimm
    config_scale_factor(scaling_factor)   # x4/x8/x16 -> NDP_ACC_GRA + NUM_CHANNEL = 2*num_dimm
    dev_tag  = {1: "", 2: "_x8", 4: "_x16"}[scaling_factor]
    dimm_tag = f"_d{num_dimm}" if num_dimm > 1 else ""
    file_name = output_path + "/" + f"ivf_scan_fp16{dev_tag}{dimm_tag}_{dataset_label}.txt"
    with open(file_name, 'w') as f:
        ivf_scan_fp16_pch(f, dataset_label, num_dimm)
    print(f"-> Generated IVF Scan FP16 trace (x{4*scaling_factor}) in '{file_name}'.")


def generate_ivf_trace_fp16_asyncdimm(dataset_label, output_path='', num_dimm=1):
    """Generate AsyncDIMM FP16 IVF Scan trace (NMA SUB_MUL_S_RED), DIMM-scaled & work-conserving.
    dimm_tag (_dN) added when num_dimm>1; channel count = 2 CH/DIMM × num_dimm."""
    if dataset_label not in ivf_dataset_list:
        print(f"Error: Invalid IVF dataset '{dataset_label}'. Available: {ivf_dataset_list}")
        return
    dimm_tag = f"_d{num_dimm}" if num_dimm > 1 else ""
    file_name = output_path + "/" + f"ivf_scan_fp16_asyncdimm{dimm_tag}_{dataset_label}.txt"
    with open(file_name, 'w') as f:
        ivf_scan_fp16_asyncdimm(f, dataset_label, num_dimm)
    print(f"-> Generated AsyncDIMM IVF Scan FP16 trace in '{file_name}'.")


# -------------------------------------------------------------------------
#  IVF FP16 BASELINE / DBX_T scan trace  (conventional CPU scan, NO offload)
#
#  The host CPU streams EVERY scanned vector from DRAM, computes the L2 distance,
#  and writes the per-vector result back to DRAM. Unlike the NDP/NMA traces this is
#  plain LD/ST host traffic (served by the GenericDRAM host path, or the DDR5-pCH
#  host path for DBX_T). Used as:
#    - Baseline : GenericDRAM  (GEN_PCH_NORMAL_MODE=False)  — standard DDR5
#    - DBX_T     : DDR5-pCH     (GEN_PCH_NORMAL_MODE=True)   — DBX-DIMM org, host scan
#
#  nprobe is BAKED INTO the trace: it reads nprobe×list_size vectors as ONE
#  contiguous sweep (the 32 probed lists are concatenated, NOT a 32× repeat).
#  Sized by dataset (list_size≈sqrt(N)) and laid out across all 2×num_dimm channels
#  (more DIMMs -> the fixed read set spreads over more channels = more host BLP).
# -------------------------------------------------------------------------
def ivf_scan_fp16_baseline(f, dataset_label, num_dimm=1, nprobe=IVF_NPROBE_EVAL):
    N         = ivf_dataset_N[dataset_label]
    nlist     = round(math.sqrt(N))
    list_size = round(N / nlist)                       # ~sqrt(N) vectors per inverted list
    total_vectors = nprobe * list_size                 # 32 probed lists concatenated
    # FP16 vector = 256 B = 4 cache lines (64 B); read X for every scanned vector.
    vec_bytes      = IVF_VEC_BYTES // 2                 # 256 B (FP16) vs 512 B (FP32)
    lines_per_vec  = vec_bytes // 64                    # 4
    num_rd = total_vectors * lines_per_vec             # all-vector reads (size-fixed; dimm only spreads)
    # Write back one FP16 L2-distance per vector (2 B), packed 32/cache-line.
    num_wr = max(1, math.ceil(total_vectors * 2 / 64))
    IVF_BASE_RD_ROW, IVF_BASE_WR_ROW = 5000, 7000
    print(f"[IVF-BASELINE{'(pch)' if GEN_PCH_NORMAL_MODE else ''}] {dataset_label} d{num_dimm}: "
          f"nprobe={nprobe}, list_size={list_size}, vectors={total_vectors}, "
          f"RD={num_rd} lines ({num_rd*64/1e6:.1f} MB), WR={num_wr} lines")
    if GEN_PCH_NORMAL_MODE:                            # DBX_T (DDR5-pCH host path)
        gen_normal_req_from_row_pch(f, IVF_BASE_RD_ROW, num_rd, 'LD')
        gen_normal_req_from_row_pch(f, IVF_BASE_WR_ROW, num_wr, 'ST')
    else:                                              # Baseline (GenericDRAM)
        gen_normal_req_from_row(f, IVF_BASE_RD_ROW, num_rd, 'LD')
        gen_normal_req_from_row(f, IVF_BASE_WR_ROW, num_wr, 'ST')


def generate_ivf_baseline_trace(dataset_label, output_path='', num_dimm=1, pch=False, nprobe=IVF_NPROBE_EVAL):
    """Generate the IVF FP16 baseline/DBX_T CPU scan trace (read-all + write-back).
    pch=False -> Baseline (GenericDRAM);  pch=True -> DBX_T (DDR5-pCH host path).
    num_dimm scales NUM_CHANNEL (=2×num_dimm); nprobe (=32) is baked into the trace."""
    if dataset_label not in ivf_dataset_list:
        print(f"Error: Invalid IVF dataset '{dataset_label}'. Available: {ivf_dataset_list}")
        return
    global NUM_DIMM, GEN_PCH_NORMAL_MODE
    NUM_DIMM = num_dimm
    config_scale_factor(1)                              # x4 device + NUM_CHANNEL = 2*num_dimm + NORMAL dims
    GEN_PCH_NORMAL_MODE = pch
    dimm_tag = f"_d{num_dimm}" if num_dimm > 1 else ""
    tag = "dbxt" if pch else "baseline"                 # DBX_T (pch) vs Baseline (generic)
    file_name = output_path + "/" + f"ivf_scan_fp16_{tag}{dimm_tag}_{dataset_label}.txt"
    with open(file_name, 'w') as f:
        ivf_scan_fp16_baseline(f, dataset_label, num_dimm, nprobe)
    print(f"-> Generated IVF {'DBX_T' if pch else 'Baseline'} scan trace in '{file_name}'.")


def _worker_ivf_fp16_baseline_trace(args):
    """Worker — IVF FP16 baseline/DBX_T scan trace.
    args: (dataset_label, output_path, num_dimm, pch)."""
    dataset_label, output_path, num_dimm, pch = args
    generate_ivf_baseline_trace(dataset_label, output_path, num_dimm, pch)


def crete_folder(folder_path):
    if not os.path.exists(folder_path):
        os.mkdir(folder_path)

def _worker_generate_trace(args):
    """Worker for ProcessPoolExecutor — each process has independent globals."""
    workload, size, output_path, pch, is_ndp_ops, scaling_factor, num_dimm = args
    generate_trace(workload, size, output_path, pch, is_ndp_ops, scaling_factor, num_dimm)

def _worker_asyncdimm_trace(args):
    """Worker for ProcessPoolExecutor — AsyncDIMM trace generation.
    args: (workload, size, output_path) or (workload, size, output_path, num_dimm)."""
    if len(args) == 4:
        workload, size, output_path, num_dimm = args
    else:
        workload, size, output_path = args
        num_dimm = 1
    generate_asyncdimm_trace(workload, size, output_path, num_dimm)

def _worker_sls_trace(args):
    """Worker for ProcessPoolExecutor — SLS trace generation."""
    sls_cfg, output_path = args
    generate_sls_trace(sls_cfg, output_path)

def _worker_sls_pch_trace(args):
    """Worker for ProcessPoolExecutor — SLS DBX trace generation."""
    sls_cfg, output_path = args
    generate_sls_pch_trace(sls_cfg, output_path)

def _worker_ivf_trace(args):
    """Worker for ProcessPoolExecutor — IVF Scan trace generation."""
    dataset_label, output_path = args
    generate_ivf_trace(dataset_label, output_path)

def _worker_ivf_fp16_trace(args):
    """Worker for ProcessPoolExecutor — FP16 IVF Scan trace generation.
    args: (dataset_label, output_path) or (dataset_label, output_path, num_dimm)."""
    if len(args) == 3:
        dataset_label, output_path, num_dimm = args
    else:
        dataset_label, output_path = args
        num_dimm = 1
    generate_ivf_trace_fp16(dataset_label, output_path, num_dimm)


def _worker_ivf_fp16_asyncdimm_trace(args):
    """Worker — AsyncDIMM FP16 IVF Scan trace.
    args: (dataset_label, output_path) or (dataset_label, output_path, num_dimm)."""
    if len(args) == 3:
        dataset_label, output_path, num_dimm = args
    else:
        dataset_label, output_path = args
        num_dimm = 1
    generate_ivf_trace_fp16_asyncdimm(dataset_label, output_path, num_dimm)


if __name__ == '__main__':
    from concurrent.futures import ProcessPoolExecutor, as_completed
    import time
    import argparse

    print("=" * 72)
    print(" NDP Workload Trace Generator (Parallel)")
    print("=" * 72)

    parser = argparse.ArgumentParser(description="Parallel NDP trace generator")
    parser.add_argument("-j", "--workers", type=int, default=os.cpu_count() or 8,
                        help="Number of parallel workers (default: CPU count)")
    parser.add_argument("-o", "--output", type=str, default="generated_traces_p",
                        help="Output root directory (default: generated_traces_p)")
    args = parser.parse_args()

    BLAS_WORKLOADS = ["COPY", "AXPY", "AXPBY", "AXPBYPCZ", "XMY", "DOT"]
    BLAS_SIZES = ["8K", "128K", "2M"]
    GEMV_SIZES = ["8K", "32K", "128K"]
    MAX_WORKERS = args.workers
    root_path = args.output

    GEN_EXP1_BASE_STANDALONE   = False
    GEN_EXP2_SCALING_DRAM      = False
    GEN_EXP3_SCALING_DIMM      = False
    GEN_SLS_BASELINE           = False
    GEN_SLS_DBX                = False
    GEN_IVF_SCAN               = True
    GEN_IVF_SCAN_FP16          = True

    print(f"  Workers: {MAX_WORKERS}")
    print(f"  Output:  {root_path}/")

    def setup_dir(path):
        p = Path(path)
        if p.exists() and p.is_dir():
            shutil.rmtree(path)
            print(f"  Removed existing: {path}")
        os.makedirs(path, exist_ok=True)

    def run_parallel(task_list, worker_fn, label):
        if not task_list:
            return
        t0 = time.time()
        print(f"  [{label}] Submitting {len(task_list)} tasks (workers={MAX_WORKERS})...")
        done_count = 0
        with ProcessPoolExecutor(max_workers=MAX_WORKERS) as executor:
            futures = {executor.submit(worker_fn, t): t for t in task_list}
            for f in as_completed(futures):
                try:
                    f.result()
                    done_count += 1
                except Exception as e:
                    print(f"  ERROR in task {futures[f]}: {e}")
                    raise
        elapsed = time.time() - t0
        print(f"  [{label}] {done_count}/{len(task_list)} tasks done in {elapsed:.1f}s")

    # Exp1
    if GEN_EXP1_BASE_STANDALONE:
        exp1_root = root_path + "/exp1_base_standalone"
        exp1_baseline     = exp1_root + "/baseline"
        exp1_pch_non_ndp  = exp1_root + "/pch_non_ndp"
        exp1_pch_ndp      = exp1_root + "/pch_ndp"
        exp1_asyncdimm    = exp1_root + "/asyncdimm_nma"
        setup_dir(exp1_root)
        for d in [exp1_baseline, exp1_pch_non_ndp, exp1_pch_ndp, exp1_asyncdimm]:
            os.makedirs(d, exist_ok=True)
        print("\n[Exp1] Base Standalone: 1 DIMM, x4")
        trace_tasks = []
        asyncdimm_tasks = []
        for bench in BLAS_WORKLOADS:
            for size in BLAS_SIZES:
                trace_tasks.append((bench, size, exp1_baseline, False, False, 1, 1))
                trace_tasks.append((bench, size, exp1_pch_non_ndp, True, False, 1, 1))
                trace_tasks.append((bench, size, exp1_pch_ndp, True, True, 1, 1))
                asyncdimm_tasks.append((bench, size, exp1_asyncdimm))
        for size in GEMV_SIZES:
            trace_tasks.append(("GEMV", size, exp1_baseline, False, False, 1, 1))
            trace_tasks.append(("GEMV", size, exp1_pch_non_ndp, True, False, 1, 1))
            trace_tasks.append(("GEMV", size, exp1_pch_ndp, True, True, 1, 1))
            asyncdimm_tasks.append(("GEMV", size, exp1_asyncdimm))
        run_parallel(trace_tasks, _worker_generate_trace, "Exp1-DBX")
        run_parallel(asyncdimm_tasks, _worker_asyncdimm_trace, "Exp1-AsyncDIMM")
        print("[Exp1] Done.")

    # SLS
    if GEN_SLS_BASELINE:
        sls_root = root_path + "/sls_baseline"
        setup_dir(sls_root)
        print("\n[SLS] Baseline")
        run_parallel([(cfg, sls_root) for cfg in sls_config_names], _worker_sls_trace, "SLS")
        print("[SLS] Done.")

    if GEN_SLS_DBX:
        sls_dbx_root = root_path + "/sls_dbx"
        setup_dir(sls_dbx_root)
        print("\n[SLS-DBX] DBX-DIMM NDP")
        run_parallel([(cfg, sls_dbx_root) for cfg in sls_config_names], _worker_sls_pch_trace, "SLS-DBX")
        print("[SLS-DBX] Done.")

    # Exp2
    if GEN_EXP2_SCALING_DRAM:
        exp2_root = root_path + "/exp2_scaling_dram"
        exp2_baseline    = exp2_root + "/baseline"
        exp2_pch_non_ndp = exp2_root + "/pch_non_ndp"
        exp2_pch_ndp     = exp2_root + "/pch_ndp"
        setup_dir(exp2_root)
        for d in [exp2_baseline, exp2_pch_non_ndp, exp2_pch_ndp]:
            os.makedirs(d, exist_ok=True)
        print("\n[Exp2] Scaling DRAM Device: 1 DIMM, x4/x8/x16")
        trace_tasks = []
        for bench in BLAS_WORKLOADS:
            for size in BLAS_SIZES:
                trace_tasks.append((bench, size, exp2_baseline, False, False, 1, 1))
                for scaling in [1, 2, 4]:
                    trace_tasks.append((bench, size, exp2_pch_non_ndp, True, False, scaling, 1))
                    trace_tasks.append((bench, size, exp2_pch_ndp, True, True, scaling, 1))
        for size in GEMV_SIZES:
            trace_tasks.append(("GEMV", size, exp2_baseline, False, False, 1, 1))
            for scaling in [1, 2, 4]:
                trace_tasks.append(("GEMV", size, exp2_pch_non_ndp, True, False, scaling, 1))
                trace_tasks.append(("GEMV", size, exp2_pch_ndp, True, True, scaling, 1))
        run_parallel(trace_tasks, _worker_generate_trace, "Exp2")
        print("[Exp2] Done.")

    # Exp3
    if GEN_EXP3_SCALING_DIMM:
        exp3_root      = root_path + "/exp3_scaling_dimm"
        exp3_pch_ndp   = exp3_root + "/pch_ndp"
        exp3_asyncdimm = exp3_root + "/asyncdimm_nma"
        setup_dir(exp3_root)
        for d in [exp3_pch_ndp, exp3_asyncdimm]:
            os.makedirs(d, exist_ok=True)
        print("\n[Exp3] Scaling DIMMs: x4, 1/2/4/8/16 DIMM")
        dimm_counts = [1, 2, 4, 8, 16]
        trace_tasks = []
        asyncdimm_tasks = []
        for bench in BLAS_WORKLOADS:
            for size in BLAS_SIZES:
                for nd in dimm_counts:
                    trace_tasks.append((bench, size, exp3_pch_ndp, True, True, 1, nd))
                    asyncdimm_tasks.append((bench, size, exp3_asyncdimm, nd))
        for size in GEMV_SIZES:
            for nd in dimm_counts:
                trace_tasks.append(("GEMV", size, exp3_pch_ndp, True, True, 1, nd))
                asyncdimm_tasks.append(("GEMV", size, exp3_asyncdimm, nd))
        run_parallel(trace_tasks, _worker_generate_trace, "Exp3-DBX")
        run_parallel(asyncdimm_tasks, _worker_asyncdimm_trace, "Exp3-AsyncDIMM")
        print("[Exp3] Done.")

    # IVF Scan
    if GEN_IVF_SCAN:
        ivf_root = root_path + "/ivf_scan"
        setup_dir(ivf_root)
        print("\n[IVF] IVF Scan: 1M/10M/100M/1B (DBX-DIMM, x4, 1 DIMM)")
        ivf_tasks = [(ds, ivf_root) for ds in ivf_dataset_list]
        run_parallel(ivf_tasks, _worker_ivf_trace, "IVF")
        print("[IVF] Done.")

    # IVF Scan (FP16 input + fused SUB_MUL_S_RED)
    if GEN_IVF_SCAN_FP16:
        ivf_fp16_root = root_path + "/ivf_scan_fp16"
        setup_dir(ivf_fp16_root)
        ivf_fp16_dimms = [1, 2, 4, 8, 16]
        print(f"\n[IVF-FP16] IVF Scan FP16 (SUB_MUL_S_RED): 1M/10M/100M/1B (DBX-DIMM, x4, DIMM={ivf_fp16_dimms})")
        ivf_fp16_tasks = [(ds, ivf_fp16_root, nd) for ds in ivf_dataset_list for nd in ivf_fp16_dimms]
        run_parallel(ivf_fp16_tasks, _worker_ivf_fp16_trace, "IVF-FP16")
        print("[IVF-FP16] Done.")

    print()
    print("=" * 72)
    print(" All trace generation complete.")
    print(f" Output root: {root_path}/")
    print("=" * 72)
