# SLS NDP Trace Design — DBX-DIMM & AsyncDIMM

---

## 1. SLS 워크로드 특성 vs 기존 NDP 워크로드

### 1.1 기존 워크로드 (COPY, AXPY, DOT 등)

| 특성 | 기존 BLAS | SLS |
|------|-----------|-----|
| 접근 패턴 | **순차** (row 순회) | **Random** (Zipf α=1.05) |
| 데이터 분포 | 단일 연속 영역 | **128개 독립 table**, 각각 다른 bank |
| Undirect mode | 매우 효과적 (stride=1) | **사용 불가** (random row offset) |
| LOOP 활용 | Row 반복 iteration | 제한적 (batch/lookup 반복만 가능) |
| Descriptor 수 | ~8개 (Undirect+LOOP) | **T×B×L개** (각 lookup이 고유 row) |
| DRAM Write | 결과 Write-back | **Read-only** (host가 결과 소비) |
| 연산 패턴 | element-wise (ADD/MUL) | **Gather + ADD** (fetch → accumulate) |

### 1.2 SLS의 핵심 도전

**Random address → 매 lookup마다 고유 descriptor 필요**

```
기존 COPY:  SET_BASE(row=5000) → RD(undirect, offset=0) → INC_BASE(+1) → LOOP
            → 8 descriptors로 수천 row 접근

SLS:        RD(row=39421) → RD(row=7103) → RD(row=882991) → ...
            → L개 lookup × T tables × B batches = 고유 descriptor 필요
```

---

## 2. 공통 파라미터

```
T = 128 tables           N = 1,000,000 entries/table
D = 128 (FP16)           Vector = 256B = 4 columns
Zipf α = 1.05            Seed = 42

SLS-S: B=1,  L=16   →   2,048 vectors read  ( 512 KB)
SLS-M: B=16, L=16   →  32,768 vectors read  (   8 MB)
SLS-L: B=64, L=64   → 524,288 vectors read  ( 128 MB)
```

**실행 모델**:
- **Baseline**: CPU가 DRAM에서 vector를 fetch하여 cache에서 reduction 수행. 결과는 host에서 소비 → **DRAM write 없음**.
- **DBX-DIMM**: NDP Unit이 LOAD + ADD로 NDP Data Memory에 reduction 누적. Host가 **MMIO LD**로 NDP Data Memory에서 결과 직접 read → **WBD 불필요**.
- **AsyncDIMM**: NMA MC가 LOAD + ADD로 내부 Data Buffer에 reduction 누적. Host가 **MMIO LD**로 결과 직접 read → **WBD 불필요**.
- NDP의 핵심 이점: DRAM **read** traffic이 L배 감소 (on-DIMM reduction). Host Result Read는 NDP Data Memory에서 직접 반환 (`ndp-db-read`)되므로 DRAM read가 아님.

**Vector → DRAM 매핑**:
- 1 vector = 256B = 4 columns × 64B
- x4 기준: `opsize = 3` (4 column accesses, 0-indexed)
- Row 내 32 vectors (8KB row / 256B)
- entry_idx → row = idx // 32, col_start = (idx % 32) × 4

### 2.1 Baseline Trace 생성 (구현 완료)

Baseline (conventional DDR5)에서는 CPU가 DRAM에서 embedding vector를 직접 fetch.
NDP 없이 host MC를 통한 일반 DRAM read만 발생.

**Table 배치**: CH→RK→BG→BK 순으로 128 tables를 256 banks 중 128 banks에 1:1 배치.
Baseline DDR5에는 PCH 없음 (2 CH × 4 RK × 8 BG × 4 BK = 256 banks).

```python
def sls_table_to_bank(table_id):
    ch = table_id % 2           # CH 먼저 순환 → 연속 table이 다른 channel
    rk = (table_id // 2) % 4    # 다음 RK 순환 → 같은 channel 내 rank 분산
    bg = (table_id // 8) % 8    # 다음 BG 순환 → tCCDS(8) 활용
    bk = (table_id // 64) % 4   # 마지막 BK → 128 tables는 BK=0,1만 사용
    return ch, rk, bg, bk
```

**물리 배치 예시**:
```
Table  0 → (CH=0, RK=0, BG=0, BK=0)   Table  1 → (CH=1, RK=0, BG=0, BK=0)
Table  2 → (CH=0, RK=1, BG=0, BK=0)   Table  3 → (CH=1, RK=1, BG=0, BK=0)
...
Table  8 → (CH=0, RK=0, BG=1, BK=0)   Table  9 → (CH=1, RK=0, BG=1, BK=0)  ← BG 순환
...
Table 64 → (CH=0, RK=0, BG=0, BK=1)   ← BK=1 시작
...
Table 127→ (CH=1, RK=3, BG=7, BK=1)

각 table 내부: 1M entries → row 0~31,249 (32 vectors/row, 4 cols/vector)
  entry 0~31    → row 0, col 0~124
  entry 32~63   → row 1, col 0~124
  ...
  entry 999,968~999,999 → row 31,249
```

**배치 순서의 의미 (CH→RK→BG→BK)**:
- CH를 가장 빠르게 순환 → 연속 table 접근 시 **channel-level parallelism** 최대
- RK 다음 → 같은 channel 내 **rank pipelining** 활용
- BG 다음 → 같은 rank 내 다른 BG → **tCCDS** (짧은 CCD) 적용
- BK 마지막 → 같은 BG 내 다른 bank → bank-level parallelism

**Trace 생성 루프** (read-only, `sls_normal()`):

```python
indices = sls_generate_zipf_indices(B, L, T, N, alpha=1.05, seed=42)
# indices[t][b][l] → entry_idx (0 ~ 999,999)

# Access order: for b → for l → for t (BLP 최대화)
for b in range(B):              # batch queries
    for l in range(L):          # lookups per query
        for t in range(T):      # 128 tables
            entry_idx = indices[t][b][l]
            row, col_start = sls_entry_to_row_col(entry_idx)
            ch, rk, bg, bk = sls_table_to_bank(t)
            for c in range(SLS_COLS_PER_VECTOR):    # 4 cols per vector (256B)
                addr = encode_sls_address(ch, rk, bg, bk, row, col_start + c)
                write_normal_trace(f, 'LD', addr)
# No write phase — CPU accumulates in cache, result consumed in-place
```

**접근 순서 `for b → for l → for t`의 의미**:
- 내부 루프가 `t` (table) → 연속 LD가 서로 다른 bank 접근 (table별 다른 CH/RK/BG/BK)
- **BLP 극대화**: 연속 128 LD가 128개 서로 다른 bank에 분산

**Trace format**:
```
LD 0x<addr>    # 일반 DRAM read, 매 line = 64B cache line access
LD 0x<addr>
...
```

**Trace 크기**:

| Config | B | L | Total LD lines | 파일 크기 |
|--------|---|---|---------------|----------|
| SLS-S | 1 | 16 | 8,192 | ~260 KB |
| SLS-M | 16 | 16 | 131,072 | ~4 MB |
| SLS-L | 64 | 64 | 2,097,152 | ~65 MB |

**구현 파일**: `ndp_workload_trace_generator.py` — `sls_normal()`, `generate_sls_trace()`

### 2.2 Baseline vs DBX-DIMM Table 배치 비교

| 항목 | Baseline DDR5 | DBX-DIMM (DDR5-pCH) |
|------|-------------|---------------------|
| Pseudo-channel | 없음 | 4 PCH/CH (8 PCH/DIMM) |
| 접근 단위 | 전체 system (2CH × 4RK) | per-PCH (NDP Unit이 PCH에 고정) |
| Banks 총수 | 256 | 256 (동일) |
| Banks/NDP Unit | 256 (MC가 전부 접근) | **32** (해당 PCH 내만) |
| Tables/unit | 128 / system | **16 / PCH** |

**Baseline 장점**:
- **BLP = 128**: 한 lookup round에 128 banks 접근 (system-wide)
- **Dual-channel + Rank pipelining**: CH/RK 교차 배치로 bus 대역폭 100% 활용
- **제약 없음**: desc_store 한도, tiling, Inst_Slot 제한 모두 해당 없음

**Baseline 단점**:
- **모든 data가 channel bus 경유**: L×T vectors 전부 DRAM→MC→CPU (BW bottleneck)
- **MC contention**: 128 tables read가 MC read buffer 공유 → 대기열 경합

**DBX-DIMM 장점**:
- **On-DIMM reduction**: channel bus traffic **L배 감소** (LOAD+ADD on-die)
- **8 PCH 병렬**: 각 PCH가 독립 16 tables 처리 → system-level parallelism 유지
- **MC 부하 감소**: NDP 실행 중 host MC 미사용

**DBX-DIMM 단점**:
- **Per-PCH BLP ≤ 8**: NDP Unit은 자기 PCH 32 banks 중 8 BG만 활용
- **Instruction overhead**: AccInst + Inst_Slot 프로그래밍 + desc_store 1024 한도
- **Cross-PCH 불가**: 한 NDP Unit이 다른 PCH bank 접근 불가

**핵심 트레이드오프**:
```
SLS-M (B=16, L=16, D=128):
  Baseline:  8 MB 전부 channel bus 통과 → bus BW bottleneck
  DBX-DIMM:  8 MB on-die read + 512 KB result read → bus traffic 16× 감소
             (대신 per-PCH BLP=8로 on-die read 속도는 BLP=128 대비 낮음)
```

---

## 3. DBX-DIMM SLS Trace 설계

### 3.1 Table 분배: PCH 단위

DBX-DIMM은 **pseudo-channel(PCH) 단위** NDP 실행.
8 PCH (2 CH × 4 PCH/CH), T=128 tables → **16 tables/PCH**.

```
PCH_idx = ch * NUM_PSEUDOCHANNEL + pch    (0~7)

Table 분배:
  PCH 0: tables 0, 1, 2, ..., 15
  PCH 1: tables 16, 17, ..., 31
  ...
  PCH 7: tables 112, 113, ..., 127

table_id → PCH_idx = table_id // 16
```

각 PCH 내에서 16 tables는 서로 다른 BG/BK에 분산:
- BG = (table_id // 8) % 8
- BK = (table_id // 64) % 4 → 0 또는 1

**기존 BLAS 워크로드와의 차이**: BLAS(COPY, AXPY 등)는 `NDP_TARGET_BK=3`(고정 bank)을
사용하여 host access와 NDP access를 분리한다. 그러나 SLS는 embedding table이
이미 **table placement 전략에 따라 특정 (BG, BK)에 배치**되어 있으므로,
고정 BK를 사용하지 않고 **table이 실제 위치한 bank에 직접 접근**해야 한다.

### 3.2 DIMM-side 명령어 (Inst_Slot) 설계

SLS 연산은 **LOAD + ADD**: Data Memory[id]에 누적 (`Z = X + Y`, Y=DM, X=DRAM).
NDP가 LOAD + ADD로 NDP Data Memory에 reduction 누적.
결과는 NDP Data Memory에 저장되어 있으므로, host가 해당 주소로 MMIO LD를 발행하면
NDP 내부에서 직접 반환 (`ndp-db-read`). **WBD 불필요**.

각 PCH의 DIMM-side NDP Unit이 수행할 명령어:

```
Per (batch_query, table):
    1. LOAD    X[0]     — Data Memory[id=0] = X[0] (첫 vector를 Data Memory에 저장)
    2. ADD     X[1]     — Data Memory[id=0] = Data Memory[id=0] + X[1] (DRAM read + 누적)
    3. ADD     X[2]     — Data Memory[id=0] = Data Memory[id=0] + X[2]
       ...
   L. ADD     X[L-1]   — Data Memory[id=0] = Data Memory[id=0] + X[L-1]
  L+1. BARRIER          — drain all outstanding
       (결과는 Data Memory[id=0]에 유지, host가 MMIO LD로 직접 read)
```

**ADD 연산**: `Z = X + Y` (X from DRAM, Y from Data Memory[id])
동일 Data Memory slot을 read(Y) → DRAM data(X)와 합산 → 동일 slot에 write(Z).
이것이 SLS element-wise sum reduction의 정확한 구현.

**접근 순서: Lookup-interleaved (BLP 최대화)**

Table-first 순서(한 table L lookups 완료 후 다음 table)는 동일 bank에 L회 연속 접근하여
**BLP = 1**. 대신, 매 lookup round에서 모든 table을 순회하면 서로 다른 bank에 접근하여 BLP 극대화.

```
Table-first (나쁜 BLP):                    Lookup-interleaved (좋은 BLP):
  LOAD(bg=0) ADD(bg=0) ... ×L → BAR          LOAD(bg=0) LOAD(bg=1) ... LOAD(bg=7) → BAR
  LOAD(bg=1) ADD(bg=1) ... ×L → BAR          ADD(bg=0)  ADD(bg=1)  ... ADD(bg=7)  → BAR
  ...                                         ADD(bg=0)  ADD(bg=1)  ... ADD(bg=7)  → BAR
  BLP=1 (same bank 직렬)                      ...×L rounds
                                              BLP=8 (8 banks 병렬 ACT pipelining)
```

**제약**: `id` 필드 3-bit (0~7) → 최대 8개 Data Memory slot 동시 사용.
16 tables/PCH → **2 pass** 필요: tables 0~7 (BK=0), tables 8~15 (BK=1).

**Inst_Slot 시퀀스 (Lookup-interleaved, 1 PCH)**:

```python
# Pass 1: Tables 0~7 (BG=0~7, BK=0) — 8 tables, id=0~7
# Lookup 0: 첫 vector를 각 table의 Data Memory에 저장
for t in range(8):  # 8 tables across 8 BGs
    inst(LOAD, opsize=7, id=t, bg=t, bk=0, 0, 0, 0)   # DM[t] = X[0]
inst(BARRIER, ...)

# Lookup 1~(L-1): 다음 vectors를 각 table의 Data Memory에 누적
for l in range(1, L):
    for t in range(8):
        inst(ADD, opsize=7, id=t, bg=t, bk=0, 0, 0, 0) # DM[t] += X[l]
    inst(BARRIER, ...)

# Pass 2: Tables 8~15 (BG=0~7, BK=1) — 동일 구조, id=0~7 재사용
for t in range(8):
    inst(LOAD, opsize=7, id=t, bg=t, bk=1, 0, 0, 0)
inst(BARRIER, ...)
for l in range(1, L):
    for t in range(8):
        inst(ADD, opsize=7, id=t, bg=t, bk=1, 0, 0, 0)
    inst(BARRIER, ...)

# LOOP for multiple batches
if B > 1:
    inst(LOOP, 0, 0, 0, 0, B-1, jump_pc, 0)
inst(EXIT, ...)
```

**Inst_Slot 수** (Lookup-interleaved):
```
Per pass (8 tables):
  Lookup 0: 8 LOAD + 1 BAR = 9
  Lookup 1~(L-1): (L-1) × (8 ADD + 1 BAR) = 9(L-1)
  Total per pass = 9 + 9(L-1) = 9L

Per batch: 2 passes = 18L
+ LOOP + EXIT = 18L + 2

SLS-S/M (L=16): 18×16 + 2 = 290 instructions  ✅
SLS-L (L=64):   18×64 + 2 = 1154 instructions → 1024 초과!
```

- LOOP으로 B iterations 반복 → Inst_Slot 수는 B에 독립 ✓
- **SLS-L**: 1024 초과 → table tiling 또는 lookup tiling 필요

### 3.3 Host-side 명령어 (AccInst_Slot) 설계

**핵심 문제: Random address → Direct mode 필수**

각 lookup의 row address가 Zipf random이므로 Undirect mode(base+offset) 불가.
**모든 RD descriptor에 절대 row address를 인코딩**해야 함.

```python
# AccInst: Inst_Slot과 동일 순서 (Lookup-interleaved)
# Pass 1: tables 0~7 (BK=0)
for l in range(L):
    for t in range(8):
        bg, bk = t, 0
        row, col = sls_entry_to_row_col(indices[table_global(t)][b][l])
        acc_inst(RD, opsize=7, ch, pch, bg, bk, row, col, id=t, etc=0, mode=0)
    acc_inst(BAR, ...)

# Pass 2: tables 8~15 (BK=1)
for l in range(L):
    for t in range(8):
        bg, bk = t, 1
        row, col = sls_entry_to_row_col(indices[table_global(t+8)][b][l])
        acc_inst(RD, opsize=7, ch, pch, bg, bk, row, col, id=t, etc=0, mode=0)
    acc_inst(BAR, ...)
```

AccInst의 순서는 Inst_Slot과 **정확히 동기화**되어야 한다:
Inst_Slot이 `LOAD(bg=0,id=0)` 실행 시 AccInst의 `RD(bg=0)` 데이터가 도착해야 함.

**BK 선택 근거**: 기존 BLAS는 `NDP_TARGET_BK=3` 고정으로 host/NDP 접근을 분리하지만,
SLS는 table 데이터가 이미 특정 (BG, BK)에 배치되어 있으므로 해당 bank에 직접 접근한다.

**WBD 불필요**: ADD 결과는 NDP Data Memory (BG=0~3, BK=3)에 직접 저장되어 있다.
Host가 이 주소로 LD 발행 시, NDP controller가 `ndp-db-read`로 NDP 내부 버퍼에서 직접 반환한다.

### 3.4 Batch 증가 시 Inst_Slot vs AccInst 동작

**Inst_Slot** (DIMM-side): "무엇을 계산할지" 기술 → 데이터 주소를 모름.
LOOP으로 같은 연산을 B회 반복. **B에 독립** (LOOP count만 변경).

**AccInst** (Host-side): "어디서 읽을지" 기술 → 매 batch마다 다른 Zipf random 주소.
LOOP/INC_BASE 사용 불가 (random 패턴). **B에 비례하여 증가**.

```
예시: 2 tables/PCH, L=2, B=2

Inst_Slot:                         AccInst (PC 순차 증가):
─────────────────────              ────────────────────────────
                                   ┌─ Batch 0 ────────────────┐
  Lookup 0 (모든 table):           │
LOAD(bg=0,id=0) ←── data ──────── RD row=39421 (t0, b0, l0)
LOAD(bg=1,id=1) ←── data ──────── RD row=7103  (t1, b0, l0)
BAR                                BAR
  Lookup 1 (모든 table):           │
ADD(bg=0,id=0) ←─── data ──────── RD row=882   (t0, b0, l1)
ADD(bg=1,id=1) ←─── data ──────── RD row=55201 (t1, b0, l1)
BAR                                BAR
                                   └──────────────────────────┘
LOOP → PC 0                       ┌─ Batch 1 (다른 Zipf) ────┐
LOAD(bg=0,id=0) ←── data ──────── RD row=12345 (t0, b1, l0)
LOAD(bg=1,id=1) ←── data ──────── RD row=99    (t1, b1, l0)
BAR                                BAR
ADD(bg=0,id=0) ←─── data ──────── RD row=3     (t0, b1, l1)
ADD(bg=1,id=1) ←─── data ──────── RD row=500   (t1, b1, l1)
BAR                                BAR
                                   └──────────────────────────┘
EXIT                               DONE

Inst_Slot: 8개 (B=1과 동일 + LOOP 1개, lookup-interleaved)
AccInst:   13개 (B=1의 7개 → B=2의 13개, ~2배)
BLP: 매 lookup round에서 bg=0, bg=1 동시 접근 → BLP=2
```

**기존 BLAS와의 차이**: BLAS는 AccInst도 LOOP 사용 가능 (순차 접근, INC_BASE+1).
SLS는 random 주소 → AccInst에 모든 주소를 개별 나열해야 함 → **descriptor 폭발의 근본 원인**.

### 3.5 Descriptor 수 분석 (Critical)

**Per PCH descriptor count** (Lookup-interleaved, 2-pass, RD only):

```
tables_per_pass = 8  (id=0~7 제약)
passes = 2           (16 tables / 8)

Per pass per batch:
  L lookups × (8 RD + 1 BAR) = 9L

Per batch: 2 passes × 9L = 18L
Total per PCH = B × 18L
```

| Config | B | L | Descriptors/PCH | desc_store 1024 | 필요 조치 |
|--------|---|---|-----------------|-----------------|-----------|
| **SLS-S** | 1 | 16 | **288** | ✅ 수용 | 단일 launch |
| **SLS-M** | 16 | 16 | **4,608** | ❌ 초과 (4.5×) | **Tiling 필요** |
| **SLS-L** | 64 | 64 | **73,728** | ❌ 초과 (72×) | **Tiling 필요** |

### 3.6 Batch Tiling 전략

desc_store = 1024 한도 내에서 batch를 분할:

```
descs_per_batch = 18L   (2 passes × L lookups × (8 RD + 1 BAR))

tile_size = floor(1024 / descs_per_batch)

SLS-S (L=16): descs_per_batch = 288 → tile=3, 1 launch (B=1)
SLS-M (L=16): descs_per_batch = 288 → tile=3, ceil(16/3) = 6 launches
SLS-L (L=64): descs_per_batch = 1152 → tile=0! (단일 batch도 1024 초과)
```

**SLS-L 문제**: 1 batch query × 18 × 64 = 1,152 > 1024.
→ **Table tiling도 필요**: table을 분할하여 부분 processing 후 다음 group.

```
SLS-L refined:
  descs_per_table_per_batch = L × 1 + (L-1) = L (RD만) + BAR overhead
  실제: L lookups, 매 lookup마다 table별 1 RD + 1 BAR = (tables + 1) per lookup
  tables_per_tile: 17 × L × tables_per_tile ≤ 1024
                   tables_per_tile ≤ 1024 / (17 × 64) ≈ 0.94 → 불가

  Alternative: lookup tiling (L을 분할)
  lookups_per_tile = floor(1024 / (16 + 1)) = 60  (17 descs per lookup)
  lookup_tiles = ceil(64 / 60) = 2
  Total launches = B × lookup_tiles = 64 × 2 = 128 launches
```

| Config | Batch tile | Lookup tile | NDP Launches | Descriptors/launch |
|--------|-----------|-------------|-------------|-------------------|
| **SLS-S** | 1 | 1 | 1 | 272 |
| **SLS-M** | 3 | 1 | 6 | ~816 |
| **SLS-L** | 1 | 2 | 128 | ~1,020 / ~68 |

**각 launch는 독립적인 NDP lifecycle**:
```
Host: write AccInst → write NDP Start → wait NDP Done → (next tile)
```

### 3.7 NDP Launch Sequence (Per Tile)

```
=== Phase 1: DIMM-side Inst_Slot (1회만, 모든 tile 공유 가능) ===
Host ST → (ch, pch=0, bg=NDP_INS_MEM_BG=4, bk=3, row=NDP_ROW, col=0~)
  Inst_Slot[0..N-1]: LOAD, ADD×(L-1), BARRIER, LOOP, EXIT

=== Phase 2: Per-tile AccInst Write (tile마다 반복) ===
For each tile_batch in range(num_tiles):
    Host ST → (ch, pch, bg=HSNU_CTR_BUF_BG=6, bk=3, row=65535, col=0~)
      AccInst per PCH: RD(random row/col) × L × num_bg × tile_size + BAR + WR + ...

    === Phase 3: NDP Start ===
    Host ST → (ch, pch=0, bg=HSNU_CTR_REG_BG=7, bk=3, row=65535, col=0)
      Payload: start_flag | desc_count per PCH

    === Phase 4: NDP Execution (시뮬레이터 내부) ===
    HSNC: PC-based fetch → decode → addr_gen_slot → MC
    NDP Unit: LOAD → ADD × (L-1) → BARRIER → LOOP → EXIT

    === Phase 5: NDP Done → Host Mode 복귀 ===
```

### 3.8 Descriptor Cache 영향

SLS-S (153 descriptors/PCH):
- 153 / 8 = 20 columns → 20 entry groups 필요
- On-chip buffer = 8 groups → 초기 8 hit, 나머지 12 miss
- LOOP 사용 안 함 (single pass) → no reuse
- **Miss rate ~60%** (하지만 program 짧아서 절대적 miss 수 적음)

SLS-M tile (918 descriptors/launch):
- 918 / 8 = 115 columns → 115 groups 필요
- **Miss rate ~93%** (8/115 hit)
- 매 miss마다 DRAM RD 64B → 107 DRAM reads overhead per tile

SLS-L tile (585 descriptors/launch):
- 585 / 8 = 74 columns → **Miss rate ~89%**

→ **SLS는 descriptor cache hit rate가 매우 낮음** (random access의 본질적 한계)

### 3.9 BLP 분석: Config별 Bank-Level Parallelism

**Lookup-interleaved 순서의 BLP**:

| 구간 | 접근 패턴 | BLP |
|------|----------|-----|
| Pass 1 lookup round | 8 RD to BG=0~7 (BK=0) | **8** (서로 다른 BG → tCCDS 적용) |
| Pass 2 lookup round | 8 RD to BG=0~7 (BK=1) | **8** (서로 다른 BG) |
| Pass 1→2 전환 | 같은 BG, 다른 BK | 2 (같은 BG 내 bank parallelism) |

**Config별 성능 특성**:

```
SLS-S (B=1, L=16):
  2 passes × 16 lookup rounds × 8 banks = 256 bank-access rounds
  BLP=8로 매 round에서 8 banks 병렬 ACT → ~32 DRAM round-trips

SLS-M (B=16, L=16):
  동일 패턴 × 16 batches (LOOP), tile당 3 batches
  Per tile: 2 × 16 × 8 × 3 = 768 bank-access rounds → ~96 DRAM round-trips

SLS-L (B=64, L=64):
  Lookup tiling 필요 (단일 batch > 1024 desc)
  Per tile: lookup 분할로 round 수 감소, BLP=8 유지
```

**Table-first 대비 개선**:
- Table-first: L 회 연속 same-bank → BLP=1 → PRE+ACT 매번 직렬
- Lookup-interleaved: 8 banks 병렬 ACT → **~8× BLP 개선**
- Zipf random → 거의 매번 row miss. BLP가 핵심 성능 결정 요인.

### 3.10 DIMM Scaling 분석 (1~16 DIMMs)

T=128 tables를 DIMM 수로 균등 분할. 각 DIMM에 8 PCH (2 CH × 4 PCH).

#### Table 분배

| DIMMs | Total PCHs | Tables/PCH | Passes (id=0~7) | BLP/PCH |
|-------|-----------|------------|-----------------|---------|
| 1 | 8 | 16 | 2 (8+8) | 8 |
| 2 | 16 | 8 | 1 | 8 |
| 4 | 32 | 4 | 1 | 4 |
| 8 | 64 | 2 | 1 | 2 |
| 16 | 128 | 1 | 1 | **1** |

**BLP 감소**: DIMM이 증가하면 PCH당 table 수가 줄어 per-lookup-round에서 접근하는
BG 수가 감소. 16 DIMMs에서는 PCH당 1 table → **BLP=1** (단일 bank 직렬 접근).

#### Inst_Slot 수 (per PCH)

```
tables_per_pass = min(tables_per_pch, 8)
passes = ceil(tables_per_pch / 8)
inst_per_batch = passes × L × (tables_per_pass + 1)   # +1 for BAR
total = inst_per_batch + 2 (LOOP + EXIT)
```

| DIMMs | Tables/PCH | Passes | SLS-S (L=16) | SLS-M (L=16) | SLS-L (L=64) |
|-------|-----------|--------|-------------|-------------|-------------|
| 1 | 16 | 2 | 290 | 290 | **1,154 ❌** |
| 2 | 8 | 1 | 146 | 146 | 578 |
| 4 | 4 | 1 | 82 | 82 | 322 |
| 8 | 2 | 1 | 50 | 50 | 194 |
| 16 | 1 | 1 | **34** | **34** | 130 |

- Inst_Slot은 B에 독립 (LOOP으로 반복)
- DIMM 증가 → Inst_Slot 급감: 16 DIMMs에서 **290 → 34** (8.5×)
- SLS-L의 1024 초과 문제: **2 DIMMs부터 해소**

#### AccInst 수 (per PCH, per batch)

```
descs_per_batch = passes × L × (tables_per_pass + 1)  # same formula as Inst
total_descs = B × descs_per_batch
```

| DIMMs | Tables/PCH | SLS-S descs | SLS-M descs | SLS-L descs | SLS-M tiles | SLS-L tiles |
|-------|-----------|------------|------------|------------|------------|------------|
| 1 | 16 | 288 ✅ | 4,608 ❌ | 73,728 ❌ | 6 | 128 |
| 2 | 8 | 144 ✅ | 2,304 ❌ | 36,864 ❌ | 3 | 64 |
| 4 | 4 | 80 ✅ | 1,280 ❌ | 20,480 ❌ | 2 | 32 |
| 8 | 2 | 48 ✅ | 768 ✅ | 12,288 ❌ | **1** | 16 |
| 16 | 1 | 32 ✅ | 512 ✅ | 8,192 ❌ | **1** | 8 |

- DIMM 증가 → AccInst 급감: 동일 B×L이지만 tables/PCH 감소
- **SLS-M**: 8 DIMMs에서 단일 launch로 수용 (768 < 1024)
- **SLS-L**: 16 DIMMs에서도 tiling 필요 (8,192 >> 1024), but tile 수 128 → 8으로 감소

#### NDP Launch 수 (tiling)

```
tile_size = floor(1024 / descs_per_batch)
num_launches = ceil(B / tile_size)
```

| DIMMs | SLS-S launches | SLS-M launches | SLS-L launches |
|-------|---------------|---------------|---------------|
| 1 | 1 | 6 | 128 |
| 2 | 1 | 3 | 64 |
| 4 | 1 | 2 | 32 |
| 8 | 1 | **1** | 16 |
| 16 | 1 | **1** | **8** |

- DIMM 증가 → launch 수 감소 (tables/PCH 감소 → batch tile 증가)
- SLS-L 16 DIMMs: 128 → 8 launches (**16× 감소**)

#### System-Level Parallelism 분석

PCH당 BLP는 감소하지만, 동시에 실행되는 PCH 수가 증가:

```
System BLP = Total PCHs × BLP per PCH

| DIMMs | PCHs | BLP/PCH | System BLP | 비고 |
|-------|------|---------|------------|------|
| 1     | 8    | 8       | 64         |      |
| 2     | 16   | 8       | 128        | 최대 BLP |
| 4     | 32   | 4       | 128        | 동일 |
| 8     | 64   | 2       | 128        | 동일 |
| 16    | 128  | 1       | 128        | PCH당 BLP=1이지만 128 PCH 병렬 |
```

- 2 DIMMs 이후 System BLP = 128로 수렴 (128 tables = 128 banks)
- **DIMM scaling의 핵심 이점**: launch 수 감소 (launch overhead 제거) + system BLP 유지
- **DIMM scaling의 한계**: per-PCH BLP 감소 → 단일 PCH의 DRAM 활용률 저하

#### 3.10.1 B, L, DIMMs의 독립적 영향

각 파라미터가 어떤 지표에 영향을 미치는지:

```
┌────────────┬──────────────────────────────────────────────────────┐
│ 파라미터    │ 영향받는 지표                                        │
├────────────┼──────────────────────────────────────────────────────┤
│ DIMMs      │ tables/PCH, passes, BLP/PCH → Inst_Slot, tile_size  │
│ L (pooling)│ Inst_Slot, descs_per_batch, tile_size               │
│ B (batch)  │ total AccInst, num_launches                         │
├────────────┼──────────────────────────────────────────────────────┤
│ DIMMs × L  │ Inst_Slot 1024 초과 여부 결정                       │
│ B × L      │ total AccInst (= B × descs_per_batch)              │
│ B ÷ tile   │ NDP launch 수 (tile_size = f(L, DIMMs))           │
└────────────┴──────────────────────────────────────────────────────┘

BLP/PCH: DIMMs만으로 결정 (B, L 무관)
Inst_Slot: L과 DIMMs만으로 결정 (B 무관, LOOP으로 반복)
Launches: B와 tile_size로 결정 (tile_size는 L과 DIMMs의 함수)
```

#### 3.10.2 Inst_Slot: L × DIMMs 매트릭스

Inst_Slot은 B에 독립 (LOOP으로 반복). L과 tables/PCH만으로 결정.

```
공식: passes × L × (tables_per_pass + 1) + 2
```

| DIMMs | Tables/PCH | Passes | L=16 | L=32 | L=64 | 1024 limit |
|-------|-----------|--------|------|------|------|------------|
| 1 | 16 | 2 | 290 | 578 | **1,154** ❌ | L≤56 |
| 2 | 8 | 1 | 146 | 290 | 578 | L≤113 |
| 4 | 4 | 1 | 82 | 162 | 322 | L≤204 |
| 8 | 2 | 1 | 50 | 98 | 194 | L≤340 |
| 16 | 1 | 1 | 34 | 66 | 130 | L≤511 |

**L이 커질수록 Inst_Slot 선형 증가**. 1 DIMM에서 L=64는 1024 초과.
DIMM 증가 시 기울기 감소: 1 DIMM은 18L, 16 DIMMs는 2L.

#### 3.10.3 AccInst per batch: L × DIMMs 매트릭스

단일 batch의 descriptor 수. B를 곱하면 총 AccInst.

```
공식: descs_per_batch = passes × L × (tables_per_pass + 1)
```

| DIMMs | Tables/PCH | L=16 | L=32 | L=64 |
|-------|-----------|------|------|------|
| 1 | 16 | 288 | 576 | 1,152 |
| 2 | 8 | 144 | 288 | 576 |
| 4 | 4 | 80 | 160 | 320 |
| 8 | 2 | 48 | 96 | 192 |
| 16 | 1 | 32 | 64 | 128 |

#### 3.10.4 Tile size (batches per launch): L × DIMMs 매트릭스

```
공식: tile_size = floor(1024 / descs_per_batch)
```

| DIMMs | L=16 | L=32 | L=64 |
|-------|------|------|------|
| 1 | 3 | 1 | 0 ❌ |
| 2 | 7 | 3 | 1 |
| 4 | 12 | 6 | 3 |
| 8 | 21 | 10 | 5 |
| 16 | 32 | 16 | 8 |

- **L=64, 1 DIMM**: tile=0 → 단일 batch도 초과 → lookup tiling 필요
- **L=16, 16 DIMMs**: tile=32 → B=16 (SLS-M)이 단일 launch에 수용

#### 3.10.5 NDP Launch 수: 전체 (DIMMs × B × L) 매트릭스

```
공식: ceil(B / tile_size)  (tile_size > 0일 때)
      B × ceil(L / lookups_per_tile)  (tile_size == 0, lookup tiling)
```

**SLS-S (B=1, L=16)**:

| DIMMs | tile_size | Launches | 비고 |
|-------|----------|----------|------|
| 1 | 3 | 1 | |
| 2~16 | 7~32 | 1 | 항상 단일 launch |

**SLS-M (B=16, L=16)**:

| DIMMs | tile_size | Launches | 비고 |
|-------|----------|----------|------|
| 1 | 3 | 6 | |
| 2 | 7 | 3 | |
| 4 | 12 | 2 | |
| 8 | 21 | **1** | 단일 launch |
| 16 | 32 | **1** | |

**SLS-L (B=64, L=64)**:

| DIMMs | tile_size | Launches | 비고 |
|-------|----------|----------|------|
| 1 | 0 ❌ | 128 | lookup tiling (56+8 per batch) |
| 2 | 1 | 64 | |
| 4 | 3 | 22 | |
| 8 | 5 | 13 | |
| 16 | 8 | **8** | |

#### 3.10.6 종합 요약

| 지표 | 1 DIMM | 2 DIMMs | 4 DIMMs | 8 DIMMs | 16 DIMMs |
|------|--------|---------|---------|---------|----------|
| **Tables/PCH** | 16 | 8 | 4 | 2 | 1 |
| **BLP/PCH** | 8 | 8 | 4 | 2 | 1 |
| **System BLP** | 64 | 128 | 128 | 128 | 128 |
| **Inst (L=16)** | 290 | 146 | 82 | 50 | 34 |
| **Inst (L=64)** | 1,154 ❌ | 578 | 322 | 194 | 130 |
| **SLS-S launches** | 1 | 1 | 1 | 1 | 1 |
| **SLS-M launches** | 6 | 3 | 2 | 1 | 1 |
| **SLS-L launches** | 128 | 64 | 22 | 13 | 8 |

**핵심 트레이드오프**:
- **DIMM↑**: per-PCH BLP↓, launches↓, Inst_Slot↓. System BLP 유지.
- **L↑**: Inst_Slot↑ (선형), tile_size↓ → launches↑. BLP 불변.
- **B↑**: total AccInst↑ (선형), launches↑. Inst_Slot/BLP 불변.
- **최적 지점**: SLS-M은 8+ DIMMs에서 단일 launch. SLS-L은 16 DIMMs에서도 8 launches 필요.

#### 3.10.7 BLP 감소 문제와 Intra-Table Bank Interleaving

**문제**: DIMM 증가 시 per-PCH BLP 저하 → DIMM 내 대부분의 bank 유휴.

```
16 DIMMs, 1 table/PCH:
  32 banks (8 BG × 4 BK) per PCH
  1 table → 1 bank만 사용 → 활용률 3.1% (1/32)
  BLP=1: PRE+ACT+RD 매번 직렬, DRAM bandwidth 극히 일부만 사용
```

**해결: Intra-Table Bank Interleaving**

1 table의 1M entries를 PCH 내 여러 BG에 분산 배치:

```
기존 (table-per-bank):
  Table 0의 모든 entries → BG=0, BK=0 단일 bank
  Lookup: 모든 접근이 같은 bank → BLP=1

Intra-table interleaving (entry-level BG 분산):
  entry_idx → BG = entry_idx % 8
  즉, entry 단위로 BG를 round-robin 배치

  Entry 0 → BG=0   Entry 1 → BG=1   ... Entry 7 → BG=7
  Entry 8 → BG=0   Entry 9 → BG=1   ... Entry 15 → BG=7
  ...

  Lookup: Zipf random entry → entry % 8 → BG 분산 → BLP 복원!
  (Row-level은 Zipf hot entries가 BG 0에 집중 → BLP ≈ 3.4)
```

**BLP 효과 (Zipf random + row-interleaved)**:

| DIMMs | Tables/PCH | 기존 BLP | Interleaved BLP | 비고 |
|-------|-----------|---------|-----------------|------|
| 1 | 16 | 8 | 8 | 이미 최대 (8 tables × 8 BGs) |
| 2 | 8 | 8 | 8 | 동일 |
| 4 | 4 | 4 | **8** | 4→8 (1 table이 8 BG 사용) |
| 8 | 2 | 2 | **8** | 2→8 |
| 16 | 1 | 1 | **8** | 1→8 (가장 큰 개선) |

**Inst_Slot 영향**:

Intra-table interleaving 시, 각 lookup의 target BG가 entry-dependent (random):

```
기존 (table-per-bank):
  LOAD(bg=0, id=0)  ← bg 고정, LOOP으로 batch 반복 가능
  ADD(bg=0, id=0)   ← bg 고정

Interleaved:
  LOAD(bg=3, id=0)  ← entry에 따라 bg 결정 (random)
  ADD(bg=5, id=0)   ← 다음 entry의 bg (random)
  ADD(bg=1, id=0)   ← 또 다른 bg

  → bg가 batch마다 다름 → Inst_Slot LOOP 사용 불가!
  → Inst_Slot도 AccInst처럼 매 batch 다른 프로그램 필요
```

**Inst_Slot LOOP 불가의 영향**:

| 방식 | Inst_Slot/batch | LOOP | 1024 초과 |
|------|----------------|------|----------|
| Table-per-bank | 고정 (L 의존) | ✅ B 반복 | L 대에서만 |
| Intra-table interleaved | B마다 다름 | ❌ | B×L에서 |

```
Interleaved Inst_Slot 수:
  Per batch: tables_per_pch × L × 1 (bg가 모두 다르므로 개별 inst)
            + BARRIERs
  ≈ tables_per_pch × L + L (BAR) per batch

16 DIMMs (1 table, L=16): 1×16 + 16 = 32 per batch
  B=1: 32 + 2 = 34 ✅
  B=16: 32×16 + 2 = 514 ✅
  B=64: 32×64 + 2 = 2050 ❌ → tiling 필요
```

**종합 비교**:

| 방식 | Per-PCH BLP (16 DIMMs) | Inst_Slot LOOP | Inst_Slot (SLS-M, 16D) | Launches (SLS-M, 16D) |
|------|----------------------|---------------|----------------------|---------------------|
| **Table-per-bank** | 1 | ✅ | 34 | 1 |
| **Intra-table interleaved** | **8** | ❌ | 514 | 1 |

**트레이드오프 요약**:

```
Table-per-bank:
  + Inst_Slot LOOP 가능 → 적은 instruction 수
  + 구현 단순
  - DIMM↑ → BLP↓ → per-DIMM bandwidth 저활용

Intra-table interleaved:
  + DIMM 수 무관하게 BLP=8 유지 → per-DIMM bandwidth 최대 활용
  - Inst_Slot LOOP 불가 → Inst_Slot이 B에 비례하여 증가
  - Inst_Slot과 AccInst 모두 batch-dependent → tiling 구조 복잡화
  - 구현 복잡도 증가
```

**해결: Wildcard BG/BK + Thread ID 매칭**

DBX-DIMM의 Inst_Slot은 BG/BK를 **wildcard**로 설정할 수 있다 (시뮬레이터 미구현).
매칭은 AccInst의 `id` (Thread ID)로 수행: id가 일치하면 BG/BK 무관하게 실행.

```
Inst_Slot (bg=wildcard, LOOP 가능):
  LOAD(bg=*, id=0)               # id=0 AccInst 도착 시 → DM[0] = X
  ADD(bg=*, id=0) × (L-1)        # id=0 AccInst 도착 시 → DM[0] += X
  BARRIER
  LOOP(B-1)                       # bg wildcard → 패턴 동일 → LOOP 작동!
  EXIT

AccInst (bg random, id 고정):
  Batch 0: RD(bg=3,row=2456,id=0) → RD(bg=5,row=103,id=0) → ... BAR
  Batch 1: RD(bg=7,row=12,  id=0) → RD(bg=0,row=55201,id=0) → ... BAR
           ↑ bg와 row 모두 random, id=0으로 Inst_Slot과 매칭
```

**Wildcard로 BLP + LOOP 동시 달성**:

| 항목 | Table-per-bank | Interleaved (wildcard) |
|------|---------------|----------------------|
| Per-PCH BLP (16D) | 1 | **8** |
| Inst_Slot LOOP | ✅ | **✅** (bg=wildcard) |
| Inst_Slot 크기 | ~290 (B 독립) | **~L+2** (B 독립, 더 작음) |
| AccInst 크기 | B × 18L | B × 18L (동일) |
| DIMM 활용률 | BLP/32 | **8/32 = 25%** |

Wildcard 시 Inst_Slot 크기:
```
1 table/PCH (16 DIMMs):
  LOAD(bg=*,id=0) + ADD(bg=*,id=0)×(L-1) + BAR + LOOP + EXIT
  = L + 3 instructions

  SLS-S/M (L=16): 19
  SLS-L (L=64): 67
  → 1024 이내 ✅, 모든 config에서 단일 프로그램
```

**Inst_Slot이 table 수와 무관**: bg=wildcard이므로 table별 BG 구분 불필요.
`id` 필드만으로 어떤 Data Memory slot에 누적할지 결정.

**다수 table/PCH (1~2 DIMMs)에서도 활용 가능**:

```
16 tables/PCH (1 DIMM), 2 passes (id=0~7):
  Pass 1: LOAD(bg=*,id=0)..LOAD(bg=*,id=7) → ADD×(L-1)×8 → BAR
  Pass 2: LOAD(bg=*,id=0)..LOAD(bg=*,id=7) → ADD×(L-1)×8 → BAR
  LOOP + EXIT

  Inst_Slot = 2 × (8 + 8×(L-1) + 1) + 2 = 2 × (8L + 1) + 2 = 16L + 4
  SLS-S/M: 260, SLS-L: 1028 → SLS-L만 약간 초과
```

**결론**: Wildcard BG/BK 기능이 구현되면, intra-table interleaving이
NDPInst LOOP와 완전히 양립하여 **모든 DIMM 수에서 BLP=8 + 컴팩트 Inst_Slot**을 달성.

### 3.11 NDP Offload 메커니즘 및 NDPInst Wildcard 상세

#### 3.11.1 NDP Offload 2-Stage Pipeline

```
Stage 1: Host → HSNC (AccInst Write via magic-path)
  Host ST → (ch, pch, bg=6, bk=3, row=65535, col=0~127)
  → HSNC intercept: desc_store[dimm][pch][col][idx] 저장
  → pch_lvl_inst_buf (Descriptor Cache, 64 entries) 초기 적재
  → DRAM: timing check만 (실제 data write 없음)

Stage 2: HSNC → NDP Unit (PC-based fetch + DRAM RD + matching)
  1. PC fetch: pch_lvl_inst_buf에서 AccInst 읽기
  2. decode_acc_inst(): 64-bit → AccInst_Slot (opcode, bg, bk, row, col, id)
  3. addr_gen_slot 큐에 enqueue
  4. send_ndp_req_to_mc(): Request 생성 (ndp_id = AccInst.id)
  5. DRAM MC → ACT + RD → BCOM 8-cycle pipeline → NDP Unit
  6. NDP Unit: ndp_id, addr[BG], addr[BK] 추출 → Inst_Slot matching
```

#### 3.11.2 Inst_Slot 64-bit Encoding

```
[63:58] opcode   (6b)  — LOAD(0), ADD(3), MUL(4), MAC(7), WBD(32), BARRIER(48), EXIT(49), LOOP(52)...
[57:51] opsize   (7b)  — column 접근 횟수 (0-indexed, 0~127 = 1~128)
[50:48] id       (3b)  — Thread ID / matching key (0~7)
[47:45] bg       (3b)  — Bank Group (matching key)
[44:43] bk       (2b)  — Bank (matching key)
[42]    wildcard (1b)  — 1=id만으로 매칭 (bg/bk 무시), 0=기존 3-field exact matching
[41:16] reserved (26b)
[15:6]  loop_cnt (10b) — LOOP: iteration count
[5:0]   jump_pc  (6b)  — LOOP: jump target PC
```

#### 3.11.3 DRAM RD → NDPInst 3-Field Matching

DRAM RD 응답이 NDP Unit에 도착하면, `ndp_inst_slot_per_pch` 큐에서
`(id, bg, bk)` 3-tuple로 매칭하여 어떤 연산을 수행할지 결정.

```
DDR5-pCH.cpp:1002-1005 (기존 exact matching):

for (i in ndp_inst_slot_per_pch[pch]):
    if (slot[i].id == ndp_id &&
        slot[i].bg == addr[BG] &&
        slot[i].bk == addr[BK]):
        → MATCH: cnt++, cnt==opsize → slot 제거
```

**매칭 후 동작**:
- `cnt++`: 이 Inst_Slot이 받은 column 데이터 수 증가
- `cnt == opsize`: 모든 column 수신 완료 → Inst_Slot 큐에서 제거
- 매칭 실패: runtime_error (프로그래밍 오류)

**데이터 흐름**:
```
AccInst.id ──→ Request.ndp_id ──→ BCOM[ID2:ID0] ──→ ndp_id_per_pch[pch]
AccInst.bg ──→ Request.addr[BG] ─→ BCOM[BG2:BG0] ─→ ndp_addr_per_pch[BG]
AccInst.bk ──→ Request.addr[BK] ─→ BCOM[BK1:BK0] ─→ ndp_addr_per_pch[BK]
                                                       ↓
                                    ndp_inst_slot_per_pch에서 (id,bg,bk) matching
```

#### 3.11.4 NDPInst Wildcard 정의 (구현 완료)

**Wildcard 인코딩**: Inst_Slot **bit[42]** = 독립 1-bit flag

```
bit[42] = 0: Exact mode   — NDPInst.id == DDR_CMD.id AND NDPInst.bg == DDR_CMD.bg AND NDPInst.bk == DDR_CMD.bk
bit[42] = 1: Wildcard mode — NDPInst.id == DDR_CMD.id  (bg, bk 무시)
```

Wildcard일 때, DDR Command(BCOM pipeline)에 포함된 **ID 값**과 NDPInst의 **id 필드**가
일치하면 매칭 성공. bg/bk는 DDR Command가 어떤 bank에서 왔든 무관.

bg/bk 값과 완전히 독립적인 flag이므로 **모든 bg/bk 조합과 충돌 없음**.
bg=7,bk=3도 wildcard가 아닌 일반 주소로 정상 동작 (bit[42]=0이면).

**구현 (DDR5-pCH.cpp RD/WR matching, 양쪽 동일)**:
```cpp
// ndp_id_per_pch = DDR Command(BCOM)에서 추출한 ID (AccInst.id → Request.ndp_id → BCOM → NDP Unit)
if (slot[i].id == ndp_id_per_pch[pch_idx] &&
    (slot[i].wildcard ||                               // ← bit[42]=1: DDR CMD ID만으로 매칭
     (slot[i].bg == addr[BG] && slot[i].bk == addr[BK])))  // ← bit[42]=0: exact 3-field
```

**하위 호환**: 기존 워크로드(COPY, AXPY, DOT)는 bit[42]=0 (reserved 영역이 기존에 0)
→ 기존 exact matching 동작 완전 유지.

**Wildcard 동일-ID 제약: BARRIER 직렬화 필수**

MC가 bank 간 DRAM command 순서를 보장하지 않으므로, 동일 id wildcard Inst_Slot이
큐에 2개 이상 동시 존재하면 어떤 DRAM RD가 어떤 Inst_Slot용인지 구분 불가.
→ **BARRIER로 이전 wildcard 완료 후 다음 명령 fetch** 보장.

```python
# Inst_Slot: wildcard + BARRIER로 동일 id 직렬화
inst(LOAD, opsize=7, id=0, bg=0, bk=0, 0, 0, 0, wildcard=1)
inst(BARRIER, ...)              # LOAD 완료 대기 (queue에서 제거 확인)
inst(ADD,  opsize=7, id=0, bg=0, bk=0, 0, 0, 0, wildcard=1)
inst(BARRIER, ...)              # ADD 완료 대기
inst(ADD,  opsize=7, id=0, bg=0, bk=0, 0, 0, 0, wildcard=1)
inst(BARRIER, ...)
...

# AccInst: 실제 DRAM bank 지정, id=0으로 Inst_Slot과 매칭
acc_inst(RD, opsize=7, ch, pch, bg=3, bk=0, row=random, col, id=0, mode=0)
acc_inst(BAR, ...)
acc_inst(RD, opsize=7, ch, pch, bg=5, bk=1, row=random, col, id=0, mode=0)
acc_inst(BAR, ...)
# → bg가 달라도 id=0 + wildcard=1 → 매칭 성공 (큐에 1개만 존재)
```

**Debug collision detection**: `DDR5-pCH.cpp` push_back 시 동일 id wildcard 중복 감지 → runtime_error.
(상세: `docs/ndp_wildcard_verification.md` §6)

**Inst_Slot 수 영향**: BARRIER 삽입으로 table당 L+1 → **2L** (명령 L개 + BARRIER L개).

**구현 파일**:
- `src/base/request.h`: `Inst_Slot.wildcard` bool 필드
- `src/dram/impl/DDR5-pCH.cpp`: `decoding_inst()` bit[42] 추출, RD/WR matching, collision detection
- `ndp_workload_trace_generator.py`: `inst()` 함수 `wildcard=` 파라미터, `NDP_INST_WILDCARD=1`

### 3.12 Wildcard 적용 SLS 구현 설계

§3.2~3.10은 exact matching (table-per-bank) 기준 설계.
Wildcard(bit[42]) 적용 시 **intra-table bank interleaving + BARRIER 직렬화**로
모든 DIMM 수에서 BLP=8을 달성하면서 LOOP 재사용이 가능.

#### 3.12.1 Table Data Layout: Entry-Level Bank Interleaving

```
기존 (table-per-bank):
  Table 0 전체 → BG=0, BK=0 단일 bank (1M entries 모두)

Wildcard 적용 (entry-level interleaved):
  Table 0의 entries를 entry 단위로 8 BGs에 round-robin 분산:
    Entry 0 → BG=0   Entry 1 → BG=1   ... Entry 7 → BG=7
    Entry 8 → BG=0   Entry 9 → BG=1   ... Entry 15 → BG=7
    ...

  bg        = entry_idx % 8
  pos_in_bg = entry_idx // 8
  row_in_bg = pos_in_bg // 32   (32 vectors per row, D=128)
  col_start = (pos_in_bg % 32) * 4
```

**Row-level이 아닌 entry-level인 이유**:
Zipf(α=1.05)에서 entry 0~31이 접근의 ~43%를 차지.
Row-level(`bg = (entry//32) % 8`)은 이 32개가 모두 row 0 → BG 0에 집중 → BLP ≈ 3.4.
Entry-level(`bg = entry % 8`)은 이 32개를 8 BG에 균등 분산 (각 4개) → **BLP ≈ 6~7**.

```
Row-level:   entry 0~31 → 모두 BG 0   → BG 0에 42.6% 집중
Entry-level: entry 0~31 → BG 0~7 균등 → BG 0에 19.5%
```

#### 3.12.2 Inst_Slot 설계 (Wildcard + BARRIER)

**Wildcard**: Inst_Slot의 bg/bk를 무시 (bit[42]=1), id만으로 DDR Command와 매칭.
**BARRIER 직렬화**: 동일 id wildcard는 큐에 1개만 → 매 명령 후 BARRIER.

```python
# 1 table/PCH (16 DIMMs) — 가장 단순한 경우
inst(LOAD, opsize=7, id=0, bg=0, bk=0, 0, 0, 0, wildcard=1)
inst(BARRIER, ...)
for l in range(1, L):
    inst(ADD, opsize=7, id=0, bg=0, bk=0, 0, 0, 0, wildcard=1)
    inst(BARRIER, ...)
# LOOP for B batches
if B > 1:
    inst(LOOP, 0, 0, 0, 0, B-1, jump_pc, 0)
inst(EXIT, ...)
```

```python
# 16 tables/PCH (1 DIMM) — 2-pass, id=0~7
# Pass 1: tables 0~7
for t in range(8):
    inst(LOAD, opsize=7, id=t, bg=0, bk=0, 0, 0, 0, wildcard=1)
    inst(BARRIER, ...)   # 동일 id wildcard 큐 1개 보장
for l in range(1, L):
    for t in range(8):
        inst(ADD, opsize=7, id=t, bg=0, bk=0, 0, 0, 0, wildcard=1)
        inst(BARRIER, ...)

# Pass 2: tables 8~15 (id=0~7 재사용)
for t in range(8):
    inst(LOAD, opsize=7, id=t, bg=0, bk=0, 0, 0, 0, wildcard=1)
    inst(BARRIER, ...)
for l in range(1, L):
    for t in range(8):
        inst(ADD, opsize=7, id=t, bg=0, bk=0, 0, 0, 0, wildcard=1)
        inst(BARRIER, ...)

if B > 1:
    inst(LOOP, 0, 0, 0, 0, B-1, jump_pc, 0)
inst(EXIT, ...)
```

**주의**: bg/bk 값은 wildcard일 때 매칭에 사용되지 않지만, 인코딩 자체는 유효한 값이어야 함.
bg=0, bk=0 또는 임의 값 사용 가능 (don't care).

#### 3.12.3 Inst_Slot 수 (Wildcard + BARRIER)

```
Wildcard에서 매 명령 후 BARRIER → 명령 L개 + BARRIER L개 = 2L per table

1 DIMM (16 tables/PCH, 2 passes):
  Per pass: 8 tables × 2L = 16L
  Per batch: 2 passes × 16L = 32L
  + LOOP + EXIT = 32L + 2

16 DIMMs (1 table/PCH, 1 pass):
  Per batch: 1 table × 2L = 2L
  + LOOP + EXIT = 2L + 2
```

| DIMMs | Tables/PCH | Passes | Inst/batch | SLS-S/M (L=16) | SLS-L (L=64) |
|-------|-----------|--------|-----------|----------------|--------------|
| 1 | 16 | 2 | 32L+2 | **514** | **2050** ❌ |
| 2 | 8 | 1 | 16L+2 | 258 | **1026** ❌ |
| 4 | 4 | 1 | 8L+2 | 130 | 514 |
| 8 | 2 | 1 | 4L+2 | 66 | 258 |
| 16 | 1 | 1 | 2L+2 | **34** | 130 |

- SLS-S/M: 4+ DIMMs에서 1024 이내
- SLS-L: 4+ DIMMs에서 1024 이내 (1~2 DIMMs는 tiling 필요)

**vs Exact matching (§3.2 Inst_Slot 수)**:

| DIMMs | Exact (9L per pass) | Wildcard (2L per table) | 비고 |
|-------|--------------------|-----------------------|------|
| 1 (L=16) | 290 | 514 | Wildcard +77% (BARRIER overhead) |
| 16 (L=16) | 34 | 34 | 동일 (1 table, BLP=1 vs 8 차이) |
| 1 (L=64) | 1154 ❌ | 2050 ❌ | 둘 다 초과, tiling 필요 |
| 4 (L=64) | 322 | 514 | Wildcard +60% |

Wildcard는 BARRIER overhead로 instruction 수 증가하지만, **BLP=8 유지**가 성능 이점.

#### 3.12.4 AccInst 설계 (Entry-Level Interleaved)

AccInst는 실제 DRAM 주소를 지정. Entry-level interleaving에서 bg가 entry-dependent:

```python
# AccInst: bg = entry_idx % 8 (entry-level interleaving)
for l in range(L):
    for t_local in tables_on_this_pch:
        entry = indices[table_global][b][l]
        row_in_bg, col, bg = sls_entry_to_row_col_interleaved(entry)
        bk = table_bk(t_local)
        acc_inst(RD, opsize=0, ch, pch, bg, bk, row_in_bg, col, id=t_local_id, mode=0)
    acc_inst(BAR, ...)
```

**주소 변환** (`sls_entry_to_row_col_interleaved()`):
```
entry-level interleaving:
  bg        = entry_idx % 8              ← 연속 entry가 다른 BG
  pos_in_bg = entry_idx // 8             ← BG 내 순서
  row_in_bg = pos_in_bg // 32            ← BG 내 row (32 vecs/row)
  col_start = (pos_in_bg % 32) * 4      ← BG 내 column
```

AccInst 수는 §3.5와 동일: `B × 2 passes × 9L` (per batch per pass: L rounds × (8 RD + 1 BAR))

#### 3.12.5 DIMM Scaling with Wildcard

| DIMMs | Tables/PCH | BLP/PCH | System BLP | Inst (L=16) | SLS-M launches |
|-------|-----------|---------|-----------|------------|---------------|
| 1 | 16 | **8** | 64 | 514 | 6 |
| 2 | 8 | **8** | 128 | 258 | 3 |
| 4 | 4 | **8** | 128 | 130 | 2 |
| 8 | 2 | **8** | 128 | 66 | 1 |
| 16 | 1 | **8** | 128 | 34 | 1 |

**핵심 개선**: Exact matching에서 16 DIMMs → BLP=1이었지만, Wildcard → **BLP=8 유지**.
per-DIMM bandwidth 활용률: 3.1% (exact) → **25%** (wildcard).

#### 3.12.6 Exact vs Wildcard 선택 기준

| 조건 | 권장 | 이유 |
|------|------|------|
| DIMM 1~2개, L≤16 | **Exact** (§3.2) | BLP≥4 충분, BARRIER overhead 없음 |
| DIMM 4+개, BLP 중요 | **Wildcard** (§3.12) | per-PCH BLP=8 유지 |
| SLS-L (L=64) | 둘 다 tiling 필요 | Exact: Inst 1154, Wildcard: 2050 |
| 성능 비교 실험 | 둘 다 생성 | 동일 Zipf index로 Exact/Wildcard 비교 |

#### 3.12.7 BLP 구조적 한계 분석 및 In-Flight ID 요구

**문제**: SLS 성능 극대화를 위해서는 서로 다른 id를 가진 DDR Request가 동시에
충분히 많이 in-flight 상태여야 한다. 현재 구조의 제약을 분석한다.

**같은 id → 직렬화 (BARRIER 필수)**:
- Wildcard Inst_Slot은 id만으로 DRAM RD/WR 매칭
- 같은 id의 wildcard Inst_Slot이 큐에 2개 이상 → collision (어느 요청에 매칭할지 모호)
- SLS의 LOAD + ADD 패턴에서 같은 table/batch의 연속 lookup은 같은 id
- → **매 lookup마다 BARRIER 삽입 필수** → NDP cycle의 약 44% BARRIER 대기

**다른 id → 병렬 처리 가능**:
- 서로 다른 id의 wildcard Inst_Slot은 큐에 공존 가능
- DRAM RD 도착 시 해당 id에 매칭되는 Inst_Slot만 실행
- BARRIER 없이 interleave 가능 → **서로 다른 id 수가 곧 BLP 상한**

**id 구조 제약**: 3-bit id → 최대 8개 동시 in-flight 작업

```
BLP 결정 요인:
  (1) id 종류 수 = min(tables_per_pass, 8) → 최대 8
  (2) Zipf BG 분산도 → entry-level interleaving으로 최적화해도 α=1.05에서 한계
  (3) BARRIER 직렬화 → 같은 id 연속 작업 간 gap

이상적: 8개 서로 다른 id의 request가 동시 in-flight
  → 8 BG에 각각 다른 id의 RD → BLP = 8 (최대)

현실 (Zipf α=1.05, entry-level interleaving):
  → hot entry 집중 → 일부 BG에 여러 request 몰림
  → 같은 BG 내 request는 bank conflict → 직렬화
  → 기대 BLP ≈ 5.2 (시뮬레이션 측정값)
```

**BARRIER Overhead 분석**:

```
SLS-S (1 DIMM, 16 tables/PCH, 2 passes):
  Per lookup round: 8 LOAD/ADD + 8 BARRIER = 16 instructions
  BARRIER 비율: 50%

  NDP cycle 관점:
    LOAD/ADD: opsize=3 → 4 column accesses → tRCD + 4×tCCDS ≈ 40 cycles
    BARRIER: drain all outstanding → 최소 tCL + tBL ≈ 20 cycles (마지막 RD 완료)
    BARRIER 시간 비율 ≈ 20/(40+20) = 33~44%
```

**Zipf BLP 제한 상세**:

```
α=1.05, N=1M, 8 lookups (서로 다른 id, wildcard):

  Zipf Top-8 entry 접근 확률:
    Entry 0: 4.8%   Entry 4: 1.0%
    Entry 1: 2.3%   Entry 5: 0.8%
    Entry 2: 1.5%   Entry 6: 0.7%
    Entry 3: 1.2%   Entry 7: 0.6%

  Entry-level interleaving (bg = entry % 8):
    Entry 0 → BG 0,  Entry 1 → BG 1, ..., Entry 7 → BG 7
    → Top-8이 8 BG에 균등 분산 ✓

  그러나 8개 독립 lookup이 같은 entry (= 같은 BG)를 hit할 확률:
    P(2+ lookups hit BG 0) = 1 - P(0) - P(1)
    P(각 lookup이 BG 0 hit) ≈ 12.5% + Zipf bias ≈ 19.5%
    → 8개 중 2개 이상 BG 0: ≈ 62%

  평균 BG collision 시 BLP 손실:
    시뮬레이션 결과: 8 lookups → 평균 5.2 distinct BGs (unique_bgs)
    → BLP ≈ 5.2 / 8 = 65% 활용률
```

**Bandwidth 손실 요약**:

| 요인 | 손실 비율 | 비고 |
|------|----------|------|
| BARRIER 직렬화 | ~33~44% | 같은 id 연속 lookup 간 drain |
| Zipf BG collision | ~35% | 8 lookups → 5.2 unique BGs |
| id 상한 (3-bit) | hard ceiling | 아무리 table 많아도 동시 8개 |
| 합산 유효 BW | ~37~43% | of peak DRAM bandwidth |

**구조적 한계 결론**:

현재 DBX-DIMM NDP 구조에서 SLS 가속 시, 3-bit id + BARRIER 직렬화 + Zipf 편향으로
인해 **DRAM peak bandwidth의 약 40%만 활용 가능**. 이는 다음 구조적 제약에서 비롯:

1. **3-bit id (최대 8)**: 동시 매칭 가능한 작업 수의 hard ceiling
2. **BARRIER 필수**: 같은 id wildcard collision 방지를 위한 직렬화 → cycle 낭비
3. **Zipf 편향**: entry-level interleaving으로 완화하나, α=1.05에서도 BG collision 불가피

**향후 개선 방향** (future work):

| 개선안 | 효과 | 복잡도 |
|--------|------|--------|
| **BARRIER-free reduction opcode** (V_RED_WC) | BARRIER 제거, ~44% cycle 절약 | 새 opcode + 큐 관리 |
| **id bit 확장** (3→4~5 bit) | 16~32 동시 작업 | id 필드 폭 + 매칭 로직 확장 |
| **SLS 전용 opcode** (GATHER_REDUCE) | 단일 instruction으로 L lookups | 큰 하드웨어 변경 |
| **Multi-DIMM 협조 모드** | PCH 간 partial result 교환 | 시스템 레벨 프로토콜 |

---

## 4. AsyncDIMM SLS Trace 설계

### 4.1 Table 분배: Rank 단위

AsyncDIMM은 **rank 단위** NMA MC 실행.
2 CH × 4 RK = 8 rank-instances, T=128 → **16 tables/rank**.

Baseline SLS table placement (CH→RK→BG→BK)와 동일:
```
rank_instance = ch * NUM_RANK + rk    (0~7)

Table 분배:
  (CH=0, RK=0): tables 0, 8, 16, ..., 120  (CH=0이고 RK=0인 tables)
  (CH=0, RK=1): tables 2, 10, 18, ..., 122
  ...

정확한 매핑:
  table_id가 이 rank에 속하는 조건:
    table_id % 2 == ch  AND  (table_id // 2) % 4 == rk
```

각 rank 내 16 tables은 서로 다른 BG에 분산:
- BG = (table_id // 8) % 8
- BK = (table_id // 64) % 4 → 0 또는 1

### 4.2 NMAInst 시퀀스 설계

AsyncDIMM의 통합 NMAInst는 memory + compute를 단일 명령어로 인코딩.

**SLS에 사용할 NMAInst 패턴**:

DBX-DIMM과 동일한 Lookup-interleaved 순서, ADD 연산:

```
Per batch, Pass 1 (tables 0~7, id=0~7):
  Lookup 0:
    LOAD bg=0,bk=0, row[t0][b][0], opsize=7, id=0  → DM[0] = X[0]
    LOAD bg=1,bk=0, row[t1][b][0], opsize=7, id=1  → DM[1] = X[0]
    ... (8 tables, 8 different BGs → BLP=8)
    BARRIER
  Lookup 1~(L-1):
    ADD bg=0,bk=0, row[t0][b][l], opsize=7, id=0   → DM[0] += X[l]
    ADD bg=1,bk=0, row[t1][b][l], opsize=7, id=1   → DM[1] += X[l]
    ...
    BARRIER

Per batch, Pass 2 (tables 8~15, id=0~7 재사용):
  (동일 구조, bk=1)

LOOP (B-1 회 반복)
EXIT
```

WBD 불필요 — 결과는 NMA 내부 Data Buffer에 유지. Host가 MMIO LD로 직접 read.

### 4.3 NMAInst 수 분석

**Per rank NMAInst count** (Lookup-interleaved, 2-pass, WBD 없음):

```
Per pass per batch: L × (8 insts + 1 BAR) = 9L
Per batch: 2 passes × 9L = 18L
Total = B × 18L + 2 (LOOP + EXIT)
```

| Config | B | L | NMAInst/rank | NMA_INST_QUEUE_MAX 1024 | 필요 조치 |
|--------|---|---|-------------|------------------------|-----------|
| **SLS-S** | 1 | 16 | **290** | ✅ | 단일 launch |
| **SLS-M** | 16 | 16 | **4,610** | ❌ (4.5×) | **Tiling** |
| **SLS-L** | 64 | 64 | **73,730** | ❌ (72×) | **Tiling** |

### 4.4 Batch Tiling 전략

```
insts_per_batch = 18L   (2 passes × L × (8 + 1 BAR), same as DBX-DIMM)

tile_size = floor(1024 / insts_per_batch)

SLS-S: 1024 / 288 = 3.6 → tile=3, 1 launch (B=1)
SLS-M: 1024 / 288 = 3.6 → tile=3, ceil(16/3) = 6 launches
SLS-L: 1024 / 1152 = 0.89 → tile=0!
```

**SLS-L 문제**: 단일 batch도 1024 초과 (18×64 = 1152).
→ **Lookup tiling**: L을 분할.

```
SLS-L refined:
  lookups_per_tile = floor(1024 / (2 × 9)) = floor(1024 / 18) = 56
  lookup_tiles = ceil(64 / 56) = 2
  Total launches = B × lookup_tiles = 64 × 2 = 128 per rank
```

| Config | Batch tile | Lookup tile | Launches/rank | Insts/launch |
|--------|-----------|-------------|---------------|-------------|
| **SLS-S** | 1 | 1 | 1 | 290 |
| **SLS-M** | 3 | 1 | 6 | ~866 |
| **SLS-L** | 1 | 2 | 128 | ~1,010 / ~146 |

### 4.5 NMA Launch Sequence (Per Tile)

```
=== Per tile ===
Host ST → (ch, rk, bg=ASYNCDIMM_NMA_BUF_BG=6, bk=3, row=65535, col=0~)
  NMAInst 8개씩 pack: LOAD, ADD×(L-1), BARRIER, ... EXIT

Host ST → (ch, rk, bg=ASYNCDIMM_NMA_CTRL_BG=7, bk=3, row=65535, col=0)
  payload[rank] = 1 (start)

NMA MC 실행:
  NMA_IDLE → NMA_ISSUE_START → NMA_RUN
  fetch_nma_instructions():
    LOAD → addr_gen_slot → per-bank REQ FIFO → ACT + RD × 8
    ADD → addr_gen_slot → ACT + RD × 8 (Data Memory[0] += fetched vector)
    ...
    BARRIER → NMA_BAR (drain all)
    (No WBD — 결과는 NMA Data Buffer에 유지)
  EXIT → NMA_DONE → NMA_IDLE

Host MC: mode NMA→HOST 복귀, MMIO LD로 NMA Data Buffer에서 결과 read → 다음 tile
```

### 4.6 Random Access의 NMA 성능 영향

**Row miss 예측**:
- SLS는 Zipf random → 거의 매 vector마다 row miss
- Per vector: PRE + ACT + 8×RD = tRP(39) + tRCD(39) + 8×tCCD(8) = 142 cycles
- Hot entries (Zipf): 같은 row 재접근 시 row hit → 8×tCCD = 64 cycles

**NMA MC 제약**:
- NMA_CLOCK_RATIO = 4 (1/4 DRAM clock)
- 1 NMA tick = 4 DRAM cycles
- Per-bank REQ FIFO = 8 entries → 최대 8개 bank에 동시 요청 발행
- Round-robin scheduling → bank-level parallelism 활용

**Bank 경합**:
- 16 tables/rank, 각 다른 BG → BG 간 tCCDS(8) 적용 (tCCDL(32~) 아닌)
- 같은 BG 내 다른 BK (table ≥64와 <64) → bank-level parallelism

---

## 5. 주소 인코딩

### 5.1 DBX-DIMM AccInst 주소

AccInst_Slot에 (ch, pch, bg, bk, row, col) 직접 인코딩:

```python
acc_inst(opcode=RD, opsize=7,
         ch=table_ch,              # PCH address scheme
         pch=table_pch,
         bg=table_bg,              # table이 위치한 실제 BG
         bk=table_bk,              # table이 위치한 실제 BK (0 또는 1)
         row=zipf_row,             # Random from Zipf
         col=zipf_col_start,       # (entry % 16) × 8
         id=0, etc=0, mode=0)      # Direct mode
```

**기존 BLAS와의 차이**: BLAS 워크로드는 `bk=NDP_TARGET_BK(3)` 고정이지만,
SLS는 embedding table이 table placement에 의해 특정 (BG, BK)에 배치되어 있으므로
**table의 실제 bank 좌표를 사용**한다.

**주의**: AccInst 내부의 ch/pch/bg/bk/row/col은 **DRAM hierarchy 좌표이지 byte address가 아님**.
HSNC가 decode하여 DRAM 명령을 직접 생성.

### 5.2 AsyncDIMM NMAInst 주소

NMAInst에 (bg, bk, row, col) 인코딩 (ch/rk 불필요 — NMA MC가 rank에 고정):

```python
nma_inst(comp_opcode=ADD, opsize=7,
         bg=table_bg,
         bk=table_bk,
         row=zipf_row,
         col=zipf_col_start,
         id=0, etc=0)
```

### 5.3 DBX-DIMM Magic-Path 주소 공간 (전체)

NDP 관련 모든 host trace 주소는 예약된 (BG, BK) 영역을 사용한다:

```
주소 공간           BG    BK    Row     Col      용도
─────────────────────────────────────────────────────────────
HSNU Control Reg    7     3     65535   0        NDP Start trigger
HSNU Control Buf    6     3     65535   0~127    AccInst write (descriptor store)
NDP Controller      5     3     var     var      DIMM-side NDP controller
NDP Inst Memory     4     3     var     var      Inst_Slot (DIMM-side program)
NDP Data Memory     0~3   3     var     var      NDP Unit 내부 데이터 버퍼 (id별 할당)
─────────────────────────────────────────────────────────────
```

### 5.4 NDP Data Memory 주소 체계

NDP Unit의 Data Memory는 **BG 0~3, BK=3**에 매핑된다.
Inst_Slot의 `id` 필드가 Data Memory 내 논리적 위치를 지정한다.

```
id 필드 → NDP Data Memory 논리 버퍼:
  id=0: 입력/결과 버퍼 X (LOAD destination, ADD accumulation)
  id=1: 입력 버퍼 Y (MAC second operand)
  id=2: 결과 버퍼 Z (reduction result)
  ...

물리 주소 (per PCH):
  (ch, pch, bg=0~3, bk=3, row=<base_reg[id]>, col=0~opsize)

기존 BLAS 예시 (DOT):
  SET_BASE(id=0, row=5000)  → Data Memory X at row 5000
  SET_BASE(id=1, row=6000)  → Data Memory Y at row 6000
  SET_BASE(id=2, row=7000)  → Data Memory Z (result) at row 7000
```

**Host Result Read 경로 (MMIO)**:
Host가 NDP Data Memory 주소로 LD를 발행하면, NDP controller가 `ndp-db-read`
명령으로 **NDP 내부 버퍼에서 직접 데이터를 반환**한다.
- Host `LD (ch, pch, bg=0~3, bk=3, row, col)` 발행
- NDP controller: `is_ndp_access()` == true → `ndp-db-read` → NDP 내부에서 반환
- DRAM을 경유하지 않으므로 **WBD 불필요**

```python
# SLS Result Read 주소 생성 (per PCH, per table result)
NDP_DAT0_MEM_BK = 3   # BK=3 (NDP 전용 bank)

# NDP Data Memory에서 직접 read (ndp-db-read)
addr = encode_address(ch, pch, rank=0,
                      bg=bg_offset,          # NDP Data Memory BG (0~3)
                      bk=NDP_DAT0_MEM_BK,    # BK=3
                      row=result_row,         # ADD 결과가 저장된 NDP Data Memory row
                      col=col)               # 0~7 (8 cols per vector)
```

### 5.5 AsyncDIMM NMA 주소 체계

AsyncDIMM의 NMA MC도 유사한 내부 데이터 버퍼를 가진다:

```
NMA Inst Buffer:   (ch, rk, bg=6, bk=3, row=65535, col=0~127)
NMA Control Reg:   (ch, rk, bg=7, bk=3, row=65535, col=0)
NMA Data Buffer:   (ch, rk, bg=6, bk=3, row=<data_row>, col=0~)
```

Result read: host가 NMA Data Buffer 주소로 LD 발행 → NMA MC가 내부 버퍼에서 응답.

---

## 6. Zipf 인덱스 사전 생성

**Baseline과 동일한 인덱스 재사용**으로 공정 비교 보장:

```python
# seed=42로 재현 가능한 동일 인덱스 생성
indices = sls_generate_zipf_indices(B, L, T, N, alpha=1.05, seed=42)
# indices[t][b][l] → entry_idx (0 ~ 999,999)

# Entry → DRAM 좌표 변환
row = entry_idx // 16          # 16 vectors per row
col_start = (entry_idx % 16) * 8  # 8 cols per vector
```

**3가지 trace (Baseline, DBX-DIMM, AsyncDIMM) 모두 동일 인덱스 사용** → 동일 DRAM access pattern으로 순수 아키텍처 차이만 비교.

---

## 7. DIMM-side 연산 매핑

### 7.1 LOAD + ADD (Vector Reduction)

SLS의 핵심 연산: `Out = Σ X[i]` (L vectors element-wise sum)

```
First vector:   LOAD(id=0)  → Data Memory[0] = X[0]
Subsequent:     ADD(id=0)   → Data Memory[0] = Data Memory[0] + X[i]  (Y=DM[0], X=DRAM)
Final:          BARRIER     → drain all (결과는 Data Memory[0]에 유지)
```

- **DBX-DIMM**: Inst_Slot `LOAD(id=0)` + `ADD(id=0)` × (L-1) + `BARRIER`
- **AsyncDIMM**: NMAInst `LOAD(id=0)` + `ADD(id=0)` × (L-1) + `BARRIER`
- ADD: `Z = X + Y` — X from DRAM, Y from Data Memory[id], Z → Data Memory[id] (동일 slot read/write)
- **WBD 불필요** — 결과는 NDP Data Memory에 저장됨, host가 MMIO LD로 직접 read (`ndp-db-read`)

### 7.2 Opsize 설정

```
Vector = 512B = 8 × 64B columns
opsize = 8 - 1 = 7  (0-indexed, 실제 8회 column access)
```

x4 DRAM 기준 모든 SLS config에서 opsize=7 고정 (vector 크기 불변).

### 7.3 BARRIER 배치

```
Option A: 매 lookup 후 BARRIER (보수적)
  LOAD → BAR → ADD → BAR → ADD → BAR → ...
  → L BARRIERs per (table, batch)

Option B: 전체 reduction 후 1 BARRIER (공격적)
  LOAD → ADD → ADD → ... → ADD → BAR
  → 1 BARRIER per (table, batch)
  → ADD는 이전 LOAD/ADD 완료 후 실행 (동일 Data Memory[id] read-after-write)
  → 실제로 NDP Unit이 in-order이면 중간 BAR 불필요
```

**권장: Option B** — ADD는 NDP Data Memory[id=0]에 대한 순차 accumulation이므로
같은 id의 이전 연산 완료를 보장하면 충분. DIMM-side NDP는 id별 in-order 실행.
마지막 ADD 완료 확인용 BARRIER 1개 배치. WBD 불필요 (결과는 NDP Data Memory에 유지).

이 경우 instruction/descriptor 수:
```
Per (batch, table): 1 LOAD + (L-1) ADD + 1 BAR = L + 1
Per PCH: 16 tables × B × (L + 1) + 1 EXIT
```

→ §3.4, §4.3의 분석과 일치

---

## 8. Result Consumption (MMIO Read)

### 8.1 DBX-DIMM: NDP Data Memory MMIO Read

ADD 결과는 NDP Data Memory (BG=0~3, BK=3)에 직접 저장된다.
Host가 이 주소로 LD를 발행하면, NDP controller가 `ndp-db-read` 명령으로
**NDP 내부 버퍼에서 직접 반환**한다. DRAM을 경유하지 않으므로 WBD 불필요.

```
NDP 실행 흐름:
  LOAD(id=0)  → DRAM read → NDP Data Memory에 저장
  ADD(id=0)   → DRAM read → NDP Data Memory[0] = Data Memory[0] + X
  ...
  BARRIER     → drain all outstanding
  EXIT        → NDP Data Memory에 결과 유지

Host 결과 읽기:
  WAIT_NDP    → NDP DONE 대기
  LD          → NDP Data Memory 주소 (BG=0~3, BK=3)
              → NDP controller: ndp-db-read → 내부 버퍼에서 직접 반환
```

```python
# Host result read (WAIT_NDP 이후)
for pch_idx in range(NUM_PCH_TOTAL):
    ch, pch = pch_to_ch_pch(pch_idx)
    for b in range(batch_start, batch_end):
        for t_local in range(tables_per_pch):
            bg_offset = t_local % num_working_bg
            for c in range(SLS_COLS_PER_VECTOR):
                addr = encode_address(ch, pch, 0,
                    bg_offset,            # NDP Data Memory BG (0~3)
                    NDP_DAT0_MEM_BK,      # BK=3
                    result_row, c)
                write_normal_trace(f, 'LD', addr)
```

### 8.2 AsyncDIMM: NMA Data Buffer MMIO Read

동일 원리. NMA MC 내부 Data Buffer에서 host가 직접 read.

### 8.3 Baseline과의 비교

| 아키텍처 | DRAM Read (embedding) | NDP Compute | WBD | Host Result Read |
|----------|----------------------|-------------|-----|-----------------|
| **Baseline** | T×B×L vectors | 없음 (CPU) | 없음 | 없음 (cache 유지) |
| **DBX-DIMM** | T×B×L vectors (NDP) | ADD 누적 | **없음** | T×B vectors (MMIO, `ndp-db-read`) |
| **AsyncDIMM** | T×B×L vectors (NMA) | ADD 누적 | **없음** | T×B vectors (MMIO) |

**NDP 이점**: DRAM Read가 **L배 감소** (on-DIMM reduction).
Host Result Read는 `ndp-db-read` (NDP 내부 반환)이므로 DRAM bandwidth를 소비하지 않음.
SLS-M 기준: DRAM Read 16MB → 1MB (**16× reduction**).

---

## 9. 구현 Task 목록

### 9.1 DBX-DIMM SLS Trace (`sls_pch_ndp()`) — 구현 상태

| Step | Task | 상태 | 상세 |
|------|------|------|------|
| 1 | **Zipf 인덱스 생성** | ✅ 완료 | `sls_generate_zipf_indices()`, seed=42, stdlib random (no numpy) |
| 2 | **Table→PCH 매핑 함수** | ✅ 완료 | `sls_table_to_pch_bank()`, entry-level interleaving |
| 3 | **Batch tiling 계산** | ✅ 완료 | `tile_size = floor(1024 / descs_per_batch)` |
| 4 | **Inst_Slot 생성** | ✅ 완료 | Wildcard LOAD + BARRIER + ADD×(L-1) + BARRIER + LOOP + EXIT |
| 5 | **AccInst 생성 (per tile)** | ✅ 완료 | Direct mode RD, `sls_entry_to_row_col_interleaved()` |
| 6 | **NDP launch + WAIT_NDP + Result Read** | ✅ 완료 | `write_ndp_start()` → `write_wait_ndp()` → Result LD |
| 7 | **Dispatcher 통합** | ✅ 완료 | `sls_pch_ndp()` in `generate_trace()` |
| 8 | **SLS-S 시뮬레이션 검증** | ✅ 완료 | 정상 실행, BLP ≈ 5.2 (entry-level interleaving) |

### 9.2 AsyncDIMM SLS Trace (`sls_asyncdimm()`) — 미구현

| Step | Task | 상태 | 상세 |
|------|------|------|------|
| 1 | **Zipf 인덱스 생성** | ✅ 재사용 | 동일 함수, 동일 seed |
| 2 | **Table→Rank 매핑 함수** | ❌ | `(table_id%2, (table_id//2)%4)` → (ch, rk), BG/BK 결정 |
| 3 | **Batch+Table tiling 계산** | ❌ | `tile_size`, SLS-L는 table tiling도 필요 |
| 4 | **NMAInst 생성 (per tile)** | ❌ | LOAD + ADD×(L-1) + BAR per (batch, table) + EXIT (WBD 없음) |
| 5 | **NMA launch + WAIT_NDP + Result Read** | ❌ | Per tile: `dump_asyncdimm_nma_inst()` → `asyncdimm_start_nma()` → `WAIT_NDP` → Result LD |
| 6 | **Dispatcher 통합** | ❌ | `generate_asyncdimm_trace()` 및 `__main__` 블록에 SLS 추가 |

### 9.3 공통 Task

| Step | Task | 상태 |
|------|------|------|
| 1 | `sls_generate_zipf_indices()` (seed=42, stdlib random) | ✅ 완료 |
| 2 | `sls_entry_to_row_col_interleaved()` (entry-level BG interleaving) | ✅ 완료 |
| 3 | `sls_table_to_bank()` (Baseline), `sls_table_to_pch_bank()` (DBX) | ✅ 완료 |
| 4 | SLS config (`sls_config_list`) | ✅ 완료 |
| 5 | `write_wait_ndp()` helper | ✅ 완료 |
| 6 | NDPInst Wildcard (bit[42]) — `inst()` 함수, DDR5-pCH.cpp 매칭 | ✅ 완료 |
| 7 | Wildcard collision detection (DDR5-pCH.cpp) | ✅ 완료 |
| 8 | WAIT_NDP two-phase 구현 (loadstore_ncore_trace.cpp) | ✅ 완료 |
| 9 | BLP instrumentation 활성화 (`enable_ndp_cas_instrumentation`) | ✅ 완료 |
| 10 | Baseline SLS trace (`sls_normal()`) | ✅ 완료 |
| 11 | SLS-M/L DBX trace 생성 및 테스트 | ❌ 미진행 |
| 12 | AsyncDIMM SLS trace 구현 | ❌ 미진행 |
| 13 | 3종 trace Baseline/DBX/AsyncDIMM 동일 인덱스 검증 | ❌ 미진행 |

### 9.4 WAIT_NDP Trace 명령어 (구현 완료)

Multi-tile SLS에서 tile 간 동기화를 위한 `WAIT_NDP` 명령어가
`loadstore_ncore_trace.cpp`에 구현됨.

**Trace format**:
```
ST 0x<nma_inst>  0x<inst0> ... 0x<inst7>    # NDP program write
ST 0x<ctrl_reg>  0x<payload>                 # NDP start
WAIT_NDP                                      # NDP DONE + outstanding drain 대기
LD 0x<vma_addr>                               # Result read
LD 0x<vma_addr>
...
ST 0x<nma_inst>  0x<inst0> ... 0x<inst7>    # 다음 tile
...
```

**동작 (Two-Phase)**: `try_issue_requests()` 내에서 `is_wait_ndp == true`인 Trace 항목을 만나면:

Phase 1 (Armed): NDP가 시작될 때까지 대기
- `is_ndp_done == true` (아직 IDLE) → `break` (다음 cycle 재시도)
- `is_ndp_done == false` (NDP 시작됨) → `wait_ndp_armed = true`, Phase 2로

Phase 2 (Completion): NDP가 완료될 때까지 대기
- `is_ndp_done == false` 또는 `outstanding_reads` 비어있지 않음 → `break`
- `is_ndp_done == true` && `outstanding_reads.empty()` → `wait_ndp_armed = false`, `curr_idx++`

**Two-phase 필요 이유**: NDP Start ST가 MC pipeline을 통해 NDP Unit에 도달하기까지
수십 cycle 소요. WAIT_NDP 도달 시점에 NDP가 아직 IDLE일 수 있어, Phase 1 없이는
IDLE을 "완료"로 오판하여 즉시 통과 → 다음 launch의 Inst_Slot write가 NDP 실행 중에
도착하여 에러 발생.

**구현 파일**: `src/frontend/impl/memory_trace/loadstore_ncore_trace.cpp`
- `Trace` struct: `bool is_wait_ndp = false` 필드 추가
- `CoreState` struct: `bool wait_ndp_armed = false` 필드 추가 (two-phase용)
- `load_trace()`: `"WAIT_NDP"` 토큰 파싱 (LD/ST 판별 전)
- `try_issue_requests()`: two-phase `is_wait_ndp` 조건부 blocking

**Trace generator helper** (`ndp_workload_trace_generator.py`):
```python
def write_wait_ndp(f):
    f.write("WAIT_NDP\n")
```

---

## 10. DBX-DIMM vs AsyncDIMM 비교 요약

| 항목 | DBX-DIMM | AsyncDIMM |
|------|----------|-----------|
| NDP 단위 | Per-PCH (8 units/DIMM) | Per-Rank (8 units/system) |
| Tables/unit | 16 | 16 |
| 명령어 형식 | Inst_Slot + AccInst (분리) | NMAInst (통합) |
| Random addr | AccInst Direct mode | NMAInst row/col 직접 |
| Descriptor 한도 | 1024 (desc_store) | 1024 (NMA_INST_QUEUE_MAX) |
| Bank 접근 | Table 실제 (BG, BK) 직접 접근 | Table 실제 (BG, BK) 직접 접근 |
| Tiling 필요 | SLS-M: 6 launches, SLS-L: 128 | SLS-M: 6 launches, SLS-L: 128 |
| Reduction 연산 | LOAD + ADD (DIMM-side) | LOAD + ADD (NMA MC) |
| Bandwidth 이점 | L× reduction (16~64×) | L× reduction (동일) |
| Descriptor cache | 64-entry, 높은 miss rate | N/A (NMA가 직접 decode) |

---

## 11. WAIT_NDP 기반 SLS Trace 생성 절차

`WAIT_NDP` 명령어를 활용하여 multi-tile SLS trace를 생성하는 구체적 절차.
Frontend `loadstore_ncore_trace.cpp`에 `WAIT_NDP` 구현 완료 (§9.4 참조).

### 11.1 공통: Tiling 계산

```python
def sls_calc_tiling(B, L, tables_per_unit, inst_limit=1024):
    """Tile 분할 계산. DBX-DIMM과 AsyncDIMM 공통."""
    # Per batch: L lookups × (tables_per_unit RD + 1 BAR) per lookup
    insts_per_batch = L * (tables_per_unit + 1)  # 17L (tables=16)

    if insts_per_batch <= inst_limit:
        # Batch tiling
        batch_tile = inst_limit // insts_per_batch
        num_launches = math.ceil(B / batch_tile)
    else:
        # Lookup tiling (SLS-L: single batch exceeds limit)
        lookups_per_tile = inst_limit // (tables_per_unit + 1)  # 60 (L=64)
        batch_tile = 1
        lookup_tiles = math.ceil(L / lookups_per_tile)
        num_launches = B * lookup_tiles

    return batch_tile, num_launches
```

### 11.2 DBX-DIMM SLS Trace (`sls_pch()`)

**Trace 생성 pseudo-code**:

```python
def sls_pch(f, sls_config_name, scaling_factor):
    config = sls_config_list[sls_config_name]
    B, L = config["B"], config["L"]
    T = SLS_NUM_TABLES
    tables_per_pch = T // NUM_PCH_TOTAL  # 16

    indices = sls_generate_zipf_indices(B, L, T, N, alpha, seed=42)

    # Tiling 계산
    batch_tile, num_launches = sls_calc_tiling(B, L, tables_per_pch)

    for tile_idx in range(num_launches):
        batch_start = tile_idx * batch_tile
        batch_end = min(batch_start + batch_tile, B)

        # ============================================
        # Phase 1-A: Inst_Slot write (DIMM-side program)
        # ============================================
        # 모든 PCH 공통 DIMM-side 프로그램
        ndp_inst_list = []
        for t_local in range(tables_per_pch):
            bg, bk = table_bg_in_pch(t_local), table_bk_in_pch(t_local)
            ndp_inst_list.append(inst(LOAD, opsize=7, id=0, bg=bg, bk=bk, ...))
            for l in range(1, L):
                ndp_inst_list.append(inst(ADD, opsize=7, id=0, bg=bg, bk=bk, ...))
            ndp_inst_list.append(inst(BARRIER, ...))
        if batch_end - batch_start > 1:
            ndp_inst_list.append(inst(LOOP, 0, 0, 0, 0, (batch_end-batch_start-1), jump_pc, 0))
        ndp_inst_list.append(inst(EXIT, ...))
        dump_ndp_inst(f, ndp_inst_list)

        # ============================================
        # Phase 1-B: AccInst write (per PCH, Direct mode)
        # ============================================
        acc_inst_list = [[] for _ in range(NUM_PCH_TOTAL)]
        for pch_idx in range(NUM_PCH_TOTAL):
            for b in range(batch_start, batch_end):
                for l in range(L):
                    for t_local in range(tables_per_pch):
                        t_global = pch_idx * tables_per_pch + t_local
                        entry = indices[t_global][b][l]
                        row, col = sls_entry_to_row_col(entry)
                        bg, bk = table_bg_in_pch(t_local), table_bk_in_pch(t_local)
                        ch, pch = pch_to_ch_pch(pch_idx)
                        acc_inst_list[pch_idx].append(
                            acc_inst(RD, opsize=7, ch, pch, bg, bk, row, col, id=0, mode=0))
                    acc_inst_list[pch_idx].append(acc_inst(BAR, ...))
        dump_ndp_acc_inst_per_pch(f, acc_inst_list)

        # ============================================
        # Phase 1-C: NDP Start
        # ============================================
        desc_counts = [len(acc_inst_list[i]) for i in range(NUM_PCH_TOTAL)]
        write_ndp_start(f, desc_counts)

        # ============================================
        # Phase 2: WAIT_NDP (NDP 완료 대기)
        # ============================================
        write_wait_ndp(f)

        # ============================================
        # Phase 3: Result Read (host reads NDP Data Memory)
        # ============================================
        # NDP Data Memory: (ch, pch, bg=0~3, bk=3, row, col)
        # 각 table의 ADD 결과가 id=0 NDP Data Memory에 누적되어 있음
        for pch_idx in range(NUM_PCH_TOTAL):
            ch, pch = pch_to_ch_pch(pch_idx)
            for b in range(batch_start, batch_end):
                for t_local in range(tables_per_pch):
                    bg_offset = t_local % num_working_bg  # Data Memory 내 BG (0~3)
                    for c in range(SLS_COLS_PER_VECTOR):   # 8 cols/vector
                        addr = encode_address(ch, pch, 0,
                            bg_offset,            # Data Memory BG
                            NDP_DAT0_MEM_BK,      # BK=3
                            result_row, c)
                        write_normal_trace(f, 'LD', addr)
```

**생성되는 trace 구조**:

```
# ============ Tile 0 (batch 0~2) ============
ST 0x<ndp_ins_mem>  0x<LOAD> 0x<ADD> ...       # Inst_Slot (Phase 1-A)
ST 0x<hsnu_ctr_buf> 0x<RD_t0_b0_l0> ...          # AccInst PCH 0 (Phase 1-B)
ST 0x<hsnu_ctr_buf> 0x<RD_t1_b0_l0> ...          # AccInst PCH 0 계속
...
ST 0x<hsnu_ctr_buf> 0x<RD_t15_b2_l15> ...        # AccInst PCH 7
ST 0x<hsnu_ctr_reg> 0x<start>                     # NDP Start (Phase 1-C)
WAIT_NDP                                           # Phase 2
LD 0x<ch0_pch0_bg0_bk3_row_col0>                   # Result Read: PCH0 table0 (Phase 3)
LD 0x<ch0_pch0_bg0_bk3_row_col1>                   # (NDP Data Memory: BG=0~3, BK=3)
...
LD 0x<ch1_pch3_bg3_bk3_row_col7>                   # PCH7 last table result

# ============ Tile 1 (batch 3~5) ============
ST 0x<ndp_ins_mem>  0x<LOAD> 0x<ADD> ...       # Inst_Slot
ST 0x<hsnu_ctr_buf> 0x<RD_t0_b3_l0> ...          # AccInst (다른 Zipf indices)
...
ST 0x<hsnu_ctr_reg> 0x<start>
WAIT_NDP
LD 0x<vma_pch0_b3_t0>
...

# ============ Tile 5 (batch 15) ============
...
WAIT_NDP
LD 0x<vma_pch0_b15_t0>
...
```

### 11.3 AsyncDIMM SLS Trace (`sls_asyncdimm()`)

**Trace 생성 pseudo-code**:

```python
def sls_asyncdimm(f, sls_config_name):
    config = sls_config_list[sls_config_name]
    B, L = config["B"], config["L"]
    T = SLS_NUM_TABLES
    tables_per_rank = 16  # per (ch, rk) pair

    indices = sls_generate_zipf_indices(B, L, T, N, alpha, seed=42)

    batch_tile, num_launches = sls_calc_tiling(B, L, tables_per_rank)

    for tile_idx in range(num_launches):
        batch_start = tile_idx * batch_tile
        batch_end = min(batch_start + batch_tile, B)

        # ============================================
        # Phase 1-A: NMAInst write (per rank)
        # ============================================
        for ch in range(NUM_CHANNEL):
            for rk in range(NUM_RANK):
                nma_inst_list = []
                tables_on_rank = get_tables_for_rank(ch, rk)  # 16 tables

                for b in range(batch_start, batch_end):
                    for t_global in tables_on_rank:
                        bg = (t_global // 8) % 8
                        bk = (t_global // 64) % 4
                        # First lookup: LOAD
                        entry = indices[t_global][b][0]
                        row, col = sls_entry_to_row_col(entry)
                        nma_inst_list.append(
                            nma_inst(LOAD, opsize=7, bg, bk, row, col, id=0))
                        # Subsequent lookups: ADD
                        for l in range(1, L):
                            entry = indices[t_global][b][l]
                            row, col = sls_entry_to_row_col(entry)
                            nma_inst_list.append(
                                nma_inst(ADD, opsize=7, bg, bk, row, col, id=0))
                        nma_inst_list.append(nma_inst(BARRIER, ...))

                nma_inst_list.append(nma_inst(EXIT, ...))
                dump_asyncdimm_nma_inst(f, ch, rk, nma_inst_list)

        # ============================================
        # Phase 1-B: NMA Start (all ranks)
        # ============================================
        asyncdimm_start_nma(f)

        # ============================================
        # Phase 2: WAIT_NDP (NMA 완료 대기)
        # ============================================
        write_wait_ndp(f)

        # ============================================
        # Phase 3: Result Read (host reads NMA Data Buffer)
        # ============================================
        for ch in range(NUM_CHANNEL):
            for rk in range(NUM_RANK):
                tables_on_rank = get_tables_for_rank(ch, rk)
                for b in range(batch_start, batch_end):
                    for t_global in tables_on_rank:
                        for c in range(SLS_COLS_PER_VECTOR):
                            addr = encode_asyncdimm_address(
                                ch, rk, ASYNCDIMM_NMA_BUF_BG,
                                ASYNCDIMM_NMA_BUF_BK, vma_row, c)
                            write_normal_trace(f, 'LD', addr)
```

**생성되는 trace 구조**:

```
# ============ Tile 0 (batch 0~2) ============
ST 0x<nma_buf_ch0_rk0> 0x<LOAD_t0_b0_l0> ...     # NMAInst CH0 RK0 (Phase 1-A)
ST 0x<nma_buf_ch0_rk0> 0x<ADD_t0_b0_l1> ...
...
ST 0x<nma_buf_ch1_rk3> 0x<EXIT> ...               # NMAInst CH1 RK3
ST 0x<nma_ctrl>         0x<start>                   # NMA Start (Phase 1-B)
WAIT_NDP                                             # Phase 2
LD 0x<vma_ch0_rk0_b0_t0>                            # Result Read (Phase 3)
LD 0x<vma_ch0_rk0_b0_t0>
...
LD 0x<vma_ch1_rk3_b2_t127>

# ============ Tile 1 (batch 3~5) ============
ST 0x<nma_buf_ch0_rk0> 0x<LOAD_t0_b3_l0> ...     # 다른 Zipf indices
...
ST 0x<nma_ctrl>         0x<start>
WAIT_NDP
LD 0x<vma_ch0_rk0_b3_t0>
...
```

### 11.4 Trace 크기 예측

**DBX-DIMM** (trace lines per config):

| Config | Tile 수 | Per-tile lines | Total lines |
|--------|--------|----------------|-------------|
| | | Inst ST + AccInst ST + NDP Start + WAIT + Result LD | |
| **SLS-S** | 1 | ~35 + ~34 + 1 + 1 + 128 = ~199 | **~199** |
| **SLS-M** | 6 | ~35 + ~102 + 1 + 1 + 384 = ~523 | **~3,138** |
| **SLS-L** | 128 | ~35 + ~128 + 1 + 1 + 128 = ~293 | **~37,504** |

※ AccInst ST: 8 descriptors per ST line. Result LD: tables × batches × 8 cols per vector.

**AsyncDIMM** (유사한 규모, NMAInst packing 방식만 다름).

### 11.5 SLS-L Lookup Tiling 특수 처리

SLS-L (L=64)에서 단일 batch도 instruction limit 초과 시, **lookup을 분할**한다:

```
Tile 구조 (SLS-L, batch b=0):
  Tile 0: lookups 0~59 (60 lookups × 17 descs = 1,020)
    Phase 1: LOAD(l=0) + ADD(l=1..59) per table → NDP Start
    WAIT_NDP
    (중간 결과는 Data Memory에 유지 — host read 필요 없음)

  Tile 1: lookups 60~63 (4 lookups × 17 descs = 68)
    Phase 1: ADD(l=60..63) per table → NDP Start
    WAIT_NDP
    Phase 3: Result Read (최종 누적 결과)
```

**주의**: Lookup tiling 시 중간 tile은 result read 없이 바로 다음 tile로 진행.
Data Memory에 부분 합산 결과가 유지되므로, 다음 tile의 ADD가 이어서 누적.
마지막 tile에서만 Result Read 수행.

이 경우 trace 구조:

```
# Batch 0, Lookup Tile 0 (l=0~59)
ST 0x<inst> ...                  # LOAD + ADD×59 per table
ST 0x<ctrl> ...                  # NDP Start
WAIT_NDP                          # 부분 reduction 완료 대기
                                  # (Result Read 없음 — Data Memory에 부분 합산 유지)

# Batch 0, Lookup Tile 1 (l=60~63)
ST 0x<inst> ...                  # ADD×4 per table (이전 Data Memory에 계속 누적)
ST 0x<ctrl> ...                  # NDP Start
WAIT_NDP                          # 최종 reduction 완료
LD 0x<vma> ...                   # Result Read (최종 결과)

# Batch 1, Lookup Tile 0 (l=0~59)
...
```
