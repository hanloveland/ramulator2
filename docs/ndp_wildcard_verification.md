# NDPInst Wildcard 상세 정의, Flow 분석 및 구현 검증

---

## 1. Wildcard 정의

### 1.1 목적

SLS 워크로드에서 intra-table bank interleaving 시, AccInst의 bg/bk가 entry-dependent
random이 된다. NDPInst의 기존 3-field matching `(id, bg, bk)`에서는 bg가 매번 달라지므로
Inst_Slot LOOP이 불가. **Wildcard는 bg/bk를 무시하고 id만으로 매칭**하여 이 문제를 해결.

### 1.2 Encoding

Inst_Slot 64-bit의 **bit[42]**에 독립 1-bit wildcard flag:

```
[63:58] opcode (6b)  [57:51] opsize (7b)  [50:48] id (3b)
[47:45] bg (3b)      [44:43] bk (2b)
[42]    wildcard (1b)  ← 0=exact 3-field, 1=id-only matching
[41:16] reserved (26b)
[15:6]  loop_cnt (10b)  [5:0] jump_pc (6b)
```

- **bit[42]=0**: 기존 동작 — `(id, bg, bk)` 3-field exact matching
- **bit[42]=1**: wildcard — `id`만으로 매칭, bg/bk 무시

### 1.3 매칭 규칙

```
DDR Command 도착 시 (NDP_DRAM_RD / NDP_DRAM_WR):
  DDR_CMD carries: ndp_id, addr[BG], addr[BK]

ndp_inst_slot_per_pch 큐를 선형 탐색:
  IF slot[i].id == DDR_CMD.ndp_id AND
     (slot[i].wildcard == true  OR
      (slot[i].bg == DDR_CMD.addr[BG] AND slot[i].bk == DDR_CMD.addr[BK]))
  THEN → MATCH (first match wins)
```

---

## 2. Full Data Flow: AccInst → DDR Command → NDPInst Matching

### Stage 1: AccInst Encoding (Trace Generator)

```
acc_inst(RD, opsize=7, ch, pch, bg=3, bk=0, row=random, col, id=0, mode=0)
                                                              ↑ id=0 at bits [13:11]
```
파일: `ndp_workload_trace_generator.py:646-659`

### Stage 2: AccInst Write → HSNC desc_store

```
Host ST → magic-path (bg=6, bk=3, row=65535)
→ desc_store[dimm][pch][col][idx] = 64-bit AccInst (id at [13:11])
→ pch_lvl_inst_buf (col < 8)
```
파일: `ndp_DRAM_system.cpp:send_ndp_ctrl()` lines 1115-1150

### Stage 3: PC Fetch → decode_acc_inst()

```
64-bit AccInst → decode_acc_inst():
  id = (inst >> 11) & 0x7    → AccInst_Slot.id = 0
  bg = (inst >> 41) & 0x7    → AccInst_Slot.bg = 3
  bk = (inst >> 39) & 0x3    → AccInst_Slot.bk = 0
  row = (inst >> 21) & 0x3FFFF → (Undirect mode 처리 후) AccInst_Slot.row
```
파일: `ndp_DRAM_system.cpp:decode_acc_inst()` lines 1355-1416

### Stage 4: AccInst_Slot → DRAM Request

```
send_ndp_req_to_mc():
  Request.ndp_id       = AccInst_Slot.id = 0
  Request.addr_vec[BG] = AccInst_Slot.bg = 3
  Request.addr_vec[BK] = AccInst_Slot.bk = 0
  Request.addr_vec[ROW] = AccInst_Slot.row
  Request.is_ndp_req   = true
```
파일: `ndp_DRAM_system.cpp:send_ndp_req_to_mc()` lines 1423-1487

### Stage 5: DRAM MC → issue_ndp_command()

```
ndp_dram_controller: issue_ndp_command(command, addr_vec, thread_id=Request.ndp_id, payload)
→ DDR5-pCH: pipe_ndp_id_per_pch[pch].push_back(thread_id=0)
            pipe_ndp_addr_per_pch[pch].push_back(addr_vec)  // bg=3, bk=0
```
파일: `DDR5-pCH.cpp:issue_ndp_command()` lines 1262-1287

### Stage 6: BCOM Pipeline (10 cycles)

```
pipe_ndp_latency-- per cycle
→ latency == 0:
  ndp_id_per_pch[pch]   = pipe_ndp_id_per_pch[0]   = 0
  ndp_addr_per_pch[pch] = pipe_ndp_addr_per_pch[0]  = {bg=3, bk=0, ...}
  ndp_cmd_per_pch[pch]  = NDP_DRAM_RD
```
파일: `DDR5-pCH.cpp` lines 1160-1190

### Stage 7: NDPInst Fetch → decoding_inst() (별도 경로)

```
NDPInst (trace generator에서 미리 instruction memory에 write됨):
  inst(LOAD, opsize=7, id=0, bg=0, bk=0, 0, 0, 0, wildcard=1)
  → 64-bit: opcode=LOAD, opsize=7, id=0, bg=0, bk=0, bit[42]=1

decoding_inst():
  opcode = (inst >> 58) & 0x3f
  id     = (inst >> 48) & 0x7    = 0
  bg     = (inst >> 45) & 0x7    = 0
  bk     = (inst >> 43) & 0x3    = 0
  wc     = (inst >> 42) & 0x1    = 1 (wildcard!)
  → Inst_Slot(true, LOAD, 7, 0, 0, 0, true, 0, 0)
  → pushed to ndp_inst_slot_per_pch[pch]
```
파일: `DDR5-pCH.cpp:decoding_inst()` lines 1607-1633

### Stage 8: NDP_DRAM_RD → Matching

```
ndp_id_per_pch[pch] = 0                    (from DDR Command)
ndp_addr_per_pch[pch][BG] = 3              (from DDR Command)
ndp_addr_per_pch[pch][BK] = 0              (from DDR Command)

ndp_inst_slot_per_pch[pch][0]:
  id=0, bg=0, bk=0, wildcard=true

매칭 조건:
  slot.id(0) == ndp_id(0) → TRUE
  slot.wildcard(true) → TRUE → bg/bk 비교 생략

결과: MATCH at index 0
  → slot.cnt++ (or slot 제거 if cnt==opsize)
```
파일: `DDR5-pCH.cpp` lines 1002-1010

---

## 3. Case 분석

### Case 1: Wildcard + 동일 id, 다른 bg (정상 SLS 패턴)

```
Inst_Slot queue: [{id=0, wildcard=1, opsize=7, cnt=0}]

DDR RD #1: id=0, bg=3, bk=0  → match (wildcard, id=0) → cnt=1
DDR RD #2: id=0, bg=5, bk=1  → match (wildcard, id=0) → cnt=2
DDR RD #3: id=0, bg=1, bk=0  → match (wildcard, id=0) → cnt=3
...
DDR RD #8: id=0, bg=7, bk=1  → match (wildcard, id=0) → cnt=7 == opsize → slot 제거
```
**결과**: bg가 매번 달라도 id=0 wildcard로 모두 매칭. ✅

### Case 2: Exact mode 기존 동작 (COPY, AXPY 등)

```
Inst_Slot queue: [{id=0, bg=2, bk=3, wildcard=0, opsize=127, cnt=0}]

DDR RD: id=0, bg=2, bk=3  → exact match (id=0, bg=2, bk=3) → cnt++
DDR RD: id=0, bg=5, bk=3  → NO match (bg mismatch: 2≠5)
DDR RD: id=0, bg=2, bk=3  → exact match → cnt++
```
**결과**: bit[42]=0이므로 기존 3-field exact matching 그대로. ✅

### Case 3: Wildcard와 Exact 혼재 (동일 id, 큐 순서)

```
Inst_Slot queue:
  [0]: {id=0, bg=2, bk=3, wildcard=0}  (exact)
  [1]: {id=0, bg=0, bk=0, wildcard=1}  (wildcard)

DDR RD: id=0, bg=2, bk=3
  → [0] exact: id=0✅, bg=2✅, bk=3✅ → MATCH → first match wins
  → [1] never evaluated
```

```
DDR RD: id=0, bg=5, bk=1
  → [0] exact: id=0✅, bg=2≠5 → NO match
  → [1] wildcard: id=0✅, wildcard=true → MATCH
```
**결과**: exact가 먼저 있으면 exact 우선. exact 불일치 시 wildcard fallback. ✅

### Case 4: Wildcard가 Exact 앞에 있는 경우 (주의!)

```
Inst_Slot queue:
  [0]: {id=0, wildcard=1}  (wildcard)
  [1]: {id=0, bg=2, bk=3, wildcard=0}  (exact)

DDR RD: id=0, bg=2, bk=3
  → [0] wildcard: id=0✅, wildcard=true → MATCH (bg=2, bk=3이어도 wildcard가 먼저 잡음)
  → [1] never evaluated
```
**주의**: Wildcard Inst_Slot이 먼저 큐에 있으면 항상 해당 id의 모든 RD를 잡음.
**SLS에서는 문제 없음**: SLS는 동일 id에 wildcard만 사용 (exact와 혼재 안 함).
**일반적으로**: 동일 id에 wildcard와 exact를 혼용하지 않도록 프로그래밍 필요.

### Case 5: 다른 id는 간섭 없음

```
Inst_Slot queue:
  [0]: {id=0, wildcard=1}
  [1]: {id=1, wildcard=0, bg=5, bk=2}

DDR RD: id=1, bg=5, bk=2
  → [0]: id=0 ≠ id=1 → NO match (wildcard이지만 id 불일치)
  → [1]: id=1✅, bg=5✅, bk=2✅ → MATCH
```
**결과**: Wildcard는 id가 다르면 절대 매칭 안 됨. id가 유일한 필수 매칭 키. ✅

### Case 6: cnt/opsize 추적 (wildcard에서도 동일)

```
Inst_Slot: {id=0, wildcard=1, opsize=7, cnt=0}

DDR RD (id=0, bg=3) → cnt=1
DDR RD (id=0, bg=5) → cnt=2
...
DDR RD (id=0, bg=1) → cnt=7 == opsize → slot 제거

다음 DDR RD (id=0, bg=4) → 다음 Inst_Slot이 큐에 있어야 함 (없으면 error)
```
**결과**: opsize 도달 시 정확히 제거. 다음 LOAD/ADD가 큐에 있어야 연속 매칭. ✅

### Case 7: LOOP 명령어와 wildcard (비간섭)

```
ins_mem: [LOAD(id=0,wc=1), ADD(id=0,wc=1), BARRIER, LOOP(id=0,cnt=15,pc=0), EXIT]

LOOP 명령어:
  - ndp_inst_slot 큐에 push되지 않음 (LOOP는 제어 명령)
  - loop_cnt_per_pch[pch*8 + id]로 직접 처리
  - wildcard 필드 존재하지만 매칭에 사용되지 않음 (bit[42]는 LOOP에서 무의미)
```
**결과**: LOOP은 matching 큐와 무관. wildcard와 비간섭. ✅

---

## 4. 구현 코드 검증 (파일별)

### 4.1 request.h — Inst_Slot struct

**기대**: `wildcard` bool 필드, 생성자에 `_wildcard` 파라미터

```cpp
// 확인 대상:
struct Inst_Slot {
  bool wildcard = false;  // bit[42]: 1=id-only, 0=exact 3-field
  // 생성자: (valid, opcode, opsize, id, bg, bk, wildcard, loop, pc)
};
```

### 4.2 DDR5-pCH.cpp — decoding_inst()

**기대**: bit[42] 추출 → Inst_Slot.wildcard

```cpp
// 확인 대상:
bool wc = (inst >> 42) & 0x1;
return Inst_Slot(true, opcode, opsize, id, bg, bk, wc, loop, pc);
```

### 4.3 DDR5-pCH.cpp — NDP_DRAM_RD matching

**기대**: `slot[i].wildcard ||` 조건 추가

```cpp
// 확인 대상 (~line 1003):
if(slot[i].id == ndp_id &&
   (slot[i].wildcard ||
    (slot[i].bg == addr[BG] && slot[i].bk == addr[BK])))
```

### 4.4 DDR5-pCH.cpp — NDP_DRAM_WR matching

**기대**: RD와 동일한 wildcard 조건

```cpp
// 확인 대상 (~line 1093):
if(slot[i].id == ndp_id &&
   (slot[i].wildcard ||
    (slot[i].bg == addr[BG] && slot[i].bk == addr[BK])))
```

### 4.5 ndp_workload_trace_generator.py — inst()

**기대**: `wildcard=` 파라미터, bit[42] 설정

```python
# 확인 대상:
def inst(opcode, opsize, id, bg, bk, op1, op2, op3, wildcard=0):
    inst_64bit |= (wildcard & 0x1) << 42
```

---

## 5. 하위 호환성

기존 워크로드(COPY, AXPY, DOT, GEMV)에서:
- `inst()` 호출 시 `wildcard` 미지정 → default=0 → bit[42]=0
- ins_mem의 기존 64-bit 값에서 bit[42]는 reserved=0이었음
- `decoding_inst()`에서 `(inst >> 42) & 0x1` = 0 → `wildcard=false`
- 매칭 로직: `wildcard=false` → 기존 3-field exact matching 동작

**100% 하위 호환**. 기존 trace 파일 재생성 불필요.

---

## 6. Wildcard 동일 ID 제약 및 Collision Detection

### 6.1 문제: 동일 id wildcard 동시 존재 시 Mis-Match

MC→NDP 경로에서 **bank 간 DRAM command 순서가 보장되지 않음**.
Wildcard Inst_Slot이 동일 id로 2개 이상 큐에 동시 존재하면,
어떤 DRAM RD가 어떤 Inst_Slot에 대한 것인지 구분 불가:

```
ndp_inst_slot queue:
  [0]: {id=0, wildcard=1, opcode=LOAD, opsize=7, cnt=3}  ← 아직 완료 안 됨
  [1]: {id=0, wildcard=1, opcode=ADD,  opsize=7, cnt=0}  ← 방금 fetch됨

DDR RD 도착: id=0, bg=5
  → [0] LOAD 매칭 (first-match-wins)
  → 하지만 실제로는 ADD용 DRAM bank에서 온 RD일 수 있음!
  → LOAD의 cnt가 잘못 증가 → 이후 모든 매칭이 밀림 → 정합성 붕괴
```

### 6.2 규칙: 동일 id wildcard는 큐에 동시 1개만

**규칙**: wildcard Inst_Slot은 큐에서 동일 id가 **최대 1개만** 존재해야 함.
BARRIER로 이전 wildcard 명령이 완료(slot 제거)된 후 다음 명령을 fetch.

```
SLS 올바른 패턴:
  LOAD(id=0, wc=1)  → queue: [LOAD(id=0)]
  BARRIER            → queue empty 대기
  ADD(id=0, wc=1)   → queue: [ADD(id=0)]  ← LOAD 이미 제거됨
  BARRIER            → queue empty 대기
  ADD(id=0, wc=1)   → queue: [ADD(id=0)]
  BARRIER
  ...
```

### 6.3 Debug Collision Detection (구현 완료)

`DDR5-pCH.cpp`의 `ndp_inst_slot_per_pch.push_back()` 직전에 검사 추가:

```cpp
// push_back 직전 (line ~679, ~807):
if (inst.wildcard) {
    for (int k = 0; k < ndp_inst_slot_per_pch[pch_idx].size(); k++) {
        if (ndp_inst_slot_per_pch[pch_idx][k].wildcard &&
            ndp_inst_slot_per_pch[pch_idx][k].id == inst.id) {
            throw std::runtime_error(
                "Wildcard Inst_Slot same-id collision! Use BARRIER to serialize.");
        }
    }
}
```

- **두 곳 모두 적용**: run 상태 push_back (L679), self_exec 상태 push_back (L807)
- **검사 조건**: 새로 삽입할 inst가 wildcard이고, 큐에 이미 같은 id의 wildcard가 있으면 error
- **exact (wildcard=0) 명령은 검사 안 함**: 기존 워크로드에 영향 없음

### 6.4 SLS Inst_Slot 영향

BARRIER 삽입으로 SLS Inst_Slot 수 변화:

```
기존 (BARRIER 없는 wildcard):
  LOAD(id=0,wc=1) → ADD(id=0,wc=1) × (L-1) → BARRIER
  = L + 1 per table

수정 (매 명령 후 BARRIER):
  LOAD(id=0,wc=1) → BARRIER → ADD(id=0,wc=1) → BARRIER → ... → ADD → BARRIER
  = 2L per table (명령 L개 + BARRIER L개)
```

| Config | Tables/PCH | 기존 (L+1) | 수정 (2L) | 1024 limit |
|--------|-----------|-----------|----------|------------|
| SLS-S/M (L=16) | 16 | 16×17+2=274 | 16×32+2=514 | ✅ |
| SLS-L (L=64) | 16 | 16×65+2=1042 | 16×128+2=2050 | ❌ (2×초과) |

SLS-L에서는 table/lookup tiling이 더 필요해지지만, 정합성 보장이 우선.
