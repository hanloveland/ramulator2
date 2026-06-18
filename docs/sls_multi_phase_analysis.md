# SLS Multi-Phase Execution 분석

SLS-M/L 워크로드가 NDP instruction memory(1024)를 초과하므로 **multiple NDP launch**가
필요하고, 각 launch 후 host가 결과를 read해야 한다. 현재 시스템의 multi-phase 지원
현황과 필요한 확장을 검토한다.

---

## 1. 현재 시스템의 Phase 지원 현황

### 1.1 지원되는 것

| 기능 | 지원 여부 | 구현 위치 |
|------|----------|----------|
| NDP launch → DONE → IDLE cycle | ✅ | NMA state machine |
| Re-launch after IDLE | ✅ | `asyncdimm_system.cpp:793` (trace repeat) |
| NDP DONE 감지 | ✅ | `is_nma_complete()`, `is_nma_idle()` |
| Mode transition HOST→NMA→HOST | ✅ | `tick_mode_transitions()` 7-state SM |
| Timestamp-based trace ordering | ✅ | `try_issue_trace_requests()` |
| MSHR-based backpressure | ✅ | `m_outstanding_reads.size() < max` |

### 1.2 지원되지 않는 것

| 기능 | 현재 상태 | 문제 |
|------|----------|------|
| **다른 프로그램으로 re-launch** | ❌ trace repeat만 지원 (동일 trace 반복) | SLS tiling은 tile마다 다른 AccInst/NMAInst 필요 |
| **WAIT 명령어** | ❌ Trace format은 LD/ST만 | Host trace가 NDP 완료를 기다릴 방법 없음 |
| **NDP 결과 host read** | ❌ D2PA/RT 경로는 Concurrent mode용 | Standalone NDP 후 VMA read 경로 미구현 |
| **Phase 간 synchronization** | ❌ 암묵적(timestamp)만 | 정확한 cycle을 사전에 알 수 없음 |

### 1.3 핵심 Gap

```
현재 trace 모델:

  [NMAInst Write] [NMAInst Write] ... [Ctrl-Reg Write] → NDP 실행 → DONE
  ────────── 하나의 연속 trace ──────────

SLS에 필요한 모델:

  [Tile 0 NMAInst] [Ctrl-Reg] → NDP → DONE → [Result Read] →
  [Tile 1 NMAInst] [Ctrl-Reg] → NDP → DONE → [Result Read] →
  ...
  ──── Phase 1 ────  ── Phase 2 ──  ── Phase 3 ──  (반복)
```

**문제**: 현재 trace는 선형 스트림이므로, "NDP DONE을 기다린 후 다음 phase 시작"을
표현할 방법이 없다. Timestamp으로 대충 맞출 수는 있지만, NDP 실행 시간은
Zipf 분포 + DRAM timing에 따라 가변적이므로 사전에 정확한 timestamp을 알 수 없다.

---

## 2. SLS에 필요한 Phase 모델

### 2.1 Phase 정의

```
Per Tile:
  Phase 1: NDP Program Write
    - Host writes NMAInst/AccInst to instruction buffer (magic-path ST)
    - Host writes ctrl-reg to trigger NDP start
    - Trace: ST 명령어 시퀀스

  Phase 2: Wait NDP Done
    - NDP Unit이 V_RED reduction 수행 중
    - Host는 새로운 요청 발행하지 않고 대기
    - 조건: 모든 NMA MC가 NMA_IDLE 도달

  Phase 3: Result Read
    - Host가 NDP Unit VMA buffer에서 reduced vector를 read
    - DBX-DIMM: D2PA path (NDP data memory read)
    - AsyncDIMM: RT mechanism 또는 direct VMA read
    - Trace: LD 명령어 시퀀스

  Phase 4: (Optional) Host-side merge
    - SLS-L table tiling 시, 부분 reduction 결과를 host에서 합산
    - 순수 host computation (DRAM 접근 없음, 시뮬레이터에서 무시 가능)
```

### 2.2 Full SLS Execution Flow (SLS-M 예시)

```
SLS-M: B=16, L=16, T=128, 16 tables/unit, batch_tile=3

Tile 0 (batch 0~2):
  Phase 1: Write 816 NMAInst + ctrl-reg  → NDP start
  Phase 2: Wait NDP DONE (V_RED × 3 batches × 16 tables × 16 lookups)
  Phase 3: Read 3×16 = 48 result vectors (48 × 512B = 24KB)

Tile 1 (batch 3~5):
  Phase 1: Write 816 NMAInst + ctrl-reg  → NDP start
  Phase 2: Wait NDP DONE
  Phase 3: Read 48 result vectors

...

Tile 5 (batch 15):
  Phase 1: Write 272 NMAInst + ctrl-reg  → NDP start
  Phase 2: Wait NDP DONE
  Phase 3: Read 16 result vectors

Total: 6 tiles × 3 phases = 18 phases
```

---

## 3. 설계: `WAIT_NDP` Trace 명령어 추가

### 3.1 Trace Format 확장

기존 `LD`/`ST`와 동일한 레벨의 **새 trace 명령어**를 추가한다.
특수 주소 hack이 아닌 명시적 명령어이므로 가독성이 높고 주소 충돌이 없다.

```
기존:
  LD 0x<addr>                                    # Host DRAM read
  ST 0x<addr> [0x<p0> ... 0x<p7>]               # Host DRAM write

추가:
  WAIT_NDP                                        # NDP/NMA 완료까지 trace 발행 중단
```

**장점**:
- 명시적 의미 전달 (magic address 해석 불필요)
- 주소 충돌 위험 없음
- 불필요한 Request 생성 없음 (LD/ST와 달리 memory access 발생하지 않음)
- Trace 파일 가독성 유지

### 3.2 `WAIT_NDP` 동작 정의

```
WAIT_NDP가 trace에서 만나면 (Two-Phase):
  Phase 1 (Armed): NDP가 시작될 때까지 대기
     - is_ndp_done == true (아직 IDLE) → break (다음 cycle 재시도)
     - is_ndp_done == false (NDP 시작됨) → armed = true, Phase 2로

  Phase 2 (Completion): NDP가 완료될 때까지 대기
     - is_ndp_done == false → break (아직 실행 중)
     - is_ndp_done == true && outstanding empty → armed = false, WAIT 소비, 다음 항목

이유: NDP Start ST가 MC pipeline을 통해 NDP Unit에 도달하기까지 수십 cycle 소요.
     WAIT_NDP 도달 시점에 NDP가 아직 시작 안 된 상태(IDLE)일 수 있음.
     Phase 1이 없으면 IDLE을 "완료"로 오판하여 즉시 통과 → 다음 launch의
     Inst_Slot write가 NDP 실행 중에 도착하여 에러 발생.
```

### 3.3 SLS Trace 구조 예시 (AsyncDIMM, SLS-M)

```
# ========== Tile 0 (batch 0~2) ==========

# Phase 1: NDP Program Write
ST 0x<nma_inst_buf> 0x<inst0> ... 0x<inst7>    # NMAInst: LOAD, V_RED...
ST 0x<nma_inst_buf> 0x<inst8> ... 0x<inst15>
...
ST 0x<nma_ctrl_reg> 0x<start_payload>           # NMA Start trigger

# Phase 2: Wait NDP Done
WAIT_NDP

# Phase 3: Result Read
LD 0x<vma_read_addr>                            # Reduced vector col 0
LD 0x<vma_read_addr>                            # Reduced vector col 1
...                                              # 48 vectors × 8 cols = 384 LD

# ========== Tile 1 (batch 3~5) ==========

# Phase 1: NDP Program Write (다음 tile의 다른 NMAInst)
ST 0x<nma_inst_buf> 0x<inst0> ... 0x<inst7>
...
ST 0x<nma_ctrl_reg> 0x<start_payload>

# Phase 2: Wait NDP Done
WAIT_NDP

# Phase 3: Result Read
LD 0x<vma_read_addr>
...
```

### 3.4 SLS Trace 구조 (DBX-DIMM)

DBX-DIMM은 Inst_Slot + AccInst 분리 구조이지만 phase 패턴 동일:

```
# ========== Tile 0 ==========

# Phase 1: Inst_Slot write (DIMM-side program)
ST 0x<ndp_ins_mem_addr> 0x<inst0> ... 0x<inst7>

# Phase 1: AccInst write (per PCH, Direct mode RD descriptors)
ST 0x<hsnu_ctr_buf_addr> 0x<acc0> ... 0x<acc7>
...

# Phase 1: NDP Start
ST 0x<hsnu_ctr_reg_addr> 0x<start_payload>

# Phase 2: Wait NDP Done
WAIT_NDP

# Phase 3: Result Read (host reads NDP Data Memory = VMA)
LD 0x<ndp_dat_mem_addr>
...
```

### 3.5 구현 상세

기존 trace 처리 흐름은 `load_trace()` → `trace_vec` 적재 → `try_issue_requests()`에서
`curr_idx`를 순차 증가시키며 소비하는 구조이다.

`WAIT_NDP`는 이 구조를 **전혀 변경하지 않고**, `trace_vec` 안에 다른 Trace 항목과
동일하게 들어가되, **Request를 생성하지 않고 조건부로 `curr_idx`를 넘기는 것**만 다르다.

#### Trace 구조체 확장

```cpp
// loadstore_ncore_trace.cpp / asyncdimm_system.cpp / ndp_DRAM_system.cpp
struct Trace {
    uint64_t timestamp;
    bool is_write;
    bool is_wait_ndp = false;   // ← 추가
    Addr_t addr;
    std::vector<uint64_t> payload;
};
```

#### load_trace() 파서 확장

LD/ST 파싱 분기 **앞에** WAIT_NDP 토큰 체크 추가:

```cpp
// load_trace() 내, LD/ST 판별 전:
if (tokens[token_offset] == "WAIT_NDP") {
    Trace t{};
    t.is_wait_ndp = true;
    trace_vec.push_back(t);
    continue;   // addr, payload 파싱 불필요
}

// 기존 LD/ST 파싱 (변경 없음)
if (tokens[token_offset] == "LD") { ... }
else if (tokens[token_offset] == "ST") { ... }
```

#### try_issue_requests() 수정

Frontend(loadstore_ncore_trace.cpp)의 while loop 내부:

```cpp
while (core->curr_idx < core->trace.size() && ...) {
    const Trace& t = core->trace[core->curr_idx];

    // WAIT_NDP: NDP 완료 + outstanding drain까지 block
    if (t.is_wait_ndp) {
        if (!core->is_ndp_done || !core->outstanding_reads.empty())
            break;              // 조건 미충족 → 다음 cycle 재시도
        core->curr_idx++;       // 조건 충족 → WAIT 소비, 다음 항목으로
        continue;
    }

    // 기존 LD/ST 처리 (변경 없음)
    if (t.timestamp > m_current_cycle) break;
    Request req = Request(t.addr, ...);
    ...
}
```

- `is_ndp_done`은 이미 매 `tick()`마다 갱신됨 (`loadstore_ncore_trace.cpp:159`)
- `outstanding_reads.empty()` 체크로 이전 phase의 모든 read 완료 보장
- Request 생성 없음, DRAM 접근 없음 — 순수한 synchronization barrier

#### System trace (asyncdimm_system.cpp / ndp_DRAM_system.cpp) 동일 패턴

```cpp
void try_issue_trace_requests() {
    while (m_curr_trace_idx < m_trace.size() && ...) {
        const Trace& t = m_trace[m_curr_trace_idx];

        if (t.is_wait_ndp) {
            if (!all_nma_idle() || !all_ranks_host_mode()
                || !m_outstanding_reads.empty())
                return;         // 조건 미충족 → 다음 cycle
            m_curr_trace_idx++;
            continue;
        }

        // 기존 LD/ST 발행 (변경 없음)
        ...
    }
}
```

---

## 4. Result Read 경로

### 4.1 DBX-DIMM: NDP Data Memory Read

NDP Unit의 VMA(Vector Memory Array)는 BG 0~3, BK=3에 매핑:
```
NDP_DAT0_MEM_BG = 3, BK = 3  (BG0~BG3 범위)
```

Host가 이 주소로 LD 발행 → HSNC가 intercept → VMA buffer 데이터 반환:
```python
addr = encode_address(ch, pch, rank=0,
                      bg=NDP_DAT0_MEM_BG + table_bg_offset,
                      bk=NDP_DAT0_MEM_BK,
                      row=result_row, col=col)
```

### 4.2 AsyncDIMM: Direct VMA Read

NMA_DONE 후 HOST_MODE 복귀 시 VMA 내용 유지.
Host가 NMA data memory 주소로 LD 발행 → NMA MC가 VMA에서 응답:
```python
addr = encode_asyncdimm_address(ch, rank,
                                 bg=ASYNCDIMM_NMA_BUF_BG,
                                 bk=ASYNCDIMM_NMA_BUF_BK,
                                 row=vma_row, col=col)
```

---

## 5. 요약: 필요한 변경 사항

### 5.1 Trace Generator (`ndp_workload_trace_generator.py`)

| 항목 | 변경 |
|------|------|
| `write_wait_ndp()` 함수 | `f.write("WAIT_NDP\n")` 헬퍼 |
| `sls_pch()` | Tile loop: AccInst → NDP Start → WAIT_NDP → Result LD 반복 |
| `sls_asyncdimm()` | Tile loop: NMAInst → NMA Start → WAIT_NDP → Result LD 반복 |

### 5.2 System (`asyncdimm_system.cpp`, `ndp_DRAM_system.cpp`)

| 항목 | 변경 |
|------|------|
| `Trace` struct | `bool is_wait_ndp` 필드 추가 |
| `load_trace()` | `"WAIT_NDP"` 토큰 파싱 추가 |
| `try_issue_trace_requests()` | `is_wait_ndp` 시 NDP IDLE + HOST_MODE + MSHR empty 조건 polling |

### 5.3 변경 불필요

| 항목 | 이유 |
|------|------|
| `request.h` | WAIT_NDP는 Request가 아님 (memory access 없음) |
| Frontend (`loadstore_ncore_trace.cpp`) | NDP trace는 system `load_trace()`에서 처리 |
| NMA/NDP controller | Phase 인식 불필요 (기존 lifecycle 그대로) |
| Host controller | 변경 없음 |
| DRAM model | 변경 없음 |
