# DBX-DIMM Oracle 스케줄러 설계 (리뷰어 #8 대응)

> 평가 컨트롤러: DBX (`ndpDRAMCtrl`, `ndp_dram_*`). 평가 범위: **HOST-ONLY** (NDP throttle / concurrent 전면 배제).
> 본 문서는 분석/설계 산출물이며, **구현은 사용자 승인 후** 진행한다.

---

## 0. 요약 (Executive Summary)

리뷰어 #8은 본 논문 §8의 host-only gap(DBX-DIMM이 conventional DIMM 대비 host 접근에서 남기는 잔여 성능차, DDR5-4800에서 3~14%, data-rate sweep에서 6~24%→2~11%)이 **약한 메모리 스케줄러 탓일 가능성**을 제기한다. 즉 "더 똑똑한 스케줄러를 쓰면 이 gap이 사라지는 것 아니냐"는 의심이다.

본 설계의 핵심 주장은 다음과 같다.

- **이 gap의 본질은 4:1 직렬화에서 비롯된 구조적(structural) latency floor**이며, 어떤 스케줄러로도 제거할 수 없다. 코드 상수로 직접 실증된다: host 접근 1건당 narrow(host slice) IO가 `+=32`tCK, wide(MDQ) IO가 `+=8`tCK 점유(`ndp_dram_controller.cpp:1486-1500`) → MDQ가 transfer window의 24/32 = **3/4 동안 idle**.
- 이 0.75 idle 중 **일부만 회복 가능**(스케줄러가 빈 window를 다른 BPC/refresh-idle 작업으로 충전), **나머지(critical-path 직렬화 증분 ≈ 3·T_burst)는 회복 불가능**하다.
- 이를 증명하기 위해 **이상화 단계 스윕**(O1 baseline → O2 Aggressive 실현가능 → O3 Oracle 비인과 ceiling → O_full zero-serialization 천장)을 설계한다. 각 인접 변이의 weighted-speedup 차분으로 능력별 한계효용을 분리하고, O_full에서도 남는 gap이 곧 회복 불가능한 floor임을 보인다.

설계 철학은 3안 통합형이다: (1) **골격 = 이상화 단계 스윕**(직교 능력을 하나씩 켜며 한계효용 측정), (2) **구현 = 최소침습 단일 스케줄러 + 독립 bool 토글**(모두 false면 현행 `NDPFRFCFS`와 회귀 동등 → "약한 스케줄러가 아니다"의 코드적 근거), (3) **천장 = 전역 오프라인 two-pass ILP/그리디**(비인과성 명시 + R1 closed-form을 SC1 자동 assert).

결정적 코드 정정: 세 하위 설계안이 모두 부분적으로 틀렸다 — 스케줄러의 refresh-path 메서드(`get_best_request_refresh_ch` 등, `ndp_dram_scheduler.cpp:346-362`)는 **전부 STUB**(`return buffer.end()`)다. 따라서 idle-fill(O3 능력)의 실제 구현 지점은 스케줄러 stub이 아니라 **컨트롤러 `DRAM_REF` 분기**(`ndp_dram_controller.cpp:2308, 2406`)다. 이것이 최종 설계의 핵심 차별점이다.

---

## 1. 리뷰어 요구사항 분석

두 독립 해석(A: 메커니즘·floor 분해 중심, B: 정량·비교축 중심)을 교차비교한 결과 **본질적으로 합의**에 도달했으며, 실질적 상충은 (i) 상한 식 분모 표기, (ii) data-rate sweep 범위 두 가지뿐이고 모두 통합 가능했다.

### 1.1 합의 / 상충 정리

| 항목 | 해석 A | 해석 B | 최종 판정 |
|---|---|---|---|
| 상한 식 | `Δ = 3·t_burst / T_access` | `3·T_burst/(T_row+4·T_burst)`, streaming 한계 0.75 수렴 | **B 분모 채택** (DBX 기준 `4·T_burst` 명시, 더 정밀) |
| 0.75 idle = 회수 예산 상한 | 명시 | 명시 | **합의**, 코드(32 vs 8)로 실증 |
| MLP/overlap-depth 의존 | 정성 서술 | `D`의 함수로 정식화 | **B 보강 채택** |
| 스케줄러 비교축 | Baseline / Oracle / Deeper queue (3종) | S0/S1/S2/S3 (4종) | **B 4종 채택**, S0(정규화 분모) 추가가 정량화 필수 |
| 주 metric | host-only per-access latency, gap %p | weighted speedup(S0 정규화) + p50/p95/p99 | **B 채택**, A의 latency-floor 불변성은 p99로 통합 |
| data-rate sweep | 기존 sweep으로 cross-check | 3200/4800/6400/8800 4점 신규 sweep | **통합**: 최소 3200·8800 양끝점 실측 필수, 중간점 권장 |
| Oracle 라벨링 | "비물리적이면 모델 오류" | "physical feasibility 무시 ceiling" | **합의** |
| host-only 한정 | 명시 | 명시 + concurrent는 future work | **합의** |

### 1.2 최종 Step1 요구사항 표

| # | 요구사항 | 유형 | 근거 위치 |
|---|---|---|---|
| R1 | 4:1 직렬화 closed-form 상한: `ΔT_serial/T_access = 3·T_burst/(T_row+4·T_burst)`, streaming 한계 **0.75 수렴** | Text | `narrow:wide = 32:8` (`ndp_dram_controller.cpp:1486-1500`) |
| R2 | overlap-depth `D` 일반화: 노출 페널티 `≈ max(0, ΔT_serial−(D−1)·T_row_gap)`, D=1(irregular) full 노출 | Text | — |
| R3 | 기존 data-rate sweep으로 상한 cross-check (3200:6-24% / 8800:2-11%) | Text | 논문 기존 표 |
| R4 | 4-스케줄러: **S0** Base DDR5 / **S1** 현행 D2PA-aware / **S2** Aggressive / **S3** Oracle | Exp | scheduler 전반 |
| R5 | S2 구현: `check_db_buf_over_th` 임계값 8→상향 + refresh/precharge-idle 우선 + buffered-transfer 우선 발행 | Exp | `ndp_dram_scheduler.cpp:247-249, 63-86, 317` |
| R6 | S3 구현: 미래 host 완전 가시성, 항상 buffered-overlap, idle 100% 충전 — "physical feasibility 무시 ceiling" 라벨 | Exp | `compare_priority()`(`:178`), priority index 추가(`:285`) |
| R7 | 주 metric: WS=Σ(IPC_shared/IPC_alone), S0 정규화. 회복률 = `(WS_S2−WS_S1)/(WS_S0−WS_S1)` 등 | Exp | gem5+Ramulator2 통합 IPC |
| R8 | 보조 metric: host read latency p50/p95/p99 (직렬화는 tail 집중) | Exp | `percentile_from_hist`(`ndp_DRAM_system.cpp:1883,1905-1908`) |
| R9 | causal 증거: `s_narrow_io_busy` vs `s_wide_io_busy_per_pch`, `s_num_refresh_cc_per_pch`, D2PA occupancy | Exp | `ndp_dram_controller.cpp:658-659, 654` |
| R10 | Data-rate sweep: 최소 3200·8800 실측(4800/6400 권장), 4 스케줄러 × 4 워크로드 그룹 | Exp | YAML data-rate config |
| R11 | 워크로드: High(H1-3)/Mid(M1-3)/Low(L1-3)/Mixed(X1-3) 전부. Mixed가 핵심 그룹 | Exp | — |
| R12 | Host-only 한정. 논문에 "concurrent는 NDP가 idle window 소비로 더 작음 — future work" 명기 | 범위 제약 | — |

### 1.3 통합 성공기준 (host-only, gem5+Ramulator2)

| # | 기준 | 정량 목표 |
|---|---|---|
| SC1 | **상한 비초과** | S3/O_full 회복량이 R1 analytical bound(0.75 idle budget)를 **초과하지 않을 것**. 초과 시 모델 오류 |
| SC2 | **streaming(High) 대부분 회복** | High에서 S2·S3가 host gap의 대부분을 닫고 잔여가 latency floor(3·T_burst)로 수렴 |
| SC3 | **irregular/Mixed 비회복 입증** | Mixed(X)에서 S2·S3 모두 회복폭 작음 → floor가 스케줄러 한계 아니라 **구조적**임을 실증 (D=1 full 노출) |
| SC4 | **현행 스케줄러 근접성** | S1이 S3(ceiling) 대비 작은 잔여 gap만 남김 → "약한 스케줄러 탓 아님" (리뷰어 의심 반박) |
| SC5 | **floor 하한 불변성** | 어떤 스케줄러로도 host-only per-access latency가 Base+3·T_burst 이하로 내려가지 않음. p50 거의 불변, p99만 회복 |
| SC6 | **data-rate 일관성** | 8800 잔여 gap < 3200. 절대 회복량은 3200에서 최대 — R1 비율과 동일 추세 |
| SC7 | **causal 증거 정합** | S1→S2→S3로 `s_wide_io_busy`(MDQ) idle 감소가 회복률에 비례, `s_num_refresh_cc` 발행량 증가 동반 |

### 1.4 회복 가능 영역 vs 회복 불가능한 구조적 floor (경계 정의)

코드 상수 `narrow:wide = 32:8`로 정량 고정.

**(I) 회복 가능 영역 (schedulable / dynamic) — S2/S3가 공략.**
narrow slice가 DQ를 점유하는 4-beat(32 cycle) window 중 MDQ가 idle인 **3/4(24 cycle 상당)** 를 타 BPC/BG/bank 작업 또는 refresh/precharge idle 구간의 buffered host post-phase로 채워 숨기는 동적 성분. 상한 = `host gap − structural floor` = R1의 0.75 idle budget. MLP/locality↑(High, streaming)일수록 큼. 코드 실재: `get_best_request_refresh_ch*`(`scheduler:356,361` — 단 STUB, §3 정정 참조), DRAM_REF 분기(`controller:48, 2308`).

**(II) 회복 불가능한 구조적 floor (structural / irreducible) — 모든 스케줄러 공통 하한.**
단일 access critical path에 고정된 4-beat 직렬화 증분 `≈ 3·T_burst`. 비율로 `3·T_burst/(T_row+4·T_burst)`, streaming 한계 0.75. 노출 조건: overlap 대상 없는 패턴(irregular/Mixed, low-MLP, 의존성 체인, overlap-depth D=1). data-rate↑로 축소되나 **0이 되지 않음**(8800에서도 2-11% 잔존).

**논문 결론 메시지:** "streaming/High에서는 회복 영역이 지배적이라 S2/S3로 거의 닫히고, irregular/Mixed에서는 structural floor가 지배적이라 회복폭이 작다. 후자의 잔여 gap은 narrow 10-bit slice 비대칭 datapath의 불가피한 비용이며 스케줄러 해결 대상이 아니다. 본 수치는 host-only 상한이며 concurrent 회복은 별도 분석 대상이다."

---

## 2. 논문 모델링 근거

### 2.1 용어 정합성 (가장 먼저 확정)

논문에 **명명된 "Oracle" config은 없다.** host-side 기준선은 `Base`(conventional DIMM), DBX-DIMM host-only는 `DBX`(`main.tex:552`). 본 설계가 말하는 "Oracle"은 §8의 *idealized host-side frequency scaling*(물리 실현성 무시) 사고실험(`main.tex:675`)에 대응한다.

귀결: Oracle 스케줄러는 "달성 가능 성능의 상한(achievable lower-bound on latency)"을 푸는 모델이며, 그 출력은 (i) `Base` 대비 host-only gap을 좁히는 정도, (ii) idealized 4× scaling(=1.14×)이 정의하는 절대 상한에 비추어 평가되어야 한다. **Oracle uplift 목표 상한 = 1.14×** (그 이상은 워크로드 MLP가 막음).

### 2.2 자원 모델 파라미터 (코드 재검증 완료)

| 자원 | 점유량/타이밍 | 코드 근거 |
|---|---|---|
| narrow-IO (BPC별, host-facing) | host RD/WR 1건당 **32 tCK**; latency 계수 `nBL*(4/io_boost)` | `ndp_dram_controller.cpp:1486`, `DDR5-pCH.cpp:2078,2133` |
| wide-IO (DRAM core) | host RD/WR 1건당 **8 tCK**; latency `nBL` | `ndp_dram_controller.cpp:1487`, `DDR5-pCH.cpp:2138` |
| 직렬화 계수 | **4× (io_boost=1)** — narrow:wide = 32:8 | `DDR5-pCH.cpp:2074-2078` (io_boost∈{1,2,4}) |
| CA-bus | 명령당 **2 tCK** | `DDR5-pCH.cpp:2122` |
| rank (BG간) | `nCCDS` = **8 tCK** | `DDR5-pCH.cpp:2149` |
| bank/BG | `nRCD`/`nRP`/`nCCDL` (절대시간 고정) | — |

확정 정책: 한 논리 host 접근을 *narrow-window 점유(32, BPC별 독립자원)* + *wide-window 점유(8, DRAM core)* 두 segment로 분해. conventional `RD/WR`은 두 도메인을 **동시 점유**(`ndp_dram_controller.cpp:1486-1487`), D2PA 분리 시 narrow/wide가 서로 다른 명령에 분산되어 overlap 가능.

### 2.3 D2PA 불변식 + feasibility 상한

- **순서 불변식**: post-phase.ready ≥ pre-phase.commit. delay-counter `.second`가 0이 될 때만 D2PA 버퍼로 enqueue (`ndp_dram_controller.cpp:1047-1071`).
- **commit latency 정밀값**: staging 시점 코드가 박는 delay는 **read prefetch = `nBL`, write prefetch = `nBL*4`** (`ndp_dram_controller.cpp:1873, 1856`). 즉 post-RD ready 하한 = pre-RD 발행 + nBL, post-WR(=PRE_WR) ready 하한 = pre 발행 + 4·nBL.
- **용량 feasibility bound**: rd/wr prefetch 버퍼 각 PCH당 **max_size=8** → outstanding(pre−post) ≤ 8 (`ndp_dram_controller.cpp:613-614`). read/write 큐 각 **32**(`buf_size=32`, L335).
- **phase meta 규칙**: pre(`PRE_RD`/`POST_WR`)=`access=true`(bank state 변경), post(`POST_RD`/`PRE_WR`)=`access=false`+open/close 모두 false (`DDR5-pCH.cpp:212-223`).

### 2.4 host 접근 비용 정책 (정량 검증 타깃)

host 접근 비용 = `min(conventional MC-to-DRAM[양 도메인 점유, 4× narrow 직렬화], D2PA 2-phase[도메인 분산, overlap 가능])`. first-ready 선택 후 oldest fallback(`ndp_dram_controller.cpp:2339-2368`), D2PA pre-RD는 토큰 16으로 rate-limit(`m_token_per_pre_rw=16`, L455).

이 min 정책이 만드는 host-only 잔여 gap이 다음 수치 안에 들어와야 한다:
- DDR5-4800: **3~14%** (`main.tex:607`)
- 3200 normalized: **6~24%**(High24/Mid14/Low6/Mixed12), 8800: **2~11%**(High11/Mid8/Low2/Mixed8) (`main.tex:663`)
- idealized scaling: 2×→1.10×, 4×→1.14× (`main.tex:675`) — 4×에서 per-access latency가 Base와 동률이 되어도 1.14×에 그친다는 사실이 곧 **gap의 본질이 BW 부족이 아니라 latency 직렬화 + 워크로드 MLP 한계**임을 의미.

### 2.5 data-rate sensitivity 메커니즘 정합

row 파라미터(`nRCD`/`nRP`/`nRFC1`)는 절대시간 고정 → 주파수↑ 시 burst beat 고정→전송시간 비례 축소, row-access 절대고정→직렬화 상대비중 감소(`main.tex:663`). 즉 코드의 "절대시간 고정" 메커니즘이 gap 축소(6~24%→2~11%)를 정량적으로 설명한다. row-hit cap: host/NDP bank 공유 시 `m_ndp_row_hit_low_cap`으로 하향, 단독 시 128(`ndp_dram_controller.cpp:1111-1116`).

### 2.6 command-bus 포화 — host-only 평가에서 제외 확정

CA-bus 포화는 명시적으로 **"Under concurrent host–NDP execution"**에서만 발생(`main.tex:673`). H1 평균 84.6%, 4-BPC burst 구간 near-100%는 모두 NDP 동반 측정값. 따라서 §2.4의 host-only gap은 CA-bus 포화 영향 없음. **Oracle을 host-only로 평가할 때는 CA-bus 포화 제약을 비활성**하고, concurrent 평가에서만 binding constraint로 추가한다. (단 CA-bus 2tCK 발행 granularity 자체는 host-only에서도 latency 모델에 유효.)

### 2.7 측정 기준선/환경

- 시뮬레이터: gem5 Skylake-class 4 OoO @3.5GHz + Ramulator2, 1B FF + 100M detailed; Base/UBN/DBX 모두 DRAM timing·capacity 동일(`main.tex:547`).
- 비교 6 config: `Base`/`DBX`/`Base_T`/`DBX_T`/`DBX_N`/`UBN_N`(`main.tex:552`).
- 워크로드: 4-core mix, SPEC2006+PolyBench — High(MPKI≥15) H1-H3, Mid(15>MPKI≥5) M1-M3, Low(MPKI<5) L1-L3, Mixed X1-X3(`main.tex:520-541`).

---

## 3. ramulator2 구조 및 구현 지점 (코드맵, file:line)

세 독립 분석(A=sched, B=ctrl, C=gem5)을 실제 소스와 대조 검증했다. 아래는 권위 통합본이며 상충/누락을 명시한다.

### 3.1 권위 파일 목록

| 파일 | 역할 | 핵심 심볼 |
|---|---|---|
| `src/dram_controller/scheduler.h` | IScheduler 인터페이스(compare/compare_priority/get_best_*) | `IScheduler`, `RAMULATOR_REGISTER_INTERFACE` (L14) |
| `src/dram_controller/impl/scheduler/ndp_dram_scheduler.cpp` | `NDPFRFCFS` D2PA-aware 스케줄러 | `m_cmd_prio_luts`, `m_prio_idx`, `compare`, `compare_priority`, `get_best_request_with_priority`, `get_best_pre_request`, `check_db_buf_over_th`, `check_pre_req` |
| `src/dram_controller/impl/scheduler/generic_scheduler.cpp` | `FRFCFS` baseline | `compare`(실동작), `compare_priority`/`get_best_*`(스텁) |
| `src/base/request.h` | Request 구조체(L13-53) + AccInst_Slot + NMAInst_Slot | `is_db_cmd`(L32), `is_actived`(L33), `is_ndp_req`(L34), `is_host_req`(L37), `scratchpad`(L42), `callback`(L44), `m_payload`(L48) |
| `src/dram_controller/impl/ndp_dram_controller.cpp` | DBX 컨트롤러: D2PA 버퍼, mode FSM, NDP threshold | `m_rd/wr_prefetch_buffers`, `m_max_ndp_read_reqs`, `m_long_win_ndp_per_pch`, `MC_DB_RW_MODE`, `DB_DRAM_RW_MODE`, `set_mode_per_pch` |
| `src/memory_system/impl/ndp_DRAM_system.cpp` | NDP 요청 분류, percentile metric | `ndp_ctrl_row`(L346), `is_ndp_req`/`is_host_req`(L638-649), `percentile_from_hist`(L1883) |
| `src/frontend/impl/external_wrapper/gem5_frontend.cpp` | GEM5 frontend(26줄) | `receive_external_requests`, `m_memory_system` |
| `src/memory_system/memory_system.h` | use_gem5_frontend 플래그 | `set_use_gem5_frontend`(L93), 파일 덤프(L49-55) |
| `src/dram_controller/CMakeLists.txt` | 명시적 target_sources (GLOB 아님) | `generic_scheduler.cpp`(L23), `ndp_dram_scheduler.cpp`(L24) |
| `src/base/factory.h` | Factory 등록 | `register_interface`, `register_implementation`, `create_implementation` |

### 3.2 스케줄러 우선순위 로직 (권위본, 소스 직접 확인)

두 구현(`FRFCFS` baseline, `NDPFRFCFS` D2PA-aware) 모두 `IScheduler` 구현.

**`NDPFRFCFS::compare()` L134-176 (우선순위 LUT 미사용):**
`flat_bank_id = addr_vec[bank] + addr_vec[bg]*num_bank + addr_vec[pch]*num_bg*num_bank`. ACT이고 bank idle이며 (open_row_miss && pre_open_row==target row)이면 `req_not_low_pri=false`(ACT demotion). `ready = req_not_low_pri && check_ready(cmd,addr) && req_ready`. `if (ready1 ^ ready2) return ready인 것; else return arrive 작은 것(FCFS)`.

**`NDPFRFCFS::compare_priority()` L178-239 (LUT 사용):**
```
priority1 = get_command_priority(req1->command);  // = m_cmd_prio_luts[m_prio_idx][cmd]
ready1 = ready1 && req1_ready && (priority1 > 0);  // priority 0이면 후보 제외
if (ready1 && ready2) {
  if (priority1 > priority2) return req1;
  if (priority2 > priority1) return req2;
  return (req1->arrive <= req2->arrive) ? req1 : req2;   // 동률 FCFS
}
if (ready1) return req1;  if (ready2) return req2;
return (req1->arrive <= req2->arrive) ? req1 : req2;       // 둘 다 not-ready FCFS
```

**`m_cmd_prio_luts[7]` (L61-87, 소스 확인):**
[0] RD=1 / [1] NDP_DB_RD=1 / [2] NDP_DB_WR=1 / [3] NDP_DRAM_RD=2,NDP_DRAM_RDA=1 / [4] NDP_DRAM_WR=2,NDP_DRAM_WRA=1 / [5] NDP_DB_RD=3,NDP_DRAM_RD=2,NDP_DRAM_RDA=1 / [6] WR=1.

**`get_best_request_with_priority()` L285-311:** idx>6면 throw; `m_prio_idx=idx`(글로벌 상태); 각 req.command=get_preq_command(...); begin부터 선형 pairwise `compare_priority(cand, next, true, true)`.

**`get_best_pre_request()` L317-337 (D2PA 전용):** `req_ready = !check_db_buf_over_th() && check_pre_req()`; `check_db_buf_over_th = (WR/WRA: get_db_wr_fetch_per_pch >= 8)` 또는 `(RD/RDA: get_db_rd_fetch_per_pch >= 8)`. 최종 후보도 임계값 통과해야 반환, 아니면 buffer.end().

**`FRFCFS` (generic_scheduler.cpp):** `compare()`만 실동작, `compare_priority()`=`return req1`(스텁), `get_best_request_with_priority`/`get_best_pre_request`=`buffer.end()`(스텁).

**상충 명시:** C 분석이 `compare()` 코드(L134-176, priority LUT 없음)에 `compare_priority()` 제목을 오기 — A/B가 정확.

### 3.3 Request 구조체 (request.h)

소스 검증 필드: `addr`(14), `addr_vec`(15), `type_id`(26), `command`(29), `final_command`(30), `is_db_cmd`(32, "PRE-WR or POST-RD only DDR5-PCH"), `is_actived`(33, **A만 언급, B/C 누락**), `is_ndp_req`(34), `ndp_id`(35), `is_trace_core_req`(36), `is_host_req`(37), `arrive`(39), `depart`(40), `scratchpad`(42, `std::array<int,4>`, **A만 언급**), `callback`(44, `std::function<void(Request&)>`), `m_payload`(48, `std::vector<uint64_t>`).

요청 분류 로직(`ndp_DRAM_system.cpp`): `addr_vec[row]==ndp_ctrl_row`(=row_size-1, L346)면 `is_ndp_req=true; is_trace_core_req=true`(L638-640). `!is_trace_core_req`이면 `is_host_req=true`(L646-649).

**누락 확인:** traffic domain 전용 필드 없음 — `is_ndp_req`/`is_host_req`/`is_trace_core_req` 조합으로만 도메인 구분. D2PA "phase" 전용 정수 필드 없음 — phase는 컨트롤러 `MC_DB_RW_MODE`/`DB_DRAM_RW_MODE` enum + 스케줄러 `m_prio_idx`(0-6)로 암묵 표현.

### 3.4 D2PA / 컨트롤러

- D2PA prefetch buffer: `m_rd/wr_prefetch_buffers[pch]` max_size=8(L613-614). transient `m_to_rd/wr_prefetch_buffers`는 `vector<pair<Request,int>>`, 타이머 0 도달 시 persistent로 이동(L1047-1069).
- 스케줄러 D2PA 결합: `get_best_pre_request()`의 `check_db_buf_over_th()`가 fetch >= 8이면 PRE 차단(`ndp_dram_scheduler.cpp:241-252`).
- NDP threshold: `m_max_ndp_read/write_reqs[pch] = buf_size*(high+low)/2`(L619-620), default 0.5(L450).
- **정정:** `m_long_win_ndp_per_pch`는 선언 L421, 초기값 **4로 resize**(L778) — B의 "정의 위치 불명" 오류 해소.
- NDP throttle 상한 `abs_max_ndp_reqs = buf_size * 0.5 = 16`(L457,627). host write watermark 연동 high/low threshold(L617-626), 시간기반 fairness(`ndp_dram_wr_max_age`).

### 3.5 gem5 통합 (정정 통합본)

`gem5_frontend.cpp`(26줄): `receive_external_requests(type, addr, source_id, callback)` → `m_memory_system->send({addr, type, source_id, callback})`. callback이 Request에 실려 시스템으로 전달 → **closed-loop 가능 경로 존재**. 모드 플래그 `use_gem5_frontend`(L26), `set_use_gem5_frontend()`(L93); gem5 모드면 결과 파일 덤프(L49-55).

**상충 해소 (Step3 open_question → 본 검증에서 확정):** `serve_completed_reads()`(`ndp_dram_controller.cpp:1989`)가 `req.callback(req)` fire(L2011-2013), latency = `req.depart - req.arrive`(depart 설정 L1829). 즉 **closed-loop 완비** — gem5 OoO 코어가 진짜 latency feedback 수신. A의 "미구현" 단정도 C의 frontend-only 추정도 보수적이었고, 컨트롤러 경로에서 실제 동작이 확인된다.

### 3.6 등록 / CMake (권위본)

- 매크로: `RAMULATOR_REGISTER_INTERFACE(IScheduler, ...)`(scheduler.h L14); `RAMULATOR_REGISTER_IMPLEMENTATION(IScheduler, NDPFRFCFS, "NDPFRFCFS", ...)`(ndp_dram_scheduler.cpp L10); GEM5(gem5_frontend.cpp L12). `inline static bool registered` static 초기화로 컴파일타임 자동 등록.
- **CMake는 명시적 `target_sources` 나열(GLOB 아님)** — C의 `file(GLOB_RECURSE)` 서술은 오류. 다수 impl은 주석 처리(비컴파일).
- 새 스케줄러 추가법: (1) `class X : public IScheduler, public Implementation` + `RAMULATOR_REGISTER_IMPLEMENTATION(IScheduler, X, "X", "...")`; (2) `dram_controller/CMakeLists.txt`의 `target_sources(... PRIVATE impl/scheduler/X.cpp)` 한 줄 추가; (3) YAML `Controller.Scheduler.impl: X`.

### 3.7 남은 open_questions (구현 전 정밀 확인 권장)

- gem5 closed-loop는 §3.5에서 확정됐으나, pass-2 replay 시 latency-feedback 끊김에 따른 정규화 편향(§6.3) 주의.
- mode→`m_prio_idx` 매핑 테이블(컨트롤러 디스패치부 L2200+)의 정확한 규칙.
- `set_mode_per_pch` flapping 가능성 — `ndp_wr_mode_min_time`/`dram_rd_mode_min_time`(YAML) debounce 동작 확인.
- `abs_ndp_high_threshold` default 0.5(코드) vs `dbxdimm_ndp_test.yaml`의 0.25 — default vs override 차이 확정 필요.

---

## 4. 현행 D2PA-aware 스케줄러 baseline 동작 (의사코드) + Oracle 변경지점

> 주의: 본 절의 의사코드 일부 흐름은 AsyncDIMM host 컨트롤러(`asyncdimm_host_controller.cpp`)에서 확인된 디스패처 구조다. 그러나 **§8 평가 대상 컨트롤러는 DBX(`ndp_dram_*`)로 고정**한다. 두 컨트롤러는 디스패처 골격(active_buffer→refresh→rd/wr RR)을 공유하므로 baseline 동작 이해에는 유효하되, Oracle 구현 변경점은 DBX 경로(§6) 기준으로 확정한다.

### 4.1 baseline 스케줄러 동작 (FRFCFS 정책 + 디스패처)

```
# === FRFCFS 정책 (generic_scheduler.cpp / NDPFRFCFS compare) ===
get_best_request(buffer):
  for req in buffer: req.command = get_preq_command(final_command, addr)
  candidate = buffer.begin()
  for next in buffer[1:]: candidate = compare(candidate, next)  # oldest-ready
  return candidate

compare(req1, req2):
  # ACT low-priority demotion: idle bank이고 pre_open_row==target이면 not_low_pri=false
  ready_i = not_low_pri_i AND check_ready(cmd_i, addr_i)
  if ready1 XOR ready2: return ready one        # First-Ready
  return (req1.arrive <= req2.arrive) ? req1 : req2   # FCFS tiebreak

# === 디스패처 (mode FSM, ndp_dram_controller.cpp) ===
tick():
  serve_completed_reads()             # depart<=clk인 read callback fire
  set_mode_per_pch()                  # mode FSM → priority_list_index 결정
  schedule_request():
    Step1: active_buffer (이미 ACT된 row)  — get_best_request_with_priority(buffer, idx)
    Step2: priority_buffer (refresh) round-robin
    Step3: read/write buffer round-robin   — set_write_mode → get_best_request(rd|wr)
    Step4: close-row가 active open row 침범 시 취소
  if request_found: issue_command; update m_open_row[]
```

핵심 baseline 특성: 순수 FRFCFS(First-Ready, FCFS tiebreak), ACT demotion 휴리스틱, adaptive open-page cap, RD/WR mode 워터마크(실제 기본값 0.2/0.8). Host RD latency는 고정 `m_read_latency`.

### 4.2 Oracle 변경지점 — 확정 리스트 (실코드 기반)

아래는 baseline이 "근시안적/고정/보수적" 결정을 내리는 곳으로, Oracle이 미래 정보로 개선 가능한 지점이다. (AsyncDIMM 분석에서 도출됐으나 DBX에도 개념 대응되는 일반 결정점.)

| # | 결정 지점 | baseline 동작 | Oracle 대체 |
|---|---|---|---|
| O1 | RD/WR 모드 전환 워터마크 | 고정 0.2/0.8 + read_buf empty 휴리스틱 | 미래 RD/WR mix 보고 전환 시점 결정 |
| O2 | FRFCFS oldest-ready tiebreak | arrive 시각(FCFS) | 미래 row 재사용/임계경로 기준 재정렬 |
| O3 | ACT low-priority demotion | pre_open_row==target 휴리스틱 | 실제 재접근 여부를 oracle로 판정 |
| O4 | adaptive open-page cap | 고정 cap=16 / 미스 시 0 | row별 미래 hit 수로 close 시점 결정 |
| O5 | round-robin rank 선택 | 순수 RR | 미래 부하 기준 rank 우선순위 |
| O6 | refresh-vs-host 우선 | refresh-pending이면 active entry 우선 | refresh 지연 가능 윈도우를 oracle로 판단 |
| O7 | active_buffer 진입 정책 | 실 ACT 무조건 진입 | 짧은 reuse면 미진입(즉시 close) |
| O11 | close-row 취소 | active row 침범 시 무조건 취소 | 재사용 없으면 close 허용 |

HOST 순수 baseline 한정 Oracle 지점은 O1~O7, O11 (8개). 나머지(O8~O10 RT batch/OT backpressure/offload 2-pass, O12 NMA polling)는 CONCURRENT 확장 경로로 host-only 평가에서 제외.

### 4.3 검증 메모 (환각 차단)

baseline 분석 입력 중 다음 항목은 실제 코드에 **존재하지 않아** 채택하지 않았다: "Host narrow 32tCK RD / 160tCK WR 직렬화 상수"(실제는 도메인 점유 모델 32:8tCK, host-side WR 즉시완료), "Prefetch buffer timer decay를 스케줄러가 보유"(컨트롤러 소유), "throttle 0.5→0.3 워터마크"(실제 0.2/0.8), "stride detection". 이 정정으로 §6 토글 설계가 코드와 정확히 정합한다.

---

## 5. 분석적 상한 (text defense) — 수식 + 회복불가 floor

A(4:1 mux link-level 직렬화)와 B(NMA burst media-level 점유)는 *경쟁 관계가 아니라 host critical-path에 더해지는 독립 두 항*이다.

### 5.1 두 직렬화 메커니즘

- **A = link-level (전송 슬롯) 직렬화**: host 인터페이스 한 개를 4 요청이 나눠 쓸 때의 잔여.
- **B = media-level (bank/bus 점유) 직렬화**: NMA의 긴 원자적 burst가 host의 짧은 접근 앞을 막을 때의 잔여.

가정 조정:
1. A의 idle-window `w_idle`과 B의 MLP 큐 깊이 `Q`는 **동일 물리현상**(스케줄러가 빈틈에 대기를 겹침). streaming = `w_idle` 충분 = `Q≥BDP`, irregular = `w_idle→0` = `Q→1`.
2. 직렬화 단위: 이미 발행된 burst는 원자적(못 끊음), 새 요청은 burst 경계에서 끼어듦 → 대기 단위 = `t_xfer`(A의 beat-pipelined 하한 폐기, B의 BL 원자성과 정합).

### 5.2 통합 모델 — 두 직렬화 항의 합

host 단일 접근 latency: `t_host = t_row + t_xfer`, `t_row ≈ t_RCD + t_RP`, `t_xfer = (BL_H/2)·t_CK = 4·t_beat`.

회복 불가능 critical-path 추가지연:

```
Δt_floor = max(0, (BL_N/BL_H)·t_xfer − w_idle)      # (I) media-level: NMA burst 원자성 (B)
         + max(0, (m−1)·t_xfer − w_idle')           # (II) link-level: m:1 mux 직렬화 (A)
```

- `m=4` (4:1 mux) → (II)의 계수 `m−1=3`이 A와 일치.
- `BL_N/BL_H = 64/16 = 4` → (I)에서 host 1접근이 NMA의 4배 긴 burst를 기다림.
- streaming(`Q≥BDP`)이면 두 max가 0 수렴 → floor 소멸; irregular(`Q→1`, `w_idle→0`)이면 두 항 모두 노출.

**상대 latency 페널티 상한** (worst-case, `w_idle→0`):

```
P_max = [ (BL_N/BL_H)·t_xfer + (m−1)·t_xfer ] / (t_row + t_xfer)
      = (BL_N/BL_H + m−1) · t_xfer/(t_row + t_xfer)
```

- A 단독(`BL_N=BL_H`) → `P_max = (m−1)·t_xfer/(...) = 3·t_xfer/(...)` → **A 원식과 정확히 일치**.
- B 단독(`m=1`) → `P_max = (BL_N/BL_H)·t_xfer/(...)`, B의 latency-bound 항을 `ρ_N=1`로 둔 극한과 정합.

### 5.3 throughput(BW) 관점 — Oracle 회복비 최종식

접근유형 비율 `α`(streaming), `1−α`(irregular)로 합친 Oracle 회복비:

```
r_Oracle = α·(1 − ρ_N) + (1 − α)·1/(1 + P_max^eff(ρ_N))
P_max^eff(ρ_N) = ρ_N·(BL_N/BL_H + m−1)·t_xfer/(t_row + t_xfer) = ρ_N·P_max
```

- `ρ_N→1, α→0` (순수 irregular, 풀 NMA) → `r = 1/(1+P_max)`, latency floor의 throughput 환산.
- `α→1` (순수 streaming) → `r = 1 − ρ_N`, B의 ceiling과 일치.

이 식이 A의 latency 페널티(`(1−α)` irregular 항)와 B의 throughput ceiling(`α(1−ρ_N)` 항)을 하나의 식으로 연결한다(`P ≈ 1/r − 1`).

### 5.4 수치 교차검증 (DDR5, `t_row≈28ns`)

| `f_data` | `t_xfer`(ns) | `t_host`(ns) | `P_max`(계수3, A) | `P_max`(계수4, B) | irregular `r=1/(1+ρ_N·P_max)`, ρ_N=0.5, 계수4 |
|---|---|---|---|---|---|
| 3200 | 1.25 | 29.25 | 12.8% | 17.1% | 0.92 |
| 4800 | 0.833 | 28.83 | 8.7% | 11.6% | 0.95 |
| 6400 | 0.625 | 28.63 | 6.5% | 8.7% | 0.96 |
| 8800 | 0.4545 | 28.45 | 4.8% | 6.4% | 0.97 |

- A의 12.8%→4.8%(계수3)과 B의 17.1%→6.4%(계수4)가 같은 `1/f_data` 단조 감소를 그리며 논문 추세 6–24%→2–11%를 포괄.
- `t_row`를 18–20ns(page-hit 섞인 빡빡한 믹스)로 잡으면 3200에서 계수4 기준 ≈23–25%(논문 상단 24% 정합), 8800에서 ≈9–11%(하단 정합).
- mixed(`α=0.5, ρ_N=0.5`): `0.5·(1−0.5) + 0.5·0.95 ≈ 0.25 + 0.475 = 0.72` → 논문 "약 70%"와 일치.

### 5.5 불변 명제 (리뷰어 방어 핵심)

1. 직렬화 비용은 항상 `t_xfer ∝ 1/f_data`에 비례하고 분모의 고정 `t_row`가 amortizer → **데이터레이트↑ 시 페널티 단조 감소** (3200의 6–24% → 8800의 2–11%).
2. floor는 두 회복 불가 원천 — link-level mux 잔여 `(m−1)` + media-level NMA burst 비대칭 `(BL_N/BL_H)` — 의 합이며, Oracle은 idle-window/MLP로 흡수 가능한 부분만 회복. `w_idle→0`(irregular)에서 floor가 그대로 노출.
3. **DIMM 스케일링(channel = 2×num_dimm)** 은 `ρ_N`을 채널당 분산시켜 `r_Oracle→1`, `P→P_min`으로 수렴 → 이 모델상 floor 완화의 유일한 구조적 메커니즘.

**최종 확정식 (text-defense 그대로 사용):**

```
(a) Δt_floor = max(0, (BL_N/BL_H)·t_xfer − w_idle) + max(0, (m−1)·t_xfer − w_idle')
              → [w_idle→0] (BL_N/BL_H + m−1)·t_xfer

(b) P_min ≤ P ≤ P_max = (BL_N/BL_H + m−1)·t_xfer/(t_row + t_xfer)
    P_min = max(0, Δt_floor)/(t_row + t_xfer)

(c) r_Oracle = α·(1−ρ_N) + (1−α)·1/(1 + ρ_N·P_max)
    1 − r_Oracle ≥ α·ρ_N + (1−α)·ρ_N·P_max/(1 + ρ_N·P_max)
```

---

## 6. Oracle 스케줄러 최종 설계

### 6.0 한 줄 요약

설계안3의 **이상화 단계 스윕**(O1→O2→O3→O_full)을 골격으로, 설계안1의 **최소침습 단일 스케줄러 + 독립 bool 토글**로 O1~O3를 구현하고, 설계안2의 **전역 오프라인 two-pass ILP/그리디**로 O_full 천장을 산출한다. 모든 토글 false면 `NDPFRFCFS`와 회귀 동등.

### 6.1 코드 기반 사실 확정 (본 검증에서 직접 재확인)

| 사실 | 위치 | 판정 |
|---|---|---|
| closed-loop 완비: `serve_completed_reads()`가 `req.callback(req)` fire, latency=`depart−arrive` | `ndp_dram_controller.cpp:1989, 2011-2013`; depart 설정 `:1829` | **확정** (gem5 OoO 코어 latency feedback 수신) |
| 직렬화 비대칭 `narrow+=32 / wide+=8` (access당) | `ndp_dram_controller.cpp:1486-1487, 1492-1500` | **확정** (MDQ 24/32=3/4 idle = SC1의 0.75) |
| **refresh-path 스케줄러 메서드 전부 STUB** | `ndp_dram_scheduler.cpp:346(with_mask), 351(prefetch_with_mask), 356(refresh_ch), 361(refresh_ch_with_mask)` 모두 `return buffer.end()` | **확정 — 3안 모두 부분오류 정정** |
| 실제 idle-fill 발행 지점 = 컨트롤러 DRAM_REF 분기 | `ndp_dram_controller.cpp:2308(REF MODE), 2322/2341(get_best_request_with_priority rd,1/0), 2347-2348(get_best_pre_request + m_enable_pre_rd), 2406-2412` | **확정** (O3 hook 지점) |
| D2PA prefetch buffer `max_size = 8` | `ndp_dram_controller.cpp:613-614` | **확정** (O1 토글 대상) |
| backpressure `get_db_{rd,wr}_fetch_per_pch >= 8` | `ndp_dram_scheduler.cpp:247, 249` | **확정** (O1 두번째 토글) |
| D2PA 순서 게이트 `check_pre_req` | `ndp_dram_scheduler.cpp:254, 330-335` | **확정** (O1 우회 금지, 불변식2) |
| priority 프레임워크 `m_cmd_prio_luts[7]`, `m_prio_idx`(idx>6 throw) | `ndp_dram_scheduler.cpp:43, 131, 285-297` | **확정** (O2 hook) |
| `m_enable_pre_rd[pch]` PRE_RD 게이트 | `ndp_dram_controller.cpp:599, 2094/2096, 2256/2347/2447` | **확정** (O3 idle-slot 강제활성) |
| refresh window `nRFC1`, `s_num_refresh_cc_per_pch` | `ndp_dram_controller.cpp:1574, 1576, 654` | **확정** (O3 idle 예산 + causal stat) |
| p50/p95/p99/p999 = `percentile_from_hist()` | `ndp_DRAM_system.cpp:1883, 1905-1908` | **확정** (SC5 tail metric) |
| trace-core 재생 모드 | `ndp_DRAM_system.cpp:263, 586, 602` | **확정** (pass-2 replay 인프라) |
| TraceRecorder 플러그인 (채널별 file sink), CMake 등록됨 | `plugin/trace_recorder.cpp`; `CMakeLists.txt:33` | **확정** (pass-1 dump 재활용) |
| is_host_req 격리 (`!is_trace_core_req`) | `ndp_DRAM_system.cpp:638-649` | **확정** (HOST-ONLY 필터) |

### 6.2 4단계 스윕 변이 (능력 1개씩 누적)

| 변이 | 누적 능력 | 새 능력(한계효용 측정 대상) | 인과성 | 패스 |
|---|---|---|---|---|
| **O1 = S1 baseline** | 현행 NDPFRFCFS (3토글 false) | — (스윕 기준점, 회귀 동등) | closed-loop | single |
| **O2 Infinite-D2PA + idle-fill** | + 무한 D2PA queue + idle 100% 충전 | 버퍼 압박 제거 + refresh/precharge idle 충전. 인과적(현재상태만) | closed-loop | single |
| **O3 Oracle-priority** | + 전체 host 미래 가시 재정렬 | 비인과 lookahead로 임계경로/row-reuse 재정렬 | 비인과 | **two-pass** |
| **O_full Zero-serialization ceiling** | + 전역 ILP 최적 + 32:8 무효화 | 직렬화 floor 제거(narrow=wide=8) = 물리비현실 ceiling. floor = WS_O_full − WS_O3 | 해석계산(발행 우회) | two-pass + offline solver |

핵심 차분: O1→O2 = idle-window 충전·버퍼깊이 효과(streaming에서 큼, SC2). O2→O3 = 미래 가시성 효과. O3→O_full = **회복 불가능한 구조적 floor**(= §8 gap 비회복분, SC3).

R4 매핑: **S0**=Base DDR5(비-D2PA, 정규화 분모) / **S1**=O1 / **S2(Aggressive)**=O2 / **S3(Oracle ceiling)**=O3 또는 O_full.

**변이별 상세:**

- **O1 — Sweep baseline (S1, 회귀 동등):** 현행 `NDPFRFCFS` 무수정 동작(3토글 false). first-ready→FCFS, D2PA 2-phase, `set_mode_per_pch` FSM 그대로. `OracleNDPFRFCFS`가 이 상태에서 `NDPFRFCFS`와 비트 동일해야 SC4 주장의 코드 근거 성립. single-pass, closed-loop 직접 측정. 코드 touchpoint: `compare()`(`:134-176`), `compare_priority()`(`:178-239`), `m_cmd_prio_luts[7]`(`:61-87`) — 변경 없음.

- **O2 — Infinite-D2PA + idle-fill (S2 Aggressive, 인과적):** (a) D2PA 버퍼 8→무한 + `check_db_buf_over_th(>=8)` 우회로 PRE_RD/PRE_WR 무제한 누적. (b) refresh(DRAM_REF, wide만 점유)·precharge idle에 buffered host POST_RD를 100% 충전. 둘 다 인과적 → single-pass. touchpoint: `ndp_dram_scheduler.cpp:241-252`(`check_db_buf_over_th`) — 토글 시 항상 false(단 `check_pre_req:254` 순서게이트 유지). `ndp_dram_controller.cpp:613-614` prefetch max_size → YAML `d2pa_buf_size`로 치환. idle_fill: `:2308(DRAM_REF MODE)/2406`에서 `m_enable_pre_rd[pch]`(`:2094/2096`) idle-slot 강제활성 + `get_best_pre_request`(`:2347`)·`get_best_request_with_priority(read_buffers,1)`(`:2322`) 우선발행. **스케줄러 refresh stub(`:346-362`)은 건드리지 않음.**

- **O3 — Oracle-priority (S3, 비인과 two-pass):** O2 + 전체 host 미래 도착을 보고 host latency 최소가 되도록 비인과 재정렬. closed-loop(`serve_completed_reads:1983-2013`) 때문에 online 불가 → two-pass 필수. `compare_priority` 동률 시 `m_future_arrival` 기반 oracle key(임계경로/row-reuse)로 tiebreak. "physical-feasibility 무시 ceiling(약한 상한)" 라벨. 회복량 ≤ 0.75 idle budget(SC1). touchpoint: `:178-239 compare_priority()`에 oracle key 주입. pass-1 캡처: `plugin/trace_recorder.cpp`(CMake `:33` 등록됨) 재활용. pass-2 재생: `ndp_DRAM_system.cpp m_trace_core_enable(:586)/load_trace(:602)`. `get_best_request_with_priority(:285)`에 oracle 인덱스 추가 시 LUT 확장(idx>6 throw `:294` 주의).

- **O_full — Zero-serialization ceiling (전역 ILP, floor 측정):** 전역 오프라인 ILP/그리디로 무한버퍼·비인과 재정렬 + 32:8 datapath 비대칭 무효화(narrow=wide=8). 직렬화 floor를 0으로 만든 물리비현실 상한. `WS_O_full − WS_O3` = 회복 불가능한 구조적 floor 측정치(SC3). 발행 우회 해석계산이라 불변식3만 면제. §5 floor(`3·T_burst/(T_row+4·T_burst)`, streaming 0.75)와 수치 일치 검증. touchpoint: 외부 solver(Python/OR-Tools)가 trace 입력→배치 출력, `OracleNDPFRFCFS`가 배치파일을 `compare_priority(:178)`/`get_best_pre_request(:317)`에 강제주입. zero-serialization: `:1486-1493 s_narrow_io_busy+=32`를 `+=8`로(가상 빌드 플래그) + read latency 모델(`:1829`)에서 직렬화 증분 3·t_burst를 0으로 재계산. SC1 자동 assert: `Σrecovered ≤ R1 closed-form bound`.

### 6.3 gem5-integrated closed-loop & two-pass (lookahead source)

- **closed-loop 완비:** gem5 OoO/LLC가 master clock → `gem5_frontend.cpp:18-19 receive_external_requests→send({addr,type,source_id,callback})` → 완료 시 `serve_completed_reads()`(`:1983`)가 `req.callback(req)`(`:2011-2013`) fire, `depart−arrive`를 코어로 환류. ROB/MSHR이 latency에 반응 → WS가 스케줄러 변이에 닫힌루프 응답.
- **비인과성 = O3·O_full의 결정적 제약:** 미래 host 도착은 코어 IPC의 함수, 코어 IPC는 latency feedback의 함수 → online lookahead 자기모순. 합법 구현은 **two-pass만**.
  - **Pass-1 (dump):** S1(O1)으로 closed-loop 정상 실행. TraceRecorder(채널별 spdlog file sink)로 host RD/WR `{arrive, addr_vec, type, source_id, depart}` + refresh window(DRAM_REF 진입·nRFC1 `:1574-1576`) dump. **detailed 구간만**(용량 위험 완화 — 1B FF+100M detailed 전체는 수십GB).
  - **Pass-2 (replay/optimize):** 동일 워크로드를 trace-core 모드(`m_trace_core_enable:586`, `load_trace:602`)로 재생. O3는 dump를 `m_future_arrival`로 로드해 `compare_priority` oracle tiebreak에 주입. O_full은 외부 solver 배치파일을 주입.
  - **라벨:** pass-2 IPC는 timing-feedback 끊긴 open-loop 근사 → "latency-bound ceiling"으로 명기(closed-loop WS와 직접 비교 시 정규화 편향 주의). pass-1↔pass-2 도착 시퀀스가 oracle 재정렬로 달라져 hint stale 시 "sequence 불변 근사 하의 ceiling"으로 명시하거나 fixed-point N-pass로 수렴(host-only·latency-tail이라 영향 작음).
- **O1·O2는 single-pass**(인과적, lookahead 불필요). 인과/비인과 경계를 논문에 명기.

### 6.4 구현 — 단일 스케줄러 + 토글 (최소침습)

```cpp
class OracleNDPFRFCFS : public IScheduler, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IScheduler, OracleNDPFRFCFS, "OracleNDPFRFCFS", "...")
  bool m_o1_infinite_d2pa = false;   // YAML: oracle.infinite_d2pa
  bool m_o2_oracle_prio   = false;   // YAML: oracle.oracle_priority (two-pass hint 필요)
  bool m_o3_idle_fill     = false;   // YAML: oracle.idle_fill
  std::string m_future_arrival_path; // YAML: oracle.hint_path (pass-1 dump)
  std::unordered_map<Addr_t, Clk_t> m_future_arrival;
  // 모든 IScheduler 순수가상 fork (NDPFRFCFS 복제 후 변형)
  // check_db_buf_over_th(): m_o1_infinite_d2pa면 항상 false (단 check_pre_req 순서게이트 유지)
  // compare_priority(): m_o2_oracle_prio면 priority 동률 시 m_future_arrival oracle key로 tiebreak
};
```

- 3토글 false → `OracleNDPFRFCFS ≡ NDPFRFCFS` (회귀 동등 = SC4 근거).
- **O3(idle_fill)는 스케줄러가 아니라 컨트롤러에서 구현:** DRAM_REF 분기(`:2308, 2406`)에서 `m_enable_pre_rd[pch]`를 idle-slot에서 강제 활성, `get_best_pre_request`(`:2347`)·`get_best_request_with_priority(read_buffers, 1)`(`:2322`) 우선발행 정책을 oracle 모드 게이트로 감쌈. stub 메서드(`:346-362`)는 건드리지 않음(혼선 방지).

### 6.5 수정 파일 맵 + CMake + YAML

**수정/신규 파일:**

| 파일 | 변경 |
|---|---|
| `src/dram_controller/impl/scheduler/oracle_ndp_dram_scheduler.cpp` | **신규** — `OracleNDPFRFCFS`, 3토글, NDPFRFCFS fork |
| `src/dram_controller/impl/scheduler/ndp_dram_scheduler.cpp` | (참조용, 미변경 권장) |
| `src/dram_controller/impl/ndp_dram_controller.cpp` | DRAM_REF 분기 idle-fill oracle 게이트, prefetch buf_size YAML화, O_full zero-serialization 빌드 플래그 |
| `src/memory_system/impl/ndp_DRAM_system.cpp` | pass-2 future_arrival 로드 경로 (필요 시) |
| `src/dram_controller/impl/plugin/trace_recorder.cpp` | pass-1 dump 필드 확장 (depart, refresh window) |
| `src/dram_controller/CMakeLists.txt` | **`target_sources`에 `impl/scheduler/oracle_ndp_dram_scheduler.cpp` 추가 (필수)** |
| `src/base/request.h` | oracle key용 scratchpad 활용 (가능 시 기존 필드 재사용) |

**CMake:** GLOB이 아니므로 신규 `.cpp`를 `dram_controller/CMakeLists.txt`의 `target_sources(... PRIVATE impl/scheduler/oracle_ndp_dram_scheduler.cpp)`에 수동 추가 필수. 누락 시 Factory 미등록 → YAML impl 선택 실패. (메모리 규칙: 컴파일은 사용자 수행, CMakeLists 갱신만 코드로.)

**YAML (예시):**
```yaml
MemorySystem:
  Controller:
    Scheduler:
      impl: OracleNDPFRFCFS
      oracle:
        infinite_d2pa: true       # O2
        idle_fill: true           # O2
        oracle_priority: false    # O3에서 true (two-pass)
        hint_path: "/path/pass1_dump"
        d2pa_buf_size: 1048576    # 무한 근사
```

### 6.6 two-pass 실행

1. **Pass-1**: YAML `oracle.* = false`(=O1) + TraceRecorder 활성, detailed 구간만 dump.
2. **(O_full)**: dump → 외부 solver(Python/OR-Tools 또는 그리디 list-scheduling) → 배치파일.
3. **Pass-2**: YAML `oracle_priority: true` + `hint_path` 지정, trace-core 재생 모드. O3는 future_arrival tiebreak, O_full은 solver 배치 주입.
4. pass-2 WS는 "latency-bound ceiling"으로 라벨. stale 시 fixed-point N-pass.

### 6.7 host-only 측정 매트릭스

주 metric: WS = Σ(IPC_shared/IPC_alone), S0 정규화. 누적 회복률 `r_k = (WS_Ok − WS_O1)/(WS_S0 − WS_O1)`, 한계효용 `Δr_k = r_k − r_{k−1}`(스윕 막대그래프로 능력별 기여 분리).

실험 격자: 4 변이(O1/O2/O3/O_full) × 4 워크로드 그룹(High H1-3 / Mid M1-3 / Low L1-3 / Mixed X1-3) × data-rate {3200 필수, 4800/6400 권장, 8800 필수}. 평가 컨트롤러 DBX(`ndpDRAMCtrl`) 고정.

| 워크로드 | S0(분모) | O1=S1 | O2=S2(single) | O3=S3(two-pass) | O_full(ceiling) | 검증 |
|---|---|---|---|---|---|---|
| High(streaming) | 1.0 | WS_O1 | 큼(idle충전) | 큼 | floor만 잔존 | SC2 |
| Mid | 1.0 | · | 중간 | 중간 | · | — |
| Low | 1.0 | · | 작음 | 작음 | · | — |
| Mixed(D=1) | 1.0 | · | 작음 | 작음 | floor 지배 | SC3 |

보조 metric(각 셀): host RD latency p50/p95/p99/p999 = `percentile_from_hist`(`ndp_DRAM_system.cpp:1883, 1905-1908`) — O1→O3로 p99만 회복·p50 불변이면 SC5(floor 고정비).

Causal 증거(SC7): `s_wide_io_busy_clk_per_pch`(`:659`) MDQ idle 비율 O1→O3 감소가 회복률에 비례, `s_num_refresh_cc_per_pch`(`:654`) refresh-idle 충전량 증가, D2PA buffer occupancy `m_avg_{rd,wr}_prefetch_buffers`(`:332-333`) 깊은 큐 활용.

성공기준 적용: SC1(O_full 회복 ≤ R1 closed-form `Δ=3·T_burst/(T_row+4·T_burst)=0.75`, 자동 assert) / SC2(High 대부분 회복) / SC3(Mixed 비회복, `WS_O_full−WS_O3`가 floor 크기) / SC4(`Δr_O2` 작음 + O1≡NDPFRFCFS) / SC5(p50 불변, p99만 회복) / SC6(8800 잔여<3200) / SC7(causal stat 정합). floor 수치 대조: `t_row≈28ns`에서 계수3→12.8%, 계수4→17.1%.

### 6.8 불변식 (위반 금지)

1. **물리 timing:** 모든 발행은 `m_dram->check_ready(cmd, addr_vec)` 통과 후만. 스케줄러는 후보 선택만, 발행 게이트 불변. (O_full만 면제, 발행우회 해석계산)
2. **D2PA pre→post 순서:** `check_pre_req`(`:254, 330-335`) + post.ready≥pre.commit(commit delay = RD nBL / WR nBL×4) 유지. O1은 버퍼 **깊이만** 늘리고 outstanding 순서게이트는 불변.
3. **ECC/datapath 32:8**(`:1486-1487`): O1~O3에서 단축 불가. O_full ceiling만 `+=32→+=8` + latency 모델(`:1829`)에서 3·t_burst 분리제거하여 floor 노출.

### 6.9 위험요소

- **[3안 공통 오류 정정]** refresh-path 스케줄러 메서드(`:346, 351, 356, 361`)는 전부 STUB(`return buffer.end()`). O3 idle-fill을 stub에 구현하려 하면 동작 코드가 없어 구현비용 과소평가. 실제 발행은 컨트롤러 DRAM_REF 분기(`:2308/2406`)에서.
- **[O3 비인과성/stale hint]** closed-loop(`:1983-2013`)로 online lookahead 자기모순. pass-2 IPC는 open-loop 근사 → "latency-bound ceiling". O1(closed-loop)과 O3+(replay) WS 직접 비교 시 정규화 편향. 논문에 인과/비인과 경계 명기. 필요시 fixed-point N-pass.
- **[O1 무한 D2PA 순서 우회 금지]** `check_db_buf_over_th(:241)`만 우회하고 `check_pre_req(:254, 330-335)`의 post.ready≥pre.commit 순서게이트는 유지. 버퍼 깊이만 늘림.
- **[SC1 상한 초과 = 모델버그]** O_full 배치가 R1 bound(0.75) 초과 시 D2PA 불변식 / burst 원자성(t_xfer 단위) / 32:8(`:1486-1487`) 점유모델이 solver에 누락된 것. `check_ready` 발행게이트를 O1~O3에서 우회하면 timing 위반으로 floor 아래로 — 절대 우회 금지. SC1 자동 assert 매 run.
- **[Mixed 회복 시 결론 반전]** Mixed/irregular(D=1)에서 O2/O3가 크게 회복하면 floor가 구조적이 아니라 스케줄러 한계였다는 반대 결론 — 논문 주장과 충돌. 결과 해석 주의.
- **[O_full zero-serialization 분리 가능성]** read latency 모델(`m_read_latency:1829`)이 32:8 비대칭을 어떻게 내부화하는지 정밀확인 필요. 분리 불가 시 O_full 측정치가 §5 floor와 불일치.
- **[set_mode_per_pch flapping]** mode FSM 매 cycle 호출(`:2030`), hysteresis 약하면 idle/refresh window 경계 불안정 → O3 배치·causal stat 노이즈. `ndp_wr_mode_min_time`/`dram_rd_mode_min_time`(YAML debounce) 확인.
- **[빌드 등록]** CMake 명시 target_sources(`:23-24, 33`). 신규 `oracle_ndp_dram_scheduler.cpp` 수동 추가 필수.
- **[m_prio_idx 글로벌 상태 + LUT 범위]** `get_best_request_with_priority`가 `m_prio_idx`를 객체 글로벌로 설정(`:297`), idx>6 throw(`:294`). O2 oracle 인덱스 추가 시 LUT(7종) 확장 필요, 단일스레드 tick 모델 가정 유지.
- **[host-only 격리]** `is_host_req`(`:638-649, !is_trace_core_req`) 필터로 host만, NDP throttle/concurrent 완전 비활성. NDP 경로가 pass-1 dump에 섞이면 ceiling이 concurrent로 오염. asyncdimm_host_controller(§4)는 무관.
- **[ILP 규모 + dump 용량]** O_full ILP가 요청×idle window 수만 단위면 폭발 → 그리디 list-scheduling(ceiling 과소추정이나 SC1 안전쪽) 또는 refresh-interval 타일링. pass-1 dump는 detailed 구간만 캡처/압축.

---

## 7. 다음 단계 (구현은 사용자 승인 후)

1. **사실 확정 보완**: `m_read_latency`(`:1829`)의 32:8 내부화 방식, mode→`m_prio_idx` 매핑(`:2200+`), `set_mode_per_pch` debounce 동작을 컨트롤러 소스에서 정밀 확인 (O_full floor 분리·O3 노이즈 위험 해소).
2. **O1 회귀 동등 구현**: `oracle_ndp_dram_scheduler.cpp` 신규 생성(NDPFRFCFS fork), 3토글 false에서 비트 동일 검증. CMakeLists 갱신(코드로). 컴파일·검증은 사용자.
3. **O2 single-pass 측정**: infinite_d2pa + idle_fill 토글, 4 워크로드 × 양끝점 data-rate로 SC2/SC4/SC7 1차 확인.
4. **two-pass 인프라**: TraceRecorder dump 필드 확장 + trace-core replay 경로 점검, pass-1/pass-2 정합 검증.
5. **O3/O_full**: future_arrival 주입 + 외부 solver(그리디 우선). SC1 자동 assert 내장. §5 closed-form과 수치 대조.
6. **논문 반영**: 인과/비인과 경계, host-only 한정, concurrent future-work, "physical feasibility 무시 ceiling" 라벨링을 §8 텍스트에 명기.

---

## 8. 설계 갱신 — 후보 공급(candidate-supply) 관점 (세 관찰 통합)

> 사용자 도메인 관찰 3건을 통합. **핵심 전환: host-only gap은 "약한 스케줄러" 문제가 아니라 "스케줄할 후보 명령이 애초에 없는" candidate-supply/MLP 문제 + per-access 구조적 floor다.** Oracle 스케줄러는 회복 lever가 아니라 *확인용*으로 재정의된다.

### 8.1 세 관찰 → 하나의 원인

| # | 관찰 | 메커니즘 |
|---|---|---|
| Obs-1 | D2PA queue가 (특히 mixed에서) 잘 안 찬다 | mixed는 row-miss-bound(ACT/PRE 지배) → 같은 row로 RD 몰아칠 일 없음 → prefetch buffer 채우는 속도가 row-cycling에 throttle → occupancy ≈ 0, backpressure(`check_db_buf_over_th>=8`) 미발동 |
| Obs-2 | MSHR=32 고정이라 MLP가 낮다 | LLC MSHR=32(Table 2)가 시스템 전역 outstanding host miss를 32로 cap |
| Obs-3 | 스케줄할 명령이 충분치 않다 | 32 outstanding이 채널×PCH×bank로 흩어짐 → MC read/write 큐 점유 평균 ≈ 1~2 (max 32 대비 ≪) → 스케줄러가 고를 후보 없음 |

**수렴:** `MSHR=32 → MC큐 점유≈1~2 → D2PA buffer≈0 → overlap-depth D≈1 → 스케줄링 효용 ∝ (D−1) ≈ 0`. O1(D2PA depth)·O3(reorder)가 inert한 근본 이유 = **binding constraint가 downstream 스케줄러가 아니라 upstream 후보 공급(MSHR/MLP)**.

### 8.2 통합 모델 (§5 `D` 정식화)

```
D(overlap-depth) = min( LLC_MSHR(=32) ,  워크로드 고유 MLP ,  row-locality 발행률 )
스케줄러 회복 가능량 ∝ (D − 1)        # D=1이면 어떤 Oracle도 회복 0
노출 직렬화 floor = max(0, (BL_N/BL_H + m−1)·t_xfer − (D−1)·t_row_gap)
```

- D=1(dependency chain, mixed): floor 그대로 노출, MSHR↑ 무의미.
- D가 MSHR(32)에 binding: 워크로드는 독립 miss가 더 있는데 cap에 막힘 → MSHR↑가 D↑ → 회복.
- D가 워크로드 고유 MLP에 binding(<32): MSHR↑ 해도 없는 병렬성 못 만듦 → 회복 0.

### 8.3 근거 stat (이미 계측됨, 단일 패스)

| 지표 | stat / 위치 | 해석 |
|---|---|---|
| MC read 큐 점유 평균 | `s_read_queue_len_avg`(`:184`), `m_avg_read_buffers`(`:329`) | ≪ 32면 candidate-starved |
| MC write 큐 점유 | `s_write_queue_len_avg`(`:185`), `m_avg_write_buffers`(`:330`) | 〃 |
| D2PA prefetch 점유 | `s_{read,write}_prefetch_queue_len_avg`(`:187-188`), `m_avg_{rd,wr}_prefetch_buffers`(`:332-333`) | ≈0이면 Obs-1 입증 |
| 버퍼 용량/MSHR | MC buf_size=32/PCH(`:335, 610-611`); LLC MSHR=32 (Table 2) | binding cap |

⚠️ 위 `s_*_queue_len_avg`가 `register_stat`로 실제 출력되는지 구현 전 확인(미등록이면 finalize 출력 추가). row-locality는 `s_row_hits/misses/conflicts`(`:503-511`)로 교차.

### 8.4 재정의된 Decisive-Experiment 계층 (cheap→idealized)

| 단계 | 실험 | 패스 | 답하는 것 |
|---|---|---|---|
| **E1 (1급 증거)** | 큐/D2PA/MSHR 점유 분포 측정 (현 config) | single | mixed에서 점유 ≪32, D2PA≈0 → **"스케줄러가 고를 게 없다"** = 리뷰어 반박의 핵심. 이 한 장으로 (b)의 절반 답함 |
| **E2 (분해)** | MSHR sweep {32,64,128,∞}, **Base+DBX 대칭** | single×N | 점유/D가 MSHR↑로 자라는가? artificial-cap vs 워크로드-intrinsic MLP 분리. 상대 gap 추적 |
| **E3 (확인)** | Oracle 스케줄러 O2/O3/O_full (§6) | two-pass | starved 상태에서 *ideal 스케줄링도* mixed 회복 ≈0임을 확인 + §5 floor 수치 대조 |

**E1이 가장 강력하고 가장 싸다.** Oracle 스케줄러(E3)는 "그래도 더 똑똑한 스케줄러면?"에 대한 마무리 반박일 뿐.

### 8.5 추가 성공기준

| # | 기준 | 정량 목표 |
|---|---|---|
| SC8 | candidate-starvation 입증 | mixed에서 MC read 큐 점유 평균 ≪ 8, D2PA occupancy ≈ 0, 포화율 ≈ 0 (High는 대조로 포화 보일 것) |
| SC9 | MSHR regime 판별 | MSHR↑(대칭) 시 mixed의 D2PA/큐 점유와 상대 gap 변화로 artificial-cap vs intrinsic-MLP 결론. 무한 MSHR(대칭)에서도 잔존 gap = 구조적 floor |

### 8.6 정직한 framing + 위험

- **현실 config = MSHR 32** (Skylake-class). 따라서 "현실 조건에서 스케줄러는 헤드룸이 없다(E1)"가 1차 결론. MSHR sweep(E2)은 *왜* 헤드룸이 없는지(공급 한계)를 설명하는 보조 분석.
- **MSHR은 스케줄러가 아니다** — core/LLC 구조. MSHR 확대를 "Oracle 스케줄러"로 부르지 말 것. 별도 직교 축(MLP idealization)으로 라벨.
- **반드시 Base 대칭 적용.** DBX만 MSHR 늘려 gap이 닫히는 걸 회복으로 제시하면 fair-comparison 위반 + 구조적-floor 주장과 충돌 → reject 위험.
- **latency vs throughput:** 무한 MSHR은 *독립* miss의 throughput 페널티만 숨김. 단일 의존 접근의 per-access 직렬화 floor(3·t_burst, §5)는 MSHR 무관하게 잔존. 의존성 체인 비중 높은 mixed에서 무한 MSHR도 한계.
- **결론 반전 주의:** E2에서 DBX의 상대 gap이 MSHR↑로 크게 닫히면 "gap은 MLP-supply 한계(구조적 floor 아님)"가 되어 §1.4·§8 주장과 충돌. 결과 해석 시 Base 대비 상대량으로만 판단.

### 8.7 Oracle 스케줄러 역할 재정의 (§6 보정)

- §6.2 O2의 "infinite-D2PA" 하위 lever → **회복 lever 아님, 반증 대조군**으로 격하. (Obs-1: queue가 안 차므로 depth↑ 효용 ≈0 → 리뷰어의 "deeper D2PA queue" 제안을 정면 반박.)
- O2의 회복 성분은 idle-fill만 유효하나, 그것도 staged 데이터가 없으면(Obs-1) mixed 헤드룸 작음.
- O3(reorder)·O_full도 D≈1에서 inert → mixed 회복 ≈0 (SC3와 정합, 더 강화).
- **E1·E2가 본체, E3(Oracle 스케줄러)는 확인.** §6.7 측정 격자에 MSHR sweep 축(Base+DBX 대칭) + 큐/D2PA 점유 분포를 1급 metric으로 추가.

---

> 본 문서의 모든 구현 단계는 사용자 승인 후 진행한다. 현 단계 산출물은 설계·분석에 한정한다.
