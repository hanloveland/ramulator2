# AsyncDIMM IVF: per-bank read 파이프라이닝 개선

작성일: 2026-06-16 · 대상: `src/dram_controller/impl/asyncdimm_nma_controller.cpp`

## 1. 요약

AsyncDIMM의 NMA가 IVF FP16 스캔에서 DBX-DIMM보다 **느렸던** 원인이
"BARRIER 과동기화"나 클럭 차이가 아니라, **NMA 컨트롤러가 bank당 동시에 outstanding read를
1개만 허용(depth-1)** 하는 모델링 제약 때문임을 규명했다.

이 제약을 풀어 **같은 bank에서도 DDR5 column read를 tCCD(8) 간격으로 파이프라인**하도록
수정한 결과:

- IVF 전 20케이스에서 **1.10×~1.81× (평균 ~1.37×)** 단축
- **AsyncDIMM이 20케이스 전부에서 DBX보다 빨라짐 (1.05×~2.40×)** — 기존의 역설 해소
- read당 drain 비용 **13.5 → 9.1 cyc/read** (DBX 9.0과 동일 수준), 1B d1 BW **86.5 → 124.7 GB/s**

work는 완전히 보존 (read 수 동일, DIMM 2배당 cycle ~절반 정상 스케일).

## 2. 근본 원인

### 2.1 증상
순수 NDP IVF에서 NMA가 전체 cycle의 **~94%를 NMA_BAR**(read-drain barrier) 상태로 소비.
read 수·ACT/PRE 수는 DBX와 동일한데 read당 drain이 13.5 cyc (DBX는 9.0, nBL=8이 바닥).

### 2.2 메커니즘 (1M d1 기준, NMA state 추적으로 확인)
```
RUN(7) → BAR(6865) → WAIT(124)×3(T_ADD) → DONE
                ↑ 단일 read-drain barrier가 전체의 91%
```
read는 4 bank(BK3 × BG0-3)에만 집중되고, 각 bank는 RD 발행 후 데이터가
돌아올 때(nCL+nBL=48 cyc)까지 다음 명령을 못 냄:

- `try_issue_from_req_fifo()` / `try_issue_nma_command()`: `if (req.data_pending) return false;`
  → 데이터 대기 중인 bank 스킵
- RD 발행 시 `req.data_complete_clk = m_clk + nCL + nBL`, FIFO에서 pop 안 함
- `process_nma_data_completions()`: 데이터 도착 후에만 front pop

결과: bank당 throughput = 1 read / 48 cyc. 4 bank 병렬 → 4 read / 48 cyc =
**12 cyc/read** (관측 13.5 = +ACT 버블). DQ 버스 바닥(nBL=8)을 채우려면
48/8 = **6 bank**가 각각 1 read in-flight여야 하는데 IVF는 4 bank만 사용.

실제 DDR5는 열린 row에 RD를 tCCD(8)마다 연속 발행할 수 있고 데이터는 버스에서
파이프라인된다. 즉 depth-1 제약은 **실제 DRAM보다 과보수적인 모델링 아티팩트**였다.
명령 타이밍(tCCD/tRCD)은 이미 `check_ready()`가 강제하므로 depth-1 가드는 중복이자
더 엄격한 추가 제약이었다.

## 3. 수정 (`NMA_PIPELINE_READS`)

토글 플래그 `static constexpr bool NMA_PIPELINE_READS = true;` (기본 ON).

기존 "front만 보고 data_pending이면 스킵" 대신, **bank FIFO에서 첫 번째 미발행(non-pending)
req를 스캔해 발행**한다. 발행된(data_pending) req는 FIFO에 그대로 남아:
- barrier(`all_req_buffers_empty`)가 outstanding을 계속 인식
- `process_nma_data_completions()`가 도착 순서대로(같은 bank는 발행 순=완료 순) front pop

명령 발행 **순서는 보존**(첫 미발행 = front-most 미발행)되고, `check_ready()`가
tCCD로 페이싱하므로 같은 bank read가 파이프라인된다. 두 발행 경로 모두 패치:
`try_issue_nma_command()`(비concurrent) + `try_issue_from_req_fifo()`(concurrent).

> 주의: IVF run은 config `concurrent_mode_enable: true`라 **concurrent 경로**가 실제
> read를 발행한다. 첫 시도에서 비concurrent 경로만 고쳐 효과가 0이었음(교훈).

## 4. 결과 (IVF FP16, d1~d16, rank0 기준 work-conserving)

cycle 수 (낮을수록 좋음):

| dataset | DIMM | Async 이전 | Async 파이프 | 개선 | DBX | vs DBX |
|---|---|---|---|---|---|---|
| 1M   | d1  | 7,559   | 5,591   | 1.35× | 6,227   | 1.11× |
| 1M   | d2  | 4,399   | 3,423   | 1.29× | 4,267   | 1.25× |
| 1M   | d4  | 2,859   | 2,363   | 1.21× | 3,339   | 1.41× |
| 1M   | d8  | 2,031   | 1,125   | 1.81× | 2,103   | 1.87× |
| 1M   | d16 | 1,213   | 1,101   | 1.10× | 2,639   | 2.40× |
| 10M  | d1  | 23,825  | 16,624  | 1.43× | 17,483  | 1.05× |
| 10M  | d2  | 12,420  | 8,506   | 1.46× | 9,895   | 1.16× |
| 10M  | d4  | 6,267   | 4,699   | 1.33× | 5,483   | 1.17× |
| 10M  | d8  | 3,878   | 3,106   | 1.25× | 4,080   | 1.31× |
| 10M  | d16 | 2,874   | 2,490   | 1.15× | 3,839   | 1.54× |
| 100M | d1  | 72,333  | 50,169  | 1.44× | 53,545  | 1.07× |
| 100M | d2  | 36,359  | 25,096  | 1.45× | 27,286  | 1.09× |
| 100M | d4  | 18,501  | 13,572  | 1.36× | 15,431  | 1.14× |
| 100M | d8  | 9,721   | 7,241   | 1.34× | 8,944   | 1.24× |
| 100M | d16 | 5,622   | 4,374   | 1.29× | 5,567   | 1.27× |
| 1B   | d1  | 226,853 | 157,344 | 1.44× | 171,835 | 1.09× |
| 1B   | d2  | 114,195 | 79,249  | 1.44× | 87,409  | 1.10× |
| 1B   | d4  | 57,113  | 39,926  | 1.43× | 43,767  | 1.10× |
| 1B   | d8  | 29,057  | 20,725  | 1.40× | 23,319  | 1.13× |
| 1B   | d16 | 15,458  | 11,453  | 1.35× | 13,047  | 1.14× |

Bandwidth (GB/s, 파이프 버전):

| dataset | d1 | d2 | d4 | d8 | d16 |
|---|---|---|---|---|---|
| 1M   | 111.8 | 187.0 | 283.5 | 630.7 | 716.1 |
| 10M  | 118.9 | 233.0 | 423.4 | 659.6 | 854.5 |
| 100M | 123.8 | 247.8 | 460.7 | 871.7 | 1459.0 |
| 1B   | 124.7 | 247.9 | 492.5 | 951.2 | 1728.2 |

(이전 1B d1 BW = 86.5 → 124.7, +44%)

### 1B d1 state-cycle 분해 (전/후)

| | 이전 | 파이프 |
|---|---|---|
| 총 cycle | 226,853 | 157,344 |
| BAR (read-drain) | 212,826 | 143,830 |
| WAIT (T_ADD compute) | 11,856 | 11,856 |
| RUN | 1,704 | 1,167 |
| cyc/read | 13.5 | 9.1 |
| NMA ACT | 232 | 207 |

## 5. 해석

1. depth-1 read 제약 하나가 IVF를 30~45% 느리게 만들고 있었다.
2. 제약 해제 후 AsyncDIMM read-drain(9.1)이 DBX(9.0)와 동일 수준이 되고, 그 위에서
   **AsyncDIMM의 가벼운 compute(WAIT 11,856) < DBX의 self_exec 동기화 오버헤드(~24,084)**
   차이가 드러나 AsyncDIMM이 전 케이스에서 앞선다.
3. **DIMM 수가 많을수록 AsyncDIMM 우위 확대** (d16: 1.14×~2.40×). 유닛당 work가 작아질수록
   DBX의 self_exec_done/self_exec_barrier 동기화 비중이 커지기 때문. self-execution 이점이
   여기서 가시화된다.

## 6. 남은 갭 / 향후

- 파이프 후에도 9.1 vs nBL=8 바닥. 원인: concurrent mode가 REQ FIFO를 8→4로 halving
  (논문 §V.B.2). **호스트 트래픽이 없는 순수 NDP인데도** 4로 깎여 단일 bank가 48-cyc를
  다 못 가린다(6개 필요). 순수 NDP에서 halving 해제 시 8 cyc/read에 더 근접 가능.
- GEMV 등 다른 워크로드 회귀 검증 필요(GEMV는 이미 32 bank를 써서 8 cyc/read 달성 중이라
  영향 적을 것으로 예상).
- 토글: `NMA_PIPELINE_READS=false`로 기존(depth-1) 동작 복원 가능.

## 7. 재현

```bash
# 컨테이너(gem5_kvm)에서 빌드
docker exec gem5_kvm bash -lc 'cd /home/mklee/sim_env/ramulator2/build && make -j$(nproc)'
# 실행 (config의 절대경로를 컨테이너 경로로 치환 필요)
sed 's#/home/mklee/project/ecc_dimm/#/home/mklee/sim_env/#g' \
  generated_traces_ivf/configs_async/ivf_async_1B_d1.yaml > /tmp/cfg.yaml
docker exec gem5_kvm bash -lc 'cd /home/mklee/sim_env/ramulator2 && \
  LD_LIBRARY_PATH=$PWD ./build/ramulator2 -f <ctr-path-cfg>'
```
파이프 버전 로그: `generated_traces_ivf/sim_logs_async_pipe/`
