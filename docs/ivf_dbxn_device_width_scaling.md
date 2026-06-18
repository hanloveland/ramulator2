# DBX_N IVF Scan — device-width scaling (x4 / x8 / x16)

작성: 2026-06-16 · 대상: `ndp_workload_trace_generator_parallel.py` (`ivf_scan_fp16_pch`, `generate_ivf_trace_fp16`)

## 1. 기존 DBX_N scaling 패턴 (분석)

DBX device 폭 x4/x8/x16 = generator의 `scaling_factor` 1/2/4 (`config_scale_factor`):

| | NDP_ACC_GRA | NUM_BANKGROUP | NUM_COL | gemv opsize | gemv n_per_acc |
|---|---|---|---|---|---|
| x4 (sf=1)  | 1 | 8 | 128 | 127 | 32 FP16 |
| x8 (sf=2)  | 2 | 8 | 128 | 63  | 64 FP16 |
| x16 (sf=4) | 4 | 4 | 256 | 63 + BG 8→4 | 128 FP16 |

핵심: **넓은 die는 column access당 NDP_ACC_GRA×(2/4×) 더 많은 FP16을 전송** → 같은 데이터를 **1/gra의 column access**로 처리. `gemv_pch`는 이를 opsize를 절반(127→63)으로, x16은 추가로 bankgroup을 절반(8→4)으로 흡수한다.

## 2. IVF에 적용한 scaling

IVF FP16 scan은 **4개 PV-group을 BG0–3에 두고 T_ADD 트리(BG0+=BG1, BG2+=BG3, BG0+=BG2)** 로 reduce하므로 gemv처럼 BG를 줄일 수 없다(트리에 4 BG 필요). 대신 **op_smsr/op_tadd를 device 폭으로 직접 스케일**:

```
gra      = NDP_ACC_GRA            # 1 / 2 / 4
op_smsr  = VPL // gra - 1         # 127 / 63 / 31   (VPL = 128 vectors/row, 고정)
op_tadd  = (VPL // gra)//4 - 1    # 31  / 15 / 7
_opsizes(n): eff = ceil(n/gra);  (eff-1, eff//4-1)   # partial row
```

`VPL`(행당 벡터 데이터 수)·DIMM-scaling·chunk/loop 구조는 불변(**work-conserving**) — 행당 **access 수만** 1/gra로 감소. AccInst RD opsize와 compute SMSR opsize가 모두 `op_smsr`을 공유하므로 일관성 유지(livelock 없음).

파일명: x4 = 기존 무태그(`ivf_scan_fp16[_dN]_<S>.txt`), x8/x16 = `ivf_scan_fp16_{x8,x16}[_dN]_<S>.txt`.

## 3. ⚠️ 실행에 필요한 config: `real_dq`

sim(DDR5-pCH.cpp:1883)은 **`org.real_dq` 값으로 NDP scaling 분기를 선택**한다:

| real_dq | m_ndp_scaling | NDP ctrl BG | NDP inst-mem BG | 매칭 generator(sf) |
|---|---|---|---|---|
| 4  | 1 | 5 | 4 | x4 (sf=1) |
| 8  | 2 | 5 | 4 | x8 (sf=2) |
| 16 | 4 | **1** | **0** | x16 (sf=4) |

generator의 `config_scale_factor(4)`가 NDP 제어 주소를 `NDP_CTRL_BG=1, NDP_INS_MEM_BG=0`로 **별도 할당**하며, 이는 sim의 x16 분기(`ndp_ctrl_access_bg=1, ndp_ins_mem_access_bg=0`)와 **정확히 일치**한다. 따라서 x8/x16 config는 preset 외에 **`real_dq: 8` / `real_dq: 16`** 을 반드시 설정해야 한다(안 그러면 sim이 x4 분기를 타 BG가 어긋나 NDP가 트리거되지 않음).

## 4. 검증 (standalone ramulator2, 100M d1, preset+real_dq 매칭)

| 100M d1 | real_dq | NDP ctrl BG | NDP Access | cycles | NDP BW (GB/s) |
|---|---|---|---|---|---|
| x4  | 4  | 5 | 40320      | 53544 | 115.9 |
| **x8**  | 8  | 5 | **20320 (½)** | **33322** | **187.6** |
| **x16** | 16 | **1** | **10336 (¼)** | **21919** | **290.2** |

- **x4**: 재생성이 기존 트레이스와 **byte-identical**(회귀 없음).
- **x8 / x16 모두 정상**: device 폭↑ → NDP access 1/2·1/4, cycle 단축, 유효 BW 상승(넓은 버스가 access당 더 많은 데이터 전송). x16의 NDP 제어 BG가 1로 잡혀(generator와 일치) 정상 실행.
- (초기 실패는 sim 한계가 아니라 **테스트 config의 `real_dq:4` 누락**이 원인이었음 — generator/ sim 모두 x16 제어주소를 별도 보유.)

## 5. 생성물
`generated_traces_ivf/ivf_scan_fp16_{x8,x16}[_dN]_{1M,10M,100M,1B}.txt` (각 20개, d1–d16).
생성: `generate_ivf_trace_fp16(ds, out, num_dimm, scaling_factor=2|4)`.
실행 시 config에 `preset: DDR5_16Gb_DBX_x8|x16` + `real_dq: 8|16` 설정 필수(§3).

## 6. 전체 스위프 결과 (1M/10M/100M/1B × x4/x8/x16, d1, nprobe=32)

NDP accesses (x4 → x8≈½ → x16≈¼):

| size | x4 | x8 | x16 |
|---|---|---|---|
| 1M   | 129,024   | 65,536    | 33,792   |
| 10M  | 409,600   | 206,848   | 105,472  |
| 100M | 1,290,240 | 650,240   | 330,752  |
| 1B   | 4,079,616 | 2,056,192 | 1,044,480|

Runtime (us) / NDP BW (GB/s) / Total DRAM Energy (uJ):

| size | RT x4 | RT x8 | RT x16 | BW x4 | BW x8 | BW x16 | E x4 | E x8 | E x16 |
|---|---|---|---|---|---|---|---|---|---|
| 1M   | 77.6  | 48.9  | 37.4  | 106.6 | 172.0 | 231.5 | 3069  | 1667  | 1343  |
| 10M  | 240.8 | 150.1 | 107.2 | 109.0 | 176.7 | 252.3 | 9555  | 5117  | 3897  |
| 100M | 726.7 | 436.7 | 290.7 | 113.8 | 190.9 | 291.8 | 29099 | 15066 | 11000 |
| 1B   | 2278.7| 1371.3| 909.1 | 114.8 | 192.2 | 294.6 | 91338 | 47261 | 34341 |

**vs x4** — speedup: x8 1.59–1.66×, x16 2.07–2.51× · energy-saving: x8 1.84–1.93×, x16 2.29–2.66×
(이득은 dataset↑일수록 커짐). 에너지 breakdown(uJ)에서 Background/Command/DQ는 폭↑에 따라 감소(접근↓·runtime↓),
NDP-ops(compute)만 소폭 증가(동일 연산 + idle 회계) → 합계는 감소. 데이터: `run_ivf_scan_eval/dbxn_width_summary.csv`,
`dbxn_width_tables.txt`; 드라이버 `run_dbxn_width.py`.
