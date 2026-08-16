// 생성물 — 직접 편집하지 마십시오. `python3 scripts/gen_presets.py` 로 재생성.
//   원본: params/rfm.csv
#ifndef RAMULATOR_RFM_PRESETS_INC
#define RAMULATOR_RFM_PRESETS_INC
#include <map>
#include <string>

namespace Ramulator {

// ---------------------------------------------------------------------------
// P5-04 : RFM / RAA 파라미터
//
// ⚠⚠ **RAAIMT 은 밀도의 함수가 아니다** (ERRATA E-3).
//
// [REF] §2.1 은 "8 Gb 48 vs 16 Gb 112 -> 밀도를 올리면 RFM 부담이 **줄어드는**
// 비직관적 방향" 이라고 적는다. 그 비교는 **2025년 8 Gb die 와 2022년 12/16 Gb die
// 를 비교한 인공물**이다. 동일 세대(2025 Rev G) 안에서는
//
// 8 Gb 48  ->  12 Gb 40  ->  16 Gb 40
//
// 으로 밀도가 오르면 RFM 압력도 **오른다** — 평범하고 단조롭다.
// RAAIMT 은 die 리비전별 array 취약성을 따라가며 밀도와 무관하다.
// 따라서 이 표는 **밀도가 아니라 die 로 색인한다.**
//
// ⚠ **더 강한 대체 논거 — RFMTH 게이트** (이것을 논문에 쓸 것):
//
// RFMTH  = RAAIMT x tRC(abs min)
// tREFIe = tREFI / refresh-rate multiplier   (1x 에서 3906.25 ns)
//
// `tREFIe <= RFMTH` 면 **RFM 자체가 불필요**하다 — refresh 주기 안에 RAAIMT 개의
// ACT 를 물리적으로 넣을 수 없기 때문이다.
//
// ⚠⚠ **RFMTH 식에 banks_per_counter 가 빠져 있었다** (P5 교차검증 CRITICAL).
// 카운터 1개가 bank 2개를 덮으므로(E-3) 충전율은 1/tRC 가 아니라 2/tRC 다 —
// 두 bank 를 번갈아 activate 하면 tRC 하나에 카운터가 2 오를 수 있다.
//
// RFMTH = RAAIMT x tRC / banks_per_counter
//
// tRC = 61.0 ns (8533)
// RAAIMT  40 -> 1.219 us -> RFM 필요
// RAAIMT  48 -> 1.463 us -> RFM 필요
// RAAIMT 112 -> 3.414 us -> **RFM 필요**   <- 보정 전에는 6.83 us 로 "불필요" 였다
//
// **다섯 die 가 전부 RFM 이 필요하다.** 한때 이 표가 "2022 세대는 RFM 불필요" 라고
// 적었고 그것이 T3-4 의 헤드라인이었는데
// 분기점은 RAAIMT ~= 128 이고 어떤 die 도 거기 미치지 않는다.
//
// ⚠ **어느 두 bank 가 한 카운터를 공유하는지는 [EST] 다** (P5 교차검증 P5-RAA-5).
// 모델은 `counter = flat_bank_id / 2` 로 **인접 flat bank** 를 묶는다
// — BG mode 에서 (BG0
// 데이터시트는 "1 of 8" 이라고만 적고 **어느 짝인지는 규정하지 않는다.**
// 대안은 bankgroup 을 가로지르는 짝(예: (BG0
// bankgroup 에 치우친 워크로드에서 RFM 빈도가 달라진다.
// -> 짝 구성은 sweep 축이어야 한다. 현재는 인접 묶음 고정 [EST].
//
// ⚠ **RAA counter 는 전 밀도 공통으로 2 bank 당 1개이고 lock 되어 있다** (E-3 부수 정정).
// [REF] 는 8 Gb 만 "2 bank 당 1개" 로 적고 12/16 Gb 는 "미명시" 라 했으나
// MR57 OP[5:4]=00b 가 기본값이고 OP[3:2]=00b 라 1-of-16 설정이 금지된다.
// -> counters_per_rank = 16 bank / 2 = 8
//
// `RAADEC_mult` = RAADEC / RAAIMT.  [REF] 는 2 로 적는다. JEDEC 통상은 1 이므로
// P5-09 에서 양안 sweep 한다 — 이 값이 RFM 빈도를 직접 2배 가른다.
//
// `RAAMMT` = RAAIMT x RAAMULT  [DERIVED] — 이 값을 넘으면 ACT 가 hard block 된다.
// ---------------------------------------------------------------------------
// === 2025 Rev G 세대 — 동일 세대 비교의 기준. 이것을 쓸 것 ===

// RAAMMT = RAAIMT x RAAMULT  [DERIVED]
// RAADEC = RAAIMT x RAADEC_mult
// RFMTH  = RAAIMT x tRC(abs min)   -- tREFIe <= RFMTH 면 RFM 자체가 불필요
struct RfmSpec {
  int RAAIMT, RAAMULT, RAADEC_mult, counters_per_rank, banks_per_counter;
  int density_Mb; bool arfm; const char* doc_rev;
};

// ⚠ **die 로 색인한다 — 밀도가 아니다** (ERRATA E-3).
inline const std::map<std::string, RfmSpec> rfm_presets = {
  {"Y52Q", {  48, 4, 2, 8, 2,   8192, true, "Rev G 2025-05"}},
  {"Y5BP", {  40, 4, 2, 8, 2,  12288, true, "Rev G 2025-05"}},
  {"Y52N", {  40, 4, 2, 8, 2,  16384, true, "Rev G 2025-05"}},
  {"Y4BM", { 112, 4, 2, 8, 2,  12288, false, "Rev D 2022-08"}},
  {"Y42M", { 112, 4, 2, 8, 2,  16384, true, "Rev B 2022-11"}},
};

}  // namespace Ramulator
#endif
