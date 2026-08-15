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
// ACT 를 물리적으로 넣을 수 없기 때문이다. tRC = tRAS + tRPpb = 42 + 18 = 60 ns:
//
// RAAIMT  40 -> RFMTH 2.40 us  < 3.906 us  -> RFM 필요 (2025 12/16 Gb)
// RAAIMT  48 -> RFMTH 2.88 us  < 3.906 us  -> RFM 필요 (2025  8 Gb)
// RAAIMT 112 -> RFMTH 6.72 us  > 3.906 us  -> **RFM 불필요** (2022 12/16 Gb)
//
// 분기점 RAAIMT ~= 65. 즉 세대 차이는 "2.3배 빈도" 가 아니라
// **RFM off <-> on 의 질적 차이**다. 그것이 T3-4 의 실제 내용이다.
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
  {"Y5BP", {  40, 4, 2, 8, 2,  12288, false, "Rev G 2025-05"}},
  {"Y52N", {  40, 4, 2, 8, 2,  16384, true, "Rev G 2025-05"}},
  {"Y4BM", { 112, 4, 2, 8, 2,  12288, false, "Rev D 2022-08"}},
  {"Y42M", { 112, 4, 2, 8, 2,  16384, true, "Rev B 2022-11"}},
};

}  // namespace Ramulator
#endif
