// 생성물 — 직접 편집하지 마십시오. `python3 scripts/gen_presets.py` 로 재생성.
//   원본: params/refresh_budget.csv
#ifndef RAMULATOR_REFRESH_BUDGET_PRESETS_INC
#define RAMULATOR_REFRESH_BUDGET_PRESETS_INC
#include <cmath>
#include <vector>

namespace Ramulator {

// ===========================================================================
// [P5-10] Table 239 — REFRESH Command Timing Constraints (기계 판독 가능판)
//
// ⚠⚠ **[2026-08-28 / D2] 출처의 범주를 명시한다 — 한 라운드가 "코퍼스에 근거가 0 줄" 이라고
// 지적했고
// 측정: `CAMM Spec` 12 문서 + Micron 데이터시트 3 종에서 `Table 239` **0 회**
// `postpone` **0 회**
// 그러나 `Table 239` 는 **DRAM 소자 표준(JESD209-5C)의 표**이고
// 모듈 표준에서 소자 refresh 명령 타이밍 표를 찾는 것은 처음부터 범주 오류다.
// -> 출처는 `[DS-SKX] SK hynix H58G56CK8BX146 Rev 1.0 2024-03` 이고 그 문서가
// **JESD209-5C 본문을 재수록**한다 (REF_ERRATA 에 축자 인용 3 곳이 남아 있다).
//
// ⚠ **진짜 잔여는 다르다: 그 PDF 가 이 머신에 없다.** 보유 데이터시트는 Micron 3 종뿐이므로
// `[DS-SKX]` 의 축자를 **여기서 재검증할 수 없다.** 값이 지어낸 것이라는 근거는 없고
// (ERRATA 가 축자를 인용한다) 등급도 `[DS-SKX]` 로 문서를 특정하고 있으나
// **재현 가능성이 없는 상태**다.
// -> X 과제: `[DS-SKX]` 또는 `JESD209-5C` 확보. 그때까지 이 파일의 값을 논문에 인용할 때는
// **"SK hynix 데이터시트의 JESD209-5C 재수록 경유"** 라고 출처 경로를 밝힐 것.
// ⚠ 같은 지적이 `params/timing_refresh.csv` 의 `tRFMab`/`tRFMpb` 에도 걸린다 (R3-COMP-07) —
// 그 두 컬럼은 Micron 3 종이 **아예 인쇄하지 않는다**. 그쪽은 별 항목으로 표시한다.
// ===========================================================================
//
// ## 왜 이 파일이 필요한가
//
// 이 사다리는 그동안 `params/timing_refresh.csv` 의 **산문 주석에만** 있었다
// (ERRATA E-12 (5)). 그래서 코드는 `max_postpone` 을 **자유 파라미터**로 두고 기본값 0
// 을 썼고
// **"산문에만 두면 스크립트가 쓸 수 없다"** 유형이다.
//
// ## 컬럼
//
// mr4_code                 MR4 OP[4:0] (스펙 표기 그대로)
// rm_interval              Refresh Multiplier — **간격(interval) 배수**다.
// tREFIe = tREFI x rm_interval. (Table 70 NOTE 1)
// rate_mult                우리 파라미터 `refresh_rate_multiplier` 의 값 = 1/rm_interval.
// ⚠ **두 규약이 역수 관계다** (ERRATA E-7 (3b)). 이 컬럼이
// 그 변환을 한 자리에 고정한다 — 코드가 매번 뒤집지 않게.
// max_pulled_or_postponed  ★ **pulled-in 과 postponed 의 합산 한도**다. 원문 컬럼 제목이
// "Max. No. of pulled-in **or** postponed REFab" 이므로 둘을
// 따로 세는 것이 아니다. 초판 문서가 "postpone 8 / pull-in 8" 로
// 적었던 것은 오독이었다 (E-12 (5)).
// max_interval_multiple    REFab 두 개 사이 최대 간격 = 이 값 x **tREFIe** (tREFI 아님).
// ★ 전 행에서 `= max_pulled_or_postponed + 1` 이다 —
// `family_refresh_budget()` 불변식이 그것을 고정한다.
// max_burst                'burst' 안의 최대 REFab 수. **전 배수 공통 16**.
// burst_window             'burst' 구간의 정의. 8x~1x 는 `2*tREFI`
// **0.7x 이하는 `max(2*tREFIe
// derating                 그 코드가 core timing derating 을 요구하는가 (0.25x/0.125x 두 쌍).
//
// ## 규범 주의사항
//
// ⚠ NOTE 1 (열 전이): postponed 는 새 phase 로 **이어지지만** (단조 감소로 새 요구를
// 만족시켜야 한다)
// controller must count the number of pulled-in refresh commands as **zero**
// of remaining pulled-in refresh commands in previous thermal phase."*
// -> 구현: MR4 배수가 바뀌면 **credit(음수 debt)을 0 으로 리셋**하고 debt(양수)는 유지한다.
// ⚠ NOTE 2: 컨트롤러는 MR4 가 보고한 것보다 **같거나 짧은** 주기를 쓸 수 있다. 짧게 쓰면
// **그 행의 요구가 적용된다**. 즉 이 표는 "컨트롤러가 실제로 쓰는 배수" 로 조회해야 하고
// "소자가 보고한 배수" 로 조회하면 안 된다.
// ⚠ NOTE 3: 스펙을 초과하는 **extra refresh** 는 허용되고 **postponed/pulled-in 으로
// 세지 않는다**. -> SRX 직후 필수 REF(§7.5.4)가 예산을 건드리지 않는 근거다.
// ⚠ §7.5.1 본문: Self-Refresh 를 나온 뒤 postponed 총수는 **8 을 절대 넘지 못한다**
// ("will never exceed 8")
// 변하지 않는다**. -> 배수별 한도와 별개로 **절대 상한 8** 이 있다.
// ⚠ `00000B`(Low temp. Limit) 과 `11111B`(High temperature operating limit exceeded) 는
// 전 컬럼이 `N/A` 다 — 동작 조건이 아니라 **경보**이므로 이 표에 행을 두지 않는다.
// 그 두 코드로 조회하면 로더가 거부해야 한다 (조용히 1x 로 떨어지면 안 된다).
//
// 출처: [DS-SKX] LPDDR5X Spec Rev 1.0 (JEDEC C 반영) §7.5.1 **Table 239** — 원문 직접 확인.
// ⚠ 이 문서는 JEDEC 재수록본이다. 인용은 `... (via [DS-SKX])` 로 병기할 것 —
// LPDDR5 JEDEC 1 차 원문은 코퍼스에 없다 (E-16 / R-04 (c)).
// ⚠ 원문 오타: `00010B` 행의 Refresh Interval 이 `6 x tRFFI` 로 인쇄돼 있다 (`tREFI` 오타).
// 같은 열의 다른 12 행은 전부 `tREFI` 다. E-16 (1).
// ---------------------------------------------------------------------------

struct RefreshBudget {
  const char* mr4_code;
  double rm_interval;   // MR4 의 **간격** 배수 (tREFIe = tREFI x this)
  double rate_mult;     // 우리 `refresh_rate_multiplier` (= 1/rm_interval)
  int    max_pulled_or_postponed;   // pulled-in + postponed **합산** 한도
  int    max_interval_multiple;     // REFab 간 최대 간격 / tREFIe  (= 한도 + 1)
  int    max_burst;                 // 'burst' 내 최대 REFab (전 배수 16)
  bool   derating;                  // core timing derating 요구 여부
};

inline static const std::vector<RefreshBudget> refresh_budgets = {
  {"00001B", 8.0, 0.125, 1, 2, 16, false},
  {"00010B", 6.0, 0.1667, 1, 2, 16, false},
  {"00011B", 4.0, 0.25, 2, 3, 16, false},
  {"00100B", 3.3, 0.303, 2, 3, 16, false},
  {"00101B", 2.5, 0.4, 3, 4, 16, false},
  {"00110B", 2.0, 0.5, 4, 5, 16, false},
  {"00111B", 1.7, 0.5882, 5, 6, 16, false},
  {"01000B", 1.3, 0.7692, 6, 7, 16, false},
  {"01001B", 1.0, 1.0, 8, 9, 16, false},
  {"01010B", 0.7, 1.4286, 8, 9, 16, false},
  {"01011B", 0.5, 2.0, 8, 9, 16, false},
  {"01100B", 0.25, 4.0, 8, 9, 16, false},
  {"01101B", 0.25, 4.0, 8, 9, 16, true},
  {"01110B", 0.125, 8.0, 8, 9, 16, false},
  {"01111B", 0.125, 8.0, 8, 9, 16, true},
};

// [P5-10] `refresh_rate_multiplier` 로 Table 239 행을 찾는다.
//   ⚠ **없으면 nullptr 을 낸다 — 1x 로 조용히 떨어지지 않는다.** 그것이 이 저장소가
//     반복해 겪은 "침묵의 기본값" 유형이고, 여기서 그러면 예산이 8 로 커져
//     **스펙 위반을 위반으로 보고하지 못한다** (한도가 느슨해지는 방향이다).
//   ⚠ `derating` 이 다른 두 행은 같은 rate_mult 를 가지므로 첫 일치(= derating 없음)를
//     반환한다. derating 여부는 core timing 쪽 관심사다.
//   ⚠ 부동소수 비교이므로 상대 허용오차를 쓴다 (3.3x -> 0.303 처럼 스펙이 반올림한
//     값을 CSV 가 그대로 담기 때문이다).
inline const RefreshBudget* find_refresh_budget(double rate_mult) {
  for (const auto& b : refresh_budgets) {
    if (std::fabs(b.rate_mult - rate_mult) <= 5e-3 * std::max(1.0, rate_mult))
      return &b;
  }
  return nullptr;
}

}       // namespace Ramulator
#endif  // RAMULATOR_REFRESH_BUDGET_PRESETS_INC
