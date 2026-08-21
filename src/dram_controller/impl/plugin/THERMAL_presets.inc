// 생성물 — 직접 편집하지 마십시오. `python3 scripts/gen_presets.py` 로 재생성.
//   원본: params/thermal.csv
#ifndef RAMULATOR_THERMAL_PRESETS_INC
#define RAMULATOR_THERMAL_PRESETS_INC
#include <map>
#include <string>

namespace Ramulator {

// # ⚠⚠ [ERRATA E-10 / 교차검증 D2] **theta_eff = theta_JC || theta_JB 는 theta_JA 가 아니다.**
// #   두 값은 각각 자기 경계를 등온으로 고정한 조건에서 정의된 특성값이므로(JESD15-3)
// #   병렬 합성은 "케이스와 보드 양쪽에 동시에 이상적 방열기" 라는 가정이고 실제
// #   열저항의 **엄격한 하한**이다. 1.94 °C/W 로 계산한 ΔT 는 한 자릿수 과소평가다.
// #   -> `theta_JA_forced` / `theta_JA_natural` 을 [EST] 로 두어 **밴드**를 프로그램적으로
// #      낼 수 있게 한다. 산문 주석에만 두면 스크립트가 쓸 수 없다 (그게 D2 잔여였다).
// #   label 컬럼은 theta_JC/theta_JB 에 대한 것이다 — theta_JA_* 는 **[EST]** 다.
// # ---------------------------------------------------------------------------
// # P4-17 / P7-01 : 패키지 열저항 (°C/W)
// #
// # [DS-A] Table 14
// #
// # ⚠ **데이터시트가 "reference only
// #   명시한다.** 논문에서 인용할 때 이 문구를 반드시 각주로 함께 달 것 —
// #   실측이 아니라 모델값이고
// #
// # lumped RC 모델 ([REF] §4.1):
// #     T_junction = T_ambient + P_pkg x theta_eff
// #     theta_eff  = theta_JC || theta_JB
// #
// #   441-ball EK: 2.8 || 6.3 = 1.94 °C/W
// #
// # ⚠⚠ **theta_eff 는 theta_JA 가 아니다.** 이 줄은 한때 "상단 방열 + 보드 방열 병렬"
// #   이라고 적혀 있었는데
// #
// #   theta_JC 와 theta_JB 는 각각 **자기 등온 경계**(케이스 냉각판 / 보드 링)에 대해
// #   정의된 JESD15-3 2-저항 네트워크의 내부 저항이다. 자유 주위공기로 가는 병렬
// #   경로가 아니다. 둘을 병렬로 합치는 것은 **양면에 이상적 방열기가 동시에 붙어
// #   있다**고 가정하는 것과 같고
// #   ("저프로파일 1.1 mm 라 heatsink 볼륨이 사실상 없다")과 정면으로 충돌한다.
// #
// #   따라서 1.94 °C/W 는 **theta_JA 의 엄격한 하한**이다. 참고로 2-저항 분해 기준
// #   theta_JA 는 강제대류 ~28 °C/W
// #   후처리(P4-17)는 [REF] §4.1 의 식을 그대로 상속하되 이 사실을 매 출력에 경고한다.
// #
// # ⚠ 별개로
// #   공유 PCB 를 지나 패키지 간 열 결합을 만들고
// #
// # ⚠ 저프로파일(1.1 mm)이라 heatsink 볼륨이 사실상 없고
// #   45–55 °C 가 현실이다. 14 x 90 mm SOCAMM 에 441-ball EK 4개면 면적의 62% 가
// #   DRAM 이다. 85 °C 임계를 넘는 조건이 존재함을 보이는 것이 P7 의 목표다.
// #
// # `dies` = 패키지 안의 die 수. **주의**: 이것은 `org.csv` 의 `dies_per_rank` 와
// #   다른 축이다 — 여기서는 열원의 개수
// #   패키지 전력은 그 패키지에 속한 **채널**의 전력 합으로 구한다.
// # ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// P7-01 : 패키지 열저항 프리셋
//
// ⚠⚠ **theta_eff 는 theta_JA 가 아니라 그 하한이다** (ERRATA E-10).
//   그래서 이 표는 **세 값을 함께** 낸다 — theta_eff(하한) / theta_JA_forced /
//   theta_JA_natural. `thermal_model.cpp` 의 `theta_source` 파라미터가 고르며,
//   하한 하나로 완료 판정을 하는 것을 막는 것이 요점이다.
//   theta_JC / theta_JB 는 [DS] 이지만 **theta_JA_* 는 [EST]** 다.
//
// ⚠ theta 가 빈 칸인 행은 **여기 없다.** 미공개 패키지(496ball_ZX,
//   socamm2_16high_stack)로는 어떤 결과도 낼 수 없고, 그 사실을 표에서 그 행이
//   빠지는 것으로 강제한다 — config 에서 그 이름을 쓰면 런타임에 거부된다.
// ---------------------------------------------------------------------------
struct ThermalPreset {
  double theta_JC;          // [DS]  junction-to-case      (°C/W)
  double theta_JB;          // [DS]  junction-to-board     (°C/W)
  double theta_eff;         // [DERIVED] theta_JC || theta_JB — **theta_JA 의 하한**
  double theta_JA_forced;   // [EST] 강제대류
  double theta_JA_natural;  // [EST] 자연대류
  int    dies;              // 패키지 안의 열원 die 수
};

inline const std::map<std::string, ThermalPreset>& thermal_presets() {
  static const std::map<std::string, ThermalPreset> t = {
    {"315ball_DS", {5.2, 11.2, 3.551219512195122, 28.0, 125.0, 1}},   // SDP. 단일 die
    {"441ball_EK", {2.8, 6.3, 1.9384615384615382, 28.0, 125.0, 2}},   // DDP **컴포넌트** 패키지. [REF] §4.1 의 T3-5 앵커가 이것이다. ⚠ SOCAMM2 **모듈** 패키지가 아니다 — ERRATA E-5 가 SOC
    {"561ball_CZ", {4.9, 14.3, 3.6494791666666666, 28.0, 125.0, 2}},   // DDP. 소형 패키지라 θ_JB 가 나쁘다
  };
  return t;
}

}  // namespace Ramulator

#endif  // RAMULATOR_THERMAL_PRESETS_INC
