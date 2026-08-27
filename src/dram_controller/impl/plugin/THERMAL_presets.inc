// 생성물 — 직접 편집하지 마십시오. `python3 scripts/gen_presets.py` 로 재생성.
//   원본: params/thermal.csv
#ifndef RAMULATOR_THERMAL_PRESETS_INC
#define RAMULATOR_THERMAL_PRESETS_INC
#include <map>
#include <string>

namespace Ramulator {

// # ⚠⚠ [ERRATA E-10 / 교차검증 D2] **theta_eff = theta_JC || theta_JB 는 theta_JA 가 아니다.**
// #   두 값은 각각 자기 경계를 등온으로 고정한 조건에서 정의된 특성값이므로(JESD15-3)
// #   병렬 합성의 정확한 가정은 **"케이스와 보드가 같은 온도(TC = TB)"** 다 — 벤더 2식
// #   (tn0008 EQ1/EQ2)에 그 조건을 넣으면 f_iso = θJB/(θJC+θJB) 이고 ΔT 가 **정확히**
// #   P x (θJC ∥ θJB) 가 된다 (R-03
// #   ⚠ 종전 표현 "양쪽에 동시에 이상적 방열기" 는 부정확했다.
// #   -> 병렬합이 내는 것은 **junction-to-boundary** 상승이고 junction-to-ambient 가 아니다.
// #      "접합이 케이스/보드보다 3.8 °C 뜨겁다" 는 정당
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
// #   경로가 아니다. ✅ [R-03] 정확한 가정은 **TC = TB** 다 (위 유도 참조) — "양면 이상적
// #   방열기" 가 아니다. 그 구별이 중요한 이유: TC = TB 가정은 **저프로파일 조건과
// #   충돌하지 않는다**(냉각판이 없어도 케이스와 보드가 같은 온도일 수 있다). 충돌하는
// #   것은 그 ΔT 를 **ambient 대비**로 읽는 것이고
// #
// #   따라서 1.94 °C/W 는 **theta_JA 의 엄격한 하한**이다.
// #   후처리(P4-17)는 [REF] §4.1 의 식을 그대로 상속하되 이 사실을 매 출력에 경고한다.
// #
// #   ★ **JESD15-3 원문으로 확증됐다** (2026-08-23 교차검증). 인용 가능한 축자:
// #     §3.1 *"Excluding the single-parameter metrics such as θJA…"* /
// #     *"The environmental conditions themselves are not a part of the model and must be
// #      specified by the user in terms of boundary conditions"* /
// #     §6.3.4 *"The case and board nodes … are
// #
// #   ⚠⚠ **그러나 "한 자릿수(약 10배) 과소평가" 라는 배수 주장의 근거를 갈아끼워야 한다**
// #     (WEB-15). JESD15-3 §7.2 자신의 예제는 그 배수를 뒷받침하지 **않는다**:
// #     그 예제(Tj=76.1 °C)의 유효 θ 23.05 vs 병렬합 3.71 = **6.2배**인데
// #     Tb=60 °C (보드 30 °C 예열)를 외부에서 강제한 조건이다. Tb=Tamb 로 보정하면
// #     **2.75배**로 줄어든다. 배수를 뒷받침하는 것은 표준이 아니라 **실측 DRAM FBGA
// #     데이터시트 밴드**다 (아래).
// #
// # ⚠⚠ **`theta_JA_forced` / `theta_JA_natural` 컬럼명은 레거시다 — 값의 정체를 오도한다.**
// #   (2026-08-23
// #    걸쳐 있어 그대로 두고
// #
// #   이 두 값은 **JESD51 표준환경에서 측정된 θJA 가 아니다.** 그것으로 읽으면 반박된다:
// #     비교 가능한 실측 DRAM FBGA θJA — 정지공기 **28.7–51.2 °C/W**
// #     1–2 m/s **22.0–36.9 °C/W** (Micron 32Gb TwinDie DDR4 Table 5
// #     Alliance AS4C4G8D4 Table 6). 우리 125 는 그 최악값의 **2.4배**다.
// #
// #   이 두 값의 실제 정체는 **밀집 모듈 in-situ 유효 열저항 추정치**다. 유도:
// #     JESD51-7 시험보드는 76.20 x 114.30 mm = **8709 mm²** 를 패키지 **1개**가 독점한다.
// #     SOCAMM 은 14 x 90 mm = 1260 mm² 를 **4개**가 공유한다 (~315 mm²/pkg
// #     JESD15-3 Table 1 의 자연대류 h = 2–30 W/m²K 를 14 x 14 mm mold cap 에 적용하면
// #     상단 경로만으로 **170–2551 °C/W** 다. 즉 125 는 표준환경 θJA 로서는 과대하지만
// #     **밀집 모듈 in-situ 값으로서는 도달 가능한 범위**다.
// #   -> 논문에서 이 값을 인용할 때 **반드시 "in-situ 유효값 [EST]"** 로 쓸 것.
// #      "JEDEC θJA" 로 쓰면 위 밴드로 즉시 반박된다.
// #   ⚠ `theta_JA_forced = 28` 은 실측 밴드 22–37 안에 있어 그대로 방어 가능하다.
// #   ⚠ **typ 과 max 를 직접 배율 비교하지 말 것** — Alliance 표는 typical
// #     Micron Table 14 는 maximum characteristic 이다.
// #
// # ⚠⚠ **JESD15-3 의 적용 범위를 벗어나는 행이 있다** (WEB-17). §1 Scope 축자:
// #   *"limited to **single-die packages** that can be effectively represented by a single
// #    junction temperature"*. 따라서 `dies >= 2` 인 `441ball_EK`(2) · `561ball_CZ`(2) ·
// #   `socamm2_16high_stack`(16) 은 2-저항 모델의 **적용 범위 밖**이다. `dies` 컬럼으로
// #   로더 assert 를 걸 수 있다. 그리고 §6.4: *"a part of the board resistance is included
// #   in the measured value of θJB"* — θJB = 6.3 은 **2s2p 시험보드 기여를 이미 품고 있어**
// #   14 x 90 mm 모듈 보드에 그대로 쓰면 보드 저항을 이중계상한다.
// #
// # ⚠ 별개로
// #   공유 PCB 를 지나 패키지 간 열 결합을 만들고
// #
// # ⚠ 저프로파일(1.1 mm)이라 heatsink 볼륨이 사실상 없고
// #   45–55 °C 가 현실이다. 14 x 90 mm SOCAMM 에 441-ball EK 4개면 면적의 62% 가
// #   DRAM 이다. 85 °C 임계를 넘는 조건이 존재함을 보이는 것이 P7 의 목표다.
// #   ⚠⚠ **2026-08-23 (WEB-18): 이 전제는 타깃 플랫폼과 어긋날 수 있다.**
// #     업계 보도 수준 자료([P3] — 데이터시트 아님)에 따르면 NVIDIA Vera Rubin
// #     "Strata" 모듈은 **단일 콜드플레이트**가 *"the entire Strata board including two
// #     Rubin GPUs
// #     덮는다. 사실이라면 경계조건이 자연대류가 아니라 **액랭 콜드플레이트**이고
// #     유효 θ 가 병렬합 1.94 와 같은 자릿수까지 내려간다.
// #   -> **"공기냉각·무방열" 은 가정이 명시된 하나의 케이스로 격하**하고
// #      케이스를 밴드의 반대 끝으로 추가한다. 두 끝점 사이가 P7 결론의 폭이다.
// #   ⚠ 근거 등급이 **P3(기술 보도)** 이므로 "확인됨" 이 아니라 "업계 보도 수준" 으로
// #     표기할 것. 실제 냉각 경계 확인은 X-05 로 남긴다.
// #
// #
// # ★★ **[2026-08-27 / CAMM-XCHECK S2] SOCAMM2 Raw Card A0 이 허용하는 DRAM 패키지는
// #   이 표의 어느 행도 아니다 — 원문 §3 SDRAM Configuration 축자:**
// #
// #     Raw Card | Supported DRAM Outline (Width x Length) Max. (mm) | # of Bank groups/Banks
// #              | SDRAM Package Type | Package Type | MO-338 Pattern
// #     ---------+---------------------------------------------------+------------------------
// #       A0     | 12.5 x 15.1  | BG Mode : 4/4 · 16B Mode: 16/1 · 8B Mode: 8/1
// #              | **315 Ball FBGA** | 2-Die / 4-Die / 8-Die / **16-Die** Dual Channel | A
// #
// #   그리고 §6 General Layout 축자: **"x128 (8x16) SOCAMM2
// #   315-ball SDRAMs"** · Figure 2 축자: **"Figure 2 — LPDDR5/5X SOCAMM2
// #   Four Packages
// #
// #   -> 정합 실장은 **4 패키지 x 2 서브채널 = x128**
// #      패키지 타입은 **2/4/8/16-Die Dual Channel** 중 하나다.
// #
// #   따라서 이 표의 행들에 대해:
// #     · `441ball_EK` (14.0 x 14.0) — **아웃라인 초과**. RC-A0 DRAM 패키지가 아니다.
// #       ⚠ 그런데 **[REF] §4.1 의 T3-5 앵커가 바로 이 부품**이고 그것은 `441-Ball
// #         Quad-Channel`(x64) 이다. 그래서 이 행은 **대조군/앵커 전용**으로 남긴다.
// #         제거하면 검증된 앵커(490.6 mW x 4 = 1.96 W
// #     · `315ball_DS` (dies=1) — §3 의 Package Type 열거에 **1-Die 항목이 없다**
// #       (2/4/8/16-Die Dual Channel 뿐). 단일 die 컴포넌트이지 SOCAMM2 패키지가 아니다.
// #     · `socamm2_16high_stack` — 이것이 정합 행(16-Die Dual Channel)이나 θ 가 **영구
// #       TBD** 다 (E-20
// #       `12.5 x 15.1` (max) 을 준다. `size_mm` 을 채웠다.
// #
// #   ⚠⚠ **폭 불변식**: 정합 실장은 `packages x channels_per_package x 16 = 128` 을
// #     만족한다 (4 x 2 x 16). `module.yaml` 의 `thermal_loop.fixed` 는 `4 x 4` = **x256**
// #     이고
// #     내적 정합이지만 **SOCAMM2 모듈은 아니다.** `ThermalModel` 이 이 곱을 검사해
// #     경고를 낸다 (던지지 않는다 — 앵커가 죽으므로).
// #   ⚠ **모듈 높이 14.0 mm 와 441-ball 의 14.0 mm 를 혼동하지 말 것.** 전자는 SPD
// #     byte 230 축자 `SOCAMM2 module height (14.0 mm)` 이고 후자는 패키지 폭이다.
// #     같은 숫자이지만 무관하다.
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
