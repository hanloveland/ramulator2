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
// #   DRAM 이다.
// #   ★ **[2026-08-27 / D9] 이 62 % 는 그대로 둔다 — 문장이 441-ball EK 를 명시적으로 지목한
// #     채 계산하므로 그 안에서 산술적으로 옳다.** 모듈 치수 출처는 JESD328 Table 1 축자
// #     `Form factor with X = 90mm
// #     ⚠ 한 라운드가 "62 % 를 59.9 % 로 정정하라" 고 권고했으나 그것은 **반증됐다** — 315-ball
// #       값으로 덮어쓰면 문장이 스스로 모순된다. 참고 점유율은 **별도 문장**으로만 병기한다:
// #       RCA §3 max 봉투(12.5 x 15.1) 기준 **59.9 %** (4 x 12.5 x 15.1 = 755.0 / 1260) ·
// #       315-ball TYP(12.4 x 15.0) 기준 **59.0 %** (744.0 / 1260) ·
// #       441-ball EK 기준 **62.2 %** (784.0 / 1260 — 위 "62 %" 의 정확값).
// #       ⚠ finding 이 315-ball 기준을 `59.1 %` 라 적었으나 **직접 계산하면 59.0 %** 다
// #         (744.0/1260 = 59.05 %). 공급된 숫자를 옮기지 않고 측정한다 — 이 저장소의 규약이다. 85 °C 임계를 넘는 조건이 존재함을 보이는 것이 P7 의 목표다.
// #   ⚠⚠ **2026-08-23 (WEB-18): 이 전제는 타깃 플랫폼과 어긋날 수 있다.**
// #     업계 보도 수준 자료([P3] — 데이터시트 아님)에 따르면 NVIDIA Vera Rubin
// #     "Strata" 모듈은 **단일 콜드플레이트**가 *"the entire Strata board including two
// #     Rubin GPUs
// #     덮는다. 사실이라면 경계조건이 자연대류가 아니라 **액랭 콜드플레이트**이고
// #     유효 θ 가 병렬합 1.94 와 같은 자릿수까지 내려간다.
// #   -> **"공기냉각·무방열" 은 가정이 명시된 하나의 케이스로 격하**하고
// #      케이스를 밴드의 반대 끝으로 추가한다. 두 끝점 사이가 P7 결론의 폭이다.
// #   ✗✗ **[2026-08-27 / D7-a 반증] "JESD328 §3 이 액랭을 명시한다" 는 오독이다 — P3 등급 유지.**
// #     §3 의 실제 축자는 이것뿐이다:
// #       "SOCAMM2 is intended for use in these environments:
// #          • General data center environments for server systems that have heating and
// #            **air/liquid** conditioning.
// #          • High-end workstations for AI environments."
// #     ⚠ 절 제목이 문자 그대로 `Environmental **Requirements**` 이고 본문에 `liquid` 가 들어
// #       있어서 **문서 하나만 열면 거의 확실히 통과한다.** 무너뜨리는 증거는 JESD328 **밖**에 있다:
// #       `JESD318B` §2 가 **같은 문장 틀**을 쓴다 — 축자 "CAMM2s are intended for use in these
// #       environments: • Mobile computing ... • Standard office environments for desktop and
// #       AIO systems that have **heating and air conditioning**."
// #       -> `air/liquid conditioning` 은 그 문장을 데이터센터용으로 확장한 것이고 지칭 대상은
// #          **건물 공조(HVAC)** 다. **모듈 콜드플레이트가 아니다.**
// #     측정: 전 코퍼스(JEDEC 12 + LP 데이터시트 3)에서 `cold plate` **0** · `coldplate` **0** ·
// #       `coolant` **0** · `liquid` **1** (그 1 회가 위 문장이다).
// #     규범 강도도 `is intended for use` **서술**이고 §3 에 `shall`/`must`/`should` **0 건**이다
// #       (§3 의 유일한 실제 요구사항은 Table 2 의 TOPR/TSTG 다).
// #     ⚠⚠ **놓쳤다면 P3 소문이 P1 규범으로 승격되고 P7 열 결론의 물리적 전제 자체가 뒤집힌다**
// #       — 자연대류 ↔ 액랭은 유효 θ 가 **125 ↔ 1.94** 로 두 자릿수 차이다. 값 하나가 아니라
// #       경계조건이 바뀌는 유형이다.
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
// #     · `496ball_ZX` (14.0 x 12.4) — ⚠ **봉투에는 들어간다.** 회전하면 W = 12.4 <= 12.5
// #       L = 14.0 <= 15.1 이다. 종전 서술("14.0 > 12.5 이므로 회전해도 불가")은 **산술이
// #       틀렸다** — `441ball_EK` 만 두 방향 모두 불가하다(min 축이 14.0 > 12.5).
// #       496ball 을 배제하는 실제 판별자는 아웃라인이 아니라 **볼수/터미널 패턴**이다
// #       (496 != 315
// #       반드시 명시**할 것 — 그러지 않으면 이 오류가 재발한다.
// #     · `socamm2_16high_stack` — 이것이 정합 행(16-Die Dual Channel)이나 θ 가 **영구
// #       TBD** 다 (E-20
// #       ★ 치수는 **2/3 만** 확정됐다 — §3 은 `12.5 x 15.1` 이라는 **Width x Length max
// #         봉투**만 주고 **패키지 z-높이는 스펙에 없다.** 가장 가까운 SPD byte 231 은
// #         **모듈 두께 등급**이지 DRAM 패키지 아웃라인이 아니다.
// #       ⚠⚠ 그리고 **높이야말로 16-die 스택의 θ_JC 를 지배하는 치수**다 — 즉 치수 2/3 를
// #         확정해도 **θ 추정 경로는 열리지 않는다.** E-20 의 영구 TBD 가 그대로 유효하다.
// #         `size_mm = 12.5x15.1xTBD` 로 적어 미정 축을 드러낸다 (`check_labels (i)` 가 강제).
// #       ⚠ `<= 2.0` 같은 높이 상한을 **넣지 말 것** — 코퍼스에 축자가 없다.
// #
// #   ⚠⚠ **폭 불변식**: 정합 실장은 `packages x channels_per_package x 16 = 128` 을
// #     만족한다 (4 x 2 x 16). `module.yaml` 의 `thermal_loop.fixed` 는 `4 x 4` = **x256**
// #     이고
// #     내적 정합이지만 **SOCAMM2 모듈은 아니다.** `ThermalModel` 이 이 곱을 검사해
// #     경고를 낸다 (던지지 않는다 — 앵커가 죽으므로).
// #
// # ★★ **[2026-08-27 / D9] 반증된 가설들을 여기 남긴다 — 음성 결과도 결과다.**
// #   3 라운드 대조에서 네 에이전트가 **독립적으로** 다음을 주장했고
// #   반증**했다. git 이력에만 두면 논문 작성 때 같은 주장이 되살아난다.
// #
// #   ✗ **"p_pkg 가 정확히 2 배 과대다"** (T-TOPO) — 반증. 2 배는 서브채널당 전력을
// #     `8 Gb · 1-rank · 1-die · x16` 값에 고정했을 때만 성립한다. 열 모델은 채널 수를
// #     **이름이 아니라 실제 config 에서** 받으므로 그 고정이 성립하지 않는다.
// #   ✗ **"우리 모델은 SOCAMM2 모듈을 16 채널로 본다"** — 반증. 모듈 organization 은
// #     `org.csv` 에서 `channel=8
// #     (JESD328 Table 1 `x128 (x16
// #     **열 앙상블 복제 노브**이고 모듈 정의가 아니다.
// #   ✗ **"두 오차가 거의 정확히 상쇄된다 (2 / 1.83 = 1.09)"** — 반증. **이것이 가장 중요한
// #     음성 결과다.** 상쇄는 `theta_source: eff` 분기에서만 산술이 맞고
// #     `forced`/`natural` 분기에서는 성립하지 않는다 (그 분기의 θ 는 패키지와 무관한 전역
// #     상수 28/125 이므로 θ 오차가 애초에 없다). 실측: `P7_thermal_map.csv` 216 행 재계산으로
// #     85 °C 교차 **47 -> 32 -> 33** — 상쇄가 아니라 **역상쇄**다.
// #   ✗ **"P7 헤드라인이 뒤집힌다"** — 대상을 잘못 겨눈다. P7 열지도는 자기 문서 첫머리에서
// #     이미 **패키지 레벨 결론이며 모듈 레벨이 아니라고** 선언해 두었다.
// #   ✗ **"85 °C 를 전 격자에서 넘지 못해 MR4 폐루프가 한 번도 발동하지 않는다"** — 반증.
// #     R1 자신의 가정(채널당 전력 고정 + cpp 4->2)을 동시에 적용했을 때만 나오는 결과다.
// #   ✗ **"441ball_EK 를 315ball_DS 로 교체하라"** — 반증. **같은 표가 둘 다 배제한다**:
// #     RCA §3 이 지원하는 315-ball 은 `2/4/8/16-Die Dual Channel` 인데 `315ball_DS` 는
// #     `dies=1`(SDP) 다. θ 를 1.83 배 올려도 여전히 **1-die 패키지의 θ** 라 방향만 맞고
// #     값은 근거가 없다.
// #
// #   ⚠⚠ **측정된 교훈**: 네 에이전트가 독립적으로 같은 결론에 도달한 것이 **정확성의 증거가
// #     아니었다.** 그들은 같은 오독(복제 노브를 모듈 정의로 착각)을 공유했다. 수렴은 합의일
// #     뿐이고
// #
// #   ⚠ **열 역산의 출발점 규약**: 한 라운드가 `thermal_T_j_max_C = 89.2`(damping 된 **과도값**)
// #     로 역산해 72.1 °C 를 냈는데
// #     **명시적으로 경고한다**. 정상상태 90.008 로 하면 **72.504 °C** 다.
// #     -> 모든 열 역산은 `thermal_T_j_steady_max_C` 또는 `thermal_P_pkg_max_W x θ` 에서 출발한다.
// #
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
