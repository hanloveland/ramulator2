#include <algorithm>
#include <vector>

#include "base/base.h"
#include "dram_controller/controller.h"
#include "dram_controller/plugin.h"
#include "dram_controller/impl/bank_pair_closer.h"

// params/rfm.csv 에서 생성. `python3 scripts/gen_presets.py` 로 재생성한다.
#include "RFM_presets.inc"

namespace Ramulator {

/**
 * @brief   JEDEC RAA (Rolling Accumulated ACT) 기반 RFM 관리자.
 *
 * ## 기존 `RFMManager` 와 무엇이 다른가
 *
 * upstream `RFMManager` 는 임계 도달 시 **전 카운터를 0 으로 전역 리셋**한다
 * (`rfm_manager.cpp:109-111`). JEDEC 은 그렇지 않다 — RFM 은 카운터를 **RAADEC
 * 만큼 감산**하며, 그 차이가 RFM 빈도를 직접 가른다:
 *
 *     리셋식  : RFM 1회가 그 시점의 누적을 통째로 없앤다
 *     감산식  : 누적이 RAADEC 를 넘는 만큼 남아 다음 RFM 을 앞당긴다
 *
 * ⚠⚠ **이 자리에 있던 "관측 불가" 판정을 철회한다** (B-2, 그리고 B-1 교차검증 NUM-01).
 *   원문은 "shipped 정책에서 감산식과 리셋식이 수학적으로 동일하고, 변이시험에서
 *   감산을 리셋으로 바꿔도 19 골든 전부 통과하므로 이 플러그인의 차별점은 현재
 *   구성에서 관측되지 않는다" 였다. **셋 다 지금은 틀렸다:**
 *     - 동일한 것은 `rfm_policy: eager`(RAAIMT 에 닿는 즉시 발행) 에서만이다.
 *       그 발동 정책은 **JEDEC 이 요구하지 않는다** — RAAIMT 는 하한, RAAMMT 가 상한,
 *       그 사이는 컨트롤러 재량이다. 즉 모델이 스스로 관측 불가로 만든 것이었다.
 *     - `rfm_policy: lazy` 에서 RAADEC 48 vs 96 이 **RFM 110 회 vs 57 회(1.93배)** 로 갈린다.
 *     - 그 차이를 고정하는 골든(`lp5x_raa_lazy`)이 생긴 뒤로 변이 (P5)(감산->리셋)는
 *       **검출된다**. `EXPECTED_UNDETECTED` 에서 그 항목을 지웠다 (교차검증 CD-5).
 *   -> 논문에는 **두 정책 x 두 RAADEC 정의를 밴드로** 제시할 것.
 *
 * ## 모델
 *
 *     ACT               -> RAA[counter]++
 *     RAA >= RAAIMT     -> RFM 요구 (우선순위 발행)
 *     RFM 발행          -> RAA[대상] -= RAADEC   (0 에서 클램프)
 *     RAA >= RAAMMT     -> ACT hard block  (RAAMMT = RAAIMT x RAAMULT)
 *
 * `RAADEC = RAADEC_mult x RAAIMT`. [REF] 는 `RAADEC_mult = 2` 로 적고 JEDEC 통상은
 * 1 이다 — 그 차이가 RFM 빈도를 2배 가르므로 P5-09 에서 양안 sweep 한다.
 *
 * ## 카운터 단위 — 2 bank 당 1개, 전 밀도 공통
 *
 * [REF] §2.1 은 8 Gb 만 "2 bank 당 1개" 로 적고 12/16 Gb 는 "미명시" 라 했으나,
 * MR57 OP[5:4]=00b 가 기본값이고 OP[3:2]=00b 라 1-of-16 설정이 **금지**된다
 * (ERRATA E-3 부수 정정). 따라서 랭크당 16 bank / 2 = **8 counter**, 전 밀도 공통.
 * `counter = flat_bank_id / banks_per_counter`.
 *
 * ## ⚠ RFMTH 게이트 — 이것이 T3-4 의 실제 내용이다
 *
 * [REF] §2.1 은 "8 Gb RAAIMT 48 vs 16 Gb 112 -> 밀도를 올리면 RFM 부담이 **줄어드는**
 * 비직관적 방향" 이라고 적는다. **그 비교는 2025년 die 와 2022년 die 를 비교한
 * 인공물이다** (ERRATA E-3). 동일 세대에서는 8 Gb 48 -> 16 Gb 40 으로 평범하게
 * 오른다.
 *
 * 실제 논거는 이것이다:
 *
 *     RFMTH = RAAIMT x tRC(absolute min)          <- **제수 없음**
 *     tREFIe <= RFMTH  ->  **RFM 자체가 불필요**
 *
 * refresh 주기 안에 RAAIMT 개의 ACT 를 물리적으로 넣을 수 없기 때문이다.
 *
 * ## 🔴 [ERRATA E-14] 이 헤더는 두 번 틀렸다 — 둘 다 정정했다
 *
 * **(1) `/ banks_per_counter` 제수는 없다.** 종전 헤더는 "빼뜨리면 판정이 뒤집힌다"
 *   고 경고했지만, **스펙의 워크드 예제가 그 제수를 직접 반증한다**:
 *     Table 319 (`RFMSB(OP[3:2]) = 00b` = Single-bank 모드 미지원 -> `RFMSBC(OP[5:4])`
 *       는 Default `00b` = 1 카운터 / **2** bank, 우리 구성): RFMTH = 9600 ns,
 *       원문이 `(160*60 ns)` 라고 괄호로 명시 -> 제수 없음.
 *       ⚠ 초판 주석은 이것을 "RFMSB = 00b = 1 카운터/2 bank" 로 적었는데 **두 필드를
 *         겹쳐 읽은 것**이다. Table 319 에는 RFMSBC 열이 아예 없다.
 *     Table 320 (`RFMSB/RFMSBC = 01b/01b` = 1 카운터 / **1** bank): RFMTH = **9600 ns**.
 *       ⚠ 이 regime 은 `rfm.csv` 의 다섯 die **전부 도달 불가**다 — 전부
 *         `MR27 OP[3:2] = 00b: Single Bank Mode not supported` 이고 Table 182 NOTE 1 이
 *         `OP[3:2]=00B` 일 때 `OP[5:4]=01B` 를 금지한다. 즉 **식의 형태에 대한 증거**다.
 *   -> **RFMTH 는 카운터 granularity 에 불변이다.**
 *   ⚠⚠ **범위 주의 — 과잉주장 금지.** 반증되는 것은 RFMTH **식에 제수가 들어간다**는
 *     것뿐이다. 물리 논거("2-bank 카운터의 충전율 상한이 2/tRC")는 **여전히 참이다** —
 *     LPDDR5X `tRRD = max(3.75 ns, 2nCK)` (Table 396 p.532; LPDDR5 는 Table 381 의
 *     5.00 ns 로 다르다) << `tRC = 60 ns` 이므로 pair 내 두 bank 는 각각 독립적으로
 *     tRC 당 1 ACT 를 낼 수 있다. 스펙은 RFMTH 를 **per-bank 물리 상한**으로 정의하고
 *     회계 granularity 를 **보정하지 않기로 한** 것이다. 남는 한계: 회계가 coarse 할 때
 *     스펙의 면제는 회계 관점에서 보수적이 아니다 — 그것은 스펙의 선택이다.
 *
 * **(2) `tRC` 는 speed-bin 반올림값이 아니라 `absolute min` 이다.** 스펙 축자가
 *   "tRC **absolute min**" 이고, Table 319 가 `160*60 ns` 로 **60 ns 고정**을 쓴다.
 *   `tRAS min = max(42 ns, 3 nCK)`, `tRPpb min = max(18 ns, 2 nCK)` 이고 우리 세 speed
 *   bin 에서 ns 항이 지배하므로 **tRC abs min = 60 ns** 다.
 *   ⚠⚠ **"속도 무관" 이 아니라 하한이다** (2026-08-24 정정). 세 경우에 올라간다:
 *     저주파  : Table 396 (p.532) CK 열에 67 MHz -> 3nCK = 44.8 > 42 -> **74.6 ns**
 *     온도    : Table 406 (p.536) `tRC Min = tRC + 3.75 ns` (85~105 C, MR4 01101/01111)
 *               -> **63.75 ns**
 *     E-DVFSC : Table 404 (p.535) `tRPpb Min = max(20 ns, 2nCK)` (<=3200) -> **62 ns**
 *   셋 다 RFMTH 를 **키우므로** 면제가 쉬워지고 60 ns 기준은 **보수적**이다.
 *   -> 그래서 아래 구현은 상수 60 이 아니라 `max(...)` 형태를 유지한다.
 *   종전 구현은 `(nRAS + nRPpb) x tCK` 를 써서 60.23 / 60.50 / 60.47 ns
 *   (7500 / 8533 / 9600) 로 **속도에 따라 변했다** — 종류가 틀린 오류다.
 *
 * ## 결론이 바뀐다 (RFMTH = RAAIMT x 60 ns, tREFIe(1x) = 3.906 us)
 *
 *   Y5BP 40 -> 2.40 us  | Y52N 40 -> 2.40 us | Y52Q 48 -> 2.88 us  => RFM **필요**
 *   Y4BM 112 -> 6.72 us | Y42M 112 -> 6.72 us                      => **면제**
 *
 * -> E-3 의 "실측 5 die 전부 RFM 필요" 는 **틀렸다**. 정정된 서술:
 *    **`Y4BM/Y42M` 계열(RAAIMT 112)은 1x 에서 RFMTH 면제를 받는다. `Y5BP/Y52N/Y52Q`
 *    계열은 RAAIMT 가 40~48 로 2.3~2.8x 낮아 RFMTH 가 tREFI 아래로 내려가 RFM 이
 *    실제로 발행된다.**
 *    ⚠ **"달력 세대" 로 쓰지 말 것** — Y42M Rev F(112) 는 2024-05 까지 현행이었고
 *      Y5BP Rev A(40) 는 2023-07 에 이미 있었다. 시기가 겹친다. 다만 MPN 이 겹쳐
 *      (Y42M ∩ Y52N = MT62F1G32D2 / 2G32D4 / 4G32D8) **같은 품번·같은 밀도에서
 *      RAAIMT 가 112 -> 40** 으로 내려간 것은 확인된다 -> "die 계열" 로 쓸 것.
 *    ⚠ **"RFM 은 원래 필요한 것이 아니었다" 고 쓰지 말 것.** 다섯 die 전부
 *      `MR27 OP[0] = 1b: RFM is required` 다. 바뀌는 것은 **주어진 refresh rate 에서
 *      RFMTH 면제가 적용되는지**뿐이다.
 *
 * 온도 축까지 넣으면 닫힌 식이 나온다. `tREFIe = 3.906 us x RM` (RM = MR4 **interval**
 * 배수 — E-7(3b)) 이므로 면제 조건은
 *
 *     RM <= RAAIMT / 65.104        (= 3.90625 / 0.060; **65.1 로 반올림 금지**)
 *
 *   RAAIMT  40 -> RM <= 0.614 : `0.5x` 이하 (85 C 초과) 에서만 면제
 *   RAAIMT  48 -> RM <= 0.737 : `0.7x`, `0.5x`
 *   RAAIMT 112 -> RM <= 1.720 : `1x` `1.3x` `1.7x` — 정상 범위 대부분
 *
 * ⚠ `112 / 1.7x` 는 `1.7 x 3.90625 = 6.6406 <= 6.720` 으로 여유
 *   **1.19 % (RFMTH 분모) / 1.20 % (tREFIe 분모)** 뿐이다.
 * ⚠ 방향 주의: **뜨거우면 면제가 쉬워진다** (tREFIe 가 짧아지므로). RFM 이 가장 아픈
 *   곳은 **차가운 쪽**(`1.7x`~`8x`) 이다 — 직관과 반대다.
 *
 * 이 플러그인은 그 판정을 `raa_rfmth_us` / `raa_rfm_required_by_gate` 로 낸다.
 *
 * ## ⚠ hard block 의 한계 (정직하게)
 *
 * `IControllerPlugin::update()` 는 `bool request_found` 를 **값으로** 받고
 * 컨트롤러는 플러그인 호출 **직후** 커맨드를 발행한다
 * (`generic_dram_controller.cpp:194-199`). 즉 플러그인은 그 자리에서 ACT 를
 * 막을 수 없다. 우선순위 RFM 을 넣어 **다음 사이클부터** 막는 것이 한계이고,
 * 임계를 넘는 그 ACT 하나는 통과한다.
 *
 * 그 오차를 숨기지 않고 `raa_overshoot_acts` 로 센다. RAAMMT = 4 x RAAIMT 이므로
 * 카운터 기준 상대오차는 1/(4 x RAAIMT) ~= 0.5% 다. 정확한 사이클 단위 차단은
 * 컨트롤러 훅이 필요하며 플러그인 인터페이스 밖이다.
 */
class RAAManager : public IControllerPlugin, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IControllerPlugin, RAAManager, "RAAManager",
      "JEDEC RAA-based RFM manager (decrement-by-RAADEC, 2-bank-per-counter).")

  private:
    IDRAM* m_dram = nullptr;
    Clk_t m_clk = 0;

    int m_rank_level = -1, m_bank_level = -1, m_bg_level = -1, m_row_level = -1;
    int m_num_ranks = -1, m_banks_per_rank = -1;

    int m_RAAIMT = -1, m_RAAMMT = -1, m_RAADEC = -1;
    bool m_honor_rfmth = false;         // [E-12 (10)] RFMTH 면제 강제 여부
    bool m_rfmth_spec_formula = false;  // [E-12 (7)] 제수 없는 스펙 식을 쓸지
    int  s_rfm_suppressed_by_gate = 0;  // 면제로 억제한 발행 횟수 (은폐 금지)
    int  s_rfmth_divisor = 0;           // [E-12 (7)] 실제로 쓴 제수 (1 = 스펙 식)
    int m_banks_per_counter = 2, m_counters_per_rank = 8;
    std::string m_die;
    bool m_per_bank_rfm = false;
    // [PBR-2] per-bank RFM 도 **쌍이 닫혀 있어야** 한다. REFpb 와 같은 문제이고
    //   같은 해법을 쓴다 (bank_pair_closer.h).
    //   ⚠ 이쪽을 빼놓으면 RFMpb 만 PREA 로 떨어진다 — B-1 중간 단계에서 실제로
    //     그랬다 (lp5x_raa_pb: n_PREA 275 -> 378 로 **악화**).
    BankPairCloser m_closer;
    std::vector<int> m_closing_mask;   // 카운터별 close 요청 비트
    std::vector<int> m_rfm_flat;       // 카운터별 대상 쌍의 첫 flat bank
    int m_banks_per_bg = -1;
    bool m_lazy = false;          // [B-2] RFM 발동 정책
    int  m_lazy_margin = 8;       //   lazy 에서 RAAMMT 아래로 남기는 여유
    int  m_trigger = -1;          //   실제 발동 임계 (stat 으로 노출)
    int  m_rfm_req_id = -1;
    int  m_cmd_act1 = -1, m_cmd_refab = -1, m_cmd_refpb = -1;
    int  m_cmd_rfmab = -1, m_cmd_rfmpb = -1;

    std::vector<int> m_raa;          // [rank * counters_per_rank + counter]
    std::vector<char> m_pending;     // 그 카운터에 RFM 을 요청했고 아직 안 나갔는가

    Logger_t m_logger;

    int s_rfm_issued = 0;
    int s_raa_overshoot_acts = 0;    // RAAMMT 를 넘고도 통과한 ACT (인터페이스 한계)
    /*** [P5-07] **RAAMMT hard block.**
     *
     * ⚠ 이 태스크의 실질은 "동작 확인" 이 아니라 **구현**이었다. 이전에는
     *   `s_raa_overshoot_acts` 가 RAAMMT 초과를 **세기만** 했다 — 아무도 강제하지
     *   않는 규칙의 위반을 세는 stat 이었고, 그래서 항상 0 이었다(우선순위 RFM 이
     *   늘 성공해 다음 ACT 전에 감산된다). "동작 확인" 의 대상이 없었다.
     *
     * 지렛대는 P5-12/B-1 이 만든 **예약 기구**다 — 장치의 `check_ready` 가 ACT-1 을
     * 막는다. 플러그인은 컨트롤러가 발행하기 직전에 불려 그 자리에서 막을 수 없지만,
     * 장치에 차단을 걸어 **다음 사이클부터** 확실히 막을 수 있다.
     *
     * ⚠ refresh 예약과 **별 테이블**을 쓴다 (`raa_block` / `raa_unblock`). 같은
     *   테이블이면 한쪽 해제가 다른 쪽 예약을 지운다.
     * ⚠ 장치 쪽에 **TTL 이 없다** — RAAMMT 는 JEDEC 상한이므로 시간이 지나 조용히
     *   풀리면 위반이 관측되지 않는다. 대신 워치독이 throw 한다. */
    bool m_hard_block = true;
    std::vector<char> m_blocked;
    int s_hard_block_engaged = 0;
    int s_raa_max = 0;               // 관측된 RAA 최대값
    int s_rfm_send_failed = 0;
    int s_ref_decrements = 0;      // REF 가 RAA 를 RAAIMT 만큼 감산한 횟수
    int s_rfm_decrements = 0;      // RFM 이 RAA 를 RAADEC 만큼 감산한 횟수
    int s_die_supports_arfm = 0;   // 이 die 가 ARFM 지원 부품인가 (ARFM 은 미모델링)
    // [V-10] 이 플러그인이 **센 activate 수**. 전력 모델의 n_ACT 와 같아야 한다 —
    //   같은 물리 사건을 두 subsystem 이 독립적으로 세는 것이므로.
    //   한때 이 값이 정확히 2배였다 (ACT-1/ACT-2 를 둘 다 셈). 그때 이 stat 이
    //   있었다면 즉시 드러났다.
    long long s_raa_activates = 0;
    // [V-10] **실제로 적용된 감산량의 합.** 회계상 상한
    //   (ref_dec x RAAIMT + rfm_dec x RAADEC) x counters_per_rank 을 넘으면
    //   **감산 경로가 하나 더 있다는 뜻**이다 — 한때 발행 시점과 커맨드 시점에서
    //   두 번 뺐고(이중 감산), 카운트 검사로는 안 잡혔다 (횟수는 같았다).
    long long s_dec_applied = 0;
    int s_rfm_required_by_gate = 0;  // RFMTH 게이트 판정: 1 = RFM 필요
    double s_rfmth_us = 0.0;

  public:
    void init() override {
      m_die = param<std::string>("die").default_val(std::string("Y52Q"));
      // RAADEC 정의 sweep (P5-09). 0 이면 CSV 의 RAADEC_mult 를 쓴다.
      m_raadec_mult_override = param<int>("raadec_mult").default_val(0);
      m_per_bank_rfm = param<bool>("per_bank_rfm").default_val(false);

      // [B-2] **RFM 발동 정책.** JEDEC 은 RAAIMT 를 "이제부터 RFM 을 넣어도 된다" 는
      //   **하한**으로, RAAMMT 를 "여기서 ACT 가 막힌다" 는 **상한**으로 규정한다.
      //   그 사이는 **컨트롤러 재량**이다.
      //
      //   ⚠ 이 플러그인은 처음에 RAAIMT 에 **닿는 즉시** 발행했다(eager). 그 선택이
      //     P5-07(RAAMMT hard block)과 P5-09(RAADEC 1x vs 2x)를 **스스로 도달 불가로
      //     만들었다** — 카운터가 항상 0 으로 되돌아가 RAAMMT 에 닿지도, RAADEC 를
      //     넘어 누적되지도 않기 때문이다. 그것을 "원리적 한계" 로 기록했는데
      //     **귀책이 틀렸다** (P5 교차검증 R-4 / R-5).
      //
      //     eager : RAA >= RAAIMT 에서 발행. 가장 보수적 — RAA 가 낮게 유지된다
      //     lazy  : RAA >= RAAMMT - margin 에서 발행. JEDEC 이 허용하는 최대 지연이며,
      //             RAA 가 RAADEC 를 넘어 누적되므로 **RAADEC 정의 차이가 드러난다**
      const std::string pol = param<std::string>("rfm_policy")
                            .default_val(std::string("eager"));
      if      (pol == "eager") m_lazy = false;
      else if (pol == "lazy")  m_lazy = true;
      else throw ConfigurationError(
          "RAAManager: unknown rfm_policy '{}'. Expected eager | lazy.", pol);
      m_lazy_margin = param<int>("lazy_margin").default_val(8);
      /** [P5-07] RAAMMT 에서 ACT 를 **실제로** 막는다. JEDEC 요구사항이므로 기본 켬.
       *  끄면 이전 동작(초과를 세기만 함)으로 돌아간다 — 그 대조가 P5-07 의 측정이다. */
      m_hard_block = param<bool>("hard_block").default_val(true);
      /* [ERRATA E-12 (10) / E-14] RFMTH 면제를 준수할지. **기본 true = 규범 준수.**
       *   스펙은 이 면제를 **절대**로 규정한다 ([DS-SKX] 7.7.5.1 축자):
       *     "Operation at the tREFIe indicated by RFMTH, or operation at any higher
       *      refresh rate (i.e. shorter tREFIe) is **exempt from RFM requirements
       *      regardless of any RAA count value**."
       *   즉 `tREFIe <= RFMTH` 면 RAA 가 RAAMMT 에 닿아도 RFM 요구가 없다.
       *   ⚠ 우리는 그 게이트를 stat/경고로만 노출하고 **계속 발행**해 왔다 —
       *     "RFM 이 얼마나 비싼가" 를 재려는 의도된 선택이었고 경고문에 적어 두었지만,
       *     **규범 준수 모드가 없었다.** 이 파라미터가 그것을 메운다.
       *   ⚠ [E-14] 한때 기본값을 **false** 로 두었다. 이유는 "true 로 하면 2022 세대
       *     골든의 RFM 이 0 이 되어 T3-4 의 RFM 비용 측정이 사라진다" 였다. 그것은
       *     **결과를 보고 규범 준수를 끈 것**이다 — 순서가 거꾸로였다. 스펙이 "regardless
       *     of any RAA count value" 라고 절대적으로 규정하므로 **기본은 준수**다.
       *     RFM 비용 측정은 `honor_rfmth_exemption: false` 를 명시한 **반사실 config**
       *     로 계속 낸다 (그쪽이 라벨을 달아야 하는 쪽이다). */
      m_honor_rfmth = param<bool>("honor_rfmth_exemption").default_val(true);
      /* [ERRATA E-12 (7) -> **E-14**] RFMTH 를 스펙 식으로 계산할지.
       *   **기본 true = 스펙 식.** false 는 "종전(틀린) 제수" 재현용이다.
       *
       *   스펙 축자: `RFMTH = RAAIMT * tRC absolute min` — **제수가 없다.**
       *   E-12(7) 은 `/ banks_per_counter` 를 "방어 가능한 우리 유도" 로 남겨 두고
       *   기본값을 false(제수 적용)로 했다. **그 판단이 틀렸다** — Table 320 이
       *   `RFMSB/RFMSBC = 01b/01b`(1 카운터/1 bank) 에서도 RFMTH 를 **똑같이 9600 ns**
       *   로 주므로, RFMTH 는 **카운터 granularity 에 불변**이고 우리 물리 논거
       *   ("카운터가 bank 2 개를 덮으니 충전율 2/tRC")는 스펙 예제가 직접 반증한다.
       *
       *   그러므로 이것은 "밴드로 보고할 두 해석" 이 아니라 **맞는 식 하나와 틀린 식
       *   하나**다. false 는 종전 결과 재현 · 변이시험 · 민감도 대조용으로만 남긴다.
       *   ⚠ false 로 두면 `rfm.csv` 의 어떤 die 도 면제되지 않아
       *     `honor_rfmth_exemption` 이 **구조적으로 도달 불가**해진다 — 이 저장소가
       *     반복해 겪은 "켤 수는 있지만 아무 일도 안 일어나는 축" 이다. */
      m_rfmth_spec_formula = param<bool>("rfmth_spec_formula").default_val(true);
    };

    void setup(IFrontEnd* frontend, IMemorySystem* memory_system) override {
      m_ctrl = cast_parent<IDRAMController>();
      m_dram = m_ctrl->m_dram;

      auto existing = spdlog::get("Ramulator::RAAManager");
      m_logger = existing ? existing : Logging::create_logger("RAAManager");

      const char* req = m_per_bank_rfm ? "per-bank-rfm" : "rfm";
      if (!m_dram->m_requests.contains(req)) {
        throw ConfigurationError(
            "RAAManager: this DRAM device does not declare a '{}' request.", req);
      }
      m_rfm_req_id = m_dram->m_requests(req);

      m_rank_level = m_dram->m_levels("rank");
      m_bank_level = m_dram->m_levels("bank");
      m_bg_level   = m_dram->m_levels("bankgroup");
      m_row_level  = m_dram->m_levels("row");

      // ⚠ 커맨드 id 를 이름으로 잡는다. meta 필터는 2단 ACT 를 구분하지 못한다.
      m_cmd_act1  = m_dram->m_commands("ACT-1");
      m_cmd_refab = m_dram->m_commands("REFab");
      m_cmd_refpb = m_dram->m_commands("REFpb");
      // ⚠ [B-1 교차검증 PAIR-09] RAA 카운터의 bank 그룹 크기와 **per-bank 유지보수
      //   그룹 크기**가 서로 맞는지 검사한다. 지금은 preset 이 전부 2 라 일치하지만,
      //   `banks_per_counter = 4` 인 die 를 추가하면 retry_closing 이 4 bank 중 2 개만
      //   닫고 RFMpb 를 큐에 넣는다 -> preq 가 나머지 때문에 PREA 를 요구하고,
      //   B-1 이 없앴다고 보고한 PREA 폴백이 **그 구성에서만 조용히 되살아난다.**
      //   골든이 없는 구성이므로 아무도 못 잡는다. 그래서 여기서 막는다.
      if (m_banks_per_counter % BankPairCloser::PAIR != 0) {
        throw ConfigurationError(
            "RAAManager: banks_per_counter ({}) is not a multiple of the per-bank "
            "maintenance group size ({}). RFMpb closes one group at a time, so a counter "
            "that spans a non-integral number of groups would leave banks open and fall "
            "back to PREA - silently undoing the per-bank behaviour. Extend "
            "BankPairCloser to close banks_per_counter banks before allowing this die.",
            m_banks_per_counter, BankPairCloser::PAIR);
      }
      m_closer.init(m_dram, m_ctrl);
      m_banks_per_bg = m_dram->get_level_size("bank");
      m_cmd_rfmab = m_dram->m_commands("RFMab");
      m_cmd_rfmpb = m_dram->m_commands("RFMpb");

      m_num_ranks = m_dram->get_level_size("rank");
      const int bg = m_dram->get_level_size("bankgroup");
      const int bk = m_dram->get_level_size("bank");
      m_banks_per_rank = (bg > 0 ? bg * bk : bk);

      load_rfm_spec();

      // 발동 임계. lazy 는 RAAMMT 바로 아래에서 쏜다 — 그보다 늦으면 hard block 이
      //   먼저 걸린다. margin 은 RFM 이 우선순위 버퍼에 있는 동안 들어올 수 있는
      //   ACT 여유분이다.
      m_trigger = m_lazy ? std::max(m_RAAIMT, m_RAAMMT - m_lazy_margin) : m_RAAIMT;

      m_raa.assign(m_num_ranks * m_counters_per_rank, 0);
      /** ⚠ **`m_raa` 다음에 와야 한다.** 처음에 `m_trigger` 계산 직후(= `m_raa.assign`
       *  **앞**)에 두었더니 `m_raa.size()` 가 0 이라 `m_blocked` 가 비었고,
       *  `sync_block` 의 경계 검사에 걸려 **조용히 아무것도 하지 않았다** —
       *  `raa_hard_block_engaged = 0` 이 "상한이 구속하지 않았다" 로 오독된다.
       *  이번 작업에서 같은 계열의 순서 오류를 세 번 밟았다 (MR4 파라미터 · I7-PD · 이것). */
      m_blocked.assign(m_raa.size(), 0);
      m_pending.assign(m_raa.size(), 0);

      m_closing_mask.assign(m_raa.size(), 0);
      m_rfm_flat.assign(m_raa.size(), 0);
      register_stat(s_rfm_issued).name("raa_rfm_issued");
      register_stat(s_raa_overshoot_acts).name("raa_overshoot_acts");
      // [P5-07] 0 이면 이 실행에서 RAAMMT 상한이 **구속하지 않았다**.
      register_stat(s_hard_block_engaged).name("raa_hard_block_engaged_mgr");
      register_stat(s_raa_max).name("raa_max_observed");
      register_stat(s_rfm_send_failed).name("raa_rfm_send_failed");
      register_stat(m_closer.s_pre_issued).name("raa_pair_pre_issued");
      register_stat(s_ref_decrements).name("raa_ref_decrements");
      register_stat(s_rfm_decrements).name("raa_rfm_decrements");
      register_stat(s_die_supports_arfm).name("raa_die_supports_arfm");
      register_stat(s_raa_activates).name("raa_activates_counted");
      register_stat(m_trigger).name("raa_trigger_threshold");
      register_stat(s_dec_applied).name("raa_decrement_applied");
      register_stat(s_rfm_required_by_gate).name("raa_rfm_required_by_gate");
      // [E-12 (10)] 면제로 억제한 **트리거 도달 횟수**. ⚠ "억제된 RFM 개수" 가 아니다 —
      //   RFM 을 내지 않으므로 `m_pending` 이 서지 않고, 트리거를 넘은 **모든 ACT** 가
      //   이 카운터를 올린다. 실측: Y4BM + 스펙 식에서 RFM 46 -> 0 이 되면서 억제
      //   55,473 이 나온다 (= 면제 없으면 RFM 을 요구했을 ACT 이벤트 수).
      //   그래서 이 값은 "면제된 RFM 압력의 크기" 로 읽어야 하고 RFM 수와 비교하지 말 것.
      //   ⚠ `honor_rfmth_exemption` 이 꺼져 있으면 0 이다 — 0 이 "면제가 안 걸렸다" 를
      //   뜻하지 않는다. `raa_rfm_required_by_gate` 와 파라미터를 함께 볼 것.
      register_stat(s_rfm_suppressed_by_gate).name("raa_rfm_suppressed_by_gate");
      // [E-12 (7)] RFMTH 에 실제로 쓴 제수. **1 이면 스펙 식**, 2 면 우리 유도다.
      //   이 값이 결과 파일에 없으면 어느 식으로 얻은 RFM 수치인지 알 수 없다.
      register_stat(s_rfmth_divisor).name("raa_rfmth_divisor");
      register_stat(s_rfmth_us).name("raa_rfmth_us");
    };

    void update(bool request_found, ReqBuffer::iterator& req_it) override {
      m_clk++;
      // [PBR-2] 쌍을 닫는 중인 카운터를 매 사이클 재시도한다.
      //   ⚠ **`request_found` 앞에 둔다.** 우선순위 버퍼 head 가 준비 안 되면
      //     컨트롤러는 아무 요청도 못 고르고(`schedule_request` 가 false 반환),
      //     그러면 여기서 return 해 버려 close 요청을 영영 못 넣는다.
      //   ⚠ req_it 를 만지지 않는다 — request_found 가 false 면 유효하지 않다.
      retry_closing();
      if (!request_found) return;

      // --- REF 도 RAA 를 감산한다 (CRITICAL #2) ---
      //   ★★ **2026-08-23: 이것이 규범 조항으로 확인됐다** (ERRATA E-12 (1)).
      //     이 줄은 원래 "JEDEC RAA 는 REF 와 RFM 양쪽에서 감산될 것" 이라는 **추론**으로
      //     들어갔다 (P5 교차검증 CRITICAL #2). [DS-SKX] SK hynix H58G56CK8BX146
      //     Rev 1.0 2024-03 (Jedec C 재수록) §7.7.5.1 축자:
      //       "Issuing a REF command allows the RAA counter to be decremented by
      //        **RAAIMT** for the bank or banks being refreshed. ... This would nominally
      //        occur once every tREFIe. Issuing a **REFab** command allows the RAA count
      //        in **all banks** to be decremented. Issuing a **REFpb** command with a bank
      //        address allows the RAA count **only with that bank address** to be
      //        decremented."
      //     그리고 RFM 쪽: "decremented by **RAAIMT * RAADEC**".
      //     -> 아래 `dec = is_rfm ? m_RAADEC : m_RAAIMT` 와 감산 범위(ab=전 bank /
      //        pb=지정 bank)가 **정확히 규범과 일치한다.** 추론이 맞았다.
      //   ⚠ 0 클램프도 규범이다: "can only be decremented to a minimum RAA value of 0.
      //     No negative RAA value, or **'pull-in' of RFM commands, is allowed**."
      //     -> `std::max(0, ...)` 가 맞고, **RFM pull-in 을 넣으면 규범 위반**이다.
      //     ⚠⚠ REF pull-in 은 별개이며 Table 239 가 허용한다 (합산 한도, 1x 에서 8).
      //        P5-10 의 "pull-in 미구현" 은 그쪽이므로 여전히 실재하는 공백이다.
      //   ⚠ self-refresh 진입/이탈로는 **감산하지 않는다** (E-12 (8)) —
      //     "No decrement ... for entering/exiting Self Refresh." SR 이 착지하면 지킬 것.
      //   원래의 물리적 설명도 유효하다: REF 가 그 row 집합을 새로 고치면 교란 누적이
      //   그만큼 해소된다.
      //   REF 감산이 없으면 RAA 가 refresh 창을 넘어 무한 누적되고, RFM 이
      //   실제보다 훨씬 자주 발행된다.
      //   ⚠ **감산은 커맨드가 실제로 발행되는 이 지점 한 곳에서만** 한다.
      //     한때 RFM 을 우선순위 버퍼에 **넣는 시점**에도 RAADEC 를 뺐는데, 그러면
      //     그 RFM 이 스케줄될 때 여기서 또 빠져 **이중 감산**이 된다
      //     (RAADEC + RAAIMT). eager 정책에서는 둘 다 0 으로 클램프돼 보이지 않았고,
      //     lazy 정책을 넣자 드러났다 (B-2).
      //   ⚠ 발행 시점이 아니라 **실제 커맨드 시점**이 물리적으로도 맞다 —
      //     교란 누적이 해소되는 것은 refresh 가 일어날 때이지 큐에 넣을 때가 아니다.
      //     그래서 RAA 가 그 사이 계속 올라갈 수 있고, 그것이 RAAMMT 도달의 전제다.
      if (req_it->command == m_cmd_refab || req_it->command == m_cmd_rfmab) {
        const bool is_rfm = (req_it->command == m_cmd_rfmab);
        const int dec = is_rfm ? m_RAADEC : m_RAAIMT;
        for (int c = 0; c < m_counters_per_rank; c++) {
          const int i = req_it->addr_vec[m_rank_level] * m_counters_per_rank + c;
          if (i >= 0 && i < (int)m_raa.size()) {
            const int before = m_raa[i];
            m_raa[i] = std::max(0, before - dec);
            s_dec_applied += before - m_raa[i];
            // ⚠ [B-1 교차검증 PAIR-05] **state 2(쌍 닫는 중)는 건드리지 않는다.**
            //   랭크 전체를 0 으로 덮으면 이미 close-row 를 큐에 넣은 카운터가
            //   상태를 잃고, m_closing_mask 도 정리되지 않아 그 쌍이 영영 닫히지
            //   않는다(비트가 서 있어 재발행도 안 한다). REFab 이 감산했더라도
            //   진행 중인 RFM 을 끝내는 편이 보수적이다.
            if (m_pending[i] != 2) m_pending[i] = 0;
            sync_block(req_it->addr_vec[m_rank_level], c);   // [P5-07]
          }
        }
        (is_rfm ? s_rfm_decrements : s_ref_decrements)++;
        return;
      }
      if (req_it->command == m_cmd_refpb || req_it->command == m_cmd_rfmpb) {
        const bool is_rfm = (req_it->command == m_cmd_rfmpb);
        const int dec = is_rfm ? m_RAADEC : m_RAAIMT;
        const int r0 = req_it->addr_vec[m_rank_level];
        const int c0 = counter_of(req_it->addr_vec);
        if (r0 >= 0 && c0 >= 0) {
          const int i = r0 * m_counters_per_rank + c0;
          if (i >= 0 && i < (int)m_raa.size()) {
            const int before = m_raa[i];
            m_raa[i] = std::max(0, before - dec);
            s_dec_applied += before - m_raa[i];
            // ⚠ [B-1 교차검증 PAIR-05] **state 2(쌍 닫는 중)는 건드리지 않는다.**
            //   랭크 전체를 0 으로 덮으면 이미 close-row 를 큐에 넣은 카운터가
            //   상태를 잃고, m_closing_mask 도 정리되지 않아 그 쌍이 영영 닫히지
            //   않는다(비트가 서 있어 재발행도 안 한다). REFab 이 감산했더라도
            //   진행 중인 RFM 을 끝내는 편이 보수적이다.
            if (m_pending[i] != 2) m_pending[i] = 0;
            sync_block(r0, c0);   // [P5-07]
          }
          (is_rfm ? s_rfm_decrements : s_ref_decrements)++;
        } else if (r0 >= 0) {
          // 주소 미지정 REFpb — 어느 쌍인지 모르므로 **랭크 전체**를 감산한다.
          //   0번으로 접는 것보다 보수적이고, 미지정의 의미(전 bank precharge 요구)와도 맞다.
          for (int c = 0; c < m_counters_per_rank; c++) {
            const int i = r0 * m_counters_per_rank + c;
            const int before = m_raa[i];
            m_raa[i] = std::max(0, before - dec);
            s_dec_applied += before - m_raa[i];
            // ⚠ [B-1 교차검증 PAIR-05] **state 2(쌍 닫는 중)는 건드리지 않는다.**
            //   랭크 전체를 0 으로 덮으면 이미 close-row 를 큐에 넣은 카운터가
            //   상태를 잃고, m_closing_mask 도 정리되지 않아 그 쌍이 영영 닫히지
            //   않는다(비트가 서 있어 재발행도 안 한다). REFab 이 감산했더라도
            //   진행 중인 RFM 을 끝내는 편이 보수적이다.
            if (m_pending[i] != 2) m_pending[i] = 0;
            sync_block(r0, c);   // [P5-07]
          }
          (is_rfm ? s_rfm_decrements : s_ref_decrements)++;
        }
        return;
      }

      // --- ACT 누적 ---
      // ⚠ **ACT-1 만 센다.** LPDDR5X 는 2단 ACT 이고 `m_command_meta` 는 ACT-1 과
      //   ACT-2 를 **둘 다** is_opening=true / scope=row 로 선언한다 (LPDDR5X.cpp 의 m_command_meta 표).
      //   `is_opening && scope == row` 로 거르면 한 번의 activation 을 **두 번** 센다 —
      //   실측으로 RAA 가 79,967 이 아니라 159,934 를 보고 RFM 이 정확히 2배 발행됐다.
      //   같은 파일의 전력 모델(:2266)이 이 함정을 명시적으로 경고하는데도 여기서
      //   반복했다 (P5 교차검증 CRITICAL, 5개 축이 독립 지목).
      if (req_it->command != m_cmd_act1) return;

      const int rank = req_it->addr_vec[m_rank_level];
      const int c = counter_of(req_it->addr_vec);
      if (rank < 0 || c < 0) return;      // ACT 는 항상 주소가 있다. 없으면 세지 않는다.
      const int idx = rank * m_counters_per_rank + c;
      int& raa = m_raa[idx];
      raa++;
      s_raa_activates++;
      s_raa_max = std::max(s_raa_max, raa);

      // ⚠ 이 ACT 는 **이미 통과했다** — 플러그인은 컨트롤러가 발행하기 직전에
      //   불리고 request_found 를 값으로 받는다. 임계를 넘은 채 통과한 것을 센다.
      if (raa > m_RAAMMT) s_raa_overshoot_acts++;
      sync_block(rank, c);   // [P5-07] 상한에 닿으면 다음 사이클부터 ACT 를 막는다

      // ⚠ **pending 플래그가 이제 진짜로 필요하다.** 감산을 커맨드 발행 시점으로
      //   옮겼으므로 큐에 들어간 RFM 이 아직 안 나갔으면 카운터가 계속 높다 —
      //   플래그가 없으면 매 ACT 마다 RFM 을 중복 발행한다.
      if (raa < m_trigger || m_pending[idx]) return;

      // [ERRATA E-12 (10)] RFMTH 면제 — 켜져 있으면 **RAA 값과 무관하게** 발행하지 않는다.
      //   ⚠ 이 지점이어야 한다: `m_trigger` 를 통과한 뒤여야 "면제 때문에 안 냈다" 를
      //     셀 수 있다. 앞에서 return 하면 억제 횟수가 트리거 미달과 섞인다.
      //   ⚠ hard block 은 **그대로 둔다** — RAAMMT 에서 ACT 를 막는 것은 별개 규범이고
      //     (E-12 (4)) 면제 대상이 아니다. 면제되는 것은 **RFM 발행 요구**뿐이다.
      if (m_honor_rfmth && !s_rfm_required_by_gate) {
        s_rfm_suppressed_by_gate++;
        return;
      }

      // RFM 을 우선순위로 넣는다. 다음 사이클부터 이 bank 의 ACT 가 밀린다.
      //
      // ⚠ **row / column 을 반드시 지운다.** ACT 요청의 주소를 그대로 물려주면
      //   preq 기계가 그 row 를 여는 커맨드를 요구할 수 있고, 그 ACT 가 다시
      //   카운터를 올려 순환한다 — 실측으로 시뮬레이션이 진행하지 않았다(hang).
      //   RFM 은 row 를 지정하지 않는 유지보수 커맨드다.
      std::vector<int> addr = req_it->addr_vec;
      if (m_row_level >= 0) addr[m_row_level] = -1;
      const int col_level = m_dram->m_levels("column");
      if (col_level >= 0 && col_level < (int)addr.size()) addr[col_level] = -1;
      if (!m_per_bank_rfm) {
        // RFMab — 랭크 전체. bank 좌표도 지운다.
        if (m_bg_level >= 0) addr[m_bg_level] = -1;
        addr[m_bank_level] = -1;
      }
      if (m_per_bank_rfm) {
        // 대상 쌍을 닫아야 한다. **여기서 상태를 보면 안 된다.**
        //
        // ⚠⚠ 플러그인의 update() 는 컨트롤러가 `issue_command` 를 부르기
        //   **직전**에 실행된다 (generic_dram_controller 의 plugin->update / issue_command 순서). 즉 지금
        //   DRAM 상태에는 **이 ACT 가 아직 반영돼 있지 않다** — 대상 bank 가
        //   닫힌 것처럼 보인다. 여기서 ensure_closed 를 부르면 "이미 닫혔다" 는
        //   답을 받아 RFMpb 를 곧바로 큐에 넣고, 그 직후 이 ACT 가 bank 를 연다.
        //   그러면 RFMpb 의 preq 가 다시 precharge 를 요구하고 PREA 로 간다.
        //   실측: 그렇게 했을 때 lp5x_raa_pb 의 n_PREA 가 **256 건**이나 남았다.
        //   (LPDDR5X::issue_command 의 순서 주석이 경고하는 것과 같은 함정이다.)
        //
        // -> 항상 "닫는 중" 상태로 들어가고, **다음 사이클**의 retry_closing 이
        //    ACT 가 반영된 상태를 보고 판단하게 한다.
        const int bg = (m_bg_level >= 0 && addr[m_bg_level] >= 0) ? addr[m_bg_level] : 0;
        // [PAIR-09] 쌍 크기를 박지 않는다 — closer 와 같은 상수를 쓴다.
        const int P = BankPairCloser::PAIR;
        m_rfm_flat[idx] = ((bg * m_banks_per_bg + addr[m_bank_level]) / P) * P;
        m_pending[idx] = 2;
        // [PBR-A1] 쌍을 예약한다 — 해제는 RFMpb 가 실제로 발행될 때 장치가 한다.
        for (int k = 0; k < P; k++)
          m_dram->notify("refresh_reserve", res_key(rank, m_rfm_flat[idx] + k));
        return;
      }
      Request rfm(addr, m_rfm_req_id);
      if (m_ctrl->priority_send(rfm)) {
        s_rfm_issued++;
        m_pending[idx] = 1;      // 감산은 그 RFM 이 **실제로 발행될 때** 위에서 한다
      } else {
        s_rfm_send_failed++;
      }
    };

    /** LPDDR5X 의 refresh 예약 테이블 인덱스 — [ch][rank][flat bank] 평탄화. */
    uint64_t res_key(int r, int flat) const {
      return (uint64_t)((m_ctrl->m_channel_id * m_num_ranks + r)
                        * m_dram->get_level_size("bankgroup")
                        * m_dram->get_level_size("bank") + flat);
    }

    /** 쌍이 닫히기를 기다리는 카운터를 재시도한다 (m_pending == 2). */
    void retry_closing() {
      if (!m_per_bank_rfm) return;
      for (size_t i = 0; i < m_pending.size(); i++) {
        if (m_pending[i] != 2) continue;
        const int rank = (int)i / m_counters_per_rank;
        if (!m_closer.ensure_closed(rank, m_rfm_flat[i], m_cmd_rfmpb, m_closing_mask[i]))
          continue;
        Request rfm(m_closer.make_addr(rank, m_rfm_flat[i]), m_rfm_req_id);
        if (m_ctrl->priority_send(rfm)) { s_rfm_issued++; m_pending[i] = 1; }
        else s_rfm_send_failed++;
      }
    };

  private:
    int m_raadec_mult_override = 0;

    /** flat bank -> counter. ⚠ **-1(미지정) 을 0 으로 접지 말 것.**
     *
     *  한때 `std::max(0, addr[bank])` 로 -1 을 0 으로 만들었다 (R-7). 그러면
     *  주소가 미지정인 REFpb/RFMpb 가 **항상 counter 0 을 감산**해 조용한 오귀속이
     *  된다. 미지정은 "어느 것인지 모른다" 이지 "0번" 이 아니다.
     *  호출부가 -1 을 걸러야 하고, 여기서는 방어적으로 -1 을 돌려준다.
     */
    /** RAA 가 바뀐 뒤 hard block 상태를 장치와 동기화한다.
     *  ⚠ **증가·감산 **모든** 지점에서 불러야 한다.** 한 곳이라도 빠지면 차단이
     *    안 걸리거나(상한 미강제) 안 풀린다(livelock — 장치 워치독이 throw 한다). */
    void sync_block(int rank, int c) {
      if (!m_hard_block) return;
      const int idx = rank * m_counters_per_rank + c;
      if (idx < 0 || idx >= (int)m_blocked.size()) return;
      const bool want = (m_raa[idx] >= m_RAAMMT);
      if (want == (bool)m_blocked[idx]) return;
      m_blocked[idx] = want ? 1 : 0;
      const char* key = want ? "raa_block" : "raa_unblock";
      for (int b = 0; b < m_banks_per_counter; b++)
        m_dram->notify(key, res_key(rank, c * m_banks_per_counter + b));
      if (want) s_hard_block_engaged++;
    }

    int counter_of(const AddrVec_t& addr) const {
      const int bk_raw = addr[m_bank_level];
      if (bk_raw < 0) return -1;
      const int bg = (m_bg_level >= 0 && addr[m_bg_level] >= 0) ? addr[m_bg_level] : 0;
      const int bk = bk_raw;
      const int per_bg = m_dram->get_level_size("bank");
      const int flat = (m_bg_level >= 0) ? bg * per_bg + bk : bk;
      return flat / m_banks_per_counter;
    }

    void load_rfm_spec() {
      auto found = rfm_presets.find(m_die);
      if (found == rfm_presets.end()) {
        std::string avail;
        for (const auto& [k, v] : rfm_presets)
          avail += (avail.empty() ? "" : ", ") + k + "(" + v.doc_rev + ")";
        throw ConfigurationError(
            "RAAManager: unknown die '{}'. Available: {}. ⚠ RAAIMT is indexed by "
            "**die revision, not density** (ERRATA E-3) - the [REF] '8 Gb 48 vs 16 Gb 112' "
            "comparison mixes a 2025 die with 2022 dies. Within one generation it goes "
            "8 Gb 48 -> 12/16 Gb 40, which is monotone and unremarkable.",
            m_die, avail);
      }
      const RfmSpec& sp = found->second;
      m_RAAIMT = sp.RAAIMT;
      m_RAAMMT = sp.RAAIMT * sp.RAAMULT;
      const int mult = m_raadec_mult_override > 0 ? m_raadec_mult_override : sp.RAADEC_mult;
      m_RAADEC = sp.RAAIMT * mult;
      m_banks_per_counter = sp.banks_per_counter;
      m_counters_per_rank = sp.counters_per_rank;
      // [P5-CSV-9] `arfm` 은 로드되고도 아무도 안 읽는 죽은 데이터였다.
      //   ARFM(adaptive RFM)은 모델링하지 않지만, **어느 die 를 썼는지와 그 die 가
      //   ARFM 을 지원하는지는 결과에 남아야 한다** — ARFM 을 쓰는 부품은 RAAIMT 보다
      //   낮은 임계로 동작할 수 있어 여기 수치가 상한이 된다.
      s_die_supports_arfm = sp.arfm ? 1 : 0;

      // ⚠ **die 와 config 의 밀도가 맞는지 대조한다.** M5 가 IDD 세트에서 배운 것과
      //   같은 실수를 여기서 반복하지 않는다 — RAAIMT 은 die 속성이고 밀도가 아니지만,
      //   그 die 를 다른 밀도 config 에 물리면 refresh 타이밍과 어긋난다.
      const int cfg_density = m_dram->m_organization.density;
      if (sp.density_Mb != cfg_density) {
        m_logger->warn(
            "RAAManager: die '{}' is a {} Mb part ({}) but this configuration is {} Mb. "
            "RAAIMT follows die revision, not density (E-3), so the counter threshold is "
            "still meaningful - but refresh timing comes from the configured density and "
            "the two no longer describe the same part. Label results [EST].",
            m_die, sp.density_Mb, sp.doc_rev, cfg_density);
      }

      if (m_counters_per_rank * m_banks_per_counter != m_banks_per_rank) {
        throw ConfigurationError(
            "RAAManager: die '{}' declares {} counters x {} banks = {}, but this "
            "configuration has {} banks per rank.", m_die, m_counters_per_rank,
            m_banks_per_counter, m_counters_per_rank * m_banks_per_counter,
            m_banks_per_rank);
      }

      // --- RFMTH 게이트 (E-3). T3-4 의 실제 내용이다. ---
      const double tCK_ns = m_dram->m_timing_vals("tCK_ps") / 1000.0;
      // [ERRATA E-14 (2)] 스펙은 `tRC **absolute min**` 을 쓴다 — speed-bin 반올림값이
      //   아니다. Table 319 가 `160*60 ns` 로 **60 ns 고정**을 쓴다.
      //     tRAS min  = max(42 ns, 3 nCK)   tRPpb min = max(18 ns, 2 nCK)
      //   우리 세 speed bin 에서 ns 항이 지배하므로 60 ns 다. ⚠ **"속도 무관" 이 아니라
      //   하한**이다 (저주파 67 MHz -> 74.6 / 온도 디레이트 -> 63.75 / E-DVFSC -> 62;
      //   전부 RFMTH 를 키우므로 60 ns 기준은 보수적) — 그래서 max() 형태를 유지한다.
      //   ⚠ 종전 구현 `(nRAS + nRPpb) x tCK` 는 60.23 / 60.50 / 60.47 ns
      //     (7500 / 8533 / 9600) 로 **속도에 따라 변했다** — 종류가 틀린 오류다.
      //   max(...) 형태를 유지하는 이유: 극단적으로 느린 tCK 에서도 스펙 식과 같게.
      const double tRC_absmin_ns = std::max(42.0, 3.0 * tCK_ns)
                                 + std::max(18.0, 2.0 * tCK_ns);
      const double tRC_rounded_ns = (m_dram->m_timing_vals("nRAS")
                                   + m_dram->m_timing_vals("nRPpb")) * tCK_ns;
      const double tRC_ns = m_rfmth_spec_formula ? tRC_absmin_ns : tRC_rounded_ns;
      // 🔴 [ERRATA E-14] 이 자리의 주석은 **거꾸로 경고하고 있었다.**
      //   종전: "카운터 1개가 bank 2개를 덮으니 충전율이 2/tRC 다. 제수를 빼면
      //   2022 세대가 오판된다." -> **스펙의 워크드 예제가 그것을 반증한다**:
      //     Table 319 (RFMSB=00b, 1카운터/2bank = 우리 구성): RFMTH 9600 ns
      //       — 원문이 `(160*60 ns)` 라고 괄호로 명시 -> 제수 없음
      //     Table 320 (RFMSB/RFMSBC=01b/01b, 1카운터/1bank): RFMTH **9600 ns** — 동일
      //   -> RFMTH 는 카운터 granularity 에 **불변**이다.
      //   우리 논거대로면 01b/01b(제수 1)에서 9600, 00b(제수 2)에서 4800 이 나와야
      //   한다. 스펙은 **양쪽 모두 9600** 을 준다. 즉 제수는 "스펙에 없는 우리 유도"
      //   가 아니라 **스펙이 두 granularity 양쪽에서 반증하는 값**이다.
      // 기본 = 스펙 식(제수 1). false 는 종전(틀린) 결과 재현·변이시험·대조용이다.
      const int rfmth_div = m_rfmth_spec_formula ? 1 : m_banks_per_counter;
      s_rfmth_us = m_RAAIMT * tRC_ns / rfmth_div / 1000.0;
      s_rfmth_divisor = rfmth_div;
      const double tREFI_us = m_dram->m_timing_vals("nREFI") * tCK_ns / 1000.0;
      s_rfm_required_by_gate = (tREFI_us > s_rfmth_us) ? 1 : 0;

      m_logger->info(
          "die {} : RAAIMT {} / RAAMMT {} / RAADEC {} (mult {}) / {} counters x {} banks. "
          "policy {} (trigger at RAA >= {}). "
          "RFMTH = RAAIMT x tRC(abs min) / divisor = {} x {:.1f} ns / {} = {:.3f} us  "
          "vs  tREFI {:.3f} us  ->  "
          "RFM {}.",
          m_die, m_RAAIMT, m_RAAMMT, m_RAADEC, mult, m_counters_per_rank,
          m_banks_per_counter, m_lazy ? "lazy" : "eager", m_trigger,
          // [E-14] 종전엔 `m_banks_per_counter` 를 찍었다 -> 스펙 식(rfmth_div=1)에서
          //   "112 x 60.0 ns / 2 = 6.720 us" 처럼 **산수가 어긋난 로그**를 냈다.
          m_RAAIMT, tRC_ns, rfmth_div, s_rfmth_us, tREFI_us,
          s_rfm_required_by_gate ? "REQUIRED" : "**NOT REQUIRED** (E-3 gate)");

      if (!s_rfm_required_by_gate) {
        m_logger->warn(
            "die {}: tREFI ({:.3f} us) <= RFMTH ({:.3f} us), so RFM is NOT REQUIRED - "
            "the refresh window physically cannot hold {} activates. The spec makes this "
            "exemption ABSOLUTE ([DS-SKX] section 7.7.5.1, verbatim): \"Operation at the "
            "tREFIe indicated by RFMTH, or operation at any higher refresh rate (i.e. "
            "shorter tREFIe) is exempt from RFM requirements REGARDLESS OF ANY RAA COUNT "
            "VALUE.\" This run has honor_rfmth_exemption = {}, so RFM is {}. With the "
            "exemption OFF the RFM figures from this run are a COUNTERFACTUAL (what RFM "
            "would cost if the part needed it), not what a real part of this die revision "
            "would do - label them accordingly. That off/on distinction - not a '2.3x "
            "frequency' difference - is what separates the 2022 and 2025 die generations "
            "(ERRATA E-3, E-12 (10)).",
            m_die, tREFI_us, s_rfmth_us, m_RAAIMT,
            m_honor_rfmth ? "true" : "false",
            m_honor_rfmth ? "SUPPRESSED (spec-conformant)"
                          : "still counted and issued (counterfactual)");
      }
    }
};

}       // namespace Ramulator
