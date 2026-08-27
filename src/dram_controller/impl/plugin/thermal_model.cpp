#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>
#include <vector>

#include "base/base.h"
#include "dram_controller/controller.h"
#include "dram_controller/plugin.h"

// params/thermal.csv 에서 생성. `python3 scripts/gen_presets.py` 로 재생성한다.
#include "THERMAL_presets.inc"

namespace Ramulator {

/**
 * @brief  [P7-01 / P7-02] 패키지 lumped-RC 열 모델.
 *
 * ## 무엇을 하는가
 *
 *     구간마다 (기본 100 µs):
 *       P_pkg[p]   = ΣE(패키지 p 의 채널·랭크) / Δt          [W]
 *       ΔT_self[p] = P_pkg[p] × θ                            [°C]
 *       T_j[p]     = T_ambient + ΔT_self[p]                  (+ ΔT_coupling — P7-03)
 *
 * ## 왜 device impl 이 아니라 플러그인인가 ([PLAN] §2.6)
 *
 * 열 파라미터(θ, T_ambient, coupling)를 DRAM 표준 정의와 섞으면 §4 의 파라미터
 * 추적성이 무너진다. 그리고 플러그인이면 **열 모델을 config 한 줄로 끄고** 되먹임
 * 효과를 단독 분리 측정할 수 있다 (P7-08).
 *
 * ## 채널별 플러그인이 어떻게 패키지를 보는가
 *
 * 플러그인은 컨트롤러(=채널)마다 하나씩 생긴다. 그런데 패키지 전력은 **여러 채널의
 * 합**이고 결합(P7-03)은 **패키지 간**이다. 그래서 `m_channel_id == 0` 인 인스턴스
 * 하나만 **집계자**로 동작하고 나머지는 아무것도 하지 않는다. 집계자는 모든 채널을
 * `m_dram->sample_rank_energy_nJ(ch, ra)` 로 직접 표본한다 — 모든 컨트롤러가 **같은
 * IDRAM 객체**를 공유하므로 가능하다. 인스턴스 간 통신이 필요 없다.
 *
 * ⚠ **`channels_per_package` 는 여기서 파라미터로 받는다.** 메모리 시스템의
 *   `topology` 그룹(P6-01)과 **같은 값이어야 하지만 프로그램적으로 묶여 있지 않다** —
 *   플러그인은 다른 컴포넌트의 config 그룹을 읽을 수 없다. 그래서 아래
 *   `thermal_channels_per_package` stat 으로 실제 사용값을 **노출**하고,
 *   `scripts/check_channel_symmetry.py` 계열이 topology stat 과 비교한다.
 *   ⚠ 이 저장소는 "두 곳에 같은 상수를 따로 두고 주석으로 묶는" 실패를 이미
 *     겪었다 (bank 쌍 크기 — 예약 누수로 런타임이 97배). 그래서 값을 숨기지 않는다.
 *
 * ## 이 클래스가 **하지 않는** 것 (P7-01/02 범위)
 *
 * - 되먹임 없음. `notify("temperature")` 를 부르지 않는다 — P7-04.
 *   그래서 이 플러그인을 켠 실행의 `total_energy` 는 끈 실행과 **비트 동일**해야
 *   하고, 그것이 표본의 비파괴성을 고정하는 검사다.
 * - 결합 없음 (`ΔT_coupling`) — P7-03.
 * - 열 시정수 없음. `T_j` 는 구간 평균전력에 대한 **정상상태** 값이다. 패키지
 *   시정수(~초)가 구간(~100 µs)보다 훨씬 크므로 이것은 과도응답이 아니라
 *   "이 구간의 부하가 지속되면 도달할 온도" 다. 과도는 P7-03 의 damping 이 다룬다.
 *
 * ## θ 를 무엇으로 잡는가 — **이 선택이 결론을 지배한다**
 *
 * `theta_source: eff | forced | natural`.
 *   eff     = θ_JC ∥ θ_JB. **θ_JA 가 아니라 그 하한**이다 (ERRATA E-10).
 *             [REF] §4.1 이 쓰는 값이고, 이것으로는 전 격자에서 85 °C 교차가 없다.
 *   forced  = θ_JA 강제대류 [EST]. 이것으로는 T_amb 35 °C 에서 이미 교차한다.
 *   natural = θ_JA 자연대류 [EST]. 참고 상한.
 * 기본값을 `eff` 로 둔다 — [REF] 를 그대로 재현하는 것이 기준선이기 때문이고,
 * **하한이라는 사실을 stat 이름과 경고로 매번 노출한다.**
 */
class ThermalModel : public IControllerPlugin, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IControllerPlugin, ThermalModel, "ThermalModel",
      "Package lumped-RC thermal model (P7): interval power -> junction temperature.")

  private:
    IDRAM* m_dram = nullptr;
    Logger_t m_logger;

    bool   m_leader = false;          // channel 0 만 집계한다
    int    m_n_ch = 0, m_n_ra = 0, m_n_pkg = 0, m_ch_per_pkg = 0;
    double m_theta = 0.0;             // 사용 중인 열저항 [°C/W]
    double m_theta_JB = 0.0;          // 결합 경로 저항 (P7-03)
    double m_coupling = 0.0;          // [EST] 결합 계수 — 0 이면 결합 없음
    double m_damp_max = 5.0;          // 스텝당 |ΔT_j| 상한 [°C]
    int    m_pkg_declared = 0;        // 선언된 패키지 수 (복제 허용)
    // [P7-04] 되먹임 — 온도 -> MR4 배수
    bool   m_feedback = false;
    std::vector<double> m_mr4_thresholds_C;   // 오름차순 임계
    std::vector<double> m_mr4_multipliers;    // 각 임계 **초과** 시 배수
    double m_mr4_current = 1.0;
    double m_mr4_hyst = 0.0;          // 하강 임계 = 상승 임계 - 이 값
    std::string m_mr4_table;
    double m_T_amb = 0.0;
    Clk_t  m_interval_ck = 0;         // 구간 길이 [CK]
    Clk_t  m_next_ck = 0;
    double m_interval_ns_param = 100000.0;
    /** ⚠ **자체 클럭.** `IDRAM::m_clk` 은 `Clocked<>` 에서 protected 라 플러그인이
     *  읽을 수 없다. `update()` 는 컨트롤러 tick 마다 **무조건** 호출되고
     *  (`generic_dram_controller.cpp` 의 3단계 — 요청을 못 찾아도 호출된다),
     *  메모리 시스템이 DRAM 과 컨트롤러를 lockstep 으로 tick 하므로 이 카운터는
     *  DRAM 클럭과 같다. 최대 1 CK 위상차는 100 µs 구간에서 무의미하다. */
    Clk_t  m_local_clk = 0;
    double m_tCK_ns = 0.0;
    std::string m_package, m_theta_src;

    std::vector<double> m_last_E;     // 채널×랭크 직전 표본 [nJ]
    std::vector<double> m_T_j;        // 패키지별 최근 접합온도 [°C]

    // stats
    double s_T_j_max = 0.0, s_T_j_final = 0.0, s_T_j_mean = 0.0;
    double s_P_pkg_max_W = 0.0, s_P_pkg_mean_W = 0.0;
    double s_dT_self_max = 0.0;
    double s_theta_used = 0.0, s_T_ambient = 0.0;
    int    s_samples = 0, s_cross_85 = 0, s_theta_is_lower_bound = 0;
    int    s_ch_per_pkg = 0, s_n_pkg = 0, s_sample_unsupported = 0;
    int    s_ch_replicated = 0;     // 시믈 채널이 패키지보다 적어 복제한 채널 수
    int    s_ch_simulated = 0;
    int    s_pkg_replicated = 0;    // 선언 패키지가 시믈보다 많아 복제한 수
    double s_coupling = 0.0, s_damp_max = 0.0;
    double s_dT_coup_max = 0.0;
    /** ⚠ **평균 기반 ΔT_self.** P4-17 후처리(`post_thermal.py`)는 전 구간 평균전력을
     *  쓰므로 `*_max` 와 비교하면 **없는 불일치를 쫓게 된다** — 실측 0.19 % 차이가
     *  전부 max-vs-mean 이었다 (후처리 3.7965 vs 시뮬 max 3.8039 °C).
     *  이 stat 이 있으면 두 구현이 **마지막 자리까지** 대조된다 (P7-06). */
    double s_dT_self_mean = 0.0;
    double s_coup_over_self = 0.0;  // ΔT_coup / ΔT_self — **1 을 넘으면 결합이 지배한다**
    int    s_damp_clamps = 0;
    int    s_feedback_enabled = 0, s_mr4_changes = 0;
    int    s_mr4_up = 0, s_mr4_down = 0;
    /** ⚠ **리미트 사이클(채터링) 지표.** min(상승, 하강) 이 0 이 아니면 루프가
     *  임계에서 왕복한다. P7-00 이 확정한 대로 memory-bound 에서 되먹임은 **음**
     *  이므로, 배수를 올리면 평균전력이 떨어져 T_j 가 임계 아래로 내려가고 다시
     *  올라간다 — MR4 가 히스테리시스 없는 이산 계단이라 진동한다.
     *  **발산이 아니라 채터링이다.** 실제 컨트롤러가 MR4 판독에 히스테리시스를
     *  두는 이유가 이것이고, `mr4_hysteresis_C` 로 그것을 재현한다. */
    int    s_mr4_hunting = 0;
    double s_mr4_hyst = 0.0;
    /*** [P7-05] **runaway 검출** *******************************************
     * 정의: **컨트롤러가 최대 배수를 걸었는데도 T_j 가 최상단 임계 아래로
     *   내려오지 않는다.** 즉 제어 권한이 소진됐다. 이것이 이 모델이 말할 수 있는
     *   "열폭주" 의 조작적 정의다 — 온도가 무한히 오르는 것을 보이는 것이 아니라,
     *   **MR4 로는 더 이상 대응할 수 없는 상태에 도달했음**을 보인다.
     *
     * ⚠ abort 하지 않는다 ([PLAN] §2.6). 발산은 실패가 아니라 관측 대상이므로
     *   stat 으로 기록하고 정상 종료한다.
     *
     * ⚠ 채터링(`thermal_mr4_hunting > 0`)과 **배타적**이다 — 왕복은 제어가
     *   먹히고 있다는 증거다. 둘을 구별하지 않으면 "MR4 변경 횟수가 많다" 를
     *   발산으로 오독한다. 실측: T_amb 50 에서 7회 변경은 **수렴**이었다.
     *********************************************************************/
    int    s_runaway = 0, s_runaway_step = -1;
    double s_runaway_Tj = 0.0, s_ceiling_mult = 0.0;
    double s_mr4_max = 1.0, s_mr4_final = 1.0;
    double s_mr4_time_weighted = 0.0;   // Σ(배수 x Δt) / Σ Δt
    /** ⚠ **감쇠 없는 정상상태 목표.** damping 은 P7-04 의 되먹임 발산을 막기 위한
     *  **수치 가드**이고 열 시정수가 아니다 — 100 µs 구간에 5 °C 상한은
     *  50,000 °C/s 로, 어떤 패키지 시정수보다도 훨씬 빠르다. 그래서 되먹임이
     *  없는 실행에서 damping 은 안정화가 아니라 **왜곡**이다.
     *  실행이 짧으면 `T_j` 가 램프 도중에 끊겨 **"교차 없음" 으로 조용히 오독된다**
     *  (실측: theta_source=forced 에서 55 °C 를 5 °C/스텝으로 오르려면 12 스텝).
     *  -> 감쇠를 거치지 않은 목표를 따로 노출한다. 85 °C 교차 판정은 **이것**으로 한다. */
    double s_T_j_steady_max = 0.0;
    double s_T_j_ramp_gap = 0.0;    // 정상상태 목표 - 실제 도달 (0 이면 수렴)
    Clk_t  m_last_sample_ck = 0;
    /** ⚠ **시간가중** 누적이다. 구간 길이가 균일하지 않다 — 마지막 구간은 꼬리
     *  나머지이므로 짧다. 비가중 평균을 쓰면 `thermal_P_pkg_mean_W` 가
     *  `avg_power_mW_per_channel x channels_per_package` 와 어긋난다 (실측 0.05 %).
     *  그 등식은 열 모델이 에너지 모델과 같은 것을 보고 있다는 **유일한 교차검증**
     *  이므로 정확히 맞아야 한다. 물리적으로도 ΔT 를 정하는 것은 시간가중 평균이다. */
    double m_T_j_ns_sum = 0.0;     // Σ (T_j 평균 x Δt)
    double m_E_sum = 0.0;          // Σ 패키지 구간 에너지 [nJ]
    double m_t_sum = 0.0;          // Σ Δt [ns]
    double m_mr4_ns_sum = 0.0;     // Σ (배수 x Δt)
    std::vector<double> m_P_pkg;   // 이번 구간의 패키지별 전력 [W] (2단계용)

  public:
    void init() override {
      m_package    = param<std::string>("package")
                       .desc("thermal.csv 의 패키지 이름")
                       .default_val(std::string("441ball_EK"));
      m_theta_src  = param<std::string>("theta_source")
                       .desc("eff (하한, [REF] §4.1) | forced [EST] | natural [EST]")
                       .default_val(std::string("eff"));
      m_T_amb      = param<double>("T_ambient_C").default_val(45.0);
      m_ch_per_pkg = param<int>("channels_per_package").default_val(0);   // 0 = 전 채널 1패키지
      m_interval_ns_param = param<double>("interval_ns").default_val(100000.0);  // 100 µs

      /*** [P7-03] 패키지 간 열 결합 ([PLAN] §2.6, **[EST]**) ****************
       *
       *     ΔT_coup[p] = coupling_factor × Σ_{q≠p} P_pkg[q] × θ_JB / N_pkg
       *
       * 근거: θ_JB 경로는 **공유 PCB** 를 지나므로 이웃 패키지의 열이 같은 보드로
       *   들어온다 (`params/thermal.csv` 가 그렇게 적는다). 평균장 근사다.
       *
       * ⚠⚠ **이 식은 결합을 자기발열보다 강하게 만든다 — 그리고 그것은
       *   ERRATA E-10 의 부작용이다.** 자기발열은 `θ_eff = 1.94` 를 쓰고 결합은
       *   `θ_JB = 6.3` 을 쓰므로, 와트당 결합이 **3.2배 더 효과적**이다.
       *   물리적으로 뒤집혀 있다 — 이웃의 열이 내 접합에 도달하는 효율이 내 열이
       *   보드로 빠지는 효율보다 클 수 없다.
       *   원인은 결합식이 아니라 **자기발열 쪽 θ 가 하한이라는 것**이다.
       *   `theta_source: forced`(28) 를 쓰면 자기발열이 다시 지배한다.
       *   -> 그래서 `thermal_dT_coup_over_self` 를 stat 으로 노출한다. 1 을 넘는
       *      실행은 "결합이 지배한다" 가 아니라 "**θ 를 하한으로 잡았다**" 로
       *      읽어야 한다. 그 구별이 논문에서 85 °C 교차의 **기전 귀속**을 가른다.
       *
       * 기본값 0 = 결합 없음. [PLAN] 의 sweep 값은 1.0 / 1.5 / 2.0 이다.
       ***********************************************************************/
      m_coupling = param<double>("coupling_factor").default_val(0.0);
      if (m_coupling < 0.0) {
        throw ConfigurationError(
            "ThermalModel: coupling_factor = {} is negative. Negative coupling would mean "
            "a neighbouring package COOLS this one, which the shared-board conduction path "
            "cannot do.", m_coupling);
      }
      m_pkg_declared = param<int>("packages").default_val(0);   // 0 = 채널에서 유도

      /*** damping — **스텝당 ΔT 상한** ([PLAN] §2.6) *************************
       * 양의 되먹임(P7-04)이 붙으면 T_j 가 스텝 간에 발산·진동할 수 있다.
       * 물리적으로도 T_j 가 구간 하나에서 정상상태로 **점프**하는 것은 틀렸다 —
       * 패키지 시정수는 ~초이고 구간은 ~100 µs 다. 이 상한은 그 시정수의 거친 대용이다.
       *
       * ⚠ **되먹임이 없으면 이 상한은 T_j 를 지연시킬 뿐 안정화하지 않는다.**
       *   P7-04 이전에는 T_j 가 구간 전력의 함수일 뿐이므로 진동할 것이 없다.
       *   상한이 자주 발동하면 보고된 T_j 는 정상상태가 아니라 **과도값**이므로,
       *   `thermal_damping_clamps` 로 그 사실을 노출한다.
       ***********************************************************************/
      /*** [P7-04] 열 -> DRAM 되먹임 ****************************************
       *
       *     T_j -> MR4 refresh 배수 -> nREFI -> (전력, 성능) -> T_j
       *
       * ⚠ **임계·배수 매핑이 여기 있는 이유**: "85 °C 초과 시 refresh 2배" 는
       *   스펙 조항이 아니다 (ERRATA E-7). 실제 기전은 MR4 OP[4:0] 이고 배수 집합만
       *   스펙이 정한다 — 어느 온도에서 어느 배수로 갈지는 **컨트롤러 정책**이다.
       *   그래서 장치는 배수만 받고(`notify("refresh_multiplier")`), 정책은 여기 있다.
       *   기본값 85 -> 2x 는 널리 인용되는 값이지만 **[EST]** 다.
       *
       * ⚠ 배수는 **MR4 사다리로 제한**한다 — 임의 실수를 허용하면 스펙에 없는 refresh
       *   주기로 결론을 내게 된다. ⚠⚠ 이 표의 수는 **우리 rate 배수**(tREFI / m)이고
       *   MR4 의 `RM` 은 **interval 배수**여서 방향이 반대다 (`m = 1/RM`).
       *   허용값: `m ∈ {0.125, 0.167, 0.25, 0.303, 0.4, 0.5, 0.588, 0.769, 1.0,
       *   **1.429**, 2, 4, 8}` — 85 °C 직상 첫 계단이 `RM 0.7x = m 1.429` 다.
       *   기본값 `85:2` 는 스펙 용어로 **MR4 0.5x** 이고, 스펙 사다리의 첫 계단(0.7x)을
       *   건너뛴다. 그것은 AMD PG456 이 구현하는 사다리(1x/0.5x/0.25x/0.125x)와 같다.
       *
       * ⚠ **되먹임의 부호는 듀티에 따라 다르다** (P7-00 / ERRATA E-11).
       *   memory-bound 에서는 배수를 올리면 평균전력이 **떨어져** 루프가 수렴한다.
       *   frontend-bound 에서만 발산할 수 있다. 즉 이 루프를 켜는 것 자체가
       *   "발산한다" 를 뜻하지 않는다 — 그것이 P7-05/07 이 측정할 것이다.
       ***********************************************************************/
      m_feedback = param<bool>("feedback").default_val(false);

      /** 임계->배수 표를 **문자열 하나**로 받는다: `"85:2,95:4,105:8"`.
       *
       *  ⚠ 처음에 `std::vector<double>` 두 개로 받았는데 **`-p` 로 덮을 수 없다** —
       *    오버라이드가 스칼라 YAML 문자열을 만들어 시퀀스 파싱이 실패한다
       *    ("Failed to parse Param"). P7-07 의 격자가 이 표를 축으로 쓰므로 그것은
       *    치명적이다. 문자열 표는 sweep 가능하고, 쌍이 한 토큰 안에 있으므로
       *    **길이 불일치라는 오류 부류 자체가 사라진다.** */
      m_mr4_table = param<std::string>("mr4_table")
                      .desc("온도:배수 쌍의 콤마 목록 (예: 85:2,95:4). 배수는 MR4 집합")
                      .default_val(std::string("85:2"));
      parse_mr4_table(m_mr4_table);

      /** 상승 임계와 하강 임계를 벌린다. 0 이면 히스테리시스 없음 — 임계에서
       *  왕복한다 (실측: T_amb 50 °C 에서 MR4 가 **7회 토글**). */
      m_mr4_hyst = param<double>("mr4_hysteresis_C").default_val(0.0);
      if (m_mr4_hyst < 0.0) {
        throw ConfigurationError(
            "ThermalModel: mr4_hysteresis_C = {} is negative, which would make the "
            "down-threshold higher than the up-threshold - the multiplier would toggle on "
            "every sample regardless of temperature.", m_mr4_hyst);
      }

      m_damp_max = param<double>("damping_max_dT_per_step_C").default_val(5.0);
      if (m_damp_max <= 0.0) {
        throw ConfigurationError(
            "ThermalModel: damping_max_dT_per_step_C = {} must be positive; a zero or "
            "negative cap freezes T_j at T_ambient forever.", m_damp_max);
      }
    }

    void setup(IFrontEnd* frontend, IMemorySystem* memory_system) override {
      m_ctrl = cast_parent<IDRAMController>();
      m_dram = m_ctrl->m_dram;
      auto existing = spdlog::get("Ramulator::ThermalModel");
      m_logger = existing ? existing : Logging::create_logger("ThermalModel");

      m_leader = (m_ctrl->m_channel_id == 0);

      const auto& presets = thermal_presets();
      auto it = presets.find(m_package);
      if (it == presets.end()) {
        // ⚠ 미공개 θ 패키지(496ball_ZX / socamm2_16high_stack)는 생성물에 **없다.**
        //   그 이름을 쓰면 여기서 거부된다 — "값이 없으면 결과를 낼 수 없다" 를
        //   기본값 대입으로 우회하지 않는다.
        std::string avail;
        for (auto& [k, v] : presets) avail += (avail.empty() ? "" : ", ") + k;
        throw ConfigurationError(
            "ThermalModel: unknown package '{}'. Available: {}. Packages whose theta_JC/"
            "theta_JB are unpublished (496ball_ZX, socamm2_16high_stack) are deliberately "
            "absent from THERMAL_presets.inc - they are X-tasks, and substituting another "
            "package's theta would silently produce a thermal conclusion for the wrong "
            "part. See params/thermal.csv.", m_package, avail);
      }
      const ThermalPreset& tp = it->second;
      m_theta_JB = tp.theta_JB;

      if      (m_theta_src == "eff")     { m_theta = tp.theta_eff;        s_theta_is_lower_bound = 1; }
      else if (m_theta_src == "forced")  { m_theta = tp.theta_JA_forced;  }
      else if (m_theta_src == "natural") { m_theta = tp.theta_JA_natural; }
      else throw ConfigurationError(
          "ThermalModel: unknown theta_source '{}'. Expected eff | forced | natural.",
          m_theta_src);

      m_n_ch = m_dram->get_level_size("channel");
      m_n_ra = m_dram->get_level_size("rank");
      s_ch_simulated = m_n_ch;
      if (m_ch_per_pkg <= 0) m_ch_per_pkg = m_n_ch;

      /*** 패키지가 시믈 채널보다 많은 채널을 가질 수 있다 — **명시적 복제** ****
       *
       * [REF] §4.1 의 T3-5 앵커는 "441-ball EK / **4ch** x64 / 8533 / 100 % read" 다.
       * 그런데 이 하니스는 **채널 4개를 동시에 포화시키지 못한다** — 측정:
       *     1 ch  util 0.9978    2 ch  util 0.9974    4 ch  util 0.5000
       * (기존에 기록된 "32채널 util 0.499" 와 같은 항목이다. 트레이스 주소가 채널을
       *  실제로 span 하고 N x nBL_min 전송을 in-flight 로 유지하는 프런트엔드가 필요하다.)
       *
       * 포화하지 않은 4채널 실행으로 패키지 전력을 내면 앵커를 **과소**보고한다
       * (266 mW/ch vs 490 mW/ch). 그래서 채널이 부족하면 **포화된 채널의 평균을
       * 복제**해 패키지를 채운다. 그것이 앵커 자신의 구성 가정과 정확히 같다 —
       * 동일·독립 채널이 gapless burst 를 돌린다.
       *
       * ⚠ **이것을 산문 각주가 아니라 모델 기능으로 둔 이유**: 손으로 x4 를 곱하면
       *   그 곱셈이 stat 에 안 남고, 다음 사람이 `thermal_P_pkg_*` 를 시믈레이션이
       *   실제로 관측한 값으로 읽는다. `thermal_channels_replicated` 가 0 이 아니면
       *   그 실행의 패키지 전력은 **구성된 값**이다.
       ******************************************************************/
      if (m_ch_per_pkg > m_n_ch) {
        s_ch_replicated = m_ch_per_pkg - m_n_ch;
        m_n_pkg = 1;
      } else {
        if (m_n_ch % m_ch_per_pkg != 0) {
          throw ConfigurationError(
              "ThermalModel: channels_per_package = {} does not divide the {} channels in "
              "this run. A package that owns a fraction of a channel has no physical meaning, "
              "and the power sum would silently drop or double-count channels.",
              m_ch_per_pkg, m_n_ch);
        }
        m_n_pkg = m_n_ch / m_ch_per_pkg;
      }

      // [P7-03] 선언 패키지가 시믈 패키지보다 많으면 **명시적 복제** (채널 복제와 같은 논리).
      //   결합은 N_pkg >= 2 를 요구하는데 이 하니스는 채널을 다 포화시키지 못한다.
      if (m_pkg_declared > m_n_pkg) {
        s_pkg_replicated = m_pkg_declared - m_n_pkg;
      } else if (m_pkg_declared > 0 && m_pkg_declared < m_n_pkg) {
        throw ConfigurationError(
            "ThermalModel: packages = {} is fewer than the {} packages implied by "
            "{} channels / {} channels_per_package. Dropping simulated channels from the "
            "thermal accounting would silently understate every package.",
            m_pkg_declared, m_n_pkg, m_n_ch, m_ch_per_pkg);
      }
      if (m_pkg_declared <= 0) m_pkg_declared = m_n_pkg;

      /*** [CAMM-XCHECK R3-AR2a-03] **폭 불변식 — 조용한 x256 을 드러낸다** *********
       * `packages` 와 `channels_per_package` 는 **독립 파라미터**이고 코드가 그 곱을
       * 검사하지 않았다. 그래서 `packages: 4` × `channels_per_package: 4` × 16 bit =
       * **x256** 이 조용히 만들어졌다 — JEDEC SOCAMM2 는 `x128 (x16, 8 channels)` 다
       * (JESD328 Table 1 축자 `Module Organization  LPDDR5(x), x128 (x16, 8 channels)`).
       *
       * ⚠ **이것을 던지지 않고 경고로 두는 이유**: 현재 조합은 **틀린 것이 아니라 다른
       *   것**이다. `441ball_EK` 는 **quad-channel(x64)** 부품 패키지이므로 `cpp = 4` 는
       *   **그 패키지에 대해 맞고**, [REF] §4.1 의 T3-5 앵커(`490.6 mW × 4 = 1.96 W`)가
       *   바로 그 곱을 요구한다. 즉 이 격자는 **컴포넌트 패키지 4 개의 앙상블**이고
       *   SOCAMM2 모듈이 아니다 — `results/P7_thermal_map.md` 가 첫머리에서 이미
       *   "패키지 레벨" 이라고 범위를 선언한다.
       *   -> 던지면 **검증된 앵커가 죽는다.** 경고는 그 사실을 드러내면서 살려 둔다.
       *
       * ⚠ SOCAMM2 정합 실장은 `315-ball x32 = 2 ch` × 4 패키지 = **x128** 이다. 그러나
       *   그 실행에 필요한 열 프리셋(`socamm2_16high_stack`)의 θ 는 **영구 TBD** 다
       *   (ERRATA E-20 — NDA 게이트). 그래서 지금은 **바꿀 수 없고**, 바꾸면 선형 외삽을
       *   골든으로 굳히게 된다 (R3-AR2a-05 가 DEFER 로 판정한 이유).
       ***********************************************************************/
      {
        const int declared_width = m_pkg_declared * m_ch_per_pkg * 16;
        if (declared_width != 128) {
          m_logger->warn(
              "ThermalModel [R3-AR2a-03]: packages({}) x channels_per_package({}) x 16 bit "
              "= x{}, but JEDEC SOCAMM2 is x128 (JESD328 Table 1: \"Module Organization "
              "LPDDR5(x), x128 (x16, 8 channels)\"). This grid is therefore an ENSEMBLE OF "
              "{} COMPONENT PACKAGES, not a SOCAMM2 module - do not report its absolute "
              "numbers as module-level. That is not necessarily an error: 441ball_EK is a "
              "quad-channel (x64) component package, so channels_per_package = 4 is correct "
              "FOR THAT PART and the T3-5 anchor ([REF] section 4.1: 490.6 mW x 4 = 1.96 W) "
              "requires exactly that product. A spec-consistent SOCAMM2 layout would be "
              "315-ball x32 (= 2 channels) x 4 packages = x128, but the thermal preset that "
              "run needs (socamm2_16high_stack) has no published theta and is permanently "
              "TBD under NDA (ERRATA E-20). Keep the package-level scope declaration.",
              m_pkg_declared, m_ch_per_pkg, declared_width, m_pkg_declared);
        }
      }
      if (m_coupling > 0.0 && m_pkg_declared < 2) {
        throw ConfigurationError(
            "ThermalModel: coupling_factor = {} > 0 but this run has only {} package(s), so "
            "the sum over q != p is empty and the coupling term is identically zero. That "
            "would look like 'coupling has no effect' rather than 'coupling was not "
            "exercised'. Set packages >= 2 (package power is then replicated - see "
            "thermal_packages_replicated) or simulate more channels.",
            m_coupling, m_pkg_declared);
      }

      m_tCK_ns = m_dram->m_timing_vals("tCK_ps") / 1000.0;
      if (m_tCK_ns <= 0.0) {
        throw ConfigurationError("ThermalModel: tCK_ps is {} - cannot form an interval.",
                                 m_dram->m_timing_vals("tCK_ps"));
      }
      m_interval_ck = (Clk_t)std::llround(m_interval_ns_param / m_tCK_ns);
      if (m_interval_ck < 1) m_interval_ck = 1;
      m_next_ck = m_interval_ck;

      m_last_E.assign((size_t)m_n_ch * m_n_ra, 0.0);
      m_T_j.assign((size_t)m_pkg_declared, m_T_amb);
      m_P_pkg.assign((size_t)m_pkg_declared, 0.0);

      s_theta_used = m_theta;
      s_T_ambient  = m_T_amb;
      s_ch_per_pkg = m_ch_per_pkg;
      s_n_pkg      = m_pkg_declared;
      s_coupling   = m_coupling;
      s_damp_max   = m_damp_max;
      s_feedback_enabled = m_feedback ? 1 : 0;
      s_mr4_hyst = m_mr4_hyst;
      s_ceiling_mult = m_mr4_multipliers.back();
      s_T_j_final  = m_T_amb;

      if (!m_leader) return;   // stat 은 집계자만 등록한다 (채널마다 중복 등록 방지)

      register_stat(s_T_j_max).name("thermal_T_j_max_C");
      register_stat(s_T_j_final).name("thermal_T_j_final_C");
      register_stat(s_T_j_mean).name("thermal_T_j_mean_C");
      register_stat(s_dT_self_max).name("thermal_dT_self_max_C");
      register_stat(s_dT_self_mean).name("thermal_dT_self_mean_C");
      register_stat(s_P_pkg_max_W).name("thermal_P_pkg_max_W");
      register_stat(s_P_pkg_mean_W).name("thermal_P_pkg_mean_W");
      register_stat(s_theta_used).name("thermal_theta_used_CperW");
      register_stat(s_theta_is_lower_bound).name("thermal_theta_is_lower_bound");
      register_stat(s_T_ambient).name("thermal_T_ambient_C");
      register_stat(s_samples).name("thermal_samples");
      register_stat(s_cross_85).name("thermal_samples_over_85C");
      register_stat(s_ch_per_pkg).name("thermal_channels_per_package");
      register_stat(s_n_pkg).name("thermal_packages");
      register_stat(s_sample_unsupported).name("thermal_energy_sample_unsupported");
      register_stat(s_ch_replicated).name("thermal_channels_replicated");
      register_stat(s_ch_simulated).name("thermal_channels_simulated");
      register_stat(s_pkg_replicated).name("thermal_packages_replicated");
      register_stat(s_coupling).name("thermal_coupling_factor");
      register_stat(s_dT_coup_max).name("thermal_dT_coupling_max_C");
      register_stat(s_coup_over_self).name("thermal_dT_coup_over_self");
      register_stat(s_damp_max).name("thermal_damping_cap_C");
      register_stat(s_damp_clamps).name("thermal_damping_clamps");
      register_stat(s_T_j_steady_max).name("thermal_T_j_steady_max_C");
      register_stat(s_T_j_ramp_gap).name("thermal_T_j_ramp_gap_C");
      register_stat(s_feedback_enabled).name("thermal_feedback_enabled");
      register_stat(s_mr4_changes).name("thermal_mr4_changes");
      register_stat(s_mr4_max).name("thermal_mr4_max");
      register_stat(s_mr4_final).name("thermal_mr4_final");
      register_stat(s_mr4_time_weighted).name("thermal_mr4_time_weighted");
      register_stat(s_mr4_up).name("thermal_mr4_increases");
      register_stat(s_mr4_down).name("thermal_mr4_decreases");
      register_stat(s_mr4_hunting).name("thermal_mr4_hunting");
      register_stat(s_mr4_hyst).name("thermal_mr4_hysteresis_C");
      register_stat(s_runaway).name("thermal_runaway");
      register_stat(s_runaway_step).name("thermal_runaway_step");
      register_stat(s_runaway_Tj).name("thermal_runaway_Tj_C");
      register_stat(s_ceiling_mult).name("thermal_mr4_ceiling");

      if (s_ch_replicated > 0) {
        m_logger->warn(
            "{}: channels_per_package = {} exceeds the {} channel(s) actually simulated, so "
            "the package power is CONSTRUCTED by replicating the mean per-channel power "
            "across {} additional channel(s). This matches the anchor's own assumption "
            "(identical independent channels running a gapless burst), and it is deliberate: "
            "this harness cannot saturate 4 channels (measured bus_utilization 0.9978 at "
            "1 ch, 0.5000 at 4 ch), so a 4-channel run would UNDERSTATE the package by ~46 "
            "percent. thermal_channels_replicated is non-zero for this run - do not read "
            "thermal_P_pkg_* as an observed quantity.",
            get_name(), m_ch_per_pkg, m_n_ch, s_ch_replicated);
      }

      if (s_theta_is_lower_bound) {
        m_logger->warn(
            "{}: theta_source = eff ({:.4f} °C/W) is the **lower bound** of theta_JA, not "
            "theta_JA itself (ERRATA E-10). theta_JC and theta_JB are each defined with "
            "their own boundary held isothermal (JESD15-3), so combining them in parallel "
            "assumes ideal heatsinks on BOTH case and board. Junction temperatures computed "
            "from it are an order-of-magnitude underestimate; theta_JA is ~28 (forced) / "
            "~125 (natural) °C/W. Report a BAND, not this value alone.",
            get_name(), m_theta);
      }
    }

    void update(bool request_found, ReqBuffer::iterator& req_it) override {
      if (!m_leader) return;
      const Clk_t clk = ++m_local_clk;
      if (clk < m_next_ck) return;
      m_next_ck = clk + m_interval_ck;
      do_sample(clk);
    }

    /** @brief 구간 [m_last_sample_ck, clk) 의 평균전력으로 T_j 를 갱신한다. */
    void do_sample(Clk_t clk) {
      const double dt_ns = (double)(clk - m_last_sample_ck) * m_tCK_ns;
      if (dt_ns <= 0.0) return;
      m_last_sample_ck = clk;

      /*** 1단계 — 패키지별 구간 전력 *****************************************
       * 결합(P7-03)이 **모든** 패키지의 전력을 요구하므로 온도를 여기서 정하면
       * 안 된다. 두 단계로 나눈다.
       ***********************************************************************/
      m_P_pkg.assign((size_t)m_pkg_declared, 0.0);
      for (int p = 0; p < m_n_pkg; p++) {
        const int c_lo = p * std::min(m_ch_per_pkg, m_n_ch);
        const int c_hi = std::min(c_lo + m_ch_per_pkg, m_n_ch);
        double dE = 0.0;
        int n_seen = 0;
        for (int c = c_lo; c < c_hi; c++) {
          for (int r = 0; r < m_n_ra; r++) {
            const double e = m_dram->sample_rank_energy_nJ(c, r);
            if (e < 0.0) {
              // 전력 모델이 꺼져 있다. 0 을 쓰면 T_j = T_ambient 가 **결과처럼**
              // 보이므로, 세고 나가 이 실행의 온도를 주장하지 못하게 한다.
              s_sample_unsupported++;
              return;
            }
            const size_t i = (size_t)c * m_n_ra + r;
            dE += e - m_last_E[i];
            m_last_E[i] = e;
          }
          n_seen++;
        }
        // 채널 복제: 관측된 채널의 평균을 패키지 크기까지 채운다 (setup 의 경고 참조)
        if (s_ch_replicated > 0 && n_seen > 0) dE *= (double)m_ch_per_pkg / (double)n_seen;
        m_P_pkg[p] = dE / dt_ns;            // nJ / ns = W
      }
      // 패키지 복제: 시믈된 패키지의 평균으로 선언 패키지를 채운다 (P7-03)
      if (s_pkg_replicated > 0) {
        double mean = 0.0;
        for (int p = 0; p < m_n_pkg; p++) mean += m_P_pkg[p];
        mean /= (double)m_n_pkg;
        for (int p = m_n_pkg; p < m_pkg_declared; p++) m_P_pkg[p] = mean;
      }

      /*** 2단계 — 온도 ******************************************************/
      double P_tot = 0.0;
      for (int p = 0; p < m_pkg_declared; p++) P_tot += m_P_pkg[p];

      double T_sum = 0.0;
      for (int p = 0; p < m_pkg_declared; p++) {
        const double dT_self = m_P_pkg[p] * m_theta;
        // ΔT_coup = coupling × Σ_{q≠p} P[q] × θ_JB / N_pkg   ([PLAN] §2.6, [EST])
        const double dT_coup = m_coupling > 0.0
            ? m_coupling * (P_tot - m_P_pkg[p]) * m_theta_JB / (double)m_pkg_declared
            : 0.0;
        const double T_target = m_T_amb + dT_self + dT_coup;

        // damping — 스텝당 |ΔT_j| 상한. 열 시정수의 거친 대용이다.
        double T_new = T_target;
        const double step = T_target - m_T_j[p];
        if (step > m_damp_max)       { T_new = m_T_j[p] + m_damp_max; s_damp_clamps++; }
        else if (step < -m_damp_max) { T_new = m_T_j[p] - m_damp_max; s_damp_clamps++; }
        m_T_j[p] = T_new;

        if (m_P_pkg[p] > s_P_pkg_max_W) s_P_pkg_max_W = m_P_pkg[p];
        if (dT_self > s_dT_self_max)    s_dT_self_max = dT_self;
        if (dT_coup > s_dT_coup_max)    s_dT_coup_max = dT_coup;
        if (m_T_j[p] > s_T_j_max)       s_T_j_max = m_T_j[p];
        if (T_target > s_T_j_steady_max) s_T_j_steady_max = T_target;
        if (m_T_j[p] > 85.0) s_cross_85++;
        T_sum += m_T_j[p];
      }
      // ⚠ 에너지 합은 **시믈된** 패키지만 센다 — 복제분을 더하면 V-10 의
      //   `P_pkg == mW/ch x ch/pkg` 교차검증이 복제 배수만큼 어긋난다.
      for (int p = 0; p < m_n_pkg; p++) m_E_sum += m_P_pkg[p] * dt_ns;
      s_samples++;
      m_t_sum += dt_ns;
      m_T_j_ns_sum += (T_sum / m_pkg_declared) * dt_ns;
      s_T_j_final = m_T_j[m_pkg_declared - 1];
      m_mr4_ns_sum += m_mr4_current * dt_ns;

      /*** 3단계 — [P7-04] **되먹임.** 여기서 루프가 닫힌다 ********************
       *
       * ⚠ **가장 뜨거운 패키지로 판정한다.** 장치는 랭크별 refresh 배수를 갖지
       *   않으므로(`notify` 가 전역이다) 배수는 하나뿐이다. 평균으로 판정하면
       *   임계를 넘은 패키지가 보호받지 못한다 — 실제 컨트롤러도 MR4 를 가장
       *   뜨거운 die 기준으로 읽는다.
       *
       * ⚠ **damped T_j 로 판정한다** (정상상태 목표가 아니라). 되먹임은 실제
       *   시간에 따라 일어나야 하고, 목표값으로 판정하면 damping 이 무의미해져
       *   루프가 한 스텝에 최종 배수로 점프한다 — 그것은 안정성 측정을 없앤다.
       ***********************************************************************/
      if (!m_feedback) return;
      double T_hot = m_T_j[0];
      for (int p = 1; p < m_pkg_declared; p++) T_hot = std::max(T_hot, m_T_j[p]);

      /** 히스테시스: **이미 올라가 있는 단계는 임계 - hyst 아래로 내려가야 풀린다.**
       *  기준을 `m_mr4_current` 와 비교해 잡는다 — 단계별로 다른 임계를 쓰면
       *  중간 단계에서 다시 왕복한다. */
      double want = 1.0;
      for (size_t i = 0; i < m_mr4_thresholds_C.size(); i++) {
        const bool engaged = (m_mr4_current >= m_mr4_multipliers[i]);
        const double thr = m_mr4_thresholds_C[i] - (engaged ? m_mr4_hyst : 0.0);
        if (T_hot > thr) want = m_mr4_multipliers[i];
      }

      if (want != m_mr4_current) {
        if (want > m_mr4_current) s_mr4_up++; else s_mr4_down++;
        s_mr4_hunting = std::min(s_mr4_up, s_mr4_down);
        m_mr4_current = want;
        s_mr4_changes++;
        if (want > s_mr4_max) s_mr4_max = want;
        s_mr4_final = want;
        // 밀리 배수로 인코딩 — notify 는 uint64_t 만 받는다.
        m_dram->notify("refresh_multiplier", (uint64_t)std::llround(want * 1000.0));
      }

      // [P7-05] 최대 배수를 걸었는데도 최상단 임계 위에 있으면 제어 권한 소진이다.
      if (m_mr4_current >= m_mr4_multipliers.back()
          && T_hot > m_mr4_thresholds_C.back() && !s_runaway) {
        s_runaway = 1;
        s_runaway_step = s_samples;
        s_runaway_Tj = T_hot;
      }
    }

    /** `"85:2,95:4"` -> 임계/배수 벡터. 오름차순·MR4 집합을 강제한다. */
    void parse_mr4_table(const std::string& spec) {
      m_mr4_thresholds_C.clear();
      m_mr4_multipliers.clear();
      /* [WEB-21 / 감사 AUD-CN-05] **스펙 사다리 전체**를 MR4 규약으로 싣는다.
       *
       * ⚠ 한때 이 배열이 `{0.125, 0.25, 0.5, 1, 2, 4, 8}` 이었고 주석은 그것을
       *   "MR4 OP[4:0] refresh-rate multipliers" 라고 불렀다. **두 군데가 틀렸다:**
       *   (1) **규약**: 이 배열의 수는 **우리 rate 배수**(tREFI / m)이고, MR4 의 `RM`
       *       필드는 **interval 배수**다 — 방향이 반대다. 오류 메시지가 사용자에게
       *       MR4 규약이라고 말하면 부호를 거꾸로 잡게 만든다.
       *   (2) **집합**: MR4 사다리에는 `0.7x` 와 `1.3x` 등이 있으므로 우리 규약에는
       *       **1.4286 / 0.7692** 가 있어야 한다. 특히 `0.7x` 는 **85 °C 직상의 첫
       *       계단**이다. 그것이 빠져 있어서, `params/module.yaml` 이 처방한
       *       "스펙 코드 래더 sweep"(WEB-19)이 **코드 레벨에서 실행 불가**했다 —
       *       1.429 를 주면 "스펙에 없는 주기" 라며 거부했다.
       *
       * 그래서 **RM 값을 그대로 싣고** 사용자 값 m 을 `1/RM` 과 대조한다. 그러면
       * 배열이 스펙과 같은 어휘로 읽히고, 오류 메시지가 두 규약을 함께 보여줄 수 있다.
       * 출처: [DS-SKX] Table 70 — MR4 definition, `Refresh Multiplier (RM)` OP[4:0]
       *   8x / 6x / 4x / 3.3x / 2.5x / 2.0x / 1.7x / 1.3x / **1x(=85 °C)** /
       *   **0.7x** / 0.5x / 0.25x(2 코드) / 0.125x(2 코드)
       * ⚠ 0.25x / 0.125x 는 de-rating 유무로 코드가 둘씩이며, de-rating 판은
       *   core timing 도 밀어야 한다 (미모델 — timing_refresh.csv 헤더 참조).
       */
      static const double MR4_RM[] = {8.0, 6.0, 4.0, 3.3, 2.5, 2.0, 1.7, 1.3,
                                      1.0, 0.7, 0.5, 0.25, 0.125};
      size_t pos = 0;
      while (pos <= spec.size()) {
        const size_t comma = spec.find(',', pos);
        std::string tok = spec.substr(pos, comma == std::string::npos
                                          ? std::string::npos : comma - pos);
        pos = (comma == std::string::npos) ? spec.size() + 1 : comma + 1;
        // 공백 제거
        while (!tok.empty() && std::isspace((unsigned char)tok.front())) tok.erase(tok.begin());
        while (!tok.empty() && std::isspace((unsigned char)tok.back()))  tok.pop_back();
        if (tok.empty()) continue;
        const size_t colon = tok.find(':');
        if (colon == std::string::npos) {
          throw ConfigurationError(
              "ThermalModel: mr4_table entry \"{}\" is not of the form <temperature>:"
              "<multiplier> (the whole table was \"{}\"). Pairing the two in one token is "
              "deliberate - two separate lists could differ in length and silently drop "
              "the tail of the longer one.", tok, spec);
        }
        double t = 0.0, m = 0.0;
        try {
          t = std::stod(tok.substr(0, colon));
          m = std::stod(tok.substr(colon + 1));
        } catch (const std::exception&) {
          throw ConfigurationError(
              "ThermalModel: mr4_table entry \"{}\" has a non-numeric field.", tok);
        }
        // m 은 **rate 배수**다 (tREFI / m). MR4 의 RM 은 interval 배수이므로 `1/RM` 과 맞춘다.
        //   1/3.3 = 0.30303... 처럼 유한소수가 아닌 값이 있어 **상대 허용오차**로 비교한다.
        bool ok = false;
        double matched_rm = 0.0;
        for (double rm : MR4_RM) {
          const double want = 1.0 / rm;
          if (std::abs(m - want) <= 1e-3 * want) { ok = true; matched_rm = rm; break; }
        }
        (void)matched_rm;
        if (!ok) {
          throw ConfigurationError(
              "ThermalModel: mr4_table multiplier {} (entry \"{}\") does not correspond to "
              "any MR4 OP[4:0] Refresh Multiplier code. NOTE THE TWO CONVENTIONS: this "
              "table takes a RATE multiplier (tREFI_eff = tREFI / m), while the MR4 'RM' "
              "field is an INTERVAL multiplier running the other way. Allowed values are "
              "m = 1/RM for RM in {{8, 6, 4, 3.3, 2.5, 2.0, 1.7, 1.3, 1, 0.7, 0.5, 0.25, "
              "0.125}}, i.e. m in {{0.125, 0.167, 0.25, 0.303, 0.4, 0.5, 0.588, 0.769, "
              "1.0, 1.429, 2.0, 4.0, 8.0}}. The hot-side ladder above 85 C is RM 0.7x -> "
              "0.5x -> 0.25x -> 0.125x, i.e. m = 1.429 -> 2 -> 4 -> 8 (m = 1.0 is exactly "
              "85 C). An arbitrary multiplier would put the model on a refresh period the "
              "spec does not define.", m, tok);
        }
        if (!m_mr4_thresholds_C.empty() && t <= m_mr4_thresholds_C.back()) {
          throw ConfigurationError(
              "ThermalModel: mr4_table thresholds must be strictly ascending ({} follows "
              "{}). Out-of-order thresholds make the selected multiplier depend on table "
              "order rather than temperature.", t, m_mr4_thresholds_C.back());
        }
        m_mr4_thresholds_C.push_back(t);
        m_mr4_multipliers.push_back(m);
      }
      if (m_mr4_thresholds_C.empty()) {
        throw ConfigurationError(
            "ThermalModel: mr4_table \"{}\" produced no entries. An empty table means the "
            "feedback loop can never engage, which would read as 'feedback has no effect'.",
            spec);
      }
    }

    void finalize() override {
      if (!m_leader) return;

      /*** 마지막 부분 구간을 **마감한다.**
       *
       * ⚠ 이것이 없으면 실행이 한 구간(기본 100 µs)보다 짧을 때 **표본이 0** 이고,
       *   그러면 `thermal_P_pkg_*` 가 0 이고 `T_j` 가 T_ambient 다 — 즉 "발열이
       *   없다" 는 **결과처럼 보이는 침묵**이다. 실측으로 걸렸다: 채널을 2개로
       *   올리면 실행이 짧아져 표본 0 / P_pkg 0.0000 W / ΔT 0 이 나왔다.
       *   (1채널 실행은 150 µs 라 우연히 1회 찍혀 정상처럼 보였다 — 가장 나쁜 형태다.)
       *
       * 부수 효과로 전 구간이 빠짐없이 덮이므로, `thermal_P_pkg_mean_W` 가
       * `avg_power_mW_per_channel` 과 정확히 맞는다 (전에는 꼬리 구간이 빠져 0.1 % 어긋났다).
       */
      if (m_local_clk > m_last_sample_ck) do_sample(m_local_clk);

      // 시간가중. 분모는 패키지 수 — m_E_sum 은 모든 패키지의 에너지 합이다.
      s_T_j_mean     = m_t_sum > 0 ? m_T_j_ns_sum / m_t_sum : m_T_amb;
      s_P_pkg_mean_W = m_t_sum > 0 ? m_E_sum / m_t_sum / m_n_pkg : 0.0;
      s_dT_self_mean   = s_P_pkg_mean_W * m_theta;
      s_coup_over_self = s_dT_self_max > 0 ? s_dT_coup_max / s_dT_self_max : 0.0;
      s_T_j_ramp_gap   = s_T_j_steady_max - s_T_j_max;
      s_mr4_time_weighted = m_t_sum > 0 ? m_mr4_ns_sum / m_t_sum : 1.0;

      /*** [P7-04] 폐루프가 **실제로 닫혔는가** *******************************
       * `feedback: true` 를 적었다는 것과 루프가 닫혔다는 것은 다르다. 임계에
       * 도달하지 못했으면 배수가 한 번도 안 바뀌고, 그러면 이 실행은 되먹임
       * 없는 실행과 **비트 동일**하다 — "되먹임 효과가 없다" 로 오독된다.
       ***********************************************************************/
      if (s_runaway) {
        m_logger->warn(
            "{}: THERMAL RUNAWAY recorded at sample {} (T_j = {:.2f} °C). The controller was "
            "already at its maximum MR4 multiplier ({:g}x) and T_j was still above the top "
            "threshold ({:.2f} °C) - the control authority is exhausted. This is NOT an "
            "error: [PLAN] §2.6 treats divergence as an observation, so the run completed "
            "normally. Note what it does and does not mean: it shows MR4 can no longer "
            "respond, not that temperature grows without bound (this is a steady-state "
            "lumped model with no throttle or shutdown path). Distinguish it from hunting "
            "(thermal_mr4_hunting = {}), which is evidence that control IS working.",
            get_name(), s_runaway_step, s_runaway_Tj, m_mr4_multipliers.back(),
            m_mr4_thresholds_C.back(), s_mr4_hunting);
      }
      if (s_mr4_hunting > 0) {
        m_logger->warn(
            "{}: the MR4 multiplier hunted at the threshold - {} increases and {} decreases "
            "(mr4_hysteresis_C = {:.2f}). This is a LIMIT CYCLE, not thermal runaway: in the "
            "memory-bound regime raising the refresh rate LOWERS average power (P7-00 / "
            "ERRATA E-11), so crossing the threshold pushes T_j back under it and the "
            "discrete MR4 step toggles. Report thermal_mr4_time_weighted ({:.3f}) rather "
            "than thermal_mr4_max, and set mr4_hysteresis_C to model a real controller.",
            get_name(), s_mr4_up, s_mr4_down, m_mr4_hyst, s_mr4_time_weighted);
      }
      if (m_feedback && s_mr4_changes == 0) {
        m_logger->warn(
            "{}: feedback is enabled but the MR4 multiplier never changed (T_j peaked at "
            "{:.2f} °C, first threshold is {:.2f} °C). This run is bit-identical to a run "
            "with feedback disabled - report it as 'the loop was not exercised', not as "
            "'feedback has no effect'. thermal_mr4_changes = 0 records that.",
            get_name(), s_T_j_max,
            m_mr4_thresholds_C.empty() ? 0.0 : m_mr4_thresholds_C[0]);
      }
      if (s_T_j_ramp_gap > 0.5) {
        m_logger->warn(
            "{}: T_j never reached its steady state - the interval power implies {:.2f} °C but "
            "the damped trajectory only got to {:.2f} °C (gap {:.2f} °C) before the run ended. "
            "Judge the 85 °C threshold with thermal_T_j_steady_max_C, NOT thermal_T_j_max_C: "
            "reading the damped value here would report 'no crossing' for a configuration "
            "that crosses. Lengthen the run or raise damping_max_dT_per_step_C.",
            get_name(), s_T_j_steady_max, s_T_j_max, s_T_j_ramp_gap);
      }
      if (s_coup_over_self > 1.0) {
        m_logger->warn(
            "{}: dT_coupling ({:.2f} °C) exceeds dT_self ({:.2f} °C), ratio {:.2f}. Read this "
            "as 'theta was taken at its lower bound', NOT as 'coupling dominates'. The self "
            "term uses theta_source = {} ({:.3f} °C/W) while the coupling term uses theta_JB "
            "({:.3f} °C/W) per [PLAN] §2.6, so with theta_source = eff the coupling path is "
            "{:.1f}x more effective per watt - which is physically backwards (a neighbour's "
            "heat cannot reach this junction more easily than this die's own heat leaves it). "
            "The cause is ERRATA E-10, not the coupling formula: with theta_source = forced "
            "the self term dominates again. This distinction decides which mechanism a paper "
            "would credit for an 85 °C crossing.",
            get_name(), s_dT_coup_max, s_dT_self_max, s_coup_over_self,
            m_theta_src, m_theta, m_theta_JB, m_theta_JB / m_theta);
      }
      if (s_damp_clamps > 0) {
        m_logger->warn(
            "{}: the damping cap ({:.2f} °C/step) engaged {} times, so the reported T_j is a "
            "TRANSIENT, not the steady state the interval power implies. Either raise "
            "damping_max_dT_per_step_C, lengthen the run, or report T_j as a lower bound.",
            get_name(), m_damp_max, s_damp_clamps);
      }
      if (s_samples == 0) {
        throw ConfigurationError(
            "ThermalModel: no thermal sample was taken, so thermal_T_j_* / thermal_P_pkg_* "
            "are meaningless zeros (which read as 'no self-heating' rather than 'no data'). "
            "The run was {} cycles and the interval is {} cycles ({} ns). Either the energy "
            "sampler was unsupported ({} times - is MemorySystem.DRAM.drampower_enable "
            "true?) or the run is degenerate.",
            (long long)m_local_clk, (long long)m_interval_ck, m_interval_ns_param,
            s_sample_unsupported);
      }
      if (s_sample_unsupported > 0) {
        m_logger->warn(
            "{}: the energy sampler returned 'unsupported' {} times, so no junction "
            "temperature was computed for those intervals. This happens when "
            "MemorySystem.DRAM.drampower_enable is false - the thermal model has no power "
            "to integrate. Do not read thermal_T_j_* from this run.",
            get_name(), s_sample_unsupported);
      }
    }

};

}   // namespace Ramulator
