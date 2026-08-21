#include <algorithm>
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
    Clk_t  m_last_sample_ck = 0;
    /** ⚠ **시간가중** 누적이다. 구간 길이가 균일하지 않다 — 마지막 구간은 꼬리
     *  나머지이므로 짧다. 비가중 평균을 쓰면 `thermal_P_pkg_mean_W` 가
     *  `avg_power_mW_per_channel x channels_per_package` 와 어긋난다 (실측 0.05 %).
     *  그 등식은 열 모델이 에너지 모델과 같은 것을 보고 있다는 **유일한 교차검증**
     *  이므로 정확히 맞아야 한다. 물리적으로도 ΔT 를 정하는 것은 시간가중 평균이다. */
    double m_T_j_ns_sum = 0.0;     // Σ (T_j 평균 x Δt)
    double m_E_sum = 0.0;          // Σ 패키지 구간 에너지 [nJ]
    double m_t_sum = 0.0;          // Σ Δt [ns]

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

      m_tCK_ns = m_dram->m_timing_vals("tCK_ps") / 1000.0;
      if (m_tCK_ns <= 0.0) {
        throw ConfigurationError("ThermalModel: tCK_ps is {} - cannot form an interval.",
                                 m_dram->m_timing_vals("tCK_ps"));
      }
      m_interval_ck = (Clk_t)std::llround(m_interval_ns_param / m_tCK_ns);
      if (m_interval_ck < 1) m_interval_ck = 1;
      m_next_ck = m_interval_ck;

      m_last_E.assign((size_t)m_n_ch * m_n_ra, 0.0);
      m_T_j.assign((size_t)m_n_pkg, m_T_amb);

      s_theta_used = m_theta;
      s_T_ambient  = m_T_amb;
      s_ch_per_pkg = m_ch_per_pkg;
      s_n_pkg      = m_n_pkg;
      s_T_j_final  = m_T_amb;

      if (!m_leader) return;   // stat 은 집계자만 등록한다 (채널마다 중복 등록 방지)

      register_stat(s_T_j_max).name("thermal_T_j_max_C");
      register_stat(s_T_j_final).name("thermal_T_j_final_C");
      register_stat(s_T_j_mean).name("thermal_T_j_mean_C");
      register_stat(s_dT_self_max).name("thermal_dT_self_max_C");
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

      // 시믈 채널의 구간 에너지를 먼저 모은다 — 복제는 그 평균을 쓴다.
      double T_sum = 0.0;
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

        const double P_W = dE / dt_ns;      // nJ / ns = W
        const double dT  = P_W * m_theta;
        m_T_j[p] = m_T_amb + dT;

        if (P_W > s_P_pkg_max_W) s_P_pkg_max_W = P_W;
        if (dT  > s_dT_self_max) s_dT_self_max = dT;
        if (m_T_j[p] > s_T_j_max) s_T_j_max = m_T_j[p];
        if (m_T_j[p] > 85.0) s_cross_85++;
        m_E_sum += dE;
        T_sum += m_T_j[p];
      }
      s_samples++;
      m_t_sum += dt_ns;
      m_T_j_ns_sum += (T_sum / m_n_pkg) * dt_ns;
      s_T_j_final = m_T_j[m_n_pkg - 1];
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
