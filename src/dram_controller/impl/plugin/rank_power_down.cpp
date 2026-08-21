#include <algorithm>
#include <vector>

#include "base/base.h"
#include "dram_controller/controller.h"
#include "dram_controller/plugin.h"

namespace Ramulator {

/**
 * @brief  [P7-09] 랭크 유휴 시 power-down / self-refresh 진입 정책.
 *
 * ## 무엇을 여는가
 *
 * 이 정책이 없으면 `IDD2P / IDD3P / IDD6(T)` 세 항이 **죽은 코드**다 — 잔류시간이
 * 구조적으로 0 이므로 곱해질 시간이 없다. 그리고 온도에 의존하는 IDD 항은 IDD6
 * 하나뿐이므로, **온도가 에너지에 닿는 경로가 아예 없었다**
 * (교차검증 MODEL-01: T = 25/45/85 °C 에서 `total_energy_rank0` 비트 동일).
 *
 * 부수 효과로 **유휴 랭크가 영구히 IDD2N 을 청구하는 문제**가 해소된다. 32채널
 * ch0-only 실행에서 유휴 31랭크가 각각 전 구간 IDD2N(32.22 mW)을 물어 채널당 평균의
 * 67 % 를 차지했다 — 실제 부품이라면 CKE-low PD(5.415 mW)로 내려가므로 **약 6배
 * 과대계상**이었다.
 *
 * ## 진입만 결정한다 — 복귀는 preq 가 낸다
 *
 * `PDX` / `SRX` 를 이 플러그인이 발행하지 않는다. 요청이 오면 장치의 랭크 레벨 preq
 * 가드가 자동으로 낸다 (ACT 가 RD 앞에 자동으로 나는 것과 같은 자리).
 *
 * ⚠ 그래서 **이 플러그인은 자기가 내린 랭크가 언제 다시 올라왔는지 모른다.**
 *   자기 믿음만으로 추적하면 desync 되고, 그러면 PDE 를 두 번 다시 내지 않는다 —
 *   크래시가 아니라 **power-down 이 조용히 한 번만 일어나는** 결과다.
 *   그래서 `IDRAM::m_rank_power_state` 를 **직접 읽는다** (장치가 유일한 진실이다).
 *
 * ## 유휴 판정
 *
 * `update(request_found, ...)` 는 컨트롤러 tick 마다 **무조건** 호출된다. 요청을
 * 찾지 못한 tick 을 세어 임계에 닿으면 진입한다.
 *
 * ⚠ **이것은 채널 단위 신호다.** `IControllerPlugin` 은 컨트롤러 큐를 볼 수 없으므로
 *   (인터페이스에 노출돼 있지 않다) 랭크별 유휴를 구분할 수 없다. 랭크가 여럿이면
 *   한 랭크가 바쁠 때 다른 랭크도 깨어 있는 것으로 본다 — **PD 잔류시간을
 *   과소평가**하는 방향이고, 그 사실을 `rank_pd_idle_is_channel_wide` stat 으로
 *   상시 노출한다. 랭크별 판정은 컨트롤러 인터페이스 확장이 필요하다 (별 과제).
 *
 * ## self-refresh 는 왜 별도 임계인가
 *
 * SRE 는 **all-bank precharge 를 요구**하고 복귀 지연이 `nXSR = tRFCab + 7.5 ns` 로
 * PD 의 `nXP = 7 ns` 보다 한 자릿수 크다. 즉 훨씬 긴 유휴에서만 이득이다.
 * 그리고 SR 에서는 컨트롤러가 refresh 를 보내지 않는다 (장치가 스스로 한다) —
 * 이 모델은 그 상호작용을 **모델링하지 않으므로**, SR 진입은 기본 **꺼짐**이고
 * 켜면 경고한다.
 */
class RankPowerDown : public IControllerPlugin, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IControllerPlugin, RankPowerDown, "RankPowerDown",
      "P7-09: enter power-down / self-refresh when a rank goes idle.")

  private:
    IDRAM* m_dram = nullptr;
    Logger_t m_logger;

    int  m_pd_idle_ck = 0;        // PD 진입 임계 [CK]. 0 이면 PD 끔
    int  m_sr_idle_ck = 0;        // SR 진입 임계 [CK]. 0 이면 SR 끔
    int  m_n_ra = 0, m_ch = -1;
    int  m_pd_req_id = -1, m_sr_req_id = -1;
    int  m_levels = -1, m_ch_level = -1, m_rank_level = -1;
    Clk_t m_idle = 0;             // 연속으로 요청을 못 찾은 tick 수

    long s_pde_sent = 0, s_sre_sent = 0, s_send_failed = 0;
    long s_pd_ck = 0;             // 랭크가 PD/SR 에 있던 tick 합 (랭크 x CK)
    int  s_channel_wide = 1;      // 유휴 판정이 채널 단위임을 상시 노출
    int  s_pd_threshold = 0, s_sr_threshold = 0;

  public:
    void init() override {
      m_pd_idle_ck = param<int>("pd_idle_cycles")
                       .desc("이만큼 연속으로 요청이 없으면 PDE. 0 이면 끔")
                       .default_val(0);
      m_sr_idle_ck = param<int>("sr_idle_cycles")
                       .desc("이만큼이면 SRE. 0 이면 끔. ⚠ SR 중 refresh 상호작용 미모델링")
                       .default_val(0);
    }

    void setup(IFrontEnd* frontend, IMemorySystem* memory_system) override {
      m_ctrl = cast_parent<IDRAMController>();
      m_dram = m_ctrl->m_dram;
      auto existing = spdlog::get("Ramulator::RankPowerDown");
      m_logger = existing ? existing : Logging::create_logger("RankPowerDown");

      if (m_pd_idle_ck < 0 || m_sr_idle_ck < 0) {
        throw ConfigurationError(
            "RankPowerDown: idle thresholds must be >= 0 (pd {} / sr {}).",
            m_pd_idle_ck, m_sr_idle_ck);
      }
      /*** ⚠⚠ **self-refresh 진입은 아직 쓸 수 없다 — 세 가지 이유.**
       *
       * 커맨드(SRE/SRX)와 타이밍(nSR/nXSR)은 P7-09 에서 구현했다. 그런데 이 정책으로
       * 쓰면 안 되고, 그 이유를 파라미터를 지우는 대신 **거부 메시지로 남긴다** —
       * 파라미터가 없으면 다음 사람이 "왜 없나" 를 다시 조사한다.
       *
       * (1) `IDD6(T)` 가 검증된 적 없다. 장치의 P4-H4 트립와이어가 SR 잔류를 **거부**
       *     하므로 SR 을 켠 실행은 stat 을 내지 못한다. 즉 켜도 결과가 없다.
       * (2) **SR 중 refresh 상호작용을 모델링하지 않았다.** SR 에서는 장치가 스스로
       *     refresh 하고 컨트롤러는 REF 를 보내면 안 되는데, refresh 매니저는 자기
       *     일정을 계속 돌린다 -> refresh 이중 계상.
       * (3) **유휴 임계 방식 자체가 SR 에는 맞지 않는다.** 실측:
       *         nXP  =   8 CK   (power-down 복귀)
       *         nXSR = 232 CK   (self-refresh 복귀) — **29 배**
       *     복귀 지연이 모든 후속 커맨드 앞에 붙으므로, 임계 64 CK 로 들어가면
       *     "들어가고 232 물고 조금 처리하고 다시 들어가는" 스래싱이 된다.
       *     실측으로 2.5 M 사이클 실행이 **10 분 넘게 끝나지 않았다** (정상 수 초).
       *     쓸 만한 SR 정책은 유휴 **예측**과 큰 히스테리시스를 요구한다 — 별 과제다.
       ******************************************************************/
      if (m_sr_idle_ck > 0) {
        throw ConfigurationError(
            "RankPowerDown: sr_idle_cycles = {} but self-refresh entry is not usable in this "
            "model yet, for three separate reasons. (1) IDD6(T) has never been validated, "
            "and the device's P4-H4 tripwire REFUSES any self-refresh residency - so a run "
            "with SR enabled produces no statistics at all. (2) The interaction between "
            "self-refresh and the refresh manager is not modelled: during SR the device "
            "refreshes itself and the controller must not send REF, but the manager keeps "
            "its own schedule, so refresh would be double-counted. (3) An idle-timeout "
            "policy is the wrong shape for SR: measured nXSR = 232 CK vs nXP = 8 CK (29x), "
            "and that exit penalty precedes every subsequent command - entering at a 64-cycle "
            "threshold thrashes (a 2.5M-cycle run did not finish in 10 minutes). A usable SR "
            "policy needs idle PREDICTION and large hysteresis. Use pd_idle_cycles instead.",
            m_sr_idle_ck);
      }

      if (m_pd_idle_ck == 0 && m_sr_idle_ck == 0) {
        throw ConfigurationError(
            "RankPowerDown: both pd_idle_cycles and sr_idle_cycles are 0, so this plugin "
            "does nothing. That is indistinguishable from 'power-down has no effect' in "
            "the results. Remove the plugin from the config instead, or set a threshold.");
      }
      /*** ⚠⚠ **PD 와 SR 를 동시에 켤 수 없다 — SR 이 도달 불가가 된다.**
       *
       * 자연스러운 정책은 "짧은 유휴 -> PD, 긴 유휴 -> SR" 로 계단을 밟는 것이고
       * 실제 시스템이 그렇게 한다. 그런데 이 플러그인은 **이미 내려간 랭크를
       * 건너뛰므로**, PD 임계가 더 낮으면 항상 PD 가 먼저 잡고 SR 은 **한 번도
       * 발동하지 않는다.** 계단을 밟으려면 정책이 PDX 를 먼저 내야 하는데, 복귀는
       * preq 가 트래픽에 반응해 내는 구조이므로 정책에 그 지렛대가 없다.
       *
       * 실측으로 밟았다: `pd_idle_cycles=64, sr_idle_cycles=256` 에서 PDE 77회,
       * **SRE 0회**. 거부하지 않으면 "SR 를 켰는데 효과가 없다" 로 보인다 —
       * 사실은 **켜지지 않았다.**
       *
       * 그래서 정확히 하나만 허용한다. 계단 정책은 PDX 발행 경로가 필요하고,
       * 그것은 별 과제다.
       ******************************************************************/
      if (m_sr_idle_ck > 0 && m_pd_idle_ck > 0) {
        throw ConfigurationError(
            "RankPowerDown: pd_idle_cycles ({}) and sr_idle_cycles ({}) are both non-zero, "
            "but this plugin skips ranks that are already down, so whichever threshold is "
            "lower claims every idle window and the other path NEVER fires. Measured: with "
            "pd=64 / sr=256 the run issued 77 PDE and 0 SRE - which reads as 'self-refresh "
            "has no effect' when in fact it was never entered. A PD-then-escalate-to-SR "
            "policy needs the policy to issue PDX first, and exit is driven by the preq "
            "path (traffic), not by the policy. Enable exactly one.",
            m_pd_idle_ck, m_sr_idle_ck);
      }

      // ⚠ 장치가 PD/SR 를 모델링하는지 **확인한다.** 모델링하지 않는 장치에서 이
      //   플러그인을 켜면 요청이 번역되지 않아 조용히 아무 일도 안 일어난다.
      if (m_dram->m_rank_power_state.empty()) {
        throw ConfigurationError(
            "RankPowerDown: this DRAM implementation does not model rank power state "
            "(IDRAM::m_rank_power_state is empty), so PDE/SRE would change nothing and "
            "the run would silently look like 'power-down has no effect'.");
      }
      for (const char* r : {"power-down", "self-refresh"}) {
        if (!m_dram->m_requests.contains(r)) {
          throw ConfigurationError(
              "RankPowerDown: this DRAM implementation does not declare a '{}' request.", r);
        }
      }
      m_pd_req_id = m_dram->m_requests("power-down");
      m_sr_req_id = m_dram->m_requests("self-refresh");

      m_levels     = m_dram->m_levels.size();
      m_ch_level   = m_dram->m_levels("channel");
      m_rank_level = m_dram->m_levels("rank");
      m_n_ra       = m_dram->get_level_size("rank");
      m_ch         = m_ctrl->m_channel_id;

      s_pd_threshold = m_pd_idle_ck;
      s_sr_threshold = m_sr_idle_ck;
      register_stat(s_pde_sent).name("rank_pd_pde_sent");
      register_stat(s_sre_sent).name("rank_pd_sre_sent");
      register_stat(s_send_failed).name("rank_pd_send_failed");
      register_stat(s_pd_ck).name("rank_pd_resident_rank_cycles");
      register_stat(s_channel_wide).name("rank_pd_idle_is_channel_wide");
      register_stat(s_pd_threshold).name("rank_pd_threshold_ck");
      register_stat(s_sr_threshold).name("rank_pd_sr_threshold_ck");

      if (m_sr_idle_ck > 0) {
        m_logger->warn(
            "{}: self-refresh entry is enabled (sr_idle_cycles = {}). While a rank is in "
            "self-refresh the DEVICE refreshes itself and the controller must not send REF - "
            "this model does NOT represent that interaction: the refresh manager keeps its "
            "own schedule and will queue REF against a self-refreshing rank. Treat "
            "self-refresh residency and its IDD6 energy as [EST] until that is modelled.",
            get_name(), m_sr_idle_ck);
      }
    }

    void update(bool request_found, ReqBuffer::iterator& req_it) override {
      // 잔류시간 회계는 **매 tick** 한다 (진입 여부와 무관하게).
      for (int r = 0; r < m_n_ra; r++) {
        const size_t i = (size_t)m_ch * m_n_ra + r;
        if (i < m_dram->m_rank_power_state.size() && m_dram->m_rank_power_state[i] != 0)
          s_pd_ck++;
      }

      if (request_found) { m_idle = 0; return; }
      m_idle++;

      // 임계에 **닿은 tick 에만** 시도한다. 매 tick 시도하면 이미 내려간 랭크에
      //   PDE 를 반복 발행해 커맨드 슬롯을 먹는다.
      const bool want_sr = (m_sr_idle_ck > 0 && m_idle == (Clk_t)m_sr_idle_ck);
      const bool want_pd = (m_pd_idle_ck > 0 && m_idle == (Clk_t)m_pd_idle_ck);
      if (!want_sr && !want_pd) return;

      for (int r = 0; r < m_n_ra; r++) {
        const size_t i = (size_t)m_ch * m_n_ra + r;
        if (i >= m_dram->m_rank_power_state.size()) continue;
        if (m_dram->m_rank_power_state[i] != 0) continue;   // 이미 내려가 있다
        std::vector<int> a(m_levels, -1);
        a[m_ch_level]   = m_ch;
        a[m_rank_level] = r;
        Request req(a, want_sr ? m_sr_req_id : m_pd_req_id);
        if (m_ctrl->priority_send(req)) {
          if (want_sr) s_sre_sent++; else s_pde_sent++;
        } else {
          s_send_failed++;
        }
      }
    }
};

}   // namespace Ramulator
