#include <vector>

#include "base/base.h"
#include "dram_controller/controller.h"
#include "dram_controller/refresh.h"

namespace Ramulator {

/**
 * @brief   per-bank refresh 요청을 발행하는 **최소 프로브**. 성능 결과용이 아니다.
 *
 * ## 왜 필요한가 (P4 마무리 교차검증 H-3)
 *
 * `LPDDR5X` 의 REFpb preq 는 **주소가 미지정(-1)인 요청**을 명시적으로 지원하고
 * 그 경로에서 `m_commands["PRE"]` 를 반환한다. RefreshManager 는 관례적으로
 * `std::vector<int> addr_vec(m_levels.size(), -1)` 에 channel/rank 만 채워 요청을
 * 만든다 (`all_bank_refresh.cpp:46-48`).
 *
 * 그런데 전력 모델의 rank 레벨 PRE 람다는 한동안 `addr[bankgroup]` / `addr[bank]` 를
 * **-1 검사 없이 인덱싱**했다. 오늘 발현하지 않은 이유는 단지 트리에 per-bank
 * refresh 를 발행하는 주체가 없었기 때문이고, P5-01 이 착지하는 순간 SIGSEGV 가 된다.
 *
 * 그 결함을 **지금 재현하고 회귀로 고정**하기 위한 프로브다. 골든이 없는 경로에
 * 결함이 살아 있었다는 것이 이 프로젝트에서 반복된 실패 양상이므로, "P5 에서
 * 확인하자" 로 미루지 않는다.
 *
 * ## 이것이 P5-01 이 **아닌** 이유
 *
 * 진짜 per-bank refresh 매니저는 tREFIpb 주기, bank 순회 순서, tPBR2PBR 준수,
 * RAA 카운터 연동을 전부 다뤄야 한다 (P5-01 ~ P5-07). 이 프로브는 그중 아무것도
 * 하지 않는다 — **주소 형태만 정확히 재현**하고 나머지는 컨트롤러에 맡긴다.
 * 따라서 여기서 나오는 refresh 빈도·오버헤드·에너지는 **물리적으로 무의미**하다.
 *
 * ## 주의
 *
 * 이 매니저로 얻은 어떤 수치도 결과에 쓰지 말 것. per-bank refresh 에너지 항
 * (`IDD5pb_burst` 진폭)은 **한 번도 검증된 적이 없는 [EST]** 이며, 그 사실을
 * `LPDDR5X::process_rank_energy` 가 실행 시 경고한다.
 */
class PerBankProbe : public IRefreshManager, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IRefreshManager, PerBankProbe, "PerBankProbe",
      "Minimal per-bank refresh request emitter. Exists to exercise the "
      "bank-unspecified (-1) address path in the power model. NOT a refresh scheme - "
      "do not use for performance or energy results.")

  private:
    Clk_t m_clk = 0;
    IDRAM* m_dram = nullptr;
    IDRAMController* m_ctrl = nullptr;
    Logger_t m_logger;

    int m_dram_org_levels = -1;
    int m_num_ranks = -1;
    int m_nrefi_pb = -1;
    int m_ref_req_id = -1;
    int m_rfm_req_id = -1;
    bool m_emit_rfm = false;
    Clk_t m_next = -1;
    int m_tick_parity = 0;

  public:
    void init() override {
      m_ctrl = cast_parent<IDRAMController>();
    };

    void setup(IFrontEnd* frontend, IMemorySystem* memory_system) override {
      m_dram = m_ctrl->m_dram;
      m_dram_org_levels = m_dram->m_levels.size();
      m_num_ranks = m_dram->get_level_size("rank");
      m_ref_req_id = m_dram->m_requests("per-bank-refresh");
      m_rfm_req_id = m_dram->m_requests("per-bank-rfm");
      // RFMpb 도 번갈아 발행할지. 기본은 REFpb 만.
      //   RFM 플러그인은 RFMab 만 보내므로 **RFMpb 경로는 트리 전체에서 도달 불가**이고,
      //   그래서 M2(tRFMpb 창 분리)를 원복해도 어떤 골든도 잡지 못했다.
      //   물리적 의미는 없지만 **코드 경로를 고정**하기 위해 선택지를 둔다.
      m_emit_rfm = param<bool>("emit_rfm").default_val(false);

      // tREFIpb = tREFI / 8 ([DS] — REFpb 는 bank 쌍 연산이라 16 bank 를 8회로 덮는다).
      //   프로브이므로 그 이상은 재현하지 않는다.
      m_nrefi_pb = m_dram->m_timing_vals("nREFIpb");
      if (m_nrefi_pb <= 0) m_nrefi_pb = m_dram->m_timing_vals("nREFI") / 8;
      m_next = m_nrefi_pb;

      // `NoRefresh` 와 같은 이유로 로거를 재사용한다 — setup 은 채널마다 불린다.
      auto existing = spdlog::get("Ramulator::PerBankProbe");
      m_logger = existing ? existing : Logging::create_logger("PerBankProbe");
      if (!existing) {
        m_logger->warn(
            "PerBankProbe is a TEST FIXTURE, not a refresh scheme. It emits per-bank "
            "refresh requests with the conventional bank-unspecified (-1) address so that "
            "the power model's REFpb/PRE paths are exercised. Refresh frequency, overhead, "
            "and energy from this manager are physically meaningless. Use AllBank for "
            "results, and see P5-01 for a real per-bank refresh manager.");
      }
    };

    void tick() override {
      m_clk++;
      if (m_clk != m_next) return;
      m_next += m_nrefi_pb;
      m_tick_parity++;
      for (int r = 0; r < m_num_ranks; r++) {
        // ⚠ **이 주소 형태가 요점이다.** bankgroup / bank 가 -1 로 남는다.
        std::vector<int> addr_vec(m_dram_org_levels, -1);
        // [B-1 교차검증 HC-06] 레벨을 **이름으로** 조회한다 (0/1 리터럴 제거).
        addr_vec[m_dram->m_levels("channel")] = m_ctrl->m_channel_id;
        addr_vec[m_dram->m_levels("rank")] = r;
        const bool rfm = m_emit_rfm && (m_tick_parity & 1);
        Request req(addr_vec, rfm ? m_rfm_req_id : m_ref_req_id);
        // 프로브이므로 거부되면 조용히 넘어간다 — 컨트롤러가 바쁠 수 있고,
        //   여기서 throw 하면 프로브가 시뮬레이션을 죽인다.
        m_ctrl->priority_send(req);
      }
    };
};

}       // namespace Ramulator
