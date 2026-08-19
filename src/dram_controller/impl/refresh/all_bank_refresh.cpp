#include <vector>

#include "base/base.h"
#include "dram_controller/controller.h"
#include "dram_controller/refresh.h"

namespace Ramulator {

class AllBankRefresh : public IRefreshManager, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IRefreshManager, AllBankRefresh, "AllBank", "All-Bank Refresh scheme.")
  private:
    Clk_t m_clk = 0;
    IDRAM* m_dram;
    IDRAMController* m_ctrl;

    int m_dram_org_levels = -1;
    int m_num_ranks = -1;

    int m_nrefi = -1;
    int m_ref_req_id = -1;
    Clk_t m_next_refresh_cycle = -1;

    // [P5-12] 랭크 예약 — `priority_blocks_channel: false` 를 all-bank 에서도
    //   유효한 동작점으로 만든다. 아래 docblock 참조.
    int m_banks_per_rank = -1;
    bool m_reserve = true;
    size_t s_reserve_requests = 0;

  public:
    void init() override { 
      m_ctrl = cast_parent<IDRAMController>();
    };

    void setup(IFrontEnd* frontend, IMemorySystem* memory_system) override {
      m_dram = m_ctrl->m_dram;

      m_dram_org_levels = m_dram->m_levels.size();
      m_num_ranks = m_dram->get_level_size("rank");

      m_nrefi = m_dram->m_timing_vals("nREFI");
      m_ref_req_id = m_dram->m_requests("all-bank-refresh");

      m_banks_per_rank = m_dram->get_level_size("bankgroup") * m_dram->get_level_size("bank");
      // 기본 켬. `priority_blocks_channel: true` 에서는 채널이 어차피 멈추므로
      // 예약이 0 사이클 발동한다 — 골든이 바뀌지 않는다.
      m_reserve = param<bool>("reserve_rank").default_val(true);
      register_stat(s_reserve_requests).name("refab_reserve_requests");

      m_next_refresh_cycle = m_nrefi;
    };

    void tick() {
      m_clk++;

      if (m_clk == m_next_refresh_cycle) {
        m_next_refresh_cycle += m_nrefi;
        for (int r = 0; r < m_num_ranks; r++) {
          std::vector<int> addr_vec(m_dram_org_levels, -1);
          // ⚠ [B-1 교차검증 HC-06] 레벨 인덱스 0/1 이 리터럴이다. LPDDR5X/DDR4/DDR5 는
          //   channel=0, rank=1 이라 오늘은 맞지만, 계층이 다른 spec 에서는 조용히 틀린
          //   주소가 된다 (크래시가 아니다). **upstream 파일이므로 여기서는 고치지 않고
          //   기록만 한다** — 이 저장소가 만든 `BankPairCloser` 는 이름으로 조회한다.
          addr_vec[0] = m_ctrl->m_channel_id;
          addr_vec[1] = r;
          Request req(addr_vec, m_ref_req_id);

          bool is_success = m_ctrl->priority_send(req);
          if (!is_success) {
            throw std::runtime_error("Failed to send refresh!");
          }
          /*** [P5-12] 랭크 전체를 **예약**한다 *******************************
           * REFab 은 랭크의 **모든** bank 가 precharge 돼 있어야 한다. 그런데
           * `priority_blocks_channel: false` 에서는 REFab 이 큐에서 기다리는 동안
           * 일반 트래픽이 bank 를 계속 열어 조건이 성립하지 않는다 —
           * 실측으로 REFab 이 우선순위 버퍼에 **평균 81,250 CK = tREFI 의 19.5 배**
           * 머물렀다 (LPDDR5 가 허용하는 postpone 은 최대 8 회다).
           * 발행 **횟수**는 종료 꼬리 때문에 거의 맞게 나오므로 그것만 보면 놓친다.
           *
           * -> per-bank 가 쓰는 예약 기구를 랭크 전체에 건다. 예약된 bank 에는
           *    ACT 가 나가지 않으므로 열린 bank 가 자연히 빠지고 REFab 이 제때 나간다.
           *    해제는 장치가 REFab/RFMab 을 **발행할 때** 자동으로 한다
           *    (LPDDR5X::release_pair_reservation) — 매니저가 잊을 수 없다.
           *    그리고 예약에는 TTL 이 있어 누수가 hang 이 되지 않는다.
           *
           * ⚠ 지원하지 않는 장치 모델에서는 notify 가 no-op 이므로 무해하다.
           ******************************************************************/
          if (m_reserve) {
            for (int b = 0; b < m_banks_per_rank; b++) {
              m_dram->notify("refresh_reserve",
                  (uint64_t)((m_ctrl->m_channel_id * m_num_ranks + r) * m_banks_per_rank + b));
            }
            s_reserve_requests++;
          }
        }
      }
    };

};

}       // namespace Ramulator
