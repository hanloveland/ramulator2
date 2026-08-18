#ifndef RAMULATOR_CONTROLLER_BANK_PAIR_CLOSER_H
#define RAMULATOR_CONTROLLER_BANK_PAIR_CLOSER_H

#include <vector>

#include "base/base.h"
#include "dram_controller/controller.h"
#include "dram/pair_semantics.h"

namespace Ramulator {

/**
 * @brief  per-bank 유지보수 커맨드(REFpb / RFMpb) 앞에서 **bank 쌍을 명시적으로 닫는다.**
 *
 * ## 왜 이것이 따로 필요한가
 *
 * LPDDR5 의 per-bank refresh / RFM 은 대상 **bank 쌍**이 precharge 돼 있어야 한다.
 * Ramulator 의 preq 기계는 그것을 스스로 만족시킬 수 없다 —
 * **preq 는 커맨드는 고를 수 있어도 주소는 못 고르기 때문이다.** 컨트롤러가
 * 반환된 커맨드를 *요청의* 주소로 발행하므로, "대상은 닫혔는데 짝만 열린" 경우에
 * 짝을 지목할 수단이 없다. 남는 선택지는 **PREA** 뿐이고, 그것은 랭크 16 bank 를
 * 통째로 닫는다 — per-bank 의 요점을 정면으로 부순다.
 *
 *     실측 (B-1 이전, lp5x_perbank):
 *       REFpb 948 회 중 **PREA 730 회 (77%)**  <- per-bank 가 사실상 all-bank
 *     이 헬퍼 적용 후:
 *       **n_PREA = 0**
 *
 * ## 어떻게 하나
 *
 * 매니저가 쌍의 두 bank 상태를 직접 보고, 열린 쪽마다 `close-row` 요청을
 * **그 bank 주소로** 넣는다. 실제 컨트롤러가 하는 일이 정확히 이것이다.
 * 쌍이 다 닫히기 전에는 유지보수 커맨드를 큐에 넣지 않는다.
 *
 * ⚠ **이미 닫힌 bank 에는 넣지 않는다.** 넣으면 헛 PRE 가 커맨드 슬롯과 bank
 *   타이밍을 먹는다.
 *   ⚠⚠ 한때 이 자리에 "불변식 `n_PRE <= n_ACT` 가 감시한다" 고 적었는데 **거짓이다**
 *     (B-1 교차검증 CD-3). 전력 모델의 PRE 카운터는 `if (!bank_is_open(n)) return;`
 *     으로 **닫힌 bank 에 대한 PRE 를 일부러 세지 않으므로**(LPDDR5X.cpp 의 bank PRE 전력 람다),
 *     헛 PRE 는 n_PRE 를 올리지 않는다 — 그 부등식은 원리적으로 반증 불가능하다.
 *     실제 감시는 `n_PRE_cmd`(발행된 PRE 를 무조건 세는 카운터)로 한다:
 *         n_PRE_cmd <= n_PRE(전력 카운터)   <- 헛 PRE 는 좌변만 올리므로 깨진다
 *     ⚠ **등식이 아니다** (교차검증 NUM-13). PREA 보정과 미지정(-1) 주소 PRE 는
 *       커맨드 하나가 여러 bank 를 닫으므로 우변이 커진다. 주소가 전부 지정되고
 *       PREA 가 없는 `lp5x_perbank` 에서만 등식이며, V-10 이 그것을 tight case 로 본다.
 *
 * ⚠ 쌍의 열림 여부는 **`IDRAM::query_bank_state` 로 묻는다** (부작용 없음).
 *   두 대안은 모두 틀렸다:
 *     `check_node_open` — `m_rowopens` 에 등록된 커맨드에만 답한다. PRE 는 등록돼
 *       있지 않아 **항상 false** 를 준다. 그것을 상태 조회로 쓰자 이 경로가 통째로
 *       죽었다 (`pair_pre_issued: 0` 인데 폴백 카운터는 722 라는 모순으로 드러남).
 *     `get_preq_command` — 답은 맞지만 **부작용이 있다.** LPDDR5X 의 REFpb preq 가
 *       랭크 플래그를 세우므로 질의만 해도 `refpb_prea_preq_evals` 가 포화된다.
 *       그 stat 을 경로 건강 지표로 쓰라고 적어 둔 문서가 정반대 판정을 내게 된다
 *       (B-1 교차검증 PAIR-06). 게다가 **Pre-Opened 를 구분하지 못한다** — 아래 참조.
 *
 * ⚠ **Pre-Opened bank 에는 close-row 를 넣지 않는다.** LPDDR5 는 2단 ACT 이고,
 *   ACT-1 만 나간 bank 는 Pre-Opened 다. 그 상태의 bank 에 PRE 요청이 스케줄되면
 *   `Lambdas::Preq::Bank::RequireBankClosed` 의 `default:` 가 **`std::exit(-1)`** 이다
 *   (preq.h 의 RequireBankClosed default 분기). 같은 계열의 크래시가 이 프로젝트에서 이미 한 번 났다
 *   (P4-00/CODE-01, RowHit::Bank::RDWR). ACT-2 가 곧 뒤따르므로 **기다린다.**
 */
class BankPairCloser {
  public:
    /** per-bank 유지보수 커맨드 하나가 함께 다루는 bank 수.
     *  ⚠ [PAIR-09 / HC-04] 장치 쪽 `LPDDR5X::m_pair_size` 와 **같은 정의를 공유한다.**
     *    한때 양쪽에 2 를 따로 박아 두고 주석으로만 묶었는데, 변이시험이 갈렸을 때의
     *    결과를 실증했다 — 예약 누수로 런타임이 **97 배**가 되고 오류는 없었다.
     *    이제 `dram/pair_semantics.h` 한 곳에서만 정의한다. */
    static constexpr int PAIR = PER_BANK_GROUP_SIZE;

    int s_pre_issued = 0;      // 쌍을 닫으려고 넣은 명시적 PRE 요청 수
    int s_wait_preopened = 0;  // Pre-Opened 라 close-row 를 미룬 횟수 (PAIR-11)

    void init(IDRAM* dram, IDRAMController* ctrl) {
      m_dram = dram;
      m_ctrl = ctrl;
      m_levels = m_dram->m_levels.size();
      if (!m_dram->m_requests.contains("close-row")) {
        throw ConfigurationError("BankPairCloser: the DRAM implementation does not "
            "provide a \"close-row\" request, which is required to precharge the "
            "second bank of a per-bank maintenance pair.");
      }
      // 커맨드 이름을 박아 넣지 않는다 — 요청 번역표를 통해 얻는다.
      m_close_req_id = m_dram->m_requests("close-row");
      m_pre_cmd      = m_dram->m_request_translations(m_close_req_id);
      m_bg_level     = m_dram->m_levels.contains("bankgroup")
                     ? m_dram->m_levels("bankgroup") : -1;
      m_bank_level   = m_dram->m_levels("bank");
      m_ch_level     = m_dram->m_levels("channel");
      m_rank_level   = m_dram->m_levels("rank");
      m_banks_per_bg = m_dram->get_level_size("bank");
    }

    std::vector<int> make_addr(int rank, int flat) const {
      // ⚠ [PAIR-10] channel/rank 도 **이름으로** 조회한다. 0/1 로 박아 두면
      //   계층이 다른 spec 에서 조용히 틀린 주소를 만든다 (bankgroup/bank 는
      //   이미 이름으로 조회하고 있어 비대칭이었다).
      std::vector<int> a(m_levels, -1);
      a[m_ch_level]   = m_ctrl->m_channel_id;
      a[m_rank_level] = rank;
      if (m_bg_level >= 0) {
        a[m_bg_level]   = flat / m_banks_per_bg;
        a[m_bank_level] = flat % m_banks_per_bg;
      } else {
        a[m_bank_level] = flat;
      }
      return a;
    }

    /**
     * @brief  랭크 @p rank 의 bank 쌍 (@p flat0, @p flat0+1) 을 닫는다.
     * @param  maint_cmd  REFpb / RFMpb 커맨드 id — `query_bank_state` 미지원 구현에서만
     *                   preq 폴백에 쓰인다.
     * @param  closing    호출자가 소유하는 상태. 이미 close 요청을 넣은 멤버의 비트.
     * @return 쌍이 **지금 닫혀 있으면** true (유지보수 커맨드를 넣어도 된다).
     */
    bool ensure_closed(int rank, int flat0, int maint_cmd, int& closing) {
      bool closed = true;
      for (int k = 0; k < PAIR; k++) {
        auto a = make_addr(rank, flat0 + k);
        const int st = m_dram->query_bank_state(a);
        const bool open = (st >= 0) ? (st != 0)
                                    : (m_dram->get_preq_command(maint_cmd, a) == m_pre_cmd);
        if (!open) continue;                        // 닫혀 있다
        closed = false;
        if (st == 1) { s_wait_preopened++; continue; }   // 활성화 진행 중 — ACT-2 를 기다린다
        if (closing & (1 << k)) continue;               // 이미 넣었다
        Request pre(a, m_close_req_id);
        if (m_ctrl->priority_send(pre)) {
          closing |= (1 << k);
          s_pre_issued++;
        }
      }
      if (closed) closing = 0;
      return closed;
    }

  private:
    IDRAM* m_dram = nullptr;
    IDRAMController* m_ctrl = nullptr;
    int m_levels = -1;
    int m_close_req_id = -1, m_pre_cmd = -1;
    int m_bg_level = -1, m_bank_level = -1, m_banks_per_bg = -1;
    int m_ch_level = -1, m_rank_level = -1;
};

}  // namespace Ramulator

#endif  // RAMULATOR_CONTROLLER_BANK_PAIR_CLOSER_H
