#include <vector>

#include "base/base.h"
#include "dram_controller/controller.h"
#include "dram_controller/refresh.h"

namespace Ramulator {

/**
 * @brief   LPDDR5/5X per-bank refresh (REFpb).
 *
 * ## JEDEC 모델
 *
 * REFpb 는 **bank 쌍** 연산이다 (ERRATA E-3 부수 정정). 16 bank 를 8회로 덮으므로
 *
 *     tREFIpb = tREFI / 8
 *
 * 이고, 한 주기마다 다음 bank 쌍으로 라운드로빈한다. 8 주기가 돌면 랭크 전체가
 * 한 번 refresh 되어 REFab 1회와 같은 row 집합을 덮는다 — 그것이 `IDD5pb_burst`
 * 전하 보존 유도의 근거이기도 하다.
 *
 * ## AllBank 와 무엇이 다른가
 *
 *   AllBank : 랭크 전체가 tRFCab 동안 멈춘다. 그 사이 어떤 bank 도 못 쓴다.
 *   PerBank : 대상 bank 쌍만 tRFCpb 동안 멈춘다. 나머지 14 bank 는 계속 돈다.
 *
 * 그래서 per-bank 는 **최대 지연이 낮고 평균 대역폭이 높지만**, 총 refresh 시간은
 * `8 x tRFCpb = 960 ns` 로 `tRFCab = 210 ns` 보다 훨씬 길다 (8 Gb 기준 4.6배).
 * 두 효과의 상쇄가 P5-02 가 측정할 내용이다.
 *
 * ## 주소 형태
 *
 **대상 bank 쌍을 주소에 명시한다.** 그것이 per-bank refresh 의 요점이다 —
 * 미지정(-1) 주소를 쓰면 preq 가 **전 bank precharge** 를 요구해서, 8배 많은
 * refresh 이벤트를 내면서 all-bank 의 비용까지 다 치른다.
 *
 * ⚠ 실측으로 그렇게 됐다: -1 주소 판에서 PerBank 가 AllBank 보다 **훨씬 비쌌다**
 *   (+41.5% vs +7.0%). `m_target` 을 계산만 하고 주소에 넣지 않은 죽은 코드였다.
 *
 * ⚠ 구체 주소를 쓰려면 preq 가 종료해야 한다. LPDDR5X 의 REFpb preq 는 한때
 *   "짝 bank 가 열렸으니 PRE" 를 반환했는데, 컨트롤러는 반환된 커맨드를 *요청의*
 *   주소로 발행하므로 **짝이 아니라 대상 bank 를 닫아** 라이브락이 됐다.
 *   지금은 (a) 대상이 열렸으면 PRE, (b) 짝만 열렸으면 PREA 로 갈라 종료한다.
 *
 * ⚠ -1 형태는 한때 전력 모델의 rank PRE 람다를 SIGSEGV 로 죽였다 (2차 검증 H-3).
 *   그 경로는 `PerBankProbe` 가 계속 덮는다.
 *
 * ## ⚠ 착지와 함께 살아나는 것
 *
 * `n_REFpb > 0` 이 되는 순간 `process_rank_energy` 의 REFpb 에너지 항이 기여를
 * 시작한다. 그 항의 진폭 `IDD5pb_burst` 는 **전하 보존으로 유도한 [EST]** 이고
 * 이 매니저가 없을 때는 어떤 게이트도 구속하지 못했다.
 * 시뮬레이터가 `refpb_energy_unvalidated: 1` 을 내고 1회 경고한다 —
 * 그 stat 이 1 인 실행의 refresh 에너지를 결과로 인용하지 말 것.
 */
class PerBankRefresh : public IRefreshManager, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IRefreshManager, PerBankRefresh, "PerBank",
      "LPDDR5/5X per-bank refresh (REFpb). Bank-pair round-robin at tREFI/8.")

  private:
    Clk_t m_clk = 0;
    IDRAM* m_dram = nullptr;
    IDRAMController* m_ctrl = nullptr;
    Logger_t m_logger;

    int m_levels = -1;
    int m_num_ranks = -1;
    int m_num_pairs = -1;        // 랭크당 bank 쌍 수 (16 bank -> 8)
    int m_nrefi_pb = -1;
    int m_ref_req_id = -1;
    Clk_t m_next = -1;
    std::vector<int> m_target;   // 랭크별 다음 bank 쌍 인덱스
    int m_bg_level = -1, m_bank_level = -1, m_banks_per_bg = -1;

    // [P5-10] postpone **만** 구현돼 있다.
    //   ⚠ **pull-in 은 코드에 없다** — m_debt 가 음수가 되는 경로가 존재하지 않는다.
    //     한때 주석이 "음수 = 당겨 쓴 수" 라고 적었는데 **거짓**이었다 (P5 교차검증 PBR-3).
    //   ⚠ 그리고 postpone 분기와 forced 분기가 **기능적으로 동일**하다 — 둘 다 stat 하나
    //     올리고 continue 할 뿐, 밀린 refresh 를 나중에 **더 자주 발행하지 않는다.**
    //     즉 postpone 은 "빚을 세기만 하고 갚지 않는" 상태다. 진짜 postpone 은
    //     빚이 있을 때 다음 주기를 앞당겨야 한다.
    //   -> `max_postpone` 은 현재 **stat 분류기**일 뿐이므로 성능 결과에 쓰지 말 것.
    int  m_max_postpone = 0;
    std::vector<int> m_debt;     // 랭크별 밀린 refresh 수 (pull-in 미구현이라 항상 >= 0)

    int s_refpb_issued = 0;
    int s_refpb_postponed = 0;
    int s_refpb_forced = 0;      // 한도까지 밀려 강제 발행

  public:
    void init() override {
      m_ctrl = cast_parent<IDRAMController>();
      // [DS] LPDDR5 는 REF 를 최대 8회 postpone / pull-in 할 수 있다.
      //   ⚠ **이 구현은 postpone 의 회계만 한다** (PBR-3). pull-in 도, 밀린 것을
      //     앞당겨 갚는 것도 없다. P5-10 은 미완이다.
      m_max_postpone = param<int>("max_postpone").default_val(0);
    };

    void setup(IFrontEnd* frontend, IMemorySystem* memory_system) override {
      m_dram = m_ctrl->m_dram;
      m_levels = m_dram->m_levels.size();
      m_num_ranks = m_dram->get_level_size("rank");

      if (!m_dram->m_requests.contains("per-bank-refresh")) {
        throw ConfigurationError(
            "PerBankRefresh: this DRAM device does not declare a 'per-bank-refresh' "
            "request. Use AllBank, or add REFpb to the device's m_requests.");
      }
      m_ref_req_id = m_dram->m_requests("per-bank-refresh");

      // 랭크당 bank 쌍 수. REFpb 는 bank **쌍** 연산이다 (E-3).
      m_bg_level = (m_dram->m_levels.contains("bankgroup"))
                 ? m_dram->m_levels("bankgroup") : -1;
      m_bank_level = m_dram->m_levels("bank");
      const int bg = m_dram->get_level_size("bankgroup");
      const int bk = m_dram->get_level_size("bank");
      m_banks_per_bg = bk;
      const int banks = (bg > 0 ? bg * bk : bk);
      m_num_pairs = banks / 2;
      if (m_num_pairs <= 0) {
        throw ConfigurationError("PerBankRefresh: computed {} bank pairs from {} banks",
                                 m_num_pairs, banks);
      }

      // tREFIpb = tREFI / (bank 쌍 수). 8 을 하드코딩하지 않는다 —
      //   16B mode 도 16 bank 라 같은 값이지만, 그것은 **유도되어야** 한다.
      m_nrefi_pb = m_dram->m_timing_vals("nREFIpb");
      const int derived = m_dram->m_timing_vals("nREFI") / m_num_pairs;
      if (m_nrefi_pb <= 0) {
        m_nrefi_pb = derived;
      } else if (std::abs(m_nrefi_pb - derived) > 1) {
        // 두 경로가 갈리면 조용히 하나를 고르지 않는다.
        throw ConfigurationError(
            "PerBankRefresh: nREFIpb = {} but nREFI / bank_pairs = {} / {} = {}. "
            "REFpb is a bank-pair operation, so tREFIpb must be tREFI divided by the "
            "number of pairs. One of the two is wrong.",
            m_nrefi_pb, m_dram->m_timing_vals("nREFI"), m_num_pairs, derived);
      }

      // [PBR-4] tREFIpb 가 tPBR2PBR 보다 짧으면 REFpb 가 **자기 제약에 막힌다** —
      //   주기마다 발행하려 해도 직전 REFpb 의 tPBR2PBR 이 안 지나 계속 밀린다.
      //   현재 조합(8533/8Gb)은 521 vs 96 으로 여유가 있으나, 저밀도·다른 rate·
      //   16B mode 에서 뒤집힐 수 있다. **조용히 밀리게 두지 않는다.**
      const int npbr2pbr = m_dram->m_timing_vals("nPBR2PBR");
      if (npbr2pbr > 0 && m_nrefi_pb <= npbr2pbr) {
        throw ConfigurationError(
            "PerBankRefresh: tREFIpb = {} CK is not longer than tPBR2PBR = {} CK. "
            "Each REFpb would be blocked by its own predecessor, so refresh would fall "
            "behind silently and the results would understate refresh overhead. "
            "This configuration cannot sustain per-bank refresh at tREFI/{}.",
            m_nrefi_pb, npbr2pbr, m_num_pairs);
      }

      m_target.assign(m_num_ranks, 0);
      m_debt.assign(m_num_ranks, 0);
      m_next = m_nrefi_pb;

      auto existing = spdlog::get("Ramulator::PerBankRefresh");
      m_logger = existing ? existing : Logging::create_logger("PerBankRefresh");

      register_stat(s_refpb_issued).name("refpb_issued");
      register_stat(s_refpb_postponed).name("refpb_postponed");
      register_stat(s_refpb_forced).name("refpb_forced");
    };

    void tick() override {
      m_clk++;
      if (m_clk != m_next) return;
      m_next += m_nrefi_pb;

      for (int r = 0; r < m_num_ranks; r++) {
        // 대상 bank 쌍을 주소에 **명시한다** — 그것이 per-bank 의 요점이다.
        //   쌍 p 는 flat bank 2p / 2p+1 이고, 주소에는 그 쌍의 첫 bank 를 넣는다.
        //   preq 가 `flat/2` 로 쌍을 판별하므로 어느 쪽을 넣어도 같은 쌍을 본다.
        std::vector<int> addr(m_levels, -1);
        addr[0] = m_ctrl->m_channel_id;
        addr[1] = r;
        const int flat = m_target[r] * 2;
        if (m_bg_level >= 0) {
          addr[m_bg_level] = flat / m_banks_per_bg;
          addr[m_bank_level] = flat % m_banks_per_bg;
        } else {
          addr[m_bank_level] = flat;
        }
        Request req(addr, m_ref_req_id);

        if (m_ctrl->priority_send(req)) {
          s_refpb_issued++;
          m_target[r] = (m_target[r] + 1) % m_num_pairs;
          if (m_debt[r] > 0) m_debt[r]--;      // 밀린 것을 하나 갚았다
          continue;
        }

        // 발행 실패 — postpone 한도 안이면 빚으로 넘긴다.
        if (m_debt[r] < m_max_postpone) {
          m_debt[r]++;
          s_refpb_postponed++;
          continue;
        }
        // 한도까지 밀렸다. LPDDR5 는 여기서 더 미룰 수 없다.
        //   AllBank 는 이 지점에서 throw 하지만, per-bank 는 대상 bank 쌍만
        //   막히는 것이라 컨트롤러가 다음 tick 에 받아줄 여지가 크다.
        //   **조용히 넘기지 않는다** — 빚이 한도에 붙어 있는 것 자체가 관측 대상이다.
        s_refpb_forced++;
        if (s_refpb_forced == 1) {
          m_logger->warn(
              "PerBankRefresh: refresh could not be issued and the postpone budget "
              "({}) is exhausted on rank {}. Refresh is falling behind - the results "
              "understate refresh overhead. Raise max_postpone only if the device "
              "actually allows it (LPDDR5 permits up to 8).",
              m_max_postpone, r);
        }
      }
    };
};

}       // namespace Ramulator
