#include <vector>

#include "base/base.h"
#include "dram_controller/controller.h"
#include <optional>

#include "dram_controller/refresh.h"

// [P5-10] Table 239 사다리 (params/refresh_budget.csv 에서 생성).
#include "REFRESH_BUDGET_presets.inc"
#include "dram_controller/impl/bank_pair_closer.h"

namespace Ramulator {

/**
 * @brief   LPDDR5/5X per-bank refresh (REFpb).
 *
 * ## JEDEC 모델
 *
 * REFpb 는 **bank 쌍** 연산이다 (ERRATA E-3 부수 정정). 16 bank 를 8회로 덮으므로
 *
 *     tREFIpb = tREFI / (banks_per_rank / PER_BANK_GROUP_SIZE)   // 16/2 = 8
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
 *   (+41.5% vs +7.0% — **B-1 이전, -1 주소 시절의 값이다**. 현재 비교는
 *    results/P5-02_perbank_vs_allbank.md 를 볼 것: +3.31% / -1.03%). `m_target` 을 계산만 하고 주소에 넣지 않은 죽은 코드였다.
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
    int m_num_pairs = -1;        // 랭크당 bank 그룹 수 (banks / PER_BANK_GROUP_SIZE)
    int m_nrefi_pb = -1;
    uint64_t m_seen_timing_gen = 0;   // [P7-04] 타이밍 세대
    int s_nrefi_updates = 0;
    int m_ref_req_id = -1;
    Clk_t m_next = -1;
    std::vector<int> m_target;   // 랭크별 다음 bank 쌍 인덱스
    int m_bg_level = -1, m_bank_level = -1, m_banks_per_bg = -1;

    // [P5-10] postpone 의 **재시도까지** 구현돼 있다. pull-in 은 없다.
    //   ✅ 빚이 있으면 **매 사이클** 재시도한다 (B-1/PBR-3). 이전에는 `m_clk == m_next`
    //      인 사이클에만 시도하고 실패하면 다음 tREFIpb 까지 아무 것도 하지 않았다.
    //   ⚠ **pull-in 은 코드에 없다** — m_debt 가 음수가 되는 경로가 존재하지 않는다.
    //     한때 주석이 "음수 = 당겨 쓴 수" 라고 적었는데 **거짓**이었다 (P5 교차검증 PBR-3).
    //   ⚠⚠ **`max_postpone` 은 여전히 발행을 게이트하지 않는다** (B-1 교차검증 PBR-A3).
    //     쓰이는 곳은 `s_refpb_forced` 와 경고 문구뿐이고, 발행 여부는 오직
    //     "빚이 있으면 매 사이클 시도" 로 결정된다. 그래서 max_postpone 을 스윕하면
    //     **전부 같은 값이 나온다** — 그것을 "한도가 성능에 영향 없음" 으로 읽으면
    //     틀린다. **측정 불가**를 0 으로 오독하는 것이다.
    //     -> 성능 결과에 max_postpone 을 쓰지 말 것. 진짜 게이트를 넣으려면
    //        빚이 한도를 넘는 동안 다른 요청보다 우선하도록 강제해야 한다.
    //   ⚠ 한때 이 자리에 "postpone 분기와 forced 분기가 기능적으로 동일하다" 고 적었다.
    //     재시도가 들어간 뒤로 그 문장은 **낡았지만**, max_postpone 이 게이트가 아니라는
    //     결론 자체는 여전히 유효하다.
    int  m_max_postpone = 0;
    std::optional<int> m_max_postpone_param;   // 명시 지정값 (없으면 Table 239)
    const RefreshBudget* m_budget = nullptr;
    int s_refpb_budget = 0;                    // 실제로 쓴 한도 (= Table 239 N 또는 지정값)
    std::vector<int> m_debt;     // 랭크별 밀린 refresh 수 (pull-in 미구현이라 항상 >= 0)

    // [PBR-2] 쌍 선행 precharge — 구현과 근거는 bank_pair_closer.h 참조.
    BankPairCloser m_closer;
    int m_ref_cmd = -1;          // per-bank-refresh 가 번역되는 커맨드 (REFpb)
    std::vector<int> m_closing;  // 랭크별, 쌍 멤버 k 의 close 요청을 이미 넣었는지 (비트)

    int s_refpb_issued = 0;
    // ⚠ [PBR-A5] 이름과 달리 **아무것도 강제하지 않는다.** 실제 의미는
    //   "빚이 max_postpone 예산을 넘은 tREFIpb 창의 수" 다. stat 이름도 그렇게 낸다.
    int s_refpb_forced = 0;
    // ⚠ [PBR-A5] "지난 창 몫을 아직 못 낸 채 다음 창이 온 횟수" 다 (발행 지연 횟수 아님).
    int s_refpb_postponed = 0;
    int s_refpb_stalled = 0;     // [PBR-2] 쌍이 안 닫혀 REFpb 를 못 낸 사이클 수

  public:
    void init() override {
      m_ctrl = cast_parent<IDRAMController>();
      /*** [P5-10] postpone 한도를 **Table 239 에서** 가져온다 ***************
       * 🔴 종전에는 `max_postpone` 이 **자유 파라미터**(기본 **0**)였다. 그 값은
       *   어떤 MR4 배수에서도 스펙 값이 아니고, 게이트도 아니어서 **stat 분류기**에
       *   불과했다 (PBR-A3). 즉 스윕하면 전부 같은 값이 나왔고, 그것을 "한도가 성능에
       *   영향 없음" 으로 읽으면 **측정 불가를 0 으로 오독**하는 것이었다.
       *
       * 이제 기본값은 **Table 239 의 배수별 한도**다 (8x/6x -> 1 … 1x 이하 -> 8).
       * 명시적으로 주면 그 값이 이기지만, **스펙 한도를 넘으면 거부**한다 —
       * 넘는 값은 소자가 허용하지 않는 동작점이므로 그것으로 낸 결과는 무의미하다.
       * ⚠ 배수 조회는 `setup()` 에서 한다 (장치 포인터가 여기서는 아직 없다).
       **********************************************************************/
      m_max_postpone_param = param<int>("max_postpone").optional();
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
      // [HC-03] 쌍 크기를 리터럴로 박지 않는다 — 공유 정의를 쓴다.
      m_num_pairs = banks / BankPairCloser::PAIR;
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

      // [PBR-2] 쌍의 두 bank 를 **명시적으로** 닫기 위한 요청 타입.
      //   close-row -> PRE 로 번역된다 (LPDDR5X m_request_translations).
      m_closer.init(m_dram, m_ctrl);
      m_ref_cmd = m_dram->m_request_translations(m_ref_req_id);

      m_target.assign(m_num_ranks, 0);
      m_debt.assign(m_num_ranks, 0);

      /*** [P5-10] Table 239 한도 확정 **************************************
       * ⚠ 이 매니저는 LPDDR5X 전용이 아니다(등록 이름 "PerBank")므로, 배수를 노출하지
       *   않는 장치(-1)에서는 **종전 동작으로 되돌아간다**. 그때는 명시 지정값이
       *   없으면 0 을 쓴다 — 스펙 표가 그 장치에 적용되지 않으므로 8 로 키우면
       *   **한도가 느슨해지는 방향**이고, 위반을 가려 버린다.
       *********************************************************************/
      {
        const double rate = m_dram->query_refresh_rate_multiplier();
        m_budget = (rate >= 0.0) ? find_refresh_budget(rate) : nullptr;
        if (rate >= 0.0 && !m_budget) {
          throw ConfigurationError(
              "PerBankRefresh [P5-10]: refresh_rate_multiplier = {} has no row in "
              "Table 239 (params/refresh_budget.csv). Refusing to fall back to the 1x row: "
              "that row has the loosest budget (N=8), so a silent fallback would hide "
              "spec violations. Our convention is the RATE multiplier = 1 / MR4 interval "
              "multiplier (ERRATA E-7 (3b)).", rate);
        }
        const int spec_N = m_budget ? m_budget->max_pulled_or_postponed : 0;
        if (m_max_postpone_param) {
          m_max_postpone = *m_max_postpone_param;
          if (m_budget && m_max_postpone > spec_N) {
            throw ConfigurationError(
                "PerBankRefresh [P5-10]: max_postpone = {} exceeds the Table 239 budget "
                "for this refresh multiplier (MR4 {} -> N = {}). The device does not allow "
                "postponing that far, so results from this configuration would describe an "
                "operating point no real part has. Lower max_postpone, or use a slower "
                "refresh rate multiplier whose row allows more (1x and below allow 8).",
                m_max_postpone, m_budget->mr4_code, spec_N);
          }
        } else {
          m_max_postpone = spec_N;
        }
        s_refpb_budget = m_max_postpone;
      }
      register_stat(s_refpb_budget).name("refpb_budget_N");
      m_closing.assign(m_num_ranks, 0);
      m_next = m_nrefi_pb;
      m_seen_timing_gen = m_dram->m_timing_generation;
      register_stat(s_nrefi_updates).name("refpb_nrefi_updates");

      auto existing = spdlog::get("Ramulator::PerBankRefresh");
      m_logger = existing ? existing : Logging::create_logger("PerBankRefresh");

      register_stat(s_refpb_issued).name("refpb_issued");
      register_stat(s_refpb_postponed).name("refpb_postponed");
      register_stat(s_refpb_forced).name("refpb_over_budget_windows");   // [PBR-A5] 강제 발행이 아니다
      register_stat(m_closer.s_pre_issued).name("refpb_pair_pre_issued");
      register_stat(m_closer.s_wait_preopened).name("refpb_wait_preopened");
      register_stat(s_refpb_stalled).name("refpb_stalled_rank_cycles");   // [PAIR-08] 랭크 루프 안에서 증가한다
    };

    /** LPDDR5X 의 refresh 예약 테이블 인덱스 — [ch][rank][flat bank] 평탄화. */
    uint64_t res_key(int r, int flat) const {
      return (uint64_t)((m_ctrl->m_channel_id * m_num_ranks + r)
                        * (m_num_pairs * BankPairCloser::PAIR) + flat);
    }

    std::vector<int> make_addr(int r, int flat) const { return m_closer.make_addr(r, flat); }

    /**********************************************************************
     * [PBR-2] 쌍을 **명시적으로 닫고** REFpb 를 낸다.
     *
     * ## 무엇을 고쳤나
     *
     * 이전에는 REFpb 요청만 넣고 나머지를 preq 에 맡겼다. 그런데 preq 는
     * **커맨드는 고를 수 있어도 주소는 못 고른다** — 컨트롤러가 반환된 커맨드를
     * *요청의* 주소로 발행한다. 그래서 "대상은 닫혔는데 짝만 열린" 경우에
     * 짝을 지목할 수단이 없어 **PREA** 로 갈 수밖에 없었고, 그것은 랭크 16 bank 를
     * 통째로 닫는다. **per-bank refresh 의 요점을 정면으로 부순다.**
     *
     *     실측 (B-1 이전 골든, lp5x_perbank): REFpb **948** 회 중 **PREA 730** 회 (77 %).
     *     ⚠ 한때 961/722(75 %) 를 적었는데 **중간 빌드**의 값이고 인도된 트리로
     *       재현되지 않는다 (교차검증 NUM-03/PBR-A11/CD-9). 골든이 지지하는 것은 948/730.
     *
     * 이제 매니저가 쌍의 두 bank 상태를 직접 보고, 열린 쪽마다 `close-row` 요청을
     * **그 bank 주소로** 넣는다. 실제 컨트롤러가 하는 일이 정확히 이것이다.
     * preq 의 PREA 분기는 안전망으로 남는다 — **`n_PREA` 가 0 이 아니면** 이 경로가
     * 동작하지 않는 것이다.
     * ⚠ 한때 여기에 "`refpb_prea_fallback` 이 0 에 가깝지 않으면" 이라고 적었는데
     *   그 stat 이름은 출력에 존재하지 않고(`refpb_prea_preq_evals` 로 개명), 무엇보다
     *   그것은 **preq 평가 수**다. ⚠ "정상일 때도 862/918 처럼 크다" 고 적었던 것은
     *   중간 빌드 값이며 인도된 트리에서는 **22 개 골든 전부 0** 이다 (NUM-06/SR-06).
     *   그래도 판정은 발행 수(`n_PREA`)로 할 것 (PBR-A7 / PAIR-01).
     *   판정은 반드시 발행 수(`n_PREA`)로 할 것.
     *
     * ⚠ **이미 닫힌 bank 에는 넣지 않는다.** 넣으면 헛 PRE 가 발행돼 n_PRE 와
     *   PRE 에너지가 부풀고, 그것은 어떤 골든도 잡지 못한다 (전부 조금씩 커질 뿐).
     *   교차 도출 불변식 `n_PRE <= n_ACT` 로 감시한다 — PRE 는 ACT 가 연 bank 만
     *   닫을 수 있으므로 이 부등식은 헛 PRE 가 하나만 생겨도 깨진다.
     *
     * @return 이번 사이클에 REFpb 를 발행했으면 true.
     *********************************************************************/
    bool service(int r) {
      const int flat0 = m_target[r] * BankPairCloser::PAIR;

      // ⚠ 예약을 **먼저** 건다. 쌍을 닫아 놔도 REFpb 가 발행되기 전에 다시 열리면
      //   preq 가 PREA 로 간다. (실측에서는 우선순위 버퍼가 head 미준비 시 채널
      //   전체를 멈추므로 예약이 실제로 발동하지 않는다 — `reserve_blocked_cycles`
      //   가 0 이다. `priority_blocks_channel: false` 에서는 **16,146 사이클** 발동한다
      //   — 골든 `lp5x_perbank_noblock` 이 그것을 고정한다.
      //   ⚠ 26,803 은 예약 해제를 발행 시점으로 옮기기 전의 값이었다 (NUM-05).)
      for (int k = 0; k < BankPairCloser::PAIR; k++)
        m_dram->notify("refresh_reserve", res_key(r, flat0 + k));

      if (!m_closer.ensure_closed(r, flat0, m_ref_cmd, m_closing[r])) {
        s_refpb_stalled++;
        return false;
      }

      auto a = make_addr(r, flat0);
      Request req(a, m_ref_req_id);
      if (!m_ctrl->priority_send(req)) { s_refpb_stalled++; return false; }

      s_refpb_issued++;
      // ⚠ [B-1 교차검증 PBR-A1] 예약을 **여기서 풀지 않는다.** 여기는 큐에 넣는
      //   시점이고, 예약이 보호해야 하는 구간은 정확히 그 다음부터 발행까지다.
      //   해제는 `LPDDR5X::release_pair_reservation` 이 커맨드 발행 시점에 한다.
      m_closing[r] = 0;
      m_target[r] = (m_target[r] + 1) % m_num_pairs;
      return true;
    }

    /**********************************************************************
     * ⚠ [PBR-3] **postpone 이 이제 실제로 빚을 갚는다.**
     *
     * 이전 tick 은 `m_clk == m_next` 인 사이클에만 발행을 시도했다. 실패하면
     * `m_debt` 만 올리고 **다음 tREFIpb 까지 아무 것도 하지 않았다** — 즉
     * postpone 분기와 forced 분기가 기능적으로 같았고 `max_postpone` 은
     * stat 분류기에 불과했다. 실제 컨트롤러는 매 사이클 재시도한다.
     *
     * 이제 빚이 있으면 **매 사이클** 시도한다. 그래서 `max_postpone` 이 성능
     * 결과에 의미를 갖는다. pull-in 은 여전히 **없다** (m_debt 는 음수가 안 된다).
     *********************************************************************/
    void tick() override {
      m_clk++;
      /*** [P7-04] nREFIpb 가 **런타임에** 바뀔 수 있다 (열 되먹임 -> MR4 배수).
       * `setup()` 캐시를 그대로 쓰면 되먹임이 조용한 no-op 이 된다.
       * ⚠ 여기 조건은 `>=` 이므로 all-bank 쪽처럼 정지하지는 않지만, 주기를 줄였을 때
       *   `m_next` 가 과거면 다음 tick 에 즉시 발동하며 그 뒤로 정상 간격이 된다.
       *   그래도 현재 시각에서 다시 세어 **폭주 발행**을 막는다.
       ***********************************************************************/
      if (m_dram->m_timing_generation != m_seen_timing_gen) {
        m_seen_timing_gen = m_dram->m_timing_generation;
        const int prev = m_nrefi_pb;
        int v = m_dram->m_timing_vals("nREFIpb");
        if (v <= 0) v = m_dram->m_timing_vals("nREFI") / m_num_pairs;
        if (v > 0 && v != prev) {
          m_nrefi_pb = v;
          m_next = m_clk + m_nrefi_pb;
          s_nrefi_updates++;
        }
      }
      const bool due = (m_clk >= m_next);
      if (due) m_next += m_nrefi_pb;

      for (int r = 0; r < m_num_ranks; r++) {
        if (due) {
          if (m_debt[r] > 0) s_refpb_postponed++;   // 지난 창 몫을 아직 못 냈다
          m_debt[r]++;
          if (m_debt[r] > m_max_postpone + 1) {
            s_refpb_forced++;
            if (s_refpb_forced == 1) {
              m_logger->warn(
                  "PerBankRefresh: rank {} is {} refreshes behind, which exceeds the "
                  "postpone budget ({}). Refresh is falling behind - the results "
                  "understate refresh overhead. Raise max_postpone only if the device "
                  "actually allows it (LPDDR5 permits up to 8).",
                  r, m_debt[r] - 1, m_max_postpone);
            }
          }
        }
        if (m_debt[r] == 0) continue;
        if (service(r)) m_debt[r]--;
      }
    };
};

}       // namespace Ramulator
