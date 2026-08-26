#include <vector>

#include "base/base.h"
#include "dram_controller/controller.h"
#include "dram_controller/refresh.h"

// [P5-10] Table 239 사다리 (params/refresh_budget.csv 에서 생성).
//   ⚠ `LPDDR5X_presets.inc` 는 장치 클래스 **안에** include 되므로 매니저가 볼 수 없다.
//     RFM 표와 같은 이유로 이 표는 namespace scope 의 독립 헤더다.
#include "REFRESH_BUDGET_presets.inc"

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

    uint64_t m_seen_timing_gen = 0;

    int s_nrefi_updates = 0;
    int m_ref_req_id = -1;
    Clk_t m_next_refresh_cycle = -1;

    // [P5-12] 랭크 예약 — `priority_blocks_channel: false` 를 all-bank 에서도
    //   유효한 동작점으로 만든다. 아래 docblock 참조.
    int m_banks_per_rank = -1;
    bool m_reserve = true;
    size_t s_reserve_requests = 0;

    /*** [P5-10] postpone / pull-in 원장 — Table 239 **************************
     * 🔴 **종전에는 이 기구가 아예 없었다.** all-bank 매니저는 `nREFI` 마다 무조건
     *   발행했고, per-bank 쪽은 `max_postpone` 이라는 **자유 파라미터**(기본 0)를
     *   stat 분류기로만 썼다 — 어떤 배수에서도 스펙 값이 아니었고, pull-in 경로는
     *   존재하지 않았는데 주석은 "음수 = 당겨 쓴 수" 라고 적고 있었다 (PBR-3).
     *
     * ## 스펙 (Table 239, via [DS-SKX] §7.5.1)
     *
     * 원문 컬럼 제목이 **"Max. No. of pulled-in *or* postponed REFab"** 이므로 이것은
     * **하나의 합산 한도**다 (둘을 따로 세는 것이 아니다 — ERRATA E-12 (5)).
     * 그래서 부호 있는 단일 값으로 모델한다:
     *     m_offset[r] > 0  : 그만큼 **미뤘다** (빚)
     *     m_offset[r] < 0  : 그만큼 **당겨 썼다** (적립)
     *     |m_offset[r]| <= N   (N = 배수별 한도, 8x/6x -> 1 … 1x 이하 -> 8)
     *
     * ⚠ **NOTE 1 (열 전이)**: postponed 는 새 phase 로 이어지지만 pulled-in 은
     *   이어지지 않는다 — *"Entering new thermal phase the controller must count the
     *   number of pulled-in refresh commands as **zero**"*. 그래서 배수가 바뀌면
     *   **음수만 0 으로 잘라내고 양수는 유지**한다.
     * ⚠ **NOTE 2**: 컨트롤러는 소자가 보고한 것보다 짧은 주기를 쓸 수 있고, 그러면
     *   **그 행의 요구가 적용된다**. 그래서 조회 키는 **컨트롤러가 실제로 쓰는 배수**다.
     * ⚠ **NOTE 3**: 스펙 초과 extra refresh 는 허용되고 예산을 건드리지 않는다.
     ***********************************************************************/
    const RefreshBudget* m_budget = nullptr;
    uint64_t m_budget_gen = 0;        // 예산을 조회할 때 본 timing generation
    // ⚠ `m_dram->m_levels[...]` 는 매니저에서 private 이다 — 함수 호출 형태
    //   `m_levels("name")` 를 setup 에서 캐시한다 (per-bank 매니저와 같은 방식).
    int m_bg_level = -1, m_bank_level = -1;
    std::vector<int>   m_offset;      // >0 미룸 / <0 당겨 씀
    std::vector<Clk_t> m_last_enq;    // 마지막 REFab 큐잉 시각 (랭크별)

    // pull-in 정책. 기본 **꺼짐** — 켜면 성능이 바뀌므로 침묵의 기본값이 되면 안 된다.
    bool m_pull_in = false;
    int  m_pullin_min_gap = 0;        // 연속 pull-in 최소 간격 (기본 nRFCab)

    int s_refab_budget = 0;              // 실제로 쓴 Table 239 한도 N
    int s_refab_pulled_in = 0;           // 당겨서 발행한 REFab 수
    int s_refab_pullin_consumed = 0;     // 적립을 써서 **생략한** 정규 창 수
    int s_refab_postponed = 0;           // 빚이 남은 상태로 창을 넘긴 수
    int s_refab_budget_violations = 0;   // |offset| > N 이 된 횟수 (스펙 위반)
    int s_refab_offset_extreme = 0;      // 관측된 max |offset| (부호 없이)
    /*** 회계 항등식용 stat ************************************************
     * all-bank 는 `priority_send` 가 실패하지 않으므로 postpone 경로가 없다. 따라서
     *     issued = windows - final_offset
     * 이 **정확히** 성립해야 한다 (offset 은 당길 때 -1, 적립을 쓸 때 +1).
     * 눈으로 맞추지 않고 불변식이 잡게 한다 — `family_refresh_ledger()`.
     **********************************************************************/
    int s_refab_windows = 0;             // 정규 창이 온 횟수 (랭크 합)
    int s_refab_offset_final = 0;        // 종료 시점 offset 합 (음수 = 적립 남음)
    // ⚠ **예산이 막은 경우만** 센다. "랭크가 아직 열려 있어 못 당겼다" 는 매 사이클
    //   발생하는 정상 상태이므로 세면 수십만이 찍혀 신호가 아니라 잡음이 된다
    //   (실측 436,602). 여기서 보고 싶은 것은 **한도에 걸렸는가** 다.
    int s_refab_pullin_blocked = 0;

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
      // [P7-04] nREFI 가 런타임에 갱신된 횟수. 되먹임이 켜졌는데 0 이면 폐루프가
      //   장치까지만 닿고 매니저에는 도달하지 않은 것이다.
      register_stat(s_nrefi_updates).name("refab_nrefi_updates");
      m_seen_timing_gen = m_dram->m_timing_generation;

      /*** [P5-10] Table 239 예산 + pull-in 정책 ****************************/
      m_offset.assign(m_num_ranks, 0);
      m_last_enq.assign(m_num_ranks, 0);
      m_pull_in = param<bool>("pull_in").default_val(false);
      // 기본 간격은 `nRFCab` — REFab 하나가 끝나기 전에 다음을 당기는 것은 무의미하다.
      //   0 을 주면 매 사이클 당기려 들어 'burst' 한도(Table 239: 16)를 넘게 된다.
      {
        // ⚠ `nRFCab` 은 **LPDDR5 계열 이름**이다. DDR4/DDR5 는 `nRFC` 를 쓰므로
        //   그대로 조회하면 `unordered_map::at` 이 던진다 (실측: baseline_ddr4/ddr5
        //   세 골든이 전부 죽었다). 이름이 있는지 먼저 확인한다.
        //   ⚠ 이 매니저는 upstream 이 DDR4/DDR5 에도 쓰는 파일이다 — LPDDR5 전용
        //     심볼을 무조건 조회하면 안 된다.
        int rfcab = 0;
        if (m_dram->m_timings.contains("nRFCab"))     rfcab = m_dram->m_timing_vals("nRFCab");
        else if (m_dram->m_timings.contains("nRFC"))  rfcab = m_dram->m_timing_vals("nRFC");
        m_pullin_min_gap = param<int>("pullin_min_gap").default_val(rfcab > 0 ? rfcab : 1);
        if (m_pullin_min_gap < 1) m_pullin_min_gap = 1;
      }
      // ⚠ DDR4 에는 bankgroup 이 없을 수 있고, 그때 pull-in 은 성립하지 않는다
      //   (`rank_all_precharged` 가 false 를 내어 보수적으로 동작한다).
      m_bg_level = m_dram->m_levels.contains("bankgroup")
                 ? m_dram->m_levels("bankgroup") : -1;
      m_bank_level = m_dram->m_levels.contains("bank")
                   ? m_dram->m_levels("bank") : -1;
      refresh_budget_lookup(true);

      register_stat(s_refab_budget).name("refab_budget_N");
      register_stat(s_refab_pulled_in).name("refab_pulled_in");
      register_stat(s_refab_pullin_consumed).name("refab_pullin_consumed");
      register_stat(s_refab_postponed).name("refab_postponed");
      register_stat(s_refab_budget_violations).name("refab_budget_violations");
      register_stat(s_refab_offset_extreme).name("refab_offset_extreme");
      register_stat(s_refab_pullin_blocked).name("refab_pullin_budget_blocked");
      register_stat(s_refab_windows).name("refab_windows");
      register_stat(s_refab_offset_final).name("refab_offset_final");

      m_next_refresh_cycle = m_nrefi;
    };

    /*** [P5-10] 현재 배수로 Table 239 행을 다시 찾는다 *********************
     * ⚠ **찾지 못하면 던진다 — 1x 로 조용히 떨어지지 않는다.** 그렇게 하면 예산이
     *   8 로 **커져** 위반을 위반으로 보고하지 못한다 (한도가 느슨해지는 방향이다).
     *   이 저장소가 반복해 겪은 "침묵의 기본값" 유형이고, 여기서는 그 침묵이
     *   **검출력을 없애는** 쪽으로 작용한다.
     * ⚠ NOTE 1: 배수가 바뀌면 **pulled-in(음수)만 0 으로** 잘라낸다. postponed(양수)는
     *   유지한다 — 스펙이 그 둘을 다르게 규정한다.
     ***********************************************************************/
    void refresh_budget_lookup(bool first) {
      const double rate = m_dram->query_refresh_rate_multiplier();
      if (rate < 0.0) {
        /*** 이 장치는 MR4 를 노출하지 않는다 (DDR4/DDR5 upstream 등) ********
         * Table 239 는 LPDDR5 계열 표이므로 **회계 자체가 성립하지 않는다.**
         * ⚠ 1x 로 대체하지 않는다 — 1x 행은 한도가 가장 느슨해서(N=8) 위반을
         *   가려 버린다. 대신 기구를 **끄고** 그 사실을 stat 으로 낸다:
         *   `refab_budget_N = -1` 이 "적용 불가" 를 뜻한다 (0 이 아니다 — 0 은
         *   "한도가 0" 으로 읽힌다).
         **************************************************************/
        m_budget = nullptr;
        s_refab_budget = -1;
        if (m_pull_in) {
          throw ConfigurationError(
              "AllBankRefresh [P5-10]: pull_in = true but this DRAM model does not expose "
              "query_refresh_rate_multiplier(), so the Table 239 budget that bounds pull-in "
              "cannot be looked up. Pulling in refreshes without that bound would be "
              "unconstrained by spec. Use an LPDDR5X model, or leave pull_in off.");
        }
        return;
      }
      const RefreshBudget* b = find_refresh_budget(rate);
      if (!b) {
        throw ConfigurationError(
            "AllBankRefresh [P5-10]: refresh_rate_multiplier = {} has no row in Table 239 "
            "(params/refresh_budget.csv). The table covers MR4 OP[4:0] = 00001B..01111B, "
            "i.e. rate multipliers 0.125 / 0.1667 / 0.25 / 0.303 / 0.4 / 0.5 / 0.5882 / "
            "0.7692 / 1.0 / 1.4286 / 2.0 / 4.0 / 8.0 (our convention is the RATE multiplier "
            "= 1 / MR4 interval multiplier - see ERRATA E-7 (3b)). Refusing to fall back to "
            "the 1x row: that row has the LOOSEST budget (N=8), so a silent fallback would "
            "hide spec violations instead of reporting them.", rate);
      }
      if (!first && b != m_budget) {
        // 새 thermal phase — pulled-in 은 이어지지 않는다 (Table 239 NOTE 1)
        for (int r = 0; r < m_num_ranks; r++)
          if (m_offset[r] < 0) m_offset[r] = 0;
      }
      m_budget = b;
      s_refab_budget = b->max_pulled_or_postponed;
    }

    /*** [P5-10] 랭크가 **이미 전부 precharge** 됐는가 ***********************
     * pull-in 의 물리적으로 옳은 조건이다. REFab 은 랭크의 모든 bank 가 닫혀 있어야
     * 하므로, 이미 닫혀 있을 때 당기면 **아무것도 막지 않는다**. 열린 bank 가 있는데
     * 당기면 precharge 를 강요해 오히려 손해다.
     * ⚠ `query_bank_state` 를 쓴다 — `get_preq_command` 는 **부작용이 있다**
     *   (LPDDR5X 의 REFpb preq 가 stat 을 올린다. B-1 교차검증 PAIR-06).
     * ⚠ 미지원 장치는 -1 을 내므로 그때는 pull-in 을 하지 않는다 (보수적).
     ***********************************************************************/
    bool rank_all_precharged(int r) {
      if (m_bg_level < 0 || m_bank_level < 0) return false;
      const int n_bg = m_dram->get_level_size("bankgroup");
      const int n_bk = m_dram->get_level_size("bank");
      if (n_bg <= 0 || n_bk <= 0) return false;
      AddrVec_t a(m_dram_org_levels, -1);
      a[0] = m_ctrl->m_channel_id;
      a[1] = r;
      for (int bg = 0; bg < n_bg; bg++) {
        for (int bk = 0; bk < n_bk; bk++) {
          a[m_bg_level] = bg;
          a[m_bank_level] = bk;
          const int st = m_dram->query_bank_state(a);
          if (st != 0) return false;      // -1(미지원) 도 여기서 걸러진다
        }
      }
      return true;
    }

    /*** [P5-10] REFab 하나를 큐에 넣는다 (정규 발행과 pull-in 이 공유) ******/
    void enqueue_refab(int r) {
      std::vector<int> addr_vec(m_dram_org_levels, -1);
      addr_vec[0] = m_ctrl->m_channel_id;
      addr_vec[1] = r;
      Request req(addr_vec, m_ref_req_id);
      if (!m_ctrl->priority_send(req)) {
        throw std::runtime_error("Failed to send refresh!");
      }
      m_last_enq[r] = m_clk;
      if (m_reserve) {
        for (int b = 0; b < m_banks_per_rank; b++) {
          m_dram->notify("refresh_reserve",
              (uint64_t)((m_ctrl->m_channel_id * m_num_ranks + r) * m_banks_per_rank + b));
        }
        s_reserve_requests++;
      }
    }

    void note_offset(int r) {
      const int mag = m_offset[r] < 0 ? -m_offset[r] : m_offset[r];
      if (mag > s_refab_offset_extreme) s_refab_offset_extreme = mag;
      if (m_budget && mag > m_budget->max_pulled_or_postponed) s_refab_budget_violations++;
    }

    void tick() {
      m_clk++;

      /*** [P7-04] nREFI 가 **런타임에** 바뀔 수 있다 (열 되먹임 -> MR4 배수) ****
       * `setup()` 에서 캐시한 `m_nrefi` 를 그대로 쓰면 되먹임이 **조용한 no-op** 이
       * 된다. 장치가 타이밍을 바꿀 때 `m_timing_generation` 을 올리므로, tick 마다
       * 정수 비교 하나로 감지한다 (LUT 재조회는 바뀔 때만).
       *
       * ⚠ 아래 조건이 `==` 이므로 **다음 시점을 반드시 다시 잡아야 한다.**
       *   주기를 줄이면 `m_next_refresh_cycle` 이 이미 지난 값이 될 수 있고, 그러면
       *   `==` 가 영원히 성립하지 않아 refresh 가 **완전히 멈춘다** — 크래시가 아니라
       *   조용한 정지다. 새 주기로 현재 시각에서 다시 센다.
       ***********************************************************************/
      if (m_dram->m_timing_generation != m_seen_timing_gen) {
        m_seen_timing_gen = m_dram->m_timing_generation;
        const int prev = m_nrefi;
        m_nrefi = m_dram->m_timing_vals("nREFI");
        if (m_nrefi != prev) {
          m_next_refresh_cycle = m_clk + m_nrefi;
          s_nrefi_updates++;
        }
      }

      // [P5-10] 배수가 바뀌면 Table 239 행을 다시 찾는다 (NOTE 1 처리 포함).
      //   ⚠ 위 P7-04 블록이 `m_nrefi` 를 갱신할 때와 **같은 조건**에서 해야 한다 —
      //     따로 두면 배수는 바뀌었는데 예산은 옛 행을 쓰는 구간이 생긴다.
      if (m_budget_gen != m_seen_timing_gen) {
        m_budget_gen = m_seen_timing_gen;
        refresh_budget_lookup(false);
      }

      // 예산 기구가 적용 불가인 장치에서는 종전 동작 그대로 (원장 없음).
      if (!m_budget) {
        if (m_clk == m_next_refresh_cycle) {
          m_next_refresh_cycle += m_nrefi;
          for (int r = 0; r < m_num_ranks; r++) enqueue_refab(r);
        }
        return;
      }
      const int N = m_budget->max_pulled_or_postponed;

      if (m_clk == m_next_refresh_cycle) {
        m_next_refresh_cycle += m_nrefi;
        s_refab_windows += m_num_ranks;
        for (int r = 0; r < m_num_ranks; r++) {
          if (m_offset[r] < 0) {
            /*** 적립을 쓴다 — 이번 정규 창은 **발행하지 않는다** ************
             * 이것이 pull-in 의 실제 이득이다. 미리 내 둔 refresh 가 지금의 창을
             * 대신하므로, 바쁜 구간에서 REFab 이 트래픽을 막지 않는다.
             * ⚠ 여기서 `m_last_enq` 를 갱신하지 **않는다** — 소자가 본 마지막 REFab
             *   시각은 당겼을 때 이미 기록됐다. 갱신하면 간격 회계가 거짓이 된다.
             ***************************************************************/
            m_offset[r]++;
            s_refab_pullin_consumed++;
            note_offset(r);
            continue;
          }
          enqueue_refab(r);
          /*** 정규 발행. `priority_send` 는 큐에 넣는 것이고 소자가 **언제 발행하는지는
           * 스케줄러와 bank 상태가 정한다.** 그래서 이 원장은 "컨트롤러가 몇 개를 빚졌나"
           * 를 세고, "소자가 본 REFab 간격이 (N+1) x tREFIe 를 넘었나" 는 **장치 쪽이**
           * 자기 커맨드 스트림을 보고 센다 (LPDDR5X::refab_interval 검사).
           * ⚠ 매니저가 그 판정을 하면 안 되는 이유: 매니저는 **큐잉 시각만** 알고
           *   발행 시각을 모른다. 큐잉 간격은 설계상 정확히 nREFI 이므로 그것으로
           *   deadline 을 재면 **항상 통과하는 공허한 검사**가 된다.
           **************************************************************/
        }
      }

      /*** [P5-10] pull-in 기회 — 정규 창이 아닐 때 ***************************
       * 조건 셋을 모두 만족해야 당긴다:
       *   (1) 예산이 남았다            `m_offset[r] > -N`
       *   (2) 랭크가 **이미 전부 precharge** 됐다 — 당겨도 아무것도 막지 않는다
       *   (3) 마지막 큐잉으로부터 `pullin_min_gap` (기본 nRFCab) 이 지났다
       *       -> Table 239 의 'burst' 한도(16)를 구조적으로 넘지 않게 한다
       * ⚠ (2) 가 핵심이다. 열린 bank 가 있는데 당기면 precharge 를 강요해 손해다.
       *   그래서 이 정책은 **한가한 구간에만** 발동하고, 그것이 실제 컨트롤러가 하는 일이다.
       * ⚠ 기본 **꺼짐**이다. 켜면 성능이 바뀌므로 침묵의 기본값이 되면 안 된다
       *   (`die_arrangement` 가 한때 침묵의 byte_slice 였던 것과 같은 교훈).
       ***********************************************************************/
      if (m_pull_in && m_clk != m_next_refresh_cycle) {
        for (int r = 0; r < m_num_ranks; r++) {
          if (m_offset[r] <= -N) { s_refab_pullin_blocked++; continue; }   // ★ 한도
          if (m_clk - m_last_enq[r] < (Clk_t)m_pullin_min_gap) continue;
          // 아래는 **정상 상태**이므로 세지 않는다 (매 사이클 발생 -> 잡음).
          if (!rank_all_precharged(r)) continue;
          enqueue_refab(r);
          m_offset[r]--;
          s_refab_pulled_in++;
          note_offset(r);
        }
      }

      // 회계 항등식용: 매 tick 갱신해 두면 종료 시점 값이 남는다.
      {
        int sum = 0;
        for (int r = 0; r < m_num_ranks; r++) sum += m_offset[r];
        s_refab_offset_final = sum;
      }

      // 빚이 남은 상태로 창을 넘긴 랭크를 센다 (postpone 의 관측 지표).
      //   ⚠ all-bank 에서는 `priority_send` 가 실패하지 않으므로 `m_offset` 이 양수가
      //     되는 경로는 현재 **없다.** 이 카운터가 0 인 것은 "미루지 않았다" 가 아니라
      //     **"이 매니저에는 미루는 경로가 없다"** 는 뜻이다 — 그것을 stat 이름과
      //     이 주석이 말한다. per-bank 쪽은 `service()` 가 실패할 수 있어 다르다.
      if (m_clk == m_next_refresh_cycle - m_nrefi) {
        for (int r = 0; r < m_num_ranks; r++)
          if (m_offset[r] > 0) s_refab_postponed++;
      }
    };

};

}       // namespace Ramulator
