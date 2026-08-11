#include <set>
#include <cmath>

#include "dram/dram.h"
#include "dram/lambdas.h"

namespace Ramulator {

class LPDDR5X : public IDRAM, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IDRAM, LPDDR5X, "LPDDR5X", "LPDDR5X/SOCAMM Device Model")

  public:
    // [P2-03] org_presets 는 params/org.csv 에서 생성된다.
    //   재생성: python3 scripts/gen_presets.py   /  동기화 검사: --check (V-06)
    #include "LPDDR5X_presets.inc"

    /**********************************************************************
     * [P1-15] 타이밍 스펙을 **ns 기준**으로 보관하고 CK 값은 전부 파생한다.
     *
     * 왜 구조를 바꾸는가 (교차 검증 F1, CRITICAL):
     *   이전 구조는 preset 을 CK 사이클로 보관했다. 그러면 wck_ck_ratio 가 바뀔 때
     *   tCK 는 변하는데 사이클 수는 그대로여서 **코어 배열이 2배 빨라지는** 물리적
     *   불가능이 조용히 발생한다 (2:1 preset 에서 tRCD 9.4 ns, tRAS 21.25 ns).
     *   ns 로 보관하고 tCK 확정 후 JEDEC_rounding 하면 이 결함 자체가 성립 불가능하다.
     *   [PLAN] §4.3 이 원래 요구한 구조이기도 하다.
     *
     * 출처: JESD209-5C (SK hynix H58G56CK8BX146 LPDDR5X Spec 이 표 번호 재현)
     *   T381  Core AC timing (max(ns, nCK) 형태)
     *   T396  LPDDR5X 전용 tRRD / tFAW  ← LPDDR5 와 다르다
     *   T225/T229  RL / WL speed bin
     *   T339  BL/n, BL/n_min, BL/n_max
     *   T240  refresh / RFM
     *********************************************************************/

    // max(ns, nCK) 형태의 코어 AC 타이밍. `[DS]` 표기가 없는 것은 본문 주석 참조.
    struct CoreAC { float ns; int nck_floor; };

    inline static const std::vector<std::pair<std::string, CoreAC>> core_ac_ns = {
      {"nRCD",  {18.00f, 2}},   // [DS] T381 max(18ns, 2nCK)
      {"nRPpb", {18.00f, 2}},   // [DS] T381
      {"nRPab", {21.00f, 2}},   // [DS] T381
      {"nRAS",  {42.00f, 3}},   // [DS] T381 (tRAS max = min(9*tREFI*rate, 70.2us) 는 미모델)
      {"nWR",   {34.00f, 3}},   // [DS] T381
      {"nRRD",  { 3.75f, 2}},   // [DS] T396 LPDDR5X BG/16B.  LPDDR5 는 5.00ns, 8B mode 는 10.00ns
      {"nFAW",  {15.00f, 0}},   // [DS] T396 LPDDR5X BG/16B.  LPDDR5 는 20.00ns, 8B mode 는 40.00ns
      {"nWTRS", { 6.25f, 4}},   // [DS] T381
      {"nWTRL", {12.00f, 4}},   // [DS] T381
      {"nRBTP", { 5.00f, 0}},   // [DS] max(7.5ns,2nCK)-2nCK @4:1. RD->PRE = nBL_min + nRBTP
      {"nPPD",  { 0.00f, 2}},   // [DS] T381 tPPD = 2 nCK (ns 하한 없음)
      {"nCS",   { 0.00f, 2}},   // [EST] JEDEC 파라미터가 아니다. rank 전환은 tWCK2CK_rank2rank
                                //       (0-650ps) 뿐이고 2 nCK 는 gem5 도 "default" 라 부르는 관례.
                                //       실제로는 rank-to-rank read 갭이 훨씬 크다 (교차검증 A-8) -> P6
    };

    /**********************************************************************
     * RL / WL speed bin — [DS] T225/T229, RL Set 0 / WL Set A, Link ECC off.
     *
     * **bin 키는 데이터율이 아니라 CK 주파수다.** RL/WL 은 CK 사이클로 규정되고
     * 절대 시간으로는 거의 일정하므로(RL 21.25-21.82 ns, WL 11.25-12.00 ns),
     * 사이클 수는 CK 주파수만으로 결정된다.
     *
     * 이렇게 하면 WCK:CK 비율이 자동으로 처리된다 — 3200 Mb/s @2:1 은
     * CK 800 MHz 로 6400 Mb/s @4:1 과 **같은 행**이다. 데이터율로 색인하면
     * 16B mode 의 legal 범위(<=3200, 확장 4267)가 [DS] 표(4800-8533)와
     * 겹치지 않아 16B mode 를 아예 모델링할 수 없었다.
     *
     * bin 규약: lo < CK <= hi  (JEDEC 의 `>` / `<=`). 단위 kHz.
     * CK_kHz = rate * 1000 / (2 * wck_ck_ratio)
     *********************************************************************/
    struct SpeedBin { int ck_lo_kHz, ck_hi_kHz, RL, WL; bool is_ds; const char* src; };

    inline static const std::vector<SpeedBin> speed_bins = {
      // CK 하한/상한(kHz)                RL  WL  [DS]?  대응 (rate @ ratio)
      { 600'000,  687'500, 15,  8, true,  "T225/T229  4800<r<=5500 @4:1  (2400<r<=2750 @2:1)"},
      { 687'500,  750'000, 16,  9, true,  "T225/T229  5500<r<=6000 @4:1  (2750<r<=3000 @2:1)"},
      { 750'000,  800'000, 17,  9, true,  "T225/T229  6000<r<=6400 @4:1  (3000<r<=3200 @2:1)"},
      { 800'000,  937'500, 20, 11, true,  "T225/T229  6400<r<=7500 @4:1  (3200<r<=3750 @2:1)"},
      { 937'500, 1'067'000, 23, 12, true, "T225/T229  7500<r<=8533 @4:1  (3750<r<=4267 @2:1)"},
      // [EST] 9600 은 JEDEC 빈이 아니다 — JESD209-5C 의 MR2 인코딩은 8533 에서 끝나고
      //   9600 은 Micron 스피드그레이드(-020)로만 존재한다. RL/WL 이 ns 로 거의 일정한
      //   점을 이용한 외삽 (RL 21.4ns / 1200MHz = 25.7 -> 26, WL 11.5ns -> 13.8 -> 14).
      //   sweep 대상이며 X-01 확보 시 확정.
      {1'067'000, 1'200'000, 26, 14, false, "[EST] extrapolated (RL/WL ~constant in ns)"},
    };

    // 데이터율 + WCK:CK 비율 조합. 코어 타이밍은 위 표에서 파생되므로 여기엔 없다.
    struct SpeedPoint { int rate, wck_ck_ratio; };

    inline static const std::map<std::string, SpeedPoint> timing_presets = {
      // BG mode 는 WCK:CK 4:1 만 legal 하다 ([DS] T11: "2:1 / BG -> Not Supported",
      // 그리고 2:1 자체가 3200 Mb/s 이하로 제한). 따라서 4:1 preset 만 제공한다.
      {"LPDDR5X_6400_4to1", {6400, 4}},   // [DS] JEDEC 빈
      {"LPDDR5X_7500_4to1", {7500, 4}},   // [DS] JEDEC 빈
      {"LPDDR5X_8533_4to1", {8533, 4}},   // [DS] JEDEC 빈 (JESD209-5C 최대)
      {"LPDDR5X_9600_4to1", {9600, 4}},   // [EST] Micron 스피드그레이드 -020. RL/WL 외삽
    };


  /************************************************
   *                Organization
   ***********************************************/
    // [P1-08/D5] LPDDR5X 채널은 x16 디바이스 1개 폭이고 native burst 는 BL16 이다.
    //   prefetch = native_BL = 16,  channel_width = dq = 16  ->  tx = 16 x 16/8 = 32 B
    //   column 주소 비트 = log2(1024) - log2(16) = 6 = C[5:0],  채널당 page = 64 x 32 B = 2048 B
    // 수리 전(prefetch 8 / channel_width 32)은 tx 는 우연히 32 B 로 맞았으나
    // 채널당 page 가 4096 B 로 모델링되어 row-hit 율이 왜곡되었다.
    // const 를 뗀 이유: P2 의 8B mode 에서 32 로 바뀐다 (BL32, page 4096 B).
    int m_internal_prefetch_size = 16;

    // native burst length. BL16 이 default 이고 BL32 는 RD32/WR32 로 커맨드 선택 가능하다
    // ([DS-A] features: "Command-selectable burst lengths (BL = 16 or 32) in bank group or
    //  16-bank modes"). 현재 모델은 BL16 만 구현한다 — BG mode + BL32 는 4:1 에서
    // 8 tWCK 인터리브 갭이 있어 BL/n_min 이 6 tCK 가 되므로 별도 테이블이 필요하다.
    int m_native_BL = 16;

    /**********************************************************************
     * [P2] Bank mode
     *   LPDDR5X 는 BG mode 와 16B mode 만 갖는다. **8B mode 는 없다** —
     *   [DS] §2.2.3: "the contents of this standard related to 8B Mode apply only to
     *   LPDDR5 SDRAM and do not apply to LPDDR5X SDRAM", MR3 NOTE 7 도 동일.
     *   bankgroup 개수로 판별한다 (BG mode = 4 BG x 4 bank, 16B mode = 1 x 16 bank).
     *********************************************************************/
    enum class BankMode { BG, B16 };
    BankMode m_bank_mode = BankMode::BG;

    // RL/WL 을 [EST] 빈에서 가져왔는지. 결과에 라벨을 남기기 위한 플래그.
    bool m_est_speed_bin = false;

    static constexpr std::string_view bank_mode_name(BankMode m) {
      return (m == BankMode::BG) ? "BG" : "16B";
    }

    inline static constexpr ImplDef m_levels = {
      "channel", "rank", "bankgroup", "bank", "row", "column",    
    };


  /************************************************
   *             Requests & Commands
   ***********************************************/
    inline static constexpr ImplDef m_commands = {
      "ACT-1",  "ACT-2",
      "PRE",    "PREA",
      "CASRD",  "CASWR",   // WCK2CK Sync
      "RD16",   "WR16",   "RD16A",   "WR16A",
      "REFab",  "REFpb",
      "RFMab",  "RFMpb",
    };

    inline static const ImplLUT m_command_scopes = LUT (
      m_commands, m_levels, {
        {"ACT-1", "row"},    {"ACT-2",  "row"},
        {"PRE",   "bank"},   {"PREA",   "rank"},
        {"CASRD", "rank"},   {"CASWR",  "rank"},
        {"RD16",  "column"}, {"WR16",   "column"}, {"RD16A", "column"}, {"WR16A", "column"},
        {"REFab", "rank"},   {"REFpb",  "rank"},
        {"RFMab", "rank"},   {"RFMpb",  "rank"},
      }
    );

    inline static const ImplLUT m_command_meta = LUT<DRAMCommandMeta> (
      m_commands, {
                // open?   close?   access?  refresh?
        {"ACT-1",  {false,  false,   false,   false}},
        {"ACT-2",  {true,   false,   false,   false}},
        {"PRE",    {false,  true,    false,   false}},
        {"PREA",   {false,  true,    false,   false}},
        {"CASRD",  {false,  false,   false,   false}},
        {"CASWR",  {false,  false,   false,   false}},
        {"RD16",   {false,  false,   true,    false}},
        {"WR16",   {false,  false,   true,    false}},
        {"RD16A",  {false,  true,    true,    false}},
        {"WR16A",  {false,  true,    true,    false}},
        {"REFab",  {false,  false,   false,   true }},
        {"REFpb",  {false,  false,   false,   true }},
        {"RFMab",  {false,  false,   false,   true }},
        {"RFMpb",  {false,  false,   false,   true }},
      }
    );

    // [P2/F9] open-row / close-row 추가 — 없으면 `ClosedRowPolicy` 가
    //   m_requests("close-row") 에서 std::out_of_range 로 abort 한다
    //   (basic_rowpolicies.cpp). RD16A/WR16A 도 아무도 생성하지 않아 도달 불가였다.
    // [P2] rfm / per-bank-rfm 추가 — RFMManager / raa_manager 가 요구한다 (P5).
    inline static constexpr ImplDef m_requests = {
      "read16", "write16",
      "all-bank-refresh", "per-bank-refresh",
      "rfm", "per-bank-rfm",
      "open-row", "close-row"
    };

    inline static const ImplLUT m_request_translations = LUT (
      m_requests, m_commands, {
        {"read16", "RD16"}, {"write16", "WR16"},
        {"all-bank-refresh", "REFab"}, {"per-bank-refresh", "REFpb"},
        {"rfm", "RFMab"}, {"per-bank-rfm", "RFMpb"},
        {"open-row", "ACT-1"}, {"close-row", "PRE"},
      }
    );

   
  /************************************************
   *                   Timing
   ***********************************************/
    inline static constexpr ImplDef m_timings = {
      "rate", "wck_ck_ratio",
      // 데이터 버스 / 커맨드 간격.  [DS] T339
      //   nBL_min : DQ 버스 점유 (BL/n_min)          — 폐합 항등식의 분모
      //   nBL_max : same-BG array column cycle time (BL/n_max) — WR->RD 등에 쓰임
      "nBL_min", "nBL_max",
      "nCCD_S", "nCCD_L",
      // 코어 AC
      "nCL", "nCWL", "nRCD", "nRPab", "nRPpb", "nRAS", "nRC", "nRCab", "nWR", "nRBTP",
      "nRRD", "nWTRS", "nWTRL", "nFAW", "nPPD", "nCS",
      // refresh
      "nRFCab", "nRFCpb", "nREFI", "nREFIpb",
      "nRFMab", "nRFMpb",
      "nPBR2PBR", "nPBR2ACT",
      // 클럭
      "tWCK_ps", "tCK_ps"
    };

    // 사용자 오버라이드를 금지하는 파생 파라미터.
    // ns 기준 스펙에서 tCK 로 파생되므로 손으로 바꾸면 물리 정합성이 깨진다.
    // 조정하려면 rate / wck_ck_ratio 를 바꾸거나 core_ac_ns 를 고쳐야 한다.
    inline static const std::set<std::string> m_derived_timings = {
      "rate", "wck_ck_ratio",
      "nBL_min", "nBL_max", "nCCD_S", "nCCD_L",
      "nCL", "nCWL", "nRC", "nRCab", "nRBTP",
      "tWCK_ps", "tCK_ps"
    };


  /************************************************
   *                 Node States
   ***********************************************/
    inline static constexpr ImplDef m_states = {
    //    ACT-1       ACT-2
       "Pre-Opened", "Opened", "Closed", "PowerUp", "N/A", "Refreshing"
    };

    inline static const ImplLUT m_init_states = LUT (
      m_levels, m_states, {
        {"channel",   "N/A"}, 
        {"rank",      "PowerUp"},
        {"bankgroup", "N/A"},
        {"bank",      "Closed"},
        {"row",       "Closed"},
        {"column",    "N/A"},
      }
    );

  public:
    struct Node : public DRAMNodeBase<LPDDR5X> {
      Clk_t m_final_synced_cycle = -1; // Extra CAS Sync command needed for RD/WR after this cycle

      Node(LPDDR5X* dram, Node* parent, int level, int id) : DRAMNodeBase<LPDDR5X>(dram, parent, level, id) {};
    };
    std::vector<Node*> m_channels;
    
    FuncMatrix<ActionFunc_t<Node>>  m_actions;
    FuncMatrix<PreqFunc_t<Node>>    m_preqs;
    FuncMatrix<RowhitFunc_t<Node>>  m_rowhits;
    FuncMatrix<RowopenFunc_t<Node>> m_rowopens;
    FuncMatrix<PowerFunc_t<Node>>   m_powers;   // [P1-10] 배선. 내용은 P4-08.


  public:
    void tick() override {
      m_clk++;

      // [P1-10] 지연 상태 전이 처리 (DDR5.cpp:198-209 패턴).
      // 현재 등록되는 future action 은 없다. P4-07 에서 REFab_end / REFpb_end /
      // RFMab_end / RFMpb_end 를 추가해 refresh 구간을 전력 적분에서 분리한다.
      for (int i = m_future_actions.size() - 1; i >= 0; i--) {
        auto& future_action = m_future_actions[i];
        if (future_action.clk == m_clk) {
          handle_future_action(future_action.cmd, future_action.addr_vec);
          m_future_actions.erase(m_future_actions.begin() + i);
        }
      }
    };

    void init() override {
      RAMULATOR_DECLARE_SPECS();
      set_organization();
      set_timing_vals();

      set_actions();
      set_preqs();
      set_rowhits();
      set_rowopens();
      set_powers();

      create_nodes();
    };

    void issue_command(int command, const AddrVec_t& addr_vec) override {
      int channel_id = addr_vec[m_levels["channel"]];
      m_channels[channel_id]->update_timing(command, addr_vec, m_clk);
      m_channels[channel_id]->update_powers(command, addr_vec, m_clk);   // [P1-10] 배선
      m_channels[channel_id]->update_states(command, addr_vec, m_clk);

      check_future_action(command, addr_vec);
    };

    // [P1-10] 배선만. 실제 커맨드 등록은 P4-07.
    void check_future_action(int /*command*/, const AddrVec_t& /*addr_vec*/) {
      // P4-07: REFab -> {REFab_end, clk + nRFCab - 1} 등을 m_future_actions 에 push
    };

    void handle_future_action(int /*command*/, const AddrVec_t& /*addr_vec*/) {
      // P4-07: update_powers/update_states 로 *_end 커맨드를 전달
    };

    int get_preq_command(int command, const AddrVec_t& addr_vec) override {
      int channel_id = addr_vec[m_levels["channel"]];
      return m_channels[channel_id]->get_preq_command(command, addr_vec, m_clk);
    };

    bool check_ready(int command, const AddrVec_t& addr_vec) override {
      int channel_id = addr_vec[m_levels["channel"]];
      return m_channels[channel_id]->check_ready(command, addr_vec, m_clk);
    };

    bool check_rowbuffer_hit(int command, const AddrVec_t& addr_vec) override {
      int channel_id = addr_vec[m_levels["channel"]];
      return m_channels[channel_id]->check_rowbuffer_hit(command, addr_vec, m_clk);
    };
    
    bool check_node_open(int command, const AddrVec_t& addr_vec) override {
      int channel_id = addr_vec[m_levels["channel"]];
      return m_channels[channel_id]->check_node_open(command, addr_vec, m_clk);
    };

  private:
    void set_organization() {
      // Channel width — [P1-08/D5] LPDDR5X 채널은 x16. 기본값 32 -> 16.
      // check_invariants() 의 I5 가 channel_width == dq 를 강제한다.
      m_channel_width = param_group("org").param<int>("channel_width").default_val(16);

      // Organization
      m_organization.count.resize(m_levels.size(), -1);

      // Load organization preset if provided
      if (auto preset_name = param_group("org").param<std::string>("preset").optional()) {
        if (org_presets.count(*preset_name) > 0) {
          m_organization = org_presets.at(*preset_name);
        } else {
          throw ConfigurationError("Unrecognized organization preset \"{}\" in {}!", *preset_name, get_name());
        }
      }

      // Override the preset with any provided settings
      if (auto dq = param_group("org").param<int>("dq").optional()) {
        m_organization.dq = *dq;
      }

      for (int i = 0; i < m_levels.size(); i++){
        auto level_name = m_levels(i);
        if (auto sz = param_group("org").param<int>(level_name).optional()) {
          m_organization.count[i] = *sz;
        }
      }

      if (auto density = param_group("org").param<int>("density").optional()) {
        m_organization.density = *density;
      }

      // Sanity check: is the calculated chip density the same as the provided one?
      size_t _density = size_t(m_organization.count[m_levels["bankgroup"]]) *
                        size_t(m_organization.count[m_levels["bank"]]) *
                        size_t(m_organization.count[m_levels["row"]]) *
                        size_t(m_organization.count[m_levels["column"]]) *
                        size_t(m_organization.dq);
      _density >>= 20;
      if (m_organization.density != _density) {
        throw ConfigurationError(
            "Calculated {} chip density {} Mb does not equal the provided density {} Mb!", 
            get_name(),
            _density, 
            m_organization.density
        );
      }

      /********************************************************************
       * [P2] bank mode 판별 + 구조 검증
       *   [DS] Table 4/6/10 — 전 밀도 공통으로 총 bank 수는 16 이다.
       *     BG mode : 4 BG x 4 bank
       *     16B mode: 1 x 16 bank
       *******************************************************************/
      const int n_bg   = m_organization.count[m_levels["bankgroup"]];
      const int n_bank = m_organization.count[m_levels["bank"]];
      if (n_bg == 4 && n_bank == 4) {
        m_bank_mode = BankMode::BG;
      } else if (n_bg == 1 && n_bank == 16) {
        m_bank_mode = BankMode::B16;
      } else {
        throw ConfigurationError(
            "{}: unsupported bank organization bankgroup={} bank={} (total {}). "
            "LPDDR5X supports BG mode (4 BG x 4 bank) and 16B mode (1 x 16 bank) only. "
            "8B mode does not exist in LPDDR5X ([DS] JESD209-5C section 2.2.3).",
            get_name(), n_bg, n_bank, n_bg * n_bank);
      }

      // [P2/D-10b] rank 상한은 4 다. JESD328 SOCAMM2 Raw Card A Annex 가
      //   "x32 LPDDR5/5X DRAM up to 4 Rank" 를 규정한다.
      //   CS0/CS1 만 노출하는 2-rank 제한은 Micron **컴포넌트 패키지** 속성이고
      //   모듈/프로토콜 제약이 아니다 ([REF] §6.1 이 이를 한 계층 위에 적용했다).
      const int n_rank = m_organization.count[m_levels["rank"]];
      if (n_rank < 1 || n_rank > 4) {
        throw ConfigurationError(
            "{}: rank count {} out of range (1-4). JESD328 SOCAMM2 Raw Card A allows "
            "up to 4 ranks; a single Micron component package exposes only CS0/CS1 (2 ranks).",
            get_name(), n_rank);
      }
    };

    void set_timing_vals() {
      m_timing_vals.resize(m_timings.size(), -1);

      // Load timing preset if provided
      bool preset_provided = false;
      if (auto preset_name = param_group("timing").param<std::string>("preset").optional()) {
        auto it = timing_presets.find(*preset_name);
        if (it != timing_presets.end()) {
          m_timing_vals("rate")          = it->second.rate;
          m_timing_vals("wck_ck_ratio")  = it->second.wck_ck_ratio;
          preset_provided = true;
        } else {
          throw ConfigurationError("Unrecognized timing preset \"{}\" in {}!", *preset_name, get_name());
        }
      }

      // Check for rate (in MT/s)
      if (auto dq = param_group("timing").param<int>("rate").optional()) {
        if (preset_provided) {
          throw ConfigurationError("Cannot change the transfer rate of {} when using a speed preset !", get_name());
        }
        m_timing_vals("rate") = *dq;
      }

      /**********************************************************************
       * [P1-05] WCK:CK 비율
       *   LPDDR5/5X 는 커맨드 클럭(CK)과 데이터 클럭(WCK)이 분리되어 있고
       *   비율은 4:1 또는 2:1 이다 (MR18 OP[7], 1비트이므로 다른 값은 구조적으로 불가).
       *   이 비율이 tCK 와 nBL_min 을 동시에 결정한다.
       *
       * [P1-15/F1] rate 와 동일하게 **preset 사용 시 오버라이드를 금지**한다.
       *   금지 이전에는 `-p timing.wck_ck_ratio=2` 로 4:1 preset 의 tCK 만 절반이 되어
       *   코어 배열이 2배 빨라지는 물리적 불가능 상태에 도달할 수 있었다.
       *   (ns 기준 스펙으로 바꾼 지금은 코어 타이밍이 따라오지만, 아래 legality
       *    검사를 우회하는 경로가 되므로 여전히 막는다.)
       *********************************************************************/
      if (auto r = param_group("timing").param<int>("wck_ck_ratio").optional()) {
        if (preset_provided) {
          throw ConfigurationError(
              "{}: cannot override wck_ck_ratio when using a speed preset. "
              "Choose a preset with the desired ratio instead.", get_name());
        }
        m_timing_vals("wck_ck_ratio") = *r;
      }
      const int wck_ck_ratio = m_timing_vals("wck_ck_ratio");
      const int rate         = m_timing_vals("rate");
      if (wck_ck_ratio != 2 && wck_ck_ratio != 4) {
        throw ConfigurationError(
            "{}: wck_ck_ratio must be 2 or 4 (got {}). "
            "LPDDR5/5X supports only WCK:CK = 4:1 or 2:1 (MR18 OP[7] is a single bit).",
            get_name(), wck_ck_ratio);
      }

      /**********************************************************************
       * [P1-15] (rate, ratio, bank mode) 조합 legality — [DS] T11 / T195
       *
       *   | DVFSC | ratio | banks |  max rate |
       *   |-------|-------|-------|-----------|
       *   | off   |  4:1  |  BG   |   6400+   |
       *   | off   |  4:1  |  8B   |   6400+   |
       *   | off   |  4:1  |  16B  |   3200    |
       *   | off   |  2:1  |  BG   | NOT SUPPORTED  <- 어떤 속도에서도 불가
       *   | off   |  2:1  |  8B   |   3200    |
       *   | off   |  2:1  |  16B  |   3200    |
       *
       *   즉 2:1 은 3200 Mb/s 이하로 제한되고, BG mode 는 항상 4:1 을 요구한다.
       *   ([MU] 16B Extended Frequency 는 8533+ 등급 부품에서 4267 까지 허용하되
       *    2:1 전용 + link ECC off + DVFSC off + FSP 필수 — P2 에서 다룬다)
       *********************************************************************/
      const bool is_bg_mode = (m_bank_mode == BankMode::BG);

      // 16B extended frequency 옵션 — [DS-A] Table 9. 명시적으로 켜야 한다.
      const bool ext_16b = param_group("timing").param<bool>("extended_16b").default_val(false);
      // link ECC / DVFSC 는 P2 시점에는 플래그만 받는다 (기능은 후속 Phase).
      const bool link_ecc = param_group("org").param<bool>("link_ecc").default_val(false);
      const bool dvfsc    = param_group("org").param<bool>("dvfsc").default_val(false);

      if (wck_ck_ratio == 2) {
        if (is_bg_mode) {
          throw ConfigurationError(
              "{}: WCK:CK 2:1 is not supported in bank-group mode. "
              "[DS] JESD209-5C Table 11 lists '2:1 / BG' as Not Supported. Use 4:1.",
              get_name());
        }
        const int max_2to1 = ext_16b ? 4267 : 3200;
        if (rate > max_2to1) {
          throw ConfigurationError(
              "{}: WCK:CK 2:1 is limited to <= {} Mb/s (got {}). "
              "[DS] Table 195: the 2:1 MR2 encoding stops at 3200; Micron's extended 16B "
              "mode reaches 4267 only on 8533-or-faster bins (set timing.extended_16b: true).",
              get_name(), max_2to1, rate);
        }
      }

      /**********************************************************************
       * [P2] 16B mode 제약 — [DS] §2.2.3 + [DS-A] Table 9
       *
       *   기준선: LPDDR5X 는 "BG Mode for more than 3200 Mbps, 16B Mode for equal or
       *           less than 3200 Mbps". 즉 16B 는 <= 3200.
       *   확장  : Micron extended 16B 는 **4267 까지**, 단 8533 이상 등급 부품에서만,
       *           그리고 WCK:CK 2:1 전용 / link ECC off / DVFSC off / FSP 필수.
       *   기전  : 16B 는 WCK <= 1600 MHz 제한. 확장 시 2133 MHz (= 4267 MT/s).
       *   추가  : 16B + DVFSC 는 1600 Mbps 상한 (MR3 NOTE 5).
       *
       *   -> 8533 / 9600 에서 16B mode 는 사용 불가. BG mode 강제.
       *********************************************************************/
      if (!is_bg_mode) {
        const int max_16b = ext_16b ? 4267 : 3200;
        if (rate > max_16b) {
          throw ConfigurationError(
              "{}: 16B mode is limited to <= {} Mb/s (got {}). "
              "[DS] JESD209-5C section 2.2.3: LPDDR5X uses BG mode above 3200 Mb/s. "
              "Micron's extended 16B mode reaches 4267 Mb/s but only on 8533-or-faster "
              "bins and only with WCK:CK 2:1, link ECC off, DVFSC off and FSP "
              "(set timing.extended_16b: true).",
              get_name(), max_16b, rate);
        }
        if (ext_16b) {
          if (wck_ck_ratio != 2) {
            throw ConfigurationError(
                "{}: extended 16B mode requires WCK:CK 2:1 (got {}:1). "
                "[DS-A] Table 9 note 1: '4:1 ratio not supported'.",
                get_name(), wck_ck_ratio);
          }
          if (link_ecc || dvfsc) {
            throw ConfigurationError(
                "{}: extended 16B mode requires link ECC and DVFSC disabled "
                "(link_ecc={}, dvfsc={}). [DS-A] Table 9 note 1.",
                get_name(), link_ecc, dvfsc);
          }
        }
        if (dvfsc && rate > 1600) {
          throw ConfigurationError(
              "{}: 16B mode with DVFSC enabled is limited to <= 1600 Mb/s (got {}). "
              "[DS] MR3 NOTE 5.", get_name(), rate);
        }
      }

      /**********************************************************************
       * [P1-06/D1] tCK 는 CK 주기다.
       *   기존 코드: tCK_ps = 1E6/(rate/2)  -> 이것은 tWCK 이며 tCK 가 아니다.
       *   그 결과 DRAM 클럭 도메인 전체(커맨드 발행률 포함)가 ratio 배 빨라져
       *   물리적으로 불가능한 대역폭이 나왔다 (측정값: 피크의 151.5 %).
       *   증거: validation/baseline_evidence/FINDINGS.md (D1/D2)
       *********************************************************************/
      //   tCK 는 rate 에서 직접 계산한다. tWCK 를 먼저 정수로 절삭한 뒤 곱하면
      //   오차가 누적된다 (6400/4:1 -> 312 x 4 = 1248 ps, 정확값은 1250 ps).
      // [P1-15/F11] 절삭 대신 반올림. 절삭은 항상 클럭을 빠르게 만들어 편향이 한쪽으로만
      //   쌓인다 (8533/2:1 에서 +0.164 %). 반올림하면 부호가 섞여 보수적으로 된다.
      const int tWCK_ps = (int)std::lround(2E6 / (double)rate);              // 보고/디버깅용
      const int tCK_ps  = (int)std::lround(2E6 * wck_ck_ratio / (double)rate);
      m_timing_vals("tWCK_ps") = tWCK_ps;
      m_timing_vals("tCK_ps")  = tCK_ps;

      /**********************************************************************
       * [P1-07/D2 + P1-15/F-nBLmax] 데이터 버스 / array 사이클을 분리한다.
       *
       *   [DS] T339 (BG mode, CKR 4:1, WCK > 1600 MHz, BL16):
       *     BL/n      (다른 BG 간 tCCD min) = 2 tCK
       *     BL/n_min  (DQ 버스 점유 시간)   = 2 tCK
       *     BL/n_max  (same-BG array column cycle time) = 4 tCK
       *
       *   nBL_min = BL / (2 x wck_ck_ratio)   (2 = DDR on WCK)
       *     4:1 -> BL16/8 = 2 CK,  2:1 -> BL16/4 = 4 CK.  데이터율과 무관.
       *     스펙의 `n` 이 곧 2 x ratio 다 (4:1 에서 n=8, 2:1 에서 n=4).
       *
       *   nBL_max = 2 x nBL_min  (BL16)  [DS 수치 일치]
       *     ⚠ BL16 에서만 2배다. BG mode + BL32 는 BL/n_max = 8 tCK = 4 x BL/n_min
       *       이고 BL/n_min 자체도 6 tCK (8 tWCK 인터리브 갭) 이다. P2 에서 BL32 를
       *       추가할 때는 (ratio, bank ORG, BL) 색인 테이블로 바꿔야 한다.
       *********************************************************************/
      if (m_native_BL % (2 * wck_ck_ratio) != 0) {
        throw ConfigurationError(
            "{}: native BL {} is not divisible by 2 x wck_ck_ratio ({})",
            get_name(), m_native_BL, 2 * wck_ck_ratio);
      }
      if (m_native_BL != 16) {
        throw ConfigurationError(
            "{}: only BL16 is implemented (got native BL {}). BL32 needs a "
            "(ratio, bank-ORG, BL) indexed BL/n table — see task P2.",
            get_name(), m_native_BL);
      }
      m_timing_vals("nBL_min") = m_native_BL / (2 * wck_ck_ratio);
      m_timing_vals("nBL_max") = 2 * m_timing_vals("nBL_min");

      /**********************************************************************
       * [P1-14 / 원래 P3-06] nCCD_S / nCCD_L 분리
       *   upstream 은 nCCD 단일값(4)을 rank 레벨과 bankgroup 레벨에 함께 걸었다.
       *   4:1 에서 nBL_min=2 이므로 rank 레벨 4 는 데이터버스를 절반만 쓰게 만든다.
       *
       *   [DS] Figure 109 NOTES (4Bank/4BG mode):
       *     "different bank groups can be issued every after tCCD_S(2 x tCK)"
       *     "different bank in same bank group ... after tCCD_L(4 x tCK)"
       *   → nCCD_S = BL/n_min, nCCD_L = BL/n_max. tCCD 는 순수 tCK 카운트이며
       *     DDR4/DDR5 와 달리 ns 하한이 없다.
       *********************************************************************/
      /**********************************************************************
       * [P2] tCCD 는 **bank mode 에 의존한다** — [DS] Table 306
       *
       *  | Bank ORG | 제약             | WCK       | BL/n (= tCCD min) | BL/n_max |
       *  |----------|------------------|-----------|-------------------|----------|
       *  | 16B      | Any Bank to Bank | <=1600MHz | BL/n_min (2 tCK)  | 2 tCK    |
       *  | BG       | Different BG     | >1600MHz  | BL/n_min (2 tCK)  | 4 tCK    |
       *  | BG       | Same BG          | >1600MHz  | BL/n_max (4 tCK)  | 4 tCK    |
       *
       * 즉 **16B mode 에는 tCCD_L 이 없다** — "Any Bank to Bank" 단일 값뿐이다.
       * BG mode 가 존재하는 이유는 tCCD 이득이 아니라, WCK > 1600 MHz 에서 array 가
       * 2 tCK 마다 사이클할 수 없어(BL/n_max 가 2->4 tCK 상승) bank group 인터리빙으로
       * 버스 속도를 유지하기 위한 것이다.
       * ([REF] §1.2 의 "BG mode 는 BLP 가 높아 DDR5 에 가깝다" 는 근거가 약하다 —
       *  BG mode 의 정당화는 "고속에서 유일하게 legal 한 모드" 다.)
       *********************************************************************/
      if (m_bank_mode == BankMode::B16) {
        m_timing_vals("nBL_max") = m_timing_vals("nBL_min");   // 16B: BL/n_max = BL/n_min
        m_timing_vals("nCCD_S")  = m_timing_vals("nBL_min");
        m_timing_vals("nCCD_L")  = m_timing_vals("nBL_min");   // tCCD_L 없음 -> 단일값
      } else {
        m_timing_vals("nCCD_S") = m_timing_vals("nBL_min");
        m_timing_vals("nCCD_L") = m_timing_vals("nBL_max");
      }

      /**********************************************************************
       * [P1-15] 코어 AC 타이밍을 ns 스펙에서 파생한다 (F1 근본 수리)
       *   각 항목은 max(ns, nCK floor). ns 를 tCK 로 양자화하므로 tCK 가 바뀌면
       *   사이클 수가 자동으로 따라간다 — preset 이 tCK 와 desync 될 수 없다.
       *********************************************************************/
      for (const auto& [name, ac] : core_ac_ns) {
        m_timing_vals(name) = std::max<int>(JEDEC_rounding(ac.ns, tCK_ps), ac.nck_floor);
      }

      /**********************************************************************
       * [P1-15] RL / WL 은 ns 파생이 아니라 speed bin 표에서 직접 온다 [DS] T225/T229
       *   bin 규약이 `lo < rate <= hi` 임을 지키는 것이 중요하다. 상속 preset 은
       *   6400 을 `6400 < r <= 7500` 행으로 잘못 읽어 nCL 20 / nCWL 11 을 썼다
       *   (정답 17 / 9). 읽기 지연이 30 ns 대신 26.25 ns 다.
       *********************************************************************/
      const int ck_kHz = (int)std::lround(rate * 1000.0 / (2.0 * wck_ck_ratio));
      const SpeedBin* bin = nullptr;
      for (const auto& b : speed_bins) {
        if (ck_kHz > b.ck_lo_kHz && ck_kHz <= b.ck_hi_kHz) { bin = &b; break; }
      }
      if (bin == nullptr) {
        throw ConfigurationError(
            "{}: no RL/WL speed bin covers CK = {:.2f} MHz (rate {} Mb/s at WCK:CK {}:1). "
            "Covered CK range is {:.0f} - {:.0f} MHz. [DS] JESD209-5C Table 225/229.",
            get_name(), ck_kHz / 1000.0, rate, wck_ck_ratio,
            speed_bins.front().ck_lo_kHz / 1000.0, speed_bins.back().ck_hi_kHz / 1000.0);
      }
      m_timing_vals("nCL")  = bin->RL;
      m_timing_vals("nCWL") = bin->WL;
      if (!bin->is_ds) {
        // [EST] 빈을 쓰는 구성은 결과 파일에 라벨이 남아야 한다 (check_labels.py).
        m_est_speed_bin = true;
      }

      /**********************************************************************
       * [P1-15/F12] rate 검증. 이전에는 dq_id / rate_id 를 계산해 놓고 쓰지 않아
       *   미지원 데이터율이 조용히 통과했다.
       *********************************************************************/
      if (m_organization.dq != 16) {
        throw ConfigurationError(
            "{}: only x16 devices are modeled (got x{}). An LPDDR5X channel is x16.",
            get_name(), m_organization.dq);
      }


      /**********************************************************************
       * Refresh — [DS] JESD209-5C Table 240 (단위 ns, BG/16B mode)
       *
       * [P1-15/C-4] 교차 검증 결과 **32 Gb 는 JEDEC 표에 실재한다** (380/190).
       *   P1 의 [EST] 외삽값 390/200 은 폐기하고 [DS] 값으로 교체했다.
       *   12 Gb / 24 Gb 도 표에 있으므로 함께 등록한다 (P2 의 밀도 sweep 대비).
       * [P1-15] tPBR2ACT 는 전 밀도 7.5 ns (이전 8 ns 는 +1 cycle 보수적 반올림).
       *   8B mode 에서는 10 ns — P2 에서 mode 분기.
       *********************************************************************/
      // [P1-15/★4] tRFMab / tRFMpb 를 함께 등록한다.
      //   tRFMpb > tRFCpb 다 (8Gb 170 vs 120, 12/16Gb 190 vs 140, 24/32Gb 260 vs 190).
      //   RFM 을 REFpb 비용으로 모델링하면 RFM 오버헤드를 약 40 % 과소계상한다.
      //   8 Gb 미만 밀도에는 RFM 자체가 정의되지 않는다 (-1 로 표시).
      // [P1-15/★3] JEDEC 은 밀도를 **쌍으로** 묶는다 (6/8 -> 210, 12/16 -> 280, 24/32 -> 380).
      //   따라서 16 Gb 값에 비율을 곱하는 외삽은 방법 자체가 틀렸다 (P1 의 390/200).
      struct RefreshSpec { int tRFCab_ns, tRFCpb_ns, tPBR2PBR_ns, tRFMab_ns, tRFMpb_ns; };
      static const std::map<int, RefreshSpec> refresh_by_density = {
        //  density_Mb   tRFCab tRFCpb tPBR2PBR  tRFMab tRFMpb      label
        {  2048, { 130,  60,  60,   -1,  -1}},   // [DS] T240  RFM 미정의
        {  3072, { 180,  90,  90,   -1,  -1}},   // [DS] T240
        {  4096, { 180,  90,  90,   -1,  -1}},   // [DS] T240
        {  6144, { 210, 120,  90,   -1,  -1}},   // [DS] T240
        {  8192, { 210, 120,  90,  210, 170}},   // [DS] T240
        { 12288, { 280, 140,  90,  280, 190}},   // [DS] T240   <- [REF] §2 와 일치
        { 16384, { 280, 140,  90,  280, 190}},   // [DS] T240
        { 24576, { 380, 190,  90,  380, 260}},   // [DS] T240
        { 32768, { 380, 190,  90,  380, 260}},   // [DS] T240   <- P1 의 [EST] 390/200 을 대체
      };
      constexpr float tPBR2ACT_ns = 7.5f;   // [DS] T240 (BG/16B). 8B mode 는 10 ns

      // [DS] T240: tREFW = 32 ms @1x, R = 8192 REFab/tREFW -> tREFI = 32ms/8192
      constexpr float tREFI_ns   = 3906.25f;
      constexpr float tREFIpb_ns = 3906.25f / 8.0f;   // [DS] 488 ns

      auto ref_it = refresh_by_density.find(m_organization.density);
      if (ref_it == refresh_by_density.end()) {
        // -1 반환 금지: 이전 구현은 배열 음수 인덱싱으로 조용히 UB 가 되었다 (D4).
        std::string supported;
        for (const auto& [d, _] : refresh_by_density) {
          supported += (supported.empty() ? "" : "/") + std::to_string(d);
        }
        throw ConfigurationError(
            "{}: unsupported chip density {} Mb (supported: {})",
            get_name(), m_organization.density, supported);
      }
      const auto& rs = ref_it->second;

      m_timing_vals("nRFCab")   = JEDEC_rounding(rs.tRFCab_ns,   tCK_ps);
      m_timing_vals("nRFCpb")   = JEDEC_rounding(rs.tRFCpb_ns,   tCK_ps);
      m_timing_vals("nPBR2PBR") = JEDEC_rounding(rs.tPBR2PBR_ns, tCK_ps);
      m_timing_vals("nPBR2ACT") = JEDEC_rounding(tPBR2ACT_ns,    tCK_ps);
      m_timing_vals("nREFI")    = JEDEC_rounding(tREFI_ns,       tCK_ps);
      m_timing_vals("nREFIpb")  = JEDEC_rounding(tREFIpb_ns,     tCK_ps);
      // RFM 이 정의되지 않는 저밀도에서는 REFab/REFpb 값으로 대체한다 (RFM 자체를
      // 발행하지 않으므로 무해하지만 -1 완전성 검사를 통과해야 한다).
      m_timing_vals("nRFMab") = (rs.tRFMab_ns > 0)
          ? JEDEC_rounding(rs.tRFMab_ns, tCK_ps) : m_timing_vals("nRFCab");
      m_timing_vals("nRFMpb") = (rs.tRFMpb_ns > 0)
          ? JEDEC_rounding(rs.tRFMpb_ns, tCK_ps) : m_timing_vals("nRFCpb");

      // Overwrite timing parameters with any user-provided value.
      // 파생 파라미터(m_derived_timings)는 오버라이드 금지 — 물리 정합성이 깨진다.
      for (int i = 0; i < m_timings.size(); i++) {
        auto timing_name = std::string(m_timings(i));
        if (m_derived_timings.count(timing_name)) {
          continue;
        }

        if (auto provided_timing = param_group("timing").param<int>(timing_name).optional()) {
          // Check if the user specifies in the number of cycles (e.g., nRCD)
          m_timing_vals(i) = *provided_timing;
        } else if (auto provided_timing = param_group("timing").param<float>(timing_name.replace(0, 1, "t")).optional()) {
          // Check if the user specifies in nanoseconds (e.g., tRCD)
          m_timing_vals(i) = JEDEC_rounding(*provided_timing, tCK_ps);
        }
      }

      /**********************************************************************
       * [P1-15/F4] 파생 파라미터 오버라이드 거부 — **ns 표기(tXXX)도 함께 막는다.**
       *   이전에는 `nXXX` 만 검사해서 `-p timing.tRC=200.0` 이 조용히 무시되었다.
       *   프레임워크가 비파생 파라미터에는 tXXX 를 정상 처리하므로, 사용자는
       *   당연히 tRC 도 먹힐 것으로 기대한다 — 무시는 함정이다.
       *********************************************************************/
      for (const auto& name : m_derived_timings) {
        if (name == "rate" || name == "wck_ck_ratio") continue;   // 위에서 명시적으로 처리됨
        bool given = param_group("timing").param<int>(name).optional().has_value();
        if (!given && name.size() > 1 && name[0] == 'n') {
          std::string t_name = "t" + name.substr(1);
          given = param_group("timing").param<float>(t_name).optional().has_value();
        }
        if (given) {
          throw ConfigurationError(
              "{}: timing '{}' is derived from the ns-based spec and cannot be overridden "
              "(neither the 'n' nor the 't' spelling). Change 'rate', or edit core_ac_ns / "
              "speed_bins in the device model.", get_name(), name);
        }
      }

      /**********************************************************************
       * [P1-11 + P1-15/C-7] nRC 파생 계산
       *   [DS] T381 원문: "tRC = tRAS + tRPab with all-bank precharge
       *                    / tRAS + tRPpb with per-bank precharge"
       *   → per-bank 경로는 nRC, all-bank 경로는 nRCab 를 쓴다. 이전에는 all-bank
       *     경로에도 nRC(per-bank) 를 써서 nRPab − nRPpb 만큼 낙관적이었다.
       *   오버라이드된 nRAS/nRPpb/nRPab 를 따라가도록 오버라이드 처리 뒤에 계산한다.
       *********************************************************************/
      m_timing_vals("nRC")   = m_timing_vals("nRAS") + m_timing_vals("nRPpb");
      m_timing_vals("nRCab") = m_timing_vals("nRAS") + m_timing_vals("nRPab");

      // Check if there is any uninitialized timings
      for (int i = 0; i < m_timing_vals.size(); i++) {
        if (m_timing_vals(i) == -1) {
          throw ConfigurationError("In \"{}\", timing {} is not specified!", get_name(), m_timings(i));
        }
      }

      // Set read latency  (RL + BL/n_min = 데이터의 마지막 beat 가 도착하는 시점)
      m_read_latency = m_timing_vals("nCL") + m_timing_vals("nBL_min");

      check_invariants();

      // Populate the timing constraints
      #define V(timing) (m_timing_vals(timing))
      populate_timingcons(this, {
          /*** Channel ***/
          // 데이터 버스 점유 — BL/n_min [DS] T339
          {.level = "channel", .preceding = {"RD16", "RD16A"}, .following = {"RD16", "RD16A"}, .latency = V("nBL_min")},
          {.level = "channel", .preceding = {"WR16", "WR16A"}, .following = {"WR16", "WR16A"}, .latency = V("nBL_min")},

          /*** Rank (= 다른 BankGroup 간) ***/
          // CAS <-> CAS : tCCD_S [DS] Figure 109
          {.level = "rank", .preceding = {"RD16", "RD16A"}, .following = {"RD16", "RD16A"}, .latency = V("nCCD_S")},
          {.level = "rank", .preceding = {"WR16", "WR16A"}, .following = {"WR16", "WR16A"}, .latency = V("nCCD_S")},
          /// RD -> WR : RL + BL/n_min + RU(tWCK2DQO/tCK) - WL
          ///   `+2` 는 tWCK2DQO 항의 프록시다 [EST] — JEDEC T347/T348 은 8개 MR 설정에
          ///   의존하는 식이므로 수치 확정 불가. sweep 대상.
          {.level = "rank", .preceding = {"RD16", "RD16A"}, .following = {"WR16", "WR16A"}, .latency = V("nCL") + V("nBL_min") + 2 - V("nCWL")},
          /// WR -> RD (다른 BG) : WL + BL/n_min + tWTR_S
          {.level = "rank", .preceding = {"WR16", "WR16A"}, .following = {"RD16", "RD16A"}, .latency = V("nCWL") + V("nBL_min") + V("nWTRS")},
          /// sibling rank 간 CAS — nCS 는 JEDEC 파라미터가 아니라 모델링 관례 [EST].
          ///   실제 LPDDR5 는 rank1 의 WCK2CK sync 를 rank0 버스트 완료 후에야 시작할 수
          ///   있어 (tWCKPST + tWCKPRE) 훨씬 큰 갭이 생긴다 [DS] §7.2.1.6.
          ///   WS_FAST + WCK Always On 가정이 아니면 낙관적 — P6 에서 다룰 것.
          {.level = "rank", .preceding = {"RD16", "RD16A"}, .following = {"RD16", "RD16A", "WR16", "WR16A"}, .latency = V("nBL_min") + V("nCS"), .is_sibling = true},
          {.level = "rank", .preceding = {"WR16", "WR16A"}, .following = {"RD16", "RD16A"}, .latency = V("nCL")  + V("nBL_min") + V("nCS") - V("nCWL"), .is_sibling = true},
          /// CAS <-> PREA
          ///   RD -> PRE = BL/n_min + RU(tRBTP/tCK)  [DS] T221/T340/§7.4.4
          ///   (tRBTP 는 READ *burst end* 기준이므로 BL/n_min 을 더해야 한다)
          {.level = "rank", .preceding = {"RD16"}, .following = {"PREA"}, .latency = V("nBL_min") + V("nRBTP")},
          ///   WR -> PRE = WL + BL/n_min + 1 + RU(tWR/tCK)  [DS] T340  (`+1` 누락 수정)
          {.level = "rank", .preceding = {"WR16"}, .following = {"PREA"}, .latency = V("nCWL") + V("nBL_min") + 1 + V("nWR")},
          /// PRE <-> PRE : tPPD [DS] T381 (이전에는 nPPD 가 선언만 되고 미사용이었다)
          {.level = "rank", .preceding = {"PRE", "PREA"}, .following = {"PRE", "PREA"}, .latency = V("nPPD")},
          /// RAS <-> RAS
          {.level = "rank", .preceding = {"ACT-1"}, .following = {"ACT-1"}, .latency = V("nRRD")},
          {.level = "rank", .preceding = {"ACT-1"}, .following = {"ACT-1"}, .latency = V("nFAW"), .window = 4},
          {.level = "rank", .preceding = {"ACT-1"}, .following = {"PREA"}, .latency = V("nRAS")},
          {.level = "rank", .preceding = {"PREA"}, .following = {"ACT-1"}, .latency = V("nRPab")},
          /// RAS <-> REF  — all-bank 경로는 nRCab (= nRAS + nRPab) [DS] T381
          {.level = "rank", .preceding = {"ACT-1"}, .following = {"REFab"}, .latency = V("nRCab")},
          {.level = "rank", .preceding = {"PRE"}, .following = {"REFab"}, .latency = V("nRPpb")},
          {.level = "rank", .preceding = {"PREA"}, .following = {"REFab"}, .latency = V("nRPab")},
          {.level = "rank", .preceding = {"RD16A"}, .following = {"REFab"}, .latency = V("nBL_min") + V("nRBTP") + V("nRPpb")},
          {.level = "rank", .preceding = {"WR16A"}, .following = {"REFab"}, .latency = V("nCWL") + V("nBL_min") + 1 + V("nWR") + V("nRPpb")},
          {.level = "rank", .preceding = {"REFab"}, .following = {"REFab", "ACT-1", "REFpb"}, .latency = V("nRFCab")},
          /// per-bank refresh — [P1-15/F6] 방향 수정: tpbR2act 는 **REFpb -> ACT** 다.
          ///   이전 코드는 {preceding: ACT-1, following: REFpb} 로 반대였다
          ///   (upstream issue #28 과 동일 결함).
          {.level = "rank", .preceding = {"REFpb"}, .following = {"ACT-1"}, .latency = V("nPBR2ACT")},
          {.level = "rank", .preceding = {"REFpb"}, .following = {"REFpb"}, .latency = V("nPBR2PBR")},

          /*** Same Bank Group ***/
          // CAS <-> CAS : tCCD_L = BL/n_max [DS] Figure 109
          {.level = "bankgroup", .preceding = {"RD16", "RD16A"}, .following = {"RD16", "RD16A"}, .latency = V("nCCD_L")},
          {.level = "bankgroup", .preceding = {"WR16", "WR16A"}, .following = {"WR16", "WR16A"}, .latency = V("nCCD_L")},
          /// WR -> RD (같은 BG) : WL + **BL/n_max** + tWTR_L  [DS] T340
          ///   same-BG 는 array column cycle time 이 지배하므로 BL/n_max 를 쓴다.
          ///   이전에는 단일 nBL16 뿐이어서 이 지점이 낙관적이었다.
          {.level = "bankgroup", .preceding = {"WR16", "WR16A"}, .following = {"RD16", "RD16A"}, .latency = V("nCWL") + V("nBL_max") + V("nWTRL")},
          /// RAS <-> RAS
          {.level = "bankgroup", .preceding = {"ACT-1"}, .following = {"ACT-1"}, .latency = V("nRRD")},

          /*** Bank ***/
          {.level = "bank", .preceding = {"ACT-1"}, .following = {"ACT-1"}, .latency = V("nRC")},
          {.level = "bank", .preceding = {"ACT-1"}, .following = {"RD16", "RD16A", "WR16", "WR16A"}, .latency = V("nRCD")},
          {.level = "bank", .preceding = {"ACT-1"}, .following = {"PRE"}, .latency = V("nRAS")},
          {.level = "bank", .preceding = {"PRE"}, .following = {"ACT-1"}, .latency = V("nRPpb")},
          {.level = "bank", .preceding = {"RD16"},  .following = {"PRE"}, .latency = V("nBL_min") + V("nRBTP")},
          {.level = "bank", .preceding = {"WR16"},  .following = {"PRE"}, .latency = V("nCWL") + V("nBL_min") + 1 + V("nWR")},
          {.level = "bank", .preceding = {"RD16A"}, .following = {"ACT-1"}, .latency = V("nBL_min") + V("nRBTP") + V("nRPpb")},
          {.level = "bank", .preceding = {"WR16A"}, .following = {"ACT-1"}, .latency = V("nCWL") + V("nBL_min") + 1 + V("nWR") + V("nRPpb")},
          /// [P1-15/F6] REFpb 가 대상 bank 를 실제로 블로킹하도록 nRFCpb 를 건다.
          ///   이전에는 nRFCpb 가 어떤 제약에도 쓰이지 않아 REFpb 직후 ACT 가 가능했다.
          {.level = "bank", .preceding = {"REFpb"}, .following = {"ACT-1", "RD16", "WR16", "REFpb"}, .latency = V("nRFCpb")},
        }
      );
      #undef V

    };

    /**********************************************************************
     * [P1-09] 폐합 항등식 검사 — 물리적으로 성립해야 하는 등식을 init 시점에 강제.
     *
     * D1/D2 가 오래 발견되지 않은 이유는 이런 검사가 없었기 때문이다.
     * 위반 시 경고가 아니라 예외로 즉시 실패시킨다 (틀린 수치로 실험이 진행되면
     * 이후 전력/열 결과 전부가 무의미해지므로).
     *
     * 검사 항목 ([PLAN] §5 Tier-1)
     *   I1  버스 폐합 : tx_bytes / (nBL16 x tCK) == dq x rate / 8
     *   I3  타이밍 정합: nRC >= nRAS + nRPpb,  nRPab >= nRPpb,  nRFCab > nRFCpb
     *   I4  무공백 조건: nCCD <= nBL16
     *   I5  구조 제약  : channel_width == dq,  prefetch == native_BL
     *********************************************************************/
    void check_invariants() {
      const int    dq       = m_organization.dq;
      const int    rate     = m_timing_vals("rate");
      const int    nBL_min  = m_timing_vals("nBL_min");
      const int    tCK_ps   = m_timing_vals("tCK_ps");
      const double tx_bytes = (double)m_internal_prefetch_size * m_channel_width / 8.0;

      // ---- I5 구조 제약 -------------------------------------------------
      // LPDDR5X 채널은 x16 디바이스 1개 폭이다. channel_width != dq 이면
      // 주소 매퍼가 채널당 row 를 (channel_width/dq)배로 잡아 page 가 커진다 (D5).
      if (m_channel_width != dq) {
        throw ConfigurationError(
            "{} [I5]: channel_width ({}) must equal dq ({}). "
            "An LPDDR5X channel is exactly one x{} device wide.",
            get_name(), m_channel_width, dq, dq);
      }
      // [P1-15/F7] 주소 매퍼가 실제로 읽는 것은 **베이스 클래스** 멤버다.
      //   파생 클래스 멤버만 검사하면 P2 의 8B mode 에서 32 로 바꿀 때
      //   RAMULATOR_DECLARE_SPECS() 스냅샷 이후라 매퍼는 16 을 계속 쓰고 I5 는 통과한다.
      if (IDRAM::m_internal_prefetch_size != m_native_BL) {
        throw ConfigurationError(
            "{} [I5]: IDRAM::m_internal_prefetch_size ({}) must equal native BL ({}). "
            "If you changed the prefetch size after init(), re-publish it to the base class "
            "(the address mapper reads the base member).",
            get_name(), IDRAM::m_internal_prefetch_size, m_native_BL);
      }
      // 채널당 page = column 단위 수 x tx  ==  데이터시트 page (column x dq / 8)
      const long page_from_mapper =
          (long)(m_organization.count[m_levels["column"]] / IDRAM::m_internal_prefetch_size) * (long)tx_bytes;
      const long page_from_spec =
          (long)m_organization.count[m_levels["column"]] * dq / 8;
      if (page_from_mapper != page_from_spec) {
        throw ConfigurationError(
            "{} [I5]: per-channel row span from address mapper ({} B) != "
            "device page size ({} B). Check channel_width / prefetch / column.",
            get_name(), page_from_mapper, page_from_spec);
      }

      // ---- I1 버스 폐합 -------------------------------------------------
      const double peak_GBps     = (double)dq * rate / 8.0 / 1000.0;
      const double modeled_GBps  = tx_bytes / (nBL_min * tCK_ps * 1e-12) / 1e9;
      const double rel_err       = std::abs(modeled_GBps - peak_GBps) / peak_GBps;
      if (rel_err > 0.005) {
        throw ConfigurationError(
            "{} [I1] bus-closure violated: data bus can carry {:.3f} GB/s but the "
            "physical peak is {:.3f} GB/s ({:+.1f} %).\n"
            "  tx={:.0f} B  nBL_min={}  tCK={} ps  tWCK={} ps  wck_ck_ratio={}\n"
            "  Expected nBL_min = native_BL / (2 x wck_ck_ratio) = {}.",
            get_name(), modeled_GBps, peak_GBps, (modeled_GBps / peak_GBps - 1.0) * 100.0,
            tx_bytes, nBL_min, tCK_ps, m_timing_vals("tWCK_ps"), m_timing_vals("wck_ck_ratio"),
            m_native_BL / (2 * m_timing_vals("wck_ck_ratio")));
      }

      // ---- I4 무공백 조건 -----------------------------------------------
      // [P1-15/F3] 이전 검사는 `nCCD_S > nBL_min` 이었으나 nCCD_S 가 nBL_min 으로
      //   파생되므로 **절대 발동할 수 없는 항진명제**였다. I1 이 주장하는 대역폭이
      //   실제로 달성 가능한지는 bankgroup 개수에 달려 있다:
      //     bankgroup > 1 (BG mode) -> BG 인터리빙으로 nCCD_S 가 유효 간격
      //     bankgroup == 1 (16B/8B) -> 모든 CAS 가 같은 BG -> nCCD_L 이 유효 간격
      //   따라서 유효 간격으로 검사해야 한다.
      const int n_bg = m_organization.count[m_levels["bankgroup"]];
      const int nCCD_eff = (n_bg > 1) ? m_timing_vals("nCCD_S") : m_timing_vals("nCCD_L");
      if (nCCD_eff > nBL_min) {
        throw ConfigurationError(
            "{} [I4] gapless-bus violated: effective CAS-to-CAS spacing {} > nBL_min {} "
            "(bankgroup={}, nCCD_S={}, nCCD_L={}).\n"
            "  The data bus would idle {} of {} cycles, capping bandwidth at {:.1f} % of peak, "
            "so the I1 closure claim is not achievable by any workload.\n"
            "  With bankgroup == 1 every CAS is same-bank-group, so nCCD_L governs. "
            "[DS] JESD209-5C Table 306 gives 16B mode a single 'Any Bank to Bank' tCCD "
            "equal to BL/n_min - if you are modeling 16B mode, set nCCD_L = nBL_min.",
            get_name(), nCCD_eff, nBL_min, n_bg,
            m_timing_vals("nCCD_S"), m_timing_vals("nCCD_L"),
            nCCD_eff - nBL_min, nCCD_eff, 100.0 * nBL_min / nCCD_eff);
      }
      if (m_timing_vals("nCCD_L") < m_timing_vals("nCCD_S")) {
        throw ConfigurationError(
            "{} [I4]: nCCD_L ({}) < nCCD_S ({}). Same-bank-group CAS spacing cannot be "
            "tighter than different-bank-group spacing.",
            get_name(), m_timing_vals("nCCD_L"), m_timing_vals("nCCD_S"));
      }
      if (m_timing_vals("nBL_max") < nBL_min) {
        throw ConfigurationError("{} [I4]: nBL_max ({}) < nBL_min ({})",
            get_name(), m_timing_vals("nBL_max"), nBL_min);
      }

      // ---- I3 타이밍 정합 (관계식) --------------------------------------
      if (m_timing_vals("nRC") < m_timing_vals("nRAS") + m_timing_vals("nRPpb")) {
        throw ConfigurationError("{} [I3]: nRC ({}) < nRAS ({}) + nRPpb ({})",
            get_name(), m_timing_vals("nRC"), m_timing_vals("nRAS"), m_timing_vals("nRPpb"));
      }
      if (m_timing_vals("nRCab") < m_timing_vals("nRAS") + m_timing_vals("nRPab")) {
        throw ConfigurationError("{} [I3]: nRCab ({}) < nRAS ({}) + nRPab ({})",
            get_name(), m_timing_vals("nRCab"), m_timing_vals("nRAS"), m_timing_vals("nRPab"));
      }
      if (m_timing_vals("nRPab") < m_timing_vals("nRPpb")) {
        throw ConfigurationError("{} [I3]: nRPab ({}) < nRPpb ({})",
            get_name(), m_timing_vals("nRPab"), m_timing_vals("nRPpb"));
      }
      if (m_timing_vals("nRFCab") <= m_timing_vals("nRFCpb")) {
        throw ConfigurationError("{} [I3]: nRFCab ({}) <= nRFCpb ({})",
            get_name(), m_timing_vals("nRFCab"), m_timing_vals("nRFCpb"));
      }
      // [P1-15/F17] 합성 latency 가 음수가 되면 std::max 가 제약을 조용히 삭제한다.
      if (m_timing_vals("nCL") + nBL_min + 2 < m_timing_vals("nCWL")) {
        throw ConfigurationError(
            "{} [I3]: RD->WR latency would be negative (nCL {} + nBL_min {} + 2 < nCWL {})",
            get_name(), m_timing_vals("nCL"), nBL_min, m_timing_vals("nCWL"));
      }
      if (m_timing_vals("nCL") + nBL_min + m_timing_vals("nCS") < m_timing_vals("nCWL")) {
        throw ConfigurationError(
            "{} [I3]: sibling-rank WR->RD latency would be negative "
            "(nCL {} + nBL_min {} + nCS {} < nCWL {})",
            get_name(), m_timing_vals("nCL"), nBL_min, m_timing_vals("nCS"),
            m_timing_vals("nCWL"));
      }

      /********************************************************************
       * [P1-15/F2] I3b — **절대 시간 앵커**.
       *
       * 위의 I3 은 전부 관계식이라 스케일 불변이다. I1 도 nBL_min 과 tCK 가
       * 함께 스케일되므로 tCK 가 틀려도 100 % 로 닫힌다. 즉 기존 불변식 전체가
       * "코어 타이밍이 물리적으로 불가능하게 빠르다" 는 결함(F1)에 대해 **맹목**이었다.
       * 실제 시간을 JEDEC 하한과 직접 비교해야 그 계열의 결함을 잡을 수 있다.
       *
       * ns 기준 스펙(core_ac_ns)에서 파생하는 현 구조에서는 항상 통과하지만,
       * 누군가 다시 사이클 기반 preset 을 도입하면 즉시 발동한다.
       *******************************************************************/
      // 허용치: JEDEC_rounding 자신이 허용하는 미달분.
      //   base/utils.cpp 의 식은 ((t_ps*1000/tCK) + 974)/1000 = floor(x + 0.974)
      //   = ceil(x - 0.026) 이므로 결과가 요구치보다 최대 0.026 tCK 짧을 수 있다.
      //   이는 JEDEC 의 반올림 규약(클럭 공차 흡수)이므로 위반이 아니다.
      //   그래도 2배 오차 같은 실제 결함은 그대로 잡힌다.
      const double jedec_slack_ns = 0.026 * tCK_ps / 1000.0;
      for (const auto& [name, ac] : core_ac_ns) {
        if (ac.ns <= 0.0f) continue;                       // nCK 하한만 있는 항목
        const double actual_ns = m_timing_vals(name) * tCK_ps / 1000.0;
        if (actual_ns < ac.ns - jedec_slack_ns) {
          throw ConfigurationError(
              "{} [I3b] absolute-time floor violated: {} = {} cycles x {} ps = {:.3f} ns "
              "but JEDEC requires >= {:.3f} ns (JEDEC rounding slack {:.3f} ns).\n"
              "  A cycle count that is correct at one tCK becomes physically impossible at "
              "another. Keep the spec in ns (core_ac_ns) and derive cycles from tCK.",
              get_name(), name, m_timing_vals(name), tCK_ps, actual_ns, ac.ns,
              jedec_slack_ns);
        }
      }
    };

    void set_actions() {
      m_actions.resize(m_levels.size(), std::vector<ActionFunc_t<Node>>(m_commands.size()));

      /**********************************************************************
       * Rank Actions — WCK2CK sync 만료 시각 추적
       *
       * [P1-15/F-#32] **버그 수리**: 이전 코드는 `m_timings["nCL"]` 을 썼는데
       *   `m_timings` 는 `constexpr ImplDef` 이므로 그 첨자 연산은 **타이밍 값이 아니라
       *   배열 인덱스**를 반환한다 (예: "nCL" -> 8). 즉 만료 창이 타이밍과 무관한
       *   쓰레기 값이었다. upstream issue #32 와 동일 결함이며, 값을 읽으려면
       *   `m_timing_vals` (SpecLUT) 를 봐야 한다. 비캡처 람다에서는 노드를 통해
       *   `node->m_spec->m_timing_vals(...)` 로 접근한다.
       *   (이 결함은 ns 기준 재구조화 중 컴파일 에러로 드러났다 — nBL16 을 nBL_min 으로
       *    바꾸자 consteval 첨자가 존재하지 않는 이름을 찾아 실패했다.)
       *
       * [P1-15/A-9] 만료 창도 정정: [DS] §7.4.x 는 재동기화 조건을
       *   `RL + BL/n_max + RU(tWCKPST/tCK)` 로 규정한다. 이전에는 BL/n_**min** 을
       *   써서 창이 짧아 CAS sync 를 스펙보다 자주 삽입했다 (소폭 비관).
       *   tWCKPST 는 8533/9600 수치를 확보하지 못해 생략했다 `[EST]` — 창이 여전히
       *   약간 짧으므로 sync 삽입은 보수적(과다) 방향이다.
       *********************************************************************/
      m_actions[m_levels["rank"]][m_commands["PREA"]] = Lambdas::Action::Rank::PREab<LPDDR5X>;
      m_actions[m_levels["rank"]][m_commands["CASRD"]] = [] (Node* node, int cmd, int target_id, Clk_t clk) {
        auto& tv = node->m_spec->m_timing_vals;
        node->m_final_synced_cycle = clk + tv("nCL") + tv("nBL_max") + 1;
      };
      m_actions[m_levels["rank"]][m_commands["CASWR"]] = [] (Node* node, int cmd, int target_id, Clk_t clk) {
        auto& tv = node->m_spec->m_timing_vals;
        node->m_final_synced_cycle = clk + tv("nCWL") + tv("nBL_max") + 1;
      };
      m_actions[m_levels["rank"]][m_commands["RD16"]] = [] (Node* node, int cmd, int target_id, Clk_t clk) {
        auto& tv = node->m_spec->m_timing_vals;
        node->m_final_synced_cycle = clk + tv("nCL") + tv("nBL_max");
      };
      m_actions[m_levels["rank"]][m_commands["WR16"]] = [] (Node* node, int cmd, int target_id, Clk_t clk) {
        auto& tv = node->m_spec->m_timing_vals;
        node->m_final_synced_cycle = clk + tv("nCWL") + tv("nBL_max");
      };
      // Bank actions
      m_actions[m_levels["bank"]][m_commands["ACT-1"]] = [] (Node* node, int cmd, int target_id, Clk_t clk) {
        node->m_state = m_states["Pre-Opened"];
        node->m_row_state[target_id] = m_states["Pre-Opened"];
      };
      m_actions[m_levels["bank"]][m_commands["ACT-2"]] = Lambdas::Action::Bank::ACT<LPDDR5X>;
      m_actions[m_levels["bank"]][m_commands["PRE"]]   = Lambdas::Action::Bank::PRE<LPDDR5X>;
      m_actions[m_levels["bank"]][m_commands["RD16A"]] = Lambdas::Action::Bank::PRE<LPDDR5X>;
      m_actions[m_levels["bank"]][m_commands["WR16A"]] = Lambdas::Action::Bank::PRE<LPDDR5X>;
    };

    void set_preqs() {
      m_preqs.resize(m_levels.size(), std::vector<PreqFunc_t<Node>>(m_commands.size()));

      // Rank Preqs
      m_preqs[m_levels["rank"]][m_commands["REFab"]] = Lambdas::Preq::Rank::RequireAllBanksClosed<LPDDR5X>;
      m_preqs[m_levels["rank"]][m_commands["RFMab"]] = Lambdas::Preq::Rank::RequireAllBanksClosed<LPDDR5X>;

      /********************************************************************
       * [P2/F5] REFpb / RFMpb 선행 조건 — 전면 재작성
       *
       * 이전 구현의 결함 2건 (둘 다 상속):
       *  (1) rank 레벨에 등록되었는데 `node->m_state` 를 검사했다. LPDDR5X 는 rank
       *      state 를 아무 곳에서도 쓰지 않으므로(action 은 m_final_synced_cycle 만
       *      건드리고 PREab/REFab 람다는 bank state 만 쓴다) rank 는 영원히
       *      초기값 "PowerUp" 이고 **어떤 case 도 매치되지 않아 본문이 도달 불가**였다.
       *      즉 REFpb 를 열린 bank 에 발행할 수 있었다.
       *  (2) `flat_bankid`(0-15) 를 `addr_vec[bank]`(BG 내 0-3) 와 비교했다 —
       *      **주소 공간 불일치**. bankgroup 좌표를 참조하지 않았고, refresh manager
       *      경로에서는 addr_vec[bank] == -1 이라 `+8` 분기가 flat bank 7 에
       *      무조건 매치되었다.
       *
       * [DS] §7.5 는 REFpb 가 **bank 쌍**을 refresh 한다고 서술하고 (tREFIpb = tREFI/8,
       * IDD5PB 조건이 tRC = tREFI/8), 이는 RAA counter 의 "2 bank 당 1개 (1 of 8)"
       * 와 동일한 8-way 페어링이다 (MR57 OP[5:4]=00b, 전 밀도 기본값이며 lock).
       * 따라서 대상 bank 와 그 짝을 함께 precharge 해야 한다.
       *******************************************************************/
      m_preqs[m_levels["rank"]][m_commands["REFpb"]] = [this] (Node* node, int cmd, const AddrVec_t& addr_vec, Clk_t clk) {
        const int n_bank_per_bg = m_organization.count[m_levels["bank"]];
        const int tgt_bg   = addr_vec[m_levels["bankgroup"]];
        const int tgt_bank = addr_vec[m_levels["bank"]];

        // 대상 flat bank id (미지정이면 전 bank 검사 = 보수적)
        const int tgt_flat = (tgt_bg >= 0 && tgt_bank >= 0)
                           ? tgt_bg * n_bank_per_bg + tgt_bank : -1;

        for (auto bg : node->m_child_nodes) {
          for (auto bank : bg->m_child_nodes) {
            const int flat = bg->m_node_id * n_bank_per_bg + bank->m_node_id;
            // REFpb 는 bank 쌍 연산이므로 짝(flat/2 동일)까지 포함해 검사한다.
            if (tgt_flat >= 0 && (flat / 2) != (tgt_flat / 2)) {
              continue;
            }
            if (bank->m_state == m_states["Opened"] ||
                bank->m_state == m_states["Pre-Opened"]) {
              return m_commands["PRE"];
            }
          }
        }
        return cmd;
      };

      m_preqs[m_levels["rank"]][m_commands["RFMpb"]] = m_preqs[m_levels["rank"]][m_commands["REFpb"]];

      // Bank Preqs
      m_preqs[m_levels["bank"]][m_commands["RD16"]] = [] (Node* node, int cmd, const AddrVec_t& addr_vec, Clk_t clk) {
        switch (node->m_state) {
          case m_states["Closed"]: return m_commands["ACT-1"];
          case m_states["Pre-Opened"]: return m_commands["ACT-2"];
          case m_states["Opened"]: {
            // [P1-01/D3] 수리: 하드코딩된 row id 0 -> 실제 요청 row.
            // 기존 코드는 find(0) 이어서 row != 0 을 열면 preq 가 영원히 PRE 를 반환하고
            // ACT/PRE 가 무한 반복 -> 요청이 active buffer 에 잔류 -> refresh PREA 영구 차단
            // -> priority buffer 오버플로 -> "Failed to send refresh!" abort.
            // 증거: validation/baseline_evidence/FINDINGS.md (D3)
            if (node->m_row_state.find(addr_vec[m_levels["row"]]) != node->m_row_state.end()) {
              Node* rank = node->m_parent_node->m_parent_node;
              if (rank->m_final_synced_cycle < clk) {
                return m_commands["CASRD"];
              } else {
                return cmd;
              }
            } else {
              return m_commands["PRE"];
            }
          }    
          default: {
            spdlog::error("[Preq::Bank] Invalid bank state for an RD/WR command!");
            std::exit(-1);      
          } 
        }
      };
      m_preqs[m_levels["bank"]][m_commands["WR16"]] = [] (Node* node, int cmd, const AddrVec_t& addr_vec, Clk_t clk) {
        switch (node->m_state) {
          case m_states["Closed"]: return m_commands["ACT-1"];
          case m_states["Pre-Opened"]: return m_commands["ACT-2"];
          case m_states["Opened"]: {
            // [P1-01/D3] 수리: 하드코딩된 row id 0 -> 실제 요청 row.
            // 기존 코드는 find(0) 이어서 row != 0 을 열면 preq 가 영원히 PRE 를 반환하고
            // ACT/PRE 가 무한 반복 -> 요청이 active buffer 에 잔류 -> refresh PREA 영구 차단
            // -> priority buffer 오버플로 -> "Failed to send refresh!" abort.
            // 증거: validation/baseline_evidence/FINDINGS.md (D3)
            if (node->m_row_state.find(addr_vec[m_levels["row"]]) != node->m_row_state.end()) {
              Node* rank = node->m_parent_node->m_parent_node;
              if (rank->m_final_synced_cycle < clk) {
                return m_commands["CASWR"];
              } else {
                return cmd;
              }
            } else {
              return m_commands["PRE"];
            }
          }    
          default: {
            spdlog::error("[Preq::Bank] Invalid bank state for an RD/WR command!");
            std::exit(-1);      
          } 
        }
      };

      // [P2/F9] close-row(PRE) 선행 조건 — DDR5 와 동일 패턴.
      m_preqs[m_levels["bank"]][m_commands["PRE"]] = Lambdas::Preq::Bank::RequireBankClosed<LPDDR5X>;
    };

    void set_rowhits() {
      m_rowhits.resize(m_levels.size(), std::vector<RowhitFunc_t<Node>>(m_commands.size()));

      m_rowhits[m_levels["bank"]][m_commands["RD16"]] = Lambdas::RowHit::Bank::RDWR<LPDDR5X>;
      m_rowhits[m_levels["bank"]][m_commands["WR16"]] = Lambdas::RowHit::Bank::RDWR<LPDDR5X>;
    }


    void set_rowopens() {
      m_rowopens.resize(m_levels.size(), std::vector<RowhitFunc_t<Node>>(m_commands.size()));

      m_rowopens[m_levels["bank"]][m_commands["RD16"]] = Lambdas::RowOpen::Bank::RDWR<LPDDR5X>;
      m_rowopens[m_levels["bank"]][m_commands["WR16"]] = Lambdas::RowOpen::Bank::RDWR<LPDDR5X>;
    }


    /**********************************************************************
     * [P1-10] 전력 모델 배선 (기능은 P4).
     *   m_powers 를 올바른 크기로 만들어 두어 update_powers() 의 인덱싱이
     *   안전하게 되도록만 한다. drampower_enable=true 로는 아직 못 들어간다 —
     *   조용히 0 을 보고하는 것보다 명시적으로 거부하는 편이 안전하다.
     *********************************************************************/
    void set_powers() {
      m_powers.resize(m_levels.size(), std::vector<PowerFunc_t<Node>>(m_commands.size()));

      if (param<bool>("drampower_enable").default_val(false)) {
        throw ConfigurationError(
            "{}: drampower_enable is not implemented yet (task P4). "
            "The 4-rail (VDD1/VDD2H/VDD2L/VDDQ) power model lands in Phase 4; "
            "enabling it now would silently report zero energy.", get_name());
      }
      m_drampower_enable = false;
    };

    void create_nodes() {
      int num_channels = m_organization.count[m_levels["channel"]];
      for (int i = 0; i < num_channels; i++) {
        Node* channel = new Node(this, nullptr, 0, i);
        m_channels.push_back(channel);
      }
    };
};


}        // namespace Ramulator
