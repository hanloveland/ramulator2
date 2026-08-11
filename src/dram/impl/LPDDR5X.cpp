#include <set>
#include <cmath>

#include "dram/dram.h"
#include "dram/lambdas.h"

namespace Ramulator {

class LPDDR5X : public IDRAM, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IDRAM, LPDDR5X, "LPDDR5X", "LPDDR5X/SOCAMM Device Model")

  public:
    inline static const std::map<std::string, Organization> org_presets = {
      //   name           density   DQ   Ch Ra Bg Ba   Ro     Co
      {"LPDDR5X_2Gb_x16",  {2<<10,   16, {1, 1, 4, 4, 1<<13, 1<<10}}},
      {"LPDDR5X_4Gb_x16",  {4<<10,   16, {1, 1, 4, 4, 1<<14, 1<<10}}},
      {"LPDDR5X_8Gb_x16",  {8<<10,   16, {1, 1, 4, 4, 1<<15, 1<<10}}},
      {"LPDDR5X_16Gb_x16", {16<<10,  16, {1, 1, 4, 4, 1<<16, 1<<10}}},
      {"LPDDR5X_32Gb_x16", {32<<10,  16, {1, 1, 4, 4, 1<<17, 1<<10}}},
    };

    // [P1-05..07] 클럭 도메인 재정의.
    //   * tCK 는 CK(커맨드 클럭) 주기다. tWCK(데이터 클럭)가 아니다.  -> D1 수리
    //   * nBL16 / nRC / tWCK_ps / tCK_ps 는 -1 로 두고 파생 계산한다. -> D2, nRC 모순 수리
    //   * 코어 타이밍 값은 upstream LPDDR5_6400 을 그대로 상속했다 [EST].
    //     ns 환산 기준이 tCK=1250 ps(4:1) 임은 nRCD 15->18.75ns, nRAS 34->42.5ns,
    //     nRPab 17->21.25ns, nWR 28->35ns 가 JEDEC 값과 맞는 것으로 확인됨.
    //     정식 파라미터화는 P3 (params/timing_est.csv).
    inline static const std::map<std::string, std::vector<int>> timing_presets = {
      //   name                  rate  ratio nBL16  nCL  nRCD  nRPab  nRPpb  nRAS  nRC  nWR  nRTP nCWL nCCD_S nCCD_L nRRD nWTRS nWTRL nFAW nPPD nRFCab nRFCpb nREFI nPBR2PBR nPBR2ACT nCS tWCK_ps tCK_ps
      {"LPDDR5X_6400_4to1", {6400,  4,   -1,   20,   15,    17,    15,    34,  -1,  28,   4,  11,   -1,   -1,   4,   5,    10,   16,  2,    -1,    -1,   -1,     -1,      -1,    2,   -1,    -1}},
      {"LPDDR5X_6400_2to1", {6400,  2,   -1,   20,   15,    17,    15,    34,  -1,  28,   4,  11,   -1,   -1,   4,   5,    10,   16,  2,    -1,    -1,   -1,     -1,      -1,    2,   -1,    -1}},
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

    // native burst length. BG/16B mode = 16, 8B mode = 32 (P2 에서 설정).
    // nBL16 파생과 폐합 항등식 검사의 기준값.
    int m_native_BL = 16;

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

    inline static constexpr ImplDef m_requests = {
      "read16", "write16",
      "all-bank-refresh", "per-bank-refresh"
    };

    inline static const ImplLUT m_request_translations = LUT (
      m_requests, m_commands, {
        {"read16", "RD16"}, {"write16", "WR16"}, 
        {"all-bank-refresh", "REFab"}, {"per-bank-refresh", "REFpb"},
      }
    );

   
  /************************************************
   *                   Timing
   ***********************************************/
    inline static constexpr ImplDef m_timings = {
      "rate", "wck_ck_ratio",
      "nBL16", "nCL", "nRCD", "nRPab", "nRPpb", "nRAS", "nRC", "nWR", "nRTP", "nCWL",
      "nCCD_S", "nCCD_L",
      "nRRD",
      "nWTRS", "nWTRL",
      "nFAW",
      "nPPD",
      "nRFCab", "nRFCpb","nREFI",
      "nPBR2PBR", "nPBR2ACT",
      "nCS",
      "tWCK_ps", "tCK_ps"
    };

    // 사용자 오버라이드를 금지하는 파생 파라미터.
    // 이 값들을 손으로 바꾸면 폐합 항등식(§I1/I4)이 깨지므로, WCK:CK 비율이나
    // rate 를 바꾸는 방식으로만 조정해야 한다.
    inline static const std::set<std::string> m_derived_timings = {
      "rate", "wck_ck_ratio", "nBL16", "nRC", "nCCD_S", "tWCK_ps", "tCK_ps"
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

    };

    void set_timing_vals() {
      m_timing_vals.resize(m_timings.size(), -1);

      // Load timing preset if provided
      bool preset_provided = false;
      if (auto preset_name = param_group("timing").param<std::string>("preset").optional()) {
        if (timing_presets.count(*preset_name) > 0) {
          m_timing_vals = timing_presets.at(*preset_name);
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
       *   비율이 4:1 또는 2:1 이다. 이 비율이 tCK 와 nBL16 을 동시에 결정한다.
       *********************************************************************/
      if (auto r = param_group("timing").param<int>("wck_ck_ratio").optional()) {
        m_timing_vals("wck_ck_ratio") = *r;
      }
      const int wck_ck_ratio = m_timing_vals("wck_ck_ratio");
      if (wck_ck_ratio != 2 && wck_ck_ratio != 4) {
        throw ConfigurationError(
            "{}: wck_ck_ratio must be 2 or 4 (got {}). "
            "LPDDR5/5X supports only WCK:CK = 4:1 or 2:1.",
            get_name(), wck_ck_ratio);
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
      const int tWCK_ps = 2E6 / m_timing_vals("rate");                     // 보고/디버깅용
      const int tCK_ps  = 2E6 * wck_ck_ratio / m_timing_vals("rate");
      m_timing_vals("tWCK_ps") = tWCK_ps;
      m_timing_vals("tCK_ps")  = tCK_ps;

      /**********************************************************************
       * [P1-07/D2] nBL16 은 CK 단위 데이터버스 점유 사이클이며 파생값이다.
       *   BL beat 를 CK 로 환산: nBL = BL / (2 x wck_ck_ratio)   (2 = DDR)
       *     4:1 -> BL16/8 = 2 CK,  2:1 -> BL16/4 = 4 CK
       *   데이터율과 무관하다. 기존 preset 의 nBL16=4 는 2:1 기준값이었고
       *   코어 타이밍은 4:1 기준이어서 서로 모순이었다.
       *********************************************************************/
      if (m_native_BL % (2 * wck_ck_ratio) != 0) {
        throw ConfigurationError(
            "{}: native BL {} is not divisible by 2 x wck_ck_ratio ({})",
            get_name(), m_native_BL, 2 * wck_ck_ratio);
      }
      m_timing_vals("nBL16") = m_native_BL / (2 * wck_ck_ratio);

      /**********************************************************************
       * [P1-14 / 원래 P3-06] nCCD_S / nCCD_L 분리
       *   upstream 은 nCCD 단일값(4)을 rank 레벨과 bankgroup 레벨에 함께 걸었다.
       *   4:1 에서 nBL16=2 이므로 rank 레벨 4 는 데이터버스를 절반만 쓰게 만든다
       *   (I4 위반. P1-09 assert 가 이를 검출해 이 작업이 P1 으로 앞당겨졌다).
       *
       *   nCCD_S (다른 bank group 간) = nBL16                        [DERIVED]
       *     같은 DQ 버스에서 앞 버스트가 끝나기 전에 다음 버스트를 시작할 수 없고,
       *     끝난 직후에는 시작할 수 있다. 따라서 물리적으로 정확히 nBL16 이다.
       *
       *   nCCD_L (같은 bank group 내)  = 2 x nBL16                    [EST]
       *     upstream 의 nCCD=4 가 4:1 에서 2 x nBL16(=4) 와 일치한다 -> 그 값이
       *     원래 tCCD_L 이었다고 해석했다. General Spec 2 확보 시 확정 (X-01).
       *     config 로 오버라이드 가능하며 P3 의 sweep 대상.
       *
       *   16B mode(bankgroup=1)에서는 모든 CAS 가 같은 BG 이므로 nCCD_L 이 지배한다
       *   ([REF] §1.2 "16B mode 는 tCCD_L 단일").
       *********************************************************************/
      m_timing_vals("nCCD_S") = m_timing_vals("nBL16");
      m_timing_vals("nCCD_L") = 2 * m_timing_vals("nBL16");

      // Load the organization specific timings
      int dq_id = [](int dq) -> int {
        switch (dq) {
          case 16: return 0;
          default: return -1;
        }
      }(m_organization.dq);

      int rate_id = [](int rate) -> int {
        switch (rate) {
          case 6400:  return 0;
          default:    return -1;
        }
      }(m_timing_vals("rate"));


      // Refresh timings
      // tRFC table (unit is nanosecond!)
      // [P1-02/D4] 수리: org_presets 는 32Gb 를 광고하는데 density_id 는 -1 을 반환해
      // TABLE[-1] (배열 음수 인덱싱, UB) 을 읽었다. 32Gb 열 추가 + default 를 예외로 교체.
      // 32Gb 값은 [EST] 이며 권위 있는 정의는 LPDDR5X 쪽이다 (params/timing_ds.csv, [PLAN] §1.5).
      constexpr int tRFCab_TABLE[5] = {
      //  2Gb   4Gb   8Gb  16Gb  32Gb[EST]
          130,  180,  210,  280,  390,
      };

      constexpr int tRFCpb_TABLE[5] = {
      //  2Gb   4Gb   8Gb  16Gb  32Gb[EST]
          60,   90,   120,  140,  200,
      };

      constexpr int tPBR2PBR_TABLE[5] = {
      //  2Gb   4Gb   8Gb  16Gb  32Gb[EST]
          60,   90,   90,   90,   90,
      };

      constexpr int tPBR2ACT_TABLE[5] = {
      //  2Gb   4Gb   8Gb  16Gb  32Gb[EST]
          8,    8,    8,    8,    8,
      };

      // tREFI(base) table (unit is nanosecond!)
      constexpr int tREFI_BASE = 3906;
      int density_id = [this](int density_Mb) -> int {
        switch (density_Mb) {
          case 2048:  return 0;
          case 4096:  return 1;
          case 8192:  return 2;
          case 16384: return 3;
          case 32768: return 4;
          default:
            // -1 반환 금지: 배열 음수 인덱싱으로 조용히 UB 가 되므로 즉시 실패시킨다.
            throw ConfigurationError(
                "{}: unsupported chip density {} Mb (supported: 2048/4096/8192/16384/32768)",
                get_name(), density_Mb);
        }
      }(m_organization.density);

      m_timing_vals("nRFCab")    = JEDEC_rounding(tRFCab_TABLE[density_id], tCK_ps);
      m_timing_vals("nRFCpb")    = JEDEC_rounding(tRFCpb_TABLE[density_id], tCK_ps);
      m_timing_vals("nPBR2PBR")  = JEDEC_rounding(tPBR2PBR_TABLE[density_id], tCK_ps);
      m_timing_vals("nPBR2ACT")  = JEDEC_rounding(tPBR2ACT_TABLE[density_id], tCK_ps);
      m_timing_vals("nREFI") = JEDEC_rounding(tREFI_BASE, tCK_ps);

      // Overwrite timing parameters with any user-provided value.
      // 파생 파라미터(m_derived_timings)는 오버라이드 금지 — 폐합 항등식이 깨진다.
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

      // 파생 파라미터를 사용자가 지정했는지 확인해 조용히 무시되지 않게 한다
      for (const auto& name : m_derived_timings) {
        if (name == "rate" || name == "wck_ck_ratio") continue;   // 위에서 명시적으로 처리됨
        if (param_group("timing").param<int>(name).optional()) {
          throw ConfigurationError(
              "{}: timing '{}' is derived and cannot be overridden. "
              "Adjust 'rate' or 'wck_ck_ratio' instead.", get_name(), name);
        }
      }

      /**********************************************************************
       * [P1-11] nRC 파생 계산
       *   upstream preset 은 nRC=30 < nRAS=34 로 tRC >= tRAS + tRP 를 위반했다.
       *   nRAS/nRPpb 오버라이드를 따라가도록 오버라이드 처리 뒤에 계산한다.
       *********************************************************************/
      m_timing_vals("nRC") = m_timing_vals("nRAS") + m_timing_vals("nRPpb");

      // Check if there is any uninitialized timings
      for (int i = 0; i < m_timing_vals.size(); i++) {
        if (m_timing_vals(i) == -1) {
          throw ConfigurationError("In \"{}\", timing {} is not specified!", get_name(), m_timings(i));
        }
      }

      // Set read latency
      m_read_latency = m_timing_vals("nCL") + m_timing_vals("nBL16");

      check_invariants();

      // Populate the timing constraints
      #define V(timing) (m_timing_vals(timing))
      populate_timingcons(this, {
          /*** Channel ***/ 
          // CAS <-> CAS
          /// Data bus occupancy
          {.level = "channel", .preceding = {"RD16", "RD16A"}, .following = {"RD16", "RD16A"}, .latency = V("nBL16")},
          {.level = "channel", .preceding = {"WR16", "WR16A"}, .following = {"WR16", "WR16A"}, .latency = V("nBL16")},

          /*** Rank (or different BankGroup) ***/ 
          // CAS <-> CAS
          {.level = "rank", .preceding = {"RD16", "RD16A"}, .following = {"RD16", "RD16A"}, .latency = V("nCCD_S")},
          {.level = "rank", .preceding = {"WR16", "WR16A"}, .following = {"WR16", "WR16A"}, .latency = V("nCCD_S")},
          /// RD <-> WR, Minimum Read to Write, Assuming tWPRE = 1 tCK                          
          {.level = "rank", .preceding = {"RD16", "RD16A"}, .following = {"WR16", "WR16A"}, .latency = V("nCL") + V("nBL16") + 2 - V("nCWL")},
          /// WR <-> RD, Minimum Read after Write
          {.level = "rank", .preceding = {"WR16", "WR16A"}, .following = {"RD16", "RD16A"}, .latency = V("nCWL") + V("nBL16") + V("nWTRS")},
          /// CAS <-> CAS between sibling ranks, nCS (rank switching) is needed for new DQS
          {.level = "rank", .preceding = {"RD16", "RD16A"}, .following = {"RD16", "RD16A", "WR16", "WR16A"}, .latency = V("nBL16") + V("nCS"), .is_sibling = true},
          {.level = "rank", .preceding = {"WR16", "WR16A"}, .following = {"RD16", "RD16A"}, .latency = V("nCL")  + V("nBL16") + V("nCS") - V("nCWL"), .is_sibling = true},
          /// CAS <-> PREab
          {.level = "rank", .preceding = {"RD16"}, .following = {"PREA"}, .latency = V("nRTP")},
          {.level = "rank", .preceding = {"WR16"}, .following = {"PREA"}, .latency = V("nCWL") + V("nBL16") + V("nWR")},          
          /// RAS <-> RAS
          {.level = "rank", .preceding = {"ACT-1"}, .following = {"ACT-1", "REFpb"}, .latency = V("nRRD")},          
          {.level = "rank", .preceding = {"ACT-1"}, .following = {"ACT-1"}, .latency = V("nFAW"), .window = 4},          
          {.level = "rank", .preceding = {"ACT-1"}, .following = {"PREA"}, .latency = V("nRAS")},          
          {.level = "rank", .preceding = {"PREA"}, .following = {"ACT-1"}, .latency = V("nRPab")},          
          /// RAS <-> REF
          {.level = "rank", .preceding = {"ACT-1"}, .following = {"REFab"}, .latency = V("nRC")},          
          {.level = "rank", .preceding = {"PRE"}, .following = {"REFab"}, .latency = V("nRPpb")},          
          {.level = "rank", .preceding = {"PREA"}, .following = {"REFab"}, .latency = V("nRPab")},          
          {.level = "rank", .preceding = {"RD16A"}, .following = {"REFab"}, .latency = V("nRPpb") + V("nRTP")},          
          {.level = "rank", .preceding = {"WR16A"}, .following = {"REFab"}, .latency = V("nCWL") + V("nBL16") + V("nWR") + V("nRPpb")},          
          {.level = "rank", .preceding = {"REFab"}, .following = {"REFab", "ACT-1", "REFpb"}, .latency = V("nRFCab")},          
          {.level = "rank", .preceding = {"ACT-1"},   .following = {"REFpb"}, .latency = V("nPBR2ACT")},  
          {.level = "rank", .preceding = {"REFpb"}, .following = {"REFpb"}, .latency = V("nPBR2PBR")},  

          /*** Same Bank Group ***/ 
          /// CAS <-> CAS
          {.level = "bankgroup", .preceding = {"RD16", "RD16A"}, .following = {"RD16", "RD16A"}, .latency = V("nCCD_L")},          
          {.level = "bankgroup", .preceding = {"WR16", "WR16A"}, .following = {"WR16", "WR16A"}, .latency = V("nCCD_L")},          
          {.level = "bankgroup", .preceding = {"WR16", "WR16A"}, .following = {"RD16", "RD16A"}, .latency = V("nCWL") + V("nBL16") + V("nWTRL")},
          /// RAS <-> RAS
          {.level = "bankgroup", .preceding = {"ACT-1"}, .following = {"ACT-1"}, .latency = V("nRRD")},  

          /*** Bank ***/ 
          {.level = "bank", .preceding = {"ACT-1"}, .following = {"ACT-1"}, .latency = V("nRC")},  
          {.level = "bank", .preceding = {"ACT-1"}, .following = {"RD16", "RD16A", "WR16", "WR16A"}, .latency = V("nRCD")},  
          {.level = "bank", .preceding = {"ACT-1"}, .following = {"PRE"}, .latency = V("nRAS")},  
          {.level = "bank", .preceding = {"PRE"}, .following = {"ACT-1"}, .latency = V("nRPpb")},  
          {.level = "bank", .preceding = {"RD16"},  .following = {"PRE"}, .latency = V("nRTP")},  
          {.level = "bank", .preceding = {"WR16"},  .following = {"PRE"}, .latency = V("nCWL") + V("nBL16") + V("nWR")},  
          {.level = "bank", .preceding = {"RD16A"}, .following = {"ACT-1"}, .latency = V("nRTP") + V("nRPpb")},  
          {.level = "bank", .preceding = {"WR16A"}, .following = {"ACT-1"}, .latency = V("nCWL") + V("nBL16") + V("nWR") + V("nRPpb")},  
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
      const int    nBL16    = m_timing_vals("nBL16");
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
      if (m_internal_prefetch_size != m_native_BL) {
        throw ConfigurationError(
            "{} [I5]: internal prefetch size ({}) must equal native BL ({}). "
            "One CAS command transfers exactly one burst.",
            get_name(), m_internal_prefetch_size, m_native_BL);
      }
      // 채널당 page = column 단위 수 x tx  ==  데이터시트 page (column x dq / 8)
      const long page_from_mapper =
          (long)(m_organization.count[m_levels["column"]] / m_internal_prefetch_size) * (long)tx_bytes;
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
      const double modeled_GBps  = tx_bytes / (nBL16 * tCK_ps * 1e-12) / 1e9;
      const double rel_err       = std::abs(modeled_GBps - peak_GBps) / peak_GBps;
      if (rel_err > 0.005) {
        throw ConfigurationError(
            "{} [I1] bus-closure violated: data bus can carry {:.3f} GB/s but the "
            "physical peak is {:.3f} GB/s ({:+.1f} %).\n"
            "  tx={:.0f} B  nBL16={}  tCK={} ps  tWCK={} ps  wck_ck_ratio={}\n"
            "  Expected nBL16 = native_BL / (2 x wck_ck_ratio) = {}.",
            get_name(), modeled_GBps, peak_GBps, (modeled_GBps / peak_GBps - 1.0) * 100.0,
            tx_bytes, nBL16, tCK_ps, m_timing_vals("tWCK_ps"), m_timing_vals("wck_ck_ratio"),
            m_native_BL / (2 * m_timing_vals("wck_ck_ratio")));
      }

      // ---- I4 무공백 조건 -----------------------------------------------
      // 다른 bank group 간 CAS-to-CAS 간격이 버스트 길이보다 크면 데이터버스에
      // 공백이 생겨 피크에 도달할 수 없다. (nCCD_S/nCCD_L 분리는 P3-06)
      if (m_timing_vals("nCCD_S") > nBL16) {
        throw ConfigurationError(
            "{} [I4] gapless-bus violated: nCCD_S ({}) > nBL16 ({}). "
            "The data bus would idle {} of {} cycles, capping bandwidth at {:.1f} % of peak.",
            get_name(), m_timing_vals("nCCD_S"), nBL16,
            m_timing_vals("nCCD_S") - nBL16, m_timing_vals("nCCD_S"),
            100.0 * nBL16 / m_timing_vals("nCCD_S"));
      }
      if (m_timing_vals("nCCD_L") < m_timing_vals("nCCD_S")) {
        throw ConfigurationError(
            "{} [I4]: nCCD_L ({}) < nCCD_S ({}). Same-bank-group CAS spacing cannot be "
            "tighter than different-bank-group spacing.",
            get_name(), m_timing_vals("nCCD_L"), m_timing_vals("nCCD_S"));
      }

      // ---- I3 타이밍 정합 -----------------------------------------------
      if (m_timing_vals("nRC") < m_timing_vals("nRAS") + m_timing_vals("nRPpb")) {
        throw ConfigurationError("{} [I3]: nRC ({}) < nRAS ({}) + nRPpb ({})",
            get_name(), m_timing_vals("nRC"), m_timing_vals("nRAS"), m_timing_vals("nRPpb"));
      }
      if (m_timing_vals("nRPab") < m_timing_vals("nRPpb")) {
        throw ConfigurationError("{} [I3]: nRPab ({}) < nRPpb ({})",
            get_name(), m_timing_vals("nRPab"), m_timing_vals("nRPpb"));
      }
      if (m_timing_vals("nRFCab") <= m_timing_vals("nRFCpb")) {
        throw ConfigurationError("{} [I3]: nRFCab ({}) <= nRFCpb ({})",
            get_name(), m_timing_vals("nRFCab"), m_timing_vals("nRFCpb"));
      }
    };

    void set_actions() {
      m_actions.resize(m_levels.size(), std::vector<ActionFunc_t<Node>>(m_commands.size()));

      // Rank Actions
      m_actions[m_levels["rank"]][m_commands["PREA"]] = Lambdas::Action::Rank::PREab<LPDDR5X>;
      m_actions[m_levels["rank"]][m_commands["CASRD"]] = [] (Node* node, int cmd, int target_id, Clk_t clk) {
        node->m_final_synced_cycle = clk + m_timings["nCL"] + m_timings["nBL16"] + 1; 
      };
      m_actions[m_levels["rank"]][m_commands["CASWR"]] = [] (Node* node, int cmd, int target_id, Clk_t clk) {
        node->m_final_synced_cycle = clk + m_timings["nCWL"] + m_timings["nBL16"] + 1; 
      };
      m_actions[m_levels["rank"]][m_commands["RD16"]] = [] (Node* node, int cmd, int target_id, Clk_t clk) {
        node->m_final_synced_cycle = clk + m_timings["nCL"] + m_timings["nBL16"]; 
      };
      m_actions[m_levels["rank"]][m_commands["WR16"]] = [] (Node* node, int cmd, int target_id, Clk_t clk) {
        node->m_final_synced_cycle = clk + m_timings["nCWL"] + m_timings["nBL16"]; 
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

      m_preqs[m_levels["rank"]][m_commands["REFpb"]] = [this] (Node* node, int cmd, const AddrVec_t& addr_vec, Clk_t clk) {

        for (auto bg : node->m_child_nodes) {
          for (auto bank : bg->m_child_nodes) {
            int num_banks_per_bg = m_organization.count[m_levels["bank"]];
            int flat_bankid = bank->m_node_id + bg->m_node_id * num_banks_per_bg;
            if (flat_bankid == addr_vec[LPDDR5X::m_levels["bank"]] || flat_bankid == addr_vec[LPDDR5X::m_levels["bank"]] + 8) {
              switch (node->m_state) {
                case m_states["Pre-Opened"]: return m_commands["PRE"];
                case m_states["Opened"]: return m_commands["PRE"];
              }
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
