#include "dram/dram.h"
#include "dram/lambdas.h"

namespace Ramulator {

class DDR5 : public IDRAM, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IDRAM, DDR5, "DDR5", "DDR5 Device Model")
  private:


  public:
    inline static const std::map<std::string, Organization> org_presets = {
      //   name         density   DQ   Ch Ra Bg Ba   Ro     Co
      {"DDR5_8Gb_x4",   {8<<10,   4,  {1, 1, 8, 2, 1<<16, 1<<11}}},
      {"DDR5_8Gb_x8",   {8<<10,   8,  {1, 1, 8, 2, 1<<16, 1<<10}}},
      {"DDR5_8Gb_x16",  {8<<10,   16, {1, 1, 4, 2, 1<<16, 1<<10}}},
      {"DDR5_16Gb_x4",  {16<<10,  4,  {1, 1, 8, 4, 1<<16, 1<<11}}},
      {"DDR5_16Gb_x8",  {16<<10,  8,  {1, 1, 8, 4, 1<<16, 1<<10}}},
      {"DDR5_16Gb_x16", {16<<10,  16, {1, 1, 4, 4, 1<<16, 1<<10}}},
      {"DDR5_32Gb_x4",  {32<<10,  4,  {1, 1, 8, 4, 1<<17, 1<<11}}},
      {"DDR5_32Gb_x8",  {32<<10,  8,  {1, 1, 8, 4, 1<<17, 1<<10}}},
      {"DDR5_32Gb_x16", {32<<10,  16, {1, 1, 4, 4, 1<<17, 1<<10}}},
      // {"DDR5_64Gb_x4",  {64<<10,  4,  {1, 1, 8, 4, 1<<18, 1<<11}}},
      // {"DDR5_64Gb_x8",  {64<<10,  8,  {1, 1, 8, 4, 1<<18, 1<<10}}},
      // {"DDR5_64Gb_x16", {64<<10,  16, {1, 1, 4, 4, 1<<18, 1<<10}}},
    };

    inline static const std::map<std::string, std::vector<int>> timing_presets = {
      //   name         rate   nBL  nCL nRCD   nRP  nRAS   nRC   nWR  nRTP nCWL nPPD nCCDS nCCDS_WR nCCDS_WTR nCCDL nCCDL_WR nCCDL_WTR nRRDS nRRDL nFAW nRFC1 nRFC2 nRFCsb nREFI nREFSBRD nRFM1 nRFM2 nRFMsb nDRFMab nDRFMsb nCS, tCK_ps
      {"DDR5_3200AN",  {3200,   8,  24,  24,   24,   52,   75,   48,   12,  22,  2,    8,     8,     22+8+4,    8,     32,    22+8+16,   8,   -1,   -1,  -1,   -1,   -1,    -1,     48,    -1,   -1,   -1,     -1,     -1,    2,   625}},
      {"DDR5_3200BN",  {3200,   8,  26,  26,   26,   52,   77,   48,   12,  24,  2,    8,     8,     24+8+4,    8,     32,    24+8+16,   8,   -1,   -1,  -1,   -1,   -1,    -1,     48,    -1,   -1,   -1,     -1,     -1,    2,   625}},
      {"DDR5_3200C",   {3200,   8,  28,  28,   28,   52,   79,   48,   12,  26,  2,    8,     8,     26+8+4,    8,     32,    26+8+16,   8,   -1,   -1,  -1,   -1,   -1,    -1,     48,    -1,   -1,   -1,     -1,     -1,    2,   625}},
    };

    inline static const std::map<std::string, std::vector<double>> voltage_presets = {
      //   name          VDD      VPP
      //   ⚠ upstream 값 + VDDQ 1.1 V (규격 nominal). 골든이 이 항목을 고정한다.
      {"Default",       {1.1,     1.8,    1.1}},
// `params/ddr5_idd.csv` 에서 생성된 [DS] preset. Default 는 upstream 값 그대로 둔다.
#define DDR5_POWER_PRESET_VOLTAGE
#include "dram/impl/DDR5_power_presets.inc"
#undef DDR5_POWER_PRESET_VOLTAGE
    };

    inline static const std::map<std::string, std::vector<double>> current_presets = {
      // name           IDD0  IDD2N   IDD3N   IDD4R   IDD4W   IDD5B   IPP0  IPP2N  IPP3N  IPP4R  IPP4W  IPP5B
      // ⚠ upstream 의 유일한 preset. **어느 데이터시트와도 맞지 않는다** —
      //   같은 항목의 [DS] 값(24Gb x4 @6400)은 IDD3N 90 / IDD4R 248 / IPP4W 22 다.
      //   골든이 이 값을 고정하고 있으므로 그대로 두고, 아래에 [DS] 를 **추가**한다.
      //   ⚠ upstream 은 IDDQ 를 주지 않는다. **0 으로 둔다** — 없는 값을 지어내지 않고,
      //     "이 preset 은 IO 를 세지 않는다" 를 0 으로 명시한다. [DS] preset 은 실제 값을 싣는다.
      {"Default",       {60,   50,     55,     145,    145,    362,     3,    3,     3,     3,     3,     48,
                          0,    0,      0,       0,      0,      0}},
#define DDR5_POWER_PRESET_CURRENT
#include "dram/impl/DDR5_power_presets.inc"
#undef DDR5_POWER_PRESET_CURRENT
    };
  /************************************************
   *                Organization
   ***********************************************/   
    const int m_internal_prefetch_size = 16;

    inline static constexpr ImplDef m_levels = {
      "channel", "rank", "bankgroup", "bank", "row", "column",    
    };


  /************************************************
   *             Requests & Commands
   ***********************************************/
    inline static constexpr ImplDef m_commands = {
      "ACT", 
      "PRE", "PREA", "PREsb",
      "RD",  "WR",  "RDA",  "WRA",
      "REFab",  "REFsb", "REFab_end", "REFsb_end",
      "RFMab",  "RFMsb", "RFMab_end", "RFMsb_end",
      "DRFMab", "DRFMsb", "DRFMab_end", "DRFMsb_end",
    };

    inline static const ImplLUT m_command_scopes = LUT (
      m_commands, m_levels, {
        {"ACT",   "row"},
        {"PRE",   "bank"},   {"PREA",   "rank"},   {"PREsb", "bank"},
        {"RD",    "column"}, {"WR",     "column"}, {"RDA",   "column"}, {"WRA",   "column"},
        {"REFab",  "rank"},  {"REFsb",  "bank"}, {"REFab_end",  "rank"},  {"REFsb_end",  "bank"},
        {"RFMab",  "rank"},  {"RFMsb",  "bank"}, {"RFMab_end",  "rank"},  {"RFMsb_end",  "bank"},
        {"DRFMab", "rank"},  {"DRFMsb", "bank"}, {"DRFMab_end", "rank"},  {"DRFMsb_end", "bank"},
      }
    );

    inline static const ImplLUT m_command_meta = LUT<DRAMCommandMeta> (
      m_commands, {
                      // open?   close?   access?  refresh?
        {"ACT",         {true,   false,   false,   false}},
        {"PRE",         {false,  true,    false,   false}},
        {"PREA",        {false,  true,    false,   false}},
        {"PREsb",       {false,  true,    false,   false}},
        {"RD",          {false,  false,   true,    false}},
        {"WR",          {false,  false,   true,    false}},
        {"RDA",         {false,  true,    true,    false}},
        {"WRA",         {false,  true,    true,    false}},
        {"REFab",       {false,  false,   false,   true }},
        {"REFsb",       {false,  false,   false,   true }},
        {"REFab_end",   {false,  true,    false,   false}},
        {"REFsb_end",   {false,  true,    false,   false}},
        {"RFMab",       {false,  false,   false,   true }},
        {"RFMsb",       {false,  false,   false,   true }},
        {"RFMab_end",   {false,  true,    false,   false}},
        {"RFMsb_end",   {false,  true,    false,   false}},
        {"DRFMab",      {false,  false,   false,   true }},
        {"DRFMsb",      {false,  false,   false,   true }},
        {"DRFMab_end",  {false,  true,    false,   false}},
        {"DRFMsb_end",  {false,  true,    false,   false}},
      }
    );

    inline static constexpr ImplDef m_requests = {
      "read", "write", 
      "all-bank-refresh", "same-bank-refresh", 
      "rfm", "same-bank-rfm",
      "directed-rfm", "same-bank-directed-rfm",
      "open-row", "close-row"
    };

    inline static const ImplLUT m_request_translations = LUT (
      m_requests, m_commands, {
        {"read", "RD"}, {"write", "WR"}, 
        {"all-bank-refresh", "REFab"}, {"same-bank-refresh", "REFsb"}, 
        {"rfm", "RFMab"}, {"same-bank-rfm", "RFMsb"}, 
        {"directed-rfm", "DRFMab"}, {"same-bank-directed-rfm", "DRFMsb"}, 
        {"open-row", "ACT"}, {"close-row", "PRE"}
      }
    );

  /************************************************
   *                   Timing
   ***********************************************/
    inline static constexpr ImplDef m_timings = {
      "rate", 
      "nBL", "nCL", "nRCD", "nRP", "nRAS", "nRC", "nWR", "nRTP", "nCWL",
      "nPPD",
      "nCCDS", "nCCDS_WR", "nCCDS_WTR", 
      "nCCDL", "nCCDL_WR", "nCCDL_WTR", 
      "nRRDS", "nRRDL",
      "nFAW",
      "nRFC1", "nRFC2", "nRFCsb", "nREFI", "nREFSBRD",
      "nRFM1", "nRFM2", "nRFMsb", 
      "nDRFMab", "nDRFMsb", 
      "nCS",
      "tCK_ps"
    };
   
  /************************************************
   *                   Power
   ***********************************************/
    // [E-38] VDDQ 추가. DDR5 는 레일이 셋인데 모델에 둘뿐이었다 —
    //   DQ 드라이버/수신기와 ODT 가 통째로 빠져 있었다.
    //   축자: core spec Rev. D "VDD = VDDQ = 1.1V (nom)" / "VDDQ Supply - DQ power supply".
    inline static constexpr ImplDef m_voltages = {
      "VDD", "VPP", "VDDQ"
    };
    
    // [E-38] IDDQ 계열 추가. 측정 조건은 대응 IDD 와 **동일**하다 —
    //   core spec Table 387 축자: "Same conditions as IDD4R, however measuring IDDQ
    //   current instead of IDD current". 그래서 E-37 의 분해 구조를 그대로 확장한다.
    inline static constexpr ImplDef m_currents = {
      "IDD0", "IDD2N", "IDD3N", "IDD4R", "IDD4W", "IDD5B",
      "IPP0", "IPP2N", "IPP3N", "IPP4R", "IPP4W", "IPP5B",
      "IDDQ0", "IDDQ2N", "IDDQ3N", "IDDQ4R", "IDDQ4W", "IDDQ5B"
    };

    inline static constexpr ImplDef m_cmds_counted = {
      "ACT", "PRE", "RD", "WR", "REF", "RFM"
    };

  /************************************************
   *                 Node States
   ***********************************************/
    inline static constexpr ImplDef m_states = {
       "Opened", "Closed", "PowerUp", "N/A", "Refreshing"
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
    struct Node : public DRAMNodeBase<DDR5> {
      Node(DDR5* dram, Node* parent, int level, int id) : DRAMNodeBase<DDR5>(dram, parent, level, id) {};
    };
    std::vector<Node*> m_channels;
    
    FuncMatrix<ActionFunc_t<Node>>  m_actions;
    FuncMatrix<PreqFunc_t<Node>>    m_preqs;
    FuncMatrix<RowhitFunc_t<Node>>  m_rowhits;
    FuncMatrix<RowopenFunc_t<Node>> m_rowopens;
    FuncMatrix<PowerFunc_t<Node>>   m_powers;

    double s_total_rfm_energy = 0.0;
    // [E-38] 레일별 에너지. LPDDR5X 의 `rail_energy_nJ_*` 와 같은 규약이다 —
    //   레일을 추가했는데 그 기여가 **보이지 않으면** 추가했는지조차 확인할 수 없다.
    //   ⚠ 스크립트가 모델 식을 베껴 다시 계산하면 같은 양에 두 진실이 생긴다 (초고 §6-A).
    double s_rail_energy_VDD  = 0.0;
    double s_rail_energy_VPP  = 0.0;
    double s_rail_energy_VDDQ = 0.0;
    // [E-39] 레일별 **버스트(RD/WR 증분) 에너지**. 링크 세그먼트 에너지(pJ/bit, 전송 비트당)와
    //   겹치는 것은 다이 IO 의 **전송 몫**뿐이다. 레일 총량에는 종단 대기 전류(IDDQ3N/2N x 시간)가
    //   섞여 있어 그것을 빼면 **과대 차감**이 된다. 모델이 직접 내게 한다 — 스크립트가 식을 베끼지 않도록.
    double s_rail_burst_VDD  = 0.0;
    double s_rail_burst_VPP  = 0.0;
    double s_rail_burst_VDDQ = 0.0;

    std::vector<size_t> s_total_rfm_cycles;

  /************************************************
   *                 RFM Related
   ***********************************************/
  public:
    int m_BRC = 2;


  public:
    void tick() override {
      m_clk++;

      // Check if there is any future action at this cycle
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
      m_channels[channel_id]->update_powers(command, addr_vec, m_clk);
      m_channels[channel_id]->update_states(command, addr_vec, m_clk);
    
      // Check if the command requires future action
      check_future_action(command, addr_vec);
    };

    void check_future_action(int command, const AddrVec_t& addr_vec) {
      switch (command) {
        case m_commands("REFab"):
          m_future_actions.push_back({command, addr_vec, m_clk + m_timing_vals("nRFC1") - 1});
          break;
        case m_commands("REFsb"):
          m_future_actions.push_back({command, addr_vec, m_clk + m_timing_vals("nRFCsb") - 1});
          break;
        case m_commands("RFMab"):
          m_future_actions.push_back({command, addr_vec, m_clk + m_timing_vals("nRFM1") - 1});
          break;
        case m_commands("RFMsb"):
          m_future_actions.push_back({command, addr_vec, m_clk + m_timing_vals("nRFMsb") - 1});
          break;
        case m_commands("DRFMab"):
          m_future_actions.push_back({command, addr_vec, m_clk + m_timing_vals("nDRFMab") - 1});
          break;
        case m_commands("DRFMsb"):
          m_future_actions.push_back({command, addr_vec, m_clk + m_timing_vals("nDRFMsb") - 1});
          break;
        default:
          // Other commands do not require future actions
          break;
      }
    }

    void handle_future_action(int command, const AddrVec_t& addr_vec) {
      int channel_id = addr_vec[m_levels["channel"]];
      switch (command) {
        case m_commands("REFab"):
          m_channels[channel_id]->update_powers(m_commands("REFab_end"), addr_vec, m_clk);
          m_channels[channel_id]->update_states(m_commands("REFab_end"), addr_vec, m_clk);
          break;
        case m_commands("REFsb"):
          m_channels[channel_id]->update_powers(m_commands("REFsb_end"), addr_vec, m_clk);
          m_channels[channel_id]->update_states(m_commands("REFsb_end"), addr_vec, m_clk);
          break;
        case m_commands("RFMab"):
          m_channels[channel_id]->update_powers(m_commands("RFMab_end"), addr_vec, m_clk);
          m_channels[channel_id]->update_states(m_commands("RFMab_end"), addr_vec, m_clk);
          break;
        case m_commands("RFMsb"):
          m_channels[channel_id]->update_powers(m_commands("RFMsb_end"), addr_vec, m_clk);
          m_channels[channel_id]->update_states(m_commands("RFMsb_end"), addr_vec, m_clk);
          break;
        case m_commands("DRFMab"):
          m_channels[channel_id]->update_powers(m_commands("DRFMab_end"), addr_vec, m_clk);
          m_channels[channel_id]->update_states(m_commands("DRFMab_end"), addr_vec, m_clk);
          break;
        case m_commands("DRFMsb"):
          m_channels[channel_id]->update_powers(m_commands("DRFMsb_end"), addr_vec, m_clk);
          m_channels[channel_id]->update_states(m_commands("DRFMsb_end"), addr_vec, m_clk);
          break;
        default:
          // Other commands do not require future actions
          break;
      }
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
      // Channel width
      m_channel_width = param_group("org").param<int>("channel_width").default_val(32);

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
      int num_channels = m_organization.count[m_levels["channel"]];
      int num_ranks = m_organization.count[m_levels["rank"]];
      s_total_rfm_cycles.resize(num_channels * num_ranks, 0);

      for (int r = 0; r < num_channels * num_ranks; r++) {
        register_stat(s_total_rfm_cycles[r]).name("total_rfm_cycles_rank{}", r);
      }
    };

    void set_timing_vals() {
      m_timing_vals.resize(m_timings.size(), -1);

      // Load timing preset if provided
      bool preset_provided = false;
      if (auto preset_name = param_group("timing").param<std::string>("preset").optional()) {
        if (timing_presets.count(*preset_name) > 0) {
          // ⚠ preset 벡터가 `m_timings` 보다 짧으면 **조용히 배열 밖을 읽는다**
          //   (`SpecLUT` 의 경계 검사가 실제 벡터 길이가 아니라 ImplDef 크기를 보기 때문 —
          //   spec.h:205, :223). 그리고 이 defect class 는 여기서 **실제로 세 번 일어났다**:
          //   `m_timings` 가 DDR5 32 · DDR5-VRR 33 · DDR5-RVRR 35 로 갈라져 있다.
          if (timing_presets.at(*preset_name).size() != m_timings.size()) {
            throw ConfigurationError(
                "Timing preset \"{}\" has {} values but {} declares {} timings!",
                *preset_name, timing_presets.at(*preset_name).size(),
                get_name(), m_timings.size());
          }
          m_timing_vals = timing_presets.at(*preset_name);
          preset_provided = true;
        } else {
          throw ConfigurationError("Unrecognized timing preset \"{}\" in {}!", *preset_name, get_name());
        }
      }

      // Check for rate (in MT/s), and if provided, calculate and set tCK (in picosecond)
      if (auto dq = param_group("timing").param<int>("rate").optional()) {
        if (preset_provided) {
          throw ConfigurationError("Cannot change the transfer rate of {} when using a speed preset !", get_name());
        }
        m_timing_vals("rate") = *dq;
      }
      int tCK_ps = 1E6 / (m_timing_vals("rate") / 2);
      m_timing_vals("tCK_ps") = tCK_ps;

      // Load the organization specific timings
      int dq_id = [](int dq) -> int {
        switch (dq) {
          case 4:  return 0;
          case 8:  return 1;
          case 16: return 2;
          default: return -1;
        }
      }(m_organization.dq);

      int rate_id = [](int rate) -> int {
        switch (rate) {
          case 3200:  return 0;
          default:    return -1;
        }
      }(m_timing_vals("rate"));

      // tRRD_L = max(8nCK, 5ns) (JESD79-5 Table 406 "ACTIVATE to ACTIVATE command
      //   delay to same bank group"). 3200 에서 5 ns / 0.625 ns = 8 nCK 이므로 8 이다.
      //   ⚠ 이 표는 **사이클** 단위다. ns 숫자를 그대로 넣으면 1.6 배 낙관이 된다.
      //   ⚠ 그리고 그 오류는 워크로드로 관측되지 않는다 — bankgroup 레벨 nRRDL 이
      //     rank 레벨 nRRDS(8) 에 가려지기 때문이다. 그래서 아래 check_timing_anchors()
      //     의 절대 시간 앵커가 유일한 방어선이다.
      constexpr int nRRDL_TABLE[3][1] = {
      // 3200  
        { 8, },  // x4
        { 8, },  // x8
        { 8, },  // x16
      };
      // tFAW,1K = max(32nCK, ...) / tFAW,2K = max(40nCK, ...) (JESD79-5 Table 406).
      //
      //   ⚠ **키는 폭이 아니라 page size 다.** 표준 org preset 에서는 둘이 일치하지만
      //     (x4/x8 = 1KB, x16 = 2KB — Micron 16Gb Rev A Table 2 / 24Gb Rev C Table 2),
      //     `column` 은 YAML 로 자유롭게 줄 수 있으므로 **일치가 보장되지 않는다.**
      //     실측: `dq:4, column:4096`(= 2KB) 을 폭으로 가르면 13.2 % 낙관,
      //           `dq:16, column:512`(= 1KB) 은 14.0 % 비관이 된다.
      //     -> page size 를 org 에서 직접 유도한다. 위 density 정합 검사가 쓰는 것과 같은 곱이다.
      const long page_bytes =
          (long)m_organization.count[m_levels["column"]] * m_organization.dq / 8;
      if (page_bytes != 1024 && page_bytes != 2048) {
        throw ConfigurationError(
            "In \"{}\", derived page size {} B (column {} x dq {} / 8) is neither 1KB nor 2KB. "
            "JEDEC DDR5 defines tFAW and tRRD for those two page sizes only.",
            get_name(), page_bytes, m_organization.count[m_levels["column"]], m_organization.dq);
      }
      constexpr int nFAW_BY_PAGE[2] = { 32, 40 };   // [0] = 1KB, [1] = 2KB

      if (dq_id != -1 && rate_id != -1) {
        m_timing_vals("nRRDL") = nRRDL_TABLE[dq_id][rate_id];
      }
      // nFAW 는 rate 표가 아니라 page size 가 정하므로 rate_id 와 무관하게 채운다.
      m_timing_vals("nFAW") = nFAW_BY_PAGE[page_bytes == 2048 ? 1 : 0];

      // ⚠ **`tCCD_L_WR2` 는 이 모델에 넣지 않는다.**
      //
      //   JESD79-5 Table 406 은 두 파라미터를 따로 준다:
      //       tCCD_L_WR  = max(32nCK, 20ns)   — WRITE -> WRITE, same bank group
      //       tCCD_L_WR2 = max(16nCK, 10ns)   — **두 번째 WRITE 가 RMW 가 아닐 때**
      //   `:588` 의 `{bankgroup, WR/WRA -> WR/WRA}` 제약이 구동하는 것은 **전자**다.
      //
      //   후자를 x4 에만 대입하던 코드가 있었다 (x4 는 Write DM 을 지원하지 않으므로
      //   RMW 가 없다는 해석). 그러나 **이 모델은 RMW 를 구분하지 않는다** —
      //   `Request::Type` 이 `Read`/`Write` 둘뿐이고 트리 어디에도 RMW 개념이 없다.
      //   구분되지 않는 조건을 폭으로 대신할 수는 없으므로, 그 대입은 x4 의
      //   WRITE 간격을 스펙의 **절반**으로 만드는 것과 같다 (10 ns vs 20 ns).
      //   아래 절대 시간 앵커가 정확히 그것을 잡는다.
      //
      //   -> x4 도 preset 의 `nCCDL_WR`(= tCCD_L_WR)을 그대로 쓴다.
      //      RMW 를 실제로 구분하게 되면 그때 `nCCDL_WR2` 필드를 따로 만들 것.

      // Refresh timings
      // tRFC table (unit is nanosecond!)
      constexpr int tRFC_TABLE[2][3] = {
      //  8Gb   16Gb  32Gb  
        { 195,  295,  410 }, // Normal refresh (tRFC1)
        { 130,  160,  220 }, // FGR 2x (tRFC2)
      };

      // tRFCsb table (unit is nanosecond!)
      constexpr int tRFCsb_TABLE[1][3] = {
      //  8Gb   16Gb  32Gb  
        { 115,  130,  190 }, // Normal refresh (tRFC1)
      };

      // tREFI(base) table (unit is nanosecond!)
      constexpr int tREFI_BASE = 3900;
      int density_id = [](int density_Mb) -> int { 
        switch (density_Mb) {
          case 8192:  return 0;
          case 16384: return 1;
          case 32768: return 2;
          default:    return -1;
        }
      }(m_organization.density);

      m_BRC = param_group("RFM").param<int>("BRC").default_val(2);

      // ⚠ 아래 refresh 표 조회는 전부 `density_id` 로 인덱싱한다. 표에 없는 밀도는 -1 이므로
      //   검사 없이 쓰면 배열 밖을 읽고, 그 값이 그대로 refresh 타이밍이 된다 — 오류도 경고도
      //   없어서 4 Gb / 24 Gb / 64 Gb 가 **같은 사이클 수**를 낸다 (실측).
      //
      //   ⚠⚠ 그렇다고 여기서 **던지면 안 된다.** 사용자 오버라이드 루프는 30 줄 아래에 있고,
      //     `params/ddr5_timing.csv` 의 24 Gb 행처럼 refresh 타이밍을 **전부 YAML 로 주는**
      //     정당한 구성이 실재한다. 여기서 던지면 그 구성이 죽는다.
      //     -> 표에 없으면 **채우지 않고 -1 로 남긴다.** 사용자가 주면 그 값이 쓰이고,
      //        안 주면 아래의 "timing ... is not specified!" 검사가 정확한 이름으로 잡는다.
      if (density_id == -1) {
        std::cout << fmt::format(
            "[{}] Density {} Mb is not in the JEDEC refresh table "
            "(8/16/32 Gb). nRFC1/nRFC2/nRFCsb/nREFI/nDRFMab/nDRFMsb must be given "
            "under `timing:` or initialization will fail.\n",
            get_name(), m_organization.density);
      } else {

      m_timing_vals("nRFC1")  = JEDEC_rounding_DDR5(tRFC_TABLE[0][density_id], tCK_ps);
      m_timing_vals("nRFC2")  = JEDEC_rounding_DDR5(tRFC_TABLE[1][density_id], tCK_ps);
      m_timing_vals("nRFCsb") = JEDEC_rounding_DDR5(tRFCsb_TABLE[0][density_id], tCK_ps);
      m_timing_vals("nREFI")  = JEDEC_rounding_DDR5(tREFI_BASE, tCK_ps);

      m_timing_vals("nRFM1")  = m_timing_vals("nRFC1");
      m_timing_vals("nRFM2")  = m_timing_vals("nRFC2");
      // JESD79-5 Table 249 "tRFM Parameters": tRFMsb (MIN) = tRFCsb (MIN).
      //   위 두 줄(nRFM1/nRFM2)과 같은 규칙이다.
      //   이전 판은 여기에 `RH_radius` 를 곱했다 — 그것은 row-hammer 축의 노브이고
      //   JEDEC 의 tRFM 정의와 무관하다. 곱을 없애면서 그 파라미터를 읽는 곳이 이 impl 에
      //   하나도 남지 않으므로 선언과 `param<int>("RH_radius")` 도 함께 제거했다
      //   (값만 받고 아무 일도 하지 않는 노브를 남기지 않기 위해).
      m_timing_vals("nRFMsb") = m_timing_vals("nRFCsb");

      // tRRF table (unit is nanosecond!)
      constexpr int tRRFsb_TABLE[2][3] = {
      //  8Gb 16Gb 32Gb  
        { 70,  70,  70 }, // tRRFab
        { 60,  60,  60 }, // tRRFsb
      };
      m_timing_vals("nDRFMab") = 2 * m_BRC * JEDEC_rounding_DDR5(tRRFsb_TABLE[0][density_id], tCK_ps);
      m_timing_vals("nDRFMsb") = 2 * m_BRC * JEDEC_rounding_DDR5(tRRFsb_TABLE[1][density_id], tCK_ps);
      }   // density_id != -1


      // Overwrite timing parameters with any user-provided value
      // Rate and tCK should not be overwritten
      for (int i = 1; i < m_timings.size() - 1; i++) {
        auto timing_name = std::string(m_timings(i));

        if (auto provided_timing = param_group("timing").param<int>(timing_name).optional()) {
          // Check if the user specifies in the number of cycles (e.g., nRCD)
          m_timing_vals(i) = *provided_timing;
        } else if (auto provided_timing = param_group("timing").param<float>(timing_name.replace(0, 1, "t")).optional()) {
          // Check if the user specifies in nanoseconds (e.g., tRCD)
          m_timing_vals(i) = JEDEC_rounding_DDR5(*provided_timing, tCK_ps);
        }
      }

      // Check if there is any uninitialized timings
      for (int i = 0; i < m_timing_vals.size(); i++) {
        if (m_timing_vals(i) == -1) {
          throw ConfigurationError("In \"{}\", timing {} is not specified!", get_name(), m_timings(i));
        }
      }      

      // ---- 절대 시간 앵커 --------------------------------------------------
      //
      // ⚠⚠ **관계식 불변식(nRRDL >= nRRDS 같은)은 스케일 불변이라, ns 숫자를 사이클
      //   필드에 넣은 결함을 잡지 못한다.** 이 파일에 그 결함이 실제로 셋 있었다:
      //   `nRRDL` 에 5, `nREFSBRD` 에 30, `nCCDL_WR` 에 16(= 다른 파라미터의 값).
      //   그리고 그중 `nRRDL` 은 rank 레벨 `nRRDS` 에 가려져 **어떤 워크로드로도
      //   관측되지 않았다** — 5/8/16/32 가 전부 같은 사이클 수를 냈다.
      //   관측 불가능한 값은 골든으로도 지킬 수 없으므로, 유일한 방어선은
      //   "이 사이클 수가 스펙의 ns 하한을 만족하는가" 를 직접 보는 것이다.
      //
      // 비교 기준은 `tCK_ps` 를 곱한 **피코초**이고, 하한에 JEDEC 의 보정 계수
      // 0.997 을 적용한다 — 규격 tCK 가 1 ps 로 내림된 값이라 정확히 그만큼의
      // 여유가 필요하기 때문이다 (`JEDEC_rounding_DDR5` 와 같은 규약).
      {
        auto anchor = [&](const char* name, float min_ns) {
          const long got_ps  = (long)m_timing_vals(name) * tCK_ps;
          const long want_ps = (long)(min_ns * 1000) * 997 / 1000;
          if (got_ps < want_ps) {
            throw ConfigurationError(
                "In \"{}\", {} = {} nCK is {} ps at tCK {} ps, below the JEDEC minimum "
                "{} ns. A nanosecond value in a cycle field produces exactly this.",
                get_name(), name, m_timing_vals(name), got_ps, tCK_ps, min_ns);
          }
        };
        anchor("nRRDL",    5.0f);    // tRRD_L    = max(8nCK,  5ns)
        anchor("nCCDL",    5.0f);    // tCCD_L    = max(8nCK,  5ns)
        anchor("nCCDL_WR", 20.0f);   // tCCD_L_WR = max(32nCK, 20ns)
        anchor("nRTP",     7.5f);    // tRTP      = max(12nCK, 7.5ns)
        anchor("nWR",      30.0f);   // tWR       = 30 ns
        anchor("nREFSBRD", 30.0f);   // tREFSBRD  = 30 ns
        anchor("nRAS",     32.0f);   // tRAS(min) = 32 ns  (전 speed bin 공통)
      }

      // Set read latency
      m_read_latency = m_timing_vals("nCL") + m_timing_vals("nBL");

      // Populate the timing constraints
      #define V(timing) (m_timing_vals(timing))
      auto all_commands = std::vector<std::string_view>(m_commands.begin(), m_commands.end());
      populate_timingcons(this, {
          /*** Channel ***/ 
          // Two-Cycle Commands
          {.level = "channel", .preceding = {"ACT", "RD", "RDA", "WR", "WRA"}, .following = all_commands, .latency = 2},

          // CAS <-> CAS
          /// Data bus occupancy
          {.level = "channel", .preceding = {"RD", "RDA"}, .following = {"RD", "RDA"}, .latency = V("nBL")},
          {.level = "channel", .preceding = {"WR", "WRA"}, .following = {"WR", "WRA"}, .latency = V("nBL")},

          /*** Rank (or different BankGroup) ***/ 
          // CAS <-> CAS
          /// nCCDS is the minimal latency for column commands 
          {.level = "rank", .preceding = {"RD", "RDA"}, .following = {"RD", "RDA"}, .latency = V("nCCDS")},
          {.level = "rank", .preceding = {"WR", "WRA"}, .following = {"WR", "WRA"}, .latency = V("nCCDS_WR")},
          /// RD <-> WR, Minimum Read to Write, Assuming Read DQS Offset = 0, tRPST = 0.5, tWPRE = 2 tCK                          
          {.level = "rank", .preceding = {"RD", "RDA"}, .following = {"WR", "WRA"}, .latency = V("nCL") + V("nBL") + 2 - V("nCWL") + 2},   // nCCDS_RTW
          /// WR <-> RD, Minimum Read after Write
          {.level = "rank", .preceding = {"WR", "WRA"}, .following = {"RD", "RDA"}, .latency = V("nCCDS_WTR")},
          /// CAS <-> CAS between sibling ranks, nCS (rank switching) is needed for new DQS
          {.level = "rank", .preceding = {"RD", "RDA"}, .following = {"RD", "RDA", "WR", "WRA"}, .latency = V("nBL") + V("nCS"), .is_sibling = true},
          {.level = "rank", .preceding = {"WR", "WRA"}, .following = {"RD", "RDA"}, .latency = V("nCL")  + V("nBL") + V("nCS") - V("nCWL"), .is_sibling = true},
          /// CAS <-> PREab
          {.level = "rank", .preceding = {"RD"}, .following = {"PREA"}, .latency = V("nRTP")},
          {.level = "rank", .preceding = {"WR"}, .following = {"PREA"}, .latency = V("nCWL") + V("nBL") + V("nWR")},          
          /// RAS <-> RAS
          {.level = "rank", .preceding = {"ACT"}, .following = {"ACT"}, .latency = V("nRRDS")},          
          {.level = "rank", .preceding = {"ACT"}, .following = {"ACT"}, .latency = V("nFAW"), .window = 4},          
          {.level = "rank", .preceding = {"ACT"}, .following = {"PREA"}, .latency = V("nRAS")},          
          {.level = "rank", .preceding = {"PREA"}, .following = {"ACT"}, .latency = V("nRP")},          
          /// RAS <-> REF
          {.level = "rank", .preceding = {"ACT"}, .following = {"REFab", "RFMab", "DRFMab"}, .latency = V("nRC")},          
          {.level = "rank", .preceding = {"PRE", "PREsb"}, .following = {"REFab", "RFMab", "DRFMab"}, .latency = V("nRP")},          
          {.level = "rank", .preceding = {"PREA"}, .following = {"REFab", "RFMab", "DRFMab", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nRP")},          
          {.level = "rank", .preceding = {"RDA"}, .following = {"REFab", "RFMab", "DRFMab"}, .latency = V("nRP") + V("nRTP")},          
          {.level = "rank", .preceding = {"WRA"}, .following = {"REFab", "RFMab", "DRFMab"}, .latency = V("nCWL") + V("nBL") + V("nWR") + V("nRP")},          
          {.level = "rank", .preceding = {"REFab"}, .following = {"ACT", "PREA", "REFab", "RFMab", "DRFMab", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nRFC1")},          
          {.level = "rank", .preceding = {"RFMab"}, .following = {"ACT", "PREA", "REFab", "RFMab", "DRFMab", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nRFM1")},          
          {.level = "rank", .preceding = {"DRFMab"}, .following = {"ACT", "PREA", "REFab", "RFMab", "DRFMab", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nDRFMab")},          
          {.level = "rank", .preceding = {"REFsb"},  .following = {"PREA", "REFab", "RFMab", "DRFMab"}, .latency = V("nRFCsb")},  
          {.level = "rank", .preceding = {"RFMsb"},  .following = {"PREA", "REFab", "RFMab", "DRFMab"}, .latency = V("nRFMsb")},  
          {.level = "rank", .preceding = {"DRFMsb"}, .following = {"PREA", "REFab", "RFMab", "DRFMab"}, .latency = V("nDRFMsb")},  
          /*** Same Bank Group ***/ 
          /// CAS <-> CAS
          {.level = "bankgroup", .preceding = {"RD", "RDA"}, .following = {"RD", "RDA"}, .latency = V("nCCDL")},          
          {.level = "bankgroup", .preceding = {"WR", "WRA"}, .following = {"WR", "WRA"}, .latency = V("nCCDL_WR")},          
          {.level = "bankgroup", .preceding = {"WR", "WRA"}, .following = {"RD", "RDA"}, .latency = V("nCCDL_WTR")},
          /// RAS <-> RAS
          {.level = "bankgroup", .preceding = {"ACT"}, .following = {"ACT"}, .latency = V("nRRDL")},  

          /*** Bank ***/ 
          {.level = "bank", .preceding = {"ACT"}, .following = {"ACT", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nRC")},  
          {.level = "bank", .preceding = {"ACT"}, .following = {"RD", "RDA", "WR", "WRA"}, .latency = V("nRCD")},  
          {.level = "bank", .preceding = {"ACT"}, .following = {"PRE", "PREsb"}, .latency = V("nRAS")},  
          {.level = "bank", .preceding = {"PRE", "PREsb"}, .following = {"ACT", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nRP")},  
          {.level = "bank", .preceding = {"RD"},  .following = {"PRE", "PREsb"}, .latency = V("nRTP")},  
          {.level = "bank", .preceding = {"WR"},  .following = {"PRE", "PREsb"}, .latency = V("nCWL") + V("nBL") + V("nWR")},  
          {.level = "bank", .preceding = {"RDA"}, .following = {"ACT", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nRTP") + V("nRP")},  
          {.level = "bank", .preceding = {"WRA"}, .following = {"ACT", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nCWL") + V("nBL") + V("nWR") + V("nRP")},  
          {.level = "bank", .preceding = {"WR"},  .following = {"RDA"}, .latency = V("nCWL") + V("nBL") + V("nWR") - V("nRTP")},  

          /// Same-bank refresh/RFM timings. The timings of the bank in other BGs will be updated by action function
          {.level = "bank", .preceding = {"REFsb"},  .following = {"ACT", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nRFCsb")},  
          {.level = "bank", .preceding = {"RFMsb"},  .following = {"ACT", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nRFMsb")},  
          {.level = "bank", .preceding = {"DRFMsb"}, .following = {"ACT", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nDRFMsb")},  
        }
      );
      #undef V

    };

    void set_actions() {
      m_actions.resize(m_levels.size(), std::vector<ActionFunc_t<Node>>(m_commands.size()));

      // Rank Actions
      m_actions[m_levels["rank"]][m_commands["PREA"]] = Lambdas::Action::Rank::PREab<DDR5>;
      m_actions[m_levels["rank"]][m_commands["REFab"]] = Lambdas::Action::Rank::REFab<DDR5>;
      m_actions[m_levels["rank"]][m_commands["REFab_end"]] = Lambdas::Action::Rank::REFab_end<DDR5>;
      m_actions[m_levels["rank"]][m_commands["RFMab"]] = Lambdas::Action::Rank::REFab<DDR5>;
      m_actions[m_levels["rank"]][m_commands["RFMab_end"]] = Lambdas::Action::Rank::REFab_end<DDR5>;
      m_actions[m_levels["rank"]][m_commands["DRFMab"]] = Lambdas::Action::Rank::REFab<DDR5>;
      m_actions[m_levels["rank"]][m_commands["DRFMab_end"]] = Lambdas::Action::Rank::REFab_end<DDR5>;
      
      // Same-Bank Actions.
      m_actions[m_levels["bankgroup"]][m_commands["PREsb"]] = Lambdas::Action::BankGroup::PREsb<DDR5>;

      // We call update_timing for the banks in other BGs here
      m_actions[m_levels["bankgroup"]][m_commands["REFsb"]]  = Lambdas::Action::BankGroup::REFsb<DDR5>;
      m_actions[m_levels["bankgroup"]][m_commands["REFsb_end"]]  = Lambdas::Action::BankGroup::REFsb_end<DDR5>;
      m_actions[m_levels["bankgroup"]][m_commands["RFMsb"]]  = Lambdas::Action::BankGroup::REFsb<DDR5>;
      m_actions[m_levels["bankgroup"]][m_commands["RFMsb_end"]]  = Lambdas::Action::BankGroup::REFsb_end<DDR5>;
      m_actions[m_levels["bankgroup"]][m_commands["DRFMsb"]] = Lambdas::Action::BankGroup::REFsb<DDR5>;
      m_actions[m_levels["bankgroup"]][m_commands["DRFMsb_end"]] = Lambdas::Action::BankGroup::REFsb_end<DDR5>;

      // Bank actions
      m_actions[m_levels["bank"]][m_commands["ACT"]] = Lambdas::Action::Bank::ACT<DDR5>;
      m_actions[m_levels["bank"]][m_commands["PRE"]] = Lambdas::Action::Bank::PRE<DDR5>;
      m_actions[m_levels["bank"]][m_commands["RDA"]] = Lambdas::Action::Bank::PRE<DDR5>;
      m_actions[m_levels["bank"]][m_commands["WRA"]] = Lambdas::Action::Bank::PRE<DDR5>;
    };

    void set_preqs() {
      m_preqs.resize(m_levels.size(), std::vector<PreqFunc_t<Node>>(m_commands.size()));

      // Rank Preqs
      m_preqs[m_levels["rank"]][m_commands["REFab"]]  = Lambdas::Preq::Rank::RequireAllBanksClosed<DDR5>;
      m_preqs[m_levels["rank"]][m_commands["RFMab"]]  = Lambdas::Preq::Rank::RequireAllBanksClosed<DDR5>;
      m_preqs[m_levels["rank"]][m_commands["DRFMab"]] = Lambdas::Preq::Rank::RequireAllBanksClosed<DDR5>;

      // Same-Bank Preqs.
      m_preqs[m_levels["rank"]][m_commands["REFsb"]]  = Lambdas::Preq::Rank::RequireSameBanksClosed<DDR5>;
      m_preqs[m_levels["rank"]][m_commands["RFMsb"]]  = Lambdas::Preq::Rank::RequireSameBanksClosed<DDR5>;
      m_preqs[m_levels["rank"]][m_commands["DRFMsb"]] = Lambdas::Preq::Rank::RequireSameBanksClosed<DDR5>;

      // Bank Preqs
      m_preqs[m_levels["bank"]][m_commands["RD"]] = Lambdas::Preq::Bank::RequireRowOpen<DDR5>;
      m_preqs[m_levels["bank"]][m_commands["WR"]] = Lambdas::Preq::Bank::RequireRowOpen<DDR5>;
      m_preqs[m_levels["bank"]][m_commands["ACT"]] = Lambdas::Preq::Bank::RequireRowOpen<DDR5>;
      m_preqs[m_levels["bank"]][m_commands["PRE"]] = Lambdas::Preq::Bank::RequireBankClosed<DDR5>;
    };

    void set_rowhits() {
      m_rowhits.resize(m_levels.size(), std::vector<RowhitFunc_t<Node>>(m_commands.size()));

      m_rowhits[m_levels["bank"]][m_commands["RD"]] = Lambdas::RowHit::Bank::RDWR<DDR5>;
      m_rowhits[m_levels["bank"]][m_commands["WR"]] = Lambdas::RowHit::Bank::RDWR<DDR5>;
    }


    void set_rowopens() {
      m_rowopens.resize(m_levels.size(), std::vector<RowhitFunc_t<Node>>(m_commands.size()));

      m_rowopens[m_levels["bank"]][m_commands["RD"]] = Lambdas::RowOpen::Bank::RDWR<DDR5>;
      m_rowopens[m_levels["bank"]][m_commands["WR"]] = Lambdas::RowOpen::Bank::RDWR<DDR5>;
    }

    void set_powers() {
      
      m_drampower_enable = param<bool>("drampower_enable").default_val(false);

      if (!m_drampower_enable)
        return;

      m_voltage_vals.resize(m_voltages.size(), -1);

      if (auto preset_name = param_group("voltage").param<std::string>("preset").optional()) {
        if (voltage_presets.count(*preset_name) > 0) {
          // ⚠ preset 벡터가 `m_voltages` 보다 짧으면 **조용히 배열 밖을 읽는다.**
          //   `SpecLUT::operator=` 는 preset 길이로 `assign` 하는데
          //   `SpecLUT::operator[](int)` 의 경계 검사는 실제 벡터 길이가 아니라
          //   `m_key_def->size()`(= ImplDef 크기)를 보기 때문이다 (spec.h:205, :223).
          //   이름 조회 경로(`operator[](string_view)`)는 경계 검사조차 없다.
          //   -> 레일을 추가하고 preset 을 안 늘리면 예외도 경고도 없이 힙 밖을 읽는다.
          if (voltage_presets.at(*preset_name).size() != m_voltages.size()) {
            throw ConfigurationError(
                "Voltage preset \"{}\" has {} values but {} declares {} rails!",
                *preset_name, voltage_presets.at(*preset_name).size(),
                get_name(), m_voltages.size());
          }
          m_voltage_vals = voltage_presets.at(*preset_name);
        } else {
          throw ConfigurationError("Unrecognized voltage preset \"{}\" in {}!", *preset_name, get_name());
        }
      }

      m_current_vals.resize(m_currents.size(), -1);

      if (auto preset_name = param_group("current").param<std::string>("preset").optional()) {
        if (current_presets.count(*preset_name) > 0) {
          // 위 전압 preset 과 같은 이유의 길이 검사 (spec.h:205, :223).
          if (current_presets.at(*preset_name).size() != m_currents.size()) {
            throw ConfigurationError(
                "Current preset \"{}\" has {} values but {} declares {} current terms!",
                *preset_name, current_presets.at(*preset_name).size(),
                get_name(), m_currents.size());
          }
          m_current_vals = current_presets.at(*preset_name);
        } else {
          throw ConfigurationError("Unrecognized current preset \"{}\" in {}!", *preset_name, get_name());
        }
      }

      // ⚠ preset 을 주지 않으면 `m_voltage_vals`/`m_current_vals` 가 **전부 -1 로 남는다.**
      //   그리고 `(-1 V) x (-1 mA)` 는 **양수**라 결과가 그럴듯해 보인다 (실측: total_energy 가
      //   정상의 1/80). 타이밍 쪽에는 `-1 -> "is not specified!"` 검사가 있는데 전력 쪽에는
      //   없었다 — 이름 조회 경로(`SpecLUT::operator[](string_view)`)는 경계 검사조차 없으므로
      //   개별 값을 YAML 로 주는 것도 불가능하다 (조용히 무시된다).
      for (int i = 0; i < m_voltage_vals.size(); i++) {
        if (m_voltage_vals(i) == -1) {
          throw ConfigurationError(
              "In \"{}\", drampower is enabled but voltage {} is unset. "
              "Set `voltage: {{preset: ...}}` — individual values are not read.",
              get_name(), m_voltages(i));
        }
      }
      for (int i = 0; i < m_current_vals.size(); i++) {
        if (m_current_vals(i) == -1) {
          throw ConfigurationError(
              "In \"{}\", drampower is enabled but current {} is unset. "
              "Set `current: {{preset: ...}}` — individual values are not read.",
              get_name(), m_currents(i));
        }
      }

      m_power_debug = param<bool>("power_debug").default_val(false);

      // TODO: Check for multichannel configs.
      int num_channels = m_organization.count[m_levels["channel"]];
      int num_ranks = m_organization.count[m_levels["rank"]];
      m_power_stats.resize(num_channels * num_ranks);
      for (int i = 0; i < num_channels; i++) {
        for (int j = 0; j < num_ranks; j++) {
          m_power_stats[i * num_ranks + j].rank_id = i * num_ranks + j;
          m_power_stats[i * num_ranks + j].cmd_counters.resize(m_cmds_counted.size(), 0);
        }
      }

      m_powers.resize(m_levels.size(), std::vector<PowerFunc_t<Node>>(m_commands.size()));

      m_powers[m_levels["bank"]][m_commands["ACT"]] = Lambdas::Power::Bank::ACT<DDR5>;
      m_powers[m_levels["bank"]][m_commands["PRE"]] = Lambdas::Power::Bank::PRE<DDR5>;
      m_powers[m_levels["bank"]][m_commands["RD"]]  = Lambdas::Power::Bank::RD<DDR5>;
      m_powers[m_levels["bank"]][m_commands["WR"]]  = Lambdas::Power::Bank::WR<DDR5>;

      // m_powers[m_levels["rank"]][m_commands["REFsb"]] = Lambdas::Power::Rank::REFsb<DDR5>;
      // m_powers[m_levels["rank"]][m_commands["REFsb_end"]] = Lambdas::Power::Rank::REFsb_end<DDR5>;
      m_powers[m_levels["rank"]][m_commands["RFMsb"]] = Lambdas::Power::Rank::RFMsb<DDR5>;
      m_powers[m_levels["rank"]][m_commands["RFMsb_end"]] = Lambdas::Power::Rank::RFMsb_end<DDR5>;
      // m_powers[m_levels["rank"]][m_commands["DRFMsb"]] = Lambdas::Power::Rank::REFsb<DDR5>;
      // m_powers[m_levels["rank"]][m_commands["DRFMsb_end"]] = Lambdas::Power::Rank::REFsb_end<DDR5>;

      m_powers[m_levels["rank"]][m_commands["ACT"]] = Lambdas::Power::Rank::ACT<DDR5>;
      m_powers[m_levels["rank"]][m_commands["PRE"]] = Lambdas::Power::Rank::PRE<DDR5>;
      // [E-37] RDA/WRA 는 자동 precharge 로 뱅크를 닫는다
      //   (`m_actions[bank][RDA] = Action::Bank::PRE`). 랭크 전력 람다가 없으면
      //   closed-row 정책에서 랭크가 **영원히 active 로 남아** 배경이 과다 계상된다.
      //   기존 골든은 전부 OpenRowPolicy 라 값이 바뀌지 않는다.
      m_powers[m_levels["rank"]][m_commands["RDA"]] = Lambdas::Power::Rank::PRE<DDR5>;
      m_powers[m_levels["rank"]][m_commands["WRA"]] = Lambdas::Power::Rank::PRE<DDR5>;
      m_powers[m_levels["rank"]][m_commands["PREA"]] = Lambdas::Power::Rank::PREA<DDR5>;
      m_powers[m_levels["rank"]][m_commands["REFab"]] = Lambdas::Power::Rank::REFab<DDR5>;
      m_powers[m_levels["rank"]][m_commands["REFab_end"]] = Lambdas::Power::Rank::REFab_end<DDR5>;
      // m_powers[m_levels["rank"]][m_commands["RFMab"]] = Lambdas::Power::Rank::REFab<DDR5>;
      // m_powers[m_levels["rank"]][m_commands["RFMab_end"]] = Lambdas::Power::Rank::REFab_end<DDR5>;
      // m_powers[m_levels["rank"]][m_commands["DRFMab"]] = Lambdas::Power::Rank::REFab<DDR5>;
      // m_powers[m_levels["rank"]][m_commands["DRFMab_end"]] = Lambdas::Power::Rank::REFab_end<DDR5>;

      m_powers[m_levels["rank"]][m_commands["PREsb"]] = Lambdas::Power::Rank::PREsb<DDR5>;

      // register stats
      register_stat(s_total_background_energy).name("total_background_energy");
      register_stat(s_total_cmd_energy).name("total_cmd_energy");
      register_stat(s_total_energy).name("total_energy");
      register_stat(s_total_rfm_energy).name("total_rfm_energy");
      register_stat(s_rail_energy_VDD).name("rail_energy_nJ_VDD");
      register_stat(s_rail_energy_VPP).name("rail_energy_nJ_VPP");
      register_stat(s_rail_energy_VDDQ).name("rail_energy_nJ_VDDQ");
      register_stat(s_rail_burst_VDD).name("rail_burst_energy_nJ_VDD");
      register_stat(s_rail_burst_VPP).name("rail_burst_energy_nJ_VPP");
      register_stat(s_rail_burst_VDDQ).name("rail_burst_energy_nJ_VDDQ");

            
      for (auto& power_stat : m_power_stats){
        register_stat(power_stat.total_background_energy).name("total_background_energy_rank{}", power_stat.rank_id);
        register_stat(power_stat.total_cmd_energy).name("total_cmd_energy_rank{}", power_stat.rank_id);
        register_stat(power_stat.total_energy).name("total_energy_rank{}", power_stat.rank_id);
        register_stat(power_stat.act_background_energy).name("act_background_energy_rank{}", power_stat.rank_id);
        // [E-37] 새 모델의 입력을 **보이게 둔다.** 조건부로 등록하지 않는다 —
        //   값이 결과 파일에 있어야 "0 이다" 와 "이 stat 을 모르는 옛 바이너리다" 가
        //   구분된다 (`buffer_delay_cycles` 와 같은 규약).
        register_stat(power_stat.open_bank_cycles).name("open_bank_cycles_rank{}", power_stat.rank_id);
        register_stat(power_stat.pre_background_energy).name("pre_background_energy_rank{}", power_stat.rank_id);
        register_stat(power_stat.active_cycles).name("active_cycles_rank{}", power_stat.rank_id);
        register_stat(power_stat.idle_cycles).name("idle_cycles_rank{}", power_stat.rank_id);
      }
    }

    void create_nodes() {
      int num_channels = m_organization.count[m_levels["channel"]];
      for (int i = 0; i < num_channels; i++) {
        Node* channel = new Node(this, nullptr, 0, i);
        m_channels.push_back(channel);
      }
    }
    
    void finalize() override {
      if (!m_drampower_enable)
        return;

      int num_channels = m_organization.count[m_levels["channel"]];
      int num_ranks = m_organization.count[m_levels["rank"]];
      for (int i = 0; i < num_channels; i++) {
        for (int j = 0; j < num_ranks; j++) {
          process_rank_energy(m_power_stats[i * num_ranks + j], m_channels[i]->m_child_nodes[j]);
        }
      }
    }

    void process_rank_energy(PowerStats& rank_stats, Node* rank_node) {
      
      Lambdas::Power::Rank::finalize_rank<DDR5>(rank_node, 0, AddrVec_t(), m_clk);

      size_t num_bankgroups = m_organization.count[m_levels["bankgroup"]];

      auto TS = [&](std::string_view timing) { return m_timing_vals(timing); };
      auto VE = [&](std::string_view voltage) { return m_voltage_vals(voltage); };
      auto CE = [&](std::string_view current) { return m_current_vals(current); };

      double tCK_ns = (double) TS("tCK_ps") / 1000.0;

      // ---- [E-37] 측정 조건에 맞춘 배경/ACT 분해 -----------------------------
      //
      // JESD79-5 / Micron core spec Rev. D `Table 387` 축자:
      //   IDD2N : "Bank Activity: **All banks closed**"
      //   IDD3N : "Bank Activity: **All banks open**"
      //   IDD0  : "Cycling with **one bank active at a time**"
      //
      // 종전 식은 배경을 `IDD3N x active_cycles` 로 물었다 — `active_cycles` 는
      // "뱅크가 하나라도 열렸는가" 이므로 **뱅크 하나가 열린 구간에 32 뱅크 조건의
      // 전류**를 물린 것이다. 그리고 ACT 를 `(IDD0 - IDD3N)` 잔차로 셌는데, IDD0 은
      // 나머지 31 뱅크가 **닫힌** 루프라 기준선이 애초에 IDD2N 이어야 한다.
      // 실제 데이터시트 값에서 IDD0 < IDD3N 이므로 그 잔차는 **음수**가 됐다.
      //
      // 바꾼 모델 (두 데이터시트 앵커를 모두 정확히 재현한다):
      //   P(t) = P2N + (P3N - P2N) x (열린 뱅크 수 / N)
      //        열린 수 0  -> P2N   (IDD2N 조건)
      //        열린 수 N  -> P3N   (IDD3N 조건)
      //   ACT-PRE 한 쌍 = P0 x tRC - [ P2N x tRC + (P3N - P2N) x tRAS / N ]
      //        = IDD0 루프의 실측 에너지에서, 그 루프 동안 이 모델이 이미 문 배경을 뺀 값.
      //   -> nACT == nPRE 이면 위 두 항의 합이 정확히 그 값이 된다 (아래 분할).
      //
      // ⚠ RD/WR 은 **그대로 둔다.** IDD4R/IDD4W 의 조건이 축자로 "All banks open" 이므로
      //   그 증분의 기준선은 IDD3N 이 맞다.
      // ⚠ REF 도 그대로 둔다. `REFab`~`REFab_end` 구간은 active/idle 어느 쪽에도
      //   들어가지 않으므로 (power.h) IDD5B 를 생으로 무는 것이 이중 계상이 아니다.
      const double N_banks = (double) m_organization.count[m_levels["bank"]]
                           * (double) m_organization.count[m_levels["bankgroup"]];
      // [E-38] 세 레일을 함께 센다. IDDQ 의 측정 조건이 대응 IDD 와 같으므로
      //   (Table 387 "Same conditions as ..."), 상태별 전력에 VDDQ 항을 더하기만 하면
      //   E-37 의 분해가 그대로 성립한다 — 기준선도, 창도 바뀌지 않는다.
      const double P2N = VE("VDD") * CE("IDD2N") + VE("VPP") * CE("IPP2N")
                       + VE("VDDQ") * CE("IDDQ2N");
      const double P3N = VE("VDD") * CE("IDD3N") + VE("VPP") * CE("IPP3N")
                       + VE("VDDQ") * CE("IDDQ3N");
      const double P0  = VE("VDD") * CE("IDD0")  + VE("VPP") * CE("IPP0")
                       + VE("VDDQ") * CE("IDDQ0");
      const double total_cycles = (double)(rank_stats.active_cycles + rank_stats.idle_cycles);

      // 불변식: 랭크가 활성인 동안 최소 1 뱅크는 열려 있고 최대 N 뱅크다.
      //   위반 = 열린 수를 바꾸는 명령에 랭크 전력 람다가 **안 걸렸다**는 뜻이다.
      //   그 누락은 조용하고, 결과는 배경 에너지가 틀린 채 그럴듯한 값이 된다.
      if (rank_stats.open_bank_cycles < (double)rank_stats.active_cycles - 1e-6 ||
          rank_stats.open_bank_cycles > (double)rank_stats.active_cycles * N_banks + 1e-6) {
        throw ConfigurationError(
            "In \"{}\", open_bank_cycles {:.0f} is outside [active_cycles {}, "
            "active_cycles x banks {:.0f}] for rank {}. A command that changes the open "
            "bank count has no rank-level power lambda registered.",
            get_name(), rank_stats.open_bank_cycles, rank_stats.active_cycles,
            (double)rank_stats.active_cycles * N_banks, rank_stats.rank_id);
      }

      // ---- [E-38] 레일별로 **같은 식을 돈다.** 합이 총합이다. ----------------
      //   식이 한 곳에만 존재하도록 루프로 만들었다. 레일 기여를 스크립트가 따로
      //   계산하면 같은 양에 두 진실이 생긴다 (초고 §6-A 가 그 사례다).
      //   모든 항이 레일에 대해 **선형**이므로 (V x I 형태) 분해가 정확하다.
      static constexpr const char* RAIL_V[3] = {"VDD", "VPP", "VDDQ"};
      static constexpr const char* RAIL_I[3] = {"IDD", "IPP", "IDDQ"};
      double rail_e[3] = {0.0, 0.0, 0.0};
      double rail_burst[3] = {0.0, 0.0, 0.0};
      double pre_bg = 0.0, act_bg = 0.0, cmd_e = 0.0, rfm_e = 0.0;

      const double n_act = (double) rank_stats.cmd_counters[m_cmds_counted("ACT")];
      const double n_pre = (double) rank_stats.cmd_counters[m_cmds_counted("PRE")];
      const double n_rd  = (double) rank_stats.cmd_counters[m_cmds_counted("RD")];
      const double n_wr  = (double) rank_stats.cmd_counters[m_cmds_counted("WR")];
      const double n_ref = (double) rank_stats.cmd_counters[m_cmds_counted("REF")];
      const double n_rfm = (double) rank_stats.cmd_counters[m_cmds_counted("RFM")];

      for (int r = 0; r < 3; r++) {
        const double V = VE(RAIL_V[r]);
        auto C = [&](const char* state) {
          return m_current_vals(std::string(RAIL_I[r]) + state);
        };
        const double p2n = V * C("2N");
        const double p3n = V * C("3N");
        const double p0  = V * C("0");
        const double k_act = (p0 - p2n) - (p3n - p2n) / N_banks;

        const double e_pre_bg = p2n * total_cycles * tCK_ns / 1E3;
        const double e_act_bg = (p3n - p2n) * (rank_stats.open_bank_cycles / N_banks)
                                  * tCK_ns / 1E3;
        const double e_act = k_act      * n_act * TS("nRAS")   * tCK_ns / 1E3;
        const double e_pre = (p0 - p2n) * n_pre * TS("nRP")    * tCK_ns / 1E3;
        const double e_rd  = V * (C("4R") - C("3N")) * n_rd  * TS("nBL")    * tCK_ns / 1E3;
        const double e_wr  = V * (C("4W") - C("3N")) * n_wr  * TS("nBL")    * tCK_ns / 1E3;
        const double e_ref = V * C("5B")             * n_ref * TS("nRFC1")  * tCK_ns / 1E3;
        const double e_rfm = k_act * num_bankgroups  * n_rfm * TS("nRFMsb") * tCK_ns / 1E3;

        pre_bg += e_pre_bg;
        act_bg += e_act_bg;
        cmd_e  += e_act + e_pre + e_rd + e_wr + e_ref + e_rfm;
        rfm_e  += e_rfm;
        rail_e[r] = e_pre_bg + e_act_bg + e_act + e_pre + e_rd + e_wr + e_ref + e_rfm;
        rail_burst[r] = e_rd + e_wr;
      }

      rank_stats.pre_background_energy = pre_bg;   // 바닥: all-banks-closed 조건
      rank_stats.act_background_energy = act_bg;   // 증분: 열린 뱅크 비율
      rank_stats.total_background_energy = act_bg + pre_bg;
      rank_stats.total_cmd_energy = cmd_e;

      s_rail_energy_VDD  += rail_e[0];
      s_rail_energy_VPP  += rail_e[1];
      s_rail_energy_VDDQ += rail_e[2];
      s_rail_burst_VDD  += rail_burst[0];
      s_rail_burst_VPP  += rail_burst[1];
      s_rail_burst_VDDQ += rail_burst[2];

      // 이 저장소가 쓰는 모든 [DS] preset 에서 두 계수는 양수다. 음수면 새 부품이
      // 또 다른 전제를 깬 것이므로 **조용히 넘기지 않는다** (E-37 이 그렇게 발견됐다).
      if ((P0 - P2N) - (P3N - P2N) / N_banks < 0 || (P0 - P2N) < 0) {
        throw ConfigurationError(
            "In \"{}\", ACT/PRE command energy would be negative (P0 {:.2f}, P2N {:.2f}, "
            "P3N {:.2f} mW, {} banks/rank). IDD0 is measured with one bank active and the "
            "rest closed, so it must exceed the all-banks-closed standby IDD2N.",
            get_name(), P0, P2N, P3N, (int)N_banks);
      }

      rank_stats.total_energy = rank_stats.total_background_energy + rank_stats.total_cmd_energy;

      s_total_background_energy += rank_stats.total_background_energy;
      s_total_cmd_energy += rank_stats.total_cmd_energy;
      s_total_energy += rank_stats.total_energy;
      s_total_rfm_energy += rfm_e;

      s_total_rfm_cycles[rank_stats.rank_id] = rank_stats.cmd_counters[m_cmds_counted("RFM")] * TS("nRFMsb");
    }
};


}        // namespace Ramulator
