#include "dram/dram.h"
#include "dram/lambdas.h"
#include <iomanip>

// #define PRINT_DEBUG
// #define DEBUG_POWER

#ifdef PRINT_DEBUG
#define DEBUG_PRINT(clk, unit_str, ch, pch, msg) do { std::cout <<"["<<clk<<"]["<<unit_str<<"] CH["<<ch<<"] PCH["<<pch<<"]"<<msg<<std::endl; } while(0)
#else
#define DEBUG_PRINT(clk, unit_str, ch, pch, msg) do {} while(0)
#endif

// #define PCH_DEBUG

namespace Ramulator {

class DDR5PCH : public IDRAM, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IDRAM, DDR5PCH, "DDR5-pCH", "DDR5 Device Model with Pseudo Channel")
  private:
    int m_RH_radius = -1;

    struct CmdIds {
      int ACT = -1;
      int P_ACT = -1;
      int PRE = -1;
      int PREA = -1;
      int PREsb = -1;
      int P_PRE = -1;
      int RD = -1;
      int WR = -1;
      int RDA = -1;
      int WRA = -1;
      int PRE_RD = -1;
      int PRE_WR = -1;
      int POST_RD = -1;
      int POST_WR = -1;
      int PRE_RDA = -1;
      int POST_WRA = -1;
      int NDP_DRAM_RD = -1;
      int NDP_DRAM_WR = -1;
      int NDP_DRAM_RDA = -1;
      int NDP_DRAM_WRA = -1;
      int NDP_DB_RD = -1;
      int NDP_DB_WR = -1;
      int REFab = -1;
      int REFsb = -1;
      int REFab_end = -1;
      int REFsb_end = -1;
    };    

    CmdIds m_cmds;        

  public:
    // Add pCH-NI (narrow-I/O == Off-PCB I/O) and pCH-WI (Wide-I/O == On-PCB I/O)
    // pCH-nI and PCH-wI must be 1
    inline static const std::map<std::string, Organization> org_presets = {
      //   name             density  DQ   Ch pCH nI wI Ra Bg Ba   Ro     Co
      {"DDR5_8Gb_x4",      {8<<10,   4,  {1, 1,  1, 1, 1, 8, 2,   1<<16, 1<<11}}},
      {"DDR5_8Gb_x8",      {8<<10,   8,  {1, 1,  1, 1, 1, 8, 2,   1<<16, 1<<10}}},
      {"DDR5_8Gb_x16",     {8<<10,   16, {1, 1,  1, 1, 1, 4, 2,   1<<16, 1<<10}}},
      {"DDR5_16Gb_x4",     {16<<10,  4,  {1, 1,  1, 1, 1, 8, 4,   1<<16, 1<<11}}},
      {"DDR5_16Gb_x8",     {16<<10,  8,  {1, 1,  1, 1, 1, 8, 4,   1<<16, 1<<10}}},
      {"DDR5_16Gb_x16",    {16<<10,  16, {1, 1,  1, 1, 1, 4, 4,   1<<16, 1<<10}}},
      {"DDR5_16Gb_DBX_x4", {16<<10,  4,  {1, 1,  1, 1, 1, 8, 4,   1<<16, 1<<11}}},
      {"DDR5_16Gb_DBX_x8", {16<<10,  4,  {1, 1,  1, 1, 1, 8, 4,   1<<16, 1<<11}}},
      {"DDR5_16Gb_DBX_x16",{16<<10,  4,  {1, 1,  1, 1, 1, 4, 4,   1<<16, 1<<12}}},      
      {"DDR5_32Gb_x4",     {32<<10,  4,  {1, 1,  1, 1, 1, 8, 4,   1<<17, 1<<11}}},
      {"DDR5_32Gb_x8",     {32<<10,  8,  {1, 1,  1, 1, 1, 8, 4,   1<<17, 1<<10}}},
      {"DDR5_32Gb_x16",    {32<<10,  16, {1, 1,  1, 1, 1, 4, 4,   1<<17, 1<<10}}},

      // {"DDR5_64Gb_x4",  {64<<10,  4,  {1, 1, 8, 4, 1<<18, 1<<11}}},
      // {"DDR5_64Gb_x8",  {64<<10,  8,  {1, 1, 8, 4, 1<<18, 1<<10}}},
      // {"DDR5_64Gb_x16", {64<<10,  16, {1, 1, 4, 4, 1<<18, 1<<10}}},
    };
    // tCCD_S_WTR = CWL + BL/2 + max(4ntCK,2.5ns)
    inline static const std::map<std::string, std::vector<int>> timing_presets = {
      //   name         rate   nBL  nCL nRCD   nRP  nRAS   nRC   nWR  nRTP nCWL nPPD nCCDS nCCDS_WR nCCDS_WTR      nCCDS_WTR_WI nCCDL nCCDL_WR  nCCDL_WTR      nCCDL_WTR_WI nRRDS nRRDL nFAW nRFC1 nRFC2 nRFCsb nREFI nREFSBRD nRFM1 nRFM2 nRFMsb nDRFMab nDRFMsb nCS, tCK_ps
      {"DDR5_3200AN",  {3200,   8,  24,  24,   24,   52,   75,   48,   12,  22,  2,    8,     8,     22+(4*8)+4,   22+(1*8)+4,  8,    32,       22+(4*8)+16,   22+(1*8)+16,   8,   -1,   -1,  -1,   -1,   -1,    -1,     30,    -1,   -1,   -1,     -1,     -1,    2,   625}},
      {"DDR5_3200BN",  {3200,   8,  26,  26,   26,   52,   77,   48,   12,  24,  2,    8,     8,     24+(4*8)+4,   24+(1*8)+4,  8,    32,       24+(4*8)+16,   24+(1*8)+16,   8,   -1,   -1,  -1,   -1,   -1,    -1,     30,    -1,   -1,   -1,     -1,     -1,    2,   625}},
      {"DDR5_3200C",   {3200,   8,  28,  28,   28,   52,   79,   48,   12,  26,  2,    8,     8,     26+(4*8)+4,   26+(1*8)+4,  8,    32,       26+(4*8)+16,   26+(1*8)+16,   8,   -1,   -1,  -1,   -1,   -1,    -1,     30,    -1,   -1,   -1,     -1,     -1,    2,   625}},
      {"DDR5_4800B",   {4800,   8,  40,  39,   39,   77,   116,  72,   18,  38,  2,    8,     8,     38+(4*8)+6,   38+(1*8)+4,  8,    49,       38+(4*8)+24,   38+(1*8)+24,   8,   -1,   -1,  -1,   -1,   -1,    -1,     30,    -1,   -1,   -1,     -1,     -1,    2,   416}},
      {"DDR5_6400AN",  {6400,   8,  46,  46,   46,   103,  149,  97,   25,  44,  2,    8,     8,     44+(4*8)+9,   44+(1*8)+9,  8,    65,       44+(4*8)+33,   44+(1*8)+33,   8,   -1,   -1,  -1,   -1,   -1,    -1,     30,    -1,   -1,   -1,     -1,     -1,    2,   312}},
      {"DDR5_7200AN",  {7200,   8,  52,  52,   52,   116,  168,  109,  28,  50,  2,    8,     8,     50+(4*8)+9,   50+(1*8)+9,  10,   73,       50+(4*8)+37,   50+(1*8)+37,   8,   -1,   -1,  -1,   -1,   -1,    -1,     30,    -1,   -1,   -1,     -1,     -1,    2,   277}},
      {"DDR5_8000AN",  {8000,   8,  56,  56,   56,   128,  184,  120,  30,  54,  4,    8,     8,     54+(4*8)+8,   54+(1*8)+8,  20,   80,       54+(4*8)+40,   54+(1*8)+40,   8,   -1,   -1,  -1,   -1,   -1,    -1,     30,    -1,   -1,   -1,     -1,     -1,    2,   250}},
      {"DDR5_8800AN",  {8800,   8,  62,  62,   62,   141,  204,  133,  34,  60,  4,    8,     8,     60+(4*8)+6,   60+(1*8)+6,  23,   89,       60+(4*8)+45,   60+(1*8)+45,   8,   -1,   -1,  -1,   -1,   -1,    -1,     30,    -1,   -1,   -1,     -1,     -1,    2,   227}},      
    };

    inline static const std::map<std::string, std::vector<double>> voltage_presets = {
      //   name          VDD      VPP
      {"Default",       {1.1,     1.8}},
    };

    inline static const std::map<std::string, std::vector<double>> current_presets = {
      // name           IDD0  IDD2N   IDD3N   IDD4R   IDD4W   IDD5B   IPP0  IPP2N  IPP3N  IPP4R  IPP4W  IPP5B
      {"Default",       {60,   50,     55,     145,    145,    362,     3,    3,     3,     3,     3,     48}},
      {"DDR5_4800x4",   {103,  92,     142,    318,    345,    277,     8,    7,     7,     9,     36,    28}},
      {"DDR5_4800x8",   {103,  92,     142,    377,    359,    277,     8,    7,     7,     9,     37,    28}},
      {"DDR5_4800x16",  {122,  92,     142,    530,    479,    277,     10,   7,     7,     9,     64,    28}},
    };

    /*
        16Gb DDR5 SDRAM (MT60B4G4, MT60B2G8, MT60B1G16) -48B Speed Grade, 4800B nCL-nRCD-nRP (40-39-39) 
        (x4/x8/x16)
        - IDD0: 103/103/122 
        - IDD2N: 92
        - IDD3N: 142
        - IDD4R: 318/377/530
        - IDD4W: 345/359/479
        - IDD5B: 277
        - IPP0: 8/8/10
        - IPP2N: 6
        - IPP3N: 7
        - IPP4R: 9
        - IPP4W: 36/37/64
        - IPP5B: 28
    */
  /************************************************
   *                Organization
   ***********************************************/   
    const int m_internal_prefetch_size = 16;

    inline static constexpr ImplDef m_levels = {
      "channel", "pseudochannel", "narrowio", "wideio", "rank", "bankgroup", "bank", "row", "column",    
    };


  /************************************************
   *             Requests & Commands
   ***********************************************/
   // P_ACT: Pseudo-ACT 
   // Pair 
   // - P_ACT - PRE_WR or POST_RD
   // - ACT   - WR/WRA or RD/RDA 
   // - ACT   - POST_WR/POST_WRA or PRE_RD/PRE_RDA   
    inline static constexpr ImplDef m_commands = {
      "ACT",         "P_ACT",
      "PRE",         "PREA",        "PREsb",      "P_PRE",
      "RD",          "WR",          "RDA",        "WRA",
      "PRE_RD",      "PRE_WR",      "PRE_RDA",   
      "POST_RD",     "POST_WR",     "POST_WRA",
      "NDP_DRAM_RD", "NDP_DRAM_WR", "NDP_DRAM_RDA", "NDP_DRAM_WRA",
      "NDP_DB_RD",   "NDP_DB_WR",
      "REFab",       "REFsb",       "REFab_end", "REFsb_end",
      // "RFMab",  "RFMsb", "RFMab_end", "RFMsb_end",
      // "DRFMab", "DRFMsb", "DRFMab_end", "DRFMsb_end",
    };
    // NDP_DB_RD   == POST_RD, NDP_DB_WR   == PRE_WR
    // NDP_DRAM_RD == PRE_RD,  NDP_DRAM_WR == POST_WR 

    /*
      DDR Command
      - RD/WR (DRAM->DB->MC)/(MC->DB->DRAM)
      - PRE/POST RD/WR (MC->DB)/(DB->DRAM)/(DRAM->DB)/(DB->MC)
      - NDP_DRAM_RD/WR (DRAM->DB)/(DB->DRAN)
      - NDP_DB_RD/WR (DB->MC)/(MC->DB)

      BCOM Command
      N: NDP BCOM
      PP: is_PRE/POST
      P: is_PRE
      BI: Buffer Index for Pre/Post Request
      R: Reserved
      ID: NDP Exeuction ID
      C: Column Address
      NT: NDP Type(CONF_REG, INST_MEM, DAT_MEM)
      - DRAM_RD     : 2 cycle : BCOM_RD(3'b011)  → {N(1'b0),PP(1'b0),BL}
      - DRAM_WR     : 2 cycle : BCOM_WR(3'b010)  → {N(1'b0),PP(1'b0),BL}
      - PRE_RD      : 4 cycle : BCOM_RD(3'b011)  → {N(1'b0),PP(1'b1),BL} → {P(1'b1), BI2, BI1} → {BI1, BI0, R}
      - POST_RD     : 4 cycle : BCOM_RD(3'b011)  → {N(1'b0),PP(1'b1),BL} → {P(1'b0), BI2, BI1} → {BI1, BI0, R}
      - PRE_WR      : 4 cycle : BCOM_WR(3'b010)  → {N(1'b0),PP(1'b1),BL} → {P(1'b1), BI2, BI1} → {BI1, BI0, R}
      - POST_WR     : 4 cycle : BCOM_WR(3'b010)  → {N(1'b0),PP(1'b1),BL} → {P(1'b0), BI2, BI1} → {BI1, BI0, R}
      | MC - 2 cc - RCD - 4 cc - DB - max 7 cc - BUF in NDP - 4 cc - DB | 
      - NDP_DRAM_RD : 8 cycle : BCOM_RD(3'b011)  → {N(1'b1),PP(1'b0),BL} → {BG2, BG1, BG0}     → {BK1, BK0, R} → {ID2 ,ID1, ID0} → {C10, C9, C8} → {C7, C6, C5} → {C4, R, R}
      - NDP_DRAM_WR : 8 cycle : BCOM_WR(3'b010)  → {N(1'b1),PP(1'b0),BL} → {BG2, BG1, BG0}     → {BK1, BK0, R} → {ID2 ,ID1, ID0} → {C10, C9, C8} → {C7, C6, C5} → {C4, R, R}
      | MC - 2 cc - RCD - 8 cc - DB - max 7 cc - BCOM DEC of NDP - 4 cc - REG/SRAM - 4 cc - BUF - 4 cc - ECC - 4 cc - O.H (bypass) - DB | 31? (Support Only CWL > 32)
      - NDP_DB_RD   : 8 cycle : BCOM_RFU(3’b100) → {RW(1’b1), BK1, BK0}  → {BG2, BG1, BG0}     → {C10, C9, C8} → {C7, C6, C5}    → {C4, R, R}    → {R, R, R}    → {R, R, R}
      | MC - 2 cc - RCD - 8 cc - DB - max 7 cc - BCOM DEC of NDP - 4 cc - REG/SRAM - 4 cc - BUF - 4 cc - O.H (bypass) - DB | total 27 cycle (Support Only CL > 28) 
      - NDP_DB_WR   : 8 cycle : BCOM_RFU(3’b100) → {RW(1’b0), BK1, BK0}  → {BG2, BG1, BG0}     → {C10, C9, C8} → {C7, C6, C5}    → {C4, R, R}    → {R, R, R}    → {R, R, R}
    */
   

    inline static const ImplLUT m_command_scopes = LUT (
      m_commands, m_levels, {
        {"ACT",     "row"},        {"P_ACT",     "row"},
        {"PRE",     "bank"},       {"PREA",    "rank"},       {"PREsb",     "bank"},       {"P_PRE",    "bank"},
        {"RD",      "column"},     {"WR",      "column"},     {"RDA",       "column"},     {"WRA",        "column"},
        {"PRE_RD",  "column"},     {"PRE_RDA",   "column"},     
        {"POST_WR", "column"},     {"POST_WRA",  "column"},
        {"PRE_WR",  "rank"},       {"POST_RD", "rank"},
        {"NDP_DRAM_RD", "column"}, {"NDP_DRAM_WR", "column"}, {"NDP_DRAM_RDA",  "column"}, {"NDP_DRAM_WRA",  "column"},
        {"NDP_DB_RD", "column"},   {"NDP_DB_WR", "column"}, 
        {"REFab",   "rank"},       {"REFsb",   "bank"},       {"REFab_end", "rank"},       {"REFsb_end",  "bank"},
        // {"RFMab",  "rank"},  {"RFMsb",  "bank"}, {"RFMab_end",  "rank"},  {"RFMsb_end",  "bank"},
        // {"DRFMab", "rank"},  {"DRFMsb", "bank"}, {"DRFMab_end", "rank"},  {"DRFMsb_end", "bank"},
      }
    );

    inline static const ImplLUT m_command_meta = LUT<DRAMCommandMeta> (
      m_commands, {
                      // open?   close?   access?  refresh?
        {"ACT",         {true,   false,   false,   false}},
        {"P_ACT",       {true,   false,   false,   false}},
        {"PRE",         {false,  true,    false,   false}},
        {"PREA",        {false,  true,    false,   false}},
        {"PREsb",       {false,  true,    false,   false}},
        {"P_PRE",       {false,  true,    false,   false}},
        {"RD",          {false,  false,   true,    false}},
        {"WR",          {false,  false,   true,    false}},
        {"RDA",         {false,  true,    true,    false}},
        {"WRA",         {false,  true,    true,    false}},
        {"PRE_RD",      {false,  false,   true,    false}},
        {"PRE_WR",      {false,  false,   false,   false}},
        {"POST_RD",     {false,  false,   false,   false}},
        {"POST_WR",     {false,  false,   true,    false}},
        {"PRE_RDA",     {false,  true,    true,    false}},
        {"POST_WRA",    {false,  true,    true,    false}},
        {"NDP_DRAM_RD", {false,  false,   true,    false}},
        {"NDP_DRAM_WR", {false,  false,   true,    false}},
        {"NDP_DRAM_RDA",{false,  true,    true,    false}},
        {"NDP_DRAM_WRA",{false,  true,    true,    false}},
        {"NDP_DB_RD",   {false,  false,   false,   false}},
        {"NDP_DB_WR",   {false,  false,   false,   false}},
        {"REFab",       {false,  false,   false,   true }},
        {"REFsb",       {false,  false,   false,   true }},
        {"REFab_end",   {false,  true,    false,   false}},
        {"REFsb_end",   {false,  true,    false,   false}},
        // {"RFMab",       {false,  false,   false,   true }},
        // {"RFMsb",       {false,  false,   false,   true }},
        // {"RFMab_end",   {false,  true,    false,   false}},
        // {"RFMsb_end",   {false,  true,    false,   false}},
        // {"DRFMab",      {false,  false,   false,   true }},
        // {"DRFMsb",      {false,  false,   false,   true }},
        // {"DRFMab_end",  {false,  true,    false,   false}},
        // {"DRFMsb_end",  {false,  true,    false,   false}},
      }
    );

    inline static constexpr ImplDef m_requests = {
      "read", "write", 
      "all-bank-refresh", "same-bank-refresh", 
      // "rfm", "same-bank-rfm",
      // "directed-rfm", "same-bank-directed-rfm",
      "open-row", "close-row",
      "ndp-db-read",   "ndp-db-write",
      "ndp-dram-read", "ndp-dram-write",
    };

    inline static const ImplLUT m_request_translations = LUT (
      m_requests, m_commands, {
        {"read", "RD"}, {"write", "WR"}, 
        {"all-bank-refresh", "REFab"}, {"same-bank-refresh", "REFsb"}, 
        // {"rfm", "RFMab"}, {"same-bank-rfm", "RFMsb"}, 
        // {"directed-rfm", "DRFMab"}, {"same-bank-directed-rfm", "DRFMsb"}, 
        {"open-row", "ACT"}, {"close-row", "PRE"},
        {"ndp-db-read", "NDP_DB_RD"}, {"ndp-db-write", "NDP_DB_WR"},
        {"ndp-dram-read", "NDP_DRAM_RD"}, {"ndp-dram-write", "NDP_DRAM_WR"},
      }
    );

  /************************************************
   *                   Timing
   ***********************************************/
    inline static constexpr ImplDef m_timings = {
      "rate", 
      "nBL", "nCL", "nRCD", "nRP", "nRAS", "nRC", "nWR", "nRTP", "nCWL",
      "nPPD",
      "nCCDS", "nCCDS_WR", "nCCDS_WTR", "nCCDS_WTR_WI",
      "nCCDL", "nCCDL_WR", "nCCDL_WTR", "nCCDL_WTR_WI",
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
    inline static constexpr ImplDef m_voltages = {
      "VDD", "VPP"
    };
    
    inline static constexpr ImplDef m_currents = {
      "IDD0", "IDD2N", "IDD3N", "IDD4R", "IDD4W", "IDD5B",
      "IPP0", "IPP2N", "IPP3N", "IPP4R", "IPP4W", "IPP5B"
    };

    inline static constexpr ImplDef m_cmds_counted = {
      "ACT", "PRE", "RD", "WR", "REF", "RFM", "DRAM2DB_RD", "DB2DRAM_WR", "DB2MC_RD", "MC2DB_WR", "NDP_DRAM2DB_RD", "NDP_DB2DRAM_WR",
    };

  /************************************************
   *                 Node States
   ***********************************************/
    inline static constexpr ImplDef m_states = {
       "Opened", "Closed", "PowerUp", "N/A", "Refreshing"
    };

    inline static constexpr ImplDef m_f_states = {
      "Opened", "Closed", "N/A"
    };

    inline static const ImplLUT m_init_states = LUT (
      m_levels, m_states, {
        {"channel",         "N/A"}, 
        {"pseudochannel",   "N/A"}, 
        {"narrowio",        "N/A"}, 
        {"wideio",          "N/A"}, 
        {"rank",            "PowerUp"},
        {"bankgroup",       "N/A"},
        {"bank",            "Closed"},
        {"row",             "Closed"},
        {"column",          "N/A"},
      }
    );

    inline static const ImplLUT m_init_f_states = LUT (
      m_levels, m_states, {
        {"channel",         "N/A"}, 
        {"pseudochannel",   "N/A"}, 
        {"narrowio",        "N/A"}, 
        {"wideio",          "N/A"}, 
        {"rank",            "N/A"},
        {"bankgroup",       "N/A"},
        {"bank",            "Closed"},
        {"row",             "Closed"},
        {"column",          "N/A"},
      }
    );

    inline static constexpr ImplDef m_ndp_status = {
      "idle", "run", "barrier", "wait_done", "self_exec_wait", "self_exec", "self_exec_done", "self_exec_barrier", "done"
    };

    // inline static constexpr ImplDef m_ndp_inst_op = {
    //   "LOAD", "LOAD_ADD", "LOAD_MUL", "ADD", "MUL", "V_RED",  "S_RED", "MAC",
    //   "T_ADD", "T_MUL", "T_V_RED", "T_S_RED", "T_MAC", 
    //   "WBD", "BARRIER", "EXIT"
    // };

  //  inline static const ImplLUT m_ndp_inst_op_translate = LUT (
  //   m_ndp_inst_op, int, {
  //     {"LOAD"     ,0 }, 
  //     {"LOAD_ADD" ,1 }, 
  //     {"LOAD_MUL" ,2 }, 
  //     {"ADD"      ,3 }, 
  //     {"MUL"      ,4 }, 
  //     {"V_RED"    ,5 },  
  //     {"S_RED"    ,6 }, 
  //     {"MAC"      ,7},
  //     {"T_ADD"    ,16 }, 
  //     {"T_MUL"    ,17 }, 
  //     {"T_V_RED"  ,18 }, 
  //     {"T_S_RED"  ,19 }, 
  //     {"T_MAC"    ,20 }, 
  //     {"WBD"      ,32 }, 
  //     {"BARRIER"  ,33 }, 
  //     {"EXIT"     ,34 }
  //   }
  // );
  inline static const std::map<std::string, int> m_ndp_inst_op = {
    {"LOAD"           ,0 }, 
    {"LOAD_ADD"       ,1 }, 
    {"LOAD_MUL"       ,2 }, 
    {"ADD"            ,3 }, 
    {"MUL"            ,4 }, 
    {"V_RED"          ,5 },  
    {"S_RED"          ,6 }, 
    {"MAC"            ,7 },
    {"SCALE_ADD"      ,8 },
    {"SUB_MUL_S_RED"  ,9 },
    {"T_ADD"          ,16 },
    {"T_MUL"          ,17 }, 
    {"T_V_RED"        ,18 }, 
    {"T_S_RED"        ,19 },
    {"T_MAC"          ,20 },
    {"T_MUL_REC"      ,21 },
    {"WBD"            ,32 },
    {"BARRIER"        ,48 }, 
    {"EXIT"           ,49 },    
    {"SELF_EXEC_ON"   ,50 },    
    {"SELF_EXEC_OFF"  ,51 },
    {"LOOP"           ,52 }   
  };  

  inline static const std::map<std::string, int> m_ndp_ops = {
    {"ACC_BUF"           ,0 }, 
    {"ADD"               ,1 }, 
    {"MUL"               ,2 },
    {"ADDTree"           ,3 },
    {"IMPL_EXEC"         ,4 },
  };     

  public:
    struct Node : public DRAMNodeBase<DDR5PCH> {
      Node(DDR5PCH* dram, Node* parent, int level, int id) : DRAMNodeBase<DDR5PCH>(dram, parent, level, id) {};
    };
    Logger_t m_logger;

    std::vector<Node*> m_channels;
    
    FuncMatrix<ActionFunc_t<Node>>  m_actions;
    FuncMatrix<PreqFunc_t<Node>>    m_preqs;
    FuncMatrix<RowhitFunc_t<Node>>  m_rowhits;
    FuncMatrix<RowopenFunc_t<Node>> m_rowopens;
    FuncMatrix<PowerFunc_t<Node>>   m_powers;

    double s_total_rfm_energy = 0.0;

    std::vector<size_t> s_total_rfm_cycles;
    std::vector<bool>   each_pch_refreshing;
    int num_pseudo_ch = 0; 
    std::vector<int> db_prefetch_cnt_per_pch;
    std::vector<int> db_prefetch_rd_cnt_per_pch;
    std::vector<int> db_prefetch_wr_cnt_per_pch;
    std::vector<int> pre_wr_cnt_per_ch;
    std::vector<int> post_wr_cnt_per_ch;

    std::vector<std::vector<bool>> need_be_open_per_bank;
    int m_num_channels;          
    int m_num_pseudochannel;     
    int m_num_ranks;             
    int m_num_bankgroups;        
    int m_num_banks;             
    bool m_use_pch;
    bool m_use_prefetch;
    int dq_scaling;
    int io_boost;
    std::vector<bool> m_high_pri_prefetch;
    std::vector<int>  m_db_prefetch_mode;

    const int MODE_PRE_RD  = 0;
    const int MODE_POST_RD = 1;
    const int MODE_PRE_WR  = 2;
    const int MODE_POST_WR = 3;

    int ndp_access_row; 
    int ndp_ctrl_access_bk;
    int ndp_ctrl_access_bg; 
    int ndp_ins_mem_access_bk;
    int ndp_ins_mem_access_bg;
    int ndp_dat_mem_access_bk;
    int ndp_dat_mem_access_bg;    
    // NDP Unit per pch 
    std::vector<std::vector<uint64_t>>  ins_mem_per_pch;       // Instruction Memory of NDP Unit
    std::vector<std::vector<uint64_t>>  dat_mem_per_pch;       // Data Memory of NDP Unit
    std::vector<int>                    ndp_status_per_pch;    // Status Register of NDP Unit
    std::vector<int>                    ndp_pc_per_pch;        // Program Counter of NDP Unit
    std::vector<std::vector<Inst_Slot>> ndp_inst_slot_per_pch; // Running NDP Instruction Slot
    std::vector<int>                    loop_cnt_per_pch;      // Loop Counter of NDP Unit

    int m_num_ndp_inst_slot;
    // MC -> RCD -> DB Clock (Command Path from MC to NDP Unit)
    std::vector<std::vector<int>>                   pipe_ndp_latency_per_pch;
    std::vector<std::vector<int>>                   pipe_ndp_cmd_per_pch;
    std::vector<std::vector<AddrVec_t>>             pipe_ndp_addr_per_pch;
    std::vector<std::vector<int>>                   pipe_ndp_id_per_pch;
    std::vector<std::vector<bool>>                  pipe_ndp_payload_valid_per_pch;
    std::vector<bool>                               ndp_valid_per_pch;
    std::vector<int>                                ndp_cmd_per_pch;
    std::vector<AddrVec_t>                          ndp_addr_per_pch;    
    std::vector<int>                                ndp_id_per_pch;    
    std::vector<bool>                               ndp_payload_valid_per_pch;    
    std::vector<std::vector<std::vector<uint64_t>>> pipe_ndp_payload_per_pch;

    // ndp_op_cnt_per_pch[PCH_ID][OP]
    std::vector<std::vector<uint64_t>>               ndp_op_cnt_per_pch;
    std::vector<std::vector<int>>                    ndp_rd_config_reg_per_pch;
    // PCH-level DIMM-side NDP Controller Status Counter
    // pch_dsnc_status_cnt[PCH_ID][NDP_STATUS]
    // "idle", "run", "barrier", "wait_done", "self_exec_wait", "self_exec", "self_exec_done", "self_exec_barrier", "done"
    std::vector<std::vector<size_t>>                pch_dsnc_status_cnt;

    // NDP Segment Tracking (per pCH)
    // Tracks cycle counts for each RUN→BARRIER segment
    enum class NdpSegType { RD, WR, WAIT, SELF_EXEC, UNKNOWN };
    struct NdpSegment {
      int        seg_id;
      NdpSegType type;
      Clk_t      fetch_start;   // cycle when `run` entered (fetch phase begins)
      Clk_t      drain_start;   // cycle when `barrier` entered (drain phase begins)
      Clk_t      end;           // cycle when `barrier→run` or `done` (segment ends)
    };
    // Completed segments per pCH
    std::vector<std::vector<NdpSegment>>  ndp_segments_per_pch;
    // Current segment being tracked per pCH
    std::vector<NdpSegment>               ndp_cur_segment_per_pch;
    // Whether a segment is currently being tracked per pCH
    std::vector<bool>                     ndp_seg_tracking_per_pch;
    // Segment counter per pCH
    std::vector<int>                      ndp_seg_cnt_per_pch;
    // YAML option: enable NDP segment tracking (default false)
    bool m_ndp_seg_tracking_enable = false;

    static const char* ndp_seg_type_str(NdpSegType t) {
      switch(t) {
        case NdpSegType::RD:        return "RD";
        case NdpSegType::WR:        return "WR";
        case NdpSegType::WAIT:      return "WAIT";
        case NdpSegType::SELF_EXEC: return "SELF_EXEC";
        default:                    return "UNKNOWN";
      }
    }

    bool is_pch_error = false;
    int error_pch = -1;

    #ifdef PCH_DEBUG
    std::vector<std::vector<Inst_Slot>> ndp_inst_hist_per_pch; // Running NDP Instruction Slot
    int max_ndp_inst_hist = 32;

    int ch_idx = 0;
    int psuedo_ch_idx = 0;
    int bankgroup_idx = 0;
    int bank_idx = 0;
    int row_idx = 0;

    // CH, PCH, RANK, BG, BK, ROW
    std::map<std::tuple<int, int, int, int, int, int>, uint64_t> m_row_access_counts;    

    #endif 

    /*
      x4 DRAM: 8BG,4BK per BG --> 32 BK with 128 COL
        - CHx/PCHx/BK3/BG7/ROW(Highest Row): HSNC-Ctrl Reg
        - CHx/PCHx/BK3/BG6/ROW(Highest Row)/COL0-127: HSNC-AccessInfo Buf
        - CHv/PCHv/BK3/BG5/ROW(Highest Row)/COL0-127: DSNU-Ctrl Reg (8KB) 
        - CHv/PCHv/BK3/BG4/ROW(Highest Row)/COL0-127: Inst Memory (8KB/8KB)
        - CHv/PCHv/BK3/BG3/ROW(Highest Row)/COL0-127: Data Memory (8KB/32KB)
        - CHv/PCHv/BK3/BG2/ROW(Highest Row)/COL0-127: Data Memory (8KB/32KB)
        - CHv/PCHv/BK3/BG1/ROW(Highest Row)/COL0-127: Data Memory (8KB/32KB)
        - CHv/PCHv/BK3/BG0/ROW(Highest Row)/COL0-127: Data Memory (8KB/32KB)
        - CHv/PCHv/BK2/BG0-BG7/ROW(Highest Row)/COL0-127: Reserved
        - CHv/PCHv/BK1/BG0-BG7/ROW(Highest Row)/COL0-127: Reserved
        - CHv/PCHv/BK0/BG0-BG7/ROW(Highest Row)/COL0-127: Reserved
      x8 DRAM: 8BG,4BK per BG --> 32 BK with 128 COL
        - CHx/PCHx/BK3/BG7/ROW(Highest Row): HSNC-Ctrl Reg
        - CHx/PCHx/BK3/BG6/ROW(Highest Row)/COL0-127: HSNC-AccessInfo Buf
        - CHv/PCHv/BK3/BG5/ROW(Highest Row)/COL0-127: DSNU-Ctrl Reg (8KB) 
        - CHv/PCHv/BK3/BG4/ROW(Highest Row)/COL0-127: Inst Memory (8KB/8KB)
        - CHv/PCHv/BK3/BG3/ROW(Highest Row)/COL0-127: Data Memory (8KB/64KB)
        - CHv/PCHv/BK3/BG2/ROW(Highest Row)/COL0-127: Data Memory (8KB/64KB)
        - CHv/PCHv/BK3/BG1/ROW(Highest Row)/COL0-127: Data Memory (8KB/64KB)
        - CHv/PCHv/BK3/BG0/ROW(Highest Row)/COL0-127: Data Memory (8KB/64KB)
        - CHv/PCHv/BK2/BG4-BG7/ROW(Highest Row)/COL0-127: Reserved
        - CHv/PCHv/BK2/BG3/ROW(Highest Row)/COL0-127: Data Memory (8KB/64KB)
        - CHv/PCHv/BK2/BG2/ROW(Highest Row)/COL0-127: Data Memory (8KB/64KB)
        - CHv/PCHv/BK2/BG1/ROW(Highest Row)/COL0-127: Data Memory (8KB/64KB)
        - CHv/PCHv/BK2/BG0/ROW(Highest Row)/COL0-127: Data Memory (8KB/64KB)      
        - CHv/PCHv/BK1/BG0-BG7/ROW(Highest Row)/COL0-127: Reserved
        - CHv/PCHv/BK0/BG0-BG7/ROW(Highest Row)/COL0-127: Reserved      
      x16 DRAM: 4BG,4BK per BG --> 16 BK with 256 COL
        - CHx/PCHx/BK3/BG3/ROW(Highest Row): HSNC-Ctrl Reg
        - CHx/PCHx/BK3/BG2/ROW(Highest Row)/COL0-127: HSNC-AccessInfo Buf
        - CHv/PCHv/BK3/BG1/ROW(Highest Row)/COL0-127: DSNU-Ctrl Reg (8KB) 
        - CHv/PCHv/BK3/BG0/ROW(Highest Row)/COL0-127: Inst Memory (8KB/8KB)
        - CHv/PCHv/BK2/BG3/ROW(Highest Row)/COL0-255: Data Memory (16KB/128KB)
        - CHv/PCHv/BK2/BG2/ROW(Highest Row)/COL0-255: Data Memory (16KB/128KB)
        - CHv/PCHv/BK2/BG1/ROW(Highest Row)/COL0-255: Data Memory (16KB/128KB)
        - CHv/PCHv/BK2/BG0/ROW(Highest Row)/COL0-255: Data Memory (16KB/128KB)
        - CHv/PCHv/BK1/BG3/ROW(Highest Row)/COL0-255: Data Memory (16KB/128KB)
        - CHv/PCHv/BK1/BG2/ROW(Highest Row)/COL0-255: Data Memory (16KB/128KB)
        - CHv/PCHv/BK1/BG1/ROW(Highest Row)/COL0-255: Data Memory (16KB/128KB)
        - CHv/PCHv/BK1/BG0/ROW(Highest Row)/COL0-255: Data Memory (16KB/128KB)        
        - CHv/PCHv/BK0/BG0-BG3/ROW(Highest Row)/COL0-127: Reserved    
    */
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

      // NDP Unit tick()
      for(int ch=0;ch<m_num_channels;ch++) {
        for(int pch=0;pch<m_num_pseudochannel;pch++) {
          int pch_idx = ch*m_num_pseudochannel + pch;
          pch_dsnc_status_cnt[pch_idx][ndp_status_per_pch[pch_idx]]++;
        }
      }      
      
      if(m_clk%4 == 0) {
        // NDP Unit Clock is 1/4 of DRAM clock
        // iteration each channel and pseudo channel
        for(int ch=0;ch<m_num_channels;ch++) {
          for(int pch=0;pch<m_num_pseudochannel;pch++) {
            int pch_idx = ch*m_num_pseudochannel + pch;
            
            // self Execution Mode
            if((ndp_status_per_pch[pch_idx] == m_ndp_status("self_exec") || 
                ndp_status_per_pch[pch_idx] == m_ndp_status("self_exec_done") || 
                ndp_status_per_pch[pch_idx] == m_ndp_status("self_exec_barrier")) && 
                ndp_inst_slot_per_pch[pch_idx].size() != 0) {                  
                // Check whether the opcode is T_*
                if(ndp_inst_slot_per_pch[pch_idx][0].opcode == m_ndp_inst_op.at("T_ADD") ||
                   ndp_inst_slot_per_pch[pch_idx][0].opcode == m_ndp_inst_op.at("T_MUL") ||
                   ndp_inst_slot_per_pch[pch_idx][0].opcode == m_ndp_inst_op.at("T_V_RED") ||
                   ndp_inst_slot_per_pch[pch_idx][0].opcode == m_ndp_inst_op.at("T_S_RED") ||
                   ndp_inst_slot_per_pch[pch_idx][0].opcode == m_ndp_inst_op.at("T_MAC") ||
                   ndp_inst_slot_per_pch[pch_idx][0].opcode == m_ndp_inst_op.at("T_MUL_REC")) {
                  if(ndp_inst_slot_per_pch[pch_idx][0].opsize == ndp_inst_slot_per_pch[pch_idx][0].cnt) {
                    #ifdef PCH_DEBUG
                      if(ndp_inst_hist_per_pch[pch_idx].size() >= max_ndp_inst_hist) {
                        ndp_inst_hist_per_pch[pch_idx].erase(ndp_inst_hist_per_pch[pch_idx].begin() + 0);
                      }
                      ndp_inst_hist_per_pch[pch_idx].push_back(ndp_inst_slot_per_pch[pch_idx][0]);  
                    #endif
                    count_ndp_ops(ch,pch,ndp_inst_slot_per_pch[pch_idx][0].opcode,ndp_inst_slot_per_pch[pch_idx][0].opsize);                    
                    ndp_inst_slot_per_pch[pch_idx].erase(ndp_inst_slot_per_pch[pch_idx].begin() + 0);
                    DEBUG_PRINT(m_clk, "NDP Unit", ch, pch, " Remove Done Request (self_exec)!!");   
                  } else {
                    ndp_inst_slot_per_pch[pch_idx][0].cnt++;
                  }
                } else {
                  print_ndp_all_pch_status();
                  print_ndp_pch_inst_mem(pch_idx);                   
                  #ifdef PCH_DEBUG
                    is_pch_error = true;     
                    error_pch = pch_idx;
                    std::cout<<"["<<pch_idx<<"] Invalid NDP Command during self exec mode!" << std::endl;
                  #else
                    throw std::runtime_error("Invalid NDP Command during self exec mode!");
                  #endif 

                }
                
            }                               

            // Fetch Instruction from instruction memory
            if(ndp_status_per_pch[pch_idx] == m_ndp_status("run")) {     
              // NDP Status: RUN         
              if(ndp_inst_slot_per_pch[pch_idx].size() < m_num_ndp_inst_slot) {

                #ifdef PRINT_DEBUG
                std::cout<<"["<<m_clk<<"] CH["<<ch<<"] PCH["<<pch<<"] - ";
                #endif
                Inst_Slot inst = decoding_inst(ins_mem_per_pch[pch_idx][ndp_pc_per_pch[pch_idx]]);

                if(inst.opcode == m_ndp_inst_op.at("BARRIER")) {
                  ndp_status_per_pch[pch_idx] = m_ndp_status("barrier");
                  DEBUG_PRINT(m_clk, "NDP Unit", ch, pch," Status run -> barrier");
                  // Segment tracking: run → barrier (drain phase begins)
                  if (ndp_seg_tracking_per_pch[pch_idx]) {
                    ndp_cur_segment_per_pch[pch_idx].drain_start = m_clk;
                  }
                }
                else if(inst.opcode == m_ndp_inst_op.at("EXIT")) {
                  ndp_status_per_pch[pch_idx] = m_ndp_status("wait_done");
                  DEBUG_PRINT(m_clk, "NDP Unit", ch, pch," Status run -> wait_done");
                  // Segment tracking: run → wait_done (final drain)
                  if (ndp_seg_tracking_per_pch[pch_idx]) {
                    ndp_cur_segment_per_pch[pch_idx].drain_start = m_clk;
                  }
                }
                else if(inst.opcode == m_ndp_inst_op.at("SELF_EXEC_ON")) {
                  ndp_status_per_pch[pch_idx] = m_ndp_status("self_exec_wait");
                  DEBUG_PRINT(m_clk, "NDP Unit", ch, pch," Status run -> self_exec_wait");
                  // Segment tracking: end current segment at self_exec_wait, start SELF_EXEC segment
                  if (ndp_seg_tracking_per_pch[pch_idx]) {
                    ndp_cur_segment_per_pch[pch_idx].drain_start = m_clk;
                  }
                } else if(inst.opcode == m_ndp_inst_op.at("LOOP")) {
                  // Nothing
                }
                else {
                  // Debug check: wildcard same-id collision detection
                  // Two wildcard Inst_Slots with the same id must not coexist in the queue
                  // (MC does not guarantee cross-bank ordering → ambiguous matching)
                  if (inst.wildcard) {
                    for (int k = 0; k < (int)ndp_inst_slot_per_pch[pch_idx].size(); k++) {
                      if (ndp_inst_slot_per_pch[pch_idx][k].wildcard &&
                          ndp_inst_slot_per_pch[pch_idx][k].id == inst.id) {
                        std::cout << "[ERROR] Wildcard same-id collision at PCH " << pch_idx
                                  << ": existing slot[" << k << "] id=" << ndp_inst_slot_per_pch[pch_idx][k].id
                                  << " opcode=" << ndp_inst_slot_per_pch[pch_idx][k].opcode
                                  << ", new inst id=" << inst.id
                                  << " opcode=" << inst.opcode << std::endl;
                        throw std::runtime_error("Wildcard Inst_Slot same-id collision! Use BARRIER to serialize.");
                      }
                    }
                  }
                  ndp_inst_slot_per_pch[pch_idx].push_back(inst);
                  // Segment tracking: determine type from fetched instruction opcode
                  if (ndp_seg_tracking_per_pch[pch_idx] && ndp_cur_segment_per_pch[pch_idx].type == NdpSegType::UNKNOWN) {
                    if (inst.opcode == m_ndp_inst_op.at("WBD")) {
                      ndp_cur_segment_per_pch[pch_idx].type = NdpSegType::WR;
                    } else {
                      // LOAD, LOAD_ADD, LOAD_MUL, ADD, MUL, V_RED, S_RED, MAC, SCALE_ADD → RD
                      ndp_cur_segment_per_pch[pch_idx].type = NdpSegType::RD;
                    }
                  }
                }
                
                // Loop Control 
                if(inst.opcode == m_ndp_inst_op.at("LOOP")) {
                  if(loop_cnt_per_pch[pch_idx * 8 + inst.id] == inst.loop_cnt) {
                    DEBUG_PRINT(m_clk, "NDP Unit", ch, pch," Loop End"); 
                    loop_cnt_per_pch[pch_idx * 8 + inst.id] = 0;
                    ndp_pc_per_pch[pch_idx]++;
                    // std::cout<<m_clk<<" CH["<<ch<<"]PCH["<<pch<<"] Loop End Jump to next PC --> "<<ndp_pc_per_pch[pch_idx]<<std::endl;
                  }
                  else {
                    std::string msg = std::string(" Loop - jump to ") + std::to_string(inst.jump_pc) + std::string(" loop_cnt/Iteration :") + 
                    std::to_string(loop_cnt_per_pch[pch_idx * 8 + inst.id]) + std::string("/") + std::to_string(inst.loop_cnt);
                    DEBUG_PRINT(m_clk, "NDP Unit", ch, pch, msg); 
                    loop_cnt_per_pch[pch_idx * 8 + inst.id]++;
                    ndp_pc_per_pch[pch_idx] = inst.jump_pc;
                    // std::cout<<m_clk<<" CH["<<ch<<"]PCH["<<pch<<"]"<<msg<<std::endl;
                  }
                } else {
                  ndp_pc_per_pch[pch_idx]++;
                }
              }                                        
              // NDP Status: RUN END
            } else if(ndp_status_per_pch[pch_idx] == m_ndp_status("barrier")) {
              // NDP Status: Barrier
              if(ndp_inst_slot_per_pch[pch_idx].size() == 0) {
                ndp_status_per_pch[pch_idx] = m_ndp_status("run");
                DEBUG_PRINT(m_clk, "NDP Unit", ch, pch," Status barrier -> run");
                // Segment tracking: barrier → run (end current segment, start new)
                if (ndp_seg_tracking_per_pch[pch_idx]) {
                  ndp_cur_segment_per_pch[pch_idx].end = m_clk;
                  ndp_segments_per_pch[pch_idx].push_back(ndp_cur_segment_per_pch[pch_idx]);
                  ndp_seg_cnt_per_pch[pch_idx]++;
                  ndp_cur_segment_per_pch[pch_idx] = {ndp_seg_cnt_per_pch[pch_idx], NdpSegType::UNKNOWN, m_clk, 0, 0};
                }
              }

              // NDP Status: Barrier END
            } else if(ndp_status_per_pch[pch_idx] == m_ndp_status("wait_done")) {
              // NDP Status: Wait DONE
              if(ndp_inst_slot_per_pch[pch_idx].size() == 0) {
                ndp_status_per_pch[pch_idx] = m_ndp_status("done");
                DEBUG_PRINT(m_clk, "NDP Unit", ch, pch," Status wait_done -> done");
                // std::cout<<m_clk<<" - NDP Unit ["<<ch<<"]["<<pch<<"] Status DONE!"<<std::endl;
                // Segment tracking: wait_done → done (end final segment)
                if (ndp_seg_tracking_per_pch[pch_idx]) {
                  ndp_cur_segment_per_pch[pch_idx].end = m_clk;
                  ndp_segments_per_pch[pch_idx].push_back(ndp_cur_segment_per_pch[pch_idx]);
                  ndp_seg_cnt_per_pch[pch_idx]++;
                  ndp_seg_tracking_per_pch[pch_idx] = false;
                }
              }

              // NDP Status: Wait DONE END
            } else if(ndp_status_per_pch[pch_idx] == m_ndp_status("done")) {
              // NDP Status: Wait DONE
              ndp_pc_per_pch[pch_idx] = 0;
              ndp_status_per_pch[pch_idx] = m_ndp_status("idle");
              // NDP Status: Wait DONE END
            } else if(ndp_status_per_pch[pch_idx] == m_ndp_status("idle")) {
              // NDP Status: idle

              // NDP Status: idle END
            } else if(ndp_status_per_pch[pch_idx] == m_ndp_status("self_exec_wait")) {
              // NDP Status: Self NDP Execution Wait Until Previous Request all done
              if(ndp_inst_slot_per_pch[pch_idx].size() == 0) {
                ndp_status_per_pch[pch_idx] = m_ndp_status("self_exec");
                DEBUG_PRINT(m_clk, "NDP Unit", ch, pch," Status self_exec_wait -> self_exec");
                // Segment tracking: end previous segment (drained), start SELF_EXEC segment
                if (ndp_seg_tracking_per_pch[pch_idx]) {
                  ndp_cur_segment_per_pch[pch_idx].end = m_clk;
                  ndp_segments_per_pch[pch_idx].push_back(ndp_cur_segment_per_pch[pch_idx]);
                  ndp_seg_cnt_per_pch[pch_idx]++;
                  ndp_cur_segment_per_pch[pch_idx] = {ndp_seg_cnt_per_pch[pch_idx], NdpSegType::SELF_EXEC, m_clk, 0, 0};
                }
              }

              // NDP Status: Self NDP Execution Wait END
            } else if(ndp_status_per_pch[pch_idx] == m_ndp_status("self_exec")) {
              // NDP Status: Self Exeuction Mode until SELF_EXEC_OFF

              if(ndp_inst_slot_per_pch[pch_idx].size() < m_num_ndp_inst_slot) {

                #ifdef PRINT_DEBUG
                std::cout<<"["<<m_clk<<"] CH["<<ch<<"] PCH["<<pch<<"] - ";
                #endif
                Inst_Slot inst = decoding_inst(ins_mem_per_pch[pch_idx][ndp_pc_per_pch[pch_idx]]);

                if(inst.opcode == m_ndp_inst_op.at("BARRIER")) {
                  ndp_status_per_pch[pch_idx] = m_ndp_status("self_exec_barrier");
                  DEBUG_PRINT(m_clk, "NDP Unit", ch, pch," Status self_exec -> self_exec_barrier");
                  // Segment tracking: self_exec → self_exec_barrier (drain)
                  if (ndp_seg_tracking_per_pch[pch_idx]) {
                    ndp_cur_segment_per_pch[pch_idx].drain_start = m_clk;
                  }
                }
                else if(inst.opcode == m_ndp_inst_op.at("EXIT")) {
                  print_ndp_all_pch_status();
                  print_ndp_pch_inst_mem(pch_idx);                
                  #ifdef PCH_DEBUG
                  is_pch_error = true;     
                  error_pch = pch_idx;
                  std::cout<<"["<<pch_idx<<"] Not Allowed during self_exec" << std::endl;
                  #else                  
                  throw std::runtime_error("Not Allowed during self_exec");
                  #endif                      
                } 
                else if(inst.opcode == m_ndp_inst_op.at("SELF_EXEC_OFF")) {
                  ndp_status_per_pch[pch_idx] = m_ndp_status("self_exec_done");
                  DEBUG_PRINT(m_clk, "NDP Unit", ch, pch," Status run -> self_exec_done");
                  // Segment tracking: self_exec_off means drain remaining T_* ops
                  if (ndp_seg_tracking_per_pch[pch_idx]) {
                    ndp_cur_segment_per_pch[pch_idx].drain_start = m_clk;
                  }
                } else if(inst.opcode == m_ndp_inst_op.at("LOOP")) {
                  // Nothing
                }                
                else {
                  // Debug check: wildcard same-id collision (self_exec path)
                  if (inst.wildcard) {
                    for (int k = 0; k < (int)ndp_inst_slot_per_pch[pch_idx].size(); k++) {
                      if (ndp_inst_slot_per_pch[pch_idx][k].wildcard &&
                          ndp_inst_slot_per_pch[pch_idx][k].id == inst.id) {
                        std::cout << "[ERROR] Wildcard same-id collision (self_exec) at PCH " << pch_idx
                                  << ": existing slot[" << k << "] id=" << inst.id << std::endl;
                        throw std::runtime_error("Wildcard Inst_Slot same-id collision! Use BARRIER to serialize.");
                      }
                    }
                  }
                  ndp_inst_slot_per_pch[pch_idx].push_back(inst);
                }

                // Loop Control
                if(inst.opcode == m_ndp_inst_op.at("LOOP")) {
                  if(loop_cnt_per_pch[pch_idx * 8 + inst.id] == inst.loop_cnt) {
                    DEBUG_PRINT(m_clk, "NDP Unit", ch, pch," (self_exec) Loop End");
                    loop_cnt_per_pch[pch_idx * 8 + inst.id] = 0;
                    ndp_pc_per_pch[pch_idx]++;
                  }
                  else {
                    #ifdef PRINT_DEBUG
                    DEBUG_PRINT(m_clk, "NDP Unit", ch, pch,std::string(" (self_exec) Loop - jump to ") + std::to_string(inst.jump_pc)); 
                    #endif
                    loop_cnt_per_pch[pch_idx * 8 + inst.id]++;
                    ndp_pc_per_pch[pch_idx] = inst.jump_pc;
                  }
                } else {
                  ndp_pc_per_pch[pch_idx]++;
                }
              }  
              
              // NDP Status: Self Exeuction END
            } else if(ndp_status_per_pch[pch_idx] == m_ndp_status("self_exec_done")) {
              // NDP Status: Self Exeuction Done Mode until Previous Request are all completed
              if(ndp_inst_slot_per_pch[pch_idx].size() == 0) {
                ndp_status_per_pch[pch_idx] = m_ndp_status("run");
                DEBUG_PRINT(m_clk, "NDP Unit", ch, pch," Status self_exec_done -> run");
                // Segment tracking: end SELF_EXEC segment, start new segment
                if (ndp_seg_tracking_per_pch[pch_idx]) {
                  ndp_cur_segment_per_pch[pch_idx].end = m_clk;
                  ndp_segments_per_pch[pch_idx].push_back(ndp_cur_segment_per_pch[pch_idx]);
                  ndp_seg_cnt_per_pch[pch_idx]++;
                  ndp_cur_segment_per_pch[pch_idx] = {ndp_seg_cnt_per_pch[pch_idx], NdpSegType::UNKNOWN, m_clk, 0, 0};
                }
              }

              // NDP Status: Self Exeuction Done Mode
            } else if(ndp_status_per_pch[pch_idx] == m_ndp_status("self_exec_barrier")) {
              // NDP Status: Self Exeuction Barrier until Previous Request are all completed and transit to self_exec mode
              if(ndp_inst_slot_per_pch[pch_idx].size() == 0) {
                ndp_status_per_pch[pch_idx] = m_ndp_status("self_exec");
                DEBUG_PRINT(m_clk, "NDP Unit", ch, pch," Status self_exec_barrier -> self_exec");
                // Segment tracking: end self_exec sub-segment, start new self_exec segment
                if (ndp_seg_tracking_per_pch[pch_idx]) {
                  ndp_cur_segment_per_pch[pch_idx].end = m_clk;
                  ndp_segments_per_pch[pch_idx].push_back(ndp_cur_segment_per_pch[pch_idx]);
                  ndp_seg_cnt_per_pch[pch_idx]++;
                  ndp_cur_segment_per_pch[pch_idx] = {ndp_seg_cnt_per_pch[pch_idx], NdpSegType::SELF_EXEC, m_clk, 0, 0};
                }
              }

              // NDP Status: Self Exeuction Barrier
            }
                        
            if(ndp_valid_per_pch[pch_idx]) {
              // NDP Unit Get BCOM/DATA
              ndp_valid_per_pch[pch_idx] =  false;
              DEBUG_PRINT(m_clk, "NDP Unit", ch, pch, (std::string(" Receive : ") + std::string(m_commands(ndp_cmd_per_pch[pch_idx]))));                                                 
              // NDP DB Access
              if(ndp_cmd_per_pch[pch_idx] == m_commands["NDP_DB_RD"] || ndp_cmd_per_pch[pch_idx] == m_commands["NDP_DB_WR"]) {
                if(ndp_addr_per_pch[pch_idx][m_levels["row"]] != ndp_access_row) {
                  print_ndp_all_pch_status();
                  print_ndp_pch_inst_mem(pch_idx);              
                  #ifdef PCH_DEBUG
                    is_pch_error = true;     
                    error_pch = pch_idx;
                    std::cout<<"["<<pch_idx<<"] Invalid Address ("<<ndp_addr_per_pch[pch_idx][m_levels["row"]]<<") to access NDP!" << std::endl;
                  #else                  
                    throw std::runtime_error("Invalid Address to access NDP!");
                  #endif                          
                } else {
                  if(ndp_addr_per_pch[pch_idx][m_levels["bank"]] == ndp_ctrl_access_bk && ndp_addr_per_pch[pch_idx][m_levels["bankgroup"]] == ndp_ctrl_access_bg) {
                    // Access NDP Configuration Register 
                    if(ndp_cmd_per_pch[pch_idx] == m_commands["NDP_DB_WR"]) {
                      if(ndp_payload_valid_per_pch[pch_idx]) {
                        if(pipe_ndp_payload_per_pch[pch_idx][0].size() != 8) {
                          print_ndp_all_pch_status();
                          print_ndp_pch_inst_mem(pch_idx);                           
                          throw std::runtime_error("Invalid Payload Size!!");
                        } else {
                          if(pipe_ndp_payload_per_pch[pch_idx][0][0] == 1) {
                            if(ndp_status_per_pch[pch_idx] != m_ndp_status("idle")) {
                              DEBUG_PRINT(m_clk, "NDP Unit", ch, pch, (std::string("NDP status : ") + std::string(m_ndp_status(ndp_status_per_pch[pch_idx]))));                                              
                              print_ndp_all_pch_status();
                              print_ndp_pch_inst_mem(pch_idx); 
                              #ifdef PCH_DEBUG
                              is_pch_error = true;     
                              error_pch = pch_idx;
                              std::cout<<"["<<pch_idx<<"] NDP Unit start when is not idle" << std::endl;
                              #else                  
                                throw std::runtime_error("NDP Unit start when is not idle");                                
                              #endif  
                            } else {
                              DEBUG_PRINT(m_clk, "NDP Unit", ch, pch," Status -> run");
                              ndp_status_per_pch[pch_idx] = m_ndp_status("run");
                              // Segment tracking: start first segment
                              if (m_ndp_seg_tracking_enable) {
                                ndp_cur_segment_per_pch[pch_idx] = {ndp_seg_cnt_per_pch[pch_idx], NdpSegType::UNKNOWN, m_clk, 0, 0};
                                ndp_seg_tracking_per_pch[pch_idx] = true;
                              }
                            }
                          }                        
                        }
                      } 
                    } else {
                      // Return NDP Status to Host
                      ndp_rd_config_reg_per_pch[pch_idx].push_back(ndp_status_per_pch[pch_idx]);
                      std::string msg = std::string(" Read NDP CONF REG: ") + std::to_string(ndp_status_per_pch[pch_idx]);
                      DEBUG_PRINT(m_clk, "NDP Unit", -1, pch_idx,msg);  
                    }

                  } else if(ndp_addr_per_pch[pch_idx][m_levels["bank"]] == ndp_ins_mem_access_bk && ndp_addr_per_pch[pch_idx][m_levels["bankgroup"]] == ndp_ins_mem_access_bg) {
                    // Access NDP Instruction Memory
                    if(ndp_cmd_per_pch[pch_idx] == m_commands["NDP_DB_WR"]) {

                      if(ndp_status_per_pch[pch_idx] != m_ndp_status("idle")) {
                        print_ndp_all_pch_status();
                        print_ndp_pch_inst_mem(pch_idx);                         
                        std::string msg = std::to_string(m_clk) + std::string("  - NDP Write when NDP unit is exec! CH:") + std::to_string(ch) + std::string(" PCH:") + std::to_string(pch);
                        #ifdef PCH_DEBUG
                        is_pch_error = true;     
                        error_pch = pch_idx;
                        std::cout<<"["<<pch_idx<<"] " << msg << std::endl;
                        #else                                            
                          throw std::runtime_error(msg);
                        #endif                          
                      }

                      if(ndp_payload_valid_per_pch[pch_idx]) {
                        if(pipe_ndp_payload_per_pch[pch_idx][0].size() != 8) {
                          throw std::runtime_error("Invalid Payload Size!!");
                        } else {
                          for(int i=0;i<8;i++) {
                            ins_mem_per_pch[pch_idx][8*ndp_addr_per_pch[pch_idx][m_levels["column"]] + i] = pipe_ndp_payload_per_pch[pch_idx][0][i];
                            #ifdef PRINT_DEBUG
                              std::cout<<"CH["<<ch<<"] PCH["<<pch;
                              std::cout<<"] - Insert Insruction Memory COL["<<ndp_addr_per_pch[pch_idx][m_levels["column"]]<<"]["<<i<<"]: 0x";
                              std::cout<<std::hex<<ins_mem_per_pch[pch_idx][8*ndp_addr_per_pch[pch_idx][m_levels["column"]] + i]<<std::dec<<std::endl;
                            #endif
                          }
                        }
                      } 
                    }
                  } else if(ndp_addr_per_pch[pch_idx][m_levels["bank"]] <= ndp_dat_mem_access_bk && ndp_addr_per_pch[pch_idx][m_levels["bankgroup"]] <= ndp_dat_mem_access_bg) {
                    // Access NDP Data Memory
                    // dat_mem_per_pch
                    
                  } else {
                    // Access Not Mapped Address
                    print_ndp_all_pch_status();
                    print_ndp_pch_inst_mem(pch_idx); 
                    #ifdef PCH_DEBUG
                    is_pch_error = true;     
                    error_pch = pch_idx;
                    std::cout<<"["<<pch_idx<<"] Invalid Not Mapped NDP Address!"<< std::endl;
                    #else                                            
                      throw std::runtime_error("Invalid Not Mapped NDP Address!");
                    #endif                         
                  }
                }
              } else if(ndp_cmd_per_pch[pch_idx] == m_commands["NDP_DRAM_RD"] || ndp_cmd_per_pch[pch_idx] == m_commands["NDP_DRAM_RDA"]) {
                // NDP Exeuction with RD Data   
                if(ndp_status_per_pch[pch_idx] == m_ndp_status("idle")) {
                  print_ndp_all_pch_status();
                  print_ndp_pch_inst_mem(pch_idx);         
                  #ifdef PCH_DEBUG
                  is_pch_error = true;     
                  error_pch = pch_idx;
                  std::cout<<"["<<pch_idx<<"] NDP DRAM RD when NDP is idle!!"<< std::endl;
                  std::cout<<"  - NDP ID : "<<ndp_id_per_pch[pch_idx] <<std::endl;
                  std::cout<<"  - NDP ID : "<<ndp_id_per_pch[pch_idx] <<std::endl;
                  std::cout<<"  - BG ADDR : "<<ndp_addr_per_pch[pch_idx][m_levels["bankgroup"]] <<std::endl;
                  std::cout<<"  - BK ADDR : "<<ndp_addr_per_pch[pch_idx][m_levels["bank"]] <<std::endl;
                  #else                                            
                      throw std::runtime_error("NDP DRAM RD when NDP is idle!!");
                  #endif                                           
                } else {
                  if(ndp_inst_slot_per_pch[pch_idx].size() == 0) {
                    print_ndp_all_pch_status();
                    print_ndp_pch_inst_mem(pch_idx);         
                    #ifdef PCH_DEBUG
                    is_pch_error = true;     
                    error_pch = pch_idx;
                    std::cout<<"["<<pch_idx<<"] NDP DRAM RD when ndp_inst_slot is empty!!"<< std::endl;
                    std::cout<<"  - NDP ID : "<<ndp_id_per_pch[pch_idx] <<std::endl;
                    std::cout<<"  - BG ADDR : "<<ndp_addr_per_pch[pch_idx][m_levels["bankgroup"]] <<std::endl;
                    std::cout<<"  - BK ADDR : "<<ndp_addr_per_pch[pch_idx][m_levels["bank"]] <<std::endl;
                    #else                                            
                        throw std::runtime_error("NDP DRAM RD when ndp_inst_slot is empty!");
                    #endif                     
                  } else {
                    // Find Matching Inst (wildcard bit[42]: match by id only, ignore bg/bk)
                    bool is_find = false;
                    int match_idx = -1;
                    for(int i=0;i<ndp_inst_slot_per_pch[pch_idx].size();i++) {
                      if(ndp_inst_slot_per_pch[pch_idx][i].id == ndp_id_per_pch[pch_idx] &&
                         (ndp_inst_slot_per_pch[pch_idx][i].wildcard ||
                          (ndp_inst_slot_per_pch[pch_idx][i].bg == ndp_addr_per_pch[pch_idx][m_levels["bankgroup"]] &&
                           ndp_inst_slot_per_pch[pch_idx][i].bk == ndp_addr_per_pch[pch_idx][m_levels["bank"]]))) {
                        is_find = true;
                        match_idx = i;
                      }
                      if(is_find) break;
                    }
                    if(!is_find) {
                      // Print NDP Instruction Slot
                      std::cout<<""<<std::endl;
                      for(int i=0;i<ndp_inst_slot_per_pch[pch_idx].size();i++) {
                        std::cout<<"decoding opcode "<<ndp_inst_slot_per_pch[pch_idx][i].opcode<<" opsize "<<ndp_inst_slot_per_pch[pch_idx][i].opsize<<
                        " id "<<ndp_inst_slot_per_pch[pch_idx][i].id<<" bg "<<ndp_inst_slot_per_pch[pch_idx][i].bg<<
                        " cnt "<<ndp_inst_slot_per_pch[pch_idx][i].cnt<<
                        " bk "<<ndp_inst_slot_per_pch[pch_idx][i].bk<<" loop "<<ndp_inst_slot_per_pch[pch_idx][i].loop_cnt<<" pc "<<ndp_inst_slot_per_pch[pch_idx][i].jump_pc<<std::endl;
                       }
                       std::cout<<"<-> DRAM RD PCH ["<<ndp_id_per_pch[pch_idx]<<"] BG ["<<ndp_addr_per_pch[pch_idx][m_levels["bankgroup"]]<<"] BK ["<<ndp_addr_per_pch[pch_idx][m_levels["bank"]]<<"]"<<std::endl;
                       std::cout<<" NDP Status : "<<ndp_status_per_pch[pch_idx]<<std::endl;
                       std::cout<<" NDP PC: "<<ndp_pc_per_pch[pch_idx]<<std::endl;
                      print_ndp_all_pch_status();
                      print_ndp_pch_inst_mem(pch_idx);                        
                      #ifdef PCH_DEBUG
                      is_pch_error = true;     
                      error_pch = pch_idx;
                      std::cout<<"["<<pch_idx<<"] Cannot Find Matched Instruction with NDP DRAM RD!!"<< std::endl;
                      std::cout<<"  - NDP ID : "<<ndp_id_per_pch[pch_idx] <<std::endl;
                      std::cout<<"  - BG ADDR : "<<ndp_addr_per_pch[pch_idx][m_levels["bankgroup"]] <<std::endl;
                      std::cout<<"  - BK ADDR : "<<ndp_addr_per_pch[pch_idx][m_levels["bank"]] <<std::endl;
                      #else                                            
                          throw std::runtime_error("Cannot Find Matched Instruction with NDP DRAM RD!!");
                      #endif                        
                    } else {
                      // If Opsize and Counter is equal, the ndp_inst is done, so remove this ndp_isnt from ndp_inst_slot
                      if(ndp_inst_slot_per_pch[pch_idx][match_idx].opsize == ndp_inst_slot_per_pch[pch_idx][match_idx].cnt) {

                        #ifdef PCH_DEBUG
                          if(ndp_inst_hist_per_pch[pch_idx].size() >= max_ndp_inst_hist) {
                            ndp_inst_hist_per_pch[pch_idx].erase(ndp_inst_hist_per_pch[pch_idx].begin() + 0);
                          }
                          ndp_inst_hist_per_pch[pch_idx].push_back(ndp_inst_slot_per_pch[pch_idx][match_idx]);  
                        #endif

                        count_ndp_ops(ch,pch,ndp_inst_slot_per_pch[pch_idx][match_idx].opcode,ndp_inst_slot_per_pch[pch_idx][match_idx].opsize);
                        ndp_inst_slot_per_pch[pch_idx].erase(ndp_inst_slot_per_pch[pch_idx].begin() + match_idx);
                        DEBUG_PRINT(m_clk, "NDP Unit", ch, pch, " Remove Done Request!!");                         
                      } else {
                        ndp_inst_slot_per_pch[pch_idx][match_idx].cnt++;
                      }
                    }
                  }              
                }                
                
              } else if(ndp_cmd_per_pch[pch_idx] == m_commands["NDP_DRAM_WR"] || ndp_cmd_per_pch[pch_idx] == m_commands["NDP_DRAM_WRA"]) {
                // NDP Write Back to DRAM (Data Memory)
                if(ndp_status_per_pch[pch_idx] == m_ndp_status("idle")) {
                  print_ndp_all_pch_status();
                  print_ndp_pch_inst_mem(pch_idx);                   
                  #ifdef PCH_DEBUG
                  is_pch_error = true;     
                  error_pch = pch_idx;
                  std::cout<<"["<<pch_idx<<"] NDP DRAM WR when NDP is idle!!"<< std::endl;
                  std::cout<<"  - NDP ID : "<<ndp_id_per_pch[pch_idx] <<std::endl;
                  std::cout<<"  - NDP ID : "<<ndp_id_per_pch[pch_idx] <<std::endl;
                  std::cout<<"  - BG ADDR : "<<ndp_addr_per_pch[pch_idx][m_levels["bankgroup"]] <<std::endl;
                  std::cout<<"  - BK ADDR : "<<ndp_addr_per_pch[pch_idx][m_levels["bank"]] <<std::endl;
                  #else                                            
                      throw std::runtime_error("NDP DRAM WR when NDP is idle!!");
                  #endif                     
                } else {
                  if(ndp_inst_slot_per_pch[pch_idx].size() == 0) {
                    print_ndp_all_pch_status();
                    print_ndp_pch_inst_mem(pch_idx);                     
                    #ifdef PCH_DEBUG
                    is_pch_error = true;     
                    error_pch = pch_idx;
                    std::cout<<"["<<pch_idx<<"] NDP DRAM WR when ndp_inst_slot is empty!"<< std::endl;
                    std::cout<<"  - NDP ID : "<<ndp_id_per_pch[pch_idx] <<std::endl;
                    std::cout<<"  - NDP ID : "<<ndp_id_per_pch[pch_idx] <<std::endl;
                    std::cout<<"  - BG ADDR : "<<ndp_addr_per_pch[pch_idx][m_levels["bankgroup"]] <<std::endl;
                    std::cout<<"  - BK ADDR : "<<ndp_addr_per_pch[pch_idx][m_levels["bank"]] <<std::endl;
                    #else                                            
                        throw std::runtime_error("NDP DRAM WR when ndp_inst_slot is empty!");
                    #endif     
                  } else {
                    // Find Matching Inst (wildcard bit[42]: match by id only, ignore bg/bk)
                    bool is_find = false;
                    int match_idx = -1;
                    for(int i=0;i<ndp_inst_slot_per_pch[pch_idx].size();i++) {
                      if(ndp_inst_slot_per_pch[pch_idx][i].id == ndp_id_per_pch[pch_idx] &&
                         (ndp_inst_slot_per_pch[pch_idx][i].wildcard ||
                          (ndp_inst_slot_per_pch[pch_idx][i].bg == ndp_addr_per_pch[pch_idx][m_levels["bankgroup"]] &&
                           ndp_inst_slot_per_pch[pch_idx][i].bk == ndp_addr_per_pch[pch_idx][m_levels["bank"]]))) {
                        is_find = true;
                        match_idx = i;
                      }
                      if(is_find) break;
                    }
                    if(!is_find) {
                      // Print NDP Instruction Slot
                      std::cout<<"NDP Status : "<<ndp_status_per_pch[pch_idx]<<std::endl;
                      for(int i=0;i<ndp_inst_slot_per_pch[pch_idx].size();i++) {
                        std::cout<<"decoding opcode "<<ndp_inst_slot_per_pch[pch_idx][i].opcode<<" opsize "<<ndp_inst_slot_per_pch[pch_idx][i].opsize<<
                        " id "<<ndp_inst_slot_per_pch[pch_idx][i].id<<" bg "<<ndp_inst_slot_per_pch[pch_idx][i].bg<<
                        " cnt "<<ndp_inst_slot_per_pch[pch_idx][i].cnt<<
                        " bk "<<ndp_inst_slot_per_pch[pch_idx][i].bk<<" loop "<<ndp_inst_slot_per_pch[pch_idx][i].loop_cnt<<" pc "<<ndp_inst_slot_per_pch[pch_idx][i].jump_pc<<std::endl;                        
                       }                  
                      print_ndp_all_pch_status();
                      print_ndp_pch_inst_mem(pch_idx);       
                      #ifdef PCH_DEBUG
                      is_pch_error = true;     
                      error_pch = pch_idx;
                      std::cout<<"["<<pch_idx<<"] Cannot Find Matched Instruction with NDP DRAM WR!!"<< std::endl;
                      std::cout<<"  - NDP ID : "<<ndp_id_per_pch[pch_idx] <<std::endl;
                      std::cout<<"  - NDP ID : "<<ndp_id_per_pch[pch_idx] <<std::endl;
                      std::cout<<"  - BG ADDR : "<<ndp_addr_per_pch[pch_idx][m_levels["bankgroup"]] <<std::endl;
                      std::cout<<"  - BK ADDR : "<<ndp_addr_per_pch[pch_idx][m_levels["bank"]] <<std::endl;
                      #else                                                                      
                          throw std::runtime_error("Cannot Find Matched Instruction with NDP DRAM WR!!");
                      #endif                                               
                    } else {
                      // If Opsize and Counter is equal, the ndp_inst is done, so remove this ndp_isnt from ndp_inst_slot
                      if(ndp_inst_slot_per_pch[pch_idx][match_idx].opsize == ndp_inst_slot_per_pch[pch_idx][match_idx].cnt) {
                        #ifdef PCH_DEBUG
                          if(ndp_inst_hist_per_pch[pch_idx].size() >= max_ndp_inst_hist) {
                            ndp_inst_hist_per_pch[pch_idx].erase(ndp_inst_hist_per_pch[pch_idx].begin() + 0);
                          }
                          ndp_inst_hist_per_pch[pch_idx].push_back(ndp_inst_slot_per_pch[pch_idx][match_idx]);  
                        #endif                        
                        ndp_inst_slot_per_pch[pch_idx].erase(ndp_inst_slot_per_pch[pch_idx].begin() + match_idx);
                      } else {
                        ndp_inst_slot_per_pch[pch_idx][match_idx].cnt++;
                      }
                    }
                  }              
                }                
                // NDP Exeuction with RD Data
              }

              // Remove Used Data 
              if(ndp_payload_valid_per_pch[pch_idx]) {
                ndp_payload_valid_per_pch[pch_idx] = false;
                // remove first vector 
                if(pipe_ndp_payload_per_pch[pch_idx].size() == 0) {
                  throw std::runtime_error("Remove Empty pipe_ndp_payload_per_pch");
                } else {
                  pipe_ndp_payload_per_pch[pch_idx].erase(pipe_ndp_payload_per_pch[pch_idx].begin());
                }
              }
              
              // NDP Unit Get BCOM/DATA END
            } 
          } // PCH 
        } // CH
      } // NDP_CLK 

      // DB -> NDP Unit
      for(int pch_idx=0;pch_idx<m_num_channels*m_num_pseudochannel;pch_idx++) {
        if(pipe_ndp_latency_per_pch[pch_idx].size() != 0) {
          for(int i=0;i<pipe_ndp_latency_per_pch[pch_idx].size();i++) {
            pipe_ndp_latency_per_pch[pch_idx][i]--;
            if(pipe_ndp_latency_per_pch[pch_idx][i]<0) {
              throw std::runtime_error("Timing Error from MC to DB!");
            }
          }
          if(pipe_ndp_latency_per_pch[pch_idx][0] == 0) {
            if(ndp_valid_per_pch[pch_idx]) {
              throw std::runtime_error("Collision Bus DB to NDP Unit");
            }
            ndp_valid_per_pch[pch_idx]         = true;
            ndp_cmd_per_pch[pch_idx]           = pipe_ndp_cmd_per_pch[pch_idx][0];
            ndp_addr_per_pch[pch_idx]          = pipe_ndp_addr_per_pch[pch_idx][0];
            ndp_id_per_pch[pch_idx]            = pipe_ndp_id_per_pch[pch_idx][0];
            ndp_payload_valid_per_pch[pch_idx] = pipe_ndp_payload_valid_per_pch[pch_idx][0];
            // Remove First Element of vector
            pipe_ndp_latency_per_pch[pch_idx].erase(pipe_ndp_latency_per_pch[pch_idx].begin());
            pipe_ndp_cmd_per_pch[pch_idx].erase(pipe_ndp_cmd_per_pch[pch_idx].begin());
            pipe_ndp_addr_per_pch[pch_idx].erase(pipe_ndp_addr_per_pch[pch_idx].begin());
            pipe_ndp_id_per_pch[pch_idx].erase(pipe_ndp_id_per_pch[pch_idx].begin());
            pipe_ndp_payload_valid_per_pch[pch_idx].erase(pipe_ndp_payload_valid_per_pch[pch_idx].begin());
            std::string msg = std::string(" DB Send NDP Request to NDP Unit! (Remained in Pipe ") + std::to_string(pipe_ndp_latency_per_pch[pch_idx].size()) + std::string(" inst)");
            DEBUG_PRINT(m_clk, "NDP Unit", -1, pch_idx, msg);  
            // std::cout<<"["<<m_clk<<"] CH["<<ndp_addr_per_pch[pch_idx][m_levels["channel"]]<<"] PCH["<<ndp_addr_per_pch[pch_idx][m_levels["pseudochannel"]];
            // std::cout<<"] ISSUE COMMAND from DB to NDP : "<<m_commands(ndp_cmd_per_pch[pch_idx])<<std::endl;
          }
        }
      }
    };

    void init() override {
      m_logger = Logging::create_logger("DDR5-PCH");
      RAMULATOR_DECLARE_SPECS();
      set_organization();
      set_timing_vals();
      set_actions(); 
      set_preqs();
      set_rowhits();
      set_rowopens();
      set_powers();
      
      create_nodes();

      m_logger->info("DRAM init()");      
      m_logger->info(" Address Space (Row) of NDP UNit       : {}",ndp_access_row);
      m_logger->info(" Address Space (Bank) of NDP Unit Ctrl : {}",ndp_ctrl_access_bk);
      m_logger->info(" Address Space (BankGroup) of NDP Unit Ctrl : {}",ndp_ctrl_access_bg);
      m_logger->info(" Address Space (Bank) of NDP Unit Instruction Memory : {}",ndp_ins_mem_access_bk);
      m_logger->info(" Address Space (BankGroup) of NDP Unit Instruction Memory : {}",ndp_ins_mem_access_bg);     
      m_logger->info(" Address Space (0<=Bank) of NDP Unit Instruction Memory : {}",ndp_dat_mem_access_bk);
      m_logger->info(" Address Space (0<=BankGroup) of NDP Unit Instruction Memory : {}",ndp_dat_mem_access_bg);      
      
      m_cmds.ACT = m_commands("ACT");
      m_cmds.P_ACT = m_commands("P_ACT");
      m_cmds.PRE = m_commands("PRE");
      m_cmds.PREA = m_commands("PREA");
      m_cmds.PREsb = m_commands("PREsb");
      m_cmds.P_PRE = m_commands("P_PRE");
      m_cmds.RD = m_commands("RD");
      m_cmds.WR = m_commands("WR");
      m_cmds.RDA = m_commands("RDA");
      m_cmds.WRA = m_commands("WRA");
      m_cmds.PRE_RD = m_commands("PRE_RD");
      m_cmds.PRE_WR = m_commands("PRE_WR");
      m_cmds.POST_RD = m_commands("POST_RD");
      m_cmds.POST_WR = m_commands("POST_WR");
      m_cmds.PRE_RDA = m_commands("PRE_RDA");
      m_cmds.POST_WRA = m_commands("POST_WRA");
      m_cmds.NDP_DRAM_RD = m_commands("NDP_DRAM_RD");
      m_cmds.NDP_DRAM_WR = m_commands("NDP_DRAM_WR");
      m_cmds.NDP_DRAM_RDA = m_commands("NDP_DRAM_RDA");
      m_cmds.NDP_DRAM_WRA = m_commands("NDP_DRAM_WRA");
      m_cmds.NDP_DB_RD = m_commands("NDP_DB_RD");
      m_cmds.NDP_DB_WR = m_commands("NDP_DB_WR");
      m_cmds.REFab = m_commands("REFab");
      m_cmds.REFsb = m_commands("REFsb");
      m_cmds.REFab_end = m_commands("REFab_end");
      m_cmds.REFsb_end = m_commands("REFsb_end");      
    };

    void issue_command(int command, const AddrVec_t& addr_vec) override {
      int channel_id = addr_vec[m_levels["channel"]];

      m_channels[channel_id]->update_timing(command, addr_vec, m_clk);
      m_channels[channel_id]->update_powers(command, addr_vec, m_clk);
      m_channels[channel_id]->update_states(command, addr_vec, m_clk);  

      
      if(command == m_commands("PRE_WR")){
        pre_wr_cnt_per_ch[channel_id]++;
      }
      if(command == m_commands("POST_WR")) {
        post_wr_cnt_per_ch[channel_id]++;
      }
                       
      // Check if the command requires future action
      check_future_action(command, addr_vec);
    };
    
    void issue_ndp_command(int command, const AddrVec_t& addr_vec, int thread_id, const std::vector<uint64_t> payload) override {
      // NDP-related Code
      // "NDP_DRAM_RD", "NDP_DRAM_WR", "NDP_DRAM_RDA", "NDP_DRAM_WRA", "NDP_DB_RD",   "NDP_DB_WR",
      // std::cout<<"["<<m_clk<<"] CH["<<addr_vec[m_levels["channel"]]<<"] PCH["<<addr_vec[m_levels["pseudochannel"]]<<"] ISSUE COMMAND from MC to DB : "<<m_commands(command)<<std::endl;
      int pch_idx = addr_vec[m_levels["channel"]]*num_pseudo_ch + addr_vec[m_levels["pseudochannel"]];
      // Write Payload..
      if(payload.size()!=0) {
        if(payload.size() != 8) {
          throw std::runtime_error("Invalid Payload Size!!");
        } else {
          pipe_ndp_payload_per_pch[pch_idx].push_back(payload);
        }
        pipe_ndp_payload_valid_per_pch[pch_idx].push_back(true);
      } else {
        pipe_ndp_payload_valid_per_pch[pch_idx].push_back(false);
      }
      pipe_ndp_latency_per_pch[pch_idx].push_back(10);
      pipe_ndp_cmd_per_pch[pch_idx].push_back(command);
      pipe_ndp_addr_per_pch[pch_idx].push_back(addr_vec);      
      pipe_ndp_id_per_pch[pch_idx].push_back(thread_id);    
      std::string msg = std::string(" Issue NDP Command to DIMM : ") + std::string(m_commands.at(command));
      DEBUG_PRINT(m_clk, "Memory Controller", addr_vec[m_levels["channel"]], addr_vec[m_levels["pseudochannel"]], msg);      
      
      // auto key = std::make_tuple(addr_vec[ch_idx], addr_vec[psuedo_ch_idx], 0, addr_vec[bankgroup_idx], addr_vec[bank_idx], addr_vec[row_idx]);
      // m_row_access_counts[key]++;;      
    }

    int get_ndp_response(int ch_id, int pch_id) override {
      // NDP-related Code
      // "NDP_DRAM_RD", "NDP_DRAM_WR", "NDP_DRAM_RDA", "NDP_DRAM_WRA", "NDP_DB_RD",   "NDP_DB_WR",
      int pch_idx = ch_id*num_pseudo_ch + pch_id;
      if(ndp_rd_config_reg_per_pch[pch_idx].size() != 0) {
        if(ndp_rd_config_reg_per_pch[pch_idx].size() > 1) {
          throw std::runtime_error("NDP Response Enable one One Request!!");
        }
        int resp = ndp_rd_config_reg_per_pch[pch_idx][0];
        ndp_rd_config_reg_per_pch[pch_idx].erase(ndp_rd_config_reg_per_pch[pch_idx].begin());      
        return resp;
      } else {
        return -1;
      }
    }

    bool is_ndp_issuable(int ndp_status) override {
      if(ndp_status == - 1) {
        return false;
      } else {
        // "idle", "run", "barrier", "wait_done", "self_exec_wait", "self_exec", "self_exec_done", "self_exec_barrier", "done"        
        if(ndp_status == m_ndp_status("idle") || ndp_status == m_ndp_status("run") || ndp_status == m_ndp_status("barrier") || 
           ndp_status == m_ndp_status("done") || ndp_status == m_ndp_status("wait_done")) {
          return true;
        } else {
          return false;
        }
      }
    }

    int get_dq_scaling() override {
      return dq_scaling;
    }

    int get_io_boost() override {
      return io_boost;
    }

    int get_pch_error() override {
      if(is_pch_error) {
        return error_pch;
      } else {
        return -1;
      }
    }
    
    void check_future_action(int command, const AddrVec_t& addr_vec) {
      switch (command) {
        case m_commands("REFab"):
          // Psuedo Channel State Chagne to Refresing..
          each_pch_refreshing[num_pseudo_ch*addr_vec[0]+addr_vec[1]]=true;
          // db_prefetch_change_mode(addr_vec[0],addr_vec[1]);
          // std::cout<<"["<<m_clk<<"] REFab Start CH["<<addr_vec[0]<<"]PCH["<<addr_vec[1]<<"] MODE"<<m_db_prefetch_mode[num_pseudo_ch*addr_vec[0]+addr_vec[1]]<<" | ";
          // std::cout<<db_prefetch_cnt_per_pch[num_pseudo_ch*addr_vec[0]+addr_vec[1]];
          // std::cout<<" / "<<db_prefetch_rd_cnt_per_pch[num_pseudo_ch*addr_vec[0]+addr_vec[1]];
          // std::cout<<" / "<<db_prefetch_wr_cnt_per_pch[num_pseudo_ch*addr_vec[0]+addr_vec[1]]<<std::endl;
          // if(db_prefetch_cnt_per_pch[num_pseudo_ch*addr_vec[0]+addr_vec[1]] > 0) exit(1);
          m_future_actions.push_back({command, addr_vec, m_clk + m_timing_vals("nRFC1") - 1});
          break;
        case m_commands("REFsb"):
          m_future_actions.push_back({command, addr_vec, m_clk + m_timing_vals("nRFCsb") - 1});
          break;
        // case m_commands("RFMab"):
        //   m_future_actions.push_back({command, addr_vec, m_clk + m_timing_vals("nRFM1") - 1});
        //   break;
        // case m_commands("RFMsb"):
        //   m_future_actions.push_back({command, addr_vec, m_clk + m_timing_vals("nRFMsb") - 1});
        //   break;
        // case m_commands("DRFMab"):
        //   m_future_actions.push_back({command, addr_vec, m_clk + m_timing_vals("nDRFMab") - 1});
        //   break;
        // case m_commands("DRFMsb"):
        //   m_future_actions.push_back({command, addr_vec, m_clk + m_timing_vals("nDRFMsb") - 1});
        //   break;
        default:
          // Other commands do not require future actions
          break;
      }
    }

    void handle_future_action(int command, const AddrVec_t& addr_vec) {
      int channel_id = addr_vec[m_levels["channel"]];
      switch (command) {
        case m_commands("REFab"):
          // Refresh Done!
          each_pch_refreshing[num_pseudo_ch*addr_vec[0]+addr_vec[1]]=false;
          // db_prefetch_change_mode(addr_vec[0],addr_vec[1]);
          // std::cout<<"["<<m_clk<<"] REFab Done CH["<<addr_vec[0]<<"]PCH["<<addr_vec[1]<<"] "<<db_prefetch_cnt_per_pch[num_pseudo_ch*addr_vec[0]+addr_vec[1]]<<std::endl;
          m_channels[channel_id]->update_powers(m_commands("REFab_end"), addr_vec, m_clk);
          m_channels[channel_id]->update_states(m_commands("REFab_end"), addr_vec, m_clk);
          break;
        case m_commands("REFsb"):
          m_channels[channel_id]->update_powers(m_commands("REFsb_end"), addr_vec, m_clk);
          m_channels[channel_id]->update_states(m_commands("REFsb_end"), addr_vec, m_clk);
          break;
        // case m_commands("RFMab"):
        //   m_channels[channel_id]->update_powers(m_commands("RFMab_end"), addr_vec, m_clk);
        //   m_channels[channel_id]->update_states(m_commands("RFMab_end"), addr_vec, m_clk);
        //   break;
        // case m_commands("RFMsb"):
        //   m_channels[channel_id]->update_powers(m_commands("RFMsb_end"), addr_vec, m_clk);
        //   m_channels[channel_id]->update_states(m_commands("RFMsb_end"), addr_vec, m_clk);
        //   break;
        // case m_commands("DRFMab"):
        //   m_channels[channel_id]->update_powers(m_commands("DRFMab_end"), addr_vec, m_clk);
        //   m_channels[channel_id]->update_states(m_commands("DRFMab_end"), addr_vec, m_clk);
        //   break;
        // case m_commands("DRFMsb"):
        //   m_channels[channel_id]->update_powers(m_commands("DRFMsb_end"), addr_vec, m_clk);
        //   m_channels[channel_id]->update_states(m_commands("DRFMsb_end"), addr_vec, m_clk);
        //   break;
        default:
          // Other commands do not require future actions
          break;
      }
    };

    int get_preq_command(int command, const AddrVec_t& addr_vec) override {
      int channel_id = addr_vec[m_levels["channel"]];        
      return m_channels[channel_id]->get_preq_command(command, addr_vec, m_clk);
    };

    int get_preq_command_refresh_ch(int command, const AddrVec_t& addr_vec) override {
      int channel_id = addr_vec[m_levels["channel"]];
      // std::cout<<"DDR5-pCH::Get Preq Command!"<<std::endl;
      // Check Each Pseudo Channel is Refreshing, Issue PRE_WR to DB (Not to DRAM)
      int new_command;
      bool is_enable_wr_prefetch = m_db_prefetch_mode[addr_vec[0]*num_pseudo_ch+addr_vec[1]] == MODE_PRE_WR;
      if(each_pch_refreshing[addr_vec[0]*num_pseudo_ch+addr_vec[1]] && is_enable_wr_prefetch &&
        ((command == m_cmds.WR) || (command == m_cmds.WRA))) {      
          new_command = m_cmds.PRE_WR;
      } else {
          new_command = command;
      }               
      return m_channels[channel_id]->get_preq_command(new_command, addr_vec, m_clk);      
    };

    int get_preq_pre_command(int command, const AddrVec_t& addr_vec) override {
      int channel_id = addr_vec[m_levels["channel"]];    
      // get PRE-* Command 
      // RD/RDA --> PRE_RD
      // WR/WRA --> PRE_WR
      // NDP_DB_WR --> NDP_DB_WR
      // NDP_DB_RD --> NDP_DB_RD
      // NDP_DRAM_RD --> NDP_DRAM_RD
      // NDP_DRAM_WR --> NDP_DRAM_WR 
      int new_command;
      if((command == m_cmds.WR) || (command == m_cmds.WRA)) {      
          new_command = m_cmds.PRE_WR;
      } else if((command == m_cmds.RD) || (command == m_cmds.RDA)) {
          new_command = m_cmds.PRE_RD;
      } else {
          new_command = command;
      }              
      return m_channels[channel_id]->get_preq_command(new_command, addr_vec, m_clk);      
    };    


    bool check_ready(int command, const AddrVec_t& addr_vec) override {
      int channel_id = addr_vec[m_levels["channel"]];
      bool is_ready = true;
      if(m_command_meta[command].is_closing && get_need_be_open_per_bank(addr_vec)) is_ready = false;
      return is_ready && m_channels[channel_id]->check_ready(command, addr_vec, m_clk);
    };

    bool check_rowbuffer_hit(int command, const AddrVec_t& addr_vec) override {
      int channel_id = addr_vec[m_levels["channel"]];
      return m_channels[channel_id]->check_rowbuffer_hit(command, addr_vec, m_clk);
    };
    
    bool check_node_open(int command, const AddrVec_t& addr_vec) override {
      int channel_id = addr_vec[m_levels["channel"]];
      return m_channels[channel_id]->check_node_open(command, addr_vec, m_clk);
    };

    void db_prefetch_change_mode(int _ch_idx, int _pch_idx) {
      /*
      int pch_idx = _ch_idx*num_pseudo_ch+_pch_idx;
      if(m_db_prefetch_mode[pch_idx] == MODE_POST_WR) {
        if((db_prefetch_wr_cnt_per_pch[pch_idx] == 0) && m_enable_rd_prefetch[pch_idx]) {
          // Prefetch RD Mode from DRAM to DB
          m_db_prefetch_mode[pch_idx] = MODE_PRE_RD;        
          // std::cout<<"["<<_ch_idx<<"] ["<<_pch_idx<<"] MODE Change from MODE_POST_WR to MODE_PRE_RD"<<std::endl;
        }
      }
      else if(m_db_prefetch_mode[pch_idx] == MODE_PRE_WR) {
        if(!each_pch_refreshing[pch_idx]) { 
          m_db_prefetch_mode[pch_idx] = MODE_POST_WR;
          // std::cout<<"["<<_ch_idx<<"] ["<<_pch_idx<<"] MODE Change from MODE_PRE_WR to MODE_POST_WR"<<std::endl;
        }
      }
      else if(m_db_prefetch_mode[pch_idx] == MODE_POST_RD) {
        if(db_prefetch_rd_cnt_per_pch[pch_idx]==0) {
          if(each_pch_refreshing[pch_idx]) {
            m_db_prefetch_mode[pch_idx] = MODE_PRE_WR;
            // std::cout<<"["<<_ch_idx<<"] ["<<_pch_idx<<"] MODE Change from MODE_POST_RD to MODE_PRE_WR"<<std::endl;
          } else {
            m_db_prefetch_mode[pch_idx] = MODE_POST_WR;
            // std::cout<<"["<<_ch_idx<<"] ["<<_pch_idx<<"] MODE Change from MODE_POST_RD to MODE_POST_WR"<<std::endl;
          }           
        }
      } else { 
        // MODE_PRE_RD
        if(!m_enable_rd_prefetch[pch_idx]) {
          m_db_prefetch_mode[pch_idx] = MODE_POST_RD;
          // std::cout<<"["<<_ch_idx<<"] ["<<_pch_idx<<"] MODE Change from MODE_PRE_RD to MODE_POST_RD - "<<db_prefetch_rd_cnt_per_pch[pch_idx]<<std::endl;
        }
      }
      */
    };

    bool check_dram_refrsehing() override {
      bool is_refreshing = false;
      for(int i=0;i<each_pch_refreshing.size();i++) {
          if(each_pch_refreshing[i]) is_refreshing = true;
      }      
      return is_refreshing;
    };

    bool check_ch_refrsehing(const AddrVec_t& addr_vec) override {
      bool is_refreshing = each_pch_refreshing[addr_vec[0]*num_pseudo_ch+addr_vec[1]];
      return is_refreshing;
    };

    bool check_pch_refrsehing_by_idx(int ch_idx, int pch_idx) override {
      bool is_refreshing = each_pch_refreshing[ch_idx*num_pseudo_ch+pch_idx];
      return is_refreshing;
    };    

    int get_db_fetch_per_pch(const AddrVec_t& addr_vec) override {
      return db_prefetch_cnt_per_pch[addr_vec[0]*num_pseudo_ch+addr_vec[1]];
    };

    int get_db_rd_fetch_per_pch(const AddrVec_t& addr_vec) override {
      return db_prefetch_rd_cnt_per_pch[addr_vec[0]*num_pseudo_ch+addr_vec[1]];
    };    
    int get_db_wr_fetch_per_pch(const AddrVec_t& addr_vec) override {
      return db_prefetch_wr_cnt_per_pch[addr_vec[0]*num_pseudo_ch+addr_vec[1]];
    };        

    void set_db_fetch_per_pch(const AddrVec_t& addr_vec, int value, int rd_value, int wr_value) override {
      int pch_idx = addr_vec[0]*num_pseudo_ch+addr_vec[1];
      db_prefetch_cnt_per_pch[pch_idx]    = value;
      db_prefetch_rd_cnt_per_pch[pch_idx] = rd_value;
      db_prefetch_wr_cnt_per_pch[pch_idx] = wr_value;
    };    

    void reset_need_be_open_per_bank(u_int32_t channel_idx) override {
      need_be_open_per_bank[channel_idx].assign(need_be_open_per_bank[channel_idx].size(), false);
    };

    void set_need_be_open_per_bank(const AddrVec_t& addr_vec) override {
      if(addr_vec[5] != -1 && addr_vec[6] != -1) {
        uint32_t idx = addr_vec[1] * m_num_ranks * m_num_bankgroups * m_num_banks + 
                       addr_vec[4] * m_num_bankgroups * m_num_banks + 
                       addr_vec[5] * m_num_banks +
                       addr_vec[6];
        need_be_open_per_bank[addr_vec[0]][idx] = true;
      }
    };

    bool get_need_be_open_per_bank(const AddrVec_t& addr_vec) override {
      if(addr_vec[5] != -1 && addr_vec[6] != -1) {
        uint32_t idx = addr_vec[1] * m_num_ranks * m_num_bankgroups * m_num_banks + 
                       addr_vec[4] * m_num_bankgroups * m_num_banks + 
                       addr_vec[5] * m_num_banks +
                       addr_vec[6];
        return need_be_open_per_bank[addr_vec[0]][idx];
      } 
      return false;
    };        

    bool get_use_pch() override {
      return m_use_pch;
    };

    bool get_use_prefetch() override {
      return m_use_prefetch;
    };        

    // Print Request 
    void print_req(Request& req) {      
      std::cout<<"Final ["<<m_commands(req.final_command)<<"] Current ["<<m_commands(req.command)
                         <<"] CH["<<req.addr_vec[m_levels["channel"]]
                         <<"]PC["<<req.addr_vec[m_levels["pseudochannel"]]
                         <<"]BG["<<req.addr_vec[m_levels["bankgroup"]]
                         <<"]BK["<<req.addr_vec[m_levels["bank"]]
                         <<"]RO["<<req.addr_vec[m_levels["row"]]
                         <<"]CO["<<req.addr_vec[m_levels["column"]]<<"]"
                         <<"PF["<<req.is_db_cmd<<"]"<<std::endl;
    };

    void set_high_pri_prefetch(u_int32_t channel_id, u_int32_t pseudo_channel_id) {
      m_high_pri_prefetch[channel_id*num_pseudo_ch+pseudo_channel_id] = true;
      // db_prefetch_change_mode(channel_id,pseudo_channel_id);
      // std::cout<<"["<<channel_id<<"] ["<<pseudo_channel_id<<"] Enable RD Prefetch from DRAM to DB"<<std::endl;
    };
    void reset_high_pri_prefetch(u_int32_t channel_id, u_int32_t pseudo_channel_id) {
      m_high_pri_prefetch[channel_id*num_pseudo_ch+pseudo_channel_id] = false;
      // db_prefetch_change_mode(channel_id,pseudo_channel_id);
      // std::cout<<"["<<channel_id<<"] ["<<pseudo_channel_id<<"] Disable RD Prefetch from DRAM to DB"<<std::endl;
    };        

    bool get_pri_prefetch(u_int32_t channel_id, u_int32_t pseudo_channel_id) {
      return m_high_pri_prefetch[channel_id*num_pseudo_ch+pseudo_channel_id];
    };    

    int get_db_fetch_mode(u_int32_t channel_id, u_int32_t pseudo_channel_id) {
      // int pch_idx = channel_id*num_pseudo_ch + pseudo_channel_id;
      return -1;
    }    

    bool is_ndp_access(const AddrVec_t& addr_vec) override {
      // is NDP Unit Access or NDP Execution
      if(addr_vec[m_levels["row"]] == ndp_access_row) return true;
      else                                            return false;
    }

    Inst_Slot decoding_inst(uint64_t inst) {
      uint64_t opcode = (inst >> 58) & 0x3f;
      uint64_t opsize = (inst >> 51) & 0x7f;
      uint64_t id     = (inst >> 48) & 0x7;
      uint64_t bg     = (inst >> 45) & 0x7;
      uint64_t bk     = (inst >> 43) & 0x3;
      bool     wc     = (inst >> 42) & 0x1;  // bit[42]: wildcard flag
      uint64_t loop   = 0;
      uint64_t pc     = 0;
      if (opcode == m_ndp_inst_op.at("T_ADD") ||
          opcode == m_ndp_inst_op.at("T_MUL") ||
          opcode == m_ndp_inst_op.at("T_V_RED") ||
          opcode == m_ndp_inst_op.at("T_S_RED") ||
          opcode == m_ndp_inst_op.at("T_MAC") ||
          opcode == m_ndp_inst_op.at("T_MUL_REC")) {
        // NDP Self Execution Mode Increase Opsize x 2 (Each Instruction take two cycle)
        opsize = (opsize+1)*2 - 1;
      }

      if(opcode == m_ndp_inst_op.at("LOOP")) {
        loop = (inst >> 16) & 0x3ff;
        pc   = (inst >> 0) & 0x3ff;
      }
      #ifdef PRINT_DEBUG
      std::cout<<"decoding ["<<std::hex<<inst<<"] - opcode "<<opcode<<" opsize "<<opsize<<" id "<<id<<" bg "<<bg<<" bk "<<bk<<" wc "<<wc<<" loop "<<loop<<" pc "<<pc<<std::endl;
      #endif
      return Inst_Slot(true,opcode,opsize,id,bg,bk,wc,loop,pc);
    };

    void count_ndp_ops(u_int32_t channel_id, u_int32_t pseudo_channel_id, uint32_t opcode, uint32_t opsize) {
      uint32_t pch_id = channel_id*num_pseudo_ch+pseudo_channel_id;
      if(opcode == m_ndp_inst_op.at("LOAD")) {
        // WRITE
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ACC_BUF")] += opsize;
      } else if(opcode == m_ndp_inst_op.at("LOAD_ADD")) {
        // ADD - WRITE
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ACC_BUF")] += opsize;
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ADD")]     += opsize;
      } else if(opcode == m_ndp_inst_op.at("LOAD_MUL")) {
        // MUL - WRITE
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ACC_BUF")] += opsize;      
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("MUL")]     += opsize;
      } else if(opcode == m_ndp_inst_op.at("ADD")) {
        // READ - ADD- WRITE
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ACC_BUF")] += opsize * 2;
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ADD")]     += opsize;
      } else if(opcode == m_ndp_inst_op.at("MUL")) {
        // READ - MUL - WRITE
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ACC_BUF")] += opsize * 2;
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("MUL")]     += opsize;        
      } else if(opcode == m_ndp_inst_op.at("V_RED")) {
        // READ (one) - ADD - WRITE (one)
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ACC_BUF")] += (2);
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ADD")]     += opsize + 1;
      } else if(opcode == m_ndp_inst_op.at("S_RED")) {
        // ADDTree - WRITE 
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ACC_BUF")] += (opsize);
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ADDTree")] += opsize;
      } else if(opcode == m_ndp_inst_op.at("MAC")) {
        // READ - ADD - MUL - WRITE (One)
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ACC_BUF")]+= (opsize + 1);
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ADD")]    += opsize + 1;
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("MUL")]    += opsize;
      } else if(opcode == m_ndp_inst_op.at("SCALE_ADD")) {
        // READ - MUL - ADD - WRITE
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ACC_BUF")]+= (opsize*2);
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ADD")]    += opsize;
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("MUL")]    += opsize;
      } else if(opcode == m_ndp_inst_op.at("SUB_MUL_S_RED")) {
        // READ X (DRAM) - READ Y (VMA) - SUB - MUL(square) - ADDTree (scalar-reduce) - WRITE
        // Fuses ADD(sub) + MUL(square) + S_RED(reduce): X from DRAM, Y from VMA.
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ACC_BUF")] += (opsize * 3);
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ADD")]     += opsize;
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("MUL")]     += opsize;
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ADDTree")] += opsize;
      } else if(opcode == m_ndp_inst_op.at("T_ADD")) {
        // READ x 2 - ADD - WRITE 
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ACC_BUF")]+= (opsize*3);
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ADD")]    += opsize;
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("IMPL_EXEC")] += opsize;        
      } else if(opcode == m_ndp_inst_op.at("T_V_RED")) {
        // READ(one) - READ - ADD - WRITE (one)
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ACC_BUF")]+= (opsize + 2);
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ADD")]    += opsize + 1;
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("IMPL_EXEC")] += opsize;
      } else if(opcode == m_ndp_inst_op.at("T_S_RED")) {
        // READ - ADDTree - WRITE 
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ACC_BUF")]+= (opsize * 2);
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ADDTree")]+= opsize;
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("IMPL_EXEC")] += opsize;
      } else if(opcode == m_ndp_inst_op.at("T_MAC")) {
        // READ - READ - MUL - ADD - WRITE
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ACC_BUF")]+= (opsize*3);
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ADD")]    += opsize + 1;
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("MUL")]    += opsize;
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("IMPL_EXEC")] += opsize;
      } else if(opcode == m_ndp_inst_op.at("T_MUL_REC")) {
        // READ - MUL - ADDTree - WRITE  (multiply then vector-reduce, VMA-internal)
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ACC_BUF")]+= (opsize * 2);
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("MUL")]    += opsize;
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("ADDTree")]+= opsize;
        ndp_op_cnt_per_pch[pch_id][m_ndp_ops.at("IMPL_EXEC")] += opsize;
      }
    }

  private:
    void set_organization() {
      // Channel width
      m_channel_width = param_group("org").param<int>("channel_width").default_val(32);

      m_parity_width = param_group("org").param<int>("parity_width").default_val(8);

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

      /*
      for (int i = 0; i < m_levels.size(); i++){
        std::cout<<" Check level Name :"<<m_levels(i)<<" - "<<m_organization.count[i]<<std::endl;
      } 
        */     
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

      if(_density < 16384) {
        throw ConfigurationError("DDR5-PCH with NDP Not support the DRAM density under ({}) Mb.!", _density);
      }

      int num_channels = m_organization.count[m_levels["channel"]];
      int num_pseudochannel = m_organization.count[m_levels["pseudochannel"]];
      int num_ranks = m_organization.count[m_levels["rank"]];
      int num_bankgroups = m_organization.count[m_levels["bankgroup"]];
      int num_banks = m_organization.count[m_levels["bank"]];
      s_total_rfm_cycles.resize(num_channels * num_pseudochannel * num_ranks, 0);
      m_use_pch = true;
      m_num_channels      = num_channels;          
      m_num_pseudochannel = num_pseudochannel;     
      m_num_ranks         = num_ranks;             
      m_num_bankgroups    = num_bankgroups;        
      m_num_banks         = num_banks;       
 
      need_be_open_per_bank.resize(num_channels,std::vector<bool>(num_pseudochannel * num_bankgroups * num_banks, false));

      dq_scaling = 1;
      int real_num_dq_on_dimm = param_group("org").param<int>("real_dq").default_val(4);
      if(real_num_dq_on_dimm == 8)       dq_scaling = 2;
      else if(real_num_dq_on_dimm == 16) dq_scaling = 4;       

      if(num_ranks != 1) {
        throw ConfigurationError("The number of pseudo-channel DRAM ranks ({}) cannot be greater than “1”.!", num_ranks);
      }
      
      m_use_prefetch = param<bool>("use_db_fetch").default_val(false);
      m_num_ndp_inst_slot = param<int>("ndp_inst_slot").default_val(4);
      pre_wr_cnt_per_ch.resize(num_channels,0);
      post_wr_cnt_per_ch.resize(num_channels,0);
            
      num_pseudo_ch = num_pseudochannel;
      each_pch_refreshing.resize(num_channels * num_pseudochannel * num_ranks, false);
      db_prefetch_cnt_per_pch.resize(num_channels * num_pseudochannel * num_ranks, 0);
      m_db_prefetch_mode.resize(num_channels * num_pseudochannel * num_ranks,MODE_POST_WR);
      db_prefetch_rd_cnt_per_pch.resize(num_channels * num_pseudochannel * num_ranks,0);
      db_prefetch_wr_cnt_per_pch.resize(num_channels * num_pseudochannel * num_ranks,0);
      m_high_pri_prefetch.resize(num_channels * num_pseudochannel, false);
      for (int r = 0; r < num_channels * num_ranks; r++) {
        register_stat(s_total_rfm_cycles[r]).name("total_rfm_cycles_rank{}", r);
      }

      // Set NDP Unit
      // 8KB Instruction memory per pseudo channel 
      ins_mem_per_pch.resize(num_channels* num_pseudochannel,std::vector<u_int64_t>(128*8,0));
      // 32KB Data memory per pseudo channel 
      dat_mem_per_pch.resize(num_channels* num_pseudochannel,std::vector<u_int64_t>(128*4*8,0));

      ndp_status_per_pch.resize(num_channels* num_pseudochannel,m_ndp_status("idle"));      
      ndp_pc_per_pch.resize(num_channels* num_pseudochannel,0);      
      ndp_inst_slot_per_pch.resize(num_channels* num_pseudochannel,std::vector<Inst_Slot>(0,Inst_Slot()));      
      // Each PCH has 8 Loop Counter (equal TID)
      loop_cnt_per_pch.resize(num_channels * num_pseudochannel * 8 ,0);

      #ifdef PCH_DEBUG
      ndp_inst_hist_per_pch.resize(num_channels* num_pseudochannel,std::vector<Inst_Slot>(0,Inst_Slot()));  
      max_ndp_inst_hist = 32;

      ch_idx = m_levels("channel");
      psuedo_ch_idx = m_levels("pseudochannel");
      bankgroup_idx = m_levels("bankgroup");
      bank_idx = m_levels("bank");
      row_idx = m_levels("row");      
      #endif 


      // Command from MC to DB (NDP Unit)
      pipe_ndp_latency_per_pch.resize(num_channels*num_pseudochannel,std::vector<int>(0,0));
      pipe_ndp_cmd_per_pch.resize(num_channels*num_pseudochannel,std::vector<int>(0,0));
      pipe_ndp_addr_per_pch.resize(num_channels*num_pseudochannel,std::vector<AddrVec_t>(0,AddrVec_t(0)));     
      pipe_ndp_id_per_pch.resize(num_channels*num_pseudochannel,std::vector<int>(0,0));     
      pipe_ndp_payload_valid_per_pch.resize(num_channels*num_pseudochannel,std::vector<bool>(0,false));     
      
      ndp_valid_per_pch.resize(num_channels* num_pseudochannel,false);
      ndp_cmd_per_pch.resize(num_channels* num_pseudochannel,0);
      ndp_id_per_pch.resize(num_channels* num_pseudochannel,0);
      ndp_addr_per_pch.resize(num_channels* num_pseudochannel,AddrVec_t(0));
      ndp_payload_valid_per_pch.resize(num_channels* num_pseudochannel,false);
      
      //payload
      pipe_ndp_payload_per_pch.resize(num_channels*num_pseudochannel,std::vector<std::vector<uint64_t>>(0,std::vector<uint64_t>(0,0)));      

      ndp_access_row          = (m_organization.count[m_levels["row"]] - 1);
      if(real_num_dq_on_dimm == 16) {
        //x16 DRAM with 4BG and 4BK per BG
        m_ndp_scaling           = 4;
        ndp_ctrl_access_bk      = 3;
        ndp_ctrl_access_bg      = 1;
        ndp_ins_mem_access_bk   = 3;
        ndp_ins_mem_access_bg   = 0;
        ndp_dat_mem_access_bk   = 2;
        ndp_dat_mem_access_bg   = 3; // BG0-BG3
      } else if(real_num_dq_on_dimm == 8) {
        // x8 DRAM: 8BG,4BK per BG --> 32 BK with 128 COL
        m_ndp_scaling           = 2;
        ndp_ctrl_access_bk      = 3;
        ndp_ctrl_access_bg      = 5;
        ndp_ins_mem_access_bk   = 3;
        ndp_ins_mem_access_bg   = 4;
        ndp_dat_mem_access_bk   = 3; // BK2-3
        ndp_dat_mem_access_bg   = 3; // BG0-BG3      
      } else {
        // x4 DRAM with 8BG and 4 BK per BG
        m_ndp_scaling           = 1;
        ndp_ctrl_access_bk      = 3;
        ndp_ctrl_access_bg      = 5;
        ndp_ins_mem_access_bk   = 3;
        ndp_ins_mem_access_bg   = 4;
        ndp_dat_mem_access_bk   = 3; // BK3
        ndp_dat_mem_access_bg   = 3; // BG0-BG3        
      }

      // NDP Ops Counter
      ndp_op_cnt_per_pch.resize(num_channels*num_pseudochannel,std::vector<uint64_t>(m_ndp_ops.size(),0));     
      // NDP RD CONF REG RESPONSE (magic path... to simple simulation)
      ndp_rd_config_reg_per_pch.resize(num_channels*num_pseudochannel,std::vector<int>(0,0));      
      pch_dsnc_status_cnt.resize(num_channels*num_pseudochannel,std::vector<size_t>(9,0));

      // NDP Segment Tracking init
      int total_pch = num_channels * num_pseudochannel;
      ndp_segments_per_pch.resize(total_pch);
      ndp_cur_segment_per_pch.resize(total_pch, {0, NdpSegType::UNKNOWN, 0, 0, 0});
      ndp_seg_tracking_per_pch.resize(total_pch, false);
      ndp_seg_cnt_per_pch.resize(total_pch, 0);

      // NDP Segment Tracking enable option (default: false)
      if (auto node = m_config["ndp_seg_tracking_enable"]) {
        m_ndp_seg_tracking_enable = node.as<bool>();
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
          case 1:  return 0;
          case 2:  return 1;
          case 4:  return 2;
          default: return -1;
        }
      }(dq_scaling);      
      // int dq_id = [](int dq) -> int {
      //   switch (dq) {
      //     case 4:  return 0;
      //     case 8:  return 1;
      //     case 16: return 2;
      //     default: return -1;
      //   }
      // }(m_organization.dq);

      int rate_id = [](int rate) -> int {
        switch (rate) {
          case 3200:  return 0;
          case 4800:  return 1;
          case 6400:  return 2;
          case 7200:  return 3;
          case 8000:  return 4;
          case 8800:  return 5;          
          default:    return -1;
        }
      }(m_timing_vals("rate"));
      

      constexpr int nRRDL_TABLE[3][6] = {
      // 3200,4800,6400,7200,8000,8800  
        { 5, 13, 17, 17, 16, 18},  // x4
        { 5, 13, 17, 17, 16, 18},  // x8
        { 5, 13, 17, 17, 16, 18},  // x16
      };
      constexpr int nFAW_TABLE[3][6] = {
      // 3200,4800, 6400, 7200, 8000, 8800
        { 40, 33, 33, 33, 32, 33},  // x4
        { 32, 33, 33, 33, 32, 37},  // x8
        { 32, 41, 43, 41, 40, 44},  // x16
      };

      if (dq_id != -1 && rate_id != -1) {
        m_timing_vals("nRRDL") = nRRDL_TABLE[dq_id][rate_id];
        m_timing_vals("nFAW")  = nFAW_TABLE [dq_id][rate_id];
      }

      // tCCD_L_WR2 (without RMW) table
      constexpr int nCCD_L_WR2_TABLE[6] = {
      // 3200 / 4800 / 6400 / 7200 / 8000 / 8800
        16,25,33,37,40,45
      };
      if (dq_id == 0) {
        m_timing_vals("nCCDL_WR") = nCCD_L_WR2_TABLE[rate_id];
      }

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

      m_RH_radius = param<int>("RH_radius").desc("The number of rows to refresh on each side").default_val(2);

      m_timing_vals("nRFC1")  = JEDEC_rounding_DDR5(tRFC_TABLE[0][density_id], tCK_ps);
      m_timing_vals("nRFC2")  = JEDEC_rounding_DDR5(tRFC_TABLE[1][density_id], tCK_ps);
      m_timing_vals("nRFCsb") = JEDEC_rounding_DDR5(tRFCsb_TABLE[0][density_id], tCK_ps);
      m_timing_vals("nREFI")  = JEDEC_rounding_DDR5(tREFI_BASE, tCK_ps);

      m_timing_vals("nRFM1")  = m_timing_vals("nRFC1");
      m_timing_vals("nRFM2")  = m_timing_vals("nRFC2");
      m_timing_vals("nRFMsb") = m_timing_vals("nRFCsb") * m_RH_radius;

      // tRRF table (unit is nanosecond!)
      constexpr int tRRFsb_TABLE[2][3] = {
      //  8Gb 16Gb 32Gb  
        { 70,  70,  70 }, // tRRFab
        { 60,  60,  60 }, // tRRFsb
      };
      m_BRC = param_group("RFM").param<int>("BRC").default_val(2);
      m_timing_vals("nDRFMab") = 2 * m_BRC * JEDEC_rounding_DDR5(tRRFsb_TABLE[0][density_id], tCK_ps);
      m_timing_vals("nDRFMsb") = 2 * m_BRC * JEDEC_rounding_DDR5(tRRFsb_TABLE[1][density_id], tCK_ps);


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
      // Set read latency
      // pCH DDR5 has 4 time long nBL (but..narrow DQ)
      io_boost = param_group("org").param<int>("io_boost").default_val(1);
      if(!(io_boost == 1 || io_boost == 2 || io_boost == 4)) {
        throw ConfigurationError("IO Boost can be configured to 1, 2 or 4, but not {}", io_boost);
      }
      m_read_latency = m_timing_vals("nCL") + m_timing_vals("nBL") * (4 / io_boost);

      constexpr int nCCDS_WTR_TABLE[3][6] = {
      // 3200,4800,6400,7200,8000,8800  
        {(22+(4*8)+4),(38+(4*8)+6),(44+(4*8)+9),(50+(4*8)+9),(54+(4*8)+8),(60+(4*8)+6)}, // IO BOOST 1
        {(22+(2*8)+4),(38+(2*8)+6),(44+(2*8)+9),(50+(2*8)+9),(54+(2*8)+8),(60+(1*8)+6)}, // IO BOOST 2
        {(22+(1*8)+4),(38+(1*8)+6),(44+(1*8)+9),(50+(1*8)+9),(54+(1*8)+8),(60+(1*8)+6)}, // IO BOOST 4
      };
      constexpr int nCCDL_WTR_TABLE[3][6] = {
      // 3200,4800,6400,7200,8000,8800  
        {(22+(4*8)+16),(38+(4*8)+24),(44+(4*8)+33),(50+(4*8)+37),(54+(4*8)+40),(60+(4*8)+45)}, 
        {(22+(2*8)+16),(38+(2*8)+24),(44+(2*8)+33),(50+(2*8)+37),(54+(2*8)+40),(60+(2*8)+45)}, 
        {(22+(1*8)+16),(38+(1*8)+24),(44+(1*8)+33),(50+(1*8)+37),(54+(1*8)+40),(60+(1*8)+45)}, 
      };     
      
      int io_boost_idx = [](int io_boost_lvl) -> int { 
        switch (io_boost_lvl) {
          case 1:  return 0;
          case 2:  return 1;
          case 4:  return 2;
          default: return -1;
        }
      }(io_boost);
           
      m_timing_vals("nCCDS_WTR") = nCCDS_WTR_TABLE[io_boost_idx][rate_id];
      m_timing_vals("nCCDL_WTR") = nCCDL_WTR_TABLE[io_boost_idx][rate_id];

      // When Use x8 or x16 DRAM devcie
      if(dq_scaling == 2 || dq_scaling == 4) {
        int old_nCL = m_timing_vals("nCL");
        int old_nWR = m_timing_vals("nWR");
        m_timing_vals("nCL") = m_timing_vals("nCL") + (int)(10*1000/m_timing_vals("tCK_ps"));
        m_timing_vals("nWR") = m_timing_vals("nWR") + (int)(10*1000/m_timing_vals("tCK_ps"));
        m_logger->info(" USE x8 or x16 DRAM Device!");      
        m_logger->info("  - Timing Parameter Change nCL form {} to {}",old_nCL,m_timing_vals("nCL"));      
        m_logger->info("  - Timing Parameter Change nWL form {} to {}",old_nWR,m_timing_vals("nWR"));      
      }

      // Populate the timing constraints
      #define V(timing) (m_timing_vals(timing))
      auto all_commands = std::vector<std::string_view>(m_commands.begin(), m_commands.end());
      populate_timingcons(this, {
          /*** Channel ***/ 
          // Two-Cycle Commands
          {.level = "channel", .preceding = {"ACT", "RD", "RDA", "WR", "WRA", 
                                             "PRE_RD", "PRE_RDA", "POST_WR", "POST_WRA",
                                             "P_ACT",  "PRE_WR",  "POST_RD",
                                             "NDP_DRAM_RD", "NDP_DRAM_WR", "NDP_DRAM_RDA", "NDP_DRAM_WRA","NDP_DB_RD", "NDP_DB_WR"}, .following = all_commands, .latency = 2},
          
          // CAS <-> CAS
          /// Data bus occupancy //
          // {.level = "channel", .preceding = {"RD", "RDA"}, .following = {"RD", "RDA"}, .latency = V("nBL")},
          // {.level = "channel", .preceding = {"WR", "WRA"}, .following = {"WR", "WRA"}, .latency = V("nBL")},          
          // {.level = "pseudochannel", .preceding = {"RD", "RDA"}, .following = {"RD", "RDA"}, .latency = 4*V("nBL")},
          // {.level = "pseudochannel", .preceding = {"WR", "WRA"}, .following = {"WR", "WRA"}, .latency = 4*V("nBL")},
          {.level = "narrowio", .preceding = {"RD", "RDA", "POST_RD", "NDP_DB_RD"}, .following = {"RD", "RDA", "POST_RD", "NDP_DB_RD"},  .latency = (V("nBL")*(4/io_boost))},
          {.level = "narrowio", .preceding = {"RD", "RDA", "POST_RD", "NDP_DB_RD"}, .following = {"WR", "WRA", "PRE_WR", "NDP_DB_WR"},   .latency = V("nCL") + (V("nBL")*4/io_boost) + 2 - V("nCWL") + 2},
          {.level = "narrowio", .preceding = {"WR", "WRA", "PRE_WR", "NDP_DB_WR"},  .following = {"WR", "WRA", "PRE_WR", "NDP_DB_WR"},   .latency = (V("nBL")*4/io_boost)},          
          {.level = "narrowio", .preceding = {"WR", "WRA", "PRE_WR", "NDP_DB_WR"},  .following = {"RD", "RDA", "POST_RD", "NDP_DB_RD"},  .latency = V("nCCDS_WTR")},          

          {.level = "wideio", .preceding = {"RD", "RDA", "PRE_RD",  "PRE_RDA", "NDP_DRAM_RD", "NDP_DRAM_RDA"},  .following = {"RD", "RDA", "PRE_RD",  "PRE_RDA", "NDP_DRAM_RD", "NDP_DRAM_RDA"},  .latency = V("nBL")},
          {.level = "wideio", .preceding = {"RD", "RDA", "PRE_RD",  "PRE_RDA", "NDP_DRAM_RD", "NDP_DRAM_RDA"},  .following = {"WR", "WRA", "POST_WR", "POST_WRA","NDP_DRAM_WR", "NDP_DRAM_WRA"}, .latency = V("nCL") + V("nBL") + 2 - V("nCWL") + 2},
          {.level = "wideio", .preceding = {"WR", "WRA"},                                                       .following = {"WR", "WRA", "POST_WR", "POST_WRA", "NDP_DRAM_WR", "NDP_DRAM_WRA"}, .latency = (V("nBL")*4/io_boost)},
          {.level = "wideio", .preceding = {"POST_WR", "POST_WRA", "NDP_DRAM_WR", "NDP_DRAM_WRA"},              .following = {"WR", "WRA", "POST_WR", "POST_WRA", "NDP_DRAM_WR", "NDP_DRAM_WRA"}, .latency = V("nBL")},
          {.level = "wideio", .preceding = {"WR", "WRA"},                                                       .following = {"RD", "RDA", "PRE_RD",  "PRE_RDA", "NDP_DRAM_RD", "NDP_DRAM_RDA"},  .latency = V("nCCDS_WTR")},
          {.level = "wideio", .preceding = {"POST_WR", "POST_WRA", "NDP_DRAM_WR", "NDP_DRAM_WRA"},              .following = {"RD", "RDA", "PRE_RD",  "PRE_RDA", "NDP_DRAM_RD", "NDP_DRAM_RDA"},  .latency = V("nCCDS_WTR_WI")},
          
          
          /*** Rank (or different BankGroup) ***/ 
          // CAS <-> CAS
          /// nCCDS is the minimal latency for column commands 
          {.level = "rank", .preceding = {"RD", "RDA", "PRE_RD", "PRE_RDA", "NDP_DRAM_RD", "NDP_DRAM_RDA"},   .following = {"RD", "RDA",  "PRE_RD", "PRE_RDA", "NDP_DRAM_RD", "NDP_DRAM_RDA"},   .latency = V("nCCDS")},
          {.level = "rank", .preceding = {"WR", "WRA", "POST_WR", "POST_WRA", "NDP_DRAM_WR", "NDP_DRAM_WRA"}, .following = {"WR", "WRA", "POST_WR", "POST_WRA", "NDP_DRAM_WR", "NDP_DRAM_WRA"},  .latency = V("nCCDS_WR")},
          /// RD <-> WR, Minimum Read to Write, Assuming Read DQS Offset = 0, tRPST = 0.5, tWPRE = 2 tCK                          
          {.level = "rank", .preceding = {"RD",     "RDA"},                                      .following = {"WR", "WRA", "POST_WR", "POST_WRA", "NDP_DRAM_WR", "NDP_DRAM_WRA"}, .latency = V("nCL") + (V("nBL")*4/io_boost) + 2 - V("nCWL") + 2},   // nCCDS_RTW
          {.level = "rank", .preceding = {"PRE_RD", "PRE_RDA", "NDP_DRAM_RD", "NDP_DRAM_RDA"},   .following = {"WR", "WRA", "POST_WR", "POST_WRA", "NDP_DRAM_WR", "NDP_DRAM_WRA"}, .latency = V("nCL") + V("nBL") + 2 - V("nCWL") + 2},   // nCCDS_RTW
          /// WR <-> RD, Minimum Read after Write
          {.level = "rank", .preceding = {"WR",      "WRA"},                                     .following = {"RD", "RDA", "PRE_RD",  "PRE_RDA", "NDP_DRAM_RD", "NDP_DRAM_RDA"}, .latency = V("nCCDS_WTR")},
          {.level = "rank", .preceding = {"POST_WR", "POST_WRA", "NDP_DRAM_WR", "NDP_DRAM_WRA"}, .following = {"RD", "RDA", "PRE_RD",  "PRE_RDA", "NDP_DRAM_RD", "NDP_DRAM_RDA"}, .latency = V("nCCDS_WTR_WI")},           

          /// CAS <-> CAS between sibling ranks, nCS (rank switching) is needed for new DQS
          {.level = "rank", .preceding = {"RD", "RDA"}, 
                            .following = {"RD", "RDA", "WR", "WRA", "PRE_RD", "PRE_RDA", "POST_WR", "POST_WRA", "NDP_DRAM_RD", "NDP_DRAM_WR", "NDP_DRAM_RDA", "NDP_DRAM_WRA"}, 
                            .latency = (V("nBL")*4/io_boost) + V("nCS"), .is_sibling = true},
          {.level = "rank", .preceding = {"PRE_RD", "PRE_RDA", "NDP_DRAM_RD", "NDP_DRAM_RDA"}, 
                            .following = {"RD", "RDA", "WR", "WRA", "PRE_RD", "PRE_RDA", "POST_WR", "POST_WRA","NDP_DRAM_RD", "NDP_DRAM_WR", "NDP_DRAM_RDA", "NDP_DRAM_WRA"}, 
                            .latency = V("nBL") + V("nCS"), .is_sibling = true},
          {.level = "rank", .preceding = {"WR", "WRA"}, 
                            .following = {"RD", "RDA","PRE_RD", "PRE_RDA", "NDP_DRAM_RD", "NDP_DRAM_RDA"}, 
                            .latency = V("nCL")  + (V("nBL")*4/io_boost) + V("nCS") - V("nCWL"), .is_sibling = true},
          {.level = "rank", .preceding = {"POST_WR", "POST_WRA", "NDP_DRAM_WR", "NDP_DRAM_WRA"}, 
                            .following = {"RD", "RDA","PRE_RD", "PRE_RDA", "NDP_DRAM_RD", "NDP_DRAM_RDA"}, 
                            .latency = V("nCL")  + V("nBL") + V("nCS") - V("nCWL"), .is_sibling = true},
          /// CAS <-> PREab
          {.level = "rank", .preceding = {"RD", "PRE_RD", "NDP_DRAM_RD"}, .following = {"PREA"}, .latency = V("nRTP")},
          {.level = "rank", .preceding = {"WR"},                          .following = {"PREA"}, .latency = V("nCWL") + (V("nBL")*4/io_boost) + V("nWR")},          
          {.level = "rank", .preceding = {"POST_WR", "NDP_DRAM_WR"},      .following = {"PREA"}, .latency = V("nCWL") + V("nBL") + V("nWR")},
          /// RAS <-> RAS
          {.level = "rank", .preceding = {"ACT"}, .following = {"ACT"}, .latency = V("nRRDS")},          
          {.level = "rank", .preceding = {"ACT"}, .following = {"ACT"}, .latency = V("nFAW"), .window = 4},          
          {.level = "rank", .preceding = {"ACT"}, .following = {"PREA"}, .latency = V("nRAS")},          
          {.level = "rank", .preceding = {"PREA"}, .following = {"ACT"}, .latency = V("nRP")},          
          /// RAS <-> REF
          // {.level = "rank", .preceding = {"ACT"}, .following = {"REFab", "RFMab", "DRFMab"}, .latency = V("nRC")},
          {.level = "rank", .preceding = {"ACT"}, .following = {"REFab"}, .latency = V("nRC")},          
          
          // {.level = "rank", .preceding = {"PRE", "PREsb"}, .following = {"REFab", "RFMab", "DRFMab"}, .latency = V("nRP")},        
          {.level = "rank", .preceding = {"PRE", "PREsb"}, .following = {"REFab"}, .latency = V("nRP")},  
          // {.level = "rank", .preceding = {"PREA"}, .following = {"REFab", "RFMab", "DRFMab", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nRP")},   
          {.level = "rank", .preceding = {"PREA"}, .following = {"REFab", "REFsb"}, .latency = V("nRP")},          
          // {.level = "rank", .preceding = {"RDA"}, .following = {"REFab", "RFMab", "DRFMab"}, .latency = V("nRP") + V("nRTP")},      
          {.level = "rank", .preceding = {"RDA", "PRE_RDA", "NDP_DRAM_RDA"}, .following = {"REFab"}, .latency = V("nRTP") + V("nRP")},     
          // {.level = "rank", .preceding = {"WRA"}, .following = {"REFab", "RFMab", "DRFMab"}, .latency = V("nCWL") + V("nBL") + V("nWR") + V("nRP")},        
          {.level = "rank", .preceding = {"WRA"}, .following = {"REFab"}, .latency = V("nCWL") + (V("nBL")*4/io_boost) + V("nWR") + V("nRP")},   
          {.level = "rank", .preceding = {"POST_WRA","NDP_DRAM_WRA"}, .following = {"REFab"}, .latency = V("nCWL") + V("nBL") + V("nWR") + V("nRP")},   
          // {.level = "rank", .preceding = {"REFab"}, .following = {"ACT", "PREA", "REFab", "RFMab", "DRFMab", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nRFC1")},       
          {.level = "rank", .preceding = {"REFab"}, .following = {"ACT", "PREA", "REFab", "REFsb"}, .latency = V("nRFC1")},     
          // {.level = "rank", .preceding = {"RFMab"}, .following = {"ACT", "PREA", "REFab", "RFMab", "DRFMab", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nRFM1")},          
          // {.level = "rank", .preceding = {"DRFMab"}, .following = {"ACT", "PREA", "REFab", "RFMab", "DRFMab", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nDRFMab")},          
          // {.level = "rank", .preceding = {"REFsb"},  .following = {"PREA", "REFab", "RFMab", "DRFMab"}, .latency = V("nRFCsb")},  
          {.level = "rank", .preceding = {"REFsb"},  .following = {"PREA", "REFab"}, .latency = V("nRFCsb")},  
          // {.level = "rank", .preceding = {"RFMsb"},  .following = {"PREA", "REFab", "RFMab", "DRFMab"}, .latency = V("nRFMsb")},  
          // {.level = "rank", .preceding = {"DRFMsb"}, .following = {"PREA", "REFab", "RFMab", "DRFMab"}, .latency = V("nDRFMsb")},  
          /*** Same Bank Group ***/ 
          /// CAS <-> CAS
          
          {.level = "bankgroup", .preceding = {"RD", "RDA", "PRE_RD",  "PRE_RDA", "NDP_DRAM_RD", "NDP_DRAM_RDA"},  .following = {"RD", "RDA", "PRE_RD",  "PRE_RDA", "NDP_DRAM_RD", "NDP_DRAM_RDA"}, .latency = V("nCCDL")},          
          {.level = "bankgroup", .preceding = {"WR", "WRA", "POST_WR", "POST_WRA", "NDP_DRAM_WR", "NDP_DRAM_WRA"}, .following = {"WR", "WRA", "POST_WR", "POST_WRA", "NDP_DRAM_WR", "NDP_DRAM_WRA"}, .latency = V("nCCDL_WR")},          
          {.level = "bankgroup", .preceding = {"WR",      "WRA"},                                     .following = {"RD", "RDA", "PRE_RD",  "PRE_RDA", "NDP_DRAM_RD", "NDP_DRAM_RDA"}, .latency = V("nCCDL_WTR")},
          {.level = "bankgroup", .preceding = {"POST_WR", "POST_WRA", "NDP_DRAM_WR", "NDP_DRAM_WRA"}, .following = {"RD", "RDA", "PRE_RD",  "PRE_RDA", "NDP_DRAM_RD", "NDP_DRAM_RDA"}, .latency = V("nCCDL_WTR_WI")},
          /// RAS <-> RAS
          {.level = "bankgroup", .preceding = {"ACT"}, .following = {"ACT"}, .latency = V("nRRDL")},  
          
          /*** Bank ***/ 
          // {.level = "bank", .preceding = {"ACT"}, .following = {"ACT", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nRC")},  
          {.level = "bank", .preceding = {"ACT"}, .following = {"ACT", "REFsb"}, .latency = V("nRC")},  
          {.level = "bank", .preceding = {"ACT"}, .following = {"RD", "RDA", "WR", "WRA", "PRE_RD", "PRE_RDA", "POST_WR", "POST_WRA", "NDP_DRAM_RD", "NDP_DRAM_RDA", "NDP_DRAM_WR", "NDP_DRAM_WRA"}, .latency = V("nRCD")},  
          {.level = "bank", .preceding = {"ACT"}, .following = {"PRE", "PREsb"}, .latency = V("nRAS")},  
          // {.level = "bank", .preceding = {"PRE", "PREsb"}, .following = {"ACT", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nRP")}, 
          {.level = "bank", .preceding = {"PRE", "PREsb"},                 .following = {"ACT", "REFsb"}, .latency = V("nRP")},   
          {.level = "bank", .preceding = {"RD", "PRE_RD", "NDP_DRAM_RD"},  .following = {"PRE", "PREsb"}, .latency = V("nRTP")},  
          {.level = "bank", .preceding = {"WR"},                           .following = {"PRE", "PREsb"}, .latency = V("nCWL") + (V("nBL")*4/io_boost) + V("nWR")},  
          {.level = "bank", .preceding = {"POST_WR", "NDP_DRAM_WR"},       .following = {"PRE", "PREsb"}, .latency = V("nCWL") + V("nBL") + V("nWR")},  
          // {.level = "bank", .preceding = {"RDA"}, .following = {"ACT", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nRTP") + V("nRP")},  
          {.level = "bank", .preceding = {"RDA", "PRE_RDA", "NDP_DRAM_RDA"}, .following = {"ACT", "REFsb"}, .latency = V("nRTP") + V("nRP")},  
          // {.level = "bank", .preceding = {"WRA"}, .following = {"ACT", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nCWL") + 4*V("nBL") + V("nWR") + V("nRP")},
          {.level = "bank", .preceding = {"WRA"},                       .following = {"ACT", "REFsb"}, .latency = V("nCWL") + (V("nBL")*4/io_boost) + V("nWR") + V("nRP")},  
          {.level = "bank", .preceding = {"POST_WRA", "NDP_DRAM_WRA"},  .following = {"ACT", "REFsb"}, .latency = V("nCWL") + V("nBL") + V("nWR") + V("nRP")},  
          {.level = "bank", .preceding = {"WR"},                        .following = {"RDA"}, .latency = V("nCWL") + (V("nBL")*4/io_boost) + V("nWR") - V("nRTP")},  
          {.level = "bank", .preceding = {"POST_WRA", "NDP_DRAM_WRA"},  .following = {"RDA"}, .latency = V("nCWL") + V("nBL") + V("nWR") - V("nRTP")},  

          /// Same-bank refresh/RFM timings. The timings of the bank in other BGs will be updated by action function
          // {.level = "bank", .preceding = {"REFsb"},  .following = {"ACT", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nRFCsb")},  
          {.level = "bank", .preceding = {"REFsb"},  .following = {"ACT", "REFsb"}, .latency = V("nRFCsb")},
          // {.level = "bank", .preceding = {"RFMsb"},  .following = {"ACT", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nRFMsb")},  
          // {.level = "bank", .preceding = {"DRFMsb"}, .following = {"ACT", "REFsb", "RFMsb", "DRFMsb"}, .latency = V("nDRFMsb")},  
        }
      );
      #undef V
      
    };

    void set_actions() {
      m_actions.resize(m_levels.size(), std::vector<ActionFunc_t<Node>>(m_commands.size()));

      // Rank Actions
      m_actions[m_levels["rank"]][m_commands["PREA"]] = Lambdas::Action::Rank::PREab<DDR5PCH>;
      m_actions[m_levels["rank"]][m_commands["REFab"]] = Lambdas::Action::Rank::REFab<DDR5PCH>;
      m_actions[m_levels["rank"]][m_commands["REFab_end"]] = Lambdas::Action::Rank::REFab_end<DDR5PCH>;
      // m_actions[m_levels["rank"]][m_commands["RFMab"]] = Lambdas::Action::Rank::REFab<DDR5PCH>;
      // m_actions[m_levels["rank"]][m_commands["RFMab_end"]] = Lambdas::Action::Rank::REFab_end<DDR5PCH>;
      // m_actions[m_levels["rank"]][m_commands["DRFMab"]] = Lambdas::Action::Rank::REFab<DDR5PCH>;
      // m_actions[m_levels["rank"]][m_commands["DRFMab_end"]] = Lambdas::Action::Rank::REFab_end<DDR5PCH>;
      
      // Same-Bank Actions.
      m_actions[m_levels["bankgroup"]][m_commands["PREsb"]] = Lambdas::Action::BankGroup::PREsb<DDR5PCH>;

      // We call update_timing for the banks in other BGs here
      m_actions[m_levels["bankgroup"]][m_commands["REFsb"]]  = Lambdas::Action::BankGroup::REFsb<DDR5PCH>;
      m_actions[m_levels["bankgroup"]][m_commands["REFsb_end"]]  = Lambdas::Action::BankGroup::REFsb_end<DDR5PCH>;
      // m_actions[m_levels["bankgroup"]][m_commands["RFMsb"]]  = Lambdas::Action::BankGroup::REFsb<DDR5PCH>;
      // m_actions[m_levels["bankgroup"]][m_commands["RFMsb_end"]]  = Lambdas::Action::BankGroup::REFsb_end<DDR5PCH>;
      // m_actions[m_levels["bankgroup"]][m_commands["DRFMsb"]] = Lambdas::Action::BankGroup::REFsb<DDR5PCH>;
      // m_actions[m_levels["bankgroup"]][m_commands["DRFMsb_end"]] = Lambdas::Action::BankGroup::REFsb_end<DDR5PCH>;

      // Bank actions
      m_actions[m_levels["bank"]][m_commands["ACT"]]          = Lambdas::Action::Bank::ACT<DDR5PCH>;
      m_actions[m_levels["bank"]][m_commands["PRE"]]          = Lambdas::Action::Bank::PRE<DDR5PCH>;
      m_actions[m_levels["bank"]][m_commands["RDA"]]          = Lambdas::Action::Bank::PRE<DDR5PCH>;
      m_actions[m_levels["bank"]][m_commands["PRE_RDA"]]      = Lambdas::Action::Bank::PRE<DDR5PCH>;
      m_actions[m_levels["bank"]][m_commands["WRA"]]          = Lambdas::Action::Bank::PRE<DDR5PCH>;
      m_actions[m_levels["bank"]][m_commands["POST_WRA"]]     = Lambdas::Action::Bank::PRE<DDR5PCH>;
      m_actions[m_levels["bank"]][m_commands["NDP_DRAM_RDA"]] = Lambdas::Action::Bank::PRE<DDR5PCH>;
      m_actions[m_levels["bank"]][m_commands["NDP_DRAM_WRA"]] = Lambdas::Action::Bank::PRE<DDR5PCH>;

      m_actions[m_levels["bank"]][m_commands["P_ACT"]]    = Lambdas::Action::Bank::P_ACT<DDR5PCH>;
      m_actions[m_levels["bank"]][m_commands["P_PRE"]]    = Lambdas::Action::Bank::P_PRE<DDR5PCH>;
    };

    void set_preqs() {
      m_preqs.resize(m_levels.size(), std::vector<PreqFunc_t<Node>>(m_commands.size()));

      // Rank Preqs
      m_preqs[m_levels["rank"]][m_commands["REFab"]]          = Lambdas::Preq::Rank::RequireAllBanksClosed<DDR5PCH>;
      // m_preqs[m_levels["rank"]][m_commands["RFMab"]]  = Lambdas::Preq::Rank::RequireAllBanksClosed<DDR5PCH>;
      // m_preqs[m_levels["rank"]][m_commands["DRFMab"]] = Lambdas::Preq::Rank::RequireAllBanksClosed<DDR5PCH>;

      m_preqs[m_levels["rank"]][m_commands["PRE_WR"]]          = Lambdas::Preq::Rank::NoRequire<DDR5PCH>;
      m_preqs[m_levels["rank"]][m_commands["POST_RD"]]         = Lambdas::Preq::Rank::NoRequire<DDR5PCH>;      
      // Same-Bank Preqs.
      m_preqs[m_levels["rank"]][m_commands["REFsb"]]  = Lambdas::Preq::Rank::RequireSameBanksClosed<DDR5PCH>;
      // m_preqs[m_levels["rank"]][m_commands["RFMsb"]]  = Lambdas::Preq::Rank::RequireSameBanksClosed<DDR5PCH>;
      // m_preqs[m_levels["rank"]][m_commands["DRFMsb"]] = Lambdas::Preq::Rank::RequireSameBanksClosed<DDR5PCH>;

      // Bank Preqs
      m_preqs[m_levels["bank"]][m_commands["RD"]]              = Lambdas::Preq::Bank::PCHRequireRowOpen<DDR5PCH>;
      m_preqs[m_levels["bank"]][m_commands["PRE_RD"]]          = Lambdas::Preq::Bank::PCHRequireRowOpen<DDR5PCH>;
      m_preqs[m_levels["bank"]][m_commands["WR"]]              = Lambdas::Preq::Bank::PCHRequireRowOpen<DDR5PCH>;
      m_preqs[m_levels["bank"]][m_commands["POST_WR"]]         = Lambdas::Preq::Bank::PCHRequireRowOpen<DDR5PCH>;
      m_preqs[m_levels["bank"]][m_commands["NDP_DRAM_RD"]]     = Lambdas::Preq::Bank::PCHRequireRowOpen<DDR5PCH>;
      m_preqs[m_levels["bank"]][m_commands["NDP_DRAM_WR"]]     = Lambdas::Preq::Bank::PCHRequireRowOpen<DDR5PCH>;
      m_preqs[m_levels["bank"]][m_commands["NDP_DRAM_RDA"]]    = Lambdas::Preq::Bank::PCHRequireRowOpen<DDR5PCH>;
      m_preqs[m_levels["bank"]][m_commands["NDP_DRAM_WRA"]]    = Lambdas::Preq::Bank::PCHRequireRowOpen<DDR5PCH>;
      m_preqs[m_levels["bank"]][m_commands["ACT"]]             = Lambdas::Preq::Bank::PCHRequireRowOpen<DDR5PCH>;
      m_preqs[m_levels["bank"]][m_commands["PRE"]]             = Lambdas::Preq::Bank::RequireBankClosed<DDR5PCH>;

      // m_preqs[m_levels["bank"]][m_commands["PRE_WR"]]          = Lambdas::Preq::Bank::RequireFakeRowOpen<DDR5PCH>;
      // m_preqs[m_levels["bank"]][m_commands["POST_RD"]]         = Lambdas::Preq::Bank::RequireFakeRowOpen<DDR5PCH>;
      m_preqs[m_levels["bank"]][m_commands["NDP_DB_RD"]]       = Lambdas::Preq::Bank::RequireFakeRowOpen<DDR5PCH>;
      m_preqs[m_levels["bank"]][m_commands["NDP_DB_WR"]]       = Lambdas::Preq::Bank::RequireFakeRowOpen<DDR5PCH>;
    };

    void set_rowhits() {
      m_rowhits.resize(m_levels.size(), std::vector<RowhitFunc_t<Node>>(m_commands.size()));

      m_rowhits[m_levels["bank"]][m_commands["RD"]]          = Lambdas::RowHit::Bank::RDWR<DDR5PCH>;
      m_rowhits[m_levels["bank"]][m_commands["PRE_RD"]]      = Lambdas::RowHit::Bank::RDWR<DDR5PCH>;
      m_rowhits[m_levels["bank"]][m_commands["WR"]]          = Lambdas::RowHit::Bank::RDWR<DDR5PCH>;
      m_rowhits[m_levels["bank"]][m_commands["NDP_DRAM_RD"]] = Lambdas::RowHit::Bank::RDWR<DDR5PCH>;
      m_rowhits[m_levels["bank"]][m_commands["NDP_DRAM_WR"]] = Lambdas::RowHit::Bank::RDWR<DDR5PCH>;
      // m_rowhits[m_levels["bank"]][m_commands["POST_WR"]]     = Lambdas::RowHit::Bank::RDWR<DDR5PCH>;
    }

    void set_rowopens() {
      m_rowopens.resize(m_levels.size(), std::vector<RowhitFunc_t<Node>>(m_commands.size()));

      m_rowopens[m_levels["bank"]][m_commands["RD"]]          = Lambdas::RowOpen::Bank::RDWR<DDR5PCH>;
      m_rowopens[m_levels["bank"]][m_commands["PRE_RD"]]      = Lambdas::RowOpen::Bank::RDWR<DDR5PCH>;
      m_rowopens[m_levels["bank"]][m_commands["WR"]]          = Lambdas::RowOpen::Bank::RDWR<DDR5PCH>;
      // m_rowopens[m_levels["bank"]][m_commands["POST_WR"]]     = Lambdas::RowOpen::Bank::RDWR<DDR5PCH>;
      m_rowopens[m_levels["bank"]][m_commands["NDP_DRAM_RD"]] = Lambdas::RowOpen::Bank::RDWR<DDR5PCH>;
      m_rowopens[m_levels["bank"]][m_commands["NDP_DRAM_WR"]] = Lambdas::RowOpen::Bank::RDWR<DDR5PCH>;
    }

    void set_powers() {
      
      m_drampower_enable = param<bool>("drampower_enable").default_val(false);

      if (!m_drampower_enable)
        return;

      m_voltage_vals.resize(m_voltages.size(), -1);

      if (auto preset_name = param_group("voltage").param<std::string>("preset").optional()) {
        if (voltage_presets.count(*preset_name) > 0) {
          m_voltage_vals = voltage_presets.at(*preset_name);
        } else {
          throw ConfigurationError("Unrecognized voltage preset \"{}\" in {}!", *preset_name, get_name());
        }
      }

      m_current_vals.resize(m_currents.size(), -1);

      if (auto preset_name = param_group("current").param<std::string>("preset").optional()) {
        if (current_presets.count(*preset_name) > 0) {
          m_current_vals = current_presets.at(*preset_name);
        } else {
          throw ConfigurationError("Unrecognized current preset \"{}\" in {}!", *preset_name, get_name());
        }
      }

      m_power_debug = param<bool>("power_debug").default_val(false);

      // TODO: Check for multichannel configs.
      int num_channels = m_organization.count[m_levels["channel"]];
      int num_pseudochannels = m_organization.count[m_levels["pseudochannel"]];
      int num_ranks = m_organization.count[m_levels["rank"]];
      m_power_stats.resize(num_channels * num_pseudochannels * num_ranks);
      for (int i = 0; i < num_channels; i++) {
        for (int k = 0; k < num_pseudochannels; k++) {
          for (int j = 0; j < num_ranks; j++) {
            m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].rank_id = i * num_ranks * num_pseudochannels + k * num_ranks + j;
            m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters.resize(m_cmds_counted.size(), 0);
          }
        }
      }

      m_powers.resize(m_levels.size(), std::vector<PowerFunc_t<Node>>(m_commands.size()));

      m_powers[m_levels["bank"]][m_commands["ACT"]]          = Lambdas::Power::Bank::ACT<DDR5PCH>;
      m_powers[m_levels["bank"]][m_commands["PRE"]]          = Lambdas::Power::Bank::PRE<DDR5PCH>;
      m_powers[m_levels["bank"]][m_commands["RD"]]           = Lambdas::Power::Bank::RD<DDR5PCH>;
      m_powers[m_levels["bank"]][m_commands["WR"]]           = Lambdas::Power::Bank::WR<DDR5PCH>;
      m_powers[m_levels["bank"]][m_commands["WR"]]           = Lambdas::Power::Bank::WR<DDR5PCH>;
      m_powers[m_levels["bank"]][m_commands["PRE_RD"]]       = Lambdas::Power::Bank::DRAM2DB_RD<DDR5PCH>;
      m_powers[m_levels["bank"]][m_commands["PRE_RDA"]]      = Lambdas::Power::Bank::DRAM2DB_RD<DDR5PCH>;
      m_powers[m_levels["bank"]][m_commands["POST_WR"]]      = Lambdas::Power::Bank::DB2DRAM_WR<DDR5PCH>;
      m_powers[m_levels["bank"]][m_commands["POST_WRA"]]     = Lambdas::Power::Bank::DB2DRAM_WR<DDR5PCH>;
      m_powers[m_levels["bank"]][m_commands["NDP_DRAM_RD"]]  = Lambdas::Power::Bank::NDP_DRAM2DB_RD<DDR5PCH>;
      m_powers[m_levels["bank"]][m_commands["NDP_DRAM_RDA"]] = Lambdas::Power::Bank::NDP_DRAM2DB_RD<DDR5PCH>;
      m_powers[m_levels["bank"]][m_commands["NDP_DRAM_WR"]]  = Lambdas::Power::Bank::NDP_DB2DRAM_WR<DDR5PCH>;
      m_powers[m_levels["bank"]][m_commands["NDP_DRAM_WRA"]] = Lambdas::Power::Bank::NDP_DB2DRAM_WR<DDR5PCH>;

      m_powers[m_levels["bank"]][m_commands["NDP_DB_RD"]]    = Lambdas::Power::Bank::DB2MC_RD<DDR5PCH>;
      m_powers[m_levels["bank"]][m_commands["NDP_DB_WR"]]    = Lambdas::Power::Bank::MC2DB_WR<DDR5PCH>;
      
      // m_powers[m_levels["rank"]][m_commands["REFsb"]] = Lambdas::Power::Rank::REFsb<DDR5>;
      // m_powers[m_levels["rank"]][m_commands["REFsb_end"]] = Lambdas::Power::Rank::REFsb_end<DDR5>;
      // m_powers[m_levels["rank"]][m_commands["RFMsb"]] = Lambdas::Power::Rank::RFMsb<DDR5PCH>;
      // m_powers[m_levels["rank"]][m_commands["RFMsb_end"]] = Lambdas::Power::Rank::RFMsb_end<DDR5PCH>;
      // m_powers[m_levels["rank"]][m_commands["DRFMsb"]] = Lambdas::Power::Rank::REFsb<DDR5>;
      // m_powers[m_levels["rank"]][m_commands["DRFMsb_end"]] = Lambdas::Power::Rank::REFsb_end<DDR5>;
      
      m_powers[m_levels["rank"]][m_commands["POST_RD"]] = Lambdas::Power::Rank::DB2MC_RD<DDR5PCH>;
      m_powers[m_levels["rank"]][m_commands["PRE_WR"]] = Lambdas::Power::Rank::MC2DB_WR<DDR5PCH>;
      m_powers[m_levels["rank"]][m_commands["ACT"]] = Lambdas::Power::Rank::ACT<DDR5PCH>;
      m_powers[m_levels["rank"]][m_commands["PRE"]] = Lambdas::Power::Rank::PRE<DDR5PCH>;
      m_powers[m_levels["rank"]][m_commands["PREA"]] = Lambdas::Power::Rank::PREA<DDR5PCH>;
      m_powers[m_levels["rank"]][m_commands["REFab"]] = Lambdas::Power::Rank::REFab<DDR5PCH>;
      m_powers[m_levels["rank"]][m_commands["REFab_end"]] = Lambdas::Power::Rank::REFab_end<DDR5PCH>;
      // m_powers[m_levels["rank"]][m_commands["RFMab"]] = Lambdas::Power::Rank::REFab<DDR5>;
      // m_powers[m_levels["rank"]][m_commands["RFMab_end"]] = Lambdas::Power::Rank::REFab_end<DDR5>;
      // m_powers[m_levels["rank"]][m_commands["DRFMab"]] = Lambdas::Power::Rank::REFab<DDR5>;
      // m_powers[m_levels["rank"]][m_commands["DRFMab_end"]] = Lambdas::Power::Rank::REFab_end<DDR5>;

      m_powers[m_levels["rank"]][m_commands["PREsb"]] = Lambdas::Power::Rank::PREsb<DDR5PCH>;
      
      // "REF", "RFM",
      // "ACT"
      // "PRE"
      // RD: "RD", 
      // WR: "WR",
      // DRAM2DB_RD: "PRE_RD", "PRE_RDA", "NDP_DRAM_RD", "NDP_DRAM_RDA",
      // DB2DRAM_WR: "POST_WR", "POST_WRA", "NDP_DRAM_WR", , "NDP_DRAM_WRA"  
      // DB2MC_RD: "POST_RD", ,"NDP_DB_RD", 
      // MC2DB_WR: "PRE_WR", "NDP_DB_WR"

      // register stats
      register_stat(s_total_background_energy).name("total_background_energy");
      register_stat(s_total_cmd_energy).name("total_cmd_energy");
      register_stat(s_total_energy).name("total_energy");
      register_stat(s_total_energy).name("s_total_dq_energy");
      register_stat(s_total_rfm_energy).name("total_rfm_energy");

      register_stat(s_total_background_power).name("s_total_background_power");
      register_stat(s_total_cmd_power).name("s_total_cmd_power");
      register_stat(s_total_dq_power).name("s_total_dq_power");
      register_stat(s_total_power).name("s_total_power");
            
      for (auto& power_stat : m_power_stats){
        register_stat(power_stat.total_background_energy).name("total_background_energy_rank{}", power_stat.rank_id);
        register_stat(power_stat.total_cmd_energy).name("total_cmd_energy_rank{}", power_stat.rank_id);
        register_stat(power_stat.total_energy).name("total_energy_rank{}", power_stat.rank_id);
        register_stat(power_stat.act_background_energy).name("act_background_energy_rank{}", power_stat.rank_id);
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

      // pJ per one bit (on PCB/Socket)
      double socket_dq_energy = 18.48;
      double on_board_dq_energy = 10.08;
      
      // If use x8/x16 DRAM, use chiplet techonlogy to reduce DQ Power
      if(dq_scaling != 1) on_board_dq_energy = 3.19;
      
      // pJ per 64 bits
      double on_buffer_energy = 9.5;
      int num_channels = m_organization.count[m_levels["channel"]];
      int num_pseudochannels = m_organization.count[m_levels["pseudochannel"]];
      int num_ranks = m_organization.count[m_levels["rank"]];
      
      // ECC Energy
      // Encoder: 1.13 pJ per RS(10,8,8) x8  (Per Access)
      //  -- Each NDP_DRAM_WR
      // Decoder: 12.50 pJ per RS(10,8,8) x8 (Per Access)
      //  -- Each NDP_DRAM_RD
      double ecc_decoder_energy = 12.5;
      double ecc_encoder_energy = 1.13;

      // energy per ops (pJ) (ref: Mark Horowitz.1.1 computing’s energy problem (and what we can do about it).
      // 45nm technology
      double fp16_add_energy = 0.4;
      double fp16_mul_energy = 1.1;

      // Current Hard Coding 
      // 64bits x 8, FP16 x 16 x 2


      // Energy Per 256-bits 
      //               | x4    | x8    | x16
      // E_NDP_IDLE	   | 77.8  | 155.6 | 311.2 
      // E_NDP_ACC_MEM | 105.4 | 183.2 | 338.8 
      // E_NDP_EXEC    | 301.5 | 602.9 | 1205.8 
      double ndp_idle_per_ndp_cycle;
      double ndp_acc_buf_per_inst;
      double ndp_exec_per_inst;

      if(dq_scaling == 1) {
        ndp_idle_per_ndp_cycle = 77.8; 
        ndp_acc_buf_per_inst = 105.4 * 2;
        ndp_exec_per_inst = 301.5 * 2;
      } else if(dq_scaling == 2) {
        ndp_idle_per_ndp_cycle = 155.6; 
        ndp_acc_buf_per_inst  = 183.2 * 2;
        ndp_exec_per_inst     = 602.9 * 2;
      } else if (dq_scaling == 4) {
        ndp_idle_per_ndp_cycle = 311.2; 
        ndp_acc_buf_per_inst  = 338.8 * 2;
        ndp_exec_per_inst     = 1205.8 * 2;
      }
      double buf_acc_energy_per_inst = on_buffer_energy * (double) (4 * 2 * dq_scaling);
      double add_energy_per_inst     = fp16_add_energy * (double) (16 * 2 * dq_scaling);
      double mul_energy_per_inst     = fp16_mul_energy * (double) (16 * 2 * dq_scaling);
      double addtree_energy_per_inst = fp16_add_energy * (double) (16 * 2 * dq_scaling);
      
      double total_ndp_energy = 0;
      double total_ndp_power = 0;
      double total_host_bw = 0.0;
      double total_db_bw   = 0.0;
      double total_ndp_bw   = 0.0;
      size_t host_acc = 0; // Host <->DB 
      size_t db_acc   = 0; // DB <-> DRAMs
      size_t ndp_exec  = 0;
      for (int i = 0; i < num_channels; i++) {
        size_t num_socket_trans = 0;
        size_t num_on_board_trans = 0;
        size_t num_access_buf_trans = 0;
        size_t num_ecc_decoder_trans = 0;
        size_t num_ecc_encoder_trans = 0;
        size_t num_ndp_acc_mem = 0;
        size_t num_ndp_add = 0;
        size_t num_ndp_mul = 0;
        size_t num_ndp_addtree = 0;
        size_t num_ndp_impl_exec = 0;
        size_t ndp_explit_exec   = 0;
        uint64_t idle_ndp_cycle = 0;
        for (int k = 0; k < num_pseudochannels; k++) {
            for (int j = 0; j < num_ranks; j++) {
            process_rank_energy(m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j], 
                                // Channel->pseudochannel->narrowIO->wdeIO-rank
                                m_channels[i]->m_child_nodes[k]->m_child_nodes[0]->m_child_nodes[0]->m_child_nodes[j]);
            num_socket_trans+=     m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("RD")] + 
                                   m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("WR")] +        
                                   m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("DB2MC_RD")] +  
                                   m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("MC2DB_WR")];     
            num_on_board_trans+=   m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("RD")] + 
                                   m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("WR")] +        
                                   m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("DRAM2DB_RD")] +  
                                   m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("DB2DRAM_WR")] + 
                                   m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("NDP_DRAM2DB_RD")] +  
                                   m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("NDP_DB2DRAM_WR")];                                   
            num_access_buf_trans+= m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("DB2MC_RD")] + 
                                   m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("MC2DB_WR")] + 
                                   m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("DRAM2DB_RD")] + 
                                   m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("DB2DRAM_WR")];      
            num_ecc_decoder_trans += m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("DRAM2DB_RD")] + 
                                     m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("NDP_DRAM2DB_RD")] + 
                                     m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("MC2DB_WR")];
            num_ecc_encoder_trans += m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("DB2DRAM_WR")] + 
                                     m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("NDP_DB2DRAM_WR")] +
                                     m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("DB2MC_RD")];        
            ndp_explit_exec += m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("NDP_DRAM2DB_RD")] +   
                               m_power_stats[i * num_ranks * num_pseudochannels + k * num_ranks + j].cmd_counters[m_cmds_counted("NDP_DB2DRAM_WR")];         
          }
          num_ndp_acc_mem += ndp_op_cnt_per_pch[i * num_pseudochannels + k][m_ndp_ops.at("ACC_BUF")];
          num_ndp_add     += ndp_op_cnt_per_pch[i * num_pseudochannels + k][m_ndp_ops.at("ADD")];
          num_ndp_mul     += ndp_op_cnt_per_pch[i * num_pseudochannels + k][m_ndp_ops.at("MUL")];
          num_ndp_addtree += ndp_op_cnt_per_pch[i * num_pseudochannels + k][m_ndp_ops.at("ADDTree")];
          num_ndp_impl_exec += ndp_op_cnt_per_pch[i * num_pseudochannels + k][m_ndp_ops.at("IMPL_EXEC")];
          
          // NDP Clock m_clk/4 (NDP_IDLE_POWER)
          idle_ndp_cycle += (m_clk/4);
        }
        host_acc += num_socket_trans;
        db_acc   += num_on_board_trans;
        ndp_exec += ndp_explit_exec;
        idle_ndp_cycle = idle_ndp_cycle - (ndp_explit_exec * 2) - num_ndp_impl_exec;
        // DQ Power (nJ) (Include ECC)
        double channel_socket_dq_energy = (double) num_socket_trans * (double) (16 * 4) * (double) ((m_channel_width+m_parity_width)/4) * socket_dq_energy/ 1E3;
        double channel_onboard_dq_energy = (double) num_on_board_trans * (double) (16 * dq_scaling) * (double) (m_channel_width+m_parity_width) * on_board_dq_energy / 1E3;
        double channel_onboard_ecc_energy = ((double) (dq_scaling * num_ecc_decoder_trans) * ecc_decoder_energy + (double) (dq_scaling * num_ecc_encoder_trans) * ecc_encoder_energy)  / 1E3;
        // double channel_access_buf_energy = (double) (dq_scaling * num_access_buf_trans) * (double) ((m_channel_width+m_parity_width) * 16 / 64) * on_buffer_energy / 1E3;
        double channel_access_buf_energy = (double) (num_access_buf_trans) * ndp_acc_buf_per_inst / 1E3;

        // NDP Energy (nJ)
        // double channel_ndp_energy = ((double)(dq_scaling * num_ndp_acc_mem)  * buf_acc_energy_per_inst + 
        //                              (double)(dq_scaling * num_ndp_add)      * add_energy_per_inst +
        //                              (double)(dq_scaling * num_ndp_mul)      * mul_energy_per_inst +
        //                              (double)(dq_scaling * num_ndp_addtree)  * addtree_energy_per_inst) / 1E3;
        double channel_ndp_energy = ((double)(ndp_explit_exec + num_ndp_impl_exec/2)  * ndp_exec_per_inst + 
                                     (double)(idle_ndp_cycle) * ndp_idle_per_ndp_cycle) / 1E3;                                          
        // access 64 bit for on buffer
        double chanenl_socket_dq_power = channel_socket_dq_energy/((double)m_clk * (double)m_timing_vals("tCK_ps") / 1000.0);
        double chanenl_onboard_dq_power = channel_onboard_dq_energy/((double)m_clk * (double)m_timing_vals("tCK_ps") / 1000.0);
        double channel_access_buf_power = channel_access_buf_energy/((double)m_clk * (double)m_timing_vals("tCK_ps") / 1000.0);
        double channel_onboard_ecc_power = channel_onboard_ecc_energy/((double)m_clk * (double)m_timing_vals("tCK_ps") / 1000.0);
        double channel_ndp_power = channel_ndp_energy/((double)m_clk * (double)m_timing_vals("tCK_ps") / 1000.0);
        s_total_dq_energy += (channel_socket_dq_energy + channel_onboard_dq_energy);
        s_total_energy    += (channel_socket_dq_energy + channel_onboard_dq_energy + channel_access_buf_energy + channel_onboard_ecc_energy + channel_ndp_energy);
        s_total_dq_power  += (chanenl_socket_dq_power + chanenl_onboard_dq_power);
        s_total_power     += (chanenl_socket_dq_power + chanenl_onboard_dq_power + channel_access_buf_power + channel_onboard_ecc_power + channel_ndp_power);
        total_ndp_energy += (channel_ndp_energy + channel_access_buf_energy + channel_onboard_ecc_energy);
        total_ndp_power  += (channel_ndp_power  + channel_access_buf_power + channel_onboard_ecc_power);
        std::cout<<"["<<i<<"] Channel DQ Power Report"<<std::endl;
        std::cout<<" - DQ (Socket) Energy (nJ)  : "<<channel_socket_dq_energy<<std::endl;
        std::cout<<" - DQ (OnBoard) Energy (nJ) : "<<channel_onboard_dq_energy<<std::endl;
        std::cout<<" - DQ (Buffer) Energy (nJ)  : "<<channel_access_buf_energy<<std::endl;
        std::cout<<" - DQ (ECC) Energy (nJ)     : "<<channel_onboard_ecc_energy<<std::endl;
        std::cout<<" - NDP Ops Energy (nJ)      : "<<channel_ndp_energy<<std::endl;
        std::cout<<" - DQ (Socket) Power (W)    : "<<chanenl_socket_dq_power<<std::endl;   
        std::cout<<" - DQ (OnBoard) Power (W)   : "<<chanenl_onboard_dq_power<<std::endl; 
        std::cout<<" - DQ (Buffer) Power (W)    : "<<channel_access_buf_power<<std::endl;  
        std::cout<<" - DQ (ECC) Power (W)       : "<<channel_onboard_ecc_power<<std::endl; 
        std::cout<<" - NDP Ops Power (W)        : "<<channel_ndp_power<<std::endl; 
      }

      std::cout<<" ==== Total Channel Power Report === "<<std::endl;
      std::cout<<" - DRAM Background Energy (nJ)  : "<<s_total_background_energy<<std::endl;
      std::cout<<" - DRAM Command Energy (nJ)     : "<<s_total_cmd_energy<<std::endl;
      std::cout<<" - DRAM DQ Energy (nJ)          : "<<s_total_dq_energy<<std::endl;
      std::cout<<" - NDP Ops Energy (nJ)          : "<<total_ndp_energy<<std::endl;

      std::cout<<" - Total DRAM Energy (nJ)       : "<<s_total_energy<<std::endl;
      std::cout<<" - DRAM Background Power (W)    : "<<s_total_background_power<<std::endl;
      std::cout<<" - DRAM Command Power (W)       : "<<s_total_cmd_power<<std::endl;
      std::cout<<" - DRAM DQ Power(W)             : "<<s_total_dq_power<<std::endl;
      std::cout<<" - NDP Ops Power(W)             : "<<total_ndp_power<<std::endl;
      std::cout<<" - Total DRAM Power (W)         : "<<s_total_power<<std::endl;

      std::cout<<" ==== Total Channel Bandwidth (GB/s) Report === "<<std::endl;
      total_host_bw = (double)((double)host_acc * 512.0) / ((double)m_clk * (double)m_timing_vals("tCK_ps") / 1000.0) / 8;
      total_db_bw   = (double)((double)db_acc * 512.0 * (double)dq_scaling) / ((double)m_clk * (double)m_timing_vals("tCK_ps") / 1000.0) / 8;
      total_ndp_bw  = (double)((double)ndp_exec * 512.0 * (double)dq_scaling) / ((double)m_clk * (double)m_timing_vals("tCK_ps") / 1000.0) / 8;            
      std::cout<<" - Total Host <-> DB Bandwidth      : "<<total_host_bw<<std::endl;  
      std::cout<<" - Total DB <-> DRAMs Bandwidth     : "<<total_db_bw<<std::endl;  
      std::cout<<" - Total NDP Bandwidth              : "<<total_ndp_bw<<std::endl;  
      std::cout<<" - Total Host Access                : "<<host_acc<<std::endl;
      std::cout<<" - Total DB Access                  : "<<db_acc<<std::endl;
      std::cout<<" - Total NDP Access                 : "<<ndp_exec<<std::endl;

      // DIMM-side NDP Status 
        std::cout<<"DIMM-side NDP Ctrl Status Stats (total cycle: "<<m_clk<<")"<<std::endl;
        std::cout<<"   - Each PCH"<<std::endl;        
        std::cout<<"--------------------------------------------------------------------------------------------"<<std::endl;      
      for(int ndp_status=0;ndp_status<9;ndp_status++) {
        std::cout<<"["<<m_ndp_status(ndp_status)<<"] : ";
        for(int ch=0;ch<m_num_channels;ch++) {
          for(int pch=0;pch<m_num_pseudochannel;pch++) {
            int pch_idx = ch*m_num_pseudochannel + pch; 
            std::cout<<pch_dsnc_status_cnt[pch_idx][ndp_status];
            if(pch_idx != (m_num_pseudochannel*m_num_channels - 1))
              std::cout<<" | ";                
            // 
          }
        }
        std::cout<<std::endl;
      }
      std::cout<<"--------------------------------------------------------------------------------------------"<<std::endl;

      // NDP Segment Tracking Report (only when enabled)
      if (m_ndp_seg_tracking_enable) {
      double tCK_ns = (double)m_timing_vals("tCK_ps") / 1000.0;
      std::cout<<"\n=== NDP Segment Tracking Report ==="<<std::endl;
      for(int ch=0;ch<m_num_channels;ch++) {
        for(int pch=0;pch<m_num_pseudochannel;pch++) {
          int pch_idx = ch*m_num_pseudochannel + pch;
          auto& segs = ndp_segments_per_pch[pch_idx];
          if (segs.empty()) continue;
          std::cout<<"\n--- CH["<<ch<<"] PCH["<<pch<<"] ("<<segs.size()<<" segments) ---"<<std::endl;
          std::cout<<"  Seg | Type      | FetchStart | DrainStart |    SegEnd  |  Total | Fetch | Drain"<<std::endl;
          std::cout<<"------+-----------+------------+------------+-----------+--------+-------+------"<<std::endl;

          // Per-type aggregation
          Clk_t total_rd_cycles = 0, total_wr_cycles = 0, total_wait_cycles = 0, total_self_exec_cycles = 0;
          int rd_cnt = 0, wr_cnt = 0, wait_cnt = 0, self_exec_cnt = 0;

          for (auto& s : segs) {
            Clk_t total  = s.end - s.fetch_start;
            Clk_t fetch  = (s.drain_start > 0) ? (s.drain_start - s.fetch_start) : total;
            Clk_t drain  = (s.drain_start > 0) ? (s.end - s.drain_start) : 0;
            std::cout<<"  "<<std::setw(3)<<s.seg_id<<" | "
                     <<std::setw(9)<<std::left<<ndp_seg_type_str(s.type)<<std::right<<" | "
                     <<std::setw(10)<<s.fetch_start<<" | "
                     <<std::setw(10)<<((s.drain_start > 0) ? std::to_string(s.drain_start) : "-")<<" | "
                     <<std::setw(9)<<s.end<<" | "
                     <<std::setw(6)<<total<<" | "
                     <<std::setw(5)<<fetch<<" | "
                     <<std::setw(5)<<drain
                     <<std::endl;
            switch(s.type) {
              case NdpSegType::RD:        total_rd_cycles += total; rd_cnt++; break;
              case NdpSegType::WR:        total_wr_cycles += total; wr_cnt++; break;
              case NdpSegType::WAIT:      total_wait_cycles += total; wait_cnt++; break;
              case NdpSegType::SELF_EXEC: total_self_exec_cycles += total; self_exec_cnt++; break;
              default: break;
            }
          }
          std::cout<<"------+-----------+------------+------------+-----------+--------+-------+------"<<std::endl;
          Clk_t first_start = segs.front().fetch_start;
          Clk_t last_end = segs.back().end;
          Clk_t total_span = last_end - first_start;
          std::cout<<"  Total NDP span: "<<total_span<<" cycles ("
                   <<(double)total_span * tCK_ns<<" ns)"<<std::endl;
          if (rd_cnt > 0)
            std::cout<<"  RD segments:        "<<rd_cnt<<" segs, "<<total_rd_cycles<<" cycles (avg "<<(total_rd_cycles/rd_cnt)<<")"<<std::endl;
          if (wr_cnt > 0)
            std::cout<<"  WR segments:        "<<wr_cnt<<" segs, "<<total_wr_cycles<<" cycles (avg "<<(total_wr_cycles/wr_cnt)<<")"<<std::endl;
          if (self_exec_cnt > 0)
            std::cout<<"  SELF_EXEC segments: "<<self_exec_cnt<<" segs, "<<total_self_exec_cycles<<" cycles (avg "<<(total_self_exec_cycles/self_exec_cnt)<<")"<<std::endl;
          if (wait_cnt > 0)
            std::cout<<"  WAIT segments:      "<<wait_cnt<<" segs, "<<total_wait_cycles<<" cycles (avg "<<(total_wait_cycles/wait_cnt)<<")"<<std::endl;
        }
      }
      std::cout<<"=== End NDP Segment Tracking Report ===\n"<<std::endl;
      } // end m_ndp_seg_tracking_enable
    }
    void process_rank_energy(PowerStats& rank_stats, Node* rank_node) {
      
      Lambdas::Power::Rank::finalize_rank<DDR5PCH>(rank_node, 0, AddrVec_t(), m_clk);
      size_t num_bankgroups = m_organization.count[m_levels["bankgroup"]];
      size_t num_banks = m_organization.count[m_levels["bank"]];
      int num_dev_per_rank = (m_channel_width+m_parity_width)/m_organization.dq;      

      auto TS = [&](std::string_view timing) { return m_timing_vals(timing); };
      auto VE = [&](std::string_view voltage) { return m_voltage_vals(voltage); };
      auto CE = [&](std::string_view current) { return m_current_vals(current); };

      double tCK_ns = (double) TS("tCK_ps") / 1000.0;

      double one_bank_idd3N = (CE("IDD3N") - CE("IDD2N"))/(num_bankgroups * num_banks);
      double one_bank_ipp3N = (CE("IPP3N") - CE("IPP2N"))/(num_bankgroups * num_banks);

      rank_stats.act_background_energy = (VE("VDD") * CE("IDD3N") + VE("VPP") * CE("IPP3N")) 
                                            * rank_stats.active_cycles * tCK_ns / 1E3;

      rank_stats.pre_background_energy = (VE("VDD") * CE("IDD2N") + VE("VPP") * CE("IPP2N")) 
                                            * rank_stats.idle_cycles * tCK_ns / 1E3;


      double act_cmd_energy  = (VE("VDD") * (CE("IDD0") - one_bank_idd3N) + VE("VPP") * (CE("IPP0") - one_bank_ipp3N)) 
                                      * rank_stats.cmd_counters[m_cmds_counted("ACT")] * TS("nRAS") * tCK_ns / 1E3;

      double pre_cmd_energy  = (VE("VDD") * (CE("IDD0") - CE("IDD2N")) + VE("VPP") * (CE("IPP0") - CE("IPP2N"))) 
                                      * rank_stats.cmd_counters[m_cmds_counted("PRE")] * TS("nRP")  * tCK_ns / 1E3;

      double rd_cmd_energy   = (VE("VDD") * (CE("IDD4R") - CE("IDD3N")) + VE("VPP") * (CE("IPP4R") - CE("IPP3N"))) 
                                      * (rank_stats.cmd_counters[m_cmds_counted("RD")] + rank_stats.cmd_counters[m_cmds_counted("DRAM2DB_RD")] + rank_stats.cmd_counters[m_cmds_counted("NDP_DRAM2DB_RD")]) * TS("nBL") * tCK_ns / 1E3;
                                      
      double wr_cmd_energy   = (VE("VDD") * (CE("IDD4W") - CE("IDD3N")) + VE("VPP") * (CE("IPP4W") - CE("IPP3N"))) 
                                      * (rank_stats.cmd_counters[m_cmds_counted("WR")] + rank_stats.cmd_counters[m_cmds_counted("DB2DRAM_WR")] + rank_stats.cmd_counters[m_cmds_counted("NDP_DB2DRAM_WR")]) * TS("nBL") * tCK_ns / 1E3;
                                      
      double ref_cmd_energy  = (VE("VDD") * (CE("IDD5B")) + VE("VPP") * (CE("IPP5B"))) 
                                      * rank_stats.cmd_counters[m_cmds_counted("REF")] * TS("nRFC1") * tCK_ns / 1E3;

      double rfm_cmd_energy = (VE("VDD") * (CE("IDD0") - CE("IDD3N")) + VE("VPP") * (CE("IPP0") - CE("IPP3N"))) * num_bankgroups
                                      * rank_stats.cmd_counters[m_cmds_counted("RFM")] * TS("nRFMsb") * tCK_ns / 1E3;

      #ifdef DEBUG_POWER
        std::cout<<"act_cmd_energy                        : "<<act_cmd_energy<<std::endl;
        std::cout<<"pre_cmd_energy                        : "<<pre_cmd_energy<<std::endl;
        std::cout<<"rd_cmd_energy                         : "<<rd_cmd_energy<<std::endl;
        std::cout<<"wr_cmd_energy                         : "<<wr_cmd_energy<<std::endl;
        std::cout<<"ref_cmd_energy                        : "<<ref_cmd_energy<<std::endl;
        std::cout<<"rank_stats.cmd_counters[ACT]          : "<<rank_stats.cmd_counters[m_cmds_counted("ACT")]<<std::endl;
        std::cout<<"rank_stats.cmd_counters[PRE]          : "<<rank_stats.cmd_counters[m_cmds_counted("PRE")]<<std::endl;
        std::cout<<"rank_stats.cmd_counters[RD]           : "<<rank_stats.cmd_counters[m_cmds_counted("RD")]<<std::endl;
        std::cout<<"rank_stats.cmd_counters[WR]           : "<<rank_stats.cmd_counters[m_cmds_counted("WR")]<<std::endl;
        std::cout<<"rank_stats.cmd_counters[DRAM2DB_RD]   : "<<rank_stats.cmd_counters[m_cmds_counted("DRAM2DB_RD")]<<std::endl;
        std::cout<<"rank_stats.cmd_counters[DB2DRAM_WR]   : "<<rank_stats.cmd_counters[m_cmds_counted("DB2DRAM_WR")]<<std::endl;
      #endif
      rank_stats.total_background_energy = num_dev_per_rank * (rank_stats.act_background_energy + rank_stats.pre_background_energy);
      rank_stats.total_cmd_energy = (act_cmd_energy 
                                    + pre_cmd_energy 
                                    + rd_cmd_energy
                                    + wr_cmd_energy 
                                    + ref_cmd_energy
                                    + rfm_cmd_energy) * num_dev_per_rank;

      rank_stats.total_energy = rank_stats.total_background_energy + rank_stats.total_cmd_energy;

      s_total_background_energy += rank_stats.total_background_energy;
      s_total_cmd_energy += rank_stats.total_cmd_energy;
      s_total_energy += rank_stats.total_energy;
      s_total_rfm_energy += rfm_cmd_energy;

      s_total_rfm_cycles[rank_stats.rank_id] = rank_stats.cmd_counters[m_cmds_counted("RFM")] * TS("nRFMsb");

      // nJ / ns 
      double background_power = rank_stats.total_background_energy / ((double)m_clk * tCK_ns);
      double command_power = rank_stats.total_cmd_energy / ((double)m_clk * tCK_ns);
      double total_power = (background_power + command_power);

      s_total_background_power += (background_power);
      s_total_cmd_power        += (command_power);
      s_total_power            += total_power;
      std::cout<<"["<<rank_stats.rank_id<<"] Power Report"<<std::endl;
      std::cout<<" - Background Energy (nJ) : "<<rank_stats.total_background_energy<<std::endl;
      std::cout<<" - Command Energy (nJ)    : "<<rank_stats.total_cmd_energy<<std::endl;
      std::cout<<" - Background Power (W)   : "<<background_power<< " / "<< s_total_background_power <<std::endl;
      std::cout<<" - Command Power (W)      : "<<command_power<< " / "<< s_total_cmd_power <<std::endl;      
      std::cout<<" - Rank Power (W)         : "<<total_power<< " / "<< s_total_power <<std::endl;           
    }

    void print_ndp_all_pch_status() const {
        static constexpr const char* ndp_status_str[] = {
            "idle", "run", "barrier", "wait_done",
            "self_exec_wait", "self_exec", "self_exec_done",
            "self_exec_barrier", "done"
        };

        std::cout << "=== NDP PCH Status ===" << std::endl;
        for (int pch_idx = 0; pch_idx < (int)ndp_status_per_pch.size(); ++pch_idx) {
            int status_val = ndp_status_per_pch[pch_idx];
            const char* status_str = (status_val >= 0 && status_val < (int)m_ndp_status.size())
                                     ? ndp_status_str[status_val]
                                     : "unknown";
    
            std::cout << "  [PCH " << std::setw(2) << pch_idx << "]"
                      << " status = " << std::setw(2) << status_val
                      << " (" << std::left << std::setw(20) << status_str << ")"
                      << " | PC = " << std::dec << std::setfill(' ') << ndp_pc_per_pch[pch_idx] << ""
                      << std::endl;
        }
        std::cout << "======================" << std::endl;
    }

    void print_ndp_pch_inst_mem(int pch_idx) {
    // Reverse map: opcode int -> string
    static const std::map<int, std::string> ndp_opcode_str = []() {
        std::map<int, std::string> rev;
        for (const auto& [name, code] : m_ndp_inst_op)
            rev[code] = name;
        return rev;
    }();

    const auto& inst_mem = ins_mem_per_pch[pch_idx];
    int current_pc = ndp_pc_per_pch[pch_idx];

    std::cout << "=== NDP Inst Memory [PCH " << pch_idx << "] ===" << std::endl;
    std::cout << std::left
              << std::setw(6)  << "PC"
              << std::setw(4)  << "CUR"
              << std::setw(16) << "OPCODE"
              << std::setw(8)  << "OPSIZE"
              << std::setw(8)  << "ID"
              << std::setw(6)  << "BG"
              << std::setw(6)  << "BK"
              << std::endl;
    std::cout << std::string(54, '-') << std::endl;

    for (int pc = 0; pc < (int)inst_mem.size(); ++pc) {
        Inst_Slot inst = decoding_inst(inst_mem[pc]);

        auto it = ndp_opcode_str.find(inst.opcode);
        std::string opcode_name = (it != ndp_opcode_str.end()) ? it->second : "UNKNOWN(" + std::to_string(inst.opcode) + ")";

        std::cout << std::left
                  << std::setw(6)  << pc
                  << std::setw(4)  << (pc == current_pc ? ">>>" : "")
                  << std::setw(16) << opcode_name
                  << std::setw(8)  << inst.opsize
                  << std::setw(8)  << inst.id
                  << std::setw(6)  << inst.bg
                  << std::setw(6)  << inst.bk
                  << std::endl;
    }
    std::cout << "========================================" << std::endl;

    #ifdef PCH_DEBUG
    std::cout << " Print All NDP Unit Issued History (32)" << std::endl;

    for (int p = 0 ; p < m_num_channels * m_num_pseudochannel; p++ ) {
        std::cout<< " NDP Unit ["<<p<<"]"<<std::endl;
        std::cout << std::left
                  << std::setw(6)  << "PC"
                  << std::setw(16) << "OPCODE"
                  << std::setw(8)  << "OPSIZE"
                  << std::setw(8)  << "ID"
                  << std::setw(6)  << "BG"
                  << std::setw(6)  << "BK"
                  << std::setw(6)  << "CNT"
                  << std::endl;
        std::cout << std::string(54, '-') << std::endl;
        for (int i = 0; i < (int)ndp_inst_hist_per_pch[p].size(); i++) {

            auto it = ndp_opcode_str.find(ndp_inst_hist_per_pch[p][i].opcode);
            std::string opcode_name = (it != ndp_opcode_str.end()) ? it->second : "UNKNOWN(" + std::to_string(ndp_inst_hist_per_pch[p][i].opcode) + ")";

            std::cout << std::left
                      << std::setw(6)  << i
                      << std::setw(16) << opcode_name
                      << std::setw(8)  << ndp_inst_hist_per_pch[p][i].opsize
                      << std::setw(8)  << ndp_inst_hist_per_pch[p][i].id
                      << std::setw(6)  << ndp_inst_hist_per_pch[p][i].bg
                      << std::setw(6)  << ndp_inst_hist_per_pch[p][i].bk
                      << std::setw(6)  << ndp_inst_hist_per_pch[p][i].cnt
                      << std::endl;
        }
    }
    #endif

    std::cout << "========================================" << std::endl;

    std::cout << " Print All Instruction Slot of NDP Unit " << std::endl;

    for (int p = 0 ; p < m_num_channels * m_num_pseudochannel; p++ ) {
        std::cout<< " NDP Unit ["<<p<<"]"<<std::endl;
        std::cout << std::left
                  << std::setw(6)  << "PC"
                  << std::setw(16) << "OPCODE"
                  << std::setw(8)  << "OPSIZE"
                  << std::setw(8)  << "ID"
                  << std::setw(6)  << "BG"
                  << std::setw(6)  << "BK"
                  << std::setw(6)  << "CNT"
                  << std::endl;
        std::cout << std::string(54, '-') << std::endl;        
        for (int i = 0; i < (int)ndp_inst_slot_per_pch[p].size(); i++) {

            auto it = ndp_opcode_str.find(ndp_inst_slot_per_pch[p][i].opcode);
            std::string opcode_name = (it != ndp_opcode_str.end()) ? it->second : "UNKNOWN(" + std::to_string(ndp_inst_slot_per_pch[p][i].opcode) + ")";

            std::cout << std::left
                      << std::setw(6)  << i
                      << std::setw(16) << opcode_name
                      << std::setw(8)  << ndp_inst_slot_per_pch[p][i].opsize
                      << std::setw(8)  << ndp_inst_slot_per_pch[p][i].id
                      << std::setw(6)  << ndp_inst_slot_per_pch[p][i].bg
                      << std::setw(6)  << ndp_inst_slot_per_pch[p][i].bk
                      << std::setw(6)  << ndp_inst_slot_per_pch[p][i].cnt
                      << std::endl;
        }        
    }

    #ifdef PCH_DEBUG
    std::cout << " Print All Access History " << std::endl;

    std::cout << "CH/PCH/Rank/BankGroup/Bank/Row: AccessCount" << std::endl;

    for (const auto& [key, count] : m_row_access_counts) {
      auto [ch, pch, rank, bg, ba, ro] = key;
      std::cout << fmt::format("{},{},{},{},{},{},{}", ch, pch, rank, bg, ba, ro, count) << std::endl;
    }
    #endif

    }    
};



}        // namespace Ramulator
