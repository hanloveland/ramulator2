#include <set>
#include <utility>
#include <cmath>

#include "dram/dram.h"
#include "dram/pair_semantics.h"

#include "dram/lambdas.h"

namespace Ramulator {

class LPDDR5X : public IDRAM, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IDRAM, LPDDR5X, "LPDDR5X", "LPDDR5X/SOCAMM Device Model")

  public:
    // 아래 4개 테이블은 params/*.csv 에서 생성되어 LPDDR5X_presets.inc 에 들어간다.
    //   core_ac_ns          <- params/timing_core.csv
    //   speed_bins          <- params/timing_speedbin.csv
    //   refresh_by_density  <- params/timing_refresh.csv
    //   timing_presets      <- params/timing_speedpoint.csv
    // 구조체 정의만 여기 둔다 (생성물은 값만 갖는다).
    struct CoreAC    { float ns; int nck_floor; };
    // [SBIN-01] 색인은 (wck_ck_ratio, rate 구간) 이다 — CK 단독이 아니다.
    struct SpeedBin  { int ratio, rate_lo, rate_hi, RL, WL; bool is_ds; const char* src; };
    struct SpeedPoint{ int rate, wck_ck_ratio; };
    struct RefreshSpec { int tRFCab_ns, tRFCpb_ns, tPBR2PBR_ns, tRFMab_ns, tRFMpb_ns; };

    /**********************************************************************
     * [P4-02] 전력 파라미터 구조 (생성물 LPDDR5X_presets.inc 가 채운다)
     *
     * `IddWindow` 가 핵심이다 — **에너지 식이 어느 시간 창에 이 전류를 곱해야 하는지를
     * 데이터가 들고 있게** 한다. 하드코딩 가정 대신 데이터에서 창을 읽으면
     * `IDD5AB x nRFCab` 같은 차원 오류가 구조적으로 불가능해진다
     * (실측: 그 조합은 refresh 에너지를 18.6배 과소계상한다).
     * 동시에 논문 부록의 "측정 조건" 표가 자동 생성된다.
     *********************************************************************/
    enum class IddWindow {
      per_cycle_background,   // 매 사이클 배경 (active / idle / power-down)
      tRC_decomposed,         // IDD0. (IDD0-IDD3N)xnRAS + (IDD0-IDD2N)xnRPpb 로 분해
      per_burst_nBLmin,       // (IDD-IDD3N) x n_CAS x nBL_min  ⚠ nBL_max 아님 (+91.4%)
      tRFCab_burst,           // IDD5 x n_REFab x nRFCab (refresh 구간의 순간 전류)
      tREFI_avg,              // IDD5AB. tREFI 창의 평균 — 에너지 식에 직접 쓰지 않는다
      tREFIpb_avg,            // IDD5PB. 동일
    };

    // ⚠ 전류·전압은 **double** 이어야 한다. float 로 두면 1.05 가 1.0499999523 이 되어
    //   에너지에 ~4e-8 의 상대오차가 남고, params/*.csv 로부터의 **독립 재계산이
    //   정확히 일치할 수 없다** (validation/invariants/test_power_anchors.py Layer 2).
    //   그 층은 "C++ 이 문서화된 식에서 벗어났는가" 를 판정하는 것이 목적이므로,
    //   저장 정밀도 때문에 허용치를 벌려 두면 진짜 이탈을 그 폭 안에 숨길 수 있다.
    //   타이밍(CoreAC.ns)은 JEDEC_rounding 으로 정수화되므로 float 로 충분하다.
    struct IddEntry   { double current_mA; IddWindow window; bool is_max; };
    struct VoltageSpec{ double v_min, v_typ, v_max; };
    // [M5] IDD 표가 **어느 동작점에서 측정된 값인지**. config 와 대조한다.
    // [R-02] `bus_width` = 그 IDD 표가 측정된 **die 당 DQ 폭** (8 또는 16).
    //   rate / bank_mode / density 와 **같은 성질의 동작점 축**이다 — 이것이 없으면
    //   x8 표를 x16 config 에 물려도 경고 하나 없이 그럴듯한 mW 가 나온다.
    //   ⚠ config 쪽 대응값은 `org.dq` 가 아니라 **`org.dq / dies_per_rank`** 다:
    //     byte_slice 에서 org.dq 는 **채널** 폭이고 die 폭은 그것을 die 수로 나눈 값이다.
    struct IddSetMeta { int rate; const char* bank_mode; int density_Mb;
                        const char* temp_grade; bool edvfsc; int bus_width; };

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



  /************************************************
   *                Organization
   ***********************************************/
    // [P1-08/D5] LPDDR5X 채널은 x16 디바이스 1개 폭이고 native burst 는 BL16 이다.
    //   prefetch = native_BL = 16,  channel_width = dq = 16  ->  tx = 16 x 16/8 = 32 B
    //   column 주소 비트 = log2(1024) - log2(16) = 6 = C[5:0],  채널당 page = 64 x 32 B = 2048 B
    // 수리 전(prefetch 8 / channel_width 32)은 tx 는 우연히 32 B 로 맞았으나
    // 채널당 page 가 4096 B 로 모델링되어 row-hit 율이 왜곡되었다.
    // ⚠ **비 const 인 이유가 무효다** (교차검증 DOC-11, 2026-08-22).
    //   원래 사유: "const 를 뗀 이유: P2 의 8B mode 에서 32 로 바뀐다 (BL32, page 4096 B)."
    //   그런데 **8B mode 는 LPDDR5X 에 존재하지 않고** (ERRATA E-2, JESD209-5C §2.2.3 /
    //   MR3 NOTE 7) 모델은 그 preset 을 거부한다. 그리고 아래 I5 가
    //   `m_internal_prefetch_size == native_BL(16)` 을 **init 에서 강제**하므로,
    //   이 값이 16 이 아닌 상태는 도달할 수 없다. 실측으로도 이 파일 어디에서도
    //   재대입되지 않는다 (선언 한 곳뿐).
    //   ⚠ 그래도 `const` 를 붙이지 않는다: 기반 클래스 `IDRAM` 의 멤버를 재선언하는
    //     형태이므로 여기서 한정자를 바꾸면 그 계약이 갈라진다. 대신 **왜 16 인지와
    //     왜 바뀌지 않는지**를 여기 적고, I5 가 그것을 실행 시점에 강제한다.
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
    // [P4-00] stat 으로 노출한다 — 이전에는 설정만 하고 아무도 읽지 않는 죽은 변수였다.
    bool m_est_speed_bin = false;
    int  m_est_speed_bin_i = 0;

    /**********************************************************************
     * [P4 전제] DQ 버스 이용률 — 전력 앵커 검증의 **선행 게이트**.
     *
     * T4-1/T4-2/T4-3 의 합격선(447.3/490.6/528.3 mW/ch)은 JEDEC IDD4R 측정 조건,
     * 즉 **버스가 100 % 찬 연속 버스트**에서 정의된 값이다. 이용률 u < 1 이면
     * 배경 항만 1/u 로 희석되어 mW/ch 는 u 에 민감해진다 (u=0.87 에서 -11.5 %).
     * 따라서 u 를 측정해 보고하고, 앵커 검증은 u >= 0.99 에서만 유효하다고
     * 선언할 수 있어야 한다.
     *
     *   bus_utilization = (n_RD + n_WR) x nBL_min / m_clk
     *
     * 참고: pJ/bit 은 같은 조건에서 +1.16 % 로 훨씬 견고하다
     *   (P/(BW_peak·u) = [IDD3N/u + (IDD4R-IDD3N)]·V/BW_peak — 배경 항만 희석)
     * -> P4 의 **1차 지표는 pJ/bit**, mW/ch 는 2차.
     *********************************************************************/
    size_t s_n_cas_rd = 0;      // RD16 + RD16A 발행 수
    size_t s_n_cas_wr = 0;      // WR16 + WR16A 발행 수
    double s_bus_utilization = 0.0;

    // [ORG-02] 주소 매퍼가 실제로 접근 가능한 row 수 (2의 거듭제곱으로 내림).
    //   선언 row 수와 다르면 주소 공간이 접힌다 — stat 으로 노출해 보이게 한다.
    int m_addressable_rows = 0;
    int m_declared_rows = 0;

    // [P4-09] 전력 결과
    double s_avg_power_mW_per_channel = 0.0;
    double s_pJ_per_bit = 0.0;
    int    s_neg_delta_clamped = 0;      // 음수 차분 클램프 발동 횟수 (은폐 금지)
    double s_rail_energy[4] = {0, 0, 0, 0};

    // [P4-11] 항별 에너지 분해 (nJ, 전 채널·전 랭크 합산).
    //   합 == total_energy 여야 한다 (finalize 에서 assert). 이것이 P4-17 열 계산과
    //   논문 breakdown 그림의 입력이다 — 후처리가 에너지를 **재유도하지 않게** 한다.
    double s_e_background = 0.0;   // IDD3N x active + IDD2N x idle (+ 도달 불가 PD/SR)
    double s_e_refab      = 0.0;   // IDD5 x refreshing  (절대값)
    double s_e_act        = 0.0;   // (IDD0 - IDD3N) x n_ACT x nRAS
    double s_e_pre        = 0.0;   // (IDD0 - IDD2N) x n_PRE x nRPpb
    double s_e_rd         = 0.0;   // (IDD4R - IDD3N) x n_RD x nBL_min
    double s_e_wr         = 0.0;   // (IDD4W - IDD3N) x n_WR x nBL_min
    double s_e_refpb      = 0.0;   // (IDD5pb_burst - IDD3N) x (REFpb + RFMpb 창)

    float  m_temperature_C = 85.0f;
    // [P7] MR4 refresh-rate multiplier. 1.0 = 기본(tREFI 그대로).
    //   ⚠ 온도 임계를 장치에 박지 않는다 — 배수만 받는다 (ERRATA E-7).
    double m_refresh_rate_multiplier = 1.0;
    double m_tREFI_ns_base = 0.0, m_tREFIpb_ns_base = 0.0;   // [P7-04] 1x 기준값
    long   s_refresh_mult_changes = 0;
    // [P7-09] PD/SR 전이 횟수. 0 이면 그 경로가 이 실행에서 도달하지 않았다.
    long   s_pde_issued = 0, s_pdx_issued = 0, s_sre_issued = 0, s_srx_issued = 0;
    /*** [P5-07] **RAAMMT hard block.** refresh 예약과 **별 테이블**이다.
     *
     * 왜 나누는가: 두 기구가 같은 테이블을 쓰면 한쪽의 해제가 다른 쪽의 예약을
     * 지운다 — RAA 가 bank 를 풀면 per-bank refresh 가 보호를 잃고 아무도 모른다.
     *
     * ⚠ **TTL 이 없다.** refresh 예약은 TTL 로 누수를 흡수하지만, RAAMMT 는 JEDEC
     *   상한이므로 시간이 지나 조용히 풀리면 **스펙 위반이 관측되지 않는다.**
     *   대신 워치독을 둔다 — 한 bank 가 너무 오래 막히면 **throw** 한다.
     *   그것이 이 저장소가 겪은 24시간 livelock 을 소리로 바꾸는 방법이다. */
    std::vector<Clk_t> m_raa_block_since;
    Clk_t  m_raa_block_watchdog = 0;
    long   s_raa_block_cycles = 0, s_raa_block_engaged = 0;
    Clk_t  m_last_raa_block = (Clk_t)-1;
    bool   m_any_raa_blocked = false;
    // [P7-09] 배경 요율 (단일 die, mW). ΣV·IDD.
    double s_bg_rate_idd2n = 0.0, s_bg_rate_idd2p = 0.0;
    double s_bg_rate_idd3n = 0.0, s_bg_rate_idd3p = 0.0;
    double s_refresh_rate_multiplier = 1.0;
    // [WEB-23] IDD6 의 max-basis 비율과 그로부터 실제 적용된 스케일.
    //   혼합 구간(65<T<85)에서 부분 스케일이 조용히 일어나는 것을 막는다.
    double s_idd6_basis_max_fraction = 1.0;
    double s_idd6_scale_applied = 1.0;
    // basis 사다리를 **경고문에 인용**하기 위해 보관한다. 종전 판은 [DS-A] 의 온도를
    // 하드코딩해서 DSC 실행에 틀린 사실을 인쇄했다. stat 으로 등록하지 않는다 —
    // 골든 텍스트에 이미 경고문으로 들어가므로 이중 노출이다.
    int s_idd6_basis_t_typ = -1;
    int s_idd6_basis_t_max = -1;
    std::string s_idd6_basis_set;
    int    m_dies_per_rank = 1;
    std::string m_org_preset_name;
    // 어느 (state,rail) 차분이 클램프됐는지 — 횟수만으로는 원인을 특정할 수 없다.
    std::vector<std::string> m_clamp_examples;

    // [H3] die 수 곱셈 계수. **항마다 다르다.**
    //   `byte_slice` (SOCAMM: x8 die 2개가 하나의 x16 채널을 나눠 구동):
    //       배경/refresh 는 die 마다 독립이므로 x dies. 그러나 IDD4R/IDD4W/IDD0 은
    //       x16 IDD 표가 **이미 버스 전체**를 덮으므로 x1 이다. 통째로 곱하면
    //       I/O·접근 에너지를 2배로 청구한다 (보고 값의 84% 차이).
    //   `separate_channel` (die 마다 독립 채널; 미주소 die 는 구동되지 않음):
    //       Ramulator 의 채널 축이 이미 그것을 표현하므로 dies_per_rank 는 회계용이 아니다.
    //   기본은 byte_slice — SOCAMM 프리셋이 dies_per_rank=2 로 shipped 되는 유일한 경우다.
    double m_k_bg  = 1.0;    // 배경 + refresh 항
    double m_k_cmd = 1.0;    // ACT/PRE/RD/WR 접근 항
    // [R-02] `m_k_cmd` 가 IDD preset 의 폭을 보고 확정됐는가.
    //   byte_slice 는 preset 폭에 따라 갈리므로 set_organization() 시점에 정할 수 없다.
    //   false 인 채로 에너지 적분에 들어가면 던진다 (조용히 틀린 값을 쓰지 않는다).
    bool   m_k_cmd_resolved = true;
    int    m_idd_bus_width = 16;   // 실제로 쓴 IDD 세트의 die 폭 (stat 으로 노출)
    std::string m_die_arrangement = "byte_slice";
    bool   m_power_anchor_valid = true;
    bool   m_temperature_C_explicit = false;
    // [§3-3] 프로비넌스 — 결과 파일만 보고 "이 수치가 어떤 조건에서 나왔는가" 를
    //   판정할 수 있어야 한다. corner 를 기록하는 stat 이 하나도 없어 corner 실행이
    //   결과 파일만으로 판독 불가였다.
    std::string m_voltage_corner = "typ";
    bool   m_voltage_overridden = false;
    bool   m_operating_point_mismatch = false;
    int    m_idd_set_edvfsc = 0;
    // [감사 AUD-CODE-05] E-DVFSC + refresh 조합의 명시적 탈출구.
    //   기본 false — 켜면 그 실행의 refresh 수치는 전부 [EST] 다.
    bool   m_allow_edvfsc_refresh = false;
    std::string m_idd_set_grade = "?";
    bool   s_refpb_warned = false;
    // [§5.1-4] per-bank refresh 에너지 항이 이 실행에서 활성화됐는가.
    //   그 항의 진폭 IDD5pb_burst 는 **한 번도 검증된 적이 없는 [EST]** 다.
    //   1 이면 그 실행의 refresh 에너지를 결과로 쓸 수 없다.
    int    s_refpb_energy_unvalidated = 0;
    bool   s_rfmab_warned = false;
    // [PBR-1] REFpb/RFMpb preq 가 **짝 bank 만 열려** PREA 로 폴백한 횟수.
    //   preq 는 커맨드만 반환하고 주소는 못 정하므로, 짝을 정확히 닫을 방법이 없다.
    //   이 값이 크면 per-bank refresh 결과가 사실상 all-bank precharge 를 포함한 값이다.
    // ⚠ **이것은 발행 수가 아니라 preq 평가 수다.** preq 는 우선순위 버퍼 head 에
    //   대해 **매 사이클** 호출되고, PerBankRefresh 도 쌍 상태를 물으려고 직접
    //   호출한다. 랭크별 플래그로 에피소드당 1회로 접었지만 그래도 "REFpb 하나가
    //   PREA 를 **유발했다**" 는 뜻은 아니다. 실제 발행량은 `n_PREA` 를 볼 것.
    //   (B-1 에서 이 혼동이 실제로 잘못된 결론을 만들었다: 862/917 = 94% 를
    //    "per-bank 가 사실상 all-bank" 로 읽었는데, 발행된 PREA 는 0 이었다.)
    int    s_refpb_prea_fallback = 0;    // PREA 를 반환한 REFpb/RFMpb preq **평가** 수
    long   s_n_prea = 0;                 // 실제로 발행된 PREA 커맨드 수
    long   s_n_pre_cmd = 0;              // 실제로 발행된 PRE 커맨드 수 (닫힌 bank 포함)
    /** per-bank 유지보수 커맨드 하나가 함께 다루는 bank 수 (LPDDR5 = 쌍).
     *  ⚠ 타이밍(`apply_pair_timing`)과 에너지(`pb_scale`)가 **이 하나만** 본다.
     *    둘이 따로 알고 있으면 서로 어긋난 것을 stat 으로 잡을 수 없다 (CD-1). */
    inline static constexpr int m_pair_size = PER_BANK_GROUP_SIZE;

    // [PBR-2] refresh 예약. refresh 매니저가 곧 REFpb 를 낼 bank 쌍을 예약하면
    //   그 bank 에는 ACT-1 이 나가지 않는다. 실제 컨트롤러가 하는 일이 이것이다.
    //
    // ⚠⚠ **플래그가 아니라 만료 시각을 저장한다.** 처음에는 uint8 플래그였고 해제는
    //   `release_pair_reservation` 이 했다. 그 해제가 **다른 함수(`pair_partner_addrs`)의
    //   정확성에 의존**했기 때문에, 변이 (P8)(`bk ^ 1` -> `bk`)에서 홀수 flat bank 의
    //   예약이 **영구 미해제**가 됐다. 8 쌍을 돌면 홀수 bank 8 개가 전부 ACT 차단이고
    //   그 bank 로 가는 요청은 영원히 서비스되지 않는다 -> **오류 없이 무한 정지**.
    //   실측으로 시뮬레이터 2 개가 99.9% CPU 로 23 시간 돌았고 변이시험 전체가 멈췄다.
    //   -> 예약에 **TTL** 을 준다. 누수가 생겨도 자동 해제되므로 **hang 이 구조적으로
    //      불가능**하고, 누수는 finalize 에서 stat 으로 드러난다.
    //   -> 그리고 해제는 발행된 커맨드의 주소에서 쌍을 **직접** 계산한다 (아래 참조).
    std::vector<Clk_t> m_reserved_until;       // [ch][rank][flat bank], 0 = 예약 없음
    Clk_t  m_any_reserved_until = 0;           // 빠른 탈출용 상한 (O(1))
    Clk_t  m_reserve_ttl = 0;                  // 예약 수명 (nREFI 로 설정, 정상 체류의 ~200배)
    long   s_reserve_leaked = 0;               // finalize 시점에 남아 있던 예약 수 (누수)
    Clk_t  m_last_reserve_block = -1;
    long   s_reserve_blocked_cycles = 0;       // ACT-1 이 예약 때문에 막힌 사이클 수
    int    s_refpb_pair_applied = 0;    // [PBR-1] 쌍 상대 bank 에 nRFCpb 를 건 횟수
    long   s_refpb_bank_timing  = 0;    // [PBR-1] REFpb/RFMpb 가 블로킹한 bank 총수
    int    m_bank_per_rank      = 0;    // [CD-4] 랭크당 bank 수 (불변식 기대값 산출용)
    int    m_pair_size_stat     = 0;    // [HC-07] m_pair_size 를 stat 으로 노출
    std::vector<char> m_refpb_needs_prea;
    // [F9] RFMab 에너지가 REFab 진폭(IDD5)을 빌려 썼는가. RFM 전용 전류 행이 없다.
    int    s_refab_amplitude_borrowed = 0;
    // [P4-15] IDD max -> typical 스케일. 데이터가 아니라 sweep 축이므로 런타임 파라미터다.
    //   ⚠ **double 이어야 한다.** float 로 두면 0.8f = 0.80000001 이라 P(k) == k*P(1)
    //     선형성 검사가 2.5e-8 만큼 어긋난다 (0.5 / 2.0 은 2의 거듭제곱이라 우연히 통과).
    double m_idd_scale = 1.0;
    int    m_n_scaled_currents = 0;
    std::vector<char> m_current_is_max;   // m_currents 와 같은 인덱스
    double s_idd6_mA[4] = {0, 0, 0, 0};   // 보간된 IDD6 — 온도를 **관측 가능**하게 만든다

    // [CODE-05] RD -> PRE 커맨드 기준 하한 (ns). nRBTP 는 여기서 파생한다.
    //   [DS] JESD209-5C T381/T221. nRBTP 표 5개 bin 을 전부 역산 재현했다.
    float m_rd2pre_ns = 7.50f;
    // [A-10] tCSPD = 10.0 ns + 1 tCK. **가산형**이라 max(ns,nCK) 스키마로 표현할 수
    //   없다 -> base ns 만 CSV 에 두고 nRBTP 와 동일하게 여기서 파생한다.
    float m_cspd_ns  = 10.00f;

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
      // [P4-07] refresh/RFM **종료** 커맨드. 실제 CA 커맨드가 아니라
      //   m_future_actions 로 스케줄되는 내부 상태 전이다 (DDR5.cpp 와 동일 패턴).
      //   이것이 없으면 REFRESHING 진입 후 복귀 경로가 없어 **첫 refresh 이후
      //   배경 에너지가 0** 이 된다. 100% read 앵커에서 배경은 9% 뿐이라
      //   "거의 맞는" 값이 나오는 가장 발견하기 어려운 형태의 오류다.
      "REFab_end", "REFpb_end",
      "RFMab_end", "RFMpb_end",
      /*** [P7-09] power-down / self-refresh 전이 ****************************
       * 이 넷이 없는 동안 `IDD2P / IDD3P / IDD6(T)` 세 항이 **죽은 코드**였다 —
       * 잔류시간이 구조적으로 0 이므로 곱해질 시간이 없었다. 그리고 온도에
       * 의존하는 IDD 항은 IDD6 하나뿐이므로, **온도가 에너지에 닿는 경로가
       * 아예 없었다** (교차검증 MODEL-01: T = 25/45/85 °C 에서 에너지 비트 동일).
       *
       * ⚠ PDX / SRX 는 정책이 **발행하지 않는다.** 요청이 오면 preq 기계가 자동으로
       *   낸다 (ACT 가 RD 앞에 자동으로 나는 것과 같은 구조). 정책은 PDE/SRE 만 낸다.
       ***********************************************************************/
      "PDE",    "PDX",
      "SRE",    "SRX",
    };

    inline static const ImplLUT m_command_scopes = LUT (
      m_commands, m_levels, {
        {"ACT-1", "row"},    {"ACT-2",  "row"},
        {"PRE",   "bank"},   {"PREA",   "rank"},
        {"CASRD", "rank"},   {"CASWR",  "rank"},
        {"RD16",  "column"}, {"WR16",   "column"}, {"RD16A", "column"}, {"WR16A", "column"},
        // ⚠ REFpb/RFMpb 의 scope 를 rank 로 되돌리면 populate_timingcons 의
        //   bank 레벨 `{PRE -> REFpb/RFMpb, nRPpb}` 가 **조회되지 않는 死코드**가 되어
        //   tRP 강제가 조용히 사라진다. init 에서 assert 로 묶어 둔다 (SCOPE-03).
        {"REFab", "rank"},   {"REFpb",  "bank"},
        {"RFMab", "rank"},   {"RFMpb",  "bank"},
        // ⚠ [B-1 교차검증 SCOPE-06] **end 커맨드의 scope 는 대응 커맨드와 같아야 한다.**
        //   지금은 둘 다 람다가 없어 무해하지만(:466 이 예고한 P4-07 에서 붙인다),
        //   REFpb 는 bank 까지 내려가고 REFpb_end 는 rank 에서 멈추면 bank 레벨에 등록한
        //   종료 람다가 **절대 실행되지 않는다.** 진입/종료 비대칭은 이 파일이 이미
        //   겪은 실패다 (REFab_end 누락으로 랭크가 영구 REFRESHING 에 갇혔다).
        {"REFab_end", "rank"}, {"REFpb_end", "bank"},
        {"RFMab_end", "rank"}, {"RFMpb_end", "bank"},
        // [P7-09] CKE 는 랭크 단위 신호다.
        {"PDE", "rank"}, {"PDX", "rank"},
        {"SRE", "rank"}, {"SRX", "rank"},
      }
    );


    // [P4-00/CODE-02] ACT-1 의 is_opening 을 true 로 둔다.
    //   컨트롤러는 is_opening 커맨드를 발행한 요청을 m_active_buffer 로 옮긴다
    //   (generic_dram_controller.cpp:216-219). ACT-1 이 false 이면 요청이 read/write
    //   버퍼에 남아, ACT-1 과 ACT-2 사이에 **다른 요청이 끼어들 수 있다**.
    //   실측 결과 R/W mode 전환이 그 사이에 일어나면 A 가 연 ACT-1(row X) 에
    //   B 의 ACT-2(row Y) 가 짝지어져 상태 머신이 깨졌다 (act2_row_mismatch=63,
    //   tAAD 위반 659건). true 로 두면 ACT-1/ACT-2 가 사실상 원자적으로 발행된다.
    inline static const ImplLUT m_command_meta = LUT<DRAMCommandMeta> (
      m_commands, {
                // open?   close?   access?  refresh?
        {"ACT-1",  {true,   false,   false,   false}},   // [P4-00/CODE-02] 아래 주석 참조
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
        // *_end 는 상태를 닫는다 (Refreshing -> Closed).
        {"REFab_end", {false, true,   false,   false}},
        {"REFpb_end", {false, true,   false,   false}},
        {"RFMab_end", {false, true,   false,   false}},
        {"RFMpb_end", {false, true,   false,   false}},
        /*** [P7-09] 네 플래그 **전부 false** 다. 왜 그런지가 중요하다:
         *   open?    PD/SR 는 row 를 열지 않는다. true 로 두면 컨트롤러가 발행 요청을
         *            `m_active_buffer` 로 옮긴다 (ACT-1 이 그래서 true 다) — PD 요청은
         *            열린 row 를 갖지 않으므로 그 버퍼에서 영원히 나오지 못한다.
         *   close?   PDE 는 bank 를 닫지 **않는다** — active power-down 은 열린 채로
         *            들어간다 (그것이 IDD3P 와 IDD2P 를 가르는 축이다). true 로 두면
         *            `m_rowopens` 가 지워져 PDX 후 row-hit 이 전부 miss 가 된다.
         *   access?  데이터 이동이 없다.
         *   refresh? SRE 는 **장치가 스스로** refresh 하지만 컨트롤러의 refresh
         *            회계와는 다른 축이다. true 로 두면 refresh 카운터에 섞인다.
         ******************************************************************/
        {"PDE",    {false,  false,   false,   false}},
        {"PDX",    {false,  false,   false,   false}},
        {"SRE",    {false,  false,   false,   false}},
        {"SRX",    {false,  false,   false,   false}},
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
      "open-row", "close-row",
      // [P7-09] 정책이 내는 것은 **진입뿐**이다. 복귀는 preq 가 자동으로 낸다.
      "power-down", "self-refresh",
    };

    inline static const ImplLUT m_request_translations = LUT (
      m_requests, m_commands, {
        {"read16", "RD16"}, {"write16", "WR16"},
        {"all-bank-refresh", "REFab"}, {"per-bank-refresh", "REFpb"},
        {"rfm", "RFMab"}, {"per-bank-rfm", "RFMpb"},
        {"open-row", "ACT-1"}, {"close-row", "PRE"},
        {"power-down", "PDE"}, {"self-refresh", "SRE"},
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
      "nRCDW", "nXP", "nSR", "nXSR", "nAAD",
      // [P7-09/A-10] power-down entry 최소 CS-low. **tCSPD** — LPDDR5 에 CKE 는 없다
      //   (한때 "nCKE" 라고 불렀다: 존재하지 않는 핀의 이름이었다).
      "nCSPD",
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
      "nCL", "nCWL", "nRC", "nRCab", "nRBTP", "nXSR", "nAAD",
      // ⚠ [2026-08-23 / WEB-22] `nCSPD` 도 파생이다 — `RU(10.0ns/tCK) + 1` (가산형).
      //   목록에 없던 동안 `-p ...timing.nCSPD=200` 이 **조용히 통과**했고, PD 잔류가
      //   77 x 200 = 15,400 CK 로 선형 스케일됐다 (I3b 절대시간 하한이 `nCSPD=5` 는
      //   "4.690 ns < 10.000 ns" 로 잡았지만 위쪽은 무한히 열려 있었다).
      //   ⚠ [감사 AUD-CODE-06] **"아래쪽은 막혀 있다" 로 읽지 말 것.** I3b 가 막는 것은
      //     `-p` 오버라이드 경로뿐이고(이제 그 경로는 이 목록이 막는다),
      //     `params/timing_core.csv` 의 `ns` 를 10.00 -> 5.00 으로 **데이터에서** 낮추면
      //     I3b 의 기준값도 같은 CSV 에서 오므로 **어떤 게이트도 잡지 못한다**(순환).
      //     외부 기준(스펙 축자 10.0 ns)을 박은 검사가 없다 — 잘못된 안심을 주는 주석은
      //     다음 사람이 그 검사를 추가하지 않게 만든다.
      //   `nRBTP` 와 같은 계열이므로 같은 취급을 받아야 한다. sweep 축도 아니다 —
      //   `[DS]` 이고 sweep 범위가 비어 있으며, 저장소 어디에서도 이 축을 쓸지 않는다.
      "nCSPD",
      "tWCK_ps", "tCK_ps"
    };


  /************************************************
   *                   Power
   ***********************************************/
    // [P4-05] **4-rail 을 독립 적분한다.** 레일을 합치면 E-DVFSC 연구가 원리적으로
    //   불가능해진다 — 진입 시 부하가 VDD2H(416->32) 에서 VDD2L(0.2->100) 로
    //   **이동**하기 때문이다 ([REF] §5.3).
    inline static constexpr ImplDef m_voltages = {
      "VDD1", "VDD2H", "VDD2L", "VDDQ"
    };

    // [LOW-K] 레일별 누적 배열은 고정 크기다. 레일을 추가하면 조용히 넘치지 않고
    //   컴파일이 실패해야 한다.
    static_assert(sizeof(s_rail_energy) / sizeof(s_rail_energy[0]) == m_voltages.size(),
                  "s_rail_energy must have one slot per rail in m_voltages");
    static_assert(sizeof(s_idd6_mA) / sizeof(s_idd6_mA[0]) == m_voltages.size(),
                  "s_idd6_mA must have one slot per rail in m_voltages");

    // 13 state x 4 rail = 52 를 **로드**하지만, 에너지 합에 실제로 기여하는 것은
    //   7 state(IDD0 / IDD2N / IDD3N / IDD4R / IDD4W / IDD5 / IDD5PB-추정) 뿐이다.
    //   나머지 6 state 의 실제 지위 (P4 교차검증 H4 / M8 에서 실측 확인):
    //
    //     IDD2P / IDD2PS / IDD3P / IDD6  — **도달 불가**. 컨트롤러에 power-down /
    //       self-refresh 정책이 없고 `m_commands` 에 PDE/PDX/SRE/SRX 가 없어
    //       `precharge_pd_cycles` / `active_pd_cycles` / `self_refresh_cycles` 가
    //       구조적으로 0 이다. 이 값들을 전부 0 으로 만들어도 결과가 **비트 단위 동일**하다.
    //       upstream `lambdas/power.h` 및 DDR4/DDR5 도 같은 한계를 갖는다.
    //       -> PDE/PDX/SRE/SRX 와 랭크 power-down 정책은 P7 신규 과제.
    //     IDD2NS                        — 미사용 (self-refresh 계열).
    //     IDD5AB / IDD5PB               — **교차검사 전용**. 에너지 식에서 참조하지 않는다.
    //       (창평균이라 창에 직접 곱하면 안 된다. `gen_presets.py` 의 refresh 정합
    //        검산 입력으로만 쓴다.)
    //
    //   `IDD5`(burst) 가 반드시 있어야 한다 — IDD5AB 는 tREFI **창의 평균**이라
    //   tRFCab 창에 곱하면 18.6배 과소계상된다.
    inline static constexpr ImplDef m_currents = {
      "IDD0_VDD1",   "IDD0_VDD2H",   "IDD0_VDD2L",   "IDD0_VDDQ",
      "IDD2P_VDD1",  "IDD2P_VDD2H",  "IDD2P_VDD2L",  "IDD2P_VDDQ",
      "IDD2PS_VDD1", "IDD2PS_VDD2H", "IDD2PS_VDD2L", "IDD2PS_VDDQ",
      "IDD2N_VDD1",  "IDD2N_VDD2H",  "IDD2N_VDD2L",  "IDD2N_VDDQ",
      "IDD2NS_VDD1", "IDD2NS_VDD2H", "IDD2NS_VDD2L", "IDD2NS_VDDQ",
      "IDD3P_VDD1",  "IDD3P_VDD2H",  "IDD3P_VDD2L",  "IDD3P_VDDQ",
      "IDD3N_VDD1",  "IDD3N_VDD2H",  "IDD3N_VDD2L",  "IDD3N_VDDQ",
      "IDD4R_VDD1",  "IDD4R_VDD2H",  "IDD4R_VDD2L",  "IDD4R_VDDQ",
      "IDD4W_VDD1",  "IDD4W_VDD2H",  "IDD4W_VDD2L",  "IDD4W_VDDQ",
      "IDD5_VDD1",   "IDD5_VDD2H",   "IDD5_VDD2L",   "IDD5_VDDQ",
      "IDD5AB_VDD1", "IDD5AB_VDD2H", "IDD5AB_VDD2L", "IDD5AB_VDDQ",
      "IDD5PB_VDD1", "IDD5PB_VDD2H", "IDD5PB_VDD2L", "IDD5PB_VDDQ",
      // IDD6 는 온도 의존이라 별 테이블(idd6_presets)에서 보간해 채운다.
      "IDD6_VDD1",   "IDD6_VDD2H",   "IDD6_VDD2L",   "IDD6_VDDQ",
    };

    inline static constexpr ImplDef m_cmds_counted = {
      "ACT", "PRE", "RD", "WR", "REFab", "REFpb", "RFMab", "RFMpb",
      // [§5.1-10] per-bank refresh 가 **랭크가 IDLE 일 때** 발행된 횟수.
      //
      // ⚠⚠ **에너지 식은 이 값을 쓰지 않는다** (교차검증 P4-F01 잔여 (2)).
      //   원래 주석은 "그 요율이 ACTIVE 면 IDD3N, IDLE 이면 IDD2N 이다. 초과분(차분)의
      //   기준선이 달라지므로 나눠 센다" 였는데, **그 상태별 분기는 P5 교차검증 R1 에서
      //   폐기됐다.** 전하 보존 검산이 act 분기를 −36.20 % 로 깨뜨렸고, 지금
      //   `process_rank_energy` 의 `d_refpb` 는 기준선을 **상태와 무관하게 IDD2N** 으로
      //   쓴다 (IDD5PB 진폭 유도 자체가 IDD2N 기준이므로 IDD3N 재차감은 이중 감산이다).
      //
      //   즉 이 두 카운터는 **에너지에 대해 죽은 값**이다. 그래도 유지하는 이유:
      //     - REFpb 가 어느 랭크 상태에서 발행됐는지는 **스케줄러 동작의 관측값**이고,
      //       per-bank refresh 가 트래픽 사이에 끼어드는 정도를 보여준다
      //     - 값이 0 이 아닌 것 자체가 "랭크가 IDLE 인 창이 존재한다" 는 증거다
      //   ⚠ 주석과 코드가 갈라진 상태로 두면 다음 사람이 기준선을 다시 갈라놓는다 —
      //     실제로 이 파일이 그 분기를 두 번 넣었다 뺐다 했다.
      "REFpb_idle", "RFMpb_idle"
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
      // ⚠ [P7] MR4 배수는 **set_timing_vals 앞에서** 읽어야 한다 — nREFI 가 거기서
      //   계산된다. 처음에 set_powers 안(load_currents)에서 읽었더니 이미 계산이
      //   끝난 뒤여서 배수가 **조용히 무시됐다** (nREFI 가 4165 로 고정).
      if (auto m = param<double>("refresh_rate_multiplier").optional()) {
        m_refresh_rate_multiplier = *m;
      }
      // [P7-09] 랭크 프로토콜 상태 테이블. **preq 가드가 이것을 읽으므로
      //   set_preqs 보다 앞에서 만들어야 한다.** 비어 있으면 가드가 전부 -1 을
      //   돌려 PD/SR 가 조용히 무력화된다.
      m_rank_power_state.assign(
          (size_t)m_organization.count[m_levels["channel"]]
        * (size_t)m_organization.count[m_levels["rank"]], 0);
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
      // ⚠ [LOW-H] **이 두 줄의 순서가 전력 모델의 정확성을 결정한다.**
      //   `update_powers` 가 `update_states` **앞**에 오므로, 전력 람다가 보는
      //   bank 상태는 이 커맨드가 적용되기 **직전**의 상태다. 그래서
      //     ACT-1 의 `open_bank_count(n) == 0`  -> "이 ACT 가 랭크의 첫 개방인가"
      //     PRE   의 `open_bank_count(n) == 1`  -> "이 PRE 가 마지막 개방을 닫는가"
      //     PREA  의 `open_bank_count(n)`       -> 닫히게 될 bank 수
      //   가 성립한다. 순서를 바꾸면 세 조건이 각각 항상 거짓 / 항상 거짓 / 항상 0 이
      //   되어, 랭크가 영원히 IDLE 에 머물고 PREA 의 PRE 보정이 사라진다.
      //   조건식만 읽어서는 드러나지 않으므로 여기에 적어 둔다.
      apply_pair_timing(command, addr_vec);                              // [PBR-1] 쌍 의미
      release_pair_reservation(command, addr_vec);                       // [PBR-A1] 예약 해제
      m_channels[channel_id]->update_powers(command, addr_vec, m_clk);   // [P1-10] 배선
      m_channels[channel_id]->update_states(command, addr_vec, m_clk);

      // [P4 전제] DQ 버스 점유 커맨드를 센다. 채널 합산이므로 다채널 구성에서는
      //   채널당 이용률로 나누어 해석해야 한다 (아래 finalize 참조).
      if (command == m_commands("PREA")) s_n_prea++;
      // ⚠ [CD-3] 전력 모델의 PRE 카운터(:2517 `if (!bank_is_open(n)) return;`)는
      //   **닫힌 bank 에 대한 PRE 를 일부러 세지 않는다.** 그래서 `n_PRE <= n_ACT` 로는
      //   헛 PRE 를 원리적으로 검출할 수 없다 — 헛 PRE 는 n_PRE 를 올리지 않는다.
      //   발행된 PRE 커맨드를 **무조건** 세는 카운터가 따로 있어야 한다.
      if (command == m_commands("PRE"))  s_n_pre_cmd++;
      if (command == m_commands("RD16") || command == m_commands("RD16A")) {
        s_n_cas_rd++;
      } else if (command == m_commands("WR16") || command == m_commands("WR16A")) {
        s_n_cas_wr++;
      }

      check_future_action(command, addr_vec);
    };

    /**********************************************************************
     * [P4 전제] 시뮬레이션 종료 시 DQ 버스 이용률을 확정한다.
     *   전력 앵커(T4-1/2/3)의 **선행 게이트** — u >= 0.99 가 아니면 전력값을
     *   보고하지 않는다는 규칙을 이 stat 으로 강제할 수 있다.
     *********************************************************************/
    void finalize() override {
      /*** [PBR-2 livelock] 남아 있는 예약 = 누수 ****************************
       * TTL 이 hang 을 막아 주지만, 누수 자체는 **보여야 한다** — 예약이 걸린 채
       * 만료로만 풀리면 그 구간에 ACT 가 부당하게 막힌 것이고 결과가 조용히 틀린다.
       * 변이 (P8) 이 실증했다: 해제가 `pair_partner_addrs` 에 의존해 짝 bank 가
       * 영구 예약으로 남았고, TTL 이 없던 시절에는 23 시간 무한 정지였다.
       *********************************************************************/
      for (Clk_t t : m_reserved_until) if (t != 0) s_reserve_leaked++;
      if (s_reserve_leaked > 0 && m_logger) {
        m_logger->error(
            "LPDDR5X: {} refresh reservations were never released. Reservations are "
            "released when the REFpb/RFMpb they protect is issued; a leak means ACT was "
            "blocked on those banks until the TTL ({} cycles) expired, so the results "
            "understate activate throughput. This is a modelling bug, not a workload "
            "property - do not report numbers from this run.",
            s_reserve_leaked, m_reserve_ttl);
      }

      // [P5-07] 실행 끝에 남은 hard block 은 해제 누락이다 — TTL 이 없으므로
      //   조용히 사라지지 않고 여기서 드러난다.
      {
        long stuck = 0;
        for (Clk_t v : m_raa_block_since) if (v) stuck++;
        if (stuck) {
          throw ConfigurationError(
              "{} [P5-07]: {} bank(s) were still ACT-blocked by the RAAMMT hard block when "
              "the run ended. Every raa_block must have a matching raa_unblock after the "
              "RFM decrement; a leftover block understates activate throughput for the rest "
              "of the run. Do not report numbers from this run.",
              get_name(), stuck);
        }
      }

      const int n_ch = m_organization.count[m_levels["channel"]];
      if (m_clk > 0 && n_ch > 0) {
        s_bus_utilization = (double)(s_n_cas_rd + s_n_cas_wr) * m_timing_vals("nBL_min")
                          / ((double)m_clk * n_ch);
      }
      if (!m_drampower_enable) return;

      const int n_ra = m_organization.count[m_levels["rank"]];
      for (int i = 0; i < n_ch; i++)
        for (int j = 0; j < n_ra; j++)
          process_rank_energy(m_power_stats[i * n_ra + j], m_channels[i]->m_child_nodes[j]);

      // 채널당 평균 전력과 pJ/bit
      const double tCK_ns = m_timing_vals("tCK_ps") / 1000.0;
      const double elapsed_ns = m_clk * tCK_ns;
      if (elapsed_ns > 0 && n_ch > 0) {
        // 단위: s_total_energy [nJ] / elapsed [ns] = W. mW 로 바꾸려면 x1000.
        //   (앵커 검증이 이 1000배 오차를 즉시 잡았다 — pJ/bit 은 맞는데 mW 만 -99.9% 였다)
        s_avg_power_mW_per_channel = s_total_energy / elapsed_ns * 1000.0 / n_ch;
      }
      // [P4-11] 항별 분해의 합이 총 에너지와 같은가.
      //   레일별 합(I9)은 "레일 루프가 빠짐없이 돌았는가" 를 보고, 이것은
      //   "**항**이 빠짐없이 계상됐는가" 를 본다 — 둘은 서로 다른 축이다.
      //   새 항을 추가하고 분해에 등록하지 않으면 여기서 걸린다.
      {
        const double parts = s_e_background + s_e_refab + s_e_act + s_e_pre
                           + s_e_rd + s_e_wr + s_e_refpb;
        const double tol = std::max(1e-9, std::abs(s_total_energy) * 1e-12);
        if (std::abs(parts - s_total_energy) > tol) {
          throw ConfigurationError(
              "{} [P4-11]: energy breakdown sums to {:.6f} nJ but total_energy is {:.6f} nJ "
              "(difference {:.3e}). Every term of the energy equation must be registered in "
              "the breakdown - an unregistered term is invisible to the thermal "
              "post-processing (P4-17) and to the paper's breakdown figure, while still "
              "counting toward the total.",
              get_name(), parts, s_total_energy, parts - s_total_energy);
        }
      }

      const double bits = (double)(s_n_cas_rd + s_n_cas_wr)
                        * m_internal_prefetch_size * m_channel_width;
      if (bits > 0) {
        s_pJ_per_bit = s_total_energy * 1000.0 / bits;                     // nJ -> pJ
      }
      if (s_neg_delta_clamped > 0) {
        // ⚠ [X-08] 이 경고문은 한동안 E-DVFSC 사례 하나만 설명했다. 원인은 **서로 다른
        //   두 가지**이므로 갈라 쓴다 — 아닌 원인을 지목하는 경고는 디버깅을 반대로
        //   이끈다. IT preset 을 넣자 실제로 그렇게 나왔다: 데이터시트가 배경 전류를
        //   버젓이 싣고 있는데도 경고는 "배경 전류가 없다" 고 말했다.
        m_logger->warn(
            "{}: clamped {} negative (IDD - IDD3N) differentials to zero [{}]. A rail would "
            "otherwise INCREASE as utilization drops. Total power stays monotone because "
            "VDD2H/VDD2L dominate; only the per-rail breakdown is affected, which is exactly "
            "what T4-3 measures (case (a)) or the rail breakdown of the IT-preset run "
            "(case (b)). TWO DISTINCT CAUSES produce this - check which one applies: "
            "(a) the IDD set has NO measured background currents (the E-DVFSC tables publish "
            "no IDD0/IDD2N/IDD3N, so params/idd.csv carries [EST] values derived from the "
            "refresh-consistency relation); or (b) the datasheet itself prints a value below "
            "IDD3N - [DS-A] Y52Q Rev G Table 19 (IT) prints IDD4W VDD2L = 0 while the same "
            "table prints IDD3N VDD2L = 0.2, a rounding artifact at the rail floor "
            "(-0.18 mW). Case (b) is recorded in gen_presets.py NEG_DELTA_ALLOWED and the "
            "CSV value is deliberately NOT edited, because editing it would falsify the "
            "datasheet. Case (a) means the [EST] background is doing real work and its "
            "uncertainty propagates to the T4-3 headline.",
            get_name(), s_neg_delta_clamped, fmt::join(m_clamp_examples, ", "));
      }

      // [M6] 앵커 전제 u >= 0.99 를 **기계 판독 가능하게** 만든다. 이것이 없으면
      //   rank=2 (u=0.50) 나 channel=8 (u=0.25) 처럼 버스가 포화되지 않은 구성에서도
      //   깨끗하고 권위 있어 보이는 mW/ch 가 그대로 인쇄된다 — 실측으로 286.80 /
      //   149.49 mW/ch 가 아무 경고 없이 나왔다. pJ/bit 은 이용률에 강건하므로
      //   포화되지 않은 구성에서는 그쪽을 1차 지표로 쓸 것.
      // ⚠ `idd_scale != 1` 이면 절대값이 [REF] §0.2 와 비교 대상이 아니다 (앵커는
      //   구성상 max 기반이다). 이용률 조건과 **함께** 판정한다.
      // ⚠ 술어는 **앵커 전제 전부**를 덮어야 한다. 한때 u 와 idd_scale 두 축만 봐서,
      //   같은 라운드가 추가한 voltage.corner(±5~6%)와 die 축(+8.4%)이 켜져 있어도
      //   `valid: true` 를 냈다. 그리고 경고문이 u 절만 인쇄해 `idd_scale=0.8` 실행에서
      //   "bus_utilization = 0.9978 < 0.99" 라는 **산술적으로 거짓인 문장**과
      //   효과 없는 처방(clock_ratio 상향)을 안내했다 (P4 마무리 교차검증 §3-2).
      //   -> 실패한 절 **각각에서** 문자열을 만든다.
      std::vector<std::string> why;
      if (s_bus_utilization < 0.99)
        why.push_back(fmt::format(
            "bus_utilization = {:.4f} < 0.99 (the anchors assume a gapless read burst; "
            "absolute mW/ch scales with utilization, pJ/bit does not - report pJ/bit). "
            "NOTE: raising Frontend.clock_ratio does NOT fix this for many-channel runs - "
            "measured 32-channel utilization stays at 0.499 for clock_ratio 8 / 32 / 64. "
            "Saturating N channels needs a trace whose addresses actually span them and a "
            "frontend that can keep N x nBL_min transfers in flight; that is an open "
            "harness item, not a config knob", s_bus_utilization));
      if (m_idd_scale != 1.0)
        why.push_back(fmt::format(
            "current.idd_scale = {:.4f} != 1 (the anchors are datasheet-max by "
            "construction; report scaled figures only as a band against the k=1 run)",
            m_idd_scale));
      if (m_k_bg != 1.0 || m_k_cmd != 1.0)
        why.push_back(fmt::format(
            "die scaling is active (background x{:g}, access x{:g} from "
            "dies_per_rank={} / die_arrangement={}); [REF] section 0.2 is a per-x16-channel "
            "single-die figure", m_k_bg, m_k_cmd, m_dies_per_rank, m_die_arrangement));
      if (m_voltage_corner != "typ")
        why.push_back(fmt::format(
            "voltage.corner = {} (anchors are at typical rail voltages)", m_voltage_corner));
      if (m_voltage_overridden)
        why.push_back("a rail voltage was overridden explicitly");
      if (m_operating_point_mismatch)
        why.push_back("current.allow_operating_point_mismatch is set - the IDD table was "
                      "measured at a different rate/bank-mode/density than this run");

      m_power_anchor_valid = why.empty();
      if (!m_power_anchor_valid) {
        m_logger->warn(
            "{}: avg_power_mW_per_channel = {:.2f} is NOT comparable to the JEDEC IDD4R "
            "anchors ([REF] section 0.2) - {}. Label this figure [EST].",
            get_name(), s_avg_power_mW_per_channel, fmt::join(why, "; "));
      }

      // [H4] IDD6 항은 현재 도달 불가다. 온도를 지정한 사용자가 그 사실을 모르면
      //   "온도 의존 self-refresh 전력을 모델링했다"고 잘못 결론짓는다.
      if (m_temperature_C_explicit) {
        m_logger->warn(
            "{}: current.temperature_C = {:.1f} was set, but the IDD6 / IDD2P / IDD3P terms "
            "are INERT: LPDDR5X declares no SRE/SRX/PDE/PDX commands and the controller has "
            "no rank power-down policy, so self_refresh_cycles / precharge_pd_cycles / "
            "active_pd_cycles are structurally zero and temperature cannot change any energy "
            "output. The interpolated IDD6(T) currents are still exposed as idd6_mA_* stats "
            "so the interpolation itself can be gated (P4-10); the energy path awaits P7.",
            get_name(), m_temperature_C);
      }
    };

    /**********************************************************************
     * [P4-09] 레일별 독립 에너지 적분.
     *
     *   E_rank[rail] = V[rail] x (
     *         IDD3N x active_cycles  +  IDD2N x idle_cycles
     *       + IDD3P x active_pd      +  IDD2P x precharge_pd
     *       + IDD6(T) x self_refresh
     *       + IDD5  x refreshing_cycles                    <- **절대값**. REFab 중에는
     *                                                         배경 적분이 멈추므로
     *       + (IDD0  - IDD3N) x n_ACT   x nRAS
     *       + (IDD0  - IDD2N) x n_PRE   x nRPpb
     *       + (IDD4R - IDD3N) x n_RD    x **nBL_min**      <- nBL_max 면 +91.4%
     *       + (IDD4W - IDD3N) x n_WR    x nBL_min
     *       + (IDD5pb- IDD3N) x n_REFpb x nRFCpb           <- **차분**. REFpb 중에는
     *                                                         배경이 계속 돌므로
     *     ) x tCK_ns / 1E3        [nJ]
     *
     *   E_total = sum_rank E_rank x dies_per_rank
     *
     * 검산: u=1 / 100% read / refresh OFF 에서 위 식은
     *   IDD3N + (IDD4R - IDD3N) = IDD4R 로 축약되어 앵커와 **대수적으로 정확히 동일**하다
     *   (실측 오차 +0.0000%). nBL_max 를 쓰면 +91.4% 가 된다.
     *
     * IDD0 의 tRC 분해도 대수적으로 정확하다:
     *   IDD3N*tRAS + IDD2N*tRP + (IDD0-IDD3N)*tRAS + (IDD0-IDD2N)*tRP = IDD0*tRC
     *********************************************************************/
    /**
     * @param accumulate  false 면 **전역 누적기와 경고를 전부 건너뛴다** (P7-01).
     *   구간 전력 표본(`sample_rank_energy_nJ`)이 이 경로를 재사용하기 위한 것이다.
     *   에너지 식을 두 번 유도하는 대신 **같은 식을 관측 모드로** 부른다 —
     *   재유도는 이 파일이 이미 여러 번 겪은 실패 모드다 ("여기서 다시 유도하면
     *   분해가 총합과 갈라진다"). 대신 `accumulate` 를 놓치면 질의가 보고 에너지를
     *   바꾸므로, 열 모델을 켠 골든이 **비트 동일**한지로 그것을 잡는다.
     *
     *   ⚠ **트립와이어(P4-07 / P4-H4 / P4-G)는 건너뛰지 않는다.** 세 검사 모두
     *     실행 중 임의 시점에서 성립해야 하는 관계이므로, 표본 경로에서도 유효하고
     *     오히려 더 자주 확인된다.
     */
    void process_rank_energy(PowerStats& ps, Node* rank, bool accumulate = true) {
      // 종료 시점의 열린 구간을 닫는다
      enter_state(ps, ps.cur_power_state, m_clk);

      // [P4-07 DoD] 구간 합이 m_clk 와 맞는가 — REFab_end 누락 같은 순서 위반을
      //   기계적으로 잡는다. 이것이 없으면 첫 refresh 이후 배경이 조용히 0 이 된다.
      const Clk_t sum = ps.active_cycles + ps.idle_cycles + ps.refreshing_cycles
                      + ps.precharge_pd_cycles + ps.active_pd_cycles + ps.self_refresh_cycles;
      if (sum != m_clk) {
        throw ConfigurationError(
            "{} [P4-07]: rank {} power-state cycles sum to {} but the simulation ran {} "
            "cycles (active {} / idle {} / refreshing {} / pre-PD {} / act-PD {} / SR {}). "
            "A state was entered without a matching exit - most likely a refresh end event "
            "is missing, which would silently zero the background energy after the first "
            "refresh.",
            get_name(), ps.rank_id, (long long)sum, (long long)m_clk,
            (long long)ps.active_cycles, (long long)ps.idle_cycles,
            (long long)ps.refreshing_cycles, (long long)ps.precharge_pd_cycles,
            (long long)ps.active_pd_cycles, (long long)ps.self_refresh_cycles);
      }

      /*** [P4 교차검증 H4 -> P7-09] 트립와이어를 **좁힌다.**
       *
       * 원래: PD / SR 잔류가 조금이라도 있으면 throw. 사유는 "IDD2P/IDD3P/IDD6 이
       *   도달 불가여서 어떤 앵커·골든·불변식도 구속하지 않는다" 였다.
       *
       * **PD 두 항(IDD2P / IDD3P)은 P7-09 에서 검증됐다:**
       *   - 세 배경 요율이 **분리 관측 가능**해졌다 — `bg_rate_mW_IDD2P` = 5.415,
       *     `bg_rate_mW_IDD3P` = 17.58, `bg_rate_mW_IDD2N` = 32.22 mW (8533, dies=1).
       *     트립와이어가 적어 둔 세 수치와 일치한다.
       *   - `energy_nJ_background` 를 **에너지 식과 독립된 산술**로 완전히 재구성한다:
       *       (IDD3N x active + IDD2N x idle + IDD3P x actPD + IDD2P x prePD)
       *         x die_scale_background x tCK_ns / 1000
       *     V-10 `family_powerdown` 이 이 항등식을 상시 검사한다 (tol 1e-9).
       *   - PD 가 배경 에너지를 **줄이는 방향**임을 검사한다 (IDD3P < IDD3N).
       *
       * ⚠⚠ **self-refresh 는 여전히 미검증이므로 트립와이어를 남긴다.** 두 이유:
       *   (1) `IDD6(T)` 보간이 에너지에 반영된 적이 없다 — `>85 °C` 외삽 정책
       *       (`current.idd6_extrapolation` 의 세 끝점)이 한 번도 판정되지 않았다.
       *   (2) 더 중요한 것: **SR 중 refresh 상호작용을 모델링하지 않았다.** SR 에서는
       *       장치가 스스로 refresh 하고 컨트롤러는 REF 를 보내면 안 되는데, refresh
       *       매니저는 자기 일정을 계속 돌린다. 즉 SR 잔류가 생기면 refresh 가
       *       **이중 계상**된다.
       *   -> `RankPowerDown` 의 SR 진입은 기본 꺼짐이고, 켜면 경고하고, 잔류가 생기면
       *      여기서 거부한다. 세 겹이다.
       ******************************************************************/
      /********************************************************************
       * ⚠⚠ [감사 AUD-CODE-05] **E-DVFSC 는 refresh 타이밍도 다른데 그 값이 데이터에 없다.**
       *
       * [DS-SKX] Table 240 의 NOTE 5 행들이 E-DVFSC 판을 따로 준다:
       *     tRFCab   230 / 300 / 300 / 410 / 410 ns   (8/12/16/24/32 Gb)
       *     tRFCpb   130 / 150 / 150 / 205 / 205 ns
       *     tPBR2PBR 100 ns (전 밀도)
       *     tRFMab   230 / 300 / 300 / 410 / 410 ns
       *     tRFMpb   170 / 190 / 190 / 260 / 260 ns
       * `params/timing_refresh.csv` 는 이것을 **헤더 주석으로만** 갖고 행으로는 없다.
       * 그래서 refresh 를 켠 E-DVFSC 실행은 정상 표를 써서 tRFCab 을 210/230 = **91.3 %**,
       * tRFCpb 를 92.3 %, tPBR2PBR 을 90 % 로 **낙관 계상**한다.
       *
       * ⚠ **init 에서는 판정할 수 없다.** 처음에 `nREFI > 0` 으로 거부했는데 그것은
       *   **정책이 아니라 타이밍 값**이라 `RefreshManager: NoRefresh` 에서도 참이고,
       *   기존 골든 `lp5x_power_edvfsc` 가 즉시 깨졌다. 장치는 컨트롤러의 정책을 볼 수
       *   없다 — **실제 발행 횟수**를 보는 이 지점이 유일한 판정 위치다
       *   (P4-H4 self-refresh 트립와이어와 같은 형태).
       *
       * ⚠ 조용히 틀리게 두지 않는다. `lp5x_power_edvfsc` 가 `NoRefresh` 인 것은 결함이
       *   없다는 뜻이 아니라 **골든이 그 조합에 닿지 않는다**는 뜻이다 (오늘 IDD6 basis
       *   에서 겪은 것과 같은 형태). 데이터를 넣으려면 `timing_refresh.csv` 에
       *   `variant` 컬럼(voltage.csv 와 같은 방식)을 추가하고 위 값을 행으로 실을 것.
       *******************************************************************/
      // 술어는 **실제 refresh 구간이 생겼는가** 다 (`refreshing_cycles`). 횟수 카운터는
      //   `PowerStats` 에 없고, 어차피 "구간이 생겼다" 가 정확히 우리가 막으려는 조건이다.
      if (m_idd_set_edvfsc && !m_allow_edvfsc_refresh && ps.refreshing_cycles > 0) {
        throw ConfigurationError(
            "{} [AUD-CODE-05]: rank {} spent {} cycles in refresh while using the "
            "Enhanced DVFSC IDD preset. E-DVFSC has its OWN refresh timings and they are "
            "NOT in params/timing_refresh.csv - only in its header comment. This run used "
            "the non-E-DVFSC table and therefore understates refresh cost by 8.7 % "
            "(tRFCab 210 vs 230 ns), 7.7 % (tRFCpb 120 vs 130) and 10 % (tPBR2PBR 90 vs "
            "100). The E-DVFSC values are tRFCab 230/300/300/410/410, tRFCpb "
            "130/150/150/205/205, tPBR2PBR 100, tRFMab 230/300/300/410/410, tRFMpb "
            "170/190/190/260/260 ns for 8/12/16/24/32 Gb ([DS-SKX] Table 240 NOTE 5 rows). "
            "Either use RefreshManager: NoRefresh (what the lp5x_power_edvfsc golden does), "
            "or add a variant column to timing_refresh.csv and load those rows. "
            "current.allow_edvfsc_refresh_mismatch: true overrides this and makes every "
            "refresh figure from the run [EST].",
            get_name(), ps.rank_id,
            (long long)ps.refreshing_cycles);
      }

      if (ps.self_refresh_cycles) {
        throw ConfigurationError(
            "{} [P4-H4/P7-09]: rank {} spent {} cycles in self-refresh. The PD terms "
            "(IDD2P/IDD3P) were validated in P7-09 and are now allowed, but self-refresh "
            "is still refused for two reasons: (1) the IDD6(T) interpolation has never "
            "affected any energy output, so its >85 C extrapolation policy "
            "(current.idd6_extrapolation) is unjudged; (2) more importantly, the "
            "interaction between self-refresh and the refresh manager is NOT modelled - "
            "during self-refresh the DEVICE refreshes itself and the controller must not "
            "send REF, but the refresh manager keeps its own schedule, so refresh would be "
            "double-counted. Validate both before removing this.",
            get_name(), ps.rank_id, (long long)ps.self_refresh_cycles);
      }

      auto TS = [&](std::string_view t) { return (double)m_timing_vals(t); };
      auto CE = [&](const std::string& c) { return m_current_vals(c); };
      const double tCK_ns = m_timing_vals("tCK_ps") / 1000.0;

      const double n_ACT   = (double)ps.cmd_counters[m_cmds_counted("ACT")];
      const double n_PRE   = (double)ps.cmd_counters[m_cmds_counted("PRE")];
      const double n_RD    = (double)ps.cmd_counters[m_cmds_counted("RD")];
      const double n_WR    = (double)ps.cmd_counters[m_cmds_counted("WR")];
      const double n_REFpb = (double)ps.cmd_counters[m_cmds_counted("REFpb")];
      const double n_RFMpb = (double)ps.cmd_counters[m_cmds_counted("RFMpb")];
      const double n_REFpb_idle = (double)ps.cmd_counters[m_cmds_counted("REFpb_idle")];
      const double n_RFMpb_idle = (double)ps.cmd_counters[m_cmds_counted("RFMpb_idle")];

      // [LOW-G] n_ACT 와 n_PRE 는 **하나의 물리적 tRC 이벤트 양쪽**이다. 열린 채로
      //   끝난 bank 수만큼만 차이가 날 수 있다. 둘 중 하나만 잘못 세는 결함
      //   (ACT-2 중복, RD16A 의 auto-precharge 누락, PREA 보정 실패)은 전부 이
      //   관계를 깬다 — 사이클 합 불변식은 카운터를 보지 않으므로 못 잡는다.
      const int n_bank_total = m_organization.count[m_levels["bankgroup"]]
                             * m_organization.count[m_levels["bank"]];
      if (n_PRE > n_ACT || n_ACT - n_PRE > n_bank_total) {
        throw ConfigurationError(
            "{} [P4-G]: rank {} counted {} ACT but {} PRE. These are two ends of the same "
            "tRC event, so 0 <= n_ACT - n_PRE <= {} (banks left open at end of run) must "
            "hold. A violation means one of them is miscounted - check that ACT-1 (not "
            "ACT-2) drives the ACT counter, that RD16A/WR16A bump PRE for their "
            "auto-precharge, and that PREA adds one PRE per open bank.",
            get_name(), ps.rank_id, (long long)n_ACT, (long long)n_PRE, n_bank_total);
      }

      // 음수 차분은 0 으로 클램프하되 **은폐하지 않는다** (stat + warn).
      //   `what` 은 어느 (state,rail) 이 클램프됐는지 남기기 위한 것이다 — 클램프가
      //   여러 레일에서 발동하면 횟수만으로는 원인을 특정할 수 없다.
      auto delta_val = [&](double d, const std::string& hi, const std::string& lo) {
        if (d < 0) {
          if (accumulate) {
            s_neg_delta_clamped++;
            if (m_clamp_examples.size() < 8) m_clamp_examples.push_back(hi + " - " + lo);
          }
          return 0.0;
        }
        return d;
      };
      auto delta = [&](const std::string& hi, const std::string& lo) {
        return delta_val(CE(hi) - CE(lo), hi, lo);
      };

      double bg_total = 0, cmd_total = 0;
      for (int i = 0; i < m_voltages.size(); i++) {
        const std::string R(m_voltages(i));
        const double V = m_voltage_vals(i);

        // 배경(어레이·주변회로)은 die 마다 독립이므로 die 수에 비례한다.
        //   IDD3P/IDD2P/IDD6 항은 위 트립와이어가 보장하듯 현재 계수가 0 이다.
        const double bg =
              CE("IDD3N_" + R) * (double)ps.active_cycles
            + CE("IDD2N_" + R) * (double)ps.idle_cycles
            + CE("IDD3P_" + R) * (double)ps.active_pd_cycles
            + CE("IDD2P_" + R) * (double)ps.precharge_pd_cycles
            + CE("IDD6_"  + R) * (double)ps.self_refresh_cycles;

        // refresh 는 **모든 die** 를 새로 고쳐야 하므로 die 수에 비례한다.
        //   ⚠ `refreshing_cycles` 는 **REFab 과 RFMab 을 함께** 누적한다
        //   (`ref_ab` 람다가 둘 다에 등록돼 있다). 즉 stat 이름 `energy_nJ_refab` 은
        //   실제로는 "all-bank 유지보수(REF+RFM) 에너지" 다 — 이름과 내용이 다르다
        //   (P5 교차검증 P5-PWR-06). RFM 이 켜진 실행에서 그 stat 을 "refresh 에너지"
        //   로 읽으면 안 된다. `n_REFab_rank*` / `n_RFMab_rank*` 로 분리해 볼 것.
        //   ⚠ 이 항은 REFab 과 **RFMab 을 같은 진폭(IDD5)으로** 적분한다.
        //   RFMab 은 RFMManager 플러그인으로 **오늘 도달 가능**한데,
        //   `params/idd.csv` 에 RFM 전용 전류 행이 없어 IDD5 를 빌려 쓴다 —
        //   그 선택이 어떤 앵커·골든·불변식에도 걸리지 않는다 (3차 검증 F9).
        //   REFpb 쪽은 자기신고를 달았는데 여기는 없었다. 같은 형식으로 맞춘다.
        const double refab = CE("IDD5_" + R) * (double)ps.refreshing_cycles;

        // per-bank refresh 는 배경이 계속 도는 만큼 **차분**으로 얹는다.
        //   IDD5PB 는 tREFIpb **평균**이라 tRFCpb 창에 그대로 곱하면 안 된다.
        //   [M1] 전하 보존으로 버스트 진폭을 유도한다 — tREFI 당 REFpb 8회가
        //   REFab 1회와 같은 row 집합을 덮으므로
        //       8 x (I_pb - IDD2N) x tRFCpb == (IDD5 - IDD2N) x tRFCab
        //   즉 scale = tRFCab / (8 x tRFCpb) = 210/(8x120) = 0.21875.  [EST]
        //   (이전 구현의 `/8` 은 진폭을 tRFCpb 창에 걸면서 개수만 나눠 전하가 안 맞았다
        //    — 등가 row coverage 기준으로 REFab 초과에너지의 0.571배만 청구했다.)
        //   ⚠ 이 가정은 데이터시트로 **교차 확인된다**: 전하 보존이 성립하면
        //   IDD5PB(tREFIpb 창평균)와 IDD5AB(tREFI 창평균)가 대수적으로 **항등**이고,
        //   [REF] §3.1 은 실제로 두 값을 같게 적는다. (한때 그 등식을 "성립 불가" 로
        //   ERRATA E-9 에 올렸는데 틀렸다 — duty 가 큰 만큼 진폭이 작아 상쇄된다.)
        //   유도값 33.16 vs 표기 35 = +5.5% 가 이 추정의 불확실도 하한이다.
        //   IDD5PB 역산은 채택하지 않는다 — 관계식이 모순이어서가 아니라,
        //   역산이 tREFIpb/tRFCpb = 4.07 배로 증폭해 그 5.5% 를 +15.3% 로 키우기 때문이다.
        // ⚠ [B-1 교차검증 CD-1] 분모의 8 은 **랭크당 bank 수 / 쌍 크기**다
        //   (banks_per_rank / m_pair_size 회면 한 바퀴 — 16/2 = 8). 한때 8 을 상수로 박아 두어
        //   에너지 모델과 타이밍 모델이 쌍 크기를 **따로** 알고 있었다 —
        //   그래서 "둘이 일치하는가" 를 stat 으로 검사하려 했지만 그것은 자기 검사였다.
        //   지금은 같은 상수 `m_pair_size` 에서 유도하므로 **갈릴 수가 없다.**
        //   (16 bank / 2 = 8 이므로 수치는 종전과 동일하다.)
        const double pb_rounds = (double)banks_per_rank() / (double)m_pair_size;
        const double pb_scale = TS("nRFCab") / (pb_rounds * TS("nRFCpb"));
        const double idd5pb_burst = CE("IDD2N_" + R)
                                  + (CE("IDD5_" + R) - CE("IDD2N_" + R)) * pb_scale;
        //   ⚠ **기준선은 상태와 무관하게 IDD2N 이다.**
        //   진폭 유도가 IDD2N 기준이고(`idd5pb_burst = IDD2N + ...`), refresh 회로의
        //   증분 소비는 나머지 bank 가 active 인지 idle 인지에 의존하지 않는다.
        //   ACTIVE 구간에서는 배경이 이미 IDD3N 으로 계상되고 그 위에 refresh 증분이
        //   얹히는 것이므로, IDD3N 을 한 번 더 빼면 **이중 감산**이다.
        //
        //   이력 (P5 교차검증 R1): 원래 무조건 IDD3N 을 뺐다 -> 3차 검증에서
        //   "상태별 기준선" 으로 갈랐다 -> **그 active 분기가 여전히 틀렸다.**
        //   전하 보존으로 검산: AllBank 의 REFab 1회 초과분/8 = 3.2333 nJ.
        //     idle 분기(IDD2N 기준)  3.2478 nJ  (+0.45%)  <- 보존됨
        //     act  분기(IDD3N 기준)  2.0628 nJ  (-36.20%) <- 깨짐
        //   두 번 고치고도 틀렸던 이유: 검산을 하지 않고 "상태를 반영하면 더 정확하다"
        //   는 직관만 따랐다. 전하 보존 항등식이 판정 기준이었어야 한다.
        const double d_refpb = delta_val(idd5pb_burst - CE("IDD2N_" + R),
                                         "IDD5PBburst_" + R, "IDD2N_" + R);

        // [P4-11] **항별 분해.** 각 항을 따로 유지한다 — 합쳐 놓으면 후처리
        //   (P4-17 열 계산)와 논문 breakdown 그림이 에너지를 재유도해야 하고,
        //   그 재유도는 여기 식과 갈라질 수 있다.
        const double c_act   = delta("IDD0_"  + R, "IDD3N_" + R) * n_ACT * TS("nRAS");
        const double c_pre   = delta("IDD0_"  + R, "IDD2N_" + R) * n_PRE * TS("nRPpb");
        const double c_rd    = delta("IDD4R_" + R, "IDD3N_" + R) * n_RD  * TS("nBL_min");
        const double c_wr    = delta("IDD4W_" + R, "IDD3N_" + R) * n_WR  * TS("nBL_min");
        // [M2] RFMpb 는 tRFMpb 를 점유한다. REFpb 와 창을 합치면 RFM 오버헤드가
        //   29.7% 과소계상된다 (170ns vs 120ns). 진폭은 하나를 공유한다 —
        //   `params/idd.csv` 에 RFM 전용 전류 행이 없고 d_refpb 자체가 [EST] 라,
        //   별도 진폭이 필요하면 하드코딩이 아니라 CSV 를 경유해야 한다.
        //   ⚠ 이 항은 **refresh 계수 k_bg 로 곱한다** (접근 계수 k_cmd 가 아니다).
        //   refresh 는 die 전체 연산이므로 die 수에 비례한다 — 바로 위 REFab 이
        //   같은 이유로 e_bg 에 들어간다. 한때 k_cmd 로 곱했는데, byte_slice 해석에서
        //   k_cmd=1 이므로 SOCAMM 프리셋(dies=2)에서 REFpb 에너지를 2배 과소계상했다
        //   (P4 마무리 교차검증 §3-1). 오늘은 n_REFpb ≡ 0 이라 증명 가능한 no-op 이고,
        //   그래서 **지금 고치는 것이 가장 싸다** — P5 착지 후에는 재골든이 따른다.
        const double c_refpb = d_refpb * (n_REFpb * TS("nRFCpb")
                                        + n_RFMpb * TS("nRFMpb"));
        const double cmd = c_act + c_pre + c_rd + c_wr;

        // [§2-H] 이 항은 **오늘 도달 불가**다 — `refresh/` 에 PerBankRefresh 구현이 없고
        //   RFM 플러그인은 RFMab 만 보낸다. 그래서 변이시험에서 이 항을 통째로 삭제해도
        //   어떤 골든도 잡지 못한다 (9종 중 유일한 미검출). P5 에서 per-bank refresh 가
        //   착지하면 검증된 적 없는 [EST] 진폭이 **조용히** 에너지에 기여하기 시작한다.
        //   그때 소리를 내게 한다.
        // [§5.1-4] **stat 으로 승격한다.** 경고로만 두면 P5-01 의 스냅샷 갱신이
        //   그 문구를 골든에 구워 넣어 침묵시킨다 — 경고가 골든의 일부가 되는 순간
        //   경고이기를 그만둔다. stat 이면 값이 1 인 채로 고정되고, 그것을 0 으로
        //   되돌리려면 진짜로 검증해야 한다.
        if (accumulate)
          s_refpb_energy_unvalidated = (n_REFpb > 0 || n_RFMpb > 0) ? 1 : s_refpb_energy_unvalidated;
        const double n_RFMab = (double)ps.cmd_counters[m_cmds_counted("RFMab")];
        if (accumulate && n_RFMab > 0 && !s_rfmab_warned) {
          s_rfmab_warned = true;
          s_refab_amplitude_borrowed = 1;
          m_logger->warn(
              "{}: RFMab is being issued ({} commands) and its energy is integrated with the "
              "**IDD5 amplitude borrowed from REFab** over the tRFMab window. params/idd.csv "
              "has no RFM current row, so that borrow is [EST] and no anchor, golden, or "
              "invariant constrains it. RFM refreshes more rows than REF, so the true "
              "amplitude is probably higher. Do not report RFM energy without stating this.",
              get_name(), (long long)n_RFMab);
        }
        if (accumulate && (n_REFpb > 0 || n_RFMpb > 0) && !s_refpb_warned) {
          s_refpb_warned = true;
          m_logger->warn(
              "{}: per-bank refresh is now being issued (REFpb {} / RFMpb {}), which activates "
              "an energy term that has never been validated. The burst amplitude "
              "IDD5pb_burst = IDD2N + (IDD5-IDD2N) * tRFCab/(8*tRFCpb) is [EST]: no anchor, "
              "golden, or invariant constrained it while n_REFpb was structurally zero. "
              "Validate it against the IDD5PB window-blend identity before reporting "
              "per-bank refresh or RFM energy (see params/timing_refresh.csv).",
              get_name(), (long long)n_REFpb, (long long)n_RFMpb);
        }

        // [H3] die 계수는 **항마다 다르다.** 통째로 곱하면 x8 byte-slice 해석에서
        //   I/O 와 접근 에너지를 2배로 청구한다 — 두 x8 die 는 같은 16 DQ 를 **나눠**
        //   구동하므로 x16 IDD 표의 IDD4R/IDD4W 가 이미 버스 전체를 덮는다.
        //   해석은 코드가 아니라 `params/org.csv` 의 `die_arrangement` 가 정한다.
        //   배경·REFab·REFpb 는 k_bg, 접근(ACT/PRE/RD/WR)은 k_cmd.
        // [R-02] `k_cmd` 가 IDD preset 의 폭을 보고 확정됐는지 확인한다.
        //   byte_slice 는 preset 폭에 따라 갈리므로 set_organization() 시점의 값은
        //   **preset 을 보지 않은 값**이다. 확정 없이 여기 오면 조용히 틀린 에너지가
        //   나오고, 그것은 이 저장소가 다섯 번 겪은 읽기-순서 버그의 결과와 같다.
        if (!m_k_cmd_resolved) {
          throw ConfigurationError(
              "{} [R-02]: k_cmd was never resolved against the IDD preset's bus width. "
              "die_arrangement = byte_slice decides the access-energy coefficient from "
              "whether the IDD table is an x8 (per-die) or x16 (whole-bus) table, and that "
              "is only known after load_currents(). Reaching the energy integral with "
              "k_cmd unresolved means set_organization() ran but load_currents() did not - "
              "check the init() order (set_organization -> set_powers -> load_currents).",
              get_name());
        }
        const double e_bg  = V * (bg + refab + c_refpb) * m_k_bg  * tCK_ns / 1e3;   // nJ
        const double e_cmd = V *  cmd                   * m_k_cmd * tCK_ns / 1e3;
        if (accumulate) s_rail_energy[i] += e_bg + e_cmd;
        bg_total  += e_bg;
        cmd_total += e_cmd;

        // [P4-11] 항별 누적 (nJ). 계수는 위 e_bg / e_cmd 와 **같은 것**을 쓴다 —
        //   여기서 다시 유도하면 분해가 총합과 갈라진다.
        const double kb = V * m_k_bg  * tCK_ns / 1e3;
        const double kc = V * m_k_cmd * tCK_ns / 1e3;
        if (accumulate) {
          s_e_background += kb * bg;
          s_e_refab      += kb * refab;
          s_e_act        += kc * c_act;
          s_e_pre        += kc * c_pre;
          s_e_rd         += kc * c_rd;
          s_e_wr         += kc * c_wr;
          s_e_refpb      += kb * c_refpb;   // refresh 계수 (위 e_bg 와 동일)
        }
      }

      ps.total_background_energy = bg_total;
      ps.total_cmd_energy = cmd_total;
      ps.total_energy = bg_total + cmd_total;
      if (!accumulate) return;
      s_total_background_energy += bg_total;
      s_total_cmd_energy += cmd_total;
      s_total_energy += ps.total_energy;
    };

    /**********************************************************************
     * [P4-07] refresh / RFM 구간의 **종료 시각**을 예약한다.
     *
     * 왜 P4-08(전력 람다)보다 먼저인가:
     *   `Rank::REFab` 류의 람다는 REFRESHING 진입 시 idle 누적을 끊고 상태만 바꾼다.
     *   복귀는 오직 `*_end` 로만 일어나는데 그 커맨드가 없으면 랭크가 영원히
     *   REFRESHING 에 머물러 **첫 refresh 이후 배경 에너지가 0** 이 된다.
     *   100% read 앵커에서 배경은 IDD3N/IDD4R = 9% 뿐이라 결과가 "거의 맞게" 나온다 —
     *   가장 발견하기 어려운 형태의 오류다.
     *   DoD 로 `active+idle+refreshing+pd+sr == m_clk` assert 를 걸어 순서 위반을
     *   기계적으로 차단한다 (finalize 참조).
     *********************************************************************/
    /**********************************************************************
     * [PBR-1] REFpb / RFMpb 의 **bank 쌍 의미**를 타이밍에 반영한다.
     *
     * ## 무엇이 틀렸었나
     *
     * LPDDR5 의 per-bank refresh 는 bank 주소를 하나 받지만 **bank 두 개를 함께**
     * refresh 한다 (16-bank 모드에서 8회면 한 바퀴). 이 모델은 그 사실을
     * **에너지에는 반영하고 타이밍에는 반영하지 않았다**:
     *
     *     에너지  pb_scale = nRFCab / (8 x nRFCpb)     <- 분모의 8 = 16 bank / 2
     *     타이밍  nRFCpb 를 **주소 지정된 bank 하나에만** 건다
     *
     * `update_timing` 은 addr_vec 를 따라 내려가며 일치하는 자식만 target 으로
     * 삼으므로, 쌍 상대는 refresh 중에도 **ACT 를 받을 수 있었다.**
     *
     * ⚠ 크기를 정확히 적는다. **bank 가용성은 정확히 2배 과대평가**였다
     *   (블로킹되는 bank 가 2 개가 아니라 1 개). 런타임 비용은 **격리 A/B** 로 쟀다 —
     *   상대만 자기 자신으로 되돌린 빌드((P8) 변이)와 대조한다. refresh 발행 **비율**이
     *   보존되므로(895/466,391 vs 918/478,715 = 둘 다 1/521) 깨끗한 A/B 다:
     *       lp5x_perbank : 466,391 -> 478,715  = **+2.64 %**
     *       lp5x_raa_pb  : 444,953 -> 455,774  = **+2.43 %**
     *   차원 예측(16 bank 중 1 개가 nRFCpb 동안 더 막힘)은
     *       918 x 128 / (16 x 478,715) = 1.53 %   <- **하한**
     *   이고 실측이 그보다 크다. 차이는 2차 효과다 — 상대 bank 가 `check_ready`
     *   오버라이드에서 **REFpb 자신의 준비 상태까지 게이팅**한다.
     *
     *   ⚠⚠ 한때 "실측 +1.43 % (961 x 128 / (16 x 493,981) = 1.56 % 와 일치)" 라고
     *     적었는데 961/493,981 은 **중간 빌드**의 값이고 인도된 트리로 재현되지 않는다
     *     (교차검증 PAIR-04/DOC-05/NUM-18). 그 "일치" 는 두 실행을 섞은 것이었다.
     *   ⚠ **골든의 순변화(493,981 -> 478,715 = -3.09 %)는 쌍 타이밍의 비용이 아니다** —
     *     B-1 전체의 합이고 부호가 반대다. "2배" 도 성능 결론에 옮겨 적지 말 것.
     *
     * ## 왜 계층에 `bankpair` 를 넣지 않았나
     *
     * 넣으면 `t.sibling` 기구로 정확히 상대만 잡을 수 있다 (지금 bank 레벨의
     * sibling 은 같은 bankgroup 의 **셋 다**를 잡으므로 쓸 수 없다).
     * 그러나 **JEDEC LPDDR5 에는 bankpair 주소 필드가 없다** — 쌍은 bank 주소에서
     * 암묵적으로 결정된다. 레벨로 올리면 존재하지 않는 주소 비트를 발명하는 것이고,
     * 주소 매퍼 / org preset / 전력 모델의 bank 인덱싱이 전부 따라 움직인다.
     * 그래서 **상대 bank 노드에 같은 커맨드의 타이밍을 직접 적용**한다. 이것이
     * 스펙이 말하는 바 그대로다 — "이 커맨드는 저 bank 에도 일어났다".
     *
     * ⚠ 채널/랭크/bankgroup 레벨은 **다시 걸지 않는다.** 그 레벨은 이미 본
     *   `update_timing` 이 처리했고, 다시 부르면 `m_cmd_history` 가 두 번
     *   밀려 window > 1 인 제약(nFAW 류)이 조용히 망가진다.
     *
     * ⚠ bank 가 -1(미지정)이면 재귀가 이미 **모든** bank 를 target 으로 삼으므로
     *   여기서 할 일이 없다.
     *********************************************************************/
    void apply_pair_timing(int command, const AddrVec_t& addr_vec) {
      if (command != m_commands("REFpb") && command != m_commands("RFMpb")) return;

      const int bk_lv = m_levels["bank"], bg_lv = m_levels["bankgroup"];
      const int n_bg  = m_organization.count[bg_lv];
      const int n_bk  = m_organization.count[bk_lv];
      const int ch    = addr_vec[m_levels["channel"]];
      const int ra    = addr_vec[m_levels["rank"]];
      const int bg    = addr_vec[bg_lv];
      const int bk    = addr_vec[bk_lv];

      if (bk < 0) { s_refpb_bank_timing += (long)n_bg * n_bk; return; }  // 미지정 = 전체
      if (n_bk < m_pair_size) { s_refpb_bank_timing += 1; return; }
      if (ch < 0 || ra < 0 || n_bk < 2 || (n_bk % 2) != 0) {
        s_refpb_bank_timing += (bg < 0 ? n_bg : 1);
        return;
      }

      auto* rank_node = m_channels[ch]->m_child_nodes[ra];
      s_refpb_bank_timing++;                  // 주소가 가리키는 bank (본 경로)
      for (const auto& pa : pair_partner_addrs(command, addr_vec)) {
        rank_node->m_child_nodes[pa[bg_lv]]->m_child_nodes[pa[bk_lv]]
                 ->update_timing(command, pa, m_clk);
        s_refpb_pair_applied++;
        s_refpb_bank_timing++;                // 상대 1 개 적용
      }
      (void)n_bg; (void)bg;
    };

    /**********************************************************************
     * [B-1 교차검증 PBR-A1] refresh 예약을 **커맨드가 실제로 발행될 때** 푼다.
     *
     * ⚠ 매니저가 `priority_send` 직후에 풀고 있었다. 그런데 예약이 보호해야 하는
     *   구간은 정확히 **큐에 들어간 뒤 발행되기까지**다 (그 사이 tRP 를 기다리는
     *   동안 스케줄러가 쌍 bank 를 다시 연다). 즉 예약이 자기가 존재하는 이유가
     *   되는 구간을 하나도 덮지 못했다.
     *   실측(`priority_blocks_channel: false`): 861 요청 중 685 만 발행,
     *   우선순위 버퍼 평균 245.8 -> 발행 시점 해제로 바꾸면 **867/867, 평균 0.09**.
     *
     * ⚠ 해제를 여기(장치)에 두는 이유: 매니저가 잊을 수 없다. 예약을 영원히 들고
     *   있으면 그 쌍의 ACT 가 영구 차단되므로 해제 누락은 곧 데드락이다.
     *********************************************************************/
    void release_pair_reservation(int command, const AddrVec_t& addr_vec) {
      if (m_reserved_until.empty()) return;
      const bool is_pb = (command == m_commands("REFpb") || command == m_commands("RFMpb"));
      const bool is_ab = (command == m_commands("REFab") || command == m_commands("RFMab"));
      if (!is_pb && !is_ab) return;
      const int ch = addr_vec[m_levels["channel"]], ra = addr_vec[m_levels["rank"]];
      if (ch < 0 || ra < 0) return;
      const int n_bk = m_organization.count[m_levels["bank"]];
      // [P5-12] all-bank 유지보수는 **랭크 전체**를 예약하므로 전체를 푼다.
      //   per-bank 는 그룹만. 주소의 bank 가 -1 이어도 같은 경로로 처리된다.
      const int bg = is_ab ? -1 : addr_vec[m_levels["bankgroup"]];
      const int bk = is_ab ? -1 : addr_vec[m_levels["bank"]];

      // ⚠ **쌍을 주소에서 직접 계산한다.** 한때 `pair_partner_addrs` 를 불러 그
      //   반환값을 해제했는데, 그러면 해제가 **그 함수의 정확성에 의존**한다.
      //   변이 (P8) 로 그 함수가 자기 자신을 반환하게 되자 짝 bank 가 영구 예약으로
      //   남아 시뮬레이터가 무한 정지했다. 해제 경로는 다른 함수에 의존해서는 안 된다.
      const int lo = (bk < 0) ? 0 : (bk - bk % m_pair_size);
      const int hi = (bk < 0) ? n_bk : (lo + m_pair_size);
      const int bg_lo = (bg < 0) ? 0 : bg;
      const int bg_hi = (bg < 0) ? m_organization.count[m_levels["bankgroup"]] : bg + 1;
      for (int g = bg_lo; g < bg_hi; g++)
        for (int b = lo; b < hi && b < n_bk; b++)
          m_reserved_until[reserve_index(ch, ra, g, b)] = 0;
    };

    /** [P7-09] 랭크 프로토콜 상태 색인. `IDRAM::m_rank_power_state` 와 **같은 식**이어야
     *  한다 — 정책 플러그인도 이 식으로 읽는다 (`ch * n_ra + ra`). */
    size_t rank_index(int ch, int ra) const {
      return (size_t)ch * m_organization.count[m_levels["rank"]] + ra;
    }

    /** 예약 테이블 평탄화 — [ch][rank][flat bank]. ⚠ 매니저의 res_key() 와 **같은 식**이어야
     *  한다. 어긋나면 notify 가 범위 밖 인덱스로 throw 한다 (조용히 무시하지 않는다). */
    size_t reserve_index(int ch, int ra, int bg, int bk) const {
      return ((size_t)ch * m_organization.count[m_levels["rank"]] + ra) * banks_per_rank()
           + (size_t)bg * m_organization.count[m_levels["bank"]] + bk;
    }

    /**
     * @brief  per-bank 유지보수 커맨드가 **함께 다루는 나머지 bank** 들의 주소.
     *         쌍 연산이 아니거나 그룹 크기가 1 이면 빈 목록.
     *
     * ⚠ `bk ^ 1` 을 쓰지 않는다. 그것은 쌍 크기 2 전용이라 `static_assert` 로 묶어야
     *   했고, 그 assert 가 **변이 (P11)(m_pair_size = 1)을 컴파일 불가로 만들었다** —
     *   변이 하네스는 빌드 실패를 "패턴 부패" 로 분류해 즉시 실패시키므로, 검출력
     *   시험 자체가 못 돌았다 (B-1 교차검증 HC-02).
     *   일반식으로 쓰면 assert 가 불필요하고, `m_pair_size = 1` 은 **정상 컴파일되면서
     *   쌍 타이밍을 실제로 무력화**한다 — 그것이 그 변이가 재려던 것이다.
     *
     * ⚠ 그룹의 시작은 `bk - bk % m_pair_size` 다. flat = bg*n_bk + bk 이고 n_bk 가
     *   m_pair_size 의 배수이므로 그룹은 항상 같은 bankgroup 안에 있다 (그 전제는
     *   위 org 검사가 지킨다).
     */
    std::vector<AddrVec_t> pair_partner_addrs(int command, const AddrVec_t& a) const {
      std::vector<AddrVec_t> out;
      if (m_pair_size < 2) return out;
      if (command != m_commands("REFpb") && command != m_commands("RFMpb")) return out;
      const int bk_lv = m_levels["bank"], bg_lv = m_levels["bankgroup"];
      const int n_bg = m_organization.count[bg_lv], n_bk = m_organization.count[bk_lv];
      const int bk = a[bk_lv];
      if (bk < 0 || n_bk < m_pair_size || (n_bk % m_pair_size) != 0) return out;
      const int base = bk - bk % m_pair_size;
      const int bg = a[bg_lv];
      AddrVec_t pa = a;
      for (int g = (bg < 0 ? 0 : bg); g < (bg < 0 ? n_bg : bg + 1); g++) {
        for (int b = base; b < base + m_pair_size && b < n_bk; b++) {
          if (b == bk) continue;            // 자기 자신은 본 경로가 이미 처리했다
          pa[bg_lv] = g;
          pa[bk_lv] = b;
          out.push_back(pa);
        }
      }
      return out;
    }

    void check_future_action(int command, const AddrVec_t& addr_vec) {
      switch (command) {
        case m_commands("REFab"):
          m_future_actions.push_back({command, addr_vec, m_clk + m_timing_vals("nRFCab") - 1});
          break;
        case m_commands("REFpb"):
          m_future_actions.push_back({command, addr_vec, m_clk + m_timing_vals("nRFCpb") - 1});
          break;
        case m_commands("RFMab"):
          m_future_actions.push_back({command, addr_vec, m_clk + m_timing_vals("nRFMab") - 1});
          break;
        case m_commands("RFMpb"):
          m_future_actions.push_back({command, addr_vec, m_clk + m_timing_vals("nRFMpb") - 1});
          break;
        default:
          break;
      }
    };

    void handle_future_action(int command, const AddrVec_t& addr_vec) {
      const int channel_id = addr_vec[m_levels["channel"]];
      int end_cmd = -1;
      switch (command) {
        case m_commands("REFab"): end_cmd = m_commands("REFab_end"); break;
        case m_commands("REFpb"): end_cmd = m_commands("REFpb_end"); break;
        case m_commands("RFMab"): end_cmd = m_commands("RFMab_end"); break;
        case m_commands("RFMpb"): end_cmd = m_commands("RFMpb_end"); break;
        default: return;
      }
      m_channels[channel_id]->update_powers(end_cmd, addr_vec, m_clk);
      m_channels[channel_id]->update_states(end_cmd, addr_vec, m_clk);
    };

    int get_preq_command(int command, const AddrVec_t& addr_vec) override {
      int channel_id = addr_vec[m_levels["channel"]];
      return m_channels[channel_id]->get_preq_command(command, addr_vec, m_clk);
    };

    bool check_rowbuffer_hit(int command, const AddrVec_t& addr_vec) override {
      int channel_id = addr_vec[m_levels["channel"]];
      return m_channels[channel_id]->check_rowbuffer_hit(command, addr_vec, m_clk);
    };
    
    /**********************************************************************
     * [PBR-1] REFpb/RFMpb 는 **쌍 상대의 준비 상태도** 봐야 한다.
     *   `check_ready` 는 addr_vec 를 따라 대상 bank 로만 내려가므로, bank 레벨의
     *   `PRE -> REFpb (nRPpb)` 가 상대 bank 의 precharge 에는 걸리지 않는다.
     *   `apply_pair_timing` 이 쓰기 쪽을 대칭으로 만들었으니 읽기 쪽도 맞춘다.
     *********************************************************************/
    /**********************************************************************
     * [PBR-2] **refresh 예약** — 컨트롤러 정책을 readiness 로 표현한다.
     *
     * ## 왜 필요했나
     *
     * refresh 매니저가 쌍을 닫고 REFpb 를 우선순위 큐에 넣어도, 그것이 실제로
     * 발행되기까지 tRP(=20 CK) 가 남는다. 그 사이 스케줄러는 **그 bank 를 다시
     * 연다** — 16 bank 중 2 개가 대상이고 ACT 가 6.3 사이클마다 나오므로
     * 거의 확실히 열린다. 그러면 preq 가 다시 precharge 를 요구하고, 짝을 지목할
     * 수단이 없어 **PREA** 로 간다.
     *
     * ⚠⚠ 이 자리에 "PREA 폴백 862 / REFpb 917 = 94 % 이므로 per-bank 가 사실상
     *   all-bank 다" 라고 적었는데 **오독이었다** (교차검증 DOC-04). 862 는
     *   `refpb_prea_preq_evals` — **preq 평가 수**이고 (BankPairCloser 의 상태 탐침까지
     *   섞여 있었다), 그 실행에서 **실제로 발행된 PREA 는 0 이다**. 같은 파일 :188-193 이
     *   이미 그 혼동을 경고하는데 여기서 반복했다.
     *
     * 예약 기구의 실제 사유는 다음이다:
     *   `priority_blocks_channel: true`(upstream 기본)에서는 우선순위 버퍼 head 가
     *   미준비면 채널 전체가 멈추므로 아무도 bank 를 다시 열 수 없다 — 예약은 0 사이클
     *   발동한다. 그러나 그 정지가 per-bank 에 하드웨어에 없는 페널티를 물리므로
     *   (실측 33,512 cyc = 7.0 %) P5-12 는 그것을 끄는 방향이고, **끄는 순간 예약이
     *   유일한 보호 장치가 된다.** `priority_blocks_channel: false` 실측
     *   (골든 `lp5x_perbank_noblock`):
     *       refpb_reserve_blocked_cycles 16,146   예약이 ACT 를 막은 사이클
     *       refpb_issued 867 == n_REFpb 867       굶김 없음 (고치기 전 861/685)
     *   ⚠ 26,803 이라고 적었던 것은 **예약 해제를 발행 시점으로 옮기기 전**의 값이다
     *     (교차검증 NUM-05).
     *
     * ## 왜 여기에 넣나
     *
     * 막아야 할 주체는 **스케줄러**인데 Ramulator 의 플러그인/행정책 훅은
     * 이미 선택된 요청을 거부할 수 없다 (`update(request_found, it)` 뒤에
     * 컨트롤러가 곧바로 발행한다). 스케줄러가 요청을 고르는 유일한 필터가
     * `check_ready` 다. 그래서 예약을 readiness 로 표현한다.
     *
     * ⚠ 이것은 **디바이스 제약이 아니라 컨트롤러 정책**이다. 장치 모델에 있는
     *   이유는 프레임워크에 다른 지렛대가 없기 때문이고, 예약을 거는 것은
     *   전적으로 refresh 매니저다 (아무도 notify 하지 않으면 완전히 비활성).
     *
     * ⚠ ACT-1 만 막는다. ACT-2 를 막으면 이미 Pre-Opened 인 bank 가 영원히
     *   중간 상태에 갇힌다. PRE 는 당연히 막지 않는다 — 그것이 목적이다.
     *********************************************************************/
    void notify(std::string_view key, uint64_t value) override {
      /*** [P7-04] 열 되먹임 — **MR4 refresh 배수를 런타임에 바꾼다** ***********
       *
       * `value` 는 **밀리 단위 배수**다 (2000 = 2.0x). `notify` 가 uint64_t 만
       * 받으므로 그렇게 인코딩한다.
       *
       * ⚠ **온도 임계는 여기 없다.** 장치는 배수만 받는다 — "85 °C 에서 2배" 는
       *   스펙 조항이 아니고(ERRATA E-7) 실제 기전은 MR4 OP[4:0] 이며 임계·배수
       *   매핑은 **컨트롤러 정책**이다. 그 정책은 `thermal_model.cpp` 에 있다.
       *
       * ⚠ **세대 카운터를 올려야 한다.** refresh 매니저가 nREFI 를 setup 에서
       *   캐시하므로, 올리지 않으면 이 갱신이 조용히 무시된다.
       ***********************************************************************/
      if (key == "refresh_multiplier") {
        const double mult = (double)value / 1000.0;
        if (mult <= 0.0) {
          throw ConfigurationError(
              "LPDDR5X::notify(\"refresh_multiplier\"): multiplier {} (raw {}) must be "
              "positive; zero would make nREFI diverge.", mult, value);
        }
        if (mult == m_refresh_rate_multiplier) return;      // 변화 없음
        m_refresh_rate_multiplier = mult;
        const double tCK_ps = (double)m_timing_vals("tCK_ps");
        m_timing_vals("nREFI")   = JEDEC_rounding(m_tREFI_ns_base   / mult, tCK_ps);
        m_timing_vals("nREFIpb") = JEDEC_rounding(m_tREFIpb_ns_base / mult, tCK_ps);
        s_refresh_rate_multiplier = mult;
        s_refresh_mult_changes++;
        m_timing_generation++;
        return;
      }
      /*** [P5-07] RAAMMT hard block — refresh 예약과 별 테이블 ****************
       * `value` 는 refresh 예약과 **같은 평탄화**를 쓴다 ([ch][rank][flat bank]).
       ***********************************************************************/
      if (key == "raa_block" || key == "raa_unblock") {
        if (m_raa_block_since.empty()) {
          const int n_ch = m_organization.count[m_levels["channel"]];
          const int n_ra = m_organization.count[m_levels["rank"]];
          m_raa_block_since.assign((size_t)n_ch * n_ra * banks_per_rank(), 0);
          // 워치독: nREFI 의 64 배. 정상 차단은 다음 RFM 까지(수십~수백 CK)다.
          m_raa_block_watchdog = std::max<Clk_t>(1, m_timing_vals("nREFI")) * 64;
        }
        if (value >= m_raa_block_since.size()) {
          throw ConfigurationError(
              "LPDDR5X::notify(\"{}\"): index {} is out of range (size {}). The RAA "
              "manager and the device disagree on the [ch][rank][flat bank] flattening. "
              "A silently ignored block means RAAMMT is not enforced at all.",
              std::string(key), value, m_raa_block_since.size());
        }
        if (key == "raa_block") {
          if (m_raa_block_since[value] == 0) {
            m_raa_block_since[value] = m_clk == 0 ? 1 : m_clk;   // 0 은 "미차단" 표식
            s_raa_block_engaged++;
          }
          m_any_raa_blocked = true;
        } else {
          m_raa_block_since[value] = 0;
          m_any_raa_blocked = false;
          for (Clk_t v : m_raa_block_since) if (v) { m_any_raa_blocked = true; break; }
        }
        return;
      }
      const bool set = (key == "refresh_reserve");
      if (!set && key != "refresh_release") return;
      if (m_reserved_until.empty()) {
        const int n_ch = m_organization.count[m_levels["channel"]];
        const int n_ra = m_organization.count[m_levels["rank"]];
        m_reserved_until.assign((size_t)n_ch * n_ra * banks_per_rank(), 0);
        // TTL = nREFI. 정상 체류는 20 CK 남짓이므로 200 배 이상의 여유다.
        m_reserve_ttl = std::max<Clk_t>(1, m_timing_vals("nREFI"));
      }
      // ⚠ 인덱스가 범위를 벗어나면 **조용히 무시하지 않는다.** 매니저와 장치가 서로
      //   다른 평탄화 식을 쓰면 예약이 걸리지 않는데 아무도 모른다.
      if (value >= m_reserved_until.size()) {
        throw ConfigurationError(
            "LPDDR5X::notify(\"{}\"): reservation index {} is out of range (size {}). "
            "The refresh manager and the device disagree on the [ch][rank][flat bank] "
            "flattening. A silently ignored reservation removes the only protection the "
            "per-bank maintenance path has when priority_blocks_channel is false.",
            std::string(key), value, m_reserved_until.size());
      }
      if (set) {
        m_reserved_until[value] = m_clk + m_reserve_ttl;
        m_any_reserved_until = std::max(m_any_reserved_until, m_reserved_until[value]);
      } else {
        m_reserved_until[value] = 0;
      }
    };

    int banks_per_rank() const {
      return m_organization.count[m_levels["bankgroup"]]
           * m_organization.count[m_levels["bank"]];
    }

    bool check_ready(int command, const AddrVec_t& addr_vec) override {
      const int channel_id = addr_vec[m_levels["channel"]];
      if (m_clk < m_any_reserved_until && command == m_commands("ACT-1")) {
        const int ra = addr_vec[m_levels["rank"]];
        const int bg = addr_vec[m_levels["bankgroup"]];
        const int bk = addr_vec[m_levels["bank"]];
        if (ra >= 0 && bg >= 0 && bk >= 0) {
          const size_t i = reserve_index(channel_id, ra, bg, bk);
          if (i < m_reserved_until.size() && m_clk < m_reserved_until[i]) {
            if (m_last_reserve_block != m_clk) {
              m_last_reserve_block = m_clk;
              s_reserve_blocked_cycles++;
            }
            return false;
          }
        }
      }
      /*** [P5-07] **RAAMMT hard block.** ACT-1 만 막는다 — ACT-2 를 막으면 이미
       * Pre-Opened 인 bank 가 중간 상태에 갇힌다 (refresh 예약과 같은 이유).
       ***********************************************************************/
      if (m_any_raa_blocked && command == m_commands("ACT-1")) {
        const int ra = addr_vec[m_levels["rank"]];
        const int bg = addr_vec[m_levels["bankgroup"]];
        const int bk = addr_vec[m_levels["bank"]];
        if (ra >= 0 && bg >= 0 && bk >= 0) {
          const size_t i = reserve_index(channel_id, ra, bg, bk);
          if (i < m_raa_block_since.size() && m_raa_block_since[i] != 0) {
            // ⚠ 워치독. 해제를 놓치면 ACT 가 영구히 막혀 **livelock** 이 된다 —
            //   이 저장소가 24시간 겪은 실패 모드다. 소리로 바꾼다.
            if (m_clk - m_raa_block_since[i] > m_raa_block_watchdog) {
              throw ConfigurationError(
                  "{} [P5-07]: bank (rank {} / bg {} / bank {}) has been ACT-blocked by the "
                  "RAAMMT hard block for {} cycles (watchdog {} = 64 x nREFI). The RAA "
                  "manager reserved it and never released it, so ACT is permanently blocked "
                  "on that bank - a livelock, not a stall. Check that every raa_block has a "
                  "matching raa_unblock after the RFM decrement.",
                  get_name(), ra, bg, bk,
                  (long long)(m_clk - m_raa_block_since[i]),
                  (long long)m_raa_block_watchdog);
            }
            if (m_last_raa_block != m_clk) {
              m_last_raa_block = m_clk;
              s_raa_block_cycles++;
            }
            return false;
          }
        }
      }
      if (!m_channels[channel_id]->check_ready(command, addr_vec, m_clk)) return false;
      for (const auto& pa : pair_partner_addrs(command, addr_vec)) {
        if (!m_channels[channel_id]->check_ready(command, pa, m_clk)) return false;
      }
      return true;
    };

    /**
     * @brief  [P7-01] 누적 랭크 에너지의 **비파괴 표본** (nJ). 계약은 dram.h 참조.
     *
     * `PowerStats` 사본을 만들어 `process_rank_energy(..., accumulate=false)` 로
     * 계산한다. 사본이므로 열린 구간을 `m_clk` 에서 **가상으로 닫아도** 원본의
     * `*_start_cycle` 이 상하지 않는다 — 그것이 이 방식의 요점이다.
     *
     * ⚠ 전력 모델이 꺼져 있으면 -1 이다. `m_power_stats` 가 채워지지 않으므로
     *   0 을 반환하면 열 모델이 "전력 0" 을 정상값으로 받아 T_j = T_ambient 를
     *   조용히 내놓는다 — 그것은 결과가 아니라 침묵이다.
     */
    double sample_rank_energy_nJ(int channel_id, int rank_id) override {
      if (!m_drampower_enable) return -1.0;
      const int n_ch = m_organization.count[m_levels["channel"]];
      const int n_ra = m_organization.count[m_levels["rank"]];
      if (channel_id < 0 || channel_id >= n_ch || rank_id < 0 || rank_id >= n_ra)
        return -1.0;
      PowerStats snap = m_power_stats[channel_id * n_ra + rank_id];   // 사본
      process_rank_energy(snap, nullptr, /*accumulate=*/false);
      return snap.total_energy;
    }

    // [P5-10] Table 239 조회 키. **rate 배수**를 낸다 (MR4 의 interval 배수가 아니다).
    double query_refresh_rate_multiplier() override { return m_refresh_rate_multiplier; }

    int query_bank_state(const AddrVec_t& addr_vec) override {
      const int ch = addr_vec[m_levels["channel"]], ra = addr_vec[m_levels["rank"]];
      const int bg = addr_vec[m_levels["bankgroup"]], bk = addr_vec[m_levels["bank"]];
      if (ch < 0 || ra < 0 || bg < 0 || bk < 0) return -1;
      auto* n = m_channels[ch]->m_child_nodes[ra]->m_child_nodes[bg]->m_child_nodes[bk];
      if (n->m_state == m_states["Pre-Opened"]) return 1;
      if (n->m_state == m_states["Opened"])     return 2;
      return 0;
    };

    bool check_node_open(int command, const AddrVec_t& addr_vec) override {
      int channel_id = addr_vec[m_levels["channel"]];
      return m_channels[channel_id]->check_node_open(command, addr_vec, m_clk);
    };

  private:
    void set_organization() {
      if (!m_logger) m_logger = Logging::create_logger("LPDDR5X");
      // Channel width — [P1-08/D5] LPDDR5X 채널은 x16. 기본값 32 -> 16.
      // check_invariants() 의 I5 가 channel_width == dq 를 강제한다.
      m_channel_width = param_group("org").param<int>("channel_width").default_val(16);

      // Organization
      m_organization.count.resize(m_levels.size(), -1);

      // Load organization preset if provided
      if (auto preset_name = param_group("org").param<std::string>("preset").optional()) {
        m_org_preset_name = *preset_name;      // dies_per_rank 조회에 재사용 (재등록 방지)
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

      /********************************************************************
       * [ORG-02] **비2진 row 수를 거부한다.**
       *
       * Ramulator 의 주소 매퍼는 각 레벨에 `calc_log2(count)` 비트를 할당한다
       * (linear_mappers.cpp:31). 2의 거듭제곱이 아니면 **내림**되어 조용히 잘린다:
       *     row 49,152 (12 Gb) -> 15 bit -> 32,768 만 주소화 (33.3% 손실)
       *     row 98,304 (24 Gb) -> 16 bit -> 65,536 만 주소화 (33.3% 손실)
       * density sanity check 는 선언값끼리만 대조하므로 이를 통과시키고,
       * I6 도 마찬가지다. 결과적으로 "12 Gb refresh 타이밍 + 8 Gb 주소공간" 이라는
       * **어느 실제 부품과도 대응하지 않는 잡종**이 조용히 만들어진다.
       *
       * JEDEC 은 12/24 Gb 를 R[15:0] with "R14 = 0 when R15 = 1" 같은 **주소 구멍**으로
       * 표현하는데, 이는 이진 매퍼로 표현할 수 없다. 잘라 쓰거나 늘려 쓰는 것 둘 다
       * 틀리므로 **거부하는 것이 정직하다.**
       *******************************************************************/
      // [ORG-01] dies_per_rank — **회계 전용**. 매퍼/I5 에 반영 금지 (D5 재발).
      m_dies_per_rank = 1;
      if (!m_org_preset_name.empty()) {
        auto it = dies_per_rank_presets.find(m_org_preset_name);
        if (it != dies_per_rank_presets.end()) m_dies_per_rank = it->second;
      }
      if (auto d = param_group("org").param<int>("dies_per_rank").optional()) {
        m_dies_per_rank = *d;
      }

      // [H3] die 배치 해석 -> 항별 곱셈 계수. 코드가 아니라 **데이터**가 정한다.
      //   교차검증에서 통째 곱셈이 I/O·접근 에너지를 die 수만큼 과대계상한다는 것이
      //   확인됐다 (dies=2 에서 pJ/bit 3.596 -> 7.192, 커맨드 수·주소가능 용량은 불변).
      // [D10] 기본값은 **monolithic** 이다. 한때 byte_slice 였는데, 그것은
      //   dies>1 에서 배경을 die 수만큼 곱하는 해석이라 **가장 큰 에너지 효과를 갖는
      //   해석이 침묵의 기본값**이었다. 프리셋을 못 찾으면 dies 도 1 이므로 안전하다.
      m_die_arrangement = "monolithic";
      if (!m_org_preset_name.empty()) {
        auto it = die_arrangement_presets.find(m_org_preset_name);
        if (it != die_arrangement_presets.end()) m_die_arrangement = it->second;
      }
      if (auto a = param_group("org").param<std::string>("die_arrangement").optional()) {
        m_die_arrangement = *a;
      }
      if (m_die_arrangement == "monolithic") {
        // [D10] 단일 die — 슬라이싱이라는 개념 자체가 없다. dies_per_rank 는 1 이어야 한다.
        //   한때 모든 프리셋이 `byte_slice` 였다. dies=1 에서는 수치가 같아 무해했지만,
        //   **가장 큰 에너지 효과를 갖는 해석이 침묵의 기본값**이라는 것이 문제였다.
        if (m_dies_per_rank != 1) {
          throw ConfigurationError(
              "{}: org.die_arrangement = monolithic with dies_per_rank = {}. A monolithic "
              "die is one die; if there are more, say how they share the bus "
              "(byte_slice | separate_channel).", get_name(), m_dies_per_rank);
        }
        m_k_bg = m_k_cmd = 1.0;
        m_k_cmd_resolved = true;   // 폭과 무관 (R-02)
      } else if (m_die_arrangement == "byte_slice") {
        if (m_dies_per_rank == 1) {
          throw ConfigurationError(
              "{}: org.die_arrangement = byte_slice with dies_per_rank = 1. A single die "
              "is not byte-sliced - it drives the whole bus. Use monolithic, so that the "
              "interpretation with the largest energy effect is never a silent default.",
              get_name());
        }
        // x8 die 여러 개가 하나의 x16 채널을 나눠 구동한다. 배경·refresh 는 die 마다
        // 독립이므로 k_bg = dies 다. 그것은 IDD 표의 폭과 무관하게 성립한다.
        m_k_bg  = (double)m_dies_per_rank;
        // 🔴 [R-02] **`k_cmd` 는 여기서 정할 수 없다.** IDD preset 의 폭(x8 / x16)에
        //   따라 갈리는데, 그 preset 은 `load_currents()` 에서 읽히고 그것은
        //   `set_organization()`(여기) **뒤**다 (init: set_organization -> set_powers ->
        //   load_currents). 여기서 정하면 preset 을 보지 않은 값이 굳는다.
        //   ⚠ 이 저장소가 같은 읽기-순서 버그를 **다섯 번** 겪었다 (MR4 파라미터,
        //     I7-PD 배치, m_blocked 초기화, IDD6 basis, 그리고 이 자리).
        //   -> 임시로 1.0 을 두고 `load_currents()` 에서 **폭을 보고 확정**한다.
        //      확정 여부는 `m_k_cmd_resolved` 가 지킨다 (미확정으로 에너지 적분에
        //      들어가면 던진다).
        m_k_cmd = 1.0;
        m_k_cmd_resolved = false;
      } else if (m_die_arrangement == "separate_channel") {
        // die 마다 독립 채널 — Ramulator 의 channel 축이 이미 표현한다.
        m_k_bg  = 1.0;
        m_k_cmd = 1.0;
        m_k_cmd_resolved = true;   // 폭과 무관 (R-02)
      } else if (m_die_arrangement == "lockstep") {
        // 두 die 가 x16 씩 **병렬 구동**하는 배치. 모든 항이 die 수에 비례한다.
        //
        // ⚠ 그러려면 `org.dq` 도 die 수만큼 커야 한다 — 그런데 그 구성은 density
        //   검사(bg x ba x ro x co x dq >> 20 == density)가 거부한다. 즉 **실행 가능한
        //   lockstep 은 x16 버스에 접근 에너지만 2배가 된 상태**이고, 그것은 H3 가
        //   없애려던 바로 그 과대계상이다 (실측: pJ/bit 3.5959 -> 7.1919, 무경고).
        //   골든으로 고정하면 물리적으로 틀린 상태를 고정하게 되므로 **거부**한다.
        if (m_dies_per_rank > 1) {
          throw ConfigurationError(
              "{}: org.die_arrangement = lockstep with dies_per_rank = {} is not "
              "representable. Lockstep means each die drives its own x{} slice in "
              "parallel, so the rank's data width would be {} - but org.dq is {} and the "
              "density check (bg x ba x row x col x dq) pins it there. What you would "
              "actually get is a x{} bus with access energy multiplied by {}, which is "
              "exactly the over-counting the per-term die coefficients exist to prevent. "
              "Use byte_slice (x8 slices sharing one x16 bus; the x16 IDD table already "
              "covers the whole bus) or separate_channel (model each die as its own "
              "channel on the channel axis).",
              get_name(), m_dies_per_rank, m_organization.dq,
              m_organization.dq * m_dies_per_rank, m_organization.dq,
              m_organization.dq, m_dies_per_rank);
        }
        m_k_bg  = (double)m_dies_per_rank;
        m_k_cmd = (double)m_dies_per_rank;
        m_k_cmd_resolved = true;   // dies>1 은 위에서 거부되므로 항상 1.0 (R-02)
      } else {
        throw ConfigurationError(
            "{}: unknown org.die_arrangement \"{}\". Expected monolithic | byte_slice | "
            "separate_channel | lockstep. This value decides whether the x16 IDD table already covers the whole "
            "bus (byte_slice) or must be multiplied by the die count (lockstep) - the two "
            "readings differ by 84 % of the reported power, so it must be stated, not guessed.",
            get_name(), m_die_arrangement);
      }
      if (m_dies_per_rank > 1 && m_die_arrangement == "byte_slice") {
        // [ERRATA E-15] 이 경고문은 한때 "no x8-slice IDD table is published" 라고
        //   **전칭으로 단언**했다. 그것이 거짓이다 — Y5BP Rev G (Table 11/12) ·
        //   Y4BM Rev D · Y52N Rev G (Table 12~14) 가 x8 컬럼을 준다. 참인 것은
        //   "이 preset(Y52Q 8 Gb)에는 없다" 뿐이었고, 그 전칭 단언이 **가진 데이터를
        //   못 쓰게 막았다.** 실측은 access 도 x1 이 아니라고 말한다.
        m_logger->warn(
            "{}: dies_per_rank = {} with die_arrangement = byte_slice. Background and refresh "
            "energy scale x{}, but access energy (IDD0/IDD4R/IDD4W) is currently NOT scaled - "
            "the model treats the x16 IDD table as already covering the full bus that the {} "
            "x8 slices share. ** THAT SPLIT IS WRONG (ERRATA E-15) ** and is kept only until "
            "R-02 lands: three datasheets DO publish x8 IDD columns (Micron Y5BP Rev G "
            "Table 11/12, Y4BM Rev D, Y52N Rev G Table 12-14) and they show 2 x x8 draws MORE "
            "than 1 x x16 on every rail except VDDQ read: IDD4R2H x1.244-1.349, IDD4W2H "
            "x1.286-1.439, IDD4R1/4W1 x1.600-1.909, IDD4RQ x1.000-1.008 (per-pin). Under "
            "E-DVFSC the width-dependent rail MOVES from VDD2H to VDD2L (IDD4R-DVFSC2L "
            "x1.217-1.229 while IDD4R-DVFSC2H goes width-independent at x1.879-1.905). So the "
            "current x1 UNDERSTATES byte-slice access power by roughly 25-44 % on VDD2H and "
            "60-91 % on VDD1 - measured end to end at **29.1 % on channel power** in a "
            "controlled comparison (same die/density/org/trace, DSE_16Gb_IT: x16 table + "
            "k_cmd=1 gives 505.75 mW/ch, x8 table + k_cmd=2 gives 713.34). "
            "** THE FIX EXISTS (R-02): use an x8 IDD preset. ** Then no scalar correction is "
            "needed at all - an x8 table is a per-die current, so k_bg = k_cmd = "
            "dies_per_rank and the datasheet value doubled IS the answer. Available x8 "
            "presets: DSD_12Gb_{{UT,IT}}_x8_8533_BG, DSB_12Gb_{{WT,IT}}_x8_8533_BG, "
            "DSE_16Gb_IT_x8_8533_BG. See validation/configs/"
            "lp5x_power_dies2_byteslice_x8.yaml. You are seeing this warning because this "
            "run uses an x16 table under byte_slice, which the width check rejects unless "
            "current.allow_operating_point_mismatch is set - so it was set deliberately, "
            "and this configuration is kept only as the CONTROL arm. "
            "Note the die matters: Y52Q (8 Gb) publishes no x8 split (E-15 (1)), so for "
            "8 Gb there is no x8 preset and this arm is the only option - label any "
            "byte_slice access-power figure [EST] and cite E-15/R-02. "
            "Set org.die_arrangement explicitly to record a different reading.",
            get_name(), m_dies_per_rank, m_dies_per_rank, m_dies_per_rank);
      }

      const int n_row = m_organization.count[m_levels["row"]];
      m_addressable_rows = n_row;
      if (n_row <= 0 || (n_row & (n_row - 1)) != 0) {
        int addressable = 1;
        while ((addressable << 1) <= n_row) addressable <<= 1;
        m_addressable_rows = addressable;
        // 기본은 **경고**다. hard error 로 거부하면 3/6/12/24 Gb 와 socamm2 preset 이
        // 통째로 사용 불가가 되는데, 실제로 틀리는 것은 **주소 공간 크기 하나뿐**이다 —
        // refresh 는 density 에서 오므로 count[row] 와 무관하고, 현재 트레이스(수 MB)는
        // wrap 을 일으키지 않는다. 대용량 워킹셋(P5/P6)에서 발동하는 잠재 위험이므로
        // 보이게 만들되 막지는 않는다. 엄격 모드는 org.strict_capacity: true.
        const bool strict = param_group("org").param<bool>("strict_capacity").default_val(false);
        auto msg = fmt::format(
            "{}: row count {} is not a power of two. The linear address mapper allocates "
            "calc_log2(rows) = {} bits, so row indices fold modulo {} and only {} rows "
            "({:.1f} %) are addressable ({} Mb of the declared {} Mb). "
            "Refresh is unaffected (it derives from density, not row count). "
            "JEDEC expresses non-binary densities as an address hole (12 Gb is R[15:0] "
            "with R14 = 0 when R15 = 1), which a binary mapper cannot represent. "
            "Set org.strict_capacity: true to make this an error.",
            get_name(), n_row, __builtin_ctz(addressable), addressable, addressable,
            100.0 * addressable / n_row,
            (long)m_organization.density * addressable / n_row, m_organization.density);
        if (strict) throw ConfigurationError("{}", msg);
        m_logger->warn("{}", msg);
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
        if (name == "nRD2PRE") { m_rd2pre_ns = ac.ns; continue; }   // 파생 입력 — 직접 등록 안 함
        if (name == "nCSPD")   { m_cspd_ns  = ac.ns; continue; }   // 파생 입력 (가산형 +1 tCK)
        m_timing_vals(name) = std::max<int>(JEDEC_rounding(ac.ns, tCK_ps), ac.nck_floor);
      }

      /**********************************************************************
       * [CODE-05] nRBTP 를 **파생**한다. 이전에는 CSV 에 5.00 ns 상수로 박혀 있었는데
       *   그 값은 `7.5 - 2 x 1.25` 로 **tCK=1250 ps 와 ratio=4 가 박제**된 것이었다.
       *   실측 합성 RD->PRE: 9600@4:1 6.664 ns (-11.1%), 3200@2:1 10.000 ns (+33%),
       *   3000@2:1 10.664 ns (+42%) — 전부 JEDEC 7.5 ns 에서 벗어난다.
       *
       *   JEDEC 표 역공학 (5/5 정확 일치):  nRBTP = RU(7.5ns / tCK) - BL/n_min
       *     5500->4 · 6000->4 · 6400->4 · 7500->6 · 8533->6
       *   그리고 T225 의 2:1 두 행 모두 nRBTP=2 = ceil(7.5/1.25) - 4 로 동일 공식 성립.
       *   즉 빼는 "2" 는 상수가 아니라 **4:1 에서의 nBL_min** 이었다.
       *********************************************************************/
      m_timing_vals("nRBTP") = std::max<int>(
          (int)JEDEC_rounding(m_rd2pre_ns, tCK_ps) - m_timing_vals("nBL_min"), 2);

      /**********************************************************************
       * [A-10 / WEB-09] nCSPD 를 **파생**한다 — 스펙이 가산형이다.
       *   Table 245(LPDDR5X) / Table 216(LPDDR5): tCSPD Min = **10.0 ns + 1 tCK**.
       *   ⚠ **LPDDR5X 판만 확인했다** — LPDDR5 판(T216)과의 동일성은 미확인이다
       *     (감사 AUD-TM-05). `max(ns, nCK_floor)` 스키마로는 표현할 수 없으므로
       *   CSV 에는 base 10.0 ns 만 두고 여기서 `+1 CK` 를 더한다.
       *     8533 4:1 (tCK 937.5 ps) -> RU(10.0/0.9375)=11, +1 = **12 CK = 11.25 ns**
       *     6400 4:1 (tCK 1250 ps)  -> RU(10.0/1.25)=8,   +1 =  **9 CK = 11.25 ns**
       *   ⚠ 상수 10.94 ns 를 CSV 에 박는 것은 nRBTP 가 겪은 것과 **같은 종류의
       *     speed-lock 오류**다 (tCK 를 값 안에 박제한다).
       *   ⚠ 이전 이름은 `nCKE` 였고 값은 7 ns `[EST]` 였다. **LPDDR5 에는 CKE 핀이
       *     없다** (스펙 전문 0 건) — CS 가 PDE/PDX 를 겸한다. 7 ns 는 실제값의 64 %
       *     였고, 그만큼 PDE 직후 PDX 를 과대허용했다.
       *********************************************************************/
      m_timing_vals("nCSPD") =
          (int)JEDEC_rounding(m_cspd_ns, tCK_ps) + 1;



      /**********************************************************************
       * [P1-15] RL / WL 은 ns 파생이 아니라 speed bin 표에서 직접 온다 [DS] T225/T229
       *   bin 규약이 `lo < rate <= hi` 임을 지키는 것이 중요하다. 상속 preset 은
       *   6400 을 `6400 < r <= 7500` 행으로 잘못 읽어 nCL 20 / nCWL 11 을 썼다
       *   (정답 17 / 9). 읽기 지연이 30 ns 대신 26.25 ns 다.
       *********************************************************************/
      // [SBIN-01] **(ratio, rate)** 로 조회한다. 이전에는 CK 주파수 단독으로 찾아
      //   3200@2:1 이 4:1 행(RL 17/WL 9)을 먹었다 — 정답은 18/10 이다.
      //   JESD209-5C T225/T229 는 WCK:CK 비율별로 별도 표를 갖는다.
      const SpeedBin* bin = nullptr;
      for (const auto& b : speed_bins) {
        if (b.ratio == wck_ck_ratio && rate > b.rate_lo && rate <= b.rate_hi) {
          bin = &b; break;
        }
      }
      if (bin == nullptr) {
        throw ConfigurationError(
            "{}: no RL/WL speed bin covers (WCK:CK {}:1, rate {} Mb/s). "
            "[DS] JESD209-5C Table 225/229 is indexed by (ratio, data rate), not by CK "
            "frequency alone. If this rate is inside a gap in params/timing_speedbin.csv, "
            "the table was not obtained for that range - it is deliberately left empty "
            "rather than filled with invented values (see task X-01).",
            get_name(), wck_ck_ratio, rate);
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
      constexpr float tPBR2ACT_ns = 7.5f;   // [DS] T240 (BG/16B). 8B mode 는 10 ns

      // [DS] T240: tREFW = 32 ms @1x, R = 8192 REFab/tREFW -> tREFI = 32ms/8192
      constexpr float tREFI_ns   = 3906.25f;
      constexpr float tREFIpb_ns = 3906.25f / 8.0f;   // [DS] 488 ns
      // [P7-04] 되먹임이 배수를 바꿀 때 재계산할 **1x 기준값**을 보관한다.
      //   배수가 적용된 값에서 다시 나누면 배수가 누적돼 조용히 발산한다.
      m_tREFI_ns_base   = tREFI_ns;
      m_tREFIpb_ns_base = tREFIpb_ns;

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
      /*** [P7] **MR4 refresh-rate multiplier** — 온도 -> refresh 경로 ***********
       * ⚠ 이것이 **온도가 모델에 영향을 주는 유일한 실효 경로**다.
       *   `temperature_C` 는 IDD6/IDD2P/IDD3P 만 건드리는데 그 항들은 에너지 경로에
       *   도달하지 않는다 (self-refresh 잔류시간이 구조적으로 0 — 교차검증 MODEL-01).
       *   실측으로 T = 25/45/85 °C 에서 `total_energy_rank0` 가 **완전히 동일**했다.
       *   -> 온도 폐루프(P7-04)를 세우려면 refresh **주기**가 움직여야 한다.
       *
       * ⚠ **"85 °C 초과 시 2배" 는 스펙 조항이 아니다** (ERRATA E-7). [REF] 원문이
       *   그렇게 적었지만 명시적 조항을 찾지 못했고, 실제 기전은
       *   **MR4 OP[4:0] Refresh Multiplier (RM)** 이다. 그래서 임계값을 코드에 박지 않고
       *   **배수를 파라미터로** 받는다. 온도->배수 매핑은 상위(P7 열 루프)가 정한다 —
       *   장치는 배수를 받을 뿐이다.
       *
       * refresh 주기가 배수만큼 짧아진다: tREFI_eff = tREFI / multiplier.
       * 배수 1.0 이면 종전과 동일하므로 기존 골든이 바뀌지 않는다.
       *
       * ⚠⚠ **[2026-08-23 / WEB-21] 규약이 스펙과 반대다 — 반드시 읽을 것.**
       *   이 파라미터는 **rate 배수**다 (`tREFI / mult`): `2.0` 이면 refresh 가 **2배**.
       *   그런데 MR4 의 `RM` 필드는 **interval 배수**다. Table 70 NOTE 1 축자:
       *     "The refresh rate for each MR4-OP[4:0] setting applies to tREFI, tREFIpb, and
       *      tREFW. ... Other values require either a **longer (1.3x, 8x) refresh interval
       *      at lower temperatures**, or a **shorter (0.7x, 0.125x) refresh interval at
       *      higher temperatures**."
       *   즉 MR4 `8x` = 간격 8배 = refresh **1/8** (저온), `0.125x` = refresh **8배** (고온).
       *   **두 "2x" 는 정반대다.** 한때 이 주석이 우리 파라미터의 값 범위를
       *   "(8x ... 0.125x)" 라고 적었는데, 그것은 MR4 규약의 범위이므로 읽는 사람이
       *   부호를 거꾸로 잡게 만든다 (`refresh_rate_multiplier=0.5` 를 "고온" 이라고
       *   오해 -> 실제로는 refresh 를 절반으로 줄인다).
       *
       *   대응표 (MR4 `RM` -> 이 파라미터 = `1/RM`). ⚠ [감사 AUD-CODE-10] **13 코드 전수**다 —
       *   한때 8 개만 적었고 `|` 로 이은 형태여서 전수로 읽혔다. 저온 계단 5 개가 빠져
       *   있었으므로 P7 열 루프가 이 표로 온도->배수 매핑을 만들면 저온 해상도를 잃는다:
       *     8x -> 0.125 | **6x -> 0.1667** | 4x -> 0.25 | **3.3x -> 0.303**
       *     **2.5x -> 0.4** | 2.0x -> 0.5 | **1.7x -> 0.588** | **1.3x -> 0.769**
       *     **1x -> 1.0 (= 85 C)** | **0.7x -> 1.429 (85 C 직상 첫 계단)**
       *     0.5x -> 2.0 | 0.25x -> 4.0 | 0.125x -> 8.0
       *   (0.25x / 0.125x 는 de-rating 유무로 코드가 둘씩이므로 OP 코드는 15 개, 배수는 13 개)
       *   골든 `lp5x_mr4_2x` (이 파라미터 2.0) 는 스펙 용어로 **MR4 0.5x** 다.
       *
       *   ⚠ tREFW 도 스펙상 스케일 대상이지만 **미모델이 아니다** (감사 AUD-TM-06):
       *     이 모델에 tREFW 를 직접 소비하는 경로가 없다 — tREFW 는 `tREFI = tREFW / R`
       *     의 정의로만 존재하고 `R = 8192` 가 고정이므로 tREFI 스케일이 곧 tREFW
       *     스케일과 **수학적으로 동일**하다. 한때 이 줄이 그것을 미모델로 등재했고,
       *     그러면 아래의 **진짜** 미모델이 같은 무게로 희석된다.
       *   ⚠ **진짜 미모델**: `01101B`(0.25x) / `01111B`(0.125x) 에서는 **AC derating 이 동반**된다
       *     (tRCD/tRAS/tRPab/tRPpb +1.875 ns, tRC +3.75 ns; Table 406). core timing 을
       *     밀지 않으므로 그 두 코드는 낙관적이다.
       ******************************************************************/
      const double refi_mult = m_refresh_rate_multiplier;
      if (refi_mult <= 0.0) {
        throw ConfigurationError(
            "LPDDR5X: refresh_rate_multiplier must be > 0 (got {}). NOTE THE CONVENTION: "
            "this parameter is a RATE multiplier (tREFI_eff = tREFI / mult), so 2.0 means "
            "TWICE the refresh. The MR4 OP[4:0] 'Refresh Multiplier (RM)' field is an "
            "INTERVAL multiplier running the OTHER WAY - MR4 8x means an 8x LONGER interval "
            "(one eighth the refresh, at low temperature) and MR4 0.125x means 8x the "
            "refresh (high temperature). Map MR4 RM to this parameter as 1/RM: "
            "MR4 1x -> 1.0 (85 C), MR4 0.7x -> 1.429 (first step above 85 C), "
            "MR4 0.5x -> 2.0, MR4 0.125x -> 8.0. A non-positive multiplier has no "
            "physical meaning in either convention.",
            refi_mult);
      }
      m_timing_vals("nREFI")   = JEDEC_rounding(tREFI_ns   / refi_mult, tCK_ps);
      m_timing_vals("nREFIpb") = JEDEC_rounding(tREFIpb_ns / refi_mult, tCK_ps);
      s_refresh_rate_multiplier = refi_mult;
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

      /**********************************************************************
       * [P3] 파생 타이밍 추가
       *   nXSR = tRFCab + 7.5 ns   [DS]  self-refresh exit. P4 의 IDD6 -> active 전이
       *   nAAD = 8 nCK             [DS]  ACT-1 -> ACT-2 **최대** 간격
       *
       *   ⚠ nAAD 는 *최대* 제약이라 Ramulator 의 timing_cons(최소 간격 전용)로는
       *     표현할 수 없다. 값만 등록하고 강제는 컨트롤러 지원이 필요하다 (P5 이후).
       *     현재 컨트롤러는 RD16 의 선행조건으로 ACT-2 를 곧바로 발행하므로 실제
       *     간격은 작다 — 위반 가능성은 낮으나 보장은 없다.
       *********************************************************************/
      m_timing_vals("nXSR") = JEDEC_rounding(rs.tRFCab_ns + 7.5f, tCK_ps);
      m_timing_vals("nAAD") = 8;

      // Check if there is any uninitialized timings
      for (int i = 0; i < m_timing_vals.size(); i++) {
        if (m_timing_vals(i) == -1) {
          throw ConfigurationError("In \"{}\", timing {} is not specified!", get_name(), m_timings(i));
        }
      }

      // Set read latency  (RL + BL/n_min = 데이터의 마지막 beat 가 도착하는 시점)
      m_read_latency = m_timing_vals("nCL") + m_timing_vals("nBL_min");

      check_invariants();

      /**********************************************************************
       * [P4-00/HARN-02] 파생 타이밍을 **stat 으로 노출한다.**
       *
       * 왜: 외부 검증 하네스가 시뮬레이터가 실제로 쓰는 값을 읽을 방법이 없어,
       *   Tier-1 불변식 중 I4/I5/I3b 가 자기 자신의 딕셔너리로 기대값을 만들어
       *   자기와 비교하는 **항진명제**가 되어 있었다. 실측: nRCD 를 18 ns -> 2 ns 로
       *   망가뜨리고 .inc 재생성 + 풀 빌드해도 9/9 통과.
       * 이제 하네스가 `timing_nRCD` 등을 읽어 ns 하한과 대조할 수 있다.
       *
       * ⚠ m_timing_vals 는 이 시점 이후 크기가 바뀌면 안 된다
       *   (register_stat 이 vector 원소의 **참조**를 잡는다).
       *********************************************************************/
      for (int i = 0; i < m_timings.size(); i++) {
        register_stat(m_timing_vals(i)).name("timing_{}", std::string(m_timings(i)));
      }
      register_stat(m_est_speed_bin_i).name("est_speed_bin");
      register_stat(m_addressable_rows).name("addressable_rows");
      register_stat(s_n_cas_rd).name("n_cas_rd");
      register_stat(s_n_cas_wr).name("n_cas_wr");
      register_stat(s_bus_utilization).name("bus_utilization");
      register_stat(m_declared_rows).name("declared_rows");
      m_declared_rows = m_organization.count[m_levels["row"]];
      m_est_speed_bin_i = m_est_speed_bin ? 1 : 0;

      // Populate the timing constraints
      // [CODE-04 재발 방지] V() 를 계측해 어떤 타이밍이 실제로 제약에 쓰였는지 기록한다.
      //   값 비교로는 별칭을 구분할 수 없다 (6400/8Gb 에서 nRFMab == nRFCab == 168).
      std::set<std::string> used;
      #define V(timing) (used.insert(timing), m_timing_vals(timing))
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
          /// [CODE-03] **방향이 뒤바뀌어 있었다** (upstream DDR3/DDR4/DDR5/LPDDR5 공통 상속 결함).
          ///   RD@t 는 DQ 를 [t+RL, t+RL+BL/n) 에, WR@t' 는 [t'+WL, t'+WL+BL/n) 에 점유한다.
          ///   -> RD 뒤 WR 은 읽기 데이터가 비워질 때까지 기다려야 하므로 RL 항이 붙고,
          ///      WR 뒤 RD 는 통상 음수(=버스 점유 하한으로 클램프)다. 이전 코드는 반대였다.
          ///   실측: write 30% 워크로드 18,761 전송 중 **DQ 겹침 660건(3.5%)**, 수정 후 0건.
          ///   ⚠ WR->WR sibling 은 **추가하지 않는다** — cross-rank write 는 드라이버가
          ///     계속 컨트롤러이므로 tRTRS 의 물리적 근거가 없고, channel 레벨 nBL_min 이
          ///     이미 버스 점유를 강제한다.
          {.level = "rank", .preceding = {"RD16", "RD16A"}, .following = {"RD16", "RD16A"}, .latency = V("nBL_min") + V("nCS"), .is_sibling = true},
          {.level = "rank", .preceding = {"RD16", "RD16A"}, .following = {"WR16", "WR16A"}, .latency = V("nCL") + V("nBL_min") + V("nCS") - V("nCWL"), .is_sibling = true},
          {.level = "rank", .preceding = {"WR16", "WR16A"}, .following = {"RD16", "RD16A"}, .latency = std::max(V("nBL_min") + V("nCS"), V("nCWL") + V("nBL_min") + V("nCS") - V("nCL")), .is_sibling = true},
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
          // [LOW-B'] `PRE`/`PREA` 도 반드시 following 에 넣는다. 이것이 빠져 있으면
          //   REFab 창 **안에서** precharge 가 발행되는 것을 타이밍 모델이 허용한다 —
          //   실측으로 redundant PRE 329건 중 325건이 refresh 창 내부에서 나갔다.
          //   all-bank refresh 중에는 랭크가 통째로 점유되므로 프로토콜 위반이고,
          //   전력 쪽에서는 REFRESHING 구간에 PRE 카운터가 올라 IDD0 초과분이
          //   이중 계상된다.
          {.level = "rank", .preceding = {"REFab"},
           .following = {"REFab", "ACT-1", "REFpb", "PRE", "PREA"}, .latency = V("nRFCab")},
          /// per-bank refresh — [P1-15/F6] 방향 수정: tpbR2act 는 **REFpb -> ACT** 다.
          ///   이전 코드는 {preceding: ACT-1, following: REFpb} 로 반대였다
          ///   (upstream issue #28 과 동일 결함).
          {.level = "rank", .preceding = {"REFpb"}, .following = {"ACT-1"}, .latency = V("nPBR2ACT")},
          /// ⚠ [B-1 교차검증 T-3] following 에 **RFMpb 도** 넣는다. 아래 1870행의
          ///   `{RFMpb -> REFpb, RFMpb}` 와 대칭이어야 하는데 이쪽만 REFpb 만 걸어서
          ///   **REFpb 다음 사이클에 RFMpb 가 나갔다** (892 회 중 24 회 위반, 최소 간격 1 CK).
          {.level = "rank", .preceding = {"REFpb"}, .following = {"REFpb", "RFMpb"}, .latency = V("nPBR2PBR")},
          /// ⚠ [B-1 교차검증 T-2] **per-bank -> all-bank 방향 제약이 통째로 없었다.**
          ///   역방향(`REFab -> REFpb/RFMpb`)은 위 nRFCab 행에 처음부터 있는데 이쪽만
          ///   빠져서, **per-bank refresh 창 안에서 all-bank RFM 이 시작**됐다.
          ///   실측: RFMab 222 회 중 50 회가 tRFCpb(128 CK) 안에, 최소 간격 80 CK.
          ///   (P1_crosscheck.md:393 이 이미 "REFpb -> REFab = tRFCpb" 를 누락으로
          ///    적어 두었는데 P5-04 도 B-1 도 그 줄을 읽지 않았다.)
          {.level = "rank", .preceding = {"REFpb"}, .following = {"REFab", "RFMab"}, .latency = V("nRFCpb")},
          {.level = "rank", .preceding = {"RFMpb"}, .following = {"REFab", "RFMab"}, .latency = V("nRFMpb")},

          /*** [P7-09] power-down / self-refresh ***************************
           * ⚠ **모든 커맨드가 PDX / SRX 뒤에서 대기해야 한다.** 하나라도 빠지면
           *   그 커맨드는 복귀 지연 없이 발행되어 **PD 를 공짜로** 만든다 — 그러면
           *   power-down 이 성능에 손실 없이 전력만 줄이는 것으로 보인다.
           *   `.following` 목록을 커맨드 추가 시 함께 늘려야 하고, 아래 I7 불변식이
           *   그것을 강제한다 (목록에서 빠진 커맨드를 런타임에 잡는다).
           *****************************************************************/
          {.level = "rank", .preceding = {"PDX"},
           .following = {"ACT-1", "ACT-2", "PRE", "PREA", "CASRD", "CASWR",
                         "RD16", "WR16", "RD16A", "WR16A",
                         "REFab", "REFpb", "RFMab", "RFMpb", "PDE", "SRE"},
           .latency = V("nXP")},
          {.level = "rank", .preceding = {"SRX"},
           .following = {"ACT-1", "ACT-2", "PRE", "PREA", "CASRD", "CASWR",
                         "RD16", "WR16", "RD16A", "WR16A",
                         "REFab", "REFpb", "RFMab", "RFMpb", "PDE", "SRE"},
           .latency = V("nXSR")},
          // power-down entry 최소 CS-low 지속 (**tCSPD**). 없으면 PDE 직후 PDX 가
          //   가능해져 PD 민첩성을 과대평가한다.
          //   ⚠ [A-10] 한때 이 자리에 `nCKE` 7 ns `[EST]` 가 있었다. **LPDDR5 에는
          //     CKE 가 없다** — CS 가 PDE/PDX 를 겸한다. 실제 파라미터는 Table 245 의
          //     `tCSPD = 10.0 ns + 1 tCK` 이고 `[DS]` 다. 7 ns 는 실제값의 64 % 였다.
          {.level = "rank", .preceding = {"PDE"}, .following = {"PDX"}, .latency = V("nCSPD")},
          // self-refresh 최소 잔류. tSR = max(15ns, 2nCK) [DS]
          {.level = "rank", .preceding = {"SRE"}, .following = {"SRX"}, .latency = V("nSR")},
          // ⚠ refresh 직후 PD 진입은 tRFC 를 존중해야 한다 — 그러지 않으면 refresh 가
          //   끝나기 전에 CKE 를 내려 refresh 를 잘라먹는다.
          {.level = "rank", .preceding = {"REFab", "RFMab"}, .following = {"PDE", "SRE"},
           .latency = V("nRFCab")},
          /// ⚠ [P5-04] **precharge -> REFpb 제약이 하나도 없었다.** preq 가 PRE/PREA 를
          ///   발행시킨 **바로 다음 사이클**에 REFpb 가 나갈 수 있었다 — tRP 가
          ///   per-bank refresh 앞에서 전혀 강제되지 않았다.
          ///
          /// ⚠⚠ [B-1 정정] P5-04 는 그 세 줄을 **REFab 행에서 그대로 옮겨** 왔고,
          ///   그것이 두 번째 오류였다. all-bank 와 per-bank 는 전제가 다르다:
          ///
          ///     REFab : 랭크의 **모든** bank 가 precharge 돼 있어야 한다
          ///             -> "랭크의 마지막 ACT 로부터 tRC" 가 **맞다**
          ///     REFpb : **대상 bank(쌍)만** precharge 돼 있으면 된다
          ///             -> 랭크의 다른 bank 의 ACT/PRE 는 **아무 상관이 없다**
          ///
          ///   `{ACT-1 -> REFpb @ rank, nRCab}` 는 JEDEC 에 없는 제약이다. 게다가
          ///   랭크에 ACT 가 6.3 사이클마다 나오는 워크로드에서 nRCab = 68 이면
          ///   REFpb 는 사실상 **영원히 준비되지 않는다** — 쌍을 닫아 놓고 기다리는
          ///   동안 bank 가 다시 열려 PREA 폴백이 늘었다 (722 -> 906 으로 **악화**).
          ///   삭제한다. 대상 bank 의 tRAS+tRP 는 preq 가 PRE 를 요구하는 것으로
          ///   이미 함의된다.
          ///
          ///   tRP 는 **대상 bank 의 PRE** 로부터 걸어야 하므로 bank 레벨로 내린다.
          ///   그러려면 REFpb/RFMpb 의 scope 가 bank 여야 한다 (check_ready 는 scope
          ///   에서 재귀를 멈춘다) — 위 m_command_scopes 를 rank -> bank 로 바꿨다.
          ///   PREA 는 랭크 전체를 닫으므로 rank 레벨이 맞다.
          ///   ⚠ 쌍 상대의 tRP 는 `check_ready` 오버라이드가 함께 검사한다.
          {.level = "bank", .preceding = {"PRE"},   .following = {"REFpb", "RFMpb"}, .latency = V("nRPpb")},
          {.level = "rank", .preceding = {"PREA"},  .following = {"REFpb", "RFMpb"}, .latency = V("nRPab")},

          /*** RFM — [CODE-04] 이전에는 nRFMab/nRFMpb 를 계산만 하고 **어떤 제약에도
           *   쓰지 않아 RFM 커맨드의 비용이 0 이었다.** 실측: RFMab -> ACT-1 간격이
           *   16 cycle (tRFMab = 210 ns = 168 CK 여야 함). 대조로 REFab 는 168 정확.
           *   RFM 은 refresh 와 같은 계열의 유지보수 커맨드이므로 REF 와 동형으로 건다.
           *   [DS] T240: tRFMpb > tRFCpb (170 vs 120) — RFM 을 REFpb 비용으로 모델링하면
           *   약 40 % 과소계상한다.
           *
           *   ⚠ bank 레벨 following 은 **그 커맨드의 scope 가 bank 이상일 때만** 조회된다
           *     (node.h::check_ready 가 scope 에서 재귀를 멈춘다).
           *       REFab / RFMab : scope = rank  -> bank 레벨에 넣으면 **死코드**
           *       REFpb / RFMpb : scope = bank  -> bank 레벨이 **유효하다** (B-1 에서 내렸다)
           *     ⚠⚠ 이 주석은 한때 "REFpb/RFMpb 를 넣지 말 것" 이라고 단언했다. B-1 이
           *       scope 를 내린 뒤에도 그 문장이 남아 있었고, 그대로 따르면 PRE -> REFpb 의
           *       tRP 강제가 통째로 사라진다 (실측: lp5x_perbank -3.4%, 쌍 상대 거부
           *       6,826/7,743 = 88% 가 그 제약에서 나온다). 교차검증 T-4/SCOPE-02.
           ***/
          {.level = "rank", .preceding = {"ACT-1"}, .following = {"RFMab"}, .latency = V("nRCab")},
          {.level = "rank", .preceding = {"PRE"},   .following = {"RFMab"}, .latency = V("nRPpb")},
          {.level = "rank", .preceding = {"PREA"},  .following = {"RFMab"}, .latency = V("nRPab")},
          {.level = "rank", .preceding = {"RD16A"}, .following = {"RFMab"}, .latency = V("nBL_min") + V("nRBTP") + V("nRPpb")},
          {.level = "rank", .preceding = {"WR16A"}, .following = {"RFMab"}, .latency = V("nCWL") + V("nBL_min") + 1 + V("nWR") + V("nRPpb")},
          {.level = "rank", .preceding = {"REFab"}, .following = {"RFMab", "RFMpb"}, .latency = V("nRFCab")},
          // [LOW-B'] REFab 와 동형으로 PRE/PREA 도 막는다 (all-bank 유지보수 창 점유).
          {.level = "rank", .preceding = {"RFMab"},
           .following = {"ACT-1", "REFab", "REFpb", "RFMab", "RFMpb", "PRE", "PREA"},
           .latency = V("nRFMab")},
          {.level = "rank", .preceding = {"RFMpb"}, .following = {"ACT-1"}, .latency = V("nPBR2ACT")},
          {.level = "rank", .preceding = {"RFMpb"}, .following = {"REFpb", "RFMpb"}, .latency = V("nPBR2PBR")},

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
          /// [CORE-03] 이전에는 ACT-1 -> {RD,WR} 에 nRCD(18ns)를 함께 걸어 nRCDW(8ns,
          ///   ACT-2 기준)가 max 규칙상 **항상 사장**되었다. 실측: nRCDW 제약을 통째로
          ///   삭제해도 5개 워크로드 사이클이 완전 동일.
          ///   해석적으로도 nRCDW 가 지배하려면 ACT-1->ACT-2 간격 > nRCD - nRCDW (=8~12)
          ///   여야 하는데 그 법적 상한이 nAAD=8 이라 **원리적으로 발동 불가**였다.
          ///   -> RD 경로는 ACT-1 기준 nRCD, WR 경로는 ACT-2 기준 nRCDW 로 분리한다.
          ///   ⚠ nRCDW 는 `[DS?]` 다 — T396 NOTE 1/2 원문을 외부 독립 검증하지 못했다.
          ///     sweep 8~18 ns 로 두었고, 18 로 sweep 하면 이전(보수적) 해석이 복원된다.
          ///   TODO: MWR(masked write) 구현 시 nRCD 쪽(18ns)에 붙일 것 — [DS] T396 NOTE 2
          {.level = "bank", .preceding = {"ACT-1"}, .following = {"RD16", "RD16A"}, .latency = V("nRCD")},
          {.level = "bank", .preceding = {"ACT-2"}, .following = {"WR16", "WR16A"}, .latency = V("nRCDW")},
          {.level = "bank", .preceding = {"ACT-1"}, .following = {"PRE"}, .latency = V("nRAS")},
          {.level = "bank", .preceding = {"PRE"}, .following = {"ACT-1"}, .latency = V("nRPpb")},
          {.level = "bank", .preceding = {"RD16"},  .following = {"PRE"}, .latency = V("nBL_min") + V("nRBTP")},
          {.level = "bank", .preceding = {"WR16"},  .following = {"PRE"}, .latency = V("nCWL") + V("nBL_min") + 1 + V("nWR")},
          {.level = "bank", .preceding = {"RD16A"}, .following = {"ACT-1"}, .latency = V("nBL_min") + V("nRBTP") + V("nRPpb")},
          {.level = "bank", .preceding = {"WR16A"}, .following = {"ACT-1"}, .latency = V("nCWL") + V("nBL_min") + 1 + V("nWR") + V("nRPpb")},
          /// [P1-15/F6] REFpb 가 대상 bank 를 실제로 블로킹하도록 nRFCpb 를 건다.
          ///   이전에는 nRFCpb 가 어떤 제약에도 쓰이지 않아 REFpb 직후 ACT 가 가능했다.
          ///
          /// ⚠ **이 두 줄은 주소가 가리키는 bank 몫만 담당한다.** 쌍 상대에는
          ///   `apply_pair_timing` 이 같은 커맨드의 타이밍을 그 노드에 직접 적용하고,
          ///   `check_ready` 오버라이드가 상대의 준비 상태도 함께 본다. **둘을 같이 읽을 것.**
          ///
          /// ⚠⚠ 이 자리에 있던 "쌍 의미가 타이밍에 없다 / 홀수 flat bank 8개는 refresh 로
          ///   한 번도 블록되지 않는다 / per-bank 성능 수치를 인용하지 말 것" 블록은
          ///   **B-1 에서 해소되어 삭제했다.** 그 주석을 남겨 둔 탓에 코드는 고쳐졌는데
          ///   바로 위에서 "아직 안 고쳐졌다" 를 읽게 되는 상태가 됐고, 교차검증이
          ///   그것을 지적했다 (T-5 / CD-8 / DOC-03). 남은 인용 제약은 쌍 의미가 아니라
          ///     (a) `priority_blocks_channel` 이 P5-02 의 **부호를 바꾼다** (P5-12)
          ///     (b) REFpb 에너지 진폭 `IDD5pb_burst` 가 [EST] 다
          ///   두 가지이며 `results/P5-02_perbank_vs_allbank.md` 가 그것을 명시한다.
          {.level = "bank", .preceding = {"REFpb"}, .following = {"ACT-1", "RD16", "WR16"}, .latency = V("nRFCpb")},
          {.level = "bank", .preceding = {"RFMpb"}, .following = {"ACT-1", "RD16", "WR16"}, .latency = V("nRFMpb")},
          /// ⚠ [B-1 교차검증 SCOPE-07 / T-8] **auto-precharge -> per-bank 유지보수** 제약.
          ///   REFab 쪽에는 rank 레벨로 처음부터 있는데(`RD16A/WR16A -> REFab`) per-bank 만
          ///   빠져 있었다. REFpb/RFMpb 는 scope 가 bank 이므로 bank 레벨에 건다.
          ///   ⚠ **오늘은 no-op 이다** — `m_request_translations` 에 auto-precharge 요청이
          ///     없고 어떤 preq 도 RD16A/WR16A 를 반환하지 않아 두 커맨드가 발행되지 않는다
          ///     (ClosedRowPolicy 도 close-row = 명시적 PRE 를 쓴다). 그래서 골든이 바뀌지
          ///     않는 지금 넣어 둔다. 배선하는 순간 이 줄이 없으면 REFpb 가
          ///     nBL_min+nRBTP+nRPpb = 28 CK **이르게** 나간다 (tRFCpb 128 창의 22%).
          {.level = "bank", .preceding = {"RD16A"}, .following = {"REFpb", "RFMpb"},
           .latency = V("nBL_min") + V("nRBTP") + V("nRPpb")},
          {.level = "bank", .preceding = {"WR16A"}, .following = {"REFpb", "RFMpb"},
           .latency = V("nCWL") + V("nBL_min") + 1 + V("nWR") + V("nRPpb")},
        }
      );
      #undef V

      /*** ⚠⚠ **I7-PD 는 반드시 여기, `populate_timingcons` 뒤에서 부른다.**
       *
       * 처음에 `check_invariants()`(위쪽, 타이밍 제약보다 **앞**) 안에서 불렀다.
       * 그러면 `m_timing_cons` 가 아직 비어 있어 `m_timing_cons[rank][PDX]` 가
       * **범위 밖 접근(UB)** 이다. 그런데 첫 시험에서 **통과했다** — 쓰레기 값을
       * 읽어 `covered` 가 모든 커맨드를 담은 것처럼 보였기 때문이다. 목록에서
       * PRE 를 일부러 빼자 **세그폴트**로 드러났다.
       *
       * 즉 잘못 놓인 검사는 "통과하는 검사" 처럼 보인다. 그래서 아래에서
       * **테이블이 비어 있으면 거부**한다 — 나중에 누가 순서를 되돌리면 조용히
       * 무력화되는 대신 소리가 난다.
       ******************************************************************/
      check_invariant_pd_exit_completeness();

      /**********************************************************************
       * [CODE-04 재발 방지] 선언되었으나 **어떤 timing constraint 에도 쓰이지 않는**
       * 타이밍을 검출한다. nRFMab/nRFMpb 가 정확히 그 상태였다 — 계산만 하고
       * 소비처가 0 이라 **RFM 커맨드의 비용이 0** 이었다 (실측 RFMab->ACT-1 간격
       * 16 cycle, tRFMab=168 CK 여야 함). nPPD 도 P3 전까지 같았다.
       * 이 검사만 있었으면 즉시 걸렸다.
       *********************************************************************/
      {
        static const std::set<std::string> consumed_elsewhere = {
          "rate", "wck_ck_ratio", "tCK_ps", "tWCK_ps",   // 보고/파생 전용
          "nREFI", "nREFIpb",        // RefreshManager 가 소비
          "nAAD",                    // **최대** 제약 — timing_cons(최소 전용)로 표현 불가
          "nRCab",                   // all-bank 경로 합성식 안에서만 (V() 로 등장하므로 실제론 잡힘)
        };
        // ⚠ **여기는 "소비된다" 가 아니라 "아직 아무도 안 쓴다" 목록이다.**
        //   한때 nXP/nSR/nXSR 이 위 화이트리스트에 "P4 전력 모델이 소비" 라는 사유로
        //   들어 있었다. **거짓이었다** — power-down / self-refresh 전이가 구현되지
        //   않아 소비처가 0 이다 (H4). 그 거짓 사유가 이 방어 검사를 면제받는 데
        //   쓰였고, 즉 검사가 자기 목적을 배반한 상태였다 (3차 검증 F-05).
        //   목록을 갈라 두면 "소비된다" 와 "미구현이라 안 쓴다" 가 섞이지 않는다.
        // ⚠ [P7-09] **이 목록이 비었다.** nXP / nSR / nXSR 은 P7-09 가 착지해
        //   populate_timingcons 에 배선됐으므로 면제가 필요 없다. 목록을 지우지 않고
        //   비워 두는 이유는, 다음에 "미구현이라 안 쓴다" 항목이 생겼을 때 그것을
        //   `consumed_elsewhere`(= 소비된다)와 **섞지 않기** 위한 자리를 남기는 것이다.
        //   그 둘을 섞은 것이 과거 F-05 의 결함이었다.
        static const std::set<std::string> declared_but_unconsumed = {
        };
        std::vector<std::string> unused;
        for (int i = 0; i < m_timings.size(); i++) {
          const std::string name(m_timings(i));
          if (consumed_elsewhere.count(name) || declared_but_unconsumed.count(name)
              || used.count(name)) continue;
          unused.push_back(name);
        }
        if (!unused.empty()) {
          std::string joined;
          for (const auto& u : unused) joined += (joined.empty() ? "" : ", ") + u;
          throw ConfigurationError(
              "{}: timing parameter(s) [{}] are declared and computed but appear in no "
              "timing constraint - they cost nothing in simulation. Wire them into "
              "populate_timingcons(), or add them to the consumed_elsewhere whitelist "
              "with a reason. (This check exists because nRFMab/nRFMpb silently made "
              "RFM commands free.)",
              get_name(), joined);
        }
      }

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
     *   I6  scope 결합 : REFpb/RFMpb 는 bank scope 여야 한다 (B-1 SCOPE-03)
     *   I7-PD PD/SR 복귀 지연 완전성 : 모든 커맨드가 PDX/SRX 뒤에서 대기해야 한다 (P7-09)
     *********************************************************************/
    /*********************************************************************
     * I7-PD  [P7-09] **PD / SR 복귀 지연의 완전성**
     *
     * `PDX` / `SRX` 뒤에서 대기해야 하는 커맨드 목록에서 하나라도 빠지면, 그
     * 커맨드는 복귀 지연 없이 발행되어 **power-down 을 공짜로** 만든다. 그러면
     * PD 가 성능 손실 없이 전력만 줄이는 것으로 보인다 — 크래시가 아니라 조용히
     * 유리한 결과다.
     *
     * ⚠ `populate_timingcons` 의 `.following` 목록은 **손으로 적는 것**이므로,
     *   커맨드를 새로 추가하면 그 목록에 넣는 것을 잊는다. 이 검사가 그것을 잡는다.
     *
     * ⚠ 이름이 `I7-PD` 인 이유: `validation/invariants/test_invariants.py` 의
     *   I7~I10 (pJ/bit 자기정합 등, V-03)과 **다른 계열**이다. 여기 I1~I6 은 장치
     *   내부 불변식이고 번호가 겹치므로 접미사로 구분한다.
     *
     * 면제: PDE/PDX/SRE/SRX 자신(복귀가 복귀를 기다릴 수 없다)과 `*_end`
     *   (실제 CA 커맨드가 아니라 m_future_actions 로 스케줄되는 내부 상태 전이다 —
     *   CKE 와 무관하고, 진행 중인 refresh 의 종료를 막으면 랭크가 영구히
     *   REFRESHING 에 갇힌다).
     *********************************************************************/
    void check_invariant_pd_exit_completeness() {
      const int lv = m_levels["rank"];
      // ⚠ **테이블이 채워지기 전에 부르면 UB 다.** 잘못된 순서에서 이 검사는
      //   "통과하는 검사" 처럼 보인다 (쓰레기를 읽어 전부 덮인 것처럼 나온다).
      if ((int)m_timing_cons.size() <= lv
          || (int)m_timing_cons[lv].size() < (int)m_commands.size()) {
        throw ConfigurationError(
            "{} [I7-PD]: the timing-constraint table is not populated yet (levels {} / "
            "rank-level entries {}), so this invariant would read out of bounds and appear "
            "to pass. Call check_invariant_pd_exit_completeness() AFTER "
            "populate_timingcons().",
            get_name(), m_timing_cons.size(),
            m_timing_cons.size() > (size_t)lv ? m_timing_cons[lv].size() : 0);
      }
      // ⚠ `m_commands[...]` 는 **constexpr 첨자**다 — 런타임 변수로는 못 쓴다
      //   (`the value of 'exiter' is not usable in a constant expression`).
      //   그래서 id 를 미리 뽑아 pair 로 돈다. 같은 계열의 제약이 이 파일에 여럿 있다
      //   (`m_levels(int)` 는 consteval, `ImplLUT::operator[](string)` 는 인스턴스화 불가).
      const std::pair<int, const char*> exiters[] = {
        {m_commands["PDX"], "PDX"}, {m_commands["SRX"], "SRX"},
      };
      for (const auto& [p, exiter] : exiters) {
        std::set<int> covered;
        for (const auto& e : m_timing_cons[lv][p]) covered.insert(e.cmd);
        std::vector<std::string> missing;
        for (int c = 0; c < (int)m_commands.size(); c++) {
          const std::string name(m_commands(c));
          if (name == "PDE" || name == "PDX" || name == "SRE" || name == "SRX") continue;
          if (name.size() > 4 && name.rfind("_end") == name.size() - 4) continue;
          if (!covered.count(c)) missing.push_back(name);
        }
        if (!missing.empty()) {
          std::string joined;
          for (const auto& m : missing) joined += (joined.empty() ? "" : ", ") + m;
          throw ConfigurationError(
              "{} [I7-PD]: command(s) [{}] are not listed as following '{}' in any rank-level "
              "timing constraint, so after a power-down/self-refresh exit they would issue "
              "with NO recovery delay - power-down would be free. Add them to the "
              ".following list of the {} constraint in populate_timingcons(). (Exempt: "
              "PDE/PDX/SRE/SRX themselves, and *_end which are internal state transitions "
              "scheduled through m_future_actions, not CA commands.)",
              get_name(), joined, exiter, exiter);
        }
      }
    }

    void check_invariants() {
      /*** I6  scope 결합 — [B-1 교차검증 SCOPE-03] ***********************
       * REFpb/RFMpb 의 scope 가 **bank** 여야 populate_timingcons 의
       * `{bank, PRE -> REFpb/RFMpb, nRPpb}` 가 조회된다 (node.h::check_ready 는
       * scope 에서 재귀를 멈춘다). rank 로 되돌리면 그 제약이 **조회되지 않는
       * 死코드**가 되어 tRP 강제가 조용히 사라진다.
       * ⚠ 크기: scope 를 rank 로 되돌린 격리 빌드에서 lp5x_perbank 가 **-3.4%** 였다
       *   (B-1 교차검증 T-4 의 격리 측정). "쌍 상대 거부 6,826/7,743 = 88%" 는
       *   그 검증자가 `check_ready` 에 계수기를 넣은 **계측 빌드**의 값이고 인도된
       *   트리에는 그 카운터가 없다 — 재현하려면 계측을 다시 넣어야 한다 (NUM-19).
       * 그 결합을 지키는 방어가 하나도 없었으므로 여기서 묶는다.
       * (컴파일 시점 assert 는 불가능하다 — ImplLUT::operator[] 가 constexpr 이 아니다.)
       ******************************************************************/
      // ⚠ 두 가지 함정을 피한다:
      //   (1) `m_levels(int)` 는 consteval 이라 **런타임 인덱스를 받지 못한다** —
      //       레벨 인덱스를 이름으로 되돌리려 하면 컴파일이 깨진다.
      //   (2) `m_command_scopes["문자열"]` 은 **인스턴스화 자체가 불가능하다.**
      //       spec.h:274-277 의 `ImplLUT::operator[](std::string)` 본체가
      //       `std::vector<int>::operator[]` 를 부르는데 이 특수화의 기반은
      //       `std::array<int,N>` 이다 (upstream 잠복 버그, 쓰는 곳이 없어 안 드러났다).
      //       그래서 node.h 처럼 **int 로 인덱싱**한다.
      const int bank_lv = m_levels["bank"];
      struct PbCmd { const char* name; int cmd; int end_cmd; };
      const PbCmd pb_cmds[] = {
        {"REFpb", m_commands("REFpb"), m_commands("REFpb_end")},
        {"RFMpb", m_commands("RFMpb"), m_commands("RFMpb_end")},
      };
      for (const auto& e : pb_cmds) {
        const std::string name(e.name);
        const int sc = m_command_scopes[e.cmd], sc_end = m_command_scopes[e.end_cmd];
        if (sc != bank_lv) {
          throw ConfigurationError(
              "LPDDR5X: {} must be bank-scoped, but m_command_scopes puts it at level "
              "index {} (bank is {}). The bank-level {{PRE -> {}, nRPpb}} timing "
              "constraint is only consulted down to the command's scope, so a coarser "
              "scope silently removes tRP enforcement before per-bank maintenance "
              "(measured -3.4% runtime on lp5x_perbank). If you intend to change the "
              "scope, delete that constraint explicitly and state where tRP is enforced.",
              name, sc, bank_lv, name);
        }
        if (sc_end != sc) {
          throw ConfigurationError(
              "LPDDR5X: {}_end is at level index {} but {} is at {} - they must match, "
              "otherwise a bank-level end-of-maintenance lambda would never run "
              "(see SCOPE-06).", name, sc_end, name, sc);
        }
      }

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
      // [P4-00/HARN-02] **[DS] 절대값 대조.** 위 검사는 매퍼와 org 의 *내부 정합*만
      //   본다 — column 을 512 로 줄이면 양쪽 다 1024 B 가 되어 조용히 통과한다.
      //   LPDDR5X 의 page 는 BG / 16B mode 모두 2048 B 다 ([DS] T6/T10).
      constexpr long DS_PAGE_BYTES = 2048;
      if (page_from_spec != DS_PAGE_BYTES) {
        throw ConfigurationError(
            "{} [I5]: device page size {} B != [DS] {} B. "
            "LPDDR5X page is 2048 B in both BG and 16B mode (JESD209-5C Table 6/10); "
            "column must be 1024 (= 64 datasheet columns x native BL 16) at dq=16.",
            get_name(), page_from_spec, DS_PAGE_BYTES);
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
            "{} [I3]: sibling-rank RD->WR latency would be negative "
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

      /********************************************************************
       * [CODE-05] I3c — **합성 제약**의 절대 시간 하한.
       *   I3b 는 core_ac_ns 를 leaf 단위로만 순회하므로 `nBL_min + nRBTP` 같은
       *   합성식은 원리적으로 보지 못한다. 실제로 nRBTP 를 상수로 박아 두었을 때
       *   9600@4:1 의 RD->PRE 가 6.664 ns (JEDEC 7.5 대비 -11.1%) 였는데
       *   어떤 불변식도 이를 잡지 못했다.
       *******************************************************************/
      {
        struct Composite { const char* name; int cycles; float min_ns; };
        const Composite comps[] = {
          {"RD->PRE", m_timing_vals("nBL_min") + m_timing_vals("nRBTP"), m_rd2pre_ns},
          {"WR->PRE", m_timing_vals("nCWL") + m_timing_vals("nBL_min") + 1
                      + m_timing_vals("nWR"), 34.0f},
        };
        for (const auto& c : comps) {
          const double ns = c.cycles * tCK_ps / 1000.0;
          if (ns < c.min_ns - jedec_slack_ns) {
            throw ConfigurationError(
                "{} [I3c] composite constraint '{}' = {} cycles x {} ps = {:.3f} ns "
                "< JEDEC {:.3f} ns. A leaf-only floor check (I3b) cannot see this — "
                "the violation lives in the sum, not in any single parameter.",
                get_name(), c.name, c.cycles, tCK_ps, ns, c.min_ns);
          }
        }
      }
      for (const auto& [name, ac] : core_ac_ns) {
        if (ac.ns <= 0.0f) continue;                       // nCK 하한만 있는 항목
        if (name == "nRD2PRE") continue;                   // 파생 입력 — I3c 가 합성식으로 검사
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

      /*********************************************************************
       * [P7-09] power-down / self-refresh 프로토콜 상태 전이
       *
       * ⚠ 이것은 **프로토콜 상태**이고 전력 회계 상태와 다른 축이다. 전력 쪽은
       *   `m_powers` 의 람다가 `enter_state()` 로 따로 잡는다 —
       *   `drampower_enable` 이 false 면 전력 상태는 유지되지 않으므로 프로토콜
       *   결정을 그것에 의존할 수 없다.
       *
       * ⚠ **PDE 는 bank 를 닫지 않는다.** 열린 채로 들어가면 active power-down
       *   (IDD3P), 닫힌 채로 들어가면 precharge power-down (IDD2P) 이다.
       *   그 구별이 두 IDD 항을 가르는 유일한 축이므로 여기서 지운다.
       *********************************************************************/
      m_actions[m_levels["rank"]][m_commands["PDE"]] = [] (Node* node, int cmd, int target_id, Clk_t clk) {
        auto* spec = node->m_spec;
        const int ch = node->m_parent_node->m_node_id;
        const size_t i = spec->rank_index(ch, node->m_node_id);
        if (i < spec->m_rank_power_state.size()) spec->m_rank_power_state[i] = 1;
      };
      m_actions[m_levels["rank"]][m_commands["PDX"]] = [] (Node* node, int cmd, int target_id, Clk_t clk) {
        auto* spec = node->m_spec;
        const int ch = node->m_parent_node->m_node_id;
        const size_t i = spec->rank_index(ch, node->m_node_id);
        if (i < spec->m_rank_power_state.size()) spec->m_rank_power_state[i] = 0;
      };
      m_actions[m_levels["rank"]][m_commands["SRE"]] = [] (Node* node, int cmd, int target_id, Clk_t clk) {
        auto* spec = node->m_spec;
        const int ch = node->m_parent_node->m_node_id;
        const size_t i = spec->rank_index(ch, node->m_node_id);
        if (i < spec->m_rank_power_state.size()) spec->m_rank_power_state[i] = 2;
      };
      m_actions[m_levels["rank"]][m_commands["SRX"]] = [] (Node* node, int cmd, int target_id, Clk_t clk) {
        auto* spec = node->m_spec;
        const int ch = node->m_parent_node->m_node_id;
        const size_t i = spec->rank_index(ch, node->m_node_id);
        if (i < spec->m_rank_power_state.size()) spec->m_rank_power_state[i] = 0;
      };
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

        // ⚠ **preq 는 커맨드만 반환하고 주소는 못 정한다.** 컨트롤러는 반환된 커맨드를
        //   *요청의* addr_vec 으로 발행한다. 그래서 "짝 bank 가 열렸으니 PRE" 를
        //   반환하면 컨트롤러는 **주소가 가리키는 bank** 를 닫고, 짝은 그대로 남아
        //   preq 가 다시 PRE 를 반환한다 — **라이브락**이다.
        //   실측: RAA 매니저가 구체 주소로 RFMpb 를 보내자 시뮬레이션이 진행하지 않았다.
        //
        //   그래서 두 경우를 나눈다:
        //     (a) 주소가 가리키는 bank 가 열렸다      -> PRE   (그 bank 를 닫는다. 종료함)
        //     (b) **짝** bank 만 열렸다               -> PREA  (rank 전체. 과하지만 종료함)
        //   (b) 가 과한 것은 사실이나, per-bank refresh 의 지연 이점을 그만큼 잃는다는
        //   뜻이므로 **모델의 보수적 한계로 기록**한다. 정확히 짝만 닫으려면 preq 가
        //   주소를 반환할 수 있어야 하고, 그것은 프레임워크 변경이다.
        bool pair_open_elsewhere = false;
        for (auto bg : node->m_child_nodes) {
          for (auto bank : bg->m_child_nodes) {
            const int flat = bg->m_node_id * n_bank_per_bg + bank->m_node_id;
            if (tgt_flat >= 0 && (flat / 2) != (tgt_flat / 2)) {
              continue;
            }
            const bool open = (bank->m_state == m_states["Opened"] ||
                               bank->m_state == m_states["Pre-Opened"]);
            if (!open) continue;
            if (tgt_flat < 0 || flat == tgt_flat) {
              return m_commands["PRE"];       // (a) 주소가 그 bank 를 가리킨다
            }
            pair_open_elsewhere = true;       // (b) 짝만 열렸다
          }
        }
        if (pair_open_elsewhere) {
          // ⚠ 이 폴백이 얼마나 자주 도는지가 per-bank refresh 결과의 **해석을 좌우한다**.
          //   ⚠⚠ B-1 이후로는 **거의 돌지 않는다.** `BankPairCloser` 가 쌍의 두 bank 를
          //     각자의 주소로 명시적으로 닫으므로 preq 가 이 분기에 도달하지 않는다 —
          //     인도된 트리의 22 개 골든 전부에서 `n_PREA = 0`, `refpb_prea_preq_evals = 0`.
          //   ⚠ 한때 "실측 909 REFpb 중 657회(72%) — 대부분의 REFpb 가 rank 전체를
          //     precharge 하고 시작한다" 고 적었다. **B-1 이전 값**이고, 게다가 657 은
          //     평가 수여서 발행 수와 혼동된 값이다 (교차검증 NUM-04).
          //     이 분기의 규모는 반드시 **n_PREA** 로 볼 것.
          // ⚠ preq 는 **스케줄 시도마다** 불린다. 여기서 그냥 세면 REFpb 수가 아니라
          //   평가 횟수가 나온다 (실측 909 REFpb 에 19,144 평가). 랭크별 플래그를
          //   세우고 REFpb 가 **실제로 발행될 때** 집계한다.
          m_refpb_needs_prea[flat_rank_id(node)] = 1;
          return m_commands["PREA"];
        }
        return cmd;
      };

      m_preqs[m_levels["rank"]][m_commands["RFMpb"]] = m_preqs[m_levels["rank"]][m_commands["REFpb"]];

      // Bank Preqs
      m_preqs[m_levels["bank"]][m_commands["RD16"]] = [] (Node* node, int cmd, const AddrVec_t& addr_vec, Clk_t clk) {
        switch (node->m_state) {
          case m_states["Closed"]: return m_commands["ACT-1"];
          case m_states["Pre-Opened"]: {
            // [P4-00/CODE-02] ACT-2 는 **선행 ACT-1 이 연 row** 에만 짝지어야 한다.
            //   Pre-Opened 상태의 m_row_state 는 원소가 정확히 1개(ACT-1 이 넣은 row)다.
            //   다른 row 요청이면 그 ACT-2 를 발행해선 안 된다.
            if (node->m_row_state.find(addr_vec[m_levels["row"]]) != node->m_row_state.end()) {
              return m_commands["ACT-2"];
            }
            return cmd;   // 이 bank 의 ACT-1/ACT-2 가 끝날 때까지 대기
          }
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
          case m_states["Pre-Opened"]: {
            // [P4-00/CODE-02] ACT-2 는 **선행 ACT-1 이 연 row** 에만 짝지어야 한다.
            //   Pre-Opened 상태의 m_row_state 는 원소가 정확히 1개(ACT-1 이 넣은 row)다.
            //   다른 row 요청이면 그 ACT-2 를 발행해선 안 된다.
            if (node->m_row_state.find(addr_vec[m_levels["row"]]) != node->m_row_state.end()) {
              return m_commands["ACT-2"];
            }
            return cmd;   // 이 bank 의 ACT-1/ACT-2 가 끝날 때까지 대기
          }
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

      /**********************************************************************
       * [P7-09] **PD / SR 복귀는 preq 가 자동으로 낸다.**
       *
       * `PDX` / `SRX` 를 정책이 발행하지 않는 이유: 컨트롤러가 요청을 스케줄할 때
       * `get_preq_command` 로 "이 커맨드 앞에 무엇이 필요한가" 를 묻는다. ACT 가
       * RD 앞에 자동으로 나는 것과 **같은 자리**에 복귀를 끼우면, 정책은 진입만
       * 결정하고 복귀는 트래픽이 스스로 끌어낸다.
       *
       * preq 순회는 위에서 아래로 돌며 **-1 이 아닌 값을 만나면 멈춘다**
       * (`node.h::get_preq_command`). 그래서 랭크 레벨에서 PD 상태를 먼저 보고,
       * PD 가 아니면 -1 을 돌려 기존 하위 preq 로 넘긴다.
       *
       * ⚠ **기존 랭크 preq 를 덮어쓰지 않고 감싼다.** REFab/RFMab 의
       *   `RequireAllBanksClosed` 와 REFpb/RFMpb 의 쌍 검사가 이미 랭크 레벨에
       *   있으므로, 그냥 대입하면 그것들이 **조용히 사라진다** — REFab 이 열린
       *   bank 위로 발행되고 아무도 모른다.
       *
       * ⚠ 감싸는 대상에서 **PDX / SRX / PDE / SRE 는 제외한다.** 복귀 커맨드 자신이
       *   "PD 상태이므로 복귀가 필요하다" 는 답을 받으면 무한 재귀가 된다.
       *   PDE 도 제외한다 — 이미 내려간 랭크에 PDE 를 다시 내는 것은 정책 버그이고,
       *   preq 로 덮으면 그 버그가 조용히 정상 동작으로 보인다.
       **********************************************************************/
      /*** ⚠⚠ **PDE / SRE / PDX / SRX 자신도 랭크에서 순회를 멈춰야 한다.**
       *
       * `node.h::get_preq_command` 는 preq 가 **-1 을 돌려주면 자식으로 내려간다.**
       * PD/SR 요청의 주소는 rank 까지만 지정돼 있고 bankgroup/bank 가 -1 이므로,
       * 랭크에서 멈추지 않으면 `m_child_nodes[-1]` 을 읽어 **세그폴트**한다.
       * (실측: clock_ratio 32 에서 core dump. 낮은 듀티에서만 정책이 발동하므로
       *  고듀티 실행에서는 증상이 전혀 안 보였다 — 가장 나쁜 형태다.)
       *
       * upstream 이 이 문제를 어떻게 피하는지가 힌트였다: `RequireAllBanksClosed` 는
       * 마지막에 **-1 이 아니라 `cmd` 를 돌려준다.** 랭크 스코프 커맨드의 preq 는
       * 항상 그렇게 끝나야 한다.
       *
       *   PDE : 조건 없음 — active PD 는 bank 가 열린 채로도 들어간다 (IDD3P).
       *   SRE : **all-bank precharge 필요** -> RequireAllBanksClosed (PREA 를 앞세운다).
       *   PDX / SRX : 조건 없음. 복귀 자체다.
       ******************************************************************/
      m_preqs[m_levels["rank"]][m_commands["PDE"]] =
          [] (Node*, int cmd, const AddrVec_t&, Clk_t) { return cmd; };
      m_preqs[m_levels["rank"]][m_commands["PDX"]] =
          [] (Node*, int cmd, const AddrVec_t&, Clk_t) { return cmd; };
      m_preqs[m_levels["rank"]][m_commands["SRX"]] =
          [] (Node*, int cmd, const AddrVec_t&, Clk_t) { return cmd; };
      m_preqs[m_levels["rank"]][m_commands["SRE"]] =
          Lambdas::Preq::Rank::RequireAllBanksClosed<LPDDR5X>;

      {
        const int lv = m_levels["rank"];
        const int c_pdx = m_commands["PDX"], c_srx = m_commands["SRX"];
        const int c_pde = m_commands["PDE"], c_sre = m_commands["SRE"];
        for (int cmd = 0; cmd < (int)m_commands.size(); cmd++) {
          if (cmd == c_pdx || cmd == c_srx || cmd == c_pde || cmd == c_sre) continue;
          auto inner = m_preqs[lv][cmd];   // 없을 수도 있다 (대부분 없다)
          m_preqs[lv][cmd] = [this, inner, c_pdx, c_srx]
              (Node* node, int cmd_, const AddrVec_t& addr_vec, Clk_t clk) -> int {
            const int ch = node->m_parent_node->m_node_id;
            const size_t i = rank_index(ch, node->m_node_id);
            if (i < m_rank_power_state.size()) {
              const int st = m_rank_power_state[i];
              if (st == 1) return c_pdx;
              if (st == 2) return c_srx;
            }
            return inner ? inner(node, cmd_, addr_vec, clk) : -1;
          };
        }
      }
    };

    void set_rowhits() {
      m_rowhits.resize(m_levels.size(), std::vector<RowhitFunc_t<Node>>(m_commands.size()));

      /********************************************************************
       * [P4-00/CODE-01] **CRITICAL 수리** — Pre-Opened 상태를 처리한다.
       *
       * upstream 의 `Lambdas::RowHit::Bank::RDWR` 는 switch 에 Closed/Opened/
       * Refreshing 만 있고 `default:` 가 `std::exit(-1)` 이다. LPDDR5X 는 2단 ACT
       * 때문에 **Pre-Opened 라는 추가 상태**를 갖는데, 통계 조회가 그 상태에서
       * 일어나면 시뮬레이터가 즉사한다.
       *   실측: write 가 2% 만 섞인 무작위 트레이스에서 rc=255,
       *         "[RowHit::Bank] Invalid bank state for an RD/WR command!"
       * 검증 트레이스 9종이 전부 100% read 이거나 순차라 이 결함이 P3 까지 숨어 있었다.
       *
       * ⚠ 공유 헤더(rowhit.h/rowopen.h)에 case 를 추가하면 안 된다 —
       *   DDR3/DDR4x3/DDR5x3/HBM2/HBM3 인스턴스화가 전부
       *   "expression '<throw-expression>' is not a constant expression" 으로 실패한다
       *   (Pre-Opened 가 그 표준들의 m_states 에 없어 consteval 첨자가 던진다).
       *   이 코드베이스의 관례도 LPDDR5X 로컬 람다다 (ACT-1 action, REFpb preq,
       *   RD16/WR16 preq 가 모두 인라인).
       *
       * `default:` 에서 exit 하지 않는 것도 의도적이다 — 통계 조회는 부작용이 없는
       * 질의이므로 모르는 상태에서는 false 를 반환하는 것이 옳다.
       *******************************************************************/
      auto lp5x_rowhit = [] (Node* node, int cmd, int target_id, Clk_t clk) -> bool {
        switch (node->m_state) {
          case m_states["Pre-Opened"]:
          case m_states["Opened"]:
            return node->m_row_state.find(target_id) != node->m_row_state.end();
          default:
            return false;      // Closed / Refreshing / 그 외
        }
      };
      m_rowhits[m_levels["bank"]][m_commands["RD16"]] = lp5x_rowhit;
      m_rowhits[m_levels["bank"]][m_commands["WR16"]] = lp5x_rowhit;
    }


    void set_rowopens() {
      m_rowopens.resize(m_levels.size(), std::vector<RowhitFunc_t<Node>>(m_commands.size()));

      // [P4-00/CODE-01] rowhit 과 동일한 이유. "어떤 row 가 열려 있는가" 이므로
      //   Pre-Opened 도 열린 것으로 센다 (row conflict 판정에 쓰인다).
      auto lp5x_rowopen = [] (Node* node, int cmd, int target_id, Clk_t clk) -> bool {
        switch (node->m_state) {
          case m_states["Pre-Opened"]:
          case m_states["Opened"]:
            return true;
          default:
            return false;
        }
      };
      m_rowopens[m_levels["bank"]][m_commands["RD16"]] = lp5x_rowopen;
      m_rowopens[m_levels["bank"]][m_commands["WR16"]] = lp5x_rowopen;
    }


    /**********************************************************************
     * [P4-05/08] 4-rail 전력 모델 배선.
     *
     * ⚠ **공유 `lambdas/power.h` 를 고치지 않는다.** 그 헤더는 DDR3/DDR4x3/DDR5x3/
     *   HBM2/HBM3 가 함께 인스턴스화하며, LPDDR5X 전용 상태(`Pre-Opened`)를 넣으면
     *   consteval 첨자가 던져 전부 컴파일 실패한다. 이 코드베이스의 관례도 로컬 람다다
     *   (ACT-1 action, REFpb preq, RD16/WR16 preq, rowhit/rowopen 이 모두 인라인).
     *********************************************************************/
    static int flat_rank_id(Node* rank) {
      return rank->m_parent_node->m_node_id * rank->m_spec->get_level_size("rank")
           + rank->m_node_id;
    }

    // Pre-Opened 를 **열린 것으로 센다** — 2단 ACT 의 중간 상태도 배열이 활성이다.
    static int open_bank_count(Node* rank) {
      int n = 0;
      for (auto bg : rank->m_child_nodes)
        for (auto bank : bg->m_child_nodes)
          if (bank->m_state == m_states["Opened"] || bank->m_state == m_states["Pre-Opened"]) n++;
      return n;
    }

    // [LOW-B] 이 bank 가 **지금** 열려 있는가.
    //   `update_powers` 는 `update_states` 앞에 불리므로(issue_command 참조) 이것은
    //   커맨드 적용 **직전**의 상태다. PRE 람다가 `open_bank_count(n)` 만 보면
    //   **이미 닫힌 bank 에 대한 PRE** 도 세어 버린다 — ClosedRowPolicy(cap=1) 는
    //   실제로 그런 중복 PRE 를 내보내고, 실측에서 n_PRE 가 n_ACT 를 302 건 초과했다.
    //   상속 헤더 `lambdas/power.h` 는 이 지점에 TODO 를 남겨 두었고, 우리는 그
    //   TODO 를 복사하지 않았다.
    static bool bank_is_open(Node* bank) {
      return bank->m_state == m_states["Opened"] || bank->m_state == m_states["Pre-Opened"];
    }

    // 랭크 상태 전이 — 구간별 사이클을 누적한다.
    // 불변식: active + idle + refreshing + pd + sr == m_clk  (finalize 에서 assert)
    static void enter_state(PowerStats& ps, PowerStats::PowerState to, Clk_t clk) {
      using S = PowerStats::PowerState;
      switch (ps.cur_power_state) {
        case S::ACTIVE:       if (ps.active_start_cycle >= 0) ps.active_cycles += clk - ps.active_start_cycle; break;
        case S::IDLE:         ps.idle_cycles       += clk - ps.idle_start_cycle;       break;
        case S::REFRESHING:   if (ps.refreshing_start_cycle >= 0) ps.refreshing_cycles += clk - ps.refreshing_start_cycle; break;
        case S::PRECHARGE_PD: ps.precharge_pd_cycles += clk - ps.idle_start_cycle;     break;
        case S::ACTIVE_PD:    ps.active_pd_cycles    += clk - ps.idle_start_cycle;     break;
        case S::SELF_REFRESH: ps.self_refresh_cycles += clk - ps.idle_start_cycle;     break;
      }
      ps.cur_power_state = to;
      if (to == S::ACTIVE)          ps.active_start_cycle = clk;
      else if (to == S::REFRESHING) ps.refreshing_start_cycle = clk;
      else                          ps.idle_start_cycle = clk;
    }

    void set_powers() {
      m_powers.resize(m_levels.size(), std::vector<PowerFunc_t<Node>>(m_commands.size()));
      m_drampower_enable = param<bool>("drampower_enable").default_val(false);
      /*******************************************************************
       * [B-1 교차검증 SR-03] **구조/프로토콜 stat 은 전력 게이트 앞에서 등록한다.**
       *   아래 stat 들은 전력 모델과 무관하다 (커맨드 수, 예약, org 크기).
       *   그런데 `set_powers()` 의 `if (!m_drampower_enable) return;` **뒤에**
       *   있어서, 기본 구성(drampower_enable: false)에서 **전부 사라졌다.**
       *   그러면 V-10 의 `n_PREA <= n_REFab + n_RFMab` 안전 검사가 기본
       *   구성에서 조용히 없어진다 — 방어선이 있다고 착각하게 된다.
       *   실증: `-p MemorySystem.DRAM.drampower_enable=false` 로 실행하면
       *   9 종이 출력에서 사라졌다.
       ******************************************************************/
      register_stat(s_refpb_prea_fallback).name("refpb_prea_preq_evals");
      register_stat(s_n_prea).name("n_PREA");
      register_stat(s_n_pre_cmd).name("n_PRE_cmd");
      register_stat(s_refpb_pair_applied).name("refpb_pair_applied");
      register_stat(s_reserve_blocked_cycles).name("refpb_reserve_blocked_cycles");
      register_stat(s_reserve_leaked).name("refpb_reserve_leaked");
      register_stat(s_refpb_bank_timing).name("refpb_bank_timing_applied");
      // ⚠ [B-1 교차검증 CD-4] 미지정(-1) REFpb 검사의 기대값이 상수 16 으로 하드코딩됐던
      //   것은 참조하던 stat 이 **존재하지 않았기** 때문이다. 그 stat 을 낸다.
      //   ⚠⚠ 이 등록을 한 번 유실한 적이 있다 — 변이시험이 도는 중에 이 파일을 편집했고
      //     하네스가 .mutbak 으로 복원하며 덮어썼다. 그런데 불변식 파일은 SRCS 가 아니라
      //     살아남아, **불변식이 없는 stat 을 assert 하는** 상태로 V-10 이 RED 가 됐다.
      //     (그 상태에서 prove_cross_derivation.py 는 기준선을 확인하지 않으므로 모든
      //      변이를 "검출" 로 세어 7/7 을 찍었다 — 검출력 0 인데 100% 보고.)
      m_bank_per_rank = banks_per_rank();
      register_stat(m_bank_per_rank).name("org_bank_per_rank");
      // [B-1 교차검증 HC-07] 쌍 크기도 낸다 — 불변식이 2 를 리터럴로 박지 않게 한다.
      m_pair_size_stat = m_pair_size;
      register_stat(m_pair_size_stat).name("org_pair_size");
      // [P7] 배수를 stat 으로 낸다 — 결과가 어느 refresh 주기로 나왔는지 스스로 설명한다.
      register_stat(s_refresh_rate_multiplier).name("refresh_rate_multiplier");
      // [WEB-23] IDD6 basis 비율과 실제 적용 스케일. 1.0/1.0 이면 종전과 동일.
      //   0 < fraction < 1 이면 혼합 구간이고, 그 실행의 idd6_* 는 [EST] 다.
      register_stat(s_idd6_basis_max_fraction).name("idd6_basis_max_fraction");
      register_stat(s_idd6_scale_applied).name("idd6_scale_applied");
      // [P7-04] 되먹임이 배수를 **실제로** 바꿨는가. 0 이면 폐루프가 열려 있다 —
      //   되먹임을 켰다는 config 만으로 닫혔다고 믿지 못하게 한다.
      register_stat(s_refresh_mult_changes).name("refresh_mult_changes");
      // [P7-09] PD/SR 전이. ⚠ **전력 게이트 앞에 둔다** — 프로토콜 카운터이므로
      //   `drampower_enable: false` 에서도 정책이 동작했는지 보여야 한다 (SR-03).
      /*** [P7-09] **세 배경 요율을 분리 관측 가능하게 만든다.**
       *
       * P4-H4 트립와이어가 요구한 첫 항목이 이것이다 —
       *   "ΣV·IDD2P = 5.415 mW / ΣV·IDD3P = 17.58 mW / ΣV·IDD2N = 32.22 mW
       *    (8533, dies=1) 세 배경 요율이 실제로 분리 관측되는가".
       *
       * 요율을 stat 으로 내면 **에너지 = 요율 x 잔류시간 x tCK** 를 외부에서
       * 검산할 수 있다. 그것이 없으면 PD 에너지가 맞는지 확인할 방법이 없고,
       * 골든은 코드가 내는 값을 그대로 고정할 뿐이다.
       *
       * ⚠ 이 요율은 **die 계수를 곱하지 않은 단일 die** 값이다. 실제 에너지는
       *   `m_k_bg` 를 곱하므로, 검산할 때 그 계수를 함께 써야 한다.
       *******************************************************************/
      register_stat(s_bg_rate_idd2n).name("bg_rate_mW_IDD2N");
      register_stat(s_bg_rate_idd2p).name("bg_rate_mW_IDD2P");
      register_stat(s_bg_rate_idd3n).name("bg_rate_mW_IDD3N");
      register_stat(s_bg_rate_idd3p).name("bg_rate_mW_IDD3P");
      // [P5-07] RAAMMT hard block. 0 이면 그 상한이 이 실행에서 **구속하지 않았다**.
      register_stat(s_raa_block_cycles).name("raa_hard_block_cycles");
      register_stat(s_raa_block_engaged).name("raa_hard_block_engaged");
      register_stat(s_pde_issued).name("n_PDE");
      register_stat(s_pdx_issued).name("n_PDX");
      register_stat(s_sre_issued).name("n_SRE");
      register_stat(s_srx_issued).name("n_SRX");
      if (!m_drampower_enable) {
        return;
      }
      m_power_debug = param<bool>("power_debug").default_val(false);

      load_voltages();
      load_currents();

      const int n_ch = m_organization.count[m_levels["channel"]];
      const int n_ra = m_organization.count[m_levels["rank"]];
      m_power_stats.resize(n_ch * n_ra);
      m_refpb_needs_prea.assign(n_ch * n_ra, 0);
      for (int i = 0; i < n_ch; i++)
        for (int j = 0; j < n_ra; j++)
          m_power_stats[i * n_ra + j].rank_id = i * n_ra + j,
          m_power_stats[i * n_ra + j].cmd_counters.resize(m_cmds_counted.size(), 0);

      // ---- bank 레벨 커맨드 카운터 --------------------------------------
      // ⚠ **ACT-1 에만 건다.** m_command_meta 는 ACT-2 를 is_opening 으로 표시하지만
      //   timing_cons 의 nRC/nRCD/nRAS/nRRD/nFAW 는 전부 ACT-1 을 preceding 으로 건다.
      //   IDD0 은 tRC(= ACT-1 기준) 주기 전류이므로 n_ACT 는 ACT-1 개수여야 한다.
      //   update_powers 재귀는 scope 까지 내려가므로 둘 다 걸면 반드시 2회 발동한다.
      m_powers[m_levels["bank"]][m_commands["ACT-1"]] = [] (Node* n, int, const AddrVec_t&, Clk_t) {
        n->m_spec->m_power_stats[flat_rank_id(n->m_parent_node->m_parent_node)]
            .cmd_counters[m_cmds_counted("ACT")]++;
      };
      // [LOW-B] **대상 bank 가 실제로 열려 있을 때만** 센다. 닫힌 bank 에 대한 PRE 는
      //   전하를 쓰지 않으므로 IDD0 초과분을 청구해서는 안 된다.
      m_powers[m_levels["bank"]][m_commands["PRE"]] = [] (Node* n, int, const AddrVec_t&, Clk_t) {
        if (!bank_is_open(n)) return;
        n->m_spec->m_power_stats[flat_rank_id(n->m_parent_node->m_parent_node)]
            .cmd_counters[m_cmds_counted("PRE")]++;
      };
      // ⚠ RD16A/WR16A 도 **반드시** 건다. upstream DDR5.cpp:687-691 이 RDA/WRA 를
      //   빠뜨린 결함이 있다. auto-precharge 는 PRE 에너지도 쓰므로 PRE 카운터도 올린다.
      auto cnt_rd = [] (Node* n, int cmd, const AddrVec_t&, Clk_t) {
        auto& ps = n->m_spec->m_power_stats[flat_rank_id(n->m_parent_node->m_parent_node)];
        ps.cmd_counters[m_cmds_counted("RD")]++;
        if (cmd == m_commands["RD16A"]) ps.cmd_counters[m_cmds_counted("PRE")]++;
      };
      auto cnt_wr = [] (Node* n, int cmd, const AddrVec_t&, Clk_t) {
        auto& ps = n->m_spec->m_power_stats[flat_rank_id(n->m_parent_node->m_parent_node)];
        ps.cmd_counters[m_cmds_counted("WR")]++;
        if (cmd == m_commands["WR16A"]) ps.cmd_counters[m_cmds_counted("PRE")]++;
      };
      // [F7] auto-precharge 는 대상 bank 를 닫는다. 그것이 랭크의 **마지막** 개방이면
      //   랭크가 IDLE 로 내려가야 하는데, rank 레벨 람다가 없어 ACTIVE 에 갇혔다.
      //   오늘 도달 불가다 — 어떤 RowPolicy 도 RD16A/WR16A 를 생성하지 않는다.
      //   그러나 H-3 이 정확히 그 형태(도달 불가라 안 보이던 결함)로 SIGSEGV 였으므로
      //   미루지 않는다. 명시 PRE 와 **같은 술어**를 쓴다 (비대칭이 곧 결함이었다).
      auto rank_autopre = [] (Node* n, int, const AddrVec_t& addr, Clk_t clk) {
        const int bg = addr[m_levels["bankgroup"]];
        const int bk = addr[m_levels["bank"]];
        if (bg < 0 || bk < 0) return;              // auto-precharge 는 항상 주소가 있다
        if (!bank_is_open(n->m_child_nodes[bg]->m_child_nodes[bk])) return;
        auto& ps = n->m_spec->m_power_stats[flat_rank_id(n)];
        if (open_bank_count(n) == 1)
          enter_state(ps, PowerStats::PowerState::IDLE, clk);
      };
      m_powers[m_levels["rank"]][m_commands["RD16A"]] = rank_autopre;
      m_powers[m_levels["rank"]][m_commands["WR16A"]] = rank_autopre;

      m_powers[m_levels["bank"]][m_commands["RD16"]]  = cnt_rd;
      m_powers[m_levels["bank"]][m_commands["RD16A"]] = cnt_rd;
      m_powers[m_levels["bank"]][m_commands["WR16"]]  = cnt_wr;
      m_powers[m_levels["bank"]][m_commands["WR16A"]] = cnt_wr;

      // ---- rank 레벨 상태 전이 ------------------------------------------
      m_powers[m_levels["rank"]][m_commands["ACT-1"]] = [] (Node* n, int, const AddrVec_t&, Clk_t clk) {
        auto& ps = n->m_spec->m_power_stats[flat_rank_id(n)];
        if (open_bank_count(n) == 0) enter_state(ps, PowerStats::PowerState::ACTIVE, clk);
      };
      // ⚠ rank 레벨에도 같은 가드가 필요하다. 이미 닫힌 bank 에 PRE 가 오면
      //   open_bank_count 는 그대로인데 IDLE 전이가 일어나 배경 요율이 잘못 바뀐다
      //   (실측: spurious IDLE 2건 / 4 사이클).
      m_powers[m_levels["rank"]][m_commands["PRE"]] = [] (Node* n, int, const AddrVec_t& addr, Clk_t clk) {
        auto& ps = n->m_spec->m_power_stats[flat_rank_id(n)];
        // ⚠ **주소가 미지정(-1)일 수 있다.** RefreshManager 는
        //   `std::vector<int> addr_vec(m_levels.size(), -1)` 에 channel/rank 만 채워
        //   요청을 만들고(all_bank_refresh.cpp:46-48), REFpb preq(위 1872행)는 그
        //   형태를 **명시적으로 지원**하며 `m_commands["PRE"]` 를 반환한다.
        //   그것을 -1 검사 없이 인덱싱하면 wild read 후 SIGSEGV 다.
        //   오늘은 per-bank refresh 매니저가 없어 도달하지 않지만, P5-01 이 착지하는
        //   순간 발현한다 (P4 마무리 교차검증 H-3).
        const int bg = addr[m_levels["bankgroup"]];
        const int bk = addr[m_levels["bank"]];
        if (bg < 0 || bk < 0) {
          // 미지정 PRE 는 **랭크 범위 연산**으로 해석한다. bare return 을 쓰면
          //   랭크가 ACTIVE 에 갇혀 배경 요율이 틀린다 (실측: idle_cycles 64372 → 1).
          //   커맨드 카운터는 bank 레벨 람다가 열린 bank 수만큼 이미 올린다.
          if (open_bank_count(n) > 0) enter_state(ps, PowerStats::PowerState::IDLE, clk);
          return;
        }
        if (!bank_is_open(n->m_child_nodes[bg]->m_child_nodes[bk])) return;
        if (open_bank_count(n) == 1) enter_state(ps, PowerStats::PowerState::IDLE, clk);
      };
      // PREA 는 scope=rank 라 bank 람다가 안 불린다 -> 열린 bank 수만큼 PRE 를 보정.
      m_powers[m_levels["rank"]][m_commands["PREA"]] = [] (Node* n, int, const AddrVec_t&, Clk_t clk) {
        auto& ps = n->m_spec->m_power_stats[flat_rank_id(n)];
        const int open = open_bank_count(n);
        ps.cmd_counters[m_cmds_counted("PRE")] += open;
        if (open > 0) enter_state(ps, PowerStats::PowerState::IDLE, clk);
      };
      // all-bank refresh: 랭크 전체가 REFRESHING 이 되고 배경 적분이 멈춘다.
      auto ref_ab = [] (Node* n, int cmd, const AddrVec_t&, Clk_t clk) {
        auto& ps = n->m_spec->m_power_stats[flat_rank_id(n)];
        ps.cmd_counters[m_cmds_counted(cmd == m_commands["REFab"] ? "REFab" : "RFMab")]++;
        enter_state(ps, PowerStats::PowerState::REFRESHING, clk);
      };
      auto ref_ab_end = [] (Node* n, int, const AddrVec_t&, Clk_t clk) {
        enter_state(n->m_spec->m_power_stats[flat_rank_id(n)],
                    PowerStats::PowerState::IDLE, clk);
      };
      /*********************************************************************
       * [P7-09] power-down / self-refresh **전력 상태**
       *
       * ⚠ **PDE 의 목적지는 열린 bank 수가 정한다** — 그것이 IDD3P(active PD)와
       *   IDD2P(precharge PD)를 가르는 유일한 축이다. 하나로 합치면 두 IDD 항 중
       *   하나가 영원히 도달 불가가 되고, 그러면 그 항을 검증할 방법이 없다.
       *
       * ⚠ **PDX 의 복귀 목적지도 열린 bank 수가 정한다.** 무조건 IDLE 로 돌리면
       *   active power-down 에서 나온 랭크가 IDD2N 으로 계상돼 배경이 **낮아진다**
       *   (IDD3N 32.22 vs IDD2N — 열린 bank 가 있는데 닫힌 요율을 청구한다).
       *********************************************************************/
      m_powers[m_levels["rank"]][m_commands["PDE"]] = [] (Node* n, int, const AddrVec_t&, Clk_t clk) {
        auto& ps = n->m_spec->m_power_stats[flat_rank_id(n)];
        enter_state(ps, open_bank_count(n) > 0 ? PowerStats::PowerState::ACTIVE_PD
                                              : PowerStats::PowerState::PRECHARGE_PD, clk);
        n->m_spec->s_pde_issued++;
      };
      m_powers[m_levels["rank"]][m_commands["PDX"]] = [] (Node* n, int, const AddrVec_t&, Clk_t clk) {
        auto& ps = n->m_spec->m_power_stats[flat_rank_id(n)];
        enter_state(ps, open_bank_count(n) > 0 ? PowerStats::PowerState::ACTIVE
                                              : PowerStats::PowerState::IDLE, clk);
        n->m_spec->s_pdx_issued++;
      };
      m_powers[m_levels["rank"]][m_commands["SRE"]] = [] (Node* n, int, const AddrVec_t&, Clk_t clk) {
        auto& ps = n->m_spec->m_power_stats[flat_rank_id(n)];
        enter_state(ps, PowerStats::PowerState::SELF_REFRESH, clk);
        n->m_spec->s_sre_issued++;
      };
      m_powers[m_levels["rank"]][m_commands["SRX"]] = [] (Node* n, int, const AddrVec_t&, Clk_t clk) {
        auto& ps = n->m_spec->m_power_stats[flat_rank_id(n)];
        // self-refresh 진입 조건이 all-bank precharge 이므로 복귀는 항상 IDLE 이다.
        enter_state(ps, PowerStats::PowerState::IDLE, clk);
        n->m_spec->s_srx_issued++;
      };

      m_powers[m_levels["rank"]][m_commands["REFab"]]     = ref_ab;
      m_powers[m_levels["rank"]][m_commands["RFMab"]]     = ref_ab;
      m_powers[m_levels["rank"]][m_commands["REFab_end"]] = ref_ab_end;
      m_powers[m_levels["rank"]][m_commands["RFMab_end"]] = ref_ab_end;
      // per-bank refresh: **랭크 상태를 건드리지 않는다.** 대상 bank 쌍만 닫히고
      //   나머지 bank 의 배경 적분은 계속 돈다 -> 에너지는 **차분**으로 계산한다.
      auto ref_pb = [] (Node* n, int cmd, const AddrVec_t&, Clk_t) {
        auto* sp = n->m_spec;
        const int fr = flat_rank_id(n);
        if (fr < (int)sp->m_refpb_needs_prea.size() && sp->m_refpb_needs_prea[fr]) {
          sp->s_refpb_prea_fallback++;
          sp->m_refpb_needs_prea[fr] = 0;
        }
        auto& ps = n->m_spec->m_power_stats[flat_rank_id(n)];
        const bool is_ref = (cmd == m_commands["REFpb"]);
        ps.cmd_counters[m_cmds_counted(is_ref ? "REFpb" : "RFMpb")]++;
        // [§5.1-10] 이 시점의 랭크 상태가 그 창의 배경 요율을 정한다.
        //   update_powers 가 update_states 앞에 오지만 REFpb 는 랭크 상태를
        //   바꾸지 않으므로 여기서 읽는 값이 곧 그 창의 상태다.
        if (ps.cur_power_state == PowerStats::PowerState::IDLE)
          ps.cmd_counters[m_cmds_counted(is_ref ? "REFpb_idle" : "RFMpb_idle")]++;
      };
      m_powers[m_levels["rank"]][m_commands["REFpb"]] = ref_pb;
      m_powers[m_levels["rank"]][m_commands["RFMpb"]] = ref_pb;

      // ---- stat 등록 (resize 이후 단 한 번. register_stat 이 원소 참조를 잡는다) ----
      register_stat(s_total_background_energy).name("total_background_energy");
      register_stat(s_total_cmd_energy).name("total_cmd_energy");
      register_stat(s_total_energy).name("total_energy");
      register_stat(s_avg_power_mW_per_channel).name("avg_power_mW_per_channel");
      register_stat(s_pJ_per_bit).name("pJ_per_bit");
      register_stat(s_neg_delta_clamped).name("idd_negative_delta_clamped");
      // [M6] 앵커 전제가 실제로 성립했는지 — 주석이 아니라 출력으로.
      register_stat(m_power_anchor_valid).name("power_anchor_valid");
      // [P4-15] max->typical 스케일. 1.0 이 아니면 절대값이 [EST] 다 (V-06 (b)).
      register_stat(m_idd_scale).name("idd_scale_applied");
      register_stat(s_refpb_energy_unvalidated).name("refpb_energy_unvalidated");
      register_stat(m_idd_set_edvfsc).name("idd_set_is_edvfsc");
      register_stat(s_refab_amplitude_borrowed).name("rfm_amplitude_borrowed_from_idd5");
      // [P4-11] 항별 에너지 분해 (nJ). P4-17 열 계산과 논문 breakdown 의 입력.
      register_stat(s_e_background).name("energy_nJ_background");
      register_stat(s_e_refab).name("energy_nJ_refab");
      register_stat(s_e_act).name("energy_nJ_act");
      register_stat(s_e_pre).name("energy_nJ_pre");
      register_stat(s_e_rd).name("energy_nJ_rd");
      register_stat(s_e_wr).name("energy_nJ_wr");
      register_stat(s_e_refpb).name("energy_nJ_refpb");
      // [H3] 어느 die 계수가 실제로 적용됐는지 — 84% 차이를 내는 선택이므로 노출한다.
      register_stat(m_dies_per_rank).name("dies_per_rank_applied");
      register_stat(m_k_bg).name("die_scale_background");
      // [R-02] 실제로 쓴 IDD 세트의 die 폭. 결과 파일에 남아야 한다 —
      //   x8 세트와 x16 세트는 access 전력이 24~33 % 다르고, 어느 쪽을 썼는지
      //   모르면 그 차이가 "그냥 다른 숫자" 로 읽힌다.
      register_stat(m_idd_bus_width).name("idd_bus_width");
      register_stat(m_k_cmd).name("die_scale_access");
      // [H4] 온도가 IDD6 에 어떻게 반영됐는지. 에너지 항은 도달 불가지만 보간
      //   자체는 이 stat 으로 게이트할 수 있다 (P4-10 DoD).
      for (int i = 0; i < m_voltages.size(); i++)
        register_stat(s_idd6_mA[i]).name("idd6_mA_{}", std::string(m_voltages(i)));
      for (int i = 0; i < m_voltages.size(); i++)
        register_stat(s_rail_energy[i]).name("rail_energy_nJ_{}", std::string(m_voltages(i)));
      // [P4-11] 에너지 항을 구동하는 커맨드 수. 이것이 없어서 교차검증이 n_ACT/n_PRE 를
      //   에너지 잔차의 정수 피팅으로 복원해야 했다. 어떤 항이 "구동 카운터 0" 이라
      //   검증되지 않았는지를 결과 파일만 보고 판정할 수 있어야 한다.
      for (auto& ps : m_power_stats) {
        for (int c = 0; c < m_cmds_counted.size(); c++)
          register_stat(ps.cmd_counters[c]).name("n_{}_rank{}",
                                                 std::string(m_cmds_counted(c)), ps.rank_id);
        register_stat(ps.total_energy).name("total_energy_rank{}", ps.rank_id);
        register_stat(ps.active_cycles).name("active_cycles_rank{}", ps.rank_id);
        register_stat(ps.idle_cycles).name("idle_cycles_rank{}", ps.rank_id);
        register_stat(ps.refreshing_cycles).name("refreshing_cycles_rank{}", ps.rank_id);
        /*** [P7-09] `_not_modeled` 접미사를 **떼었다.**
         *
         * 원래 주석: "아래 셋은 현재 구조적으로 0 이다 (H4: PDE/PDX/SRE/SRX 미선언).
         *   '랭크가 PD 에 안 갔다' 와 'PD 가 미구현이다' 를 독자가 구분할 수 있도록
         *   이름에 not_modeled 를 박는다. P7 에서 구현되면 이름을 바꿀 것."
         *
         * PD 두 항은 P7-09 로 **구현됐다** — `RankPowerDown` 정책이 PDE 를 내고
         * 장치가 열린 bank 수에 따라 ACTIVE_PD / PRECHARGE_PD 로 나눈다.
         *
         * ⚠ **self-refresh 는 다르다.** SRE 커맨드는 구현했지만 **컨트롤러와의
         *   상호작용을 모델링하지 않았다** — SR 중에는 장치가 스스로 refresh 하고
         *   컨트롤러는 REF 를 보내면 안 되는데, refresh 매니저는 자기 일정을 계속
         *   돌린다. 그래서 이름에 `_unmodeled_refresh_interaction` 을 남긴다.
         *   기본 정책은 SR 진입이 **꺼져 있다**.
         ******************************************************************/
        register_stat(ps.precharge_pd_cycles).name("precharge_pd_cycles_rank{}", ps.rank_id);
        register_stat(ps.active_pd_cycles).name("active_pd_cycles_rank{}", ps.rank_id);
        register_stat(ps.self_refresh_cycles)
            .name("self_refresh_cycles_rank{}_unmodeled_refresh_interaction", ps.rank_id);
      }
    };

    /**********************************************************************
     * [P4-05] 전압 로드. 레일별 오버라이드 허용 (voltage.VDD2H: 1.0 등).
     *********************************************************************/
    void load_voltages() {
      m_voltage_vals.resize(m_voltages.size(), -1);

      // [LOW-J] v_min/v_max 는 파싱되고도 아무도 읽지 않았다 -> 범위 가드가 없어
      //   `voltage.VDD2H: -1.0` 이 **음수 전력**(-291.96 mW)을 경고 없이 인쇄했다.
      //   동시에 전압 코너를 1급 sweep 축으로 만든다: 전 레일 min<->max 는 +-5.3% 밴드다.
      const std::string corner = param_group("voltage").param<std::string>("corner")
                               .default_val(std::string("typ"));
      m_voltage_corner = corner;
      if (corner != "typ" && corner != "min" && corner != "max") {
        throw ConfigurationError("{}: unknown voltage.corner '{}'. Expected typ | min | max.",
                                 get_name(), corner);
      }

      for (int i = 0; i < m_voltages.size(); i++) {
        const std::string rail(m_voltages(i));
        auto it = voltage_presets.find(rail);
        if (it == voltage_presets.end()) {
          throw ConfigurationError("{}: voltage preset for rail '{}' missing", get_name(), rail);
        }
        const auto& vp = it->second;
        m_voltage_vals(i) = (corner == "min") ? vp.v_min
                          : (corner == "max") ? vp.v_max
                                              : vp.v_typ;
        // ⚠ **double 이어야 한다.** float 로 받으면 `-p voltage.VDD2H=1.05` 처럼
          //   기본값과 같은 값을 명시하는 것만으로도 total_energy 가 상대 3.7e-8
          //   움직여 Layer 2 독립 재계산 허용치(1e-8)를 넘는다.
          if (auto v = param_group("voltage").param<double>(rail).optional()) {
          // 명시적 오버라이드는 허용하되 데이터시트 범위 밖이면 거부한다.
          //   sweep 은 voltage.corner 로 하고, 그 밖의 값은 의도를 밝혀야 한다.
          if (*v <= 0.0) {
            throw ConfigurationError(
                "{}: voltage.{} = {} must be positive - a non-positive rail voltage produces "
                "negative energy, which the model would report as a clean negative mW figure.",
                get_name(), rail, *v);
          }
          if (*v < vp.v_min || *v > vp.v_max) {
            m_logger->warn(
                "{}: voltage.{} = {} is outside the datasheet range [{}, {}]. Results are "
                "extrapolated beyond the qualified operating window - label them [EST]. "
                "For corner analysis prefer voltage.corner: min | max.",
                get_name(), rail, *v, vp.v_min, vp.v_max);
          }
          m_voltage_vals(i) = *v;
          m_voltage_overridden = true;
        }
      }
    };

    /**********************************************************************
     * [P4-05/09] IDD 로드 + **window 검증**.
     *
     * `window` 는 데이터가 들고 있는 "이 전류를 어느 시간 창에 곱하는가" 다.
     * 로더가 그것을 에너지 식의 기대와 대조하므로, `IDD5AB x nRFCab` 같은
     * 차원 오류가 구조적으로 불가능해진다 (그 조합은 18.6배 과소계상한다).
     *********************************************************************/
    void load_currents() {
      m_current_vals.resize(m_currents.size(), -1);
      m_current_is_max.assign(m_currents.size(), 0);

      const std::string set_id = param_group("current").param<std::string>("preset").required();
      auto pit = idd_presets.find(set_id);
      if (pit == idd_presets.end()) {
        std::string avail;
        for (const auto& [k, _] : idd_presets) avail += (avail.empty() ? "" : ", ") + k;
        throw ConfigurationError("{}: unknown current preset '{}'. Available: {}",
                                 get_name(), set_id, avail);
      }

      // [M5] **동작점 대조.** window 컬럼은 "이 전류를 어느 시간 창에 곱하는가" 를
      //   지키지만, 그 전류가 애초에 이 구성의 값인지는 아무도 확인하지 않았다.
      //   실측: 9600 BG 세트를 3200 16B E-DVFSC config 에 물려도 경고 하나 없이
      //   528.32 mW / 10.319 pJ/bit 이 나왔다.
      {
        auto mit = idd_set_meta.find(set_id);
        if (mit == idd_set_meta.end()) {
          throw ConfigurationError(
              "{}: IDD preset '{}' has no operating-point metadata. Regenerate "
              "LPDDR5X_presets.inc (python3 scripts/gen_presets.py).", get_name(), set_id);
        }
        const auto& meta = mit->second;
        const int cfg_rate = m_timing_vals("rate");
        const std::string cfg_bm(bank_mode_name(m_bank_mode));
        const int cfg_density = m_organization.density;
        const bool allow = param_group("current").param<bool>("allow_operating_point_mismatch")
                         .default_val(false);
        std::vector<std::string> bad;
        if (meta.rate != cfg_rate)
          bad.push_back(fmt::format("rate {} vs config {}", meta.rate, cfg_rate));
        if (cfg_bm != meta.bank_mode)
          bad.push_back(fmt::format("bank mode {} vs config {}", meta.bank_mode, cfg_bm));
        if (meta.density_Mb != cfg_density)
          bad.push_back(fmt::format("density {} Mb vs config {} Mb",
                                    meta.density_Mb, cfg_density));

        // ─── [R-02 / ERRATA E-15] 버스 폭 대조 + k_cmd 확정 ─────────────────
        //   ⚠ config 쪽 대응값은 `org.dq` 가 **아니다**. byte_slice 에서 `org.dq` 는
        //     **채널** 폭이고 die 폭은 그것을 die 수로 나눈 값이다. 그 구별을 놓치면
        //     x8 세트를 dies=2 구성에 물릴 때 "16 vs 8 불일치" 로 오판한다.
        const int cfg_die_width = (m_die_arrangement == "byte_slice")
                                ? m_organization.dq / m_dies_per_rank
                                : m_organization.dq;
        if (meta.bus_width != cfg_die_width)
          bad.push_back(fmt::format(
              "IDD table bus width x{} vs config die width x{} "
              "(org.dq {} / dies_per_rank {} under arrangement '{}')",
              meta.bus_width, cfg_die_width, m_organization.dq, m_dies_per_rank,
              m_die_arrangement));
        m_idd_bus_width = meta.bus_width;

        // `k_cmd` 를 **여기서** 확정한다 — set_organization() 시점에는 preset 을
        //   모르므로 정할 수 없다 (읽기-순서 버그를 다섯 번 겪은 자리).
        if (m_die_arrangement == "byte_slice" && !m_k_cmd_resolved) {
          if (meta.bus_width == 8) {
            // ★ x8 세트는 **die 1 개**의 전류다. die 가 채널을 나눠 덮으므로 배경도
            //   접근도 **똑같이** die 수만큼 곱한다 — 스칼라 보정이 불필요해진다.
            //   이것이 R-02 의 요점이다: 종전엔 x16 표에 `k_cmd = 1` 을 두어
            //   VDD2H 를 24~33 %, VDD1 을 60~89 % 과소평가했다 (E-15 (2)).
            m_k_cmd = (double)m_dies_per_rank;
          } else {
            // x16 세트 + byte_slice = **폭 불일치**다. 위 `bad` 에 이미 들어갔으므로
            //   `allow_operating_point_mismatch` 없이는 여기 도달하지 않는다.
            //   도달했다면 사용자가 명시적으로 허용한 것이므로 종전 해석(k_cmd=1)을
            //   유지하되, 그 값이 **틀렸다는 것**을 경고문이 말한다.
            m_k_cmd = 1.0;
          }
          m_k_cmd_resolved = true;
        }
        // [F6] `edvfsc` / `temp_grade` 는 저장만 하고 아무도 대조하지 않았다.
        //   config 에 대응 필드가 없으므로 자동 대조는 불가하지만, **어떤 세트를
        //   썼는지는 결과 파일에 남아야 한다** — E-DVFSC 세트는 전혀 다른 DVFS
        //   동작점의 값이고, 그것을 모르고 인용하면 3배 낮은 전력이 그냥 낮은 전력으로
        //   읽힌다 (3차 검증 F6).
        m_idd_set_edvfsc = meta.edvfsc ? 1 : 0;
        m_idd_set_grade = meta.temp_grade;
        if (meta.edvfsc) {
          m_logger->warn(
              "{}: IDD preset '{}' is an **Enhanced DVFSC** table. Its currents describe a "
              "different DVFS operating point (VDD2H load moves to VDD2L), so absolute power "
              "from this run is not comparable to a non-E-DVFSC run at the same data rate. "
              "The rail breakdown is the meaningful output here, not the total.",
              get_name(), set_id);
        }
        if (!bad.empty()) {
          auto msg = fmt::format(
              "{}: IDD preset '{}' was measured at a different operating point than this "
              "configuration ({}). IDD currents are operating-point specific - read current "
              "scales with data rate and bank mode, refresh current with density - so mixing "
              "them produces numbers that look authoritative and are not. Pick a matching "
              "preset, or set current.allow_operating_point_mismatch: true and label every "
              "resulting figure [EST].",
              get_name(), set_id, fmt::join(bad, "; "));
          if (!allow) throw ConfigurationError("{}", msg);
          m_operating_point_mismatch = true;
          m_logger->warn("{} (proceeding: allow_operating_point_mismatch)", msg);
        }
      }

      // 에너지 식이 각 상태에 기대하는 창. 데이터와 다르면 즉시 실패한다.
      static const std::map<std::string, IddWindow> expect = {
        {"IDD0",   IddWindow::tRC_decomposed},
        {"IDD2N",  IddWindow::per_cycle_background},
        {"IDD2NS", IddWindow::per_cycle_background},
        {"IDD2P",  IddWindow::per_cycle_background},
        {"IDD2PS", IddWindow::per_cycle_background},
        {"IDD3N",  IddWindow::per_cycle_background},
        {"IDD3P",  IddWindow::per_cycle_background},
        {"IDD4R",  IddWindow::per_burst_nBLmin},
        {"IDD4W",  IddWindow::per_burst_nBLmin},
        {"IDD5",   IddWindow::tRFCab_burst},
        {"IDD5AB", IddWindow::tREFI_avg},
        {"IDD5PB", IddWindow::tREFIpb_avg},
      };
      for (const auto& [state, rails] : pit->second) {
        auto e = expect.find(state);
        for (const auto& [rail, entry] : rails) {
          if (e != expect.end() && entry.window != e->second) {
            throw ConfigurationError(
                "{}: IDD preset '{}' state {} rail {} declares a window that the energy "
                "formula does not expect. The window column exists precisely so that a "
                "current is never multiplied by the wrong time span "
                "(IDD5AB x nRFCab under-counts refresh energy 18.6x).",
                get_name(), set_id, state, rail);
          }
          const std::string key = state + "_" + rail;
          // ImplDef 에는 contains 가 없다. 선언된 이름 집합을 한 번 만들어 확인한다.
          static const std::set<std::string> known = [] {
            std::set<std::string> k;
            for (int i = 0; i < m_currents.size(); i++) k.insert(std::string(m_currents(i)));
            return k;
          }();
          if (known.count(key)) {
            m_current_vals(key) = entry.current_mA;
            // [P4-15] 데이터시트 max 인지 기록한다 — max->typical 스케일의 적용 대상.
            m_current_is_max[m_currents(key)] = entry.is_max ? 1 : 0;
          }
        }
      }

      // IDD6(T) — **구간별 지수 보간**. 단일 지수는 +-5% 를 달성할 수 없다 (실측
      //   VDD1 27.5% / VDD2H 20.6%, 잔차 부호가 S자). 측정점을 정확히 재현하고
      //   [REF] §5.3 의 "선형 보간 금지" 요구도 만족한다.
      const std::string t6_set = param_group("current").param<std::string>("idd6_preset")
                              .default_val(std::string("DSA_8Gb_WT"));
      if (auto t = param_group("current").param<float>("temperature_C").optional()) {
        m_temperature_C = *t;
        m_temperature_C_explicit = true;
      }
      {
        const std::string x = param_group("current").param<std::string>("idd6_extrapolation")
                            .default_val(std::string("reject"));
        if      (x == "reject")          m_idd6_extrap = Idd6Extrap::Reject;
        else if (x == "clamp")           m_idd6_extrap = Idd6Extrap::Clamp;
        else if (x == "global_B")        m_idd6_extrap = Idd6Extrap::GlobalB;
        else if (x == "last_segment_B")  m_idd6_extrap = Idd6Extrap::LastSegmentB;
        else throw ConfigurationError(
            "{}: unknown current.idd6_extrapolation '{}'. Expected "
            "reject | clamp | global_B | last_segment_B.", get_name(), x);
      }
      auto t6 = idd6_presets.find(t6_set);
      if (t6 == idd6_presets.end()) {
        throw ConfigurationError("{}: unknown idd6_preset '{}'", get_name(), t6_set);
      }
      for (int i = 0; i < m_voltages.size(); i++) {
        const std::string rail(m_voltages(i));
        const std::string key = "IDD6_" + rail;
        auto rit = t6->second.find(rail);
        if (rit == t6->second.end()) {
          // 표에 그 레일의 온도 계열이 없으면 IDD2N 플로어를 쓴다. 두 경우가 있다:
          //   (a) [DS-C] automotive 표는 그 두 레일의 **온도 계열을 주지 않는다.**
          //       ⚠ **[2026-08-27 정정]** 종전 주석은 "표에 **아예 없다**" 였고 그것은
          //       거짓이다: Table 9 는 25 C 행에서만 `(See Note 4)` 로 비우고
          //       **95/105/125 C 행에는 `IDD62L VDD2L = 0.20` / `IDD6Q VDDQ = 0.60` 을
          //       인쇄한다.** 그런데 같은 표의 Note 4 는 축자로 "VDD2L and VDDQ power
          //       rails are not used during power-down self refresh." 다 — **데이터시트가
          //       자기모순**이다. 25 C 점이 없어 곡선을 세울 수 없고 스펙이 "안 쓴다" 고
          //       적으므로 **플로어를 쓰는 동작은 그대로 옳다** — 사유만 정정한다.
          //   (b) [M4] VDD2L/VDDQ 는 **의도적으로 제외**했다 — 0.01/0.03 은 데이터시트
          //       표기 하한이고 85C 의 0.2/0.6 은 IDD2N 과 같은 플로어라, 그 둘을
          //       지수로 이으면 B=0.1498/C 가 나와 125C 에서 VDDQ 240 mA(플로어의
          //       400배, IDD4R 읽기전류의 2배)를 예측한다. `idd6_temp.csv` 가
          //       "계단 함수로 다루라"고 명시한 그대로 IDD2N 을 쓴다.
          m_current_vals(key) = m_current_vals("IDD2N_" + rail);
          continue;
        }
        auto mit2 = idd6_interp.find({t6_set, rail});
        const std::string mode = (mit2 != idd6_interp.end()) ? mit2->second : "exp";
        m_current_vals(key) = interp_idd6(rit->second, m_temperature_C, rail, t6_set, mode);
      }
      /**********************************************************************
       * [WEB-23 / 감사 AUD-IT-03] IDD6 의 **basis 는 온도에 따라 다르다.**
       *
       * ⚠ 이 자리에 한때 다음이 있었다:
       *     // IDD6 도 같은 데이터시트 max 전제에서 온 값이다 (P4-15 스케일 대상).
       *     m_current_is_max[m_currents(key)] = 1;      // <- 온도 무조건 1
       *   **그 주석은 T < 85 C 에서 거짓이다.** [DS-A] Table 18/21 Note 1 축자:
       *     "IDD6 **25/45/65 C is the typical value** in the distribution with nominal
       *      VDD and a **reference-only** value. IDD6 **85 C is the maximum** IDD
       *      guaranteed value considering the worst-case conditions of process,
       *      temperature, and voltage."
       *   즉 T <= 65 의 IDD6 는 **이미 typical** 이다. 거기에 P4-15 의 max->typical
       *   스케일(k)을 곱하면 **이중 할인**이다 — `IDD4RQ` 에서 고친 것과 **같은 결함**이
       *   IDD6 에 남아 있었다. 실측으로 확인: `temperature_C=25, idd_scale=0.8` 에서
       *   `idd6_mA_VDD2H` 가 0.42 -> **0.336** (데이터시트 typical 값의 0.8배).
       *
       *   ⚠ 골든이 구조적으로 못 잡았다: `lp5x_power_temp35` 는 `temperature_C: 35` 인데
       *     `idd_scale` 이 없고, `lp5x_power_idd_scale08` 은 `idd_scale: 0.8` 인데
       *     temperature 가 기본 85 다. **두 축을 동시에 켠 골든이 없었다.**
       *     -> `lp5x_power_temp25_scale08` 신설 + 아래 stat 으로 노출한다.
       *
       * ## 어떻게 고치는가 — 비율 스케일
       *
       *   basis 경계는 **데이터**에서 온다 (`params/idd6_temp.csv` 의 `basis` 컬럼 ->
       *   `idd6_basis[set] = {t_typ_hi, t_max_lo}`). max-basis 비율 f 를 정의한다:
       *
       *     T <= t_typ_hi            -> f = 0   (순수 typ. 스케일하지 않는다)
       *     T >= t_max_lo            -> f = 1   (max. 전량 스케일)
       *     t_typ_hi < T < t_max_lo  -> f = (T - t_typ_hi) / (t_max_lo - t_typ_hi)
       *
       *   마지막 구간은 **구간별 지수 보간이 그 두 점을 잇는 구간**이므로, 구간 진행률이
       *   곧 log 공간 혼합 가중이다. 적용 스케일은 `1 + f*(k-1)` — f=0 이면 1(무스케일),
       *   f=1 이면 k. 그래서 `m_current_is_max` 는 **0 으로 두고**(일반 루프가 건드리지
       *   않게) 여기서 명시적으로 곱한다.
       *
       *   ⚠ f 를 stat 으로 낸다 (`idd6_basis_max_fraction`). 혼합 구간에서 조용히
       *     부분 스케일하는 것이 가장 위험하다 — 그 사실이 결과 파일에 남아야 한다.
       *   ⚠ basis 미확인 세트(`{-1,-1}`, 예: [DS-C] automotive)는 **보수적으로 f=1**
       *     (종전 동작 = 전량 스케일)로 두고 stat 으로 구분한다. 데이터시트에서 basis 를
       *     확인하면 CSV 에 적으면 된다.
       *********************************************************************/
      {
        double f = 1.0;                     // 기본: basis 미확인 -> 종전 동작
        auto bit = idd6_basis.find(t6_set);
        if (bit != idd6_basis.end()) {
          const int t_typ_hi = bit->second.first;
          const int t_max_lo = bit->second.second;
          if (t_max_lo < 0) {
            f = 1.0;                        // max 점이 없다 -> 판정 불가, 보수적
          } else if (t_typ_hi < 0) {
            f = 1.0;                        // typ 점이 없다 -> 전부 max
          } else if (m_temperature_C <= (double)t_typ_hi) {
            f = 0.0;
          } else if (m_temperature_C >= (double)t_max_lo) {
            f = 1.0;
          } else {
            f = (m_temperature_C - (double)t_typ_hi)
              / ((double)t_max_lo - (double)t_typ_hi);
          }
        }
        // ⚠⚠ **여기서 스케일을 적용하면 안 된다.** 이 지점은 `set_powers()` 안이고
        //   `m_idd_scale` 은 **아직 읽히지 않았다** (그 param 은 아래 P4-15 블록에서
        //   읽는다). 처음에 여기서 곱했더니 `scale6` 이 항상 1.0 이었다 —
        //   **이 저장소에서 네 번째로 나온 같은 계열의 순서 버그**다
        //   (MR4 param / I7-PD 배치 / m_blocked 초기화 / 이것).
        //   여기서는 **f 만 확정**하고, 실제 곱셈은 P4-15 블록에서 한다.
        s_idd6_basis_max_fraction = f;
        // ⚠ **아래 basis 경고문이 온도를 인용한다.** 종전 판은 `[DS-A] Table 18/21 Note 1:
        //   25/45/65 C are typical ..., 85 C is the maximum` 을 **하드코딩**했다. 그래서
        //   `idd6_preset=DSC_16Gb_AUT` (basis {25, 95}) 로 돌리면 경고가 **틀린 사실을
        //   말했다** — DS-A 의 온도를 DSC 실행에 인쇄했다. 실제 사다리를 넘겨 준다.
        s_idd6_basis_t_typ = (bit != idd6_basis.end()) ? bit->second.first  : -1;
        s_idd6_basis_t_max = (bit != idd6_basis.end()) ? bit->second.second : -1;
        s_idd6_basis_set   = t6_set;
        for (int i = 0; i < m_voltages.size(); i++) {
          const std::string key = "IDD6_" + std::string(m_voltages(i));
          // 일반 스케일 루프에서 **제외**한다 — P4-15 블록이 basis 가중으로 직접 적용한다.
          m_current_is_max[m_currents(key)] = 0;
          s_idd6_mA[i] = m_current_vals(key);
        }
      }

      // [P7-09] 배경 요율 ΣV·IDD (단일 die, mW). 트립와이어가 요구한 분리 관측.
      //   ⚠ **여기서 계산한다** — IDD 스케일(P4-15)과 코너 보정 **전**의 값이므로,
      //   `idd_scale != 1` 이나 voltage corner 를 켜면 실제 에너지의 요율과
      //   갈라진다. 그 경우 아래 s_* 는 **명목 요율**이고 검산에 쓸 수 없다.
      //   -> 스케일 적용 후에 다시 계산하도록 아래로 미룬다. 여기서는 안 한다.

      // 전 항목이 채워졌는지 — -1 방치는 D4 계열의 조용한 오류다
      for (int i = 0; i < m_currents.size(); i++) {
        if (m_current_vals(i) < 0) {
          throw ConfigurationError(
              "{}: current '{}' was not provided by preset '{}'. Every (state, rail) pair "
              "must be present - a missing one silently zeroes that term of the energy sum.",
              get_name(), std::string(m_currents(i)), set_id);
        }
      }

      /********************************************************************
       * [P4-15] IDD max -> typical 스케일.
       *
       * [REF] §0.2 가 경고하듯 데이터시트 IDD 는 **worst-case max** 다
       * (IDD4RQ 제외).
       * ⚠ 한때 이 주석이 *"params/idd.csv 의 432 행이 전부 `is_max=true` 다"* 라고
       *   적었고 그것이 사실이었는데, **그 사실 자체가 결함이었다** (2026-08-23, X-08).
       *   데이터시트 Note 4 는 IDD4RQ 를 *"reference only. **Typical value**"* 로 적으므로
       *   IDD4R/VDDQ 는 처음부터 `is_max=false` 여야 했다 — 아래 스케일 로직이
       *   `is_max=false` 를 "이미 typical 이므로 제외" 로 쓰기 때문에, `true` 인 동안은
       *   `idd_scale=0.8` 이 그 값에 **이중 적용**됐다. 현재 528 행 중 11 행이 false 다.
       * "max IDD ~= 실제 typical 소비" 라는 상쇄가 우연히 맞은 것일 수 있으므로,
       * Grace 앵커 일치의 해석 전체가 이 계수에 걸려 있다.
       *
       * ## 왜 CSV 에 굽지 않고 **런타임 축**으로 두는가
       *
       * k 는 데이터가 아니라 **sweep 축**이다. CSV 에 구우면
       *   (a) `gen_presets.py` 의 앵커 검산(sum V*IDD4R vs [REF] §0.2 +-0.5%)이
       *       거부한다 — 그리고 그것은 **옳은 동작**이다. CSV 는 원본 데이터이고
       *       [REF] §0.2 를 재현해야 한다. 그 검사를 완화하면 원본 오염을 못 잡는다.
       *   (b) single source of truth 가 둘로 갈린다.
       *
       * 물리 정합 검사(단조성 / 음수 차분 / refresh 창)는 **균일 스케일에 불변**이라
       * 완화할 필요가 없다 — 양변이 같이 k 배 되기 때문이다 (실측 확인).
       * 따라서 완화해야 할 것은 앵커 검산뿐이고, 그것은 런타임에서 하면 애초에
       * 마주치지 않는다.
       *
       * ## 무엇에 적용하는가
       *
       * `is_max=true` 인 행에만 적용한다. **균일 스케일이 아니다** — IDD4R/VDDQ
       * 11 행은 데이터시트가 typical 이라고 적으므로 제외된다 (위 참조).
       * typical 이 등재된 행이 더 생기면 그 행도 스케일하지 않는다.
       * IDD6 도 함께 스케일한다 (같은 max 전제에서 온 값이다).
       *
       * ## 결과 라벨
       *
       * k != 1 인 실행의 절대값은 **[EST]** 다. `idd_scale_applied` stat 으로
       * 노출해 결과 파일만 보고 판정할 수 있게 한다 (V-06 (b)).
       *******************************************************************/
      m_allow_edvfsc_refresh = param_group("current")
          .param<bool>("allow_edvfsc_refresh_mismatch").default_val(false);
      m_idd_scale = param_group("current").param<double>("idd_scale").default_val(1.0);
      if (m_idd_scale <= 0.0) {
        throw ConfigurationError(
            "{}: current.idd_scale = {} must be positive.", get_name(), m_idd_scale);
      }
      if (m_idd_scale != 1.0) {
        for (int i = 0; i < m_currents.size(); i++) {
          // `is_max=false` 인 항목은 이미 typical 이므로 스케일하지 않는다.
          if (!m_current_is_max[i]) continue;
          m_current_vals(i) *= m_idd_scale;
          m_n_scaled_currents++;
        }
        // [WEB-23] IDD6 는 **basis 가중**으로 스케일한다 — 일반 루프는 위에서
        //   `m_current_is_max[IDD6_*] = 0` 으로 제외했다. 이유와 유도는 set_powers()
        //   안의 `idd6_basis` 블록 주석 참조 (감사 AUD-IT-03).
        {
          const double f6 = s_idd6_basis_max_fraction;
          const double scale6 = 1.0 + f6 * (m_idd_scale - 1.0);
          s_idd6_scale_applied = scale6;
          for (int i = 0; i < m_voltages.size(); i++) {
            const std::string key = "IDD6_" + std::string(m_voltages(i));
            m_current_vals(key) *= scale6;
            s_idd6_mA[i] = m_current_vals(key);
          }
          if (f6 > 0.0 && f6 < 1.0) {
            m_logger->warn(
                "{}: current.temperature_C = {:.1f} sits in the IDD6 basis-transition zone "
                "of idd6_preset '{}', whose datasheet basis ladder is: <= {} C typical "
                "(reference-only), >= {} C maximum guaranteed. The interpolated IDD6 "
                "therefore BLENDS a typical-basis point with a maximum-basis point. "
                "current.idd_scale = {:.3f} is a max->typical conversion, so it is applied "
                "with weight f = {:.3f} (effective IDD6 scale {:.4f}), not in full. Neither "
                "zero nor full weight is exactly right here - label idd6_* from this run "
                "[EST], and prefer a temperature outside the transition zone when the "
                "scale sweep is what you are reporting. Before 2026-08-23 this run applied "
                "the FULL scale to a typical-basis value, i.e. a double discount.",
                get_name(), m_temperature_C, s_idd6_basis_set,
                s_idd6_basis_t_typ, s_idd6_basis_t_max, m_idd_scale, f6, scale6);
          }
        }
        m_logger->warn(
            "{}: current.idd_scale = {:.3f} applied to {} datasheet-max IDD values "
            "(preset '{}'). Absolute power and pJ/bit from this run are [EST] and are NOT "
            "comparable to the [REF] section 0.2 anchors, which are max-based by "
            "construction. Report them as a band against the k=1.0 run, never alone. "
            "The idd_scale_applied stat records this.",
            get_name(), m_idd_scale, m_n_scaled_currents, set_id);
      }

      /********************************************************************
       * [P7-09] 배경 요율 ΣV·IDD (단일 die, mW).
       *
       * ⚠ **IDD 스케일(P4-15) 과 전압 코너 보정이 끝난 뒤에 계산한다.** 앞에서
       *   계산하면 `idd_scale != 1` 이나 voltage corner 를 켠 실행에서 이 요율이
       *   실제 에너지의 요율과 갈라지고, 그러면 "에너지 = 요율 x 잔류시간 x tCK"
       *   검산이 조용히 틀린 답을 낸다.
       ********************************************************************/
      {
        auto rate = [&](const char* st) {
          double w = 0.0;
          for (int i = 0; i < m_voltages.size(); i++)
            w += m_voltage_vals(i) * m_current_vals(std::string(st) + "_"
                                                    + std::string(m_voltages(i)));
          return w;   // V x mA = mW
        };
        s_bg_rate_idd2n = rate("IDD2N");
        s_bg_rate_idd2p = rate("IDD2P");
        s_bg_rate_idd3n = rate("IDD3N");
        s_bg_rate_idd3p = rate("IDD3P");
      }
    };

    /**********************************************************************
     * 구간별 지수 보간: I(T) = I_k * exp(B_k * (T - T_k)), B_k = ln(I_{k+1}/I_k)/dT
     *
     * 측정 구간 안에서는 측정점을 **정확히** 재현한다 (실측 잔차 1.2e-14%).
     *
     * ⚠ 측정 범위 **밖**은 다르다. 마지막 구간(65-85C)의 B 는 0.0626/C 로 셋 중
     *   가장 가파르고, 그것으로 125C 를 외삽하면 VDD2H 85.75 mA 가 나온다 —
     *   [DS-C] automotive 실측 45.00 대비 **+90.6%** 다. `params/idd6_temp.csv` 는
     *   "DS-A 의 B 로 외삽하면 125C 를 과대평가하므로 DS-C 고온 구간 B 를 쓰라"고
     *   명시하는데, 구현은 그보다 **더 가파른** 값을 쓰고 있었다.
     *   게다가 이 오차의 방향은 논문의 SOCAMM 열 논거를 **강화**한다 —
     *   자기이익적 오차이므로 조용히 넘어가서는 안 된다.
     *
     *   그래서 기본 동작은 **거부**다. 외삽하려면 정책을 명시해야 한다:
     *     current.idd6_extrapolation: clamp | global_B | last_segment_B
     *   실측 오차 (125 C, [DS-C] 기준) — ⚠ **레일마다 순서가 뒤집힌다**:
     *
     *              global_B          last_segment_B     [DS-C] 125C
     *        VDD1   4.33 mA (-45.9%)  10.80 mA (+35.0%)   8.00 mA
     *        VDD2H 46.07 mA ( +2.4%)  85.75 mA (+90.6%)  45.00 mA
     *
     *   VDD2H 는 global_B 가 낫고 **VDD1 은 last_segment_B 가 낫다.**
     *   어느 정책도 두 레일을 동시에 만족시키지 못한다 — 그것이 4점 외삽의
     *   실제 불확실도다 (3차 검증 F-06). 레일별로 따로 보고할 것.
     *********************************************************************/
    enum class Idd6Extrap { Reject, Clamp, GlobalB, LastSegmentB };
    Idd6Extrap m_idd6_extrap = Idd6Extrap::Reject;

    double interp_idd6(const std::vector<std::pair<int, double>>& pts, double T,
                       const std::string& rail, const std::string& set_id,
                       const std::string& mode = "exp") const {
      if (pts.empty()) {
        // [LOW-I] 조용히 0 을 반환하면 IDD6 표 누락이 self-refresh 에너지를 통째로
        //   0 으로 만든다. 완전성 검사는 `< 0` 만 거부하므로 0 은 통과한다.
        throw ConfigurationError(
            "{}: IDD6 preset '{}' has an empty temperature series for rail {}. Returning a "
            "current of zero would silently remove all self-refresh energy for that rail.",
            get_name(), set_id, rail);
      }
      // ⚠ [F13] 아래쪽 끝도 **측정 범위 밖**이다. 한때 위쪽만 정책을 적용하고
      //   아래쪽은 경고도 없이 조용히 클램프했다 — `temperature_C=-40` 이 25 C 값을
      //   말없이 썼다. 저온 외삽은 고온만큼 위험하지는 않지만(누설이 줄어드는 방향),
      //   "정책이 적용되고 있다" 는 인상을 주면서 실제로는 아닌 상태가 문제다.
      if (T < pts.front().first) {
        if (m_idd6_extrap == Idd6Extrap::Reject) {
          throw ConfigurationError(
              "{}: current.temperature_C = {:.1f} is below the first measured point of "
              "IDD6 preset '{}' (rail {}, measured from {} C). Extrapolating below the "
              "measured range is less dangerous than above it - leakage falls - but it is "
              "still extrapolation. Choose current.idd6_extrapolation explicitly "
              "(clamp holds the {} C value, which is what you probably want here).",
              get_name(), T, set_id, rail, pts.front().first, pts.front().first);
        }
        return pts.front().second;   // clamp / global_B / last_segment_B 모두 하단은 클램프
      }
      if (T == pts.front().first) return pts.front().second;

      // [D6] 계단 보간 (zero-order hold): 그 온도 이하 **최대 측정점**의 값을 유지한다.
      //   VDD2L/VDDQ 가 이 모드다 — 0.01/0.03 은 데이터시트 **표기 하한**이고 85 C 의
      //   0.2/0.6 은 IDD2N 과 같은 플로어라, 그 사이를 잇는 곡선은 측정된 물리가 아니라
      //   표기 해상도의 산물이다. 지수로 이으면 B=0.1498/C 로 125 C 에서 VDDQ 240 mA
      //   (플로어의 400배)를 예측한다.
      //   ⚠ 이 규칙을 "행을 지워 IDD2N 플로어로 폴백" 으로 구현했던 적이 있는데,
      //     IDD2N 이 온도 무관이라 25/45/65 C 에서도 85 C 값을 보고했다 —
      //     데이터시트 0.01/0.03 대비 **20배 과대**. 계단이 아니라 상수였다 (2차 D6).
      if (mode == "step") {
        double v = pts.front().second;
        for (const auto& [t, i] : pts) { if (T >= t) v = i; else break; }
        return v;      // 측정 범위 밖 위쪽도 마지막 값 유지 — 계단의 정의상 외삽이 없다
      }

      for (size_t k = 0; k + 1 < pts.size(); k++) {
        if (T >= pts[k].first && T <= pts[k + 1].first) {
          const auto& a = pts[k];
          const auto& b = pts[k + 1];
          if (a.second <= 0 || b.second <= 0 || b.first == a.first) return a.second;
          const double B = std::log(b.second / a.second) / (b.first - a.first);
          return a.second * std::exp(B * (T - a.first));
        }
      }

      // ---- 측정 범위 밖 ----
      const auto& last = pts.back();
      if (T == last.first) return last.second;

      switch (m_idd6_extrap) {
        case Idd6Extrap::Reject:
          throw ConfigurationError(
              "{}: current.temperature_C = {:.1f} is above the last measured point of IDD6 "
              "preset '{}' (rail {}, measured up to {} C). Extrapolating here is not a "
              "detail: continuing the final 65-85 C segment overestimates 125 C by +90.6 % "
              "against the [DS-C] automotive table, and that error inflates the thermal "
              "argument this model exists to test. Choose one explicitly:\n"
              "  current.idd6_preset: DSC_16Gb_AUT   (measured to 125 C; automotive grade, "
              "not a server part - label results [EST])\n"
              "  current.idd6_extrapolation: global_B         (least-squares B over all "
              "points; VDD2H +2.4 % but VDD1 -45.9 % vs DS-C at 125 C - no policy "
              "satisfies both rails, report per rail)\n"
              "  current.idd6_extrapolation: clamp            (hold the last measured value; "
              "understates)\n"
              "  current.idd6_extrapolation: last_segment_B   (previous behaviour; +90.6 %)",
              get_name(), T, set_id, rail, last.first);

        case Idd6Extrap::Clamp:
          return last.second;

        case Idd6Extrap::GlobalB: {
          // 전 측정점에 대한 ln I 의 최소자승 기울기.
          if (pts.size() < 2) return last.second;
          double sx = 0, sy = 0, sxx = 0, sxy = 0; int n = 0;
          for (const auto& [t, i] : pts) {
            if (i <= 0) continue;
            const double x = t, y = std::log(i);
            sx += x; sy += y; sxx += x * x; sxy += x * y; n++;
          }
          if (n < 2) return last.second;
          const double den = n * sxx - sx * sx;
          if (den == 0) return last.second;
          const double B = (n * sxy - sx * sy) / den;
          return last.second * std::exp(B * (T - last.first));
        }

        case Idd6Extrap::LastSegmentB: {
          if (pts.size() < 2) return last.second;
          const auto& a = pts[pts.size() - 2];
          if (a.second <= 0 || last.second <= 0 || last.first == a.first) return last.second;
          const double B = std::log(last.second / a.second) / (last.first - a.first);
          return last.second * std::exp(B * (T - last.first));
        }
      }
      return last.second;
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
