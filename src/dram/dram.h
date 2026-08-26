#ifndef RAMULATOR_DRAM_DRAM_H
#define RAMULATOR_DRAM_DRAM_H

#include <string>
#include <vector>
#include <map>
#include <functional>

#include "base/base.h"
#include "dram/spec.h"
#include "dram/node.h"

namespace Ramulator {

class IDRAM : public Clocked<IDRAM> {
  RAMULATOR_REGISTER_INTERFACE(IDRAM, "DRAM", "DRAM Device Model Interface")

  /************************************************
   *                Organization
   ***********************************************/   
  public:
    int m_internal_prefetch_size = -1;  // Internal prefetch (xn) size: How many columns are fetched into the I/O? e.g., DDR4 has 8n prefetch.
    SpecDef m_levels;                   // Definition (i.e., names and ids) of the levels in the hierarchy
    Organization m_organization;        // The organization of the device (density, dq, levels)
    int m_channel_width = -1;           // Channel width (should be set by the implementation's config)


  /************************************************
   *             Requests & Commands
   ***********************************************/
  public:
    SpecDef m_commands;                                   // The definition of all DRAM commands
    SpecLUT<Level_t> m_command_scopes{m_commands};        // A LUT of the scopes (i.e., at which organization level) of the DRAM commands
    SpecLUT<DRAMCommandMeta> m_command_meta{m_commands};  // A LUT to check which DRAM command opens a row 

    SpecDef m_requests;                                     // The definition of all requests supported
    SpecLUT<Command_t> m_request_translations{m_requests};  // A LUT of the final DRAM commands needed by every request

    // TODO: make this a priority queue
    std::vector<FutureAction> m_future_actions;  // A vector of requests that requires future state changes

  /************************************************
   *                Node States
   ***********************************************/
  public:
    SpecDef m_states;
    SpecLUT<State_t> m_init_states{m_states};


  /************************************************
   *                   Timing
   ***********************************************/
  public:
    SpecDef m_timings;                      // The names of the timing constraints
    SpecLUT<int> m_timing_vals{m_timings};  // The LUT of the values for each timing constraints

    TimingCons m_timing_cons;           // The actual timing constraints used by Ramulator's DRAM model

    Clk_t m_read_latency = -1;          // Number of cycles needed between issuing RD command and receiving data.

  /***********************************************
   *                   Power
   ***********************************************/
  public:
    bool m_drampower_enable = false;             // Whether to enable DRAM power model

    std::vector<PowerStats> m_power_stats;      // The power stats and counters PER channel PER rank (ch0rank0, ch0rank1... ch1rank0,...)
    SpecDef m_voltages;                         // The names of the voltage constraints
    SpecLUT<double> m_voltage_vals{m_voltages}; // The LUT of the values for each voltage constraints
    SpecDef m_currents;                         // The names of the current constraints
    SpecLUT<double> m_current_vals{m_currents}; // The LUT of the values for each current constraints
    SpecDef m_cmds_counted;

    bool m_power_debug = false;

    double s_total_background_energy = 0; // Total background energy consumed by the device
    double s_total_cmd_energy = 0;        // Total command energy consumed by the device
    double s_total_energy = 0;            // Total energy consumed by the device

  /************************************************
   *          Device Behavior Interface
   ***********************************************/   
  public:
    /**
     * @brief   Issues a command with its address to the device.
     * @details
     * Issues the given command with its address to the device. This function should then update
     * the states of involved nodes in the device hierarchy and their timing information.
     * 
     */
    virtual void issue_command(int command, const AddrVec_t& addr_vec) = 0;

    /**
     * @brief    Returns the prequisite command of the given command and address
     * @details  
     * Given a command and its address, this function should return the prequisite 
     * command based on the current state of the device.
     * 
     */
    virtual int get_preq_command(int command, const AddrVec_t& addr_vec) = 0;

    /**
     * @brief     Checks whether the device is ready to accept the given command.
     * @details
     * Given a command, its address, and the current clock cycle, this function should return 
     * whether the current state of the device allows execution of the command.
     * 
     */
    virtual bool check_ready(int command, const AddrVec_t& addr_vec) = 0;

    /**
     * @brief     Checks whether the command will result in a rowbuffer hit
     * @details
     * Given a command and its address, this function should return whether it will
     * hit in an opened rowbuffer.
     * 
     */
    virtual bool check_rowbuffer_hit(int command, const AddrVec_t& addr_vec) = 0;

    /**
     * @brief     
     * @details
     */
    virtual bool check_node_open(int command, const AddrVec_t& addr_vec) = 0;

    /**
     * @brief    부작용 없는 bank 상태 질의. 미지원 구현은 -1 을 반환한다.
     * @return   0 = closed / 1 = 활성화 진행 중(2단 ACT 의 중간 상태) / 2 = open / -1 = 미지원
     *
     * ⚠ 왜 필요한가: 상태를 알고 싶을 때 `get_preq_command` 를 대신 쓰면 두 가지가 깨진다.
     *   (1) preq 는 **부작용을 갖는다** — LPDDR5X 의 REFpb preq 는 stat 을 올리므로
     *       질의만 해도 카운터가 오염된다 (B-1 교차검증 PAIR-06).
     *   (2) preq 는 "PRE 가 필요한가" 만 답하므로 **활성화 중간 상태를 구분하지 못한다.**
     *       LPDDR5 의 2단 ACT 에서 Pre-Opened bank 에 PRE 를 걸면
     *       `Lambdas::Preq::Bank::RequireBankClosed` 가 `std::exit(-1)` 한다 (PAIR-11).
     *   `check_node_open` 도 대안이 아니다 — `m_rowopens` 에 등록된 커맨드에만 답한다.
     *
     * ⚠⚠ 이 virtual 을 추가하면 **vtable 레이아웃이 바뀐다.** 증분 빌드가 일부
     *   오브젝트만 갱신하면 가상 호출이 엉뚱한 슬롯으로 가고, 크래시가 아니라 조용히
     *   틀린 값이 나온다 (실측: raa_activates_counted 가 정확히 2배). `scripts/build.sh`
     *   가 이 헤더의 해시를 스탬프로 남겨 변경 시 전체 재빌드한다.
     */
    virtual int query_bank_state(const AddrVec_t& addr_vec) { return -1; };

    /**
     * @brief    현재 MR4 refresh **rate** 배수. 미지원 구현은 **-1.0**.
     * @details
     * [P5-10] Table 239 의 postpone/pull-in 한도는 **MR4 배수로 색인**된다. MR4 는 소자
     * 레지스터이고 열 되먹임이 그것을 바꾸므로, 그 값은 **장치 소유**다 — 컨트롤러가
     * 추측하면 안 된다.
     *
     * ⚠ **규약 주의**: 반환값은 우리 `refresh_rate_multiplier` 규약, 즉 **rate** 배수다
     *   (`nREFI = nREFI_base / this`). MR4 스펙의 `Refresh Multiplier` 는 **interval**
     *   배수이고 **이것의 역수**다 (ERRATA E-7 (3b)). `params/refresh_budget.csv` 가 두
     *   규약을 한 행에 나란히 담아 변환을 한 자리에 고정한다.
     *
     * ⚠ **-1.0 을 1.0 으로 대체하지 말 것.** Table 239 의 1x 행은 한도가 **가장 느슨**
     *   하므로(N=8), 미지원 장치를 1x 로 취급하면 위반을 위반으로 보고하지 못한다.
     *   호출부는 -1.0 을 "이 장치에는 Table 239 회계가 성립하지 않는다" 로 다뤄야 한다
     *   (예산 기구를 **끄고** 그 사실을 stat 으로 낸다).
     *
     * ⚠⚠ virtual 추가는 **vtable 레이아웃을 바꾼다** — `query_bank_state` 의 경고 참조.
     *   `scripts/build.sh` 가 이 헤더 해시를 스탬프로 남겨 변경 시 전체 재빌드한다.
     */
    virtual double query_refresh_rate_multiplier() { return -1.0; };

    /**
     * @brief   지금까지 누적된 랭크 에너지를 **비파괴로** 표본한다 (nJ).
     * @return  에너지 [nJ], 또는 지원하지 않거나 전력 모델이 꺼져 있으면 **-1**.
     *
     * ## 왜 필요한가 (P7-01)
     *
     * 열 모델은 **구간 평균 전력**을 요구한다 (`ΔT = P_avg × θ`). 그런데 이 저장소의
     * 에너지 회계는 `finalize()` 에서 **단 한 번** 카운터를 적분한다 — 구간 전력이
     * 존재하지 않았다. 표본을 두 시점에서 떠 차분하는 것이 구간 에너지다.
     *
     * ⚠ **"비파괴" 가 계약의 전부다.** 에너지 적분 경로는 전역 누적기
     *   (`s_total_energy`, `s_rail_energy`, `s_e_*`)와 트립와이어·경고를 함께
     *   건드리므로, 질의가 그것들을 오염시키면 열 모델을 켰다는 이유만으로
     *   보고 에너지가 달라진다. 구현은 상태 사본에 대해 계산하고 누적을 건너뛴다.
     *   검증: 열 모델을 켠 실행(되먹임 없음)의 `total_energy` 가 끈 실행과
     *   **비트 동일**해야 한다 — 골든이 그것을 고정한다.
     *
     * ⚠ 같은 이유로 `get_preq_command` 를 상태 조회에 쓸 수 없다 (위 참조).
     */
    virtual double sample_rank_energy_nJ(int channel_id, int rank_id) { return -1.0; };

    /**
     * @brief   타이밍 값이 **런타임에** 바뀔 때마다 증가하는 세대 카운터.
     *
     * ## 왜 필요한가 (P7-04)
     *
     * refresh 매니저들은 `setup()` 에서 `nREFI` 를 **캐시한다**
     * (`all_bank_refresh.cpp` 의 `m_nrefi = m_dram->m_timing_vals("nREFI")`).
     * 그래서 열 되먹임이 `m_timing_vals("nREFI")` 를 고쳐도 **조용한 no-op** 이 된다 —
     * 이 저장소가 반복해 겪은 실패 모드다 (MR4 파라미터를 계산 이후에 읽어 배수가
     * 무시된 것이 바로 그것이었다).
     *
     * virtual 이 아니라 **데이터 멤버**다. virtual 을 추가하면 vtable 이 바뀌어
     * 증분 빌드가 조용히 틀린 값을 낸다 (실측 2배). 매니저는 tick 마다 정수 비교
     * 하나만 하고, 값이 달라졌을 때만 LUT 를 다시 읽는다.
     *
     * ⚠ 이 카운터를 올리지 않고 타이밍을 바꾸면 아무 일도 일어나지 않는다.
     *   바꾸는 쪽이 올릴 책임을 진다.
     */
    uint64_t m_timing_generation = 0;

    /**
     * @brief   랭크의 **프로토콜** 전력 상태. 0 = on · 1 = power-down · 2 = self-refresh.
     *          비어 있으면 그 구현이 PD/SR 를 모델링하지 않는다는 뜻이다.
     *          색인은 `channel_id * ranks + rank_id`.
     *
     * ## 왜 필요한가 (P7-09)
     *
     * PDX / SRX 는 컨트롤러 정책이 **명시적으로 발행하지 않는다** — 요청이 들어오면
     * preq 기계가 자동으로 낸다 (ACT 가 RD 앞에 자동으로 나는 것과 같다). 그래서
     * power-down 정책 플러그인은 **자기가 내린 랭크가 언제 다시 올라왔는지 모른다.**
     * 자기 믿음만으로 추적하면 desync 되고, 그러면 PDE 를 두 번 다시 안 낸다 —
     * 크래시가 아니라 **power-down 이 조용히 한 번만 일어나는** 결과가 된다.
     *
     * virtual 이 아니라 **데이터 멤버**다. 이유는 `m_timing_generation` 과 같다 —
     * vtable 을 바꾸지 않고, 정책이 tick 마다 읽어도 가상 호출이 없다.
     *
     * ⚠ 이것은 **프로토콜 상태**이고 전력 회계 상태(`PowerStats::cur_power_state`)와
     *   다른 축이다. 후자는 `drampower_enable` 이 false 면 유지되지 않으므로
     *   프로토콜 결정에 쓸 수 없다.
     */
    std::vector<int> m_rank_power_state;

    /**
     * @brief     An universal interface for the host to change DRAM configurations on the fly
     * @details
     * Provide a universal interface to let the host change the DRAM configurations on the fly (e.g., set refresh mode),
     * given that the host knows what it can configure with the DRAM. This is slow so should NOT be called too often
     * TODO: Alternatively, we can keep adding new functionalities to this DRAM interface...
     * 
     */
    virtual void notify(std::string_view key, uint64_t value) {};

    /**
     * @brief     
    */
    virtual void finalize() {};

  /************************************************
   *        Interface to Query Device Spec
   ***********************************************/   
  public:
    int get_level_size(std::string name) {
      try {
        int level_idx = m_levels(name);
        return m_organization.count[level_idx];
      } catch (const std::out_of_range& e) {
        return -1;
      }
    }
};

#define RAMULATOR_DECLARE_SPECS() \
  IDRAM::m_internal_prefetch_size = m_internal_prefetch_size; \
  IDRAM::m_levels = m_levels; \
  IDRAM::m_commands = m_commands; \
  IDRAM::m_command_scopes = m_command_scopes; \
  IDRAM::m_command_meta = m_command_meta; \
  IDRAM::m_requests = m_requests; \
  IDRAM::m_request_translations = m_request_translations; \
  IDRAM::m_states = m_states; \
  IDRAM::m_init_states = m_init_states; \
  IDRAM::m_timings = m_timings; \
  IDRAM::m_voltages = m_voltages; \
  IDRAM::m_currents = m_currents; \

}        // namespace Ramulator

#endif   // RAMULATOR_DRAM_DRAM_H

