#include "memory_system/memory_system.h"
#include "translation/translation.h"
#include "dram_controller/controller.h"
#include "addr_mapper/addr_mapper.h"
#include "dram/dram.h"

namespace Ramulator {

class GenericDRAMSystem final : public IMemorySystem, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IMemorySystem, GenericDRAMSystem, "GenericDRAM", "A generic DRAM-based memory system.");

  protected:
    Clk_t m_clk = 0;
    IDRAM*  m_dram;
    IAddrMapper*  m_addr_mapper;
    std::vector<IDRAMController*> m_controllers;

  public:
    int s_num_read_requests = 0;
    int s_num_write_requests = 0;
    int s_num_other_requests = 0;

    // ==== [P6-01] channel -> package -> module 토폴로지 ====================
    //
    // ⚠ **시믄레이션 계층이 아니라 메타데이터다.** [PLAN] §2.2 가 "모듈 계층
    //   미추가" 를 결정했고(채널은 서로 독립이다), P6-07 이 그 결정을 검증한다.
    //   그래서 노드 계층을 늘리지 않고, **결과가 스스로를 설명하게** stat 으로만 낸다.
    //   롤업은 후처리(scripts/rollup.py)가 한다 — 거기서 "롤업 합 == 채널 합"
    //   자기정합을 검사한다.
    //
    // ⚠ 한다고 적은 적이 없어서 **후처리가 자유 파라미터로 추정하고 있었다** —
    //   `post_thermal.py --channels-per-package` 가 시믄레이션 구성과 무관하게
    //   주어진 값을 곱해 폨 W 를 내다 (그 스크립트의 [F8] 검사가 경고만 한다).
    //   stat 으로 나가면 그 검사가 **경고에섰 불일치 검출으로** 바뀔 수 있다.
    int s_topo_channels_per_package = 0;
    int s_topo_packages_per_module = 0;
    int s_topo_modules = 0;
    int s_topo_channels_total = 0;      // 시믄레이션이 실제로 돌린 채널 수
    int s_topo_channels_declared = 0;   // topology 가 함이하는 채널 수 (cpp x ppm x m)


  public:
    void init() override { 
      // Create device (a top-level node wrapping all channel nodes)
      m_dram = create_child_ifce<IDRAM>();
      m_addr_mapper = create_child_ifce<IAddrMapper>();

      int num_channels = m_dram->get_level_size("channel");   

      // Create memory controllers
      for (int i = 0; i < num_channels; i++) {
        IDRAMController* controller = create_child_ifce<IDRAMController>();
        controller->m_impl->set_id(fmt::format("Channel {}", i));
        controller->m_channel_id = i;
        m_controllers.push_back(controller);
      }

      m_clock_ratio = param<uint>("clock_ratio").required();

      register_stat(m_clk).name("memory_system_cycles");
      register_stat(s_num_read_requests).name("total_num_read_requests");
      register_stat(s_num_write_requests).name("total_num_write_requests");
      register_stat(s_num_other_requests).name("total_num_other_requests");

      /*** [P6-01] topology 메타데이터 ********************************
       * config:
       *   MemorySystem:
       *     topology: {channels_per_package: 4, packages_per_module: 4, modules: 8}
       *
       * 기본값은 **1:1:채널수** 이다 — topology 를 안 적으면 기존 config 와
       * 같은 집계가 나와서 골든이 바뀌지 않는다.
       *
       * ⚠ **곱이 시믄레이션 채널 수와 맞는지 검사한다.** 맞지 않으면
       *   롤업이 조용히 틀린 전력/대역폭을 낸다 — 후처리가 자유 파라미터로
       *   곱해 오던 것이 정확히 그 실패다 (post_thermal.py [F8] 은 경고만 한다).
       ******************************************************************/
      const int n_ch = (int)m_controllers.size();
      s_topo_channels_total = n_ch;
      // ⚠ `param_group()` 은 그룹이 config 에 **없으면 무조건 throw** 한다
      //   (param.h::_set_group). 그래서 default_val 을 쓰려면 그룹 자체가
      //   있어야 한다 — 기존 config 25 가 모두 거부되는 것으로 드러났다.
      //   topology 는 **선택** 이어야 하니 직접 확인한다.
      if (m_config["topology"]) {
        auto g = param_group("topology");
        s_topo_channels_per_package =
            g.param<int>("channels_per_package").default_val(n_ch);
        s_topo_packages_per_module =
            g.param<int>("packages_per_module").default_val(1);
        s_topo_modules = g.param<int>("modules").default_val(1);
      } else {
        s_topo_channels_per_package = n_ch;
        s_topo_packages_per_module = 1;
        s_topo_modules = 1;
      }
      s_topo_channels_declared = s_topo_channels_per_package
                              * s_topo_packages_per_module * s_topo_modules;
      if (s_topo_channels_declared != n_ch) {
        throw ConfigurationError(
            "MemorySystem.topology declares {} x {} x {} = {} channels but the "
            "simulation has {}. A topology that does not match the simulated channel "
            "count makes every package/module rollup silently wrong - that is exactly "
            "how post-processing came to multiply by a free parameter. Fix the "
            "topology, or omit it (the default is one package/module covering all "
            "channels).",
            s_topo_channels_per_package, s_topo_packages_per_module, s_topo_modules,
            s_topo_channels_declared, n_ch);
      }
      register_stat(s_topo_channels_per_package).name("topo_channels_per_package");
      register_stat(s_topo_packages_per_module).name("topo_packages_per_module");
      register_stat(s_topo_modules).name("topo_modules");
      register_stat(s_topo_channels_total).name("topo_channels_total");
    };

    void setup(IFrontEnd* frontend, IMemorySystem* memory_system) override { }

    bool send(Request req) override {
      m_addr_mapper->apply(req);
      int channel_id = req.addr_vec[0];
      bool is_success = m_controllers[channel_id]->send(req);

      if (is_success) {
        switch (req.type_id) {
          case Request::Type::Read: {
            s_num_read_requests++;
            break;
          }
          case Request::Type::Write: {
            s_num_write_requests++;
            break;
          }
          default: {
            s_num_other_requests++;
            break;
          }
        }
      }

      return is_success;
    };
    
    void tick() override {
      m_clk++;
      m_dram->tick();
      for (auto controller : m_controllers) {
        controller->tick();
      }
    };

    float get_tCK() override {
      return m_dram->m_timing_vals("tCK_ps") / 1000.0f;
    }

    // const SpecDef& get_supported_requests() override {
    //   return m_dram->m_requests;
    // };
};
  
}   // namespace 

