#include "dram_controller/controller.h"
#include "memory_system/memory_system.h"

namespace Ramulator {

class GenericDRAMController final : public IDRAMController, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IDRAMController, GenericDRAMController, "Generic", "A generic DRAM controller.");
  private:
    std::deque<Request> pending;          // A queue for read requests that are about to finish (callback after RL)

    ReqBuffer m_active_buffer;            // Buffer for requests being served. This has the highest priority 
    ReqBuffer m_priority_buffer;          // Buffer for high-priority requests (e.g., maintenance like refresh).
    ReqBuffer m_read_buffer;              // Read request buffer
    ReqBuffer m_write_buffer;             // Write request buffer

    // 우선순위 버퍼 head 가 미준비일 때 채널 전체를 막을 것인가.
    //   true  = upstream 동작 (기본값 — 골든 호환)
    //   false = 다른 bank 로 가는 요청은 계속 서비스한다 (per-bank 평가용)
    bool m_priority_blocks_channel = true;
    uint64_t s_prio_block_cycles = 0;     // [PAIR-02] head 미준비로 채널이 멈춘 사이클

    int m_bank_addr_idx = -1;

    float m_wr_low_watermark;
    float m_wr_high_watermark;
    bool  m_is_write_mode = false;

    size_t s_row_hits = 0;
    size_t s_row_misses = 0;
    size_t s_row_conflicts = 0;
    size_t s_read_row_hits = 0;
    size_t s_read_row_misses = 0;
    size_t s_read_row_conflicts = 0;
    size_t s_write_row_hits = 0;
    size_t s_write_row_misses = 0;
    size_t s_write_row_conflicts = 0;

    size_t m_num_cores = 0;
    std::vector<size_t> s_read_row_hits_per_core;
    std::vector<size_t> s_read_row_misses_per_core;
    std::vector<size_t> s_read_row_conflicts_per_core;

    size_t s_num_read_reqs = 0;
    size_t s_num_write_reqs = 0;
    size_t s_num_other_reqs = 0;
    size_t s_queue_len = 0;
    size_t s_read_queue_len = 0;
    size_t s_write_queue_len = 0;
    size_t s_priority_queue_len = 0;
    float s_queue_len_avg = 0;
    float s_read_queue_len_avg = 0;
    float s_write_queue_len_avg = 0;
    float s_priority_queue_len_avg = 0;

    size_t s_read_latency = 0;

    // ==== [V] 꼬리 지연 (p50 / p95 / p99 / max) ====================================
    // ⚠ **per-bank refresh 의 이점은 평균이 아니라 꼬리에 있다.**
    //   all-bank refresh 는 tRFCab 동안 랭크 전체가 멈추니 그 창에 걸린 요청이
    //   큰 지연을 받는다. per-bank 는 대상 쌍만 멈추므로 그 꼬리가 얇다.
    //   평균만 보면 세 방식(NoRefresh/AllBank/PerBank)이 ±1 % 안에 모여 구분이 안 된다 —
    //   **평균 지연만으로는 refresh 방식을 판정할 수 없다.**
    //   히스토그램으로 쌓아 분위수를 낸다.
    // ⚠ 고정 폭(1 cycle) 버킷이다 — 샘플링이 아니라 **전수 집계**이므로
    //   분위수가 근사값이 아니다 (범위 밖은 마지막 버킷에 쌓을 뿐).
    // ---- 버퍼드 DIMM (RDIMM / LRDIMM / MRDIMM) 의 버퍼 지연 -------------------
    //
    // 모듈 위의 버퍼는 두 경로에 각각 붙는다:
    //   RCD  (RDIMM · LRDIMM · MRDIMM 전부)  — 명령/주소 경로
    //   DB   (LRDIMM) · MDB (MRDIMM)          — 데이터 경로
    // 두 지연은 **모든 명령과 모든 데이터에 균일하게** 걸린다. 균일한 지연은
    // 명령 사이의 **상대** 타이밍(tRCD·tRP·tCCD·tRRD·tFAW)을 바꾸지 않으므로
    // 뱅크 충돌·행 정책·스케줄러 동작이 전부 불변이고, 따라서 **대역폭에 영향이 없다.**
    // 바뀌는 것은 요청 하나의 왕복 지연뿐이다 — 읽기는 RCD 로 나가서 DB 로 돌아온다.
    //
    // ⚠ 그래서 이 모델은 두 지연을 **반환 시점에 더하는 상수 하나**로 합친다.
    //   명령을 실제로 늦게 발행하지 않는다 — 균일 지연에서는 그것이 관측 불가능한
    //   차이이고(전 명령이 같이 밀린다), 늦게 발행하면 오히려 refresh 정렬 같은
    //   절대 시각 의존 동작에 인공적인 차이를 만든다.
    //   -> **대역폭 중립 · 지연 정확**이 이 근사의 정확한 성격이다.
    //
    // ⚠ 기본값 0 이다. 버퍼 없는 모듈(UDIMM · SODIMM · SOCAMM)이 기본이고,
    //   버퍼를 모델링하려면 config 가 **명시적으로** 값을 줘야 한다.
    float m_rcd_delay_ns = 0.0f;      // C/A 경로 (RCD / MRCD)
    float m_db_delay_ns = 0.0f;       // 데이터 경로 (DB / MDB). 버퍼 없는 RDIMM 은 0
    Clk_t m_buffer_delay = 0;         // 위 둘의 합을 사이클로 올림한 값
    size_t s_buffer_delay = 0;        // stat — 결과 파일만 보고도 버퍼 유무를 알 수 있게

    static constexpr size_t LAT_BUCKETS = 4096;
    std::vector<uint32_t> m_lat_hist;
    size_t s_lat_overflow = 0;      // 범위를 넘어 마지막 버킷에 쌓인 수
    size_t s_lat_p50 = 0, s_lat_p95 = 0, s_lat_p99 = 0, s_lat_max = 0;
    float s_avg_read_latency = 0;


  public:
    void init() override {
      m_wr_low_watermark =  param<float>("wr_low_watermark").desc("Threshold for switching back to read mode.").default_val(0.2f);
      m_wr_high_watermark = param<float>("wr_high_watermark").desc("Threshold for switching to write mode.").default_val(0.8f);

      m_priority_blocks_channel = param<bool>("priority_blocks_channel")
          .desc("Stall the whole channel when the priority buffer head is not ready "
                "(upstream behaviour). Set false to evaluate per-bank maintenance.")
          .default_val(true);

      // ⚠ 단위는 **ns** 다. 버퍼 전파지연은 실리콘 특성이라 데이터율과 무관한 절대 시간이고
      //   (Samsung DDR5 RDIMM Table 9: tPDM 0.95~1.25 ns), 사이클로 주면 rate 를 바꿀 때마다
      //   손으로 환산해야 해서 `nRRDL` 에 ns 를 넣었던 것과 같은 실수를 부른다.
      m_rcd_delay_ns = param<float>("rcd_delay_ns")
          .desc("Registering clock driver propagation delay on the command/address path, "
                "in ns. 0 = no buffer (UDIMM/SODIMM/SOCAMM).")
          .default_val(0.0f);
      m_db_delay_ns = param<float>("db_delay_ns")
          .desc("Data buffer propagation delay on the data path, in ns. 0 for RDIMM "
                "(register only); nonzero for LRDIMM (DB) and MRDIMM (MDB).")
          .default_val(0.0f);

      m_scheduler = create_child_ifce<IScheduler>();
      m_refresh = create_child_ifce<IRefreshManager>();    
      m_rowpolicy = create_child_ifce<IRowPolicy>();    

      if (m_config["plugins"]) {
        YAML::Node plugin_configs = m_config["plugins"];
        for (YAML::iterator it = plugin_configs.begin(); it != plugin_configs.end(); ++it) {
          m_plugins.push_back(create_child_ifce<IControllerPlugin>(*it));
        }
      }
    };

    void setup(IFrontEnd* frontend, IMemorySystem* memory_system) override {
      m_dram = memory_system->get_ifce<IDRAM>();
      m_bank_addr_idx = m_dram->m_levels("bank");
      m_priority_buffer.max_size = 512*3 + 32;

      m_num_cores = frontend->get_num_cores();

      s_read_row_hits_per_core.resize(m_num_cores, 0);
      s_read_row_misses_per_core.resize(m_num_cores, 0);
      s_read_row_conflicts_per_core.resize(m_num_cores, 0);

      // ns -> 사이클. **올림**이다 — 지연은 하한이므로 모자라게 잡으면 안 된다.
      //   ⚠ JEDEC 의 0.997 보정 반올림을 쓰지 않는다. 그 보정은 규격 tCK 를 1 ps 로
      //     내림한 데서 오는 오차를 상쇄하려는 것이고 **JEDEC 이 정의한 DRAM 타이밍**에만
      //     적용된다. 버퍼 전파지연은 부품 데이터시트의 실측 상한이지 규격 타이밍이 아니다.
      if (m_rcd_delay_ns > 0.0f || m_db_delay_ns > 0.0f) {
        const int tCK_ps = m_dram->m_timing_vals("tCK_ps");
        const double total_ps = (double)(m_rcd_delay_ns + m_db_delay_ns) * 1000.0;
        m_buffer_delay = (Clk_t)std::ceil(total_ps / (double)tCK_ps);
      }
      s_buffer_delay = (size_t)m_buffer_delay;
      register_stat(s_buffer_delay).name("buffer_delay_cycles_{}", m_channel_id);

      register_stat(s_prio_block_cycles).name("prio_block_cycles_{}", m_channel_id);

      register_stat(s_row_hits).name("row_hits_{}", m_channel_id);
      register_stat(s_row_misses).name("row_misses_{}", m_channel_id);
      register_stat(s_row_conflicts).name("row_conflicts_{}", m_channel_id);
      register_stat(s_read_row_hits).name("read_row_hits_{}", m_channel_id);
      register_stat(s_read_row_misses).name("read_row_misses_{}", m_channel_id);
      register_stat(s_read_row_conflicts).name("read_row_conflicts_{}", m_channel_id);
      register_stat(s_write_row_hits).name("write_row_hits_{}", m_channel_id);
      register_stat(s_write_row_misses).name("write_row_misses_{}", m_channel_id);
      register_stat(s_write_row_conflicts).name("write_row_conflicts_{}", m_channel_id);

      for (size_t core_id = 0; core_id < m_num_cores; core_id++) {
        register_stat(s_read_row_hits_per_core[core_id]).name("read_row_hits_core_{}", core_id);
        register_stat(s_read_row_misses_per_core[core_id]).name("read_row_misses_core_{}", core_id);
        register_stat(s_read_row_conflicts_per_core[core_id]).name("read_row_conflicts_core_{}", core_id);
      }

      register_stat(s_num_read_reqs).name("num_read_reqs_{}", m_channel_id);
      register_stat(s_num_write_reqs).name("num_write_reqs_{}", m_channel_id);
      register_stat(s_num_other_reqs).name("num_other_reqs_{}", m_channel_id);
      register_stat(s_queue_len).name("queue_len_{}", m_channel_id);
      register_stat(s_read_queue_len).name("read_queue_len_{}", m_channel_id);
      register_stat(s_write_queue_len).name("write_queue_len_{}", m_channel_id);
      register_stat(s_priority_queue_len).name("priority_queue_len_{}", m_channel_id);
      register_stat(s_queue_len_avg).name("queue_len_avg_{}", m_channel_id);
      register_stat(s_read_queue_len_avg).name("read_queue_len_avg_{}", m_channel_id);
      register_stat(s_write_queue_len_avg).name("write_queue_len_avg_{}", m_channel_id);
      register_stat(s_priority_queue_len_avg).name("priority_queue_len_avg_{}", m_channel_id);

      register_stat(s_read_latency).name("read_latency_{}", m_channel_id);
      register_stat(s_avg_read_latency).name("avg_read_latency_{}", m_channel_id);
      m_lat_hist.assign(LAT_BUCKETS, 0);
      register_stat(s_lat_p50).name("read_latency_p50_{}", m_channel_id);
      register_stat(s_lat_p95).name("read_latency_p95_{}", m_channel_id);
      register_stat(s_lat_p99).name("read_latency_p99_{}", m_channel_id);
      register_stat(s_lat_max).name("read_latency_max_{}", m_channel_id);
      register_stat(s_lat_overflow).name("read_latency_overflow_{}", m_channel_id);
    };

    bool send(Request& req) override {
      req.final_command = m_dram->m_request_translations(req.type_id);

      switch (req.type_id) {
        case Request::Type::Read: {
          s_num_read_reqs++;
          break;
        }
        case Request::Type::Write: {
          s_num_write_reqs++;
          break;
        }
        default: {
          s_num_other_reqs++;
          break;
        }
      }

      // Forward existing write requests to incoming read requests
      if (req.type_id == Request::Type::Read) {
        auto compare_addr = [req](const Request& wreq) {
          return wreq.addr == req.addr;
        };
        if (std::find_if(m_write_buffer.begin(), m_write_buffer.end(), compare_addr) != m_write_buffer.end()) {
          // The request will depart at the next cycle
          req.depart = m_clk + 1;
          pending.push_back(req);
          return true;
        }
      }

      // Else, enqueue them to corresponding buffer based on request type id
      bool is_success = false;
      req.arrive = m_clk;
      if        (req.type_id == Request::Type::Read) {
        is_success = m_read_buffer.enqueue(req);
      } else if (req.type_id == Request::Type::Write) {
        is_success = m_write_buffer.enqueue(req);
      } else {
        throw std::runtime_error("Invalid request type!");
      }
      if (!is_success) {
        // We could not enqueue the request
        req.arrive = -1;
        return false;
      }

      return true;
    };

    bool priority_send(Request& req) override {
      req.final_command = m_dram->m_request_translations(req.type_id);

      bool is_success = false;
      is_success = m_priority_buffer.enqueue(req);
      return is_success;
    }

    void tick() override {
      m_clk++;

      // Update statistics
      s_queue_len += m_read_buffer.size() + m_write_buffer.size() + m_priority_buffer.size() + pending.size();
      s_read_queue_len += m_read_buffer.size() + pending.size();
      s_write_queue_len += m_write_buffer.size();
      s_priority_queue_len += m_priority_buffer.size();

      // 1. Serve completed reads
      serve_completed_reads();

      m_refresh->tick();

      // 2. Try to find a request to serve.
      ReqBuffer::iterator req_it;
      ReqBuffer* buffer = nullptr;
      bool request_found = schedule_request(req_it, buffer);

      // 2.1 Take row policy action
      m_rowpolicy->update(request_found, req_it);

      // 3. Update all plugins
      for (auto plugin : m_plugins) {
        plugin->update(request_found, req_it);
      }

      // 4. Finally, issue the commands to serve the request
      if (request_found) {
        // If we find a real request to serve
        if (req_it->is_stat_updated == false) {
          update_request_stats(req_it);
        }
        m_dram->issue_command(req_it->command, req_it->addr_vec);

        // If we are issuing the last command, set depart clock cycle and move the request to the pending queue
        if (req_it->command == req_it->final_command) {
          if (req_it->type_id == Request::Type::Read) {
            // + m_buffer_delay: 명령이 RCD 를, 데이터가 DB/MDB 를 통과하는 왕복 상수.
            //   버퍼가 없으면 0 이므로 기존 동작과 **비트 동일**하다.
            req_it->depart = m_clk + m_dram->m_read_latency + m_buffer_delay;
            pending.push_back(*req_it);
          } else if (req_it->type_id == Request::Type::Write) {
            // TODO: Add code to update statistics
          }
          buffer->remove(req_it);
        } else {
          if (m_dram->m_command_meta(req_it->command).is_opening) {
            m_active_buffer.enqueue(*req_it);
            buffer->remove(req_it);
          }
        }

      }

    };


  private:
    /**
     * @brief    Helper function to check if a request is hitting an open row
     * @details
     * 
     */
    bool is_row_hit(ReqBuffer::iterator& req)
    {
        return m_dram->check_rowbuffer_hit(req->final_command, req->addr_vec);
    }
    /**
     * @brief    Helper function to check if a request is opening a row
     * @details
     * 
    */
    bool is_row_open(ReqBuffer::iterator& req)
    {
        return m_dram->check_node_open(req->final_command, req->addr_vec);
    }

    /**
     * @brief    
     * @details
     * 
     */
    void update_request_stats(ReqBuffer::iterator& req)
    {
      req->is_stat_updated = true;

      if (req->type_id == Request::Type::Read) 
      {
        if (is_row_hit(req)) {
          s_read_row_hits++;
          s_row_hits++;
          if (req->source_id != -1)
            s_read_row_hits_per_core[req->source_id]++;
        } else if (is_row_open(req)) {
          s_read_row_conflicts++;
          s_row_conflicts++;
          if (req->source_id != -1)
            s_read_row_conflicts_per_core[req->source_id]++;
        } else {
          s_read_row_misses++;
          s_row_misses++;
          if (req->source_id != -1)
            s_read_row_misses_per_core[req->source_id]++;
        } 
      } 
      else if (req->type_id == Request::Type::Write) 
      {
        if (is_row_hit(req)) {
          s_write_row_hits++;
          s_row_hits++;
        } else if (is_row_open(req)) {
          s_write_row_conflicts++;
          s_row_conflicts++;
        } else {
          s_write_row_misses++;
          s_row_misses++;
        }
      }
    }

    /**
     * @brief    Helper function to serve the completed read requests
     * @details
     * This function is called at the beginning of the tick() function.
     * It checks the pending queue to see if the top request has received data from DRAM.
     * If so, it finishes this request by calling its callback and poping it from the pending queue.
     */
    void serve_completed_reads() {
      if (pending.size()) {
        // Check the first pending request
        auto& req = pending[0];
        if (req.depart <= m_clk) {
          // Request received data from dram
          if (req.depart - req.arrive > 1) {
            // Check if this requests accesses the DRAM or is being forwarded.
            // TODO add the stats back
            s_read_latency += req.depart - req.arrive;
            const size_t lat = (size_t)(req.depart - req.arrive);
            if (lat >= LAT_BUCKETS) { m_lat_hist[LAT_BUCKETS - 1]++; s_lat_overflow++; }
            else                     { m_lat_hist[lat]++; }
            if (lat > s_lat_max) s_lat_max = lat;
          }

          if (req.callback) {
            // If the request comes from outside (e.g., processor), call its callback
            req.callback(req);
          }
          // Finally, remove this request from the pending queue
          pending.pop_front();
        }
      };
    };


    /**
     * @brief    Checks if we need to switch to write mode
     * 
     */
    void set_write_mode() {
      if (!m_is_write_mode) {
        if ((m_write_buffer.size() > m_wr_high_watermark * m_write_buffer.max_size) || m_read_buffer.size() == 0) {
          m_is_write_mode = true;
        }
      } else {
        if ((m_write_buffer.size() < m_wr_low_watermark * m_write_buffer.max_size) && m_read_buffer.size() != 0) {
          m_is_write_mode = false;
        }
      }
    };


    /**
     * @brief    Helper function to find a request to schedule from the buffers.
     * 
     */
    bool schedule_request(ReqBuffer::iterator& req_it, ReqBuffer*& req_buffer) {
      bool request_found = false;
      // 2.1    First, check the act buffer to serve requests that are already activating (avoid useless ACTs)
      if (req_it= m_scheduler->get_best_request(m_active_buffer); req_it != m_active_buffer.end()) {
        if (m_dram->check_ready(req_it->command, req_it->addr_vec)) {
          request_found = true;
          req_buffer = &m_active_buffer;
        }
      }

      // 2.2    If no requests can be scheduled from the act buffer, check the rest of the buffers
      if (!request_found) {
        // 2.2.1    We first check the priority buffer to prioritize e.g., maintenance requests
        if (m_priority_buffer.size() != 0) {
          req_buffer = &m_priority_buffer;
          req_it = m_priority_buffer.begin();
          req_it->command = m_dram->get_preq_command(req_it->final_command, req_it->addr_vec);
          
          request_found = m_dram->check_ready(req_it->command, req_it->addr_vec);
          // ⚠ 우선순위 버퍼 head 가 준비되지 않으면 **채널 전체를 멈춘다.**
          //   all-bank refresh 에서는 맞다 — 랭크가 어차피 통째로 멈춘다.
          //   그러나 **per-bank refresh/RFM 에서는 하드웨어에 없는 페널티**다.
          //   REFpb 는 대상 bank 쌍만 막아야 하는데, 이 줄 때문에 tRP 를 기다리는
          //   동안 나머지 14 bank 로 가는 요청까지 전부 멈춘다.
          //   실측: 이 정지는 lp5x_perbank 에서 33,512 사이클(전체의 7.00%)이고 all-bank 는
          //   6,792(1.47%)다. 차분 5.53 pp 가 per-bank 열세폭 3.31% 보다 **크다** — 즉
          //   per-bank 비교 결론이 통째로 이 아티팩트로 설명될 수 있다.
          //   기본값은 upstream 동작을 유지한다. per-bank 를 평가할 때 끄고
          //   양쪽을 밴드로 보고할 것.
          if (!request_found && m_priority_blocks_channel) {
            // 이 정지를 **실제로 센다.**
            //   ⚠ `refpb_stalled_rank_cycles`(매니저가 REFpb 를 못 낸 랭크·사이클)로
            //   대신하지 말 것 — 다른 물리량이고 1.6 배 차이가 난다.
            s_prio_block_cycles++;
            return false;
          }
        }

        // 2.2.1    If no request to be scheduled in the priority buffer, check the read and write buffers.
        if (!request_found) {
          // Query the write policy to decide which buffer to serve
          set_write_mode();
          auto& buffer = m_is_write_mode ? m_write_buffer : m_read_buffer;
          if (req_it = m_scheduler->get_best_request(buffer); req_it != buffer.end()) {
            request_found = m_dram->check_ready(req_it->command, req_it->addr_vec);
            req_buffer = &buffer;
          }
        }
      }

      // 2.3 If we find a request to schedule, we need to check if it will close an opened row in the active buffer.
      if (request_found) {
        if (m_dram->m_command_meta(req_it->command).is_closing) {
          auto& rowgroup = req_it->addr_vec;
          for (auto _it = m_active_buffer.begin(); _it != m_active_buffer.end(); _it++) {
            auto& _it_rowgroup = _it->addr_vec;
            bool is_matching = true;
            for (int i = 0; i < m_bank_addr_idx + 1 ; i++) {
              if (_it_rowgroup[i] != rowgroup[i] && _it_rowgroup[i] != -1 && rowgroup[i] != -1) {
                is_matching = false;
                break;
              }
            }
            if (is_matching) {
              request_found = false;
              break;
            }
          }
        }
      }

      return request_found;
    }

    void finalize() override {
      s_avg_read_latency = (float) s_read_latency / (float) s_num_read_reqs;
      // 분위수 — 히스토그램 누적으로 구한다 (전수 집계이므로 정확하다).
      {
        size_t total = 0;
        for (uint32_t c : m_lat_hist) total += c;
        if (total) {
          const size_t q50 = (total * 50 + 99) / 100;
          const size_t q95 = (total * 95 + 99) / 100;
          const size_t q99 = (total * 99 + 99) / 100;
          size_t acc = 0;
          for (size_t i = 0; i < m_lat_hist.size(); i++) {
            acc += m_lat_hist[i];
            if (!s_lat_p50 && acc >= q50) s_lat_p50 = i;
            if (!s_lat_p95 && acc >= q95) s_lat_p95 = i;
            if (!s_lat_p99 && acc >= q99) { s_lat_p99 = i; break; }
          }
        }
      }

      s_queue_len_avg = (float) s_queue_len / (float) m_clk;
      s_read_queue_len_avg = (float) s_read_queue_len / (float) m_clk;
      s_write_queue_len_avg = (float) s_write_queue_len / (float) m_clk;
      s_priority_queue_len_avg = (float) s_priority_queue_len / (float) m_clk;

      return;
    }

};
  
}   // namespace Ramulator