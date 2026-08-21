#include <vector>

#include "base/base.h"
#include "dram/dram.h"
#include "addr_mapper/addr_mapper.h"
#include "memory_system/memory_system.h"

namespace Ramulator {

/**
 * @brief  [P6-03] SOCAMM 모듈 인터리빙 매퍼 — `fine_interleave` / `module_affine`.
 *
 * ## 무엇이 다른가
 *
 * 두 매퍼는 **채널 비트를 주소의 어디에서 뽑는가**만 다르다. 그 한 가지가 모듈 간
 * 부하 분포를 가른다:
 *
 *   fine_interleave : 채널 비트를 **주소 하위**에서 뽑는다 (캐시라인 단위 라운드로빈).
 *                     연속 접근이 전 채널에 흩어져 **대역폭이 고르게** 쓰이지만,
 *                     한 스트림이 모든 모듈을 건드리므로 모듈 단위 전력이 균일해진다.
 *   module_affine   : 채널 비트를 **주소 상위**에서 뽑는다 (주소 공간을 모듈별로 분할).
 *                     한 스트림이 한 모듈에 갇히므로 **국소성**이 살고 모듈 간 부하가
 *                     치우친다 — NUMA-유사 배치다.
 *
 * ## ⚠ 이 매퍼가 모듈 계층을 만들지 않는다
 *
 * [PLAN] §2.2 는 **모듈 계층 미추가**를 결정했다. 여기서 "모듈" 은 `MemorySystem.topology`
 * 가 선언한 **채널 묶음**일 뿐이고, 매퍼는 그 묶음 경계에 맞춰 채널 비트를 배치한다.
 * 즉 모듈은 주소 공간의 분할 단위이지 타이밍/전력 노드가 아니다.
 *
 * ⚠ **채널 수가 2 의 거듭제곱이어야 한다.** 아니면 채널 비트를 자연스럽게 뽑을 수 없고
 *   상위 채널이 주소를 못 받는다 (조용히 부하가 0 이 된다). 그래서 거부한다 —
 *   이 저장소가 org.csv 의 row 개수에서 정확히 그 실패를 겪었다 ([ORG-02] 참조:
 *   row 가 2 의 거듭제곱이 아니라 주소 매퍼가 조용히 잘라냈다).
 */
class SocammMapperBase : public IAddrMapper {
  public:
    IDRAM* m_dram = nullptr;
    IMemorySystem* m_memsys = nullptr;

    int m_num_levels = -1;
    std::vector<int> m_addr_bits;
    Addr_t m_tx_offset = -1;
    int m_col_bits_idx = -1;
    int m_row_bits_idx = -1;
    int m_ch_bits = 0;          // 채널 비트 수
    int m_pkg_bits = 0;         // 패키지 인덱스에 해당하는 상위 비트 수 (진단용)

  protected:
    void setup_common(IFrontEnd*, IMemorySystem* memory_system, const char* who) {
      m_memsys = memory_system;
      m_dram = memory_system->get_ifce<IDRAM>();

      const auto& count = m_dram->m_organization.count;
      m_num_levels = count.size();
      m_addr_bits.resize(m_num_levels);
      for (size_t l = 0; l < m_addr_bits.size(); l++) {
        m_addr_bits[l] = calc_log2(count[l]);
      }
      m_addr_bits[m_num_levels - 1] -= calc_log2(m_dram->m_internal_prefetch_size);

      const int tx_bytes = m_dram->m_internal_prefetch_size * m_dram->m_channel_width / 8;
      m_tx_offset = calc_log2(tx_bytes);

      try {
        m_row_bits_idx = m_dram->m_levels("row");
      } catch (const std::out_of_range&) {
        throw std::runtime_error("Organization \"row\" not found in the spec.");
      }
      m_col_bits_idx = m_num_levels - 1;

      const int n_ch = count[m_dram->m_levels("channel")];
      m_ch_bits = m_addr_bits[m_dram->m_levels("channel")];
      // ⚠ 2 의 거듭제곱이 아니면 채널 비트로 전 채널을 덮을 수 없다 -> 조용히 부하 0.
      if ((1 << m_ch_bits) != n_ch) {
        throw ConfigurationError(
            "{}: channel count {} is not a power of two (channel bits = {}). "
            "The mapper would silently starve the channels above 2^bits - this "
            "repository already hit exactly that failure with a non-power-of-two row "
            "count. Use a power-of-two channel count, or a linear mapper.",
            who, n_ch, m_ch_bits);
      }
    }
};

/**
 * @brief  [P6-03] 모듈 간 인터리빙 매퍼 — 채널 비트를 **어디서 뽑는가**만 다르다.
 *
 * ## 두 매핑
 *
 *   `SocammFineInterleave`  채널 비트 전부를 **주소 최하위**에서 (캐시라인 라운드로빈).
 *   `SocammModuleAffine`    채널 비트를 **쪼갠다** — 모듈 **내부** 채널은 최하위에서,
 *                           **모듈 인덱스**는 최상위에서. 즉 한 스트림이 한 모듈에
 *                           갇힌 채 그 모듈의 채널들은 고르게 쓴다 (NUMA-유사).
 *
 * ## ⚠ 두 가지를 정직하게 적는다
 *
 * 1. **`SocammFineInterleave` 는 기존 `RoBaRaCoCh` 와 같은 매핑이다.** RoBaRaCoCh 가
 *    이미 채널을 최하위에서 뽑는다(`addr_vec[0]` 을 가장 먼저 slice). 실측으로도
 *    채널 부하 분포가 동일하다 (CV 0.009 vs 0.009, 서비스 요청 71,893 vs 71,860).
 *    그래도 별 이름으로 두는 이유는 **sweep 축에서 이름으로 지목**해야 하기 때문이고,
 *    "fine interleave" 가 기본 동작이라는 사실 자체가 결과다.
 *
 * 2. 처음에 이 매퍼를 쓸 때 채널 비트만 바꾸는 대신 **나머지 레벨의 순서까지 뒤집었다.**
 *    그러면 row 비트가 낮은 자리로 내려가 row 국소성이 파괴되고 런타임이 **8.4 배**
 *    (85,137 -> 711,728 cycles) 로 뛴다. 그것은 인터리빙의 성질이 아니라 **내 버그**였다.
 *    -> 비채널 레벨의 순서는 RoBaRaCoCh 와 **동일하게** 유지한다 (col, 그다음 1..row).
 *
 * ⚠ `channels_per_module` 은 `MemorySystem.topology` 와 **같은 값이어야 한다.**
 *   두 곳에 따로 적히므로 갈릴 수 있다 — 이 저장소가 쌍 크기에서 정확히 그 사고를
 *   겪었다(런타임 97 배). P6-05 의 sweep 러너가 **한 곳에서 둘 다** 설정한다.
 *   기본값은 전 채널(= 모듈 1개 = 순수 fine interleave)이므로 안 적으면 안전하다.
 */
class SocammFineInterleave final : public SocammMapperBase, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IAddrMapper, SocammFineInterleave,
      "SocammFineInterleave",
      "[P6-03] Cache-line round-robin across all channels (same as RoBaRaCoCh).");

  public:
    void init() override {};

    void setup(IFrontEnd* fe, IMemorySystem* ms) override {
      setup_common(fe, ms, "SocammFineInterleave");
    }

    void apply(Request& req) override {
      req.addr_vec.resize(m_num_levels, -1);
      Addr_t addr = req.addr >> m_tx_offset;
      const int ch_lv = m_dram->m_levels("channel");
      req.addr_vec[ch_lv] = slice_lower_bits(addr, m_addr_bits[ch_lv]);
      // 비채널 레벨은 RoBaRaCoCh 와 **동일한 순서** (col, 그다음 1..row).
      req.addr_vec[m_col_bits_idx] = slice_lower_bits(addr, m_addr_bits[m_col_bits_idx]);
      for (int i = 1; i <= m_row_bits_idx; i++) {
        if (i == ch_lv) continue;
        req.addr_vec[i] = slice_lower_bits(addr, m_addr_bits[i]);
      }
    }
};


/**
 * @brief  모듈 어피니티 — 모듈 인덱스는 주소 최상위, 모듈 내부 채널은 최하위.
 *
 * 배치: [ **module** | row | rank | bg | bank | column | **ch-in-module** ]
 *
 * 한 스트림이 한 모듈에 머물면서 그 모듈의 채널은 고르게 쓴다. fine interleave 와의
 * 차이는 **모듈 단위 부하 편중**으로 나타난다 — 그것이 [REF] §6.2 가 묻는 것이다.
 *
 * ⚠ 트레이스가 좁은 주소 범위만 건드리면 **상위 모듈이 아예 안 쓰인다.** 그것이 이
 *   매핑의 성질이지만, 그 상태로 "모듈 대역폭" 을 인용하면 안 된다 — 부하 편중을
 *   보이는 것이 목적이고 절대 대역폭을 재는 구성이 아니다.
 */
class SocammModuleAffine final : public SocammMapperBase, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IAddrMapper, SocammModuleAffine,
      "SocammModuleAffine",
      "[P6-03] Module affinity: module index from the MSBs, in-module channel from the LSBs.");

  public:
    void init() override {
      m_cpm_param = param<int>("channels_per_module").default_val(0);
    };

    void setup(IFrontEnd* fe, IMemorySystem* ms) override {
      setup_common(fe, ms, "SocammModuleAffine");
      const int n_ch = m_dram->m_organization.count[m_dram->m_levels("channel")];
      m_ch_per_module = m_cpm_param > 0 ? m_cpm_param : n_ch;
      if (n_ch % m_ch_per_module != 0) {
        throw ConfigurationError(
            "SocammModuleAffine: channels ({}) is not a multiple of "
            "channels_per_module ({}).", n_ch, m_ch_per_module);
      }
      m_in_bits = calc_log2(m_ch_per_module);
      m_mod_bits = m_ch_bits - m_in_bits;
      if ((1 << m_in_bits) != m_ch_per_module) {
        throw ConfigurationError(
            "SocammModuleAffine: channels_per_module ({}) is not a power of two - the "
            "in-module channel bits cannot cover it and the upper channels would be "
            "silently starved.", m_ch_per_module);
      }
    }

    void apply(Request& req) override {
      req.addr_vec.resize(m_num_levels, -1);
      Addr_t addr = req.addr >> m_tx_offset;
      const int ch_lv = m_dram->m_levels("channel");
      // (1) 모듈 **내부** 채널 — 최하위
      const int in_ch = (int)slice_lower_bits(addr, m_in_bits);
      // (2) 비채널 레벨 — RoBaRaCoCh 와 동일 순서
      req.addr_vec[m_col_bits_idx] = slice_lower_bits(addr, m_addr_bits[m_col_bits_idx]);
      for (int i = 1; i <= m_row_bits_idx; i++) {
        if (i == ch_lv) continue;
        req.addr_vec[i] = slice_lower_bits(addr, m_addr_bits[i]);
      }
      // (3) 모듈 인덱스 — 최상위
      const int mod = (int)slice_lower_bits(addr, m_mod_bits);
      req.addr_vec[ch_lv] = mod * m_ch_per_module + in_ch;
    }

  private:
    int m_cpm_param = 0;
    int m_ch_per_module = 0;
    int m_in_bits = 0;
    int m_mod_bits = 0;
};

}       // namespace Ramulator
