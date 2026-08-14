#include "base/base.h"
#include "dram_controller/controller.h"
#include "dram_controller/refresh.h"

namespace Ramulator {

/**
 * @brief   Refresh 를 전혀 발행하지 않는 RefreshManager.
 *
 * ## 왜 필요한가 (P4 앵커 검증)
 *
 * [REF] §0.2 의 채널당 전력 앵커(447.3 / 490.6 / 528.3 mW)는 **JEDEC IDD4R 측정
 * 조건**에서 나온 값이고, 그 조건은 *REF 커맨드가 없는 연속 read 버스트*다.
 * 즉 앵커 자체가 refresh-free 구성물이므로 모델도 refresh-free 여야 비교가 성립한다.
 *
 * 실측으로도 refresh 를 켜면 `row_hit_100` 의 상한이 피크의 87.4~88.1 % 이고
 * (8533 기준 refresh ON 182,963 cyc vs OFF 160,285 cyc), 그 상태의 4-rail 모델은
 * 앵커 대비 **-10.9 %** 라 ±3 % DoD 를 통과할 수 없다.
 * 손실 12.0~12.5 % 가 닫힌 형식 5.4 % 의 2.3 배인 것은 AllBankRefresh 의
 * PREA -> 전 bank 재-ACT 비용 때문이다 (`row_misses` 16 -> 704, 704/16 = 44 = refresh 횟수).
 *
 * ## 왜 `nREFI` 를 크게 주는 꼼수를 쓰지 않는가
 *
 * `-p MemorySystem.DRAM.timing.nREFI=1000000000` 으로도 같은 효과를 낼 수 있지만,
 * 그것은 **구성에 흔적을 남기지 않는다**. 논문에서 "이 수치는 refresh 를 끈 조건" 임을
 * 은폐하지 않으려면 config 에 명시적으로 드러나야 한다. 또 그 꼼수는 `nREFI` 를
 * 인위적 값으로 만들어 refresh 타이밍의 절대값 검사(I3b)를 무력화한다 —
 * 실제로 하네스에서 그 문제가 발생했다.
 *
 * ## 주의
 *
 * 이 매니저를 쓴 결과는 **refresh 오버헤드를 포함하지 않는다.** 성능 결과에는
 * 쓰지 말고, IDD 측정 조건을 재현하는 전력 앵커 검증에만 쓸 것.
 * 결과 파일에 조건을 명시해야 한다 (V-06 (b) 의 라벨 규칙 대상).
 */
class NoRefresh : public IRefreshManager, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IRefreshManager, NoRefresh, "NoRefresh",
      "No refresh at all. For reproducing JEDEC IDD measurement conditions (P4 anchors). "
      "NOT for performance results.")

  private:
    IDRAMController* m_ctrl = nullptr;
    Logger_t m_logger;

  public:
    void init() override {
      m_ctrl = cast_parent<IDRAMController>();
    };

    void setup(IFrontEnd* frontend, IMemorySystem* memory_system) override {
      // `setup()` 은 **채널마다** 불린다. `Logging::create_logger` 는 같은 이름을 두 번
      // 등록하면 spdlog_ex 를 던지므로, 그대로 두면 `org.channel >= 2` 인 모든 실행이
      // abort 한다 — 전력 앵커 config 4종이 전부 NoRefresh 라 T4-2 를 실제 32채널로
      // 돌리는 것이 원리적으로 불가능했다 (P4 교차검증 H5).
      // 이미 있으면 재사용하고, 경고는 **처음 한 번만** 낸다 (32채널에서 32번 반복 금지).
      auto existing = spdlog::get("Ramulator::NoRefresh");
      if (existing) {
        m_logger = existing;
        return;
      }
      m_logger = Logging::create_logger("NoRefresh");
      m_logger->warn(
          "Refresh is DISABLED for this run. Results exclude all refresh overhead. "
          "This mode exists to reproduce the JEDEC IDD measurement condition "
          "(continuous burst with no REF command) for power-anchor validation; "
          "do not use it for performance numbers.");
    };

    void tick() override { /* 의도적으로 아무것도 하지 않는다 */ };
};

}       // namespace Ramulator
