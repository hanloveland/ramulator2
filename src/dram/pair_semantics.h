#ifndef RAMULATOR_DRAM_PAIR_SEMANTICS_H
#define RAMULATOR_DRAM_PAIR_SEMANTICS_H

namespace Ramulator {

/**
 * @brief  per-bank 유지보수 커맨드(REFpb / RFMpb) 하나가 **함께 다루는 bank 수.**
 *         LPDDR5/5X 는 bank 쌍 단위이므로 2 다 (16 bank 를 8 회로 덮는다).
 *
 * ## 왜 별도 헤더인가
 *
 * 이 값을 **장치 모델과 컨트롤러 헬퍼가 따로 알고 있으면 안 된다.** 한때
 * `LPDDR5X::m_pair_size` 와 `BankPairCloser::PAIR` 로 각각 2 를 박아 두고 주석 한 줄로
 * "같아야 한다" 고만 적었다. 변이시험이 그 위험을 실증했다 — 장치 쪽만 1 로 바꾸자
 *
 *     매니저는 flat0, flat0+1 을 **예약**하고 (PAIR = 2)
 *     장치는 flat0 만 **해제**한다      (m_pair_size = 1)
 *     -> flat0+1 이 매번 누수되어 TTL(nREFI) 만료로만 풀린다
 *     -> memory_system_cycles 478,715 -> **46,505,032 (97 배)**, 오류 메시지는 없다
 *
 * 즉 두 상수가 갈리면 모델이 **조용히** 무의미해진다. 그래서 정의를 하나만 둔다.
 * (에너지 모델의 `pb_scale` 분모도 `banks_per_rank() / m_pair_size` 로 여기서 유도한다.)
 */
inline constexpr int PER_BANK_GROUP_SIZE = 2;

}  // namespace Ramulator

#endif  // RAMULATOR_DRAM_PAIR_SEMANTICS_H
