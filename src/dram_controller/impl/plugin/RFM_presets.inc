// 생성물 — 직접 편집하지 마십시오. `python3 scripts/gen_presets.py` 로 재생성.
//   원본: params/rfm.csv
#ifndef RAMULATOR_RFM_PRESETS_INC
#define RAMULATOR_RFM_PRESETS_INC
#include <map>
#include <string>

namespace Ramulator {

// ---------------------------------------------------------------------------
// P5-04 : RFM / RAA 파라미터
//
// ⚠⚠ **RAAIMT 은 밀도의 함수가 아니다** (ERRATA E-3).
//
// ⚠ **2026-08-23 논거 순서 교체 (교차검증 A-4 / WEB-11).** 초판은 여기서
// "동일 세대(2025 Rev G) 안에서는 8 Gb 48 -> 12 Gb 40 -> 16 Gb 40 으로
// 밀도가 오르면 RFM 압력도 **오른다** — 평범하고 단조롭다" 를 주논거로 썼다.
// **두 가지가 잘못됐다:**
// (a) `40 -> 40` 은 단조가 아니다 (12 Gb 와 16 Gb 가 같은 값이다).
// (b) 더 근본적으로 — **RAAIMT 이 밀도와 무관하다고 주장하면서 밀도 추세를
// 논거로 드는 것은 [REF] 와 정확히 같은 범주 오류다.** 방향만 반대다.
//
// **1순위 논거 (밀도 추세를 쓰지 않는다)**: RAAIMT 은 **벤더가 지정하는 값**이다.
// JESD79-5(DDR5) §4.41 이 RAAIMT 을 *"a DRAM **vendor specified** Initial
// Management Threshold"* 로 규정하고
// 없다.** 실측 MR27 (직접 확인): Y52Q 8 Gb `OP[5:1]=00110b: 48` /
// Y5BP 12 Gb `OP[5:1]=00101b: 40` — 둘 다 **read-only 벤더 확정 필드**다.
// 이 논거는 아래 112 논쟁에 면역이다.
//
// **2순위 논거 (세대 혼합의 실증)**: 동일 조직·동일 밀도에서 값이 다르다 —
// Y4BM (Rev D 2022-08
// Y5BP (Rev G 2025-05
// ⚠ 단 각주 필수: Micron Y52P **Rev C 06/2023** 이
// *"Corrected the RAAIMT defined bits from 01110b to 00101b which is the correct
// value for 40"* 라고 **공식 정정한 전례가 있다.** Y4BM/Y42M(둘 다 2022)은 그
// 정정 패스를 받은 적이 없다. 즉 112 가 참값인지 오타인지 **확증되지 않았다.**
// 결정적 논거를 112 에 걸면 심사자가 이 한 줄로 무너뜨린다.
//
// 결론은 그대로다: RAAIMT 은 die 리비전별 array 취약성을 따라가며 밀도와 무관하다.
// 따라서 이 표는 **밀도가 아니라 die 로 색인한다.**
//
// ⚠ **더 강한 대체 논거 — RFMTH 게이트** (이것을 논문에 쓸 것):
//
// RFMTH  = RAAIMT x tRC(abs min)
// tREFIe = tREFI / refresh-rate multiplier   (1x 에서 3906.25 ns)
//
// `tREFIe <= RFMTH` 면 **RFM 자체가 불필요**하다 — refresh 주기 안에 RAAIMT 개의
// ACT 를 물리적으로 넣을 수 없기 때문이다.
//
// ⚠⚠ **RFMTH 식에 banks_per_counter 가 빠져 있었다** (P5 교차검증 CRITICAL).
// 카운터 1개가 bank 2개를 덮으므로(E-3) 충전율은 1/tRC 가 아니라 2/tRC 다 —
// 두 bank 를 번갈아 activate 하면 tRC 하나에 카운터가 2 오를 수 있다.
//
// RFMTH = RAAIMT x tRC / banks_per_counter
//
// tRC = 61.0 ns (8533)
// RAAIMT  40 -> 1.219 us -> RFM 필요
// RAAIMT  48 -> 1.463 us -> RFM 필요
// RAAIMT 112 -> 3.414 us -> **RFM 필요**   <- 보정 전에는 6.83 us 로 "불필요" 였다
//
// **다섯 die 가 전부 RFM 이 필요하다.** 한때 이 표가 "2022 세대는 RFM 불필요" 라고
// 적었고 그것이 T3-4 의 헤드라인이었는데
// 분기점은 RAAIMT ~= 128 이고 어떤 die 도 거기 미치지 않는다.
//
// ⚠⚠ **2026-08-23 (교차검증 A-6 / WEB-13) — 이 게이트의 근거 등급을 낮춘다.**
// 세 가지를 정직하게 적는다:
// (1) **`/ banks_per_counter` 를 적는 공개 출처가 없다.** 확인된 원 출처는
// Micron 특허 US2020/0043545 (`RFMTH = RAAIMT x tRC`) 와 공개 노트
// (`RFMTH = RAAIMT x tRC absolute min`) 이며 **둘 다 제수가 없다.**
// 물리 논거(카운터 1개가 bank 2개를 덮으므로 충전율이 2/tRC)는 타당하지만
// **우리 유도**다. -> 라벨을 `[DS]` 가 아니라 **`[DERIVED]`** 로 읽어야 하고
// "CRITICAL 정정" 이라는 단정적 표현은 과하다. 민감도 축으로 둘 것
// (제수 1 vs 2 -> RFMTH 가 2배 갈리고 112 die 의 판정이 뒤집힌다).
// (2) **`RFMTH` 는 JESD79-5(DDR5) 원문에 단 한 번도 등장하지 않는다** (grep 0 건).
// LPDDR5 전용 용어이고 그 원문은 유료라 **이 게이트의 P1 근거는 없다**
// (P2 특허 + P3 공개 노트뿐). 논문 헤드라인 논거로 쓰지 말 것.
// (3) **"2022 세대 RFM 불필요" 를 철회하는 진짜 이유는 2배 인자가 아니다.**
// 훨씬 강하고 반박 불가한 근거가 있다: **확인한 die 전부가
// `MR27 OP[0] = 1b: "RFM is required"`** 다 — 데이터시트가 직접 그렇게 적는다
// (직접 확인 축자: Y52Q Rev G · Y5BP Rev G). RFMTH 산술을 거치지 않고
// **레지스터 값 한 줄**로 끝난다. 철회 사유를 이것으로 교체하라.
//
// ⚠ **어느 두 bank 가 한 카운터를 공유하는지는 [EST] 다** (P5 교차검증 P5-RAA-5).
// 모델은 `counter = flat_bank_id / 2` 로 **인접 flat bank** 를 묶는다
// — BG mode 에서 (BG0
// 데이터시트는 "1 of 8" 이라고만 적고 **어느 짝인지는 규정하지 않는다.**
// 대안은 bankgroup 을 가로지르는 짝(예: (BG0
// bankgroup 에 치우친 워크로드에서 RFM 빈도가 달라진다.
// -> 짝 구성은 sweep 축이어야 한다. 현재는 인접 묶음 고정 [EST].
//
// ⚠ **2022 세대 die 의 `banks_per_counter` / `counters_per_rank` 는 [EST] 다**
// (2026-08-23
// **OP[5:4] 필드가 아예 인쇄되어 있지 않다.** 그 두 행의 `2` / `8` 은 2025 세대에서
// **역상속한 추정**이며
// 확인되지 않는다. 2025 세대(Y52Q/Y5BP)는 축자 확인됨:
// `OP[5:4] = 00b: One RAA counter per two banks (1 of 8)`.
//
// ⚠ **RAA counter 는 전 밀도 공통으로 2 bank 당 1개이고 lock 되어 있다** (E-3 부수 정정).
// [REF] 는 8 Gb 만 "2 bank 당 1개" 로 적고 12/16 Gb 는 "미명시" 라 했으나
// MR57 OP[5:4]=00b 가 기본값이고 OP[3:2]=00b 라 1-of-16 설정이 금지된다.
// -> counters_per_rank = 16 bank / 2 = 8
//
// `RAADEC_mult` = RAADEC / RAAIMT.
// ⚠ **2026-08-23 정정 (교차검증 A-7 / WEB-12).** 초판은 *"[REF] 는 2 로 적는다.
// **JEDEC 통상은 1** 이므로 P5-09 에서 양안 sweep 한다"* 였다. 그 "통상 1" 은
// **DDR5 의 사실**이고 (JESD79-5 는 RFM 의 RAA 감산을 RAAIMT 고정으로 둔다)
// **LPDDR5 에는 적용되지 않는다.** LPDDR5 는 MR57 OP[1:0] 으로 감산 배수를
// 인코딩하며
// **read-only 벤더 확정 필드**다 (직접 확인: Y52Q Rev G · Y5BP Rev G 축자 동일).
// -> baseline 은 **2 로 고정**한다. `1` 은 불확실성이 아니라 **민감도 실험**이며
// 그렇게 라벨해야 한다. (이 값이 RFM 빈도를 직접 2배 가르므로 구분이 중요하다.)
// ⚠ 남는 미확보 (B-5
// LPDDR5 공개 자료에서 확인되지 않는다. DDR5 는 JESD79-5 Table 380 이 RAAIMT 또는
// 0.5 x RAAIMT 감산을 명시하지만 LPDDR5 대응 조항을 못 찾았다. 우리 가정을
// `[EST]` 로 명시하고 sweep 축으로 둔다 — 빼면 RFM 빈도를 과대계상한다.
//
// `RAAMMT` = RAAIMT x RAAMULT  [DERIVED] — 이 값을 넘으면 ACT 가 hard block 된다.
// ---------------------------------------------------------------------------
// === 2025 Rev G 세대 — 동일 세대 비교의 기준. 이것을 쓸 것 ===

// RAAMMT = RAAIMT x RAAMULT  [DERIVED]
// RAADEC = RAAIMT x RAADEC_mult
// RFMTH  = RAAIMT x tRC(abs min)   -- tREFIe <= RFMTH 면 RFM 자체가 불필요
struct RfmSpec {
  int RAAIMT, RAAMULT, RAADEC_mult, counters_per_rank, banks_per_counter;
  int density_Mb; bool arfm; const char* doc_rev;
};

// ⚠ **die 로 색인한다 — 밀도가 아니다** (ERRATA E-3).
inline const std::map<std::string, RfmSpec> rfm_presets = {
  {"Y52Q", {  48, 4, 2, 8, 2,   8192, true, "Rev G 2025-05"}},
  {"Y5BP", {  40, 4, 2, 8, 2,  12288, true, "Rev G 2025-05"}},
  {"Y52N", {  40, 4, 2, 8, 2,  16384, true, "Rev G 2025-05"}},
  {"Y4BM", { 112, 4, 2, 8, 2,  12288, false, "Rev D 2022-08"}},
  {"Y42M", { 112, 4, 2, 8, 2,  16384, true, "Rev B 2022-11"}},
};

}  // namespace Ramulator
#endif
