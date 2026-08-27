// 생성물 — 직접 편집하지 마십시오. `python3 scripts/gen_presets.py` 로 재생성.
//   원본: params/rfm.csv
#ifndef RAMULATOR_RFM_PRESETS_INC
#define RAMULATOR_RFM_PRESETS_INC
#include <map>
#include <string>

namespace Ramulator {

//
// ★★ **[2026-08-28 / D8] `cpr_bpc_label` 컬럼 신설 — 행 라벨이 컬럼 추정을 덮고 있었다.**
//
// 이 파일의 헤더 산문은 `counters_per_rank`/`banks_per_counter` 를 축자로
// "2025 세대에서 **역상속한 추정**" 이라 적으면서
// 코퍼스로 헤더의 사실 주장을 검증했고 **맞다**:
// · `[DS-A]` Y52Q Rev G MR57 은 축자
// `OP[5:4] = 00b: One RAA counter per two banks (1 of 8)` 를 인쇄한다 (+`RFMSBC` 열 머리).
// · `[DS-B]` Y4BM Rev D MR57 은 `OP[1:0]`·`OP[3:2]` 만 인쇄하고 **`OP[5:4]` 가 없다.**
// · `[DS-C]` Y42M Rev B MR57 은 `OP[1:0]`·`OP[3:2]`·`OP[7:6]` 만 인쇄하고 **`OP[5:4]` 가 없다.**
// · 축자 `RAA counter per` 카운트: `[DS-A]` **1** / `[DS-B]` **0** / `[DS-C]` **0**.
// (두 문서의 `OP[5:4]` 1 회는 **다른 레지스터** — `Write link ECC disabled` 다.)
//
// ⚠⚠ `check_labels (f)`(thermal.csv θ) · `idd.csv` 269 행에 이어 **같은 실패 유형 3 번째**다:
// **행 단위 라벨이 컬럼 단위 등급을 가린다.** 그래서 컬럼을 분리한다.
//
// 등급 근거 (보유 문서 기준):
// `Y52Q` **[DS]**  — 보유 PDF 에서 `OP[5:4]` 축자 확인.
// `Y5BP` **[DS?]** — `source` 는 `[DS-D] Rev G ... MR57` 을 가리키나 **PDF/추출본을 보유하지
// 않는다** -> 재검증 불가. 값은 유지하고 등급만 내린다.
// `Y52N` **[DS?]** — 스크래치패드 추출본에는 `OP[5:4]` 축자가 있으나 **PDF 미보유**이고 그 문서는
// `Micron Confidential and Proprietary / Preliminary` 이며 automotive 다.
// `Y4BM` **[EST]** — 그 문서가 필드를 인쇄하지 않는다. 2025 세대 역상속 추정이다.
// `Y42M` **[EST]** — 동상.
//
// ⚠ **값(8 / 2)은 바꾸지 않는다** — 역상속이 틀렸다는 근거도 없다. 등급만 정직하게 내린다.
// `RAAIMT`/`RAAMULT`/`RAADEC_mult`/`arfm` 은 네 문서 모두에서 축자 확인되므로 행 `label`
// `[DS]` 는 그 컬럼들에 대해 유효하다.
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
// 🔴🔴 **[ERRATA E-14
// 삭제한 내용: *"RFMTH 식에 banks_per_counter 가 빠져 있었다 (P5 CRITICAL) …
// RFMTH = RAAIMT x tRC / banks_per_counter … 우리 식에서는 다섯 die 가 전부 RFM 이
// 필요하다 … 분기점 RAAIMT ~= 128 … 논문에서는 양쪽을 밴드로 보고할 것
// (둘 다 기본 false = 종전 동작)"*.
// **그 서술은 (i) 식이 틀렸고 (ii) 결론이 틀렸고 (iii) 기본값 서술이 코드와
// 정면 충돌했다** (`raa_manager.cpp` 는 둘 다 `default_val(true)` 다).
//
// 스펙 축자는 제수가 없다: `RFMTH = RAAIMT * tRC absolute min`.
// 워크드 예제가 제수를 직접 반증한다 —
// Table 319 (p.463) `RFMSB(OP[3:2])=00b` -> `RFMSBC` Default `00b`
// = 1 카운터 / **2** bank : RFMTH **9600 ns** = `(160*60 ns)`
// Table 320 (p.464) `RFMSB/RFMSBC = 01b/01b`
// = 1 카운터 / **1** bank : RFMTH **9600 ns** — 동일
// -> RFMTH 는 카운터 granularity 에 **불변**이다.
// 그리고 tRC 는 speed-bin 반올림(60.97 ns)이 아니라 **absolute min 60 ns** 다.
//
// ⚠ Table 320 의 regime 은 **아래 다섯 die 전부 도달 불가**다 — 전부
// `MR27 OP[3:2] = 00b: Single Bank Mode not supported` 이고 Table 182 NOTE 1 이
// `OP[3:2]=00B` 일 때 `OP[5:4]=01B` 설정을 금지한다. 즉 Table 320 은
// **식의 형태에 대한 증거**이고 우리 부품의 동작점이 아니다.
// -> 따라서 `banks_per_counter` 는 이 부품들에서 사실상 2 로 고정이다
// (컨트롤러 선택이라는 E-12(9) 의 지적은 일반 명제로는 맞다).
//
// ⚠ "스펙 예제가 2/tRC 충전율 논거를 반증한다" 고 쓰면 **과잉주장**이다.
// 반증되는 것은 RFMTH **식에 제수가 들어간다**는 것뿐이다. 물리 논거는 여전히
// 참이다 — LPDDR5X `tRRD = max(3.75 ns
// Table 381 의 5.00 ns 로 다르다) << `tRC = 60 ns` 이므로 pair 내 두 bank 는
// 각각 독립적으로 tRC 당 1 ACT 를 낼 수 있다. 스펙은 RFMTH 를 **per-bank 물리
// 상한**으로 정의하고 회계 granularity 를 보정하지 **않기로 한** 것이다.
//
// 정정된 실측 (`lp5x_raa`
// die (RAAIMT)  RFMTH      gate     n_RFMab  억제      cycles
// Y5BP  (40)    2.400 us   필요        206      0      429
// Y52N  (40)    2.400 us   필요        206      0      429
// Y52Q  (48)    2.880 us   필요        206      0      429
// Y4BM (112)    6.720 us   **면제**      0   55
// Y42M (112)    6.720 us   **면제**      0   55
// 반사실(`honor_rfmth_exemption: false`)과 대조하면 면제가
// **실행시간 2.98 % (376
//
// 분기점: `RAAIMT >= 3.90625/0.060 = 65.104` (**65.1 로 반올림하지 말 것** —
// 반올림값은 RM 상한을 느슨하게 만든다). RAAIMT 은 8 의 배수이므로
// 실질 **64 필수 / 72 면제**.
// 온도 축: `tREFIe = 3.906 us x RM` (RM = MR4 **interval** 배수) 이므로
// 면제 조건은 `RM <= RAAIMT / 65.104`.
// ⚠ 방향 주의 — **뜨거우면 면제가 쉬워진다** (tREFIe 가 짧아지므로).
// RFM 이 가장 아픈 곳은 **차가운 쪽**(`1.7x`~`8x`)이다.
//
// ⚠ `tRC absolute min = 60 ns` 는 **하한**이며 "속도 무관" 이 아니다:
// - 저주파: Table 396 의 CK 열에 67 MHz 가 있고 그 지점 `3nCK = 44.8 ns > 42`
// -> `tRC min = 74.6 ns`. **`max()` 형태를 유지하는 이유가 이것이다.**
// - 온도 디레이트: Table 406 (p.536) `tRC Min tRC + 3.75 ns` -> 63.75 ns
// (85~105 C
// - Enhanced DVFSC: Table 404 (p.535) `tRPpb Min max(20ns
// 셋 다 RFMTH 를 **키우므로** 면제가 쉬워지고 60 ns 기준이 **보수적**이다.
//
// ⚠ 파라미터 기본값: `rfmth_spec_formula` / `honor_rfmth_exemption` 은
// **둘 다 기본 `true` = 스펙 동작**이다. `false` 는 종전(틀린) 결과 재현 ·
// 변이시험 · 민감도 대조용이다. 반대쪽 끝점은
// `validation/configs/lp5x_raa_counterfactual.yaml` 이 담당한다.
//
// ⚠⚠ **2026-08-23 (교차검증 A-6 / WEB-13) — 이 게이트의 근거 등급을 낮춘다.**
// 세 가지를 정직하게 적는다:
// (1) **`/ banks_per_counter` 를 적는 출처가 없다 — 이제 스펙 원문으로 확정됐다.**
// ★ [DS-SKX] §7.7.5.1 축자: **"RFMTH = RAAIMT * tRC absolute min"** —
// 제수가 없다 (2026-08-23
// "Maximum interval between two REFab without RFM requirement is defined with
// following formula 'tREFIe <= RFMTH'" — 우리 서술과 일치한다.
// 앞서 확인한 P2/P3 출처(Micron 특허 US2020/0043545
// 물리 논거(카운터 1개가 bank 2개를 덮으므로 충전율이 2/tRC)는 타당하지만
// **우리 유도**다.
// 🔴 **[E-14
// 민감도 축" 에서 멈췄는데
// (Table 319/320 이 두 granularity 양쪽에서 RFMTH 9600 ns). -> **강등이 아니라
// 폐기**다. 제수를 제거하고 `tRC` 도 abs min 으로 정정했다. `false` 경로는
// 민감도가 아니라 **종전(틀린) 결과 재현용**으로만 남긴다.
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
// ⚠ **112 계열 die 의 `banks_per_counter` / `counters_per_rank` 는 [EST] 다**
// (2026-08-23
// 이미 있었다 (E-14 (5)).
// ⚠⚠ **[2026-08-27 정정 (S4)] 종전 판은 여기서 `Y42M Rev F 는 2024-05 까지 현행이었고`
// `Y42M(**Rev F 2024-05**; 종전 Rev B 2022-11 은 Rev B=04/2022 와 Rev D=11/2022 를
// 합성한 라벨이었다)` 라고 적었다. **그 리비전 이력이 어느 문서에도 없다.**
// 우리가 보유한 Y42M 은 automotive **Rev B 11/2022 한 종**이고 그 이력은 원문 축자로
// `Rev. B – 11/2022` / `Rev. A – 05/2022` 둘뿐이다. `04/2022` 를 가진 것은 Y4BM 인데
// 거기서도 Rev **C** 다 (D 08/2022 / C 04/2022 / B 12/2021 / A 10/2021).
// `Y42M Rev F 05/2024` 는 **코퍼스에 없다** — 존재 여부를 여기서 확인할 수 없으므로
// 인용하지 않는다. 즉 종전 "정정" 은 **정정이 아니라 회귀**였다.
// Y4BM(Rev D 2022-08) 과 Y42M(Rev B 2022-11) 의 MR57 에는
// **OP[5:4] 필드가 아예 인쇄되어 있지 않다.** 그 두 행의 `2` / `8` 은 2025 세대에서
// **역상속한 추정**이며
// 확인되지 않는다. 2025 세대(Y52Q/Y5BP)는 축자 확인됨:
// `OP[5:4] = 00b: One RAA counter per two banks (1 of 8)`.
//
// ⚠ **RAA counter 는 전 밀도 공통으로 2 bank 당 1개다** (E-3 부수 정정).
// ⚠ "lock" 은 부정확하다 — `MR57 OP[5:4] RFMSBC` 는 **Write-only(컨트롤러 선택)** 이고
// read-only `OP[3:2] RFMSB` 가 상한만 정한다 (E-12(9)). **그러나 이 표의 다섯 die 는
// 전부 `RFMSB = 00b`(Single Bank Mode 미지원)** 이므로 Table 182 NOTE 1 에 의해
// `RFMSBC = 01b` 설정이 불법이고 → **이 부품들에서는 사실상 2 로 고정**이다.
// ⚠ 그리고 이 값은 **RFMTH 에 영향을 주지 않는다** (E-14).
// [REF] 는 8 Gb 만 "2 bank 당 1개" 로 적고 12/16 Gb 는 "미명시" 라 했으나
// MR57 OP[5:4]=00b 가 기본값이고 OP[3:2]=00b 라 1-of-16 설정이 금지된다.
// -> counters_per_rank = 16 bank / 2 = 8
//
// `RAADEC_mult` = RAADEC / RAAIMT.
// ★ **스펙 규범으로 확정** (2026-08-23
// "The decrease in RAA count for an RFM command is determined by the RAAIMT multiplier
// value **RAADEC**
// 그리고 REF 는 **RAAIMT 만큼** 감산한다 (E-12 (1)) — 우리 구현
// (`dec = is_rfm ? m_RAADEC : m_RAAIMT`) 이 이미 맞았다.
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
