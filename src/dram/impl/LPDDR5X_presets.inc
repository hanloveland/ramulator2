// ===========================================================================
//  LPDDR5X_presets.inc  —  자동 생성 파일. 직접 편집하지 마십시오.
//
//  생성기 : scripts/gen_presets.py
//  입력   : params/org.csv
//  재생성 : python3 scripts/gen_presets.py
//  동기화 : python3 scripts/gen_presets.py --check   (V-06)
// ===========================================================================

inline static const std::map<std::string, Organization> org_presets = {
  //  name                            density   DQ    { Ch  Ra  Bg  Ba    Ro     Co }
  // ---------------------------------------------------------------------------
  // P2-01 : LPDDR5X organization 파라미터 DB
  //
  // 규약
  // column  = 데이터시트 column 수(64) x native BL(16) = 1024
  // Ramulator 의 column 레벨은 device 1-beat 단위다. 64 를 그대로 넣으면
  // density sanity check 가 512 Mb != 8192 Mb 로 거부한다.
  // page_B  = column x dq / 8  (검증용. I5 가 주소 매퍼 row span 과 대조한다)
  // row     = 비2진 밀도는 유효 개수. 주소 필드에 구멍이 있다 (note 참조)
  //
  // LPDDR5X 는 BG mode 와 16B mode 만 갖는다. **8B mode 는 없다** —
  // [DS] JESD209-5C section 2.2.3: "the contents of this standard related to 8B Mode
  // apply only to LPDDR5 SDRAM and do not apply to LPDDR5X SDRAM" (MR3 NOTE 7 동일).
  // ([REF] 1.1 의 "8B mode: 8Gb 미지원 / 12·16Gb 지원" 은 방향이 반대다 —
  // 실제 경계는 밀도가 아니라 LPDDR5 vs LPDDR5X.)
  //
  // 16B mode 는 <= 3200 Mb/s (Micron extended 16B 는 4267
  // WCK:CK 2:1 전용 + link ECC off + DVFSC off + FSP 필수) — [DS-A] Table 9
  // ---------------------------------------------------------------------------
  // === die 단위 : BG mode (4 BG x 4 bank = 16 bank
  {"LPDDR5X_2Gb_x16",                      {  2048, 16, { 1,  1,  4,  4,   8192,   1024}}},  // [DS] JESD209-5C T6/T10
  // [ORG-02] 비활성 — row 가 2의 거듭제곱이 아니라 주소 매퍼가 조용히 잘라낸다
  // LPDDR5X_3Gb_x16
  {"LPDDR5X_4Gb_x16",                      {  4096, 16, { 1,  1,  4,  4,  16384,   1024}}},  // [DS] JESD209-5C T6/T10
  // [ORG-02] 비활성 — row 가 2의 거듭제곱이 아니라 주소 매퍼가 조용히 잘라낸다
  // LPDDR5X_6Gb_x16
  {"LPDDR5X_8Gb_x16",                      {  8192, 16, { 1,  1,  4,  4,  32768,   1024}}},  // [DS] DS-A Table 4 Rev G / T6 — R[14:0]
  // [ORG-02] 비활성 — row 가 2의 거듭제곱이 아니라 주소 매퍼가 조용히 잘라낸다
  // LPDDR5X_12Gb_x16
  {"LPDDR5X_16Gb_x16",                     { 16384, 16, { 1,  1,  4,  4,  65536,   1024}}},  // [DS] DS-C / T6 — R[15:0]
  // [ORG-02] 비활성 — row 가 2의 거듭제곱이 아니라 주소 매퍼가 조용히 잘라낸다
  // LPDDR5X_24Gb_x16
  {"LPDDR5X_32Gb_x16",                     { 32768, 16, { 1,  1,  4,  4, 131072,   1024}}},  // [DS] JESD209-5C T6 / Micron 2026-03-03 — R[16:0]. ⚠ **채널당 32 Gb** — 대응 출하 부품 없음. 'monolithic 32Gb 2026-03 샘플 출하' 라고 적혀 있었는데 그 부품은 32 Gb/**package** (= 8 Gb/channel,  아래 LPDDR5X_pkg_x64_4ch_1r_8Gb) 다. 패키지 용량을 채널 밀도로 오귀속한 것 (A-11/WEB-07). 실제 monolithic 32 Gb die 데이터시트는 비공개 (X-04) | ⚠ **행 주소 폭 주의 (2026-08-27)**: 이 행의 `R[16:0]` 은 **x16 모드** 값이다 (131,072 = 2^17). **x8 byte mode 에서는 row 가 2 배**가 되어 262,144 = 2^18 -> **R[17:0]** 이다 ([DS-SKX] Table 7 의 262,144 열이 축자로 `R0 – R17`). `validation/baseline_evidence/P1_crosscheck.md` 가 x8 문맥에서 `R[16:0]` 이라 적었던 것을 정정했다 — **두 값은 모드가 달라 둘 다 맞다.** 한쪽을 다른 쪽으로 고치지 말 것.
  // === die 단위 : 16B mode (1 x 16 bank
  {"LPDDR5X_8Gb_x16_16B",                  {  8192, 16, { 1,  1,  1, 16,  32768,   1024}}},  // [DS] JESD209-5C T6/T10 — 16B mode 는 tCCD 단일 (Any Bank to Bank)
  {"LPDDR5X_16Gb_x16_16B",                 { 16384, 16, { 1,  1,  1, 16,  65536,   1024}}},  // [DS] JESD209-5C T6/T10
  {"LPDDR5X_32Gb_x16_16B",                 { 32768, 16, { 1,  1,  1, 16, 131072,   1024}}},  // [DS] JESD209-5C T6/T10
  // === 패키지 단위 (rank <= 4
  // [REF] 1.3 은 rank <= 2 라 했으나 그것은 Micron **컴포넌트 패키지**가 CS0/CS1 만
  // 노출하는 속성이다.
  // ★ **[2026-08-27] P2 -> P1. 원문을 열었다** — `CAMM_DOC/CAMM Spec/JESD328-J0-RCA_v1.0.pdf`
  // 표준 Page 1 §1 Scope 축자 (추출본 line 349):
  // "This standard
  // (SOCAMM2) Raw Card A Annex
  // **up to 4 Rank** LPDDR5/5X SOCAMM2."
  // 종전 주석은 `(검색 색인 경유
  // 403 은 사실이었으나 **무관해졌다**: 사용자가 원문을 보유하고 있었다. -> E-5 CLOSED.
  // ⚠ 정확히 하자면 이 문장은 **적용범위 서술**이고 `shall` 규범문이 아니다. 그리고 "up to
  // 4 Rank" 는 문법적으로 **모듈**을 수식한다 (명사구 머리가 `SOCAMM2`). 규범적 상한의
  // 더 강한 근거는 **핀 수**다 — JESD328 축자 "CS[3:0]  Input  VDD2H  Chip Select: ...
  // CS provides for external Rank selection on systems with multiple Ranks." 와
  // 315-ball NOTE 1 "RFU pins in red text are CS signals for 4ranks support
  // J4 = CS3_A
  // **주소지정 자체가 불가능**하다. rank<=4 는 이 셋으로 3 중 확증된다.
  {"LPDDR5X_pkg_x32_2ch_1r_8Gb",           {  8192, 16, { 2,  1,  4,  4,  32768,   1024}}},  // [DS] DS-A 512M32 D1 — 16 Gb 패키지
  {"LPDDR5X_pkg_x64_4ch_1r_8Gb",           {  8192, 16, { 4,  1,  4,  4,  32768,   1024}}},  // [DS] DS-A 512M64 D2 — 32 Gb 패키지. ⚠⚠ **[2026-08-28 / D6] 이것은 SOCAMM2 부품이 아니다.** `ch=4` 즉 **quad-channel (x64)** 이고, `JESD328-J0-RCA_v1.0` §3 이 Raw Card A0 의 SDRAM Package Type 으로 허용하는 것은 **315 Ball FBGA · 2/4/8/16-Die Dual Channel (x32)** 뿐이다. 이 preset 은 **컴포넌트 레벨 대조군**이다 — [REF] §4.1 의 T3-5 앵커가 이 부품(441-ball EK)이므로 제거하면 검증된 앵커가 죽는다. ⚠ 모듈 레벨 결론에 인용 금지. `thermal.csv` 의 §3 블록 참조
  {"LPDDR5X_pkg_x64_4ch_1r_16Gb",          { 16384, 16, { 4,  1,  4,  4,  65536,   1024}}},  // [DS] DS-C 1G64 D4 — 64 Gb 패키지
  {"LPDDR5X_pkg_x64_4ch_2r_16Gb",          { 16384, 16, { 4,  2,  4,  4,  65536,   1024}}},  // [DS] DS-C 2G64 D8 — 128 Gb 패키지
  // [ORG-02] 비활성 — row 가 2의 거듭제곱이 아니라 주소 매퍼가 조용히 잘라낸다
  // LPDDR5X_pkg_x64_4ch_2r_12Gb
  // === SOCAMM2 모듈 단위 =======================================================
  // ⚠ [ORG-01] **preset 이름을 실제 모델링 용량으로 바꿨다.**
  // Ramulator 의 총용량 = channel x rank x density(die 당) 이므로
  // 8ch x 4rank x 16Gb = 512 Gb = **64 GiB** 이지 128 GB 가 아니다.
  // 모듈 128 GB 는 rank 당 **x8 byte-slice die 2개**를 전제하는데 모델은 dq=16 die
  // 1개만 둔다 (byte-slice 를 매퍼에 반영하면 D5(channel_width != dq) 가 재발한다).
  // -> 이름을 die 밀도로 바꾸고
  // 매퍼/I5 에는 절대 반영하지 말 것. 총용량 리포트와 **P4 에너지 최종 곱셈 계수**로만 쓴다.
  // 라벨도 [DERIVED] -> [EST] (주석 자신이 "die->rank 매핑 미공개" 라 적고 있었다)
  // [DERIVED] 공개값에서 유도. 근거:
  // SK hynix 제품 페이지  : 모듈당 153.6 GB/s
  // NVIDIA Vera 백서      : "SOCAMM2 modules each have a 128-bit data width...
  // you only need 8 of them to reach the full 1024-bit"
  // Micron                : 모듈당 64 die (16-die 스택 4개)
  // JESD328-J0-RCA        : up to 4 Rank
  // 산술: 8 ch x 4 rank x (x8 byte-slice die 2개) = 64 die
  // 128 GB : 4R x 2 die x 16 Gb = 128 Gb/ch x 8 ch
  // 192 GB : 4R x 2 die x 24 Gb = 192 Gb/ch x 8 ch
  // 256 GB : 4R x 2 die x 32 Gb = 256 Gb/ch x 8 ch
  // 대역폭 : 8 ch x 19.2 GB/s @9600 = 153.6 GB/s  (벤더 공개값과 일치)
  //
  // ⚠⚠ **[2026-08-27] 위 153.6 GB/s(=PC5-9600) 는 이 블록의 rank=4 구성과 함께 성립하지 않는다.**
  // `rank=4` + `dies_per_rank=2 (x8)` = **16DP** 이고
  // Speeds (표준 Page 2
  // Speed                          PC5-6400  PC5-7500  PC5-8533  PC5-9600
  // LPDDR5/5x 4DP
  // LPDDR5/5x 8DP
  // LPDDR5/5x 16DP
  // 빈칸은 조판이 아니다 — bbox 로 확인했다 (16DP 행에 x∈[415
  // 432.4/501.3 에 글리프를 놓는다). 그리고 표에 `X` 마크가 **0 개**이므로 NOTE 1 의
  // "approved from previous ballots" 로 빈칸을 읽을 수 없다.
  // 기전도 스펙이 말한다 — Table 12 NOTE 1 축자: "CS2 and CS3 are used with 4-rank packages.
  // **Bus speed will be lower than 1-rank or 2-rank packages.**"
  // -> **A0 상 4-rank 상한 = 8 ch x 7500 MT/s x 2 B = 120.0 GB/s** (153.6 대비 -21.875 %).
  // ⚠ 범위: 이 제약은 **등록 reference raw card A0 (v1.00)** 의 발라팅 기록이다. JESD328
  // 본문에는 속도 등급 표가 없고(`7500`/`8533`/`9600` 전문 0 회) annex 에 `shall` 이 0 개다.
  // JESD328 §1 축자: "Reference design examples are included ... Modifications to these
  // reference designs may be required ...". 벤더 자체 raw card 는 구속되지 않으므로 벤더의
  // 153.6 GB/s 공개값과 **모순이 아니다** — 두 값은 rank 구성이 다르고 둘 다 맞다.
  //
  // ★ **[2026-08-27] die->rank 매핑은 미공개가 아니다 — 스펙이 공표한다 (P1).**
  // 근거 두 개를 **함께** 인용해야 한다:
  // (1) JESD328-J0-RCA_v1.0 **Figure 2** (표준 Page 4) 축자:
  // "Figure 2 — LPDDR5/5X SOCAMM2
  // per Package"   -> 모듈 = 패키지 4 x 서브채널 2 = 8 채널
  // (2) 같은 문서 §4 축자 "LPDDR5/5x 16DP
  // 산술 폐합: 16 die / 2 서브채널 = 8 die/채널; 8 / 4 rank = **채널·rank 당 x8 die 2 개 = x16**
  // (= §1 의 x32 패키지 = 2 x x16 ✓). 4DP -> 1 die x16 ✓ / 8DP -> 2 die x8 ✓.
  // 독립 확증 (1): JESD328 Table 1 `LP5 SDRAMs supported` 의 `16Gb: ... 128Gb (8x8)
  // 가 RCA §4 의 `4->x16 / 8->x8 / 16->x8` 짝과 완전 일치한다.
  // ★ 독립 확증 (2) — **[2026-08-28 / D8] 같은 315-ball 계열의 자매 raw card 가 조직을 표로 준다.**
  // `JESD318-F0-RCE_v2.0` §1 Scope 축자: `defines the design detail of eight x16 subchannels
  // from four 315-ball dual channel` — **RCA A0 와 동일 토폴로지**(4 패키지 x 2 채널 = 8 서브채널).
  // 같은 문서 `Table 2 — CAMM2 Module Configuration` 축자 (관련 열만):
  // Package Density(Gb) | Die/Pkg | Ch/Pkg | I/O per Die | **CS Per Channel** | Ch Org
  // 32          |    2    |   2    |     16      |        1           |  8x16
  // 64          |    4    |   2    |     16      |        2           |  8x16
  // 128          |    8    |   2    |    **8**    |        2           | **8x(2x8)**
  // 256          |   16    |   2    |    **8**    |      **4**         | **8x(2x8)**
  // -> `CS Per Channel` = **채널당 rank 수**이고
  // 구성**됨을 뜻한다. 즉 우리 `rank=4
  // **1 차 문서로 확증**되고 `8 rank x x16 1` 대안은 다시 배제된다.
  // ⚠ 그러나 그 표는 **CAMM2** 모듈이다 (`Package Per CAMM2`
  // MO-357`; SOCAMM2 는 MO-338A). 패키지 계열은 같고 모듈은 다르다 -> **보강 출처**로만 쓴다.
  // ⚠⚠ **[2026-08-28 / D6] 그리고 그 보강은 16DP 에 대해 한 단계 더 약하다 — CAMM2 계열
  // **내부에서** 상한이 어긋난다.** `JESD318B` (CAMM2 **Common** Standard) Table 1 축자:
  // `LP5 SDRAMs supported          32 Gb (2x16)
  // -> **`256 Gb (16x8)` 행이 없다.** 그런데 위에 인용한 `JESD318-F0-RCE_v2.0` (raw card E
  // **부속서**) Table 2 에는 `256 Gb / 16 die` 행이 **있다.** 즉 **부속서가 공통 표준의
  // 사다리를 초과한다.**
  // -> 따라서 RCE Table 2 의 `CS Per Channel = 4` 행은 **CAMM2 공통 표준이 열거하지 않는
  // 구성**이다. `CS Per Channel = rank` 라는 **매핑 논리**는 4 행 전체에서 일관되므로
  // 그 논리의 보강으로는 유효하지만
  // 쓸 수 없다.**
  // ⚠ 반대 방향으로는 흥미롭다: SOCAMM2 (`JESD328` Table 1) 는 `256Gb(16x8)` 과
  // `512Gb(16x8)` 을 **싣는다** — 즉 **16DP 는 LP5 모듈 계열에서 SOCAMM2 쪽이 더 넓다.**
  // ⚠ 16 Gb die 에서는 두 스펙이 정확히 일치한다: 패키지 256 Gb · 모듈 **128 GB** · `16x8`.
  // ⚠⚠ 같은 표의 `Signal Loading` 열(CK / C-A / CS / DQ-DQS)은 **전사하지 않았다** — `-layout`
  // 추출에서 헤더가 뭉개져 열 대응이 모호하고
  // **bbox 로 확인하지 않은 표 값은 전사하지 않는다.**
  // -> 대안 후보 `8 rank x x16 die 1 개` 는 **죽는다** (CS[3:0] 4 핀 · §1 up to 4 Rank ·
  // byte 234 최대 4 package rank · Table 1 사다리에 `8x16` 항목 부재).
  // ⚠⚠ **`SPD byte 234` 를 단독 근거로 쓰지 말 것.** 그 바이트는 DP 를 인코딩하지 **않는다** —
  // `4DP – 2 package rank` 와 `8DP – 2 package rank` 가 **둘 다 0x08** 이다 (원문 확인).
  // 비트 필드 D[5:3] 는 rank 수만 담고 die 수는 별개 바이트(6/12/16)에 있다. 매핑은 그 표의
  // **자유서술 Description 컬럼**에 있을 뿐이다. 종전 라운드가 "byte 234 가 매핑을 열거한다"
  // 고 적었는데 그 **기전 주장은 거짓**이다 (사실 자체는 맞다).
  {"LPDDR5X_socamm2_16Gbdie",              { 16384, 16, { 8,  4,  4,  4,  65536,   1024}}},  // [EST] JESD328 Table 1 (x128/x16/8ch/16Gb 사다리 16x8) + JESD328-J0-RCA_v1.0 §4 (16DP x8 4-rank) + Figure 2 (4 패키지 x 2 서브채널) — 8ch x 4rank x 16Gb (= 16DP). ★ dies_per_rank=2 (x8 byte_slice) 는 [DS] 로 확정 — **sweep 축이 아니다**. 종전 note 는 die->rank 매핑이 미공개라며 `dies_per_rank 1 (8R x x16 die 1개)` 을 대안 가지로 적었는데 그 구성은 **스펙상 존재하지 않는다** (Table 1 사다리에 8x16 부재 · CS[3:0] 4 핀 · byte 234 최대 4 rank). ⚠ label 이 [EST] 로 남는 이유는 die->rank 가 아니라 **출하 SKU 가 DP 사다리의 어느 칸인가**가 미해결이기 때문이다 (E-5 의 Y63N 8DP vs 16DP). ⚠⚠ 이 행 자체를 [DS] 로 승격하지 말 것 — 값 컬럼 13 개 중 JESD328 Table 1 이 뒷받침하는 것은 density_Mb/dq/channel **3 개뿐**이고, [EST] 였던 rank=4 와 dies_per_rank=2 는 Table 1 에 **없다**(RCA 근거다). 행 단위 단일 라벨로는 컬럼별 등급을 표현할 수 없다 — check_labels (f) 와 같은 실패 유형. ⚠ 4-rank(16DP) 는 PC5-7500 상한 -> 120.0 GB/s. 위 블록 주석 참조
  // [ORG-02] 비활성 — row 가 2의 거듭제곱이 아니라 주소 매퍼가 조용히 잘라낸다
  // LPDDR5X_socamm2_24Gbdie
  {"LPDDR5X_socamm2_32Gbdie",              { 32768, 16, { 8,  4,  4,  4, 131072,   1024}}},  // [EST] 동상 — 8ch x 4rank x 32Gb (2026-03 샘플) (= 16DP). ★ dies_per_rank 는 **sweep 축이 아니다** — dies_per_rank=2 (x8) 가 [DS] 로 확정 (JESD328-J0-RCA §4 + Figure 2). 유효한 sweep 축은 하나뿐: 32Gb die 의 채널 구성 x16 1ch(tRFCab 380) vs x32 2ch(280) -> 후자는 -p org.preset=LPDDR5X_16Gb_x16 -p org.channel=16 으로 표현. ⚠ 4-rank(16DP) 는 PC5-7500 상한 -> 120.0 GB/s (153.6 은 2-rank 한정). ⚠ 32Gb x 16DP = 512 Gb/패키지 -> 모듈 256 GB 로 JESD328 Table 1 상한 칸이다
};

// [ORG-01] dies_per_rank — **회계 전용**. 주소 매퍼/I5 에 반영 금지 (D5 재발).
//   주소 공간·용량 계산에는 쓰지 않는다 (매퍼가 무시하므로 총용량 리포트에도
//   반영되지 않는다). 유일한 소비자는 P4 에너지의 항별 계수 k_bg / k_cmd 이며,
//   그 배분은 아래 die_arrangement_presets 가 정한다.
inline static const std::map<std::string, int> dies_per_rank_presets = {
  {"LPDDR5X_2Gb_x16", 1},
  {"LPDDR5X_4Gb_x16", 1},
  {"LPDDR5X_8Gb_x16", 1},
  {"LPDDR5X_16Gb_x16", 1},
  {"LPDDR5X_32Gb_x16", 1},
  {"LPDDR5X_8Gb_x16_16B", 1},
  {"LPDDR5X_16Gb_x16_16B", 1},
  {"LPDDR5X_32Gb_x16_16B", 1},
  {"LPDDR5X_pkg_x32_2ch_1r_8Gb", 1},
  {"LPDDR5X_pkg_x64_4ch_1r_8Gb", 1},
  {"LPDDR5X_pkg_x64_4ch_1r_16Gb", 1},
  {"LPDDR5X_pkg_x64_4ch_2r_16Gb", 1},
  {"LPDDR5X_socamm2_16Gbdie", 2},
  {"LPDDR5X_socamm2_32Gbdie", 2},
};

// [H3] die 배치 — dies_per_rank 를 **어느 에너지 항에 곱할지**를 정한다.
//   byte_slice       : x8 die N 개가 하나의 x16 채널을 나눠 구동.
//                      배경/refresh x N, 접근(IDD0/IDD4R/IDD4W) x 1.
//                      x16 IDD 표가 이미 버스 전체를 덮기 때문이다.
//   separate_channel : die 마다 독립 채널 (Ramulator 의 channel 축이 표현).
//   lockstep         : die 마다 x16 을 병렬 구동 — 모든 항 x N (org.dq 도 배가 필요).
//   두 해석의 차이가 보고 전력의 84% 이므로 **단정하지 말고 기록**한다.
inline static const std::map<std::string, std::string> die_arrangement_presets = {
  {"LPDDR5X_2Gb_x16", "monolithic"},
  {"LPDDR5X_4Gb_x16", "monolithic"},
  {"LPDDR5X_8Gb_x16", "monolithic"},
  {"LPDDR5X_16Gb_x16", "monolithic"},
  {"LPDDR5X_32Gb_x16", "monolithic"},
  {"LPDDR5X_8Gb_x16_16B", "monolithic"},
  {"LPDDR5X_16Gb_x16_16B", "monolithic"},
  {"LPDDR5X_32Gb_x16_16B", "monolithic"},
  {"LPDDR5X_pkg_x32_2ch_1r_8Gb", "monolithic"},
  {"LPDDR5X_pkg_x64_4ch_1r_8Gb", "monolithic"},
  {"LPDDR5X_pkg_x64_4ch_1r_16Gb", "monolithic"},
  {"LPDDR5X_pkg_x64_4ch_2r_16Gb", "monolithic"},
  {"LPDDR5X_socamm2_16Gbdie", "byte_slice"},
  {"LPDDR5X_socamm2_32Gbdie", "byte_slice"},
};

// --- 코어 AC 타이밍 (ns 기준) — params/timing_core.csv -------------------
// ⚠⚠ **[2026-08-28 / D6] 우리 모델은 `8B Mode` 를 다루지 않는다 — 스펙은 그것을 A0 구성에 포함한다.**
// `JESD328-J0-RCA_v1.0` §3 SDRAM Configuration 의 `# of Bank groups/Banks in a Group` 열 축자:
// `BG Mode : 4/4` · `16B Mode: 16/1` · **`8B Mode: 8/1`**
// 우리 `params/org.csv` 의 `bank_mode` 는 **`BG` 11 행 + `16B` 3 행**이고 `8B` 는 **0 행**이다.
// -> Raw Card A0 이 지원한다고 열거한 세 모드 중 **하나를 한 번도 돌리지 않는다.**
//
// ⚠ 그리고 8B mode 는 타이밍이 다르다 — 이 파일 자신이 두 곳에서 그것을 적고 있다:
// `nRRD` note 축자 `LPDDR5 는 5.00ns / **8B mode 는 10.00ns**`
// `nFAW` note 축자 `LPDDR5 는 20.00ns`
// 그리고 `timing_refresh.csv` 헤더가 `tPBR2ACT 7.5 ns (BG/16B 한정
// -> 즉 **8B 값 일부는 이미 알고 있으면서 축을 만들지 않았다.**
//
// ⚠⚠ **왜 지금 넣지 않는가**: 8B mode 는 `bank=8
// 바뀌고 (`nRRD`/`nFAW`/`tPBR2ACT` 가 함께 움직인다)
// 재검토해야 한다. **파라미터 한 줄이 아니라 모델 확장**이다.
// -> 별 태스크로 남긴다. 그때까지 **"A0 지원 모드 전체를 평가했다" 고 쓰지 말 것** —
// 우리가 평가한 것은 `BG` 와 `16B` 두 모드다.
// ---------------------------------------------------------------------------
// P3-01/05 : LPDDR5X 코어 AC 타이밍 (ns 기준)
//
// 각 항목은 max(ns
// **ns 로 보관하는 것이 핵심이다** — 사이클로 보관하면 WCK:CK 비율이 바뀔 때
// tCK 만 변하고 사이클 수는 그대로여서 코어 배열이 물리적으로 불가능하게
// 빨라진다 (P1-15 F1
//
// LPDDR5 와 LPDDR5X 가 다른 항목: tRRD (5.00 -> 3.75)
// -> JESD209-5C T396. LPDDR5 값을 쓰면 activate 밀도가 과소평가된다.
//
// sweep 범위는 [EST] 항목에만 필수 (V-06 이 강제).
// ---------------------------------------------------------------------------
inline static const std::vector<std::pair<std::string, CoreAC>> core_ac_ns = {
  {"nRCD",     { 18.00f, 2}},         // [DS] JESD209-5C T381 max(18ns 2nCK)
  {"nRPpb",    { 18.00f, 2}},         // [DS] JESD209-5C T381
  {"nRPab",    { 21.00f, 2}},         // [DS] JESD209-5C T381
  {"nRAS",     { 42.00f, 3}},         // [DS] JESD209-5C T381 — tRAS max = min(9*tREFI*rate 70.2us) 는 미모델
  {"nWR",      { 34.00f, 3}},         // [DS] JESD209-5C T381 — ★ **[2026-08-27 / D7] byte mode 에는 타이밍 대가가 있고 우리 모델에 x8/x16 축이 없다.** [DS-A] Y52Q Rev G 축자: `nWR x16/x8   32/34   MR2[7:4] = 1100   37/39   MR2[7:4] = 1101` -> x8 이 **두 지점 모두에서 정확히 +2 nCK** 다. ⚠⚠ **그러나 그 값은 우리 격자에 적용할 수 없다**: 그 행은 `Table 9: 16-Bank Operation @ 4.3 Gb/s` 즉 **extended 16B** 표이고 지점이 **3733 / 4267 Mb/s** 뿐이다. 우리 전력·타이밍 격자는 **7500~9600** 이고 그 지점의 x8 nWR 은 **[DS-A] 전문에서 미공개**다 (`nWR` 이 x8 과 함께 나오는 줄은 전 문서에서 line 596 **한 곳**뿐). -> 6400 IDD 공백과 **같은 부류**다: 코드 결함이 아니라 **데이터 공백**이다. ⚠ 그래서 `dies_per_rank=2 / die_arrangement=byte_slice` preset 의 타이밍은 x16 값을 쓰고 있고, 그것은 **x8 에 대해 낙관적**이다 (nWR 이 2 nCK 짧다). 그 방향을 결과 서술에 명기할 것. ⚠ 로더가 이 CSV 의 모든 행에 `ns` 를 요구하므로 `nWR_x8_adder_nCK` 같은 nCK 단위 행을 만들 수 없다 — x8 축을 넣으려면 스키마 확장이 선결이고, 그 전에 7500~9600 의 x8 nWR 을 확보해야 한다 (X 과제).
  {"nRRD",     {  3.75f, 2}},         // [DS] JESD209-5C T396 LPDDR5X BG/16B — LPDDR5 는 5.00ns / 8B mode 는 10.00ns
  {"nFAW",     { 15.00f, 0}},         // [DS] JESD209-5C T396 LPDDR5X BG/16B — LPDDR5 는 20.00ns. tFAW = 4 x tRRD 로 의도적 non-binding
  {"nWTRS",    {  6.25f, 4}},         // [DS] JESD209-5C T381
  {"nWTRL",    { 12.00f, 4}},         // [DS] JESD209-5C T381
  {"nRD2PRE",  {  7.50f, 0}},         // [DS] JESD209-5C T381/T221 — RD 커맨드 기준 PRE 하한. nRBTP 는 RU(7.5ns/tCK)-nBL_min 으로 **파생**한다 — 이전에는 5.00ns 상수로 박혀 있었고 그것은 7.5-2x1.25 로 tCK=1250ps 와 ratio=4 가 박제된 값이었다. JEDEC nRBTP 표 5개 bin(5500->4 6000->4 6400->4 7500->6 8533->6)과 2:1 두 행(=2)을 모두 역산 재현
  {"nRCDW",    {  8.00f, 2}},         // [DS] [DS-SKX] SK hynix H58G56CK8BX146 Rev 1.0 2024-03 (Jedec C 재수록) 9.3 core AC NOTE 1 — ACT-2 -> WR — **ACT-2 기준**. RD 경로는 ACT-1 기준 nRCD(18ns) 유지. ★ **2026-08-23 라벨 승격 [DS?] -> [DS]** — 한때 note 가 T396 NOTE 1/2 원문을 외부 독립 검증하지 못해 [DS?] 로 강등" 이라고 적었는데,  그 두 NOTE 를 원문에서 축자 확인했다: NOTE 1 = "max(8ns,  2nCK) applies **from ACT-2 command to Write command**." / NOTE 2 = "max(18ns,  2nCK) applies **from ACT-2 command to Read and Masked Write command** and also to other instances in which tRCD is used to describe a timing constraint." 즉 WR 경로만 8 ns 이고 RD/MWR 는 18 ns 라는 우리 해석이 정확하다. sweep 8~18 은 더 이상 필요 없다 (보수적 해석 복원이 필요하면 8 -> 18 로 두면 되지만 그것은 스펙과 다르다). ⚠ 같은 표에서 우리 core AC 전 항목을 축자 대조했다 — tRCD 18 / tRPab 21 / tRPpb 18 / tRAS 42 / tWR 34 / tRRD 3.75 / tFAW 15 / tWTR_S 6.25 / tWTR_L 12 / tPPD 2nCK / tRBTP max(7.5ns, 2nCK)-2nCK@4:1 **전부 일치**."
  {"nPPD",     {  0.00f, 2}},         // [DS] JESD209-5C T381 tPPD = 2 nCK — ns 하한 없음
  {"nXP",      {  7.00f, 3}},         // [DS] [DS-SKX] SK hynix H58G56CK8BX146 Rev 1.0 2024-03 (Jedec C 재수록) T245 — tXP Min Max(7ns, 3nCK). ⚠ LPDDR5 판 표 번호/동일성은 미확인 (AUD-TM-05) — power-down exit. P4 의 IDD2P/IDD3P 상태에 필요. ★ 2026-08-23 원문 직접 확인 — LPDDR5X 판 확인. ⚠ LPDDR5 판과의 동일성은 미확인 (AUD-TM-05). X-01 에서 제외 가능
  {"nSR",      { 15.00f, 2}},         // [DS] JESD209-5C max(15ns 2nCK) — self-refresh entry. P4 의 IDD6 에 필요
  {"nCS",      {  0.00f, 2}},         // [DS] [DS-SKX] SK hynix H58G56CK8BX146 Rev 1.0 2024-03 (Jedec C 재수록) 8.7 T376-380 (informative) — ⚠ **2026-08-23 전면 개정 (A-9 / WEB-08). 이전 note 는 두 군데가 틀렸다.** (1) ''JEDEC 파라미터가 아니다'' 는 부정확 — 스펙이 **명시적으로 수식화**한다: LPDDR5X 스펙 8.7 (LPDDR5 판은 8.6) Rank to Rank Command Timing Constraints Table 376~380 이 서로 다른 rank 의 READ->READ 를 **BL/n_min + 1 + RU((tRPST+tRPRE-0.5*tWCK)/tCK)** 로 준다. 같은 rank 는 BL/n_min (= nCCD_S = 2 @4:1 BL16) 이므로 **증분 nCS = 1 + RU(...)** 다. 정확한 표현은 규범적 AC 파라미터는 아니지만 스펙이 수식화한 제약 이다 (Table 376 NOTE 6: for LPDDR5 users design and consideration only = informative). (2) tWCK2CK_rank2rank(0-650ps) 는 **파라미터 혼동**이다. Table 338 실측 확인: tWCK2CK_rank2rank = 0~100 ps (6400) / 0~**90 ps** (7500·8533) 이고, **650 ps 는 tWCK2DQO_rank2rank 의 Low Freq Mode max** 다. 별개 파라미터다. | **값 유도 (2026-08-27 정정 — ERRATA E-17)**: MR20 OP[1:0] 기본값이 01B: RDQS_t enabled(Table 105 축자 (default)) 이므로 tRPRE/tRPST 가 살아 있다. 수치는 **Table 82 (MR10 Definition)** 가 규범적으로 준다 (NOTE 1: All units are tWCK): **RDQS PST OP[7:6]=00B -> 0.5*tWCK (Default)**, **RDQS PRE-1 OP[5:4]=00B -> Static 4 + Toggle 0 = 4*tWCK (Default)**. -> (0.5+4-0.5)/4 = 1.0 -> RU=1 -> **nCS = 2 CK**. 🔴 **종전 유도는 두 입력이 모두 틀렸는데 합이 우연히 같아 값이 맞았다**: `tRPST=2.5` 는 **RDQS PST 가 아니라 WCK PST(OP[3:2]=00B) 의 기본값**이고, 스펙 자신이 Table 82 **NOTE 4** 로 *"tWCKPST length should be larger than tRPST length"* 라고 둘이 다름을 못 박는다 (기본값 2.5 > 0.5 로 성립). `tRPRE~2` 도 실제로는 4 다. ★ 구조 자기검산: PRE 코드 00B/01B/10B 의 **총 길이가 전부 정확히 4*tWCK** 이고 배분만 다르다 (4+0 = 2+2 = 0+4). 즉 floor 2 는 약간 과대 가 아니라 **스펙 수식과 일치**한다. ns=0.00 은 물리적으로 불가(최소 1 CK) 이므로 floor 가 실질 값이다. | **sweep 1~4 의 의미 (E-17 로 각 끝점이 MR10 코드로 확정됐다)**: 1 = RDQS 완전 disable (MR20=00B -> NOTE 7 로 tRPRE=tRPST=0 -> RU(-0.125)=0) / 2 = **기본** (PST 00B=0.5, PRE 00B=4) / 3 = PST 01B(2.5) 또는 10B(4.5) + PRE 4, 또는 PST 00B + PRE 11B 최대(6~8) / 4 = PST 10B(4.5) + PRE 11B 최대(8) — 최악. ⚠ PST 와 WCK PST 를 같은 값으로 놓으면 NOTE 4 를 위반한다. ⚠ **NT-ODT ON 은 별개 영역**이다 — Table 358/380 이 지배해 총 제약 7~9 CK(BL16), 증분 5~7 로 뛴다. NT-ODT 기본값은 MR11 OP[3] disabled 이므로 baseline 에는 없다. NT-ODT / RDQS / MR10 프리·포스트앰블을 module.yaml 에 명시 config 로 노출할 것. | ⚠ **단위 예외**: 이 파라미터는 스펙 자체가 CK/tWCK 도메인으로 정의한다 (BL/n_min + RU(...) + ODTL 차) — 이 CSV 의 ns 로 보관 대전제의 예외다. | ⚠ LPDDR5 에 **tRTRS 는 존재하지 않는다** (스펙 전문 0 건). tRTRRD 는 rank 전환이 아니라 array READ <-> READ DQ Calibration 지연이므로 혼동하지 말 것. | ✅ **잔여 해소 (E-17)**: §7.4.2 *"Read Preamble and Postamble"* 이 문자 그대로 **TBD** 인 것은 사실이지만, **수치는 Table 82 (MR10 정의) 에 있다**. 그래서 라벨을 **[DS?] -> [DS]** 로 올렸다 — "구조는 스펙, 수치는 도면 유도" 라는 단서가 더는 성립하지 않는다.
  {"nCSPD",    { 10.00f, 0}},         // [DS] [DS-SKX] SK hynix H58G56CK8BX146 Rev 1.0 2024-03 (Jedec C 재수록) T245 — tCSPD. ⚠ LPDDR5 판 표 번호/동일성은 미확인 (AUD-TM-05) — ⚠ **2026-08-23 개명 + 값 정정 (A-10 / WEB-09). 이전 이름 `nCKE` 는 존재하지 않는 핀의 이름이었다.** **LPDDR5/LPDDR5X 에는 CKE 핀도 tCKE 파라미터도 없다** — SK hynix LPDDR5X 스펙 619 쪽 전문과 [DS-A] Y52Q 양쪽에서 CKE 0 건 / tCKE 0 건 (직접 grep 확인). LPDDR4 에는 있었다. LPDDR5 는 **CS 가 power-down entry/exit 를 겸한다**. 대응 파라미터는 [DS-SKX] Table 245 (LPDDR5X 판) Power Down AC Timing 의 **tCSPD = Min 10.0 ns + 1 tCK**. ⚠ **LPDDR5 판 표 번호(T216)와 두 판의 동일성은 확인하지 못했다** (감사 AUD-TM-05) — 확보한 문서는 LPDDR5X 판뿐이고 그 문서의 T216 은 다른 표다. | **값**: 이전 7 ns 는 8533 **아날로그 최소 10.94 ns 의 64 %** (CK 양자화 후 12 CK = 11.25 ns) — PDE 직후 PDX 를 과대허용했다. 이전 note 의 우려(power-down 민첩성을 과대평가한다)가 맞았고 방향도 맞았다. | ⚠ **스키마 예외 — 가산형이다.** 스펙은 `10.0 ns + 1 tCK` 이고 이 CSV 는 `max(ns, nCK)` 다. 상수 10.94 를 넣으면 nRD2PRE/nRBTP 에서 이미 고친 것과 **같은 종류의 speed-lock 오류**를 새로 심는다. 그래서 여기에는 **base 10.00 ns 만** 두고, `+1 tCK` 는 LPDDR5X.cpp 가 nRBTP 와 동일한 방식으로 **파생**한다: nCSPD = RU(10.0ns/tCK) + 1. | **PD 왕복은 단일 파라미터가 아니다**: tCMDPD(3 nCK) + tCSPD(10 ns + 1 tCK) + tCSH(3 ns) + tXP(max(7 ns, 3 nCK)). 우리는 tCSPD 와 tXP 만 모델링한다 — tCMDPD/tCSH 는 미모델.
};

// --- RL/WL speed bin (CK 주파수 색인) — params/timing_speedbin.csv -------
// ---------------------------------------------------------------------------
// P3-04 / SBIN-01 : RL / WL speed bin — RL Set 0 / WL Set A
//
// ⚠ **SBIN-01 정정 (2026-08-14)**
// 이전 판은 bin 키를 **CK 주파수 단독**으로 잡고 "RL/WL 은 CK 주파수만으로
// 결정된다" 고 서술했다. **틀렸다.** JESD209-5C T225(RL Set 0) / T229(WL Set A) 는
// **WCK:CK 비율별로 별도 표**를 갖는다. 반례가 이전 판의 헤더에 예시로 실려 있었다:
// 3200 Mb/s @2:1  -> CK 800 MHz -> RL **18** / WL **10**
// 6400 Mb/s @4:1  -> CK 800 MHz -> RL **17** / WL **9**
// 같은 CK 인데 값이 다르다 (ns 로는 22.50 vs 21.25 — WCK 도메인 granularity 차이).
// 이전 판은 3200@2:1 에 4:1 행(17/9)을 먹여 **`[DS]` 라벨이 붙은 채 틀린 값**을
// Tier-1 이 돌리고 있었다. I1(대역폭 폐합)은 RL/WL 에 둔감해 그냥 통과했다.
//
// 색인 = JEDEC 자신의 색인: **(wck_ck_ratio
// bin 규약: rate_lo < rate <= rate_hi   (JEDEC 의 `>` / `<=`)
// CK 는 조회 키가 아니라 legality 검사·보고용으로만 쓴다 (CK = rate / (2*ratio)).
//
// ⚠ RL 의 ns 일정성은 **CK >= 600 MHz 구간에서만** 성립한다
// (고속: RL ~21-23 ns 일정 / 저속: 최소 사이클 수가 지배해 45 ns 까지 커진다).
// 생성기의 ns 일정성 검사도 그 구간으로 한정되어 있다.
//
// Link ECC on 은 RL 에 +2~3 nCK (T228: 상위 3 bin 에서 19/23/26) — 미모델.
// ---------------------------------------------------------------------------
// === WCK:CK = 4:1 =============================================================
// 저속 구간 (16B mode @4:1 경로 복구용). CK < 600 MHz 라 ns 일정성 검사 대상 아님.
inline static const std::vector<SpeedBin> speed_bins = {
  //  ratio  rate_lo  rate_hi   RL  WL   is_ds
  { 4,     40,    533,   3,   2, true , "[DS] JESD209-5C T225/T229 — "},
  { 4,    533,   1067,   4,   2, true , "[DS] JESD209-5C T225/T229 — "},
  { 4,   1067,   1600,   5,   3, true , "[DS] JESD209-5C T225/T229 — "},
  { 4,   1600,   2133,   6,   4, true , "[DS] JESD209-5C T225/T229 — "},
  { 4,   2133,   2750,   8,   4, true , "[DS] JESD209-5C T225/T229 — "},
  { 4,   2750,   3200,   9,   5, true , "[DS] JESD209-5C T225/T229 — 16B mode @4:1 상한 (JEDEC 기준선 3200)"},
  { 4,   3200,   3733,  10,   6, true , "[DS] JESD209-5C T225/T229 — "},
  { 4,   4800,   5500,  15,   8, true , "[DS] JESD209-5C T225/T229 — "},
  { 4,   5500,   6000,  16,   9, true , "[DS] JESD209-5C T225/T229 — "},
  { 4,   6000,   6400,  17,   9, true , "[DS] JESD209-5C T225/T229 — 6400 은 이 행이다. 상속 preset 은 아래 행(20/11)을 잘못 읽었다"},
  { 4,   6400,   7500,  20,  11, true , "[DS] JESD209-5C T225/T229 — "},
  { 4,   7500,   8533,  23,  12, true , "[DS] JESD209-5C T225/T229 — MR2 인코딩은 여기서 끝난다"},
  { 4,   8533,   9600,  26,  14, false, "[EST] extrapolated (RL/WL ~constant in ns above 600MHz) — 9600 은 JEDEC **DRAM RL/WL 빈**이 아니다 (JESD209-5C T225/T229 는 8533 에서 끝 — MR2 인코딩 상한). DRAM 등급은 Micron -020. ★ **[2026-08-27] 그러나 모듈 등급명 `PC5-9600` 은 JEDEC 에 실재한다** — JESD328-J0-RCA_v1.0 §4 (표준 Page 2) 열 헤더이고 NOTE 2 가 그것을 'speed grades' 라 칭한다. 즉 '-020 으로만 확인된다' 는 틀렸다. 단 그 표는 등급을 **정의하지 않고** RC-A0 의 지원 여부만 준다 (데이터율·타이밍·전기규격 정의는 확보 문서에 없다) -> RL/WL 은 여전히 [EST] 외삽이다. ⚠ 그 표에서 PC5-9600 은 **2-rank 행만** Y 이고 16DP/4-rank 행은 공백이다. RL 21.4ns/1200MHz=25.7->26 / WL 11.5ns->13.8->14. sweep: RL 25-27 WL 13-15"},
  { 2,     40,    533,   6,   4, true , "[DS] JESD209-5C T225/T229 — "},
  { 2,    533,   1067,   8,   4, true , "[DS] JESD209-5C T225/T229 — "},
  { 2,   1067,   1600,  10,   6, true , "[DS] JESD209-5C T225/T229 — 16B + DVFSC 상한 (MR3 NOTE 5)"},
  { 2,   1600,   2133,  12,   8, true , "[DS] JESD209-5C T225/T229 — "},
  { 2,   2133,   2750,  16,   8, true , "[DS] JESD209-5C T225/T229 — "},
  { 2,   2750,   3200,  18,  10, true , "[DS] JESD209-5C T225/T229 — **3200@2:1 = 18/10.** 이전 판은 CK 800MHz 색인으로 4:1 의 17/9 를 먹였다. 웹 독립 확인됨"},
  { 2,   3200,   3733,  20,  11, false, "[MU] Micron 315b_y52q Rev.G Table 9 (16-Bank Operation @ 4.3 Gb/s) — RL Set 1 / WL Set A — extended 16B. link ECC off / DVFSC off / FSP 필수. ★ **2026-08-27 출처 정정 (S4)**: 종전엔 `Table 8` 이라 적었으나 Y52Q Rev G 의 Table 8 은 축자 'DQ; DMI; Parity and DBI Rx Mask and Single Input Pulse Specifications' 즉 **SI 마스크 표**다. RL/WL 이 실제로 있는 표는 `Table 9: 16-Bank Operation @ 4.3 Gb/s` 이고 `RL Set 1/2/3 = 20/22/24` (MR2[3:0]=1100) · `WL Set A/B = 11/19` (MR1[7:4]=1100) 를 준다 — 우리 20/11 은 **Set 1 / Set A** 다 (Set 을 명시해야 재현 가능하다). ⚠ 같은 저장소의 `org.csv:19` 는 같은 기능에 이미 `Table 9` 를 옳게 인용하고 있었다 — 두 params 파일이 같은 문서의 같은 표를 서로 다른 번호로 불렀다"},
  { 2,   3733,   4267,  23,  12, false, "[MU] Micron 315b_y52q Rev.G Table 9 (16-Bank Operation @ 4.3 Gb/s) — RL Set 1 / WL Set A — extended 16B 상한 4267. 출처 정정은 위 행 참조 (Table 8 -> Table 9). 이 행의 23/12 는 4267 열의 `RL Set 1 = 23` (MR2[3:0]=1101) / `WL Set A = 12` (MR1[7:4]=1101) 다"},
};

// --- 밀도별 refresh / RFM — params/timing_refresh.csv --------------------
//
// ⚠⚠ **[2026-08-28 / D2] 이 파일은 절반이 보유 문서로 검증되고 절반은 근거가 0 인데
// 표시되어 있지 않았다.** 표시한다.
//
// ✅ **검증된 쪽 — `tRFCab` / `tRFCpb` / `tPBR2PBR`** (보유 데이터시트 3 종 축자 대조
// 8 Gb  `210 / 120 / 90`  — [DS-A] Y52Q Rev G **Table 5**
// 12 Gb  `280 / 140 / 90`  — [DS-B] Y4BM Rev D  Table 4
// 16 Gb  `280 / 140 / 90`  — [DS-C] Y42M Rev B  Table 4
// 그리고 헤더의 `tPBR2ACT 7.5 ns (BG/16B 한정
// 두 열로 확인된다.
//
// ❌ **근거가 0 인 쪽 — `tRFMab_ns` / `tRFMpb_ns`**:
// 측정: `tRFM` 문자열이 보유 데이터시트 3 종과 `JESD328`/`RCA` 에서 **전부 0 회**다.
// Micron 의 Table 4/5 는 refresh 4 항목만 싣고 **tRFM 을 아예 인쇄하지 않는다.**
// -> `source` 가 `JESD209-5C T240` 을 가리키는데 그 문서는 **이 머신에 없다**.
// `params/refresh_budget.csv` 의 `[DS-SKX]` 와 **같은 부류의 잔여**이고
// **`JESD209-5C` 한 문서로 동시에 닫힌다** (같은 handoff 묶음).
// ⚠ `-1` 은 "미상" 표식이고 8 Gb 행만 `210 / 170` 을 갖는다 — 그 두 값도 `T240` 경유이므로
// 같은 등급이다. 값을 지우지 않는다 (지우면 RFM 연구가 불가능해진다). 등급만 정직하게 적는다.
// ⚠ 논문에서 `tRFM` 을 인용할 때는 **"JESD209-5C 경유
// `tRFCab`/`tRFCpb`/`tPBR2PBR` 은 보유 문서로 직접 확인되므로 그 제한이 없다.
// ---------------------------------------------------------------------------
// P3-01 : 밀도별 refresh / RFM 타이밍 (BG / 16B mode
//
// JEDEC 은 밀도를 **쌍으로** 묶는다 (6/8 -> 210
// 따라서 16 Gb 값에 비율을 곱하는 외삽은 방법 자체가 틀렸다
// (P1 의 [EST] 390/200 은 폐기. 실제 [DS] 값은 380/190).
//
// tRFMpb > tRFCpb 다 (170 vs 120). RFM 을 REFpb 비용으로 모델링하면
// RFM 오버헤드를 약 40 % 과소계상한다.
// -1 = RFM 미정의 (8 Gb 미만)
//
// ⚠⚠ **밀도 축의 단위는 "채널당" 이다 — 패키지당이 아니다** (2026-08-23
// 이 표의 `density_Mb` 는 **채널당(= die 당) 밀도**다. 부품명을 이 표에 귀속시킬 때
// 가장 흔한 오류가 패키지 용량을 그대로 들고 오는 것이다:
// [DS-A] Y52Q  512M64 = **32 Gb/package**  -> Density per channel **8 Gb**  -> 210 ns
// [DS-D] Y5BP  768M32 = **24 Gb/package**  -> die **12 Gb**                 -> 280 ns
// 즉 "32 Gb 부품" 이 380 ns 행이 아니다. 32768 행에 대응하는 출하 부품은 아직 없다.
//
// 공통: tPBR2ACT 7.5 ns — ⚠ **BG/16B mode 한정** (8B mode 는 전 밀도 10 ns
// 에 따라 우리 모델은 BG/16B 만 쓴다) / tREFW 32 ms / R = 8192 REFab per tREFW
// tREFI **3.906 us** (스펙 인쇄값) — CSV 의 3906.25 는 32 ms/8192 파생값이다.
// "스펙에 3906.25 라고 적혀 있다" 고 쓰지 말 것 (A-15). tREFIpb 488 ns
// (= tREFI/8
// ⚠⚠ **2026-08-23 정정 (ERRATA E-12 (5)
// "postpone 최대 8 / pull-in 최대 8" 이라 적었다 — **둘을 따로 세는 것이 아니다.**
// 원문 컬럼 제목이 **"Max. No. of pulled-in *or* postponed REFab"** 이다.
// **하나의 합산 한도**이고 배수마다 다르다:
// 8x/6x -> 1 · 4x/3.3x -> 2 · 2.5x -> 3 · 2.0x -> 4 · 1.7x -> 5 · 1.3x -> 6
// 1x 및 그 이하(0.7x/0.5x/0.25x/0.125x) -> **8**
// REFab 간 최대 간격 = (한도+1) x **tREFIe** (tREFI 가 아니다 — tREFIe = tREFI x RM):
// 1x 에서 **9 x tREFIe**
// **Max Number of REFab in a 'burst' = 16** (전 배수 공통) — 우리 문서에 없던 항목.
// 'burst' 구간 정의: 8x~1x 는 `2 x tREFI`
// ★ **Per-bank Refresh = 1/8 of REFab** (전 배수 공통) — 이것이 `tREFIpb = tREFI/8` 과
// **bank 쌍**(16 bank / 8 = 2)의 **규범 근거**다. 그동안 [REF] 해석과 488 ns 역산으로만
// 뒷받침됐다 (P5-11 / B-1 에서 크게 고생한 지점). ERRATA E-12 (6).
// E-DVFSC 활성 시 별도 표 (Table 240 의 NOTE 5 행들
// tRFCab 230/300/300/410/410 · tRFCpb 130/150/150/205/205 · tPBR2PBR 100
// ⚠ **2026-08-23 누락 보완 (A-14)**: tRFM 행도 E-DVFSC 판이 **실재한다** —
// tRFMab **230/300/300/410/410** · tRFMpb **170/190/190/260/260**.
// 이 헤더가 그 두 행을 적지 않아 E-DVFSC 시나리오의 RFM 비용이 정상 표
// 값(210/280/280/380/380 · 170/190/190/260/260)으로 계산될 수 있었다.
// ★ Table 240 원문 직접 확인 (NOTE 5 = "Applied when Enhanced DVFSC is Enabled").
// -> P4 의 DVFSC 시나리오에서 사용
//
// ★ **Table 240 의 제목이 범위를 규정한다** (2026-08-23 원문 확인):
// "Table 240 — Refresh Requirement Parameters **for BG Mode or 16Bank Mode**"
// 8B mode 는 **별 표(Table 241)** 다 (2~32 Gb 전 밀도 커버). 우리 모델은 BG/16B 만
// 쓰므로(ERRATA E-2) 이 표가 맞지만
//
// ⚠⚠ **MR4 배수의 방향** (2026-08-23
// 는 **간격(interval) 배수**다. Table 70 NOTE 1 축자:
// "The refresh rate for each MR4-OP[4:0] setting applies to tREFI
// **tREFW**. ... Other values require either a **longer (1.3x
// at lower temperatures
// temperatures. If OP[4:0] is from 01010B to 11111B
// greater than 85 C."
// 그런데 우리 파라미터 `refresh_rate_multiplier` 는 **rate 배수**다 (tREFI / mult).
// **두 "2x" 는 정반대다.** 대응은 `우리 값 = 1/RM`:
// MR4 8x -> 0.125 | 4x -> 0.25 | 2.0x -> 0.5 | **1x -> 1.0 (= 85 C)**
// **0.7x -> 1.429 (85 C 직상 첫 계단)** | 0.5x -> 2.0 | 0.25x -> 4.0 | 0.125x -> 8.0
// 골든 `lp5x_mr4_2x` (우리 값 2.0) 는 스펙 용어로 **MR4 0.5x** 다.
// ⚠ **미모델은 1건이다** (2026-08-23 감사 AUD-TM-06 로 정정). 한때 두 건이라 적었는데
// 첫째는 미모델이 아니었다: 배수가 tREFW 에도 적용되는 것은 맞지만
// **tREFW 를 직접 소비하는 경로가 없다** — tREFW 는 `tREFI = tREFW / R` 의 정의로만
// 존재하고 `R = 8192` 가 고정이므로 **tREFI 스케일이 곧 tREFW 스케일과 수학적으로
// 동일**하다. 소비자가 없는 항을 "미모델" 로 등재하면 (i) 모델의 실제 노출을 과대
// 보고하고 (ii) 아래 진짜 미모델의 중요도를 희석한다.
// ⚠ **진짜 미모델**: 코드 `01101B`(0.25x) / `01111B`(0.125x)
// 에서는 **AC derating 이 동반**된다 (tRCD/tRAS/tRPab/tRPpb +1.875 ns
// Table 406) — core timing 을 밀지 않으므로 그 두 코드는 낙관적이다.
// 방향은 `test_cross_derivation.py::family_mr4_direction` 이 관계식으로 고정한다
// (변이 T1 의 검출력이 골든 1개뿐이었다 -> 독립 실패 6건으로 올렸다).
// ---------------------------------------------------------------------------
inline static const std::map<int, RefreshSpec> refresh_by_density = {
  //  density_Mb   tRFCab tRFCpb tPBR2PBR  tRFMab tRFMpb
  {  2048, { 130,   60,  60,   -1,   -1}},  // [DS] JESD209-5C T240
  {  3072, { 180,   90,  90,   -1,   -1}},  // [DS] JESD209-5C T240
  {  4096, { 180,   90,  90,   -1,   -1}},  // [DS] JESD209-5C T240
  {  6144, { 210,  120,  90,   -1,   -1}},  // [DS] JESD209-5C T240
  {  8192, { 210,  120,  90,  210,  170}},  // [DS] JESD209-5C T240 / DS-A
  { 12288, { 280,  140,  90,  280,  190}},  // [DS] JESD209-5C T240 / DS-B — [REF] §2 와 일치
  { 16384, { 280,  140,  90,  280,  190}},  // [DS] JESD209-5C T240 / DS-C
  { 24576, { 380,  190,  90,  380,  260}},  // [DS] JESD209-5C T240
  { 32768, { 380,  190,  90,  380,  260}},  // [DS] JESD209-5C T240 (via [DS-SKX] SK hynix H58G56CK8BX146 Rev 1.0 2024-03 (Jedec C 재수록)) — ⚠ **채널당 32 Gb** 행이다 — 이 행에 대응하는 출하 부품은 아직 없다. 한때 note 가 'monolithic 32Gb 는 Micron 2026-03-03 샘플 출하' 였는데 그 부품은 **32 Gb/package** 이고 채널당은 8 Gb 다 (org.csv:46 LPDDR5X_pkg_x64_4ch_1r_8Gb). 실물 대조: [DS-A] Y52Q 512M64 = 32 Gb/package -> Table 4 'Density per channel 8Gb' -> Table 5 tRFCab **210**. [DS-D] Y5BP 768M32 = 24 Gb/package -> die 12 Gb -> tRFCab **280**. 그 note 를 신뢰하면 refresh 비용을 380/210 = **1.81배** 과대계상한다 (A-11 / WEB-07). 채널 구성(x16 1ch vs x32 2ch)이 380 vs 280 을 가르는 것은 ERRATA E-5 가 이미 [EST] 로 남겼다
};

// --- 데이터율 x WCK:CK 조합 — params/timing_speedpoint.csv ---------------
// ---------------------------------------------------------------------------
// P3-07 : 데이터율 + WCK:CK 조합. 코어 타이밍은 timing_core.csv 에서 파생되므로
// 여기엔 없다.
//
// BG mode 는 WCK:CK 4:1 만 legal 하다 — [DS] T11 이 "2:1 / BG" 를 Not Supported 로
// 규정하고 2:1 자체가 3200 Mb/s 이하로 제한된다. 따라서 4:1 preset 만 제공한다.
// 16B mode (<=3200 / 확장 4267) 는 preset 없이 rate + wck_ck_ratio 직접 지정으로 쓴다.
// ---------------------------------------------------------------------------
inline static const std::map<std::string, SpeedPoint> timing_presets = {
  {"LPDDR5X_6400_4to1",      {6400, 4}},  // [DS] JEDEC speed bin
  {"LPDDR5X_7500_4to1",      {7500, 4}},  // [DS] JEDEC speed bin
  {"LPDDR5X_8533_4to1",      {8533, 4}},  // [DS] JEDEC speed bin — JESD209-5C 최대
  {"LPDDR5X_9600_4to1",      {9600, 4}},  // [EST] Micron 스피드그레이드 -020 — JEDEC **DRAM RL/WL 빈**이 아니다 (모듈 등급명 `PC5-9600` 은 JESD328-J0-RCA_v1.0 §4 에 실재하며 NOTE 2 가 "speed grades" 라 칭한다 — 2-rank 구성 한정). RL/WL 외삽 -> sweep 대상
};

// --- 전압 (V) — params/voltage.csv --------------------------------------
inline static const std::map<std::string, VoltageSpec> voltage_presets = {
  {"VDD1", {1.70, 1.80, 1.95}},   // [DS] 전 문서 공통 Features
  {"VDD2H", {1.01, 1.05, 1.12}},   // [DS] 전 문서 공통 Features
  {"VDD2L", {0.87, 0.90, 0.97}},   // [DS] [DS-A] Y52Q Rev G Features / Table 16 (WT) Note 5
  {"VDDQ", {0.47, 0.50, 0.57}},   // [DS] [DS-A] Y52Q Rev G Table 16 (WT) Note 5 (전 문서 공통 Features 도 typ 0.50)
};

// --- IDD (mA) — params/idd.csv ------------------------------------------
// ⚠⚠ **[2026-08-27 / D7] IDD4RQ 의 특성화 부하와 SOCAMM2 의 넷 환경이 다르다 — 인터커넥트 항이 없다.**
// 데이터시트 Note 4 축자: `IDD4RQ value is reference only. Typical value.
// **Output load = 5pF; RON = 40 ohms**; TC = 25°C` -> **집중 용량 부하**다.
// 그런데 `JESD328` §7.3 Table 11 은 Data Bus 를 **전송선**으로 정의한다:
// `Motherboard Length 40mm / Motherboard Impedance 40 Ω / Routing Type Stripline /
// Driver 34 Ω SDRAM with SDRAM package / One SOCAMM2
// RCA A0 의 실제 모듈측 DQ 트레이스는 **7.45~7.85 mm** (RCA Table 3).
// -> 우리는 IDD 를 그대로 적분하고 **모듈/보드 인터커넥트 항이 없다.**
// ⚠ **수치를 고치지 않는다.** 1 차 추정상 오차는 ~1.6x 이내이고 **부호가 미정**이다
// (집중 부하가 전송선보다 크게도 작게도 나올 수 있다). 방향을 주장하려면 실제 S-parameter
// 또는 SI 시뮬레이션이 필요하고 그것은 이 연구의 범위 밖이다.
// -> VDDQ 항을 인용할 때 이 각주를 병기할 것.
// ---------------------------------------------------------------------------
// P4-02 : IDD 전류 (mA)
//
// **tidy(long) 포맷**을 쓰는 이유: DDR5.cpp 식 위치 대응 `vector<double>` preset 은
// 11 state x 4 rail = 44 값에서 한 칸만 밀려도 IDD4R_VDDQ 자리에 IDD4W_VDD1 이
// 들어가고 컴파일·런타임 모두 통과한다. 이름 기반 맵으로 생성한다.
//
// `window` — **에너지 식이 어느 시간 창에 이 전류를 곱해야 하는가**.
// 데이터가 창을 들고 있으면 `IDD5AB x nRFCab` 같은 차원 오류가 구조적으로 불가능해진다.
// (실측: 그 조합은 refresh 에너지를 18.6배 과소계상한다)
// per_cycle_background : 매 사이클 배경 (active/idle/PD 구간)
// tRC_decomposed       : IDD0. (IDD0-IDD3N)xnRAS + (IDD0-IDD2N)xnRPpb 로 분해
// -> 합치면 IDD0 x tRC 가 되어 대수적으로 정확
// per_burst_nBLmin     : (IDD-IDD3N) x n_CAS x **nBL_min**
// ⚠ nBL_max 를 쓰면 앵커 대비 +91.4% (실측)
// tRFCab_burst         : IDD5 x n_REFab x nRFCab  (refresh 구간의 **순간** 전류)
// tREFI_avg            : IDD5AB. tREFI **창의 평균**이므로 에너지 식에 직접 쓰지 않는다.
// I2c 정합성 검산에만 사용
// tREFIpb_avg          : IDD5PB. 동일
//
// `is_max` — IDD4RQ 를 뺀 전 항목이 worst-case **max** 다 ([REF] §3.1 각주).
// P4-15 의 typical 추정 0.8x sweep 은 is_max=true 행에만 적용한다.
// ⚠ **2026-08-23 정정 (X-08 부수 발견)**: 이 규약을 적어 두고도 **모든 IDD4R/VDDQ 행이
// `is_max=true` 였다.** 데이터시트 Note 4 는 축자로 *"IDD4RQ value is **reference only.
// Typical value**. Output load = 5pF; RON = 40 ohms; TC = 25 °C"* 다 — 즉 이미 typical 이다.
// `true` 로 두면 `current.idd_scale=0.8` 실행에서 **이 값에만 0.8 배가 이중 적용**된다
// (LPDDR5X.cpp 가 `is_max=false` 를 스케일 제외로 쓴다). 11 행 전부 `false` 로 정정.
// ⚠ 이것은 골든 기본값(k=1.0)에는 영향이 없고 **`lp5x_power_idd_scale08` 만 바뀐다** —
// 그래서 오래 숨어 있었다. sweep 축에만 나타나는 결함은 골든이 잡지 못한다.
//
// 검산: IDD4R@8533 x V = 16x1.8 + 382x1.05 + 0.2x0.9 + 121x0.5 = 490.58 mW
// -> [REF] §0.2 의 490.6 mW 재현. pJ/bit = 490.58/(17.07x8) = 3.592
// ---------------------------------------------------------------------------
// === DSA_8Gb_WT_7500_BG : [DS-A] Y52Q 8 Gb
// set_id -> state -> rail -> {current_mA, window, is_max}
inline static const std::map<std::string,
    std::map<std::string, std::map<std::string, IddEntry>>> idd_presets = {
  {"DSA_8Gb_WT_7500_BG", {
    {"IDD0", {{"VDD1", {3.5, IddWindow::tRC_decomposed, true}}, {"VDD2H", {40.0, IddWindow::tRC_decomposed, true}}, {"VDD2L", {0.2, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD2P", {{"VDD1", {1.4, IddWindow::per_cycle_background, true}}, {"VDD2H", {2.3, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {1.4, IddWindow::per_cycle_background, true}}, {"VDD2H", {2.3, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2N", {{"VDD1", {1.3, IddWindow::per_cycle_background, true}}, {"VDD2H", {28.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {1.3, IddWindow::per_cycle_background, true}}, {"VDD2H", {28.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3P", {{"VDD1", {2.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {12.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3N", {{"VDD1", {2.7, IddWindow::per_cycle_background, true}}, {"VDD2H", {35.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD5", {{"VDD1", {14.0, IddWindow::tRFCab_burst, true}}, {"VDD2H", {124.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {0.2, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD5AB", {{"VDD1", {3.5, IddWindow::tREFI_avg, true}}, {"VDD2H", {35.0, IddWindow::tREFI_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {3.5, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {35.0, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
    {"IDD4R", {{"VDD1", {14.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {349.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {111.0, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {12.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {254.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
  }},
  {"DSA_8Gb_WT_8533_BG", {
    {"IDD0", {{"VDD1", {3.5, IddWindow::tRC_decomposed, true}}, {"VDD2H", {40.0, IddWindow::tRC_decomposed, true}}, {"VDD2L", {0.2, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD2P", {{"VDD1", {1.4, IddWindow::per_cycle_background, true}}, {"VDD2H", {2.3, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {1.4, IddWindow::per_cycle_background, true}}, {"VDD2H", {2.3, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2N", {{"VDD1", {1.3, IddWindow::per_cycle_background, true}}, {"VDD2H", {28.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {1.3, IddWindow::per_cycle_background, true}}, {"VDD2H", {28.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3P", {{"VDD1", {2.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {12.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3N", {{"VDD1", {2.7, IddWindow::per_cycle_background, true}}, {"VDD2H", {35.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD5", {{"VDD1", {14.0, IddWindow::tRFCab_burst, true}}, {"VDD2H", {124.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {0.2, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD5AB", {{"VDD1", {3.5, IddWindow::tREFI_avg, true}}, {"VDD2H", {35.0, IddWindow::tREFI_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {3.5, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {35.0, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
    {"IDD4R", {{"VDD1", {16.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {382.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {121.0, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {14.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {280.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
  }},
  {"DSA_8Gb_WT_9600_BG", {
    {"IDD0", {{"VDD1", {3.5, IddWindow::tRC_decomposed, true}}, {"VDD2H", {40.0, IddWindow::tRC_decomposed, true}}, {"VDD2L", {0.2, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD2P", {{"VDD1", {1.4, IddWindow::per_cycle_background, true}}, {"VDD2H", {2.3, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {1.4, IddWindow::per_cycle_background, true}}, {"VDD2H", {2.3, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2N", {{"VDD1", {1.3, IddWindow::per_cycle_background, true}}, {"VDD2H", {28.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {1.3, IddWindow::per_cycle_background, true}}, {"VDD2H", {28.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3P", {{"VDD1", {2.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {12.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3N", {{"VDD1", {2.7, IddWindow::per_cycle_background, true}}, {"VDD2H", {35.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD5", {{"VDD1", {14.0, IddWindow::tRFCab_burst, true}}, {"VDD2H", {124.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {0.2, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD5AB", {{"VDD1", {3.5, IddWindow::tREFI_avg, true}}, {"VDD2H", {35.0, IddWindow::tREFI_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {3.5, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {35.0, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
    {"IDD4R", {{"VDD1", {17.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {416.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {121.5, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {15.3, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {306.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
  }},
  {"DSA_8Gb_WT_3200_16B_EDVFSC", {
    {"IDD4R", {{"VDD1", {8.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {32.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {100.0, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {76.0, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {8.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {29.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {75.0, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
    {"IDD5", {{"VDD1", {13.0, IddWindow::tRFCab_burst, true}}, {"VDD2H", {110.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {18.0, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD5AB", {{"VDD1", {3.3, IddWindow::tREFI_avg, true}}, {"VDD2H", {18.0, IddWindow::tREFI_avg, true}}, {"VDD2L", {14.0, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {3.3, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {18.0, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {14.0, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
    {"IDD3N", {{"VDD1", {5.59, IddWindow::per_cycle_background, true}}, {"VDD2H", {15.3, IddWindow::per_cycle_background, true}}, {"VDD2L", {17.19, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2N", {{"VDD1", {2.69, IddWindow::per_cycle_background, true}}, {"VDD2H", {12.24, IddWindow::per_cycle_background, true}}, {"VDD2L", {13.75, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {2.69, IddWindow::per_cycle_background, true}}, {"VDD2H", {12.24, IddWindow::per_cycle_background, true}}, {"VDD2L", {13.75, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD0", {{"VDD1", {7.24, IddWindow::tRC_decomposed, true}}, {"VDD2H", {17.49, IddWindow::tRC_decomposed, true}}, {"VDD2L", {19.64, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD3P", {{"VDD1", {5.17, IddWindow::per_cycle_background, true}}, {"VDD2H", {5.25, IddWindow::per_cycle_background, true}}, {"VDD2L", {5.89, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2P", {{"VDD1", {2.9, IddWindow::per_cycle_background, true}}, {"VDD2H", {1.01, IddWindow::per_cycle_background, true}}, {"VDD2L", {1.13, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {2.9, IddWindow::per_cycle_background, true}}, {"VDD2H", {1.01, IddWindow::per_cycle_background, true}}, {"VDD2L", {1.13, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
  }},
  {"DSA_8Gb_IT_8533_BG", {
    {"IDD4R", {{"VDD1", {16.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {421.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {121.0, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {15.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {313.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.0, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
    {"IDD5", {{"VDD1", {15.0, IddWindow::tRFCab_burst, true}}, {"VDD2H", {149.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {0.2, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD0", {{"VDD1", {3.8, IddWindow::tRC_decomposed, true}}, {"VDD2H", {57.0, IddWindow::tRC_decomposed, true}}, {"VDD2L", {0.2, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD2P", {{"VDD1", {1.7, IddWindow::per_cycle_background, true}}, {"VDD2H", {4.2, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {1.7, IddWindow::per_cycle_background, true}}, {"VDD2H", {4.2, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2N", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {39.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {39.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3P", {{"VDD1", {2.9, IddWindow::per_cycle_background, true}}, {"VDD2H", {16.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3N", {{"VDD1", {3.0, IddWindow::per_cycle_background, true}}, {"VDD2H", {48.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD5AB", {{"VDD1", {3.5, IddWindow::tREFI_avg, true}}, {"VDD2H", {48.0, IddWindow::tREFI_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {3.5, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {48.0, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
  }},
  {"DSB_12Gb_WT_8533_BG", {
    {"IDD4R", {{"VDD1", {12.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {475.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {126.0, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {11.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {310.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
    {"IDD5", {{"VDD1", {17.0, IddWindow::tRFCab_burst, true}}, {"VDD2H", {115.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {0.2, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD0", {{"VDD1", {4.5, IddWindow::tRC_decomposed, true}}, {"VDD2H", {28.0, IddWindow::tRC_decomposed, true}}, {"VDD2L", {0.2, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD2P", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {2.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {2.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2N", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {16.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {16.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3P", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {5.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3N", {{"VDD1", {1.7, IddWindow::per_cycle_background, true}}, {"VDD2H", {21.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD5AB", {{"VDD1", {2.5, IddWindow::tREFI_avg, true}}, {"VDD2H", {24.0, IddWindow::tREFI_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {2.5, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {24.0, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
  }},
  {"DSB_12Gb_IT_8533_BG", {
    {"IDD4R", {{"VDD1", {12.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {480.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {126.0, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {11.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {315.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
    {"IDD5", {{"VDD1", {17.0, IddWindow::tRFCab_burst, true}}, {"VDD2H", {115.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {0.2, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD0", {{"VDD1", {3.3, IddWindow::tRC_decomposed, true}}, {"VDD2H", {30.0, IddWindow::tRC_decomposed, true}}, {"VDD2L", {0.2, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD2P", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {2.2, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {2.2, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2N", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {17.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {17.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3P", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {6.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3N", {{"VDD1", {1.7, IddWindow::per_cycle_background, true}}, {"VDD2H", {22.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD5AB", {{"VDD1", {2.5, IddWindow::tREFI_avg, true}}, {"VDD2H", {24.0, IddWindow::tREFI_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {2.5, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {24.0, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
  }},
  {"DSC_16Gb_AIT_8533_BG", {
    {"IDD4R", {{"VDD1", {12.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {490.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {126.0, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {11.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {340.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
    {"IDD5", {{"VDD1", {23.0, IddWindow::tRFCab_burst, true}}, {"VDD2H", {165.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {0.2, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD0", {{"VDD1", {3.3, IddWindow::tRC_decomposed, true}}, {"VDD2H", {31.0, IddWindow::tRC_decomposed, true}}, {"VDD2L", {0.2, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD2P", {{"VDD1", {1.6, IddWindow::per_cycle_background, true}}, {"VDD2H", {2.7, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {1.6, IddWindow::per_cycle_background, true}}, {"VDD2H", {2.7, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2N", {{"VDD1", {1.6, IddWindow::per_cycle_background, true}}, {"VDD2H", {18.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {1.6, IddWindow::per_cycle_background, true}}, {"VDD2H", {18.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3P", {{"VDD1", {1.6, IddWindow::per_cycle_background, true}}, {"VDD2H", {7.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3N", {{"VDD1", {1.9, IddWindow::per_cycle_background, true}}, {"VDD2H", {23.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD5AB", {{"VDD1", {3.2, IddWindow::tREFI_avg, true}}, {"VDD2H", {27.0, IddWindow::tREFI_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {3.2, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {27.0, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
  }},
  {"DSC_16Gb_AUT_8533_BG", {
    {"IDD4R", {{"VDD1", {13.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {500.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {126.0, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {12.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {350.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
    {"IDD5", {{"VDD1", {23.5, IddWindow::tRFCab_burst, true}}, {"VDD2H", {170.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {0.2, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD0", {{"VDD1", {3.6, IddWindow::tRC_decomposed, true}}, {"VDD2H", {36.0, IddWindow::tRC_decomposed, true}}, {"VDD2L", {0.2, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD2P", {{"VDD1", {1.9, IddWindow::per_cycle_background, true}}, {"VDD2H", {3.2, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {1.9, IddWindow::per_cycle_background, true}}, {"VDD2H", {3.2, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2N", {{"VDD1", {1.9, IddWindow::per_cycle_background, true}}, {"VDD2H", {21.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {1.9, IddWindow::per_cycle_background, true}}, {"VDD2H", {21.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3P", {{"VDD1", {1.9, IddWindow::per_cycle_background, true}}, {"VDD2H", {9.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3N", {{"VDD1", {2.1, IddWindow::per_cycle_background, true}}, {"VDD2H", {27.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD5AB", {{"VDD1", {3.5, IddWindow::tREFI_avg, true}}, {"VDD2H", {31.0, IddWindow::tREFI_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {3.5, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {31.0, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
  }},
  {"DSD_12Gb_IT_8533_BG", {
    {"IDD4R", {{"VDD1", {19.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {450.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {121.0, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {17.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {295.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
    {"IDD5", {{"VDD1", {22.0, IddWindow::tRFCab_burst, true}}, {"VDD2H", {175.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {0.2, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD0", {{"VDD1", {3.9, IddWindow::tRC_decomposed, true}}, {"VDD2H", {57.0, IddWindow::tRC_decomposed, true}}, {"VDD2L", {0.2, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD2P", {{"VDD1", {1.8, IddWindow::per_cycle_background, true}}, {"VDD2H", {4.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {1.8, IddWindow::per_cycle_background, true}}, {"VDD2H", {4.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2N", {{"VDD1", {1.7, IddWindow::per_cycle_background, true}}, {"VDD2H", {39.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {1.7, IddWindow::per_cycle_background, true}}, {"VDD2H", {39.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3P", {{"VDD1", {2.9, IddWindow::per_cycle_background, true}}, {"VDD2H", {16.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3N", {{"VDD1", {3.1, IddWindow::per_cycle_background, true}}, {"VDD2H", {48.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD5AB", {{"VDD1", {3.6, IddWindow::tREFI_avg, true}}, {"VDD2H", {48.0, IddWindow::tREFI_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {3.6, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {48.0, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
  }},
  {"DSD_12Gb_UT_8533_BG", {
    {"IDD4R", {{"VDD1", {20.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {495.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {121.0, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {18.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {335.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
    {"IDD5", {{"VDD1", {23.0, IddWindow::tRFCab_burst, true}}, {"VDD2H", {210.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {0.2, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD0", {{"VDD1", {4.3, IddWindow::tRC_decomposed, true}}, {"VDD2H", {79.0, IddWindow::tRC_decomposed, true}}, {"VDD2L", {0.2, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD2P", {{"VDD1", {2.2, IddWindow::per_cycle_background, true}}, {"VDD2H", {7.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {2.2, IddWindow::per_cycle_background, true}}, {"VDD2H", {7.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2N", {{"VDD1", {2.2, IddWindow::per_cycle_background, true}}, {"VDD2H", {58.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {2.2, IddWindow::per_cycle_background, true}}, {"VDD2H", {58.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3P", {{"VDD1", {3.4, IddWindow::per_cycle_background, true}}, {"VDD2H", {25.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3N", {{"VDD1", {3.6, IddWindow::per_cycle_background, true}}, {"VDD2H", {70.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD5AB", {{"VDD1", {4.0, IddWindow::tREFI_avg, true}}, {"VDD2H", {68.0, IddWindow::tREFI_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {4.0, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {68.0, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
  }},
  {"DSF_16Gb_WT_8533_BG", {
    {"IDD4R", {{"VDD1", {20.5, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {430.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {121.0, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {18.5, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {280.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
    {"IDD5", {{"VDD1", {24.0, IddWindow::tRFCab_burst, true}}, {"VDD2H", {205.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {0.2, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD0", {{"VDD1", {3.8, IddWindow::tRC_decomposed, true}}, {"VDD2H", {53.0, IddWindow::tRC_decomposed, true}}, {"VDD2L", {0.2, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD2P", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {3.9, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {3.9, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2N", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {32.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {32.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3P", {{"VDD1", {2.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {12.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3N", {{"VDD1", {2.8, IddWindow::per_cycle_background, true}}, {"VDD2H", {40.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD5AB", {{"VDD1", {3.6, IddWindow::tREFI_avg, true}}, {"VDD2H", {47.0, IddWindow::tREFI_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {3.6, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {47.0, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
  }},
  {"DSF_16Gb_IT_8533_BG", {
    {"IDD4R", {{"VDD1", {20.5, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {450.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {121.0, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {18.5, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {295.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
    {"IDD5", {{"VDD1", {24.0, IddWindow::tRFCab_burst, true}}, {"VDD2H", {205.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {0.2, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD0", {{"VDD1", {4.1, IddWindow::tRC_decomposed, true}}, {"VDD2H", {66.0, IddWindow::tRC_decomposed, true}}, {"VDD2L", {0.2, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD2P", {{"VDD1", {1.8, IddWindow::per_cycle_background, true}}, {"VDD2H", {5.8, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {1.8, IddWindow::per_cycle_background, true}}, {"VDD2H", {5.8, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2N", {{"VDD1", {1.7, IddWindow::per_cycle_background, true}}, {"VDD2H", {46.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {1.7, IddWindow::per_cycle_background, true}}, {"VDD2H", {46.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3P", {{"VDD1", {2.9, IddWindow::per_cycle_background, true}}, {"VDD2H", {15.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3N", {{"VDD1", {3.1, IddWindow::per_cycle_background, true}}, {"VDD2H", {56.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD5AB", {{"VDD1", {3.6, IddWindow::tREFI_avg, true}}, {"VDD2H", {56.0, IddWindow::tREFI_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {3.6, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {56.0, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
  }},
  {"DSE_16Gb_IT_8533_BG", {
    {"IDD4R", {{"VDD1", {21.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {455.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {131.0, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {19.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {320.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
    {"IDD5", {{"VDD1", {24.0, IddWindow::tRFCab_burst, true}}, {"VDD2H", {235.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {0.2, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD0", {{"VDD1", {4.1, IddWindow::tRC_decomposed, true}}, {"VDD2H", {66.0, IddWindow::tRC_decomposed, true}}, {"VDD2L", {0.2, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD2P", {{"VDD1", {1.6, IddWindow::per_cycle_background, true}}, {"VDD2H", {5.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {1.6, IddWindow::per_cycle_background, true}}, {"VDD2H", {5.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2N", {{"VDD1", {1.6, IddWindow::per_cycle_background, true}}, {"VDD2H", {46.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {1.6, IddWindow::per_cycle_background, true}}, {"VDD2H", {46.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3P", {{"VDD1", {2.9, IddWindow::per_cycle_background, true}}, {"VDD2H", {15.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3N", {{"VDD1", {3.1, IddWindow::per_cycle_background, true}}, {"VDD2H", {56.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD5AB", {{"VDD1", {3.6, IddWindow::tREFI_avg, true}}, {"VDD2H", {56.0, IddWindow::tREFI_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {3.6, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {56.0, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
  }},
  {"DSD_12Gb_UT_x8_8533_BG", {
    {"IDD0", {{"VDD1", {4.3, IddWindow::tRC_decomposed, true}}, {"VDD2H", {76.7, IddWindow::tRC_decomposed, true}}, {"VDD2L", {0.2, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD2N", {{"VDD1", {2.2, IddWindow::per_cycle_background, true}}, {"VDD2H", {54.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {2.2, IddWindow::per_cycle_background, true}}, {"VDD2H", {54.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2P", {{"VDD1", {2.2, IddWindow::per_cycle_background, true}}, {"VDD2H", {7.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {2.2, IddWindow::per_cycle_background, true}}, {"VDD2H", {7.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3N", {{"VDD1", {3.6, IddWindow::per_cycle_background, true}}, {"VDD2H", {66.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3P", {{"VDD1", {3.3, IddWindow::per_cycle_background, true}}, {"VDD2H", {25.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD4R", {{"VDD1", {17.7, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {315.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {60.5, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {16.7, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {230.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
    {"IDD5", {{"VDD1", {22.6, IddWindow::tRFCab_burst, true}}, {"VDD2H", {210.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {0.2, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD5AB", {{"VDD1", {4.0, IddWindow::tREFI_avg, true}}, {"VDD2H", {63.9, IddWindow::tREFI_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {4.0, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {63.9, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
  }},
  {"DSD_12Gb_IT_x8_8533_BG", {
    {"IDD0", {{"VDD1", {3.9, IddWindow::tRC_decomposed, true}}, {"VDD2H", {55.3, IddWindow::tRC_decomposed, true}}, {"VDD2L", {0.2, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD2N", {{"VDD1", {1.7, IddWindow::per_cycle_background, true}}, {"VDD2H", {36.3, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {1.7, IddWindow::per_cycle_background, true}}, {"VDD2H", {36.3, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2P", {{"VDD1", {1.8, IddWindow::per_cycle_background, true}}, {"VDD2H", {4.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {1.8, IddWindow::per_cycle_background, true}}, {"VDD2H", {4.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3N", {{"VDD1", {3.1, IddWindow::per_cycle_background, true}}, {"VDD2H", {45.6, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3P", {{"VDD1", {2.8, IddWindow::per_cycle_background, true}}, {"VDD2H", {16.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD4R", {{"VDD1", {17.2, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {280.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {60.5, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {16.1, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {195.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
    {"IDD5", {{"VDD1", {21.6, IddWindow::tRFCab_burst, true}}, {"VDD2H", {175.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {0.2, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD5AB", {{"VDD1", {3.6, IddWindow::tREFI_avg, true}}, {"VDD2H", {47.2, IddWindow::tREFI_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {3.6, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {47.2, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
  }},
  {"DSB_12Gb_WT_x8_8533_BG", {
    {"IDD0", {{"VDD1", {3.0, IddWindow::tRC_decomposed, true}}, {"VDD2H", {27.5, IddWindow::tRC_decomposed, true}}, {"VDD2L", {0.2, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD2N", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {15.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {15.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2P", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {2.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {2.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3N", {{"VDD1", {1.7, IddWindow::per_cycle_background, true}}, {"VDD2H", {20.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3P", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {5.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD4R", {{"VDD1", {10.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {315.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {63.0, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {9.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {220.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
    {"IDD5", {{"VDD1", {17.0, IddWindow::tRFCab_burst, true}}, {"VDD2H", {115.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {0.2, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD5AB", {{"VDD1", {2.5, IddWindow::tREFI_avg, true}}, {"VDD2H", {23.5, IddWindow::tREFI_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {2.5, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {23.5, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
  }},
  {"DSB_12Gb_IT_x8_8533_BG", {
    {"IDD0", {{"VDD1", {3.3, IddWindow::tRC_decomposed, true}}, {"VDD2H", {29.5, IddWindow::tRC_decomposed, true}}, {"VDD2L", {0.2, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD2N", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {16.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {16.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2P", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {2.2, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {2.2, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3N", {{"VDD1", {1.7, IddWindow::per_cycle_background, true}}, {"VDD2H", {21.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3P", {{"VDD1", {1.5, IddWindow::per_cycle_background, true}}, {"VDD2H", {6.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD4R", {{"VDD1", {10.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {320.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {63.0, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {9.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {225.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
    {"IDD5", {{"VDD1", {17.0, IddWindow::tRFCab_burst, true}}, {"VDD2H", {115.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {0.2, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD5AB", {{"VDD1", {2.5, IddWindow::tREFI_avg, true}}, {"VDD2H", {23.5, IddWindow::tREFI_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {2.5, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {23.5, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
  }},
  {"DSE_16Gb_IT_x8_8533_BG", {
    {"IDD0", {{"VDD1", {4.1, IddWindow::tRC_decomposed, true}}, {"VDD2H", {63.0, IddWindow::tRC_decomposed, true}}, {"VDD2L", {0.2, IddWindow::tRC_decomposed, true}}, {"VDDQ", {0.6, IddWindow::tRC_decomposed, true}}, }},
    {"IDD2N", {{"VDD1", {1.6, IddWindow::per_cycle_background, true}}, {"VDD2H", {43.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2NS", {{"VDD1", {1.6, IddWindow::per_cycle_background, true}}, {"VDD2H", {43.0, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2P", {{"VDD1", {1.6, IddWindow::per_cycle_background, true}}, {"VDD2H", {5.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD2PS", {{"VDD1", {1.6, IddWindow::per_cycle_background, true}}, {"VDD2H", {5.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3N", {{"VDD1", {3.1, IddWindow::per_cycle_background, true}}, {"VDD2H", {53.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD3P", {{"VDD1", {2.8, IddWindow::per_cycle_background, true}}, {"VDD2H", {15.5, IddWindow::per_cycle_background, true}}, {"VDD2L", {0.2, IddWindow::per_cycle_background, true}}, {"VDDQ", {0.6, IddWindow::per_cycle_background, true}}, }},
    {"IDD4R", {{"VDD1", {19.5, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {295.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {66.0, IddWindow::per_burst_nBLmin, false}}, }},
    {"IDD4W", {{"VDD1", {18.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2H", {210.0, IddWindow::per_burst_nBLmin, true}}, {"VDD2L", {0.2, IddWindow::per_burst_nBLmin, true}}, {"VDDQ", {0.6, IddWindow::per_burst_nBLmin, true}}, }},
    {"IDD5", {{"VDD1", {24.0, IddWindow::tRFCab_burst, true}}, {"VDD2H", {235.0, IddWindow::tRFCab_burst, true}}, {"VDD2L", {0.2, IddWindow::tRFCab_burst, true}}, {"VDDQ", {0.6, IddWindow::tRFCab_burst, true}}, }},
    {"IDD5AB", {{"VDD1", {3.6, IddWindow::tREFI_avg, true}}, {"VDD2H", {55.0, IddWindow::tREFI_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFI_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFI_avg, true}}, }},
    {"IDD5PB", {{"VDD1", {3.6, IddWindow::tREFIpb_avg, true}}, {"VDD2H", {55.0, IddWindow::tREFIpb_avg, true}}, {"VDD2L", {0.2, IddWindow::tREFIpb_avg, true}}, {"VDDQ", {0.6, IddWindow::tREFIpb_avg, true}}, }},
  }},
};

// [M5] set_id -> 그 IDD 표가 측정된 동작점. load_currents() 가 config 와 대조한다.
//   set_id 이름에서 파생한다:
//     <문서><밀도>Gb_<등급>[_x8]_<rate>_<bank mode>[_EDVFSC]
//   `_x8` 이 있으면 그 표는 **x8 로 구성된 die** 의 전류다 (기본은 x16).
//   [R-02] bus_width 를 동작점의 한 축으로 넣는다 — rate/bank_mode/density 와
//   같은 성질이다. 이것이 없으면 x8 표를 x16 config 에 물려도 경고가 없다.
inline static const std::map<std::string, IddSetMeta> idd_set_meta = {
  {"DSA_8Gb_WT_7500_BG", {7500, "BG", 8192, "WT", false, 16}},
  {"DSA_8Gb_WT_8533_BG", {8533, "BG", 8192, "WT", false, 16}},
  {"DSA_8Gb_WT_9600_BG", {9600, "BG", 8192, "WT", false, 16}},
  {"DSA_8Gb_WT_3200_16B_EDVFSC", {3200, "16B", 8192, "WT", true, 16}},
  {"DSA_8Gb_IT_8533_BG", {8533, "BG", 8192, "IT", false, 16}},
  {"DSB_12Gb_WT_8533_BG", {8533, "BG", 12288, "WT", false, 16}},
  {"DSB_12Gb_IT_8533_BG", {8533, "BG", 12288, "IT", false, 16}},
  {"DSC_16Gb_AIT_8533_BG", {8533, "BG", 16384, "AIT", false, 16}},
  {"DSC_16Gb_AUT_8533_BG", {8533, "BG", 16384, "AUT", false, 16}},
  {"DSD_12Gb_IT_8533_BG", {8533, "BG", 12288, "IT", false, 16}},
  {"DSD_12Gb_UT_8533_BG", {8533, "BG", 12288, "UT", false, 16}},
  {"DSF_16Gb_WT_8533_BG", {8533, "BG", 16384, "WT", false, 16}},
  {"DSF_16Gb_IT_8533_BG", {8533, "BG", 16384, "IT", false, 16}},
  {"DSE_16Gb_IT_8533_BG", {8533, "BG", 16384, "IT", false, 16}},
  {"DSD_12Gb_UT_x8_8533_BG", {8533, "BG", 12288, "UT", false, 8}},
  {"DSD_12Gb_IT_x8_8533_BG", {8533, "BG", 12288, "IT", false, 8}},
  {"DSB_12Gb_WT_x8_8533_BG", {8533, "BG", 12288, "WT", false, 8}},
  {"DSB_12Gb_IT_x8_8533_BG", {8533, "BG", 12288, "IT", false, 8}},
  {"DSE_16Gb_IT_x8_8533_BG", {8533, "BG", 16384, "IT", false, 8}},
};

// --- IDD6(T) (mA) — params/idd6_temp.csv --------------------------------
// set_id -> rail -> [(temp_C, current_mA)] (온도 오름차순). 구간별 지수 보간 입력.
inline static const std::map<std::string,
    std::map<std::string, std::vector<std::pair<int, double>>>> idd6_presets = {
  {"DSA_8Gb_WT", {
    {"VDD1", {{25, 0.17}, {45, 0.23}, {65, 0.4}, {85, 1.2}}},
    {"VDD2H", {{25, 0.42}, {45, 0.75}, {65, 2.0}, {85, 7.0}}},
    {"VDD2L", {{25, 0.01}, {45, 0.01}, {65, 0.01}, {85, 0.2}}},
    {"VDDQ", {{25, 0.03}, {45, 0.03}, {65, 0.03}, {85, 0.6}}},
  }},
  {"DSC_16Gb_AUT", {
    {"VDD1", {{25, 0.27}, {95, 3.7}, {105, 4.8}, {125, 8.0}}},
    {"VDD2H", {{25, 0.6}, {95, 16.0}, {105, 23.0}, {125, 45.0}}},
  }},
  {"DSB_12Gb_WT", {
    {"VDD1", {{25, 0.25}, {85, 3.0}}},
    {"VDD2H", {{25, 0.45}, {85, 9.0}}},
  }},
  {"DSB_12Gb_IT", {
    {"VDD1", {{25, 0.25}, {95, 3.7}}},
    {"VDD2H", {{25, 0.45}, {95, 12.0}}},
  }},
};

// [D6] 레일별 보간 모드. `step` 은 zero-order hold — 그 온도 이하 최대
//   측정점의 값을 유지한다. VDD2L/VDDQ 의 0.01/0.03 은 데이터시트 표기
//   하한이라 그 사이를 잇는 곡선이 물리가 아니기 때문이다.
inline static const std::map<std::pair<std::string, std::string>,
    std::string> idd6_interp = {
  {{"DSA_8Gb_WT", "VDD1"}, "exp"},
  {{"DSA_8Gb_WT", "VDD2H"}, "exp"},
  {{"DSA_8Gb_WT", "VDD2L"}, "step"},
  {{"DSA_8Gb_WT", "VDDQ"}, "step"},
  {{"DSB_12Gb_IT", "VDD1"}, "exp"},
  {{"DSB_12Gb_IT", "VDD2H"}, "exp"},
  {{"DSB_12Gb_WT", "VDD1"}, "exp"},
  {{"DSB_12Gb_WT", "VDD2H"}, "exp"},
  {{"DSC_16Gb_AUT", "VDD1"}, "exp"},
  {{"DSC_16Gb_AUT", "VDD2H"}, "exp"},
};

// --- IDD6 basis 경계 — params/idd6_temp.csv `basis` 컬럼 --------------------
// set_id -> {t_typ_hi_C, t_max_lo_C}.  데이터시트가 IDD6 를 두 basis 로 섞어 싣는다
//   ([DS-A] T18/T21 Note 1: 25/45/65 C = typical(reference-only), 85 C = maximum).
//   P4-15 의 max->typical 스케일을 typ 값에 적용하면 **이중 할인**이므로,
//   로더는 T 에 따른 max-basis 비율 f 로 스케일을 가중한다 (감사 AUD-IT-03).
//   t_typ_hi_C = -1 : typ 점이 없다 / t_max_lo_C = -1 : max 점이 없다(=basis 미확인)
inline static const std::map<std::string, std::pair<int, int>> idd6_basis = {
  {"DSA_8Gb_WT", {65, 85}},
  {"DSB_12Gb_IT", {25, 95}},
  {"DSB_12Gb_WT", {25, 85}},
  {"DSC_16Gb_AUT", {25, 95}},
};
