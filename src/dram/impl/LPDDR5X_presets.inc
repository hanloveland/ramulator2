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
  {"LPDDR5X_32Gb_x16",                     { 32768, 16, { 1,  1,  4,  4, 131072,   1024}}},  // [DS] JESD209-5C T6 / Micron 2026-03-03 — R[16:0]. monolithic 32Gb 는 2026-03 샘플 출하
  // === die 단위 : 16B mode (1 x 16 bank
  {"LPDDR5X_8Gb_x16_16B",                  {  8192, 16, { 1,  1,  1, 16,  32768,   1024}}},  // [DS] JESD209-5C T6/T10 — 16B mode 는 tCCD 단일 (Any Bank to Bank)
  {"LPDDR5X_16Gb_x16_16B",                 { 16384, 16, { 1,  1,  1, 16,  65536,   1024}}},  // [DS] JESD209-5C T6/T10
  {"LPDDR5X_32Gb_x16_16B",                 { 32768, 16, { 1,  1,  1, 16, 131072,   1024}}},  // [DS] JESD209-5C T6/T10
  // === 패키지 단위 (rank <= 4
  // [REF] 1.3 은 rank <= 2 라 했으나 그것은 Micron **컴포넌트 패키지**가 CS0/CS1 만
  // 노출하는 속성이다. JESD328-J0-RCA 는 "x32 LPDDR5/5X DRAM up to 4 Rank" 를 규정한다.
  {"LPDDR5X_pkg_x32_2ch_1r_8Gb",           {  8192, 16, { 2,  1,  4,  4,  32768,   1024}}},  // [DS] DS-A 512M32 D1 — 16 Gb 패키지
  {"LPDDR5X_pkg_x64_4ch_1r_8Gb",           {  8192, 16, { 4,  1,  4,  4,  32768,   1024}}},  // [DS] DS-A 512M64 D2 — 32 Gb 패키지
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
  // 주의: 패키지 내부 die->rank 매핑은 미공개다. "4 rank x byte-slice 2" 와
  // "8 rank x x16 1" 이 모두 64 die 를 준다 -> [EST]. P6 의 sensitivity 축.
  {"LPDDR5X_socamm2_16Gbdie",              { 16384, 16, { 8,  4,  4,  4,  65536,   1024}}},  // [EST] SK hynix/NVIDIA/Micron 공개값 — 8ch x 4rank x 16Gb. die->rank 매핑 미공개 -> sweep 축: dies_per_rank 1(8R x x16 die 1개) vs 2(4R x x8 byte-slice die 2개). 둘 다 모듈당 64 die 를 준다
  // [ORG-02] 비활성 — row 가 2의 거듭제곱이 아니라 주소 매퍼가 조용히 잘라낸다
  // LPDDR5X_socamm2_24Gbdie
  {"LPDDR5X_socamm2_32Gbdie",              { 32768, 16, { 8,  4,  4,  4, 131072,   1024}}},  // [EST] 동상 — 8ch x 4rank x 32Gb (2026-03 샘플). sweep 축 2개: dies_per_rank 1 vs 2
};

// --- 코어 AC 타이밍 (ns 기준) — params/timing_core.csv -------------------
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
  {"nWR",      { 34.00f, 3}},         // [DS] JESD209-5C T381
  {"nRRD",     {  3.75f, 2}},         // [DS] JESD209-5C T396 LPDDR5X BG/16B — LPDDR5 는 5.00ns / 8B mode 는 10.00ns
  {"nFAW",     { 15.00f, 0}},         // [DS] JESD209-5C T396 LPDDR5X BG/16B — LPDDR5 는 20.00ns. tFAW = 4 x tRRD 로 의도적 non-binding
  {"nWTRS",    {  6.25f, 4}},         // [DS] JESD209-5C T381
  {"nWTRL",    { 12.00f, 4}},         // [DS] JESD209-5C T381
  {"nRD2PRE",  {  7.50f, 0}},         // [DS] JESD209-5C T381/T221 — RD 커맨드 기준 PRE 하한. nRBTP 는 RU(7.5ns/tCK)-nBL_min 으로 **파생**한다 — 이전에는 5.00ns 상수로 박혀 있었고 그것은 7.5-2x1.25 로 tCK=1250ps 와 ratio=4 가 박제된 값이었다. JEDEC nRBTP 표 5개 bin(5500->4 6000->4 6400->4 7500->6 8533->6)과 2:1 두 행(=2)을 모두 역산 재현
  {"nRCDW",    {  8.00f, 2}},         // [DS?] JESD209-5C T396 NOTE 1 (LPDDR5X ACT-2 -> WR) — **ACT-2 기준**. RD 경로는 ACT-1 기준 nRCD(18ns) 유지. T396 NOTE 1/2 원문을 외부 독립 검증하지 못해 [DS?] 로 강등 — sweep 8~18ns 이며 18 로 두면 이전(보수적) 해석이 복원된다
  {"nPPD",     {  0.00f, 2}},         // [DS] JESD209-5C T381 tPPD = 2 nCK — ns 하한 없음
  {"nXP",      {  7.00f, 3}},         // [DS] JESD209-5C max(7ns 3nCK) — power-down exit. P4 의 IDD2P/IDD3P 상태에 필요
  {"nSR",      { 15.00f, 2}},         // [DS] JESD209-5C max(15ns 2nCK) — self-refresh entry. P4 의 IDD6 에 필요
  {"nCS",      {  0.00f, 2}},         // [EST] modeling convention (gem5 도 default 라 호칭) — JEDEC 파라미터가 아니다. rank 전환 표준값은 tWCK2CK_rank2rank(0-650ps) 뿐. 실제 rank-to-rank read 갭은 훨씬 크다 (WCK2CK sync 재수행) -> P6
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
  { 4,   8533,   9600,  26,  14, false, "[EST] extrapolated (RL/WL ~constant in ns above 600MHz) — 9600 은 JEDEC 빈이 아니라 Micron 스피드그레이드 -020. RL 21.4ns/1200MHz=25.7->26 / WL 11.5ns->13.8->14. sweep: RL 25-27 WL 13-15"},
  { 2,     40,    533,   6,   4, true , "[DS] JESD209-5C T225/T229 — "},
  { 2,    533,   1067,   8,   4, true , "[DS] JESD209-5C T225/T229 — "},
  { 2,   1067,   1600,  10,   6, true , "[DS] JESD209-5C T225/T229 — 16B + DVFSC 상한 (MR3 NOTE 5)"},
  { 2,   1600,   2133,  12,   8, true , "[DS] JESD209-5C T225/T229 — "},
  { 2,   2133,   2750,  16,   8, true , "[DS] JESD209-5C T225/T229 — "},
  { 2,   2750,   3200,  18,  10, true , "[DS] JESD209-5C T225/T229 — **3200@2:1 = 18/10.** 이전 판은 CK 800MHz 색인으로 4:1 의 17/9 를 먹였다. 웹 독립 확인됨"},
  { 2,   3200,   3733,  20,  11, false, "[MU] Micron 315b_y52q Rev.G Table 8 — extended 16B. link ECC off / DVFSC off / FSP 필수"},
  { 2,   3733,   4267,  23,  12, false, "[MU] Micron 315b_y52q Rev.G Table 8 — extended 16B 상한 4267"},
};

// --- 밀도별 refresh / RFM — params/timing_refresh.csv --------------------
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
// 공통: tPBR2ACT 7.5 ns (전 밀도) / tREFW 32 ms / R = 8192 REFab per tREFW
// tREFI 3906.25 ns / tREFIpb 488 ns (= tREFI/8
// postpone 최대 8 / pull-in 최대 8 / REFab 간 최대 9 x tREFI
// E-DVFSC 활성 시 별도 표: tRFCab 230/300/300/410/410
// tPBR2PBR 100  -> P4 의 DVFSC 시나리오에서 사용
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
  { 32768, { 380,  190,  90,  380,  260}},  // [DS] JESD209-5C T240 — monolithic 32Gb 는 Micron 2026-03-03 샘플 출하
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
  {"LPDDR5X_9600_4to1",      {9600, 4}},  // [EST] Micron 스피드그레이드 -020 — JEDEC 빈이 아니다. RL/WL 외삽 -> sweep 대상
};
