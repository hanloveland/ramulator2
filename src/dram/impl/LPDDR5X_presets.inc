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
  {"LPDDR5X_3Gb_x16",                      {  3072, 16, { 1,  1,  4,  4,  12288,   1024}}},  // [DS] JESD209-5C T6/T10 — 비2진: 주소 필드에 구멍
  {"LPDDR5X_4Gb_x16",                      {  4096, 16, { 1,  1,  4,  4,  16384,   1024}}},  // [DS] JESD209-5C T6/T10
  {"LPDDR5X_6Gb_x16",                      {  6144, 16, { 1,  1,  4,  4,  24576,   1024}}},  // [DS] JESD209-5C T6/T10 — 비2진: 주소 필드에 구멍
  {"LPDDR5X_8Gb_x16",                      {  8192, 16, { 1,  1,  4,  4,  32768,   1024}}},  // [DS] DS-A Table 4 Rev G / T6 — R[14:0]
  {"LPDDR5X_12Gb_x16",                     { 12288, 16, { 1,  1,  4,  4,  49152,   1024}}},  // [DS] DS-B / T6 — R[15:0] with R14=0 when R15=1 (phantom row 16384개)
  {"LPDDR5X_16Gb_x16",                     { 16384, 16, { 1,  1,  4,  4,  65536,   1024}}},  // [DS] DS-C / T6 — R[15:0]
  {"LPDDR5X_24Gb_x16",                     { 24576, 16, { 1,  1,  4,  4,  98304,   1024}}},  // [DS] JESD209-5C T6 — 비2진: 주소 필드에 구멍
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
  {"LPDDR5X_pkg_x64_4ch_2r_12Gb",          { 12288, 16, { 4,  2,  4,  4,  49152,   1024}}},  // [DS] DS-B 1536M64 D8 — 96 Gb 패키지
  // === SOCAMM2 모듈 단위 =======================================================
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
  {"LPDDR5X_socamm2_128GB",                { 16384, 16, { 8,  4,  4,  4,  65536,   1024}}},  // [DERIVED] SK hynix/NVIDIA/Micron 공개값 — 8ch x 4rank x 16Gb (byte-slice 미모델)
  {"LPDDR5X_socamm2_192GB",                { 24576, 16, { 8,  4,  4,  4,  98304,   1024}}},  // [DERIVED] 동상 — 8ch x 4rank x 24Gb. 출하 구성
  {"LPDDR5X_socamm2_256GB",                { 32768, 16, { 8,  4,  4,  4, 131072,   1024}}},  // [DERIVED] 동상 — 8ch x 4rank x 32Gb. 2026-03 샘플
};
