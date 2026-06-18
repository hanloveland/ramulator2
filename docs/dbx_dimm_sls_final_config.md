# DBX-DIMM Embedding Lookup (SLS) Workload — Final Configuration

---

## 1. Workload 정의

**SparseLengthsSum (SLS)**: Recommendation System의 핵심 연산으로,
T개 embedding table에서 각각 L개의 random vector를 fetch하여
element-wise sum으로 reduce하는 gather-reduce operation.

```
Operation:  Out_t = Σ(i=1..L) E_t[idx_i]    for each table t ∈ [1, T]
            × B queries (batch)

Input:      T × B × L 개의 random indices
DRAM Read:  T × B × L × D × sizeof(FP16) bytes
Output:     T × B × D × sizeof(FP16) bytes (reduced vectors)
```

---

## 2. 고정 파라미터

| Parameter | Value | Rationale |
|---|---|---|
| Embedding Dimension (D) | 128 | 프로덕션 중앙 범위 |
| Data Type | FP16 | Inference 표준 |
| Vector Size | 256 B | = 128 × 2 |
| Number of Tables (T) | 128 | 프로덕션 규모 (Meta 856 대비 적정) |
| Table Entries (N) | 1,000,000 | 프로덕션 중앙값 |
| Table Footprint | 244 MB / table | = 1M × 256B |
| Total Footprint | ~31 GB | = 128 × 244MB, 128GB DIMM의 ~24% |
| Reduction | SLS (Sum) | Element-wise FP16 addition |
| Access Distribution | Zipf (α = 1.05) | Criteo 실측 분포 |

---

## 3. Small / Medium / Large Configuration

S/M/L은 **inference 시나리오의 규모**로 분류한다.

| Size | B | L | Total Read | NDP Output | Scenario |
|---|---|---|---|---|---|
| **Small** | 1 | 16 | **512 KB** | 32 KB | Single query |
| **Medium** | 16 | 16 | **8 MB** | 512 KB | Batched inference |
| **Large** | 64 | 64 | **128 MB** | 2 MB | High-throughput serving |

### 3.1 계산 검증

```
Total Read  = T × B × L × 256 bytes   (D=128, FP16, vector=256B)
NDP Output  = T × B × 256 bytes
Reduction Ratio = L (pooling factor)

Small:  128 × 1  × 16 × 256 =    524,288 = 512 KB   Output: 128×1×256  =  32 KB
Medium: 128 × 16 × 16 × 256 =  8,388,608 =   8 MB   Output: 128×16×256 = 512 KB
Large:  128 × 64 × 64 × 256 = 134,217,728 = 128 MB   Output: 128×64×256 =   2 MB
```

### 3.2 수정 반영

| Size | B | L | Total Read | NDP Output | Bandwidth Reduction |
|---|---|---|---|---|---|
| **Small** | 1 | 16 | 512 KB | 32 KB | 16× |
| **Medium** | 16 | 16 | 8 MB | 512 KB | 16× |
| **Large** | 64 | 64 | 128 MB | 2 MB | 64× |

### 3.3 S→M→L 진행 논리

```
Small  → Medium:  B만 1→16 증가 (batching 효과 isolation)
Medium → Large:   B 16→64, L 16→64 동시 증가 (production heavy workload)
```

- **S→M**: 동일 모델(L=16)에서 batch 증가가 NDP 처리량에 미치는 영향
- **M→L**: batch 증가 + 더 복잡한 모델(L=64)의 복합 효과

---

## 4. 논문 기술 방법

### 4.1 간결한 분류 설명 (Evaluation Methodology 섹션)

> We classify the SLS workload into three sizes based on the scale of
> the inference scenario. **Small** represents a single online inference
> query (B=1, L=16), **Medium** scales to batched inference with 16
> concurrent queries (B=16, L=16), and **Large** models high-throughput
> production serving with deeper pooling (B=64, L=64). All three share
> T=128 embedding tables with D=128 (FP16), yielding total NDP read
> volumes of 512 KB, 8 MB, and 128 MB respectively.

### 4.2 논문 Table 형태

> **Table X.** SLS workload configurations.
>
> | Config | Batch (B) | Pooling (L) | NDP Read | Scenario |
> |--------|-----------|-------------|----------|----------|
> | SLS-S  | 1         | 16          | 512 KB   | Single query |
> | SLS-M  | 16        | 16          | 8 MB     | Batched inference |
> | SLS-L  | 64        | 64          | 128 MB   | High-throughput serving |
>
> Common: T=128 tables, D=128 (FP16, 256B/vector), N=1M entries/table,
> Zipf access (α=1.05). Reduction: element-wise sum.

### 4.3 한 문장 요약 (논문 본문용)

> SLS-S, SLS-M, and SLS-L represent single-query, batched, and
> high-throughput inference scenarios, scaling from 512 KB to 128 MB
> by increasing the batch size and pooling factor.

---

## 5. Scalability 실험 확장

### 5.1 DIMM Scaling (T 분산)

T=128을 DIMM 수로 균등 분할:

| DIMMs | Tables / DIMM | Read / DIMM (SLS-M) |
|---|---|---|
| 1 | 128 | 8 MB |
| 2 | 64 | 4 MB |
| 4 | 32 | 2 MB |
| 8 | 16 | 1 MB |
| 16 | 8 | 512 KB |

→ Cross-DIMM aggregation (D2PA): 각 DIMM이 자기 테이블의 SLS를 독립 수행,
  최종 결과만 host로 전달. DIMM 간 reduction 불필요 (테이블 단위 분할).

### 5.2 Wide-DRAM Scaling

| DRAM Width | Access Granularity | RDs per Vector (256B) | ACT 효율 |
|---|---|---|---|
| x4 | 64 B | 4 RDs | Baseline |
| x8 | 128 B | 2 RDs | 2× fewer RDs |
| x16 | 256 B | 1 RD | 4× fewer RDs |

→ Random access인 SLS는 매 vector마다 ACT 필요.
  Wide-DRAM으로 RD 수 감소 = 직접적 latency 감소.
  Sequential BLAS 대비 wide-DRAM 이점이 더 두드러짐.

---

## 6. DRAM Command 요약 (DDR5-4800, per vector)

```
D=128, FP16, 256B/vector

x4 DRAM (64B burst):   PRE → ACT → 4×RD   ~55 ns/vector
x8 DRAM (128B burst):  PRE → ACT → 2×RD   ~42 ns/vector
x16 DRAM (256B burst): PRE → ACT → 1×RD   ~36 ns/vector

모든 경우 row buffer miss 가정 (random access, Zipf α=1.05)
```

---

## 7. 전체 파라미터 요약

```
Workload:         SparseLengthsSum (SLS)
Tables (T):       128
Entries/Table (N): 1,000,000
Dimension (D):    128
Data Type:        FP16
Vector Size:      256 bytes
Distribution:     Zipf (α=1.05)
Reduction:        Element-wise Sum
Total Footprint:  ~31 GB (128GB DIMM의 ~24%)

Configurations:
  SLS-S:  B=1,  L=16  →  512 KB read,  32 KB output  (single query)
  SLS-M:  B=16, L=16  →    8 MB read, 512 KB output  (batched inference)
  SLS-L:  B=64, L=64  →  128 MB read,   2 MB output  (high-throughput)

Scalability:
  DIMM:   1 → 2 → 4 → 8 → 16 (T evenly distributed)
  Width:  x4 (64B) → x8 (128B) → x16 (256B)
```
