# Baseline vs MRDIMM vs DBX-DIMM (NDP) — runtime / energy / power

3-way comparison across the Exp1 BLAS workloads × input sizes (1 DIMM, DDR5-4800, x4).

## MRDIMM model — wide rank-pair (lockstep)
Baseline's **4 ranks are fused into 2 pairs**; each pair = 1 logical rank of **double data
width** (80b = 64 data + 16 ECC = **128B per access**), delivering 2× data in the same tBL
(MDB 2:1 mux at 2× freq). Implemented as **stock DDR5** with config only:
`rank: 2, channel_width: 64, parity_width: 16` (vs baseline 4 / 32 / 8). Traces are the
baseline traces re-encoded to the 2-pair / 128B layout (`transform_mrdimm_trace.py`, exactly
½ the accesses). **No RCD/MDB/PMIC buffer power is modeled** (same scope as the LRDIMM
baseline: DRAM bg+cmd + on/off-board DQ).

Energy falls out of the stock DDR5 model: `num_dev_per_rank = 80/4 = 20` (2× baseline's 10),
ranks = 2 (½) → device×rank = 40 (unchanged). So **command energy ≈ baseline** (counts halve,
devices double), **DQ energy = baseline exactly** (½ accesses × 2× bits), **background ≈ ½**
(runtime shrinks).

## Sources & method
- Baseline, DBX-N: prior session `ramulator2/run/energy_results/exp1_*`.
- MRDIMM: this session, `configuration/mrdimm_ncore_config.yaml` + `traces/workloads_mrdimm/`.
- **Runtime(ns) = Total_nJ / Total_Power_W** for all three (exact: P = E/(cycles·tCK)).
- MRDx/DBXNx = speedup vs Baseline; energy ratios = energy ÷ Baseline.

## Totals (`comparison_3way.csv`)

| Workload | Size | Base t(ns) | MRD t(ns) | DBXN t(ns) | MRD× | DBXN× | Base E | MRD E | DBXN E | E·MRD | E·DBXN | Base P | MRD P | DBXN P |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| COPY | 8K | 3933 | 2387 | 1459 | 1.65 | 2.70 | 1.21e5 | 1.02e5 | 6.43e4 | 0.84 | 0.53 | 30.8 | 42.7 | 44.1 |
| COPY | 128K | 63727 | 40107 | 17005 | 1.59 | 3.75 | 1.86e6 | 1.53e6 | 7.76e5 | 0.82 | 0.42 | 29.2 | 38.1 | 45.6 |
| COPY | 2M | 1.04e6 | 6.35e5 | 2.58e5 | 1.63 | 4.02 | 3.01e7 | 2.42e7 | 1.21e7 | 0.80 | 0.40 | 29.1 | 38.2 | 47.0 |
| AXPY | 8K | 6120 | 3266 | 2012 | 1.87 | 3.04 | 1.86e5 | 1.43e5 | 8.87e4 | 0.77 | 0.48 | 30.4 | 43.7 | 44.1 |
| AXPY | 128K | 96636 | 50197 | 25223 | 1.93 | 3.83 | 2.77e6 | 2.08e6 | 1.14e6 | 0.75 | 0.41 | 28.7 | 41.4 | 45.1 |
| AXPY | 2M | 1.51e6 | 8.76e5 | 3.83e5 | 1.73 | 3.95 | 4.39e7 | 3.45e7 | 1.78e7 | 0.79 | 0.40 | 29.0 | 39.4 | 46.4 |
| AXPBY | 8K/128K/2M | (=AXPY) | (=AXPY) | (=AXPY) | 1.87/1.93/1.73 | 3.04/3.83/3.95 | — | — | — | 0.75–0.77 | 0.40–0.48 | ~29 | ~41 | ~45 |
| AXPBYPCZ | 8K | 7878 | 4146 | 2554 | 1.90 | 3.08 | 2.38e5 | 1.83e5 | 1.13e5 | 0.77 | 0.48 | 30.2 | 44.2 | 44.3 |
| AXPBYPCZ | 128K | 125317 | 69595 | 32810 | 1.80 | 3.82 | 3.62e6 | 2.80e6 | 1.49e6 | 0.77 | 0.41 | 28.9 | 40.2 | 45.3 |
| AXPBYPCZ | 2M | 2.00e6 | 1.12e6 | 5.09e5 | 1.79 | 3.93 | 5.79e7 | 4.48e7 | 2.34e7 | 0.78 | 0.40 | 28.9 | 40.1 | 46.1 |
| XMY | 8K/128K/2M | (=AXPY) | (=AXPY) | (=AXPY) | 1.87/1.93/1.73 | 3.04/3.83/3.95 | — | — | — | 0.75–0.79 | 0.40–0.48 | ~29 | ~41 | ~45 |
| DOT | 8K | 3984 | 2118 | 1830 | 1.88 | 2.18 | 1.17e5 | 9.27e4 | 6.77e4 | 0.79 | 0.58 | 29.4 | 43.7 | 37.0 |
| DOT | 128K | 63068 | 30403 | 16921 | 2.07 | 3.73 | 1.79e6 | 1.29e6 | 7.34e5 | 0.72 | 0.41 | 28.4 | 42.5 | 43.4 |
| DOT | 2M | 1.01e6 | 4.85e5 | 2.76e5 | 2.07 | 3.64 | 2.86e7 | 2.06e7 | 1.18e7 | 0.72 | 0.41 | 28.4 | 42.5 | 42.5 |
| GEMV | 8K | 1.01e6 | 4.85e5 | 2.52e5 | 2.07 | 3.98 | 2.86e7 | 2.07e7 | 1.13e7 | 0.72 | 0.39 | 28.5 | 42.6 | 44.7 |
| GEMV | 32K | 1.60e7 | 7.77e6 | 3.99e6 | 2.07 | 4.02 | 4.57e8 | 3.31e8 | 1.80e8 | 0.72 | 0.39 | 28.5 | 42.6 | 45.1 |
| GEMV | 128K | 2.57e8 | 1.24e8 | 6.34e7 | 2.07 | 4.05 | 7.31e9 | 5.29e9 | 2.87e9 | 0.72 | 0.39 | 28.5 | 42.5 | 45.3 |

## Per-component breakdown — Background / Command / DQ / NDP (`breakdown_3way.csv`)
DQ = off+on-board (28.56 pJ/bit) for all three. NDP = DBX-N only (Baseline = MRDIMM = 0).
Full table — all 21 × 3 (energy nJ | power W):

| WL | Size | Cfg | Bg_E | Cmd_E | DQ_E | NDP_E | Tot_E | Bg_P | Cmd_P | DQ_P | NDP_P | Tot_P |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| COPY | 8K | Baseline | 4.9e+04 | 3.45e+04 | 3.74e+04 | 0 | 1.21e+05 | 12.47 | 8.77 | 9.52 | 0.00 | 30.75 |
| COPY | 8K | MRDIMM | 2.81e+04 | 3.64e+04 | 3.74e+04 | 0 | 1.02e+05 | 11.78 | 15.26 | 15.68 | 0.00 | 42.72 |
| COPY | 8K | DBX-N | 1.55e+04 | 3.32e+04 | 1.4e+04 | 1.49e+03 | 6.43e+04 | 10.63 | 22.79 | 9.62 | 1.02 | 44.06 |
| COPY | 128K | Baseline | 7.92e+05 | 4.73e+05 | 5.99e+05 | 0 | 1.86e+06 | 12.42 | 7.42 | 9.40 | 0.00 | 29.24 |
| COPY | 128K | MRDIMM | 4.97e+05 | 4.3e+05 | 5.99e+05 | 0 | 1.53e+06 | 12.39 | 10.72 | 14.93 | 0.00 | 38.05 |
| COPY | 128K | DBX-N | 2.08e+05 | 3.33e+05 | 2.14e+05 | 2.13e+04 | 7.76e+05 | 12.22 | 19.56 | 12.60 | 1.25 | 45.64 |
| COPY | 2M | Baseline | 1.29e+07 | 7.62e+06 | 9.58e+06 | 0 | 3.01e+07 | 12.46 | 7.36 | 9.25 | 0.00 | 29.07 |
| COPY | 2M | MRDIMM | 7.91e+06 | 6.74e+06 | 9.58e+06 | 0 | 2.42e+07 | 12.46 | 10.61 | 15.09 | 0.00 | 38.17 |
| COPY | 2M | DBX-N | 3.21e+06 | 5.18e+06 | 3.39e+06 | 3.35e+05 | 1.21e+07 | 12.45 | 20.09 | 13.14 | 1.30 | 46.98 |
| AXPY | 8K | Baseline | 7.45e+04 | 5.53e+04 | 5.62e+04 | 0 | 1.86e+05 | 12.18 | 9.03 | 9.18 | 0.00 | 30.38 |
| AXPY | 8K | MRDIMM | 4e+04 | 4.66e+04 | 5.62e+04 | 0 | 1.43e+05 | 12.24 | 14.25 | 17.19 | 0.00 | 43.69 |
| AXPY | 8K | DBX-N | 2.29e+04 | 4.28e+04 | 2.09e+04 | 2.17e+03 | 8.87e+04 | 11.39 | 21.25 | 10.38 | 1.08 | 44.10 |
| AXPY | 128K | Baseline | 1.2e+06 | 6.71e+05 | 8.98e+05 | 0 | 2.77e+06 | 12.46 | 6.94 | 9.30 | 0.00 | 28.70 |
| AXPY | 128K | MRDIMM | 6.25e+05 | 5.52e+05 | 8.98e+05 | 0 | 2.08e+06 | 12.46 | 11.01 | 17.90 | 0.00 | 41.36 |
| AXPY | 128K | DBX-N | 3.12e+05 | 4.72e+05 | 3.22e+05 | 3.19e+04 | 1.14e+06 | 12.35 | 18.73 | 12.75 | 1.27 | 45.10 |
| AXPY | 2M | Baseline | 1.89e+07 | 1.07e+07 | 1.44e+07 | 0 | 4.39e+07 | 12.46 | 7.04 | 9.49 | 0.00 | 28.99 |
| AXPY | 2M | MRDIMM | 1.09e+07 | 9.24e+06 | 1.44e+07 | 0 | 3.45e+07 | 12.46 | 10.54 | 16.40 | 0.00 | 39.40 |
| AXPY | 2M | DBX-N | 4.77e+06 | 7.42e+06 | 5.08e+06 | 5.02e+05 | 1.78e+07 | 12.45 | 19.35 | 13.25 | 1.31 | 46.36 |
| AXPBY | 8K | Baseline | 7.45e+04 | 5.53e+04 | 5.62e+04 | 0 | 1.86e+05 | 12.18 | 9.03 | 9.18 | 0.00 | 30.38 |
| AXPBY | 8K | MRDIMM | 4e+04 | 4.66e+04 | 5.62e+04 | 0 | 1.43e+05 | 12.24 | 14.25 | 17.19 | 0.00 | 43.69 |
| AXPBY | 8K | DBX-N | 2.29e+04 | 4.28e+04 | 2.09e+04 | 2.17e+03 | 8.87e+04 | 11.39 | 21.25 | 10.38 | 1.08 | 44.10 |
| AXPBY | 128K | Baseline | 1.2e+06 | 6.71e+05 | 8.98e+05 | 0 | 2.77e+06 | 12.46 | 6.94 | 9.30 | 0.00 | 28.70 |
| AXPBY | 128K | MRDIMM | 6.25e+05 | 5.52e+05 | 8.98e+05 | 0 | 2.08e+06 | 12.46 | 11.01 | 17.90 | 0.00 | 41.36 |
| AXPBY | 128K | DBX-N | 3.12e+05 | 4.72e+05 | 3.22e+05 | 3.19e+04 | 1.14e+06 | 12.35 | 18.73 | 12.75 | 1.27 | 45.10 |
| AXPBY | 2M | Baseline | 1.89e+07 | 1.07e+07 | 1.44e+07 | 0 | 4.39e+07 | 12.46 | 7.04 | 9.49 | 0.00 | 28.99 |
| AXPBY | 2M | MRDIMM | 1.09e+07 | 9.24e+06 | 1.44e+07 | 0 | 3.45e+07 | 12.46 | 10.54 | 16.40 | 0.00 | 39.40 |
| AXPBY | 2M | DBX-N | 4.77e+06 | 7.42e+06 | 5.08e+06 | 5.02e+05 | 1.78e+07 | 12.45 | 19.35 | 13.25 | 1.31 | 46.36 |
| AXPBYPCZ | 8K | Baseline | 9.83e+04 | 6.45e+04 | 7.49e+04 | 0 | 2.38e+05 | 12.47 | 8.19 | 9.50 | 0.00 | 30.17 |
| AXPBYPCZ | 8K | MRDIMM | 5.19e+04 | 5.67e+04 | 7.49e+04 | 0 | 1.83e+05 | 12.51 | 13.68 | 18.06 | 0.00 | 44.25 |
| AXPBYPCZ | 8K | DBX-N | 3.02e+04 | 5.23e+04 | 2.79e+04 | 2.86e+03 | 1.13e+05 | 11.82 | 20.47 | 10.91 | 1.12 | 44.32 |
| AXPBYPCZ | 128K | Baseline | 1.56e+06 | 8.62e+05 | 1.2e+06 | 0 | 3.62e+06 | 12.44 | 6.88 | 9.56 | 0.00 | 28.87 |
| AXPBYPCZ | 128K | MRDIMM | 8.67e+05 | 7.31e+05 | 1.2e+06 | 0 | 2.8e+06 | 12.46 | 10.50 | 17.21 | 0.00 | 40.17 |
| AXPBYPCZ | 128K | DBX-N | 4.06e+05 | 6.1e+05 | 4.29e+05 | 4.23e+04 | 1.49e+06 | 12.37 | 18.58 | 13.08 | 1.29 | 45.31 |
| AXPBYPCZ | 2M | Baseline | 2.49e+07 | 1.38e+07 | 1.92e+07 | 0 | 5.79e+07 | 12.46 | 6.88 | 9.58 | 0.00 | 28.93 |
| AXPBYPCZ | 2M | MRDIMM | 1.39e+07 | 1.17e+07 | 1.92e+07 | 0 | 4.48e+07 | 12.46 | 10.50 | 17.13 | 0.00 | 40.09 |
| AXPBYPCZ | 2M | DBX-N | 6.33e+06 | 9.65e+06 | 6.77e+06 | 6.7e+05 | 2.34e+07 | 12.45 | 18.98 | 13.32 | 1.32 | 46.06 |
| XMY | 8K | Baseline | 7.45e+04 | 5.53e+04 | 5.62e+04 | 0 | 1.86e+05 | 12.18 | 9.03 | 9.18 | 0.00 | 30.38 |
| XMY | 8K | MRDIMM | 4e+04 | 4.66e+04 | 5.62e+04 | 0 | 1.43e+05 | 12.24 | 14.25 | 17.19 | 0.00 | 43.69 |
| XMY | 8K | DBX-N | 2.29e+04 | 4.28e+04 | 2.09e+04 | 2.17e+03 | 8.87e+04 | 11.39 | 21.25 | 10.38 | 1.08 | 44.10 |
| XMY | 128K | Baseline | 1.2e+06 | 6.71e+05 | 8.98e+05 | 0 | 2.77e+06 | 12.46 | 6.94 | 9.30 | 0.00 | 28.70 |
| XMY | 128K | MRDIMM | 6.25e+05 | 5.52e+05 | 8.98e+05 | 0 | 2.08e+06 | 12.46 | 11.01 | 17.90 | 0.00 | 41.36 |
| XMY | 128K | DBX-N | 3.12e+05 | 4.72e+05 | 3.22e+05 | 3.19e+04 | 1.14e+06 | 12.35 | 18.73 | 12.75 | 1.27 | 45.10 |
| XMY | 2M | Baseline | 1.89e+07 | 1.07e+07 | 1.44e+07 | 0 | 4.39e+07 | 12.46 | 7.04 | 9.49 | 0.00 | 28.99 |
| XMY | 2M | MRDIMM | 1.09e+07 | 9.24e+06 | 1.44e+07 | 0 | 3.45e+07 | 12.46 | 10.54 | 16.40 | 0.00 | 39.40 |
| XMY | 2M | DBX-N | 4.77e+06 | 7.42e+06 | 5.08e+06 | 5.02e+05 | 1.78e+07 | 12.45 | 19.35 | 13.25 | 1.31 | 46.36 |
| DOT | 8K | Baseline | 4.97e+04 | 2.99e+04 | 3.75e+04 | 0 | 1.17e+05 | 12.49 | 7.50 | 9.40 | 0.00 | 29.39 |
| DOT | 8K | MRDIMM | 2.46e+04 | 3.06e+04 | 3.75e+04 | 0 | 9.27e+04 | 11.59 | 14.46 | 17.69 | 0.00 | 43.74 |
| DOT | 8K | DBX-N | 2.05e+04 | 3.11e+04 | 1.45e+04 | 1.71e+03 | 6.77e+04 | 11.18 | 16.97 | 7.93 | 0.94 | 37.03 |
| DOT | 128K | Baseline | 7.83e+05 | 4.1e+05 | 5.99e+05 | 0 | 1.79e+06 | 12.41 | 6.51 | 9.50 | 0.00 | 28.42 |
| DOT | 128K | MRDIMM | 3.78e+05 | 3.15e+05 | 5.99e+05 | 0 | 1.29e+06 | 12.44 | 10.36 | 19.70 | 0.00 | 42.50 |
| DOT | 128K | DBX-N | 2.08e+05 | 2.88e+05 | 2.16e+05 | 2.17e+04 | 7.34e+05 | 12.26 | 17.03 | 12.78 | 1.28 | 43.35 |
| DOT | 2M | Baseline | 1.25e+07 | 6.48e+06 | 9.58e+06 | 0 | 2.86e+07 | 12.46 | 6.45 | 9.53 | 0.00 | 28.44 |
| DOT | 2M | MRDIMM | 6.05e+06 | 5.01e+06 | 9.58e+06 | 0 | 2.06e+07 | 12.46 | 10.33 | 19.75 | 0.00 | 42.54 |
| DOT | 2M | DBX-N | 3.44e+06 | 4.56e+06 | 3.4e+06 | 3.49e+05 | 1.18e+07 | 12.46 | 16.51 | 12.31 | 1.26 | 42.55 |
| GEMV | 8K | Baseline | 1.25e+07 | 6.49e+06 | 9.59e+06 | 0 | 2.86e+07 | 12.46 | 6.45 | 9.54 | 0.00 | 28.45 |
| GEMV | 8K | MRDIMM | 6.05e+06 | 5.02e+06 | 9.59e+06 | 0 | 2.07e+07 | 12.46 | 10.34 | 19.75 | 0.00 | 42.56 |
| GEMV | 8K | DBX-N | 3.14e+06 | 4.37e+06 | 3.44e+06 | 3.41e+05 | 1.13e+07 | 12.42 | 17.32 | 13.62 | 1.35 | 44.71 |
| GEMV | 32K | Baseline | 2e+08 | 1.04e+08 | 1.53e+08 | 0 | 4.57e+08 | 12.46 | 6.46 | 9.56 | 0.00 | 28.48 |
| GEMV | 32K | MRDIMM | 9.68e+07 | 8.06e+07 | 1.53e+08 | 0 | 3.31e+08 | 12.46 | 10.38 | 19.75 | 0.00 | 42.59 |
| GEMV | 32K | DBX-N | 4.97e+07 | 7.01e+07 | 5.49e+07 | 5.4e+06 | 1.8e+08 | 12.46 | 17.55 | 13.75 | 1.35 | 45.11 |
| GEMV | 128K | Baseline | 3.2e+09 | 1.66e+09 | 2.45e+09 | 0 | 7.31e+09 | 12.46 | 6.46 | 9.56 | 0.00 | 28.48 |
| GEMV | 128K | MRDIMM | 1.55e+09 | 1.28e+09 | 2.45e+09 | 0 | 5.29e+09 | 12.46 | 10.33 | 19.75 | 0.00 | 42.54 |
| GEMV | 128K | DBX-N | 7.9e+08 | 1.12e+09 | 8.76e+08 | 8.6e+07 | 2.87e+09 | 12.46 | 17.64 | 13.81 | 1.36 | 45.27 |

- **DQ energy (MRDIMM) = Baseline exactly**; **Command energy ≈ Baseline** (residual = row-hit
  pattern of the rank-2 layout); **Background ≈ ½** (shorter runtime). DQ power ↑ (same energy,
  shorter time).

## Speedup pattern & bus-utilization analysis
MRDIMM speedup varies **1.6×–2.07×** by R/W mix:
- **DOT, GEMV (read-dominated): ~2.07×** — bus stays full, near-ideal.
- **COPY (50/50 R/W): ~1.6×**; AXPY/AXPBY/XMY/AXPBYPCZ (R/W mixed): ~1.7–1.9×.

Diagnostic (COPY 128K): read-only and write-only **each** reach ~90% DQ-bus utilization even
on MRDIMM — so neither bank parallelism nor the write nCCDL_WR penalty is limiting in
isolation. The loss appears under **read/write mixing**: reads and writes target different
rows in shared banks, and ClosedRowPolicy closes rows between them, so write row-misses jump
(86→314 per rank → extra ACT/PRE). Baseline's 128 independent banks hide these activations
(+3% overhead); MRDIMM's **64 logical banks** (lockstep pairs) cannot (+32%), so the DQ bus
idles → 68% utilization → 1.6×. This is the inherent lockstep MRDIMM trade-off: the 2×-wide
DQ ("big mouth") is fed by half the independent banks ("fewer hands"), which only matters
under mixed-R/W row turnover; pure-streaming reaches ~2×.

## Takeaways
- **MRDIMM**: **1.6–2.07× faster**, **0.72–0.84× energy** (less background; DQ/cmd unchanged),
  **~1.3–1.5× power**. Transparent to software; gain throttled on balanced-R/W by reduced
  bank parallelism.
- **DBX-DIMM (NDP)**: **3–4× faster**, **0.40–0.58× energy** (avoids host data movement),
  ~1.5× power. Lowest time and energy; needs the NDP programming model.
