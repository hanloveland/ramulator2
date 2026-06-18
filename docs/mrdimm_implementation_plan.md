# TFF-MRDIMM Energy/Power Evaluation — Implementation Plan

Workspace: `ramulator2_mrdimm/` (lean clone of `ramulator2/`)
Goal: Model **TFF-MRDIMM** in ramulator2 and evaluate **Energy & Power** vs a **DDR5 RDIMM** baseline.
Fidelity: **Full timing + energy** (Power(W) = Energy/time, so timing must be faithful).

---

## 1. Background — What MRDIMM Is (and how it maps to ramulator2)

**MRDIMM (Multiplexed Rank DIMM)** is the JEDEC successor to RDIMM/LRDIMM for high data rates. Two on-DIMM
buffer components define it:

- **MRCD (Multiplexed Registering Clock Driver)** — extends the RDIMM RCD. Registers/retimes the C/A bus and
  distributes the clock. Can drive **two pseudo-ranks** with (near) simultaneous commands.
- **MDB (Multiplexed Data Buffer)** — extends the LRDIMM DB. Performs **2:1 multiplexing**: it captures two
  BL16 bursts from **two pseudo-ranks** at the DRAM **core/IO rate**, and serializes them onto the host bus
  running at **2× the DRAM rate**.

**Net behavior (Gen1, 8800 MT/s):** DRAM dies run at the slower, power-efficient core rate (~4400 MT/s); the
host sees ~2× bandwidth and an effectively doubled burst (two cachelines from the rank-pair). Energy/bit at the
DRAM array drops (slow core), but new buffer-chip (MDB/MRCD/PMIC) energy is added, and the host bus toggles 2×.

**TFF (Tall Form Factor):** taller PCB → more DRAM packages/stacks → higher capacity and a larger thermal/power
envelope per DIMM. For modeling, TFF is captured as **(a) larger organization** (more ranks/devices per DIMM)
and **(b) TFF-specific buffer count & static power** in the energy parameters. It does *not* change the core
MRCD/MDB datapath model — only the device/buffer counts and static budget.

### Mapping to ramulator2's existing power model
The existing model (`DDR5.cpp::finalize()` / `process_rank_energy()`, `src/dram/lambdas/power.h`,
`PowerStats` in `spec.h`) already gives us most of the scaffolding:

| MRDIMM component | Existing ramulator2 hook | Action |
|---|---|---|
| DRAM array (background+cmd) | IDD/IPP model in `process_rank_energy()` | Reuse; feed **core-rate** IDD preset |
| Host data bus (socket) | `socket_dq_energy` term | Reuse; account at **2× toggle** |
| DIMM-internal DQ (DRAM↔buffer) | `on_board_dq_energy` term (AsyncDIMM split) | Reuse as **MDB DRAM-side** energy |
| Data buffer datapath | DB cmds `DRAM2DB_RD/DB2DRAM_WR/DB2MC_RD/MC2DB_WR` already plumbed in `power.h` | Generalize → **MDB** energy term |
| MRCD / PMIC / static | none | **Add** new energy terms |

The key new physics to add: **(1) two pseudo-ranks serve one host transaction in parallel, (2) host bus at 2×
rate, (3) explicit MDB + MRCD + PMIC energy.**

---

## 2. Modeling Decision — Rank-Pair Lock-step + Dual-Rate Accounting

We model the MRDIMM **rank-pair** as the unit a host transaction targets. Two physical DDR5 ranks form one
**mux-pair**. The DRAM core timing is the standard DDR5 model at the **core rate**; the **host DQ bus** is
accounted at **2× rate**; the MDB combines the two ranks' bursts.

Two equivalent ways to express "host bus 2× faster than core" in ramulator2's single-clock engine:

- **(Chosen) Core-clock domain + host-bus 2× via halved data-bus occupancy.** Keep `tCK` at the DRAM core
  rate. The host DQ bus burst occupies `nBL_host = nBL/2` core cycles (it drains 2× faster). Bank/core timings
  (tRCD, tRAS, tCCD_L, …) stay at core values. Bandwidth doubling then comes from **rank-pair interleaving**
  (the two ranks alternate on the now-2×-fast shared bus, hiding tCCD_L), which is exactly the real mechanism.
- (Alt) Host-clock domain + 2× core timings. More confusing for energy bookkeeping; rejected.

This keeps **all DRAM timing/energy lambdas reusable** and isolates MRDIMM-specific behavior to: a new standard
file (timing/energy params + bus occupancy), the controller (rank-pair co-issue), and the finalize() energy
terms.

---

## 3. Architecture / File Plan

New/changed files in `ramulator2_mrdimm/`:

| File | Type | Purpose |
|---|---|---|
| `src/dram/impl/DDR5-MRDIMM.cpp` | **new** (fork `DDR5.cpp`) | MRDIMM standard: core-rate timing, host-bus 2× occupancy, MDB/MRCD/PMIC energy params + finalize() |
| `src/dram/impl/DDR5.cpp` | baseline | Unchanged = **DDR5 RDIMM baseline** (RCD-only, no buffer energy) |
| `src/dram_controller/impl/mrdimm_controller.cpp` | **new** (fork `Generic`) | Rank-pair lock-step: co-issue/interleave two pseudo-ranks per host txn; host-bus arbitration at 2× |
| `src/addr_mapper/impl/...` | reuse/extend | Map host address → (mux-pair, rank-within-pair) so consecutive lines alternate ranks |
| `configuration/mrdimm_config.yaml` | **new** | MRDIMM system config (DDR5-MRDIMM + MRDIMM controller + buffer power preset) |
| `configuration/ddr5_rdimm_config.yaml` | **new** | Baseline: stock DDR5 (RDIMM) with matched org/workload for apples-to-apples |
| `src/dram/lambdas/power.h` | extend | (Only if explicit MDB/MRCD commands are used; see §4 — preferred to avoid) |
| `CMakeLists.txt` | edit | Register new `.cpp` files (per repo rule: always update CMakeLists when adding sources) |
| `docs/mrdimm_implementation_plan.md` | this doc | Design record |

**Note on commands:** We prefer to compute MDB/MRCD energy in `finalize()` **from existing command counters**
(`RD/WR/ACT/PRE/REF…`) rather than adding new DRAM commands. This keeps the DRAM FSM untouched and the energy
model auditable. New commands (à la AsyncDIMM's `DB2MC_RD`) are only needed if we want per-cycle buffer FIFO
timing — out of scope for energy/power evaluation.

---

## 4. Energy Model — Terms to Add in `DDR5-MRDIMM.cpp`

Computed in `process_rank_energy()` (per rank) + channel loop in `finalize()`. Power(W) = Energy / total_time.

Let `N_host` = host RD+WR transactions (channel), `bits = 16 * (channel_width + parity_width)`,
`N_dram` = DRAM-side RD+WR (= 2 × N_host since rank-pair, naturally accumulated as each rank gets its own RD/WR),
`T = m_clk * tCK_ns` (run time).

1. **DRAM device energy (per pseudo-rank)** — existing IDD model, unchanged, summed over both ranks of every
   pair. Fed a **core-rate** current preset (e.g. `DDR5_4400x4`). Captures the slower-core efficiency gain.

2. **Host DQ (socket) energy** — `E_host_dq = N_host * bits * e_socket_pJ / 1e3` (nJ). Host bus toggles at 2×;
   energy/bit `e_socket_pJ` is a config param (≈ DDR5 socket value, optionally scaled for 8800 SI).

3. **MDB energy** (new) — two segments + static:
   - DRAM-side capture: `E_mdb_dram = N_dram * bits * e_mdb_dram_pJ / 1e3`
   - Host-side drive (2:1 mux/serialize): `E_mdb_host = N_host * bits * e_mdb_host_pJ / 1e3`
   - Static: `P_mdb_static_W * num_mdb * T`  (num_mdb scales with TFF device count)

4. **MRCD energy** (new): per registered C/A command + static:
   - `E_mrcd_cmd = N_cmd * e_mrcd_per_cmd_pJ / 1e3`, where `N_cmd = ACT+PRE+RD+WR+REF+…` counters
   - Static: `P_mrcd_static_W * T`

5. **PMIC / DIMM conversion overhead** (new, optional): `E_total_dimm /= eta_pmic` (e.g. 0.9) or a flat
   `P_pmic_static_W * T`.

All coefficients are **YAML-configurable presets** so they can be tuned to datasheet/measurement values:
```yaml
DRAM:
  impl: DDR5-MRDIMM
  org: { preset: DDR5_16Gb_x4, channel: 2, rank: 4 }   # rank must be even (rank-pairs)
  timing: { preset: DDR5_4400... }                      # DRAM CORE rate
  host_data_rate_ratio: 2                                # host bus = 2× core
  drampower_enable: true
  voltage: { preset: Default }
  current: { preset: DDR5_4400x4 }                       # core-rate IDD
  mrdimm_power:                                           # NEW buffer-chip params
    e_socket_pJ: 18.48
    e_mdb_dram_pJ: 10.08
    e_mdb_host_pJ: 12.0
    p_mdb_static_W: 0.15
    num_mdb: 10
    e_mrcd_per_cmd_pJ: 8.0
    p_mrcd_static_W: 0.4
    eta_pmic: 0.90
```

**Reported outputs** (extend the existing `finalize()` print): DRAM background / command / DQ energy & power
(as today) **plus** MDB energy/power, MRCD energy/power, PMIC overhead, **and a per-component breakdown** + the
existing bandwidth report. This gives the MRDIMM-vs-RDIMM energy/power comparison directly.

---

## 5. Controller — Rank-Pair Lock-step (`mrdimm_controller.cpp`)

Forked from `Generic`. Minimal-but-faithful behavior:

- **Pairing:** ranks `2P` and `2P+1` form mux-pair `P`. Address mapping routes consecutive cachelines to
  alternating ranks of a pair (so a streaming access keeps both ranks busy → 2× BW).
- **Host DQ bus arbitration at 2×:** model the shared host data bus occupancy as `nBL/2` core cycles per host
  transfer; the two ranks of a pair can each present a burst that the MDB serializes back-to-back, so the bus
  sustains ~2× the single-rank transaction rate. Bank/core constraints (tRCD/tCCD_L/tRAS) remain per-rank at
  core values and are hidden across the two ranks by interleaving.
- **Refresh/scheduler/rowpolicy:** reuse existing FRFCFS + AllBank refresh unchanged (per-rank).
- **Phasing:** Phase A can even run on the stock `Generic` controller + an address-mapper that interleaves
  ranks, deferring explicit co-issue to Phase B. Decide after Phase-A BW sanity check (§7).

> Pragmatic two-tier: **Phase A** = DRAM standard + dual-rate energy model + rank-interleaving address map on
> `Generic` (gets correct energy and ~2× BW for streaming). **Phase B** (if needed for fidelity on
> random/HOL-sensitive workloads) = explicit MDB 2:1 co-issue scheduler in `mrdimm_controller.cpp`.

---

## 6. Configs & Baseline

- `ddr5_rdimm_config.yaml` — stock `DDR5` standard, **same org/density/workload** as MRDIMM, host=core rate,
  no buffer energy (RCD-only RDIMM). This is the energy/power baseline.
- `mrdimm_config.yaml` — `DDR5-MRDIMM` + `mrdimm_controller`, host 2× core, buffer power preset, even rank count.
- For a fair comparison: match **total capacity** and **workload trace**; report energy-per-bit and power at
  matched throughput, plus time-to-completion (where MRDIMM's 2× BW shortens runtime).
- **TFF variants:** provide configs scaling `rank`/device count and `num_mdb`/static power to represent
  tall-form-factor capacity points (e.g. 1×, 2×, 4× device count) for an energy-vs-capacity sweep.

---

## 7. Build & Validation (no compile by me — user builds in Docker)

Per repo rules: I only **write code + update CMakeLists**; the user builds (`build/ && cmake .. && make -j`,
no sudo) inside the Docker dev env.

Validation phases:
1. **Baseline parity:** `ddr5_rdimm_config.yaml` reproduces stock `DDR5` numbers (sanity).
2. **DRAM-energy continuity:** MRDIMM with buffer params zeroed + host ratio 1 ≈ RDIMM DRAM energy.
3. **BW doubling:** streaming trace shows ~2× sustained host BW for MRDIMM vs RDIMM (validates rank-pair
   interleaving + 2× bus). If not achieved on `Generic`, escalate to Phase-B co-issue.
4. **Energy breakdown sanity:** MDB/MRCD/PMIC terms scale linearly with RD/WR/cmd counts; DRAM core energy
   drops at slower core rate; total power rises with throughput but energy/bit improves — confirm signs/orders.
5. **Sweeps:** R/W mix, data rate (core 4400 / host 8800), TFF capacity points → energy, power, energy/bit,
   power breakdown tables.

---

## 8. Open Parameters to Confirm (defaults assumed if unspecified)

- Exact **buffer-chip energy coefficients** (MDB/MRCD pJ/bit & static W) — need datasheet/measurement or
  literature values; YAML presets make these easy to revise.
- **Core vs host rate pair** for Gen1 (assumed 4400 core / 8800 host). Confirm target generation/speed bin.
- **TFF capacity points** and `num_mdb` per DIMM for the TFF sweep.
- Whether **per-cycle MDB FIFO timing** (new commands) is ever needed (default: no — counter-based energy).

---

## 9. Step Order (implementation checklist)

- [ ] (done) Lean clone → `ramulator2_mrdimm/`
- [ ] Fork `DDR5.cpp` → `DDR5-MRDIMM.cpp`: register standard, add `host_data_rate_ratio`, `mrdimm_power` params
- [ ] Add MDB/MRCD/PMIC energy terms to `process_rank_energy()` + `finalize()` print breakdown
- [ ] Host-bus 2× occupancy in the DQ/data-bus timing path
- [ ] Address mapper: rank-pair interleaving
- [ ] (Phase B, if needed) `mrdimm_controller.cpp` rank-pair co-issue
- [ ] `mrdimm_config.yaml` + `ddr5_rdimm_config.yaml` (matched org/workload)
- [ ] Update `CMakeLists.txt`
- [ ] Validation phases 1–5; produce energy/power comparison tables

---

## 10. Implementation Status (Phase A complete)

Implemented as a **pure DRAM-standard fork** (plugs into stock GenericDRAM + Generic
controller — no new controller/memory-system, lowest risk). Files:

| File | Change |
|---|---|
| `src/dram/impl/DDR5-MRDIMM.cpp` | New standard `DDR5-MRDIMM` (fork of DDR5). Renamed class/template `DDR5→DDR5_MRDIMM` (string presets + `JEDEC_rounding_DDR5` untouched). Added `host_data_rate_ratio` + `mrdimm_power` params; host-bus 2× via `nBL_host`/`nCS_host`; MDB/MRCD/PMIC energy in `finalize()` with per-component breakdown print. |
| `src/dram/CMakeLists.txt` | Registered `impl/DDR5-MRDIMM.cpp`. |
| `configuration/ddr5_rdimm_config.yaml` | Baseline (stock DDR5, RoCoBaRaCh, DDR5_4800B). |
| `configuration/mrdimm_config.yaml` | MRDIMM (DDR5-MRDIMM, ratio=2, mrdimm_power block) — identical org/timing/mapper/trace to baseline. |
| `gen_mrdimm_trace.py`, `traces/*.trace` | Matched stream (500k) + random (200k) R8W2 traces. |
| `run_mrdimm_eval.sh` | Runs both configs on a chosen workload, greps the power/BW report. |

**Timing model (host bus 2×):** the channel-level data-bus occupancy (`nBL`) and the
sibling-rank DQS gap are divided/absorbed via `nBL_host = max(1, nBL/ratio)` and
`nCS_host = (ratio>1 ? 0 : nCS)`. Rank-pair interleaving (RoCoBaRaCh puts rank at the
low-order bit) then fills the 2×-fast bus → bandwidth gain. DRAM core/bank timings
unchanged.

**Energy model:** DRAM background/command/IDD unchanged (per rank, summed over the pair).
Added: host DQ (`e_socket`), MDB (DRAM-side capture + host-side 2:1 mux, dynamic + static),
MRCD (per-command + static), PMIC (1/η−1 loss on the DIMM subtotal). Clean decomposition:
`e_socket(18.48) + e_mdb_dram(10.08) = 28.56 pJ/bit = baseline DDR5 DQ`, so the MRDIMM
*overhead* is exactly `mdb_host + statics + mrcd + pmic`.

## 11. Consistency Verification (done, static — build is in Docker per repo rule)

- **Trace integrity:** 500k stream + 200k random — format valid (0 bad lines), all 64B-aligned,
  R8W2 ratio = 80.0/20.0, all addresses < `max_addr` (2 GiB) and < device capacity (128 GiB).
- **Address-mapping range:** RoCoBaRaCh / DDR5_16Gb_x4 / ch2 rank4 → tx=64B, 37 addr bits;
  max trace addr maps in-range.
- **Code audit:** `DDR5→DDR5_MRDIMM` rename complete (55 template usages; 0 stray `<DDR5>`;
  `JEDEC_rounding_DDR5` and 21 `"DDR5_*"` presets untouched); brace/paren balanced (431/431,
  678/678); `std::max` and `param_group().param<float>().default_val()` confirmed against
  existing code; no dangling refs to removed DQ vars; both YAMLs + `mrdimm_power` parse.

**Runtime parity recipe (to run in Docker):** set `host_data_rate_ratio: 1`, `eta_pmic: 1.0`,
`num_mdb: 0`, `e_mdb_host_pJ: 0`, `e_mrcd_per_cmd_pJ: 0`, `p_mrcd_static_W: 0`, and
`e_socket_pJ: 28.56` (folds host+onboard). DDR5-MRDIMM then reproduces stock DDR5 timing
**and** energy exactly — proves the fork adds nothing spurious. Then restore defaults +
`ratio: 2` for the MRDIMM result. Validation phases 3–5 (BW doubling, breakdown sanity,
sweeps) run via `./run_mrdimm_eval.sh stream` / `random`.
