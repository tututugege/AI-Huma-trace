# Front-end Comb/Seq 书写规范（历史归档摘要）

> **Historical (structure before 2026-11-16).** 本文原为 630 行的早期 BSD 训练规范，已于 2026-12-21 按 `trace-model @ 8d9fbae` 精简归档。
> **现行前端结构与模块契约规范**以 [../docs/SCHEDULING.md](../docs/SCHEDULING.md) 和 [../docs/STYLE.md](../docs/STYLE.md) 为准。

## 1. 现行结构对照（2026-12-21）

| 旧规范概念 | 现行代码 / 状态 |
|---|---|
| `FrontTop` 三段式 `seq_read -> comb -> seq_write` | `FrontCore`（`front-end/front_core.h`）：`read_q` → 由 `scripts/comb/gen_top_order.py` 自动生成的 9 个 `CONTRACT` comb 阶段（`front-end/front_top.cpp`）→ `seq()` |
| `wireX_t` / `wire_for_bits_t<N>`（`wire_types.h`） | `trace-model` 主规范已改为 `wire<N>` / `reg<N>`（`base_types.h`）；`front-end/wire_types.h` 仅作历史类型兼容头保留 |
| `*_comb` / `*_comb_calc` / `*_seq_read` / `*_seq_write` | 现行模块统一使用 `comb_<what>()` + `seq()` + `CONTRACT` 声明（`ctrl.control`、`bpu_pipe.comb_front`、`ctrl.enables`、`inst_port.comb_read`、`icache.comb_fetch`、`inst_port.comb_write`、`checker.comb`、`icache.comb_invalidate`、`ctrl.finish`） |
| `TRAINING_FUNCTION_LIST.md` | 已于 2026-11-15 删除（仅见 git 历史） |
| `Falcon` 性能统计豁免 | `falcon_*` 代码已从 `front-end/` 删除，统计统一归口 `back-end/Pmu*.cpp`（`PMU=1`） |
| `ICacheTop`（`read_ready`/`comb_calc`/`invalidate_step`） | 现为 `front-end/icache/icache_top.h`（`comb_fetch()`、`comb_invalidate()`、`seq()`），对应 `rtl/rtl/frontend/icache/` |
| 4 个 FIFO（`fetch_address_FIFO`、`instruction_FIFO`、`PTAB`、`front2back_FIFO`） | 现仅保留 `FrontFifo<InstFifo>`（16 项，`front-end/fifo/front_fifo.h` ↔ `rtl/rtl/frontend/inst_fifo.sv`）；`PTAB` 并入 `BpuPipe`（`PQ=64`），`FTQ` 为 `FtqIbuf`（`FTQ_SIZE=64`） |
| `ENABLE_2AHEAD`（旧称“永久关闭”） | 已替换为单套 3-block ahead + 统一 S3 迟覆盖 BPU（`front-end/BPU/BPU_pipe.h`、`BpuFtb.h`、`BpuExTage.h`、`BpuBackTage.h`、`BpuSc.h`、`BpuLoopHw.h` ↔ `rtl/rtl/frontend/bpu/`） |

## 2. 仍保留的核心原则（已并入 `docs/STYLE.md` 与 `docs/SCHEDULING.md`）

1. **纯组合阶段边界**：每个 `comb_<what>()` 只读输入端口与寄存器快照 `q_`，写自己的 `out.*` 与命名线信号；禁止隐式读可变全局/静态状态。
2. **显式读表与时序更新分离**：SRAM / 队列 / 预测器数组只在 `seq()`（时钟沿）更新，禁止在 `seq()` 中重做组合策略。
3. **位宽与零 `memset`**：信号/寄存器使用 `wire<N>` / `reg<N>` 表达逻辑位宽；结构体清零用 `{}` 而非 `memset`；每拍默认值只清 `valid` / 使能位。
4. **调度与契约检查**：修改 `front-end/` 模块端口或阶段后，必须通过 `python3 scripts/comb/comb_graph.py --check`（当前 22 模块 43 阶段，0 mismatch / 0 hazard）。

## 3. 历史全文位置

如需查阅原始 BSD 训练手册（`*_comb` / `*_comb_calc` 二参签名、位宽统计口径、反例列表与 `Falcon` 豁免细则），请查看 git 历史（`git show HEAD:front-end/FRONTEND_COMB_SEQ_WRITING_STANDARD.md` 或 `trace-model` commit `8d9fbae` 之前版本）。
