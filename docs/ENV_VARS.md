# trace-model 环境变量

`build/simulator` 运行时读取的环境变量（2026-12-21 对着源码 `rg getenv` 核对，commit `8d9fbae`）。写法：`NAME=值 build/simulator prog.bin`。分三类：常用的运行与 RTL 对照变量（集中在 `include/env.h` 的 `sim_env()`，另有 DRAMsim3 的三个）、设计空间参数（不设 = 默认配置）、调试打印。参考核（function-model）自己的 `REF_*` 变量不在这里，见 function-model 的文档。

> **模型的默认配置就是 RTL 配置**：和 RTL 比周期不需要设任何环境变量。下面第二类参数只在 DSE / 预取 / 替换策略研究里用，默认值就是 RTL 配置；改了它们周期就不再对得上 RTL。

## 运行与 RTL 对照

| 变量 | 默认 | 作用 | 位置 |
|---|---|---|---|
| `SIM_MAX_CYCLES` | 内部上限 | 周期数到了就停（退出码 3） | `include/env.h` → `driver/main.cpp` |
| `FAST_WARMUP` | 关 | 设 `1`：检查点运行时用快速预热（同 `--fast-warmup`） | 同上 |
| `PMU` | 开 | `0` 关掉 PMU / TMA 统计；开着时结束时打印并写 `pmu_*.csv`（不改变周期） | `include/env.h` → `back-end/Pmu.cpp` |
| `PMU_OUT` | `pmu` | PMU 输出文件名前缀 | 同上 |
| `PMU_INTERVAL` | 0 | 每隔这么多周期记一行时间序列 | 同上 |
| `PMU_PCPROF` | 开 | 设 `0` 关掉按 PC 的统计 | 同上 |
| `PF_ENABLE` | 1 | 设 `0` 关掉全部硬件预取器（L1D Timely-Berti、L2 BOP/Bingo 与 L3 Stream；nopf 门禁 / RTL 的 nopf 表用） | `include/env.h` → `MemSubSystem/include/DataPrefetcher.h`、`AxiSubsystem.cpp` |
| `FPR` | 关 | 设 bin 周期数：打印 BPU 的对齐指纹（`FPR PT/UP bin= n= h=`），`rtl/scripts/align_check.py` 和 RTL 的同名输出比对 | `include/env.h` → `front-end/BPU/fpr.h` |
| `FPR_DUMP` | 关 | `<from>:<to>`：逐条打印这段周期里的 BPU 事件（`FPRRAW`）；也是 `ISSUE_TRACE` 的周期窗口 | 同上 |
| `TB_TRACE_COMMIT` | 关 | 每条提交打印 `[COMMIT] cyc pc inst rd v`；`rtl/scripts/first_diff.sh` 用它和 RTL 的 `SOC_TB_COMMIT` 找第一处分歧 | `include/env.h` → `bridge/trace_hook.cpp` |
| `LSU_PIPE_EVT` | 关 | 每拍打印 LSU 边界事件（`E t=..`），与 RTL tb 的 `SOC_TB_LSUEVT` 同格式，逐拍对齐 LSU 用 | `include/env.h` → `back-end/Lsu/LsuPipeRequests.cpp` |
| `LSU_PIPE_STQ` | 关 | `<idx>`：每行 `LSU_PIPE_EVT` 再带一个 STQ 项的状态 | 同上 |
| `DS3_OUT` | `ds3_out` | DRAMsim3 输出目录（并行运行时每个运行一个） | `axi-interconnect-kit/sim_ddr/include/SimDDR_DS3.h` |
| `DS3_CONFIG` | 编译期默认 `.ini` | DRAMsim3 配置文件路径覆盖（跨机静态二进制在集群运行时使用） | 同上 |
| `DS3_STATS` | 关 | 结束时把 DRAMsim3 统计写进 `DS3_OUT`（`dramsim3.json` / `.txt`） | 同上 |

## 设计空间参数（默认 = RTL 配置）

| 变量 | 默认 | 作用 | 位置 |
|---|---|---|---|
| `PF_KIND` | 4 | L1D 预取器：4 = Timely-Berti 硬件版（默认）；1 = Best-Offset（参数 `PF_BOP_*`）；2 / 3 = Berti 软件模型（3 带 h1）；0 = h1 | `MemSubSystem/include/DataPrefetcher.h` |
| `PF_BERTI_HWALLOC` | 2 | `PF_KIND=4` 时每次搜索分配的项数（最小 1） | 同上 |
| `PF_BERTI_DEG` / `_HI` / `_LO` / `_ALLOC` / `_HW` / `_HDEDUP` / `_LATEFIX` / `_FAR` / `_APPEND` / `_RAMP` / `_VA` / `_XLATE` / `_WALK` / `_XPORT` / `_RFILT` | 12 / 65 / 35 / 1 / 64 / 0 / 1 / 0 / 0 / 0 / 0 / 1 / 0 / 0 / 64 | 只对 `PF_KIND=2/3` 的 Berti 软件模型有效（EXP-043 / 048） | 同上 |
| `PF_BOP_ROUNDS` / `_SCORE_MAX` / `_BAD` / `_DEG` / `_RR_BITS` / `_MAXOFF` / `_NEG` | 100 / 31 / 1 / 1 / 8 / 63 / 0 | `PF_KIND=1` 的 Best-Offset 参数 | `MemSubSystem/include/Bop.h` |
| `ICACHE_REPL` | `srrip` | I-cache 替换：`srrip` / `rr` / `plru` | `front-end/icache/icache_module.cpp` |
| `TLB_REPL` | `rr` | TLB 替换：`rr` / `nru` / `plru`（两个 TLB） | `back-end/Lsu/TlbMmu.cpp` |
| `DSE_CONFIGS` | 关 | 配置列表文件：预热一次后 fork 出每个配置各跑一份（EXP-047） | `driver/DseFork.cpp` |
| `DSE_OUT` / `DSE_SETTLE` / `DSE_JOBS` / `DSE_FORK_AT` | — / 200000 / 0 / — | 输出目录 / fork 后的稳定周期 / 并行子进程数 / 测试用的 fork 时刻 | 同上 |

## 调试打印

| 变量 | 作用 | 位置 |
|---|---|---|
| `PF_STATS` | 结束时打印预取器（Berti）统计 | `MemSubSystem/include/DataPrefetcher.h` |
| `VIPT_DATA_CHECK` | 设 `1` 开启 VIPT 数据一致性检查器，退出时打印汇总 | `MemSubSystem/include/ViptDataChecker.h` |
| `VIPT_STATS` | 退出时打印 `[VIPT-ROUTE]` 与 `[VIPT-DCACHE]` 统计 | `MemSubSystem/MemRouteBlock.cpp`、`RealDcache.cpp` |
| `ROBTR=<lo>:<hi>` | 打印这段周期里 ROB 提交/flush 与 LSU 翻译的事件 | `back-end/Rob.cpp`、`back-end/Lsu/LsuPipeTranslate.cpp` |
| `ISSUE_TRACE` | 在 `FPR_DUMP` 窗口里打印每次发射和唤醒 | `back-end/Isu.cpp` |
| `MSD_TRACE` / `MSD_NOPREV` / `MSD_DBG_PC` | 访存推测值通路（MsData）调试 | `back-end/include/MsData.h`、`Exu/include/Fu.h`、`Rob.cpp`、`Lsu/LsuPipeWriteback.cpp` |
| `PARK_TRACE` | LSU 停放 / 重放调试 | `back-end/Lsu/LsuPipeRequests.cpp`、`LsuPipeWriteback.cpp` |
| `BRIDGE_CHECK` / `BRIDGE_TRACE` / `REWIND_TRACE` / `IRQ_TRACE` | trace bridge 自检与打印 | `bridge/TraceBridge.cpp`（`REWIND_TRACE` 也在 `back-end/Rob.cpp`） |
| `FMC_REG` | 打印参考核某个寄存器的提交值 | `bridge/trace_hook.cpp` |

## 已停用（未链接的旧 `AXI_LLC.cpp` 遗留变量）

EXP-076 起 `Makefile` 仅编译 `AXI_L2.cpp` 与 `AXI_L3.cpp`，**不再编译** `axi-interconnect-kit/axi_interconnect/AXI_LLC.cpp` 与 `AXI_Interconnect.cpp`。以下变量仍残留在该遗留源文件中，但在当前 `build/simulator` 里**不再生效**（已停用）：
- `LLC_BOP`（及其 7 个 `LLC_BOP_*` 参数）、`LLC_BINGO`、`LLC_BOP_RES`、`LLC_BOP_INF`、`LLC_PF_LOW`、`LLC_REPL`。

## 已删除（2026-12-01，EXP-076 三级全真 1RW Cache 层次 + L1D 8-bank 1RW + SWB）

EXP-076 开发与 386 点 DSE 期间加的全部存储层次与 L1D 实验开关，已固化为默认配置（与 RTL 逐拍一致）并删除非默认分支：
- `CACHE_HIER`（固定三级：1 MiB 4-bank 1RW 私有 L2 + 16 MiB 4-slice 1RW SRRIP NINE 共享 L3）、`PTW_L2`（固定开：L1D 仅查找探测 + 缺失经 `MASTER_PTW_R=2` 直连 L2）。
- L1D：`DCACHE_BANKS`（固定 8）、`DCACHE_1RW`（固定 1）、`DCACHE_WORD_BANK`（固定 1：按 `addr[5:3]` 64-bit 字交错）、`DCACHE_SWB`（固定 8 项 Load 优先写合并缓冲）。
- L2 / L3：`L2_SIZE_KB`、`L2_WAYS`、`L2_BANKS`、`L2_TAG_LAT`、`L2_DATA_LAT`、`L2_MSHR`、`L2_VQD`、`L2_BOP`、`L2_BINGO`、`L2_REPL`、`L2_1RW`、`L3_SIZE_KB`、`L3_WAYS`、`L3_SLICES`、`L3_TAG_LAT`、`L3_DATA_LAT`、`L3_EXTRA_LAT`、`L3_MSHR`、`L3_VQD`、`L3_VICTIM`、`L3_REPL`、`L3_PF`、`L3_1RW`、`L2_L3_STATS`、`L2_L3_DEBUG_CYCLE`（均固化为 RTL 定型参数；`PF_ENABLE=0` 仍可统一关闭 L1D/L2/L3 预取器）。

## 已删除（2026-11-28，exp/fe-2ahead）

fe-2ahead 开发期间加的 20 个前端开关，固定为 RTL 配置，非默认分支删除（第二套预测器 aftb / atage / S2 ExBlockTage / S2 ITT、2-block ahead A、`ovr_pend` 慢覆盖、S3 级、`FE_TRAIN_LAT` 0/2、ICache 单级）；77 个 RTL 门禁程序和 62 + 68 门禁周期与删除前逐个相同：
- `FE_PRED_ARCH`（2）、`FE_AH_MODE`（3）、`FE_SINGLE_PRED`（0）、`FE_BPU_S3`（0）、`FE_FAST_OVR`（1）、`FE_TRAIN_LAT`（1）、`FE_S2_SUP_TAGE`（0）、`FE_AH_EX_TAGE`（0，`FE_PRED_ARCH=2` 时本来就用 ExBlockTage）、`FE_AH_WAYS`（2）、`FE_ATAGE_N`（`EX_TAGE_N`）、`FE_AH_CUR_TAG`（1）、`FE_AH_SEC_TAG`（1）、`FE_AH_SELF0`（1）、`FE_ITT_CFG`（1：4 表 × 512）、`FE_UFTB_N`（256）、`FE_UFTB_FAST_FILL`（1）、`FE_NO_WRB`（0）、`FE_AFTB_N` / `FE_AFTB_W`（aftb 删除）、`FE_ICACHE_PIPE`（1：F0 → F1 两级）。
- FastWarm 的块切分原来用 S2 ExBlockTage 的预测（单套设计里从不训练，恒为不跳），改成直接不按预测切分，预热结果不变。

## 已删除（2026-11-21，EXP-051 里程碑 B 合入）

- `FE_PAIR`、`FE_IPF`、`FE_IPF_LAT`（连同 `FrontIpf` / `PendingIpf`）：2-taken 双块融合与实 AXI/LLC/DRAM S2 确认 2-slot FDIP 成为唯一默认实现，旧模型专用实验开关及理想预取代码已删除（完整 DSE 开关保留在 `exp/fe-2fetch-2taken` 分支）。EXP-070（同页 2-Fetch）起 BPU 不再产生 2-taken 双块，残留的双块代码（`FetchPair`、FTQ `pair`/`is_pair`、A/B 回退 mux、多段 predecode 检查、第二个 RAS 操作 / `nb_base`）已于 2026-11-29 删除。

## 已删除（2026-11-16，exp/tm-simplify）

全部冻结为当时的默认值，非默认分支删除（git 历史里有）：
- BPU：`BPU_S0_ENTRIES` / `BPU_S0_WAYS` / `BPU_MAIN_LAT` / `BPU_UPDQ` / `BPU_UPD_PORTS`、`BPO_BANKBLK` / `BPO_L1_ENTRIES` / `BPO_L1_WAYS` / `BPO_UB_TAG` / `BPO_LOOP`（loop 出口预测器删除）/ `BPO_TQ` / `BPO_HSYM`、`BPA_HLEN` / `BPA_ITTH` / `BPA_ITTN`、`FE_RFAST`（15）/ `FE_BFAST`（0，连同 config.h 的 `CFG_FE_*`）；调试打印 `BPU_OVR_DBG` / `BPU_OVR_DBG2`、`FE_TRACE`（对齐指纹 `FPR` / `FPR_DUMP` 曾误删，已恢复；同样恢复了 RTL 对齐用的 `TB_TRACE_COMMIT`、`LSU_PIPE_EVT`）。
- LSU：`LSU_MEMSPEC`（1）、`LSU_MS_DATA`（7，含自检位 8）连同 `CFG_LSU_MEMSPEC` / `CFG_LSU_MS_DATA`；统计 `LSU_PIPE_STATS`（含 `[MS_PENALTY]` / `[MS_DATA]`）；调试 `LSU_PIPE_DUMP` / `LSU_PIPE_WBTRACE` / `LSU_MS_TRACE` / `LSU_MS_DTRACE`。
- 桥接：`TB_CHECK`（逐条值比较）、`TB_TRACE_PATCH` / `TB_TRACE_TRAP` / `TB_SAMPLE_PC` / `TB_PCTRACE`、阳性 / 阴性对照 `TB_PERTURB_BR` / `TB_PERTURB_ADDR` / `TB_NEG_NO_REWIND` / `TB_NEG_NO_MEMWRITE` / `TB_NEG_NO_TRAP_STATE`。
- 其它：`ME_CHECK`、`RVC_ILL_DBG`、`FE_COMMIT_TRACE`、`FP_WB_PORTS`（2）、`TB_TIMER_DBG`、`DS3_EXTRA_NS` / `CPU_FREQ_MHZ`（运行时覆盖；编译期 `gmake CPU_FREQ_MHZ=` 仍在）。（这里原来还列了 `LSU_PIPE_STQ`、`PF_STATS`、`DS3_CONFIG`、`DS3_STATS`，它们后来又加回来了，见上表。）
- 编译期变体：`FP=0`（F/D 永远开）、`CFG_ROB_COMPACT=0`（行 ROB）、`CFG_MOVE_ELIM=0`、Makefile 的 `DS3=0`（固定延迟 SimDDR）、LLC 关闭模式。

## 已删除（2026-11-15）

`TB_POISON`（P2 时用来证明时序不读模型自算的值，值通路早已删除）；`TB_NO_INJECT`（关掉事实注入，P3 之后无法运行）；命令行 `--no-diff`（提交时 difftest 已不存在）；`LSU_PIPE`（旧 LSU 删除，只剩分级 LSU）；`TB_RESYNC_REF`（从第二个参考核重同步，第二个核已删除）；LSU 的消融开关 `LSU_PIPE_RPRIO` / `WB_RESERVE` / `LSU_PIPE_RP` / `LSU_PIPE_BOUNCE` / `LSU_PIPE_GATE` / `LSU_PIPE_RBLK` / `LSU_MDP_BITS` / `LSU_MDP_CLR` / `LSU_MDP_MODE` / `LSU_MDP_HW` / `LSU_MS_SLOTS` / `LSU_MDP_NTR` / `LSU_MDP_THR` / `LSU_MDP_DEC` / `LSU_PIPE_CUT` / `LSU_PIPE_L2` / `LSU_PIPE_DRAIN` / `LSU_PIPE_DCAND` / `LSU_PIPE_MERGE` / `LSU_PIPE_MADJ` / `LSU_PIPE_MSPEC` / `LSU_PIPE_WBUF` / `LSU_PIPE_WBINS` / `LSU_PIPE_WBSCAN` / `LSU_PIPE_WBMAX` / `LSU_PIPE_MGRAN`（冻结为默认值，非默认分支删除）；AXI 互连的 `AXI_SUBMODULE_MODE` / `AXI_SUBMODULE_OFFSET`（LLC 运行时模式 0 / 2 和映射窗口删除，固定为模式 1）；命令行 `--mode fast` / `--mode ref` / `-f` / `--flash-image` / `--sdcard-image` / `--direct-opensbi`（没有脚本使用）；影子构建的 `ISU_SHADOW_DIRECTED`、`DIS_SHADOW_DIRECTED`、`ROB_SHADOW_DIRECTED`、`LSU_SHADOW_DIRECTED`（`tests/*_ref` 和 `<MOD>_SHADOW` 构建一起删除）。

## 已删除（2026-11-12）

没人用的临时调试开关：`CKPT_TRACE_PC`（EXP-011 窗口位置检查，已完成）、`TB_DEBUG_DDR`、`TB_DEBUG_FLUSH`、`TB_DEBUG_PATCH`（P1 桥接调试打印）、`LSU_PIPE_RPREG`（变量只被设置、从不读取）、`FE_IPF_MAX`（改成常量 4）。`include/config.h` 里 `ROB_COMPACT` 注释提到的同名环境变量源码里并不存在，已改正。
