# AI-Huma / trace-model:项目记录

AI-Huma 是整个项目(AI 与人协作;也是对 Rem 魔法的致意),由三部分组成:
- `function-model`(`~/work/AI-Huma/function-model`):功能级 RISC-V core(rv64;rv32 只在分支 `rv32-legacy`;`XLEN` 是编译期参数,默认 64);
  编成 `librefcpu.a`。这里通过符号链接 `function-model/` -> `../function-model`(AI-Huma 布局中的同级仓库)使用。
- `trace-model`(本仓库):项目的时序模型与探索平台,事实(fact)由 function model 提供。
- `rtl`(`~/work/AI-Huma/rtl`):SystemVerilog 实现;其配置包由本仓库的 `include/config.h` 生成(`rtl/scripts/gen_cfg.sh`),
  合入 main 时 RTL 必须逐程序对上本模型的周期数。
全项目规则(分支、合并流程、记录、TODO)在 AI-Huma 仓库:`docs/WORKFLOW.md`、`docs/GUIDE.md`;
每次合并的性能/验证表是那边的 `docs/MAIN_RECORDS.md`。本仓库入口:[../README.md](../README.md);
全部运行期环境变量:[ENV_VARS.md](ENV_VARS.md)。

两个阶段。(1) 基础阶段,2026-11-04 完成:从 tututugege/simulator(RTL 风格、execution-driven、cycle-accurate 的 OoO RISC-V)蒸馏出 trace-driven 时序模型,
与原模型周期完全一致,代码量约一半且更快(计划与步骤记录在 d67b8f5 之前的 git 历史里)。(2) 此后是我们自己的优化:架构改动先在这里探索
(探索记录 EXP-xxx 在 AI-Huma 仓库的 `docs/EXPLORATION.md`),合入后再搬到 RTL。
正确性:function model 是 trace bridge 的核心并提供每一个值(fact);运行必须跑到程序结尾("Success")。没有提交级 difftest,也只有一个 function-model core。Gate:周期数等于 `results/baseline/baseline.csv`,
只有合入 main 的有意配置变更才会改它(其余任何改动都必须保持周期数不变)。

## 架构概述
模型不再计算值(ALU/MUL/DIV/FP、PRF、L1D 数据、LLC 数据表都已删除)。分支方向/目标、地址、store 数据和 CSR 写数据来自 trace bridge(`bridge/TraceBridge.*`)提供的 fact;
bridge 背后是跟随模型 dispatch 流(含错误路径)的功能 core(librefcpu,function-model)。功能内存在 ROB commit 时按 fact 写入;
指令/PTE/LLC 读数据来自 pmem。

当前微架构(`include/config.h`、`front-end/BPU/*.h` 与 `AxiSubsystem.cpp` 的默认值;RTL 包取相同的值;2026-12-21 对着 `trace-model @ 8d9fbae` 代码核对):
- 前端(`front-end/`):16 槽(32 B,`RVC=1`)按块取指,同页跨行时第二行由 I-cache B 口同拍读出(同页 2-Fetch,EXP-070;EXP-051 的 2-taken 双块融合残留已于 2026-11-29 删除);**单套 3-block ahead + 统一 S3 迟覆盖 BPU**(`front-end/BPU/BpuFtb.h` / `BPU_pipe.h` / `BpuExTage.h` / `BpuBackTage.h` / `BpuSc.h` / `BpuLoopHw.h`,RTL 描述 `rtl/docs/modules/bpu.md`):
  S0 Smart-uFTB 256 项(`BPU_FTB0_SETS=32 × BPU_FTB0_WAYS=8`,Compact 2-Slot FF)→ S1 主 FTB 8192 项(`BPU_FTB1_SETS=2048 × BPU_FTB1_WAYS=4`,4-bank 1RW,配 `BPU_FAR_HI_N=16` 高位表)→ S2 选择与快速覆盖(`MAIN_LAT=2`)→ S3 纯 FF 迟覆盖(`BackTAGE` 4 表 `512×2w`, `L={80,180,360,700}`;紧凑 `SC` 5-bit 计数器、`64×10b` BLKLHT、`RMW_Q=4`;`LoopPredHw` `16×4` + 16 项 CAM overlay);
  Ahead 侧含 `AFTB-4K`(`BPU_AFTB_SETS=512 × BPU_AFTB_WAYS=8`,1-bank 1RW,`WRBUF=4`,`WRB_N=8`)、2 路 6 表 Ahead ExBlockTage(`EX_TN=6`、`EX_TAGE_N=4096`)与 4 表 × 512 Ahead ITT(`FTB_ITT_N=512`);统一全局历史环 `BPU_HR_BITS=1024` 位,`FTB_BRQ_N=4`、`FTB_REC_N=512`、PTAB 检查点 `PQ=64`。
  FTQ 64 项(`FTQ_SIZE`)、指令 FIFO 16 项(`INSTRUCTION_FIFO_SIZE`)、pre-IDU buffer 64(`CFG_IBUF_SIZE`)、`DISBUF_SIZE=16`。
  64 KiB 4 路 I-cache(`ICACHE_SET_NUM=256 × ICACHE_WAY_NUM=4 × 64 B` 行,F0 → F1 两级,SRRIP 替换)配实 AXI 的 S2 确认 FDIP 指令预取。
- 后端(`back-end/`):8 宽 decode / rename / dispatch / commit,move elimination(见下),`CFG_PRF_NUM=256`、`CFG_FPRF_NUM=96`、`CFG_ROB_NUM=256`(compact ROB,EXP-028,唯一实现)、`CFG_MAX_BR_NUM=32`、稀疏 rename checkpoint `CFG_REN_CKPT_NUM=4`(间隔 `CFG_REN_CKPT_INTERVAL=32`)。
  发射队列(共 7 个,`IQ_NUM=7`,统一 4 入队口):两个 INT+BR 队列各 32 项(`IQ_INT_SIZE=32`、`IQ_INT_ENQ_WIDTH=4`;IQ_INT 服务口 0、1、4,IQ_INT1 服务口 2、3、5;Port 4/5 兼做 BRU + PC-ALU,EXP-092 删除 64 项独立 `IQ_BR`),
  拆分的访存队列共 64 项(`IQ_LD0`/`IQ_LD1` 各 20 项 + `IQ_STA` 24 项,`IQ_LD_SIZE=20`/`IQ_STA_SIZE=24`,`IQ_LD_ENQ_WIDTH=4`/`IQ_STA_ENQ_WIDTH=4`,总 load 派发 `IQ_MEM_ENQ_WIDTH=6`,EXP-097),STD 24 项(`CFG_STD_IQ_SIZE=24`,入队 4),FP 32 项(`CFG_FP_IQ_SIZE=32`,入队 4)。
- 发射口(共 `ISSUE_WIDTH=16`):6 个整数口(Port 0: ALU+MUL+CSR,Port 1: ALU+DIV,Port 2: ALU+MUL+I2F,Port 3: ALU+I2F,Port 4/5: ALU+BRU+PC-ALU 共享 2 个 FTQ PC 读口),`CFG_LD_PORTS=4`,`CFG_STA_PORTS=3`(其中 `CFG_LSU_AGU_SHARED=2` 个 AGU 与 load 口共用),`CFG_STD_PORTS=2`,3 个 FP 口(FMA+MISC、FMA+MISC、FDIV+MISC);整数 PRF 采用 RR 级 `4-Bank × 4R/bank`(`PRF_BANK_NUM=4, PRF_BANK_RD_PORTS=4`,共 16 个 `64:1` Bank 读口,Wave 4E Rec-F)。
  乘法器 `CONFIG_MUL_LATENCY=3` 周期;除法器 `CONFIG_DIV_LATENCY=33`(Radix-4 2 bits/cycle 提前结束,3..33 周期;`div_latency(word)=17`)。
- LSU(`back-end/Lsu/`,分级 load/store 流水,唯一的 LSU):64 项 `ldmeta`(`CFG_LDQ_SIZE=64`)+ 24 项物理 `ReplayQueue`(`CFG_LSU_RQ_SIZE=24`)+ 64 项纯侧挂 `RawQueue`(`CFG_LSU_RAWQ_SIZE=64`)/ 64 项 STQ(`CONFIG_STQ_SIZE=64`);访存依赖推测(值通路 MsData,512 项 LSU Store Sets `LSU_MDP_BITS=9`/`LSU_MDP_SSID_BITS=5`/`LSU_MDP_CONF_BITS=4`,无周期清表,EXP-077/091),
  4 个 replay 寄存器(`CFG_LSU_PIPE_RP=4`),已提交 store 经 4×64B `Micro-WCB` 排空(`LSU_WCB_ENTRIES=4`,`LSU_WCB_ENQ_W=4`,EXP-105)。
- TLB/MMU:`ITLB_ENTRIES=64`、`DTLB_ENTRIES=64`(`DTLB_WALK_SLOTS=4`)、统一 `L2TLB_ENTRIES=2048`(`4w`,8 项 superpage `L2TLB_SP_ENTRIES=8`,32 项 `L2TLB_PWC_ENTRIES=32`)。
- 存储系统(`MemSubSystem/`、`axi-interconnect-kit/`):64 KiB 4 路 L1D(64 B 行,`DCACHE_BANK_NUM=16` 字交错真 1RW,`DCACHE_STORE_PORTS=1`,`DCACHE_SWB_ENTRIES=4`,`CFG_DCACHE_MSHR=16`,`DCACHE_WB_ENTRIES=8`,EXP-076/105)配 L1D 预取器 Timely-Berti 硬件版(`PF_KIND=4`,`PF_ENABLE=1`);PTW 仅查 L1D 一致性探测(不污染 L1D),缺失经专用 `MASTER_PTW_R=2` 直连私有 L2;
  **三级全真 1RW Cache 层次(EXP-076,`Makefile` 编译 `AXI_L2.cpp`/`AXI_L3.cpp`,旧 `AXI_LLC.cpp`/`AXI_Interconnect.cpp` 已不再链接)**:私有 L2 `AXI_L2`(1 MiB 8 路 4-bank 1RW,`tag=2`/`data=3`,NINE,SRRIP,每 bank 6 MSHR + 4 VQD,预留 PTW 1 / PF 1,`pf_max_inflight=4`,内置 BOP+Bingo)→ 共享 L3 `AXI_L3`(16 MiB 16 路 4-slice 1RW,XOR slice 哈希,`tag=3`/`data=5`,`resp_extra_lat=0`,NINE,SRRIP,每 slice 8 MSHR + 8 VQD,内置 32 项双向 Stream 预取器 `pf_degree=4, pf_max_dist=16`);
  之后是 DRAMsim3 DDR4-3200(EXP-006)外加 32 ns 固定非核延迟(`CONFIG_DDR_{SOC,CDC,CTL,PHY}_LATENCY_NS` 6 + 6 + 8 + 12),核频 `CONFIG_CPU_FREQ_MHZ=2000`,
  无 AXI 子系统分频。可缓存区:0x40000000-0x4fffffff 与 0x80000000-0xffffffff,其余都是 MMIO。
- PMU / TMA(`back-end/Pmu*.cpp`,`PMU=1`,EXP-013;AI-Huma 仓库的 `docs/PMU.md`)。

## 配置开关(include/config.h)
尺寸是 `CFG_*` 宏,可用 `-D` 覆盖(`gmake EXTRA_CXXFLAGS="-D..." BUILD_DIR=build_area/<name>`);RTL 包生成器
(`rtl/scripts/gen_cfg.sh`)用相同的默认值并接受相同的覆盖。`CFG_*` 宏没有运行期覆盖;运行期变量(预取器、替换策略、DSE)见 [ENV_VARS.md](ENV_VARS.md)。`XLEN` 由 Makefile 设置(默认 64,`!=64` 触发 `#error`)并导出为 `XLEN_BITS`。
不带 `CFG_` 前缀的 `constexpr`(如 `IQ_INT_SIZE`、`IQ_MEM_ENQ_WIDTH`、`BPU_*`)是固定值,要改得改代码。
- 宽度与窗口:`CFG_BACKEND_FETCH_WIDTH`(= `FETCH_WIDTH`)、`CFG_MAX_BR_NUM`(32)、`CFG_ROB_NUM`(256)、`CFG_PRF_NUM`(256)、`CFG_FPRF_NUM`(96)、`CFG_IBUF_SIZE`(64)、`DISBUF_SIZE`(16)、`CFG_REN_CKPT_NUM`(4)/`CFG_REN_CKPT_INTERVAL`(32);
- ROB 组织:compact ROB(EXP-028):在 8 bank × 32 行上顺序分配,从队头起最长的已完成前缀可提交(最多 8 条),并受已寄存的 BPU commit credit 限制;flush、fence、WFI 和中断在队头单独提交;
- 发射队列:`IQ_LD0/1` 各 20、`IQ_STA` 24（`IQ_MEM_SIZE=64` 固定拆分为 2×20+24）、`CFG_STD_IQ_SIZE` 24、`CFG_FP_IQ_SIZE` 32;统一 4 入队口（`IQ_LD_ENQ_WIDTH`/`IQ_STA_ENQ_WIDTH`/`CFG_STD_IQ_ENQ_WIDTH`/`CFG_FP_IQ_ENQ_WIDTH` 均为 4,`IQ_BR` 已于 EXP-092 删除并入 `IQ_INT`/`IQ_INT1`）;
- 发射口:`CFG_LD_PORTS` 4、`CFG_STA_PORTS` 3、`CFG_STD_PORTS` 2、`CFG_PLAIN_ALU_PORTS` 2(Port 4/5 复用 BRU)、`CFG_LSU_AGU_SHARED` 2,INT PRF `PRF_BANK_NUM` 4 × `PRF_BANK_RD_PORTS` 4;
- 队列:`CFG_LDQ_SIZE` 64(`ldmeta`)、`CFG_LSU_RQ_SIZE` 24(`ReplayQueue`)、`CFG_LSU_RAWQ_SIZE` 64(`RawQueue`)、`CONFIG_STQ_SIZE` 64;D-cache `CFG_DCACHE_MSHR` 16、`DCACHE_WB_ENTRIES` 8、`DCACHE_STORE_PORTS` 1、`DCACHE_SWB_ENTRIES` 4;
- move elimination:总是开,没有引用计数上界(见下);
- LSU:`LSU_MDP_BITS` 9、`LSU_MDP_SSID_BITS` 5、`LSU_MDP_CONF_BITS` 4、`LSU_WCB_ENTRIES` 4、`LSU_WCB_ENQ_W` 4、`CFG_LSU_PIPE_RP` 4;
- 存储:`CONFIG_CPU_FREQ_MHZ` 2000(`gmake CPU_FREQ_MHZ=...`)、`CONFIG_AXI_LLC_*`(compat 头保留,`AXI_L2`/`AXI_L3` 实际配置在 `AxiSubsystem.cpp`)、`CONFIG_DDR_*_LATENCY_NS`(合计 32 ns 固定非核延迟)。

## 来源与历史
- 从 tututugege/simulator 的 2f31e8d 分叉(`baseline.lock`)。这里的 `main` 就是原来的 `trace-distill` 分支。
- `axi-interconnect-kit/`(来自 dyh1807/axi-interconnect-kit,本地提交到 382cb6f)以普通目录方式 vendored。`function-model/` 是指向 `../function-model` 的符号链接
  (与本仓库同级检出的 function-model 仓库;2026-11-04 之前它是 git submodule)。
- 合并前的 patch-queue 仓库(补丁 0001..0061、步骤文档)是 `../tututugege-trace`(如果存在);其文档在 d67b8f5 之前的 git 历史里,
  其测试/脚本在 `tests/` 和 `scripts/`。
- 原始模型保留为基线可执行文件(`~/work/llm4trace/third_party/tututugege/baseline-sim/src`,2f31e8d + 精确的 kit 补丁);
  2026-11-04 原模型的周期数已不再是目标(每次合入 main 的配置变更都会重新生成基线,见 `docs/MAIN_RECORDS.md`)。

## rv64(EXP-029,2026-11-12 合入)
`XLEN` 是 function-model、trace-model 和 RTL 包共同的编译期参数(`XLEN_BITS`;现在默认 64)。
`XLEN=64` 覆盖 rv64imab:寄存器宽度的 PC 与地址、Sv39 页表遍历 / TLB、64 位 CSR、8 字节访存、OP-IMM-32 / OP-32,乘法器 3 周期(当时除法器 32 周期,现为 Radix-4 提前结束、`div_latency(word)=17` / `DIV_MAX_LATENCY=33`);
`addiw rd, rs, 0` 不是 move(不做消除)。构建:见 [../README.md](../README.md)。通过 RTL gate 验证(cpu-tests、Linux 到 `rv64 login:`;`docs/MAIN_RECORDS.md`,2026-11-12)。
未做:SPEC rv64 流程。FastWarm 重放的 TLB 只支持 Sv39(不再有 Sv32);重放期间参考核打开设备和中断投递并推进 mtime(否则内核收不到时钟中断,重放出的是另一条指令流,预热结果完全不对)。验证(2026-11-19,同一二进制):本地 rv64 Linux 检查点 +0.7% 到 +6.1%;eda 上 SPEC06 rv64gc 的 bzip2 / gcc / mcf / hmmer 各 2 个点,fast-warmup 与精确预热(10M 详细预热)的周期差在 -1.1% 到 +0.5%。

## Gate(每次改动后运行)
所有脚本都以仓库根作为 `<simulator-repo>`,例如 `scripts/run_gate.sh build/simulator results/gate`。
1. `gmake LDFLAGS="-lz" -j4`(macOS 没有 -lstdc++fs,所以要覆盖 `LDFLAGS`)。DRAMsim3 默认开启(EXP-006):它是固定版本的 git submodule `third_party/DRAMsim3`(克隆后执行 `git submodule update --init third_party/DRAMsim3`),由 Makefile 编进 `build_dramsim3/libdramsim3.a`(`gmake dramsim3`;不用 cmake,没有动态库)。核频:`gmake CPU_FREQ_MHZ=...`(默认 2000,只在编译期)。改过编译选项后用干净的 `BUILD_DIR`。
1b. function-model 由 Makefile 按固定版本 `FM_REV` 自动构建(见 [../README.md](../README.md) 构建一节),需要 function-model 仓库与本仓库同级。
2. `scripts/build_tests.sh . build/tests`,再加 `scripts/build_tests.sh . build/tests memory-stress-small smc-addi smc-div pf-stress`
   (Homebrew LLVM,riscv64;额外程序默认不构建)。
3. `scripts/run_gate.sh build/simulator results/gate`:62 个测试(cpu-tests 与 `tests/extra` 的额外程序;`memory-stress`、`load-store` 和 `smc-*` 被脚本排除,见其 `grep -v`),通过 = 周期数等于 `results/baseline/baseline.csv`
   (2026-11-19 以新默认配置(= RTL 配置:两个 INT 队列、合并访存队列、`FLUSH_REG` 等 13 个 `CFG_*` 默认值,EXP-044)重新生成,62 个程序周期都变了,几何平均 +1.96%;更早:2026-11-11 以 compact ROB(EXP-028)为默认,2026-11-09 带 write buffer(EXP-024);`baseline_nopf.csv` 是同一基线的关预取版本:`PF_ENABLE=0` 可复现,2026-11-19 同时重新生成)。
   全部以 difftest Success 结束。关预取版:`PF_ENABLE=0 BASELINE=results/baseline/baseline_nopf.csv bash scripts/run_gate.sh ...`。2026-11-28(exp/fe-2ahead)删 20 个 `FE_*` 开关时三张基线以新默认配置重写。默认配置即等于 RTL 配置,与 RTL 比周期无需任何环境变量。
   Linux 上复现 2026-11-28 的周期基线时，测试镜像使用 Clang 和 LLD 23.1.6。运行上述构建脚本前将 `LLVM` 指向含 `clang`、`llvm-objcopy` 的目录，并将 `LLD` 设为对应 `ld.lld` 的绝对路径。普通组 `add.bin` 的 SHA-256 为 `7f968aaab97a791b67c27a50d55e38ebd8cf86fcb5d184c8e6d36040cb579e21`（1850 拍），RVC 组为 `def7f46cb1015779a8100e18077684edb6e940cd41bdf6583fb5318c1915f4ea`（1770 拍）。Ubuntu Clang 18.1.3 生成的指令流不同，直接比较同名测试的周期会误报。
   **旧设计回归**(旧 LSU + 旧 BPU):两者都已删除(BPU_PIPE 0..2 在 exp/rvc-carry,旧 LSU / `LSU_PIPE=0` 与 `legacy_lsu_baseline*.csv` 于 2026-11-15 删除);要用请查历史。
4. 大程序(源码和二进制在 `AI-Huma/rtl/programs/big`;clang + 桩 libc 头文件;缩短版构建自 2026-11-04 起固定为标准)。**当前默认值(2026-12-21,`trace-model @ 8d9fbae` 合入 Wave 4E IPC Recovery `7c071c9` + `exp/tm-speedup` `f4744db`;`docs/MAIN_RECORDS.md`):**
   dhrystone 64 次 77,530 (IPC 3.332);coremark 2 次迭代 212,283 (IPC 2.977);memory-stress-small 241,986 (IPC 4.334)。
   上一版 Wave 3/3E + EXP-109 + Zicond(2026-12-19,trace-model `40c768d`):dhrystone 78,100 (3.308);coremark 209,788 (3.012);memory-stress-small 242,470 (4.325);EXP-104/105 Smart-uFTB + Micro-WCB(2026-12-18,trace-model `eeee561`):dhrystone 77,814 (3.320);coremark 212,495 (2.974);memory-stress-small 242,070 (4.332);EXP-103 Timely-Berti(2026-12-18,trace-model `d21963c`):dhrystone 76,627 (3.372);coremark 214,139 (2.951);memory-stress-small 228,723 (4.585);EXP-102 BPU Ahead-FTB(2026-12-18,trace-model `8f12097`):dhrystone 76,627 (3.372);coremark 214,139 (2.951);memory-stress-small 229,854 (4.562);EXP-101 均衡 4 级 BPU(2026-12-17,trace-model `5f493be`):dhrystone 78,748 (3.281);coremark 217,710 (2.903);memory-stress-small 229,854 (4.562);Wave 2(2026-12-17,trace-model `5ee8e17`):dhrystone 80,938 (3.192);coremark 243,530 (2.595);memory-stress-small 229,673 (4.566);Wave 1B+ISU(2026-12-16,trace-model `a7ee730`):dhrystone 81,842 (3.157);coremark 237,741 (2.658);memory-stress-small 229,673 (4.566);priv-spec / VIPT L1D(2026-12-15,trace-model `bb035c7`/`b3e7e15`):dhrystone 79,752 (3.240);coremark 243,351 (2.596);memory-stress-small 229,625 (4.567);EXP-094(2026-12-13,trace-model `8ad4fef`):dhrystone 83,025 (3.112);coremark 247,069 (2.557);memory-stress-small 229,524 (4.569); EXP-093(2026-12-11,trace-model `0fda86f`):dhrystone 83,025 (3.112);coremark 246,946 (2.559);memory-stress-small 229,269 (4.574);EXP-092(2026-12-11,trace-model `d1657de`):dhrystone 84,462 (3.059);coremark 250,107 (2.526);memory-stress-small 229,952 (4.560);EXP-091(2026-12-10,trace-model `bc9cb23`):dhrystone 84,471 (3.059);coremark 256,065 (2.468);memory-stress-small 228,455 (4.590);EXP-090(2026-12-10,trace-model `222e494`):dhrystone 84,064 (3.073);coremark 253,283 (2.495);memory-stress-small 229,739 (4.565);EXP-089(2026-12-06,trace-model `8385e13`):dhrystone 84,064 (3.073);coremark 253,349 (2.494);memory-stress-small 229,594 (4.568);EXP-082(2026-12-03,trace-model `fa58ff0`):dhrystone 84,114 (3.072);coremark 249,422 (2.533);memory-stress-small 220,259 (4.761);EXP-081(2026-12-02,trace-model `85a01ca`):dhrystone 83,683 (3.087);coremark 251,593 (2.511);memory-stress-small 219,731 (4.773);EXP-080(2026-12-02,trace-model `fd43a93`):dhrystone 83,964 (3.077);coremark 244,726 (2.582);memory-stress-small 220,014 (4.766);EXP-079(2026-12-02,trace-model `2197f4f`):dhrystone 83,042 (3.111);coremark 258,004 (2.449);memory-stress-small 219,629 (4.775);EXP-077(2026-12-01,trace-model `6abd789`):dhrystone 83,920 (3.079);coremark 255,042 (2.477);memory-stress-small 218,164 (4.807);EXP-076(2026-12-01,trace-model `2b7a52a`):dhrystone 93,757 (2.756);coremark 255,064 (2.477);memory-stress-small 218,716 (4.795);EXP-075(2026-11-30,trace-model `954c652`):dhrystone 103,290 (2.501);coremark 291,324 (2.169);memory-stress-small 317,271 (3.305);EXP-074 后续前端优化(2026-11-29,trace-model `af2dc61`):dhrystone 101,277 (2.551);coremark 283,942 (2.225);memory-stress-small 311,812 (3.363);EXP-073(2026-11-28):dhrystone 102,117 (2.530);coremark 280,555 (2.252);memory-stress-small 311,806 (3.363);更早 EXP-072(2026-11-28):dhrystone 93,749 (2.756);coremark 267,717 (2.360);memory-stress-small 310,480 (3.378);更早 EXP-070(2026-11-27):dhrystone 93,928 (2.751);coremark 267,370 (2.363);memory-stress-small 310,550 (3.377);更早 EXP-069(2026-11-26):dhrystone 88,338 (2.925);coremark 206,578 (3.059);memory-stress-small 312,146 (3.360)。
   更早的配置列在 `docs/MAIN_RECORDS.md`(每次合并一行)。
   这些周期数以 EXP-066 的存储系统为前提:DRAMsim3 `DDR4_8Gb_x8_3200` 加 32 ns 固定非核延迟,核频 2 GHz。
5. 小 LLC 检查(`scripts/llc_small_check.sh $PWD <baseline-sim/src 的绝对路径>`(必须用绝对路径)):默认 4 MiB LLC 在小测试里从不发生替换,所以脚本用 64 KiB LLC 构建两个模拟器,在会发生替换的程序上比较周期。
   (它与原模型比较,因此只有在 trace-model 运行的配置与原模型一致时才吻合;把它当作 DDR 写 / victim 写回路径的检查工具,而不是 gate。)
   `load-store` 显示 "base= FAIL",因为原模型因 "Misaligned Load" 中止(历史遗留);gate 里用 `load-store-aligned`(tests/extra,用对齐的字节 load 取代未对齐的 `lw`)代替它。

## 验证手段
- 周期 gate(`scripts/run_gate.sh` 配 `baseline.csv`,`scripts/run_gate_c.sh` 配 `baseline_c.csv`)是回归检查:凡是要保持时序的改动,
  每个程序的周期都必须完全一致。逐模块的 lockstep shadow 以及与原模块冻结副本的随机 differential(`tests/*_ref`、`<MOD>_SHADOW` 构建、`*_diff`)
  曾证明每个模块的重写正确,已于 2026-11-15(exp/tm-cleanup)删除;它们在那次提交之前的历史里。
- 对照 function model 与 RTL:`TB_TRACE_COMMIT=1` 配 RTL 的 `SOC_TB_COMMIT`、`LSU_PIPE_EVT=1` 配 `SOC_TB_LSUEVT`(见 [ENV_VARS.md](ENV_VARS.md))。
- 教训:测试覆盖不到许多 trap / S 态 / FTQ 满的路径,所以 lockstep 要配随机激励 harness。
- 只按覆盖率删代码的做法被否决了(它曾把 DDR 写路径删掉);应优先重写加 differential 测试。

## 状态
2026-11-03 的蒸馏数字(84k -> 43k 行、提速手段)在 d67b8f5 之前的 git 历史里。当前状态:见 `docs/MAIN_RECORDS.md`(最新几行)以及 AI-Huma 仓库的 TODO / EXPLORATION。
蒸馏以来没动过:MemSubSystem 外设(PeripheralModel.h、MemPtwBlock.h;没有测试覆盖)、旧格式的 checkpoint 恢复。

## 常见坑
- 时序对布局敏感;每次改动跑一次时序就够(与已知数字比较),以周期为准。
- zsh 不对未加引号的变量做分词:用 bash 脚本。
- BSD sed 没有 `\|`;本环境里 `git commit` 需要显式指定身份。
- 长时间运行放后台并设置 `SIM_MAX_CYCLES`。
- 本地批量仿真:最多 4 个并行任务(每个模拟器最多占约 3 GB RSS)。

## Move elimination(EXP-012,EXP-065 起没有引用计数上界)
- `addi rd, rs, 0`(rd、rs 为真实寄存器)在 Ren 里被改名消掉:rd 直接取 rs 的物理寄存器,不占 free-list 槽位,不产生 uop,
  ROB 项在 dispatch 时即完成。当没有任何 arch_RAT 项指向某物理寄存器时才释放它(`arch_cnt`,在 commit 时计数,
  因此 flush 时从不需要回滚计数器)。恢复机制不变:被消除的 move 不分配任何东西,所以 free-list
  的分支 checkpoint 不受影响。
- 消除条件(`Ren::elim_refs_ok`,`back-end/include/util.h` 的 `is_move_shape`):形状是 `addi rd, rs, 0`,并且 rs 不是由同一 rename 组里更老的、已被消除的 move 写的("1 跳")。
  EXP-065 去掉了引用计数上界(原 `CFG_MOVE_ELIM_REFS` 7),RTL 的计数器是 6 位(`ren_pkg::CNT_W`),足以表示 32 个体系结构寄存器全指向同一个物理寄存器。
- rv64:`addiw rd, rs, 0` 是符号扩展而不是 move,不消除。
- 未处理:`add rd, rs, x0`(工具链不会生成压缩的 `c.mv`)。带目的寄存器的提交与 mispredict 在同一周期发生时,在 ME 模式下会断言
  (基线的 free-list 自检已把它视为不可达;gate、大程序、Linux 和 SPEC quick 里从未触发)。

## F/D 浮点(EXP-030;默认开启;Zfinx 已删除)
F/D 总是编进去(Makefile 没有 `FP` 选项;function-model 的 `librefcpu` 由 Makefile 按 `FP=1` 构建:`RefCpuState` 带 `fpr[32]` 和 `fcsr`)。原来的 `FP=0` 无浮点构建已删除(Zfinx 也已删除:旧的 `UOP_FP` / `FuKind::FPU` 路径以及测试 `zfinx*`、`matmul_fpu` 都已删除;`tests/extra/fd-*` 是它们的 F/D 版本)。整数代码在有无 F/D 时周期完全相同。
rv32:FLEN 也是 64;`fld` / `fsd` 是 8 字节访存(LSU 的宽度辅助函数在 F/D 下对 funct3 3 返回 8),`fcvt.l/lu` 和 `fmv.x.d/fmv.d.x` 不存在(function model 会 trap 它们,所以模型也如此),`mstatus.SD` 是第 31 位。
- **寄存器与 tag。** 独立的 FP 物理寄存器堆(`CFG_FPRF_NUM` 96,体系结构寄存器 32),`Ren` 里有 FP RAT / free list / 每个分支的 RAT checkpoint。模型里物理寄存器 tag 是同一个数字空间(整数 `0..PRF_NUM-1`,FP `FP_TAG_BASE..`;`TAG_NUM`、`PRF_IDX_WIDTH` 随之),所以发射队列项、
  dispatch busy 表、唤醒总线和访存推测的 taint 表都不变;RTL 有两个寄存器堆、一个域位和分域的唤醒总线。
  `UopS` 有 `dest_fp` / `src{1,2,3}_fp`、`src3_en/areg/preg`(融合乘加)、`fp_cls`。`InstType::FP` 改名为 `FPOP`(现在这个名字是构建宏)。
- **发射。** 新增 `IQ_FP`(`CFG_FP_IQ_SIZE` 32,入队宽度 4),带第三个唤醒矩阵;三个 FP 发射口(FMA+MISC、FMA+MISC、FDIV+MISC;每个单元是独立的 FU,
  所以长除法不会阻塞其他单元),以及整数口 2 和 3 上的 `I2F`。单元:`UOP_FMA`(fadd/fsub/fmul/fmadd 系列,流水)、`UOP_FMISC`(fsgnj、
  fmin/fmax、fcmp、fclass、FP 内部的 fcvt、FP -> 整数的 move/转换,流水)、`UOP_FDIV`(fdiv/fsqrt,迭代,延迟按 S/D)、`UOP_I2F`(整数 -> FP)。
  `CFG_FP_*_LAT` 是**相关指令的发射间隔**(如 4 = 相关的 fadd.d 在前一条之后 4 个周期发射;延迟唤醒在单元延迟之外再多花一个周期,与 MUL/DIV 相同,所以模型延迟是 CFG - 1):当前默认值 FMA **7**(`fp_fma_core` 6 级,模型延迟 6)、MISC 3、I2F 3、fdiv S/D 12/20、fsqrt S/D 14/24。
- **访存。** `flw/fld` 是 load(LD 队列,FP 目的 tag),`fsw/fsd` 是 STA(整数基址)+ STD,STD 的数据源是 FP tag(目前所有 STD 口都能接收;
  原计划只用 0 号口,留给 RTL 决定)。LSU 没有任何改动。
- **Trap 与状态。** 什么会 trap(mstatus.FS = Off、保留的舍入模式……)由 function model 裁决:fact 标明"trapped, cause 2"的已执行 FP 类 uop
  变成非法指令异常(`Fu::fp_trap`);静态保留编码在 decode 阶段 trap。mstatus.FS = Dirty / SD 与 misa F/D 在 `Csr` 里建模
  (fact 表明把 FS 变成 Dirty 的已提交指令,在该周期末置位)。fflags / frm / fcsr 的 `csrr`/`csrw` 仍是 NOP,没有
  串行化(模型不计算值,所以动态舍入模式没有效果;fcsr 写通过同一个 fact 弄脏 FS)。
- **接口。** `Fact` 增加 `rd_is_fp`、`fs_dirty`、`trap_cause`;bridge 解码 opcode 0x07 / 0x27(地址、大小、store 数据取自 `fpr`),撤销 FP 寄存器和 fcsr 写,
  `FastWarm` 重放 FP load/store,checkpoint 格式 5(`CPU_state.fpr`,其后是 fcsr)由 function model 读取(`refcpu_restore_checkpoint`,由 `driver/Load.cpp` 调用)。
- **检查。** `scripts/fp_check.sh <sim> <workdir>`:function model 的定向 FP 测试、trap/状态测试、编译器生成的 kernel 和 23 个官方 riscv-tests
  `rv64uf`/`rv64ud` 都跑到结尾(difftest Success,每条指令都提交);`tests/fp/fpmicro.c` 微基准显示配置的延迟(4 条相关 fadd.d:16 周期,
  8 条独立:4 周期 = 两个 FMA 流水都用上,相关 fdiv.d 20,fcvt.l.d + addi + fcvt.d.l 7)。小配置 `CFG_FPRF_NUM=36`、`CFG_FP_IQ_SIZE=8`、`CFG_FP_FMA_LAT=8` 下无死锁运行
  (FP free-list 不变式每周期断言)。
- **未做。** 串行化的 fcsr/frm 访问、FP 域的 move elimination、除定向测试外的 FS-off trap 覆盖、RTL、校准的延迟、用于调这些开关的 FP workload(PolyBench / SPECfp)、FP 消费者的 `MsData` taint(未建模)。

### FP 寄存器堆端口研究(EXP-032,只在分支 `exp/fp-wb`;main 上没有这些代码和变量)
`FP_WB_PORTS=<n>`(环境变量,默认 2,0 = 不限):每周期 FP 单元(FMA、带 FP 目的的 MISC、FDIV、I2F)最多写 n 次 FP 寄存器。写周期在发射时已知
(`issue + latency`),所以 `Isu::comb_issue` 在一张 busy 表里预留它(`back-end/include/FpStats.h`,类似 XiangShan 的 WbFuBusyTable;一个 `IssueQueue::grant_gate` 钩子),
发现该周期已满的 uop 留在发射队列里(被 squash 的 uop 的预留不释放,略偏悲观)。FP load 通过 LSU 写,不受限制,只计数。退出时的统计 `[FP_PORTS]`:每周期 FU 写次数、每周期 FP load 写回次数、
FP 队列已发射 uop 每周期的 FP 读次数、每周期 FP store-data 读次数。`scripts/fp_bench.sh <sim> <work> [ports...]` 构建 `tests/fp/fpbench.c` 的六个 kernel 并扫描该限制。

## rv32 已移除(2026-11-16)

main 只支持 rv64。`XLEN` 默认 64(Makefile、`include/config.h`),测试脚本默认 `riscv64 / rv64ima / lp64 / medany`,四个 Sv32
分页测试(`baremetal/vm-*`)及其脚本、rv32 预编译 ELF 和旧 LSU 基线都已删除,`results/baseline/baseline.csv`、
`baseline_nopf.csv`、`baseline_c.csv` 已在 rv64 上重新生成(当时 62 / 62 / 67 个程序,现在 `baseline_c.csv` 是 68 个;全部 difftest Success;`fdoff`、`matmul_soft` 和 `string` 不属于
gate)。`rv32-legacy` 分支保留之前的 main。上面各文档里引用的旧 rv32 周期数是历史数据。
