# axi-interconnect-kit (vendored)

AI-Huma `trace-model` 的二级/三级 Cache 与 DDR/MMIO 外设子系统（由 `AxiSubsystem` 装配，`Makefile` 编译）：

- `axi_interconnect/`：
  - `AXI_L2.{h,cpp}`：私有 1 MiB 8-way 4-bank 1RW L2 Cache（SRRIP/NINE，每 bank 6 MSHR + 4 VQD，内置硬件 BOP + Bingo 预取器）
  - `AXI_L3.{h,cpp}`：共享 16 MiB 16-way 4-slice 1RW L3 Cache（XOR slice 哈希，SRRIP/NINE，每 slice 8 MSHR + 8 VQD，内置 32 项双向 Stream 预取器）
  - `AXI_Interconnect_IO.h`：CPU 主口（`MASTER_ICACHE` / `MASTER_DCACHE_R` / `MASTER_DCACHE_W` / `MASTER_PTW_R`）协议接口类型
- `sim_ddr/`：`SimDDR.{h,cpp}` 与 `SimDDR_DS3.h`（DRAMsim3 DDR4-3200 + 32 ns 固定非核延迟封装）
- `mmio/`：`MMIO_Bus_AXI4.{h,cpp}`、`MMIO_Device.h`、`UART16550_Device.{h,cpp}`
- `include/`：`axi_interconnect_compat.h`、`axi_mmio_map.h`

> 说明：EXP-076 之前使用的旧 2 层 `AXI_LLC` / `AXI_Interconnect` 源码及独立套件文档已于清理中移除（历史见 git log）。
