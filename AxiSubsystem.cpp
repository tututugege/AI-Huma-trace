// The AXI side of the SoC (include/AxiSubsystem.h).
#include "AxiSubsystem.h"
#include "MemSubsystem.h"
#include "IoBacking.h"
#include "config.h"
#include <cstdlib>
#include <cstring>

namespace {
bool env_bool(const char *name, bool def_val) {
  if (const char *v = std::getenv(name)) return std::atoi(v) != 0;
  return def_val;
}

axi_interconnect::AXI_LLCConfig default_llc_config() {
  axi_interconnect::AXI_LLCConfig llc_cfg;
  llc_cfg.enable = (CONFIG_AXI_LLC_ENABLE != 0);
  llc_cfg.size_bytes = CONFIG_AXI_LLC_SIZE_BYTES;
  llc_cfg.ways = CONFIG_AXI_LLC_WAYS;
  llc_cfg.mshr_num = CONFIG_AXI_LLC_MSHR_NUM;
  llc_cfg.lookup_latency = CONFIG_AXI_LLC_LOOKUP_LATENCY;
  return llc_cfg;
}

axi_interconnect::AXI_L3Config default_l3_config(bool pf_glob) {
  axi_interconnect::AXI_L3Config cfg;
  cfg.enable = true;
  cfg.size_bytes = 16ull << 20;
  cfg.ways = 16;
  cfg.slices = 4;
  cfg.mshr_per_slice = 8;
  cfg.vqd_per_slice = 8;
  cfg.tag_lat = 3;
  cfg.data_lat = 5;
  cfg.resp_extra_lat = 10;
  cfg.slice_xor = true;
  cfg.use_drrip = false;      // SRRIP (EXP-076, matches rtl/memsys/l3_cache)
  cfg.victim_mode = false;    // NINE
  cfg.enforce_1rw_data = true;
  cfg.pf_enable = pf_glob;    // 32-entry bidirectional Stream PF (PF_ENABLE=0 disables for nopf gate)
  cfg.pf_degree = 4;
  cfg.pf_max_dist = 16;
  cfg.track_data = false;
  return cfg;
}

axi_interconnect::AXI_L2Config default_l2_config(bool pf_glob) {
  axi_interconnect::AXI_L2Config cfg;
  cfg.enable = true;
  cfg.size_bytes = 1024ull << 10; // 1 MiB private L2
  cfg.ways = 8;
  cfg.banks = 4;
  cfg.mshr_per_bank = 6;
  cfg.ptw_res_mshr = 1;
  cfg.pf_res_mshr = 2;
  cfg.vqd_per_bank = 4;
  cfg.tag_lat = 2;
  cfg.data_lat = 3;
  cfg.resp_extra_lat = 0;
  cfg.pf_bop_enable = pf_glob;
  cfg.pf_bingo_enable = pf_glob;
  cfg.pf_max_inflight = 2;
  cfg.send_clean_victims = false;
  cfg.enforce_1rw_data = true;
  return cfg;
}
} // namespace

void AxiSubsystem::init() {
  const bool pf_glob = env_bool("PF_ENABLE", true);
  const auto l3_cfg = default_l3_config(pf_glob);
  const auto l2_cfg = default_l2_config(pf_glob);

  const auto llc_cfg = default_llc_config();
  interconnect.set_llc_config(llc_cfg);
  if (llc) llc->set_llc_config(llc_cfg);
  interconnect.init();

  l2.read_ports = interconnect.read_ports;
  l2.write_ports = interconnect.write_ports;
  l2.set_config(l2_cfg);
  l2.init();

  l3.set_config(l3_cfg);
  l3.init();

  ddr.init();
  mmio.init();
  mmio.add_device(UART_ADDR_BASE, UART_MMIO_SIZE, &uart);
}

void AxiSubsystem::reset_cache_stats() {
  l2.reset_stats();
  l3.reset_stats();
}

void AxiSubsystem::print_cache_stats() const {
  if (l2.enabled()) l2.print_stats();
  if (l3.enabled()) l3.print_stats();
}

void AxiSubsystem::sync_uart_from_backing() {
  for (uint32_t reg_off = 1; reg_off < 8; ++reg_off) {
    const uint32_t word_addr = UART_ADDR_BASE + (reg_off & ~0x3u);
    const uint32_t shift = (reg_off & 0x3u) * 8u;
    const uint8_t value =
        static_cast<uint8_t>((io_read(word_addr) >> shift) & 0xffu);
    uart.write(UART_ADDR_BASE + reg_off, &value, 1u, 1u);
  }
}

void AxiSubsystem::comb_begin() {
  for (int i = 0; i < axi_interconnect::NUM_READ_MASTERS; i++) out.read_ports[i].req.valid = false;
  for (int i = 0; i < axi_interconnect::NUM_WRITE_MASTERS; i++) out.write_ports[i].req.valid = false;
}

void AxiSubsystem::comb_outputs() {
  ddr.comb_outputs();
  mmio.comb_outputs();
  if (l2.enabled()) {
    if (l3.enabled()) {
      connect_slave_outputs(l3.dn_io, ddr.io);
      l3.comb_outputs();
      connect_slave_outputs(l2.dn_ddr_io, l3.up_io);
    } else {
      connect_slave_outputs(l2.dn_ddr_io, ddr.io);
    }
    connect_slave_outputs(l2.dn_mmio_io, mmio.io);
    l2.comb_outputs();
  } else {
    llc->llc_comb_outputs();
    interconnect.set_llc_lookup_in(llc->llc_lookup_in());
    if (l3.enabled()) {
      connect_slave_outputs(l3.dn_io, ddr.io);
      l3.comb_outputs();
      connect_slave_outputs(interconnect.axi_ddr_io, l3.up_io);
    } else {
      connect_slave_outputs(interconnect.axi_ddr_io, ddr.io);
    }
    connect_slave_outputs(interconnect.axi_mmio_io, mmio.io);
    interconnect.comb_outputs();
  }
}

void AxiSubsystem::comb_inputs() {
  if (l2.enabled()) {
    l2.comb_inputs();
    if (l3.enabled()) {
      connect_master_outputs(l2.dn_ddr_io, l3.up_io);
      l3.comb_inputs();
      connect_master_outputs(l3.dn_io, ddr.io);
    } else {
      connect_master_outputs(l2.dn_ddr_io, ddr.io);
    }
    connect_master_outputs(l2.dn_mmio_io, mmio.io);
  } else {
    interconnect.comb_inputs();
    if (l3.enabled()) {
      connect_master_outputs(interconnect.axi_ddr_io, l3.up_io);
      l3.comb_inputs();
      connect_master_outputs(l3.dn_io, ddr.io);
    } else {
      connect_master_outputs(interconnect.axi_ddr_io, ddr.io);
    }
    connect_master_outputs(interconnect.axi_mmio_io, mmio.io);
  }
  ddr.comb_inputs();
  mmio.comb_inputs();
}

void AxiSubsystem::seq() {
  if (l2.enabled()) {
    l2.seq();
  } else {
    llc->llc_seq(interconnect.get_llc_table_out());
    interconnect.seq();
  }
  if (l3.enabled()) {
    l3.seq();
  }
  ddr.seq();
  mmio.seq();
}

void AxiSubsystem::connect_slave_outputs(sim_ddr::SimDDR_IO_t &master_io, const sim_ddr::SimDDR_IO_t &slave_io) {
  master_io.ar.arready = slave_io.ar.arready;
  master_io.r.rvalid = slave_io.r.rvalid;
  master_io.r.rid = slave_io.r.rid;
  master_io.r.rdata = slave_io.r.rdata;
  master_io.r.rresp = slave_io.r.rresp;
  master_io.r.rlast = slave_io.r.rlast;
  master_io.aw.awready = slave_io.aw.awready;
  master_io.w.wready = slave_io.w.wready;
  master_io.b.bvalid = slave_io.b.bvalid;
  master_io.b.bid = slave_io.b.bid;
  master_io.b.bresp = slave_io.b.bresp;
}

void AxiSubsystem::connect_master_outputs(const sim_ddr::SimDDR_IO_t &master_io, sim_ddr::SimDDR_IO_t &slave_io) {
  slave_io.ar.arvalid = master_io.ar.arvalid;
  slave_io.ar.arid = master_io.ar.arid;
  slave_io.ar.araddr = master_io.ar.araddr;
  slave_io.ar.arlen = master_io.ar.arlen;
  slave_io.ar.arsize = master_io.ar.arsize;
  slave_io.ar.arburst = master_io.ar.arburst;
  slave_io.r.rready = master_io.r.rready;

  slave_io.aw.awvalid = master_io.aw.awvalid;
  slave_io.aw.awid = master_io.aw.awid;
  slave_io.aw.awaddr = master_io.aw.awaddr;
  slave_io.aw.awlen = master_io.aw.awlen;
  slave_io.aw.awsize = master_io.aw.awsize;
  slave_io.aw.awburst = master_io.aw.awburst;
  slave_io.w.wvalid = master_io.w.wvalid;
  slave_io.w.wdata = master_io.w.wdata;
  slave_io.w.wstrb = master_io.w.wstrb;
  slave_io.w.wlast = master_io.w.wlast;
  slave_io.b.bready = master_io.b.bready;
}
