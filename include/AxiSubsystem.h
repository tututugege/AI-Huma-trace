#pragma once
#include "AXI_Interconnect_IO.h"
#include "AXI_L2.h"
#include "AXI_L3.h"
#include "MMIO_Bus_AXI4.h"
#include "SimDDR.h"
#include "UART16550_Device.h"
#include "axi_mmio_map.h"

// The AXI side of the SoC: banked 1RW private L2 + 4-slice 1RW shared L3 hierarchy, DDR and MMIO slaves,
// and the UART on the MMIO bus. Its ports are the masters' ports exposed to I-Cache/D-Cache/PTW/MMIO
// (AXI_L2 is scanned as its submodule): comb_begin clears the requests' valid before any master drives one;
// comb_outputs reads the I-cache's request of this cycle and the other masters' before they drive them.
//   CONTRACT comb_begin  default: out.read_ports.req.valid out.write_ports.req.valid
//   CONTRACT comb_outputs  in: out.read_ports.resp.valid  out: out.read_ports.req.accepted out.read_ports.req.accepted_id out.read_ports.req.ready out.read_ports.resp.data out.read_ports.resp.id out.read_ports.resp.valid out.write_ports.req.accepted out.write_ports.req.ready out.write_ports.resp.id out.write_ports.resp.resp out.write_ports.resp.valid
//   CONTRACT comb_inputs  in:  out:
class AxiSubsystem {
public:
  struct MasterPortBus {
    axi_interconnect::ReadMasterPort_t read_ports[axi_interconnect::NUM_READ_MASTERS]{};
    axi_interconnect::WriteMasterPort_t write_ports[axi_interconnect::NUM_WRITE_MASTERS]{};
  };
  MasterPortBus interconnect;
  axi_interconnect::AXI_L2 l2;
  axi_interconnect::AXI_L3 l3;
  sim_ddr::SimDDR ddr;
  mmio::MMIO_Bus_AXI4 mmio;
  mmio::UART16550_Device uart{MMIO_RANGE_BASE};
  struct Out {   // the masters' ports (interconnect.read_ports / write_ports), bound by SimCpu::init
    axi_interconnect::ReadMasterPort_t *read_ports = nullptr;
    axi_interconnect::WriteMasterPort_t *write_ports = nullptr;
  } out;

  void init();
  void sync_uart_from_backing();
  void reset_cache_stats();
  void print_cache_stats() const;
  void comb_begin();
  void comb_outputs();
  void comb_inputs();
  void seq();

private:
  static void connect_slave_outputs(sim_ddr::SimDDR_IO_t &master_io, const sim_ddr::SimDDR_IO_t &slave_io);
  static void connect_master_outputs(const sim_ddr::SimDDR_IO_t &master_io, sim_ddr::SimDDR_IO_t &slave_io);
};
