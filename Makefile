# ==========================================
# Optimized Simulator Makefile
# ==========================================

BUILD_DIR ?= build
.DEFAULT_GOAL := all
SIM_EXE   := $(BUILD_DIR)/simulator
AXI_KIT_DIR := ./axi-interconnect-kit

# Compiler & Flags
CXX        ?= g++
ARCH_FLAGS ?= -march=native -mtune=native
CXXFLAGS   := -O3 $(ARCH_FLAGS) -funroll-loops
CXXFLAGS   += -MMD -MP
CXXFLAGS   += -Wall -Wextra -Wno-unused-parameter
CXXFLAGS   += --std=c++2a
CXXFLAGS   += $(EXTRA_CXXFLAGS)
# register width of the core and of the function model (default 64; rv32 only exists on branch rv32-legacy). Needs a librefcpu built with the same XLEN, RVC (and FP=1).
XLEN ?= 64
CXXFLAGS += -DXLEN=$(XLEN)
# F/D (EXP-030) is always built in: librefcpu must be built with FP=1 (its default; RefCpuState carries the FP registers).
# C extension (EXP-038): RVC=1 (default since 2026-11-19, = the RTL) needs a librefcpu built with RVC=1 (inst_len, halfword fetch);
# RVC=0 builds the old 4-byte front end (its cycles differ even on programs without C instructions)
RVC ?= 1
CXXFLAGS += -DRVC=$(RVC)
ZLIB_CFLAGS := $(shell pkg-config --silence-errors --cflags zlib)
ZLIB_LIBDIR := $(shell pkg-config --silence-errors --variable=libdir zlib)
CXXFLAGS += $(ZLIB_CFLAGS)

# Function model (librefcpu): built here, from the pinned revision FM_REV of the function-model repository FM_GIT, with this build's
# XLEN / RVC (FP=1), into a directory named by revision and configuration -- so the library always matches the simulator and no
# shared, possibly stale copy is used (2026-11-19). The checkout's branch does not matter (git archive of FM_REV). Bump FM_REV
# deliberately when the model needs a newer function model. REFCPU_LIB / REFCPU_INC can still be given explicitly (e.g. the static
# server builds), then they must match XLEN / RVC.
FM_GIT ?= ./function-model
FM_REV ?= 375e7c3
FM_DIR := $(BUILD_DIR)/fm-$(FM_REV)-x$(XLEN)c$(RVC)
REFCPU_LIB ?= $(FM_DIR)/librefcpu.a
REFCPU_INC ?= $(FM_DIR)/include/api/
SOFTFLOAT_LIB ?= $(FM_DIR)/lib/softfloat/softfloat.a
# the function model's RVC expansion table (front-end/front_top.cpp), from the same tree as the API header
CXXFLAGS += -DREFCPU_RVC_H='"$(abspath $(REFCPU_INC))/../rvc.h"'
LIBS := $(REFCPU_LIB) $(SOFTFLOAT_LIB)
LDFLAGS := -lz -lstdc++fs
ifneq ($(ZLIB_LIBDIR),)
LDFLAGS := -L$(ZLIB_LIBDIR) $(LDFLAGS)
endif

# Debug Flags (Use 'make DEBUG=1' to enable)
DEBUG_ENABLED := 0
ifneq ($(filter 1 true TRUE yes YES on ON,$(DEBUG)),)
DEBUG_ENABLED := 1
endif

# Link-Time Optimization (Use 'make LTO=1' for release/cluster SPEC06 builds; ~+6% speedup)
LTO_ENABLED := 0
ifneq ($(filter 1 true TRUE yes YES on ON,$(LTO)),)
LTO_ENABLED := 1
endif

LTO_FLAGS :=
AR_TOOL ?= ar
ifeq ($(DEBUG_ENABLED),1)
    CXXFLAGS += -g -O0
else
    CXXFLAGS += -DNDEBUG -fomit-frame-pointer -fno-semantic-interposition
    ifeq ($(LTO_ENABLED),1)
        ifneq ($(findstring clang,$(CXX)),)
            LTO_FLAGS := -flto=thin
        else
            LTO_FLAGS := -flto=auto
            ifneq ($(shell command -v gcc-ar 2>/dev/null),)
                AR_TOOL := gcc-ar
            endif
        endif
        CXXFLAGS += $(LTO_FLAGS)
    endif
    # Profile-Guided Optimization: make PGO=gen ... -> run representative workload -> make PGO=use ...
    PGO_DIR ?= $(BUILD_DIR)/pgo
    ifeq ($(PGO),gen)
        CXXFLAGS += -fprofile-generate=$(abspath $(PGO_DIR))
    else ifeq ($(PGO),use)
        CXXFLAGS += -fprofile-use=$(abspath $(PGO_DIR)) -Wno-missing-profile
        ifeq ($(findstring clang,$(CXX)),)
            CXXFLAGS += -fprofile-correction
        endif
    endif
endif

# Front-end source root
FRONT_DIR := ./front-end

INCLUDES := -I./include/ \
            -I./back-end/include/ \
            -I./back-end/Exu/include/ \
            -I./back-end/Lsu/include/ \
            -I./MemSubSystem/include/ \
            -I./bridge/include/ \
            -I./driver/include/ \
            -I$(REFCPU_INC) \
            -I$(FRONT_DIR)/

AXI_KIT_IO_HDR := $(AXI_KIT_DIR)/axi_interconnect/include/AXI_Interconnect_IO.h
ifneq ($(wildcard $(AXI_KIT_IO_HDR)),)
INCLUDES += -I$(AXI_KIT_DIR)/include/ \
            -I$(AXI_KIT_DIR)/axi_interconnect/include/ \
            -I$(AXI_KIT_DIR)/sim_ddr/include/ \
            -I$(AXI_KIT_DIR)/mmio/include/
AXI_KIT_SRC := $(AXI_KIT_DIR)/axi_interconnect/AXI_L2.cpp \
               $(AXI_KIT_DIR)/axi_interconnect/AXI_L3.cpp \
               $(shell find $(AXI_KIT_DIR)/sim_ddr -name "*.cpp" ! -name "*_test.cpp") \
               $(shell find $(AXI_KIT_DIR)/mmio -name "*.cpp" ! -name "*_test.cpp")
endif

# Source Files
# (Using find to locate all cpp files)
CXXSRC := $(shell find ./back-end -name "*.cpp") \
          $(shell find ./MemSubSystem -name "*.cpp") \
          $(shell find $(FRONT_DIR) -name "*.cpp") \
          $(shell find ./bridge -name "*.cpp") \
          $(shell find ./driver -name "*.cpp") \
          $(AXI_KIT_SRC) \
          ./SimCpu.cpp \
          ./Csr.cpp \
          ./AxiSubsystem.cpp \
          ./Front2Back.cpp \
          ./Back2Front.cpp

# DRAMsim3 DRAM timing backend for SimDDR (EXP-006). DRAMsim3 is the pinned git submodule third_party/DRAMsim3
# (`git submodule update --init third_party/DRAMsim3`); in git worktrees, fall back to ../trace-model/third_party/DRAMsim3.
ifeq ($(origin DS3_DIR), undefined)
  ifneq ($(wildcard third_party/DRAMsim3/src/dramsim3.h),)
    DS3_DIR := third_party/DRAMsim3
  else ifneq ($(wildcard ../trace-model/third_party/DRAMsim3/src/dramsim3.h),)
    DS3_DIR := ../trace-model/third_party/DRAMsim3
  else
    DS3_DIR := third_party/DRAMsim3
  endif
endif
ifeq ($(LTO_ENABLED),1)
DS3_LIB ?= build_dramsim3_lto/libdramsim3.a
else
DS3_LIB ?= build_dramsim3/libdramsim3.a
endif
DS3_SRC := bankstate channel_state command_queue common configuration controller dram_system hmc refresh simple_stats timing memory_system
DS3_OBJS := $(DS3_SRC:%=$(dir $(DS3_LIB))%.o)
DS3_ARCH_FLAGS := $(filter -march=% -mtune=%,$(CXXFLAGS))
ifdef CPU_FREQ_MHZ
CXXFLAGS += -DCONFIG_CPU_FREQ_MHZ=$(CPU_FREQ_MHZ)u
endif
ifeq ($(wildcard $(DS3_DIR)/src/dramsim3.h),)
$(error DRAMsim3 not found in $(DS3_DIR): run 'git submodule update --init third_party/DRAMsim3')
endif
INCLUDES += -I$(DS3_DIR)/src
CXXFLAGS += -DDS3_DEFAULT_CONFIG='"$(abspath $(DS3_DIR))/configs/DDR4_8Gb_x8_3200.ini"'
LIBS += $(DS3_LIB)
$(dir $(DS3_LIB))%.o: $(DS3_DIR)/src/%.cc
	@mkdir -p $(dir $(DS3_LIB))
	@echo "Compiling DRAMsim3 $*.cc"
	@$(CXX) -std=c++14 -O3 $(DS3_ARCH_FLAGS) $(LTO_FLAGS) -w -DFMT_HEADER_ONLY=1 -I$(DS3_DIR)/src -I$(DS3_DIR)/ext/headers -I$(DS3_DIR)/ext/fmt/include -c $< -o $@
$(DS3_LIB): $(DS3_OBJS)
	@$(AR_TOOL) rcs $@ $^
.PHONY: dramsim3
dramsim3: $(DS3_LIB)

# Object Files
OBJS := $(CXXSRC:%.cpp=$(BUILD_DIR)/%.o)
DEPS := $(OBJS:.o=.d)

# ==========================================
# Rules
# ==========================================

.PHONY: all clean help check check-comb check-env unit-test

all: $(SIM_EXE)

# Link
$(SIM_EXE): $(OBJS) $(LIBS)
	@echo "Linking $@"
	@$(CXX) $(OBJS) $(LIBS) $(LDFLAGS) -o $@ $(CXXFLAGS)

$(FM_DIR)/lib/softfloat/softfloat.a: $(FM_DIR)/librefcpu.a

$(FM_DIR)/librefcpu.a:
	@echo "Building the function model $(FM_REV) (XLEN=$(XLEN) RVC=$(RVC) FP=1) in $(FM_DIR)"
	@mkdir -p $(FM_DIR)
	@git -C $(FM_GIT) archive $(FM_REV) | tar -x -C $(FM_DIR)
	@$(MAKE) -s -C $(FM_DIR) librefcpu.a XLEN=$(XLEN) RVC=$(RVC) FP=1 LDFLAGS=-lz > $(FM_DIR)/build.log 2>&1 || { tail -20 $(FM_DIR)/build.log; exit 1; }

# Compile
$(BUILD_DIR)/%.o: %.cpp | $(REFCPU_LIB)
	@mkdir -p $(dir $@)
	@echo "Compiling $<"
	@$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

# Static & C++ unit checks
VIPT_OBJS := $(BUILD_DIR)/./MemSubSystem/RealDcache.o \
             $(BUILD_DIR)/./MemSubSystem/MSHR.o \
             $(BUILD_DIR)/./MemSubSystem/WriteBuffer.o \
             $(BUILD_DIR)/./MemSubSystem/DcacheConfig.o \
             $(BUILD_DIR)/./MemSubSystem/DataPrefetcher.o

$(BUILD_DIR)/unit/vipt_dirty_evict_race_test: tests/vipt_dirty_evict_race_test.cpp $(VIPT_OBJS) | $(REFCPU_LIB)
	@mkdir -p $(dir $@)
	@$(CXX) $(CXXFLAGS) -UNDEBUG $(INCLUDES) $< $(VIPT_OBJS) -o $@

$(BUILD_DIR)/unit/vipt_ptw_dirty_evict_race_test: tests/vipt_ptw_dirty_evict_race_test.cpp $(VIPT_OBJS) $(BUILD_DIR)/./MemSubSystem/MemRouteBlock.o | $(REFCPU_LIB)
	@mkdir -p $(dir $@)
	@$(CXX) $(CXXFLAGS) -UNDEBUG $(INCLUDES) $< $(VIPT_OBJS) $(BUILD_DIR)/./MemSubSystem/MemRouteBlock.o -o $@

$(BUILD_DIR)/unit/perf_primitives_test: tests/perf_primitives_test.cpp include/simd_ops.h include/DirtyArray.h include/ZeroCopy.h
	@mkdir -p $(dir $@)
	@$(CXX) $(CXXFLAGS) -UNDEBUG -Iinclude $< -o $@

$(BUILD_DIR)/unit/stq_cam_equiv_test: tests/stq_cam_equiv_test.cpp back-end/Lsu/LsuPipeInternal.h back-end/Lsu/include/RealLsuPipe.h include/simd_ops.h include/DirtyArray.h | $(REFCPU_LIB)
	@mkdir -p $(dir $@)
	@$(CXX) $(CXXFLAGS) -UNDEBUG $(INCLUDES) -I./back-end/Lsu $< -o $@

check-comb:
	@python3 scripts/comb/comb_graph.py --check

check-env:
	@python3 scripts/check_env_vars.py

unit-test: $(BUILD_DIR)/unit/vipt_dirty_evict_race_test $(BUILD_DIR)/unit/vipt_ptw_dirty_evict_race_test $(BUILD_DIR)/unit/perf_primitives_test $(BUILD_DIR)/unit/stq_cam_equiv_test
	@echo "Running vipt_dirty_evict_race_test..."
	@$(BUILD_DIR)/unit/vipt_dirty_evict_race_test
	@echo "Running vipt_ptw_dirty_evict_race_test..."
	@$(BUILD_DIR)/unit/vipt_ptw_dirty_evict_race_test
	@echo "Running perf_primitives_test..."
	@$(BUILD_DIR)/unit/perf_primitives_test
	@echo "Running stq_cam_equiv_test..."
	@$(BUILD_DIR)/unit/stq_cam_equiv_test

check: check-comb check-env unit-test

# Clean
clean:
	@echo "Cleaning build artifacts..."
	@rm -rf $(BUILD_DIR)

help:
	@echo "Usage:"
	@echo "  make              - Build the simulator (single configuration: include/config.h)"
	@echo "  make LTO=1        - Build with Link-Time Optimization"
	@echo "  make PGO=gen|use  - Two-phase Profile-Guided Optimization build"
	@echo "  make DEBUG=1      - Build with debug symbols"
	@echo "  make check        - Run comb contract check, env-var doc check, and C++ unit tests"
	@echo "  make check-comb   - Run scripts/comb/comb_graph.py --check"
	@echo "  make check-env    - Verify active getenv/env_* calls match docs/ENV_VARS.md"
	@echo "  make unit-test    - Build and run VIPT C++ unit tests"
	@echo "  make clean        - Clean build files"
	@echo "  The function model is built automatically (FM_REV=$(FM_REV), same XLEN / RVC) into $(FM_DIR)"

# Include dependencies
-include $(DEPS)
