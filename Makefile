VERILATOR ?= verilator

RTL_DIR   = cordic/rtl
COMMON    = \
	$(RTL_DIR)/common/cordic_pkg.sv \
	$(RTL_DIR)/common/cordic_rot_stage.sv \
	$(RTL_DIR)/common/cordic_norm_sel.sv \
	$(RTL_DIR)/common/cordic_angle_norm_pipe.sv

BASE_SRCS = $(COMMON) $(RTL_DIR)/baseline/cordic_baseline.sv
PIPE_SRCS = $(COMMON) $(RTL_DIR)/pipeline/cordic_core_pipe.sv $(RTL_DIR)/pipeline/cordic_pipeline.sv
CMP_SRCS  = $(PIPE_SRCS) $(RTL_DIR)/baseline/cordic_baseline.sv

TB_DIR    = cordic/tb
VFLAGS    = --binary --timing -I$(RTL_DIR)/common -Wno-fatal -Wno-BLKSEQ -Wno-PROCASSINIT -Wno-SYNCASYNCNET

define run_tb
	@echo "=== Running $(1) ($(2)) ==="
	@mkdir -p runtime/verilator/$(1)
	$(VERILATOR) $(VFLAGS) --Mdir runtime/verilator/$(1) $(3) $(TB_DIR)/$(2).sv --top-module $(2)
	./runtime/verilator/$(1)/V$(2)
endef

all: sim_all

sim_baseline:
	$(call run_tb,sim_baseline,tb_cordic_baseline,$(BASE_SRCS))

sim_baseline_ext:
	$(call run_tb,sim_baseline_ext,tb_cordic_baseline_extended,$(BASE_SRCS))

sim_pipeline:
	$(call run_tb,sim_pipeline,tb_cordic_pipeline,$(PIPE_SRCS))

sim_compare:
	$(call run_tb,sim_compare,tb_cordic_compare,$(CMP_SRCS))

sim_all: sim_baseline sim_baseline_ext sim_pipeline sim_compare

clean:
	rm -rf runtime/verilator/sim_* *.vcd

.PHONY: all sim_baseline sim_baseline_ext sim_pipeline sim_compare sim_all clean
