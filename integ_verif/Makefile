VERILATOR ?= verilator

CORDIC_RTL = ../cordic/rtl
CORDIC_TB  = ../cordic/tb
SIM_IP_DIR = rtl_sim
TB_DIR     = tb

CORE_SRCS = \
	$(CORDIC_RTL)/common/cordic_pkg.sv \
	$(CORDIC_RTL)/common/cordic_rot_stage.sv \
	$(CORDIC_RTL)/common/cordic_norm_sel.sv \
	$(CORDIC_RTL)/common/cordic_angle_norm_pipe.sv \
	$(CORDIC_RTL)/pipeline/cordic_core_pipe.sv \
	$(CORDIC_RTL)/pipeline/cordic_pipeline.sv

TOP_WRAP   = $(CORDIC_RTL)/top/cordic_top_nexys7.sv
IP_SRCS    = $(SIM_IP_DIR)/axi_uartlite_0.sv

TOP_MODULE = tb_cordic_top_nexys7
TB_SRC     = $(TB_DIR)/$(TOP_MODULE).sv
OBJ_DIR    = ../runtime/verilator/integ

DEMO_OBJ   = ../runtime/verilator/demo
DEMO_TB    = $(CORDIC_TB)/tb_cordic_top_nexys7_demo.sv

SRCS       = $(CORE_SRCS) $(IP_SRCS) $(TOP_WRAP) $(TB_SRC)
SIM_BIN    = $(OBJ_DIR)/V$(TOP_MODULE)
VFLAGS     = --binary --timing -I$(CORDIC_RTL)/common -Wno-fatal -Wno-BLKSEQ -Wno-PROCASSINIT -Wno-SYNCASYNCNET -Wno-MULTIDRIVEN

all: sim

build: $(SIM_BIN)

$(SIM_BIN): $(SRCS)
	mkdir -p $(OBJ_DIR)
	$(VERILATOR) $(VFLAGS) --Mdir $(OBJ_DIR) $(SRCS) --top-module $(TOP_MODULE)

sim: $(SIM_BIN)
	./$(SIM_BIN)

sim_demo:
	mkdir -p $(DEMO_OBJ)
	$(VERILATOR) $(VFLAGS) -GCLKS_PER_BIT=16 --Mdir $(DEMO_OBJ) \
	  $(CORE_SRCS) $(IP_SRCS) $(TOP_WRAP) \
	  $(DEMO_TB) --top-module tb_cordic_top_nexys7_demo
	./$(DEMO_OBJ)/Vtb_cordic_top_nexys7_demo

sim_all: sim sim_demo

clean:
	rm -rf $(OBJ_DIR) $(DEMO_OBJ) *.vcd

.PHONY: all build sim sim_demo sim_all clean
