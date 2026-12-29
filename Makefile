# Makefile for Verilator + SystemC/TLM-2.0 NS16550A PCI UART Co-Simulation

SYSTEMC        ?= /home/alansong/cosim/systemc-install
SYSTEMC_INC    ?= $(SYSTEMC)/include
SYSTEMC_LIB    ?= $(SYSTEMC)/lib
VERILATOR_DIR  ?= /home/alansong/cosim/verilator-install
VERILATOR      ?= $(VERILATOR_DIR)/bin/verilator
VERILATOR_ROOT ?= $(VERILATOR_DIR)/share/verilator
LIBSOC         ?= /home/alansong/cosim/libsystemctlm-soc

# Avoid passing -isystem /usr/include which breaks GCC's #include_next
SYSTEMC_INC_FLAG := $(if $(filter /usr/include,$(SYSTEMC_INC)),,-isystem $(SYSTEMC_INC))

RTL_TOP        := uart16550_axilite
RTL_SRC        := rtl/$(RTL_TOP).v
VOBJ_DIR       := obj_dir
OBJ_DIR        := obj

CXX := g++
CC  := gcc

CXXFLAGS := -std=gnu++17 -O3 -g -Wall -Wno-unused-parameter -Wno-sign-compare \
            -DSC_ALLOW_DEPRECATED_IEEE_API -DVM_TRACE=1
CFLAGS   := -O2 -g -Wall

CPPFLAGS := $(SYSTEMC_INC_FLAG) \
            -isystem $(VERILATOR_ROOT)/include \
            -isystem $(VERILATOR_ROOT)/include/vltstd \
            -I$(VOBJ_DIR) \
            -I$(LIBSOC) \
            -I$(LIBSOC)/libremote-port \
            -I$(LIBSOC)/tests \
            -I.

LDFLAGS  := -L$(SYSTEMC_LIB) -Wl,-rpath,$(SYSTEMC_LIB)
LDLIBS   := -lsystemc -pthread

VFLAGS := --sc --trace --pins-bv 2 -Wall --Mdir $(VOBJ_DIR)

VMODEL_H   := $(VOBJ_DIR)/V$(RTL_TOP).h
VMODEL_LIB := $(VOBJ_DIR)/V$(RTL_TOP)__ALL.a
VERILATED_OBJS := \
	$(VOBJ_DIR)/verilated.o \
	$(VOBJ_DIR)/verilated_threads.o \
	$(VOBJ_DIR)/verilated_vcd_c.o \
	$(VOBJ_DIR)/verilated_vcd_sc.o

RP_C_SRCS := \
	$(LIBSOC)/libremote-port/remote-port-proto.c \
	$(LIBSOC)/libremote-port/remote-port-sk.c \
	$(LIBSOC)/libremote-port/safeio.c

RP_CXX_SRCS := \
	$(LIBSOC)/libremote-port/remote-port-tlm.cc \
	$(LIBSOC)/libremote-port/remote-port-tlm-memory-master.cc \
	$(LIBSOC)/libremote-port/remote-port-tlm-memory-slave.cc \
	$(LIBSOC)/libremote-port/remote-port-tlm-wires.cc \
	$(LIBSOC)/libremote-port/remote-port-tlm-ats.cc \
	$(LIBSOC)/libremote-port/remote-port-tlm-pci-ep.cc \
	$(LIBSOC)/soc/pci/core/pci-device-base.cc

RP_OBJS := \
	$(patsubst $(LIBSOC)/%.c,$(OBJ_DIR)/%.o,$(RP_C_SRCS)) \
	$(patsubst $(LIBSOC)/%.cc,$(OBJ_DIR)/%.o,$(RP_CXX_SRCS))

.PHONY: all unit-test test clean

all: test_uart_rtl sc_pci_uart_peer

$(VMODEL_H) $(VMODEL_LIB) $(VERILATED_OBJS) &: $(RTL_SRC)
	env -u VERILATOR_ROOT SYSTEMC_INCLUDE=$(SYSTEMC_INC) SYSTEMC_LIBDIR=$(SYSTEMC_LIB) \
		$(VERILATOR) $(VFLAGS) $(RTL_SRC)
	$(MAKE) -C $(VOBJ_DIR) -f V$(RTL_TOP).mk \
		OPT_FAST="-O3" \
		USER_CPPFLAGS="-std=gnu++17 $(SYSTEMC_INC_FLAG) -DSC_ALLOW_DEPRECATED_IEEE_API" \
		V$(RTL_TOP)__ALL.a verilated.o verilated_threads.o verilated_vcd_c.o verilated_vcd_sc.o

$(OBJ_DIR)/%.o: $(LIBSOC)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(CPPFLAGS) -c $< -o $@

$(OBJ_DIR)/%.o: $(LIBSOC)/%.cc
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) -c $< -o $@

$(OBJ_DIR)/test_uart_rtl.o: test_uart_rtl.cc uart_serial_phy.h $(VMODEL_H)
	@mkdir -p $(OBJ_DIR)
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) -c $< -o $@

$(OBJ_DIR)/sc_pci_uart_peer.o: sc_pci_uart_peer.cc uart_serial_phy.h $(VMODEL_H)
	@mkdir -p $(OBJ_DIR)
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) -c $< -o $@

test_uart_rtl: $(OBJ_DIR)/test_uart_rtl.o $(OBJ_DIR)/soc/pci/core/pci-device-base.o $(VERILATED_OBJS) $(VMODEL_LIB)
	$(CXX) $(CXXFLAGS) $^ $(LDFLAGS) $(LDLIBS) -o $@

sc_pci_uart_peer: $(OBJ_DIR)/sc_pci_uart_peer.o $(RP_OBJS) $(VERILATED_OBJS) $(VMODEL_LIB)
	$(CXX) $(CXXFLAGS) $^ $(LDFLAGS) $(LDLIBS) -o $@

unit-test: test_uart_rtl
	./test_uart_rtl --vcd

test: unit-test

clean:
	rm -rf $(VOBJ_DIR) $(OBJ_DIR) test_uart_rtl sc_pci_uart_peer *.vcd qemu-tmp-*
