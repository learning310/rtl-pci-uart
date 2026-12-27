// SPDX-License-Identifier: MIT
//
// Standalone SystemC + Verilator Unit Test for NS16550A AXI4-Lite RTL
//
// Verifies every behavior relied upon by Linux 8250_pci / 8250_port:
//   1. AXI4-Lite protocol compliance via Xilinx AXILiteProtocolChecker
//   2. Scratchpad (SCR) read/write (16450/16550A check)
//   3. MCR LOOP=1 -> MSR[7:4] modem status loopback probe
//   4. FCR enable -> IIR[7:6]=2'b11 (16550A identification)
//   5. Internal serial loopback (MCR[4]=1): TX shift -> RX shift -> RBR
//   6. THRE interrupt set on IER[1] enable and clear on IIR read
//   7. External pin-level TX/RX (txd -> UartSerialPhy -> rxd) with
//      16-byte FIFO burst (>16 bytes), RDA trigger IRQ, and CTI timeout IRQ.

#define SC_INCLUDE_DYNAMIC_PROCESSES

#include <cassert>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#include "systemc.h"
#include "tlm.h"
#include "tlm_utils/simple_initiator_socket.h"

#include "checkers/pc-axilite.h"
#include "verilated.h"
#include "verilated_vcd_sc.h"

#include "uart_serial_phy.h"

using namespace sc_core;

// 16550A register offsets
static constexpr uint64_t UART_RX  = 0;
static constexpr uint64_t UART_TX  = 0;
static constexpr uint64_t UART_DLL = 0;
static constexpr uint64_t UART_IER = 1;
static constexpr uint64_t UART_DLM = 1;
static constexpr uint64_t UART_IIR = 2;
static constexpr uint64_t UART_FCR = 2;
static constexpr uint64_t UART_LCR = 3;
static constexpr uint64_t UART_MCR = 4;
static constexpr uint64_t UART_LSR = 5;
static constexpr uint64_t UART_MSR = 6;
static constexpr uint64_t UART_SCR = 7;

static AXILitePCConfig make_pc_cfg()
{
    AXILitePCConfig cfg;
    cfg.enable_all_checks();
    return cfg;
}

SC_MODULE(UartUnitTestTop)
{
public:
    tlm_utils::simple_initiator_socket<UartUnitTestTop> bar0_sk;
    tlm_utils::simple_initiator_socket<UartUnitTestTop> cfg_sk;
    tlm_utils::simple_target_socket<UartUnitTestTop> dma_sk;
    tlm_utils::simple_target_socket<UartUnitTestTop> ats_req_sk;
    tlm_utils::simple_initiator_socket<UartUnitTestTop> ats_inv_sk;

    sc_signal<bool> rst;
    sc_signal<bool> irq_sig;

    PciUart16550Rtl dut;
    AXILiteProtocolChecker<4, 32> checker;

    bool passed;

    SC_HAS_PROCESS(UartUnitTestTop);

    UartUnitTestTop(sc_module_name name)
        : sc_module(name),
          bar0_sk("bar0_sk"),
          cfg_sk("cfg_sk"),
          dma_sk("dma_sk"),
          ats_req_sk("ats_req_sk"),
          ats_inv_sk("ats_inv_sk"),
          rst("rst"),
          irq_sig("irq_sig"),
          dut("dut", 115200, true, true),
          checker("checker", make_pc_cfg()),
          passed(false)
    {
        bar0_sk.bind(dut.bar[0]);
        cfg_sk.bind(dut.config);
        dut.dma.bind(dma_sk);
        dut.ats_req.bind(ats_req_sk);
        ats_inv_sk.bind(dut.ats_inv);

        dut.rst(rst);
        dut.irq[0](irq_sig);

        checker.clk(dut.clk);
        checker.resetn(dut.rst_n);
        dut.axi_sigs.connect(checker);

        SC_THREAD(run_tests);
    }

private:
    uint8_t reg_read(uint64_t offset)
    {
        uint8_t val = 0;
        tlm::tlm_generic_payload tr;
        sc_time delay = SC_ZERO_TIME;

        tr.set_command(tlm::TLM_READ_COMMAND);
        tr.set_address(offset);
        tr.set_data_ptr(&val);
        tr.set_data_length(1);
        tr.set_streaming_width(1);
        tr.set_byte_enable_ptr(nullptr);
        tr.set_dmi_allowed(false);
        tr.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);

        bar0_sk->b_transport(tr, delay);
        assert(tr.get_response_status() == tlm::TLM_OK_RESPONSE);
        return val;
    }

    void reg_write(uint64_t offset, uint8_t val)
    {
        tlm::tlm_generic_payload tr;
        sc_time delay = SC_ZERO_TIME;

        tr.set_command(tlm::TLM_WRITE_COMMAND);
        tr.set_address(offset);
        tr.set_data_ptr(&val);
        tr.set_data_length(1);
        tr.set_streaming_width(1);
        tr.set_byte_enable_ptr(nullptr);
        tr.set_dmi_allowed(false);
        tr.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);

        bar0_sk->b_transport(tr, delay);
        assert(tr.get_response_status() == tlm::TLM_OK_RESPONSE);
    }

    void run_tests()
    {
        // Hold reset
        rst.write(true);
        wait(5, SC_US);
        rst.write(false);
        wait(5, SC_US);

        // 1. Scratchpad register check (Linux 8250 autoconfig)
        printf("[TEST 1] SCR register probe...\n");
        reg_write(UART_SCR, 0xA5);
        assert(reg_read(UART_SCR) == 0xA5);
        reg_write(UART_SCR, 0x5A);
        assert(reg_read(UART_SCR) == 0x5A);
        printf("  PASS\n");

        // 2. MCR LOOP modem status probe (Linux 8250 autoconfig)
        printf("[TEST 2] MCR->MSR loopback probe...\n");
        reg_write(UART_MCR, 0x10); // LOOP=1, all modem outputs 0
        assert((reg_read(UART_MSR) & 0xF0) == 0x00);
        reg_write(UART_MCR, 0x1E); // LOOP=1, RTS|OUT1|OUT2=1, DTR=0 (Linux 8250 probe)
        assert((reg_read(UART_MSR) & 0xF0) == 0xD0);
        reg_write(UART_MCR, 0x1F); // LOOP=1, DTR|RTS|OUT1|OUT2=1
        assert((reg_read(UART_MSR) & 0xF0) == 0xF0);
        reg_write(UART_MCR, 0x00);
        printf("  PASS\n");

        // 3. 16550A FIFO identification (FCR -> IIR[7:6] == 2'b11)
        printf("[TEST 3] 16550A FIFO identification...\n");
        reg_write(UART_FCR, 0x01);
        uint8_t iir = reg_read(UART_IIR);
        assert((iir & 0xC0) == 0xC0);
        assert((iir & 0x20) == 0x00); // Not 64-byte 16750
        reg_write(UART_FCR, 0x07);    // Clear FIFOs
        printf("  PASS (IIR=0x%02x)\n", iir);

        // 4. Configure 115200 8N1 (DLL=1, DLM=0, LCR=0x03)
        reg_write(UART_LCR, 0x83); // DLAB=1, 8N1
        reg_write(UART_DLL, 0x01);
        reg_write(UART_DLM, 0x00);
        assert(reg_read(UART_DLL) == 0x01);
        assert(reg_read(UART_DLM) == 0x00);
        reg_write(UART_LCR, 0x03); // DLAB=0, 8N1

        // 5. Internal serial loopback test (Linux 8250 startup check)
        printf("[TEST 4] Internal serial loopback (MCR[4]=1)...\n");
        reg_write(UART_MCR, 0x1A); // LOOP | OUT2 | RTS
        reg_write(UART_TX, 0x5A);
        wait(200, SC_US);
        uint8_t lsr = reg_read(UART_LSR);
        assert((lsr & 0x01) == 0x01); // DR set
        uint8_t lb = reg_read(UART_RX);
        assert(lb == 0x5A);
        reg_write(UART_MCR, 0x0B); // Normal mode, DTR|RTS|OUT2
        printf("  PASS (loopback rx=0x%02x)\n", lb);

        // 6. THRE interrupt set on IER[1] enable & clear on IIR read
        printf("[TEST 5] THRE IRQ set/clear semantics...\n");
        assert(!irq_sig.read());
        reg_write(UART_IER, 0x02); // Enable THRI while TX empty
        assert(irq_sig.read());
        uint8_t iir1 = reg_read(UART_IIR);
        assert((iir1 & 0x0F) == 0x02); // THRE pending
        assert(!irq_sig.read());       // Cleared by reading IIR!
        uint8_t iir2 = reg_read(UART_IIR);
        assert((iir2 & 0x0F) == 0x01); // No IRQ pending
        reg_write(UART_IER, 0x00);
        printf("  PASS (IIR1=0x%02x, IIR2=0x%02x)\n", iir1, iir2);

        // 7. External pin-level TX/RX with 16-byte FIFO + RDA + CTI interrupts
        printf("[TEST 6] Pin-level TXD->PHY->RXD (24 bytes > 16B FIFO, RDA + CTI IRQ)...\n");
        reg_write(UART_FCR, 0x87); // Enable FIFO, clear TX/RX, RX trigger = 8 bytes
        reg_write(UART_IER, 0x05); // Enable RDA/CTI + RLS

        const std::string tx_msg = "PING:RTL_16550A_TEST_01\n";
        const std::string expected_rx = "PONG:RTL_16550A_TEST_01\n";

        // Send all bytes using TX FIFO + THRE polling
        for (size_t i = 0; i < tx_msg.size(); i++) {
            while (!(reg_read(UART_LSR) & 0x20)) { // Wait THRE
                wait(20, SC_US);
            }
            reg_write(UART_TX, static_cast<uint8_t>(tx_msg[i]));
        }

        // Receive reply using real IRQ (RDA + CTI)
        std::string rx_got;
        bool saw_rda = false;
        bool saw_cti = false;
        sc_time deadline = sc_time_stamp() + sc_time(20, SC_MS);

        while (rx_got.size() < expected_rx.size() && sc_time_stamp() < deadline) {
            if (!irq_sig.read()) {
                wait(sc_time(1, SC_MS), irq_sig.posedge_event());
            }
            if (!irq_sig.read()) {
                continue;
            }
            uint8_t cur_iir = reg_read(UART_IIR) & 0x0F;
            if (cur_iir == 0x04) {
                saw_rda = true;
            } else if (cur_iir == 0x0C) {
                saw_cti = true;
            }
            while (reg_read(UART_LSR) & 0x01) {
                rx_got.push_back(static_cast<char>(reg_read(UART_RX)));
            }
        }

        printf("  Received (%zu bytes): \"%s\" (saw_rda=%d, saw_cti=%d)\n",
               rx_got.size(), rx_got.c_str(), saw_rda, saw_cti);
        assert(rx_got == expected_rx);
        assert(saw_rda);
        assert(!irq_sig.read());

        // Short 3-byte reply ("OK\n") to guarantee CTI timeout interrupt fires!
        printf("[TEST 7] Short reply CTI Character Timeout IRQ...\n");
        const std::string short_tx = "SHORT\n";
        for (char c : short_tx) {
            while (!(reg_read(UART_LSR) & 0x20)) {
                wait(20, SC_US);
            }
            reg_write(UART_TX, static_cast<uint8_t>(c));
        }

        std::string short_rx;
        deadline = sc_time_stamp() + sc_time(10, SC_MS);
        while (short_rx.size() < 3 && sc_time_stamp() < deadline) {
            if (!irq_sig.read()) {
                wait(sc_time(1, SC_MS), irq_sig.posedge_event());
            }
            if (!irq_sig.read()) {
                continue;
            }
            uint8_t cur_iir = reg_read(UART_IIR) & 0x0F;
            if (cur_iir == 0x0C) {
                saw_cti = true;
            }
            while (reg_read(UART_LSR) & 0x01) {
                short_rx.push_back(static_cast<char>(reg_read(UART_RX)));
            }
        }
        printf("  Received (%zu bytes): \"%s\" (saw_cti=%d)\n",
               short_rx.size(), short_rx.c_str(), saw_cti);
        assert(short_rx == "OK\n");
        assert(saw_cti);
        assert(!irq_sig.read());

        // Speed benchmark: advance 100 ms of simulated RTL time
        auto t0 = std::chrono::steady_clock::now();
        wait(100, SC_MS);
        auto t1 = std::chrono::steady_clock::now();
        double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        printf("[BENCH] 100 ms RTL simulated time (~184k cycles) took %.1f ms wall time\n", ms);

        passed = true;
        printf("=== ALL 7 STANDALONE 16550A RTL UNIT TESTS PASSED ===\n");
        sc_stop();
    }
};

int sc_main(int argc, char *argv[])
{
    Verilated::commandArgs(argc, argv);
    sc_set_time_resolution(1, SC_PS);

    bool trace_vcd = (argc > 1 && std::strcmp(argv[1], "--vcd") == 0);
    if (trace_vcd) {
        Verilated::traceEverOn(true);
    }

    UartUnitTestTop top("top");

    VerilatedVcdSc *tfp = nullptr;
    if (trace_vcd) {
        sc_start(SC_ZERO_TIME);
        tfp = new VerilatedVcdSc;
        top.dut.rtl.trace(tfp, 99);
        tfp->open("test_uart_rtl.vcd");
    }

    sc_start();

    if (tfp) {
        tfp->close();
        delete tfp;
    }

    return top.passed ? 0 : 1;
}
