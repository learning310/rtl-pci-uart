// SPDX-License-Identifier: MIT
//
// Standalone SystemC + Verilator Unit Test for NS16550A AXI4-Lite RTL
//
// Verifies behaviors relied upon by Linux 8250_pci / 8250_port and NS16550A:
//   1. Scratchpad (SCR) read/write (16450/16550A check)
//   2. MCR LOOP=1 -> MSR[7:4] modem status loopback probe
//   3. FCR enable -> IIR[7:6]=2'b11 (16550A identification) & DLL/DLM readback
//   4. Internal serial loopback (MCR[4]=1): TX shift -> RX shift -> RBR
//   5. THRE interrupt set on IER[1] enable and clear on IIR read
//   6. External pin-level TX/RX with real 16-byte TX FIFO burst & RDA IRQ
//   7. Short reply CTI Character Timeout IRQ
//   8. RX FIFO 16-byte full capacity, 17th-byte Overrun (OE), & 16450 mode
//   9. Non-8N1 frame formats (5/6/7-bit, Odd/Even/Mark/Space parity, 1.5/2 stop)
//  10. Interrupt priority arbitration (RDA > THRE > MSI)
//  11. Post-reset clean MSR[3:0] deltas, no spurious MSI IRQ, real MSI & pins
//  12. LSR PE/FE/BI, RXFE, and RLS IRQ clearing on LSR read & no sticky leak
//  13. Dynamic baud rate switch (slow -> fast) baud_cnt reload
//  14. TX start-bit width accuracy at divisor > 1 (9600 baud)
//  15. FCR[2] TX FIFO clear boundary race at TX_STOP -> TX_START/TX_IDLE
//  16. AXI4-Lite WSTRB, word-aligned/multi-byte lanes, & BAR offset bounds
//  17. Multi-vector MSI-X per-cause IRQ routing & rising-edge counting

#define SC_INCLUDE_DYNAMIC_PROCESSES

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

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

    tlm_utils::simple_initiator_socket<UartUnitTestTop> bar0_msix_sk;
    tlm_utils::simple_initiator_socket<UartUnitTestTop> cfg_msix_sk;
    tlm_utils::simple_target_socket<UartUnitTestTop> dma_msix_sk;
    tlm_utils::simple_target_socket<UartUnitTestTop> ats_req_msix_sk;
    tlm_utils::simple_initiator_socket<UartUnitTestTop> ats_inv_msix_sk;

    sc_signal<bool> rst;
    sc_signal<bool> irq_sig;
    sc_signal<bool> irq_msix_sig[4];

    PciUart16550Rtl dut;
    PciUart16550Rtl dut_msix;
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
          bar0_msix_sk("bar0_msix_sk"),
          cfg_msix_sk("cfg_msix_sk"),
          dma_msix_sk("dma_msix_sk"),
          ats_req_msix_sk("ats_req_msix_sk"),
          ats_inv_msix_sk("ats_inv_msix_sk"),
          rst("rst"),
          irq_sig("irq_sig"),
          dut("dut", 115200, true, false),
          dut_msix("dut_msix", 115200, false, false, 1, 4),
          checker("checker", make_pc_cfg()),
          passed(false),
          cur_test_fails(0),
          total_tests(0),
          failed_tests(0),
          watch_fcr_race(false),
          txd_at_negedge(true),
          fcr_race_leaked(false)
    {
        rst.write(true);

        bar0_sk.bind(dut.bar[0]);
        cfg_sk.bind(dut.config);
        dut.dma.bind(dma_sk);
        dut.ats_req.bind(ats_req_sk);
        ats_inv_sk.bind(dut.ats_inv);

        dut.rst(rst);
        dut.irq[0](irq_sig);

        bar0_msix_sk.bind(dut_msix.bar[0]);
        cfg_msix_sk.bind(dut_msix.config);
        dut_msix.dma.bind(dma_msix_sk);
        dut_msix.ats_req.bind(ats_req_msix_sk);
        ats_inv_msix_sk.bind(dut_msix.ats_inv);

        dut_msix.rst(rst);
        for (int i = 0; i < 4; i++) {
            dut_msix.irq[i](irq_msix_sig[i]);
        }

        checker.clk(dut.clk);
        checker.resetn(dut.rst_n);
        dut.axi_sigs.connect(checker);

        SC_METHOD(sample_txd_negedge);
        sensitive << dut.clk.negedge_event();
        dont_initialize();

        SC_METHOD(check_fcr_race_on_bvalid);
        sensitive << dut.axi_sigs.bvalid.posedge_event();
        dont_initialize();

        SC_THREAD(run_tests);
    }

private:
    int cur_test_fails;
    int total_tests;
    int failed_tests;
    std::vector<std::string> failed_names;

    // Monitors for TEST 15 (FCR[2] tx_fifo_clr boundary race)
    bool watch_fcr_race;
    bool txd_at_negedge;
    bool fcr_race_leaked;

    void sample_txd_negedge()
    {
        txd_at_negedge = dut.sig_txd.read();
    }

    void check_fcr_race_on_bvalid()
    {
        if (watch_fcr_race && txd_at_negedge && !dut.sig_txd.read()) {
            fcr_race_leaked = true;
        }
    }

    // Always-enabled check helpers (unaffected by -DNDEBUG)
    void check_cond(bool cond, const char *file, int line, const char *msg)
    {
        if (!cond) {
            cur_test_fails++;
            printf("  [FAIL] %s:%d: %s\n", file, line, msg);
        }
    }

    void check_eq_u8(uint8_t got, uint8_t exp, const char *file, int line, const char *expr)
    {
        if (got != exp) {
            cur_test_fails++;
            printf("  [FAIL] %s:%d: %s -> got 0x%02x, expected 0x%02x\n",
                   file, line, expr, got, exp);
        }
    }

    void begin_test(const char *name)
    {
        cur_test_fails = 0;
        total_tests++;
        printf("\n[%s]\n", name);
    }

    void end_test(const char *name)
    {
        if (cur_test_fails == 0) {
            printf("  -> PASS\n");
        } else {
            failed_tests++;
            failed_names.push_back(name);
            printf("  -> FAIL (%d check(s) failed)\n", cur_test_fails);
        }
    }

#define CHECK(cond, msg) check_cond((cond), __FILE__, __LINE__, (msg))
#define CHECK_EQ8(got, exp, expr) check_eq_u8((got), (exp), __FILE__, __LINE__, (expr))

    tlm::tlm_response_status bus_access_on(
        tlm_utils::simple_initiator_socket<UartUnitTestTop> &sk,
        tlm::tlm_command cmd,
        uint64_t offset,
        uint8_t *data,
        unsigned int len,
        uint8_t *be = nullptr,
        unsigned int be_len = 0)
    {
        tlm::tlm_generic_payload tr;
        sc_time delay = SC_ZERO_TIME;

        tr.set_command(cmd);
        tr.set_address(offset);
        tr.set_data_ptr(data);
        tr.set_data_length(len);
        tr.set_streaming_width(len);
        tr.set_byte_enable_ptr(be);
        tr.set_byte_enable_length(be_len);
        tr.set_dmi_allowed(false);
        tr.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);

        sk->b_transport(tr, delay);
        return tr.get_response_status();
    }

    tlm::tlm_response_status bus_access(tlm::tlm_command cmd,
                                        uint64_t offset,
                                        uint8_t *data,
                                        unsigned int len,
                                        uint8_t *be = nullptr,
                                        unsigned int be_len = 0)
    {
        return bus_access_on(bar0_sk, cmd, offset, data, len, be, be_len);
    }

    uint8_t msix_reg_read(uint64_t offset)
    {
        uint8_t val = 0;
        auto resp = bus_access_on(bar0_msix_sk, tlm::TLM_READ_COMMAND, offset, &val, 1);
        CHECK(resp == tlm::TLM_OK_RESPONSE, "msix_reg_read TLM_OK_RESPONSE");
        return val;
    }

    void msix_reg_write(uint64_t offset, uint8_t val)
    {
        auto resp = bus_access_on(bar0_msix_sk, tlm::TLM_WRITE_COMMAND, offset, &val, 1);
        CHECK(resp == tlm::TLM_OK_RESPONSE, "msix_reg_write TLM_OK_RESPONSE");
    }

    uint8_t reg_read(uint64_t offset)
    {
        uint8_t val = 0;
        auto resp = bus_access(tlm::TLM_READ_COMMAND, offset, &val, 1);
        CHECK(resp == tlm::TLM_OK_RESPONSE, "reg_read TLM_OK_RESPONSE");
        return val;
    }

    void reg_write(uint64_t offset, uint8_t val)
    {
        auto resp = bus_access(tlm::TLM_WRITE_COMMAND, offset, &val, 1);
        CHECK(resp == tlm::TLM_OK_RESPONSE, "reg_write TLM_OK_RESPONSE");
    }

    void reset_uart_defaults()
    {
        reg_write(UART_IER, 0x00);
        reg_write(UART_MCR, 0x00);
        reg_write(UART_LCR, 0x83);
        reg_write(UART_DLL, 0x01);
        reg_write(UART_DLM, 0x00);
        reg_write(UART_LCR, 0x03);
        reg_write(UART_FCR, 0x07); // Enable + clear TX/RX FIFOs
        (void)reg_read(UART_LSR);
        (void)reg_read(UART_MSR);
        (void)reg_read(UART_IIR);
    }

    bool wait_temt(sc_time timeout)
    {
        sc_time deadline = sc_time_stamp() + timeout;
        while (sc_time_stamp() < deadline) {
            if (reg_read(UART_LSR) & 0x40) {
                return true;
            }
            wait(20, SC_US);
        }
        return (reg_read(UART_LSR) & 0x40) != 0;
    }

    static uint8_t even_parity_7b(uint8_t data7)
    {
        uint8_t p = 0;
        for (int i = 0; i < 7; i++) {
            p ^= (data7 >> i) & 1U;
        }
        return p;
    }

    void run_tests()
    {
        // Hold reset
        rst.write(true);
        wait(5, SC_US);
        rst.write(false);
        wait(5, SC_US);

        // =====================================================================
        // TEST 11: Post-reset clean MSR[3:0] deltas & MSI IRQ (run before any MSR read)
        // =====================================================================
        {
            const char *tname = "TEST 11 Post-reset clean MSR deltas & MSI IRQ";
            begin_test(tname);

            // External CTS_n=0, DSR_n=0, RI_n=1, DCD_n=1 are static from t=0.
            // No modem line changed after reset, so enabling MSI must NOT fire
            // a spurious IRQ and MSR[3:0] delta bits must all be 0.
            CHECK(!irq_sig.read(), "irq must be low right after reset");
            reg_write(UART_IER, 0x08); // Enable Modem Status Interrupt (MSI)
            CHECK(!irq_sig.read(), "enabling MSI right after reset must NOT fire spurious IRQ");

            uint8_t msr_after_rst = reg_read(UART_MSR);
            CHECK_EQ8(msr_after_rst & 0xF0, 0x30, "MSR[7:4] after reset (CTS=1,DSR=1,RI=0,DCD=0)");
            CHECK_EQ8(msr_after_rst & 0x0F, 0x00, "MSR[3:0] deltas after reset must be 0");
            CHECK(!irq_sig.read(), "irq cleared after MSR read");

            // Real external modem pin transitions + TERI trailing-edge semantics
            dut.sig_cts_n.write(true); // CTS 1 -> 0
            wait(3, SC_US);
            CHECK(irq_sig.read(), "CTS change must assert MSI IRQ");
            CHECK_EQ8(reg_read(UART_IIR) & 0x0F, 0x00, "IIR must report MSI (0x00)");
            uint8_t msr_cts = reg_read(UART_MSR);
            CHECK_EQ8(msr_cts & 0x11, 0x01, "CTS=0 and DCTS=1");
            CHECK(!irq_sig.read(), "reading MSR must clear MSI IRQ");

            // RI rising edge (ri_n 1 -> 0, MSR.RI 0 -> 1) must NOT set TERI
            dut.sig_ri_n.write(false);
            wait(3, SC_US);
            CHECK(!irq_sig.read(), "RI rising edge must NOT trigger TERI MSI IRQ");
            CHECK_EQ8(reg_read(UART_MSR) & 0x44, 0x40, "RI=1 and TERI=0 on rising edge");

            // RI trailing edge (ri_n 0 -> 1, MSR.RI 1 -> 0) MUST set TERI
            dut.sig_ri_n.write(true);
            wait(3, SC_US);
            CHECK(irq_sig.read(), "RI trailing edge must trigger TERI MSI IRQ");
            CHECK_EQ8(reg_read(UART_MSR) & 0x44, 0x04, "RI=0 and TERI=1 on trailing edge");
            CHECK(!irq_sig.read(), "reading MSR clears TERI IRQ");

            // Restore CTS_n default & check DTR/RTS external pin polarity + LOOP isolation
            dut.sig_cts_n.write(false);
            wait(3, SC_US);
            (void)reg_read(UART_MSR);
            reg_write(UART_IER, 0x00);

            reg_write(UART_MCR, 0x03);
            CHECK(!dut.sig_dtr_n.read() && !dut.sig_rts_n.read(), "DTR_n & RTS_n active-low when MCR[1:0]=11");
            reg_write(UART_MCR, 0x13);
            CHECK(dut.sig_dtr_n.read() && dut.sig_rts_n.read(), "DTR_n & RTS_n forced high in LOOP mode");
            reg_write(UART_MCR, 0x00);
            (void)reg_read(UART_MSR);

            end_test(tname);
        }

        // =====================================================================
        // TEST 1: Scratchpad register check (Linux 8250 autoconfig)
        // =====================================================================
        {
            const char *tname = "TEST 1 SCR register probe";
            begin_test(tname);
            reg_write(UART_SCR, 0xA5);
            CHECK_EQ8(reg_read(UART_SCR), 0xA5, "SCR == 0xA5");
            reg_write(UART_SCR, 0x5A);
            CHECK_EQ8(reg_read(UART_SCR), 0x5A, "SCR == 0x5A");
            end_test(tname);
        }

        // =====================================================================
        // TEST 2: MCR LOOP modem status probe (Linux 8250 autoconfig)
        // =====================================================================
        {
            const char *tname = "TEST 2 MCR->MSR loopback probe";
            begin_test(tname);
            reg_write(UART_MCR, 0x10); // LOOP=1, all modem outputs 0
            CHECK_EQ8(reg_read(UART_MSR) & 0xF0, 0x00, "MCR=0x10 -> MSR[7:4]==0x00");
            reg_write(UART_MCR, 0x1E); // LOOP=1, RTS|OUT1|OUT2=1, DTR=0
            CHECK_EQ8(reg_read(UART_MSR) & 0xF0, 0xD0, "MCR=0x1E -> MSR[7:4]==0xD0");
            reg_write(UART_MCR, 0x1F); // LOOP=1, DTR|RTS|OUT1|OUT2=1
            CHECK_EQ8(reg_read(UART_MSR) & 0xF0, 0xF0, "MCR=0x1F -> MSR[7:4]==0xF0");
            reg_write(UART_MCR, 0x00);
            (void)reg_read(UART_MSR);
            end_test(tname);
        }

        // =====================================================================
        // TEST 3: 16550A FIFO identification & DLL/DLM readback
        // =====================================================================
        {
            const char *tname = "TEST 3 16550A FIFO identification & DLL/DLM";
            begin_test(tname);
            reg_write(UART_FCR, 0x01);
            uint8_t iir = reg_read(UART_IIR);
            CHECK_EQ8(iir & 0xC0, 0xC0, "IIR[7:6] == 2'b11 (FIFO enabled)");
            CHECK_EQ8(iir & 0x20, 0x00, "IIR[5] == 0 (not 64B 16750)");
            reg_write(UART_FCR, 0x07);

            // Configure 115200 8N1
            reg_write(UART_LCR, 0x83);
            reg_write(UART_DLL, 0x01);
            reg_write(UART_DLM, 0x00);
            CHECK_EQ8(reg_read(UART_DLL), 0x01, "DLL == 0x01");
            CHECK_EQ8(reg_read(UART_DLM), 0x00, "DLM == 0x00");
            reg_write(UART_LCR, 0x03);
            end_test(tname);
        }

        // =====================================================================
        // TEST 4: Internal serial loopback (MCR[4]=1)
        // =====================================================================
        {
            const char *tname = "TEST 4 Internal serial loopback (MCR[4]=1)";
            begin_test(tname);
            reg_write(UART_MCR, 0x1A); // LOOP | OUT2 | RTS
            reg_write(UART_TX, 0x5A);
            wait(200, SC_US);
            CHECK(dut.sig_txd.read(), "external txd must stay high during LOOP");
            uint8_t lsr = reg_read(UART_LSR);
            CHECK_EQ8(lsr & 0x1F, 0x01, "LSR DR=1 and no error bits");
            uint8_t lb = reg_read(UART_RX);
            CHECK_EQ8(lb, 0x5A, "loopback rx == 0x5A");
            CHECK_EQ8(reg_read(UART_LSR) & 0x01, 0x00, "DR cleared after RBR read");
            reg_write(UART_MCR, 0x0B);
            end_test(tname);
        }

        // =====================================================================
        // TEST 5: THRE IRQ set on IER[1] enable & clear on IIR read
        // =====================================================================
        {
            const char *tname = "TEST 5 THRE IRQ set/clear semantics";
            begin_test(tname);
            CHECK(!irq_sig.read(), "irq initially low");
            reg_write(UART_IER, 0x02); // Enable THRI while TX empty
            CHECK(irq_sig.read(), "irq high on IER[1] enable while THRE=1");
            uint8_t iir1 = reg_read(UART_IIR);
            CHECK_EQ8(iir1 & 0x0F, 0x02, "IIR reports THRE (0x02)");
            CHECK(!irq_sig.read(), "irq cleared after reading IIR");
            uint8_t iir2 = reg_read(UART_IIR);
            CHECK_EQ8(iir2 & 0x0F, 0x01, "IIR reports no IRQ pending (0x01)");
            reg_write(UART_IER, 0x00);
            end_test(tname);
        }

        // =====================================================================
        // TEST 6: Pin-level TXD->PHY->RXD with REAL 16-byte TX FIFO burst & RDA
        // =====================================================================
        {
            const char *tname = "TEST 6 Pin-level 16B TX FIFO burst + RDA IRQ";
            begin_test(tname);
            reg_write(UART_FCR, 0x87); // Enable FIFO, clear TX/RX, RX trigger = 8
            reg_write(UART_IER, 0x05); // Enable RDA/CTI + RLS

            const std::string tx_msg = "PING:RTL_16550A_TEST_01\n";
            const std::string expected_rx = "PONG:RTL_16550A_TEST_01\n";

            // True 16-byte FIFO burst writes (matches Linux 8250 tx_loadsz=16)
            size_t sent = 0;
            bool saw_thre_low = false;
            bool saw_temt_low_while_thre_high = false;
            while (sent < tx_msg.size()) {
                while (!(reg_read(UART_LSR) & 0x20)) {
                    wait(20, SC_US);
                }
                size_t burst = std::min<size_t>(16, tx_msg.size() - sent);
                for (size_t k = 0; k < burst; k++) {
                    reg_write(UART_TX, static_cast<uint8_t>(tx_msg[sent++]));
                }
                if (burst >= 2 && !(reg_read(UART_LSR) & 0x20)) {
                    saw_thre_low = true;
                }
            }
            CHECK(saw_thre_low, "THRE must drop to 0 during 16B TX FIFO burst");

            sc_time tx_wait_end = sc_time_stamp() + sc_time(5, SC_MS);
            while (sc_time_stamp() < tx_wait_end) {
                uint8_t lsr = reg_read(UART_LSR);
                if ((lsr & 0x20) && !(lsr & 0x40)) {
                    saw_temt_low_while_thre_high = true;
                }
                if (lsr & 0x40) {
                    break;
                }
                wait(10, SC_US);
            }
            CHECK(saw_temt_low_while_thre_high, "THRE must assert before TEMT while TSR shifts last byte");

            std::string rx_got;
            bool saw_rda = false;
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
                }
                while (reg_read(UART_LSR) & 0x01) {
                    rx_got.push_back(static_cast<char>(reg_read(UART_RX)));
                }
            }

            CHECK(rx_got == expected_rx, "24-byte reply matches expected");
            CHECK(saw_rda, "RDA IRQ observed");
            CHECK(!irq_sig.read(), "IRQ deasserted after draining RX FIFO");
            end_test(tname);
        }

        // =====================================================================
        // TEST 7: Short reply CTI Character Timeout IRQ (own saw_cti flag)
        // =====================================================================
        {
            const char *tname = "TEST 7 Short reply CTI Character Timeout IRQ";
            begin_test(tname);
            const std::string short_tx = "SHORT\n";
            while (!(reg_read(UART_LSR) & 0x20)) {
                wait(20, SC_US);
            }
            for (char c : short_tx) {
                reg_write(UART_TX, static_cast<uint8_t>(c));
            }

            std::string short_rx;
            bool saw_cti = false;
            sc_time deadline = sc_time_stamp() + sc_time(10, SC_MS);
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
            CHECK(short_rx == "OK\n", "short reply == \"OK\\n\"");
            CHECK(saw_cti, "CTI IRQ (0x0C) observed");
            CHECK(!irq_sig.read(), "IRQ deasserted after draining RX FIFO");
            end_test(tname);
        }

        // =====================================================================
        // TEST 8: RX FIFO 16-byte capacity, 17th-byte Overrun (OE), & 16450 mode
        // =====================================================================
        {
            const char *tname = "TEST 8 RX FIFO 16B full + Overrun (OE) + 16450 non-FIFO mode";
            begin_test(tname);
            reset_uart_defaults();

            reg_write(UART_FCR, 0xC7); // Trigger level = 14
            reg_write(UART_IER, 0x05); // RDA + RLS

            for (int i = 0; i < 17; i++) {
                dut.phy.queue_rx_byte(static_cast<uint8_t>(0x30 + i));
            }
            wait(2200, SC_US);

            CHECK(irq_sig.read(), "IRQ asserted on RX overrun + full");
            CHECK_EQ8(reg_read(UART_IIR) & 0x0F, 0x06, "RLS (OE) has priority over RDA");
            uint8_t lsr_oe = reg_read(UART_LSR);
            CHECK((lsr_oe & 0x02) != 0, "LSR.OE set on 17th byte");
            CHECK_EQ8(reg_read(UART_LSR) & 0x02, 0x00, "LSR.OE cleared after LSR read");
            CHECK_EQ8(reg_read(UART_IIR) & 0x0F, 0x04, "After OE cleared, IIR reports RDA (0x04)");

            for (int i = 0; i < 16; i++) {
                CHECK((reg_read(UART_LSR) & 0x01) != 0, "DR=1 while draining 16 bytes");
                CHECK_EQ8(reg_read(UART_RX), static_cast<uint8_t>(0x30 + i), "FIFO byte matches");
            }
            CHECK_EQ8(reg_read(UART_LSR) & 0x01, 0x00, "RX FIFO empty after 16 reads");
            CHECK(!irq_sig.read(), "IRQ cleared after draining RX FIFO");

            // 16450 non-FIFO mode (FCR[0]=0)
            reg_write(UART_FCR, 0x00);
            CHECK_EQ8(reg_read(UART_IIR) & 0xC0, 0x00, "16450 mode: IIR[7:6] == 2'b00");
            dut.phy.queue_rx_byte(0xAA);
            dut.phy.queue_rx_byte(0xBB);
            wait(400, SC_US);
            uint8_t lsr_16450 = reg_read(UART_LSR);
            CHECK((lsr_16450 & 0x03) == 0x03, "16450 mode: DR=1 and OE=1 on 2nd byte");
            CHECK_EQ8(lsr_16450 & 0x80, 0x00, "16450 mode: LSR[7] (RXFE) always 0");
            (void)reg_read(UART_RX);
            CHECK_EQ8(reg_read(UART_LSR) & 0x01, 0x00, "16450 mode holds only 1 byte");

            reset_uart_defaults();
            end_test(tname);
        }

        // =====================================================================
        // TEST 9: Non-8N1 frame formats (5/6/7-bit, Odd/Even/Mark/Space, 2 stop)
        // =====================================================================
        {
            const char *tname = "TEST 9 Non-8N1 frame formats (5/6/7-bit, parities, 1.5/2 stop)";
            begin_test(tname);
            reset_uart_defaults();
            reg_write(UART_MCR, 0x10); // Internal loopback

            struct FrameCase {
                uint8_t lcr;
                uint8_t tx;
                uint8_t expected_rx;
                const char *desc;
            };
            const FrameCase cases[] = {
                {0x00, 0xFF, 0x1F, "5N1 (5-bit mask 0x1F)"},
                {0x04, 0x15, 0x15, "5N1.5 (5-bit, 1.5 stop)"},
                {0x09, 0xFF, 0x3F, "6O1 (6-bit, Odd parity)"},
                {0x1A, 0x55, 0x55, "7E1 (7-bit, Even parity)"},
                {0x2B, 0xA5, 0xA5, "8M1 (8-bit, Mark parity)"},
                {0x3F, 0x5A, 0x5A, "8S2 (8-bit, Space parity, 2 stop)"},
            };

            for (const auto &fc : cases) {
                reg_write(UART_FCR, 0x07);
                reg_write(UART_LCR, fc.lcr);
                reg_write(UART_TX, fc.tx);
                wait(250, SC_US);
                uint8_t lsr = reg_read(UART_LSR);
                CHECK((lsr & 0x1F) == 0x01, fc.desc);
                uint8_t rx = reg_read(UART_RX);
                CHECK_EQ8(rx, fc.expected_rx, fc.desc);
            }

            reset_uart_defaults();
            end_test(tname);
        }

        // =====================================================================
        // TEST 10: Interrupt priority arbitration (RDA > THRE > MSI)
        // =====================================================================
        {
            const char *tname = "TEST 10 Interrupt priority arbitration (RDA > THRE > MSI)";
            begin_test(tname);
            reset_uart_defaults();

            reg_write(UART_FCR, 0x07); // trigger = 1 byte
            reg_write(UART_IER, 0x0F); // RDA | THRE | RLS | MSI

            dut.sig_cts_n.write(true);
            dut.phy.queue_rx_byte('Q');
            wait(250, SC_US);

            CHECK_EQ8(reg_read(UART_IIR) & 0x0F, 0x04, "RDA (0x04) beats THRE & MSI");
            CHECK_EQ8(reg_read(UART_RX), 'Q', "Drain RX byte to clear RDA");
            CHECK_EQ8(reg_read(UART_IIR) & 0x0F, 0x02, "THRE (0x02) still pending and beats MSI");
            CHECK_EQ8(reg_read(UART_IIR) & 0x0F, 0x00, "MSI (0x00) reported after THRE cleared");
            (void)reg_read(UART_MSR);
            CHECK_EQ8(reg_read(UART_IIR) & 0x0F, 0x01, "No IRQ pending after MSR read");
            CHECK(!irq_sig.read(), "IRQ deasserted");

            dut.sig_cts_n.write(false);
            wait(2, SC_US);
            reset_uart_defaults();
            end_test(tname);
        }

        // =====================================================================
        // TEST 12: LSR PE/FE/BI, RXFE, and RLS IRQ clearing on LSR read
        // =====================================================================
        {
            const char *tname = "TEST 12 LSR PE/FE/BI, RXFE, & RLS IRQ clear on LSR read";
            begin_test(tname);
            reset_uart_defaults();

            // Part A: Parity Error (PE) using 7E1 on RTL + 8N1 PHY byte injection
            reg_write(UART_LCR, 0x1A); // 7-bit, Even parity, 1 stop
            reg_write(UART_FCR, 0x07); // FIFO enabled & cleared
            reg_write(UART_IER, 0x04); // ONLY RLSI enabled

            uint8_t data7 = 0x55;
            uint8_t bad_pe_wire = data7 | static_cast<uint8_t>((even_parity_7b(data7) ^ 1U) << 7);
            dut.phy.queue_rx_byte(bad_pe_wire);
            wait(300, SC_US);

            CHECK(irq_sig.read(), "Part A (PE): RLS IRQ must assert on parity error");
            CHECK_EQ8(reg_read(UART_IIR) & 0x0F, 0x06, "Part A (PE): IIR must report RLS (0x06)");

            uint8_t lsr1 = reg_read(UART_LSR);
            CHECK((lsr1 & 0x01) != 0, "Part A (PE): 1st LSR read has DR=1");
            CHECK((lsr1 & 0x04) != 0, "Part A (PE): 1st LSR read has PE=1");
            CHECK((lsr1 & 0x80) != 0, "Part A (PE): 1st LSR read has RXFE=1");

            // Reading LSR MUST clear PE, RXFE (no subsequent error), and RLS IRQ before RBR!
            CHECK(!irq_sig.read(), "Part A (PE): RLS IRQ must clear immediately on LSR read (before RBR)");
            CHECK_EQ8(reg_read(UART_IIR) & 0x0F, 0x01, "Part A (PE): IIR reports no IRQ after LSR read");
            uint8_t lsr2 = reg_read(UART_LSR);
            CHECK_EQ8(lsr2 & 0x04, 0x00, "Part A (PE): 2nd LSR read (before RBR) must have PE=0");
            CHECK_EQ8(lsr2 & 0x80, 0x00, "Part A (PE): 2nd LSR read clears RXFE when no subsequent error");
            CHECK_EQ8(lsr2 & 0x01, 0x01, "Part A (PE): DR still 1 until RBR is read");
            CHECK_EQ8(reg_read(UART_RX), data7, "Part A (PE): RBR returns masked 7-bit data");

            // Part B1: Popping erroneous byte 0 without reading LSR must NOT leak PE onto valid byte 1
            uint8_t good_data7 = 0x2A;
            uint8_t good_pe_wire = good_data7 | static_cast<uint8_t>(even_parity_7b(good_data7) << 7);
            dut.phy.queue_rx_byte(bad_pe_wire);
            dut.phy.queue_rx_byte(good_pe_wire);
            wait(500, SC_US);

            CHECK_EQ8(reg_read(UART_RX), data7, "Part B1: popped bad byte 0 without reading LSR");
            uint8_t lsr_good = reg_read(UART_LSR);
            CHECK_EQ8(lsr_good & 0x01, 0x01, "Part B1: DR=1 for valid byte 1");
            CHECK_EQ8(lsr_good & 0x04, 0x00, "Part B1: valid byte 1 must NOT inherit stale PE=1");
            CHECK_EQ8(lsr_good & 0x80, 0x00, "Part B1: RXFE=0 when only valid byte remains");
            CHECK_EQ8(reg_read(UART_RX), good_data7, "Part B1: popped valid byte 1");

            // Part B2: Two consecutive erroneous bytes -> RXFE stays 1 after 1st LSR read, clears on 2nd
            dut.phy.queue_rx_byte(bad_pe_wire);
            dut.phy.queue_rx_byte(bad_pe_wire);
            wait(500, SC_US);

            uint8_t lsr_m1 = reg_read(UART_LSR);
            CHECK((lsr_m1 & 0x84) == 0x84, "Part B2: 1st LSR read shows PE=1 & RXFE=1");
            CHECK(!irq_sig.read(), "Part B2: RLS IRQ clears after reading LSR for byte 0");
            uint8_t lsr_m2 = reg_read(UART_LSR);
            CHECK_EQ8(lsr_m2 & 0x04, 0x00, "Part B2: byte 0 PE cleared");
            CHECK_EQ8(lsr_m2 & 0x80, 0x80, "Part B2: RXFE stays 1 while byte 1 still has error");
            CHECK_EQ8(reg_read(UART_RX), data7, "Part B2: pop byte 0 -> byte 1 becomes head");
            CHECK(irq_sig.read(), "Part B2: byte 1 reaching head re-asserts RLS IRQ");
            CHECK((reg_read(UART_LSR) & 0x84) == 0x84, "Part B2: LSR shows PE=1 & RXFE=1 for byte 1");
            CHECK(!irq_sig.read(), "Part B2: RLS IRQ cleared after LSR read for byte 1");
            CHECK_EQ8(reg_read(UART_LSR) & 0x84, 0x00, "Part B2: PE=0 & RXFE=0 once last error cleared");
            CHECK_EQ8(reg_read(UART_RX), data7, "Part B2: pop byte 1");

            // Part C: Framing Error (FE) via 7N1 + 8N1 PHY byte with bit7=0
            reg_write(UART_LCR, 0x02); // 7-bit, No parity, 1 stop
            reg_write(UART_FCR, 0x07);
            dut.phy.queue_rx_byte(0x55);
            wait(300, SC_US);

            CHECK(irq_sig.read(), "Part C (FE): RLS IRQ must assert on framing error");
            CHECK((reg_read(UART_LSR) & 0x08) != 0, "Part C (FE): 1st LSR read has FE=1");
            CHECK(!irq_sig.read(), "Part C (FE): RLS IRQ must clear on LSR read (before RBR)");
            CHECK_EQ8(reg_read(UART_LSR) & 0x08, 0x00, "Part C (FE): 2nd LSR read must have FE=0");
            CHECK_EQ8(reg_read(UART_RX), 0x55, "Part C (FE): RBR returns 0x55");

            // Part D: Break Interrupt (BI) via LOOP + LCR[6] Set Break
            reg_write(UART_LCR, 0x03); // 8N1
            reg_write(UART_FCR, 0x07);
            reg_write(UART_MCR, 0x10); // LOOP=1
            reg_write(UART_LCR, 0x43); // Set Break = 1
            wait(180, SC_US);
            reg_write(UART_LCR, 0x03); // Clear Break
            wait(50, SC_US);

            CHECK(irq_sig.read(), "Part D (BI): RLS IRQ must assert on Break");
            CHECK((reg_read(UART_LSR) & 0x10) != 0, "Part D (BI): 1st LSR read has BI=1");
            CHECK(!irq_sig.read(), "Part D (BI): RLS IRQ must clear on LSR read (before RBR)");
            CHECK_EQ8(reg_read(UART_LSR) & 0x10, 0x00, "Part D (BI): 2nd LSR read must have BI=0");
            CHECK_EQ8(reg_read(UART_RX), 0x00, "Part D (BI): Break pushes 0x00 into RBR");

            // Part D2: Break under Odd parity (8O1) must set BI=1 without spurious PE=1
            reg_write(UART_LCR, 0x0B); // 8-bit, Odd parity, 1 stop
            reg_write(UART_FCR, 0x07);
            reg_write(UART_MCR, 0x10); // LOOP=1
            reg_write(UART_LCR, 0x4B); // Set Break = 1
            wait(200, SC_US);
            reg_write(UART_LCR, 0x0B); // Clear Break
            wait(50, SC_US);

            CHECK(irq_sig.read(), "Part D2 (BI+8O1): RLS IRQ must assert on Break");
            uint8_t lsr_brk_odd = reg_read(UART_LSR);
            CHECK_EQ8(lsr_brk_odd & 0x1D, 0x11, "Part D2 (BI+8O1): BI=1, FE=0, PE=0, DR=1");
            CHECK(!irq_sig.read(), "Part D2 (BI+8O1): RLS IRQ clears on LSR read");
            CHECK_EQ8(reg_read(UART_RX), 0x00, "Part D2 (BI+8O1): Break pushes 0x00 into RBR");

            reset_uart_defaults();
            end_test(tname);
        }

        // =====================================================================
        // TEST 13: Dynamic baud switch slow(300)->fast(115200) baud_cnt reload
        // =====================================================================
        {
            const char *tname = "TEST 13 Dynamic baud switch slow(300)->fast(115200)";
            begin_test(tname);
            reset_uart_defaults();

            // Program 300 baud (divisor = 384 = 0x0180) and let baud_cnt load
            reg_write(UART_LCR, 0x83);
            reg_write(UART_DLL, 0x80);
            reg_write(UART_DLM, 0x01);
            reg_write(UART_LCR, 0x03);
            wait(3, SC_US);

            // Switch immediately to 115200 baud (divisor = 1) and transmit 'Z'
            reg_write(UART_LCR, 0x83);
            reg_write(UART_DLL, 0x01);
            reg_write(UART_DLM, 0x00);
            reg_write(UART_LCR, 0x03);

            size_t hist_before = dut.phy.rx_history.size();
            sc_time t_start = sc_time_stamp();
            reg_write(UART_TX, 'Z');

            bool done = wait_temt(sc_time(1, SC_MS));
            sc_time elapsed = sc_time_stamp() - t_start;
            CHECK(done, "TEMT asserted within 1 ms");
            if (elapsed > sc_time(130, SC_US)) {
                printf("    Observed TX duration = %s (expected ~87 us)\n",
                       elapsed.to_string().c_str());
            }
            CHECK(elapsed <= sc_time(130, SC_US),
                  "TX duration after slow->fast baud switch must be <= 130 us");

            wait(50, SC_US);
            bool phy_decoded_z = (dut.phy.rx_history.size() > hist_before) &&
                                 (dut.phy.rx_history.back() == 'Z');
            CHECK(phy_decoded_z, "115200 PHY must cleanly decode first byte 'Z' after baud switch");

            reset_uart_defaults();
            end_test(tname);
        }

        // =====================================================================
        // TEST 14: TX start-bit width accuracy at divisor > 1 (9600 baud, div=12)
        // =====================================================================
        {
            const char *tname = "TEST 14 TX start-bit width at 9600 baud (div=12)";
            begin_test(tname);
            reset_uart_defaults();

            // 9600 baud: divisor = 12 -> 1 bit = 16 * 12 = 192 clocks
            reg_write(UART_LCR, 0x83);
            reg_write(UART_DLL, 12);
            reg_write(UART_DLM, 0);
            reg_write(UART_LCR, 0x03);
            wait(20, SC_US);

            int min_start_clks = 999999;
            int max_start_clks = 0;

            for (int phase = 0; phase < 12; phase++) {
                for (int k = 0; k < phase; k++) {
                    wait(dut.clk.posedge_event());
                }
                // Send 0xFF: txd is LOW exclusively during the Start bit
                reg_write(UART_TX, 0xFF);
                if (dut.sig_txd.read()) {
                    wait(dut.sig_txd.negedge_event());
                }
                sc_time t_fall = sc_time_stamp();
                wait(dut.sig_txd.posedge_event());
                sc_time t_rise = sc_time_stamp();

                int start_clks = static_cast<int>(
                    ((t_rise - t_fall) / sc_time(UART_CLK_PERIOD_PS, SC_PS)) + 0.5);
                if (start_clks < min_start_clks) min_start_clks = start_clks;
                if (start_clks > max_start_clks) max_start_clks = start_clks;

                CHECK(wait_temt(sc_time(3, SC_MS)), "9600-baud frame completed");
            }

            printf("    9600-baud start-bit width across 12 phases: min=%d max=%d clocks (nominal=192)\n",
                   min_start_clks, max_start_clks);
            CHECK(min_start_clks >= 191 && max_start_clks <= 193,
                  "Start-bit width at div=12 must be 192 +- 1 clocks across all baud_cnt phases");

            reset_uart_defaults();
            end_test(tname);
        }

        // =====================================================================
        // TEST 15: FCR[2] TX FIFO clear race at TX_STOP -> TX_START/TX_IDLE
        // =====================================================================
        {
            const char *tname = "TEST 15 FCR[2] TX FIFO clear race at TX boundary";
            begin_test(tname);
            reset_uart_defaults();

            fcr_race_leaked = false;
            int leak_offset = -1;

            // Sweep exact clock offsets around byte 1 completion (160 clocks at div=1)
            for (int delay_clks = 150; delay_clks <= 162; delay_clks++) {
                CHECK(wait_temt(sc_time(1, SC_MS)), "wait idle before race trial");
                reg_write(UART_FCR, 0x07);

                // Write byte 1 (0xFF -> txd stays HIGH for 8 data bits + stop bit = 144 clks)
                reg_write(UART_TX, 0xFF);
                if (!dut.sig_txd.read()) {
                    wait(dut.sig_txd.posedge_event());
                }
                // Now at clock 16 of byte 1; queue byte 2 in TX FIFO
                reg_write(UART_TX, 0x00);

                int wait_more = delay_clks - 16 - 4;
                for (int c = 0; c < wait_more; c++) {
                    wait(dut.clk.posedge_event());
                }

                fcr_race_leaked = false;
                watch_fcr_race = true;
                reg_write(UART_FCR, 0x05); // FIFO enable + TX FIFO clear
                watch_fcr_race = false;

                if (fcr_race_leaked) {
                    leak_offset = delay_clks;
                    printf("    [INFO] Flushed byte leaked into TX_START at delay_clks=%d!\n", delay_clks);
                    break;
                }
                wait(200, SC_US);
            }

            CHECK(leak_offset == -1,
                  "FCR[2] TX FIFO clear at TX boundary must NOT leak a flushed byte onto txd");

            reset_uart_defaults();
            end_test(tname);
        }

        // =====================================================================
        // TEST 16: AXI4-Lite WSTRB, word-aligned/multi-byte lanes, & offset bounds
        // =====================================================================
        {
            const char *tname = "TEST 16 AXI4-Lite WSTRB, multi-byte lanes, & offset bounds";
            begin_test(tname);
            reset_uart_defaults();

            // 16A: Zero-strobe write (TLM_BYTE_DISABLED -> s_axi_wstrb == 4'b0000)
            reg_write(UART_SCR, 0xA5);
            uint8_t wdata_zero_strb = 0x5A;
            uint8_t be_disabled = TLM_BYTE_DISABLED;
            auto resp_zs = bus_access(tlm::TLM_WRITE_COMMAND, UART_SCR,
                                      &wdata_zero_strb, 1, &be_disabled, 1);
            CHECK(resp_zs == tlm::TLM_OK_RESPONSE, "16A: zero-strobe write returns OK");
            CHECK_EQ8(reg_read(UART_SCR), 0xA5,
                      "16A: write with WSTRB=0000 must NOT overwrite SCR");

            // 16B: 16-bit write to {DLL, DLM} (addr=0, len=2, DLAB=1 -> WSTRB=4'b0011)
            reg_write(UART_LCR, 0x83);
            reg_write(UART_DLL, 0x01);
            reg_write(UART_DLM, 0x00);
            uint8_t wr16[2] = {0x34, 0x12};
            auto resp_w16 = bus_access(tlm::TLM_WRITE_COMMAND, 0, wr16, 2);
            CHECK(resp_w16 == tlm::TLM_OK_RESPONSE, "16B: 16-bit write returns OK");
            CHECK_EQ8(reg_read(UART_DLL), 0x34, "16B: 16-bit write low byte DLL");
            CHECK_EQ8(reg_read(UART_DLM), 0x12, "16B: 16-bit write high byte DLM");
            reg_write(UART_DLL, 0x01);
            reg_write(UART_DLM, 0x00);
            reg_write(UART_LCR, 0x03);

            // 16C: Word-aligned write (awaddr=4, WSTRB=4'b1000) writes ONLY SCR, not MCR
            reg_write(UART_MCR, 0x0B);
            reg_write(UART_SCR, 0xA5);
            uint8_t wr_aligned[4] = {0x1F, 0x00, 0x00, 0x5A};
            uint8_t be_lane3[4] = {
                TLM_BYTE_DISABLED, TLM_BYTE_DISABLED, TLM_BYTE_DISABLED, TLM_BYTE_ENABLED
            };
            auto resp_wa = bus_access(tlm::TLM_WRITE_COMMAND, 4, wr_aligned, 4, be_lane3, 4);
            CHECK(resp_wa == tlm::TLM_OK_RESPONSE, "16C: word-aligned narrow write returns OK");
            CHECK_EQ8(reg_read(UART_MCR), 0x0B, "16C: disabled lane 0 (MCR) must remain unchanged");
            CHECK_EQ8(reg_read(UART_SCR), 0x5A, "16C: enabled lane 3 (SCR) updated to 0x5A");

            // 16D: 32-bit read of offsets 4..7 ({MCR, LSR, MSR, SCR})
            reg_write(UART_MCR, 0x0B);
            reg_write(UART_SCR, 0xA5);
            uint8_t rd32[4] = {0, 0, 0, 0};
            auto resp_r32 = bus_access(tlm::TLM_READ_COMMAND, 4, rd32, 4);
            CHECK(resp_r32 == tlm::TLM_OK_RESPONSE, "16D: 32-bit read returns OK");
            CHECK_EQ8(rd32[0], 0x0B, "16D: 32-bit read lane 0 (MCR)");
            CHECK_EQ8(rd32[3], 0xA5, "16D: 32-bit read lane 3 (SCR)");

            // 16E: Out-of-range offset 15 (RTL awaddr[3]/araddr[3]=1) must NOT alias SCR
            reg_write(UART_SCR, 0xA5);
            uint8_t alias15 = 0x3C;
            auto resp_w15 = bus_access(tlm::TLM_WRITE_COMMAND, 15, &alias15, 1);
            CHECK(resp_w15 == tlm::TLM_OK_RESPONSE, "16E: offset 15 write returns OK (WI)");
            CHECK_EQ8(reg_read(UART_SCR), 0xA5,
                      "16E: write to offset 15 must NOT alias and clobber SCR (offset 7)");
            uint8_t rd15 = 0xFF;
            auto resp_r15 = bus_access(tlm::TLM_READ_COMMAND, 15, &rd15, 1);
            CHECK(resp_r15 == tlm::TLM_OK_RESPONSE, "16E: offset 15 read returns OK (RAZ)");
            CHECK_EQ8(rd15, 0x00, "16E: read from offset 15 returns 0x00");

            // 16F: Out-of-range offset 23 (16 + SCR) must NOT wrap via 4-bit bridge address
            uint8_t alias23 = 0xC3;
            auto resp_w23 = bus_access(tlm::TLM_WRITE_COMMAND, 23, &alias23, 1);
            CHECK(resp_w23 == tlm::TLM_OK_RESPONSE, "16F: offset 23 write returns OK (WI)");
            CHECK_EQ8(reg_read(UART_SCR), 0xA5,
                      "16F: write to offset 23 must NOT wrap and clobber SCR (offset 7)");
            uint8_t rd23 = 0xFF;
            auto resp_r23 = bus_access(tlm::TLM_READ_COMMAND, 23, &rd23, 1);
            CHECK(resp_r23 == tlm::TLM_OK_RESPONSE, "16F: offset 23 read returns OK (RAZ)");
            CHECK_EQ8(rd23, 0x00, "16F: read from offset 23 returns 0x00");

            // 16G: Same-cycle THR push + FCR[2] TX FIFO clear (WSTRB=4'b0101)
            // TX FIFO clear wins over THR push, so THRE and THRE IRQ must both assert.
            reset_uart_defaults();
            reg_write(UART_IER, 0x02); // Enable THRE IRQ
            reg_write(UART_TX, 0x11);
            reg_write(UART_TX, 0x22);
            CHECK((reg_read(UART_LSR) & 0x20) == 0, "16G: TX FIFO non-empty before combined write");
            uint8_t wr_thr_fcr[4] = {0xAA, 0x00, 0x05, 0x00}; // THR=0xAA, FCR=FIFO_EN|TX_CLR
            uint8_t be_thr_fcr[4] = {
                TLM_BYTE_ENABLED, TLM_BYTE_DISABLED, TLM_BYTE_ENABLED, TLM_BYTE_DISABLED
            };
            auto resp_tf = bus_access(tlm::TLM_WRITE_COMMAND, 0, wr_thr_fcr, 4, be_thr_fcr, 4);
            CHECK(resp_tf == tlm::TLM_OK_RESPONSE, "16G: combined THR+FCR write returns OK");
            CHECK((reg_read(UART_LSR) & 0x20) != 0, "16G: LSR.THRE=1 after TX FIFO clear");
            CHECK(irq_sig.read(), "16G: THRE IRQ must assert when TX FIFO clear wins over THR push");
            CHECK_EQ8(reg_read(UART_IIR) & 0x0F, 0x02, "16G: IIR reports THRE (0x02)");
            reg_write(UART_IER, 0x00);

            // 16H: 1-byte TLM read with TLM_BYTE_DISABLED must NOT pop RBR
            CHECK(wait_temt(sc_time(1, SC_MS)), "16H: wait TSR idle before loopback");
            reset_uart_defaults();
            reg_write(UART_MCR, 0x10); // LOOP=1
            reg_write(UART_TX, 0x42);
            wait(200, SC_US);
            CHECK((reg_read(UART_LSR) & 0x01) != 0, "16H: RBR has loopback byte before disabled read");
            uint8_t rd_dis = 0xEE;
            uint8_t be_dis = TLM_BYTE_DISABLED;
            auto resp_rd_dis = bus_access(tlm::TLM_READ_COMMAND, UART_RX,
                                          &rd_dis, 1, &be_dis, 1);
            CHECK(resp_rd_dis == tlm::TLM_OK_RESPONSE, "16H: disabled 1B read returns OK");
            CHECK_EQ8(rd_dis, 0xEE, "16H: disabled 1B read must not overwrite caller buffer");
            CHECK((reg_read(UART_LSR) & 0x01) != 0, "16H: disabled 1B read must not pop RBR");
            CHECK_EQ8(reg_read(UART_RX), 0x42, "16H: RBR still holds 0x42 after disabled read");

            reset_uart_defaults();
            end_test(tname);
        }

        // ---------------------------------------------------------------------
        // TEST 17: Multi-vector MSI-X per-cause IRQ routing & rising-edge count
        // ---------------------------------------------------------------------
        {
            const char *tname = "TEST 17: Multi-vector MSI-X per-cause IRQ routing";
            begin_test(tname);

            // Clean post-reset state: all 4 vectors must be deasserted
            CHECK(!irq_msix_sig[0].read(), "17: vec0 (RX) low after reset");
            CHECK(!irq_msix_sig[1].read(), "17: vec1 (TX) low after reset");
            CHECK(!irq_msix_sig[2].read(), "17: vec2 (RLS) low after reset");
            CHECK(!irq_msix_sig[3].read(), "17: vec3 (MS) low after reset");

            // Program defaults (115200 8N1, FIFO enabled & cleared, IER=0)
            msix_reg_write(UART_IER, 0x00);
            msix_reg_write(UART_MCR, 0x00);
            msix_reg_write(UART_LCR, 0x83);
            msix_reg_write(UART_DLL, 0x01);
            msix_reg_write(UART_DLM, 0x00);
            msix_reg_write(UART_LCR, 0x03);
            msix_reg_write(UART_FCR, 0x07);
            (void)msix_reg_read(UART_LSR);
            (void)msix_reg_read(UART_MSR);
            (void)msix_reg_read(UART_IIR);

            uint64_t base_raises = dut_msix.irq_raise_count;

            // 17A: TX THRE -> only vector 1 asserts
            msix_reg_write(UART_IER, 0x02);
            CHECK(!irq_msix_sig[0].read(), "17A: vec0 low on THRE");
            CHECK(irq_msix_sig[1].read(), "17A: vec1 high on THRE");
            CHECK(!irq_msix_sig[2].read(), "17A: vec2 low on THRE");
            CHECK(!irq_msix_sig[3].read(), "17A: vec3 low on THRE");
            CHECK(dut_msix.irq_raise_count == base_raises + 1,
                  "17A: irq_raise_count incremented by 1 for THRE");
            CHECK_EQ8(msix_reg_read(UART_IIR) & 0x0F, 0x02, "17A: IIR reports THRE");
            CHECK(!irq_msix_sig[1].read(), "17A: vec1 clears after IIR read");

            // 17B: RX RDA via internal loopback -> only vector 0 asserts
            msix_reg_write(UART_MCR, 0x10);
            msix_reg_write(UART_IER, 0x01);
            msix_reg_write(UART_TX, 0x5A);
            wait(300, SC_US);
            CHECK(irq_msix_sig[0].read(), "17B: vec0 high on RDA");
            CHECK(!irq_msix_sig[1].read(), "17B: vec1 low on RDA");
            CHECK(!irq_msix_sig[2].read(), "17B: vec2 low on RDA");
            CHECK(!irq_msix_sig[3].read(), "17B: vec3 low on RDA");
            CHECK_EQ8(msix_reg_read(UART_RX), 0x5A, "17B: RBR returns 0x5A");
            CHECK(!irq_msix_sig[0].read(), "17B: vec0 clears after RBR read");

            // 17C: Simultaneous RX RDA + TX THRE -> both vec0 and vec1 assert
            // Write TX first (clears thre_ip) then enable both IER[0] and IER[1]
            msix_reg_write(UART_TX, 0x3C);
            msix_reg_write(UART_IER, 0x03);
            wait(300, SC_US);
            CHECK(irq_msix_sig[0].read(), "17C: vec0 high (simultaneous RDA)");
            CHECK(irq_msix_sig[1].read(), "17C: vec1 high (simultaneous THRE)");
            CHECK(!irq_msix_sig[2].read(), "17C: vec2 low (simultaneous)");
            CHECK(!irq_msix_sig[3].read(), "17C: vec3 low (simultaneous)");
            CHECK_EQ8(msix_reg_read(UART_RX), 0x3C, "17C: RBR returns 0x3C");
            CHECK(!irq_msix_sig[0].read(), "17C: vec0 clears after RBR read");
            CHECK(irq_msix_sig[1].read(), "17C: vec1 stays high after RBR read");
            CHECK_EQ8(msix_reg_read(UART_IIR) & 0x0F, 0x02, "17C: IIR reports THRE");
            CHECK(!irq_msix_sig[1].read(), "17C: vec1 clears after IIR read");

            // 17D: RLS Overrun (16450 mode, 2 loopback bytes without reading RBR)
            msix_reg_write(UART_IER, 0x00);
            msix_reg_write(UART_FCR, 0x00);
            msix_reg_write(UART_IER, 0x04);
            msix_reg_write(UART_TX, 0x11);
            wait(200, SC_US);
            msix_reg_write(UART_TX, 0x22);
            wait(200, SC_US);
            CHECK(!irq_msix_sig[0].read(), "17D: vec0 low on RLS");
            CHECK(!irq_msix_sig[1].read(), "17D: vec1 low on RLS");
            CHECK(irq_msix_sig[2].read(), "17D: vec2 high on RLS overrun");
            CHECK(!irq_msix_sig[3].read(), "17D: vec3 low on RLS");
            CHECK((msix_reg_read(UART_LSR) & 0x02) != 0, "17D: LSR reports OE");
            CHECK(!irq_msix_sig[2].read(), "17D: vec2 clears after LSR read");
            (void)msix_reg_read(UART_RX);

            // 17E: Modem Status (toggle RTS in loopback -> DCTS) -> only vec3 asserts
            msix_reg_write(UART_IER, 0x00);
            (void)msix_reg_read(UART_MSR);
            msix_reg_write(UART_IER, 0x08);
            msix_reg_write(UART_MCR, 0x12);
            wait(20, SC_US);
            CHECK(!irq_msix_sig[0].read(), "17E: vec0 low on MS");
            CHECK(!irq_msix_sig[1].read(), "17E: vec1 low on MS");
            CHECK(!irq_msix_sig[2].read(), "17E: vec2 low on MS");
            CHECK(irq_msix_sig[3].read(), "17E: vec3 high on MS DCTS");
            CHECK((msix_reg_read(UART_MSR) & 0x01) != 0, "17E: MSR reports DCTS");
            CHECK(!irq_msix_sig[3].read(), "17E: vec3 clears after MSR read");

            // Exact rising-edge count: THRE(1) + RDA(1) + sim(2) + RLS(1) + MS(1) = 6
            CHECK(dut_msix.irq_raise_count == base_raises + 6,
                  "17F: exact irq_raise_count (6 rising edges across 4 vectors)");

            // Restore defaults on dut_msix
            msix_reg_write(UART_IER, 0x00);
            msix_reg_write(UART_MCR, 0x00);
            msix_reg_write(UART_FCR, 0x07);
            end_test(tname);
        }

        // Speed benchmark: advance 100 ms of simulated RTL time
        auto t0 = std::chrono::steady_clock::now();
        wait(100, SC_MS);
        auto t1 = std::chrono::steady_clock::now();
        double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        printf("\n[BENCH] 100 ms RTL simulated time (~184k cycles) took %.1f ms wall time\n", ms);

        printf("\n============================================================\n");
        printf("SUMMARY: %d/%d tests passed, %d failed\n",
               total_tests - failed_tests, total_tests, failed_tests);
        for (const auto &fn : failed_names) {
            printf("  FAILED: %s\n", fn.c_str());
        }
        printf("============================================================\n");

        passed = (failed_tests == 0);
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
