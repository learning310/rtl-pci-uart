// SPDX-License-Identifier: MIT
//
// SystemC Pin-Level UART Serial PHY + PCI 16550A RTL Endpoint Wrapper
//
// Connects Verilator-compiled NS16550A Verilog RTL (Vuart16550_axilite) to:
//   1. PCI BAR0 via libsystemctlm-soc's tlm2axilite_bridge<4, 32>
//   2. PCI Legacy INTA# / MSI-X vectors via rtl.irq / rtl.irq_vec -> pci_device_base::irq[]
//   3. Real bit-level UART serial wire monitor/injector (UartSerialPhy)
//      attached to RTL's txd/rxd pins.

#ifndef UART_SERIAL_PHY_H
#define UART_SERIAL_PHY_H

#ifndef SC_INCLUDE_DYNAMIC_PROCESSES
#define SC_INCLUDE_DYNAMIC_PROCESSES
#endif

#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

#include "systemc.h"
#include "tlm.h"
#include "tlm_utils/simple_initiator_socket.h"
#include "tlm_utils/simple_target_socket.h"

#include "soc/pci/core/pci-device-base.h"
#include "tlm-bridges/tlm2axilite-bridge.h"
#include "test-modules/signals-axilite.h"

#include "Vuart16550_axilite.h"

// Nominal 1.8432 MHz UART reference clock (16 * 115200 Hz)
static constexpr uint64_t UART_REF_CLK_HZ = 1843200ULL;
static constexpr uint64_t UART_CLK_PERIOD_PS = 542535ULL; // ~542.535 ns

// ============================================================================
// Pin-Level Serial Wire PHY (TX Decoder + RX Bit-Banger + Automated Responder)
// ============================================================================
SC_MODULE(UartSerialPhy)
{
public:
    sc_core::sc_in<bool>  txd;
    sc_core::sc_out<bool> rxd;

    bool auto_respond;
    bool verbose;
    uint32_t baud_rate;

    // Captured bytes decoded from RTL txd pin (bounded ring/window)
    static constexpr size_t MAX_RX_HISTORY = 65536;
    static constexpr size_t MAX_LINE_BUF   = 1024;
    std::string rx_history;
    size_t total_rx_bytes;

    SC_HAS_PROCESS(UartSerialPhy);

    UartSerialPhy(sc_core::sc_module_name name,
                  uint32_t baud = 115200,
                  bool respond = true,
                  bool log_io = false)
        : sc_core::sc_module(name),
          txd("txd"),
          rxd("rxd"),
          auto_respond(respond),
          verbose(log_io),
          baud_rate(baud),
          total_rx_bytes(0),
          ansi_state(0)
    {
        SC_THREAD(txd_monitor_thread);
        SC_THREAD(rxd_driver_thread);
    }

    void queue_rx_byte(uint8_t b)
    {
        rxd_queue.push_back(b);
        rxd_ev.notify(sc_core::SC_ZERO_TIME);
    }

    void queue_rx_string(const std::string &s)
    {
        for (unsigned char c : s) {
            rxd_queue.push_back(static_cast<uint8_t>(c));
        }
        rxd_ev.notify(sc_core::SC_ZERO_TIME);
    }

private:
    std::deque<uint8_t> rxd_queue;
    sc_core::sc_event rxd_ev;
    std::string line_buf;
    int ansi_state; // 0: normal, 1: saw ESC, 2: inside CSI (ESC [ ...)

    sc_core::sc_time bit_period() const
    {
        double ps = 1e12 / static_cast<double>(baud_rate);
        return sc_core::sc_time(ps, sc_core::SC_PS);
    }

    void handle_decoded_byte(uint8_t ch)
    {
        total_rx_bytes++;
        if (rx_history.size() >= MAX_RX_HISTORY) {
            rx_history.erase(0, MAX_RX_HISTORY / 2);
        }
        rx_history.push_back(static_cast<char>(ch));

        if (!auto_respond) {
            return;
        }

        // Filter ANSI escape / CSI sequences (e.g. UEFI ESC[2J, ESC[1;1H)
        if (ansi_state == 1) {
            if (ch == '[') {
                ansi_state = 2;
                return;
            }
            ansi_state = 0;
            return;
        } else if (ansi_state == 2) {
            if (ch >= 0x40 && ch <= 0x7E) {
                ansi_state = 0; // Final byte of CSI sequence
                return;
            }
            if (ch >= 0x20 && ch <= 0x3F) {
                return; // CSI parameter/intermediate byte
            }
            // Aborted/malformed CSI sequence (e.g. control char): resync
            ansi_state = 0;
        }

        if (ch == 0x1B) {
            ansi_state = 1;
            line_buf.clear();
            return;
        }
        if (ch == '\r') {
            return;
        }
        if (ch == 0x00 || (ch != '\n' && (ch < 0x20 || ch > 0x7E))) {
            // Firmware/UEFI binary or control noise: discard stale buffer
            line_buf.clear();
            return;
        }
        if (ch == '\n') {
            if (verbose) {
                printf("[RTL-UART PHY] Decoded TXD line: \"%s\" (t=%s)\n",
                       line_buf.c_str(),
                       sc_core::sc_time_stamp().to_string().c_str());
                fflush(stdout);
            }

            std::string reply;
            size_t ping_pos = line_buf.find("PING:");
            if (ping_pos != std::string::npos) {
                reply = "PONG:" + line_buf.substr(ping_pos + 5) + "\n";
            } else if (line_buf == "SHORT") {
                reply = "OK\n";
            } else if (!line_buf.empty()) {
                reply = "ECHO:" + line_buf + "\n";
            }

            line_buf.clear();

            if (!reply.empty()) {
                if (verbose) {
                    printf("[RTL-UART PHY] Injecting RXD reply (%zu bytes): \"%s\"\n",
                           reply.size(),
                           reply.substr(0, reply.size() - 1).c_str());
                    fflush(stdout);
                }
                queue_rx_string(reply);
            }
        } else if (line_buf.size() < MAX_LINE_BUF) {
            line_buf.push_back(static_cast<char>(ch));
        }
    }

    void txd_monitor_thread()
    {
        // Wait for line idle high after reset (handles extended reset durations)
        wait(sc_core::sc_time(2, sc_core::SC_US));
        while (!txd.read()) {
            wait(txd.posedge_event());
        }

        while (true) {
            // Wait for start bit (falling edge / low level on txd)
            while (txd.read()) {
                wait(txd.negedge_event());
            }

            sc_core::sc_time bt = bit_period();
            // Move to center of start bit
            wait(bt / 2);
            if (txd.read()) {
                // False start glitch
                continue;
            }

            uint8_t byte_val = 0;
            for (int bit = 0; bit < 8; bit++) {
                wait(bt);
                if (txd.read()) {
                    byte_val |= static_cast<uint8_t>(1U << bit);
                }
            }

            // Sample stop bit center
            wait(bt);
            bool stop_bit = txd.read();
            if (!stop_bit) {
                // Framing error (e.g., firmware/OVMF transmitting at a different
                // baud rate before Linux sets 115200): wait for line idle high
                // and discard partial line buffer so boot noise never corrupts
                // subsequent protocol lines.
                ansi_state = 0;
                line_buf.clear();
                while (!txd.read()) {
                    wait(txd.posedge_event());
                }
                continue;
            }

            handle_decoded_byte(byte_val);
        }
    }

    void rxd_driver_thread()
    {
        rxd.write(true); // Idle mark high

        while (true) {
            while (rxd_queue.empty()) {
                wait(rxd_ev);
            }

            // Small inter-turnaround gap before driving a burst
            wait(sc_core::sc_time(20, sc_core::SC_US));

            while (!rxd_queue.empty()) {
                uint8_t b = rxd_queue.front();
                rxd_queue.pop_front();

                sc_core::sc_time bt = bit_period();

                // Start bit (0)
                rxd.write(false);
                wait(bt);

                // 8 data bits, LSB first
                for (int bit = 0; bit < 8; bit++) {
                    rxd.write((b >> bit) & 1U);
                    wait(bt);
                }

                // Stop bit (1)
                rxd.write(true);
                wait(bt);
            }
        }
    }
};

// ============================================================================
// PCI 16550A UART Endpoint wrapping Verilator RTL + TLM2AXILite Bridge
// ============================================================================
class PciUart16550Rtl : public pci_device_base
{
public:
    sc_core::sc_in<bool> rst; // Active-high reset from Top/RP

    sc_core::sc_clock clk;
    sc_core::sc_signal<bool> rst_n;

    AXILiteSignals<4, 32> axi_sigs;
    tlm2axilite_bridge<4, 32> bridge;
    Vuart16550_axilite rtl;
    UartSerialPhy phy;

    // External serial / modem signals
    sc_core::sc_signal<bool> sig_txd;
    sc_core::sc_signal<bool> sig_rxd;
    sc_core::sc_signal<bool> sig_rts_n;
    sc_core::sc_signal<bool> sig_dtr_n;
    sc_core::sc_signal<bool> sig_cts_n;
    sc_core::sc_signal<bool> sig_dsr_n;
    sc_core::sc_signal<bool> sig_ri_n;
    sc_core::sc_signal<bool> sig_dcd_n;
    sc_core::sc_signal<bool> sig_irq;
    sc_core::sc_signal<sc_dt::sc_bv<4> > sig_irq_vec;

    uint64_t reg_read_count;
    uint64_t reg_write_count;
    uint64_t irq_raise_count;

    SC_HAS_PROCESS(PciUart16550Rtl);

    PciUart16550Rtl(sc_core::sc_module_name name,
                    uint32_t baud = 115200,
                    bool auto_respond = true,
                    bool verbose = false,
                    unsigned int nr_bars = 1,
                    unsigned int nr_irqs = 1)
        : pci_device_base(name, nr_bars, nr_irqs ? nr_irqs : 1),
          rst("rst"),
          clk("uart_clk", sc_core::sc_time(UART_CLK_PERIOD_PS, sc_core::SC_PS)),
          rst_n("rst_n"),
          axi_sigs("axi_sigs"),
          bridge("tlm2axilite", false /* 1-byte native accesses directly */),
          rtl("uart16550_rtl"),
          phy("uart_phy", baud, auto_respond, verbose),
          sig_txd("sig_txd"),
          sig_rxd("sig_rxd"),
          sig_rts_n("sig_rts_n"),
          sig_dtr_n("sig_dtr_n"),
          sig_cts_n("sig_cts_n"),
          sig_dsr_n("sig_dsr_n"),
          sig_ri_n("sig_ri_n"),
          sig_dcd_n("sig_dcd_n"),
          sig_irq("sig_irq"),
          sig_irq_vec("sig_irq_vec"),
          reg_read_count(0),
          reg_write_count(0),
          irq_raise_count(0),
          irq_prev(nr_irqs ? nr_irqs : 1, false),
          bridge_init_sk("bridge_init_sk")
    {
        // Default modem status inputs (active-low): CTS & DSR active, RI & DCD inactive
        rst_n.write(false);
        sig_cts_n.write(false);
        sig_dsr_n.write(false);
        sig_ri_n.write(true);
        sig_dcd_n.write(true);
        sig_rxd.write(true);

        // Bind internal initiator -> AXI4-Lite bridge
        bridge_init_sk.bind(bridge.tgt_socket);

        // Clock & active-low reset
        bridge.clk(clk);
        bridge.resetn(rst_n);
        rtl.s_axi_aclk(clk);
        rtl.s_axi_aresetn(rst_n);

        // Connect bridge <-> AXILiteSignals <-> Verilator RTL
        axi_sigs.connect(bridge);

        rtl.s_axi_awvalid(axi_sigs.awvalid);
        rtl.s_axi_awready(axi_sigs.awready);
        rtl.s_axi_awaddr(axi_sigs.awaddr);
        rtl.s_axi_awprot(axi_sigs.awprot);

        rtl.s_axi_wvalid(axi_sigs.wvalid);
        rtl.s_axi_wready(axi_sigs.wready);
        rtl.s_axi_wdata(axi_sigs.wdata);
        rtl.s_axi_wstrb(axi_sigs.wstrb);

        rtl.s_axi_bvalid(axi_sigs.bvalid);
        rtl.s_axi_bready(axi_sigs.bready);
        rtl.s_axi_bresp(axi_sigs.bresp);

        rtl.s_axi_arvalid(axi_sigs.arvalid);
        rtl.s_axi_arready(axi_sigs.arready);
        rtl.s_axi_araddr(axi_sigs.araddr);
        rtl.s_axi_arprot(axi_sigs.arprot);

        rtl.s_axi_rvalid(axi_sigs.rvalid);
        rtl.s_axi_rready(axi_sigs.rready);
        rtl.s_axi_rdata(axi_sigs.rdata);
        rtl.s_axi_rresp(axi_sigs.rresp);

        // Connect RTL serial / modem / IRQ pins
        rtl.txd(sig_txd);
        rtl.rxd(sig_rxd);
        rtl.rts_n(sig_rts_n);
        rtl.dtr_n(sig_dtr_n);
        rtl.cts_n(sig_cts_n);
        rtl.dsr_n(sig_dsr_n);
        rtl.ri_n(sig_ri_n);
        rtl.dcd_n(sig_dcd_n);
        rtl.irq(sig_irq);
        rtl.irq_vec(sig_irq_vec);

        // Connect serial PHY to RTL txd / rxd
        phy.txd(sig_txd);
        phy.rxd(sig_rxd);

        // Propagate inverted reset and RTL IRQ -> PCI IRQ[] (INTx / MSI-X)
        SC_METHOD(rst_inverter);
        sensitive << rst;

        SC_METHOD(irq_forwarder);
        sensitive << sig_irq << sig_irq_vec;
    }

private:
    std::vector<bool> irq_prev;
    tlm_utils::simple_initiator_socket<PciUart16550Rtl> bridge_init_sk;

    void rst_inverter()
    {
        rst_n.write(!rst.read());
    }

    void irq_forwarder()
    {
        unsigned int n = irq.size();
        if (n == 0) {
            return;
        }

        auto drive_irq = [&](unsigned int idx, bool val) {
            if (val && !irq_prev[idx]) {
                irq_raise_count++;
            }
            irq_prev[idx] = val;
            irq[idx].write(val);
        };

        if (n == 1) {
            // Combined 16550A IRQ (Legacy INTx or single-vector MSI-X for stock 8250_pci)
            drive_irq(0, sig_irq.read());
            return;
        }

        uint32_t v = sig_irq_vec.read().to_uint();
        bool rx = (v & 1U) != 0;
        bool tx = (v & 2U) != 0;
        bool rls = (v & 4U) != 0;
        bool ms = (v & 8U) != 0;

        if (n == 2) {
            drive_irq(0, rx || rls || ms);
            drive_irq(1, tx);
        } else if (n == 3) {
            drive_irq(0, rx);
            drive_irq(1, tx);
            drive_irq(2, rls || ms);
        } else {
            drive_irq(0, rx);
            drive_irq(1, tx);
            drive_irq(2, rls);
            drive_irq(3, ms);
            for (unsigned int i = 4; i < n; i++) {
                drive_irq(i, false);
            }
        }
    }

    void bar_b_transport(int bar_nr,
                         tlm::tlm_generic_payload &trans,
                         sc_core::sc_time &delay) override
    {
        if (bar_nr < 0 || static_cast<unsigned int>(bar_nr) >= bar.size()) {
            trans.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE);
            return;
        }

        uint64_t addr = trans.get_address();
        unsigned int len = trans.get_data_length();

        if (len == 0) {
            trans.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE);
            return;
        }

        // Guard beyond the 4-bit AXI4-Lite slave address window [0..15] to prevent
        // silent address truncation / modulo-16 aliasing into UART registers.
        if (addr >= 16ULL) {
            if (trans.is_read() && trans.get_data_ptr() != nullptr) {
                unsigned char *data_ptr = trans.get_data_ptr();
                unsigned char *be_ptr = trans.get_byte_enable_ptr();
                unsigned int be_len = trans.get_byte_enable_length();
                for (unsigned int k = 0; k < len; k++) {
                    if (be_ptr == nullptr || be_len == 0 ||
                        be_ptr[k % be_len] != TLM_BYTE_DISABLED) {
                        data_ptr[k] = 0;
                    }
                }
            }
            trans.set_response_status(tlm::TLM_OK_RESPONSE);
            return;
        }

        // With aligner disabled, reject transactions that exceed or cross a 32-bit word.
        if (len > 4 || ((addr & 3ULL) + len) > 4ULL) {
            trans.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE);
            return;
        }

        if (trans.is_read()) {
            unsigned char *be_ptr = trans.get_byte_enable_ptr();
            unsigned int be_len = trans.get_byte_enable_length();
            if (be_ptr != nullptr && be_len > 0) {
                bool any_enabled = false;
                for (unsigned int k = 0; k < len; k++) {
                    if (be_ptr[k % be_len] != TLM_BYTE_DISABLED) {
                        any_enabled = true;
                        break;
                    }
                }
                if (!any_enabled) {
                    trans.set_response_status(tlm::TLM_OK_RESPONSE);
                    return;
                }
            }
            reg_read_count++;
        } else if (trans.is_write()) {
            reg_write_count++;
        }

        // Split multi-byte reads into 1-byte AXI4-Lite accesses so per-register
        // read side-effects (RBR pop, IIR THRE clear, LSR/MSR clear) fire for
        // every enabled byte lane (AXI4-Lite has no ARSIZE/ARSTRB).
        if (trans.is_read() && len > 1 && trans.get_data_ptr() != nullptr) {
            unsigned char *data_ptr = trans.get_data_ptr();
            unsigned char *be_ptr = trans.get_byte_enable_ptr();
            unsigned int be_len = trans.get_byte_enable_length();
            for (unsigned int k = 0; k < len; k++) {
                if (be_ptr != nullptr && be_len > 0 &&
                    be_ptr[k % be_len] == TLM_BYTE_DISABLED) {
                    continue;
                }
                tlm::tlm_generic_payload sub;
                sub.set_command(tlm::TLM_READ_COMMAND);
                sub.set_address(addr + k);
                sub.set_data_ptr(&data_ptr[k]);
                sub.set_data_length(1);
                sub.set_streaming_width(1);
                sub.set_byte_enable_ptr(nullptr);
                sub.set_byte_enable_length(0);
                sub.set_dmi_allowed(false);
                sub.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);
                bridge_init_sk->b_transport(sub, delay);
                if (sub.get_response_status() != tlm::TLM_OK_RESPONSE) {
                    trans.set_response_status(sub.get_response_status());
                    return;
                }
            }
            trans.set_response_status(tlm::TLM_OK_RESPONSE);
        } else {
            bridge_init_sk->b_transport(trans, delay);
        }

        // Allow any RTL IRQ edge caused by this access (e.g. RBR/IIR/LSR clear
        // or IER enable) to propagate through irq_forwarder (delta +1) and
        // remoteport_tlm_wires::wire_update (delta +2) before returning the
        // Remote Port busaccess response to QEMU.
        wait(sc_core::SC_ZERO_TIME);
        wait(sc_core::SC_ZERO_TIME);
    }
};

#endif // UART_SERIAL_PHY_H
