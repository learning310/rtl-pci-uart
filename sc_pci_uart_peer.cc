// SPDX-License-Identifier: MIT
//
// QEMU x86_64 Remote Port <-> SystemC/TLM-2.0 <-> Verilator 16550A PCI UART Peer
//
// Connects to QEMU's `remote-port-pci-device` via Xilinx libsystemctlm-soc's
// `remoteport_tlm_pci_ep` (1 I/O or MMIO BAR, Legacy INTx or MSI-X vectors)
// and drives a real Verilator-compiled Verilog NS16550A UART RTL module over
// AXI4-Lite.

#define SC_INCLUDE_DYNAMIC_PROCESSES

#include <cinttypes>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

#include "systemc.h"
#include "tlm_utils/tlm_quantumkeeper.h"

#include "remote-port-tlm.h"
#include "remote-port-tlm-pci-ep.h"

#include "verilated.h"
#include "verilated_vcd_sc.h"

#include "uart_serial_phy.h"

using namespace sc_core;

static VerilatedVcdSc *g_tfp = nullptr;
static PciUart16550Rtl *g_uart = nullptr;
static volatile sig_atomic_t g_stop_requested = 0;

static void close_trace_and_summary()
{
    if (g_tfp) {
        g_tfp->flush();
        g_tfp->close();
        delete g_tfp;
        g_tfp = nullptr;
    }
    if (g_uart) {
        printf("[SystemC-RTL] Summary: reg_reads=%" PRIu64 " reg_writes=%" PRIu64
               " irq_raises=%" PRIu64 " phy_txd_bytes=%zu sim_time=%s\n",
               g_uart->reg_read_count, g_uart->reg_write_count,
               g_uart->irq_raise_count,
               g_uart->phy.total_rx_bytes,
               sc_time_stamp().to_string().c_str());
        fflush(stdout);
        g_uart = nullptr;
    }
}

// Strictly async-signal-safe handler: request graceful stop on first signal;
// force immediate exit on second signal (e.g. if blocked in socket I/O).
static void sig_handler(int sig)
{
    if (g_stop_requested) {
        _exit(128 + sig);
    }
    g_stop_requested = 1;
}

SC_MODULE(PciUartCosimTop)
{
public:
    remoteport_tlm_pci_ep rp_pci_ep;
    PciUart16550Rtl uart;
    sc_signal<bool> rst;

    SC_HAS_PROCESS(PciUartCosimTop);

    PciUartCosimTop(sc_module_name name,
                    const char *sk_descr,
                    sc_time quantum,
                    int nr_io_bars,
                    int nr_mmio_bars,
                    int nr_irqs,
                    uint32_t baud,
                    bool verbose = false)
        : sc_module(name),
          rp_pci_ep("rp_pci_ep",
                    nr_io_bars,
                    nr_mmio_bars,
                    nr_irqs,
                    sk_descr,
                    remoteport_tlm_sync_loosely_timed_ptr,
                    true /* blocking_socket */),
          uart("pci_uart_rtl", baud, true /* auto_respond */, verbose,
               static_cast<unsigned int>(nr_io_bars + nr_mmio_bars),
               static_cast<unsigned int>(nr_irqs)),
          rst("rst")
    {
        tlm_utils::tlm_quantumkeeper::set_global_quantum(quantum);

        rst.write(true);
        rp_pci_ep.rst(rst);
        uart.rst(rst);
        rp_pci_ep.bind(uart);

        SC_THREAD(pull_reset);
        SC_THREAD(stop_watcher);
    }

    ~PciUartCosimTop() override
    {
        if (g_uart == &uart) {
            g_uart = nullptr;
        }
    }

private:
    void pull_reset()
    {
        rst.write(true);
        wait(2, SC_US);
        rst.write(false);
    }

    void stop_watcher()
    {
        while (!g_stop_requested) {
            wait(100, SC_US);
        }
        sc_stop();
    }
};

static void usage(const char *prog)
{
    fprintf(stderr,
            "Usage: %s <socket-descr> [sync-quantum-ns] [--io|--mmio|--io-mmio] [--msix] [--msix-vectors N] [--baud N] [--vcd file.vcd] [--verbose] [--wait]\n"
            "Example:\n"
            "  %s unix:/tmp/qemu-cosim/qemu-rport-_machine_peripheral_rp0 100000 --io --msix --wait\n",
            prog, prog);
}

int sc_main(int argc, char *argv[])
{
    Verilated::commandArgs(argc, argv);

    if (argc < 2) {
        usage(argv[0]);
        return 1;
    }

    const char *sk_descr = argv[1];
    uint64_t quantum_ns = 100000;
    int nr_io_bars = 1;
    int nr_mmio_bars = 0;
    int nr_irqs = 1;
    bool msix_mode = false;
    uint32_t baud = 115200;
    bool wait_sock = false;
    bool verbose = false;
    std::string vcd_path;

    int i = 2;
    if (i < argc && argv[i][0] != '-') {
        char *endptr = nullptr;
        quantum_ns = strtoull(argv[i], &endptr, 10);
        if (!argv[i][0] || !endptr || *endptr != '\0' || quantum_ns == 0) {
            fprintf(stderr, "Invalid sync-quantum-ns value: %s (must be > 0)\n", argv[i]);
            return 1;
        }
        i++;
    }
    for (; i < argc; i++) {
        if (std::strcmp(argv[i], "--mmio") == 0) {
            nr_io_bars = 0;
            nr_mmio_bars = 1;
        } else if (std::strcmp(argv[i], "--io-mmio") == 0) {
            nr_io_bars = 1;
            nr_mmio_bars = 1;
        } else if (std::strcmp(argv[i], "--io") == 0) {
            nr_io_bars = 1;
            nr_mmio_bars = 0;
        } else if (std::strcmp(argv[i], "--msix") == 0) {
            msix_mode = true;
        } else if (std::strcmp(argv[i], "--msix-vectors") == 0 && i + 1 < argc) {
            const char *arg = argv[++i];
            char *endptr = nullptr;
            unsigned long parsed = strtoul(arg, &endptr, 10);
            if (!arg[0] || !endptr || *endptr != '\0' || parsed < 1 || parsed > 2048UL) {
                fprintf(stderr, "Invalid --msix-vectors value: %s (must be 1..2048)\n", arg);
                return 1;
            }
            msix_mode = true;
            nr_irqs = static_cast<int>(parsed);
        } else if (std::strcmp(argv[i], "--baud") == 0 && i + 1 < argc) {
            const char *arg = argv[++i];
            char *endptr = nullptr;
            unsigned long parsed = strtoul(arg, &endptr, 10);
            if (!arg[0] || !endptr || *endptr != '\0' || parsed == 0 || parsed > 1843200UL) {
                fprintf(stderr, "Invalid --baud value: %s (must be 1..1843200)\n", arg);
                return 1;
            }
            baud = static_cast<uint32_t>(parsed);
        } else if (std::strcmp(argv[i], "--vcd") == 0 && i + 1 < argc) {
            vcd_path = argv[++i];
        } else if (std::strcmp(argv[i], "--verbose") == 0) {
            verbose = true;
        } else if (std::strcmp(argv[i], "--wait") == 0) {
            wait_sock = true;
        } else {
            usage(argv[0]);
            return 1;
        }
    }

    struct sigaction sa;
    std::memset(&sa, 0, sizeof(sa));
    sa.sa_handler = sig_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0; // Do not set SA_RESTART so blocking I/O can return EINTR
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);

    if (wait_sock && std::strncmp(sk_descr, "unix:", 5) == 0) {
        const char *sock_file = sk_descr + 5;
        struct stat st;
        printf("[SystemC-RTL] Waiting for QEMU Remote Port socket: %s ...\n", sock_file);
        fflush(stdout);
        while (!g_stop_requested && (stat(sock_file, &st) != 0 || !S_ISSOCK(st.st_mode))) {
            usleep(50000);
        }
        if (g_stop_requested) {
            return 0;
        }
    }

    sc_set_time_resolution(1, SC_PS);

    if (!vcd_path.empty()) {
        Verilated::traceEverOn(true);
    }

    printf("[SystemC-RTL] Starting PCI 16550A RTL peer: socket=%s quantum=%" PRIu64
           "ns io_bars=%d mmio_bars=%d irq_mode=%s nr_irqs=%d baud=%u verbose=%s vcd=%s\n",
           sk_descr, quantum_ns, nr_io_bars, nr_mmio_bars,
           msix_mode ? "msix" : "intx", nr_irqs, baud,
           verbose ? "on" : "off",
           vcd_path.empty() ? "off" : vcd_path.c_str());
    fflush(stdout);

    PciUartCosimTop top("top", sk_descr,
                        sc_time(static_cast<double>(quantum_ns), SC_NS),
                        nr_io_bars, nr_mmio_bars, nr_irqs, baud, verbose);
    g_uart = &top.uart;

    struct CleanupGuard {
        ~CleanupGuard() { close_trace_and_summary(); }
    } cleanup_guard;
    std::atexit(close_trace_and_summary);

    if (!vcd_path.empty()) {
        sc_start(SC_ZERO_TIME);
        g_tfp = new VerilatedVcdSc;
        top.uart.rtl.trace(g_tfp, 99);
        g_tfp->open(vcd_path.c_str());
    }

    sc_start();
    return 0;
}
