#!/usr/bin/env bash
set -e

# ==============================================================================
# QEMU 侧配套参数参考（独立启动，请先运行本脚本 --wait，再拉起 QEMU）
# ------------------------------------------------------------------------------
# "-chardev", "socket,id=rp-chr,path=/tmp/qemu-cosim/rp0.sock,server=on,wait=on",
# "-device", "remote-port,id=rp0,chrdev-id=rp-chr,sync=on,sync-quantum=100000",
# MSI-X + I/O BAR0（推荐，NetMos MCS9900 9710:9900, subsys a000:1000，原生匹配 Linux 8250_pci pci_use_msi[]，MSI-X 表自动放在 BAR1）:
# "-device", "remote-port-pci-device,id=rppci0,rp-adaptor0=rp0,rp-chan0=0,vendor-id=0x9710,device-id=0x9900,subsys-vendor-id=0xa000,subsys-id=0x1000,revision=1,class-id=0x0700,prog-if=0x02,irq-pin=1,nr-io-bars=1,nr-mm-bars=0,bar-size0=8,msix-vectors=1",
# MSI-X + MMIO BAR0（同上 NetMos ID，把上一行替换为）:
# "-device", "remote-port-pci-device,id=rppci0,rp-adaptor0=rp0,rp-chan0=0,vendor-id=0x9710,device-id=0x9900,subsys-vendor-id=0xa000,subsys-id=0x1000,revision=1,class-id=0x0700,prog-if=0x02,irq-pin=1,nr-io-bars=0,nr-mm-bars=1,bar-size0=0x1000,msix-vectors=1",
# 原生 PCIe Endpoint 模式（q35 挂载到 pcie-root-port，推荐搭配 MMIO BAR0，并将下方 BUS_MODE 改为 "--mmio"；若省略 bus=rp_port0 直挂 pcie.0 则为 RCiEP）:
# "-device", "pcie-root-port,id=rp_port0,chassis=1,slot=1",
# "-device", "remote-port-pci-device,id=rppci0,bus=rp_port0,rp-adaptor0=rp0,rp-chan0=0,vendor-id=0x9710,device-id=0x9900,subsys-vendor-id=0xa000,subsys-id=0x1000,revision=1,class-id=0x0700,prog-if=0x02,irq-pin=1,nr-io-bars=0,nr-mm-bars=1,bar-size0=0x1000,msix-vectors=1",
# 多向量 MSI-X 模式（RX/TX/RLS/MS 各自独立向量）：把 QEMU 参数改为 msix-vectors=4，同时把下方 MSIX_VECTORS 改为 "4"
# Legacy INTx 参考：
# 默认 I/O BAR0 (1b36:0002, 标准 PCI 16550A):
# "-device", "remote-port-pci-device,id=rppci0,rp-adaptor0=rp0,rp-chan0=0,vendor-id=0x1b36,device-id=0x0002,revision=1,class-id=0x0700,prog-if=0x02,irq-pin=1,nr-io-bars=1,nr-mm-bars=0,bar-size0=8",
# 如需改为 MMIO BAR0，把上一行替换为:
# "-device", "remote-port-pci-device,id=rppci0,rp-adaptor0=rp0,rp-chan0=0,vendor-id=0x151f,device-id=0x0000,revision=1,class-id=0x0700,prog-if=0x02,irq-pin=1,nr-io-bars=0,nr-mm-bars=1,bar-size0=0x1000",
# ==============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
COSIM_DIR="/tmp/qemu-cosim"
SIM_BIN="${SCRIPT_DIR}/sc_pci_uart_peer"

# 确保联合仿真通信目录存在；仅在 socket 未被监听时清理，避免误删已启动的 QEMU socket
mkdir -p "$COSIM_DIR"
SOCK_PATH="${COSIM_DIR}/rp0.sock"
if [ -e "$SOCK_PATH" ] && command -v ss >/dev/null 2>&1 && \
   ! ss -xlH 2>/dev/null | awk -v p="$SOCK_PATH" '$5 == p { found=1 } END { exit !found }'; then
  rm -f "$SOCK_PATH"
fi

# 与 QEMU -chardev socket 的 path 保持一致
SOCKET_ADDR="unix:${COSIM_DIR}/rp0.sock"
SYNC_QUANTUM="100000"
BUS_MODE="--io"       # 若上面用 MMIO BAR0 则改为 "--mmio"
MSIX_VECTORS="1"      # Linux 8250_pci 用 "1"；多向量测试可改为 "4"
BAUD_RATE="9600"      # 纯 TCG -smp 4 推荐 9600；若开了 --enable-kvm 可改为 115200

ARGS=(
  "$SOCKET_ADDR"
  "$SYNC_QUANTUM"
  "$BUS_MODE"
  "--msix-vectors" "$MSIX_VECTORS"
  "--baud" "$BAUD_RATE"
  "--wait"
  # 如需打印 UART PHY 收发日志可取消下面这行的注释:
  # "--verbose"
  # 如需抓 RTL 波形可取消下面这行的注释:
  # "--vcd" "${COSIM_DIR}/uart.vcd"
)

exec "$SIM_BIN" "${ARGS[@]}" "$@"
