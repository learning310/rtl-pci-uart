#!/usr/bin/env bash
set -e

# ==============================================================================
# QEMU 侧配套参数参考（独立启动，请先运行本脚本 --wait，再拉起 QEMU）
# ------------------------------------------------------------------------------
# "-chardev", "socket,id=rp-chr,path=/tmp/qemu-cosim/rp0.sock,server=on,wait=on",
# "-device", "remote-port,id=rp0,chrdev-id=rp-chr,sync=on,sync-quantum=100000",
# 默认 I/O BAR0 (1b36:0002, 标准 PCI 16550A):
# "-device", "remote-port-pci-device,id=rppci0,rp-adaptor0=rp0,rp-chan0=0,vendor-id=0x1b36,device-id=0x0002,revision=1,class-id=0x0700,prog-if=0x02,irq-pin=1,nr-io-bars=1,nr-mm-bars=0,bar-size0=8",
# 如需改为 MMIO BAR0，把上一行替换为:
# "-device", "remote-port-pci-device,id=rppci0,rp-adaptor0=rp0,rp-chan0=0,vendor-id=0x151f,device-id=0x0000,revision=1,class-id=0x0700,prog-if=0x02,irq-pin=1,nr-io-bars=0,nr-mm-bars=1,bar-size0=0x1000",
# ==============================================================================

COSIM_DIR="/tmp/qemu-cosim"
SIM_BIN="./sc_pci_uart_peer"

# 清理并重建联合仿真通信目录
rm -rf "$COSIM_DIR" && mkdir -p "$COSIM_DIR"

# 与 QEMU -chardev socket 的 path 保持一致
SOCKET_ADDR="unix:${COSIM_DIR}/rp0.sock"
SYNC_QUANTUM="100000"
BUS_MODE="--io"       # 若上面用 MMIO BAR0 则改为 "--mmio" 
BAUD_RATE="9600"      # 纯 TCG -smp 4 推荐 9600；若开了 --enable-kvm 可改为 115200

ARGS=(
  "$SOCKET_ADDR"
  "$SYNC_QUANTUM"
  "$BUS_MODE"
  "--baud" "$BAUD_RATE"
  "--wait"
  # 如需抓 RTL 波形可取消下面这行的注释:
  # "--vcd" "${COSIM_DIR}/uart.vcd"
)

exec "$SIM_BIN" "${ARGS[@]}"