// SPDX-License-Identifier: MIT
//
// Standard NS16550A-Compatible UART RTL with AXI4-Lite Slave Interface
//
// Designed for QEMU x86_64 + SystemC/TLM-2.0 + Verilator PCI co-simulation,
// directly compatible with the stock Linux kernel 8250_pci ("serial") driver.
//
// Register Map (byte offsets 0..7, standard 16550A layout):
//   0x0 (DLAB=0, R)   : RBR - Receiver Buffer Register
//   0x0 (DLAB=0, W)   : THR - Transmitter Holding Register
//   0x0 (DLAB=1, R/W) : DLL - Divisor Latch LSB
//   0x1 (DLAB=0, R/W) : IER - Interrupt Enable Register
//   0x1 (DLAB=1, R/W) : DLM - Divisor Latch MSB
//   0x2 (R)           : IIR - Interrupt Identification Register
//   0x2 (W)           : FCR - FIFO Control Register
//   0x3 (R/W)         : LCR - Line Control Register
//   0x4 (R/W)         : MCR - Modem Control Register (incl. bit 4 LOOP)
//   0x5 (R)           : LSR - Line Status Register
//   0x6 (R)           : MSR - Modem Status Register
//   0x7 (R/W)         : SCR - Scratchpad Register
//
// Clocking:
//   Nominal s_axi_aclk = 1.8432 MHz (16 * 115200 Hz).
//   Baud rate = s_axi_aclk / (16 * divisor), where divisor = {DLM, DLL}
//   (divisor == 0 is treated as 1).

`timescale 1ns/1ps

module uart16550_axilite (
    input  wire        s_axi_aclk,
    input  wire        s_axi_aresetn,

    // AXI4-Lite Write Address Channel
    input  wire        s_axi_awvalid,
    output reg         s_axi_awready,
    input  wire [3:0]  s_axi_awaddr,
    input  wire [2:0]  s_axi_awprot,

    // AXI4-Lite Write Data Channel
    input  wire        s_axi_wvalid,
    output reg         s_axi_wready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,

    // AXI4-Lite Write Response Channel
    output reg         s_axi_bvalid,
    input  wire        s_axi_bready,
    output reg  [1:0]  s_axi_bresp,

    // AXI4-Lite Read Address Channel
    input  wire        s_axi_arvalid,
    output reg         s_axi_arready,
    input  wire [3:0]  s_axi_araddr,
    input  wire [2:0]  s_axi_arprot,

    // AXI4-Lite Read Data Channel
    output reg         s_axi_rvalid,
    input  wire        s_axi_rready,
    output reg  [31:0] s_axi_rdata,
    output reg  [1:0]  s_axi_rresp,

    // Serial Interface Pins
    output wire        txd,
    input  wire        rxd,

    // Modem Control / Status Pins (active-low external polarity per 16550A)
    output wire        rts_n,
    output wire        dtr_n,
    input  wire        cts_n,
    input  wire        dsr_n,
    input  wire        ri_n,
    input  wire        dcd_n,

    // Active-high level-triggered Interrupt Output (combined 16550A IRQ)
    output wire        irq,

    // Per-source active-high interrupt outputs for multi-vector MSI-X routing:
    //   irq_vec[0] : RX Data Available / Character Timeout (RDA | CTI)
    //   irq_vec[1] : Transmitter Holding Register Empty (THRE)
    //   irq_vec[2] : Receiver Line Status (RLS: OE/PE/FE/BI)
    //   irq_vec[3] : Modem Status (MSI: DCTS/DDSR/TERI/DDCD)
    output wire [3:0]  irq_vec
);

    // Unused AXI protection / sub-word write address bits
    /* verilator lint_off UNUSED */
    wire [2:0] unused_awprot    = s_axi_awprot;
    wire [2:0] unused_arprot    = s_axi_arprot;
    wire [1:0] unused_awaddr_lo = s_axi_awaddr[1:0];
    /* verilator lint_on UNUSED */

    // =========================================================================
    // 1. AXI4-Lite Slave Front-End
    // =========================================================================
    reg        aw_got;
    reg [1:0]  aw_word_lat; // s_axi_awaddr[3:2]
    reg        w_got;
    reg [31:0] w_data_lat;
    reg [3:0]  w_strb_lat;

    wire       reg_wr_en = aw_got && w_got && !s_axi_bvalid;
    wire       wr_word0  = reg_wr_en && !aw_word_lat[1] && !aw_word_lat[0];
    wire       wr_word1  = reg_wr_en && !aw_word_lat[1] &&  aw_word_lat[0];

    // Per-byte-lane write enables driven by WSTRB (supports 1/2/4B & aligned masters)
    wire       wr_r0 = wr_word0 && w_strb_lat[0]; // 0x0: THR / DLL
    wire       wr_r1 = wr_word0 && w_strb_lat[1]; // 0x1: IER / DLM
    wire       wr_r2 = wr_word0 && w_strb_lat[2]; // 0x2: FCR
    wire       wr_r3 = wr_word0 && w_strb_lat[3]; // 0x3: LCR
    wire       wr_r4 = wr_word1 && w_strb_lat[0]; // 0x4: MCR
    wire       wr_r7 = wr_word1 && w_strb_lat[3]; // 0x7: SCR

    wire [7:0] wr_lane0 = w_data_lat[7:0];
    wire [7:0] wr_lane1 = w_data_lat[15:8];
    wire [7:0] wr_lane2 = w_data_lat[23:16];
    wire [7:0] wr_lane3 = w_data_lat[31:24];

    /* verilator lint_off UNUSED */
    wire [2:0] unused_fcr_bits = wr_lane2[5:3];
    /* verilator lint_on UNUSED */

    wire       reg_rd_en    = s_axi_arvalid && s_axi_arready;
    wire       reg_rd_valid = reg_rd_en && !s_axi_araddr[3];
    wire [2:0] reg_rd_addr  = s_axi_araddr[2:0];
    reg [31:0] reg_rd_word;

    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            s_axi_awready <= 1'b0;
            s_axi_wready  <= 1'b0;
            s_axi_bvalid  <= 1'b0;
            s_axi_bresp   <= 2'b00;
            aw_got        <= 1'b0;
            aw_word_lat   <= 2'd0;
            w_got         <= 1'b0;
            w_data_lat    <= 32'd0;
            w_strb_lat    <= 4'd0;

            s_axi_arready <= 1'b0;
            s_axi_rvalid  <= 1'b0;
            s_axi_rdata   <= 32'd0;
            s_axi_rresp   <= 2'b00;
        end else begin
            // Write address capture
            if (s_axi_awvalid && s_axi_awready) begin
                aw_got        <= 1'b1;
                aw_word_lat   <= s_axi_awaddr[3:2];
                s_axi_awready <= 1'b0;
            end else if (!aw_got && !s_axi_bvalid) begin
                s_axi_awready <= 1'b1;
            end

            // Write data capture
            if (s_axi_wvalid && s_axi_wready) begin
                w_got        <= 1'b1;
                w_data_lat   <= s_axi_wdata;
                w_strb_lat   <= s_axi_wstrb;
                s_axi_wready <= 1'b0;
            end else if (!w_got && !s_axi_bvalid) begin
                s_axi_wready <= 1'b1;
            end

            // Write commit & response
            if (reg_wr_en) begin
                aw_got       <= 1'b0;
                w_got        <= 1'b0;
                s_axi_bvalid <= 1'b1;
                s_axi_bresp  <= 2'b00; // OKAY
            end else if (s_axi_bvalid && s_axi_bready) begin
                s_axi_bvalid <= 1'b0;
            end

            // Read address & data response
            if (s_axi_arvalid && s_axi_arready) begin
                s_axi_arready <= 1'b0;
                s_axi_rvalid  <= 1'b1;
                s_axi_rdata   <= reg_rd_word;
                s_axi_rresp   <= 2'b00; // OKAY
            end else if (s_axi_rvalid && s_axi_rready) begin
                s_axi_rvalid  <= 1'b0;
                s_axi_arready <= 1'b1;
            end else if (!s_axi_rvalid) begin
                s_axi_arready <= 1'b1;
            end
        end
    end

    // =========================================================================
    // 2. 16550A Control & Configuration Registers
    // =========================================================================
    reg [7:0] dll;          // Divisor Latch LSB (reset = 1 -> 115200 baud)
    reg [7:0] dlm;          // Divisor Latch MSB
    reg [3:0] ier;          // Interrupt Enable Register [3:0]
    reg       fcr_fifo_en;  // FCR[0]: FIFO Enable
    reg [1:0] fcr_rx_trig;  // FCR[7:6]: RX FIFO Trigger Level
    reg [7:0] lcr;          // Line Control Register
    reg [4:0] mcr;          // Modem Control Register [4:0]
    reg [7:0] scr;          // Scratchpad Register

    wire dlab     = lcr[7];
    wire mcr_dtr  = mcr[0];
    wire mcr_rts  = mcr[1];
    wire mcr_out1 = mcr[2];
    wire mcr_out2 = mcr[3];
    wire mcr_loop = mcr[4];

    assign dtr_n = mcr_loop ? 1'b1 : ~mcr_dtr;
    assign rts_n = mcr_loop ? 1'b1 : ~mcr_rts;

    // =========================================================================
    // 3. 16x Baud Rate Generator
    // =========================================================================
    wire        dll_wr      = wr_r0 && dlab;
    wire        dlm_wr      = wr_r1 && dlab;
    wire        ier_wr      = wr_r1 && !dlab;
    wire [15:0] divisor_eff = ({dlm, dll} == 16'd0) ? 16'd1 : {dlm, dll};
    reg  [15:0] baud_cnt;
    reg         baud_tick;

    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            baud_cnt  <= 16'd0;
            baud_tick <= 1'b0;
        end else if (dll_wr || dlm_wr) begin
            baud_cnt  <= 16'd0;
            baud_tick <= 1'b0;
        end else if ((baud_cnt == 16'd0) || (baud_cnt >= divisor_eff)) begin
            baud_cnt  <= divisor_eff - 16'd1;
            baud_tick <= 1'b1;
        end else begin
            baud_cnt  <= baud_cnt - 16'd1;
            baud_tick <= 1'b0;
        end
    end

    // =========================================================================
    // 4. TX & RX FIFOs (16 entries deep in FIFO mode, 1 entry in 16450 mode)
    // =========================================================================
    reg [7:0]  tx_fifo [0:15];
    reg [3:0]  tx_wptr;
    reg [3:0]  tx_rptr;
    reg [4:0]  tx_count;

    // RX FIFO entry format: {bi, fe, pe, data[7:0]}
    reg [10:0] rx_fifo [0:15];
    reg [3:0]  rx_wptr;
    reg [3:0]  rx_rptr;
    reg [4:0]  rx_count;
    reg [4:0]  rx_err_count;

    wire [10:0] rx_head = rx_fifo[rx_rptr];
    wire [7:0]  rbr_val = (rx_count > 5'd0) ? rx_head[7:0] : 8'h00;

    wire tx_push     = wr_r0 && !dlab;
    wire rx_pop      = reg_rd_valid && (reg_rd_addr == 3'd0) && !dlab && (rx_count > 5'd0);
    wire fcr_write   = wr_r2;
    wire fcr_toggle  = fcr_write && (wr_lane2[0] != fcr_fifo_en);
    wire rx_fifo_clr = fcr_toggle || (fcr_write && wr_lane2[0] && wr_lane2[1]);
    wire tx_fifo_clr = fcr_toggle || (fcr_write && wr_lane2[0] && wr_lane2[2]);

    // =========================================================================
    // 5. Serial Transmitter (TX Shift Register)
    // =========================================================================
    localparam [2:0] TX_IDLE   = 3'd0,
                     TX_START  = 3'd1,
                     TX_DATA   = 3'd2,
                     TX_PARITY = 3'd3,
                     TX_STOP   = 3'd4;

    reg [2:0] tx_state;
    reg [7:0] tx_shift;
    reg [2:0] tx_bit_idx;
    reg [4:0] tx_tick_cnt;
    reg       tx_parity_acc;
    reg       tx_out_reg;
    reg       tx_pop;

    wire [2:0] data_bits_minus1 = {1'b1, lcr[1:0]}; // 4(5b), 5(6b), 6(7b), 7(8b)
    wire       parity_en        = lcr[3];
    wire       even_parity      = lcr[4];
    wire       stick_parity     = lcr[5];
    wire       set_break        = lcr[6];
    wire       two_stop         = lcr[2];

    wire tx_busy = (tx_state != TX_IDLE);
    wire txd_internal = set_break ? 1'b0 : tx_out_reg;
    assign txd = mcr_loop ? 1'b1 : txd_internal;

    wire tx_parity_bit = stick_parity ? ~even_parity
                                      : (even_parity ? tx_parity_acc : ~tx_parity_acc);

    // Number of 16x ticks for stop bit: 16 (1 stop), 24 (1.5 stop for 5b), 32 (2 stop)
    wire [4:0] stop_ticks_minus1 = !two_stop        ? 5'd15 :
                                   (lcr[1:0] == 2'b00) ? 5'd23 : 5'd31;

    always @(*) begin
        tx_pop = !tx_fifo_clr && baud_tick && (tx_count > 5'd0) &&
                 ((tx_state == TX_IDLE) ||
                  ((tx_state == TX_STOP) && (tx_tick_cnt >= stop_ticks_minus1)));
    end

    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            tx_state      <= TX_IDLE;
            tx_shift      <= 8'h00;
            tx_bit_idx    <= 3'd0;
            tx_tick_cnt   <= 5'd0;
            tx_parity_acc <= 1'b0;
            tx_out_reg    <= 1'b1;
        end else begin
            case (tx_state)
                TX_IDLE: begin
                    tx_out_reg <= 1'b1;
                    if (!tx_fifo_clr && baud_tick && (tx_count > 5'd0)) begin
                        tx_shift      <= tx_fifo[tx_rptr];
                        tx_parity_acc <= 1'b0;
                        tx_bit_idx    <= 3'd0;
                        tx_tick_cnt   <= 5'd0;
                        tx_out_reg    <= 1'b0; // Start bit (baud_tick aligned)
                        tx_state      <= TX_START;
                    end
                end

                TX_START: begin
                    tx_out_reg <= 1'b0;
                    if (baud_tick) begin
                        if (tx_tick_cnt == 5'd15) begin
                            tx_tick_cnt   <= 5'd0;
                            tx_out_reg    <= tx_shift[0];
                            tx_parity_acc <= tx_shift[0];
                            tx_shift      <= {1'b0, tx_shift[7:1]};
                            tx_bit_idx    <= 3'd0;
                            tx_state      <= TX_DATA;
                        end else begin
                            tx_tick_cnt <= tx_tick_cnt + 5'd1;
                        end
                    end
                end

                TX_DATA: begin
                    if (baud_tick) begin
                        if (tx_tick_cnt == 5'd15) begin
                            tx_tick_cnt <= 5'd0;
                            if (tx_bit_idx >= data_bits_minus1) begin
                                if (parity_en) begin
                                    tx_out_reg <= tx_parity_bit;
                                    tx_state   <= TX_PARITY;
                                end else begin
                                    tx_out_reg <= 1'b1; // Stop bit
                                    tx_state   <= TX_STOP;
                                end
                            end else begin
                                tx_bit_idx    <= tx_bit_idx + 3'd1;
                                tx_out_reg    <= tx_shift[0];
                                tx_parity_acc <= tx_parity_acc ^ tx_shift[0];
                                tx_shift      <= {1'b0, tx_shift[7:1]};
                            end
                        end else begin
                            tx_tick_cnt <= tx_tick_cnt + 5'd1;
                        end
                    end
                end

                TX_PARITY: begin
                    if (baud_tick) begin
                        if (tx_tick_cnt == 5'd15) begin
                            tx_tick_cnt <= 5'd0;
                            tx_out_reg  <= 1'b1; // Stop bit
                            tx_state    <= TX_STOP;
                        end else begin
                            tx_tick_cnt <= tx_tick_cnt + 5'd1;
                        end
                    end
                end

                TX_STOP: begin
                    tx_out_reg <= 1'b1;
                    if (baud_tick) begin
                        if (tx_tick_cnt >= stop_ticks_minus1) begin
                            tx_tick_cnt <= 5'd0;
                            if (!tx_fifo_clr && (tx_count > 5'd0)) begin
                                tx_shift      <= tx_fifo[tx_rptr];
                                tx_parity_acc <= 1'b0;
                                tx_bit_idx    <= 3'd0;
                                tx_out_reg    <= 1'b0; // Back-to-back start bit
                                tx_state      <= TX_START;
                            end else begin
                                tx_state <= TX_IDLE;
                            end
                        end else begin
                            tx_tick_cnt <= tx_tick_cnt + 5'd1;
                        end
                    end
                end

                default: begin
                    tx_state   <= TX_IDLE;
                    tx_out_reg <= 1'b1;
                end
            endcase
        end
    end

    // =========================================================================
    // 6. Serial Receiver (RX Shift Register + 16x Mid-Bit Sampler)
    // =========================================================================
    reg rxd_meta, rxd_sync;
    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            rxd_meta <= 1'b1;
            rxd_sync <= 1'b1;
        end else begin
            rxd_meta <= rxd;
            rxd_sync <= rxd_meta;
        end
    end

    wire rxd_eff = mcr_loop ? txd_internal : rxd_sync;

    localparam [2:0] RX_IDLE      = 3'd0,
                     RX_START     = 3'd1,
                     RX_DATA      = 3'd2,
                     RX_PARITY    = 3'd3,
                     RX_STOP      = 3'd4,
                     RX_WAIT_HIGH = 3'd5;

    reg [2:0] rx_state;
    reg [7:0] rx_shift;
    reg [2:0] rx_bit_idx;
    reg [3:0] rx_tick_cnt;
    reg       rx_parity_acc;
    reg       rx_parity_err;
    reg       rx_all_zero;

    reg        rx_push;
    reg [10:0] rx_push_entry;

    wire [7:0] rx_data_mask = (lcr[1:0] == 2'b00) ? 8'h1F :
                              (lcr[1:0] == 2'b01) ? 8'h3F :
                              (lcr[1:0] == 2'b10) ? 8'h7F : 8'hFF;

    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            rx_state      <= RX_IDLE;
            rx_shift      <= 8'h00;
            rx_bit_idx    <= 3'd0;
            rx_tick_cnt   <= 4'd0;
            rx_parity_acc <= 1'b0;
            rx_parity_err <= 1'b0;
            rx_all_zero   <= 1'b1;
            rx_push       <= 1'b0;
            rx_push_entry <= 11'd0;
        end else begin
            rx_push <= 1'b0;

            case (rx_state)
                RX_IDLE: begin
                    if (!rxd_eff) begin
                        rx_tick_cnt   <= 4'd0;
                        rx_shift      <= 8'h00;
                        rx_bit_idx    <= 3'd0;
                        rx_parity_acc <= 1'b0;
                        rx_parity_err <= 1'b0;
                        rx_all_zero   <= 1'b1;
                        rx_state      <= RX_START;
                    end
                end

                RX_START: begin
                    if (baud_tick) begin
                        if (rx_tick_cnt == 4'd7) begin
                            if (!rxd_eff) begin
                                rx_tick_cnt <= 4'd0;
                                rx_state    <= RX_DATA;
                            end else begin
                                // False start glitch
                                rx_state <= RX_IDLE;
                            end
                        end else begin
                            rx_tick_cnt <= rx_tick_cnt + 4'd1;
                        end
                    end
                end

                RX_DATA: begin
                    if (baud_tick) begin
                        if (rx_tick_cnt == 4'd15) begin
                            rx_tick_cnt          <= 4'd0;
                            rx_shift[rx_bit_idx] <= rxd_eff;
                            rx_parity_acc        <= rx_parity_acc ^ rxd_eff;
                            if (rxd_eff) begin
                                rx_all_zero <= 1'b0;
                            end
                            if (rx_bit_idx >= data_bits_minus1) begin
                                rx_state <= parity_en ? RX_PARITY : RX_STOP;
                            end else begin
                                rx_bit_idx <= rx_bit_idx + 3'd1;
                            end
                        end else begin
                            rx_tick_cnt <= rx_tick_cnt + 4'd1;
                        end
                    end
                end

                RX_PARITY: begin
                    if (baud_tick) begin
                        if (rx_tick_cnt == 4'd15) begin
                            rx_tick_cnt <= 4'd0;
                            if (rxd_eff) begin
                                rx_all_zero <= 1'b0;
                            end
                            if (stick_parity) begin
                                rx_parity_err <= (rxd_eff != ~even_parity);
                            end else begin
                                rx_parity_err <= (rxd_eff != (even_parity ? rx_parity_acc : ~rx_parity_acc));
                            end
                            rx_state <= RX_STOP;
                        end else begin
                            rx_tick_cnt <= rx_tick_cnt + 4'd1;
                        end
                    end
                end

                RX_STOP: begin
                    if (baud_tick) begin
                        if (rx_tick_cnt == 4'd15) begin
                            rx_tick_cnt <= 4'd0;
                            rx_push     <= 1'b1;
                            // Entry = {BI, FE, PE, data[7:0]}
                            // Suppress PE when Break (all-zero frame + low stop bit) is detected
                            rx_push_entry <= {
                                (!rxd_eff && rx_all_zero),                     // BI
                                (!rxd_eff && !rx_all_zero),                    // FE
                                (rx_parity_err && !(!rxd_eff && rx_all_zero)), // PE
                                (rx_shift & rx_data_mask)
                            };
                            rx_state <= rxd_eff ? RX_IDLE : RX_WAIT_HIGH;
                        end else begin
                            rx_tick_cnt <= rx_tick_cnt + 4'd1;
                        end
                    end
                end

                RX_WAIT_HIGH: begin
                    if (rxd_eff) begin
                        rx_state <= RX_IDLE;
                    end
                end

                default: begin
                    rx_state <= RX_IDLE;
                end
            endcase
        end
    end

    // =========================================================================
    // 7. Line Status (LSR), Modem Status (MSR), and Interrupt Controller (IIR)
    // =========================================================================
    reg       lsr_oe;

    // 2-FF synchronizers for asynchronous external modem inputs
    reg cts_n_meta, cts_n_sync;
    reg dsr_n_meta, dsr_n_sync;
    reg ri_n_meta,  ri_n_sync;
    reg dcd_n_meta, dcd_n_sync;

    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            cts_n_meta <= 1'b1;
            cts_n_sync <= 1'b1;
            dsr_n_meta <= 1'b1;
            dsr_n_sync <= 1'b1;
            ri_n_meta  <= 1'b1;
            ri_n_sync  <= 1'b1;
            dcd_n_meta <= 1'b1;
            dcd_n_sync <= 1'b1;
        end else begin
            cts_n_meta <= cts_n;
            cts_n_sync <= cts_n_meta;
            dsr_n_meta <= dsr_n;
            dsr_n_sync <= dsr_n_meta;
            ri_n_meta  <= ri_n;
            ri_n_sync  <= ri_n_meta;
            dcd_n_meta <= dcd_n;
            dcd_n_sync <= dcd_n_meta;
        end
    end

    // Modem status inputs (active-high logic; looped back from MCR in LOOP mode)
    wire msr_cts = mcr_loop ? mcr_rts  : ~cts_n_sync;
    wire msr_dsr = mcr_loop ? mcr_dtr  : ~dsr_n_sync;
    wire msr_ri  = mcr_loop ? mcr_out1 : ~ri_n_sync;
    wire msr_dcd = mcr_loop ? mcr_out2 : ~dcd_n_sync;

    reg  msr_cts_prev, msr_dsr_prev, msr_ri_prev, msr_dcd_prev;
    reg  msr_dcts, msr_ddsr, msr_teri, msr_ddcd;
    reg  [1:0] msr_init_cnt;

    wire lsr_dr   = (rx_count > 5'd0);
    wire lsr_thre = (tx_count == 5'd0);
    wire lsr_temt = (tx_count == 5'd0) && !tx_busy;
    wire lsr_rxfe = fcr_fifo_en && (rx_err_count > 5'd0);

    // Expose head-of-FIFO PE/FE/BI (cleared in-place on LSR read per 16550A)
    wire head_pe      = (rx_count > 5'd0) && rx_head[8];
    wire head_fe      = (rx_count > 5'd0) && rx_head[9];
    wire head_bi      = (rx_count > 5'd0) && rx_head[10];
    wire head_has_err = head_pe || head_fe || head_bi;

    wire [7:0] lsr_val = {
        lsr_rxfe,
        lsr_temt,
        lsr_thre,
        head_bi,
        head_fe,
        head_pe,
        lsr_oe,
        lsr_dr
    };

    wire [7:0] msr_val = {
        msr_dcd,
        msr_ri,
        msr_dsr,
        msr_cts,
        msr_ddcd,
        msr_teri,
        msr_ddsr,
        msr_dcts
    };

    // RX FIFO trigger level
    reg [4:0] rx_trig_level;
    always @(*) begin
        if (!fcr_fifo_en) begin
            rx_trig_level = 5'd1;
        end else begin
            case (fcr_rx_trig)
                2'b00: rx_trig_level = 5'd1;
                2'b01: rx_trig_level = 5'd4;
                2'b10: rx_trig_level = 5'd8;
                2'b11: rx_trig_level = 5'd14;
            endcase
        end
    end

    // Character Timeout Indication (CTI) & THRE interrupt pending flags
    reg [9:0] cti_cnt;
    reg       cti_ip;
    reg       thre_ip;

    wire rls_pending  = ier[2] && (lsr_oe || head_has_err);
    wire rda_pending  = ier[0] && (rx_count >= rx_trig_level);
    wire cti_pending  = ier[0] && fcr_fifo_en && cti_ip && (rx_count > 5'd0);
    wire thre_pending = ier[1] && thre_ip;
    wire msi_pending  = ier[3] && (msr_dcts || msr_ddsr || msr_teri || msr_ddcd);

    reg [3:0] iir_id;
    always @(*) begin
        if (rls_pending) begin
            iir_id = 4'b0110; // Receiver Line Status
        end else if (rda_pending) begin
            iir_id = 4'b0100; // Received Data Available
        end else if (cti_pending) begin
            iir_id = 4'b1100; // Character Timeout Indication
        end else if (thre_pending) begin
            iir_id = 4'b0010; // Transmitter Holding Register Empty
        end else if (msi_pending) begin
            iir_id = 4'b0000; // Modem Status
        end else begin
            iir_id = 4'b0001; // No interrupt pending
        end
    end

    wire [7:0] iir_val = {fcr_fifo_en, fcr_fifo_en, 2'b00, iir_id};
    assign irq = (iir_id != 4'b0001);
    assign irq_vec = {msi_pending, rls_pending, thre_pending, (rda_pending || cti_pending)};

    // Register read word mux (natural 32-bit lanes; RAZ for offsets 8..15)
    always @(*) begin
        if (s_axi_araddr[3]) begin
            reg_rd_word = 32'h0000_0000;
        end else if (!s_axi_araddr[2]) begin
            reg_rd_word = {
                lcr,
                iir_val,
                (dlab ? dlm : {4'b0000, ier}),
                (dlab ? dll : rbr_val)
            };
        end else begin
            reg_rd_word = {
                scr,
                msr_val,
                lsr_val,
                {3'b000, mcr}
            };
        end
    end

    // =========================================================================
    // 8. Register Writes, FIFO State Updates, and Status Clear Logic
    // =========================================================================
    wire lsr_read = reg_rd_valid && (reg_rd_addr == 3'd5);
    wire msr_read = reg_rd_valid && (reg_rd_addr == 3'd6);
    wire iir_read = reg_rd_valid && (reg_rd_addr == 3'd2);

    wire [4:0] fifo_max         = fcr_fifo_en ? 5'd16 : 5'd1;
    wire       rx_push_has_err  = |rx_push_entry[10:8];
    wire       rx_pop_has_err   = |rx_head[10:8];
    wire       lsr_clr_head_err = lsr_read && head_has_err;

    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            dll         <= 8'h01;
            dlm         <= 8'h00;
            ier         <= 4'h0;
            fcr_fifo_en <= 1'b0;
            fcr_rx_trig <= 2'b00;
            lcr         <= 8'h00;
            mcr         <= 5'h00;
            scr         <= 8'h00;

            tx_wptr     <= 4'd0;
            tx_rptr     <= 4'd0;
            tx_count    <= 5'd0;

            rx_wptr      <= 4'd0;
            rx_rptr      <= 4'd0;
            rx_count     <= 5'd0;
            rx_err_count <= 5'd0;

            lsr_oe       <= 1'b0;

            msr_cts_prev <= 1'b0;
            msr_dsr_prev <= 1'b0;
            msr_ri_prev  <= 1'b0;
            msr_dcd_prev <= 1'b0;
            msr_dcts     <= 1'b0;
            msr_ddsr     <= 1'b0;
            msr_teri     <= 1'b0;
            msr_ddcd     <= 1'b0;
            msr_init_cnt <= 2'd0;

            cti_cnt      <= 10'd0;
            cti_ip       <= 1'b0;
            thre_ip      <= 1'b1;
        end else begin
            // -----------------------------------------------------------------
            // Control Register Writes (per-lane WSTRB enables)
            // -----------------------------------------------------------------
            if (dll_wr) begin
                dll <= wr_lane0;
            end
            if (dlm_wr) begin
                dlm <= wr_lane1;
            end
            if (ier_wr) begin
                ier <= wr_lane1[3:0];
            end
            if (fcr_write) begin
                fcr_fifo_en <= wr_lane2[0];
                if (wr_lane2[0]) begin
                    fcr_rx_trig <= wr_lane2[7:6];
                end else begin
                    fcr_rx_trig <= 2'b00;
                end
            end
            if (wr_r3) begin
                lcr <= wr_lane3;
            end
            if (wr_r4) begin
                mcr <= wr_lane0[4:0];
            end
            if (wr_r7) begin
                scr <= wr_lane3;
            end

            // -----------------------------------------------------------------
            // TX FIFO Update
            // -----------------------------------------------------------------
            if (tx_fifo_clr) begin
                tx_wptr  <= 4'd0;
                tx_rptr  <= 4'd0;
                tx_count <= 5'd0;
            end else begin
                case ({tx_push, tx_pop})
                    2'b10: begin
                        if (tx_count < fifo_max) begin
                            tx_fifo[tx_wptr] <= wr_lane0;
                            tx_wptr          <= tx_wptr + 4'd1;
                            tx_count         <= tx_count + 5'd1;
                        end else if (!fcr_fifo_en) begin
                            tx_fifo[tx_rptr] <= wr_lane0;
                        end
                    end
                    2'b01: begin
                        tx_rptr  <= tx_rptr + 4'd1;
                        tx_count <= tx_count - 5'd1;
                    end
                    2'b11: begin
                        tx_fifo[tx_wptr] <= wr_lane0;
                        tx_wptr          <= tx_wptr + 4'd1;
                        tx_rptr          <= tx_rptr + 4'd1;
                    end
                    default: ;
                endcase
            end

            // -----------------------------------------------------------------
            // THRE Interrupt Pending Flag (16550A exact semantics)
            // Note: In multi-vector MSI-X mode (irq_vec), reading IIR only clears
            // thre_ip when THRE is the highest-priority pending interrupt
            // (iir_id == 4'b0010); independent TX ISRs should mask IER[1] when
            // the TX queue is empty.
            // -----------------------------------------------------------------
            if (tx_fifo_clr) begin
                // TX FIFO clear takes precedence over a same-cycle THR write
                thre_ip <= 1'b1;
            end else if (tx_push) begin
                // Writing THR clears THRE interrupt
                thre_ip <= 1'b0;
            end else if (tx_pop && (tx_count == 5'd1)) begin
                // TX FIFO just became empty
                thre_ip <= 1'b1;
            end else if (ier_wr && wr_lane1[1] && !ier[1] && (tx_count == 5'd0)) begin
                // IER[1] (ETBEI) enabled while TX FIFO is empty
                thre_ip <= 1'b1;
            end else if (iir_read && (iir_id == 4'b0010)) begin
                // Reading IIR while THRE is the reported interrupt clears it
                thre_ip <= 1'b0;
            end

            // -----------------------------------------------------------------
            // RX FIFO & Line Status Error Flags
            // -----------------------------------------------------------------
            if (lsr_read) begin
                lsr_oe <= 1'b0;
            end

            if (rx_fifo_clr) begin
                rx_wptr      <= 4'd0;
                rx_rptr      <= 4'd0;
                rx_count     <= 5'd0;
                rx_err_count <= 5'd0;
                lsr_oe       <= 1'b0;
            end else begin
                if (lsr_clr_head_err) begin
                    rx_fifo[rx_rptr][10:8] <= 3'b000;
                end

                case ({rx_push, rx_pop})
                    2'b10: begin
                        if (rx_count < fifo_max) begin
                            rx_fifo[rx_wptr] <= rx_push_entry;
                            rx_wptr          <= rx_wptr + 4'd1;
                            rx_count         <= rx_count + 5'd1;
                            rx_err_count     <= rx_err_count
                                                + (rx_push_has_err  ? 5'd1 : 5'd0)
                                                - (lsr_clr_head_err ? 5'd1 : 5'd0);
                        end else begin
                            lsr_oe <= 1'b1;
                            if (!fcr_fifo_en) begin
                                // 16450 mode: newly received byte overwrites RBR
                                rx_fifo[rx_rptr] <= rx_push_entry;
                                rx_err_count     <= rx_push_has_err ? 5'd1 : 5'd0;
                            end else if (lsr_clr_head_err && (rx_err_count > 5'd0)) begin
                                rx_err_count <= rx_err_count - 5'd1;
                            end
                        end
                    end
                    2'b01: begin
                        rx_rptr  <= rx_rptr + 4'd1;
                        rx_count <= rx_count - 5'd1;
                        if (rx_pop_has_err && (rx_err_count > 5'd0)) begin
                            rx_err_count <= rx_err_count - 5'd1;
                        end
                    end
                    2'b11: begin
                        rx_fifo[rx_wptr] <= rx_push_entry;
                        rx_wptr          <= rx_wptr + 4'd1;
                        rx_rptr          <= rx_rptr + 4'd1;
                        rx_err_count     <= rx_err_count
                                            + (rx_push_has_err ? 5'd1 : 5'd0)
                                            - (rx_pop_has_err  ? 5'd1 : 5'd0);
                    end
                    default: begin
                        if (lsr_clr_head_err && (rx_err_count > 5'd0)) begin
                            rx_err_count <= rx_err_count - 5'd1;
                        end
                    end
                endcase
            end

            // -----------------------------------------------------------------
            // Character Timeout Indication (CTI): 4 char times (~640 16x ticks)
            // -----------------------------------------------------------------
            if (!fcr_fifo_en || rx_fifo_clr || rx_push || rx_pop || (rx_count == 5'd0)) begin
                cti_cnt <= 10'd0;
                cti_ip  <= 1'b0;
            end else if (baud_tick) begin
                if (cti_cnt >= 10'd640) begin
                    cti_ip <= 1'b1;
                end else begin
                    cti_cnt <= cti_cnt + 10'd1;
                end
            end

            // -----------------------------------------------------------------
            // Modem Status Delta Tracking (mask deltas during 3-cycle sync settle)
            // -----------------------------------------------------------------
            msr_cts_prev <= msr_cts;
            msr_dsr_prev <= msr_dsr;
            msr_ri_prev  <= msr_ri;
            msr_dcd_prev <= msr_dcd;

            if (msr_init_cnt < 2'd3) begin
                msr_init_cnt <= msr_init_cnt + 2'd1;
                msr_dcts     <= 1'b0;
                msr_ddsr     <= 1'b0;
                msr_teri     <= 1'b0;
                msr_ddcd     <= 1'b0;
            end else if (msr_read) begin
                msr_dcts <= (msr_cts != msr_cts_prev);
                msr_ddsr <= (msr_dsr != msr_dsr_prev);
                msr_teri <= (msr_ri_prev && !msr_ri);
                msr_ddcd <= (msr_dcd != msr_dcd_prev);
            end else begin
                if (msr_cts != msr_cts_prev) msr_dcts <= 1'b1;
                if (msr_dsr != msr_dsr_prev) msr_ddsr <= 1'b1;
                if (msr_ri_prev && !msr_ri)  msr_teri <= 1'b1;
                if (msr_dcd != msr_dcd_prev) msr_ddcd <= 1'b1;
            end
        end
    end

endmodule
