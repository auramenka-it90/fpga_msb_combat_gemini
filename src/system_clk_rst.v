`include "define.v"
`timescale 1ns / 1ps

// =============================================================================
// MODULE: system_clk_rst
// 
// DESCRIPTION:
//  System Clock Management, Power-On Reset (POR), and Master Tick Generator.
//  - Frequency Synthesis: 60.000 MHz (In) -> 100.000 MHz (Out) via DCM_SP.
//  - Startup Safety: Integrated 16-cycle Power-On Reset pulse for DCM.
//  - System Reset: 8-stage Asynchronous Assert Synchronous Deassert (AASD).
//  - Timebase: 1 kHz single-cycle heartbeat tick generator.
//
//  Target Silicon: Xilinx Spartan-6 (XC6SLX...)
//  Toolchain:      ISE 14.7 / XST
//  All comments in ASCII English.
// =============================================================================

module system_clk_rst (
    input  wire  ext_clk_60,      // Primary External Oscillator Input (60 MHz)
    output wire  clk_100,         // Internal Global System Clock (100 MHz)
    output wire  rst_sync,        // Master Synchronous System Reset (Active High)
    output reg   tick_1khz        // 1 kHz Single-Cycle System Heartbeat Strobe
);

    // =========================================================================
    // CONSTANT BIT-WIDTH CALCULATION FUNCTION
    // Shared implementation (see src/clog2_func.vh)
    // =========================================================================
`include "clog2_func.vh"

    // =========================================================================
    // CLOCK DISTRIBUTION WIRES & BUFFERS
    // =========================================================================
    wire clk_60_ibufg;
    wire clk_fx_raw;
    wire clk_0_raw;
    wire clk_fb;
    wire locked;
    wire [7:0] dcm_status;

    // DCM health: LOCKED=1 and neither CLKIN_STOPPED (bit1) nor CLKFX_STOPPED (bit2)
    wire dcm_healthy = locked & ~dcm_status[2] & ~dcm_status[1];

    // Dedicated Global Input Clock Buffer
    IBUFG clk_in_buf (
        .I (ext_clk_60), 
        .O (clk_60_ibufg)
    );

    // =========================================================================
    // POWER-ON RESET (POR) & AUTO-RELOCK WATCHDOG FOR DCM_SP (60 MHz domain)
    // - Generates a 15-cycle reset pulse (250 ns, spec >= 3 CLKIN cycles) at
    //   startup to ensure robust DCM locking (Spartan-6 Errata mitigation).
    // - If DCM loses lock or fails to lock within 2^17 cycles (~2.18 ms >>
    //   max T_LOCK ~100 us), automatically re-arms a fresh 15-cycle RST pulse.
    // =========================================================================
    // Scalar stages: ASYNC_REG on a multi-bit bus makes XST report
    // WARNING:Xst:638 KEEP conflicts (bus-merge vs keep), scalars are clean.
    (* ASYNC_REG = "TRUE" *) reg dcm_ok_s0 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg dcm_ok_s1 = 1'b0;
    reg [3:0]  dcm_por_cnt    = 4'hF; // Initialized via FPGA Bitstream INIT
    reg [16:0] dcm_relock_cnt = 17'd0;

    always @(posedge clk_60_ibufg) begin
        dcm_ok_s0 <= dcm_healthy;
        dcm_ok_s1 <= dcm_ok_s0;

        if (dcm_por_cnt != 4'd0) begin
            dcm_por_cnt    <= dcm_por_cnt - 4'd1;
            dcm_relock_cnt <= 17'd0;
        end else if (dcm_ok_s1) begin
            dcm_relock_cnt <= 17'd0;
        end else begin
            if (&dcm_relock_cnt) begin
                dcm_por_cnt    <= 4'hF;
                dcm_relock_cnt <= 17'd0;
            end else begin
                dcm_relock_cnt <= dcm_relock_cnt + 17'd1;
            end
        end
    end

    wire dcm_rst = (dcm_por_cnt != 4'd0);

    // =========================================================================
    // SPARTAN-6 DIGITAL CLOCK MANAGER (DCM_SP)
    // Multiplication: 60 MHz * (5 / 3) = 100 MHz
    // =========================================================================
    DCM_SP #(
        .CLKFX_MULTIPLY    (5),             // Multiplier M = 5
        .CLKFX_DIVIDE      (3),             // Divider D = 3
        .CLKIN_PERIOD      (16.666667),     // Input Clock Period (60.000 MHz = 16.666667 ns)
        .CLK_FEEDBACK      ("1X"),          // 1X Feedback on CLK0 for precise DLL deskew
        .STARTUP_WAIT      ("FALSE"),       // Non-blocking bitstream startup
        .PHASE_SHIFT       (0),
        .CLKOUT_PHASE_SHIFT("NONE"),
        .DESKEW_ADJUST     ("SYSTEM_SYNCHRONOUS")
    ) dcm_inst (
        .CLKIN             (clk_60_ibufg),
        .CLKFB             (clk_fb),
        .RST               (dcm_rst),       // Driven by POR counter
        .CLKFX             (clk_fx_raw),    // 100 MHz synthesized output
        .CLK0              (clk_0_raw),     // 60 MHz feedback output
        .LOCKED            (locked),        // Frequency & Phase lock status flag
        .PSEN              (1'b0),
        .PSINCDEC          (1'b0),
        .PSCLK             (1'b0),
        .DSSEN             (1'b0),
        .CLK90             (),
        .CLK180            (),
        .CLK270            (),
        .CLK2X             (),
        .CLK2X180          (),
        .CLKDV             (),
        .CLKFX180          (),
        .STATUS            (dcm_status),
        .PSDONE            ()
    );

    // Primary 100 MHz Global Clock Tree Driver
    BUFG clk_out_buf (
        .I (clk_fx_raw), 
        .O (clk_100)
    );

    // 60 MHz Feedback Loop Global Clock Tree Driver
    BUFG clk_fb_buf (
        .I (clk_0_raw),  
        .O (clk_fb)
    );

    // =========================================================================
    // MASTER RESET BRIDGE (AASD - Asynchronous Assert, Synchronous Deassert)
    // Guarantees zero metastability on reset release across the 100 MHz domain.
    // =========================================================================
    reg [7:0] sync_reg = 8'hFF;
    wire rst_async = ~dcm_healthy;

    always @(posedge clk_100 or posedge rst_async) begin
        if (rst_async) begin
            sync_reg <= 8'hFF;
        end else begin
            sync_reg <= {sync_reg[6:0], 1'b0};
        end
    end

    assign rst_sync = sync_reg[7];

    // =========================================================================
    // 1 kHz SYSTEM HEARTBEAT TICK GENERATOR
    // Period: 100,000 cycles of 100 MHz = 1.000 ms (1 kHz)
    // =========================================================================
    localparam CNT_LIMIT = `_D_DIV_1kHz_; // 99999 ticks (from define.v)
    localparam CNT_WIDTH = f_clog2(CNT_LIMIT); 
    
    reg [CNT_WIDTH-1:0] tick_cnt;

    always @(posedge clk_100) begin
        if (rst_sync) begin
            tick_cnt  <= {CNT_WIDTH{1'b0}};
            tick_1khz <= 1'b0;
        end else begin
            if (tick_cnt >= CNT_LIMIT) begin
                tick_cnt  <= {CNT_WIDTH{1'b0}};
                tick_1khz <= 1'b1;         // Single clock cycle strobe
            end else begin
                tick_cnt  <= tick_cnt + 1'b1;
                tick_1khz <= 1'b0;
            end
        end
    end

endmodule