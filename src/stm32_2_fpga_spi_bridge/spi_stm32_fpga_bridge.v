`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: spi_stm32_fpga_bridge
// Description: High-speed SPI Slave Bridge for STM32 (Mode 0, MSB first).
//              Supports 1-cycle registered read pipeline (data_rd_dev_r in top)
//              so the 6-device read bus splits across two 100 MHz clock cycles
//              with >4 ns setup margin while staying well ahead of SCK falling.
//              Scalar ASYNC_REG synchronizers prevent Xst:638 and prevent XST
//              from merging sck_sync with u_spi_dma.
//////////////////////////////////////////////////////////////////////////////////

module spi_stm32_fpga_bridge (
    input  wire        clk,       // System clock (100 MHz)
    input  wire        rst,       // Synchronous reset active high
    
    // --- SPI Interface (Mode 0) ---
    input  wire        spi_in,    // MOSI
    input  wire        sck_in,    // SCK 
    input  wire        nss_in,    // CS (Active Low)
    output reg         spi_out,   // MISO
    
    // --- Internal Local Bus ---
    // MAX_FANOUT bounds the address net replication across the 6 device blocks.
    // 250 (was 100): at 100 the replication pass emptied the original FF of
    // bit 2 and XST reported WARNING:Xst:2677 "unconnected"; the larger cap
    // keeps replication coarser with the originals still loaded.
    (* MAX_FANOUT = 250 *)
    output reg  [9:0]  addr,      // 10-bit Address
    output reg  [15:0] dout,      // Data to FPGA (Write)
    input  wire [15:0] din,       // Data from FPGA (Read, valid 1 clk after 'rd')
    output reg         wr_strobe, // Write pulse (1 clk wide)
    output reg         rd,        // Read strobe to devices (1 clk wide)
    output wire        busy       // Bridge status
);

    // =========================================================================
    // 1. SCALAR SYNCHRONIZERS & EDGE DETECTORS
    // Scalar stages avoid XST:638 KEEP conflicts; EQUIVALENT_REGISTER_REMOVAL=NO
    // keeps this bridge's SCK/MOSI synchronizers independent from u_spi_dma.
    // =========================================================================
    (* ASYNC_REG = "TRUE", EQUIVALENT_REGISTER_REMOVAL = "NO" *) reg sck_s0;
    (* ASYNC_REG = "TRUE", EQUIVALENT_REGISTER_REMOVAL = "NO" *) reg sck_s1;
    (* EQUIVALENT_REGISTER_REMOVAL = "NO" *)                     reg sck_s2;

    (* ASYNC_REG = "TRUE", EQUIVALENT_REGISTER_REMOVAL = "NO" *) reg nss_s0;
    (* ASYNC_REG = "TRUE", EQUIVALENT_REGISTER_REMOVAL = "NO" *) reg nss_s1;
    (* EQUIVALENT_REGISTER_REMOVAL = "NO" *)                     reg nss_s2;

    (* ASYNC_REG = "TRUE", EQUIVALENT_REGISTER_REMOVAL = "NO" *) reg mosi_s0;
    (* ASYNC_REG = "TRUE", EQUIVALENT_REGISTER_REMOVAL = "NO" *) reg mosi_s1;

    always @(posedge clk) begin
        if (rst) begin
            sck_s0  <= 1'b0;
            sck_s1  <= 1'b0;
            sck_s2  <= 1'b0;
            nss_s0  <= 1'b1;
            nss_s1  <= 1'b1;
            nss_s2  <= 1'b1;
            mosi_s0 <= 1'b0;
            mosi_s1 <= 1'b0;
        end else begin
            sck_s0  <= sck_in;
            sck_s1  <= sck_s0;
            sck_s2  <= sck_s1;
            nss_s0  <= nss_in;
            nss_s1  <= nss_s0;
            nss_s2  <= nss_s1;
            mosi_s0 <= spi_in;
            mosi_s1 <= mosi_s0;
        end
    end

    wire sck_rising  = (~sck_s2) &  sck_s1;
    wire sck_falling =  sck_s2   & (~sck_s1);
    wire nss_active  = ~nss_s2;

    assign busy = nss_active;

    // =========================================================================
    // 2. MAIN SPI STATE MACHINE
    // Read timing (at 100 MHz clk):
    //   T0 (sck_rising bit 15): latch addr, assert rd=1
    //   T1 (rd==1):             top latches device cpu_do -> data_rd_dev_r; rd_d<=1
    //   T2 (rd_d==1):           OR of data_rd_dev_r -> tx_shifter (20 ns total)
    //   T4..T8 (sck_falling):   shift tx_shifter[15] onto MISO
    // =========================================================================
    reg [5:0]  bit_cnt;
    reg [14:0] rx_shifter; // 15 bits: at bit 15, [14]=R/W and [8:0]=addr[9:1]
    reg [15:0] tx_shifter;
    reg        is_write;
    reg        rd_d;       // 1-cycle delayed read strobe for registered read bus

    always @(posedge clk) begin
        if (rst) begin
            bit_cnt    <= 6'd0;
            rx_shifter <= 15'd0;
            tx_shifter <= 16'd0;
            addr       <= 10'd0;
            dout       <= 16'd0;
            wr_strobe  <= 1'b0;
            rd         <= 1'b0;
            rd_d       <= 1'b0;
            is_write   <= 1'b0;
            spi_out    <= 1'b0;
        end else if (!nss_active) begin
            bit_cnt    <= 6'd0;
            rx_shifter <= 15'd0;
            wr_strobe  <= 1'b0;
            rd         <= 1'b0;
            rd_d       <= 1'b0;
            is_write   <= 1'b0;
            spi_out    <= 1'b0;
        end else begin
            // Default strobe values
            wr_strobe <= 1'b0;
            rd        <= 1'b0;
            rd_d      <= rd;

            // --- 1. REGISTERED READ LATCH (1 clk after device decode) ---
            if (rd_d) begin
                tx_shifter <= din;
            end

            // --- 2. MOSI PATH (Sampling on SCK Rising Edge) ---
            if (sck_rising) begin
                bit_cnt    <= bit_cnt + 6'd1;
                rx_shifter <= {rx_shifter[13:0], mosi_s1};

                // HEADER COMPLETE: Received 16 bits (Word 1: Command + Address)
                if (bit_cnt == 6'd15) begin
                    is_write <= rx_shifter[14];
                    addr     <= {rx_shifter[8:0], mosi_s1};

                    if (rx_shifter[14] == 1'b0) begin
                        rd <= 1'b1; // Trigger 1-clk read pulse to devices
                    end
                end

                // WRITE EXECUTION: Received 32 bits total (Word 2: Write Data)
                if (bit_cnt == 6'd31) begin
                    if (is_write) begin
                        dout      <= {rx_shifter[14:0], mosi_s1};
                        wr_strobe <= 1'b1;
                    end
                end
            end

            // --- 3. MISO PATH (Shifting on SCK Falling Edge) ---
            if (sck_falling && (bit_cnt >= 6'd16)) begin
                if (!is_write) begin
                    spi_out    <= tx_shifter[15];
                    tx_shifter <= {tx_shifter[14:0], 1'b0};
                end else begin
                    spi_out    <= 1'b0;
                end
            end
        end
    end

endmodule
