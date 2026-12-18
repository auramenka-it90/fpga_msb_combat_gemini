`include "define.v"
`timescale 1ns / 1ps
// =============================================================================
// Self-checking TB for spi_stm32_fpga_bridge (PSPM-proven version, T2 read
// snapshot inside the bridge). Replicates the msb_main wiring: 3 devices with
// "rd_* && cpu_rd, default 0" semantics feeding din combinationally (no
// stage-2 register: msb_main has no read&clear sources, see interrupt W1C).
// Behavioral Mode-0 master drives header+word; half-period is swept.
// Checks: write/readback on all 3 devices, ROM read, undefined-register read
// must return exactly 0 (proves the zero invariant), back-to-back frames,
// a mid-frame NSS abort followed by a clean transaction, 2x nominal stress.
// =============================================================================
module tb_spi_stm32_fpga_bridge;

    reg clk = 1'b0;
    always #5 clk = ~clk;
    reg rst = 1'b1;

    reg sck = 1'b0, nss = 1'b0, mosi = 1'b0;
    wire miso;

    wire [9:0]  cfg_addr;
    wire [15:0] cfg_dout;
    wire        cfg_wr, cfg_rd_act;

    // ------------------------------------------- combinational read bus ----
    wire [`_D_DATA_WIDTH_-1:0] cfg_din;
    wire [`_D_S_DEV_ADDR_WIDTH_-1:0] addr_dev = cfg_addr[`_D_S_DEV_HI_:`_D_S_DEV_LO_];
    wire [`_D_S_CHIP_ADDR_WIDTH_-1:0] addr_chip = cfg_addr[`_D_S_CHIP_HI_:`_D_S_CHIP_LO_];

    wire [`_D_S_NUM_OF_DEV_:1] rd_dev, wr_dev;
    genvar j;
    generate
        for (j = 1; j <= `_D_S_NUM_OF_DEV_; j = j + 1) begin: DECODE
            assign rd_dev[j] = (addr_dev == j) ? cfg_rd_act : 1'b0;
            assign wr_dev[j] = (addr_dev == j) ? cfg_wr     : 1'b0;
        end
    endgenerate

    spi_stm32_fpga_bridge dut (
        .clk       (clk),
        .rst       (rst),
        .spi_in    (mosi),
        .sck_in    (sck),
        .nss_in    (nss),
        .spi_out   (miso),
        .addr      (cfg_addr),
        .dout      (cfg_dout),
        .din       (cfg_din),
        .wr_strobe (cfg_wr),
        .rd        (cfg_rd_act),
        .busy      ()
    );

    wire [`_D_DATA_WIDTH_-1:0] dev_do [`_D_S_NUM_OF_DEV_:1];

    tb_spi_dev #(.ID(4'd1)) udev1 (.clk(clk), .rst(rst), .cpu_addr(addr_chip),
        .cpu_rd(rd_dev[1]), .cpu_wr(wr_dev[1]), .cpu_di(cfg_dout), .cpu_do(dev_do[1]));
    tb_spi_dev #(.ID(4'd2)) udev2 (.clk(clk), .rst(rst), .cpu_addr(addr_chip),
        .cpu_rd(rd_dev[2]), .cpu_wr(wr_dev[2]), .cpu_di(cfg_dout), .cpu_do(dev_do[2]));
    tb_spi_dev #(.ID(4'd3)) udev3 (.clk(clk), .rst(rst), .cpu_addr(addr_chip),
        .cpu_rd(rd_dev[3]), .cpu_wr(wr_dev[3]), .cpu_di(cfg_dout), .cpu_do(dev_do[3]));

    // Exact copy of the msb_main registered read slice + multiplexer.
    reg [`_D_DATA_WIDTH_-1:0] data_rd_dev_r [`_D_S_NUM_OF_DEV_:1];
    integer r_dev;
    always @(posedge clk) begin
        if (rst) begin
            for (r_dev = 1; r_dev <= `_D_S_NUM_OF_DEV_; r_dev = r_dev + 1) begin
                data_rd_dev_r[r_dev] <= {`_D_DATA_WIDTH_{1'b0}};
            end
        end else begin
            for (r_dev = 1; r_dev <= `_D_S_NUM_OF_DEV_; r_dev = r_dev + 1) begin
                data_rd_dev_r[r_dev] <= dev_do[r_dev];
            end
        end
    end

    assign cfg_din = (addr_dev == `_D_S_DEBUG_ID_)    ? data_rd_dev_r[`_D_S_DEBUG_ID_]    :
                     (addr_dev == `_D_S_FCS_ID_)      ? data_rd_dev_r[`_D_S_FCS_ID_]      :
                     (addr_dev == `_D_S_INT_CTRL_ID_) ? data_rd_dev_r[`_D_S_INT_CTRL_ID_] :
                     {`_D_DATA_WIDTH_{1'b0}};

    // ------------------------------------------------------------- master --
    integer HALF;
    reg [15:0] rdata;
    reg [15:0] rdata2;

    task xfer;
        input       rw;         // 1 = write
        input [3:0] id;
        input [5:0] ca;
        input [15:0] wdata;
        output [15:0] rdf;
        integer i;
        reg [31:0] txw;
        begin
            // Header as decoded by the bridge:
            // addr[9:0] = the LAST 10 bits of the 16-bit header, R/W = first bit
            txw = {rw, 5'b0, id, ca, wdata};
            nss = 1'b0;
            #(HALF * 2);
            for (i = 0; i < 32; i = i + 1) begin
                mosi = txw[31-i];
                #(HALF);
                sck = 1'b1;
                if (i >= 16) rdf[31-i] = miso;
                #(HALF);
                sck = 1'b0;
            end
            #(HALF);
            nss = 1'b1;
            #(HALF * 4);
        end
    endtask

    function [15:0] romf;      // must match tb_spi_dev internal ROM formula
        input [3:0] id;
        input [5:0] ca;
        begin
            romf = {id, 6'd0, ~ca} + {12'd0, id};
        end
    endfunction

    function [15:0] wpat;
        input [3:0] id;
        begin
            wpat = 16'hB000 + id;
        end
    endfunction

    integer errors = 0;
    reg [3:0] id;
    reg [15:0] got;

    task chk;
        input [8*24-1:0] tag;
        input [15:0] exp;
        input [15:0] gotv;
        begin
            if (gotv !== exp) begin
                errors = errors + 1;
                $display("FAIL t=%0t %0s: got=%h expected=%h", $time, tag, gotv, exp);
            end
        end
    endtask

    task full_dev_roundtrip;
        input [3:0] devid;
        begin
            xfer(1'b1, devid, 6'h02, wpat(devid), got);
            xfer(1'b0, devid, 6'h02, 16'd0, got);
            chk("RWREG readback", wpat(devid), got);
            xfer(1'b0, devid, 6'h01, 16'd0, got);
            chk("ROM read", romf(devid, 6'h01), got);
            xfer(1'b0, devid, 6'h3F, 16'd0, got);   // unimplemented reg: 0
            chk("ZERO invariant", 16'h0000, got);
        end
    endtask

    integer half_list [0:5];
    integer k, limit_half;

    initial begin
        #200 rst = 1'b0;
        #100;

        // functional suite at comfortable 10 MHz (HALF=50 ns)
        HALF = 50;
        for (id = 1; id <= `_D_S_NUM_OF_DEV_; id = id + 1) full_dev_roundtrip(id);

        // back-to-back frames at device 2
        xfer(1'b1, 4'd2, 6'h02, 16'hC0DE, got);
        xfer(1'b0, 4'd2, 6'h02, 16'd0, got);
        chk("b2b readback", 16'hC0DE, got);
        xfer(1'b0, 4'd2, 6'h01, 16'd0, got);
        chk("b2b rom", romf(4'd2, 6'h01), got);

        // mid-frame NSS abort, then clean transaction
        HALF = 50;
        nss = 1'b0; #(200);
        repeat (5) begin sck = ~sck; #(50); end   // messy half clocks
        sck = 1'b0; nss = 1'b1; #(200);
        xfer(1'b1, 4'd2, 6'h02, 16'h1234, got);
        xfer(1'b0, 4'd2, 6'h02, 16'd0, got);
        chk("post-abort readback", 16'h1234, got);

        // speed sweep: find the pipeline limit on device 3
        half_list[0]=50; half_list[1]=40; half_list[2]=30;
        half_list[3]=25; half_list[4]=20; half_list[5]=15;
        limit_half = 0;
        for (k = 0; k < 6; k = k + 1) begin
            HALF = half_list[k];
            xfer(1'b1, 4'd3, 6'h02, wpat(4'd3), rdata);
            xfer(1'b0, 4'd3, 6'h02, 16'd0, rdata);
            if (rdata === wpat(4'd3)) begin
                if (HALF < limit_half || limit_half == 0) limit_half = HALF;
                $display("SWEEP HALF=%0t ns: PASS", HALF);
            end else begin
                $display("SWEEP HALF=%0t ns: FAIL (got %h)", HALF, rdata);
            end
        end
        $display("SPEED: last passing half-period = %0t ns", limit_half);
        // stress: nominal SCK is 6.25 MHz (half period 80 ns);
        // RTL must also survive 2x faster SCK at half period 40 ns
        HALF = 40;
        xfer(1'b1, 4'd3, 6'h02, wpat(4'd3), rdata);
        xfer(1'b0, 4'd3, 6'h02, 16'd0, rdata);
        chk("stress 2x nominal", wpat(4'd3), rdata);

        if (errors == 0)
            $display("=== TB RESULT: ALL CHECKS PASSED ===");
        else
            $display("=== TB RESULT: %0d ERRORS ===", errors);
        $finish;
    end

    initial begin
        #200_000_000;
        $display("=== TB RESULT: TIMEOUT ===");
        $finish;
    end

endmodule

// -----------------------------------------------------------------------------
// Mini peripheral: ROM @6'h01, R/W reg @6'h02, anything else -> 0. Mirrors the
// real MSB blocks: every read strobe gated by cpu_rd, default branch is zero.
// -----------------------------------------------------------------------------
module tb_spi_dev #(
    parameter [3:0] ID = 4'd0
)(
    input  wire        clk,
    input  wire        rst,
    input  wire [5:0]  cpu_addr,
    input  wire        cpu_rd,
    input  wire        cpu_wr,
    input  wire [15:0] cpu_di,
    output wire [15:0] cpu_do
);
    reg [15:0] rw_reg = 16'd0;

    wire rd_rom = cpu_rd && (cpu_addr == 6'h01);
    wire rd_rw  = cpu_rd && (cpu_addr == 6'h02);
    wire wr_en  = cpu_wr && (cpu_addr == 6'h02);

    always @(posedge clk) begin
        if (rst)          rw_reg <= 16'd0;
        else if (wr_en)   rw_reg <= cpu_di;
    end

    wire [15:0] rom_val = {ID, 6'd0, ~cpu_addr} + {12'd0, ID};

    assign cpu_do = rd_rom ? rom_val : rd_rw ? rw_reg : 16'h0000;
endmodule
