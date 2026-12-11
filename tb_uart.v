`timescale 1ns/1ps
//==============================================================================
// Self-checking testbench for uart_top
//   uart_chk : one loopback checker per configuration (own clock + DUT)
//   tb_uart  : instantiates several configurations and prints PASS/FAIL
//
//   Per configuration it runs:
//     1. TX idle level check
//     2. Directed loopback data (all-0, all-1, alternating, walking-1/0)
//     3. Random loopback data, back-to-back frames
//     4. Parity-error injection   (only if PARITY != 0)
//     5. Frame-error injection (bad stop bit)
//     6. Glitch rejection on the line (short low pulse must be ignored)
//==============================================================================
module uart_chk #(
    parameter CLK_FREQ  = 11_059_200,    // 96 clks/bit at 115200 -> fast to simulate
    parameter BAUD      = 115200,
    parameter DATA_BITS = 8,
    parameter PARITY    = 0,
    parameter STOP_BITS = 1,
    parameter NUM_RAND  = 100
)(
    output reg        done,
    output reg [31:0] errors
);
    localparam OS         = 16;
    localparam DIV        = CLK_FREQ / (BAUD * OS);
    localparam BIT_CLKS   = DIV * OS;
    localparam FRAME_BITS = 1 + DATA_BITS + ((PARITY != 0) ? 1 : 0) + STOP_BITS;
    localparam TIMEOUT    = FRAME_BITS * BIT_CLKS * 3 + 100;
    localparam real HALF  = 500000000.0 / CLK_FREQ;

    reg                  clk, rst_n;
    reg                  tx_start;
    reg  [DATA_BITS-1:0] tx_data;
    wire                 tx, tx_busy, tx_done;
    wire [DATA_BITS-1:0] rx_data;
    wire                 rx_valid, parity_err, frame_err;

    // line mux: normally TX->RX loopback, can be overridden to inject faults
    reg  force_en, force_val;
    wire line = force_en ? force_val : tx;

    initial clk = 1'b0;
    always #(HALF) clk = ~clk;

    uart_top #(.CLK_FREQ(CLK_FREQ), .BAUD(BAUD), .DATA_BITS(DATA_BITS),
               .PARITY(PARITY), .STOP_BITS(STOP_BITS)) dut (
        .clk(clk), .rst_n(rst_n),
        .tx_start(tx_start), .tx_data(tx_data),
        .tx(tx), .tx_busy(tx_busy), .tx_done(tx_done),
        .rx(line), .rx_data(rx_data), .rx_valid(rx_valid),
        .parity_err(parity_err), .frame_err(frame_err));

    // ---- monitor: capture every received frame --------------------------------
    reg                  cap_valid;
    reg  [DATA_BITS-1:0] cap_data;
    reg                  cap_perr, cap_ferr;
    integer              cap_cnt;
    always @(posedge clk) begin
        if (rx_valid) begin
            cap_valid <= 1'b1;
            cap_data  <= rx_data;
            cap_perr  <= parity_err;
            cap_ferr  <= frame_err;
            cap_cnt   <= cap_cnt + 1;
        end
    end

    // ---- helpers --------------------------------------------------------------
    function par_calc;
        input [DATA_BITS-1:0] d;
        begin
            par_calc = (PARITY == 1) ? ^d : ~^d;
        end
    endfunction

    task wait_clks;
        input integer n;
        begin
            repeat (n) @(negedge clk);
        end
    endtask

    task wait_frame;                       // wait for cap_valid or timeout
        output ok;
        integer t;
        begin
            t = 0;
            while (!cap_valid && t < TIMEOUT) begin
                @(negedge clk);
                t = t + 1;
            end
            ok = cap_valid;
        end
    endtask

    // ---- test 2/3: loopback through the real TX ------------------------------
    task test_loop;
        input [DATA_BITS-1:0] d;
        reg ok;
        integer n0;
        begin
            cap_valid = 1'b0;
            n0 = cap_cnt;
            @(negedge clk); tx_data = d; tx_start = 1'b1;
            @(negedge clk); tx_start = 1'b0;
            wait_frame(ok);
            if (!ok) begin
                errors = errors + 1;
                $display("[D%0d P%0d S%0d] ERROR: timeout, sent %h", DATA_BITS, PARITY, STOP_BITS, d);
            end else if (cap_data !== d || cap_perr !== 1'b0 || cap_ferr !== 1'b0) begin
                errors = errors + 1;
                $display("[D%0d P%0d S%0d] ERROR: sent %h got %h perr=%b ferr=%b",
                         DATA_BITS, PARITY, STOP_BITS, d, cap_data, cap_perr, cap_ferr);
            end
            while (tx_busy) @(negedge clk);        // wait for TX to finish its stop bit(s)
            if (cap_cnt !== n0 + 1) begin
                errors = errors + 1;
                $display("[D%0d P%0d S%0d] ERROR: expected 1 rx_valid, saw %0d",
                         DATA_BITS, PARITY, STOP_BITS, cap_cnt - n0);
            end
        end
    endtask

    // ---- bit-banged frame on the line (fault injection) ----------------------
    task send_raw;
        input [DATA_BITS-1:0] d;
        input bad_par;
        input bad_stop;
        integer i;
        begin
            cap_valid = 1'b0;
            @(negedge clk);
            force_en = 1'b1;
            force_val = 1'b0;           wait_clks(BIT_CLKS);            // start
            for (i = 0; i < DATA_BITS; i = i + 1) begin
                force_val = d[i];       wait_clks(BIT_CLKS);            // data
            end
            if (PARITY != 0) begin
                force_val = par_calc(d) ^ bad_par; wait_clks(BIT_CLKS); // parity
            end
            if (bad_stop) begin
                force_val = 1'b0;       wait_clks(BIT_CLKS * 3 / 4);    // stop low at sample point
                force_val = 1'b1;       wait_clks(STOP_BITS * BIT_CLKS - BIT_CLKS * 3 / 4);
            end else begin
                force_val = 1'b1;       wait_clks(STOP_BITS * BIT_CLKS);
            end
            wait_clks(2 * BIT_CLKS);                                    // idle
            force_en = 1'b0;
        end
    endtask

    // ---- stimulus --------------------------------------------------------------
    integer i, seed;
    reg [DATA_BITS-1:0] d, pat;
    reg ok;
    integer n0;

    initial begin
        errors = 0; done = 1'b0;
        tx_start = 1'b0; tx_data = {DATA_BITS{1'b0}};
        force_en = 1'b0; force_val = 1'b1;
        cap_valid = 1'b0; cap_data = {DATA_BITS{1'b0}}; cap_perr = 1'b0; cap_ferr = 1'b0; cap_cnt = 0;
        rst_n = 1'b0;
        seed  = 32'hC0FFEE + DATA_BITS * 17 + PARITY * 5 + STOP_BITS;

        wait_clks(10);
        rst_n = 1'b1;
        wait_clks(10);

        // 1. idle level
        if (tx !== 1'b1) begin
            errors = errors + 1;
            $display("[D%0d P%0d S%0d] ERROR: TX not idle-high", DATA_BITS, PARITY, STOP_BITS);
        end

        // 2. directed patterns
        test_loop({DATA_BITS{1'b0}});
        test_loop({DATA_BITS{1'b1}});
        for (i = 0; i < DATA_BITS; i = i + 1) pat[i] = (i % 2);
        test_loop(pat);
        test_loop(~pat);
        for (i = 0; i < DATA_BITS; i = i + 1) begin
            d = {DATA_BITS{1'b0}}; d[i] = 1'b1;
            test_loop(d);                       // walking 1
            test_loop(~d);                      // walking 0
        end

        // 3. random, back-to-back
        for (i = 0; i < NUM_RAND; i = i + 1) begin
            d = $random(seed);
            test_loop(d);
        end

        // 4. parity error injection
        if (PARITY != 0) begin
            d = $random(seed);
            send_raw(d, 1'b1, 1'b0);
            if (!cap_valid || cap_perr !== 1'b1 || cap_ferr !== 1'b0 || cap_data !== d) begin
                errors = errors + 1;
                $display("[D%0d P%0d S%0d] ERROR: parity error not flagged correctly", DATA_BITS, PARITY, STOP_BITS);
            end
        end

        // 5. frame error injection
        d = $random(seed);
        send_raw(d, 1'b0, 1'b1);
        if (!cap_valid || cap_ferr !== 1'b1) begin
            errors = errors + 1;
            $display("[D%0d P%0d S%0d] ERROR: frame error not flagged", DATA_BITS, PARITY, STOP_BITS);
        end

        // 6. glitch rejection: 1/4-bit low pulse must not create a frame
        n0 = cap_cnt;
        @(negedge clk); force_en = 1'b1; force_val = 1'b0;
        wait_clks(BIT_CLKS / 4);
        force_val = 1'b1;
        wait_clks(FRAME_BITS * BIT_CLKS);
        force_en = 1'b0;
        if (cap_cnt !== n0) begin
            errors = errors + 1;
            $display("[D%0d P%0d S%0d] ERROR: glitch accepted as a frame", DATA_BITS, PARITY, STOP_BITS);
        end

        // sanity: a normal frame still works after all the abuse
        test_loop(~pat);

        $display("[D%0d P%0d S%0d] finished, errors = %0d", DATA_BITS, PARITY, STOP_BITS, errors);
        done = 1'b1;
    end
endmodule

//==============================================================================
module tb_uart;
    wire d0, d1, d2, d3, d4;
    wire [31:0] e0, e1, e2, e3, e4;

    //                           DATA PAR STOP
    uart_chk #(.DATA_BITS(8), .PARITY(0), .STOP_BITS(1)) c0 (.done(d0), .errors(e0)); // 8N1
    uart_chk #(.DATA_BITS(8), .PARITY(1), .STOP_BITS(1)) c1 (.done(d1), .errors(e1)); // 8E1
    uart_chk #(.DATA_BITS(8), .PARITY(2), .STOP_BITS(2)) c2 (.done(d2), .errors(e2)); // 8O2
    uart_chk #(.DATA_BITS(7), .PARITY(1), .STOP_BITS(1)) c3 (.done(d3), .errors(e3)); // 7E1
    uart_chk #(.DATA_BITS(5), .PARITY(0), .STOP_BITS(1)) c4 (.done(d4), .errors(e4)); // 5N1

    initial begin
        wait (d0 && d1 && d2 && d3 && d4);
        #1000;
        if ((e0 + e1 + e2 + e3 + e4) == 0)
            $display("==== TEST PASSED: all UART configurations OK ====");
        else
            $display("==== TEST FAILED: %0d total errors ====", e0 + e1 + e2 + e3 + e4);
        $finish;
    end

    // watchdog
    initial begin
        #500_000_000;
        $display("==== TEST FAILED: watchdog timeout ====");
        $finish;
    end
endmodule
