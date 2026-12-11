//==============================================================================
// Parameterized UART (TX + RX) - plain Verilog-2001
//   PARITY    : 0 = none, 1 = even, 2 = odd
//   DATA_BITS : 2..32 (typically 5..9)
//   STOP_BITS : 1..3
//   Frame     : idle(1) | start(0) | data LSB-first | [parity] | stop(1)
//   Both TX and RX run from a shared 16x oversampling tick.
//==============================================================================

//------------------------------------------------------------------------------
// Baud generator: one-clock-wide tick at BAUD*OVERSAMPLE
//------------------------------------------------------------------------------
module uart_baud_gen #(
    parameter CLK_FREQ   = 100_000_000,
    parameter BAUD       = 115200,
    parameter OVERSAMPLE = 16
)(
    input  wire clk,
    input  wire rst_n,
    output reg  tick
);
    localparam DIV = CLK_FREQ / (BAUD * OVERSAMPLE);      // e.g. 100M/(115200*16) = 54
    localparam CW  = (DIV > 1) ? $clog2(DIV) : 1;

    reg [CW-1:0] cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt  <= 0;
            tick <= 1'b0;
        end else if (cnt == DIV - 1) begin
            cnt  <= 0;
            tick <= 1'b1;
        end else begin
            cnt  <= cnt + 1'b1;
            tick <= 1'b0;
        end
    end
endmodule

//------------------------------------------------------------------------------
// Transmitter
//   Pulse tx_start for 1 clk while tx_busy = 0. tx_data is latched on start.
//   tx_done pulses for 1 clk at the end of the last stop bit.
//------------------------------------------------------------------------------
module uart_tx #(
    parameter DATA_BITS = 8,
    parameter PARITY    = 0,
    parameter STOP_BITS = 1
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 tick,        // 16x baud tick
    input  wire                 tx_start,
    input  wire [DATA_BITS-1:0] tx_data,
    output reg                  tx,
    output reg                  tx_busy,
    output reg                  tx_done
);
    localparam S_IDLE  = 3'd0,
               S_SYNC  = 3'd1,   // wait for next tick so every bit is exactly 16 ticks
               S_START = 3'd2,
               S_DATA  = 3'd3,
               S_PAR   = 3'd4,
               S_STOP  = 3'd5;

    reg [2:0]           state;
    reg [3:0]           os_cnt;      // 0..15 ticks within a bit
    reg [5:0]           bit_idx;
    reg [3:0]           stop_cnt;
    reg [DATA_BITS-1:0] shreg;
    reg                 par_bit;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state    <= S_IDLE;
            tx       <= 1'b1;
            tx_busy  <= 1'b0;
            tx_done  <= 1'b0;
            os_cnt   <= 4'd0;
            bit_idx  <= 6'd0;
            stop_cnt <= 4'd0;
            shreg    <= {DATA_BITS{1'b0}};
            par_bit  <= 1'b0;
        end else begin
            tx_done <= 1'b0;

            case (state)
                S_IDLE: begin
                    tx <= 1'b1;
                    if (tx_start) begin
                        shreg   <= tx_data;
                        par_bit <= (PARITY == 1) ? ^tx_data : ~^tx_data; // even : odd
                        tx_busy <= 1'b1;
                        state   <= S_SYNC;
                    end
                end

                S_SYNC: if (tick) begin
                    tx     <= 1'b0;             // start bit begins
                    os_cnt <= 4'd0;
                    state  <= S_START;
                end

                S_START: if (tick) begin
                    if (os_cnt == 4'd15) begin
                        os_cnt  <= 4'd0;
                        tx      <= shreg[0];    // first data bit (LSB)
                        shreg   <= shreg >> 1;
                        bit_idx <= 6'd0;
                        state   <= S_DATA;
                    end else
                        os_cnt <= os_cnt + 1'b1;
                end

                S_DATA: if (tick) begin
                    if (os_cnt == 4'd15) begin
                        os_cnt <= 4'd0;
                        if (bit_idx == DATA_BITS - 1) begin
                            if (PARITY != 0) begin
                                tx    <= par_bit;
                                state <= S_PAR;
                            end else begin
                                tx       <= 1'b1;
                                stop_cnt <= 4'd0;
                                state    <= S_STOP;
                            end
                        end else begin
                            tx      <= shreg[0];
                            shreg   <= shreg >> 1;
                            bit_idx <= bit_idx + 1'b1;
                        end
                    end else
                        os_cnt <= os_cnt + 1'b1;
                end

                S_PAR: if (tick) begin
                    if (os_cnt == 4'd15) begin
                        os_cnt   <= 4'd0;
                        tx       <= 1'b1;
                        stop_cnt <= 4'd0;
                        state    <= S_STOP;
                    end else
                        os_cnt <= os_cnt + 1'b1;
                end

                S_STOP: if (tick) begin
                    if (os_cnt == 4'd15) begin
                        os_cnt <= 4'd0;
                        if (stop_cnt == STOP_BITS - 1) begin
                            tx_busy <= 1'b0;
                            tx_done <= 1'b1;
                            state   <= S_IDLE;
                        end else
                            stop_cnt <= stop_cnt + 1'b1;
                    end else
                        os_cnt <= os_cnt + 1'b1;
                end

                default: state <= S_IDLE;
            endcase
        end
    end
endmodule

//------------------------------------------------------------------------------
// Receiver (16x oversampling, samples in the middle of each bit)
//   rx_valid pulses for 1 clk at the middle of the last stop bit.
//   rx_data / parity_err / frame_err are valid while rx_valid = 1.
//------------------------------------------------------------------------------
module uart_rx #(
    parameter DATA_BITS = 8,
    parameter PARITY    = 0,
    parameter STOP_BITS = 1
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 tick,        // 16x baud tick
    input  wire                 rx,          // asynchronous serial input
    output reg  [DATA_BITS-1:0] rx_data,
    output reg                  rx_valid,
    output reg                  parity_err,
    output reg                  frame_err
);
    localparam S_IDLE  = 3'd0,
               S_START = 3'd1,
               S_DATA  = 3'd2,
               S_PAR   = 3'd3,
               S_STOP  = 3'd4;

    // 2-FF synchronizer for the asynchronous rx pin
    reg [1:0] sync;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) sync <= 2'b11;
        else        sync <= {sync[0], rx};
    end
    wire rx_s = sync[1];

    reg [2:0]           state;
    reg [3:0]           os_cnt;
    reg [5:0]           bit_idx;
    reg [3:0]           stop_cnt;
    reg [DATA_BITS-1:0] shreg;
    reg                 perr, ferr;

    wire par_exp = (PARITY == 1) ? ^shreg : ~^shreg;   // expected parity bit

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= S_IDLE;
            os_cnt     <= 4'd0;
            bit_idx    <= 6'd0;
            stop_cnt   <= 4'd0;
            shreg      <= {DATA_BITS{1'b0}};
            rx_data    <= {DATA_BITS{1'b0}};
            rx_valid   <= 1'b0;
            parity_err <= 1'b0;
            frame_err  <= 1'b0;
            perr       <= 1'b0;
            ferr       <= 1'b0;
        end else begin
            rx_valid <= 1'b0;

            case (state)
                S_IDLE: if (!rx_s) begin            // falling edge -> possible start bit
                    os_cnt <= 4'd0;
                    perr   <= 1'b0;
                    ferr   <= 1'b0;
                    state  <= S_START;
                end

                S_START: if (tick) begin
                    if (os_cnt == 4'd7) begin       // middle of start bit
                        os_cnt <= 4'd0;
                        if (!rx_s) begin
                            bit_idx <= 6'd0;
                            state   <= S_DATA;
                        end else
                            state <= S_IDLE;        // glitch, reject
                    end else
                        os_cnt <= os_cnt + 1'b1;
                end

                S_DATA: if (tick) begin
                    if (os_cnt == 4'd15) begin      // middle of data bit
                        os_cnt <= 4'd0;
                        shreg  <= {rx_s, shreg[DATA_BITS-1:1]};   // LSB first
                        if (bit_idx == DATA_BITS - 1) begin
                            stop_cnt <= 4'd0;
                            state    <= (PARITY != 0) ? S_PAR : S_STOP;
                        end else
                            bit_idx <= bit_idx + 1'b1;
                    end else
                        os_cnt <= os_cnt + 1'b1;
                end

                S_PAR: if (tick) begin
                    if (os_cnt == 4'd15) begin
                        os_cnt   <= 4'd0;
                        perr     <= (rx_s != par_exp);
                        stop_cnt <= 4'd0;
                        state    <= S_STOP;
                    end else
                        os_cnt <= os_cnt + 1'b1;
                end

                S_STOP: if (tick) begin
                    if (os_cnt == 4'd15) begin      // middle of stop bit
                        os_cnt <= 4'd0;
                        if (stop_cnt == STOP_BITS - 1) begin
                            rx_data    <= shreg;
                            rx_valid   <= 1'b1;
                            parity_err <= perr;
                            frame_err  <= ferr | ~rx_s;
                            state      <= S_IDLE;
                        end else begin
                            ferr     <= ferr | ~rx_s;
                            stop_cnt <= stop_cnt + 1'b1;
                        end
                    end else
                        os_cnt <= os_cnt + 1'b1;
                end

                default: state <= S_IDLE;
            endcase
        end
    end
endmodule

//------------------------------------------------------------------------------
// Top-level wrapper: baud generator + TX + RX
//------------------------------------------------------------------------------
module uart_top #(
    parameter CLK_FREQ  = 100_000_000,
    parameter BAUD      = 115200,
    parameter DATA_BITS = 8,
    parameter PARITY    = 0,          // 0 none, 1 even, 2 odd
    parameter STOP_BITS = 1
)(
    input  wire                 clk,
    input  wire                 rst_n,
    // TX side
    input  wire                 tx_start,
    input  wire [DATA_BITS-1:0] tx_data,
    output wire                 tx,
    output wire                 tx_busy,
    output wire                 tx_done,
    // RX side
    input  wire                 rx,
    output wire [DATA_BITS-1:0] rx_data,
    output wire                 rx_valid,
    output wire                 parity_err,
    output wire                 frame_err
);
    wire tick;

    uart_baud_gen #(.CLK_FREQ(CLK_FREQ), .BAUD(BAUD), .OVERSAMPLE(16)) u_baud (
        .clk(clk), .rst_n(rst_n), .tick(tick));

    uart_tx #(.DATA_BITS(DATA_BITS), .PARITY(PARITY), .STOP_BITS(STOP_BITS)) u_tx (
        .clk(clk), .rst_n(rst_n), .tick(tick),
        .tx_start(tx_start), .tx_data(tx_data),
        .tx(tx), .tx_busy(tx_busy), .tx_done(tx_done));

    uart_rx #(.DATA_BITS(DATA_BITS), .PARITY(PARITY), .STOP_BITS(STOP_BITS)) u_rx (
        .clk(clk), .rst_n(rst_n), .tick(tick), .rx(rx),
        .rx_data(rx_data), .rx_valid(rx_valid),
        .parity_err(parity_err), .frame_err(frame_err));
endmodule
