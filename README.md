# Parameterized UART Transmitter and Receiver (Verilog)

A synthesizable UART (TX + RX) written in plain Verilog-2001, with a self-checking
testbench. Built and simulated with Xilinx Vivado; also verified with Icarus Verilog.

## Features
- Configurable baud rate and clock frequency (`CLK_FREQ`, `BAUD`)
- Configurable data width (`DATA_BITS`, 2 to 32)
- Parity: none / even / odd (`PARITY` = 0 / 1 / 2)
- 1 to 3 stop bits (`STOP_BITS`)
- 16x oversampling receiver, samples at mid-bit
- 2-FF input synchronizer and start-bit glitch rejection
- Parity-error and frame-error flags

## Structure
```
rtl/uart.v      uart_baud_gen, uart_tx, uart_rx, uart_top
tb/tb_uart.v    self-checking loopback testbench (5 configurations)
tb/tb_wave.v    short two-frame testbench used to generate the waveform
docs/           waveform image
```

## Module interface (`uart_top`)
| Port | Dir | Description |
|------|-----|-------------|
| `clk`, `rst_n` | in | clock, active-low async reset |
| `tx_start` | in | 1-clock pulse to send `tx_data` (only when `tx_busy` = 0) |
| `tx_data` | in | data to transmit |
| `tx` | out | serial output |
| `tx_busy`, `tx_done` | out | busy level / end-of-frame pulse |
| `rx` | in | serial input |
| `rx_data` | out | received data (valid when `rx_valid` = 1) |
| `rx_valid` | out | 1-clock pulse at end of a received frame |
| `parity_err`, `frame_err` | out | error flags, valid with `rx_valid` |

## Frame format
`idle(1) | start(0) | data LSB first | [parity] | stop(1)`

## Verification
`tb_uart` runs TX-to-RX loopback for 8N1, 8E1, 8O2, 7E1 and 5N1. Each configuration checks:
- TX idle level
- Directed patterns (all-0, all-1, alternating, walking 1 and 0)
- 100 random back-to-back frames
- Parity-error injection
- Frame-error injection (bad stop bit)
- Rejection of a short glitch on the line

The testbench prints `TEST PASSED` or `TEST FAILED`.

### Run with Vivado
Add `rtl/uart.v` as a design source and `tb/tb_uart.v` as a simulation source
(top: `tb_uart`), run behavioral simulation, then `run all` in the Tcl console.

### Run with Icarus Verilog
```
iverilog -g2005 -o sim rtl/uart.v tb/tb_uart.v
vvp sim
```

## Waveform
Loopback of two 8E1 frames (0xA5 then 0x3C) at 115200 baud. The bit boundaries on `tx`
show START, D0 to D7 (LSB first), parity and STOP. `rx_valid` pulses once per frame at
the middle of the stop bit, with `parity_err` and `frame_err` both low.

![UART loopback waveform](docs/uart_waveform.png)

### Vivado simulation (8N1 loopback)
`tx`, `tx_busy`, `rx_data` and `rx_valid` from the `tb_uart` testbench. The first frames are
the directed patterns 0x00, 0xFF and 0xAA: `rx_valid` pulses once per frame and `rx_data`
updates to the transmitted value.

![Vivado waveform](docs/vivado_waveform.png)

## Parameters
Set on `uart_top`, for example 115200 baud, 8N1 at 100 MHz:
```verilog
uart_top #(.CLK_FREQ(100_000_000), .BAUD(115200),
           .DATA_BITS(8), .PARITY(0), .STOP_BITS(1)) u_uart (...);
```
The testbench uses an 11.0592 MHz clock only to keep simulation fast.

## Author
Aditya Khuttan
