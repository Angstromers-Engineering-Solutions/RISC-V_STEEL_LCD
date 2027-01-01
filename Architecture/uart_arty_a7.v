// SPDX-License-Identifier: MIT
// Copyright (c) 2020-2026 RVX Project Contributors
module uart_arty_a7 #(
parameter GPIO_WIDTH = 3
)(
input   wire clock,
input   wire reset,
input   wire uart_rx,
output  wire uart_tx,
inout   wire [GPIO_WIDTH-1:0] gpio,
inout   wire i2c_scl,
inout   wire i2c_sda,
//output  wire pwm_out    // NEW: Physical top-level pin for L298N ENA
);

// GPIO signals
wire [GPIO_WIDTH-1:0] gpio_input;
wire [GPIO_WIDTH-1:0] gpio_oe;
wire [GPIO_WIDTH-1:0] gpio_output;
genvar i;
for (i = 0; i < GPIO_WIDTH; i=i+1) begin
    assign gpio_input[i] = gpio_oe[i] == 1'b1 ? gpio_output[i] : gpio[i];
    assign gpio[i] = gpio_oe[i] == 1'b1 ? gpio_output[i] : 1'bZ;
end

// Enable internal FPGA pull-ups for I2C lines.
PULLUP pullup_scl (.O(i2c_scl));
PULLUP pullup_sda (.O(i2c_sda));

// Divides the 100MHz board block by 2 -> 50MHz
reg clock_50mhz;
initial clock_50mhz = 1'b0;
always @(posedge clock) clock_50mhz <= !clock_50mhz;

// Buttons debouncing
reg reset_debounced;
always @(posedge clock_50mhz) begin
    reset_debounced <= reset;
end

// UART_BAUD_RATE bumped from 9600 to 115200: the ADS1115 radar reader
// now samples at 860 SPS (see radar_ads1115_reader_timed.c), and at
// 9600 baud each printed line (~40 bytes) takes ~42ms to transmit --
// well over the ADC's ~1.16ms sample period -- so the UART link was
// the actual bottleneck, not the ADC or the sampling loop. 115200
// gives CYCLES_PER_BAUD = 50000000/115200 ~= 434 (clean, low-jitter
// divisor at this clock) and enough throughput headroom for 860
// lines/sec of "Radar: raw=... voltage=... (mV x100)" output.
rvx #(
.CLOCK_FREQUENCY          (50000000               ),
.UART_BAUD_RATE           (115200                 ),
.MEMORY_SIZE              (16384                  ),
.MEMORY_INIT_FILE         ("i2c_demo.hex"         ),
.BOOT_ADDRESS             (32'h00000000           ),
.GPIO_WIDTH               (3                      ),
.PWM_WIDTH                (1                      )
) rvx_instance (
.clock                    (clock_50mhz            ),
.reset                    (reset_debounced        ),
.halt                     (1'b0                   ),
.uart_rx                  (uart_rx                ),
.uart_tx                  (uart_tx                ),
.gpio_input               (gpio_input             ),
.gpio_oe                  (gpio_oe                ),
.gpio_output              (gpio_output            ),
.sclk                     (), 
.pico                     (), 
.poci                     (1'b0                   ),
.cs                       (), 
.i2c_scl                  (i2c_scl                ),
.i2c_sda                  (i2c_sda                ),
//.pwm_out                  (pwm_out                )  // NEW: Connected to top-level pin
);

endmodule
