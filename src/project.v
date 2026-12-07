/*
 * Copyright (c) 2024 Your Name
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tt_um_iteso_i2c_channel (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);
wire drive_low_sig_wire;

I2C_Master_Module #(
    .REF_CLK_FREQ(50_000_000) // Free running clock of 50MHz
)channel(
    //---------------------------------------------------------------------
    // System Signals
    //---------------------------------------------------------------------
    .clk(clk),
    .reset(rst_n),

    //---------------------------------------------------------------------
    // Data Loader Interface
    //---------------------------------------------------------------------
    .Data_in(ui_in),
    .load_8b(uio_in[0]),

    //---------------------------------------------------------------------
    // Frequency Selection
    //
    // 0 -> 400 kHz
    // 1 -> 1 MHz
    //---------------------------------------------------------------------
    .I2C_Fq_Selector(uio_in[1]),

    //---------------------------------------------------------------------
    // I2C Physical Interface
    //---------------------------------------------------------------------
    .i2c_sda_in(uio_in[2]),

    .i2c_sda_out(uio_out[2]),
    .drive_low_sig(drive_low_sig_wire),
    .i2c_scl(uio_out[3]),

    //---------------------------------------------------------------------
    // Optional Readback Data
    //---------------------------------------------------------------------
    .data3(uo_out)
);

  // Bidirectional outputs bits 7 to 4 are unused, tie low
  assign uio_out[7:4] = 4'b0000;
  assign uio_out[1:0] = 2'b00;  // Try to fix gds error

  // DIRECTIONS of bidirectional port
  //                Unused  scl(out)   sda (bi)         sel(in) load(in)
  assign uio_oe  = {4'b0000, 1'b1,  drive_low_sig_wire,  1'b0,   1'b0};

  // List all unused inputs to prevent warnings
  wire _unused = &{ena, uio_in[7:3], 1'b0}; 

endmodule
