/*
===============================================================================
Company: ITESO

Engineers:
    Antonio de Jesús Arenas Pérez, Master Student.

Module Name:
    I2C_Master_Module

Description:
    Top-level I2C Master module.

    This module instantiates:

        1. Debouncer
        2. Pulse_Generator
        3. Load_Data
        4. I2C timing generator
        5. I2C protocol controller

    Push-button flow:

        load_8b (active low)
                ->
        Debouncer
                ->
        Pulse_Generator
                ->
        Load_Data

    Load_Data receives three bytes:

        Byte 1:
            Addr[6:0] + RW

        Byte 2:
            Data1

        Byte 3:
            Data2

    After the third byte is received,
    Ready is asserted for one clock cycle.

    Ready is connected directly to
    start_in of the I2C engine.

Revision History:

    v1.0
        Original implementation.

    v2.0
        Clock-enable architecture.

    v3.0
        Integrated Load_Data module.

    v4.0
        Added Debouncer and Pulse_Generator
        for push-button conditioning.
===============================================================================
*/

module I2C_Master_Module #(
    parameter REF_CLK_FREQ = 50_000_000
)(
    //---------------------------------------------------------------------
    // System Signals
    //---------------------------------------------------------------------
    input  wire       clk,
    input  wire       reset,

    //---------------------------------------------------------------------
    // Data Loader Interface
    //---------------------------------------------------------------------
    input  wire [7:0] Data_in,
    input  wire       load_8b,

    //---------------------------------------------------------------------
    // Frequency Selection
    //
    // 0 -> 400 kHz
    // 1 -> 1 MHz
    //---------------------------------------------------------------------
    input  wire       I2C_Fq_Selector,

    //---------------------------------------------------------------------
    // I2C Physical Interface
    //---------------------------------------------------------------------
    input  wire       i2c_sda_in,

    output wire       i2c_sda_out,
    output wire       drive_low_sig,
    output wire       i2c_scl,

    //---------------------------------------------------------------------
    // Optional Readback Data
    //---------------------------------------------------------------------
    output wire [7:0] data3
);

    //----------------------------------------------------------
    // Internal Signals - Debouncer / Pulse Generator
    //----------------------------------------------------------

    wire load_btn_clean;
    wire load_btn_pulse;

    wire [20:0] debounce_counter_dbg;

    //----------------------------------------------------------
    // Internal Signals - Load_Data
    //----------------------------------------------------------

    wire [6:0] addr_ld;
    wire       rw_ld;
    wire [7:0] data1_ld;
    wire [7:0] data2_ld;
    wire       ready_ld;

    //----------------------------------------------------------
    // Internal Signals - I2C Timing Generator
    //----------------------------------------------------------

    wire i2c_clk_en;
    wire i2c_clk_state;

    //----------------------------------------------------------
    // Push Button Debouncer
    //
    // load_8b is active low.
    // Convert it to active high before debouncing.
    //----------------------------------------------------------

    Debouncer Debouncer_1
    (
        .clk         (clk),
        .reset       (reset),

        .noisy_in    (~load_8b),

        .clean_out   (load_btn_clean),

        .counter_dbg (debounce_counter_dbg)
    );

    //----------------------------------------------------------
    // Rising Edge Pulse Generator
    //
    // Generates a single-clock pulse after
    // the debounced button press.
    //----------------------------------------------------------

    Pulse_Generator Pulse_Generator_1
    (
        .clk       (clk),
        .reset     (reset),

        .signal_in (load_btn_clean),

        .pulse_out (load_btn_pulse)
    );

    //----------------------------------------------------------
    // Load Data Block
    //----------------------------------------------------------

    Load_Data Load_Data_1
    (
        .Data_in (Data_in),

        // Debounced one-shot pulse
        .load_8b (load_btn_pulse),

        .reset   (reset),
        .clk     (clk),

        .Addr    (addr_ld),
        .RW      (rw_ld),

        .Data1   (data1_ld),
        .Data2   (data2_ld),

        .i2c_clk_en    (i2c_clk_en),
        .i2c_clk_state (i2c_clk_state),

        .Ready   (ready_ld)
    );

    //----------------------------------------------------------
    // I2C Timing Generator
    //----------------------------------------------------------

    i2c_clk_divider #(
        .REF_CLK_FREQ(REF_CLK_FREQ)
    )
    i2c_clk_divider1
    (
        .reset(reset),
        .ref_clk(clk),

        .I2C_Fq_Selector(I2C_Fq_Selector),

        .i2c_clk_en(i2c_clk_en),
        .i2c_clk_state(i2c_clk_state)
    );

    //----------------------------------------------------------
    // I2C Protocol Engine
    //----------------------------------------------------------

    I2C_Module_1v1 I2C_Module_1
    (
        .clk(clk),
        .reset(reset),

        .i2c_clk_en(i2c_clk_en),
        .i2c_clk_state(i2c_clk_state),

        .addr_in(addr_ld),

        .data_in(data1_ld),
        .data2_in(data2_ld),

        .data3_out(data3),

        .RW_in(rw_ld),

        // Ready pulse generated by Load_Data
        .start_in(ready_ld),

        .i2c_sda_in(i2c_sda_in),

        .i2c_sda_out(i2c_sda_out),
        .drive_low_sig(drive_low_sig),

        .i2c_scl(i2c_scl)
    );

endmodule