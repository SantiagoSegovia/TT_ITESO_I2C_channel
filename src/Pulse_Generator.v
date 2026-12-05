/*
===============================================================================
Module Name : Pulse_Generator
Description :
    Generates a one-clock-cycle pulse on rising edge.
===============================================================================
*/

module Pulse_Generator
(
    input  wire clk,
    input  wire reset,
    input  wire signal_in,

    output wire pulse_out
);

    reg signal_d;

    always @(posedge clk or negedge reset) begin

        if (!reset)
            signal_d <= 1'b0;
        else
            signal_d <= signal_in;

    end

    assign pulse_out = signal_in & ~signal_d;

endmodule