/*
===============================================================================
Module Name : Debouncer

Description :
    - Synchronizes an asynchronous push button.
    - Filters mechanical bouncing.
    - Generates a clean debounced signal.
    - Exports debounce counter for debugging purposes.
===============================================================================
*/

module Debouncer
(
    input  wire        clk,
    input  wire        reset,
    input  wire        noisy_in,

    output reg         clean_out,

    // Debug output
    output wire [20:0] counter_dbg
);

    //-------------------------------------------------------------------------
    // Synchronizer Registers
    //-------------------------------------------------------------------------

    reg sync_ff1;
    reg sync_ff2;

    //-------------------------------------------------------------------------
    // Debounce Counter
    //-------------------------------------------------------------------------

    reg [20:0] counter;

    //-------------------------------------------------------------------------
    // Debug Export
    //-------------------------------------------------------------------------

    assign counter_dbg = counter;

    //-------------------------------------------------------------------------
    // Debouncer Logic
    //-------------------------------------------------------------------------

    always @(posedge clk or negedge reset)
    begin

        if (!reset)
        begin

            sync_ff1  <= 1'b0;
            sync_ff2  <= 1'b0;

            counter   <= 21'd0;

            clean_out <= 1'b0;

        end
        else
        begin

            //-------------------------------------------------------------
            // Two-stage synchronizer
            //-------------------------------------------------------------

            sync_ff1 <= noisy_in;
            sync_ff2 <= sync_ff1;

            //-------------------------------------------------------------
            // Debounce filter
            //-------------------------------------------------------------

            if (sync_ff2 == clean_out)
            begin

                counter <= 21'd0;

            end
            else
            begin

                counter <= counter + 1'b1;

                //---------------------------------------------------------
                // Counter overflow means input remained stable long enough
                //---------------------------------------------------------

                if (&counter)
                begin

                    clean_out <= sync_ff2;
                    counter   <= 21'd0;

                end

            end

        end

    end

endmodule