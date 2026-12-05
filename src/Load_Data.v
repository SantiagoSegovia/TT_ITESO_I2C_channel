/*
===============================================================================
Company     : ITESO
Engineers   : Antonio de Jesús Arenas Pérez

Module Name : Load_Data

Description :
    Receives three consecutive bytes through Data_in[7:0].

    Byte 1:
        Data_in[7:1] -> Addr[6:0]
        Data_in[0]   -> RW

    Byte 2:
        Data1[7:0]

    Byte 3:
        Data2[7:0]

    After the third byte is received:
        Ready is asserted for one clock cycle.

    The Ready pulse can be connected directly to the
    start input of the I2C Master.

    All outputs are synchronous to clk.

Revision History:
    v1.0
        Initial implementation.

    v2.0
        Ready converted to a one-clock-cycle pulse.
        Automatic return to IDLE after third byte.
===============================================================================
*/

module Load_Data
(
    input  wire [7:0] Data_in,
    input  wire       load_8b,
    input  wire       reset,
    input  wire       clk,
    input  wire       i2c_clk_en,
    input  wire       i2c_clk_state,

    output reg  [6:0] Addr,
    output reg        RW,
    output reg  [7:0] Data1,
    output reg  [7:0] Data2,
    output reg        Ready
);

    //---------------------------------------------------------------------
    // State Encoding
    //---------------------------------------------------------------------

    localparam IDLE       = 3'd0;
    localparam LOAD_DATA1 = 3'd1;
    localparam LOAD_DATA2 = 3'd2;
    localparam READY_HIGH = 3'd3;
    localparam READY_LOW  = 3'd4;

    reg [2:0] state;

    //---------------------------------------------------------------------
    // Main FSM
    //---------------------------------------------------------------------

    always @(posedge clk or negedge reset)
    begin

        if (!reset)
        begin
            //-----------------------------------------------------------------
            // Reset all outputs and state machine
            //-----------------------------------------------------------------

            Addr  <= 7'd0;
            RW    <= 1'b0;
            Data1 <= 8'd0;
            Data2 <= 8'd0;
            Ready <= 1'b0;
            state <= IDLE;

        end
        else
        begin

            //-----------------------------------------------------------------
            // Default assignment
            //
            // Ready is generated as a one-clock-cycle pulse.
            //-----------------------------------------------------------------
            case (state)

                //-------------------------------------------------------------
                // Wait for Address + RW byte
                //-------------------------------------------------------------
                IDLE:
                begin

                    if (load_8b)
                    begin
                        Addr  <= Data_in[7:1];
                        RW    <= Data_in[0];
                        Ready <= 1'b0;
                        state <= LOAD_DATA1;
                    end

                end

                //-------------------------------------------------------------
                // Wait for first data byte
                //-------------------------------------------------------------
                LOAD_DATA1:
                begin

                    if (load_8b)
                    begin
                        Data1 <= Data_in;

                        state <= LOAD_DATA2;
                    end

                end

                //-------------------------------------------------------------
                // Wait for second data byte
                //-------------------------------------------------------------
                LOAD_DATA2:
                begin

                    if (load_8b)
                    begin
                        Data2 <= Data_in;

                        // READY state
                        state <= READY_HIGH;
                    end

                end

                //-------------------------------------------------------------
                // ready signal high
                //-------------------------------------------------------------
                READY_HIGH:
                begin
                    // Generate start pulse for I2C transaction
                    if(i2c_clk_en & (i2c_clk_state == 1'b1))
                    begin
                        Ready <= 1'b1;
                        // Return to IDLE and wait for next packet
                        state <= READY_LOW;
                    end
                end

                //-------------------------------------------------------------
                // ready signal low
                //-------------------------------------------------------------
                READY_LOW:
                begin
                    // Generate start pulse for I2C transaction
                    if(i2c_clk_en & (i2c_clk_state == 1'b1))
                    begin
                        Ready <= 1'b0;
                        // Return to IDLE and wait for next packet
                        state <= IDLE;
                    end
                end

            endcase

        end

    end

endmodule