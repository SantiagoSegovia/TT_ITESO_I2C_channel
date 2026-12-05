/*
Company: ITESO

Engineers:
    Antonio de Jesús Arenas Pérez, Master Student.

Module Name:
    i2c_clk_divider

Module Description:
    Generates timing events for the I2C controller.

    Unlike the original implementation, this module
    does not generate a secondary clock.

    Instead, it generates:

        i2c_clk_en
            Single-cycle pulse indicating a timing event.

        i2c_clk_state
            Current I2C phase.

                0 -> LOW phase
                1 -> HIGH phase

    LOW and HIGH phases have different lengths (60% / 40%)
    so the I2C minimum tLOW is met:

        Fast-mode      (400 kHz): tLOW >= 1.3 us, tHIGH >= 0.6 us
        Fast-mode Plus (1 MHz)  : tLOW >= 0.5 us, tHIGH >= 0.26 us

        REF_CLK_FREQ = 50 MHz:
            400 kHz : period 125 clk, LOW 75 (1.5 us), HIGH 50 (1.0 us)
            1 MHz   : period  50 clk, LOW 30 (0.6 us), HIGH 20 (0.4 us)

    The period is rounded up, so SCL never exceeds the
    selected frequency.

    This architecture improves:

        - RTL quality
        - Synthesis results
        - Clock-tree synthesis
        - Static timing analysis

    and is preferred for ASIC implementations.

Revision History:

v1.0
    Generated-clock implementation.

v2.0
    Clock-enable implementation.

v3.0
    Period rounded up (400 kHz was 403 kHz).
    Asymmetric LOW/HIGH phases (tLOW was 1.24 us at 400 kHz).
    Counter compare uses >= (no 1.3 ms stall when switching
    400 kHz -> 1 MHz in the middle of a phase).
    I2C_Fq_Selector synchronized.
*/

module i2c_clk_divider #(
    parameter REF_CLK_FREQ = 50_000_000
)(
    input  wire reset,
    input  wire ref_clk,

    // Frequency selection:
    // 0 -> 400 kHz
    // 1 -> 1 MHz
    input  wire I2C_Fq_Selector,

    // Timing pulse
    output reg  i2c_clk_en,

    // Current phase indicator
    output reg  i2c_clk_state
);

    //----------------------------------------------------------
    // Supported I2C frequencies
    //----------------------------------------------------------

    localparam integer I2C_FREQ_400K = 400_000;
    localparam integer I2C_FREQ_1M   = 1_000_000;

    //----------------------------------------------------------
    // Phase lengths in ref_clk cycles
    //
    // PERIOD = ceil(REF_CLK_FREQ / I2C_FREQ)
    // LOW    = ceil(0.6 * PERIOD)
    // HIGH   = PERIOD - LOW
    //----------------------------------------------------------

    localparam integer PERIOD_400K = (REF_CLK_FREQ + I2C_FREQ_400K - 1) / I2C_FREQ_400K;
    localparam integer LOW_400K    = (PERIOD_400K * 3 + 4) / 5;
    localparam integer HIGH_400K   = PERIOD_400K - LOW_400K;

    localparam integer PERIOD_1M   = (REF_CLK_FREQ + I2C_FREQ_1M - 1) / I2C_FREQ_1M;
    localparam integer LOW_1M      = (PERIOD_1M * 3 + 4) / 5;
    localparam integer HIGH_1M     = PERIOD_1M - LOW_1M;

    //----------------------------------------------------------
    // Registers
    //----------------------------------------------------------

    reg [15:0] count;
    reg [1:0]  sel_sync;

    //----------------------------------------------------------
    // Length of the current phase
    //----------------------------------------------------------

    wire [15:0] phase_len =
        (sel_sync[1]) ?
            ((i2c_clk_state) ? HIGH_1M   : LOW_1M) :
            ((i2c_clk_state) ? HIGH_400K : LOW_400K);

    //----------------------------------------------------------
    // Timing event generator
    //----------------------------------------------------------

    always @(posedge ref_clk or negedge reset)
    begin

        if(!reset)
        begin

            count         <= 16'd0;
            sel_sync      <= 2'b00;

            // No enable pulse after reset
            i2c_clk_en    <= 1'b0;

            // Start in LOW phase
            i2c_clk_state <= 1'b0;

        end
        else
        begin

            // Synchronize frequency selector (switch / async input)
            sel_sync   <= {sel_sync[0], I2C_Fq_Selector};

            // Default value
            i2c_clk_en <= 1'b0;

            //--------------------------------------------------
            // Timing event generation
            //
            // >= so a shorter phase selected in the middle of a
            // longer one ends immediately instead of wrapping.
            //--------------------------------------------------

            if(count >= phase_len - 16'd1)
            begin

                count         <= 16'd0;

                // Toggle phase
                i2c_clk_state <= ~i2c_clk_state;

                // Assert enable pulse
                i2c_clk_en    <= 1'b1;

            end
            else
            begin

                count <= count + 1'b1;

            end

        end

    end

endmodule
