/*
Company: ITESO

Engineers:
    Antonio de Jesús Arenas Pérez, Master Student.

Module Name:
    I2C_Module_1v1

Module Description:

    I2C Master controller implemented using a single
    reference clock domain.

    The design avoids generated clocks by using:

        i2c_clk_en
            Single-cycle timing event.

        i2c_clk_state
            I2C phase indicator (value after the event).

                0 -> LOW phase starts
                1 -> HIGH phase starts

    Transaction (3 bytes, loaded by Load_Data):

        Write (RW = 0):
            START | ADDR+W | ACK | DATA1 | ACK | DATA2 | ACK | STOP

        Read (RW = 1):
            START | ADDR+R | ACK | DATA1 | ACK | RDATA | NACK | STOP
            (DATA1 is written, RDATA is driven by the slave and
             returned on data3_out. data2_in is ignored.)

        A NACK from the slave on any written byte ends the
        transaction with a STOP.

    LOW event  (i2c_clk_state = 0):
        - SCL driven low
        - SDA updated (one clk after SCL falls, see sda_ctrl)
        - START / STOP SDA edges (SCL high)

    HIGH event (i2c_clk_state = 1):
        - SCL released high
        - SDA sampled (ACK bits and read data)
        - FSM transitions

    SDA is implemented as an open-drain output.

Revision History:

v1.0
    Original implementation using divided clock.

v2.0
    Single clock-domain architecture.
    Removed generated clocks.
    Optimized for ASIC synthesis flows.

v3.0
    Generic byte engine (bit counter reloaded for every byte).
    Proper STOP sequence (SCL low/SDA low -> SCL high -> SDA high).
    STOP after slave NACK instead of waiting forever.
    Read: all 8 bits sampled, master NACKs the read byte,
          read data held in a dedicated register (data3_out).
    start_in latched (start_pending).
    SDA input synchronized, SDA output changes one clk after SCL
    falls (hold time, no false START/STOP).
*/

module I2C_Module_1v1(

    //----------------------------------------------------------
    // System Interface
    //----------------------------------------------------------
    input wire clk,
    input wire reset,

    //----------------------------------------------------------
    // Timing Generator Interface
    //----------------------------------------------------------
    input wire i2c_clk_en,
    input wire i2c_clk_state,

    //----------------------------------------------------------
    // Transaction Inputs
    //----------------------------------------------------------
    input wire [6:0] addr_in,
    input wire [7:0] data_in,
    input wire [7:0] data2_in,
    input wire RW_in,
    input wire start_in,

    //----------------------------------------------------------
    // I2C Signals
    //----------------------------------------------------------
    input wire i2c_sda_in,

    output wire i2c_sda_out,
    output wire drive_low_sig,
    output wire i2c_scl,
    output wire [7:0] data3_out
);

    //----------------------------------------------------------
    // FSM State Definitions
    //----------------------------------------------------------

    localparam STATE_IDLE  = 3'd0;
    localparam STATE_START = 3'd1;   // SDA falls while SCL high
    localparam STATE_BYTE  = 3'd2;   // 8 data bits (TX or RX)
    localparam STATE_ACK   = 3'd3;   // 9th clock (ACK / NACK)
    localparam STATE_STOP  = 3'd4;   // SCL low + SDA low, then SCL high
    localparam STATE_STOP2 = 3'd5;   // SDA rises while SCL high

    //----------------------------------------------------------
    // Internal Registers
    //----------------------------------------------------------

    reg [2:0] state;

    // Transaction parameters (captured at START)
    reg [7:0] data;
    reg [7:0] data2;
    reg       RW;

    // Byte engine
    reg [7:0] shreg;       // TX byte / RX byte
    reg [2:0] bit_cnt;     // 7 .. 0, MSB first
    reg [1:0] byte_idx;    // 0: ADDR+RW, 1: DATA1, 2: DATA2/RDATA
    reg       rx_mode;     // current byte is driven by the slave

    // Open-drain SDA control
    reg sda_ctrl;          // requested value (1 -> pull low)
    reg drive_low;         // sda_ctrl delayed one clk

    // Registered SCL output
    reg scl_reg;

    // Pending transaction request
    reg start_pending;

    // Read data (held until the next read)
    reg [7:0] rd_data;

    // SDA input synchronizer
    reg [1:0] sda_sync;

    //----------------------------------------------------------
    // Outputs
    //----------------------------------------------------------
    //
    // drive_low = 1  ->  SDA forced to logic 0
    // drive_low = 0  ->  SDA released
    //
    //----------------------------------------------------------

    assign drive_low_sig = drive_low;
    assign i2c_sda_out   = ~drive_low;
    assign i2c_scl       = scl_reg;
    assign data3_out     = rd_data;

    wire sda_in = sda_sync[1];

    //----------------------------------------------------------
    // SDA input synchronizer / SDA output delay
    //
    // SDA changes requested at a LOW event are applied one clk
    // later, so SDA never changes on the same edge where SCL
    // falls (hold time, no false START/STOP).
    //----------------------------------------------------------

    always @(posedge clk or negedge reset)
    begin
        if(!reset)
        begin
            sda_sync  <= 2'b11;
            drive_low <= 1'b0;
        end
        else
        begin
            sda_sync  <= {sda_sync[0], i2c_sda_in};
            drive_low <= sda_ctrl;
        end
    end

    //----------------------------------------------------------
    // Main FSM
    //
    // Entire controller runs from the system clock.
    // I2C events occur only when i2c_clk_en is asserted.
    //----------------------------------------------------------

    always @(posedge clk or negedge reset)
    begin

        if(!reset)
        begin

            state         <= STATE_IDLE;

            data          <= 8'd0;
            data2         <= 8'd0;
            RW            <= 1'b0;

            shreg         <= 8'd0;
            bit_cnt       <= 3'd7;
            byte_idx      <= 2'd0;
            rx_mode       <= 1'b0;

            sda_ctrl      <= 1'b0;

            start_pending <= 1'b0;
            rd_data       <= 8'd0;

            // I2C bus idle condition
            scl_reg       <= 1'b1;

        end
        else
        begin

            //--------------------------------------------------
            // Latch transaction request
            //--------------------------------------------------

            if(start_in)
                start_pending <= 1'b1;

            //--------------------------------------------------
            // Execute only at I2C timing events
            //--------------------------------------------------

            if(i2c_clk_en)
            begin

                //----------------------------------------------
                // LOW EVENT
                //----------------------------------------------

                if(i2c_clk_state == 1'b0)
                begin

                    case(state)

                        // Bus released
                        STATE_IDLE:
                        begin
                            scl_reg  <= 1'b1;
                            sda_ctrl <= 1'b0;
                        end

                        // START: SDA low while SCL remains high
                        STATE_START:
                        begin
                            scl_reg  <= 1'b1;
                            sda_ctrl <= 1'b1;
                        end

                        // Data bit: SCL low, update SDA
                        STATE_BYTE:
                        begin
                            scl_reg <= 1'b0;
                            if(rx_mode)
                                sda_ctrl <= 1'b0;              // slave drives SDA
                            else
                                sda_ctrl <= ~shreg[bit_cnt];
                        end

                        // 9th bit: release SDA
                        //   TX byte -> slave drives ACK
                        //   RX byte -> master NACK (last byte)
                        STATE_ACK:
                        begin
                            scl_reg  <= 1'b0;
                            sda_ctrl <= 1'b0;
                        end

                        // STOP part 1: SCL low, SDA low
                        STATE_STOP:
                        begin
                            scl_reg  <= 1'b0;
                            sda_ctrl <= 1'b1;
                        end

                        // STOP part 2: SDA released while SCL high
                        STATE_STOP2:
                        begin
                            scl_reg  <= 1'b1;
                            sda_ctrl <= 1'b0;
                        end

                        default:
                        begin
                            state    <= STATE_IDLE;
                            scl_reg  <= 1'b1;
                            sda_ctrl <= 1'b0;
                        end

                    endcase

                end

                //----------------------------------------------
                // HIGH EVENT
                //----------------------------------------------

                else
                begin

                    case(state)

                        // Start transaction, capture parameters
                        STATE_IDLE:
                        begin
                            if(start_pending)
                            begin
                                data          <= data_in;
                                data2         <= data2_in;
                                RW            <= RW_in;

                                shreg         <= {addr_in, RW_in};
                                bit_cnt       <= 3'd7;
                                byte_idx      <= 2'd0;
                                rx_mode       <= 1'b0;

                                start_pending <= 1'b0;
                                state         <= STATE_START;
                            end
                        end

                        // SCL stays high after SDA fell (tHD;STA)
                        STATE_START:
                        begin
                            state <= STATE_BYTE;
                        end

                        // SCL high: sample read data
                        STATE_BYTE:
                        begin
                            scl_reg <= 1'b1;

                            if(rx_mode)
                                shreg[bit_cnt] <= sda_in;

                            if(bit_cnt == 3'd0)
                                state <= STATE_ACK;
                            else
                                bit_cnt <= bit_cnt - 1'b1;
                        end

                        // SCL high: sample ACK, select next byte
                        STATE_ACK:
                        begin
                            scl_reg <= 1'b1;

                            if(rx_mode)
                            begin
                                // Read byte complete
                                rd_data <= shreg;
                                state   <= STATE_STOP;
                            end
                            else if(sda_in == 1'b1)
                            begin
                                // NACK from slave
                                state <= STATE_STOP;
                            end
                            else if(byte_idx == 2'd2)
                            begin
                                // Last byte acknowledged
                                state <= STATE_STOP;
                            end
                            else
                            begin
                                byte_idx <= byte_idx + 1'b1;
                                bit_cnt  <= 3'd7;
                                state    <= STATE_BYTE;

                                if(byte_idx == 2'd0)
                                begin
                                    shreg   <= data;       // DATA1 (always written)
                                    rx_mode <= 1'b0;
                                end
                                else
                                begin
                                    shreg   <= data2;      // DATA2 (write) / RDATA (read)
                                    rx_mode <= RW;
                                end
                            end
                        end

                        // SCL high with SDA low
                        STATE_STOP:
                        begin
                            scl_reg <= 1'b1;
                            state   <= STATE_STOP2;
                        end

                        // STOP done
                        STATE_STOP2:
                        begin
                            state <= STATE_IDLE;
                        end

                        default:
                        begin
                            state <= STATE_IDLE;
                        end

                    endcase

                end

            end

        end

    end

endmodule
