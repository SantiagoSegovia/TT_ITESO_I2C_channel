// Code your testbench here
// or browse Examples
`timescale 1ns/1ns

// Options: Uncomment to enable
// Skip the debouncer wait (fast sim)
//`define BYPASS_DEBOUNCER
// Add 2 tests that must fail (Timeout, Bus not idle)
//`define FORCE_FAILS

// Testbench for I2C_Master_Module
//   - The tb presses load_8b 3 times: (addr + rw), data1, data2
//   - A small I2C slave model (address 0x50) answers on the bus
//   - Write: the slave must store data2 in mem[data1]
//   - Read : data3 must show mem[data1]
//   - Every transaction must end with a STOP and leave the bus idle
//   - Changing the frequency must not stop the I2C timing

module tb_i2c_master;
  parameter SLAVE_ADDR      = 7'h50;
  parameter DEBOUNCE_CYCLES = 1_050_000;   // debouncer: 20 ms @ 50 MHz + margin
  parameter NUM_RANDOM      = 5;

// how long the button is held (and released) in clk cycles
`ifdef BYPASS_DEBOUNCER
  localparam BTN_HOLD = 50;
`else
  localparam BTN_HOLD = DEBOUNCE_CYCLES + 1000;
`endif

  // max clk cycles to wait for the STOP (a 400 kHz transaction takes ~4000)
  localparam TIMEOUT = 10000;

  // longest SCL phase in clk cycles (400 kHz low phase = 75 clk @ 50 MHz)
  localparam MAX_PHASE = 75;

  reg clk, rst;
  reg [7:0] data_in;
  reg load_8b, fq_sel;

  wire sda_out, drive_low, scl;
  wire [7:0] data3;

  integer num_pass;
  integer num_errors;

  // ---------------- I2C bus ----------------
  // SDA is open drain: it is low if the master OR the slave pulls it low,
  // otherwise the pull-up resistor keeps it high
  reg  slave_low;
  // forced fails: the tb can also pull SDA low (like a stuck device)
  //   fault = 0: normal
  //   fault = 1: SDA low before the transaction -> no START/STOP -> Timeout
  //   fault = 2: SDA low right after the STOP   -> Bus not idle
  reg     fault_low;
  integer fault;
  wire sda = ~(drive_low | slave_low | fault_low);

  // Instantiate DUT
  I2C_Master_Module#(
    .REF_CLK_FREQ(50_000_000)
  )dut(
    .clk(clk),
    .reset(rst),               // active low
    .Data_in(data_in),
    .load_8b(load_8b),         // active low
    .I2C_Fq_Selector(fq_sel),  // 0: 400 kHz, 1: 1 MHz
    .i2c_sda_in(sda),
    .i2c_sda_out(sda_out),
    .drive_low_sig(drive_low),
    .i2c_scl(scl),
    .data3(data3)
  );

`ifdef BYPASS_DEBOUNCER
  // drive the debouncer output directly so a press takes only a few cycles
  initial force dut.load_btn_clean = ~load_8b;
`endif

  // 50 MHz clock
  initial begin
    clk = 0;
    forever begin
      #10 clk = ~clk;
    end
  end

  // ---------------- Bus edge detection ----------------
  // The DUT changes on posedge clk, so the bus is sampled on negedge clk.
  // scl_d / sda_d hold the values of the previous sample.
  reg scl_d, sda_d;
  wire scl_rise = !scl_d &  scl;
  wire scl_fall =  scl_d & !scl;
  wire start_c  =  scl_d &  scl &  sda_d & !sda;   // SDA falls while SCL high
  wire stop_c   =  scl_d &  scl & !sda_d &  sda;   // SDA rises while SCL high

  always @(negedge clk) begin
    scl_d <= scl;
    sda_d <= sda;
  end

  // ---------------- I2C slave model ----------------
  //   byte 0: address + R/W -> ACK only if address = SLAVE_ADDR
  //   byte 1: data1 = memory pointer -> ACK
  //   byte 2: write -> data2 saved in mem[pointer], ACK
  //           read  -> slave sends mem[pointer], master must NACK
  // The slave reads SDA when SCL rises and changes SDA only when SCL falls.
  localparam S_IDLE = 0, S_RX = 1, S_ACK = 2, S_TX = 3, S_WAIT = 4;

  reg [2:0] s_state;
  reg [7:0] s_shift;      // received bits
  reg [7:0] s_ptr;        // memory pointer (data1)
  reg [7:0] s_tx;         // byte to send on a read
  reg       s_rw;
  integer   s_bits;       // bits received/sent in the current byte
  integer   s_byte;       // byte number in the transaction (0, 1, 2)
  integer   stop_count;   // number of STOPs seen on the bus
  integer   m;
  reg [7:0] mem [0:255];  // slave memory

  initial begin
    scl_d      = 1;
    sda_d      = 1;
    slave_low  = 0;
    s_state    = S_IDLE;
    stop_count = 0;
    // known start values: mem[i] = i xor 0x5A
    for (m = 0; m < 256; m = m + 1) mem[m] = m ^ 8'h5A;
  end

  always @(negedge clk) begin
    if (!rst) begin
      slave_low <= 0;
      s_state    = S_IDLE;
    end else if (start_c) begin
      // new transaction
      slave_low <= 0;
      s_state    = S_RX;
      s_bits     = 0;
      s_byte     = 0;
      s_rw       = 0;
    end else if (stop_c) begin
      // end of transaction
      slave_low <= 0;
      s_state    = S_IDLE;
      stop_count = stop_count + 1;
    end else begin
      case (s_state)
        // receive 8 bits, MSB first
        S_RX: begin
          if (scl_rise) begin
            s_shift = {s_shift[6:0], sda};
            s_bits  = s_bits + 1;
          end
          if (scl_fall && s_bits == 8) begin
            if (s_byte == 0 && s_shift[7:1] != SLAVE_ADDR) begin
              s_state = S_WAIT;              // not my address: no ACK
            end else begin
              if (s_byte == 0) s_rw = s_shift[0];
              if (s_byte == 1) s_ptr = s_shift;
              if (s_byte == 2) mem[s_ptr] = s_shift;
              slave_low <= 1;                // ACK (SDA low on 9th clock)
              s_state    = S_ACK;
            end
          end
        end
        // release the ACK when the 9th clock falls
        S_ACK: begin
          if (scl_fall) begin
            s_byte = s_byte + 1;
            s_bits = 0;
            if (s_rw && s_byte == 2) begin
              s_tx       = mem[s_ptr];       // read: start sending
              slave_low <= ~s_tx[7];
              s_state    = S_TX;
            end else begin
              slave_low <= 0;
              s_state    = S_RX;
            end
          end
        end
        // send 8 bits, MSB first
        S_TX: begin
          if (scl_rise) s_bits = s_bits + 1;
          if (scl_fall) begin
            if (s_bits == 8) begin
              slave_low <= 0;                // release, master answers NACK
              s_state    = S_WAIT;
            end else begin
              slave_low <= ~s_tx[7 - s_bits];
            end
          end
        end
        // do nothing until the STOP
        default: ;
      endcase
    end
  end

  // ---------------- Tasks ----------------
  task reset_dut;
    begin
      rst     = 0;
      load_8b = 1;
      data_in = 0;
      repeat(10) @(negedge clk);
      rst = 1;
      repeat(10) @(negedge clk);
    end
  endtask

  // one button press: set the switches, press, release
  task press_load(input [7:0] data);
    begin
      data_in = data;
      repeat(5) @(negedge clk);
      load_8b = 0;
      repeat(BTN_HOLD) @(negedge clk);
      load_8b = 1;
      repeat(BTN_HOLD) @(negedge clk);
    end
  endtask

  // change the frequency in the middle of an SCL phase and check that
  // the next i2c_clk_en pulse comes within one phase (no counter stall)
  task set_freq(input sel);
    integer cnt;
    begin
      if (fq_sel !== sel) begin
        @(posedge dut.i2c_clk_en);              // start of a phase
        repeat(50) @(negedge clk);              // go to the middle of it
        fq_sel = sel;
        cnt = 0;
        while (dut.i2c_clk_en !== 1 && cnt < 70000) begin
          @(negedge clk);
          cnt = cnt + 1;
        end
        if (cnt <= MAX_PHASE + 2) begin
          $display("%0t [FREQ_SWITCH_TO_%0s] PASS", $realtime, sel ? "1M" : "400K");
          num_pass = num_pass + 1;
        end else begin
          $display("ERROR: %0t [FREQ_SWITCH_TO_%0s] i2c_clk_en stalled for %0d clk cycles",
                   $realtime, sel ? "1M" : "400K", cnt);
          num_errors = num_errors + 1;
        end
        repeat(300) @(negedge clk);
      end
    end
  endtask

  // one I2C transaction: load 3 bytes and check the result
  // this task is reused multiple times
  task send_i2c(input [8*12:1] name, input f, input [6:0] addr, input rw, input [7:0] d1, input [7:0] d2);
    reg       pass;
    reg [7:0] exp_rd;
    integer   stops, cnt;
    begin
      // select the frequency (checked by set_freq)
      set_freq(f);

      // Expected result
      exp_rd = mem[d1];          // value the slave will send on a read
      stops  = stop_count;

      $display("%0t [%0s] %0s @%0s addr=0x%h data1=0x%h data2=0x%h",
               $realtime, name, rw ? "READ " : "WRITE", f ? "1MHz" : "400kHz", addr, d1, d2);

      // forced fail 1: SDA stuck low before the START
      if (fault == 1) fault_low = 1;

      // Send data (on a read data2 is a dummy, but it still has to be loaded)
      press_load({addr, rw});
      press_load(d1);
      press_load(d2);

      // Wait for the STOP
      cnt = 0;
      while (stop_count == stops && cnt < TIMEOUT) begin
        @(negedge clk);
        cnt = cnt + 1;
      end

      // forced fail 2: SDA stuck low after the STOP
      if (fault == 2) fault_low = 1;

      repeat(1000) @(negedge clk);   // data3 must still hold the value later

      // Check result
      pass = 1;
      if (stop_count == stops) begin
        $display("ERROR: %0t [%0s] Timeout: no STOP. FSM state=%0d, SCL=%b, SDA=%b",
                 $realtime, name, dut.I2C_Module_1.state, scl, sda);
        pass = 0;
      end else begin
        // the rest is only checked if the transaction finished
        if (scl !== 1 || sda !== 1) begin
          $display("ERROR: %0t [%0s] Bus not idle: SCL=%b SDA=%b", $realtime, name, scl, sda);
          pass = 0;
        end
        if (addr == SLAVE_ADDR && !rw && mem[d1] !== d2) begin
          $display("ERROR: %0t [%0s] Write: mem[0x%h]=0x%h, expected 0x%h",
                   $realtime, name, d1, mem[d1], d2);
          pass = 0;
        end
        if (addr == SLAVE_ADDR && rw && data3 !== exp_rd) begin
          $display("ERROR: %0t [%0s] Read: data3=0x%h, expected 0x%h",
                   $realtime, name, data3, exp_rd);
          pass = 0;
        end
      end

      fault_low = 0;                 // release SDA (forced fails scenarios)

      if (pass) begin
        $display("%0t [%0s] PASS", $realtime, name);
        num_pass = num_pass + 1;
      end else begin
        num_errors = num_errors + 1;
        $display("%0t [%0s] Applying reset to recover", $realtime, name);
        reset_dut;                   // start clean for the next test
      end
    end
  endtask

  // ---------------- Tests ----------------
  integer      idx;
  reg          r_f, r_rw;
  reg [7:0]    r_d1, r_d2;
  reg [8*12:1] r_name;

  initial begin
    num_pass   = 0;
    num_errors = 0;
    fq_sel     = 0;
    fault      = 0;
    fault_low  = 0;

    reset_dut;

    //        name          freq  addr        rw  data1  data2
    send_i2c("WRITE_400K",  0,    SLAVE_ADDR, 0,  8'h3C, 8'hA7);   // mem[3C] = A7
    send_i2c("READ_400K",   0,    SLAVE_ADDR, 1,  8'h3C, 8'h00);   // reads A7
    send_i2c("WRITE_1M",    1,    SLAVE_ADDR, 0,  8'h81, 8'h5E);   // mem[81] = 5E
    send_i2c("READ_1M",     1,    SLAVE_ADDR, 1,  8'h81, 8'hFF);   // reads 5E
    send_i2c("READ_INIT",   0,    SLAVE_ADDR, 1,  8'h07, 8'h00);   // reads 5D (start value)
    send_i2c("ADDR_NACK",   0,    7'h23,      0,  8'h11, 8'h22);   // nobody answers: NACK + STOP

`ifdef FORCE_FAILS
    // these 2 tests must fail (only the tb misbehaves, not the RTL)
    fault = 1;
    send_i2c("FORCE_TOUT",  0,    SLAVE_ADDR, 0,  8'h20, 8'h55);   // ERROR: Timeout
    fault = 2;
    send_i2c("FORCE_IDLE",  0,    SLAVE_ADDR, 0,  8'h21, 8'hAA);   // ERROR: Bus not idle
    fault = 0;
`endif

    // Random tests randomizing read or write, data and frequency for the transaction
    for (idx = 0; idx < NUM_RANDOM; idx = idx + 1) begin
      // Randomize data
      r_f  = $random;
      r_rw = $random;
      r_d1 = $random;
      r_d2 = $random;
      $sformat(r_name, "RANDOM_%0d", idx);
      send_i2c(r_name, r_f, SLAVE_ADDR, r_rw, r_d1, r_d2);
    end

    $display("NUM_PASS: %0d, NUM_ERRORS: %0d", num_pass, num_errors);

    if (num_errors == 0) begin
      $display ("TEST PASS");
    end else begin
      $display ("TEST FAILED");
    end

    $stop;
  end

endmodule
