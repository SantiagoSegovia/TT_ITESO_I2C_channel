// Code your testbench here
// or browse Examples
`timescale 1ns/1ns

module tb_i2c_master;
  parameter REF_CLK_FREQ    = 50_000_000;
  parameter DEBOUNCE_CYCLES = 1_050_000;   // 20 ms @ 50 MHz + margin
  parameter NUM_RANDOM      = 10;
  parameter SLAVE_ADDR      = 7'h50;

  // clk cycles of the longest scl phase (low = 60% of the period)
  localparam PHASE_400K = (((REF_CLK_FREQ + 399_999) / 400_000) * 3 + 4) / 5;
  localparam PHASE_1M   = (((REF_CLK_FREQ + 999_999) / 1_000_000) * 3 + 4) / 5;

  // Options: uncomment to enable
  // skip the debouncer wait (fast sim)
  //`define BYPASS_DEBOUNCER
  // add 2 tests that must fail (Timeout, Bus not idle)
  //`define FORCE_FAILS
   
  `ifdef BYPASS_DEBOUNCER
    localparam BTN_HOLD = 50;
  `else
    localparam BTN_HOLD = DEBOUNCE_CYCLES + 1000;
  `endif

  reg clk, rst;
  reg [7:0] data_in;
  reg load_8b, fq_sel;

  wire sda_out, drive_low, scl;
  wire [7:0] data3;

  reg slave_low;
  wire sda;

  // forced fails: extra open drain source on sda (stuck low)
  // fault = 0: none, 1: sda low before the transaction (no START -> Timeout)
  //         2: sda low right after the STOP (Bus not idle)
  reg fault_low;
  integer fault;

  integer num_pass;
  integer num_errors;
  integer num_warnings;

  // open drain bus with pull-up
  assign sda = ~(drive_low | slave_low | fault_low);

  // Instantiate DUT
  I2C_Master_Module#(
    .REF_CLK_FREQ(REF_CLK_FREQ)
  )dut(
    .clk(clk),
    .reset(rst),
    .Data_in(data_in),
    .load_8b(load_8b),
    .I2C_Fq_Selector(fq_sel),
    .i2c_sda_in(sda),
    .i2c_sda_out(sda_out),
    .drive_low_sig(drive_low),
    .i2c_scl(scl),
    .data3(data3)
  );

`ifdef BYPASS_DEBOUNCER
  initial force dut.load_btn_clean = ~load_8b;
`endif

  initial begin
    clk = 0;
    forever begin
      #10 clk = ~clk;
    end
  end

  // bus is sampled on negedge, dut changes on posedge
  reg scl_d, sda_d;
  wire scl_rise = !scl_d &  scl;
  wire scl_fall =  scl_d & !scl;
  wire start_c  =  scl_d &  scl &  sda_d & !sda;
  wire stop_c   =  scl_d &  scl & !sda_d &  sda;

  // ---------------- Bus monitor ----------------
  reg       mon_busy, mon_pend, mon_bit;
  reg [8:0] mon_shift;
  reg [7:0] mon_byte [0:15];
  reg       mon_ack  [0:15];
  integer   mon_bits, mon_nbytes, mon_frames;

  real t_rise, t_fall, min_low, min_high, min_per;
  reg  got_rise, got_fall;

  initial begin
    scl_d      = 1;
    sda_d      = 1;
    mon_busy   = 0;
    mon_pend   = 0;
    mon_bits   = 0;
    mon_nbytes = 0;
    mon_frames = 0;
    got_rise   = 0;
    got_fall   = 0;
  end

  always @(negedge clk) begin
    if (!rst) begin
      mon_busy = 0;
      mon_bits = 0;
      mon_pend = 0;
    end else if (start_c) begin
      mon_busy   = 1;
      mon_bits   = 0;
      mon_pend   = 0;
      mon_nbytes = 0;
      got_rise   = 0;
      got_fall   = 0;
    end else if (stop_c) begin
      mon_pend = 0;
      if (mon_busy) mon_frames = mon_frames + 1;
      mon_busy = 0;
    end else if (mon_busy) begin
      // bit taken on scl rise, counted on scl fall
      // (the scl rise before a stop is not a bit)
      if (scl_fall && mon_pend) begin
        mon_shift = {mon_shift[7:0], mon_bit};
        mon_bits  = mon_bits + 1;
        mon_pend  = 0;
        if (mon_bits == 9) begin
          if (mon_nbytes < 16) begin
            mon_byte[mon_nbytes] = mon_shift[8:1];
            mon_ack[mon_nbytes]  = mon_shift[0];
          end
          mon_nbytes = mon_nbytes + 1;
          mon_bits   = 0;
        end
      end
      if (scl_rise) begin
        mon_bit  = sda;
        mon_pend = 1;
        if (got_fall) begin
          if ($realtime - t_fall < min_low) min_low = $realtime - t_fall;
          if (got_rise && $realtime - t_rise < min_per) min_per = $realtime - t_rise;
          t_rise   = $realtime;
          got_rise = 1;
        end
      end
      if (scl_fall) begin
        if (got_rise && $realtime - t_rise < min_high) min_high = $realtime - t_rise;
        t_fall   = $realtime;
        got_fall = 1;
      end
    end
    scl_d <= scl;
    sda_d <= sda;
  end

  // ---------------- I2C slave model ----------------
  // byte 0: addr+rw, byte 1: pointer, byte 2: write data / read data
  localparam SL_IDLE = 0, SL_RX = 1, SL_ACK = 2, SL_TX = 3, SL_MACK = 4, SL_WAIT = 5;

  reg [2:0] sl_st;
  reg [7:0] sl_shift, sl_ptr, sl_tx;
  reg       sl_rw, sl_ack;
  integer   sl_bits, sl_idx, m;
  reg [7:0] mem [0:255];

  initial begin
    slave_low = 0;
    sl_st     = SL_IDLE;
    sl_bits   = 0;
    sl_idx    = 0;
    sl_rw     = 0;
    for (m = 0; m < 256; m = m + 1) mem[m] = m ^ 8'h5A;
  end

  always @(negedge clk) begin
    if (!rst) begin
      slave_low <= 0;
      sl_st      = SL_IDLE;
    end else if (start_c) begin
      slave_low <= 0;
      sl_st      = SL_RX;
      sl_bits    = 0;
      sl_idx     = 0;
      sl_rw      = 0;
    end else if (stop_c) begin
      slave_low <= 0;
      sl_st      = SL_IDLE;
    end else begin
      case (sl_st)
        SL_RX: begin
          if (scl_rise) begin
            sl_shift = {sl_shift[6:0], sda};
            sl_bits  = sl_bits + 1;
          end
          if (scl_fall && sl_bits == 8) begin
            sl_ack = 1;
            case (sl_idx)
              0: if (sl_shift[7:1] == SLAVE_ADDR) sl_rw = sl_shift[0];
                 else sl_ack = 0;
              1: sl_ptr = sl_shift;
              2: mem[sl_ptr] = sl_shift;
              default: sl_ack = 0;
            endcase
            if (sl_ack) begin
              slave_low <= 1;
              sl_st      = SL_ACK;
            end else begin
              sl_st      = SL_WAIT;
            end
          end
        end
        SL_ACK: begin
          if (scl_fall) begin
            sl_idx  = sl_idx + 1;
            sl_bits = 0;
            if (sl_rw && sl_idx == 2) begin
              sl_tx      = mem[sl_ptr];
              slave_low <= ~sl_tx[7];
              sl_st      = SL_TX;
            end else begin
              slave_low <= 0;
              sl_st      = SL_RX;
            end
          end
        end
        SL_TX: begin
          if (scl_rise) sl_bits = sl_bits + 1;
          if (scl_fall) begin
            if (sl_bits == 8) begin
              slave_low <= 0;   // master must nack
              sl_st      = SL_MACK;
            end else begin
              slave_low <= ~sl_tx[7 - sl_bits];
            end
          end
        end
        SL_MACK: begin
          if (scl_fall) begin
            slave_low <= 0;
            sl_st      = SL_WAIT;
          end
        end
        default: ;
      endcase
    end
  end

  // ---------------- Tasks ----------------
  reg [7:0] exp_byte [0:3];
  reg       exp_ack  [0:3];
  integer   exp_n, k;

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

  task press_load(input [7:0] data);
    begin
      data_in = data;
      repeat(5) @(negedge clk);
`ifndef BYPASS_DEBOUNCER
      // bouncing
      repeat(4) begin
        load_8b = 0;
        repeat(50 + {$random} % 451) @(negedge clk);
        load_8b = 1;
        repeat(50 + {$random} % 451) @(negedge clk);
      end
`endif
      load_8b = 0;
      repeat(BTN_HOLD) @(negedge clk);
      load_8b = 1;
      repeat(BTN_HOLD) @(negedge clk);
    end
  endtask

  task print_bytes;
    begin
      $write("    Expected:");
      for (k = 0; k < exp_n; k = k + 1)
        $write(" 0x%h/%0s", exp_byte[k], exp_ack[k] ? "NACK" : "ACK");
      $write(" + STOP\n    Got     :");
      if (mon_nbytes == 0 && mon_bits == 0) $write(" <nothing>");
      for (k = 0; k < mon_nbytes && k < 16; k = k + 1)
        $write(" 0x%h/%0s", mon_byte[k], mon_ack[k] ? "NACK" : "ACK");
      if (mon_bits != 0) $write(" +%0d bits", mon_bits);
      $write("\n");
    end
  endtask

  // change the selector in the middle of a phase, next i2c_clk_en
  // must come within one phase (no counter wrap)
  task set_freq(input sel);
    integer cnt;
    begin
      if (fq_sel !== sel) begin
        @(posedge dut.i2c_clk_en);
        repeat(PHASE_400K * 2 / 3) @(negedge clk);
        fq_sel = sel;
        cnt = 0;
        while (dut.i2c_clk_en !== 1 && cnt < 70000) begin
          @(negedge clk);
          cnt = cnt + 1;
        end
        if (cnt <= PHASE_400K + 2) begin
          $display("%0t [FREQ_SWITCH_TO_%0s] PASS", $realtime, sel ? "1M" : "400K");
          num_pass = num_pass + 1;
        end else begin
          $display("ERROR: %0t [FREQ_SWITCH_TO_%0s] i2c_clk_en stalled for %0d clk cycles after changing I2C_Fq_Selector (limit %0d)",
                   $realtime, sel ? "1M" : "400K", cnt, PHASE_400K + 2);
          num_errors = num_errors + 1;
        end
        repeat(4 * PHASE_400K) @(negedge clk);
      end
    end
  endtask

  // load the 3 bytes with the button and check the i2c frame
  task send_i2c(input [8*20:1] name, input f, input [6:0] addr, input rw, input [7:0] d1, input [7:0] d2);
    reg       pass, addr_ok, timeout, bus_ok;
    reg [7:0] exp_rd;
    integer   phase, frames, cnt;
    real      max_f, t_low, t_high;
    begin
      set_freq(f);
      phase = f ? PHASE_1M : PHASE_400K;

      // Expected result
      addr_ok     = (addr == SLAVE_ADDR);
      exp_rd      = 0;
      exp_byte[0] = {addr, rw};
      exp_ack[0]  = !addr_ok;
      exp_n       = 1;
      if (addr_ok) begin
        exp_byte[1] = d1;
        exp_ack[1]  = 0;
        if (rw) begin
          exp_rd      = mem[d1];
          exp_byte[2] = exp_rd;
          exp_ack[2]  = 1;
        end else begin
          exp_byte[2] = d2;
          exp_ack[2]  = 0;
        end
        exp_n = 3;
      end

      $display("%0t [%0s] %0s @%0s addr=0x%h data1=0x%h data2=0x%h%0s",
               $realtime, name, rw ? "READ " : "WRITE", f ? "1MHz" : "400kHz",
               addr, d1, d2, rw ? " (dummy)" : "");

      min_low  = 1e12;
      min_high = 1e12;
      min_per  = 1e12;
      frames   = mon_frames;

      // forced fail: sda stuck low before the START
      if (fault == 1) fault_low = 1;

      // Send data (d2 is a dummy on reads)
      press_load({addr, rw});
      press_load(d1);
      press_load(d2);

      // Wait for stop
      timeout = 1;
      cnt = 0;
      while (timeout && cnt < 120 * phase) begin
        if (mon_frames != frames) timeout = 0;
        else begin
          @(negedge clk);
          cnt = cnt + 1;
        end
      end

      // forced fail: sda stuck low after the STOP
      if (fault == 2 && !timeout) fault_low = 1;

      // Check result
      pass   = 1;
      bus_ok = 1;
      if (timeout) begin
        $display("ERROR: %0t [%0s] Timeout: no STOP after %0d SCL periods. FSM state=%0d, SCL=%b, SDA=%b (slave holding SDA=%b), data3=0x%h",
                 $realtime, name, 60, dut.I2C_Module_1.state, scl, sda, slave_low, data3);
        print_bytes;
        pass = 0;
      end else begin
        // bus traffic
        if (mon_nbytes != exp_n || mon_bits != 0) pass = 0;
        for (k = 0; k < exp_n; k = k + 1)
          if (mon_byte[k] !== exp_byte[k] || mon_ack[k] !== exp_ack[k]) pass = 0;
        if (!pass) begin
          $display("ERROR: %0t [%0s] Bus mismatch", $realtime, name);
          print_bytes;
        end
        // slave memory (write)
        if (addr_ok && !rw && mem[d1] !== d2) begin
          $display("ERROR: %0t [%0s] Slave memory: mem[0x%h]=0x%h, expected 0x%h",
                   $realtime, name, d1, mem[d1], d2);
          pass = 0;
        end
        // readback (read), data3 must hold the value
        if (addr_ok && rw) begin
          repeat(8 * phase) @(negedge clk);
          if (data3 !== exp_rd) begin
            $display("ERROR: %0t [%0s] Readback: data3=0x%h, expected 0x%h",
                     $realtime, name, data3, exp_rd);
            pass = 0;
          end
        end
        // bus released
        repeat(2 * phase) @(negedge clk);
        if (scl !== 1 || sda !== 1) begin
          $display("ERROR: %0t [%0s] Bus not idle after STOP: SCL=%b SDA=%b",
                   $realtime, name, scl, sda);
          bus_ok = 0;
          pass   = 0;
        end
      end

      if (pass) begin
        $display("%0t [%0s] PASS", $realtime, name);
        num_pass = num_pass + 1;
      end else begin
        num_errors = num_errors + 1;
      end

      // I2C timing, fast mode / fast mode plus
      if (f) begin max_f = 1e6; t_low = 500;  t_high = 260; end
      else   begin max_f = 4e5; t_low = 1300; t_high = 600; end
      if (min_per < 1e12 && 1e9 / min_per > max_f) begin
        $display("WARNING: [%0s] fSCL = %0.1f kHz exceeds %0.0f kHz", name, 1e6 / min_per, max_f / 1000);
        num_warnings = num_warnings + 1;
      end
      if (min_low < t_low) begin
        $display("WARNING: [%0s] tLOW = %0.0f ns < %0.0f ns (spec min)", name, min_low, t_low);
        num_warnings = num_warnings + 1;
      end
      if (min_high < t_high) begin
        $display("WARNING: [%0s] tHIGH = %0.0f ns < %0.0f ns (spec min)", name, min_high, t_high);
        num_warnings = num_warnings + 1;
      end

      fault_low = 0;

      if (timeout || !bus_ok) begin
        $display("%0t [%0s] Applying reset to recover", $realtime, name);
        reset_dut;
      end
      repeat(4 * phase) @(negedge clk);
    end
  endtask

  integer idx;
  reg r_f, r_rw;
  reg [7:0] r_d1, r_d2;
  reg [8*20:1] r_name;

  initial begin
    num_pass     = 0;
    num_errors   = 0;
    num_warnings = 0;
    fq_sel       = 0;
    fault        = 0;
    fault_low    = 0;

    reset_dut;
    repeat(4 * PHASE_400K) @(negedge clk);

    // Directed tests
    send_i2c("WRITE_400K",   0, SLAVE_ADDR, 0, 8'h3C, 8'hA7);
    send_i2c("READ_400K",    0, SLAVE_ADDR, 1, 8'h3C, 8'h00);   // reads 0xA7
    send_i2c("WRITE_1M",     1, SLAVE_ADDR, 0, 8'h81, 8'h5E);
    send_i2c("READ_1M",      1, SLAVE_ADDR, 1, 8'h81, 8'hFF);   // reads 0x5E
    send_i2c("READ_1M_INIT", 1, SLAVE_ADDR, 1, 8'h07, 8'h00);   // reads 0x5D
    send_i2c("WRITE_B2B_1",  0, SLAVE_ADDR, 0, 8'h10, 8'h01);
    send_i2c("WRITE_B2B_2",  0, SLAVE_ADDR, 0, 8'h11, 8'h80);
    send_i2c("ADDR_NACK",    0, 7'h23,      0, 8'h11, 8'h22);   // nack + stop

`ifdef FORCE_FAILS
    // Forced fails (only the tb misbehaves, the RTL is not changed)
    // hung slave holds sda low, the master can't make START/STOP
    fault = 1;
    send_i2c("FORCE_TIMEOUT",      0, SLAVE_ADDR, 0, 8'h20, 8'h55);
    // sda pulled low after a good transaction
    fault = 2;
    send_i2c("FORCE_BUS_NOT_IDLE", 0, SLAVE_ADDR, 0, 8'h21, 8'hAA);
    fault = 0;
`endif

    // Random tests
    for (idx = 0; idx < NUM_RANDOM; idx = idx + 1) begin
      // Randomize data
      r_f  = $random;
      r_rw = $random;
      r_d1 = $random;
      r_d2 = r_rw ? ~mem[r_d1] : $random;
      $sformat(r_name, "RANDOM_%0d", idx);
      send_i2c(r_name, r_f, SLAVE_ADDR, r_rw, r_d1, r_d2);
    end

    $display("NUM_PASS: %0d, NUM_ERRORS: %0d, NUM_WARNINGS: %0d", num_pass, num_errors, num_warnings);

    if (num_errors == 0) begin
      $display ("TEST PASS");
    end else begin
      $display ("TEST FAILED");
    end

    $stop;
  end

endmodule
