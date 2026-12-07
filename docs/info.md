<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

This project is an I2C master controller that sends 3-byte transactions loaded from a push button and 8 input switches. Everything runs from a single 50 MHz clock and the I2C timing is generated with clock-enable pulses instead of a divided clock. Important to note that even it a read transaction only needs 2 bytes, the internal state machine needs 3 bytes to start the i2c, the last byte will be a dummy.

The design has five blocks:

- **Debouncer and Pulse_Generator:** Clean up the `load_8b` push button (active low, about 20 ms filter) and turn each press into a single clock pulse.
- **Load_Data:** Stores three bytes from `ui_in[7:0]`, one per button press:
  1. Address and R/W -> `ui_in[7:1]` is the 7-bit slave address and `ui_in[0]` is R/W (0 = write, 1 = read).
  2. Data1 -> Register address in the slave.
  3. Data2 -> Data to write. For a read it's a dummy byte, but it must still be loaded.
  After the third byte it asserts Ready, which starts the I2C transaction.
- **i2c_clk_divider:** generates the SCL timing: 400 kHz when `uio_in[1] = 0`, or 1 MHz when it is 1. SCL is low 60% and high 40% of each period, to meet the I2C minimum low and high times.
- **I2C_Module_1v1:** the I2C state machine (IDLE, START, BYTE, ACK, STOP):
  - **Write:** START, address+W, ACK, Data1, ACK, Data2, ACK, STOP
  - **Read:** START, address+R, ACK, Data1, ACK, read byte, NACK, STOP

Considerations
- The byte read from the slave is held on `uo_out[7:0]` until the next read.
- If the slave NACKs, the master ends the transaction with a STOP.
- SDA (`uio[2]`) is open drain: the pin is enabled as an output only while the master pulls it low, and is an input otherwise.
- SCL (`uio[3]`) is always an output.

### Pinout

| Pin | Direction | Function |
|---|---|---|
| `ui_in[7:0]` | in | Data_in: {addr[6:0], R/W}, Data1, Data2 |
| `uo_out[7:0]` | out | Byte read from the slave (data3) |
| `uio[0]` | in | `load_8b` push button (active low) |
| `uio[1]` | in | Frequency select (0: 400 kHz, 1: 1 MHz) |
| `uio[2]` | bidir | SDA (open drain) |
| `uio[3]` | out | SCL |
| `uio[7:4]` | — | Unused |

## How to test

### Simulation

1. All the stimulus and checks are in `test.py`, `tb.v` only instantiates the design. Two options can be set as environment variables:
   - `BYPASS_DEBOUNCER=1`: Skips the 20 ms debouncer wait, for a fast run (RTL only).
   - `FORCE_FAILS=1`: Slso runs `test_forced_fails`, which checks that the error checks work by forcing two errors.
2. The test works like a user and an I2C device on the pins:
   - It presses `load_8b` three times per transaction (address+R/W, Data1, Data2).
   - A Python slave model at address 0x50 with a 256-byte memory answers on SDA. A write stores Data2 at Data1 while read sends back the byte stored at Data1.
3. For each transaction it checks that:
   - The transaction ends with a STOP (otherwise it reports a Timeout)
   - SCL and SDA are both released (high) afterwards
   - On a write, the slave stored Data2 at Data1
   - On a read, `uo_out` shows the byte stored at Data1 and still holds it afterwards
   - Measures SCL and warns if the frequency, low time or high time is outside the I2C spec.
4. In the RTL test, each frequency change is also checked, the SCL timing must keep running without a stall. The gate-level test only uses the chip pins, so it skips this check.
5. Tests:
   - Write and a read at 400 kHz and at 1 MHz
   - Read of a register that was never written
   - Wrong address, which must get a NACK and a STOP
   - 5 i2c random transactions
   - With `FORCE_FAILS=1`:
     - `FORCE_TOUT`: SDA held low, so a Timeout must be reported
     - `FORCE_IDLE`: SDA pulled low after the STOP, so Bus not idle must be reported
6. Each test logs `PASS`, or an `ERROR:` line explaining the problem. A normal run ends with `NUM_ERRORS: 0`, `TEST PASS`.

Note: In read mode, the design writes Data1 after address+R without a repeated START. Standard I2C devices start sending data right after address+R, so reads may not work with standard devices. Writes follow the standard protocol.

## External hardware

- An I2C slave device.
- Pull-up resistors on SDA and SCL to the bus voltage.
- An open-drain driver for SDA, so the output connects only through `drive_low_sig`: SDA = `drive_low_sig ? 0 : Z`
- A push button for `load_8b` (active low).
- 8 switches for `Data_in[7:0]`, and one switch for `I2C_Fq_Selector`.
- 8 LEDs or a display to show `data3[7:0]`
