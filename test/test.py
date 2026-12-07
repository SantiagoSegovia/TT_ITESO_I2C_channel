# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0
#
# Test for tt_um_iteso_i2c_channel (I2C master)
#
# Same idea as tb_i2c_master.v, but using only the chip pins
# (the gate level test can't see internal signals):
#   - the test presses load_8b 3 times: (addr + rw), data1, data2
#   - a small I2C slave model (address 0x50) answers on the SDA pin
#   - write: the slave must store data2 in mem[data1]
#   - read : uo_out (data3) must show mem[data1]
#   - every transaction must end with a STOP and leave the bus idle
#   - changing the frequency must not stop the I2C timing (RTL only)
#
# Pins:
#   ui_in[7:0]   Data_in
#   uio_in[0]    load_8b (active low)
#   uio_in[1]    I2C_Fq_Selector (0: 400 kHz, 1: 1 MHz)
#   uio_in[2]    SDA value seen by the chip
#   uio_out[3]   SCL
#   uio_oe[2]    1 when the master pulls SDA low (open drain)
#   uo_out[7:0]  data3 (byte read from the slave)
#
# Options (environment variables):
#   BYPASS_DEBOUNCER=1 make   skip the 20 ms debouncer wait (RTL only, fast)
#   FORCE_FAILS=1 make        also run test_forced_fails

import os
import random

import cocotb
from cocotb.clock import Clock
from cocotb.handle import Force, Release
from cocotb.triggers import First, ReadOnly, RisingEdge, Timer
from cocotb.utils import get_sim_time

CLK_NS = 20                 # 50 MHz clock (REF_CLK_FREQ)
SLAVE_ADDR = 0x50
DEBOUNCE_MS = 25            # debouncer: 20 ms + margin
MAX_PHASE = 75              # longest SCL phase in clk cycles (400 kHz low)
TIMEOUT_US = 200            # max wait for the STOP after the last press
NUM_RANDOM = 5

GL = os.environ.get("GATES") == "yes"                                  # gate level test
BYPASS = os.environ.get("BYPASS_DEBOUNCER") == "1" and not GL
FORCE_FAILS = os.environ.get("FORCE_FAILS") == "1"


# ---------------- Helpers ----------------
def bit(sig, i):
    """Bit i of a vector signal: 1, 0, or None if it is x/z."""
    s = str(sig.value)
    c = s[len(s) - 1 - i]
    return 1 if c == "1" else 0 if c == "0" else None


def to_int(sig):
    """Vector value as int, or None if it has x/z bits."""
    s = str(sig.value)
    return int(s, 2) if set(s) <= {"0", "1"} else None


def changed(sig):
    """Trigger for any change of a signal (cocotb 1.x and 2.x)."""
    if hasattr(sig, "value_change"):
        return sig.value_change
    from cocotb.triggers import Edge
    return Edge(sig)


# ---------------- I2C bus + slave model ----------------
class I2CBus:
    """
    SDA is open drain: it is low if the master, the slave or a forced
    fault pulls it low, otherwise the pull-up keeps it high.

    Slave model:
      byte 0: address + R/W -> ACK only if address = SLAVE_ADDR
      byte 1: data1 = memory pointer -> ACK
      byte 2: write -> data2 saved in mem[pointer], ACK
              read  -> slave sends mem[pointer], master must NACK
    The slave reads SDA when SCL rises and changes SDA when SCL falls.
    """

    def __init__(self, dut):
        self.dut = dut
        # pins driven by the test
        self.load_n = 1
        self.fq_sel = 0
        # who pulls SDA low
        self.master_low = 0
        self.slave_low = 0
        self.fault_low = 0
        # slave memory, known start values: mem[i] = i xor 0x5A
        self.mem = [i ^ 0x5A for i in range(256)]
        self.stop_count = 0
        self.reset_slave()

    def reset_slave(self):
        self.state = "IDLE"
        self.slave_low = 0
        self.bits = 0
        self.byte = 0
        self.shift = 0
        self.ptr = 0
        self.tx = 0
        self.rw = 0
        self.prev_scl = 1
        self.prev_sda = 1
        self.clear_timing()

    def clear_timing(self):
        self.t_rise = None
        self.t_fall = None
        self.min_low = None
        self.min_high = None
        self.min_period = None

    def sda(self):
        return 0 if (self.master_low or self.slave_low or self.fault_low) else 1

    def drive(self):
        """Write uio_in: SDA value, frequency select and button."""
        self.dut.uio_in.value = (self.sda() << 2) | (self.fq_sel << 1) | self.load_n

    async def run(self):
        """Wake up only when SCL or the master SDA changes."""
        while True:
            await First(changed(self.dut.uio_out), changed(self.dut.uio_oe))
            await ReadOnly()                       # all values settled
            scl = bit(self.dut.uio_out, 3)
            self.master_low = 1 if bit(self.dut.uio_oe, 2) == 1 else 0
            if scl is not None:
                self.step(scl, self.sda())
            await Timer(1, "ns")                   # leave read-only phase
            self.drive()

    def step(self, scl, sda):
        now = get_sim_time("ns")
        ps, pd = self.prev_scl, self.prev_sda
        if ps == 1 and scl == 1 and pd == 1 and sda == 0:
            # START: SDA falls while SCL high
            self.state = "RX"
            self.bits = 0
            self.byte = 0
            self.rw = 0
            self.slave_low = 0
            self.t_rise = None
            self.t_fall = None
        elif ps == 1 and scl == 1 and pd == 0 and sda == 1:
            # STOP: SDA rises while SCL high
            self.state = "IDLE"
            self.slave_low = 0
            self.stop_count += 1
        elif ps == 0 and scl == 1:
            self.scl_rise(sda, now)
        elif ps == 1 and scl == 0:
            self.scl_fall(now)
        self.prev_scl = scl
        self.prev_sda = self.sda()

    def scl_rise(self, sda, now):
        # SCL timing (low time and period)
        if self.t_fall is not None:
            low = now - self.t_fall
            self.min_low = low if self.min_low is None else min(self.min_low, low)
            if self.t_rise is not None:
                per = now - self.t_rise
                self.min_period = per if self.min_period is None else min(self.min_period, per)
            self.t_rise = now
        # slave reads SDA
        if self.state == "RX":
            self.shift = ((self.shift << 1) | sda) & 0xFF
            self.bits += 1
        elif self.state == "TX":
            self.bits += 1

    def scl_fall(self, now):
        # SCL timing (high time)
        if self.t_rise is not None:
            high = now - self.t_rise
            self.min_high = high if self.min_high is None else min(self.min_high, high)
        self.t_fall = now
        # slave changes SDA
        if self.state == "RX" and self.bits == 8:
            if self.byte == 0 and (self.shift >> 1) != SLAVE_ADDR:
                self.state = "WAIT"                # not my address: no ACK
            else:
                if self.byte == 0:
                    self.rw = self.shift & 1
                elif self.byte == 1:
                    self.ptr = self.shift
                elif self.byte == 2:
                    self.mem[self.ptr] = self.shift
                self.slave_low = 1                 # ACK on 9th clock
                self.state = "ACK"
        elif self.state == "ACK":
            # release the ACK, start the next byte
            self.byte += 1
            self.bits = 0
            if self.rw and self.byte == 2:
                self.tx = self.mem[self.ptr]       # read: start sending
                self.slave_low = 0 if (self.tx >> 7) & 1 else 1
                self.state = "TX"
            else:
                self.slave_low = 0
                self.state = "RX"
        elif self.state == "TX":
            if self.bits == 8:
                self.slave_low = 0                 # release, master answers NACK
                self.state = "WAIT"
            else:
                self.slave_low = 0 if (self.tx >> (7 - self.bits)) & 1 else 1


# ---------------- Tasks ----------------
class Results:
    def __init__(self):
        self.num_pass = 0
        self.num_errors = 0
        self.num_warnings = 0


async def reset_dut(dut, bus):
    bus.load_n = 1
    bus.fault_low = 0
    bus.drive()
    dut.ui_in.value = 0
    dut.rst_n.value = 0
    await Timer(10 * CLK_NS, "ns")
    bus.reset_slave()
    dut.rst_n.value = 1
    await Timer(10 * CLK_NS, "ns")


async def hold_button():
    if BYPASS:
        await Timer(50 * CLK_NS, "ns")
    else:
        await Timer(DEBOUNCE_MS, "ms")


async def press_load(dut, bus, value):
    """One button press: set the switches, press, release."""
    dut.ui_in.value = value
    await Timer(5 * CLK_NS, "ns")
    bus.load_n = 0
    bus.drive()
    if BYPASS:
        dut.user_project.channel.load_btn_clean.value = Force(1)
    await hold_button()
    debug_button(dut, "press", "1")
    bus.load_n = 1
    bus.drive()
    if BYPASS:
        dut.user_project.channel.load_btn_clean.value = Force(0)
    await hold_button()
    debug_button(dut, "release", "0")


def debug_button(dut, when, expected):
    """
    RTL only: after holding the button, the debouncer output must have
    followed it. If not, the press never reaches Load_Data.
    """
    if GL:
        return
    ch = dut.user_project.channel
    clean = str(ch.load_btn_clean.value)
    if clean != expected:
        dut._log.warning(f"DEBUG: after the {when} the debouncer output is {clean} (expected {expected}), "
                         f"counter_dbg={str(ch.debounce_counter_dbg.value)}, "
                         f"load_8b pin={bit(dut.uio_in, 0)}, Load_Data state={str(ch.Load_Data_1.state.value)}")


async def set_freq(dut, bus, res, sel):
    """
    Change the frequency in the middle of an SCL phase and check that the
    next i2c_clk_en pulse comes within one phase (no counter stall).
    The check uses an internal signal, so it only runs in the RTL test.
    """
    if bus.fq_sel == sel:
        return
    name = "FREQ_SWITCH_TO_" + ("1M" if sel else "400K")
    if GL:
        bus.fq_sel = sel
        bus.drive()
        await Timer(10, "us")
        return
    en = dut.user_project.channel.i2c_clk_en
    await RisingEdge(en)                           # start of a phase
    await Timer(50 * CLK_NS, "ns")                 # go to the middle of it
    bus.fq_sel = sel
    bus.drive()
    t0 = get_sim_time("ns")
    limit = (MAX_PHASE + 2) * CLK_NS
    await First(RisingEdge(en), Timer(limit, "ns"))
    cycles = (get_sim_time("ns") - t0) / CLK_NS
    if cycles < MAX_PHASE + 2:
        dut._log.info(f"[{name}] PASS")
        res.num_pass += 1
    else:
        dut._log.error(f"ERROR: [{name}] i2c_clk_en stalled for more than {MAX_PHASE + 2} clk cycles")
        res.num_errors += 1
    await Timer(300 * CLK_NS, "ns")


async def send_i2c(dut, bus, res, name, f, addr, rw, d1, d2, fault=0):
    """
    One I2C transaction: load 3 bytes and check the result.
    fault = 1: SDA held low before the START  -> must report Timeout
    fault = 2: SDA pulled low after the STOP  -> must report Bus not idle
    Returns the list of errors.
    """
    await set_freq(dut, bus, res, f)

    # Expected result
    exp_rd = bus.mem[d1]               # value the slave will send on a read
    stops = bus.stop_count
    bus.clear_timing()

    dut._log.info(f"[{name}] {'READ ' if rw else 'WRITE'} @{'1MHz' if f else '400kHz'} "
                  f"addr=0x{addr:02x} data1=0x{d1:02x} data2=0x{d2:02x}")

    # forced fail 1: SDA stuck low before the START
    if fault == 1:
        bus.fault_low = 1
        bus.drive()

    # Send data (on a read data2 is a dummy, but it still has to be loaded)
    await press_load(dut, bus, (addr << 1) | rw)
    await press_load(dut, bus, d1)
    await press_load(dut, bus, d2)
    if not GL:
        dut._log.info(f"DEBUG: after 3 presses Load_Data state={str(dut.user_project.channel.Load_Data_1.state.value)}, "
                      f"I2C FSM state={str(dut.user_project.channel.I2C_Module_1.state.value)}")

    # Wait for the STOP
    t = 0
    while bus.stop_count == stops and t < TIMEOUT_US:
        await Timer(1, "us")
        t += 1

    # forced fail 2: SDA stuck low after the STOP
    if fault == 2:
        bus.fault_low = 1
        bus.drive()

    await Timer(20, "us")              # data3 must still hold the value later

    # Check result
    errors = []
    scl = bit(dut.uio_out, 3)
    if bus.stop_count == stops:
        errors.append(f"Timeout: no STOP. SCL={scl}, SDA={bus.sda()}")
    else:
        # the rest is only checked if the transaction finished
        if scl != 1 or bus.sda() != 1:
            errors.append(f"Bus not idle: SCL={scl} SDA={bus.sda()}")
        if addr == SLAVE_ADDR and not rw and bus.mem[d1] != d2:
            errors.append(f"Write: mem[0x{d1:02x}]=0x{bus.mem[d1]:02x}, expected 0x{d2:02x}")
        if addr == SLAVE_ADDR and rw:
            got = to_int(dut.uo_out)
            if got != exp_rd:
                got_s = "x" if got is None else f"0x{got:02x}"
                errors.append(f"Read: data3={got_s}, expected 0x{exp_rd:02x}")

    # SCL timing vs I2C spec (Fast-mode / Fast-mode Plus), warnings only
    fmax, tlow, thigh = (1e6, 500, 260) if f else (4e5, 1300, 600)
    if bus.min_period and 1e9 / bus.min_period > fmax * 1.001:
        dut._log.warning(f"WARNING: [{name}] fSCL = {1e6 / bus.min_period:.1f} kHz exceeds {fmax / 1e3:.0f} kHz")
        res.num_warnings += 1
    if bus.min_low is not None and bus.min_low < tlow:
        dut._log.warning(f"WARNING: [{name}] tLOW = {bus.min_low:.0f} ns < {tlow} ns")
        res.num_warnings += 1
    if bus.min_high is not None and bus.min_high < thigh:
        dut._log.warning(f"WARNING: [{name}] tHIGH = {bus.min_high:.0f} ns < {thigh} ns")
        res.num_warnings += 1

    # release SDA (forced fails)
    bus.fault_low = 0
    bus.drive()

    if errors:
        for e in errors:
            dut._log.error(f"ERROR: [{name}] {e}")
        res.num_errors += 1
        dut._log.info(f"[{name}] Applying reset to recover")
        await reset_dut(dut, bus)      # start clean for the next test
    else:
        dut._log.info(f"[{name}] PASS")
        res.num_pass += 1
    return errors


async def start(dut):
    """Clock, bus model and reset. Returns the bus model."""
    clock = Clock(dut.clk, CLK_NS, "ns")
    cocotb.start_soon(clock.start())
    bus = I2CBus(dut)
    dut.ena.value = 1
    dut.ui_in.value = 0
    bus.drive()
    cocotb.start_soon(bus.run())
    dut._log.info("Reset")
    await reset_dut(dut, bus)
    return bus


# ---------------- Tests ----------------
@cocotb.test()
async def test_project(dut):
    dut._log.info("Start")
    if BYPASS:
        dut._log.info("BYPASS_DEBOUNCER: debouncer output forced")
    bus = await start(dut)
    res = Results()

    #             name           freq  addr        rw  data1  data2
    tests = [
        ("WRITE_400K", 0, SLAVE_ADDR, 0, 0x3C, 0xA7),   # mem[3C] = A7
        ("READ_400K",  0, SLAVE_ADDR, 1, 0x3C, 0x00),   # reads A7
        ("WRITE_1M",   1, SLAVE_ADDR, 0, 0x81, 0x5E),   # mem[81] = 5E
        ("READ_1M",    1, SLAVE_ADDR, 1, 0x81, 0xFF),   # reads 5E
        ("READ_INIT",  0, SLAVE_ADDR, 1, 0x07, 0x00),   # reads 5D (start value)
        ("ADDR_NACK",  0, 0x23,       0, 0x11, 0x22),   # nobody answers: NACK + STOP
    ]
    for t in tests:
        await send_i2c(dut, bus, res, *t)

    # Random tests (fixed seed, same values every run)
    rnd = random.Random(1234)
    for i in range(NUM_RANDOM):
        await send_i2c(dut, bus, res, f"RANDOM_{i}",
                       rnd.randint(0, 1), SLAVE_ADDR, rnd.randint(0, 1),
                       rnd.randint(0, 255), rnd.randint(0, 255))

    if BYPASS:
        dut.user_project.channel.load_btn_clean.value = Release()

    dut._log.info(f"NUM_PASS: {res.num_pass}, NUM_ERRORS: {res.num_errors}, "
                  f"NUM_WARNINGS: {res.num_warnings}")
    dut._log.info("TEST PASS" if res.num_errors == 0 else "TEST FAILED")
    assert res.num_errors == 0, f"{res.num_errors} error(s), see log"


@cocotb.test(skip=not FORCE_FAILS)
async def test_forced_fails(dut):
    """The tb misbehaves on purpose: each check must catch its fault."""
    dut._log.info("Forced fails")
    bus = await start(dut)
    res = Results()

    errs = await send_i2c(dut, bus, res, "FORCE_TOUT", 0, SLAVE_ADDR, 0, 0x20, 0x55, fault=1)
    assert any(e.startswith("Timeout") for e in errs), "Timeout was not detected"

    errs = await send_i2c(dut, bus, res, "FORCE_IDLE", 0, SLAVE_ADDR, 0, 0x21, 0xAA, fault=2)
    assert any(e.startswith("Bus not idle") for e in errs), "Bus not idle was not detected"

    if BYPASS:
        dut.user_project.channel.load_btn_clean.value = Release()
    dut._log.info("Both forced fails were detected")
