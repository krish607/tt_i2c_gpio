import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

Q = 25     # quarter of an I2C bit, in clk cycles (10 MHz -> 100 kHz)
BIT = 87   # clk cycles per UART bit (10 MHz / 115200)


class Bus:
    def __init__(self, dut):
        self.dut = dut
        self.scl = 1
        self.m_sda_low = 0
        self.rx = 1              # UART line into the chip
        self.addr = 0            # ui_in[3:2]
        self.ext_in = 0          # ui_in[6:4], input-only pins
        self.ext = 0             # outside world on the 7 GPIO pins
        self.dev = 0x40          # 8-bit write address of the chip
        self.tx_bytes = []       # bytes seen on the chip's UART TX

    def sda(self):
        slave_low = (int(self.dut.uio_oe.value) >> 7) & 1
        return 0 if (self.m_sda_low or slave_low) else 1

    async def run(self):
        while True:
            oe = int(self.dut.uio_oe.value) & 0x7F
            out = int(self.dut.uio_out.value) & 0x7F
            pins = (out & oe) | (self.ext & ~oe & 0x7F)
            assert (int(self.dut.uio_out.value) >> 7) & 1 == 0, "SDA driven high!"
            self.dut.ui_in.value = (self.scl | (self.rx << 1) |
                                    (self.addr << 2) | (self.ext_in << 4))
            self.dut.uio_in.value = (self.sda() << 7) | pins
            await ClockCycles(self.dut.clk, 1)

    async def uart_monitor(self):
        while True:
            while int(self.dut.uo_out.value) & 1:
                await ClockCycles(self.dut.clk, 1)
            await ClockCycles(self.dut.clk, BIT + BIT // 2)   # middle of bit 0
            val = 0
            for i in range(8):
                val |= (int(self.dut.uo_out.value) & 1) << i
                await ClockCycles(self.dut.clk, BIT)
            self.tx_bytes.append(val)
            await ClockCycles(self.dut.clk, BIT // 2)


async def wait(dut, n):
    await ClockCycles(dut.clk, n)


# ---------------- I2C master ----------------
async def i2c_start(b, dut):
    b.m_sda_low = 0; await wait(dut, Q)
    b.scl = 1;       await wait(dut, Q)
    b.m_sda_low = 1; await wait(dut, Q)
    b.scl = 0;       await wait(dut, Q)


async def i2c_stop(b, dut):
    b.m_sda_low = 1; await wait(dut, Q)
    b.scl = 1;       await wait(dut, Q)
    b.m_sda_low = 0; await wait(dut, Q)


async def i2c_write(b, dut, byte):
    for i in range(7, -1, -1):
        b.m_sda_low = 0 if (byte >> i) & 1 else 1
        await wait(dut, Q)
        b.scl = 1; await wait(dut, 2 * Q)
        b.scl = 0; await wait(dut, Q)
    b.m_sda_low = 0; await wait(dut, Q)
    b.scl = 1;       await wait(dut, Q)
    ack = (b.sda() == 0)
    await wait(dut, Q)
    b.scl = 0;       await wait(dut, Q)
    return ack


async def i2c_read(b, dut, send_ack):
    val = 0
    b.m_sda_low = 0
    for i in range(7, -1, -1):
        await wait(dut, Q)
        b.scl = 1; await wait(dut, Q)
        val |= b.sda() << i
        await wait(dut, Q)
        b.scl = 0; await wait(dut, Q)
    b.m_sda_low = 1 if send_ack else 0
    await wait(dut, Q)
    b.scl = 1; await wait(dut, 2 * Q)
    b.scl = 0; await wait(dut, Q)
    b.m_sda_low = 0
    return val


async def write_regs(b, dut, reg, data):
    await i2c_start(b, dut)
    assert await i2c_write(b, dut, b.dev), "no ACK on address"
    assert await i2c_write(b, dut, reg), "no ACK on pointer"
    for d in data:
        assert await i2c_write(b, dut, d), "no ACK on data"
    await i2c_stop(b, dut)


async def read_regs(b, dut, reg, n):
    await i2c_start(b, dut)
    assert await i2c_write(b, dut, b.dev), "no ACK on addr W"
    assert await i2c_write(b, dut, reg), "no ACK on pointer"
    await i2c_start(b, dut)                       # repeated start
    assert await i2c_write(b, dut, b.dev | 1), "no ACK on addr R"
    out = []
    for i in range(n):
        out.append(await i2c_read(b, dut, send_ack=(i < n - 1)))
    await i2c_stop(b, dut)
    return out


# ---------------- UART host ----------------
async def uart_send(b, dut, byte):
    bits = [0] + [(byte >> i) & 1 for i in range(8)] + [1]
    for bit in bits:
        b.rx = bit
        await wait(dut, BIT)


async def uart_write(b, dut, reg, val):
    await uart_send(b, dut, 0x80 | reg)
    await uart_send(b, dut, val)
    await wait(dut, 40)


async def uart_read(b, dut, reg):
    b.tx_bytes.clear()
    await uart_send(b, dut, reg)
    n = 0
    while not b.tx_bytes:
        await wait(dut, 10)
        n += 10
        assert n < BIT * 40, "no UART reply"
    return b.tx_bytes.pop(0)


async def setup(dut):
    # If this line errors, copy the Clock(...) line from the template's
    # original test.py (the argument is units= or unit= depending on version).
    cocotb.start_soon(Clock(dut.clk, 100, units="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 1
    dut.uio_in.value = 0x80
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    b = Bus(dut)
    cocotb.start_soon(b.run())
    cocotb.start_soon(b.uart_monitor())
    await ClockCycles(dut.clk, 20)
    return b


def irq(dut):
    return (int(dut.uo_out.value) >> 1) & 1


# ---------------- tests ----------------
@cocotb.test()
async def test_i2c_write_and_readback(dut):
    b = await setup(dut)
    await write_regs(b, dut, 0x02, [0x7F])
    await write_regs(b, dut, 0x01, [0x55])
    await wait(dut, 40)
    assert int(dut.uio_oe.value) & 0x7F == 0x7F
    assert int(dut.uio_out.value) & 0x7F == 0x55
    assert await read_regs(b, dut, 0x01, 1) == [0x55]


@cocotb.test()
async def test_mixed_pins_extra_inputs_autoincrement(dut):
    b = await setup(dut)
    await write_regs(b, dut, 0x01, [0x50])
    await write_regs(b, dut, 0x02, [0x70])       # pins 6:4 out, 3:0 in
    b.ext = 0x0A
    b.ext_in = 0b101
    await wait(dut, 40)
    # pins = (out & oe) | (ext & ~oe) = 0x5A
    assert await read_regs(b, dut, 0x00, 4) == [0x5A, 0x50, 0x70, 0x05]


@cocotb.test()
async def test_wrong_address_is_ignored(dut):
    b = await setup(dut)
    await i2c_start(b, dut)
    assert not await i2c_write(b, dut, 0x42), "must NOT ACK a wrong address"
    await i2c_stop(b, dut)
    await wait(dut, 40)
    assert int(dut.uio_oe.value) & 0xFF == 0


@cocotb.test()
async def test_address_straps(dut):
    b = await setup(dut)
    b.addr = 1                                   # chip now answers at 0x21
    await wait(dut, 20)
    b.dev = 0x42
    await write_regs(b, dut, 0x02, [0x03])
    assert int(dut.uio_oe.value) & 0x7F == 0x03
    await i2c_start(b, dut)
    assert not await i2c_write(b, dut, 0x40), "old address must NOT answer"
    await i2c_stop(b, dut)


@cocotb.test()
async def test_reset_midway_recovers(dut):
    b = await setup(dut)
    await write_regs(b, dut, 0x02, [0x7F])
    await i2c_start(b, dut)
    assert await i2c_write(b, dut, 0x40)
    dut.rst_n.value = 0
    await wait(dut, 10)
    dut.rst_n.value = 1
    await wait(dut, 20)
    await i2c_stop(b, dut)
    await wait(dut, 40)
    assert (int(dut.uio_oe.value) >> 7) & 1 == 0
    assert await read_regs(b, dut, 0x02, 1) == [0x00]


@cocotb.test()
async def test_uart_write_and_read(dut):
    b = await setup(dut)
    await uart_write(b, dut, 0x02, 0x7F)
    await uart_write(b, dut, 0x01, 0x33)
    await wait(dut, 100)
    assert int(dut.uio_oe.value) & 0x7F == 0x7F
    assert int(dut.uio_out.value) & 0x7F == 0x33
    assert await uart_read(b, dut, 0x01) == 0x33


@cocotb.test()
async def test_uart_and_i2c_share_registers(dut):
    b = await setup(dut)
    await uart_write(b, dut, 0x01, 0x2A)
    assert await read_regs(b, dut, 0x01, 1) == [0x2A]
    await write_regs(b, dut, 0x01, [0x15])
    assert await uart_read(b, dut, 0x01) == 0x15


@cocotb.test()
async def test_uart_half_frame_times_out(dut):
    b = await setup(dut)
    await uart_write(b, dut, 0x01, 0x55)
    await uart_send(b, dut, 0x81)                # write command, then silence
    await wait(dut, 70000)                       # > 65536-cycle timeout
    await uart_read(b, dut, 0x00)                # must be read, not data
    assert await uart_read(b, dut, 0x01) == 0x55


@cocotb.test()
async def test_irq(dut):
    b = await setup(dut)
    assert irq(dut) == 0
    b.ext_in = 0b001                             # an input-only pin changes
    await wait(dut, 40)
    assert irq(dut) == 1
    assert (await read_regs(b, dut, 0x04, 1))[0] & 1 == 1
    await write_regs(b, dut, 0x04, [0x01])       # write 1 to clear
    await wait(dut, 40)
    assert irq(dut) == 0
    await write_regs(b, dut, 0x02, [0x01])       # pin 0 becomes an output
    await write_regs(b, dut, 0x01, [0x01])       # chip drives it high
    await wait(dut, 40)
    assert irq(dut) == 0, "own output change must not raise IRQ"
