<!---
This file is used to generate your project datasheet. Please fill in the information below and delete any unused sections.
-->

## How it works

An I2C slave and a UART bridge share one register file that controls 7 bidirectional GPIO pins and 3 input-only pins. An IRQ output goes high when an input pin changes, so the host does not need to poll.

The I2C address is 0x20 to 0x23, set by the address pins ui[3:2]. The I2C register pointer auto-increments.

### Register map (same for I2C and UART)

| Addr | Name | Access | Meaning |
|------|------|--------|---------|
| 0x00 | INPUT | read | the 7 GPIO pins |
| 0x01 | OUTPUT | read/write | values for output pins |
| 0x02 | DIRECTION | read/write | 1 = output |
| 0x03 | EXT_IN | read | bits 2:0 = IN7 to IN9 |
| 0x04 | STATUS | read / write 1 to clear | bit 0 = IRQ flag |

The IRQ ignores pins the chip itself drives.

### UART protocol

8N1, 115200 baud, 10 MHz clock (87 clock cycles per bit).

- Write: send 0x80 | reg, then the data byte.
- Read: send reg (0x00 to 0x04). The chip replies with one byte.
- A half-sent write frame times out after about 6.5 ms.
- If I2C and UART write in the same cycle, I2C wins.

## How to test

Connect a 3.3 V microcontroller (Arduino-compatible or ESP32) over I2C (SDA = uio[7], SCL = ui[0], with 4.7 kOhm pull-ups) or UART (host TX to ui[1], host RX from uo[0]). Write DIRECTION, then OUTPUT, and read INPUT back to verify.

## External hardware

A 3.3 V microcontroller with I2C and/or UART. 4.7 kOhm pull-up resistors on SDA and SCL, and a common ground.
