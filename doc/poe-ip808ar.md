# IP808AR PoE controller

`poe_ip808ar.c` drives the IC+ IP808AR, an 8-port 802.3at controller, on the
[Mercury SE109P Pro](devices/2088501109.md). There was no datasheet: the registers were found
by running the stock firmware in an emulator with a model of the controller, changing one
register at a time and watching what the firmware computed. On hardware,
powering standard PDs and the telemetry are confirmed; fault handling, the budget and the port
priority are not.

I2C address 0x74, 8-bit registers. Register 0x00 selects the page. Channel n is port n + 1.

| Page | Register | Meaning |
| --- | --- | --- |
| 0x44 | 0x06 | written as 0xa5 and polled; another value means the controller was reset |
| 0x44 | 0x82 | bit n: channel n delivers power |
| 0x44 | 0x90 + n | events; bit 7 = fault, cleared by writing 0xa0 |
| 0x44 | 0x98 + n | 1 = channel enabled |
| 0x04 | 0x50, 0x51, 0x53 | indirect read: address in 0x51, 0x80 to 0x50, wait for bit 0, data in 0x53 |
| 0x04 | 0x88 + n / 2 | PD class, low nibble for even channels |
| 0x04 | 0xa0 + 2n | current, 12 bits big endian, 0.25 mA |
| 0x04 | 0xb0 + 2n | voltage drop of the channel, 12 bits big endian, 62.5 mV |
| 0x04 | 0xe0 | supply voltage, 12 bits big endian, 62.5 mV |

The controller detects, classifies and powers PDs on its own. Once a second the driver

- clears faults and enables the channel again,
- adds up the power. Above the budget (116.0 W, the stock limit) it switches off the port in use
  with the lowest priority, the highest port number among equals, one per second, until the sum
  fits. Such a port stays off until `poe port <n> on`,
- updates the PoE LEDs and the PoE max LED (lit when less than 7 W are left).

`poe port <n> <on|off>` switches a port, the dashboard shows state, class and power.
`poe priority <n> <high|medium|low>` sets the priority, `low` after boot. Both can also be set on
the port page and are kept with Save to Flash.
A reboot switches PoE off for a moment, as with the stock firmware.

Passive PoE devices get no power: the controller only feeds PDs it detects.
