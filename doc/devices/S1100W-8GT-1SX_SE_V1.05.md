# Hasivo S1100WP-8GT-1SX-SE

RTL8373-based 8×2.5G PoE + 1×SFP switch.

### Label specifications

- **Manufacturer**: Hasivo
- **Model**: S1100WP-8GT-1SX-SE
- **Ports**:
  - 8 × RJ45: 10/100/1000/2500 Mbps with PoE
  - 1 × SFP: 1G / 2.5G / 10G
- **Power input**: DC 52V 2.5A
- **Stock firmware defaults**: IP 192.168.0.1, user/password `admin`/`admin`

### What works

- All eight 2.5GBASE-T RJ45 ports at 10/100/1000/2500 Mbps
- PoE control and telemetry on all 8 copper ports via dual Hasivo `HS104PTI` PSEs (`0x0d`, `0x15`) on HW I2C0 (`GPIO46`/`GPIO47`, standalone — no firmware blob required)
- SFP port supporting 1G, 2.5G and 10G modules
- LEDs: green (2.5G) and amber (1G/100M/10M) per copper port; combined link/act on the SFP port

### Photos

Front panel:

<img src="photos/S1100W-8GT-1SX_SE_V1.05/front.jpg" width="600" />

Label:

<img src="photos/S1100W-8GT-1SX_SE_V1.05/label.jpg" width="600" />

### PCB overview

Top side:

<img src="photos/S1100W-8GT-1SX_SE_V1.05/pcb_top.jpg" width="600" />

Bottom side:

<img src="photos/S1100W-8GT-1SX_SE_V1.05/pcb_bottom.jpg" width="600" />

### Port layout

| Logical port | Physical port | Type   |
|--------------|---------------|--------|
| 1-8          | 1-8           | Copper |
| 9            | 9             | SFP    |

### LED configuration

Copper ports use LED SET0, the SFP port uses LED SET1.

| SET  | LED0                                          | LED2                                                 |
|------|-----------------------------------------------|------------------------------------------------------|
| SET0 | Green — lights on 2.5G link with activity     | Amber — lights on 1G / 100M / 10M link with activity |
| SET1 | All speeds — lights on any link with activity | —                                                    |

### SFP GPIO assignments

| SFP (logical 9) | pin_detect (ModAbs) | pin_los | pin_tx_disable | SerDes | I2C SDA         | I2C SCL             |
|-----------------|---------------------|---------|----------------|--------|-----------------|---------------------|
| SFP             | GPIO30_ACL_BIT3_EN  | GPIO37  | GPIO_NA        | SDS1   | GPIO39_I2C_SDA4 | GPIO40_I2C_SCL3_MDC1 |

### Machine configuration

- `reset_pin`: GPIO54_ACL_BIT2_EN
- High LEDs (pads 27-29): mux = `LED_27 | LED_28_SYS | LED_29`, enable = `LED_28_SYS | LED_29`

### PoE

The 8 copper ports support PoE powered by a DC 52V 2.5A input (also sold rebadged as keepLiNK `KP-9000-9XHPML-X` HW `V1.05`, DC 52V 2.3A, with daughterboard `HS-8port-PSE-MG-NEW V1.05`). Power management is handled by two `HS104PTI` PSEs over HW I2C0 (`GPIO47_I2C_SDA0`, `GPIO46_I2C_SCL0`):

* Chip 1 (7-bit I2C `0x0d`, 8-bit `0x1A`): 2.5G Ports 1–4
* Chip 2 (7-bit I2C `0x15`, 8-bit `0x2A`): 2.5G Ports 5–8

Supported via `poe_hs104.c` (`POE_CHIP_HS104`, `ch_rev = 0x00`), providing per-port enable/disable and live V/mA/W/Class telemetry in the Web UI and CLI.