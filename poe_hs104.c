/*
 * Driver for the Hasivo HS104PTI / HS104PBI 4-port standalone I2C PoE PSE
 * controller (single-chip 4-port at addr0, or dual-chip 8-port at addr0/addr1).
 *
 * This code is in the Public Domain.
 *
 * Ported from Jukka Pirinen's HS104PTI driver & shared watchdog
 * (jukkapirinen/RTLPlayground-firmware, branches poe-hs104 & poe-watchdog-rx),
 * built on the PoE framework from PR #1116 by Lefuneste83 and register map
 * verified against OEM Hasivo firmware and the OpenWrt hasivo_hs104 PSE driver
 * (openwrt/openwrt#22245).
 *
 * Hardware notes:
 *   - Standalone PSE silicon: requires NO volatile firmware upload at boot.
 *   - Communicates over the RTL837x hardware I2C master on machine.poe.i2c
 *     (e.g. GPIO46 SCL0 / GPIO47 SDA0 on Hasivo S1100W-8GT-1SX_SE V1.05).
 *   - 7-bit I2C addresses: 0x0d (addr0 = ports 1-4), 0x15 (addr1 = ports 5-8).
 *   - Register map:
 *       0x01      PW_STATUS    bitmask 0x08 >> ch (1 = delivering power)
 *       0x02..03  INPUT_V      14-bit BE (& 0x3fff), 10 mV/LSB (shared)
 *       0x04..0b  PORT0..3_I   14-bit BE (& 0x3fff), 1 mA/LSB (2 bytes/port)
 *       0x0c      DEVID        0x91
 *       0x0d..10  PORT0..3_CLS 8-bit PD class (0..8: 0-3 AF, 4 AT, 5-7 HiPoE, 8 BT)
 *       0x14      PW_EN        bitmask 0x08 >> ch; MUST OR 0x40 (EXECUTE) on write
 *       0x19      PROTOCOL     2 bits/port, shift (3 - ch)*2 (0=BT,1=HiPoE,2=AT,3=AF)
 *       0x21..28  PORT0..3_PWR 14-bit BE (& 0x3fff), 10 mW/LSB (2 bytes/port)
 *
 * All state lives in __xdata to keep the 8051 internal RAM / overlay small.
 */

#include <stdint.h>
#include "rtl837x_common.h"
#include "rtl837x_sfr.h"
#include "rtl837x_regs.h"
#include "rtl837x_port.h"
#include "machine.h"
#include "poe.h"

#pragma codeseg BANK5
#pragma constseg BANK5

#ifdef POE_CHIP_HS104

extern __xdata uint8_t sfr_data[4];
extern __code const struct machine machine;

/* RTL837x hardware I2C control bits */
#define HS104_I2C_GO		0x01
#define HS104_I2C_FAIL		0x02
#define HS104_I2C_WRITE		0x04

/* HS104PTI / HS104PBI register definitions */
#define HS104_REG_PW_STATUS	0x01
#define HS104_REG_INPUT_V	0x02
#define HS104_REG_PORT0_I	0x04
#define HS104_REG_DEVID		0x0c
#define   HS104_DEVICE_ID	0x91
#define HS104_REG_PORT0_CLASS	0x0d
#define HS104_REG_PW_EN		0x14
#define   HS104_EXECUTE		0x40
#define HS104_REG_PROTOCOL	0x19
#define HS104_REG_PORT0_POWER	0x21

#define HS104_PORT_BIT(ch)	((uint8_t)(0x08 >> (ch)))

#define POE_SAMPLE_SECS		10
#define POE_WD_OFF_SECS		3

/* Shared poe.h interface globals */
__xdata uint8_t poe_ready, poe_st_valid;
__xdata uint8_t poe_port_num;
__xdata uint8_t poe_st_admin;
__xdata uint8_t poe_st_on;
__xdata uint8_t poe_st_class;
__xdata uint8_t poe_st_volt;
__xdata uint16_t poe_st_ma;
__xdata uint8_t poe_st_proto;
__xdata uint8_t poe_wd_min[8];
__xdata uint8_t poe_wd_mode;

/* Driver & watchdog state in __xdata */
static __xdata uint8_t hs_admin;
static __xdata uint8_t hs_secs;
static __xdata uint8_t wd_rx_init;
static __xdata uint32_t wd_rx_prev[8];
static __xdata uint32_t wd_rx_cur;
static __xdata uint8_t wd_cnt[8];
static __xdata uint8_t wd_pending;
static __xdata uint8_t wd_wait;
static __xdata int8_t wd_lport;
static __xdata uint8_t wd_c;
static __xdata uint8_t wd_ok;

/* I2C scratch in __xdata */
static __xdata uint8_t hs_dev;
static __xdata uint8_t hs_reg;
static __xdata uint8_t hs_val;
static __xdata uint8_t hs_hi;
static __xdata uint8_t hs_lo;
static __xdata uint16_t hs_u16;
static __xdata uint16_t hs_wait;
static __xdata uint8_t hs_n;
static __xdata uint8_t hs_local;
static __xdata uint8_t hs_bit;
static __xdata uint8_t hs_shift;

/* Route machine.poe.i2c pins to the RTL837x hardware I2C master. */
static void hs104_i2c_pinmux(void)
{
	hs_hi = (uint8_t)((machine.poe.i2c >> RTL837X_REG_I2C_SCL_SHIFT) & RTL837X_REG_I2C_SCL_MASK);
	hs_lo = (uint8_t)((machine.poe.i2c >> RTL837X_REG_I2C_SDA_SHIFT) & RTL837X_REG_I2C_SDA_MASK);

	REG_SET(RTL837X_REG_I2C_MST_IF_CTRL, 0);
	REG_SET(RTL837X_REG_I2C_CTRL2, 0);

	reg_read_m(RTL837X_PIN_MUX_1);
	switch (hs_hi & RTL837X_REG_I2C_SCL_MASK) {
	case 3:
		sfr_mask_data(0, 0x60, 0x40);
		break;
	case 2:
		sfr_mask_data(1, 0x80, 0x80);
		sfr_mask_data(2, 0x01, 0x00);
		break;
	case 1:
		sfr_mask_data(1, 0x18, 0x08);
		break;
	case 0:
		sfr_mask_data(0, 0x80, 0x80);
		sfr_mask_data(1, 0x01, 0x00);
		break;
	}
	switch (hs_lo & RTL837X_REG_I2C_SDA_MASK) {
	case 4:
		sfr_mask_data(3, 0x20, 0x00);
		break;
	case 3:
		sfr_mask_data(0, 0x60, 0x40);
		break;
	case 2:
		sfr_mask_data(2, 0x06, 0x02);
		break;
	case 1:
		sfr_mask_data(1, 0x60, 0x20);
		break;
	case 0:
		sfr_mask_data(1, 0x06, 0x02);
		break;
	}
	reg_write_m(RTL837X_PIN_MUX_1);
}

/* Execute a 1-byte I2C transfer on machine.poe.i2c. Returns 1 on ACK, 0 on NACK/timeout. */
static uint8_t hs104_i2c_go(uint8_t write_flag)
{
	REG_WRITE(RTL837X_REG_I2C_CTRL, 0x00,
		  (uint8_t)(0x1 << (I2C_MEM_ADDR_WIDTH - 16)),
		  (uint8_t)((hs_dev >> 5) | machine.poe.i2c),
		  (uint8_t)(((hs_dev << 3) & 0xff) | write_flag | HS104_I2C_GO));
	hs_wait = 0;
	do {
		reg_read(RTL837X_REG_I2C_CTRL);
		if (!--hs_wait)
			return 0;
	} while (SFR_DATA_0 & HS104_I2C_GO);
	if (SFR_DATA_0 & HS104_I2C_FAIL)
		return 0;
	return 1;
}

static uint8_t hs104_read8(void)
{
	REG_WRITE(RTL837X_REG_I2C_IN, 0, 0, 0, hs_reg);
	if (!hs104_i2c_go(0))
		return 0;
	reg_read(RTL837X_REG_I2C_OUT);
	hs_val = SFR_DATA_0;
	return 1;
}

static uint8_t hs104_write8(void)
{
	REG_WRITE(RTL837X_REG_I2C_IN, 0, 0, 0, hs_reg);
	REG_WRITE(RTL837X_REG_I2C_OUT, 0, 0, 0, hs_val);
	return hs104_i2c_go(HS104_I2C_WRITE);
}

static uint8_t hs104_read_be14(void)
{
	if (!hs104_read8())
		return 0;
	hs_hi = hs_val;
	hs_reg++;
	if (!hs104_read8())
		return 0;
	hs_lo = hs_val;
	hs_u16 = (((uint16_t)hs_hi << 8) | hs_lo) & 0x3fff;
	return 1;
}

/* Map 0-based front port hs_n -> slave hs_dev, channel 0..3 hs_local, bitmask hs_bit. */
static void hs104_port_map(void)
{
	if (hs_n < 4) {
		hs_dev = machine.poe.addr0;
		hs_local = (machine.poe.ch_rev & 0x01) ? (uint8_t)(3 - hs_n) : hs_n;
	} else {
		hs_dev = machine.poe.addr1;
		hs_local = (machine.poe.ch_rev & 0x02) ? (uint8_t)(7 - hs_n) : (uint8_t)(hs_n - 4);
	}
	hs_bit = HS104_PORT_BIT(hs_local);
}

/* Write PW_EN for port hs_n to port_on (0/1) and verify readback. */
static uint8_t hs104_write_en(uint8_t port_on)
{
	hs104_port_map();
	if (!hs_dev)
		return 0;
	hs_reg = HS104_REG_PW_EN;
	if (!hs104_read8())
		return 0;
	if (port_on)
		hs_val = (uint8_t)((hs_val | hs_bit) | HS104_EXECUTE);
	else
		hs_val = (uint8_t)((hs_val & (uint8_t)~hs_bit) | HS104_EXECUTE);
	hs_reg = HS104_REG_PW_EN;
	if (!hs104_write8())
		return 0;
	hs_reg = HS104_REG_PW_EN;
	if (!hs104_read8())
		return 0;
	return ((hs_val & hs_bit) ? 1 : 0) == (port_on ? 1 : 0);
}

static uint8_t hs104_probe(void)
{
	hs104_i2c_pinmux();

	if (!machine.poe.addr0)
		return 0;
	hs_dev = machine.poe.addr0;
	hs_reg = HS104_REG_DEVID;
	if (!hs104_read8() || hs_val != HS104_DEVICE_ID)
		return 0;

	if (machine.poe.addr1) {
		hs_dev = machine.poe.addr1;
		hs_reg = HS104_REG_DEVID;
		if (!hs104_read8() || hs_val != HS104_DEVICE_ID)
			return 0;
	}
	return 1;
}

void poe_bringup(void) __banked
{
	poe_ready = 0;
	hs_admin = 0xff;
	hs_secs = 0;
	poe_wd_mode = 0;
	wd_rx_init = 0;
	wd_pending = 0;
	wd_wait = 0;
	for (hs_n = 0; hs_n < 8; hs_n++) {
		poe_wd_min[hs_n] = 0;
		wd_cnt[hs_n] = 0;
	}

	print_string("PoE: HS104 ");
	if (!hs104_probe()) {
		print_string("not found\n");
		return;
	}

	/* Snapshot current hardware PW_EN so watchdog re-arm respects admin state */
	hs_admin = 0;
	for (hs_n = 0; hs_n < machine.poe.n_ports; hs_n++) {
		hs104_port_map();
		hs_reg = HS104_REG_PW_EN;
		if (hs_dev && hs104_read8() && (hs_val & hs_bit))
			hs_admin |= (uint8_t)(1 << hs_n);
	}

	poe_ready = 1;
	print_string("ready (DEVID 0x91)\n");
}

uint8_t poe_port_set(uint8_t port_num, __xdata uint8_t port_on) __banked
{
	if (!poe_ready || port_num >= machine.poe.n_ports)
		return 0;
	if (port_on) {
		hs_admin |= (uint8_t)(1 << port_num);
	} else {
		hs_admin &= (uint8_t)~(1 << port_num);
		wd_pending &= (uint8_t)~(1 << port_num);
	}
	wd_cnt[port_num] = 0;
	wd_rx_init &= (uint8_t)~(1 << port_num);
	hs_n = port_num;
	return hs104_write_en(port_on);
}

uint8_t poe_port_reset(uint8_t port_num) __banked
{
	if (!poe_ready || port_num >= machine.poe.n_ports)
		return 0;
	if (!((hs_admin >> port_num) & 1))
		return 0;
	wd_pending &= (uint8_t)~(1 << port_num);
	wd_cnt[port_num] = 0;
	wd_rx_init &= (uint8_t)~(1 << port_num);
	hs_n = port_num;
	if (!hs104_write_en(0))
		return 0;
	delay(400);
	hs_n = port_num;
	return hs104_write_en(1);
}

uint8_t poe_proto_set(uint8_t port_num, __xdata uint8_t proto) __banked
{
	if (!poe_ready || port_num >= machine.poe.n_ports || proto > POE_PROTO_AF)
		return 0;
	hs_n = port_num;
	hs104_port_map();
	if (!hs_dev)
		return 0;
	hs_reg = HS104_REG_PROTOCOL;
	if (!hs104_read8())
		return 0;
	hs_shift = (uint8_t)((3 - hs_local) << 1);
	hs_val = (uint8_t)((hs_val & (uint8_t)~(0x03 << hs_shift)) |
			   (uint8_t)(proto << hs_shift));
	hs_reg = HS104_REG_PROTOCOL;
	if (!hs104_write8())
		return 0;
	hs_reg = HS104_REG_PROTOCOL;
	if (!hs104_read8())
		return 0;
	return (uint8_t)((hs_val >> hs_shift) & 0x03) == proto;
}

void poe_wd_set(uint8_t port_num, __xdata uint8_t minutes, __xdata uint8_t mode) __banked
{
	if (port_num >= machine.poe.n_ports)
		return;
	if (minutes > POE_WD_MAX_MIN)
		minutes = POE_WD_MAX_MIN;
	poe_wd_min[port_num] = minutes;
	wd_cnt[port_num] = 0;
	wd_rx_init &= (uint8_t)~(1 << port_num);
	if (mode == POE_WD_RX && minutes)
		poe_wd_mode |= (uint8_t)(1 << port_num);
	else
		poe_wd_mode &= (uint8_t)~(1 << port_num);
}

void poe_get_port(void) __banked
{
	poe_st_valid = 0;
	poe_st_admin = 0;
	poe_st_on = 0;
	poe_st_class = 0xff;
	poe_st_volt = 0;
	poe_st_ma = 0;
	poe_st_proto = 0xff;

	if (!poe_ready || poe_port_num >= machine.poe.n_ports)
		return;

	hs_n = poe_port_num;
	hs104_port_map();
	if (!hs_dev)
		return;

	hs_reg = HS104_REG_PW_EN;
	if (!hs104_read8())
		return;
	poe_st_admin = (hs_val & hs_bit) ? 1 : 0;

	hs_reg = HS104_REG_PROTOCOL;
	if (hs104_read8()) {
		hs_shift = (uint8_t)((3 - hs_local) << 1);
		poe_st_proto = (uint8_t)((hs_val >> hs_shift) & 0x03);
	}

	hs_reg = HS104_REG_PW_STATUS;
	if (!hs104_read8())
		return;
	poe_st_on = (hs_val & hs_bit) ? 1 : 0;

	if (poe_st_on) {
		/* Shared input voltage: 14-bit BE, 10 mV/LSB -> rounded whole volts */
		hs_reg = HS104_REG_INPUT_V;
		if (hs104_read_be14())
			poe_st_volt = (uint8_t)((hs_u16 + 50U) / 100U);

		/* Per-port current: 14-bit BE, 1 mA/LSB */
		hs_reg = (uint8_t)(HS104_REG_PORT0_I + (hs_local << 1));
		if (hs104_read_be14())
			poe_st_ma = hs_u16;

		/* Fallback: derive mA from PORT_POWER (10 mW/LSB) if PORT_I reads 0 */
		if (poe_st_ma == 0 && poe_st_volt > 0) {
			hs_reg = (uint8_t)(HS104_REG_PORT0_POWER + (hs_local << 1));
			if (hs104_read_be14() && hs_u16 > 0)
				poe_st_ma = (uint16_t)(((uint32_t)hs_u16 * 10UL) / poe_st_volt);
		}

		/* Per-port class: 0..8 (0-3 AF, 4 AT, 5-7 HiPoE, 8 BT) */
		hs_reg = (uint8_t)(HS104_REG_PORT0_CLASS + hs_local);
		if (hs104_read8() && hs_val <= 8)
			poe_st_class = hs_val;
	}
	poe_st_valid = 1;
}

/*
 * Once-a-second watchdog tick: re-enables ports power-cycled by the watchdog
 * after POE_WD_OFF_SECS, and every POE_SAMPLE_SECS samples only ports with an
 * active watchdog configured (zero idle I2C traffic when watchdogs are off).
 */
void poe_poll(void) __banked
{
	if (!poe_ready)
		return;

	if (wd_pending && ++wd_wait >= POE_WD_OFF_SECS) {
		wd_c = wd_pending;
		wd_pending = 0;
		for (hs_n = 0; hs_n < machine.poe.n_ports; hs_n++) {
			if (((wd_c & hs_admin) >> hs_n) & 1)
				hs104_write_en(1);
		}
	}

	if (++hs_secs < POE_SAMPLE_SECS)
		return;
	hs_secs = 0;

	for (hs_n = 0; hs_n < machine.poe.n_ports; hs_n++) {
		if (!poe_wd_min[hs_n]) {
			wd_cnt[hs_n] = 0;
			wd_rx_init &= (uint8_t)~(1 << hs_n);
			continue;
		}
		wd_c = (uint8_t)(1 << hs_n);
		wd_lport = phys_to_log_port(hs_n + 1);
		if (wd_lport < 0 || (wd_pending & wd_c))
			continue;

		hs104_port_map();
		hs_reg = HS104_REG_PW_STATUS;
		if (!hs_dev || !hs104_read8() || !(hs_val & hs_bit)) {
			wd_cnt[hs_n] = 0;
			wd_rx_init &= (uint8_t)~wd_c;
			continue;
		}

		wd_ok = 0;
		reg_read_m(RTL837X_REG_LINKS_STS);
		if ((sfr_data[(wd_lport >> 3) + 1] >> (wd_lport & 7)) & 1) {
			if (poe_wd_mode & wd_c) {
				STAT_GET(STAT_COUNTER_RX_PKTS, wd_lport);
				reg_read_m(RTL837X_STAT_V_LOW);
				wd_rx_cur = ((uint32_t)sfr_data[0] << 24)
					  | ((uint32_t)sfr_data[1] << 16)
					  | ((uint32_t)sfr_data[2] << 8)
					  | sfr_data[3];
				if (!(wd_rx_init & wd_c) || wd_rx_cur != wd_rx_prev[hs_n]) {
					wd_rx_prev[hs_n] = wd_rx_cur;
					wd_rx_init |= wd_c;
					wd_ok = 1;
				}
			} else {
				wd_ok = 1;
			}
		} else {
			wd_rx_init &= (uint8_t)~wd_c;
		}

		if (wd_ok) {
			wd_cnt[hs_n] = 0;
		} else if (++wd_cnt[hs_n] >= (uint8_t)(poe_wd_min[hs_n] * 6)) {
			wd_cnt[hs_n] = 0;
			wd_rx_init &= (uint8_t)~wd_c;
			print_string("PoE: port ");
			itoa(hs_n + 1);
			print_string((poe_wd_mode & wd_c)
				     ? " watchdog: no rx, power-cycling\n"
				     : " watchdog: no link, power-cycling\n");
			hs104_write_en(0);
			wd_pending |= wd_c;
			wd_wait = 0;
		}
	}
}

#endif /* POE_CHIP_HS104 */
