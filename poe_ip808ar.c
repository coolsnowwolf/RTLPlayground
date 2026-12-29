/*
 * Driver for the IC+ IP808AR 8-port PoE+ (802.3at) controller.
 * This code is in the Public Domain.
 *
 * No datasheet was available. The registers below and their scaling were found by
 * running the stock firmware of the Mercury SE109P Pro in an emulator, with a model of
 * the controller on its I2C bus, see doc/poe-ip808ar.md. The controller detects,
 * classifies and powers PDs on its own once a port is enabled. The host has to clear
 * latched faults and to keep the sum of all ports within the power budget.
 *
 * Channel n of the controller is front panel port n + 1.
 */

#include <stdint.h>
#include <stdbool.h>
#include "rtl837x_common.h"
#include "rtl837x_sfr.h"
#include "rtl837x_regs.h"
#include "rtl837x_pins.h"
#include "poe.h"
#include "machine.h"

#pragma codeseg BANK5
#pragma constseg BANK5

#ifdef POE_CHIP_IP808AR

extern __xdata uint8_t sfr_data[4];
extern __code const struct machine machine;

// Register 0 selects the page of all other registers
#define PSE_REG_PAGE		0x00
#define PAGE_STATUS		0x04
#define PAGE_PORT		0x44

// PAGE_PORT
#define PSE_REG_MARK		0x06	// reads back PSE_MARK until the controller is reset
#define PSE_MARK		0xa5
#define PSE_REG_POWER_ON	0x82	// bit n: channel n delivers power
#define PSE_REG_EVENT		0x90	// + channel
#define PSE_EVENT_FAULT		0x80	// the channel is off until the event is cleared
#define PSE_EVENT_CLEAR		0xa0
#define PSE_REG_ENABLE		0x98	// + channel, 1 = detect and power PDs

// PAGE_STATUS
#define PSE_REG_IND_CTRL	0x50
#define PSE_IND_READ		0x80
#define PSE_IND_READY		0x01
#define PSE_REG_IND_ADDR	0x51
#define PSE_REG_IND_DATA	0x53
#define PSE_REG_CLASS		0x88	// + channel / 2, a nibble per channel
#define PSE_REG_CURRENT		0xa0	// + channel * 2, 12 bits big endian, 0.25 mA
#define PSE_REG_VOLTAGE		0xe0	// 12 bits big endian, 62.5 mV

#define PSE_READ		0x1
#define PSE_WRITE		0x5

// The stock firmware lights the PoE max LED when less than about 7 W are left
#define MAX_LED_RESERVE		70

// Sequence of the stock firmware, {page, register, value}
static __code const uint8_t pse_init[][3] = {
	{ PAGE_PORT, 0x40, 0x07 },
	{ PAGE_PORT, 0x41, 0xff },
	{ PAGE_PORT, 0x69, 0x00 },
	{ PAGE_PORT, 0x01, 0x42 },
	{ PAGE_PORT, PSE_REG_MARK, PSE_MARK },
	{ PAGE_PORT, 0x10, 0x00 },
	{ PAGE_STATUS, 0x3e, 0xbf },
};

__xdata uint8_t poe_ready, poe_st_valid;
__xdata uint8_t poe_port_num;
__xdata uint8_t poe_st_admin;
__xdata uint8_t poe_st_on;
__xdata uint8_t poe_st_class;
__xdata uint8_t poe_st_volt;
__xdata uint16_t poe_st_ma;

__xdata uint8_t poe_st_prio;
__xdata uint8_t poe_st_shed;

static __xdata uint8_t pse_prio[8];	// POE_PRIO_* of each channel
static __xdata uint8_t pse_shed;	// bit n: channel n was switched off by the budget
static __xdata uint8_t pse_admin;	// bit n: channel n is administratively enabled
static __xdata uint8_t pse_on;		// bit n: channel n delivers power
static __xdata uint8_t pse_leds;	// PoE LEDs that are lit
static __xdata uint8_t pse_max_led;
static __xdata uint8_t pse_buf[8];
static __xdata uint8_t pse_reg;
static __xdata uint8_t pse_op;
static __xdata uint8_t pse_len;
static __xdata uint8_t pse_val;
static __xdata uint8_t pse_ch;
static __xdata uint8_t pse_mask;
static __xdata uint8_t pse_i;
static __xdata uint16_t pse_wait;
static __xdata uint16_t pse_volt;	// 0.1 V
static __xdata uint16_t pse_total;

/*
 * One I2C transaction with the controller: pse_len bytes starting at register pse_reg,
 * a write takes the first four from pse_buf, a read puts up to 8 there.
 * Returns false if the controller does not answer.
 * The internal RAM is full, so everything is passed in xdata instead of as arguments.
 */
static bool pse_xfer(void)
{
	// Bus speed the stock firmware selects for this controller only
	REG_SET(RTL837X_REG_I2C_CTRL2, 1);

	if (pse_op == PSE_WRITE)
		REG_WRITE(RTL837X_REG_I2C_OUT, pse_buf[3], pse_buf[2], pse_buf[1], pse_buf[0]);
	REG_WRITE(RTL837X_REG_I2C_IN, 0, 0, 0, pse_reg);
	REG_WRITE(RTL837X_REG_I2C_CTRL, 0x00,
		  0x1 << (I2C_MEM_ADDR_WIDTH - 16) | (pse_len - 1),
		  (machine.poe.addr0 >> 5) | machine.poe.i2c,
		  ((machine.poe.addr0 << 3) & 0xff) | pse_op);

	pse_wait = 0;
	do {
		reg_read_m(RTL837X_REG_I2C_CTRL);
	} while ((sfr_data[3] & 0x1) && ++pse_wait);
	pse_val = sfr_data[3];

	if (pse_op == PSE_READ) {
		for (pse_i = 0; pse_i < pse_len; pse_i++) {
			if (!(pse_i & 0x3))
				reg_read_m(RTL837X_REG_I2C_OUT + pse_i);
			pse_buf[pse_i] = sfr_data[3 - (pse_i & 0x3)];
		}
	}

	REG_SET(RTL837X_REG_I2C_CTRL2, 0);
	return !(pse_val & 0x3);
}

/* Write a single register of the page selected last */
#define pse_write(reg, val) \
	(pse_reg = (reg), pse_buf[0] = (val), pse_len = 1, pse_op = PSE_WRITE, pse_xfer())

/* Read len registers of the page selected last into pse_buf */
#define pse_read(reg, len) \
	(pse_reg = (reg), pse_len = (len), pse_op = PSE_READ, pse_xfer())

#define pse_page(page) pse_write(PSE_REG_PAGE, page)

/* Total voltage into pse_volt, needs PAGE_STATUS */
static bool pse_read_volt(void)
{
	if (!pse_read(PSE_REG_VOLTAGE, 2))
		return false;
	pse_volt = ((uint16_t)(pse_buf[0] & 0x0f) << 8) | pse_buf[1];
	pse_volt = pse_volt * 5 >> 3;
	return true;
}

/* Current of channel pse_ch into poe_st_ma, needs PAGE_STATUS */
static bool pse_read_current(void)
{
	if (!pse_read(PSE_REG_CURRENT + (pse_ch << 1), 2))
		return false;
	poe_st_ma = (((uint16_t)(pse_buf[0] & 0x0f) << 8) | pse_buf[1]) >> 2;
	return true;
}

/* Switch channel pse_ch as pse_admin says, needs PAGE_PORT */
static bool pse_apply_enable(void)
{
	return pse_write(PSE_REG_ENABLE + pse_ch, (pse_admin >> pse_ch) & 1);
}

static bool pse_configure(void)
{
	for (pse_ch = 0; pse_ch < sizeof(pse_init) / sizeof(pse_init[0]); pse_ch++) {
		if (!pse_page(pse_init[pse_ch][0]) ||
		    !pse_write(pse_init[pse_ch][1], pse_init[pse_ch][2]))
			return false;
	}
	// Still PAGE_STATUS
	if (!pse_read(0xe3, 1) || !pse_write(0xe3, pse_buf[0] | 0x20) ||
	    !pse_write(0xe4, 0x10) || !pse_write(0x25, 0xff) || !pse_page(PAGE_PORT))
		return false;

	for (pse_ch = 0; pse_ch < machine.poe.n_ports; pse_ch++) {
		if (!pse_apply_enable())
			return false;
	}
	return true;
}

void poe_bringup(void) __banked
{
	poe_ready = 0;
	pse_admin = 0xff;
	pse_shed = 0;
	for (pse_ch = 0; pse_ch < sizeof(pse_prio); pse_ch++)
		pse_prio[pse_ch] = POE_PRIO_LOW;
	pse_leds = 0;
	pse_max_led = 0;

	gpio_output_setup(machine.poe.pin_hold, 1);
	delay(20);
	gpio_output(machine.poe.pin_hold, 0);

	// 20 pulses of about 1 ms, ending high
	gpio_output_setup(machine.poe.pin_pulse, 1);
	for (pse_ch = 0; pse_ch < 39; pse_ch++) {
		for (pse_wait = 0; pse_wait < 500; pse_wait++)
			reg_read_m(RTL837X_REG_GPIO_32_63_INPUT);
		gpio_output(machine.poe.pin_pulse, pse_ch & 1);
	}
	gpio_output(machine.poe.pin_pulse, 1);
	delay(40);

	print_string("PoE: IP808AR ");
	if (!pse_page(PAGE_STATUS)) {
		print_string("does not answer\n");
		return;
	}
	// Indirect register 0x21, the stock firmware reads it first as well
	if (pse_write(PSE_REG_IND_ADDR, 0x21) && pse_write(PSE_REG_IND_CTRL, PSE_IND_READ)) {
		for (pse_ch = 0; pse_ch < 100; pse_ch++) {
			if (pse_read(PSE_REG_IND_CTRL, 1) && (pse_buf[0] & PSE_IND_READY))
				break;
		}
		if (pse_ch < 100 && pse_read(PSE_REG_IND_DATA, 1)) {
			print_string("revision ");
			print_byte(pse_buf[0]);
			write_char(' ');
		}
	}
	if (!pse_configure()) {
		print_string("setup failed\n");
		return;
	}
	poe_ready = 1;
	print_string("ready\n");
}

uint8_t poe_port_set(uint8_t port_num, __xdata uint8_t port_on) __banked
{
	pse_ch = port_num;
	pse_mask = 1 << port_num;
	pse_shed &= ~pse_mask;
	if (port_on)
		pse_admin |= pse_mask;
	else
		pse_admin &= ~pse_mask;
	if (!pse_page(PAGE_PORT) || !pse_apply_enable() || !pse_read(PSE_REG_ENABLE + pse_ch, 1))
		return 0;
	return (pse_buf[0] & 1) == port_on;
}

void poe_priority_set(uint8_t port_num, __xdata uint8_t prio) __banked
{
	pse_prio[port_num] = prio;
}

void poe_get_port(void) __banked
{
	poe_st_valid = 0;
	if (!poe_ready)
		return;
	pse_ch = poe_port_num;
	poe_st_prio = pse_prio[pse_ch];
	poe_st_shed = (pse_shed >> pse_ch) & 1;

	if (!pse_page(PAGE_PORT) || !pse_read(PSE_REG_POWER_ON, 1))
		return;
	poe_st_on = (pse_buf[0] >> pse_ch) & 1;
	poe_st_admin = (pse_admin >> pse_ch) & 1;
	poe_st_class = 0xff;
	poe_st_volt = 0;
	poe_st_ma = 0;

	if (poe_st_on) {
		if (!pse_page(PAGE_STATUS) || !pse_read_volt() || !pse_read_current())
			return;
		poe_st_volt = pse_volt / 10;
		if (!pse_read(PSE_REG_CLASS + (pse_ch >> 1), 1))
			return;
		poe_st_class = pse_buf[0];
		if (pse_ch & 1)
			poe_st_class >>= 4;
		poe_st_class &= 0x07;
	}
	poe_st_valid = 1;
}

void poe_poll(void) __banked
{
	if (!poe_ready)
		return;

	if (!pse_page(PAGE_PORT) || !pse_read(PSE_REG_MARK, 1))
		return;
	if (pse_buf[0] != PSE_MARK) {
		print_string("PoE: controller was reset, configuring it again\n");
		pse_configure();
		return;
	}

	// A faulted channel stays off until its event is cleared and it is enabled again
	for (pse_ch = 0; pse_ch < machine.poe.n_ports; pse_ch++) {
		if (!pse_read(PSE_REG_EVENT + pse_ch, 1))
			return;
		if (!(pse_buf[0] & PSE_EVENT_FAULT))
			continue;
		pse_write(PSE_REG_ENABLE + pse_ch, 0);
		pse_write(PSE_REG_EVENT + pse_ch, PSE_EVENT_CLEAR);
		pse_apply_enable();
	}

	if (!pse_read(PSE_REG_POWER_ON, 1))
		return;
	pse_on = pse_buf[0];

	// Sum of the port currents, at most 8 * 1023 mA
	if (!pse_page(PAGE_STATUS) || !pse_read_volt())
		return;
	pse_total = 0;
	pse_mask = 1;
	for (pse_ch = 0; pse_ch < machine.poe.n_ports; pse_ch++) {
		if (pse_on & pse_mask) {
			if (!pse_read_current())
				return;
			pse_total += poe_st_ma;
		}
		pse_mask <<= 1;
	}
	// mA * 0.1 V -> 0.1 W
	pse_total = (uint16_t)((uint32_t)pse_total * pse_volt / 1000);

	// Over budget: switch off the port in use with the lowest priority, the highest
	// one of several. It stays off until it is enabled again with `poe port <n> on`.
	if (pse_total > machine.poe.budget) {
		pse_i = 0xff;
		pse_mask = 1;
		for (pse_ch = 0; pse_ch < machine.poe.n_ports; pse_ch++) {
			if ((pse_on & pse_mask) &&
			    (pse_i == 0xff || pse_prio[pse_ch] >= pse_prio[pse_i]))
				pse_i = pse_ch;
			pse_mask <<= 1;
		}
		pse_ch = pse_i;
		pse_mask = 1 << pse_ch;
		pse_admin &= ~pse_mask;
		pse_shed |= pse_mask;
		if (pse_page(PAGE_PORT))
			pse_apply_enable();
		print_string("PoE: power budget exceeded, port off: ");
		write_char('1' + pse_ch);
		write_char('\n');
	}

	pse_val = pse_total + MAX_LED_RESERVE > machine.poe.budget;
	if (pse_val != pse_max_led) {
		pse_max_led = pse_val;
		gpio_output(machine.poe.pin_max_led, pse_max_led);
	}

	pse_mask = 1;
	for (pse_ch = 0; pse_ch < machine.poe.n_ports; pse_ch++) {
		if ((pse_on ^ pse_leds) & pse_mask)
			gpio_output(machine.poe.pin_led + pse_ch, (pse_on & pse_mask) != 0);
		pse_mask <<= 1;
	}
	pse_leds = pse_on;
}

#endif // POE_CHIP_IP808AR
