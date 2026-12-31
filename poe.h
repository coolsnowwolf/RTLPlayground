#ifndef _POE_H_
#define _POE_H_

/*
 * Generic, chip-agnostic PoE interface.
 *
 * A per-chip driver implements these operations (e.g. poe_rtl8238b.c, selected by the machine's
 * POE_CHIP_* macro - see machine.h). The console (`poe ...`), the /poe.json endpoint and the boot
 * bring-up call ONLY this interface and never touch the controller themselves. HOW a port is
 * enabled or telemetry obtained - direct register I/O, a host-command MCU, ... - is entirely the
 * driver's business and does not leak out here. Small scalar parameters pass as function
 * arguments; multi-field status is returned in xdata globals (never function locals) to keep
 * the 8051 overlay segment small.
 */

/* Bring PoE up: the driver does whatever its chip needs (e.g. upload firmware + enable ports).
 * Run at boot (post-PHY) and on `poe load`; afterwards the controller powers detected PDs. */
void poe_bringup(void) __banked;

/* Enable/disable PoE on a single port (`poe port <n> <on|off>`). port_num is 0-based;
 * port_on: 1 = enable, 0 = disable. */
uint8_t poe_port_set(uint8_t port_num, __xdata uint8_t port_on) __banked;

/*
 * Normalized per-port status. The driver decodes its (chip-specific) hardware into these
 * chip-agnostic fields, so the consumers - /poe.json and the web UI - present PoE status with no
 * knowledge of the controller at all. Set poe_port_num (0-based), call poe_get_port(), read back:
 */
extern __xdata uint8_t poe_port_num;	// poe_get_port() input: port 0-based
extern __xdata uint8_t  poe_st_admin;	// 1 = administratively enabled
extern __xdata uint8_t  poe_st_on;	// 1 = actually delivering power to a PD
extern __xdata uint8_t  poe_st_class;	// PD class 0..8 (0xff = none / unknown)
extern __xdata uint8_t  poe_st_volt;	// port voltage, volts
extern __xdata uint16_t poe_st_ma;	// port current, mA
extern __xdata uint8_t poe_ready, poe_st_valid;
void poe_get_port(void) __banked;

/* Priority of a port, `poe priority <n> <high|medium|low>`: when all ports together exceed the
 * power budget, ports with a higher value are switched off first (POE_CHIP_IP808AR). */
#define POE_PRIO_HIGH	0
#define POE_PRIO_MEDIUM	1
#define POE_PRIO_LOW	2
void poe_priority_set(uint8_t port_num, __xdata uint8_t prio) __banked;
extern __xdata uint8_t poe_st_prio;	// POE_PRIO_*
extern __xdata uint8_t poe_st_shed;	// 1 = switched off because of the power budget

/* Once-a-second housekeeping: faults, power budget, PoE LEDs, and watchdog. */
void poe_poll(void) __banked;
void send_poe(void);

#ifdef POE_CHIP_HS104
/* Per-port HS104 protocol modes (HS104_REG_PROTOCOL 0x19 2-bit encoding). */
enum {
	POE_PROTO_BT    = 0,	// 802.3bt (60 W)
	POE_PROTO_HIPOE = 1,	// HiPoE (90 W)
	POE_PROTO_AT    = 2,	// 802.3at (30 W)
	POE_PROTO_AF    = 3,	// 802.3af (15.4 W)
};

/* Per-port PoE watchdog modes. */
enum {
	POE_WD_LINK = 0,	// power-cycle when powered and Ethernet link is down
	POE_WD_RX   = 1,	// power-cycle when powered and no RX frames arrive
};

#define POE_WD_MAX_MIN	40

uint8_t poe_port_reset(uint8_t port_num) __banked;
uint8_t poe_proto_set(uint8_t port_num, __xdata uint8_t proto) __banked;
void poe_wd_set(uint8_t port_num, __xdata uint8_t minutes, __xdata uint8_t mode) __banked;

extern __xdata uint8_t poe_st_proto;	// 0..3 or 0xff if unavailable
extern __xdata uint8_t poe_wd_min[8];	// watchdog timeout in minutes (0 = off)
extern __xdata uint8_t poe_wd_mode;	// bitmask: 0 = link, 1 = rx
#endif

#endif
