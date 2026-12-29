#define MACHINE_CHIPSET RTL8373
#include "machine_defs.h"

/*
 * Mercury SE109P Pro: RTL8373N + RTL8224N, 8x 2.5G RJ45 with PoE + 1x SFP+.
 *
 * All values come from the stock firmware, run in an 8051 emulator that records
 * its register, SerDes, MDIO and I2C accesses. See doc/devices/2088501109.md.
 */
__code const struct machine machine = {
	MACHINE_COMMON_SETTING,
	.mac_flash_offset = 0x1FC000,
#ifdef POE_CHIP_IP808AR
	.poe = { .addr0 = 0x74, .n_ports = 8,
		 .i2c = I2CBUS( GPIO49_I2C_SDA1, GPIO48_I2C_SCL1 ),
		 .pin_hold = GPIO38, .pin_pulse = GPIO30_ACL_BIT3_EN,
		 .pin_led = GPIO_EXP(0), .pin_max_led = GPIO_EXP(12),
		 .budget = 1160 },
#endif
	// The stock firmware never writes 0xa90, neither in the SoC nor in the RTL8224
	.mdi_cfg = MDI_KEEP_RESET,
	// nor does it swap a SerDes RX pair in the SoC (06.02, 00.00) or in the RTL8224
	.sds_keep_rx_polarity = 1,
	.log_to_phys_port = {1, 2, 3, 4, 5, 6, 7, 8, 9},
	// P0.0-P0.7 PoE LEDs, P1.4 PoE max LED, P1.1 reset button, P1.7 reset of the
	// PoE helper MCU (active low). P1.0 and P1.6 are inputs of unknown purpose,
	// P1.2, P1.3 and P1.5 outputs of unknown purpose, all as in the stock firmware.
	.gpio_exp = { .addr = 0x20, .i2c = I2CBUS( GPIO41_I2C_SDA3_MDIO1, GPIO40_I2C_SCL3_MDC1 ),
		      .out = { 0x00, 0xe1 }, .dir = { 0x00, 0x43 } },
	// Ports 1-4
	.sds_settings[0] = EPHY_RTL8224(GPIO36_PWM_OUT),
	// SFP+ cage, port 9
	.sds_settings[1].usage = SDS_SFP,
	.sds_settings[1].sds_settings_t.sfp.pin_detect = GPIO37,
	.sds_settings[1].sds_settings_t.sfp.pin_los = GPIO_NA,
	.sds_settings[1].sds_settings_t.sfp.pin_tx_disable = GPIO_NA,
	.sds_settings[1].sds_settings_t.sfp.i2c = I2CBUS( GPIO47_I2C_SDA0, GPIO46_I2C_SCL0 ),
	.reset_pin = GPIO_EXP(9),
	.high_leds = { .mux = LED_28_SYS | LED_29, .enable = LED_27 | LED_28_SYS },
	.port_led_set = { 0, 0, 0, 0, 0, 0, 0, 0, 1 },
	.led_sets = {
		{   /* RJ45 */
			LEDS_2G5 | LEDS_LINK | LEDS_ACT,
			LEDS_1G | LEDS_100M | LEDS_10M | LEDS_LINK | LEDS_ACT,
			0,
			0,
		}, { /* SFP+ */
			LEDS_10G | LEDS_LINK | LEDS_ACT,
			LEDS_2G5 | LEDS_1G | LEDS_100M | LEDS_10M | LEDS_LINK | LEDS_ACT,
			0,
			0,
		}},
	.led_mux_custom = 1,
	// logical port * 4 + LED, 0x3f = pad not used
	.led_mux = { 0x00, 0x01, 0x04, 0x05, 0x08, 0x09, 0x0c, 0x3f,
		     0x0d, 0x10, 0x11, 0x3f, 0x14, 0x3f, 0x3f, 0x15,
		     0x3f, 0x3f, 0x18, 0x3f, 0x3f, 0x19, 0x3f, 0x3f,
		     0x1c, 0x1d, 0x20, 0x21 },
};

MACHINE_CUSTOM_INIT(
	// GPIO39 resets the whole board when low. Drive it high like the stock firmware.
	reg_bit_set(RTL837X_REG_GPIO_32_63_OUTPUT, 7);
	reg_bit_set(RTL837X_REG_GPIO_32_63_DIRECTION, 7);

	// Active level of the LED pads in use: 0-3, 26 and 27 high, the others low
	reg_read_m(RTL837X_REG_LED_GLB_ACTIVE);
	sfr_mask_data(0, 0x7f, 0x0f);
	sfr_mask_data(1, 0x97, 0x00);
	sfr_mask_data(2, 0x24, 0x00);
	sfr_mask_data(3, 0x0f, 0x0c);
	reg_write_m(RTL837X_REG_LED_GLB_ACTIVE);

	// Pads 0-7 may be gated off after reset, open every pad that drives a LED
	reg_read_m(RTL837X_REG_LED_GLB_IO_EN);
	sfr_mask_data(0, 0x7f, 0x7f);
	sfr_mask_data(1, 0x97, 0x97);
	sfr_mask_data(2, 0x24, 0x24);
	sfr_mask_data(3, 0x0f, 0x0f);
	reg_write_m(RTL837X_REG_LED_GLB_IO_EN);
)
