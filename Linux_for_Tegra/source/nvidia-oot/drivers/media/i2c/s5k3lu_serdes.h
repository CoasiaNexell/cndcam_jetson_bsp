/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * s5k3lu_serdes.h - GMSL2 bring-up for 3LU: MAX9296A + one MAX96717 per
 * camera (links A/B), RAW10 on DES Port A 4-lane; dual = aggregator, split by
 * VC.
 */

#ifndef __S5K3LU_SERDES_H__
#define __S5K3LU_SERDES_H__

#include <linux/i2c.h>
#include <linux/delay.h>
#include <linux/types.h>
#include <linux/string.h>

/*
 * Camera board revision: S5K3LU_BOARD_ES or S5K3LU_BOARD_CS, set by the
 * Makefile from BOARD=ES|CS (none set means ES). It must match the BOARD the
 * s5k3lusx-gmsl overlay is built with.
 *   ES: deserializer at its strap address 0x48; link A is node A.
 *   CS: deserializer moved to 0x4A; the link with the board EEPROM is node A.
 */
#if defined(S5K3LU_BOARD_ES) && defined(S5K3LU_BOARD_CS)
#error "set only one of S5K3LU_BOARD_ES / S5K3LU_BOARD_CS"
#elif !defined(S5K3LU_BOARD_ES) && !defined(S5K3LU_BOARD_CS)
#define S5K3LU_BOARD_ES
#endif

/*
 * Table of u16 4-tuples { dev, addr, val, flag }: dev = 7-bit ser/des address
 * or I2C_DELAY (val = ms); flag I2C_WR writes, I2C_SKIP skips.
 */
#define I2C_WR		0x0001
#define I2C_SKIP	0xFFFF
#define I2C_DELAY	0xFFFE

#ifdef S5K3LU_BOARD_CS
#define des		0x4A
#else
#define des		0x48
#endif
#define ser		0x40
#define SER_LINK_A	0x41
#define SER_LINK_B	0x42
#define a1		1
#define b1		1

#define S5K3LU_DT	0x2B

#define S5K3LU_RX_RATE	0x02

#define S5K3LU_CSI_TX_RATE	0x34

#define S5K3LU_STR_ID_A	0x03

/*
 * EEPROM switch. 1 = SER A-pair translates the 24AA128 alias and MFP0 is
 * parked (S5K3LU_SER_LINK_EEPROM); 0 = legacy link sequence, no EEPROM client.
 */
#define S5K3LU_EEPROM_ENABLE	1

#define S5K3LU_SER_REFGEN_ADDR	0x03F0
#define S5K3LU_SER_REFGEN_19M2	0x41
#define S5K3LU_SER_REFGEN_24M	0x59

#ifdef S5K3LU_MCLK_SER_REFGEN
#define S5K3LU_SER_REFGEN	S5K3LU_MCLK_SER_REFGEN
#else
#define S5K3LU_SER_REFGEN	S5K3LU_SER_REFGEN_19M2
#endif
#define S5K3LU_SER_RCLKSEL_ADDR	0x0003
#define S5K3LU_SER_RCLKSEL_PLL	0x03
#define S5K3LU_SER_RCLKEN_ADDR	0x0006
#define S5K3LU_SER_RCLKEN_ON	0xB0

#define S5K3LU_SER_BPP10DBL_ADDR	0x0313
#define S5K3LU_SER_BPP10DBL_VAL		0x04
#define S5K3LU_SER_SOFTBPP_ADDR		0x031E
#define S5K3LU_SER_SOFTBPP_VAL		0x34
#define S5K3LU_DSER_ALTMEM_X_ADDR	0x0433
#define S5K3LU_DSER_ALTMEM_Y_ADDR	0x0473
#define S5K3LU_DSER_ALTMEM_Z_ADDR	0x04B3
#define S5K3LU_DSER_ALTMEM_U_ADDR	0x04F3
#define S5K3LU_DSER_ALTMEM10		0x04

#define S5K3LU_SER_MIPI_RX0_ADDR	0x0330
#define S5K3LU_SER_MIPI_NONCONTCLK	0x40

#define S5K3LU_EEPROM_PHYS	0x50
#define S5K3LU_EEPROM_A_ADDR	0x54
#define S5K3LU_EEPROM_B_ADDR	0x55

#define S5K3LU_MEEPROM_A_ADDR	0x51
#define S5K3LU_MEEPROM_B_ADDR	0x52

/*
 * SER MST_BT (0x0041): module-side I2C rate, shared by sensor and EEPROM.
 * Sensor runs 980 kHz; the 24AA128 at 1.8 V is 100 kHz max, so drop to 99.2.
 */
enum s5k3lu_bitrate {
	S5K3LU_BR_99K	= 0x26,
	S5K3LU_BR_397K	= 0x56,
	S5K3LU_BR_980K	= 0x76,
};

#define S5K3LU_SER_MST_BT_ADDR	0x0041

#define S5K3LU_SER_WP_ADDR	0x02BE
#define S5K3LU_WP_RELEASE	0x80
#define S5K3LU_WP_PROTECT	0x90
#define S5K3LU_WP_HIZ		0x81

#ifdef S5K3LU_BOARD_CS
/*
 * MAX9296A: straps to 0x48; the driver moves it to 0x4A right after RESET_ALL
 * and uses only that. RESET_ALL puts it back to 0x48.
 */
#define S5K3LU_DSER_STRAP_ADDR	0x48
#define S5K3LU_DSER_ADDR	0x4A
#define S5K3LU_DSER_DEV_ID	0x94
#else
#define S5K3LU_DSER_ADDR	0x48
#endif
#define S5K3LU_SER_POR_ADDR	0x40
#define S5K3LU_SER_ADDR	0x41
#define S5K3LU_SER_B_ADDR	0x42
#define S5K3LU_SENSOR_ADDR	0x10
#define S5K3LU_SENSOR_B_ADDR	0x12

#define S5K3LU_DSER_CSI_REG	0x0313
#define S5K3LU_DSER_CSI_ON	((0x0A << 3) | 0x02)
#define S5K3LU_DSER_CSI_OFF	0x00

#define S5K3LU_DSER_POC_ADDR	0x02BC
#define S5K3LU_POC_ON		0x80
#define S5K3LU_POC_OFF		0x90

/* Frozen to a literal: a1/b1 are #undef'd after the table (-Werror=undef). */
#if a1 && b1
#define S5K3LU_DUAL	1
#else
#define S5K3LU_DUAL	0
#endif

#define S5K3LU_SER_PIO_SLEW1_ADDR	0x0570
#define S5K3LU_SER_MCLK_SLEW_FAST	0x2C

/*
 * Per-link sensor clock + reset. Apply only once the link stays open for
 * good: a link that closes kills its sensor. In dual, run after aggregator.
 * The trailing 0x02BE pulse leaves EEPROM WP asserted.
 */
#define S5K3LU_SER_CLOCK_RESET(link)					\
	link, S5K3LU_SER_PIO_SLEW1_ADDR, S5K3LU_SER_MCLK_SLEW_FAST, I2C_WR,	\
	link, S5K3LU_SER_REFGEN_ADDR, S5K3LU_SER_REFGEN, I2C_WR,	\
	link, S5K3LU_SER_RCLKSEL_ADDR, S5K3LU_SER_RCLKSEL_PLL, I2C_WR,	\
	link, S5K3LU_SER_RCLKEN_ADDR, S5K3LU_SER_RCLKEN_ON, I2C_WR,	\
	link, S5K3LU_SER_MIPI_RX0_ADDR, S5K3LU_SER_MIPI_NONCONTCLK, I2C_WR,	\
	link, S5K3LU_SER_BPP10DBL_ADDR, S5K3LU_SER_BPP10DBL_VAL, I2C_WR,	\
	link, S5K3LU_SER_SOFTBPP_ADDR, S5K3LU_SER_SOFTBPP_VAL, I2C_WR,	\
	I2C_DELAY, 0, 10, 0,						\
	link, 0x02BE, 0x80, I2C_WR,					\
	I2C_DELAY, 0, 10, 0,						\
	link, 0x02BE, 0x90, I2C_WR,					\
	I2C_DELAY, 0, 30, 0,

/*
 * Variant A (S5K3LU_EEPROM_ENABLE = 0): move SER from -> link, A-pair 0x40 ->
 * link (unused), B-pair sensor host -> 0x10, fast-mode plus, MST_BT 980k.
 * from is 0x40 (power-on) in the table, the current address when re-roling.
 */
#define S5K3LU_SER_LINK_BASE(from, link, host)				\
	from, 0x0000, (link) << 1, I2C_WR,				\
	I2C_DELAY, 0, 203, 0,						\
	link, 0x0042, S5K3LU_SER_POR_ADDR << 1, I2C_WR,			\
	link, 0x0043, (link) << 1, I2C_WR,				\
	link, 0x0044, (host) << 1, I2C_WR,				\
	link, 0x0045, S5K3LU_SENSOR_ADDR << 1, I2C_WR,		\
	link, 0x0040, 0x06, I2C_WR,					\
	link, 0x0041, S5K3LU_BR_980K, I2C_WR,				\

/*
 * Variant B (compiled): as A, but the A-pair maps the EEPROM alias -> 0x50 and
 * MFP0 is parked HiZ. Remap must happen while only this link is open.
 */
#define S5K3LU_SER_LINK_EEPROM(from, link, host, eeprom)		\
	from, 0x0000, (link) << 1, I2C_WR,				\
	I2C_DELAY, 0, 203, 0,						\
	link, 0x0042, (eeprom) << 1, I2C_WR,				\
	link, 0x0043, S5K3LU_EEPROM_PHYS << 1, I2C_WR,			\
	link, 0x0044, (host) << 1, I2C_WR,				\
	link, 0x0045, S5K3LU_SENSOR_ADDR << 1, I2C_WR,		\
	link, 0x0040, 0x06, I2C_WR,					\
	link, S5K3LU_SER_MST_BT_ADDR, S5K3LU_BR_980K, I2C_WR,		\
	I2C_DELAY, 0, 10, 0,						\
	link, S5K3LU_SER_WP_ADDR, S5K3LU_WP_HIZ, I2C_WR,		\
	I2C_DELAY, 0, 30, 0,

/* Call sites always pass the EEPROM alias; unused when the feature is off. */
#if S5K3LU_EEPROM_ENABLE
#define S5K3LU_SER_LINK(from, link, host, eeprom)			\
	S5K3LU_SER_LINK_EEPROM(from, link, host, eeprom)
#else
#define S5K3LU_SER_LINK(from, link, host, eeprom)			\
	S5K3LU_SER_LINK_BASE(from, link, host)
#endif

/*
 * Node A's stream and GMSL2 source IDs (dual only), for whichever serializer
 * holds node A's addresses. Write while only its link is open.
 */
#define S5K3LU_SER_ROLE_A(link)						\
	link, 0x005B, S5K3LU_STR_ID_A, I2C_WR,				\
	link, 0x007B, 0x06, I2C_WR,		\
	link, 0x0083, 0x06, I2C_WR,		\
	link, 0x008B, 0x06, I2C_WR,		\
	link, 0x0093, 0x06, I2C_WR,		\
	link, 0x00A3, 0x06, I2C_WR,		\
	link, 0x00AB, 0x06, I2C_WR,

static const u16 s5k3lu_serdes_regs[] = {
#ifdef S5K3LU_BOARD_CS
	/* RESET_ALL and the move to 0x4A: s5k3lu_serdes_des_claim(). */
#else
	des, 0x0010, 0x80, I2C_WR,
	I2C_DELAY, 0, 203, 0,
#endif
	des, 0x0076, 0x12, I2C_WR,
	des, 0x0313, 0x00, I2C_WR,
	des, 0x0005, 0x80, I2C_WR,
	des, S5K3LU_DSER_POC_ADDR, S5K3LU_POC_OFF, I2C_WR,
	I2C_DELAY, 0, 203, 0,
	des, S5K3LU_DSER_POC_ADDR, S5K3LU_POC_ON, I2C_WR,
	des, 0x02BD, 0x84, I2C_WR,
	des, 0x0001, S5K3LU_RX_RATE, I2C_WR,
	des, 0x0011, (((a1) && (b1)) ? 0x1F : 0x0F), I2C_WR,

	des, 0x044A, 0xC0, I2C_WR,
	des, 0x048A, 0xC0, I2C_WR,
	des, 0x0443, 0x80, I2C_WR,
	des, S5K3LU_DSER_ALTMEM_X_ADDR, S5K3LU_DSER_ALTMEM10, I2C_WR,
	des, S5K3LU_DSER_ALTMEM_Y_ADDR, S5K3LU_DSER_ALTMEM10, I2C_WR,
	des, S5K3LU_DSER_ALTMEM_Z_ADDR, S5K3LU_DSER_ALTMEM10, I2C_WR,
	des, S5K3LU_DSER_ALTMEM_U_ADDR, S5K3LU_DSER_ALTMEM10, I2C_WR,
	des, 0x031D, S5K3LU_CSI_TX_RATE, I2C_WR,
	des, 0x0320, S5K3LU_CSI_TX_RATE, I2C_WR,
	I2C_DELAY, 0, 255, 0,
	I2C_DELAY, 0, 255, 0,

	des, 0x044B, 0x07, I2C_WR,
	des, 0x048B, 0x07, I2C_WR,
	des, 0x046D, 0x15, I2C_WR,
	des, 0x04AD, 0x15, I2C_WR,

	des, 0x044D, S5K3LU_DT, I2C_WR,
	des, 0x044E, S5K3LU_DT, I2C_WR,
	des, 0x044F, 0x00, I2C_WR,
	des, 0x0450, 0x00, I2C_WR,
	des, 0x0451, 0x01, I2C_WR,
	des, 0x0452, 0x01, I2C_WR,

	des, 0x048D, S5K3LU_DT, I2C_WR,
	des, 0x048E, (((a1) && (b1)) ? (0x40 | S5K3LU_DT) : S5K3LU_DT), I2C_WR,
	des, 0x048F, 0x00, I2C_WR,
	des, 0x0490, (((a1) && (b1)) ? 0x40 : 0x00), I2C_WR,
	des, 0x0491, 0x01, I2C_WR,
	des, 0x0492, (((a1) && (b1)) ? 0x41 : 0x01), I2C_WR,

#if a1 && b1
	des, 0x04CA, 0xC0, I2C_WR,
	des, 0x04CB, 0x07, I2C_WR,
	des, 0x04ED, 0x15, I2C_WR,
	des, 0x04CD, S5K3LU_DT, I2C_WR,
	des, 0x04CE, S5K3LU_DT, I2C_WR,
	des, 0x04CF, 0x00, I2C_WR,
	des, 0x04D0, 0x00, I2C_WR,
	des, 0x04D1, 0x01, I2C_WR,
	des, 0x04D2, 0x01, I2C_WR,
#endif	/* a1 && b1 */

#if a1 && !b1
	des, 0x0010, 0x21, I2C_WR,
	I2C_DELAY, 0, 203, 0,
	S5K3LU_SER_LINK(ser, SER_LINK_A, 0x11, S5K3LU_EEPROM_A_ADDR)
	S5K3LU_SER_CLOCK_RESET(SER_LINK_A)
#endif	/* a1 && !b1 */

#if b1 && !a1
	des, 0x0010, 0x22, I2C_WR,
	I2C_DELAY, 0, 203, 0,
	S5K3LU_SER_LINK(ser, SER_LINK_A, 0x11, S5K3LU_EEPROM_A_ADDR)
	S5K3LU_SER_CLOCK_RESET(SER_LINK_A)
#endif	/* b1 && !a1 */

#if a1 && b1 && defined(S5K3LU_BOARD_ES)
	/* Dual: link A is node A, link B node B. */
	des, 0x0010, 0x21, I2C_WR,
	I2C_DELAY, 0, 203, 0,
	S5K3LU_SER_LINK(ser, SER_LINK_A, 0x11, S5K3LU_EEPROM_A_ADDR)
	S5K3LU_SER_ROLE_A(SER_LINK_A)
	des, 0x0010, 0x22, I2C_WR,
	I2C_DELAY, 0, 203, 0,
	S5K3LU_SER_LINK(ser, SER_LINK_B, 0x12, S5K3LU_EEPROM_B_ADDR)
#endif

	/* CS dual: the serializers are set up by s5k3lu_serdes_dual_links(). */
};

/* After the serializers: aggregator (dual), sensor clocks, CSI-2 on. */
static const u16 s5k3lu_serdes_tail_regs[] = {
#if a1 && b1
	des, 0x0010, 0x23, I2C_WR,
	I2C_DELAY, 0, 203, 0,

	S5K3LU_SER_CLOCK_RESET(SER_LINK_A)
	S5K3LU_SER_CLOCK_RESET(SER_LINK_B)
#endif

	des, 0x0002, 0xF3, I2C_WR,
	des, S5K3LU_DSER_CSI_REG, S5K3LU_DSER_CSI_ON, I2C_WR,
	I2C_DELAY, 0, 203, 0,
};

#undef des
#undef ser
#undef SER_LINK_A
#undef SER_LINK_B
#undef a1
#undef b1

/* ---- raw 16-bit-addr / 8-bit-val I2C over the sensor's adapter ----------- */

static inline int s5k3lu_serdes_raw_write(struct i2c_adapter *adap,
					    u8 dev, u16 addr, u8 val)
{
	u8 buf[3] = { addr >> 8, addr & 0xFF, val };
	struct i2c_msg msg = { .addr = dev, .flags = 0, .len = 3, .buf = buf };

	return (i2c_transfer(adap, &msg, 1) == 1) ? 0 : -EIO;
}

static inline int s5k3lu_serdes_raw_read(struct i2c_adapter *adap,
					   u8 dev, u16 addr, u8 *val)
{
	u8 abuf[2] = { addr >> 8, addr & 0xFF };
	struct i2c_msg msg[2] = {
		{ .addr = dev, .flags = 0,        .len = 2, .buf = abuf },
		{ .addr = dev, .flags = I2C_M_RD, .len = 1, .buf = val  },
	};

	return (i2c_transfer(adap, msg, 2) == 2) ? 0 : -EIO;
}

/* ---- table applier ------------------------------------------------------- */

static inline int s5k3lu_serdes_apply(struct i2c_adapter *adap,
					const u16 *tbl, size_t n_u16)
{
	size_t i;
	int ret;

	for (i = 0; i + 4 <= n_u16; i += 4) {
		u16 dev = tbl[i], addr = tbl[i + 1], val = tbl[i + 2];
		u16 flag = tbl[i + 3];

		if (flag == I2C_SKIP)
			continue;
		if (dev == I2C_DELAY) {
			msleep(val);
			continue;
		}

		ret = s5k3lu_serdes_raw_write(adap, (u8)dev, addr, (u8)val);
		if (ret) {
			pr_err("s5k3lu serdes: write dev 0x%02x reg 0x%04x failed (%d)\n",
			       dev, addr, ret);
			return ret;
		}
	}

	return 0;
}

/* ---- GMSL2 link lock wait ------------------------------------------------ */

#define S5K3LU_LOCK_REG	0x0013
#define S5K3LU_LOCK_BIT	BIT(3)

static inline int s5k3lu_serdes_wait_lock(struct i2c_adapter *adap, u8 dser)
{
	int i, ret;
	u8 val = 0;

	for (i = 0; i < 20; i++) {
		ret = s5k3lu_serdes_raw_read(adap, dser,
					       S5K3LU_LOCK_REG, &val);
		if (!ret && (val & S5K3LU_LOCK_BIT))
			return 0;
		msleep(10);
	}

	pr_err("s5k3lu serdes: GMSL2 link not locked (0x%04x=0x%02x) -- if this\n"
	       "                 persists, try flipping S5K3LU_RX_RATE\n",
	       S5K3LU_LOCK_REG, val);
	return -ETIMEDOUT;
}

/* ---- L1 contract: the only three calls the EEPROM layer may make -----
 *
 * The EEPROM layer knows no GMSL; this file knows no EEPROM part. Neither
 * holds the other's constants.
 */

/*
 * Is the GMSL2 link up? Retries the READ, not the lock: a failed transfer is
 * no answer (shared bus), a clear LOCKED bit is a real "down" -- return then.
 */
static inline int s5k3lu_serdes_link_locked(struct i2c_adapter *adap)
{
	u8 val = 0;
	int i;

	for (i = 0; i < 3; i++) {
		int rd = s5k3lu_serdes_raw_read(adap, S5K3LU_DSER_ADDR,
						S5K3LU_LOCK_REG, &val);

		if (!rd) {
			if (val & S5K3LU_LOCK_BIT)
				return 1;

			/* Really unlocked: the fix is to wait, not retry. */
			pr_warn("s5k3lu serdes: the link reports unlocked (0x%04x = 0x%02x) on try %d; anything behind it is unreachable\n",
				S5K3LU_LOCK_REG, val, i);
			return 0;
		}

		pr_warn("s5k3lu serdes: lock-state read failed (%d) on try %d\n",
			rd, i);
		usleep_range(1000, 1500);
	}

	pr_warn("s5k3lu serdes: the deserializer did not answer a lock-state read in %d tries; treating the link as down\n",
		i);

	return 0;
}

/*
 * Set the module-local I2C bit rate on one serializer (see enum
 * s5k3lu_bitrate). Retried: a dropped restore would leave the sensor at 99.2k.
 */
static inline int s5k3lu_serdes_set_local_bitrate(struct i2c_adapter *adap,
						  u8 ser_addr,
						  enum s5k3lu_bitrate br)
{
	int i, ret = 0;

	for (i = 0; i < 5; i++) {
		ret = s5k3lu_serdes_raw_write(adap, ser_addr,
					      S5K3LU_SER_MST_BT_ADDR, (u8)br);
		if (!ret)
			return 0;
		usleep_range(1000, 1500);
	}

	return ret;
}

/*
 * Drive EEPROM WP (MFP0). Release drives LOW, not HiZ: an asserted WP makes
 * writes ACK and vanish; only readback catches it.
 */
static inline int s5k3lu_serdes_eeprom_wp(struct i2c_adapter *adap,
					  u8 ser_addr, bool protect)
{
	return s5k3lu_serdes_raw_write(adap, ser_addr, S5K3LU_SER_WP_ADDR,
				       protect ? S5K3LU_WP_PROTECT
					       : S5K3LU_WP_RELEASE);
}

/* ---- serializer MFP7, the sensors' sync net --------------------------- */

/*
 * The sensors frame-sync each other (Dual Sync on GPIO_1, one shared net).
 * SER MFP7 sits on that net and must be parked so it neither drives it nor
 * tunnels its edges. DES FSYNC is unusable (stops CSI).
 */

#define S5K3LU_SER_MFP		7
#define S5K3LU_SER_GPIO_A	(0x02BE + 3 * S5K3LU_SER_MFP)

#define S5K3LU_GPIO_A_PARK	0x81

/* Park MFP7 on both serializers. Failure is only logged, never fatal. */
static inline void s5k3lu_ser_sync_park(struct i2c_adapter *adap)
{
	int err;

	err = s5k3lu_serdes_raw_write(adap, S5K3LU_SER_ADDR,
				      S5K3LU_SER_GPIO_A, S5K3LU_GPIO_A_PARK);
#if S5K3LU_DUAL
	err |= s5k3lu_serdes_raw_write(adap, S5K3LU_SER_B_ADDR,
				       S5K3LU_SER_GPIO_A, S5K3LU_GPIO_A_PARK);
#endif
	if (err)
		pr_warn("s5k3lu serdes: could not park MFP7 (%d); the serializers keep tunnelling the sensors' sync net onto GPIO id 7\n",
			err);
}

/* ---- entry points -------------------------------------------------------- */

/*
 * Log the serializer DEV_ID: 0xBF this module (MAX96717 family), 0xC8
 * Waveshare GMSL-2MP-Camera-A, 0x93 MAX9295 (needs STR_ID_A 0x13). Not fatal.
 */
static inline void s5k3lu_serdes_log_dev_id(struct i2c_adapter *adap)
{
	const char *name;
	u8 id = 0;

	if (s5k3lu_serdes_raw_read(adap, S5K3LU_SER_ADDR, 0x000D, &id))
		return;

	switch (id) {
	case 0xBF:	name = "MAX96717 family, this module"; break;
	case 0xC8:	name = "MAX96717"; break;
	case 0x93:	name = "MAX9295 -- set STR_ID_A to 0x13"; break;
	default:	name = "unknown";  break;
	}

	pr_info("s5k3lu serdes: serializer 0x%02x DEV_ID 0x%02x (%s)\n",
		S5K3LU_SER_ADDR, id, name);
}

#if S5K3LU_DUAL && defined(S5K3LU_BOARD_CS)
/* ---- CS dual: which physical link is node A ---------------------------- */

#define S5K3LU_SENSOR_A_ADDR	0x11
#define S5K3LU_LINK_CFG_A	0x21
#define S5K3LU_LINK_CFG_B	0x22

/* Open one link alone; ONESHOT renegotiates (LINK_CFG alone is a no-op). */
static inline int s5k3lu_serdes_open_link(struct i2c_adapter *adap, u8 cfg)
{
	int ret = s5k3lu_serdes_raw_write(adap, S5K3LU_DSER_ADDR, 0x0010, cfg);

	if (ret) {
		pr_err("s5k3lu serdes: LINK_CFG 0x%02x write failed (%d)\n",
		       cfg, ret);
		return ret;
	}
	msleep(203);
	return 0;
}

/*
 * Move the serializer at `from` (0x40 at power-on) to `to` and give it that
 * node's sensor and 24AA128 aliases. Only its link may be open.
 */
static inline int s5k3lu_serdes_ser_assign(struct i2c_adapter *adap, u8 from,
					   u8 to, u8 host, u8 eeprom)
{
	const u16 t[] = { S5K3LU_SER_LINK(from, to, host, eeprom) };

	return s5k3lu_serdes_apply(adap, t, ARRAY_SIZE(t));
}

/* Node A's stream / source IDs on serializer `link`, its link open alone. */
static inline int s5k3lu_serdes_role_a(struct i2c_adapter *adap, u8 link)
{
	const u16 t[] = { S5K3LU_SER_ROLE_A(link) };

	return s5k3lu_serdes_apply(adap, t, ARRAY_SIZE(t));
}

/* Read n bytes at a 16-bit offset of an I2C EEPROM-like part. */
static inline int s5k3lu_serdes_peek(struct i2c_adapter *adap, u8 addr,
				     u16 off, u8 *buf, u16 n)
{
	u8 abuf[2] = { off >> 8, off & 0xFF };
	struct i2c_msg msg[2] = {
		{ .addr = addr, .flags = 0,        .len = 2, .buf = abuf },
		{ .addr = addr, .flags = I2C_M_RD, .len = n, .buf = buf  },
	};

	return (i2c_transfer(adap, msg, 2) == 2) ? 0 : -EIO;
}

#define S5K3LU_BOARD_EEPROM_PEEK	16

/*
 * Is the board 24AA128 behind serializer `ser_addr` (reached at `alias` ->
 * 0x50)? The 24AA128 is 16 KB, so offset 0x8000 wraps to 0x0000: the part is
 * a 24AA128 only if both reads agree. Module bus at 99.2 kHz for it (1.8 V
 * parts), then back to 980 kHz.
 */
static inline bool s5k3lu_serdes_board_eeprom_present(struct i2c_adapter *adap,
						      u8 ser_addr, u8 alias)
{
	u8 lo[S5K3LU_BOARD_EEPROM_PEEK], hi[S5K3LU_BOARD_EEPROM_PEEK];
	int i, answered = 0, agreed = 0;

	if (s5k3lu_serdes_set_local_bitrate(adap, ser_addr, S5K3LU_BR_99K)) {
		pr_warn("s5k3lu serdes: ser 0x%02x: could not slow the module bus; board EEPROM check skipped\n",
			ser_addr);
		return false;
	}
	usleep_range(1000, 1500);

	/* A shared, sometimes lossy bus: retry; one agreeing pair decides. */
	for (i = 0; i < 5 && !agreed; i++) {
		if (s5k3lu_serdes_peek(adap, alias, 0x0000, lo, sizeof(lo)) ||
		    s5k3lu_serdes_peek(adap, alias, 0x8000, hi, sizeof(hi))) {
			usleep_range(2000, 3000);
			continue;
		}
		answered++;
		if (!memcmp(lo, hi, sizeof(lo)))
			agreed = 1;
	}

	if (s5k3lu_serdes_set_local_bitrate(adap, ser_addr, S5K3LU_BR_980K))
		pr_warn("s5k3lu serdes: ser 0x%02x: module bus left at 99.2 kHz\n",
			ser_addr);

	if (answered && !agreed)
		pr_info("s5k3lu serdes: ser 0x%02x: 0x%02x answers but 0x8000 != 0x0000 (%*phN): a GT24P64H, not the board 24AA128\n",
			ser_addr, alias, S5K3LU_BOARD_EEPROM_PEEK, hi);

	return agreed;
}

/*
 * Dual serializer bring-up. Node A's addresses (SER 0x41, sensor 0x11,
 * 24AA128 alias 0x54, stream 3 -> pipe U -> VC0) go to the link whose board
 * 24AA128 answers; node B's (0x42, 0x12, 0x55, stream 2 -> pipe Z -> VC1) to
 * the other; the DT video-index maps VCs to /dev/videoN. Both or neither:
 * link A is node A. Both serializers power up at 0x40, so each is
 * (re)addressed only while its link is the only one open.
 *
 * *swapped = true when physical link B is node A.
 */
static inline int s5k3lu_serdes_dual_links(struct i2c_adapter *adap,
					   bool *swapped)
{
	bool eep_a, eep_b;
	int ret;

	*swapped = false;

	/* Link A alone, addressed as node A. */
	ret = s5k3lu_serdes_open_link(adap, S5K3LU_LINK_CFG_A);
	if (!ret)
		ret = s5k3lu_serdes_ser_assign(adap, S5K3LU_SER_POR_ADDR,
					       S5K3LU_SER_ADDR,
					       S5K3LU_SENSOR_A_ADDR,
					       S5K3LU_EEPROM_A_ADDR);
	if (ret)
		return ret;

	eep_a = !S5K3LU_EEPROM_ENABLE ||
		s5k3lu_serdes_board_eeprom_present(adap, S5K3LU_SER_ADDR,
						   S5K3LU_EEPROM_A_ADDR);
	if (eep_a) {
		/* Link A is node A; link B, node B. */
		ret = s5k3lu_serdes_role_a(adap, S5K3LU_SER_ADDR);
		if (!ret)
			ret = s5k3lu_serdes_open_link(adap, S5K3LU_LINK_CFG_B);
		if (!ret)
			ret = s5k3lu_serdes_ser_assign(adap,
						       S5K3LU_SER_POR_ADDR,
						       S5K3LU_SER_B_ADDR,
						       S5K3LU_SENSOR_B_ADDR,
						       S5K3LU_EEPROM_B_ADDR);
		if (ret || !S5K3LU_EEPROM_ENABLE)
			return ret;

		eep_b = s5k3lu_serdes_board_eeprom_present(adap,
							   S5K3LU_SER_B_ADDR,
							   S5K3LU_EEPROM_B_ADDR);
		if (eep_b)
			pr_warn("s5k3lu serdes: a board 24AA128 on both links (expected on one SER board only); link A stays node A (VC0)\n");
		else
			pr_info("s5k3lu serdes: board EEPROM on link A -> link A is node A (VC0), link B node B (VC1)\n");
		return 0;
	}

	/* Not on link A: readdress link A as node B, try link B as node A. */
	ret = s5k3lu_serdes_ser_assign(adap, S5K3LU_SER_ADDR, S5K3LU_SER_B_ADDR,
				       S5K3LU_SENSOR_B_ADDR,
				       S5K3LU_EEPROM_B_ADDR);
	if (!ret)
		ret = s5k3lu_serdes_open_link(adap, S5K3LU_LINK_CFG_B);
	if (!ret)
		ret = s5k3lu_serdes_ser_assign(adap, S5K3LU_SER_POR_ADDR,
					       S5K3LU_SER_ADDR,
					       S5K3LU_SENSOR_A_ADDR,
					       S5K3LU_EEPROM_A_ADDR);
	if (ret)
		return ret;

	eep_b = s5k3lu_serdes_board_eeprom_present(adap, S5K3LU_SER_ADDR,
						   S5K3LU_EEPROM_A_ADDR);
	if (eep_b) {
		ret = s5k3lu_serdes_role_a(adap, S5K3LU_SER_ADDR);
		if (ret)
			return ret;
		*swapped = true;
		pr_info("s5k3lu serdes: board EEPROM on link B -> link B is node A (VC0), link A node B (VC1)\n");
		return 0;
	}

	/* Neither link: put both back, link A as node A. */
	pr_warn("s5k3lu serdes: no board EEPROM answers on either link; link A is node A (VC0) by default\n");
	ret = s5k3lu_serdes_ser_assign(adap, S5K3LU_SER_ADDR, S5K3LU_SER_B_ADDR,
				       S5K3LU_SENSOR_B_ADDR,
				       S5K3LU_EEPROM_B_ADDR);
	if (!ret)
		ret = s5k3lu_serdes_open_link(adap, S5K3LU_LINK_CFG_A);
	if (!ret)
		ret = s5k3lu_serdes_ser_assign(adap, S5K3LU_SER_B_ADDR,
					       S5K3LU_SER_ADDR,
					       S5K3LU_SENSOR_A_ADDR,
					       S5K3LU_EEPROM_A_ADDR);
	if (!ret)
		ret = s5k3lu_serdes_role_a(adap, S5K3LU_SER_ADDR);
	return ret;
}
#endif	/* S5K3LU_DUAL && S5K3LU_BOARD_CS */

#ifdef S5K3LU_BOARD_CS
/* Does the MAX9296A answer at addr? DEV_ID, retried. */
static inline bool s5k3lu_serdes_des_at(struct i2c_adapter *adap, u8 addr)
{
	u8 id = 0;
	int i;

	for (i = 0; i < 3; i++) {
		if (!s5k3lu_serdes_raw_read(adap, addr, 0x000D, &id) &&
		    id == S5K3LU_DSER_DEV_ID)
			return true;
		usleep_range(1000, 1500);
	}
	return false;
}

/*
 * RESET_ALL the DES wherever it is, then move it from the strap 0x48 to
 * S5K3LU_DSER_ADDR. It stays moved until reset, power loss or
 * s5k3lu_serdes_des_release() (rmmod, reboot); a DES left at 0x4A (crash) is
 * reset there. At 0x48 only writes are trusted.
 */
static inline int s5k3lu_serdes_des_claim(struct i2c_adapter *adap)
{
	u8 at = s5k3lu_serdes_des_at(adap, S5K3LU_DSER_ADDR)
		? S5K3LU_DSER_ADDR : S5K3LU_DSER_STRAP_ADDR;
	int ret;

	ret = s5k3lu_serdes_raw_write(adap, at, 0x0010, 0x80);
	if (ret) {
		pr_err("s5k3lu serdes: RESET_ALL to the deserializer at 0x%02x failed (%d)\n",
		       at, ret);
		return ret;
	}
	msleep(203);

	/* DEV_ADDR (0x0000) bits[7:1]. */
	ret = s5k3lu_serdes_raw_write(adap, S5K3LU_DSER_STRAP_ADDR, 0x0000,
				      S5K3LU_DSER_ADDR << 1);
	if (!ret && !s5k3lu_serdes_des_at(adap, S5K3LU_DSER_ADDR))
		ret = -ENODEV;
	if (ret) {
		pr_err("s5k3lu serdes: could not move the deserializer 0x%02x -> 0x%02x (%d)\n",
		       S5K3LU_DSER_STRAP_ADDR, S5K3LU_DSER_ADDR, ret);
		return ret;
	}

	pr_info("s5k3lu serdes: deserializer moved 0x%02x -> 0x%02x (reset from 0x%02x)\n",
		S5K3LU_DSER_STRAP_ADDR, S5K3LU_DSER_ADDR, at);
	return 0;
}

/*
 * Give the DES back its strap address (DEV_ADDR), so a driver that only
 * knows 0x48 finds it after rmmod or a warm reboot. Call with PoC off.
 * Nothing to do if the DES is not at S5K3LU_DSER_ADDR.
 */
static inline int s5k3lu_serdes_des_release(struct i2c_adapter *adap)
{
	int ret;

	if (!s5k3lu_serdes_des_at(adap, S5K3LU_DSER_ADDR))
		return 0;

	ret = s5k3lu_serdes_raw_write(adap, S5K3LU_DSER_ADDR, 0x0000,
				      S5K3LU_DSER_STRAP_ADDR << 1);
	if (!ret && s5k3lu_serdes_des_at(adap, S5K3LU_DSER_ADDR))
		ret = -EIO;
	if (ret) {
		pr_err("s5k3lu serdes: could not return the deserializer 0x%02x -> 0x%02x (%d)\n",
		       S5K3LU_DSER_ADDR, S5K3LU_DSER_STRAP_ADDR, ret);
		return ret;
	}

	pr_info("s5k3lu serdes: deserializer returned 0x%02x -> 0x%02x\n",
		S5K3LU_DSER_ADDR, S5K3LU_DSER_STRAP_ADDR);
	return 0;
}
#else
/* ES: the DES never leaves its strap address. */
static inline int s5k3lu_serdes_des_release(struct i2c_adapter *adap)
{
	return 0;
}
#endif	/* S5K3LU_BOARD_CS */

/*
 * Whole serdes bring-up. *swapped (CS dual only) = physical link B carries
 * node A's addresses because the board EEPROM is on link B; always false on ES.
 */
static inline int s5k3lu_serdes_setup(struct i2c_adapter *adap, bool *swapped)
{
	int ret;

	*swapped = false;

#ifdef S5K3LU_BOARD_CS
	ret = s5k3lu_serdes_des_claim(adap);
	if (ret)
		return ret;
#endif

	ret = s5k3lu_serdes_apply(adap, s5k3lu_serdes_regs,
				    ARRAY_SIZE(s5k3lu_serdes_regs));
	if (ret)
		return ret;

#if S5K3LU_DUAL && defined(S5K3LU_BOARD_CS)
	ret = s5k3lu_serdes_dual_links(adap, swapped);
	if (ret)
		return ret;
#endif

	ret = s5k3lu_serdes_apply(adap, s5k3lu_serdes_tail_regs,
				    ARRAY_SIZE(s5k3lu_serdes_tail_regs));
	if (ret)
		return ret;

	ret = s5k3lu_serdes_wait_lock(adap, S5K3LU_DSER_ADDR);
	if (ret)
		return ret;

	s5k3lu_serdes_log_dev_id(adap);

	/* Last, once both serializers are addressable: park MFP7. */
	s5k3lu_ser_sync_park(adap);

	return 0;
}

/* Gate the deserializer CSI-2 output off (BACKTOP12.CSI_OUT_EN = 0). */
static inline int s5k3lu_serdes_reset(struct i2c_adapter *adap)
{
	return s5k3lu_serdes_raw_write(adap, S5K3LU_DSER_ADDR,
					 S5K3LU_DSER_CSI_REG,
					 S5K3LU_DSER_CSI_OFF);
}

/* Switch camera PoC (both links). Off kills the sensors until the next setup. */
static inline int s5k3lu_serdes_poc(struct i2c_adapter *adap, bool on)
{
	return s5k3lu_serdes_raw_write(adap, S5K3LU_DSER_ADDR,
					 S5K3LU_DSER_POC_ADDR,
					 on ? S5K3LU_POC_ON : S5K3LU_POC_OFF);
}

#endif /* __S5K3LU_SERDES_H__ */
