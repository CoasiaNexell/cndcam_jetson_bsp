/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * s5k3lu_temp.h - camera-board temperature sensor (layer 2), CS board only.
 * No serializer registers here; the link is reached only through the
 * contract functions in s5k3lu_serdes.h, like s5k3lu_eeprom.h.
 */

/*
 * LM75 register map, 8-bit pointer (not the 16-bit addressing of the SER/DES
 * and EEPROMs):
 *   0x00 TEMP   16 bit, two's complement, left-justified: value / 256 = degC.
 *               LM75A 9 bit (0.5 C) up to TMP75 12 bit (0.0625 C); the same
 *               formula reads all of them.
 *   0x01 CONF   8 bit; bit 0 = shutdown
 *   0x02 THYST  16 bit, power-on 75 C (0x4B00)
 *   0x03 TOS    16 bit, power-on 80 C (0x5000)
 */

#ifndef __S5K3LU_TEMP_H__
#define __S5K3LU_TEMP_H__

#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/mutex.h>

#define S5K3LU_TEMP_ADDR	0x48	/* camera side, node A's board only */

#define S5K3LU_TEMP_REG_TEMP	0x00
#define S5K3LU_TEMP_REG_CONF	0x01
#define S5K3LU_TEMP_REG_THYST	0x02
#define S5K3LU_TEMP_REG_TOS	0x03

#define S5K3LU_TEMP_CONF_SHUTDOWN	0x01
#define S5K3LU_TEMP_THYST_POR	0x4B00	/* 75 C */
#define S5K3LU_TEMP_TOS_POR	0x5000	/* 80 C */

/* LM75-type parts are 400 kHz max; the module bus runs 980k for the sensor. */
#define S5K3LU_TEMP_BUS_RATE	S5K3LU_BR_397K

#define S5K3LU_TEMP_READ_TRIES	3
#define S5K3LU_TEMP_MIN_MC	(-55000)	/* outside the part's range ->  */
#define S5K3LU_TEMP_MAX_MC	125000		/* a bad read, not a temperature */

/* Reads closer together than this return the cached value. */
#define S5K3LU_TEMP_CACHE_MS	1000

struct s5k3lu_temp {
	struct device		*dev;		/* for logging only           */
	struct i2c_adapter	*adap;		/* the sensor's own adapter   */
	u8			addr;		/* host address of the part   */
	u8			ser_addr;	/* serializer of its link     */
	bool			present;	/* answered at init           */

	struct mutex		lock;		/* cache + bit-rate window    */
	int			cached_mc;	/* last good read, milli-degC */
	unsigned long		cached_at;	/* jiffies of cached_mc       */
	bool			cached_valid;
	unsigned int		errors;		/* failed reads since init    */
};

/* One pointer write + read of len bytes (1 or 2). */
static inline int s5k3lu_temp_xfer(struct s5k3lu_temp *t, u8 reg, u8 *buf,
				   u16 len)
{
	struct i2c_msg msg[2] = {
		{ .addr = t->addr, .flags = 0,        .len = 1,   .buf = &reg },
		{ .addr = t->addr, .flags = I2C_M_RD, .len = len, .buf = buf  },
	};

	return (i2c_transfer(t->adap, msg, 2) == 2) ? 0 : -EIO;
}

static inline int s5k3lu_temp_read16(struct s5k3lu_temp *t, u8 reg, u16 *val)
{
	u8 buf[2];
	int ret = s5k3lu_temp_xfer(t, reg, buf, 2);

	if (!ret)
		*val = (buf[0] << 8) | buf[1];
	return ret;
}

/* TEMP register -> milli-degC: raw / 256 * 1000 = raw * 125 / 32. */
static inline int s5k3lu_temp_raw_to_mc(u16 raw)
{
	return ((int)(s16)raw * 125) / 32;
}

/*
 * Slow the module bus for the part, and always restore it: a bus left at 397k
 * makes every later sensor write slow.
 */
static inline int s5k3lu_temp_bus_slow(struct s5k3lu_temp *t)
{
	return s5k3lu_serdes_set_local_bitrate(t->adap, t->ser_addr,
					       S5K3LU_TEMP_BUS_RATE);
}

static inline void s5k3lu_temp_bus_restore(struct s5k3lu_temp *t)
{
	int err = s5k3lu_serdes_set_local_bitrate(t->adap, t->ser_addr,
						  S5K3LU_BR_980K);

	if (err)
		dev_err(t->dev, "temp: failed to restore the local I2C bit rate (%d); sensor register writes will now be slow\n",
			err);
}

/*
 * Call after the serdes is up. Read-only: logs CONF/THYST/TOS so a non-LM75
 * part or a shut-down one shows in dmesg. Returns 0 with t->present = false
 * when nothing answers (ES board, or a camera without the part); the caller
 * just skips the temperature then.
 */
static inline int s5k3lu_temp_init(struct device *dev, struct s5k3lu_temp *t,
				   struct i2c_adapter *adap, u8 addr,
				   u8 ser_addr)
{
	u16 thyst = 0, tos = 0;
	u8 conf = 0;
	int ret;

	memset(t, 0, sizeof(*t));
	mutex_init(&t->lock);
	t->dev = dev;
	t->adap = adap;
	t->addr = addr;
	t->ser_addr = ser_addr;

	if (s5k3lu_serdes_wait_lock(adap, S5K3LU_DSER_ADDR))
		return -ENODEV;

	ret = s5k3lu_temp_bus_slow(t);
	if (ret)
		return ret;
	ret = s5k3lu_temp_xfer(t, S5K3LU_TEMP_REG_CONF, &conf, 1);
	if (!ret)
		ret = s5k3lu_temp_read16(t, S5K3LU_TEMP_REG_THYST, &thyst);
	if (!ret)
		ret = s5k3lu_temp_read16(t, S5K3LU_TEMP_REG_TOS, &tos);
	s5k3lu_temp_bus_restore(t);

	if (ret) {
		dev_info(dev, "temp: no temperature sensor at 0x%02x\n", addr);
		return 0;
	}

	t->present = true;
	dev_info(dev, "temp: sensor at 0x%02x: CONF 0x%02x THYST 0x%04x TOS 0x%04x%s%s\n",
		 addr, conf, thyst, tos,
		 (thyst == S5K3LU_TEMP_THYST_POR && tos == S5K3LU_TEMP_TOS_POR)
			? " (LM75 defaults)" : " (not LM75 defaults)",
		 (conf & S5K3LU_TEMP_CONF_SHUTDOWN) ? ", SHUT DOWN" : "");
	return 0;
}

/*
 * Temperature in milli-degC. Cached for S5K3LU_TEMP_CACHE_MS so a polling
 * reader cannot crowd the control channel the AE writes share. A read outside
 * the part's range counts as a failed transfer and is retried. Never waits for
 * a link: a down link is -ENODEV at once.
 */
static inline int s5k3lu_temp_read_mc(struct s5k3lu_temp *t, int *mc)
{
	u16 raw = 0;
	int i, val = 0, ret = -EIO;

	mutex_lock(&t->lock);
	if (!t->present) {
		mutex_unlock(&t->lock);
		return -ENODEV;
	}
	if (t->cached_valid &&
	    time_before(jiffies, t->cached_at +
			msecs_to_jiffies(S5K3LU_TEMP_CACHE_MS))) {
		*mc = t->cached_mc;
		mutex_unlock(&t->lock);
		return 0;
	}

	if (!s5k3lu_serdes_link_locked(t->adap)) {
		ret = -ENODEV;
		goto out;
	}

	ret = s5k3lu_temp_bus_slow(t);
	if (ret)
		goto out;
	for (i = 0; i < S5K3LU_TEMP_READ_TRIES; i++) {
		ret = s5k3lu_temp_read16(t, S5K3LU_TEMP_REG_TEMP, &raw);
		if (!ret) {
			val = s5k3lu_temp_raw_to_mc(raw);
			if (val >= S5K3LU_TEMP_MIN_MC &&
			    val <= S5K3LU_TEMP_MAX_MC)
				break;
			ret = -ERANGE;
		}
		usleep_range(1000, 1500);
	}
	s5k3lu_temp_bus_restore(t);

	if (!ret) {
		t->cached_mc = val;
		t->cached_at = jiffies;
		t->cached_valid = true;
		*mc = val;
	}
out:
	if (ret) {
		t->errors++;
		dev_warn_ratelimited(t->dev, "temp: read at 0x%02x failed (%d, raw 0x%04x, %u errors)\n",
				     t->addr, ret, raw, t->errors);
	}
	mutex_unlock(&t->lock);
	return ret;
}

/* Before the serdes is released: later reads return -ENODEV. */
static inline void s5k3lu_temp_release(struct s5k3lu_temp *t)
{
	mutex_lock(&t->lock);
	t->present = false;
	t->cached_valid = false;
	mutex_unlock(&t->lock);
}

#endif /* __S5K3LU_TEMP_H__ */
