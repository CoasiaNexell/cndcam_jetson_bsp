/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * s5k3lu_eeprom.h - EEPROM access (layer 2) for the 3LU stereo module.
 * No serializer registers here; the link is reached only through the contract
 * functions in s5k3lu_serdes.h.
 */

/*
 * Two parts per camera, both 16-bit word addressed, 8-bit data:
 *   board  24AA128   host 0x54 (A) / 0x55 (B), translated to physical 0x50
 *   module GT24P64H  host 0x51 (A) / 0x52 (B), relocated (ships at 0x50)
 */

/*
 * A GT24P64H left at 0x50 collides with the 24AA128 behind 0x54/0x55 and reads
 * back the AND of both parts. Relocate a new module before trusting either part.
 */

/*
 * 24AA128: 16 KB, 64 B page (bursts wrap within a page), TWC 5 ms, 100 kHz max
 * at 1.8 V, WP = pin 7 driven by serializer MFP0.
 */

/*
 * GT24P64H: 8 KB data, 32 B page, TWR 5 ms, no WP pin, run at 99.2 kHz. A15:A13
 * select a region: 0x8000 Serial ID (RO), 0xA000 lock, 0xC000 unlock, 0xE000
 * Device Register (address + SWP).
 */

#ifndef __S5K3LU_EEPROM_H__
#define __S5K3LU_EEPROM_H__

#include <linux/i2c.h>
#include <linux/delay.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "s5k3lu_serdes.h"

/*
 * Per-part differences. bus_rate: module bus rate during an access (restored to
 * 980 kHz after). hw_wp: WP pin on MFP0. serial_id: factory ID at 0x8000.
 */
struct s5k3lu_eeprom_part {
	const char	*name;
	unsigned int	size;
	unsigned int	page;
	unsigned int	twc_ms;
	enum s5k3lu_bitrate bus_rate;
	bool		hw_wp;
	bool		serial_id;
};

static const struct s5k3lu_eeprom_part s5k3lu_eeprom_24aa128 = {
	.name		= "24AA128",
	.size		= 16384,
	.page		= 64,
	.twc_ms		= 5,
	.bus_rate	= S5K3LU_BR_99K,	/* 100 kHz part at 1.8V   */
	.hw_wp		= true,
	.serial_id	= false,
};

static const struct s5k3lu_eeprom_part s5k3lu_eeprom_gt24p64h = {
	.name		= "GT24P64H",
	.size		= 8192,
	.page		= 32,
	.twc_ms		= 5,
	.bus_rate	= S5K3LU_BR_99K,	/* faster rates corrupt   */
	.hw_wp		= false,
	.serial_id	= true,
};

#define S5K3LU_EEPROM_MAX_SIZE	16384	/* largest part above            */

/* GT24P64H Serial ID region (A15:A13 = 100), 16 bytes, read-only. */
#define S5K3LU_EEPROM_SERIAL_ADDR	0x8000
#define S5K3LU_EEPROM_SERIAL_LEN	16

/* Largest single read transfer over GMSL; writes are bounded by the page. */
#define S5K3LU_EEPROM_XFER	64

/* Probe reads only this header; larger reads go through nvmem/debugfs. */
#define S5K3LU_EEPROM_HDR_LEN	64

struct s5k3lu_eeprom {
	const struct s5k3lu_eeprom_part *part;
	struct device		*dev;		/* for logging only           */
	struct i2c_client	*client;
	struct i2c_adapter	*adap;		/* the sensor's own adapter   */
	struct regmap		*regmap;
	struct regmap_config	rcfg;		/* max_register is per part   */
	u8			*buf;		/* cache, part->size          */
	size_t			cached;		/* valid bytes in buf         */
	bool			valid;		/* last read succeeded        */

	/* Serializer for bit-rate/WP requests; opaque handle set by layer 3. */
	u8			ser_addr;

	/*
	 * Writes below this offset get -EROFS (0 = none). Set by layer 3,
	 * enforced here so every write path inherits it. Reads unaffected.
	 */
	unsigned int		ro_end;
};

static inline unsigned int s5k3lu_eeprom_size(const struct s5k3lu_eeprom *e)
{
	return e->part ? e->part->size : 0;
}

/*
 * Is the link up? A brief lock drop is waited out rather than failing a long
 * write half-way with -ENODEV.
 */
static inline bool s5k3lu_eeprom_link_up(struct s5k3lu_eeprom *e)
{
	if (s5k3lu_serdes_link_locked(e->adap))
		return true;
	return !s5k3lu_serdes_wait_lock(e->adap, S5K3LU_DSER_ADDR);
}

/*
 * Create the client after the serdes is up (an at24 DT node would fail at
 * probe). addr is the host address, never 0x50. max_register keeps offsets out
 * of the GT24P64H command regions.
 */
static inline int s5k3lu_eeprom_init(struct device *dev,
				     struct s5k3lu_eeprom *e,
				     const struct s5k3lu_eeprom_part *part,
				     struct i2c_adapter *adap,
				     u8 addr, u8 ser_addr)
{
	struct i2c_board_info brd;

	if (!adap || !part)
		return -ENODEV;

	e->part = part;
	e->dev = dev;
	e->adap = adap;
	e->ser_addr = ser_addr;
	e->cached = 0;
	e->valid = false;
	e->ro_end = 0;

	e->buf = devm_kzalloc(dev, part->size, GFP_KERNEL);
	if (!e->buf)
		return -ENOMEM;

	memset(&brd, 0, sizeof(brd));
	strscpy(brd.type, "s5k3lu_eeprom", sizeof(brd.type));
	brd.addr = addr;

	e->client = i2c_new_client_device(adap, &brd);
	if (IS_ERR_OR_NULL(e->client)) {
		e->client = NULL;
		return -EPROBE_DEFER;
	}

	memset(&e->rcfg, 0, sizeof(e->rcfg));
	e->rcfg.reg_bits = 16;
	e->rcfg.val_bits = 8;
	e->rcfg.max_register = part->size - 1;

	e->regmap = devm_regmap_init_i2c(e->client, &e->rcfg);
	if (IS_ERR(e->regmap)) {
		int err = PTR_ERR(e->regmap);

		i2c_unregister_device(e->client);
		e->client = NULL;
		e->regmap = NULL;
		return err;
	}

	return 0;
}

static inline void s5k3lu_eeprom_release(struct s5k3lu_eeprom *e)
{
	if (e->client) {
		i2c_unregister_device(e->client);
		e->client = NULL;
	}
	e->regmap = NULL;
	e->valid = false;
	e->cached = 0;
}

/*
 * One chunk, retried for 25 ms. The first access through a freshly programmed
 * translation fails once, and the GMSL control channel drops transfers.
 */
static inline int s5k3lu_eeprom_read_one(struct s5k3lu_eeprom *e, u16 off,
					 u8 *dst, size_t n)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(25);
	int err;

	for (;;) {
		err = regmap_bulk_read(e->regmap, off, dst, n);
		if (!err)
			return 0;
		if (time_after(jiffies, deadline))
			return err;
		usleep_range(1000, 1500);
	}
}

/*
 * One chunk, accepted only when a whole read matches ANY earlier read of it.
 * The control channel returns wrong bytes with no error; per-byte voting is
 * not safe. Misses a corruption that repeats exactly.
 */
#define S5K3LU_EEPROM_READ_TRIES	8

static inline int s5k3lu_eeprom_read_agreed(struct s5k3lu_eeprom *e, u16 off,
					    u8 *dst, size_t n)
{
	u8 (*r)[S5K3LU_EEPROM_XFER];
	int k, j, err = 0;

	r = kmalloc_array(S5K3LU_EEPROM_READ_TRIES, sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;

	for (k = 0; k < S5K3LU_EEPROM_READ_TRIES; k++) {
		err = s5k3lu_eeprom_read_one(e, off, r[k], n);
		if (err)
			goto out;

		for (j = 0; j < k; j++) {
			if (!memcmp(r[j], r[k], n)) {
				memcpy(dst, r[k], n);
				goto out;
			}
		}
	}

	dev_err(e->dev, "%s at 0x%04x: %d reads of %zu bytes, no two identical; the link is corrupting data\n",
	       e->part->name, off, S5K3LU_EEPROM_READ_TRIES, n);
	err = -EIO;
out:
	kfree(r);
	return err;
}

/* Sequential read in XFER-sized chunks, each re-sending the word address. */
static inline int s5k3lu_eeprom_read_chunked(struct s5k3lu_eeprom *e, u16 off,
					     u8 *dst, size_t n)
{
	int err;

	while (n) {
		size_t chunk = min_t(size_t, n, S5K3LU_EEPROM_XFER);

		err = s5k3lu_eeprom_read_agreed(e, off, dst, chunk);
		if (err)
			return err;

		off += chunk;
		dst += chunk;
		n -= chunk;
	}

	return 0;
}

static inline int s5k3lu_eeprom_check_range(struct s5k3lu_eeprom *e, u16 off,
					    size_t n)
{
	unsigned int size = s5k3lu_eeprom_size(e);

	if (!e->regmap)
		return -ENODEV;
	if (!n || off >= size || n > size - off)
		return -EINVAL;
	return 0;
}

/*
 * Bus speed bracket: the part's rate for the access, 980 kHz after. Always
 * restored, even on failure, or every later sensor write runs slow.
 */
static inline int s5k3lu_eeprom_bus_slow(struct s5k3lu_eeprom *e)
{
	if (e->part->bus_rate == S5K3LU_BR_980K)
		return 0;
	return s5k3lu_serdes_set_local_bitrate(e->adap, e->ser_addr,
					       e->part->bus_rate);
}

static inline int s5k3lu_eeprom_bus_restore(struct s5k3lu_eeprom *e)
{
	int err;

	if (e->part->bus_rate == S5K3LU_BR_980K)
		return 0;

	err = s5k3lu_serdes_set_local_bitrate(e->adap, e->ser_addr,
					      S5K3LU_BR_980K);
	if (err)
		dev_err(e->dev, "failed to restore the local I2C bit rate (%d); sensor register writes will now be slow\n",
		       err);
	return err;
}

/*
 * Read a range. The only external read entry point: it checks the link and
 * sets the bit rate, which read_chunked() does not.
 */
static inline int s5k3lu_eeprom_read_range(struct s5k3lu_eeprom *e, u16 off,
					   u8 *dst, size_t n)
{
	int err, rerr;

	err = s5k3lu_eeprom_check_range(e, off, n);
	if (err)
		return err;

	if (!s5k3lu_eeprom_link_up(e))
		return -ENODEV;

	err = s5k3lu_eeprom_bus_slow(e);
	if (err)
		return err;

	err = s5k3lu_eeprom_read_chunked(e, off, dst, n);

	rerr = s5k3lu_eeprom_bus_restore(e);

	return err ? err : rerr;
}

/*
 * Read len bytes from offset 0 into the cache.
 */
static inline int s5k3lu_eeprom_read_cache(struct s5k3lu_eeprom *e, size_t len)
{
	int err;

	if (!len || len > s5k3lu_eeprom_size(e))
		return -EINVAL;

	err = s5k3lu_eeprom_read_range(e, 0, e->buf, len);

	e->valid = !err;
	e->cached = err ? 0 : len;

	return err;
}

/*
 * GT24P64H factory Serial ID, 16 B at 0x8000, read-only. Outside regmap's
 * range, so read raw; same bus rate and same agreement rule as data reads.
 */
static inline int s5k3lu_eeprom_serial_once(struct s5k3lu_eeprom *e, u8 *id)
{
	u8 abuf[2] = { S5K3LU_EEPROM_SERIAL_ADDR >> 8,
		       S5K3LU_EEPROM_SERIAL_ADDR & 0xFF };
	struct i2c_msg msg[2] = {
		{ .addr = e->client->addr, .flags = 0,
		  .len = sizeof(abuf), .buf = abuf },
		{ .addr = e->client->addr, .flags = I2C_M_RD,
		  .len = S5K3LU_EEPROM_SERIAL_LEN, .buf = id },
	};
	unsigned long deadline = jiffies + msecs_to_jiffies(25);
	int ret;

	for (;;) {
		ret = i2c_transfer(e->adap, msg, 2);
		if (ret == 2)
			return 0;
		if (time_after(jiffies, deadline))
			return ret < 0 ? ret : -EIO;
		usleep_range(1000, 1500);
	}
}

static inline int s5k3lu_eeprom_read_serial(struct s5k3lu_eeprom *e, u8 *id)
{
	u8 r[S5K3LU_EEPROM_READ_TRIES][S5K3LU_EEPROM_SERIAL_LEN];
	int k, j, err, rerr;

	if (!e->client || !e->part->serial_id)
		return -EOPNOTSUPP;
	if (!s5k3lu_eeprom_link_up(e))
		return -ENODEV;

	err = s5k3lu_eeprom_bus_slow(e);
	if (err)
		return err;

	err = -EIO;
	for (k = 0; k < S5K3LU_EEPROM_READ_TRIES && err; k++) {
		rerr = s5k3lu_eeprom_serial_once(e, r[k]);
		if (rerr) {
			err = rerr;
			break;
		}
		for (j = 0; j < k; j++) {
			if (!memcmp(r[j], r[k], sizeof(r[k]))) {
				memcpy(id, r[k], sizeof(r[k]));
				err = 0;
				break;
			}
		}
	}

	rerr = s5k3lu_eeprom_bus_restore(e);

	return err ? err : rerr;
}

/*
 * GT24P64H relocation (raw I2C). Device Register 0xE000 is NON-VOLATILE:
 * bits 7:1 address, bit 0 SWP. Write via 0x54/0x55 with the 24AA128 WP held,
 * or the 24AA128 takes the byte at 0x2000.
 */
#define S5K3LU_GT24P64H_DEVREG	0xE000

/* Does a GT24P64H answer at addr? Reads the 16-byte Serial ID, retried. */
static inline int s5k3lu_gt24p64h_probe(struct i2c_adapter *adap, u8 addr,
					u8 *id)
{
	u8 abuf[2] = { S5K3LU_EEPROM_SERIAL_ADDR >> 8,
		       S5K3LU_EEPROM_SERIAL_ADDR & 0xFF };
	struct i2c_msg msg[2] = {
		{ .addr = addr, .flags = 0, .len = sizeof(abuf), .buf = abuf },
		{ .addr = addr, .flags = I2C_M_RD,
		  .len = S5K3LU_EEPROM_SERIAL_LEN, .buf = id },
	};
	int i, ret = -EIO;

	for (i = 0; i < 5; i++) {
		ret = i2c_transfer(adap, msg, 2);
		if (ret == 2)
			return 0;
		usleep_range(2000, 3000);
	}

	return ret < 0 ? ret : -EIO;
}

/* Write the Device Register through `via` (SWP 0), then wait out TWR. */
static inline int s5k3lu_gt24p64h_set_addr(struct i2c_adapter *adap, u8 via,
					   u8 new_addr)
{
	u8 buf[3] = { S5K3LU_GT24P64H_DEVREG >> 8,
		      S5K3LU_GT24P64H_DEVREG & 0xFF,
		      (u8)(new_addr << 1) };
	struct i2c_msg msg = { .addr = via, .flags = 0,
			       .len = sizeof(buf), .buf = buf };
	int ret = i2c_transfer(adap, &msg, 1);

	msleep(10);	/* TWR 5 ms, doubled */

	return ret == 1 ? 0 : (ret < 0 ? ret : -EIO);
}

/* One page, retried for 25 ms: a NACK means the last write cycle is busy. */
static inline int s5k3lu_eeprom_write_page(struct s5k3lu_eeprom *e, u16 off,
					   const u8 *d, size_t n)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(25);
	int err;

	for (;;) {
		err = regmap_bulk_write(e->regmap, off, d, n);
		if (!err)
			return 0;
		if (time_after(jiffies, deadline))
			return err;
		usleep_range(1000, 1500);
	}
}

/*
 * Write n bytes at off, split on page boundaries, WP released around it. No
 * format in the kernel. No readback: a protected part ACKs and discards, so
 * the caller must verify.
 */
static inline int s5k3lu_eeprom_write(struct s5k3lu_eeprom *e, u16 off,
				      const u8 *d, size_t n)
{
	const struct s5k3lu_eeprom_part *p = e->part;
	int err, rerr;

	err = s5k3lu_eeprom_check_range(e, off, n);
	if (err)
		return err;

	/* Protected region: refused whole, never clipped. */
	if (off < e->ro_end) {
		dev_warn(e->dev, "%s: write at 0x%04x..0x%04zx refused, 0x0000..0x%04x is read-only\n",
			p->name, off, off + n - 1, e->ro_end - 1);
		return -EROFS;
	}

	if (!s5k3lu_eeprom_link_up(e))
		return -ENODEV;

	err = s5k3lu_eeprom_bus_slow(e);
	if (err)
		return err;

	if (p->hw_wp) {
		err = s5k3lu_serdes_eeprom_wp(e->adap, e->ser_addr, false);
		if (err)
			goto restore_rate;
	}

	while (n) {
		/* Cut at the page boundary, not the page size, or it wraps. */
		size_t chunk = min_t(size_t, n, p->page - (off % p->page));

		err = s5k3lu_eeprom_write_page(e, off, d, chunk);
		if (err)
			break;

		/* Sleep out TWC (polling costs a GMSL round trip each). */
		usleep_range(p->twc_ms * 1000, (p->twc_ms + 1) * 1000);

		off += chunk;
		d += chunk;
		n -= chunk;
	}

	if (p->hw_wp) {
		rerr = s5k3lu_serdes_eeprom_wp(e->adap, e->ser_addr, true);
		if (rerr && !err)
			err = rerr;
	}

restore_rate:
	rerr = s5k3lu_eeprom_bus_restore(e);
	if (rerr && !err)
		err = rerr;

	return err;
}

/* Read back and compare; -EIO on mismatch. The only way to catch a WP'd write. */
static inline int s5k3lu_eeprom_verify(struct s5k3lu_eeprom *e, u16 off,
				       const u8 *d, size_t n)
{
	u8 *tmp;
	int err;

	err = s5k3lu_eeprom_check_range(e, off, n);
	if (err)
		return err;

	tmp = kzalloc(n, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;

	err = s5k3lu_eeprom_read_range(e, off, tmp, n);

	if (!err && memcmp(tmp, d, n)) {
		dev_err(e->dev, "%s readback at 0x%04x differs from what was written (%zu bytes)\n",
		       e->part->name, off, n);
		err = -EIO;
	}

	kfree(tmp);

	return err;
}

/*
 * Write + verify, rewritten on mismatch (bytes can corrupt on the way out).
 * Does not get past write protection: the caller still gets -EIO.
 */
#define S5K3LU_EEPROM_WRITE_TRIES	3

static inline int s5k3lu_eeprom_write_verified(struct s5k3lu_eeprom *e,
					       u16 off, const u8 *d, size_t n)
{
	int i, err = 0;

	for (i = 0; i < S5K3LU_EEPROM_WRITE_TRIES; i++) {
		err = s5k3lu_eeprom_write(e, off, d, n);
		if (!err)
			err = s5k3lu_eeprom_verify(e, off, d, n);
		if (err != -EIO)
			return err;	/* ok, or not a retry case (-EROFS...) */
		if (i + 1 < S5K3LU_EEPROM_WRITE_TRIES)
			dev_warn(e->dev, "%s at 0x%04x: %zu bytes did not read back, writing again (%d/%d)\n",
				e->part->name, off, n, i + 2,
				S5K3LU_EEPROM_WRITE_TRIES);
	}

	return err;
}

#endif /* __S5K3LU_EEPROM_H__ */
