// SPDX-License-Identifier: GPL-2.0-only
// SPDX-FileCopyrightText: Copyright (c) 2018-2026, NVIDIA CORPORATION & AFFILIATES.
// All rights reserved.
//
// nv_s5k3lu.c - Samsung S5K3LUSX03 ("3LU") over GMSL2 (MAX96717 + MAX9296A).
// RAW10, seven modes up to 4000x3000, per-mode PCLK from s5k3lu_mode_tbls.h.

#include <nvidia/conftest.h>

#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/gpio.h>
#include <linux/module.h>
#include <linux/math64.h>

#include <linux/seq_file.h>
#include <linux/debugfs.h>
#include <linux/nvmem-provider.h>
#include <linux/version.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_gpio.h>

#include <media/tegracam_core.h>
#include "s5k3lu_mode_tbls.h"
#include "s5k3lu_serdes.h"
#include "s5k3lu_eeprom.h"
#include "s5k3lu_temp.h"

/*
 * Page 0x4000 host registers, 16-bit (high byte at addr). Mode tables must end
 * on page 0x4000, or these writes land in RAM silently.
 */
#define S5K3LU_STREAM_ADDR		0x0100	/* mode_select (+0x0101 orient) */
#define S5K3LU_EXPO_LONG_ADDR		0x0202	/* coarse_integration_time      */
#define S5K3LU_ANALOG_GAIN_ADDR		0x0204	/* analogue_gain_code_global    */
#define S5K3LU_DIGITAL_GAIN_ADDR	0x020E	/* digital_gain_gains_green_red */
#define S5K3LU_DGAIN_MODE_ADDR		0x020D	/* digital_gain_mode   -- 1 BYTE */
#define S5K3LU_DGAIN_TO_AGAIN_ADDR	0x020C	/* digital->analog ctl -- 1 BYTE */
#define S5K3LU_FRAME_LENGTH_ADDR	0x0340	/* frame_length_lines           */
/*
 * Grouped parameter hold: 0x0104 hold + 0x0105 mask_corrupted_frames, written
 * as one 16-bit pair, so ON = 0x0101 and OFF = 0x0001. Only the 4-register
 * per-channel dgain write needs it.
 */
#define S5K3LU_GROUP_HOLD_ADDR		0x0104	/* +0x0105 mask_corrupted_frames */
#define S5K3LU_GROUP_HOLD_ON		0x0101	/* hold = 1, mask_corrupted = 1  */
#define S5K3LU_GROUP_HOLD_OFF		0x0001	/* hold = 0, mask_corrupted = 1  */
#define S5K3LU_LINE_LENGTH_ADDR		0x0342	/* line_length_pck */

#define S5K3LU_MAX_FRAME_LENGTH		0xFFFF		/* 0x0340 is 16-bit */

/*
 * Max vertical blanking time. The non-continuous MIPI clock idles in LP through
 * vblank; beyond ~45 ms CSI loses sync and drops the next frame's first ~102
 * lines (SHORT_LINE + SPURIOUS_DATA).
 */
#define S5K3LU_MAX_VBLANK_US		40000

/*
 * Minimum vertical blanking, in lines; the sensor produces no frames below it.
 */
#define S5K3LU_MIN_VBLANK_LINES		108

/* 0x0342 is 16-bit, same as 0x0340. */
#define S5K3LU_MAX_LINE_LENGTH		0xFFFF

/*
 * Mode 0 timing used before the first set_mode(); tegracam may call
 * set_exposure()/set_frame_rate() earlier. The samsung header overrides these.
 */
#ifndef S5K3LU_DEFAULT_LINE_LENGTH
#define S5K3LU_DEFAULT_LINE_LENGTH	2800		/* 1920x1080 0x0AF0 */
#endif
#ifndef S5K3LU_DEFAULT_FRAME_LENGTH
#define S5K3LU_DEFAULT_FRAME_LENGTH	2400		/* 1920x1080 0x0960 */
#endif


/*
 * fine_integration_time (0x0200), in pixels. T = (coarse x LLP + fine) / PCLK
 * (DS 5.4.1). The setfiles never write it (reset 0).
 */
#define S5K3LU_FINE_INTEG		0

/*
 * Coarse integration limits, AN 9.2 Table 9-3: EIT_MIN 7, max FLL - 22
 * (FHD/4K/12M; DSG HDR would be FLL - 30). Outside them the top rows go dark or
 * torn.
 */
#define S5K3LU_COARSE_MIN		7	/* AN 9.2: EIT_MIN = 7d      */
#define S5K3LU_COARSE_MARGIN		22	/* AN 9.2: FHD -> FLL - 22d  */

/*
 * Long exposure (> frame; AN 9.3, FLL plus shift regs 0x0702..0x0704) is not
 * implemented: the stereo pair must keep identical frame lengths for Dual Sync.
 */

/*
 * Analog gain 0x0204: code = gain x 32, linear (DS 5.6.1, AN 9.4), x1..x16. RO
 * 0x0086 claims x32 but the docs say x16; s5k3lu_log_gain_limits() prints the
 * part's values.
 */
#define S5K3LU_MIN_AGAIN		256		/* x1  (x256 units) */
#define S5K3LU_MAX_AGAIN		4096		/* x16 (x256 units) */

/*
 * Digital gain 0x020E: code = gain x 256, x1..x128 (DS 5.6.2). 0x020C/0x020D
 * are 1 byte each. Analog fills to x16 first (AN 9.4); digital past x4 visibly
 * degrades.
 */
#define S5K3LU_MIN_DGAIN		256		/* x1   = 0x0100 */
#define S5K3LU_MAX_DGAIN		32768		/* x128 = 0x8000 */

/*
 * The same limits as V4L2 control values, in register codes (upstream
 * convention): analog 0x0020..0x0200, digital 0x0100..0x8000.
 */
#define S5K3LU_AGAIN_CODE_MIN		(S5K3LU_MIN_AGAIN >> 3)	 /* 0x0020 */
#define S5K3LU_AGAIN_CODE_MAX		(S5K3LU_MAX_AGAIN >> 3)	 /* 0x0200 */
#define S5K3LU_AGAIN_CODE_DEF		0x0020			 /* x1     */
#define S5K3LU_DGAIN_CODE_MIN		S5K3LU_MIN_DGAIN	 /* 0x0100 */
#define S5K3LU_DGAIN_CODE_MAX		S5K3LU_MAX_DGAIN	 /* 0x8000 */
#define S5K3LU_DGAIN_CODE_DEF		S5K3LU_MIN_DGAIN	 /* x1     */

/*
 * Per-channel dgain (0x020D = 1): 0x020E Gr, 0x0210 R, 0x0212 B, 0x0214 Gb,
 * indexed in REGISTER order, not Bayer. Mode 0: 0x020E drives all; mode 1: all
 * four must be written.
 */
#define S5K3LU_DGAIN_CH_COUNT		4
#define S5K3LU_DGAIN_CH_STRIDE		2	/* bytes between the registers */
#define S5K3LU_DGAIN_CH_GR		0	/* 0x020E */
#define S5K3LU_DGAIN_CH_R		1	/* 0x0210 */
#define S5K3LU_DGAIN_CH_B		2	/* 0x0212 */
#define S5K3LU_DGAIN_CH_GB		3	/* 0x0214 */
#define S5K3LU_DGAIN_MODE_GLOBAL	0	/* 0x020E drives all channels */
#define S5K3LU_DGAIN_MODE_PER_CH	1	/* all four registers are live */

/* Unity balance, x256. Mode 1 with this is behaviourally mode 0. */
#define S5K3LU_DGAIN_BAL_UNITY		256
#define S5K3LU_DGAIN_BAL_MIN		16	/* x0.0625 -- sanity floor  */
#define S5K3LU_DGAIN_BAL_MAX		4096	/* x16     -- sanity ceiling */

/* RO gain-limit registers, page 0x4000 (DS 0x0084..0x0088, 0x1080..0x1088) */
#define S5K3LU_RD_AGAIN_MIN_ADDR	0x0084
#define S5K3LU_RD_AGAIN_MAX_ADDR	0x0086
#define S5K3LU_RD_AGAIN_STEP_ADDR	0x0088
#define S5K3LU_RD_DGAIN_CAP_ADDR	0x1080
#define S5K3LU_RD_DGAIN_MIN_ADDR	0x1084
#define S5K3LU_RD_DGAIN_MAX_ADDR	0x1086
#define S5K3LU_RD_DGAIN_STEP_ADDR	0x1088

/*
 * Dual Sync (AN 12). Page 0x2000: 0x0FA8/0x0FA9 sync in/out index, 1 BYTE each.
 * Page 0x4000: 0x0A70 enable, 0x0A72 role (SLAVE 0x0001, MASTER 0x0100), 0x0A74
 * prompt, 0x00EA status.
 */
/*
 * Canary for "is the init + global table still in the sensor?". 0x0136 is
 * extclk_frequency_mhz in 8.8: the part powers up at 0x1800 (24.0 MHz) and
 * only s5k3lu_mode_global[] moves it to 0x1300 (19.0 MHz). No mode table and
 * no runtime control touches it, so one read tells whether the sensor was
 * reset since the init was written.
 *
 * The read MUST bypass the regmap cache -- see s5k3lu_init_alive().
 */
/*
 * The window/timing block, and the only thing that differs between the six
 * binned setfiles: 0x0340 FLL, 0x0342 LLP, 0x0344..0x034A the readout window,
 * 0x034C/0x034E the output size, 0x0350/0x0352 the increments. Checked against
 * the tables -- the six binned setfiles share 130 of their 140 addresses and
 * differ in exactly these ten.
 */
#define S5K3LU_WINDOW_FIRST		0x0340	/* page 0x4000 */
#define S5K3LU_WINDOW_LAST		0x0352
#define S5K3LU_WINDOW_REGS		10

#define S5K3LU_CANARY_ADDR		0x0136	/* page 0x4000, extclk_frequency_mhz */
#define S5K3LU_CANARY_VAL		0x1300	/* what s5k3lu_mode_global[] writes */

#define S5K3LU_PAGE_ADDR		0xFCFC
#define S5K3LU_PAGE_RAM			0x2000
#define S5K3LU_PAGE_API			0x4000

#define S5K3LU_DSYNC_IN_IDX_ADDR	0x0FA8	/* page 0x2000, 1 BYTE */
#define S5K3LU_DSYNC_OUT_IDX_ADDR	0x0FA9	/* page 0x2000, 1 BYTE */
#define S5K3LU_DSYNC_EN_ADDR		0x0A70	/* page 0x4000 */
#define S5K3LU_DSYNC_MODE_ADDR		0x0A72	/* page 0x4000 */
#define S5K3LU_DSYNC_PROMPT_ADDR	0x0A74	/* page 0x4000, self-clearing */
#define S5K3LU_DSYNC_STATUS_ADDR	0x00EA	/* page 0x4000, RO, 1 BYTE */

#define S5K3LU_DSYNC_SLAVE		0x0001
#define S5K3LU_DSYNC_MASTER		0x0100

/* Role as this driver names it, in dual_sync / nexell,dual-sync-role order. */
#define S5K3LU_DSYNC_ROLE_OFF		0
#define S5K3LU_DSYNC_ROLE_SLAVE		1
#define S5K3LU_DSYNC_ROLE_MASTER	2
#define S5K3LU_DSYNC_ST_SLAVE		BIT(0)
#define S5K3LU_DSYNC_ST_MASTER		BIT(4)

static const struct of_device_id s5k3lu_of_match[] = {
	{ .compatible = "samsung,s5k3lu",},
	{ },
};
MODULE_DEVICE_TABLE(of, s5k3lu_of_match);

/*
 * SENSOR_MODE_ID is required: with DTS use_sensor_mode_id, try_fmt takes the
 * mode only from this control; without it every S_FMT silently falls back to
 * mode 0.
 */
static const u32 ctrl_cid_list[] = {
	TEGRA_CAMERA_CID_GAIN,
	TEGRA_CAMERA_CID_EXPOSURE,
	TEGRA_CAMERA_CID_FRAME_RATE,
	TEGRA_CAMERA_CID_SENSOR_MODE_ID,
};

struct s5k3lu {
	struct i2c_client	*i2c_client;
	const struct i2c_device_id *id;
	struct v4l2_subdev	*subdev;
	u32	frame_length;
	/*
	 * Current mode's LLP and FLL floor, latched in set_mode(); seeded with
	 * mode 0 at probe.
	 */
	u32	line_length;
	u32	frame_length_min;
	/*
	 * Current mode's pixel clock (Hz), latched in set_mode() from
	 * s5k3lu_mode_pix_clk[]. All line/ms/fps maths divides by it. Must
	 * match the DTS pix_clk_hz.
	 */
	u32	pix_clk_hz;
	/*
	 * y_output_size of the mode currently loaded. Only used to work out how
	 * many of the frame's lines are vertical blanking, which
	 * s5k3lu_set_frame_rate() has to bound -- see S5K3LU_MAX_VBLANK_US.
	 */
	u32	active_height;
	/*
	 * Coarse integration lines currently in 0x0202. Tracked so a frame-rate
	 * change can tell whether the exposure still fits the new frame --
	 * see s5k3lu_set_frame_rate(). 0 = nothing written yet.
	 */
	u32	coarse;
	/*
	 * Last requested exposure (us). Re-applied when set_frame_rate()
	 * changes LLP, since coarse lines then mean a different time. 0 = none
	 * yet.
	 */
	s64	exposure_val;
	bool	gain_limits_logged;
	/*
	 * Set once s5k3lu_mode_init + s5k3lu_mode_global have been written to
	 * this sensor. They are not rewritten per stream -- see s5k3lu_set_mode().
	 */
	bool	inited;
	/*
	 * Mode currently loaded in the sensor, or -1 when unknown (nothing
	 * written yet, a failed burst, or the init was just re-applied). Only
	 * used to decide whether the window-only fast path is legal.
	 */
	int	prev_mode;
	struct camera_common_data	*s_data;
	struct tegracam_device		*tc_dev;

	/*
	 * Manual gain controls, added to tegracam's handler after subdev
	 * register. manual_gain mirrors !auto_gain so set_gain() need not take
	 * the control lock.
	 */
	struct v4l2_ctrl	*ctrl_autogain;
	struct v4l2_ctrl	*ctrl_again;
	struct v4l2_ctrl	*ctrl_dgain;
	struct v4l2_ctrl	*ctrl_rbal;
	struct v4l2_ctrl	*ctrl_bbal;
	bool			manual_gain;

	/*
	 * CS camera-board temperature sensor (s5k3lu_temp.h), node A only:
	 * read-only control S5K3LU_CID_TEMPERATURE on its subdev and video node.
	 * temp_inited says whether temp may be touched at all.
	 */
	struct s5k3lu_temp	temp;
	struct v4l2_ctrl	*ctrl_temp;
	bool			temp_inited;

	/*
	 * serial_num from the calibration yaml on this node's board EEPROM, and
	 * the two-character family it starts with (L2 / L6), which picks the
	 * profile. Empty family = device tree defaults stand.
	 */
	char			calib_serial[24];
	char			stereo_family[4];
	bool			profile_applied;
	/*
	 * Defaults for the manual gain controls: the DT baseline, possibly
	 * replaced by a stereo profile before s5k3lu_gain_ctrls_init() creates
	 * the controls.
	 */
	bool			seed_manual_gain;
	u16			seed_again;
	u16			seed_dgain;

	/*
	 * 24AA128 calibration EEPROM on the board. Instantiated after the
	 * serdes is up (nothing behind the link answers before that) and torn
	 * down before the link is taken away. See s5k3lu_eeprom.h.
	 */
	struct s5k3lu_eeprom	eeprom;
	struct dentry		*debugfs_dir;
	struct nvmem_device	*nvmem;
	char			nvmem_name[32];

	/*
	 * GT24P64H inside the camera module -- the second EEPROM per camera.
	 * Same lifetime rules as the one above. mserial is its factory Serial
	 * ID, valid when mserial_ok.
	 */
	struct s5k3lu_eeprom	meeprom;
	struct nvmem_device	*mnvmem;
	char			mnvmem_name[40];
	char			debugfs_name[32];
	u8			mserial[S5K3LU_EEPROM_SERIAL_LEN];
	bool			mserial_ok;
	bool			mserial_attr;

	/*
	 * Digital gain channel mode and per-channel balance (x256, register
	 * order Gr, R, B, Gb).
	 */
	u8			dgain_mode_dt;	/* what the device tree said   */
	u8			dgain_mode;	/* what is in 0x020D right now */
	/*
	 * Dual Sync role for THIS sensor, from nexell,dual-sync-role. Per node
	 * because the working stereo arrangement is one master and one slave;
	 * the dual_sync module parameter can only override both at once.
	 */
	u8			dsync_role_dt;
	u16			dgain_bal[S5K3LU_DGAIN_CH_COUNT];
	bool			dgain_clamp_warned;
	/*
	 * Last values written to the dgain registers, so an unchanged write is
	 * skipped (AE keeps digital at x1; saves 12 of 16 transfers). Dropped
	 * whenever the mode table runs.
	 */
	u16			dgain_written[S5K3LU_DGAIN_CH_COUNT];
	u8			dgain_written_mode;
	bool			dgain_written_valid;
	/*
	 * How many I2C transfers to this sensor have had to be retried since
	 * probe. Not a statistic anybody wants -- it exists so a link that is
	 * quietly dropping transfers cannot hide behind the retry loop.
	 */
	unsigned int		i2c_retries;
};

static const struct regmap_config sensor_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.cache_type = REGCACHE_RBTREE,
};

static int test_mode;
module_param(test_mode, int, 0644);

/*
 * Digital stage ceiling as a multiplier; total = x16 analog x this. Default 4
 * (= DTS max_gain_val, x64). 1 disables digital gain.
 */
static int max_digital_gain = 4;
module_param(max_digital_gain, int, 0644);
MODULE_PARM_DESC(max_digital_gain,
	"Digital gain ceiling as a multiplier, 1..128 (default 4). Total gain "
	"= analog x16 * this. 1 disables digital gain.");

/*
 * Digital ceiling in x256 (= register code), clamped 1..128. The DIGITAL_GAIN
 * control range is fixed at probe; reload the module to move both.
 */
static inline u32 s5k3lu_dgain_cap(void)
{
	return (u32)clamp(max_digital_gain, 1, 128) * 256;
}

static int digital_gain_mode = -1;
module_param(digital_gain_mode, int, 0644);
MODULE_PARM_DESC(digital_gain_mode,
	"Override 0x020D: -1 = follow the device tree (default), 0 = one "
	"register drives all channels (ISP present), 1 = per-channel "
	"(raw pipeline, sensor-side white balance). Takes effect at the next "
	"set_mode(), i.e. the next stream start.");

/*
 * Stereo frame sync: sensor-to-sensor Dual Sync on GPIO_1, role per node from
 * nexell,dual-sync-role. Written only between the mode table and 0x0100 = 1.
 * The DES FSYNC is not used.
 */
static int dual_sync = -1;
module_param(dual_sync, int, 0644);
MODULE_PARM_DESC(dual_sync,
	"Override the per-sensor Dual Sync role: -1 = follow the device tree "
	"(default), 0 = off, 1 = slave, 2 = master. A module parameter is "
	"global, so anything but -1 forces BOTH sensors to the same role -- "
	"useful to switch the feature off, useless for real stereo sync, "
	"which needs one master and one slave. Set nexell,dual-sync-role in "
	"each node instead. Takes effect at the next stream start.");

static int sync_gpio = 1;
module_param(sync_gpio, int, 0644);
MODULE_PARM_DESC(sync_gpio,
	"Sensor GPIO pad carrying the sync pulse, 1..3 (default 1, measured "
	"on this board -- GPIO_2 and GPIO_3 are not connected).");

static int prompt_sync = 1;
module_param(prompt_sync, int, 0644);
MODULE_PARM_DESC(prompt_sync,
	"Slave only: after streaming starts, write 0x0A74 to snap to the "
	"master phase immediately instead of drifting into it (default 1).");

/*
 * Attempts per single-register write. AE rewrites exposure and gain every frame,
 * so a dropped transfer is a frame at the wrong brightness, and enough of them
 * take the sensor out of AE's control.
 */
#define S5K3LU_SINGLE_TRIES	4

/*
 * A hold left open is a sensor that ignores every later write, including the one
 * that would fix it, so the release earns more persistence than other registers.
 */
#define S5K3LU_HOLD_RELEASE_TRIES	3

/* Errors worth trying again. A NAK or a timeout may not repeat; -EINVAL will. */
static bool s5k3lu_i2c_retryable(int err)
{
	return err == -EREMOTEIO || err == -ETIMEDOUT ||
	       err == -EAGAIN || err == -EIO || err == -ENXIO;
}

static inline int s5k3lu_read_reg(struct camera_common_data *s_data,
				  u16 addr, u8 *val)
{
	int err = 0;
	u32 reg_val = 0;

	err = regmap_read(s_data->regmap, addr, &reg_val);
	*val = reg_val & 0xFF;

	return err;
}

static int s5k3lu_write_reg(struct camera_common_data *s_data,
			    u16 addr, u8 val)
{
	struct s5k3lu *priv = (struct s5k3lu *)s_data->priv;
	struct device *dev = s_data->dev;
	unsigned int attempts = 0;
	int err;

	do {
		if (attempts)
			usleep_range(200, 400);

		err = regmap_write(s_data->regmap, addr, val);
		attempts++;
	} while (err && s5k3lu_i2c_retryable(err) &&
		 attempts < S5K3LU_SINGLE_TRIES);

	/* NULL only if a write beat tegracam_set_privdata(); none does today. */
	if (priv)
		priv->i2c_retries += attempts - 1;

	if (err)
		dev_err(dev, "%s:i2c write failed, 0x%x = %x after %u attempts\n",
			__func__, addr, val, attempts);
	else if (attempts > 1)
		/*
		 * The retry hides the dev_err above, so warn here too -- a link
		 * dropping transfers must not look clean just because the second
		 * try landed.
		 */
		dev_warn_ratelimited(dev,
			"%s: 0x%x = %x took %u attempts (%u retries since probe) -- the GMSL control channel is dropping transfers\n",
			__func__, addr, val, attempts,
			priv ? priv->i2c_retries : 0);

	return err;
}

/*
 * The regmap is configured 8-bit wide, but S5K3LU registers are 16-bit: high
 * byte to addr, low byte to addr+1 (big-endian), matching the byte order
 * s5k3lu_write_table() uses for the mode tables.
 */
static int s5k3lu_write_reg16(struct camera_common_data *s_data,
			      u16 addr, u16 val)
{
	int err;

	err = s5k3lu_write_reg(s_data, addr, (val >> 8) & 0xFF);
	err |= s5k3lu_write_reg(s_data, addr + 1, val & 0xFF);

	return err;
}

static int s5k3lu_read_reg16(struct camera_common_data *s_data,
			     u16 addr, u16 *val)
{
	u8 hi = 0, lo = 0;
	int err;

	err = s5k3lu_read_reg(s_data, addr, &hi);
	if (err)
		return err;
	err = s5k3lu_read_reg(s_data, addr + 1, &lo);
	if (err)
		return err;

	*val = ((u16)hi << 8) | lo;

	return 0;
}

/*
 * Release the grouped parameter hold, retrying on top of the per-register retry.
 * Failing here freezes the sensor until some later release gets through, so it is
 * the one write worth paying extra latency for.
 */
static int s5k3lu_group_hold_release(struct camera_common_data *s_data)
{
	unsigned int attempts = 0;
	int err;

	do {
		if (attempts)
			usleep_range(200, 400);

		err = s5k3lu_write_reg16(s_data, S5K3LU_GROUP_HOLD_ADDR,
					 S5K3LU_GROUP_HOLD_OFF);
		attempts++;
	} while (err && attempts < S5K3LU_HOLD_RELEASE_TRIES);

	return err;
}

/*
 * Max bytes per I2C bulk write. regmap_util_write_table_16_as_8() is not used:
 * its 256-byte buffer guard never fires and the 2240-byte 0x81A0 run smashes
 * the stack.
 */
#define S5K3LU_BULK_MAX_BYTES	64

/* Attempts per bulk write (three retries); bounds the damage on a bad link. */
#define S5K3LU_BULK_TRIES	4

/*
 * Bulk write with retry: the GMSL control channel drops some transfers on a
 * weak link. Every retry is counted and logged by s5k3lu_write_table().
 */
static int s5k3lu_bulk_write_retry(struct s5k3lu *priv, u16 reg,
				   const u8 *buf, size_t count,
				   unsigned int *retries)
{
	struct camera_common_data *s_data = priv->s_data;
	int err = 0;
	int tries;

	for (tries = 0; tries < S5K3LU_BULK_TRIES; tries++) {
		if (tries) {
			usleep_range(200, 400);
			(*retries)++;
			priv->i2c_retries++;
		}

		err = regmap_bulk_write(s_data->regmap, reg, buf, count);
		if (!err)
			return 0;
		if (!s5k3lu_i2c_retryable(err))
			break;
	}

	return err;
}

static int s5k3lu_write_table(struct s5k3lu *priv,
			      const s5k3lu_reg table[])
{
	struct camera_common_data *s_data = priv->s_data;
	struct device *dev = s_data->dev;
	const s5k3lu_reg *next;
	u8 buf[S5K3LU_BULK_MAX_BYTES];
	unsigned int retries = 0;
	int range_start = -1;
	int count = 0;
	int err;

	for (next = table;; next++) {
		bool special = (next->addr == S5K3LU_TABLE_END) ||
			       (next->addr == S5K3LU_TABLE_WAIT_MS);

		/* Flush the open run if it ends here, or if buf is full. */
		if (count &&
		    (special ||
		     (int)next->addr != range_start + count ||
		     count + 2 > (int)sizeof(buf))) {
			err = s5k3lu_bulk_write_retry(priv, range_start, buf,
						      count, &retries);
			if (err) {
				dev_err(dev,
					"%s: bulk write failed at 0x%04x (%d bytes): %d, after %d attempts (%u retries in this table, %u since probe) -- the GMSL control channel is dropping transfers\n",
					__func__, range_start, count, err,
					S5K3LU_BULK_TRIES, retries,
					priv->i2c_retries);
				return err;
			}
			range_start = -1;
			count = 0;
		}

		if (next->addr == S5K3LU_TABLE_END)
			break;

		if (next->addr == S5K3LU_TABLE_WAIT_MS) {
			msleep_range(next->val);
			continue;
		}

		if (range_start == -1)
			range_start = next->addr;

		/* 16-bit register: high byte to addr, low byte to addr+1 */
		buf[count++] = (u8)(next->val >> 8);
		buf[count++] = (u8)(next->val & 0xFF);
	}

	/*
	 * Deliberately a warning, and deliberately every time. The table did
	 * get written, but only because the driver papered over a link that is
	 * losing transfers -- see s5k3lu_bulk_write_retry().
	 */
	if (retries)
		dev_warn(dev,
			 "%s: table needed %u I2C retries (%u since probe); the GMSL control channel to this sensor is dropping transfers\n",
			 __func__, retries, priv->i2c_retries);

	return 0;
}

static DEFINE_MUTEX(serdes_lock__);

/*
 * Serialises the two nodes' mode-table bursts: they share one I2C adapter and
 * reverse channel, and concurrent bursts multiply a weak link's error rate.
 */
static DEFINE_MUTEX(setmode_lock__);


/*
 * Serdes setup runs once for both nodes. It is deserializer-wide, and
 * re-running it resets the serializers, which stops the sensor MCLK and kills
 * that sensor.
 */
static bool serdes_done;
/*
 * Set by serdes setup (CS board only; always false on ES): the board EEPROM
 * is on physical link B, so link B carries node A's addresses (0x41/0x11/0x54,
 * VC0) and link A node B's. Valid once serdes_done.
 */
static bool serdes_swapped;
/* Probed nodes using the serdes; the last remove turns PoC off. */
static unsigned int serdes_users;

static int s5k3lu_gmsl_serdes_setup(struct s5k3lu *priv)
{
	int err;

	if (!priv || !priv->i2c_client)
		return -EINVAL;

	mutex_lock(&serdes_lock__);
	if (serdes_done) {
		mutex_unlock(&serdes_lock__);
		dev_dbg(&priv->i2c_client->dev,
			"serdes already brought up by the other node\n");
		return 0;
	}
	/*
	 * Self-contained MAX9296A + MAX96717 bring-up applied over the sensor's
	 * own I2C adapter (see s5k3lu_serdes.h).
	 */
	err = s5k3lu_serdes_setup(priv->i2c_client->adapter, &serdes_swapped);
	if (!err)
		serdes_done = true;
	mutex_unlock(&serdes_lock__);

	if (err)
		dev_err(&priv->i2c_client->dev,
			"%s: serdes setup failed (%d)\n", __func__, err);

	return err;
}

static void s5k3lu_gmsl_serdes_get(void)
{
	mutex_lock(&serdes_lock__);
	serdes_users++;
	mutex_unlock(&serdes_lock__);
}

/*
 * Cut PoC and return the deserializer to its strap address (CS board), so
 * the next driver -- either board's build -- starts from power-on state.
 * Called with serdes_lock__ held.
 */
static void s5k3lu_gmsl_serdes_release(struct s5k3lu *priv)
{
	struct i2c_adapter *adap = priv->i2c_client->adapter;

	if (s5k3lu_serdes_poc(adap, false))
		dev_warn(&priv->i2c_client->dev,
			 "could not turn camera PoC off\n");
	else
		dev_info(&priv->i2c_client->dev,
			 "camera PoC off; wait ~15 s before unplugging (the line discharges slowly)\n");
	s5k3lu_serdes_des_release(adap);
	serdes_done = false;
}

/*
 * Gate CSI off; the last node also cuts PoC, releases the deserializer and
 * clears serdes_done so a rebind powers the cameras up again.
 */
static void s5k3lu_gmsl_serdes_put(struct s5k3lu *priv)
{
	mutex_lock(&serdes_lock__);
	s5k3lu_serdes_reset(priv->i2c_client->adapter);
	if (serdes_users && --serdes_users == 0)
		s5k3lu_gmsl_serdes_release(priv);
	mutex_unlock(&serdes_lock__);
}

/*
 * Reboot/poweroff does not call remove: release the serdes here, once (the
 * first node to shut down does it; the other finds serdes_users at 0).
 */
static void s5k3lu_gmsl_serdes_shutdown(struct s5k3lu *priv)
{
	mutex_lock(&serdes_lock__);
	if (serdes_users) {
		s5k3lu_serdes_reset(priv->i2c_client->adapter);
		s5k3lu_gmsl_serdes_release(priv);
		serdes_users = 0;
	}
	mutex_unlock(&serdes_lock__);
}

static int s5k3lu_power_on(struct camera_common_data *s_data)
{
	int err = 0;
	struct camera_common_power_rail *pw = s_data->power;
	struct camera_common_pdata *pdata = s_data->pdata;
	struct device *dev = s_data->dev;

	dev_dbg(dev, "%s: power on\n", __func__);
	if (pdata && pdata->power_on) {
		err = pdata->power_on(pw);
		if (err)
			dev_err(dev, "%s failed.\n", __func__);
		else
			pw->state = SWITCH_ON;
		return err;
	}

	pw->state = SWITCH_ON;

	return 0;
}

static int s5k3lu_power_off(struct camera_common_data *s_data)
{
	int err = 0;
	struct camera_common_power_rail *pw = s_data->power;
	struct camera_common_pdata *pdata = s_data->pdata;
	struct device *dev = s_data->dev;

	dev_dbg(dev, "%s:\n", __func__);

	if (pdata && pdata->power_off) {
		err = pdata->power_off(pw);
		if (!err)
			goto power_off_done;
		else
			dev_err(dev, "%s failed.\n", __func__);
		return err;
	}

power_off_done:
	pw->state = SWITCH_OFF;

	return 0;
}

static int s5k3lu_power_get(struct tegracam_device *tc_dev)
{
	struct device *dev = tc_dev->dev;
	struct camera_common_data *s_data = tc_dev->s_data;
	struct camera_common_power_rail *pw = s_data->power;
	struct camera_common_pdata *pdata = s_data->pdata;
	struct clk *parent;
	int err = 0;

	if (!pdata) {
		dev_err(dev, "pdata missing\n");
		return -EFAULT;
	}

	/*
	 * No Tegra mclk (the serializer clocks the sensor); fetch one only if
	 * the DT names it.
	 */
	if (pdata->mclk_name) {
		pw->mclk = devm_clk_get(dev, pdata->mclk_name);
		if (IS_ERR(pw->mclk)) {
			dev_err(dev, "unable to get clock %s\n",
				pdata->mclk_name);
			return PTR_ERR(pw->mclk);
		}

		if (pdata->parentclk_name) {
			parent = devm_clk_get(dev, pdata->parentclk_name);
			if (IS_ERR(parent)) {
				dev_err(dev, "unable to get parent clock %s",
					pdata->parentclk_name);
			} else {
				err = clk_set_parent(pw->mclk, parent);
				if (err < 0)
					dev_dbg(dev,
						"%s failed to set parent clock %d\n",
						__func__, err);
			}
		}
	}

	pw->state = SWITCH_OFF;

	return err;
}

static int s5k3lu_power_put(struct tegracam_device *tc_dev)
{
	struct camera_common_data *s_data = tc_dev->s_data;
	struct camera_common_power_rail *pw = s_data->power;

	if (unlikely(!pw))
		return -EFAULT;

	return 0;
}

static int s5k3lu_set_group_hold(struct tegracam_device *tc_dev, bool val)
{
	/*
	 * No-op and unreachable (GROUP_HOLD is not in ctrl_cid_list[]). The
	 * hold is bracketed inside s5k3lu_write_dgain_code(); if this is
	 * implemented, drop that bracket.
	 */
	return 0;
}

/* ---- gain: register encoders (no policy) --------------------------------- */

/*
 * Gain register encoders. Gain is carried as x256 internally; analog 0x0204 is
 * x32 (>> 3), digital 0x020E is x256.
 */
static inline u16 s5k3lu_again_x256_to_code(u32 x256)
{
	return (u16)(x256 >> 3);
}

static inline u32 s5k3lu_again_code_to_x256(u16 code)
{
	return (u32)code << 3;
}

static int s5k3lu_write_again_code(struct camera_common_data *s_data, u16 code)
{
	code = clamp_t(u16, code, S5K3LU_AGAIN_CODE_MIN, S5K3LU_AGAIN_CODE_MAX);

	return s5k3lu_write_reg16(s_data, S5K3LU_ANALOG_GAIN_ADDR, code);
}

/*
 * Invalidate the dgain write cache after anything else writes those registers;
 * a stale cache silently skips the next write.
 */
static void s5k3lu_dgain_cache_drop(struct s5k3lu *priv)
{
	priv->dgain_written_valid = false;
}

/*
 * Write digital gain: mode 0 writes 0x020E only; mode 1 writes all four
 * channels x balance under group hold. Keep the smallest balance at 256 (the
 * floor is x1).
 */
static int s5k3lu_write_dgain_code(struct s5k3lu *priv, u16 code)
{
	struct camera_common_data *s_data = priv->s_data;
	u16 want[S5K3LU_DGAIN_CH_COUNT];
	int i, err = 0, rel, nch;

	code = clamp_t(u16, code, S5K3LU_DGAIN_CODE_MIN, S5K3LU_DGAIN_CODE_MAX);

	/*
	 * Work out every value first, then decide whether anything has to go on
	 * the wire.  Doing it in this order is what lets the balance and the
	 * mode be part of the comparison for free.
	 */
	nch = (priv->dgain_mode == S5K3LU_DGAIN_MODE_GLOBAL) ?
	      1 : S5K3LU_DGAIN_CH_COUNT;

	for (i = 0; i < nch; i++) {
		u32 v = (priv->dgain_mode == S5K3LU_DGAIN_MODE_GLOBAL) ?
			code :
			(u32)code * priv->dgain_bal[i] / S5K3LU_DGAIN_BAL_UNITY;

		if ((v < S5K3LU_DGAIN_CODE_MIN || v > S5K3LU_DGAIN_CODE_MAX) &&
		    !priv->dgain_clamp_warned) {
			priv->dgain_clamp_warned = true;
			dev_warn(s_data->dev,
				 "digital gain 0x%04x x balance[%d] 0x%04x = 0x%x is outside 0x%04x..0x%04x and was clamped; the channel ratio is no longer what the device tree asked for\n",
				 code, i, priv->dgain_bal[i], v,
				 S5K3LU_DGAIN_CODE_MIN, S5K3LU_DGAIN_CODE_MAX);
		}
		want[i] = clamp_t(u32, v, S5K3LU_DGAIN_CODE_MIN,
				  S5K3LU_DGAIN_CODE_MAX);
	}

	if (priv->dgain_written_valid &&
	    priv->dgain_written_mode == priv->dgain_mode &&
	    !memcmp(want, priv->dgain_written, nch * sizeof(want[0])))
		return 0;	/* already there -- 12 of 16 transfers saved */

	if (priv->dgain_mode == S5K3LU_DGAIN_MODE_GLOBAL) {
		err = s5k3lu_write_reg16(s_data, S5K3LU_DIGITAL_GAIN_ADDR,
					 want[0]);
		if (err) {
			s5k3lu_dgain_cache_drop(priv);
			return err;
		}
		priv->dgain_written[0] = want[0];
		priv->dgain_written_mode = priv->dgain_mode;
		priv->dgain_written_valid = true;
		return 0;
	}

	/*
	 * Group hold so all four channels land on one frame (no colour flash).
	 * Released unconditionally below.
	 */
	err = s5k3lu_write_reg16(s_data, S5K3LU_GROUP_HOLD_ADDR,
				 S5K3LU_GROUP_HOLD_ON);
	if (err) {
		dev_err(s_data->dev,
			"failed to enter grouped parameter hold (0x%04x)\n",
			S5K3LU_GROUP_HOLD_ADDR);
		s5k3lu_dgain_cache_drop(priv);
		return err;	/* nothing is held; safe to give up here */
	}

	for (i = 0; i < S5K3LU_DGAIN_CH_COUNT; i++)
		err |= s5k3lu_write_reg16(s_data,
					  S5K3LU_DIGITAL_GAIN_ADDR +
					  i * S5K3LU_DGAIN_CH_STRIDE, want[i]);

	/*
	 * Release even if a channel write failed. A half-written gain is a bad
	 * frame; a hold left open is a sensor that ignores every write from now
	 * on, including the one that would fix it.
	 */
	rel = s5k3lu_group_hold_release(s_data);
	if (rel)
		dev_err(s_data->dev,
			"failed to release grouped parameter hold (0x%04x) -- further register writes will be ignored by the sensor\n",
			S5K3LU_GROUP_HOLD_ADDR);

	if (err || rel) {
		s5k3lu_dgain_cache_drop(priv);
		return -EIO;
	}

	memcpy(priv->dgain_written, want, sizeof(want));
	priv->dgain_written_mode = priv->dgain_mode;
	priv->dgain_written_valid = true;

	return 0;
}

/*
 * Channel mode in force: module param if 0/1, else the DT. Re-evaluated at each
 * set_mode(); a change lands at the next stream start.
 */
static u8 s5k3lu_effective_dgain_mode(struct s5k3lu *priv)
{
	if (digital_gain_mode == S5K3LU_DGAIN_MODE_GLOBAL ||
	    digital_gain_mode == S5K3LU_DGAIN_MODE_PER_CH)
		return (u8)digital_gain_mode;

	if (digital_gain_mode != -1)
		dev_warn_once(&priv->i2c_client->dev,
			      "digital_gain_mode=%d is not -1/0/1, following the device tree\n",
			      digital_gain_mode);

	return priv->dgain_mode_dt;
}

/*
 * Program 0x020D (1 BYTE: never write_reg16) after every mode table and before
 * any gain write, in either mode, so the mode is never inherited.
 */
static int s5k3lu_write_dgain_mode(struct s5k3lu *priv)
{
	u8 want = s5k3lu_effective_dgain_mode(priv);
	int err;

	if (want != priv->dgain_mode)
		dev_info(&priv->i2c_client->dev,
			 "digital gain channel mode %u -> %u\n",
			 priv->dgain_mode, want);
	priv->dgain_mode = want;

	/*
	 * 0x020C = 0 first (1 BYTE): sensor-side gain split excludes mode 1 and
	 * this driver splits in software. Written because a warm part may hold
	 * an old value.
	 */
	err = s5k3lu_write_reg(priv->s_data, S5K3LU_DGAIN_TO_AGAIN_ADDR, 0x00);
	if (err) {
		dev_err(priv->s_data->dev,
			"failed to clear digital_to_analog_gain_control (0x020C)\n");
		return err;
	}

	err = s5k3lu_write_reg(priv->s_data, S5K3LU_DGAIN_MODE_ADDR,
			       priv->dgain_mode);
	if (err)
		dev_err(priv->s_data->dev,
			"failed to set digital_gain_mode (0x020D) = %u\n",
			priv->dgain_mode);

	return err;
}

/* ---- gain: distribution policy (pure function) --------------------------- */

/*
 * Split total gain (x256) into analog (filled to x16 first, AN 9.4) and digital
 * (remainder, x1..dcap). Pure function.
 */
static void s5k3lu_split_gain(u32 total, u32 dcap, u32 *again, u32 *dgain)
{
	u32 a, d, max_total;

	max_total = (u32)div_u64((u64)S5K3LU_MAX_AGAIN * dcap, 256);
	total = clamp(total, (u32)S5K3LU_MIN_AGAIN, max_total);

	a = min(total, (u32)S5K3LU_MAX_AGAIN);
	d = (u32)div_u64((u64)total * 256, a);
	d = clamp(d, (u32)S5K3LU_MIN_DGAIN, dcap);

	*again = a;
	*dgain = d;
}

/* ---- gain: the tegracam entry point -------------------------------------- */

/*
 * TEGRA_CAMERA_CID_GAIN: automatic split. Ignored while auto_gain = 0 (the
 * manual controls own the registers).
 */
static int s5k3lu_set_gain(struct tegracam_device *tc_dev, s64 val)
{
	struct s5k3lu *priv = (struct s5k3lu *)tegracam_get_privdata(tc_dev);
	struct camera_common_data *s_data = tc_dev->s_data;
	struct device *dev = tc_dev->dev;
	const struct sensor_mode_properties *mode =
		&s_data->sensor_props.sensor_modes[s_data->mode_prop_idx];
	u32 gain_factor = mode->control_properties.gain_factor;
	u32 total, again, dgain;
	u16 again_code, dgain_code;
	int err;

	if (gain_factor == 0)
		return -EINVAL;

	if (priv->manual_gain) {
		dev_dbg(dev, "%s: manual gain active, ignoring val %lld\n",
			__func__, val);
		return 0;
	}

	/* val is the total gain in gain_factor units -> x256 units. */
	total = (u32)div64_u64((u64)val * 256, gain_factor);

	s5k3lu_split_gain(total, s5k3lu_dgain_cap(), &again, &dgain);

	again_code = s5k3lu_again_x256_to_code(again);
	dgain_code = (u16)dgain;		/* x256 IS the register format */

	dev_dbg(dev,
		"%s: val %lld -> total x%u.%02u = analog x%u.%02u (0x%04x) * digital x%u.%02u (0x%04x)\n",
		__func__, val,
		total / 256, (total % 256) * 100 / 256,
		again / 256, (again % 256) * 100 / 256, again_code,
		dgain / 256, (dgain % 256) * 100 / 256, dgain_code);

	err = s5k3lu_write_again_code(s_data, again_code);
	if (err)
		return err;

	return s5k3lu_write_dgain_code(priv, dgain_code);
}

/*
 * Manual gain controls: auto_gain, analogue_gain (0x0204 code), digital_gain
 * (0x020E code), red/blue_balance (x256). Subdev node only; added after subdev
 * register.
 */

static int s5k3lu_apply_manual_gain(struct s5k3lu *priv)
{
	int err;

	err  = s5k3lu_write_again_code(priv->s_data,
				       (u16)priv->ctrl_again->val);
	err |= s5k3lu_write_dgain_code(priv, (u16)priv->ctrl_dgain->val);

	return err ? -EIO : 0;
}

static int s5k3lu_gain_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct tegracam_ctrl_handler *handler =
		container_of(ctrl->handler,
			     struct tegracam_ctrl_handler, ctrl_handler);
	struct tegracam_device *tc_dev = handler->tc_dev;
	struct s5k3lu *priv = (struct s5k3lu *)tegracam_get_privdata(tc_dev);
	struct camera_common_data *s_data = tc_dev->s_data;
	struct device *dev = tc_dev->dev;

	/*
	 * Mode flag and balance live in priv and track the control even while
	 * powered down.
	 */
	if (ctrl->id == V4L2_CID_AUTOGAIN) {
		priv->manual_gain = !ctrl->val;
		dev_dbg(dev, "%s: gain mode -> %s\n", __func__,
			priv->manual_gain ? "manual" : "auto");
	}

	if (ctrl->id == V4L2_CID_RED_BALANCE ||
	    ctrl->id == V4L2_CID_BLUE_BALANCE) {
		priv->dgain_bal[ctrl->id == V4L2_CID_RED_BALANCE ?
				S5K3LU_DGAIN_CH_R : S5K3LU_DGAIN_CH_B] =
			(u16)ctrl->val;
		priv->dgain_clamp_warned = false;
	}

	/*
	 * Registers are written only while powered; s5k3lu_apply_defaults()
	 * pushes stored values at stream start.
	 */
	if (!s_data->power || s_data->power->state != SWITCH_ON)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_AUTOGAIN:
		/*
		 * Manual applies now; returning to auto waits for the next
		 * CID_GAIN write (avoids a flash).
		 */
		return priv->manual_gain ? s5k3lu_apply_manual_gain(priv) : 0;

	case V4L2_CID_ANALOGUE_GAIN:
		if (!priv->manual_gain) {
			dev_dbg(dev,
				"%s: analogue_gain stored (0x%04x); set auto_gain=0 to apply\n",
				__func__, ctrl->val);
			return 0;
		}
		return s5k3lu_write_again_code(s_data, (u16)ctrl->val);

	case V4L2_CID_DIGITAL_GAIN:
		if (!priv->manual_gain) {
			dev_dbg(dev,
				"%s: digital_gain stored (0x%04x); set auto_gain=0 to apply\n",
				__func__, ctrl->val);
			return 0;
		}
		return s5k3lu_write_dgain_code(priv, (u16)ctrl->val);

	/*
	 * Balance applies in auto and manual mode, but only in dgain mode 1;
	 * registered in mode 0 too, where it is inert.
	 */
	case V4L2_CID_RED_BALANCE:
	case V4L2_CID_BLUE_BALANCE:
		/* priv->dgain_bal[] was already updated above. */
		if (priv->dgain_mode != S5K3LU_DGAIN_MODE_PER_CH) {
			dev_dbg(dev,
				"%s: balance stored (0x%04x); digital_gain_mode is %u, so it does nothing\n",
				__func__, ctrl->val, priv->dgain_mode);
			return 0;
		}

		/*
		 * Re-push the gain the sensor is already running so the new
		 * ratio takes effect now instead of at the next AE update.
		 */
		return s5k3lu_write_dgain_code(priv,
					       (u16)priv->ctrl_dgain->val);
	}

	return -EINVAL;
}

static const struct v4l2_ctrl_ops s5k3lu_gain_ctrl_ops = {
	.s_ctrl = s5k3lu_gain_s_ctrl,
};

/*
 * Camera-board temperature, milli-degC, read-only and volatile: every get
 * reads the part (at most once a second, see s5k3lu_temp.h). On the node that
 * carries the part, both its subdev and its video node (CS: video101):
 *   v4l2-ctl -d /dev/video101 --get-ctrl=camera_board_temperature
 * Outside tegracam's range (TEGRA_CAMERA_CID_BASE + 0..111).
 */
#define S5K3LU_CID_TEMPERATURE	(TEGRA_CAMERA_CID_BASE + 0x200)

static int s5k3lu_temp_g_volatile_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k3lu *priv = ctrl->priv;
	int mc = 0, err;

	/*
	 * Under serdes_lock__ and only while the serdes is up: during a
	 * bring-up or after release the deserializer sits at its 0x48 strap,
	 * the part's own address.
	 */
	mutex_lock(&serdes_lock__);
	err = serdes_done ? s5k3lu_temp_read_mc(&priv->temp, &mc) : -ENODEV;
	mutex_unlock(&serdes_lock__);

	if (!err)
		ctrl->val = mc;
	return err;
}

static const struct v4l2_ctrl_ops s5k3lu_temp_ctrl_ops = {
	.g_volatile_ctrl = s5k3lu_temp_g_volatile_ctrl,
};

static const struct v4l2_ctrl_config s5k3lu_temp_ctrl_cfg = {
	.ops	= &s5k3lu_temp_ctrl_ops,
	.id	= S5K3LU_CID_TEMPERATURE,
	.name	= "Camera Board Temperature",
	.type	= V4L2_CTRL_TYPE_INTEGER,
	.flags	= V4L2_CTRL_FLAG_READ_ONLY | V4L2_CTRL_FLAG_VOLATILE,
	.min	= S5K3LU_TEMP_MIN_MC,
	.max	= S5K3LU_TEMP_MAX_MC,
	.step	= 1,
	.def	= 0,
};

/*
 * After the serdes is up. CS only, node A only: a pair has one part, on the
 * board with the 24AA128, and node A's addresses (SER 0x41) always go to that
 * board. Never fails probe.
 */
static void s5k3lu_temp_setup(struct s5k3lu *priv)
{
#ifdef S5K3LU_BOARD_CS
	struct device *dev = &priv->i2c_client->dev;
	int err;

	if (priv->i2c_client->addr == S5K3LU_SENSOR_B_ADDR)
		return;

	err = s5k3lu_temp_init(dev, &priv->temp, priv->i2c_client->adapter,
			       S5K3LU_TEMP_ADDR, S5K3LU_SER_ADDR);
	if (err)
		dev_warn(dev, "temp: init failed (%d), continuing without temperature\n",
			 err);
	priv->temp_inited = true;
#endif
}

/*
 * Add the control. Called from the subdev's .registered, i.e. inside
 * tegracam_v4l2subdev_register(): the VI copies the subdev's controls to the
 * video node when the graph completes, right after, and never again -- a
 * control added after the register call exists on the subdev node only.
 * Once per subdev: a rebind (VI reload) calls .registered again.
 */
static int s5k3lu_temp_ctrl_init(struct s5k3lu *priv)
{
	struct v4l2_ctrl_handler *hdl = priv->s_data->ctrl_handler;
	struct device *dev = priv->tc_dev->dev;

	if (!priv->temp_inited || !priv->temp.present || priv->ctrl_temp)
		return 0;
	if (!hdl)
		return -EINVAL;

	priv->ctrl_temp = v4l2_ctrl_new_custom(hdl, &s5k3lu_temp_ctrl_cfg,
					       priv);
	if (hdl->error) {
		dev_err(dev, "failed to add the temperature control (%d)\n",
			hdl->error);
		return hdl->error;
	}

	dev_info(dev, "temperature control: camera_board_temperature (milli-degC, read-only), subdev and video node\n");
	return 0;
}

/* Before the serdes is released; the control stays until unregister. */
static void s5k3lu_temp_teardown(struct s5k3lu *priv)
{
	if (priv->temp_inited)
		s5k3lu_temp_release(&priv->temp);
}

/*
 * Set gain/exposure/frame_rate controls to their DTS defaults. tegracam's range
 * setup leaves them at MIN, which override_enable=1 would push (black frame).
 */
static void s5k3lu_seed_ctrl_defaults(struct s5k3lu *priv)
{
	static const u32 cids[] = {
		TEGRA_CAMERA_CID_GAIN,
		TEGRA_CAMERA_CID_EXPOSURE,
		TEGRA_CAMERA_CID_FRAME_RATE,
	};
	struct v4l2_ctrl_handler *hdl = priv->s_data->ctrl_handler;
	struct device *dev = priv->tc_dev->dev;
	unsigned int i;

	if (!hdl)
		return;

	for (i = 0; i < ARRAY_SIZE(cids); i++) {
		struct v4l2_ctrl *ctrl = v4l2_ctrl_find(hdl, cids[i]);
		int err;

		if (!ctrl)
			continue;

		err = v4l2_ctrl_s_ctrl_int64(ctrl, ctrl->default_value);
		if (err)
			dev_warn(dev,
				 "could not seed %s to its default %lld: %d\n",
				 ctrl->name, ctrl->default_value, err);
		else
			dev_dbg(dev, "%s seeded to DTS default %lld\n",
				ctrl->name, ctrl->default_value);
	}
}

/*
 * Add the manual gain controls; call after tegracam_v4l2subdev_register().
 * Failure is fatal: a handler error silently drops every later control.
 */
static int s5k3lu_gain_ctrls_init(struct s5k3lu *priv)
{
	struct v4l2_ctrl_handler *hdl = priv->s_data->ctrl_handler;
	struct device *dev = priv->tc_dev->dev;
	u32 dgain_max;

	if (!hdl) {
		dev_err(dev, "no v4l2 control handler\n");
		return -EINVAL;
	}

	/* Same ceiling the automatic split uses, as a register code. */
	dgain_max = clamp_t(u32, s5k3lu_dgain_cap(),
			    S5K3LU_DGAIN_CODE_MIN, S5K3LU_DGAIN_CODE_MAX);

	/* Defaults come from priv->seed_* (DT baseline or stereo profile). */
	priv->ctrl_autogain = v4l2_ctrl_new_std(hdl, &s5k3lu_gain_ctrl_ops,
						V4L2_CID_AUTOGAIN,
						0, 1, 1,
						priv->seed_manual_gain ? 0 : 1);

	/* Step 1: the analog code is linear in 1/32 steps (RO 0x0088 = 1). */
	priv->ctrl_again = v4l2_ctrl_new_std(hdl, &s5k3lu_gain_ctrl_ops,
					     V4L2_CID_ANALOGUE_GAIN,
					     S5K3LU_AGAIN_CODE_MIN,
					     S5K3LU_AGAIN_CODE_MAX,
					     1, priv->seed_again);

	/*
	 * Clamp the default to dgain_max: an out-of-range default sets
	 * hdl->error and drops the later controls.
	 */
	priv->ctrl_dgain = v4l2_ctrl_new_std(hdl, &s5k3lu_gain_ctrl_ops,
					     V4L2_CID_DIGITAL_GAIN,
					     S5K3LU_DGAIN_CODE_MIN,
					     dgain_max,
					     1, clamp_t(u32, priv->seed_dgain,
							S5K3LU_DGAIN_CODE_MIN,
							dgain_max));

	/*
	 * R/B balance x256, defaulted from the DT. Gr/Gb have no standard CID
	 * and keep their DT values.
	 */
	priv->ctrl_rbal = v4l2_ctrl_new_std(hdl, &s5k3lu_gain_ctrl_ops,
					    V4L2_CID_RED_BALANCE,
					    S5K3LU_DGAIN_BAL_MIN,
					    S5K3LU_DGAIN_BAL_MAX, 1,
					    priv->dgain_bal[S5K3LU_DGAIN_CH_R]);

	priv->ctrl_bbal = v4l2_ctrl_new_std(hdl, &s5k3lu_gain_ctrl_ops,
					    V4L2_CID_BLUE_BALANCE,
					    S5K3LU_DGAIN_BAL_MIN,
					    S5K3LU_DGAIN_BAL_MAX, 1,
					    priv->dgain_bal[S5K3LU_DGAIN_CH_B]);

	if (hdl->error) {
		int err = hdl->error;

		dev_err(dev, "failed to add manual gain controls (%d)\n", err);
		return err;
	}

	/*
	 * Mirror the control rather than hardcoding false. s5k3lu_gain_s_ctrl()
	 * is what normally keeps these two in step, and it is not called for a
	 * control's initial value.
	 */
	priv->manual_gain = priv->seed_manual_gain;

	dev_info(dev,
		 "gain controls on the SUBDEV node: analogue_gain 0x%04x..0x%04x, digital_gain 0x%04x..0x%04x, red/blue_balance %u..%u x256\n",
		 S5K3LU_AGAIN_CODE_MIN, S5K3LU_AGAIN_CODE_MAX,
		 S5K3LU_DGAIN_CODE_MIN, dgain_max,
		 S5K3LU_DGAIN_BAL_MIN, S5K3LU_DGAIN_BAL_MAX);

	dev_info(dev,
		 "gain defaults: auto_gain=%d, analogue_gain=0x%04x, digital_gain=0x%04x, red/blue_balance=%u/%u%s\n",
		 (int)priv->ctrl_autogain->default_value,
		 (u16)priv->ctrl_again->default_value,
		 (u16)priv->ctrl_dgain->default_value,
		 priv->dgain_bal[S5K3LU_DGAIN_CH_R],
		 priv->dgain_bal[S5K3LU_DGAIN_CH_B],
		 priv->profile_applied ? "  (stereo model profile)" : "");

	return 0;
}

/*
 * Log helpers: lines -> ms and FLL -> fps, as integer + hundredths, from the
 * current mode's LLP and pix_clk_hz.
 */
static inline u32 s5k3lu_ms_int(struct s5k3lu *priv, u32 lines)
{
	return (u32)((u64)lines * priv->line_length / (priv->pix_clk_hz / 1000));
}

static inline u32 s5k3lu_ms_frac(struct s5k3lu *priv, u32 lines)
{
	return (u32)((u64)lines * priv->line_length /
		     (priv->pix_clk_hz / 100000)) % 100;
}

static inline u32 s5k3lu_fps_int(struct s5k3lu *priv, u32 frame_length)
{
	if (!frame_length)
		return 0;
	return (u32)(priv->pix_clk_hz / priv->line_length / frame_length);
}

static inline u32 s5k3lu_fps_frac(struct s5k3lu *priv, u32 frame_length)
{
	if (!frame_length)
		return 0;
	return (u32)(priv->pix_clk_hz / priv->line_length * 100 /
		     frame_length) % 100;
}

/*
 * Frame rate: picks LLP and FLL for the requested rate, only slower than the
 * mode's native rate. DTS min/max_framerate set the control range at each
 * stream start.
 */
static int s5k3lu_set_exposure(struct tegracam_device *tc_dev, s64 val);

static int s5k3lu_set_frame_rate(struct tegracam_device *tc_dev, s64 val)
{
	struct s5k3lu *priv = (struct s5k3lu *)tegracam_get_privdata(tc_dev);
	struct camera_common_data *s_data = tc_dev->s_data;
	struct device *dev = tc_dev->dev;
	const struct sensor_mode_properties *mode =
		&s_data->sensor_props.sensor_modes[s_data->mode_prop_idx];
	u32 frame_dur_us;
	u32 frame_length;
	u32 line_length;
	u32 fll_default, llp_default, fll_floor;
	u64 period;
	u32 max_coarse;
	int err;

	if (val == 0)
		return -EINVAL;

	/* val = fps * framerate_factor  ->  frame duration in us */
	frame_dur_us = (u32)((u64)mode->control_properties.framerate_factor *
			     1000000ULL / (u64)val);

	/*
	 * Stretch LLP (as the vendor table does) rather than FLL, so vblank
	 * stays under S5K3LU_MAX_VBLANK_US; FLL is pulled toward active + 108
	 * when needed.
	 */
	period = (u64)priv->pix_clk_hz * frame_dur_us / 1000000ULL;

	fll_default = s5k3lu_mode_frame_length[s_data->mode_prop_idx];
	llp_default = s5k3lu_mode_line_length[s_data->mode_prop_idx];
	fll_floor = priv->active_height + S5K3LU_MIN_VBLANK_LINES;

	frame_length = fll_default;
	if (frame_dur_us > S5K3LU_MAX_VBLANK_US) {
		u32 fll_vb = (u32)((u64)priv->active_height * frame_dur_us /
				   (frame_dur_us - S5K3LU_MAX_VBLANK_US));

		if (frame_length > fll_vb)
			frame_length = fll_vb;
	}
	if (frame_length < fll_floor)
		frame_length = fll_floor;

	line_length = frame_length ? (u32)(period / frame_length) : llp_default;

	/*
	 * Faster than native is not possible: fall back to the mode table's
	 * LLP/FLL (the table LLP is a floor).
	 */
	if (line_length <= llp_default) {
		line_length = llp_default;
		frame_length = fll_default;
	}

	/*
	 * 0x0342 is 16-bit. Past this the requested rate simply cannot be
	 * reached; say so instead of wrapping into a much faster frame.
	 */
	if (line_length > S5K3LU_MAX_LINE_LENGTH) {
		dev_warn(dev,
			 "%s: %llu (x%u) needs LLP %u, capped at %u -- this mode cannot go that slow\n",
			 __func__, val, mode->control_properties.framerate_factor,
			 line_length, S5K3LU_MAX_LINE_LENGTH);
		line_length = S5K3LU_MAX_LINE_LENGTH;
	}

	if (frame_length > S5K3LU_MAX_FRAME_LENGTH) {
		dev_warn(dev,
			 "%s: %llu (x%u) needs FLL %u, capped at %u -> %u.%02u fps is the slowest this mode can do\n",
			 __func__, val, mode->control_properties.framerate_factor,
			 frame_length, S5K3LU_MAX_FRAME_LENGTH,
			 s5k3lu_fps_int(priv, S5K3LU_MAX_FRAME_LENGTH),
			 s5k3lu_fps_frac(priv, S5K3LU_MAX_FRAME_LENGTH));
		frame_length = S5K3LU_MAX_FRAME_LENGTH;
	}

	priv->frame_length = frame_length;
	max_coarse = frame_length - S5K3LU_COARSE_MARGIN;

	err = s5k3lu_write_reg16(s_data, S5K3LU_LINE_LENGTH_ADDR,
				 (u16)line_length);
	if (err)
		return err;
	err = s5k3lu_write_reg16(s_data, S5K3LU_FRAME_LENGTH_ADDR,
				 (u16)frame_length);
	if (err)
		return err;

	/*
	 * Everything that converts microseconds to lines divides by this, so it
	 * has to land before the exposure below is recomputed.
	 */
	if (line_length != priv->line_length) {
		priv->line_length = line_length;

		/*
		 * LLP changed, so re-apply the requested exposure: coarse lines
		 * now mean a different time.
		 */
		if (priv->exposure_val) {
			err = s5k3lu_set_exposure(tc_dev, priv->exposure_val);
			if (err)
				return err;
		}
	}

	dev_info(dev,
		 "frame rate -> %u.%02u fps (FLL %u), exposure ceiling now %u.%02u ms\n",
		 s5k3lu_fps_int(priv, frame_length),
		 s5k3lu_fps_frac(priv, frame_length),
		 frame_length,
		 s5k3lu_ms_int(priv, max_coarse),
		 s5k3lu_ms_frac(priv, max_coarse));

	/*
	 * Exposure is left alone when the frame grows (brightness must not
	 * move) and clamped only when it no longer fits. The control keeps the
	 * requested value.
	 */
	if (priv->coarse > max_coarse) {
		dev_info(dev,
			 "exposure %u.%02u ms does not fit this frame rate, cut to %u.%02u ms -- the image WILL get darker\n",
			 s5k3lu_ms_int(priv, priv->coarse),
			 s5k3lu_ms_frac(priv, priv->coarse),
			 s5k3lu_ms_int(priv, max_coarse),
			 s5k3lu_ms_frac(priv, max_coarse));

		priv->coarse = max_coarse;
		err = s5k3lu_write_reg16(s_data, S5K3LU_EXPO_LONG_ADDR,
					 (u16)max_coarse);
	}

	return err;
}

static int s5k3lu_set_exposure(struct tegracam_device *tc_dev, s64 val)
{
	struct s5k3lu *priv = (struct s5k3lu *)tegracam_get_privdata(tc_dev);
	struct camera_common_data *s_data = tc_dev->s_data;
	struct device *dev = tc_dev->dev;
	const struct sensor_mode_properties *mode =
		&s_data->sensor_props.sensor_modes[s_data->mode_prop_idx];
	u32 expo_factor = mode->control_properties.exposure_factor;
	u32 coarse, max_coarse, requested;
	u64 num;

	if (expo_factor == 0)
		return -EINVAL;
	if (priv->frame_length == 0)
		priv->frame_length = priv->frame_length_min;

	/*
	 * coarse = (T x PCLK - fine) / LLP (DS 5.4.1). num is pixels x 1e9, so
	 * fine is scaled by 1e9 too. Worst case 1 s at 960 MHz fits in u64.
	 */
	num = (u64)val * 1000000000ULL / expo_factor;	/* exposure in ns */
	num *= priv->pix_clk_hz;			/* -> pixels x 1e9   */
	if (num > (u64)S5K3LU_FINE_INTEG * 1000000000ULL)
		num -= (u64)S5K3LU_FINE_INTEG * 1000000000ULL;
	coarse = (u32)(num / priv->line_length / 1000000000ULL);

	/*
	 * Clamp inside the current frame. An exposure longer than the frame
	 * makes the sensor stretch the frame instead, which shows up as a
	 * silent frame-rate drop rather than as an error.
	 */
	max_coarse = priv->frame_length - S5K3LU_COARSE_MARGIN;
	requested = coarse;
	if (coarse < S5K3LU_COARSE_MIN)
		coarse = S5K3LU_COARSE_MIN;
	if (coarse > max_coarse)
		coarse = max_coarse;

	/*
	 * A clamp changes the brightness of every frame that follows, so say so
	 * at info level rather than dev_dbg. Rate-limited because an AE loop
	 * sitting on the ceiling would otherwise fill the log.
	 */
	if (coarse != requested)
		dev_info_ratelimited(dev,
			"exposure %lld -> %u lines (%u.%02u ms): clamped by %s\n",
			val, coarse,
			s5k3lu_ms_int(priv, coarse),
			s5k3lu_ms_frac(priv, coarse),
			coarse == max_coarse ? "the frame length (FLL)"
					     : "EIT_MIN");
	else
		dev_dbg(dev, "%s: val %lld -> coarse %u lines (FLL %u)\n",
			__func__, val, coarse, priv->frame_length);

	/* What is actually in 0x0202, for s5k3lu_set_frame_rate(). */
	priv->coarse = coarse;
	priv->exposure_val = val;

	return s5k3lu_write_reg16(s_data, S5K3LU_EXPO_LONG_ADDR, (u16)coarse);
}

static struct tegracam_ctrl_ops s5k3lu_ctrl_ops = {
	.numctrls = ARRAY_SIZE(ctrl_cid_list),
	.ctrl_cid_list = ctrl_cid_list,
	.set_gain = s5k3lu_set_gain,
	.set_exposure = s5k3lu_set_exposure,
	.set_frame_rate = s5k3lu_set_frame_rate,
	.set_group_hold = s5k3lu_set_group_hold,
};

static struct camera_common_pdata
*s5k3lu_parse_dt(struct tegracam_device *tc_dev)
{
	struct device *dev = tc_dev->dev;
	struct device_node *node = dev->of_node;
	struct camera_common_pdata *board_priv_pdata;
	const struct of_device_id *match;
	int err;

	if (!node)
		return NULL;

	match = of_match_device(s5k3lu_of_match, dev);
	if (!match) {
		dev_err(dev, "Failed to find matching dt id\n");
		return NULL;
	}

	board_priv_pdata = devm_kzalloc(dev,
		sizeof(*board_priv_pdata), GFP_KERNEL);
	if (!board_priv_pdata)
		return NULL;

	err = of_property_read_string(node, "mclk",
				      &board_priv_pdata->mclk_name);
	if (err)
		dev_dbg(dev, "mclk not in DT (expected: the serializer clocks the sensor)\n");

	/*
	 * has-eeprom/eeprom-addr (board 24AA128) are parsed here, not by
	 * camera_common. eeprom-addr must be the host alias 0x54/0x55, never
	 * 0x50 (both modules answer there).
	 */
	board_priv_pdata->has_eeprom =
		of_property_read_bool(node, "has-eeprom");
	if (board_priv_pdata->has_eeprom) {
		if (of_property_read_u32(node, "eeprom-addr",
					 &board_priv_pdata->eeprom_id_addr))
			board_priv_pdata->eeprom_id_addr = 0;

		if (board_priv_pdata->eeprom_id_addr == S5K3LU_EEPROM_PHYS) {
			dev_err(dev,
				"eeprom-addr is the physical 0x%02x; it must be the translated host alias (0x%02x link A / 0x%02x link B), or both modules' EEPROMs answer together\n",
				S5K3LU_EEPROM_PHYS, S5K3LU_EEPROM_A_ADDR,
				S5K3LU_EEPROM_B_ADDR);
			return NULL;
		}
	}

	return board_priv_pdata;
}

/*
 * Dual Sync role in force: module param if 0..2, else the DT. Re-evaluated at
 * each set_mode().
 */
static u8 s5k3lu_effective_dsync_role(struct s5k3lu *priv)
{
	if (dual_sync >= S5K3LU_DSYNC_ROLE_OFF &&
	    dual_sync <= S5K3LU_DSYNC_ROLE_MASTER)
		return (u8)dual_sync;

	if (dual_sync != -1)
		dev_warn_once(&priv->i2c_client->dev,
			      "dual_sync=%d is not -1/0/1/2, following the device tree\n",
			      dual_sync);

	return priv->dsync_role_dt;
}

static const char *s5k3lu_dsync_role_name(u8 role)
{
	switch (role) {
	case S5K3LU_DSYNC_ROLE_MASTER:	return "MASTER";
	case S5K3LU_DSYNC_ROLE_SLAVE:	return "SLAVE";
	default:			return "off";
	}
}

/*
 * nexell,dual-sync-role = "master" | "slave" | "off"; absent = off. Stereo
 * needs one of each, both on GPIO_1.
 */
static void s5k3lu_parse_dsync_dt(struct s5k3lu *priv)
{
	struct device *dev = &priv->i2c_client->dev;
	struct device_node *node = dev->of_node;
	const char *role = NULL;

	priv->dsync_role_dt = S5K3LU_DSYNC_ROLE_OFF;

	if (!node || of_property_read_string(node, "nexell,dual-sync-role",
					     &role))
		return;

	if (!strcmp(role, "master"))
		priv->dsync_role_dt = S5K3LU_DSYNC_ROLE_MASTER;
	else if (!strcmp(role, "slave"))
		priv->dsync_role_dt = S5K3LU_DSYNC_ROLE_SLAVE;
	else if (strcmp(role, "off"))
		dev_warn(dev,
			 "nexell,dual-sync-role = \"%s\" is not master/slave/off, treating as off\n",
			 role);

	dev_info(dev, "dual sync role from device tree: %s\n",
		 s5k3lu_dsync_role_name(priv->dsync_role_dt));
}

/*
 * DT: nexell,isp-bypass selects dgain mode 1 (no ISP, sensor-side WB); absent =
 * mode 0. nexell,digital-gain-balance <Gr R B Gb> x256 is read only in mode 1.
 */
static void s5k3lu_parse_gain_dt(struct s5k3lu *priv)
{
	struct device *dev = &priv->i2c_client->dev;
	struct device_node *node = dev->of_node;
	u32 bal[S5K3LU_DGAIN_CH_COUNT];
	int i, err;

	for (i = 0; i < S5K3LU_DGAIN_CH_COUNT; i++)
		priv->dgain_bal[i] = S5K3LU_DGAIN_BAL_UNITY;

	/*
	 * Gain control seeds: automatic split, x1 (zero is out of range for
	 * both codes). A stereo profile may replace them.
	 */
	priv->seed_manual_gain = false;
	priv->seed_again = S5K3LU_AGAIN_CODE_DEF;
	priv->seed_dgain = S5K3LU_DGAIN_CODE_DEF;

	priv->dgain_mode_dt =
		(node && of_property_read_bool(node, "nexell,isp-bypass"))
			? S5K3LU_DGAIN_MODE_PER_CH
			: S5K3LU_DGAIN_MODE_GLOBAL;
	priv->dgain_mode = s5k3lu_effective_dgain_mode(priv);

	/*
	 * Balance is read only when the DT selects mode 1; a param-forced mode
	 * 1 stays at unity.
	 */
	if (priv->dgain_mode_dt == S5K3LU_DGAIN_MODE_GLOBAL) {
		dev_info(dev,
			 "digital gain: mode %u, %s\n", priv->dgain_mode,
			 priv->dgain_mode == S5K3LU_DGAIN_MODE_GLOBAL
			 ? "one register drives all channels (ISP present)"
			 : "per-channel forced by the module param, unity balance");
		return;
	}

	err = node ? of_property_read_u32_array(node,
						"nexell,digital-gain-balance",
						bal, S5K3LU_DGAIN_CH_COUNT)
		   : -EINVAL;
	if (!err) {
		for (i = 0; i < S5K3LU_DGAIN_CH_COUNT; i++) {
			if (bal[i] < S5K3LU_DGAIN_BAL_MIN ||
			    bal[i] > S5K3LU_DGAIN_BAL_MAX) {
				dev_warn(dev,
					 "nexell,digital-gain-balance[%d] = %u out of range %u..%u, using unity for all channels\n",
					 i, bal[i], S5K3LU_DGAIN_BAL_MIN,
					 S5K3LU_DGAIN_BAL_MAX);
				return;
			}
		}
		for (i = 0; i < S5K3LU_DGAIN_CH_COUNT; i++)
			priv->dgain_bal[i] = (u16)bal[i];
	}

	dev_info(dev,
		 "digital gain: mode %u, per-channel (no ISP). balance Gr/R/B/Gb = 0x%04x/0x%04x/0x%04x/0x%04x%s\n",
		 priv->dgain_mode,
		 priv->dgain_bal[0], priv->dgain_bal[1],
		 priv->dgain_bal[2], priv->dgain_bal[3],
		 err ? "  (nexell,digital-gain-balance absent -- unity)" : "");
}

/*
 * Log the sensor's RO gain limits once (diagnostic; settles the x16 vs x32 doc
 * conflict). Runs from set_mode() because it needs page 0x4000.
 */
static void s5k3lu_log_gain_limits(struct tegracam_device *tc_dev)
{
	struct s5k3lu *priv = (struct s5k3lu *)tegracam_get_privdata(tc_dev);
	struct camera_common_data *s_data = tc_dev->s_data;
	struct device *dev = tc_dev->dev;
	u16 gmin = 0, gmax = 0, gstep = 0;
	u16 dmin, dmax, dstep;
	u8 dmode, dconv;
	int err;

	if (priv->gain_limits_logged)
		return;

	err  = s5k3lu_read_reg16(s_data, S5K3LU_RD_AGAIN_MIN_ADDR, &gmin);
	err |= s5k3lu_read_reg16(s_data, S5K3LU_RD_AGAIN_MAX_ADDR, &gmax);
	err |= s5k3lu_read_reg16(s_data, S5K3LU_RD_AGAIN_STEP_ADDR, &gstep);
	if (err) {
		dev_dbg(dev, "%s: could not read gain limits\n", __func__);
		return;
	}

	priv->gain_limits_logged = true;

	/* code / 32 = gain, so print the integer part and 1/32 remainder */
	dev_info(dev,
		 "analog gain limits from sensor: min 0x%04x (x%u.%02u), max 0x%04x (x%u.%02u), step 0x%04x; driver ceiling x%u\n",
		 gmin, gmin / 32, (gmin % 32) * 100 / 32,
		 gmax, gmax / 32, (gmax % 32) * 100 / 32,
		 gstep, S5K3LU_MAX_AGAIN / 256);

	if (gmax > (S5K3LU_MAX_AGAIN >> 3))
		dev_info(dev,
			 "sensor reports a higher max gain than S5K3LU_MAX_AGAIN allows; see the comment on it before raising the ceiling (DTS max_gain_val must move too)\n");

	/* --- digital gain: RO caps (x256 scale) and the two mode bytes --- */
	dmin = dmax = dstep = 0;
	dmode = dconv = 0;
	err  = s5k3lu_read_reg16(s_data, S5K3LU_RD_DGAIN_MIN_ADDR, &dmin);
	err |= s5k3lu_read_reg16(s_data, S5K3LU_RD_DGAIN_MAX_ADDR, &dmax);
	err |= s5k3lu_read_reg16(s_data, S5K3LU_RD_DGAIN_STEP_ADDR, &dstep);
	/* 0x020C / 0x020D are ONE byte each -- 8-bit reads only. */
	err |= s5k3lu_read_reg(s_data, S5K3LU_DGAIN_TO_AGAIN_ADDR, &dconv);
	err |= s5k3lu_read_reg(s_data, S5K3LU_DGAIN_MODE_ADDR, &dmode);
	if (err) {
		dev_dbg(dev, "%s: could not read digital gain limits\n", __func__);
		return;
	}

	dev_info(dev,
		 "digital gain limits from sensor: min 0x%04x (x%u), max 0x%04x (x%u), step 0x%04x; mode 0x%02x, d2a 0x%02x; driver ceiling x%d\n",
		 dmin, dmin / 256, dmax, dmax / 256, dstep,
		 dmode, dconv, clamp(max_digital_gain, 1, 128));

	/*
	 * 0x020D must read back as set (else wrong page); 0x020C must be 0
	 * (else the sensor re-splits the gain).
	 */
	if (dmode != priv->dgain_mode)
		dev_warn(dev,
			 "digital_gain_mode (0x020D) reads 0x%02x but this driver set %u; the write did not stick (wrong page?) and the channels are not being driven as configured\n",
			 dmode, priv->dgain_mode);
	if (dconv != 0)
		dev_warn(dev,
			 "digital_to_analog_gain_control (0x020C) = 0x%02x, expected 0; the sensor will redistribute the gain split this driver computed\n",
			 dconv);
}

/*
 * Set this sensor's Dual Sync role. Must run after the mode table and before
 * streaming (mid-stream writes give no pulse). Order: GPIO index, role, enable.
 * Off writes the disable.
 */
static int s5k3lu_dual_sync_apply(struct tegracam_device *tc_dev)
{
	struct s5k3lu *priv = (struct s5k3lu *)tegracam_get_privdata(tc_dev);
	struct camera_common_data *s_data = tc_dev->s_data;
	struct device *dev = tc_dev->dev;
	u8 role = s5k3lu_effective_dsync_role(priv);
	bool master = (role == S5K3LU_DSYNC_ROLE_MASTER);
	int err;

	if (role == S5K3LU_DSYNC_ROLE_OFF) {
		err  = s5k3lu_write_reg16(s_data, S5K3LU_PAGE_ADDR,
					  S5K3LU_PAGE_API);
		err |= s5k3lu_write_reg16(s_data, S5K3LU_DSYNC_EN_ADDR, 0x0000);
		err |= s5k3lu_write_reg16(s_data, S5K3LU_DSYNC_MODE_ADDR,
					  0x0000);
		if (err)
			dev_warn(dev, "%s: could not disable dual sync (%d)\n",
				 __func__, err);
		return 0;
	}

	if (sync_gpio < 1 || sync_gpio > 3) {
		dev_err(dev, "sync_gpio=%d out of range, must be 1..3\n",
			sync_gpio);
		return -EINVAL;
	}

	/* GPIO index: internal RAM page, and these two are BYTE registers. */
	err  = s5k3lu_write_reg16(s_data, S5K3LU_PAGE_ADDR, S5K3LU_PAGE_RAM);
	err |= s5k3lu_write_reg(s_data,
				master ? S5K3LU_DSYNC_OUT_IDX_ADDR
				       : S5K3LU_DSYNC_IN_IDX_ADDR,
				(u8)sync_gpio);
	err |= s5k3lu_write_reg16(s_data, S5K3LU_PAGE_ADDR, S5K3LU_PAGE_API);

	/* Role, then enable. */
	err |= s5k3lu_write_reg16(s_data, S5K3LU_DSYNC_MODE_ADDR,
				  master ? S5K3LU_DSYNC_MASTER
					 : S5K3LU_DSYNC_SLAVE);
	err |= s5k3lu_write_reg16(s_data, S5K3LU_DSYNC_EN_ADDR, 0x0001);
	if (err) {
		dev_err(dev, "%s: dual sync setup failed (%d)\n", __func__, err);
		return err;
	}

	dev_info(dev, "dual sync: %s on GPIO_%d (%s)\n",
		 s5k3lu_dsync_role_name(role), sync_gpio,
		 dual_sync == -1 ? "device tree" : "dual_sync override");

	return 0;
}

/*
 * Log 0x00EA once streaming (it reads 0 before 0x0100 = 1). bit0 slave, bit4
 * master. It only says enabled, not that edges arrive.
 */
static void s5k3lu_dual_sync_confirm(struct tegracam_device *tc_dev)
{
	struct s5k3lu *priv = (struct s5k3lu *)tegracam_get_privdata(tc_dev);
	struct camera_common_data *s_data = tc_dev->s_data;
	u8 role = s5k3lu_effective_dsync_role(priv);
	u8 st = 0;
	bool armed;

	if (role == S5K3LU_DSYNC_ROLE_OFF)
		return;
	if (s5k3lu_read_reg(s_data, S5K3LU_DSYNC_STATUS_ADDR, &st))
		return;

	armed = st & (role == S5K3LU_DSYNC_ROLE_MASTER ? S5K3LU_DSYNC_ST_MASTER
						       : S5K3LU_DSYNC_ST_SLAVE);
	if (armed)
		dev_info(tc_dev->dev, "dual sync: %s armed, 0x00EA = 0x%02x\n",
			 s5k3lu_dsync_role_name(role), st);
	else
		dev_warn(tc_dev->dev,
			 "dual sync: %s did NOT arm, 0x00EA = 0x%02x -- the writes went to the wrong page\n",
			 s5k3lu_dsync_role_name(role), st);
}

/*
 * Slave only: 0x0A74 snaps to the master phase now. Self-clearing; 0 on
 * readback is normal.
 */
static void s5k3lu_dual_sync_prompt(struct tegracam_device *tc_dev)
{
	struct s5k3lu *priv = (struct s5k3lu *)tegracam_get_privdata(tc_dev);
	struct camera_common_data *s_data = tc_dev->s_data;

	int err;

	if (s5k3lu_effective_dsync_role(priv) != S5K3LU_DSYNC_ROLE_SLAVE ||
	    !prompt_sync)
		return;

	/* The page should already be 0x4000 here; do not rely on it. */
	err  = s5k3lu_write_reg16(s_data, S5K3LU_PAGE_ADDR, S5K3LU_PAGE_API);
	err |= s5k3lu_write_reg16(s_data, S5K3LU_DSYNC_PROMPT_ADDR, 0x0001);
	if (err)
		dev_warn(tc_dev->dev, "%s: prompt sync write failed\n",
			 __func__);
}

/* Every mode but 4000x3000 runs 2x2 binning and shares one setfile shape. */
static bool s5k3lu_mode_binned(int mode)
{
	return mode >= 0 && mode < S5K3LU_MODE_START_STREAM &&
	       mode != S5K3LU_MODE_4000X3000;
}

/*
 * Write only the window/timing block of a binned setfile, pulled straight out
 * of the full table so there is no second copy of the values to keep in sync.
 *
 * Legal only for a binned -> binned change: the other 130 registers are
 * identical across those six tables, so they are already in the part. That
 * turns ~101 bulk transactions into 2 (0x0340..0x034E is contiguous, so is
 * 0x0350..0x0352), which is the bulk of a mode change over GMSL.
 *
 * Returns -ENOENT if the table does not look the way this path assumes, so the
 * caller falls back to writing all of it. That is the guard against someone
 * adding a per-mode register outside the window block.
 */
static int s5k3lu_write_window(struct s5k3lu *priv, const s5k3lu_reg *tbl)
{
	s5k3lu_reg win[S5K3LU_WINDOW_REGS + 2];
	u16 page = 0;
	int n = 1;

	win[0].addr = S5K3LU_PAGE_ADDR;
	win[0].val = S5K3LU_PAGE_API;

	for (; tbl->addr != S5K3LU_TABLE_END; tbl++) {
		if (tbl->addr == S5K3LU_PAGE_ADDR) {
			page = tbl->val;
			continue;
		}
		if (tbl->addr == S5K3LU_TABLE_WAIT_MS)
			return -ENOENT;	/* a wait in here means the shape changed */
		if (page != S5K3LU_PAGE_API)
			continue;
		if (tbl->addr < S5K3LU_WINDOW_FIRST ||
		    tbl->addr > S5K3LU_WINDOW_LAST)
			continue;
		if (n > S5K3LU_WINDOW_REGS)
			return -ENOENT;
		win[n++] = *tbl;
	}

	if (n != S5K3LU_WINDOW_REGS + 1)
		return -ENOENT;

	win[n].addr = S5K3LU_TABLE_END;
	win[n].val = 0;

	return s5k3lu_write_table(priv, win);
}

static bool s5k3lu_init_alive(struct s5k3lu *priv)
{
	struct camera_common_data *s_data = priv->s_data;
	u16 val = 0;

	if (!priv->inited)
		return false;
	if (s5k3lu_write_reg16(s_data, S5K3LU_PAGE_ADDR, S5K3LU_PAGE_API))
		return false;

	regcache_drop_region(s_data->regmap, S5K3LU_CANARY_ADDR,
			     S5K3LU_CANARY_ADDR + 1);

	if (s5k3lu_read_reg16(s_data, S5K3LU_CANARY_ADDR, &val))
		return false;

	return val == S5K3LU_CANARY_VAL;
}

static int s5k3lu_set_mode(struct tegracam_device *tc_dev)
{
	struct s5k3lu *priv = (struct s5k3lu *)tegracam_get_privdata(tc_dev);
	struct camera_common_data *s_data = tc_dev->s_data;
	struct device *dev = tc_dev->dev;
	const struct of_device_id *match;
	int err;

	match = of_match_device(s5k3lu_of_match, dev);
	if (!match) {
		dev_err(dev, "Failed to find matching dt id\n");
		return -EINVAL;
	}

	/*
	 * mode_prop_idx is used directly as the mode_table[] index; reject
	 * indices past the real modes (the tail entries are START/STOP tables).
	 */
	if (s_data->mode_prop_idx < 0 ||
	    s_data->mode_prop_idx >= S5K3LU_MODE_START_STREAM) {
		dev_err(dev,
			"mode_prop_idx %d has no mode table (driver knows %d mode(s)); DTS and s5k3lu_mode_tbls.h are out of sync",
			s_data->mode_prop_idx, S5K3LU_MODE_START_STREAM);
		return -EINVAL;
	}

	/*
	 * Hold setmode_lock__ for the whole burst so the other node cannot
	 * interleave.
	 */
	mutex_lock(&setmode_lock__);

	/*
	 * The table rewrites 0x020E..0x0214: drop the dgain cache before
	 * writing.
	 */
	s5k3lu_dgain_cache_drop(priv);

	if (!s5k3lu_init_alive(priv)) {
		if (priv->inited)
			dev_warn(dev,
				 "sensor lost its init (0x%04x != 0x%04x); re-applying init + global\n",
				 S5K3LU_CANARY_ADDR, S5K3LU_CANARY_VAL);
		priv->inited = false;
		priv->prev_mode = -1;	/* nothing is loaded after a reset */

		/*
		 * Whatever the cache holds describes a sensor that is no
		 * longer there. Drop it so nothing in the burst below can be
		 * elided against a stale entry.
		 */
		regcache_drop_region(s_data->regmap, 0x0000, 0xFFFF);

		err = s5k3lu_write_table(priv, s5k3lu_mode_init);
		if (!err)
			err = s5k3lu_write_table(priv, s5k3lu_mode_global);
		if (err)
			goto out;

		priv->inited = true;
	}

	/*
	 * Binned -> binned only has to move the window block; everything else
	 * in those six setfiles is already in the part. Anything involving
	 * 4000x3000, or a first mode after init, writes the whole table.
	 */
	err = -ENOENT;
	if (s5k3lu_mode_binned(priv->prev_mode) &&
	    s5k3lu_mode_binned(s_data->mode_prop_idx))
		err = s5k3lu_write_window(priv,
					  mode_table[s_data->mode_prop_idx]);
	if (err == -ENOENT)
		err = s5k3lu_write_table(priv,
					 mode_table[s_data->mode_prop_idx]);
	if (err) {
		priv->prev_mode = -1;
		goto out;
	}
	priv->prev_mode = s_data->mode_prop_idx;

	/*
	 * Latch the mode's LLP/FLL/height/PCLK before any exposure or
	 * frame-rate write.
	 */
	priv->line_length = s5k3lu_mode_line_length[s_data->mode_prop_idx];
	priv->frame_length_min = s5k3lu_mode_frame_length[s_data->mode_prop_idx];
	priv->frame_length = priv->frame_length_min;
	priv->active_height = s5k3lu_frmfmt[s_data->mode_prop_idx].size.height;
	/* Per-mode pixel clock; must equal the mode's DTS pix_clk_hz. */
	priv->pix_clk_hz = s5k3lu_mode_pix_clk[s_data->mode_prop_idx];

	dev_dbg(dev, "mode %d: %ux%u, LLP %u, FLL %u -> %u.%02u fps\n",
		s_data->mode_prop_idx,
		s5k3lu_frmfmt[s_data->mode_prop_idx].size.width,
		s5k3lu_frmfmt[s_data->mode_prop_idx].size.height,
		priv->line_length, priv->frame_length,
		s5k3lu_fps_int(priv, priv->frame_length),
		s5k3lu_fps_frac(priv, priv->frame_length));

	/*
	 * 0x020D before anything writes a gain. The setfile does not touch it,
	 * so it is at reset 0 right now; in mode 1 the per-channel registers
	 * are dead until this lands.
	 */
	err = s5k3lu_write_dgain_mode(priv);
	if (err)
		goto out;

	/* Diagnostic only, and only once. The part is on page 0x4000 here. */
	s5k3lu_log_gain_limits(tc_dev);

	err = s5k3lu_dual_sync_apply(tc_dev);
out:
	mutex_unlock(&setmode_lock__);

	return err;
}

/*
 * Apply the DTS default frame rate, gain and exposure at stream start: tegracam
 * pushes controls only with override_enable, and the setfiles never write
 * 0x0202.
 */
static void s5k3lu_apply_defaults(struct tegracam_device *tc_dev)
{
	struct s5k3lu *priv = (struct s5k3lu *)tegracam_get_privdata(tc_dev);
	struct camera_common_data *s_data = tc_dev->s_data;
	struct device *dev = tc_dev->dev;
	const struct sensor_control_properties *cp;
	int err;

	/*
	 * Re-apply manual gain first, unconditionally: set_mode() just rewrote
	 * 0x0204/0x020E.
	 */
	if (priv->manual_gain && s5k3lu_apply_manual_gain(priv))
		dev_warn(dev, "%s: could not re-apply manual gain\n", __func__);

	if (s_data->override_enable)
		return;
	if (s_data->mode_prop_idx >= s_data->sensor_props.num_modes)
		return;

	cp = &s_data->sensor_props.sensor_modes[s_data->mode_prop_idx].control_properties;

	err = s5k3lu_set_frame_rate(tc_dev, cp->default_framerate);
	/* No-op in manual mode; the block above already wrote the registers. */
	err |= s5k3lu_set_gain(tc_dev, cp->default_gain);
	err |= s5k3lu_set_exposure(tc_dev, cp->default_exp_time.val);
	if (err)
		dev_warn(dev, "%s: could not apply DTS defaults\n", __func__);
	else
		dev_dbg(dev, "%s: exposure %llu, gain %u, %u fps\n", __func__,
			cp->default_exp_time.val, cp->default_gain,
			cp->default_framerate / cp->framerate_factor);
}

static int s5k3lu_start_streaming(struct tegracam_device *tc_dev)
{
	struct s5k3lu *priv = (struct s5k3lu *)tegracam_get_privdata(tc_dev);
	struct camera_common_power_rail *pw = tc_dev->s_data->power;
	int err;

	/*
	 * Streaming means the sensor is powered (PoC). tegracam drops control
	 * writes while power state is OFF (g_input_status), so exposure/gain
	 * would never reach the sensor. power_on/off only track the state here.
	 */
	if (pw && pw->state != SWITCH_ON) {
		dev_warn(tc_dev->dev,
			 "streaming while power state is OFF (VI power refcount out of step); marking ON so exposure/gain controls reach the sensor\n");
		pw->state = SWITCH_ON;
	}

	s5k3lu_apply_defaults(tc_dev);

	/*
	 * The serdes CSI-2 output is already enabled by s5k3lu_serdes_setup()
	 * (BACKTOP12.CSI_OUT_EN = 1), so streaming only needs the sensor's own
	 * start sequence.
	 */
	s5k3lu_dgain_cache_drop(priv);
	err = s5k3lu_write_table(priv, mode_table[S5K3LU_MODE_START_STREAM]);
	if (err)
		return err;

	msleep(20);

	/*
	 * Nothing serdes-side to do here. The sensors sync to each other over
	 * their shared net, and MFP7 was parked once at bring-up.
	 *
	 * Both only mean anything once the sensor is actually streaming.
	 */
	s5k3lu_dual_sync_confirm(tc_dev);
	s5k3lu_dual_sync_prompt(tc_dev);

	return 0;
}

static int s5k3lu_stop_streaming(struct tegracam_device *tc_dev)
{
	struct s5k3lu *priv = (struct s5k3lu *)tegracam_get_privdata(tc_dev);

	s5k3lu_dgain_cache_drop(priv);
	return s5k3lu_write_table(priv, mode_table[S5K3LU_MODE_STOP_STREAM]);
}

static struct camera_common_sensor_ops s5k3lu_common_ops = {
	.numfrmfmts = ARRAY_SIZE(s5k3lu_frmfmt),
	.frmfmt_table = s5k3lu_frmfmt,
	.power_on = s5k3lu_power_on,
	.power_off = s5k3lu_power_off,
	.write_reg = s5k3lu_write_reg,
	.read_reg = s5k3lu_read_reg,
	.parse_dt = s5k3lu_parse_dt,
	.power_get = s5k3lu_power_get,
	.power_put = s5k3lu_power_put,
	.set_mode = s5k3lu_set_mode,
	.start_streaming = s5k3lu_start_streaming,
	.stop_streaming = s5k3lu_stop_streaming,
};

static int s5k3lu_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);

	dev_dbg(&client->dev, "%s:\n", __func__);

	return 0;
}

/*
 * Bound into the VI graph, before the VI copies this subdev's controls to the
 * video node: controls meant for the video node are added here.
 */
static int s5k3lu_registered(struct v4l2_subdev *sd)
{
	struct camera_common_data *s_data = to_camera_common_data(sd->dev);

	if (!s_data || !s_data->priv)
		return 0;
	return s5k3lu_temp_ctrl_init((struct s5k3lu *)s_data->priv);
}

static const struct v4l2_subdev_internal_ops s5k3lu_subdev_internal_ops = {
	.open = s5k3lu_open,
	.registered = s5k3lu_registered,
};

/*
 * EEPROM debugfs (diagnostics): s5k3lu-<bus>-<addr>/eeprom (24AA128) and
 * /module_eeprom (GT24P64H, 0x0000..0x0FFF RO). Writes are verified by
 * readback.
 */
static ssize_t s5k3lu_eeprom_debugfs_read(struct file *file,
					  char __user *ubuf,
					  size_t count, loff_t *ppos)
{
	struct s5k3lu_eeprom *e = file->private_data;
	unsigned int size = s5k3lu_eeprom_size(e);
	int err;

	if (*ppos >= size)
		return 0;
	if (*ppos + count > size)
		count = size - *ppos;

	/*
	 * On a miss, fill the whole part: the cache always fills from 0, so
	 * partial fills make sequential dd bs=1 reads quadratic.
	 */
	if (!e->valid || e->cached < *ppos + count) {
		err = s5k3lu_eeprom_read_cache(e, size);
		if (err)
			return err;
	}

	return simple_read_from_buffer(ubuf, count, ppos, e->buf, e->cached);
}

/*
 * Write, then verify by readback (-EIO on mismatch): a write-protected part
 * ACKs and discards writes silently.
 */
static ssize_t s5k3lu_eeprom_debugfs_write(struct file *file,
					   const char __user *ubuf,
					   size_t count, loff_t *ppos)
{
	struct s5k3lu_eeprom *e = file->private_data;
	unsigned int size = s5k3lu_eeprom_size(e);
	u8 *buf;
	int err;

	if (*ppos >= size)
		return -ENOSPC;
	if (!count)
		return 0;
	if (count > size - *ppos)
		count = size - *ppos;

	buf = memdup_user(ubuf, count);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	err = s5k3lu_eeprom_write_verified(e, (u16)*ppos, buf, count);
	if (err) {
		dev_err(e->dev, "%s: %zu bytes at 0x%04llx did not write or read back (%d)\n",
			e->part->name, count, *ppos, err);
		goto out;
	}

	/*
	 * The cache now describes the part as it was before this write, so any
	 * later read must go back to the device.
	 */
	e->valid = false;
	e->cached = 0;

	*ppos += count;
	err = count;
out:
	kfree(buf);

	return err;
}

static const struct file_operations s5k3lu_eeprom_debugfs_fops = {
	.owner	= THIS_MODULE,
	.open	= simple_open,
	.read	= s5k3lu_eeprom_debugfs_read,
	.write	= s5k3lu_eeprom_debugfs_write,
	.llseek	= default_llseek,
};

/*
 * EEPROM nvmem (application interface): s5k3lu-<bus>-<addr>/nvmem (24AA128) and
 * ...-module/nvmem (GT24P64H, <0x1000 EROFS). Registered here, not via at24,
 * once the link is up.
 */
static int s5k3lu_nvmem_reg_read(void *priv_v, unsigned int offset, void *val,
				 size_t bytes)
{
	struct s5k3lu_eeprom *e = priv_v;

	if (!bytes)
		return 0;
	if (offset >= s5k3lu_eeprom_size(e) ||
	    bytes > s5k3lu_eeprom_size(e) - offset)
		return -EINVAL;

	return s5k3lu_eeprom_read_range(e, (u16)offset, val, bytes);
}

static int s5k3lu_nvmem_reg_write(void *priv_v, unsigned int offset, void *val,
				  size_t bytes)
{
	struct s5k3lu_eeprom *e = priv_v;
	int err;

	if (!bytes)
		return 0;
	if (offset >= s5k3lu_eeprom_size(e) ||
	    bytes > s5k3lu_eeprom_size(e) - offset)
		return -EINVAL;

	/*
	 * Verified here, as in debugfs: a write the part swallowed (WP, or
	 * the GT24P64H's software protect) otherwise returns success.
	 */
	err = s5k3lu_eeprom_write_verified(e, (u16)offset, val, bytes);

	/* Whatever happened, the cache no longer describes the part. */
	e->valid = false;
	e->cached = 0;

	return err;
}

static struct nvmem_device *s5k3lu_nvmem_setup(struct s5k3lu *priv,
					       struct s5k3lu_eeprom *e,
					       char *name, size_t name_sz,
					       const char *want)
{
	struct device *dev = &priv->i2c_client->dev;
	struct nvmem_config cfg = { };
	struct nvmem_device *nvmem;

	strscpy(name, want, name_sz);

	cfg.dev		= dev;
	cfg.name	= name;
	cfg.id		= NVMEM_DEVID_NONE;
	cfg.owner	= THIS_MODULE;
	cfg.type	= NVMEM_TYPE_EEPROM;
	cfg.read_only	= false;
	cfg.root_only	= false;
	cfg.reg_read	= s5k3lu_nvmem_reg_read;
	cfg.reg_write	= s5k3lu_nvmem_reg_write;
	cfg.size	= s5k3lu_eeprom_size(e);
	cfg.word_size	= 1;
	cfg.stride	= 1;
	cfg.priv	= e;
	/* The sensor node has no legacy fixed NVMEM cells for this EEPROM. */
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 7, 0)
	cfg.no_of_node	= true;
#else
	cfg.add_legacy_fixed_of_cells = false;
#endif

	nvmem = devm_nvmem_register(dev, &cfg);
	if (IS_ERR(nvmem)) {
		dev_warn(dev, "%s: nvmem registration failed (%ld); debugfs still works\n",
			 e->part->name, PTR_ERR(nvmem));
		return NULL;
	}

	dev_info(dev, "%s: /sys/bus/nvmem/devices/%s/nvmem, %u bytes\n",
		 e->part->name, name, s5k3lu_eeprom_size(e));

	return nvmem;
}

/*
 * GT24P64H factory Serial ID as hex, in sysfs so non-root tools can identify
 * the module.
 */
static ssize_t module_serial_id_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct camera_common_data *s_data = to_camera_common_data(dev);
	struct s5k3lu *priv = s_data ? s_data->priv : NULL;

	if (!priv || !priv->mserial_ok)
		return -ENODATA;

	return sysfs_emit(buf, "%*phN\n", S5K3LU_EEPROM_SERIAL_LEN,
			  priv->mserial);
}
static DEVICE_ATTR_RO(module_serial_id);

/*
 * GT24P64H 0x0000..0x0FFF is read-only through this driver (nvmem/debugfs); the
 * part's own SWP can only lock the whole array.
 */
#define S5K3LU_MEEPROM_RO_END	0x1000

/*
 * GT24P64H addresses are untranslated and belong to the physical link: 0x51 is
 * the module on link A, 0x52 the one on link B. The DT gives node A 0x51 and
 * node B 0x52; when the board EEPROM moved node A onto link B
 * (serdes_swapped), each node's module is the other address.
 */
static u8 s5k3lu_meeprom_addr(u32 dt_addr)
{
	if (!serdes_swapped)
		return (u8)dt_addr;
	if (dt_addr == S5K3LU_MEEPROM_A_ADDR)
		return S5K3LU_MEEPROM_B_ADDR;
	if (dt_addr == S5K3LU_MEEPROM_B_ADDR)
		return S5K3LU_MEEPROM_A_ADDR;
	return (u8)dt_addr;
}

/*
 * Module GT24P64H, enabled by DT module-eeprom-addr (its non-volatile address,
 * not translated: 0x51/0x52). Never fatal.
 */
static void s5k3lu_module_eeprom_setup(struct s5k3lu *priv, u32 ser_addr)
{
	struct device *dev = &priv->i2c_client->dev;
	struct s5k3lu_eeprom *e = &priv->meeprom;
	char name[40];
	u32 addr;
	int i, err;

	if (of_property_read_u32(dev->of_node, "module-eeprom-addr", &addr))
		return;

	if (addr == S5K3LU_EEPROM_PHYS) {
		dev_err(dev,
			"module-eeprom-addr 0x%02x is the 24AA128's physical address; move the GT24P64H off it first (0x%02x link A / 0x%02x link B)\n",
			addr, S5K3LU_MEEPROM_A_ADDR, S5K3LU_MEEPROM_B_ADDR);
		return;
	}

	if (s5k3lu_meeprom_addr(addr) != addr) {
		dev_info(dev, "GT24P64H: this node is on link %s, so its module is at 0x%02x, not the DT's 0x%02x\n",
			 addr == S5K3LU_MEEPROM_A_ADDR ? "B" : "A",
			 s5k3lu_meeprom_addr(addr), addr);
		addr = s5k3lu_meeprom_addr(addr);
	}

	/* tPU.WR >= 5 ms before the first access (margin). */
	usleep_range(5000, 6000);

	err = s5k3lu_eeprom_init(dev, e, &s5k3lu_eeprom_gt24p64h,
				 priv->i2c_client->adapter, (u8)addr,
				 (u8)ser_addr);
	if (err) {
		dev_warn(dev, "GT24P64H 0x%02x: init failed (%d), continuing without it\n",
			 addr, err);
		return;
	}
	e->ro_end = S5K3LU_MEEPROM_RO_END;

	/*
	 * Wait for lock and retry: a failed access can leave the link reporting
	 * unlocked for a while.
	 */
	for (i = 0; i < 5; i++) {
		s5k3lu_serdes_wait_lock(priv->i2c_client->adapter,
					S5K3LU_DSER_ADDR);
		err = s5k3lu_eeprom_read_serial(e, priv->mserial);
		if (!err)
			break;
		msleep(50);
	}
	if (i && !err)
		dev_info(dev, "GT24P64H 0x%02x: answered on attempt %d\n",
			 addr, i + 1);

	/*
	 * A failed attempt can leave the module bus at the EEPROM's rate if
	 * its restore write was lost too; put 980 kHz back now the link is up,
	 * or every sensor register write runs slow for the whole boot.
	 */
	s5k3lu_eeprom_bus_restore(e);

	if (err) {
		/*
		 * No answer at all. Most likely a module whose GT24P64H is
		 * still at 0x50 -- which also corrupts the 24AA128's accesses.
		 */
		dev_warn(dev, "GT24P64H 0x%02x: no answer (%d); a new module ships it at 0x%02x, where it collides with the 24AA128\n",
			 addr, err, S5K3LU_EEPROM_PHYS);
		s5k3lu_eeprom_release(e);
		return;
	}
	priv->mserial_ok = true;
	dev_info(dev, "GT24P64H 0x%02x: serial id %*phN\n", addr,
		 S5K3LU_EEPROM_SERIAL_LEN, priv->mserial);

	if (!device_create_file(dev, &dev_attr_module_serial_id))
		priv->mserial_attr = true;

	err = s5k3lu_eeprom_read_cache(e, S5K3LU_EEPROM_HDR_LEN);
	if (err) {
		dev_warn(dev, "GT24P64H 0x%02x: header read failed (%d)\n",
			 addr, err);
	} else {
		dev_info(dev, "GT24P64H 0x%02x: first %d bytes\n", addr,
			 S5K3LU_EEPROM_HDR_LEN);
		print_hex_dump(KERN_INFO, "s5k3lu module eeprom: ",
			       DUMP_PREFIX_OFFSET, 16, 1, e->buf,
			       S5K3LU_EEPROM_HDR_LEN, true);
	}

	snprintf(name, sizeof(name), "s5k3lu-%d-%04x-module",
		 priv->i2c_client->adapter->nr, priv->i2c_client->addr);
	priv->mnvmem = s5k3lu_nvmem_setup(priv, e, priv->mnvmem_name,
					  sizeof(priv->mnvmem_name), name);
	dev_info(dev, "GT24P64H: 0x0000..0x%04x read-only, 0x%04x..0x%04x writable\n",
		 S5K3LU_MEEPROM_RO_END - 1, S5K3LU_MEEPROM_RO_END,
		 s5k3lu_eeprom_size(e) - 1);

	if (!IS_ERR_OR_NULL(priv->debugfs_dir))
		debugfs_create_file("module_eeprom", 0600, priv->debugfs_dir,
				    e, &s5k3lu_eeprom_debugfs_fops);
}

/* Board 24AA128, enabled by DT has-eeprom + eeprom-addr. */
static void s5k3lu_board_eeprom_setup(struct s5k3lu *priv, u32 ser_addr)
{
	struct device *dev = &priv->i2c_client->dev;
	struct camera_common_pdata *pdata = priv->s_data->pdata;
	struct s5k3lu_eeprom *e = &priv->eeprom;
	int err;

	if (!pdata || !pdata->has_eeprom || !pdata->eeprom_id_addr)
		return;

	if (!S5K3LU_EEPROM_ENABLE) {
		/*
		 * Built without EEPROM translation: 0x54/0x55 do not exist, so
		 * say so instead of failing a read.
		 */
		dev_info(dev,
			 "EEPROM 0x%02x present in DT but disabled in this build (S5K3LU_EEPROM_ENABLE = 0); sensor bring-up first\n",
			 pdata->eeprom_id_addr);
		return;
	}

	err = s5k3lu_eeprom_init(dev, e, &s5k3lu_eeprom_24aa128,
				 priv->i2c_client->adapter,
				 (u8)pdata->eeprom_id_addr, (u8)ser_addr);
	if (err) {
		dev_warn(dev, "EEPROM 0x%02x: init failed (%d), continuing without calibration\n",
			 pdata->eeprom_id_addr, err);
		return;
	}

	err = s5k3lu_eeprom_read_cache(e, S5K3LU_EEPROM_HDR_LEN);
	if (err) {
		dev_warn(dev, "EEPROM 0x%02x: header read failed (%d), continuing without calibration\n",
			 pdata->eeprom_id_addr, err);
	} else {
		/*
		 * Print the header: all 0xFF means a blank part, anything else
		 * is a format to recognise before writing over it.
		 */
		dev_info(dev, "EEPROM 0x%02x (via ser 0x%02x): first %d bytes\n",
			 pdata->eeprom_id_addr, ser_addr,
			 S5K3LU_EEPROM_HDR_LEN);
		print_hex_dump(KERN_INFO, "s5k3lu eeprom: ", DUMP_PREFIX_OFFSET,
			       16, 1, e->buf, S5K3LU_EEPROM_HDR_LEN, true);
	}

	/* Same name for both interfaces, so one identifier finds either. */
	priv->nvmem = s5k3lu_nvmem_setup(priv, e, priv->nvmem_name,
					 sizeof(priv->nvmem_name),
					 priv->debugfs_name);

	if (!IS_ERR_OR_NULL(priv->debugfs_dir))
		debugfs_create_file("eeprom", 0600, priv->debugfs_dir, e,
				    &s5k3lu_eeprom_debugfs_fops);
}

/*
 * Once per boot: if neither 0x51 nor 0x52 answers, move both modules' GT24P64H
 * off 0x50 via the 24AA128 alias with WP held, at 99.2 kHz. If one answers,
 * leave it to a person.
 */
static bool s5k3lu_meeprom_reloc_checked;

static void s5k3lu_module_eeprom_relocate(struct s5k3lu *priv)
{
	/*
	 * Per serializer (node A, node B). target follows the physical link,
	 * which swaps with the nodes when serdes_swapped.
	 */
	const struct {
		const char	*link;	/* physical link                 */
		u8		ser;	/* serializer: bit rate, WP      */
		u8		alias;	/* 24AA128 alias, reaches 0x50  */
		u8		target;	/* where the GT24P64H goes       */
	} L[] = {
		{ serdes_swapped ? "B" : "A", S5K3LU_SER_ADDR,
		  S5K3LU_EEPROM_A_ADDR,
		  s5k3lu_meeprom_addr(S5K3LU_MEEPROM_A_ADDR) },
		{ serdes_swapped ? "A" : "B", S5K3LU_SER_B_ADDR,
		  S5K3LU_EEPROM_B_ADDR,
		  s5k3lu_meeprom_addr(S5K3LU_MEEPROM_B_ADDR) },
	};
	struct device *dev = &priv->i2c_client->dev;
	struct i2c_adapter *adap = priv->i2c_client->adapter;
	u8 id[S5K3LU_EEPROM_SERIAL_LEN];
	bool seen[ARRAY_SIZE(L)];
	unsigned int i;
	int err;

	mutex_lock(&serdes_lock__);
	if (s5k3lu_meeprom_reloc_checked)
		goto out;
	s5k3lu_meeprom_reloc_checked = true;

	/* The aliases the move goes through only exist with the translation. */
	if (!S5K3LU_EEPROM_ENABLE)
		goto out;

	s5k3lu_serdes_wait_lock(adap, S5K3LU_DSER_ADDR);
	for (i = 0; i < ARRAY_SIZE(L); i++)
		s5k3lu_serdes_set_local_bitrate(adap, L[i].ser, S5K3LU_BR_99K);
	usleep_range(5000, 6000);	/* GT24P64H tPU.WR */

	for (i = 0; i < ARRAY_SIZE(L); i++)
		seen[i] = !s5k3lu_gt24p64h_probe(adap, L[i].target, id);

	if (seen[0] || seen[1]) {
		for (i = 0; i < ARRAY_SIZE(L); i++)
			if (!seen[i])
				dev_warn(dev, "module EEPROM: nothing at 0x%02x (link %s) while 0x%02x answers; automatic relocation only runs when neither answers -- move a new module's GT24P64H by hand\n",
					 L[i].target, L[i].link,
					 L[!i].target);
		goto restore;
	}

	dev_warn(dev, "module EEPROM: neither 0x%02x nor 0x%02x answers; moving both modules' GT24P64H off 0x%02x (non-volatile)\n",
		 L[0].target, L[1].target, S5K3LU_EEPROM_PHYS);

	for (i = 0; i < ARRAY_SIZE(L); i++) {
		err = s5k3lu_serdes_eeprom_wp(adap, L[i].ser, true);
		if (err) {
			dev_err(dev, "link %s: could not hold the 24AA128's WP (%d); not moving this module's GT24P64H\n",
				L[i].link, err);
			continue;
		}

		err = s5k3lu_gt24p64h_set_addr(adap, L[i].alias, L[i].target);
		if (err)
			dev_warn(dev, "link %s: Device Register write through 0x%02x failed (%d)\n",
				 L[i].link, L[i].alias, err);

		/*
		 * Presence check only; a single raw read can be corrupt, so the
		 * ID is logged later.
		 */
		if (!s5k3lu_gt24p64h_probe(adap, L[i].target, id))
			dev_info(dev, "link %s: GT24P64H moved 0x%02x -> 0x%02x\n",
				 L[i].link, S5K3LU_EEPROM_PHYS, L[i].target);
		else
			dev_err(dev, "link %s: no GT24P64H at 0x%02x after the move; check 'i2cdetect -r 9' -- the part may be missing, locked, or at another address\n",
				L[i].link, L[i].target);
	}

restore:
	for (i = 0; i < ARRAY_SIZE(L); i++)
		s5k3lu_serdes_set_local_bitrate(adap, L[i].ser, S5K3LU_BR_980K);
out:
	mutex_unlock(&serdes_lock__);
}

/*
 * Bring up the board and module EEPROMs, after the serdes. Never fails probe.
 */
static void s5k3lu_eeprom_setup(struct s5k3lu *priv)
{
	struct device *dev = &priv->i2c_client->dev;
	u32 ser_addr;

	/*
	 * This node's serializer, from DT ser-addr (WP and bus rate are per
	 * link); fallback by sensor address.
	 */
	if (of_property_read_u32(dev->of_node, "ser-addr", &ser_addr)) {
		ser_addr = (priv->i2c_client->addr == S5K3LU_SENSOR_B_ADDR)
				? S5K3LU_SER_B_ADDR : S5K3LU_SER_ADDR;
		dev_warn(dev, "ser-addr missing from DT; assuming 0x%02x\n",
			 ser_addr);
	}

	/* Before either EEPROM is touched: a GT24P64H at 0x50 corrupts both. */
	if (of_property_present(dev->of_node, "module-eeprom-addr"))
		s5k3lu_module_eeprom_relocate(priv);

	snprintf(priv->debugfs_name, sizeof(priv->debugfs_name),
		 "s5k3lu-%d-%04x", priv->i2c_client->adapter->nr,
		 priv->i2c_client->addr);
	priv->debugfs_dir = debugfs_create_dir(priv->debugfs_name, NULL);

	s5k3lu_board_eeprom_setup(priv, ser_addr);
	s5k3lu_module_eeprom_setup(priv, ser_addr);
}

static void s5k3lu_eeprom_teardown(struct s5k3lu *priv)
{
	if (priv->mserial_attr) {
		device_remove_file(&priv->i2c_client->dev,
				   &dev_attr_module_serial_id);
		priv->mserial_attr = false;
	}
	priv->mserial_ok = false;

	debugfs_remove_recursive(priv->debugfs_dir);
	priv->debugfs_dir = NULL;
	s5k3lu_eeprom_release(&priv->meeprom);
	s5k3lu_eeprom_release(&priv->eeprom);
}

#define S5K3LU_CALIB_SCAN		256

struct s5k3lu_stereo_profile {
	const char *family;	/* first two characters of serial_num */
	const char *prefix;	/* device tree property prefix        */
};

static const struct s5k3lu_stereo_profile s5k3lu_stereo_profiles[] = {
	{ "L2", "nexell,s20mm-" },	/* measured baseline 0.0200 m */
	{ "L6", "nexell,s60mm-" },	/* measured baseline 0.0586 m */
	/*
	 * No implicit default family: a blank or unknown EEPROM uses the bare DT
	 * defaults, which carry the 60 mm values (keep s60mm in step).
	 */
};

#define S5K3LU_CALIB_FAMILY_LEN		2

/*
 * Minimal top-level `key: value` lookup in an unterminated YAML prefix;
 * column-0 keys only, and an unterminated last line is ignored.
 */
static int s5k3lu_yaml_get(const char *buf, size_t len, const char *key,
			   char *out, size_t outlen)
{
	size_t klen = strlen(key);
	size_t pos = 0;

	while (pos < len) {
		const char *val = buf + pos;
		size_t avail = len - pos;
		const char *nl = memchr(val, '\n', avail);
		size_t vlen = nl ? (size_t)(nl - val) : avail;
		size_t i;

		if (!nl)
			break;
		pos += vlen + 1;

		if (vlen < klen + 1 || memcmp(val, key, klen) ||
		    val[klen] != ':')
			continue;

		val += klen + 1;
		vlen -= klen + 1;

		while (vlen && (*val == ' ' || *val == '\t')) {
			val++;
			vlen--;
		}

		/* A trailing comment, and a CR from a file written on Windows. */
		for (i = 0; i < vlen; i++)
			if (val[i] == '#' || val[i] == '\r')
				break;
		vlen = i;

		while (vlen && (val[vlen - 1] == ' ' || val[vlen - 1] == '\t'))
			vlen--;

		if (vlen >= 2 && (*val == '"' || *val == '\'') &&
		    val[vlen - 1] == *val) {
			val++;
			vlen -= 2;
		}

		if (!vlen)
			return -ENODATA;
		if (vlen >= outlen)
			return -ENAMETOOLONG;

		memcpy(out, val, vlen);
		out[vlen] = '\0';

		return 0;
	}

	return -ENOENT;
}

/*
 * Read serial_num from the calibration yaml on the board EEPROM: raw text from
 * offset 0, no container. Any failure leaves the DT defaults.
 */
static int s5k3lu_calib_read_serial(struct s5k3lu *priv, char *out,
				    size_t outlen)
{
	struct device *dev = &priv->i2c_client->dev;
	u32 scan = min_t(u32, S5K3LU_CALIB_SCAN,
			 s5k3lu_eeprom_size(&priv->eeprom));
	int err;

	if (!priv->eeprom.regmap)
		return -ENODEV;

	err = s5k3lu_eeprom_read_range(&priv->eeprom, 0, priv->eeprom.buf,
				       scan);
	if (err) {
		dev_warn(dev,
			 "EEPROM: reading the first %u bytes failed (%d); device tree defaults stand\n",
			 scan, err);
		priv->eeprom.valid = false;
		priv->eeprom.cached = 0;
		return err;
	}
	priv->eeprom.valid = true;
	priv->eeprom.cached = scan;

	if (priv->eeprom.buf[0] == 0xFF) {
		dev_info(dev,
			 "EEPROM: blank, no calibration yaml; device tree defaults stand\n");
		return -ENOENT;
	}

	err = s5k3lu_yaml_get((const char *)priv->eeprom.buf, scan,
			      "serial_num", out, outlen);
	if (err)
		dev_warn(dev,
			 "EEPROM: no usable serial_num in the first %u bytes of the calibration yaml (%d); device tree defaults stand\n",
			 scan, err);

	return err;
}

/*
 * Per-mode profile values (exp-time, gain, framerate) into sensor_props.
 * Framerate is clamped; exposure is not (set_exposure() clamps to the frame).
 */
static void s5k3lu_profile_apply_modes(struct s5k3lu *priv, const char *prefix)
{
	struct camera_common_data *s_data = priv->s_data;
	struct device *dev = &priv->i2c_client->dev;
	struct device_node *np = dev->of_node;
	char prop[64], name[16];
	unsigned int i;

	for (i = 0; i < s_data->sensor_props.num_modes; i++) {
		struct sensor_control_properties *cp =
			&s_data->sensor_props.sensor_modes[i].control_properties;
		struct device_node *mode;
		u32 v;

		snprintf(name, sizeof(name), "mode%u", i);
		mode = of_get_child_by_name(np, name);
		if (!mode)
			continue;

		snprintf(prop, sizeof(prop), "%sexp-time", prefix);
		if (!of_property_read_u32(mode, prop, &v) && v) {
			dev_info(dev, "%s: default_exp_time %llu -> %u us\n",
				 name, cp->default_exp_time.val, v);
			cp->default_exp_time.val = v;
		}

		/*
		 * <prefix>gain: automatic-path default gain (gain_factor
		 * units), for models that keep auto_gain on.
		 */
		snprintf(prop, sizeof(prop), "%sgain", prefix);
		if (!of_property_read_u32(mode, prop, &v) && v) {
			dev_info(dev, "%s: default_gain %u -> %u\n",
				 name, cp->default_gain, v);
			cp->default_gain = v;
		}

		snprintf(prop, sizeof(prop), "%sframerate", prefix);
		if (!of_property_read_u32(mode, prop, &v) && v) {
			v = clamp(v, cp->min_framerate, cp->max_framerate);
			dev_info(dev, "%s: default_framerate %u -> %u\n",
				 name, cp->default_framerate, v);
			cp->default_framerate = v;
		}

		of_node_put(mode);
	}
}

/*
 * Node-level profile values: manual-gain, analogue/digital-gain codes, and
 * balance (read only when the DT selects dgain mode 1).
 */
static void s5k3lu_profile_apply_gain(struct s5k3lu *priv, const char *prefix)
{
	struct device *dev = &priv->i2c_client->dev;
	struct device_node *np = dev->of_node;
	u32 bal[S5K3LU_DGAIN_CH_COUNT];
	char prop[64];
	u32 v;
	int i;

	snprintf(prop, sizeof(prop), "%smanual-gain", prefix);
	priv->seed_manual_gain = of_property_read_bool(np, prop);

	snprintf(prop, sizeof(prop), "%sanalogue-gain", prefix);
	if (!of_property_read_u32(np, prop, &v))
		priv->seed_again = clamp_t(u32, v, S5K3LU_AGAIN_CODE_MIN,
					   S5K3LU_AGAIN_CODE_MAX);

	snprintf(prop, sizeof(prop), "%sdigital-gain", prefix);
	if (!of_property_read_u32(np, prop, &v))
		priv->seed_dgain = clamp_t(u32, v, S5K3LU_DGAIN_CODE_MIN,
					   S5K3LU_DGAIN_CODE_MAX);

	snprintf(prop, sizeof(prop), "%sdigital-gain-balance", prefix);

	if (priv->dgain_mode_dt != S5K3LU_DGAIN_MODE_PER_CH) {
		if (of_find_property(np, prop, NULL))
			dev_info(dev,
				 "%s ignored: the device tree has an ISP in front, so digital gain is global and the balance would fight its AWB\n",
				 prop);
		return;
	}

	if (of_property_read_u32_array(np, prop, bal, S5K3LU_DGAIN_CH_COUNT))
		return;

	for (i = 0; i < S5K3LU_DGAIN_CH_COUNT; i++) {
		if (bal[i] < S5K3LU_DGAIN_BAL_MIN ||
		    bal[i] > S5K3LU_DGAIN_BAL_MAX) {
			dev_warn(dev,
				 "%s[%d] = %u out of range %u..%u, keeping the baseline balance\n",
				 prop, i, bal[i], S5K3LU_DGAIN_BAL_MIN,
				 S5K3LU_DGAIN_BAL_MAX);
			return;
		}
	}

	dev_info(dev,
		 "balance Gr/R/B/Gb 0x%04x/0x%04x/0x%04x/0x%04x -> 0x%04x/0x%04x/0x%04x/0x%04x\n",
		 priv->dgain_bal[0], priv->dgain_bal[1],
		 priv->dgain_bal[2], priv->dgain_bal[3],
		 bal[0], bal[1], bal[2], bal[3]);

	for (i = 0; i < S5K3LU_DGAIN_CH_COUNT; i++)
		priv->dgain_bal[i] = (u16)bal[i];
}

/*
 * First family seen, to detect a mismatched left/right pair and to hand the
 * family to a node that has no EEPROM. The serials differ per module, so only
 * the family is compared.
 */
static char s5k3lu_stereo_family_seen[4];

static void s5k3lu_stereo_family_check_pair(struct s5k3lu *priv)
{
	struct device *dev = &priv->i2c_client->dev;

	if (!s5k3lu_stereo_family_seen[0]) {
		strscpy(s5k3lu_stereo_family_seen, priv->stereo_family,
			sizeof(s5k3lu_stereo_family_seen));
		return;
	}

	if (!strcmp(s5k3lu_stereo_family_seen, priv->stereo_family))
		return;

	/* Not fatal: each camera works; only the pair is wrong. */
	dev_err(dev,
		"STEREO MISMATCH: this node's serial_num says \"%s\" and the other says \"%s\". Exposure and gain will differ between left and right and stereo matching will not work. Fix the calibration on whichever module is wrong.\n",
		priv->stereo_family, s5k3lu_stereo_family_seen);
}

/*
 * Probed nodes, so a node without an EEPROM can receive its pair's stereo
 * model. Locked because remove() is not ordered against probe.
 */
#define S5K3LU_MAX_NODES	2
static struct s5k3lu *s5k3lu_nodes[S5K3LU_MAX_NODES];
static DEFINE_MUTEX(s5k3lu_nodes_lock);

/* Whether this node's DT gives it a calibration EEPROM (has-eeprom). */
static bool s5k3lu_has_calib_eeprom(struct s5k3lu *priv)
{
	const struct camera_common_pdata *pdata = priv->s_data->pdata;

	return pdata && pdata->has_eeprom && pdata->eeprom_id_addr;
}

static const struct s5k3lu_stereo_profile *
s5k3lu_stereo_profile_find(const char *family)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(s5k3lu_stereo_profiles); i++)
		if (!strcmp(family, s5k3lu_stereo_profiles[i].family))
			return &s5k3lu_stereo_profiles[i];
	return NULL;
}

/* "L6-001" -> "L6". Shorter than a family is not one. */
static int s5k3lu_calib_family(const char *serial, char *out, size_t outlen)
{
	if (strlen(serial) < S5K3LU_CALIB_FAMILY_LEN ||
	    outlen <= S5K3LU_CALIB_FAMILY_LEN)
		return -EINVAL;

	memcpy(out, serial, S5K3LU_CALIB_FAMILY_LEN);
	out[S5K3LU_CALIB_FAMILY_LEN] = '\0';

	return 0;
}

/*
 * Apply a profile to a node whose controls already exist (its pair read the
 * model later): move control defaults/values and rebuild ranges. Stage codes
 * before auto_gain.
 */
static void s5k3lu_stereo_profile_apply_late(struct s5k3lu *priv,
					     const struct s5k3lu_stereo_profile *p)
{
	struct device *dev = &priv->i2c_client->dev;
	struct camera_common_data *s_data = priv->s_data;
	s32 dgain;
	int err = 0;

	strscpy(priv->stereo_family, p->family, sizeof(priv->stereo_family));
	dev_info(dev,
		 "no calibration EEPROM on this node; following its pair: serial family \"%s\" -- applying the \"%s*\" device tree profile after probe\n",
		 p->family, p->prefix);

	s5k3lu_profile_apply_modes(priv, p->prefix);
	s5k3lu_profile_apply_gain(priv, p->prefix);
	priv->profile_applied = true;

	err |= v4l2_ctrl_modify_range(priv->ctrl_again, priv->ctrl_again->minimum,
				      priv->ctrl_again->maximum, 1,
				      priv->seed_again);
	err |= v4l2_ctrl_s_ctrl(priv->ctrl_again, priv->seed_again);

	/* Same clamp as the control was created with: max_digital_gain moves. */
	dgain = clamp_t(s32, priv->seed_dgain, priv->ctrl_dgain->minimum,
			priv->ctrl_dgain->maximum);
	err |= v4l2_ctrl_modify_range(priv->ctrl_dgain, priv->ctrl_dgain->minimum,
				      priv->ctrl_dgain->maximum, 1, dgain);
	err |= v4l2_ctrl_s_ctrl(priv->ctrl_dgain, dgain);

	err |= v4l2_ctrl_modify_range(priv->ctrl_rbal, S5K3LU_DGAIN_BAL_MIN,
				      S5K3LU_DGAIN_BAL_MAX, 1,
				      priv->dgain_bal[S5K3LU_DGAIN_CH_R]);
	err |= v4l2_ctrl_s_ctrl(priv->ctrl_rbal, priv->dgain_bal[S5K3LU_DGAIN_CH_R]);
	err |= v4l2_ctrl_modify_range(priv->ctrl_bbal, S5K3LU_DGAIN_BAL_MIN,
				      S5K3LU_DGAIN_BAL_MAX, 1,
				      priv->dgain_bal[S5K3LU_DGAIN_CH_B]);
	err |= v4l2_ctrl_s_ctrl(priv->ctrl_bbal, priv->dgain_bal[S5K3LU_DGAIN_CH_B]);

	err |= v4l2_ctrl_modify_range(priv->ctrl_autogain, 0, 1, 1,
				      priv->seed_manual_gain ? 0 : 1);
	err |= v4l2_ctrl_s_ctrl(priv->ctrl_autogain, priv->seed_manual_gain ? 0 : 1);
	/* s_ctrl is skipped when the value does not change; keep them in step. */
	priv->manual_gain = priv->seed_manual_gain;

	err |= tegracam_init_ctrl_ranges_by_mode(s_data->tegracam_ctrl_hdl,
						 (u32)s_data->mode);
	s5k3lu_seed_ctrl_defaults(priv);

	if (err)
		dev_warn(dev, "moving the controls to the pair's profile partly failed (%d)\n",
			 err);

	dev_info(dev,
		 "gain defaults: auto_gain=%d, analogue_gain=0x%04x, digital_gain=0x%04x, red/blue_balance=%u/%u  (stereo model profile, from its pair)\n",
		 (int)priv->ctrl_autogain->default_value,
		 (u16)priv->ctrl_again->default_value,
		 (u16)priv->ctrl_dgain->default_value,
		 priv->dgain_bal[S5K3LU_DGAIN_CH_R],
		 priv->dgain_bal[S5K3LU_DGAIN_CH_B]);
}

/* Hand `p` to every probed node that has no EEPROM and no profile yet. */
static void s5k3lu_stereo_profile_share(struct s5k3lu *from,
					const struct s5k3lu_stereo_profile *p)
{
	unsigned int i;

	mutex_lock(&s5k3lu_nodes_lock);
	for (i = 0; i < S5K3LU_MAX_NODES; i++) {
		struct s5k3lu *n = s5k3lu_nodes[i];

		if (n && n != from && !s5k3lu_has_calib_eeprom(n) &&
		    !n->profile_applied)
			s5k3lu_stereo_profile_apply_late(n, p);
	}
	mutex_unlock(&s5k3lu_nodes_lock);
}

static void s5k3lu_nodes_add(struct s5k3lu *priv)
{
	unsigned int i;

	mutex_lock(&s5k3lu_nodes_lock);
	for (i = 0; i < S5K3LU_MAX_NODES; i++) {
		if (!s5k3lu_nodes[i]) {
			s5k3lu_nodes[i] = priv;
			break;
		}
	}
	mutex_unlock(&s5k3lu_nodes_lock);
	if (i == S5K3LU_MAX_NODES)
		dev_warn(&priv->i2c_client->dev,
			 "more than %d s5k3lu nodes; this one will not receive its pair's stereo model\n",
			 S5K3LU_MAX_NODES);
}

static void s5k3lu_nodes_del(struct s5k3lu *priv)
{
	unsigned int i;

	mutex_lock(&s5k3lu_nodes_lock);
	for (i = 0; i < S5K3LU_MAX_NODES; i++)
		if (s5k3lu_nodes[i] == priv)
			s5k3lu_nodes[i] = NULL;
	mutex_unlock(&s5k3lu_nodes_lock);
}

static void s5k3lu_stereo_profile_setup(struct s5k3lu *priv)
{
	struct device *dev = &priv->i2c_client->dev;
	const struct s5k3lu_stereo_profile *p;

	if (!s5k3lu_has_calib_eeprom(priv)) {
		/*
		 * No EEPROM: take the pair's model if it is already known;
		 * otherwise the pair hands it over later.
		 */
		if (!s5k3lu_stereo_family_seen[0]) {
			dev_info(dev,
				 "no calibration EEPROM on this node; its pair's serial family will be applied once the pair reads it\n");
			return;
		}
		p = s5k3lu_stereo_profile_find(s5k3lu_stereo_family_seen);
		if (!p) {
			dev_info(dev,
				 "no calibration EEPROM on this node; its pair says serial family \"%s\", which has no profile -- device tree defaults stand\n",
				 s5k3lu_stereo_family_seen);
			return;
		}
		strscpy(priv->stereo_family, p->family, sizeof(priv->stereo_family));
		dev_info(dev,
			 "no calibration EEPROM on this node; following its pair: serial family \"%s\" -- applying the \"%s*\" device tree profile\n",
			 p->family, p->prefix);
		s5k3lu_profile_apply_modes(priv, p->prefix);
		s5k3lu_profile_apply_gain(priv, p->prefix);
		priv->profile_applied = true;
		return;
	}

	if (s5k3lu_calib_read_serial(priv, priv->calib_serial,
				     sizeof(priv->calib_serial)))
		return;

	if (s5k3lu_calib_family(priv->calib_serial, priv->stereo_family,
				sizeof(priv->stereo_family))) {
		dev_warn(dev,
			 "EEPROM: serial_num \"%s\" is too short to carry a family; device tree defaults stand\n",
			 priv->calib_serial);
		return;
	}

	s5k3lu_stereo_family_check_pair(priv);

	p = s5k3lu_stereo_profile_find(priv->stereo_family);
	if (!p) {
		dev_info(dev,
			 "EEPROM: serial_num \"%s\" (family \"%s\") -- no profile for it, device tree defaults stand\n",
			 priv->calib_serial, priv->stereo_family);
		return;
	}

	dev_info(dev,
		 "EEPROM: serial_num \"%s\" (family \"%s\") -- applying the \"%s*\" device tree profile\n",
		 priv->calib_serial, p->family, p->prefix);

	s5k3lu_profile_apply_modes(priv, p->prefix);
	s5k3lu_profile_apply_gain(priv, p->prefix);
	priv->profile_applied = true;

	/* A pair without an EEPROM that finished probe before this one. */
	s5k3lu_stereo_profile_share(priv, p);
}

#if defined(NV_I2C_DRIVER_STRUCT_PROBE_WITHOUT_I2C_DEVICE_ID_ARG) /* Linux 6.3 */
static int s5k3lu_probe(struct i2c_client *client)
#else
static int s5k3lu_probe(struct i2c_client *client,
			const struct i2c_device_id *id)
#endif
{
	struct device *dev = &client->dev;
	struct device_node *node = dev->of_node;
	struct tegracam_device *tc_dev;
	struct s5k3lu *priv;
	int err;

	dev_info(dev, "probing v4l2 sensor, client addr 0x%02x\n", client->addr);

	if (!IS_ENABLED(CONFIG_OF) || !node)
		return -EINVAL;

	priv = devm_kzalloc(dev, sizeof(struct s5k3lu), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	tc_dev = devm_kzalloc(dev,
			sizeof(struct tegracam_device), GFP_KERNEL);
	if (!tc_dev)
		return -ENOMEM;

	priv->i2c_client = tc_dev->client = client;
	tc_dev->dev = dev;
	strscpy(tc_dev->name, "s5k3lu", sizeof(tc_dev->name));
	tc_dev->dev_regmap_config = &sensor_regmap_config;
	tc_dev->sensor_ops = &s5k3lu_common_ops;
	tc_dev->v4l2sd_internal_ops = &s5k3lu_subdev_internal_ops;
	tc_dev->tcctrl_ops = &s5k3lu_ctrl_ops;

	err = tegracam_device_register(tc_dev);
	if (err) {
		dev_err(dev, "tegra camera driver registration failed\n");
		return err;
	}

	priv->tc_dev = tc_dev;
	priv->s_data = tc_dev->s_data;
	priv->subdev = &tc_dev->s_data->subdev;
	/* Mode 0 placeholders until set_mode() runs. */
	priv->line_length = S5K3LU_DEFAULT_LINE_LENGTH;
	priv->active_height = s5k3lu_frmfmt[0].size.height;
	priv->frame_length_min = S5K3LU_DEFAULT_FRAME_LENGTH;
	priv->frame_length = S5K3LU_DEFAULT_FRAME_LENGTH;
	priv->pix_clk_hz = S5K3LU_PIX_CLK_HZ;
	/* Nothing has been written to the part yet. */
	priv->inited = false;
	priv->prev_mode = -1;

	tegracam_set_privdata(tc_dev, (void *)priv);

	/* Need priv, so they cannot live in s5k3lu_parse_dt(). */
	s5k3lu_parse_gain_dt(priv);
	s5k3lu_parse_dsync_dt(priv);

	/*
	 * Serdes bring-up in probe, not power on: lock delays exceed the
	 * frame-wait timeout.
	 */
	err = s5k3lu_gmsl_serdes_setup(priv);
	if (err) {
		dev_err(dev, "%s gmsl serdes setup failed\n", __func__);
		return err;
	}

	/*
	 * Everything behind the link is reachable from here and not before.
	 * Deliberately not fatal -- see s5k3lu_eeprom_setup().
	 */
	s5k3lu_eeprom_setup(priv);
	s5k3lu_temp_setup(priv);

	/*
	 * Stereo profile must run here: after the EEPROM is reachable, before
	 * subdev register freezes the control ranges.
	 */
	s5k3lu_stereo_profile_setup(priv);

	err = tegracam_v4l2subdev_register(tc_dev, true);
	if (err) {
		dev_err(dev, "tegra camera subdev registration failed\n");
		s5k3lu_temp_teardown(priv);
		s5k3lu_eeprom_teardown(priv);
		return err;
	}

	/*
	 * Manual analog/digital gain controls, added on top of tegracam's
	 * handler. Must come after the register call above -- that is what
	 * creates the handler. See "manual gain controls".
	 */
	err = s5k3lu_gain_ctrls_init(priv);
	if (err) {
		s5k3lu_temp_teardown(priv);
		tegracam_v4l2subdev_unregister(tc_dev);
		s5k3lu_eeprom_teardown(priv);
		return err;
	}

	/*
	 * Must come after the register call above: that is what applies the
	 * DTS ranges, and the clamp those ranges cause is what this undoes.
	 */
	s5k3lu_seed_ctrl_defaults(priv);

	/*
	 * Last, once every control exists: from here the pair's probe may hand
	 * this node a stereo model and move those controls.
	 */
	s5k3lu_nodes_add(priv);
	s5k3lu_gmsl_serdes_get();

	dev_info(dev, "Detected s5k3lu sensor\n");

	return 0;
}


#if defined(NV_I2C_DRIVER_STRUCT_REMOVE_RETURN_TYPE_INT) /* Linux 6.1 */
static int s5k3lu_remove(struct i2c_client *client)
#else
static void s5k3lu_remove(struct i2c_client *client)
#endif
{
	struct camera_common_data *s_data = to_camera_common_data(&client->dev);
	struct s5k3lu *priv;

	if (!s_data)
#if defined(NV_I2C_DRIVER_STRUCT_REMOVE_RETURN_TYPE_INT) /* Linux 6.1 */
		return -EINVAL;
#else
		return;
#endif

	priv = (struct s5k3lu *)s_data->priv;

	/* First, so the pair cannot reach controls that are going away. */
	s5k3lu_nodes_del(priv);

	/* Before the link goes away -- the client lives behind it. */
	s5k3lu_temp_teardown(priv);
	s5k3lu_eeprom_teardown(priv);

	s5k3lu_gmsl_serdes_put(priv);

	tegracam_v4l2subdev_unregister(priv->tc_dev);
	tegracam_device_unregister(priv->tc_dev);

#if defined(NV_I2C_DRIVER_STRUCT_REMOVE_RETURN_TYPE_INT) /* Linux 6.1 */
	return 0;
#endif
}

static void s5k3lu_shutdown(struct i2c_client *client)
{
	struct camera_common_data *s_data = to_camera_common_data(&client->dev);

	if (s_data && s_data->priv)
		s5k3lu_gmsl_serdes_shutdown((struct s5k3lu *)s_data->priv);
}

static const struct i2c_device_id s5k3lu_id[] = {
	{ "s5k3lu", 0 },
	{ }
};

MODULE_DEVICE_TABLE(i2c, s5k3lu_id);

static struct i2c_driver s5k3lu_i2c_driver = {
	.driver = {
		.name = "s5k3lu",
		.owner = THIS_MODULE,
		.of_match_table = of_match_ptr(s5k3lu_of_match),
	},
	.probe = s5k3lu_probe,
	.remove = s5k3lu_remove,
	.shutdown = s5k3lu_shutdown,
	.id_table = s5k3lu_id,
};

module_i2c_driver(s5k3lu_i2c_driver);

MODULE_DESCRIPTION("Media Controller driver for Samsung S5K3LUSX03 over GMSL2");
MODULE_AUTHOR("CoasiaNexell");
MODULE_LICENSE("GPL v2");
MODULE_VERSION("1.7.4");
