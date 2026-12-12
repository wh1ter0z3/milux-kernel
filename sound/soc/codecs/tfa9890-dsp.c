// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * NXP TFA9890 speaker amplifier, run through its CoolFlux DSP
 *
 * A port of Xiaomi's tfa98xx driver for the Mi Pad (mocha):
 * Copyright (C) 2014 Xiaomi Corporation
 * Copyright (C) 2016 XiaoMi, Inc.
 * Author: Xiang Xiao <xiaoxiang@xiaomi.com>
 * (GPL-2.0, Xiaomi's Mi Pad kernel release, sound/soc/codecs/tfa98xx.c).
 *
 * The DSP runs NXP's speaker protection ("SpeakerBoost") from a ROM, patched
 * at start-up, and takes its speaker model, configuration, preset and
 * equalizer as parameter files over the I2C memory interface. The files are
 * the device's stock ones, named after the DT "nxp,firmware-prefix":
 *
 *   <dir>tfa9890_boot.patch, <dir>tfa9890_rom.patch, <dir>tfa9890.config
 *   <prefix>.speaker, <prefix>_{music,voice}.preset, <prefix>_{music,voice}.eq
 *
 * where <dir> is the prefix up to its last '/'. Without that property this
 * driver leaves the amplifier to tfa989x, which bypasses the DSP.
 *
 * The DSP needs the I2S clocks, so it is configured once a stream has
 * started, from a work, and the amplifier stays off until it is.
 *
 * When the DSP cannot be used, the amplifier plays in DSP bypass as tfa989x
 * runs it: its own I2S channel straight to the amplifier, the DSP off, the
 * boost in follower mode. For the rest of the boot if a file is missing (or
 * fails to load) or the calibration check refuses the DSP; for the stream
 * if the DSP does not configure, and for the rest of the boot after
 * TFA_DSP_FAILURES such failures or crashes in a row. In bypass the "DSP
 * Profile" control does nothing, "Digital Volume" (a DSP gain) likely not
 * either; the read-only "DSP Mode" control says which mode is in use.
 *
 * The amplifier's MTP holds the speaker calibration (Re0) the factory or
 * the stock software measured. It is only ever read: Xiaomi's one-time
 * calibration ("Recalibrate" and enabling MTPOTC), which writes MTP, is not
 * ported, no register of the MTP interface is writable through the regmap,
 * and the patch files may only write the DSP interface registers.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#define TFA_STATUSREG			0x00
#define  TFA_STATUS_PLLS		BIT(1)
#define  TFA_STATUS_OCDS		BIT(5)
#define  TFA_STATUS_CLKS		BIT(6)
#define  TFA_STATUS_MTPB		BIT(8)
#define  TFA_STATUS_ACS			BIT(11)
#define  TFA_STATUS_SWS			BIT(12)
#define  TFA_STATUS_WDS			BIT(13)
#define  TFA_STATUS_AREFS		BIT(15)
#define TFA_BATTERYVOLTAGE		0x01
#define TFA_TEMPERATURE			0x02
#define TFA_REVISIONNUMBER		0x03
#define  TFA_REVISION_MSK		GENMASK(7, 0)
#define TFA_I2SREG			0x04
#define  TFA_I2SREG_I2SF		GENMASK(2, 0)	/* format */
#define  TFA_I2SREG_CHS12_SHIFT		3		/* DSP input channel */
#define  TFA_I2SREG_CHS12		GENMASK(4, 3)
#define  TFA_I2SREG_CHS3		BIT(5)		/* gain channel */
#define  TFA_I2SREG_CHSA		GENMASK(7, 6)	/* amplifier input */
#define  TFA_I2SREG_I2SDOC		GENMASK(9, 8)	/* data out source */
#define  TFA_I2SREG_I2SSR		GENMASK(15, 12)	/* sample rate */
#define TFA_BAT_PROT			0x05
#define  TFA_BAT_PROT_BSST		GENMASK(5, 2)	/* safeguard threshold */
#define  TFA_BAT_PROT_BSSBY		BIT(15)		/* safeguard bypass */
#define TFA_AUDIO_CTR			0x06
#define  TFA_AUDIO_CTR_CFSM		BIT(5)		/* DSP soft mute */
#define  TFA_AUDIO_CTR_BSSS		BIT(7)		/* safeguard threshold LSB */
#define  TFA_AUDIO_CTR_VOL_SHIFT	8
#define TFA_DCDCBOOST			0x07
#define  TFA_DCDCBOOST_DCVO		GENMASK(2, 0)	/* boost voltage */
#define  TFA_DCDCBOOST_DCMCC		GENMASK(5, 3)	/* max coil current */
#define TFA_SPKR_CALIBRATION		0x08
#define TFA_SYS_CTRL			0x09
#define  TFA_SYS_CTRL_PWDN		BIT(0)
#define  TFA_SYS_CTRL_I2CR		BIT(1)
#define  TFA_SYS_CTRL_CFE		BIT(2)
#define  TFA_SYS_CTRL_AMPE		BIT(3)
#define  TFA_SYS_CTRL_DCA		BIT(4)
#define  TFA_SYS_CTRL_SBSL		BIT(5)
#define  TFA_SYS_CTRL_AMPC		BIT(6)		/* amplifier by the DSP */
#define  TFA_SYS_CTRL_DCCV		GENMASK(10, 9)	/* coil value */
#define  TFA_SYS_CTRL_ISEL		BIT(13)		/* input interface */
#define TFA_I2S_SEL_REG			0x0a
#define  TFA_I2S_SEL_DOLS		GENMASK(2, 0)	/* data out left */
#define  TFA_I2S_SEL_DORS		GENMASK(5, 3)	/* data out right */
#define  TFA_I2S_SEL_SPKL		GENMASK(8, 6)	/* inductance */
#define  TFA_I2S_SEL_SPKR		GENMASK(10, 9)	/* impedance */
#define  TFA_I2S_SEL_DCFG		GENMASK(14, 11)	/* DCDC compensation */
#define TFA_MTPKEY2_REG			0x0b
#define TFA_INTERRUPT_REG		0x0f
#define TFA_HIDE_UNHIDE_KEY		0x40
#define TFA_CURRENTSENSE2		0x47
#define TFA_CURRENTSENSE4		0x49
#define  TFA_CURRENTSENSE4_CLKGATE_DIS	BIT(2)
#define TFA_PLL_TUNE			0x59
#define TFA_MTP_CTRL_REG3		0x62
#define TFA_CF_CONTROLS			0x70
#define  TFA_CF_CONTROLS_RST		BIT(0)
#define TFA_CF_MAD			0x71
#define TFA_CF_MEM			0x72	/* 24-bit, raw I2C only */
#define TFA_CF_STATUS			0x73
#define  TFA_CF_STATUS_ACK		GENMASK(15, 8)
#define TFA_MTP_SPKR_CAL		0x80
#define  TFA_MTP_SPKR_CAL_MTPOTC	BIT(0)
#define  TFA_MTP_SPKR_CAL_MTPEX		BIT(1)
#define TFA_MTPF			0x8f

#define TFA9890_REVISION		0x80

#define TFA_STATUS_UP_MSK		(TFA_STATUS_PLLS | TFA_STATUS_MTPB | \
					 TFA_STATUS_CLKS | TFA_STATUS_AREFS)
#define TFA_STATUS_UP			(TFA_STATUS_PLLS | TFA_STATUS_CLKS | \
					 TFA_STATUS_AREFS)

/* I2SF values */
#define TFA_I2SF_MSB_J			2
#define TFA_I2SF_PHILIPS		3
#define TFA_I2SF_LSB_J_16		4
#define TFA_I2SF_LSB_J_18		5
#define TFA_I2SF_LSB_J_20		6
#define TFA_I2SF_LSB_J_24		7

/* CHS12 values */
#define TFA_CHS12_LEFT			1
#define TFA_CHS12_RIGHT			2

/* The stock music settings (Xiaomi nvaudio_conf.xml, "speaker" device) */
#define TFA_STOCK_PLL_TUNE		0x05cf
#define TFA_STOCK_DCVO			5	/* 8.5 V */
#define TFA_STOCK_DCMCC			3	/* 1.9 A */
#define TFA_STOCK_BSST			8	/* with BSSS 0: 3.53 V */
#define TFA_STOCK_DCCV			1	/* 1 uH */
#define TFA_STOCK_SPKL			3	/* 39 uH */
#define TFA_STOCK_SPKR			0	/* impedance: auto */
#define TFA_CHSA_LEFT			0
#define TFA_CHSA_RIGHT			1
#define TFA_CHSA_DSP			2
#define TFA_I2SDOC_DSP			0
/* Output Channel Mux: Current, Gain, AEC */
#define TFA_DO_CURRENT			0
#define TFA_DO_GAIN			1
#define TFA_DO_AEC			2

/* DSP message interface */
#define TFA_MODULE_SPEAKERBOOST		(128 + 1)
#define TFA_MODULE_BIQUADFILTERBANK	(128 + 2)
#define TFA_PARAM_SET_LSMODEL		0x06
#define TFA_PARAM_SET_PRESET		0x0d
#define TFA_PARAM_SET_CONFIG		0x0e

/* DSP memory words read by the monitor */
#define TFA_DSP_CRASH_WORD		0x00666
#define TFA_DSP_CRASH_VALUE		0x7fffff
#define TFA_DSP_PILOT_TONE		0x1029a

enum tfa_fw {
	TFA_FW_BOOT,
	TFA_FW_ROM,
	TFA_FW_SPEAKER,
	TFA_FW_CONFIG,
	TFA_FW_PRESET,
	TFA_FW_EQUALIZER,
	TFA_FW_NUMBER
};

enum tfa_profile {
	TFA_PROFILE_MUSIC,
	TFA_PROFILE_VOICE,
	TFA_PROFILE_NUMBER
};

enum tfa_mute {
	TFA_MUTE_OFF,
	TFA_MUTE_DIGITAL,
	TFA_MUTE_AMPLIFIER,
};

/* DSP bypass, as tfa989x: speaker 8 ohm, current sense setting */
#define TFA_BYPASS_SPKR			3
#define TFA_BYPASS_CURRENTSENSE2	0x7be1

/* A failed start is retried after 10 ms, doubling, this many times */
#define TFA_START_RETRIES		8
#define TFA_MONITOR_MS			5000
/* DSP failures in a row (no good monitor check between) before bypass */
#define TFA_DSP_FAILURES		3

struct tfa9890 {
	struct device *dev;
	struct i2c_client *i2c;
	struct regmap *regmap;
	struct regulator *vddd;

	struct workqueue_struct *wq;
	struct delayed_work start_work;
	struct delayed_work monitor_work;

	/* everything below, and the chip */
	struct mutex lock;

	const char *fw_name[TFA_FW_NUMBER];
	const struct firmware *fw[TFA_FW_NUMBER];
	bool fw_chg[TFA_FW_NUMBER];
	const char *profile_preset[TFA_PROFILE_NUMBER];
	const char *profile_eq[TFA_PROFILE_NUMBER];
	unsigned int profile;

	unsigned int chs12;	/* the stereo side, as the DSP input channel */
	unsigned int fmt;
	unsigned int start_tries;

	/*
	 * The amplifier plays while DAPM wants it (amp_wanted) and the chip is
	 * configured (ready): the DSP, or the bypass; a stream is between
	 * unmute and mute.
	 */
	bool streaming;
	bool amp_wanted;
	bool ready;

	/*
	 * The chip is set up for DSP bypass; wanted for this stream
	 * (stream_bypass) or for the boot (dsp_disabled).
	 */
	bool bypass;
	bool stream_bypass;
	bool dsp_disabled;
	unsigned int dsp_failures;
	/* the DSP mode's I2S_SEL DCFG/SPKR and SYS_CTRL AMPC, for going back */
	unsigned int dsp_i2s_sel;
	unsigned int dsp_sys_ctrl;

	bool dsp_crash;
	unsigned int pilot_tone;
};

/* ---- raw I2C: the DSP memory interface and the patch records ---- */

static int tfa_raw_write(struct tfa9890 *tfa, u8 reg, const void *data,
			 size_t len)
{
	u8 *buf;
	int ret;

	buf = kmalloc(len + 1, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	buf[0] = reg;
	memcpy(buf + 1, data, len);

	ret = i2c_master_send(tfa->i2c, buf, len + 1);
	kfree(buf);
	if (ret < 0)
		return ret;

	return ret == len + 1 ? 0 : -EIO;
}

static int tfa_raw_read(struct tfa9890 *tfa, u8 reg, void *data, size_t len)
{
	struct i2c_client *client = tfa->i2c;
	struct i2c_msg msgs[2] = {
		{
			.addr = client->addr,
			.flags = client->flags,
			.len = 1,
			.buf = &reg,
		}, {
			.addr = client->addr,
			.flags = client->flags | I2C_M_RD,
			.len = len,
			.buf = data,
		},
	};
	int ret;

	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;

	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

static int tfa_read_cf_mem(struct tfa9890 *tfa, unsigned int *val)
{
	u8 buf[3];
	int ret;

	ret = tfa_raw_read(tfa, TFA_CF_MEM, buf, sizeof(buf));
	if (ret)
		return ret;

	*val = (buf[0] << 16) | (buf[1] << 8) | buf[2];
	return 0;
}

static int tfa_read_dsp(struct tfa9890 *tfa, unsigned int addr,
			unsigned int *val)
{
	int ret;

	/* bits 16-18 of the address select the memory, as Xiaomi has it */
	ret = regmap_write(tfa->regmap, TFA_CF_CONTROLS, (addr >> 15) & 0x0e);
	if (ret)
		return ret;

	ret = regmap_write(tfa->regmap, TFA_CF_MAD, addr & 0xffff);
	if (ret)
		return ret;

	return tfa_read_cf_mem(tfa, val);
}

/* ---- chip control; tfa->lock held ---- */

/*
 * TFA9890 PLL tuning behind the hidden-register key, cleared by any reset.
 * The stock HAL wrote 0x05cf to register 0x59 at every start.
 */
static int tfa9890_specific(struct tfa9890 *tfa)
{
	int ret;

	ret = regmap_write(tfa->regmap, TFA_HIDE_UNHIDE_KEY, 0x5a6b);
	if (ret)
		return ret;

	ret = regmap_write(tfa->regmap, TFA_PLL_TUNE, TFA_STOCK_PLL_TUNE);

	/* lock again whatever happened */
	regmap_write(tfa->regmap, TFA_HIDE_UNHIDE_KEY, 0x0000);

	return ret;
}

/*
 * Reset the registers (I2CR) and put the cached configuration back. What
 * would play or tell the DSP it is configured is cleared first.
 */
static int tfa_reset(struct tfa9890 *tfa)
{
	int ret;

	ret = regmap_clear_bits(tfa->regmap, TFA_SYS_CTRL, TFA_SYS_CTRL_AMPE |
				TFA_SYS_CTRL_DCA | TFA_SYS_CTRL_SBSL);
	if (ret)
		return ret;

	/* around the regmap: I2CR must not land in the cache */
	ret = i2c_smbus_write_word_swapped(tfa->i2c, TFA_SYS_CTRL,
					   TFA_SYS_CTRL_I2CR);
	if (ret < 0)
		return ret;

	regcache_mark_dirty(tfa->regmap);
	ret = regcache_sync(tfa->regmap);
	if (ret)
		return ret;

	return tfa9890_specific(tfa);
}

static int tfa_reset_dsp(struct tfa9890 *tfa)
{
	unsigned int sense4;
	int ret;

	ret = regmap_read(tfa->regmap, TFA_CURRENTSENSE4, &sense4);
	if (ret)
		return ret;

	/* no clock gating while the DSP resets */
	ret = regmap_write(tfa->regmap, TFA_CURRENTSENSE4,
			   sense4 | TFA_CURRENTSENSE4_CLKGATE_DIS);
	if (ret)
		return ret;

	ret = regmap_set_bits(tfa->regmap, TFA_CF_CONTROLS, TFA_CF_CONTROLS_RST);

	regmap_write(tfa->regmap, TFA_CURRENTSENSE4, sense4);

	return ret;
}

static int tfa_wait_clock(struct tfa9890 *tfa)
{
	unsigned int status = 0;
	int tries, ret;

	for (tries = 10; tries > 0; tries--) {
		ret = regmap_read(tfa->regmap, TFA_STATUSREG, &status);
		if (ret)
			return ret;
		if ((status & TFA_STATUS_UP_MSK) == TFA_STATUS_UP)
			return 0;
		usleep_range(1000, 2000);
	}

	dev_dbg(tfa->dev, "no I2S clock yet (status %#06x)\n", status);
	return -EBUSY;
}

static int tfa_mute(struct tfa9890 *tfa, enum tfa_mute mute)
{
	struct regmap *map = tfa->regmap;
	unsigned int status;
	int ret, tries;

	switch (mute) {
	case TFA_MUTE_OFF:
		/* in bypass, the amplifier alone: no DSP, boost a follower */
		if (tfa->bypass)
			return regmap_update_bits(map, TFA_SYS_CTRL,
						  TFA_SYS_CTRL_DCA |
						  TFA_SYS_CTRL_AMPE,
						  TFA_SYS_CTRL_AMPE);

		/*
		 * The amplifier, its boost still in follower mode, then the
		 * boost, then the DSP soft mute (a 1 ms ramp) lifted.
		 */
		ret = regmap_set_bits(map, TFA_AUDIO_CTR, TFA_AUDIO_CTR_CFSM);
		if (ret)
			return ret;
		ret = regmap_update_bits(map, TFA_SYS_CTRL,
					 TFA_SYS_CTRL_DCA | TFA_SYS_CTRL_AMPE,
					 TFA_SYS_CTRL_AMPE);
		if (ret)
			return ret;
		usleep_range(2000, 3000);
		ret = regmap_set_bits(map, TFA_SYS_CTRL, TFA_SYS_CTRL_DCA);
		if (ret)
			return ret;
		usleep_range(1000, 2000);
		return regmap_clear_bits(map, TFA_AUDIO_CTR, TFA_AUDIO_CTR_CFSM);

	case TFA_MUTE_DIGITAL:
		/* the amplifier on under the DSP's mute, as calibration wants */
		ret = regmap_set_bits(map, TFA_AUDIO_CTR, TFA_AUDIO_CTR_CFSM);
		if (ret)
			return ret;
		return regmap_update_bits(map, TFA_SYS_CTRL,
					  TFA_SYS_CTRL_DCA | TFA_SYS_CTRL_AMPE,
					  TFA_SYS_CTRL_AMPE);

	case TFA_MUTE_AMPLIFIER:
		/* the other way round: soft mute, its ramp, then off */
		ret = regmap_set_bits(map, TFA_AUDIO_CTR, TFA_AUDIO_CTR_CFSM);
		if (ret)
			return ret;
		usleep_range(1000, 2000);
		ret = regmap_clear_bits(map, TFA_SYS_CTRL,
					TFA_SYS_CTRL_DCA | TFA_SYS_CTRL_AMPE);
		if (ret)
			return ret;
		ret = regmap_clear_bits(map, TFA_AUDIO_CTR, TFA_AUDIO_CTR_CFSM);
		if (ret)
			return ret;

		/* wait for the amplifier to stop switching */
		for (tries = 10; tries > 0; tries--) {
			ret = regmap_read(map, TFA_STATUSREG, &status);
			if (ret)
				return ret;
			if (!(status & TFA_STATUS_SWS))
				return 0;
			usleep_range(10000, 11000);
		}
		dev_warn(tfa->dev, "amplifier still switching\n");
		return 0;
	}

	return -EINVAL;
}

/* Put the amplifier where amp_wanted says, once the chip is configured */
static void tfa_amp_update(struct tfa9890 *tfa)
{
	if (!tfa->ready)
		return;

	tfa_mute(tfa, tfa->amp_wanted ? TFA_MUTE_OFF : TFA_MUTE_AMPLIFIER);
}

static void tfa_set_ready(struct tfa9890 *tfa, bool ready)
{
	tfa->ready = ready;
	if (ready)
		tfa_amp_update(tfa);
	else
		tfa_mute(tfa, TFA_MUTE_AMPLIFIER);
}

/* Bypass: the amplifier input is this side's I2S channel, as the mux says */
static unsigned int tfa_bypass_chsa(struct tfa9890 *tfa)
{
	unsigned int i2sreg;

	if (regmap_read(tfa->regmap, TFA_I2SREG, &i2sreg))
		i2sreg = FIELD_PREP(TFA_I2SREG_CHS12, tfa->chs12);

	/* Mono has no bypass equivalent: the left channel then */
	return FIELD_GET(TFA_I2SREG_CHS12, i2sreg) == TFA_CHS12_RIGHT ?
	       TFA_CHSA_RIGHT : TFA_CHSA_LEFT;
}

/*
 * DSP bypass, tfa989x's: the amplifier from I2S, DCDC compensation off, the
 * speaker 8 ohm, the DSP off and not configured, the boost in follower mode
 * (DCA stays clear: tfa_mute() leaves it so) and the amplifier under I2C
 * control (AMPC). The PLL tuning tfa989x sets (0x59 bits 0-1) is in the
 * stock value tfa9890_specific() keeps written; the current sense setting
 * is lost at every I2C reset, so it is written each time. The boost voltage
 * and coil current stay the stock ones.
 */
static int tfa_setup_bypass(struct tfa9890 *tfa)
{
	struct regmap *map = tfa->regmap;
	unsigned int chsa = tfa_bypass_chsa(tfa);
	int ret;

	tfa_set_ready(tfa, false);

	ret = regmap_clear_bits(map, TFA_SYS_CTRL,
				TFA_SYS_CTRL_CFE | TFA_SYS_CTRL_SBSL |
				TFA_SYS_CTRL_DCA | TFA_SYS_CTRL_AMPC);
	if (ret)
		return ret;

	ret = regmap_update_bits(map, TFA_I2SREG, TFA_I2SREG_CHSA,
				 FIELD_PREP(TFA_I2SREG_CHSA, chsa));
	if (ret)
		return ret;

	ret = regmap_update_bits(map, TFA_I2S_SEL_REG,
				 TFA_I2S_SEL_DCFG | TFA_I2S_SEL_SPKR,
				 FIELD_PREP(TFA_I2S_SEL_SPKR, TFA_BYPASS_SPKR));
	if (ret)
		return ret;

	ret = regmap_write(map, TFA_CURRENTSENSE2, TFA_BYPASS_CURRENTSENSE2);
	if (ret)
		return ret;

	/* no DSP to lift its soft mute later */
	ret = regmap_clear_bits(map, TFA_AUDIO_CTR, TFA_AUDIO_CTR_CFSM);
	if (ret)
		return ret;

	if (!tfa->bypass)
		dev_info(tfa->dev, "DSP bypass, amplifier on the I2S %s channel\n",
			 chsa == TFA_CHSA_RIGHT ? "right" : "left");
	tfa->bypass = true;

	return 0;
}

/*
 * Back from bypass to the DSP mode's settings, then an I2C reset for the
 * rest (the current sense setting) and a full download.
 */
static int tfa_setup_dsp(struct tfa9890 *tfa)
{
	struct regmap *map = tfa->regmap;
	int ret, id;

	tfa_set_ready(tfa, false);

	ret = regmap_update_bits(map, TFA_I2SREG, TFA_I2SREG_CHSA,
				 FIELD_PREP(TFA_I2SREG_CHSA, TFA_CHSA_DSP));
	if (ret)
		return ret;

	ret = regmap_update_bits(map, TFA_I2S_SEL_REG,
				 TFA_I2S_SEL_DCFG | TFA_I2S_SEL_SPKR,
				 tfa->dsp_i2s_sel);
	if (ret)
		return ret;

	ret = regmap_update_bits(map, TFA_SYS_CTRL,
				 TFA_SYS_CTRL_CFE | TFA_SYS_CTRL_AMPC,
				 TFA_SYS_CTRL_CFE | tfa->dsp_sys_ctrl);
	if (ret)
		return ret;

	ret = tfa_reset(tfa);
	if (ret)
		return ret;

	for (id = 0; id < TFA_FW_NUMBER; id++)
		tfa->fw_chg[id] = true;
	tfa->bypass = false;
	dev_info(tfa->dev, "leaving DSP bypass\n");

	return 0;
}

/* Play in bypass, setting it up if not yet; the amplifier stays off if not */
static void tfa_start_bypass(struct tfa9890 *tfa)
{
	int ret;

	if (tfa->bypass && tfa->ready)
		return;

	ret = tfa_setup_bypass(tfa);
	if (ret) {
		dev_err(tfa->dev,
			"DSP bypass failed (%d), amplifier off until the next stream\n",
			ret);
		return;
	}

	tfa_set_ready(tfa, true);
}

/* The DSP failed to configure or crashed: give it up after a few in a row */
static void tfa_dsp_failed(struct tfa9890 *tfa)
{
	if (++tfa->dsp_failures < TFA_DSP_FAILURES || tfa->dsp_disabled)
		return;

	dev_warn(tfa->dev,
		 "DSP failed %u times in a row, using DSP bypass until reboot\n",
		 tfa->dsp_failures);
	tfa->dsp_disabled = true;
}

/*
 * The speaker calibration (Re0) in MTP: MTPEX says it is there, and the DSP
 * reads it when told it is configured (SBSL). Without it, MTPOTC decides
 * what SBSL does: 0 calibrates at every start into RAM only, 1 starts the
 * one-time calibration that stores the result in MTP. That one is never
 * started here.
 */
static int tfa_check_calibration(struct tfa9890 *tfa, bool *calibrated)
{
	unsigned int mtp;
	int ret;

	ret = regmap_read(tfa->regmap, TFA_MTP_SPKR_CAL, &mtp);
	if (ret)
		return ret;

	*calibrated = mtp & TFA_MTP_SPKR_CAL_MTPEX;
	if (*calibrated)
		return 0;

	if (mtp & TFA_MTP_SPKR_CAL_MTPOTC) {
		dev_warn(tfa->dev,
			 "not calibrated and one-time calibration armed (MTP %#06x): that would write MTP, using DSP bypass\n",
			 mtp);
		return -EPERM;
	}

	/*
	 * Without a stored calibration, run no DSP: a misread or an unknown
	 * MTP state must never end in a calibration. Bypass it instead.
	 */
	dev_warn(tfa->dev,
		 "not calibrated (MTP %#06x): not starting the DSP, using DSP bypass\n",
		 mtp);
	return -EPERM;
}

/*
 * A patch file: a 6-byte header, then records of a 16-bit little-endian
 * length and that many bytes, a register and the data written from it on.
 * Only the DSP interface registers may be written.
 */
static int tfa_download_patch(struct tfa9890 *tfa, const struct firmware *fw)
{
	size_t i, sz;
	u8 reg;
	int ret;

	if (fw->size <= 6)
		return -EINVAL;

	for (i = 6; i < fw->size; i += sz) {
		if (fw->size - i < 2)
			return -EINVAL;
		sz = fw->data[i] | (fw->data[i + 1] << 8);
		i += 2;

		if (sz < 2 || sz > fw->size - i) {
			dev_err(tfa->dev, "bad patch record at %#zx (%#zx)\n",
				i, sz);
			return -EINVAL;
		}

		reg = fw->data[i];
		if (reg < TFA_CF_CONTROLS || reg > TFA_CF_MEM) {
			dev_err(tfa->dev,
				"patch record at %#zx writes register %#04x, refused\n",
				i, reg);
			return -EINVAL;
		}

		ret = tfa_raw_write(tfa, reg, &fw->data[i + 1], sz - 1);
		if (ret) {
			dev_err(tfa->dev, "patch record at %#zx failed: %d\n",
				i, ret);
			return ret;
		}
	}

	return 0;
}

/* Hand the DSP a message (written to its ID word and on) and check it */
static int tfa_dsp_message(struct tfa9890 *tfa, int module_id, int param_id,
			   const void *data, size_t size)
{
	unsigned int status;
	int ret, tries;
	u8 buf[7] = {
		0x00, 0x02,		/* CF_CONTROLS: XMEM */
		0x00, 0x01,		/* CF_MAD: the ID word */
		0x00, module_id, param_id,	/* CF_MEM */
	};

	ret = tfa_raw_write(tfa, TFA_CF_CONTROLS, buf, sizeof(buf));
	if (ret) {
		dev_err(tfa->dev, "DSP message header: %d\n", ret);
		return ret;
	}

	if (data) {
		ret = tfa_raw_write(tfa, TFA_CF_MEM, data, size);
		if (ret) {
			dev_err(tfa->dev, "DSP message data: %d\n", ret);
			return ret;
		}
	}

	/* CF_CONTROLS: req, interrupt, XMEM: wake the DSP and wait */
	ret = regmap_write(tfa->regmap, TFA_CF_CONTROLS, 0x0112);
	if (ret)
		return ret;

	for (tries = 10; tries > 0; tries--) {
		ret = regmap_read(tfa->regmap, TFA_CF_STATUS, &status);
		if (ret)
			return ret;
		if ((status & TFA_CF_STATUS_ACK) == 0x0100)
			break;
		usleep_range(1000, 2000);
	}
	if (!tries) {
		dev_err(tfa->dev, "DSP does not answer\n");
		return -EBUSY;
	}

	/* its result, at the status word (CF_MAD 0, still XMEM) */
	buf[3] = 0x00;
	ret = tfa_raw_write(tfa, TFA_CF_CONTROLS, buf, 4);
	if (ret)
		return ret;

	ret = tfa_read_cf_mem(tfa, &status);
	if (ret)
		return ret;
	if (status) {
		dev_err(tfa->dev, "DSP refused module %#x param %#x: %#x\n",
			module_id, param_id, status);
		return -EINVAL;
	}

	return 0;
}

static int tfa_download_and_verify(struct tfa9890 *tfa, int module_id,
				   int param_id, const struct firmware *fw)
{
	u8 *buf;
	int ret;

	if (!fw->size || fw->size % 3) {
		dev_err(tfa->dev, "parameter file of %zu bytes, not words\n",
			fw->size);
		return -EINVAL;
	}

	ret = tfa_dsp_message(tfa, module_id, param_id, fw->data, fw->size);
	if (ret)
		return ret;

	/* read it back: the same message without data, then the data */
	ret = tfa_dsp_message(tfa, module_id, param_id, NULL, 0);
	if (ret)
		return ret;

	ret = regmap_write(tfa->regmap, TFA_CF_MAD, 0x0002);
	if (ret)
		return ret;

	buf = kmalloc(fw->size, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	ret = tfa_raw_read(tfa, TFA_CF_MEM, buf, fw->size);
	if (!ret && memcmp(fw->data, buf, fw->size)) {
		dev_err(tfa->dev,
			"module %#x param %#x reads back different\n",
			module_id, param_id);
		ret = -EIO;
	}

	kfree(buf);
	return ret;
}

static bool tfa_fw_pending(struct tfa9890 *tfa)
{
	int id;

	for (id = 0; id < TFA_FW_NUMBER; id++)
		if (!tfa->fw[id] || tfa->fw_chg[id])
			return true;

	return false;
}

/*
 * Load what is not loaded yet. A file that does not load means bypass for
 * the boot (the caller's), so it is said once, here.
 */
static int tfa_request_firmware(struct tfa9890 *tfa)
{
	int id, ret;

	for (id = 0; id < TFA_FW_NUMBER; id++) {
		if (tfa->fw[id])
			continue;

		ret = firmware_request_nowarn(&tfa->fw[id], tfa->fw_name[id],
					      tfa->dev);
		if (ret) {
			dev_warn(tfa->dev,
				 "stock DSP files not found (%s: %d), using DSP bypass\n",
				 tfa->fw_name[id], ret);
			tfa->fw[id] = NULL;
			return ret;
		}
		tfa->fw_chg[id] = true;
	}

	return 0;
}

/*
 * Xiaomi's download: under the DSP's mute, each changed file from the boot
 * patch on (a new patch reloads all after it), then SBSL for the DSP to
 * take the settings and the calibration.
 */
static int tfa_download(struct tfa9890 *tfa)
{
	const struct firmware *fw;
	unsigned int mtp;
	bool calibrated;
	int ret, id, tries;

	ret = tfa_check_calibration(tfa, &calibrated);
	if (ret)
		return ret;

	tfa->ready = false;
	ret = tfa_mute(tfa, TFA_MUTE_DIGITAL);
	if (ret)
		return ret;

	for (id = 0; id < TFA_FW_NUMBER; id++) {
		if (!tfa->fw_chg[id])
			continue;

		fw = tfa->fw[id];
		dev_info(tfa->dev, "download %s\n", tfa->fw_name[id]);

		switch (id) {
		case TFA_FW_BOOT:
			/* the DSP restarts: it is not configured until SBSL */
			ret = regmap_clear_bits(tfa->regmap, TFA_SYS_CTRL,
						TFA_SYS_CTRL_SBSL);
			if (ret)
				return ret;
			ret = tfa_reset_dsp(tfa);
			if (ret)
				return ret;
			ret = tfa_wait_clock(tfa);
			if (ret)
				return ret;
			ret = tfa_download_patch(tfa, fw);
			if (ret)
				return ret;
			tfa->fw_chg[TFA_FW_ROM] = true;
			break;
		case TFA_FW_ROM:
			ret = tfa_download_patch(tfa, fw);
			if (ret)
				return ret;
			tfa->fw_chg[TFA_FW_SPEAKER] = true;
			tfa->fw_chg[TFA_FW_CONFIG] = true;
			tfa->fw_chg[TFA_FW_PRESET] = true;
			tfa->fw_chg[TFA_FW_EQUALIZER] = true;
			break;
		case TFA_FW_SPEAKER:
			ret = tfa_download_and_verify(tfa,
						      TFA_MODULE_SPEAKERBOOST,
						      TFA_PARAM_SET_LSMODEL, fw);
			break;
		case TFA_FW_CONFIG:
			ret = tfa_download_and_verify(tfa,
						      TFA_MODULE_SPEAKERBOOST,
						      TFA_PARAM_SET_CONFIG, fw);
			break;
		case TFA_FW_PRESET:
			ret = tfa_download_and_verify(tfa,
						      TFA_MODULE_SPEAKERBOOST,
						      TFA_PARAM_SET_PRESET, fw);
			break;
		case TFA_FW_EQUALIZER:
			ret = tfa_download_and_verify(tfa,
						      TFA_MODULE_BIQUADFILTERBANK,
						      0, fw);
			break;
		}
		if (ret)
			return ret;

		tfa->fw_chg[id] = false;
	}

	/* settings loaded: the DSP takes them, and Re0 from MTP */
	ret = regmap_set_bits(tfa->regmap, TFA_SYS_CTRL, TFA_SYS_CTRL_SBSL);
	if (ret)
		return ret;

	if (!calibrated) {
		/* calibration into RAM: give it the time Xiaomi waited */
		msleep(1000);
		dev_info(tfa->dev, "DSP configured, calibrated at start\n");
		return 0;
	}

	for (tries = 10; tries > 0; tries--) {
		ret = regmap_read(tfa->regmap, TFA_MTP_SPKR_CAL, &mtp);
		if (!ret && (mtp & TFA_MTP_SPKR_CAL_MTPEX))
			break;
		msleep(100);
	}
	if (!tries)
		dev_warn(tfa->dev, "calibration flag gone (MTP %#06x)\n", mtp);
	else
		dev_info(tfa->dev, "DSP configured, calibration from MTP\n");

	return 0;
}

static void tfa_start_work(struct work_struct *work)
{
	struct tfa9890 *tfa = container_of(to_delayed_work(work),
					   struct tfa9890, start_work);
	bool dsp_failure = false;
	unsigned int delay;
	int ret;

	mutex_lock(&tfa->lock);

	if (!tfa->streaming)
		goto out;

	ret = tfa_wait_clock(tfa);
	if (ret)
		goto retry;

	if (tfa->dsp_disabled || tfa->stream_bypass) {
		tfa_start_bypass(tfa);
		goto out;
	}

	if (tfa->bypass) {
		ret = tfa_setup_dsp(tfa);
		if (ret)
			goto retry;
	}

	if (tfa_fw_pending(tfa)) {
		ret = tfa_request_firmware(tfa);
		if (ret) {
			/* the files will not appear: not retried this boot */
			tfa->dsp_disabled = true;
			tfa_start_bypass(tfa);
			goto out;
		}

		ret = tfa_download(tfa);
		if (ret == -EPERM) {
			/* the calibration will not change either */
			tfa->dsp_disabled = true;
			tfa_start_bypass(tfa);
			goto out;
		}
		if (ret) {
			dsp_failure = true;
			goto retry;
		}
	}

	tfa->start_tries = 0;
	tfa_set_ready(tfa, true);
	goto out;

retry:
	if (tfa->start_tries < TFA_START_RETRIES) {
		delay = 10 << tfa->start_tries++;
		dev_dbg(tfa->dev, "start failed (%d), retry in %u ms\n",
			ret, delay);
		queue_delayed_work(tfa->wq, &tfa->start_work,
				   msecs_to_jiffies(delay));
	} else if (dsp_failure) {
		dev_warn(tfa->dev,
			 "DSP start failed (%d), using DSP bypass for this stream\n",
			 ret);
		tfa_dsp_failed(tfa);
		tfa->stream_bypass = true;
		tfa_start_bypass(tfa);
	} else {
		dev_err(tfa->dev,
			"start failed (%d), amplifier off until the next stream\n",
			ret);
		tfa_set_ready(tfa, false);
	}
out:
	mutex_unlock(&tfa->lock);
}

static void tfa_monitor_work(struct work_struct *work)
{
	struct tfa9890 *tfa = container_of(to_delayed_work(work),
					   struct tfa9890, monitor_work);
	unsigned int status, val;
	int ret, id;

	mutex_lock(&tfa->lock);

	if (!tfa->streaming)
		goto unlock;
	if (!tfa->ready)
		goto requeue;

	ret = regmap_read(tfa->regmap, TFA_STATUSREG, &status);
	if (ret)
		goto read_failed;

	if (tfa->bypass) {
		/* no DSP to watch: only the over current */
		status &= TFA_STATUS_OCDS;
	} else if (!(status & (TFA_STATUS_ACS | TFA_STATUS_WDS |
			     TFA_STATUS_OCDS))) {
		ret = tfa_read_dsp(tfa, TFA_DSP_CRASH_WORD, &val);
		if (ret)
			goto read_failed;
		if (val == TFA_DSP_CRASH_VALUE)
			status |= TFA_STATUS_WDS;
		else
			tfa->dsp_failures = 0;
	}

	if (status & (TFA_STATUS_ACS | TFA_STATUS_WDS)) {
		dev_err(tfa->dev, "DSP crashed (status %#06x), restarting\n",
			status);
		tfa->dsp_crash = true;
		if (!tfa_read_dsp(tfa, TFA_DSP_PILOT_TONE, &val))
			tfa->pilot_tone = val;

		tfa_dsp_failed(tfa);
		tfa_set_ready(tfa, false);
		ret = tfa_reset(tfa);
		if (ret)
			dev_err(tfa->dev, "reset failed: %d\n", ret);

		for (id = 0; id < TFA_FW_NUMBER; id++)
			tfa->fw_chg[id] = true;
		tfa->start_tries = 0;
		queue_delayed_work(tfa->wq, &tfa->start_work, 0);
	} else if (status & TFA_STATUS_OCDS) {
		dev_err(tfa->dev, "over current (status %#06x), repowering\n",
			status);
		tfa_set_ready(tfa, false);
		regmap_set_bits(tfa->regmap, TFA_SYS_CTRL, TFA_SYS_CTRL_PWDN);
		usleep_range(5000, 6000);
		regmap_clear_bits(tfa->regmap, TFA_SYS_CTRL, TFA_SYS_CTRL_PWDN);
		tfa->start_tries = 0;
		queue_delayed_work(tfa->wq, &tfa->start_work, 0);
	}
	goto requeue;

read_failed:
	dev_warn_ratelimited(tfa->dev, "monitor cannot read: %d\n", ret);
requeue:
	queue_delayed_work(tfa->wq, &tfa->monitor_work,
			   msecs_to_jiffies(TFA_MONITOR_MS));
unlock:
	mutex_unlock(&tfa->lock);
}

static void tfa_stop_works(struct tfa9890 *tfa)
{
	mutex_lock(&tfa->lock);
	tfa->streaming = false;
	mutex_unlock(&tfa->lock);

	cancel_delayed_work_sync(&tfa->monitor_work);
	cancel_delayed_work_sync(&tfa->start_work);
}

/* ---- ASoC ---- */

static int tfa_amp_event(struct snd_soc_dapm_widget *w,
			 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct tfa9890 *tfa = snd_soc_component_get_drvdata(component);

	mutex_lock(&tfa->lock);
	tfa->amp_wanted = SND_SOC_DAPM_EVENT_ON(event);
	tfa_amp_update(tfa);
	mutex_unlock(&tfa->lock);

	return 0;
}

/*
 * The DSP input channel; in bypass the amplifier's (CHSA) follows it, Mono
 * as Left.
 */
static int tfa_amp_input_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_dapm_kcontrol_to_component(kcontrol);
	struct tfa9890 *tfa = snd_soc_component_get_drvdata(component);
	int ret;

	ret = snd_soc_dapm_put_enum_double(kcontrol, ucontrol);
	if (ret < 0)
		return ret;

	mutex_lock(&tfa->lock);
	if (tfa->bypass)
		regmap_update_bits(tfa->regmap, TFA_I2SREG, TFA_I2SREG_CHSA,
				   FIELD_PREP(TFA_I2SREG_CHSA,
					      tfa_bypass_chsa(tfa)));
	mutex_unlock(&tfa->lock);

	return ret;
}

static const char * const tfa_chs12_text[] = { "Left", "Right", "Mono" };
static const unsigned int tfa_chs12_values[] = { 1, 2, 3 };
static SOC_VALUE_ENUM_SINGLE_DECL(tfa_chs12_enum, TFA_I2SREG,
				  TFA_I2SREG_CHS12_SHIFT, 0x3,
				  tfa_chs12_text, tfa_chs12_values);
static const struct snd_kcontrol_new tfa_chs12_mux =
	SOC_DAPM_ENUM_EXT("Amp Input", tfa_chs12_enum,
			  snd_soc_dapm_get_enum_double, tfa_amp_input_put);

static const struct snd_soc_dapm_widget tfa_dapm_widgets[] = {
	SND_SOC_DAPM_AIF_IN("AIFINL", "HiFi Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("AIFINR", "HiFi Playback", 1, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_MUX("Amp Input", SND_SOC_NOPM, 0, 0, &tfa_chs12_mux),
	SND_SOC_DAPM_OUT_DRV_E("Amp", SND_SOC_NOPM, 0, 0, NULL, 0,
			       tfa_amp_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("OUT"),
};

static const struct snd_soc_dapm_route tfa_dapm_routes[] = {
	{ "Amp Input", "Left", "AIFINL" },
	{ "Amp Input", "Right", "AIFINR" },
	{ "Amp Input", "Mono", "AIFINL" },
	{ "Amp Input", "Mono", "AIFINR" },
	{ "Amp", NULL, "Amp Input" },
	{ "OUT", NULL, "Amp" },
};

static int tfa_profile_get(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa9890 *tfa = snd_soc_component_get_drvdata(component);

	ucontrol->value.enumerated.item[0] = tfa->profile;
	return 0;
}

/*
 * A profile is a preset and an equalizer: loaded at the next start, or at
 * once while playing (the DSP mutes for it).
 */
static int tfa_profile_put(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa9890 *tfa = snd_soc_component_get_drvdata(component);
	unsigned int profile = ucontrol->value.enumerated.item[0];
	bool streaming;

	if (profile >= TFA_PROFILE_NUMBER)
		return -EINVAL;

	mutex_lock(&tfa->lock);
	if (profile == tfa->profile) {
		mutex_unlock(&tfa->lock);
		return 0;
	}

	tfa->profile = profile;
	/* in bypass, kept for when the DSP runs again: nothing to load now */
	tfa->fw_name[TFA_FW_PRESET] = tfa->profile_preset[profile];
	tfa->fw_name[TFA_FW_EQUALIZER] = tfa->profile_eq[profile];
	release_firmware(tfa->fw[TFA_FW_PRESET]);
	release_firmware(tfa->fw[TFA_FW_EQUALIZER]);
	tfa->fw[TFA_FW_PRESET] = NULL;
	tfa->fw[TFA_FW_EQUALIZER] = NULL;

	streaming = tfa->streaming && !tfa->bypass;
	if (streaming)
		tfa->start_tries = 0;
	mutex_unlock(&tfa->lock);

	if (streaming)
		queue_delayed_work(tfa->wq, &tfa->start_work, 0);

	return 1;
}

static const char * const tfa_profile_text[] = { "Music", "Voice" };
static SOC_ENUM_SINGLE_EXT_DECL(tfa_profile_enum, tfa_profile_text);

static int tfa_mode_get(struct snd_kcontrol *kcontrol,
			struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa9890 *tfa = snd_soc_component_get_drvdata(component);

	mutex_lock(&tfa->lock);
	ucontrol->value.enumerated.item[0] = tfa->bypass;
	mutex_unlock(&tfa->lock);

	return 0;
}

static const char * const tfa_mode_text[] = { "DSP", "Bypass" };
static SOC_ENUM_SINGLE_EXT_DECL(tfa_mode_enum, tfa_mode_text);

static const DECLARE_TLV_DB_SCALE(tfa_vol_tlv, -12750, 50, 0);

static const struct snd_kcontrol_new tfa_controls[] = {
	SOC_SINGLE_TLV("Digital Volume", TFA_AUDIO_CTR, TFA_AUDIO_CTR_VOL_SHIFT,
		       0xff, 1, tfa_vol_tlv),
	SOC_ENUM_EXT("DSP Profile", tfa_profile_enum,
		     tfa_profile_get, tfa_profile_put),
	{
		/* read only: the mode in use, DSP until a fallback */
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "DSP Mode",
		.access = SNDRV_CTL_ELEM_ACCESS_READ |
			  SNDRV_CTL_ELEM_ACCESS_VOLATILE,
		.info = snd_soc_info_enum_double,
		.get = tfa_mode_get,
		.private_value = (unsigned long)&tfa_mode_enum,
	},
};

static const struct snd_soc_component_driver tfa_component = {
	.controls		= tfa_controls,
	.num_controls		= ARRAY_SIZE(tfa_controls),
	.dapm_widgets		= tfa_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(tfa_dapm_widgets),
	.dapm_routes		= tfa_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(tfa_dapm_routes),
	.use_pmdown_time	= 1,
	.endianness		= 1,
};

static int tfa_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct tfa9890 *tfa = snd_soc_component_get_drvdata(dai->component);

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
	case SND_SOC_DAIFMT_RIGHT_J:
	case SND_SOC_DAIFMT_LEFT_J:
		break;
	default:
		return -EINVAL;
	}

	if ((fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF)
		return -EINVAL;

	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBC_CFC)
		return -EINVAL;

	mutex_lock(&tfa->lock);
	tfa->fmt = fmt;
	mutex_unlock(&tfa->lock);

	return 0;
}

static const unsigned int tfa_rates[] = {
	8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000
};

static int tfa_hw_params(struct snd_pcm_substream *substream,
			 struct snd_pcm_hw_params *params,
			 struct snd_soc_dai *dai)
{
	struct tfa9890 *tfa = snd_soc_component_get_drvdata(dai->component);
	unsigned int i2sf, sr;
	int ret;

	for (sr = 0; sr < ARRAY_SIZE(tfa_rates); sr++)
		if (tfa_rates[sr] == params_rate(params))
			break;
	if (sr == ARRAY_SIZE(tfa_rates))
		return -EINVAL;

	mutex_lock(&tfa->lock);

	switch (tfa->fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_RIGHT_J:
		switch (params_width(params)) {
		case 16:
			i2sf = TFA_I2SF_LSB_J_16;
			break;
		case 18:
			i2sf = TFA_I2SF_LSB_J_18;
			break;
		case 20:
			i2sf = TFA_I2SF_LSB_J_20;
			break;
		case 24:
			i2sf = TFA_I2SF_LSB_J_24;
			break;
		default:
			ret = -EINVAL;
			goto unlock;
		}
		break;
	case SND_SOC_DAIFMT_LEFT_J:
		i2sf = TFA_I2SF_MSB_J;
		break;
	default:
		i2sf = TFA_I2SF_PHILIPS;
		break;
	}

	ret = regmap_update_bits(tfa->regmap, TFA_I2SREG,
				 TFA_I2SREG_I2SSR | TFA_I2SREG_I2SF,
				 FIELD_PREP(TFA_I2SREG_I2SSR, sr) |
				 FIELD_PREP(TFA_I2SREG_I2SF, i2sf));
unlock:
	mutex_unlock(&tfa->lock);
	return ret;
}

/*
 * The link's stream: power, and the DSP from a work once the clocks run.
 * The amplifier itself is the Amp widget's.
 */
static int tfa_mute_stream(struct snd_soc_dai *dai, int mute, int stream)
{
	struct tfa9890 *tfa = snd_soc_component_get_drvdata(dai->component);

	if (mute) {
		tfa_stop_works(tfa);

		mutex_lock(&tfa->lock);
		tfa_set_ready(tfa, false);
		regmap_set_bits(tfa->regmap, TFA_SYS_CTRL, TFA_SYS_CTRL_PWDN);
		mutex_unlock(&tfa->lock);
		usleep_range(5000, 6000);
	} else {
		usleep_range(5000, 6000);
		mutex_lock(&tfa->lock);
		tfa->streaming = true;
		tfa->start_tries = 0;
		/* a DSP that failed the last stream gets another chance */
		tfa->stream_bypass = false;
		regmap_clear_bits(tfa->regmap, TFA_SYS_CTRL, TFA_SYS_CTRL_PWDN);
		mutex_unlock(&tfa->lock);

		queue_delayed_work(tfa->wq, &tfa->start_work, 0);
		queue_delayed_work(tfa->wq, &tfa->monitor_work,
				   msecs_to_jiffies(TFA_MONITOR_MS));
	}

	return 0;
}

static const struct snd_soc_dai_ops tfa_dai_ops = {
	.set_fmt	= tfa_set_fmt,
	.hw_params	= tfa_hw_params,
	.mute_stream	= tfa_mute_stream,
	.no_capture_mute = 1,
};

/* tfa989x's DAI name: the card binds either driver */
static struct snd_soc_dai_driver tfa_dai = {
	.name = "tfa989x-hifi",
	.playback = {
		.stream_name	= "HiFi Playback",
		.formats	= SNDRV_PCM_FMTBIT_S16_LE |
				  SNDRV_PCM_FMTBIT_S24_LE,
		.rates		= SNDRV_PCM_RATE_8000_48000,
		.rate_min	= 8000,
		.rate_max	= 48000,
		.channels_min	= 1,
		.channels_max	= 2,
	},
	.ops = &tfa_dai_ops,
};

/* ---- sysfs: Xiaomi's crash report ---- */

static ssize_t dsp_crash_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct tfa9890 *tfa = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", tfa->dsp_crash);
}

static ssize_t dsp_crash_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct tfa9890 *tfa = dev_get_drvdata(dev);
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	tfa->dsp_crash = val;
	return count;
}
static DEVICE_ATTR_RW(dsp_crash);

static ssize_t pilot_tone_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct tfa9890 *tfa = dev_get_drvdata(dev);

	return sysfs_emit(buf, "0x%06X\n", tfa->pilot_tone);
}
static DEVICE_ATTR_RO(pilot_tone);

static struct attribute *tfa_attrs[] = {
	&dev_attr_dsp_crash.attr,
	&dev_attr_pilot_tone.attr,
	NULL
};
ATTRIBUTE_GROUPS(tfa);

/* ---- probe ---- */

static bool tfa_cached_reg(unsigned int reg)
{
	switch (reg) {
	case TFA_I2SREG ... TFA_I2S_SEL_REG:
	case TFA_INTERRUPT_REG:
	case TFA_CURRENTSENSE4:
		return true;
	default:
		return false;
	}
}

static bool tfa_volatile_reg(struct device *dev, unsigned int reg)
{
	return !tfa_cached_reg(reg);
}

static bool tfa_readable_reg(struct device *dev, unsigned int reg)
{
	/* CF_MEM is 24 bits wide, and reading it moves the DSP address */
	return reg != TFA_CF_MEM;
}

static bool tfa_writeable_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case TFA_STATUSREG ... TFA_REVISIONNUMBER:
	case TFA_MTPF:
	case TFA_CF_MEM:
	/* never MTP: its key, its copy control, the calibration word */
	case TFA_MTPKEY2_REG:
	case TFA_MTP_CTRL_REG3:
	case TFA_MTP_SPKR_CAL:
		return false;
	default:
		return true;
	}
}

static const struct regmap_config tfa_regmap = {
	.reg_bits = 8,
	.val_bits = 16,
	.max_register = TFA_MTPF,

	.readable_reg = tfa_readable_reg,
	.writeable_reg = tfa_writeable_reg,
	.volatile_reg = tfa_volatile_reg,
	.cache_type = REGCACHE_MAPLE,
};

static const unsigned int tfa_cached_regs[] = {
	TFA_I2SREG, TFA_BAT_PROT, TFA_AUDIO_CTR, TFA_DCDCBOOST,
	TFA_SPKR_CALIBRATION, TFA_SYS_CTRL, TFA_I2S_SEL_REG,
	TFA_INTERRUPT_REG, TFA_CURRENTSENSE4,
};

/* The stock music setup; the cache keeps it over resets */
static int tfa_init_regs(struct tfa9890 *tfa)
{
	struct regmap *map = tfa->regmap;
	bool left = tfa->chs12 == TFA_CHS12_LEFT;
	unsigned int val;
	int i, ret;

	/* read the reset values into the cache */
	for (i = 0; i < ARRAY_SIZE(tfa_cached_regs); i++) {
		ret = regmap_read(map, tfa_cached_regs[i], &val);
		if (ret)
			return ret;
	}

	ret = tfa9890_specific(tfa);
	if (ret)
		return ret;

	/* boost 8.5 V, coil current 1.9 A */
	ret = regmap_update_bits(map, TFA_DCDCBOOST,
				 TFA_DCDCBOOST_DCVO | TFA_DCDCBOOST_DCMCC,
				 FIELD_PREP(TFA_DCDCBOOST_DCVO, TFA_STOCK_DCVO) |
				 FIELD_PREP(TFA_DCDCBOOST_DCMCC, TFA_STOCK_DCMCC));
	if (ret)
		return ret;

	/* battery safeguard on, at 3.53 V */
	ret = regmap_update_bits(map, TFA_BAT_PROT,
				 TFA_BAT_PROT_BSST | TFA_BAT_PROT_BSSBY,
				 FIELD_PREP(TFA_BAT_PROT_BSST, TFA_STOCK_BSST));
	if (ret)
		return ret;

	/* soft muted; BSSS 0 for 3.53 V */
	ret = regmap_update_bits(map, TFA_AUDIO_CTR,
				 TFA_AUDIO_CTR_CFSM | TFA_AUDIO_CTR_BSSS,
				 TFA_AUDIO_CTR_CFSM);
	if (ret)
		return ret;

	/*
	 * DSP on, input 1, coil 1 uH; the amplifier and boost off until the
	 * DSP is configured (AMPE is set out of reset), powered down.
	 */
	ret = regmap_update_bits(map, TFA_SYS_CTRL,
				 TFA_SYS_CTRL_PWDN | TFA_SYS_CTRL_CFE |
				 TFA_SYS_CTRL_AMPE | TFA_SYS_CTRL_DCA |
				 TFA_SYS_CTRL_SBSL | TFA_SYS_CTRL_DCCV |
				 TFA_SYS_CTRL_ISEL,
				 TFA_SYS_CTRL_PWDN | TFA_SYS_CTRL_CFE |
				 FIELD_PREP(TFA_SYS_CTRL_DCCV, TFA_STOCK_DCCV));
	if (ret)
		return ret;

	/*
	 * The speaker (39 uH, impedance auto) and the data output, as
	 * Xiaomi's stereo pair: left gain/AEC, right current/gain.
	 */
	ret = regmap_update_bits(map, TFA_I2S_SEL_REG,
				 TFA_I2S_SEL_DOLS | TFA_I2S_SEL_DORS |
				 TFA_I2S_SEL_SPKL | TFA_I2S_SEL_SPKR,
				 FIELD_PREP(TFA_I2S_SEL_DOLS,
					    left ? TFA_DO_GAIN : TFA_DO_CURRENT) |
				 FIELD_PREP(TFA_I2S_SEL_DORS,
					    left ? TFA_DO_AEC : TFA_DO_GAIN) |
				 FIELD_PREP(TFA_I2S_SEL_SPKL, TFA_STOCK_SPKL) |
				 FIELD_PREP(TFA_I2S_SEL_SPKR, TFA_STOCK_SPKR));
	if (ret)
		return ret;

	/*
	 * The amplifier from the DSP, the DSP on this side's channel, the
	 * gain from the other side's, data out from the DSP.
	 */
	return regmap_update_bits(map, TFA_I2SREG,
				  TFA_I2SREG_CHSA | TFA_I2SREG_CHS12 |
				  TFA_I2SREG_CHS3 | TFA_I2SREG_I2SDOC,
				  FIELD_PREP(TFA_I2SREG_CHSA, TFA_CHSA_DSP) |
				  FIELD_PREP(TFA_I2SREG_CHS12, tfa->chs12) |
				  (left ? TFA_I2SREG_CHS3 : 0) |
				  FIELD_PREP(TFA_I2SREG_I2SDOC, TFA_I2SDOC_DSP));
}

static int tfa_parse_dt(struct tfa9890 *tfa, const char *prefix)
{
	struct device *dev = tfa->dev;
	const char *slash, *channel;
	int dirlen, p;

	slash = strrchr(prefix, '/');
	dirlen = slash ? slash - prefix + 1 : 0;

	tfa->fw_name[TFA_FW_BOOT] = devm_kasprintf(dev, GFP_KERNEL,
			"%.*stfa9890_boot.patch", dirlen, prefix);
	tfa->fw_name[TFA_FW_ROM] = devm_kasprintf(dev, GFP_KERNEL,
			"%.*stfa9890_rom.patch", dirlen, prefix);
	tfa->fw_name[TFA_FW_CONFIG] = devm_kasprintf(dev, GFP_KERNEL,
			"%.*stfa9890.config", dirlen, prefix);
	tfa->fw_name[TFA_FW_SPEAKER] = devm_kasprintf(dev, GFP_KERNEL,
			"%s.speaker", prefix);
	tfa->profile_preset[TFA_PROFILE_MUSIC] = devm_kasprintf(dev,
			GFP_KERNEL, "%s_music.preset", prefix);
	tfa->profile_eq[TFA_PROFILE_MUSIC] = devm_kasprintf(dev,
			GFP_KERNEL, "%s_music.eq", prefix);
	tfa->profile_preset[TFA_PROFILE_VOICE] = devm_kasprintf(dev,
			GFP_KERNEL, "%s_voice.preset", prefix);
	tfa->profile_eq[TFA_PROFILE_VOICE] = devm_kasprintf(dev,
			GFP_KERNEL, "%s_voice.eq", prefix);

	for (p = 0; p < TFA_PROFILE_NUMBER; p++)
		if (!tfa->profile_preset[p] || !tfa->profile_eq[p])
			return -ENOMEM;
	if (!tfa->fw_name[TFA_FW_BOOT] || !tfa->fw_name[TFA_FW_ROM] ||
	    !tfa->fw_name[TFA_FW_CONFIG] || !tfa->fw_name[TFA_FW_SPEAKER])
		return -ENOMEM;

	tfa->profile = TFA_PROFILE_MUSIC;
	tfa->fw_name[TFA_FW_PRESET] = tfa->profile_preset[TFA_PROFILE_MUSIC];
	tfa->fw_name[TFA_FW_EQUALIZER] = tfa->profile_eq[TFA_PROFILE_MUSIC];

	tfa->chs12 = TFA_CHS12_LEFT;
	if (!device_property_read_string(dev, "nxp,channel", &channel)) {
		if (!strcmp(channel, "right"))
			tfa->chs12 = TFA_CHS12_RIGHT;
		else if (strcmp(channel, "left"))
			return dev_err_probe(dev, -EINVAL,
					     "nxp,channel: %s?\n", channel);
	}

	return 0;
}

static void tfa_regulator_disable(void *data)
{
	struct tfa9890 *tfa = data;

	regulator_disable(tfa->vddd);
}

static void tfa_release_firmware(void *data)
{
	struct tfa9890 *tfa = data;
	int id;

	for (id = 0; id < TFA_FW_NUMBER; id++)
		release_firmware(tfa->fw[id]);
}

static void tfa_destroy_wq(void *data)
{
	struct tfa9890 *tfa = data;

	tfa_stop_works(tfa);
	destroy_workqueue(tfa->wq);
}

static int tfa_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct tfa9890 *tfa;
	const char *prefix;
	unsigned int val;
	int ret;

	/* No DSP firmware: the amplifier is tfa989x's, in DSP bypass */
	if (device_property_read_string(dev, "nxp,firmware-prefix", &prefix))
		return -ENODEV;

	tfa = devm_kzalloc(dev, sizeof(*tfa), GFP_KERNEL);
	if (!tfa)
		return -ENOMEM;

	tfa->dev = dev;
	tfa->i2c = i2c;
	mutex_init(&tfa->lock);
	INIT_DELAYED_WORK(&tfa->start_work, tfa_start_work);
	INIT_DELAYED_WORK(&tfa->monitor_work, tfa_monitor_work);
	i2c_set_clientdata(i2c, tfa);

	ret = tfa_parse_dt(tfa, prefix);
	if (ret)
		return ret;

	tfa->vddd = devm_regulator_get(dev, "vddd");
	if (IS_ERR(tfa->vddd))
		return dev_err_probe(dev, PTR_ERR(tfa->vddd),
				     "Failed to get vddd regulator\n");

	tfa->regmap = devm_regmap_init_i2c(i2c, &tfa_regmap);
	if (IS_ERR(tfa->regmap))
		return PTR_ERR(tfa->regmap);

	ret = regulator_enable(tfa->vddd);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to enable vddd\n");

	ret = devm_add_action_or_reset(dev, tfa_regulator_disable, tfa);
	if (ret)
		return ret;

	/* Dummy read to generate i2c clocks, required on some devices */
	regmap_read(tfa->regmap, TFA_REVISIONNUMBER, &val);

	ret = regmap_read(tfa->regmap, TFA_REVISIONNUMBER, &val);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read revision\n");

	val &= TFA_REVISION_MSK;
	if (val != TFA9890_REVISION)
		return dev_err_probe(dev, -ENODEV,
				     "revision %#x, not a TFA9890\n", val);

	ret = i2c_smbus_write_word_swapped(i2c, TFA_SYS_CTRL, TFA_SYS_CTRL_I2CR);
	if (ret < 0)
		return dev_err_probe(dev, ret, "reset failed\n");

	ret = tfa_init_regs(tfa);
	if (ret)
		return dev_err_probe(dev, ret, "init failed\n");

	/* the DSP mode's values of what the bypass changes, for going back */
	ret = regmap_read(tfa->regmap, TFA_I2S_SEL_REG, &val);
	if (ret)
		return ret;
	tfa->dsp_i2s_sel = val & (TFA_I2S_SEL_DCFG | TFA_I2S_SEL_SPKR);
	ret = regmap_read(tfa->regmap, TFA_SYS_CTRL, &val);
	if (ret)
		return ret;
	tfa->dsp_sys_ctrl = val & TFA_SYS_CTRL_AMPC;

	/* the reset reloads the MTP copy: MTP reads 0 until it is done */
	ret = regmap_read_poll_timeout(tfa->regmap, TFA_STATUSREG, val,
				       !(val & TFA_STATUS_MTPB), 1000, 50000);
	if (ret)
		dev_warn(dev, "MTP still busy after reset\n");
	msleep(5);

	ret = regmap_read(tfa->regmap, TFA_MTP_SPKR_CAL, &val);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read MTP\n");
	dev_info(dev, "TFA9890 %s, MTP %#06x: %s\n",
		 tfa->chs12 == TFA_CHS12_LEFT ? "left" : "right", val,
		 val & TFA_MTP_SPKR_CAL_MTPEX ? "calibrated" : "NOT calibrated");

	ret = devm_add_action_or_reset(dev, tfa_release_firmware, tfa);
	if (ret)
		return ret;

	tfa->wq = alloc_ordered_workqueue("%s", 0, dev_name(dev));
	if (!tfa->wq)
		return -ENOMEM;

	ret = devm_add_action_or_reset(dev, tfa_destroy_wq, tfa);
	if (ret)
		return ret;

	return devm_snd_soc_register_component(dev, &tfa_component,
					       &tfa_dai, 1);
}

static void tfa_i2c_shutdown(struct i2c_client *i2c)
{
	struct tfa9890 *tfa = i2c_get_clientdata(i2c);

	if (!tfa || !tfa->wq)
		return;

	tfa_stop_works(tfa);

	mutex_lock(&tfa->lock);
	tfa_set_ready(tfa, false);
	regmap_set_bits(tfa->regmap, TFA_SYS_CTRL, TFA_SYS_CTRL_PWDN);
	mutex_unlock(&tfa->lock);
}

static const struct of_device_id tfa_of_match[] = {
	{ .compatible = "nxp,tfa9890" },
	{ }
};
MODULE_DEVICE_TABLE(of, tfa_of_match);

static struct i2c_driver tfa_i2c_driver = {
	.driver = {
		.name = "tfa9890-dsp",
		.of_match_table = tfa_of_match,
		.dev_groups = tfa_groups,
	},
	.probe = tfa_i2c_probe,
	.shutdown = tfa_i2c_shutdown,
};
module_i2c_driver(tfa_i2c_driver);

MODULE_DESCRIPTION("ASoC NXP TFA9890 amplifier with CoolFlux DSP");
MODULE_AUTHOR("Xiang Xiao <xiaoxiang@xiaomi.com>");
MODULE_LICENSE("GPL");
