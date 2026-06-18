// SPDX-License-Identifier: GPL-2.0
/*
 * Texas Instruments ADS1256 / ADS1263 precision delta-sigma ADC driver
 *
 * ADS1256:  8 channels, 24-bit, up to 30 kSPS, PGA 1-64x
 * ADS1263: 10 channels, 32-bit ADC1 + 24-bit ADC2, up to 38.4 kSPS
 *
 * Datasheet ADS1256: https://www.ti.com/lit/ds/symlink/ads1256.pdf
 * Datasheet ADS1263: https://www.ti.com/lit/ds/symlink/ads1263.pdf
 *
 * Copyright (C) 2024 miketsukerman
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>

#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>

#include <linux/unaligned.h>

/* ADS1256 Commands */
#define ADS1256_CMD_WAKEUP	0x00
#define ADS1256_CMD_RDATA	0x01
#define ADS1256_CMD_RDATAC	0x03
#define ADS1256_CMD_SDATAC	0x0f
#define ADS1256_CMD_RREG(r)	(0x10 | ((r) & 0x0f))
#define ADS1256_CMD_WREG(r)	(0x50 | ((r) & 0x0f))
#define ADS1256_CMD_SELFCAL	0xf0
#define ADS1256_CMD_SELFOCAL	0xf1
#define ADS1256_CMD_SELFGCAL	0xf2
#define ADS1256_CMD_SYSOCAL	0xf3
#define ADS1256_CMD_SYSGCAL	0xf4
#define ADS1256_CMD_SYNC	0xfc
#define ADS1256_CMD_STANDBY	0xfd
#define ADS1256_CMD_RESET	0xfe

/* ADS1256 Registers */
#define ADS1256_REG_STATUS	0x00
#define ADS1256_REG_MUX		0x01
#define ADS1256_REG_ADCON	0x02
#define ADS1256_REG_DRATE	0x03
#define ADS1256_REG_IO		0x04
#define ADS1256_REG_OFC0	0x05
#define ADS1256_REG_OFC1	0x06
#define ADS1256_REG_OFC2	0x07
#define ADS1256_REG_FSC0	0x08
#define ADS1256_REG_FSC1	0x09
#define ADS1256_REG_FSC2	0x0a

/* STATUS register bits */
#define ADS1256_STATUS_ID_MASK		GENMASK(7, 4)
#define ADS1256_STATUS_ORDER		BIT(3)	/* data output bit order */
#define ADS1256_STATUS_ACAL		BIT(2)	/* auto-calibration enable */
#define ADS1256_STATUS_BUFEN		BIT(1)	/* analogue input buffer */
#define ADS1256_STATUS_DRDY		BIT(0)	/* DRDY status (1=not ready) */

/* MUX register: MUXP[7:4] | MUXN[3:0] */
#define ADS1256_MUX_P_MASK	GENMASK(7, 4)
#define ADS1256_MUX_N_MASK	GENMASK(3, 0)
#define ADS1256_MUX_AINCOM	0x8	/* common negative reference */

/* ADCON register */
#define ADS1256_ADCON_CLK_MASK	GENMASK(6, 5)
#define ADS1256_ADCON_SDCS_MASK	GENMASK(4, 3)
#define ADS1256_ADCON_PGA_MASK	GENMASK(2, 0)

/* ADS1263 Commands */
#define ADS1263_CMD_NOP		0x00
#define ADS1263_CMD_RESET	0x06
#define ADS1263_CMD_START1	0x08
#define ADS1263_CMD_STOP1	0x0a
#define ADS1263_CMD_START2	0x0c
#define ADS1263_CMD_STOP2	0x0e
#define ADS1263_CMD_RDATA1	0x12
#define ADS1263_CMD_RDATA2	0x14
#define ADS1263_CMD_SYOCAL1	0x16
#define ADS1263_CMD_SYGCAL1	0x17
#define ADS1263_CMD_SFOCAL1	0x19
#define ADS1263_CMD_SYOCAL2	0x1b
#define ADS1263_CMD_SYGCAL2	0x1c
#define ADS1263_CMD_SFOCAL2	0x1e
#define ADS1263_CMD_RREG(r)	(0x20 | ((r) & 0x1f))
#define ADS1263_CMD_WREG(r)	(0x40 | ((r) & 0x1f))

/* ADS1263 Registers */
#define ADS1263_REG_ID		0x00
#define ADS1263_REG_POWER	0x01
#define ADS1263_REG_INTERFACE	0x02
#define ADS1263_REG_MODE0	0x03
#define ADS1263_REG_MODE1	0x04
#define ADS1263_REG_MODE2	0x05
#define ADS1263_REG_INPMUX	0x06
#define ADS1263_REG_OFCAL0	0x07
#define ADS1263_REG_OFCAL1	0x08
#define ADS1263_REG_OFCAL2	0x09
#define ADS1263_REG_FSCAL0	0x0a
#define ADS1263_REG_FSCAL1	0x0b
#define ADS1263_REG_FSCAL2	0x0c
#define ADS1263_REG_IDACMUX	0x0d
#define ADS1263_REG_IDACMAG	0x0e
#define ADS1263_REG_REFMUX	0x0f
#define ADS1263_REG_TDACP	0x10
#define ADS1263_REG_TDACN	0x11
#define ADS1263_REG_GPIOCON	0x12
#define ADS1263_REG_GPIODIR	0x13
#define ADS1263_REG_GPIODAT	0x14
#define ADS1263_REG_ADC2CFG	0x15
#define ADS1263_REG_ADC2MUX	0x16
#define ADS1263_REG_ADC2OFC0	0x17
#define ADS1263_REG_ADC2OFC1	0x18
#define ADS1263_REG_ADC2FSC0	0x19
#define ADS1263_REG_ADC2FSC1	0x1a

/* POWER register */
#define ADS1263_POWER_RESET	BIT(4)
#define ADS1263_POWER_VBIAS	BIT(1)
#define ADS1263_POWER_INTREF	BIT(0)

/* INTERFACE register */
#define ADS1263_INTF_TIMEOUT	BIT(3)
#define ADS1263_INTF_STATUS	BIT(2)
#define ADS1263_INTF_CRC_MASK	GENMASK(1, 0)
#define ADS1263_INTF_CRC_OFF	0
#define ADS1263_INTF_CRC_VER	1
#define ADS1263_INTF_CRC_CHK	2

/* MODE2 register: gain + data-rate */
#define ADS1263_MODE2_BYPASS	BIT(7)
#define ADS1263_MODE2_GAIN_MASK	GENMASK(6, 4)
#define ADS1263_MODE2_DR_MASK	GENMASK(3, 0)

/* INPMUX register: MUXP[7:4] | MUXN[3:0] */
#define ADS1263_MUX_P_MASK	GENMASK(7, 4)
#define ADS1263_MUX_N_MASK	GENMASK(3, 0)
#define ADS1263_MUX_AINCOM	0xa

/* ADC2CFG: gain[7:6], reference[5:3], data-rate[2:0] */
#define ADS1263_ADC2CFG_GAIN_MASK	GENMASK(7, 6)
#define ADS1263_ADC2CFG_REF_MASK	GENMASK(5, 3)
#define ADS1263_ADC2CFG_DR_MASK		GENMASK(2, 0)

/* STATUS byte that precedes ADC1 data in RDATA1 response */
#define ADS1263_STATUS_DRDY2	BIT(6)
#define ADS1263_STATUS_PGAD_ALM	BIT(5)
#define ADS1263_STATUS_PGAH_ALM	BIT(4)
#define ADS1263_STATUS_PGAL_ALM	BIT(3)
#define ADS1263_STATUS_ADC2	BIT(2)
#define ADS1263_STATUS_ADC1	BIT(1)
#define ADS1263_STATUS_RESET	BIT(0)

/* Timing (ADS1256 datasheet, fCLKIN = 7.68 MHz) */
#define ADS1256_CLK_HZ		7680000UL
/* t6: SCLK delay after DRDY low before RDATA */
#define ADS1256_T6_US		6
/* t11: min delay between SYNC and WAKEUP */
#define ADS1256_T11_US		24
/* reset stabilization: 18 CLKIN cycles */
#define ADS1256_RESET_US	DIV_ROUND_UP(18 * USEC_PER_SEC, ADS1256_CLK_HZ)
/* SELFCAL max time (50 x 1/fDR) – worst case at lowest rate */
#define ADS1256_SELFCAL_MS	600

/* ADS1256 data-rate table (register-value → SPS) */
struct ads125x_drate_desc {
	unsigned int sps;
	u8 reg;
};

static const struct ads125x_drate_desc ads1256_drates[] = {
	{    30000, 0xf0 },
	{    15000, 0xe0 },
	{     7500, 0xd0 },
	{     3750, 0xc0 },
	{     2000, 0xb0 },
	{     1000, 0xa1 },
	{      500, 0x92 },
	{      100, 0x82 },
	{       60, 0x72 },
	{       50, 0x63 },
	{       30, 0x53 },
	{       25, 0x43 },
	{       15, 0x33 },
	{       10, 0x23 },
	{        5, 0x13 },
	{        2, 0x03 },
};

/* Pre-built SPS integer list for IIO read_avail (ADS1256) */
static const int ads1256_sps_list[] = {
	30000, 15000, 7500, 3750, 2000, 1000, 500, 100,
	60, 50, 30, 25, 15, 10, 5, 2
};

static const struct ads125x_drate_desc ads1263_drates[] = {
	{    38400, 0xf },
	{    19200, 0xe },
	{    14400, 0xd },
	{     7200, 0xc },
	{     4800, 0xb },
	{     2400, 0xa },
	{     1200, 0x9 },
	{      400, 0x8 },
	{      300, 0x7 },
	{      100, 0x6 },
	{       60, 0x5 },
	{       50, 0x4 },
	{       20, 0x3 },
	{       16, 0x2 },
	{        5, 0x1 },
	{        2, 0x0 },
};

/* Pre-built SPS integer list for IIO read_avail (ADS1263) */
static const int ads1263_sps_list[] = {
	38400, 19200, 14400, 7200, 4800, 2400, 1200, 400,
	300, 100, 60, 50, 20, 16, 5, 2
};

/* PGA gain tables */
static const u32 ads1256_pga_gains[] = { 1, 2, 4, 8, 16, 32, 64 };
static const u32 ads1263_pga_gains[] = { 1, 2, 4, 8, 16, 32 };

/* Chip variant description */
#define ADS125X_MAX_CHANNELS	12	/* 10 SE + ADC2 + timestamp */

struct ads125x_chip_info {
	const char *name;
	unsigned int num_channels;	/* primary ADC channels */
	unsigned int bits;		/* primary ADC resolution */
	bool has_adc2;
	const struct ads125x_drate_desc *drates;
	unsigned int num_drates;
	const int *sps_list;		/* SPS values as plain int[], for IIO */
	const u32 *pga_gains;
	unsigned int num_pga_gains;
	unsigned long max_spi_speed;	/* Hz */
};

/* Driver private state */
struct ads125x_state {
	struct spi_device *spi;
	const struct ads125x_chip_info *chip_info;
	struct mutex lock;		/* protect configuration + transfers */
	struct iio_trigger *trig;
	struct gpio_desc *reset_gpio;
	struct regulator *avdd;
	struct regulator *vref;
	struct clk *clk;
	unsigned int vref_mv;
	unsigned int drate_idx;
	/* per-channel PGA gain index into chip_info->pga_gains */
	unsigned int gain_idx[ADS125X_MAX_CHANNELS];
	/* per-channel negative mux (AINCOM by default) */
	u8 muxn[ADS125X_MAX_CHANNELS];
	struct completion completion;
	bool rdatac_active;		/* continuous-read mode active */

	/* pre-built SPI message for RDATA in trigger handler */
	struct spi_message rdata_msg;
	struct spi_transfer rdata_xfer[2]; /* [0]=cmd, [1]=data */

	/* DMA-safe buffers */
	struct {
		/*
		 * ADS1263 ADC1 returns 5 bytes (status + 4 data).
		 * Pad to 8 for alignment; timestamp follows.
		 */
		u8 data[8];
		aligned_s64 ts;
	} scan __aligned(IIO_DMA_MINALIGN);

	u8 tx_buf[8] __aligned(IIO_DMA_MINALIGN);
	u8 rx_buf[8] __aligned(IIO_DMA_MINALIGN);
	u8 cmd_buf[4] __aligned(IIO_DMA_MINALIGN);
};

/* Helpers */

static int ads125x_spi_write(struct ads125x_state *st, const u8 *buf, size_t len)
{
	return spi_write(st->spi, buf, len);
}

static int ads125x_exec_cmd(struct ads125x_state *st, u8 cmd)
{
	st->cmd_buf[0] = cmd;
	return ads125x_spi_write(st, st->cmd_buf, 1);
}

/* ADS1256: RREG <addr> <nregs-1> then read n bytes */
static int ads1256_reg_read(struct ads125x_state *st, u8 reg, u8 *val)
{
	int ret;
	struct spi_transfer xfers[2] = {
		{
			.tx_buf = st->cmd_buf,
			.len = 2,
		},
		{
			.rx_buf = st->rx_buf,
			.len = 1,
			.delay = { .value = 6, .unit = SPI_DELAY_UNIT_USECS },
		},
	};

	st->cmd_buf[0] = ADS1256_CMD_RREG(reg);
	st->cmd_buf[1] = 0x00; /* read 1 register */

	ret = spi_sync_transfer(st->spi, xfers, ARRAY_SIZE(xfers));
	if (!ret)
		*val = st->rx_buf[0];

	return ret;
}

/* ADS1256: WREG <addr> <nregs-1> <data> */
static int ads1256_reg_write(struct ads125x_state *st, u8 reg, u8 val)
{
	st->cmd_buf[0] = ADS1256_CMD_WREG(reg);
	st->cmd_buf[1] = 0x00; /* write 1 register */
	st->cmd_buf[2] = val;
	return ads125x_spi_write(st, st->cmd_buf, 3);
}

/* ADS1263: RREG <addr> <nregs-1> then read n bytes */
static int ads1263_reg_read(struct ads125x_state *st, u8 reg, u8 *val)
{
	int ret;
	struct spi_transfer xfers[2] = {
		{
			.tx_buf = st->cmd_buf,
			.len = 2,
		},
		{
			.rx_buf = st->rx_buf,
			.len = 1,
		},
	};

	st->cmd_buf[0] = ADS1263_CMD_RREG(reg);
	st->cmd_buf[1] = 0x00;

	ret = spi_sync_transfer(st->spi, xfers, ARRAY_SIZE(xfers));
	if (!ret)
		*val = st->rx_buf[0];

	return ret;
}

/* ADS1263: WREG <addr> <nregs-1> <data> */
static int ads1263_reg_write(struct ads125x_state *st, u8 reg, u8 val)
{
	st->cmd_buf[0] = ADS1263_CMD_WREG(reg);
	st->cmd_buf[1] = 0x00;
	st->cmd_buf[2] = val;
	return ads125x_spi_write(st, st->cmd_buf, 3);
}

static int ads125x_reg_read(struct ads125x_state *st, u8 reg, u8 *val)
{
	if (st->chip_info->has_adc2)
		return ads1263_reg_read(st, reg, val);
	return ads1256_reg_read(st, reg, val);
}

static int ads125x_reg_write(struct ads125x_state *st, u8 reg, u8 val)
{
	if (st->chip_info->has_adc2)
		return ads1263_reg_write(st, reg, val);
	return ads1256_reg_write(st, reg, val);
}

/* PGA / gain helpers */

static int ads125x_gain_to_idx(const struct ads125x_chip_info *info,
			       unsigned int gain)
{
	unsigned int i;

	for (i = 0; i < info->num_pga_gains; i++)
		if (info->pga_gains[i] == gain)
			return i;
	return -EINVAL;
}

/* Write gain for ADS1256 channel: update ADCON PGA field */
static int ads1256_set_channel_gain(struct ads125x_state *st,
				    unsigned int ch_idx)
{
	u8 val;
	int ret;

	ret = ads1256_reg_read(st, ADS1256_REG_ADCON, &val);
	if (ret)
		return ret;

	val &= ~ADS1256_ADCON_PGA_MASK;
	val |= FIELD_PREP(ADS1256_ADCON_PGA_MASK, st->gain_idx[ch_idx]);

	return ads1256_reg_write(st, ADS1256_REG_ADCON, val);
}

/* Write gain for ADS1263 channel: update MODE2 gain field */
static int ads1263_set_channel_gain(struct ads125x_state *st,
				    unsigned int ch_idx)
{
	u8 val;
	int ret;

	ret = ads1263_reg_read(st, ADS1263_REG_MODE2, &val);
	if (ret)
		return ret;

	val &= ~ADS1263_MODE2_GAIN_MASK;
	val |= FIELD_PREP(ADS1263_MODE2_GAIN_MASK, st->gain_idx[ch_idx]);

	return ads1263_reg_write(st, ADS1263_REG_MODE2, val);
}

/* Data rate helpers */

static int ads1256_set_drate(struct ads125x_state *st, unsigned int idx)
{
	return ads1256_reg_write(st, ADS1256_REG_DRATE,
				 st->chip_info->drates[idx].reg);
}

static int ads1263_set_drate(struct ads125x_state *st, unsigned int idx)
{
	u8 val;
	int ret;

	ret = ads1263_reg_read(st, ADS1263_REG_MODE2, &val);
	if (ret)
		return ret;

	val &= ~ADS1263_MODE2_DR_MASK;
	val |= FIELD_PREP(ADS1263_MODE2_DR_MASK, st->chip_info->drates[idx].reg);

	return ads1263_reg_write(st, ADS1263_REG_MODE2, val);
}

static int ads125x_set_drate(struct ads125x_state *st, unsigned int idx)
{
	if (st->chip_info->has_adc2)
		return ads1263_set_drate(st, idx);
	return ads1256_set_drate(st, idx);
}

/* MUX programming */

static int ads1256_set_mux(struct ads125x_state *st, u8 pos, u8 neg)
{
	u8 mux = FIELD_PREP(ADS1256_MUX_P_MASK, pos) |
		 FIELD_PREP(ADS1256_MUX_N_MASK, neg);

	return ads1256_reg_write(st, ADS1256_REG_MUX, mux);
}

static int ads1263_set_mux(struct ads125x_state *st, u8 pos, u8 neg)
{
	u8 mux = FIELD_PREP(ADS1263_MUX_P_MASK, pos) |
		 FIELD_PREP(ADS1263_MUX_N_MASK, neg);

	return ads1263_reg_write(st, ADS1263_REG_INPMUX, mux);
}

static int ads125x_set_mux(struct ads125x_state *st, u8 pos, u8 neg)
{
	if (st->chip_info->has_adc2)
		return ads1263_set_mux(st, pos, neg);
	return ads1256_set_mux(st, pos, neg);
}

/* Single-shot conversion */

/*
 * ADS1256: issue SYNC + WAKEUP to start a new conversion after MUX change.
 * Must wait t11 (24 us) between them.
 */
static int ads1256_sync_wakeup(struct ads125x_state *st)
{
	int ret;

	ret = ads125x_exec_cmd(st, ADS1256_CMD_SYNC);
	if (ret)
		return ret;

	udelay(ADS1256_T11_US);

	return ads125x_exec_cmd(st, ADS1256_CMD_WAKEUP);
}

/*
 * Read one conversion result from ADS1256.
 * Caller must hold st->lock and have DRDY waiting.
 * Returns the signed 24-bit value.
 */
static int ads1256_read_sample(struct ads125x_state *st, int *val)
{
	int ret;
	s32 raw;
	struct spi_transfer xfers[2] = {
		{
			.tx_buf = st->tx_buf,
			.len = 1,
			.delay = { .value = ADS1256_T6_US,
				   .unit = SPI_DELAY_UNIT_USECS },
		},
		{
			.rx_buf = st->rx_buf,
			.len = 3,
		},
	};

	st->tx_buf[0] = ADS1256_CMD_RDATA;

	ret = spi_sync_transfer(st->spi, xfers, ARRAY_SIZE(xfers));
	if (ret)
		return ret;

	raw = get_unaligned_be24(st->rx_buf);
	/* sign-extend 24 → 32 bits */
	*val = sign_extend32(raw, 23);

	return 0;
}

/*
 * Read one conversion result from ADS1263 ADC1.
 * Returns 5 bytes: STATUS(1) + DATA(4).
 * The 32-bit result is two's complement.
 */
static int ads1263_read_sample(struct ads125x_state *st, int *val)
{
	int ret;
	struct spi_transfer xfers[2] = {
		{
			.tx_buf = st->tx_buf,
			.len = 1,
		},
		{
			.rx_buf = st->rx_buf,
			.len = 5, /* status + 4 data bytes */
		},
	};

	st->tx_buf[0] = ADS1263_CMD_RDATA1;

	ret = spi_sync_transfer(st->spi, xfers, ARRAY_SIZE(xfers));
	if (ret)
		return ret;

	/* rx_buf[0] is the STATUS byte; data is rx_buf[1..4] big-endian */
	*val = (s32)get_unaligned_be32(&st->rx_buf[1]);

	return 0;
}

/* Wait for DRDY with timeout (completion driven by IRQ) */
static int ads125x_wait_drdy(struct ads125x_state *st)
{
	unsigned long timeout;

	/* worst-case: one conversion period at the lowest rate (2 SPS → 500 ms) */
	timeout = msecs_to_jiffies(600);

	if (!wait_for_completion_timeout(&st->completion, timeout))
		return -ETIMEDOUT;

	return 0;
}

/* Perform a single-shot conversion on channel ch_idx */
static int ads125x_single_conversion(struct iio_dev *indio_dev,
				     struct iio_chan_spec const *chan,
				     int *val)
{
	struct ads125x_state *st = iio_priv(indio_dev);
	unsigned int ch_idx = chan->address;
	u8 neg;
	int ret;

	/* Differential channels encode MUXN in channel2; SE uses AINCOM */
	if (chan->differential)
		neg = chan->channel2;
	else
		neg = st->chip_info->has_adc2 ? ADS1263_MUX_AINCOM
					       : ADS1256_MUX_AINCOM;

	reinit_completion(&st->completion);

	ret = ads125x_set_mux(st, chan->channel, neg);
	if (ret)
		return ret;

	/* Apply per-channel gain */
	if (st->chip_info->has_adc2)
		ret = ads1263_set_channel_gain(st, ch_idx);
	else
		ret = ads1256_set_channel_gain(st, ch_idx);
	if (ret)
		return ret;

	if (!st->chip_info->has_adc2) {
		ret = ads1256_sync_wakeup(st);
		if (ret)
			return ret;
	} else {
		ret = ads125x_exec_cmd(st, ADS1263_CMD_START1);
		if (ret)
			return ret;
	}

	ret = ads125x_wait_drdy(st);
	if (ret)
		return ret;

	if (!st->chip_info->has_adc2)
		return ads1256_read_sample(st, val);

	ret = ads1263_read_sample(st, val);
	/* Stop ADC1 after single conversion */
	ads125x_exec_cmd(st, ADS1263_CMD_STOP1);

	return ret;
}

/* IIO read_raw / write_raw / read_avail */

static int ads125x_read_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan,
			    int *val, int *val2, long mask)
{
	struct ads125x_state *st = iio_priv(indio_dev);
	const struct ads125x_chip_info *info = st->chip_info;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = iio_device_claim_direct_mode(indio_dev);
		if (ret)
			return ret;

		guard(mutex)(&st->lock);
		ret = ads125x_single_conversion(indio_dev, chan, val);
		iio_device_release_direct_mode(indio_dev);
		if (ret)
			return ret;

		return IIO_VAL_INT;

	case IIO_CHAN_INFO_SCALE:
		/*
		 * V = raw * VREF / (gain * 2^(bits-1))
		 * Expressed as: val = 0, val2 = VREF_uV / (gain * 2^(bits-1))
		 */
		*val = 0;
		*val2 = (st->vref_mv * 1000) /
			(info->pga_gains[st->gain_idx[chan->address]] *
			 (1 << (info->bits - 1)));
		return IIO_VAL_INT_PLUS_MICRO;

	case IIO_CHAN_INFO_SAMP_FREQ:
		*val = info->drates[st->drate_idx].sps;
		*val2 = 0;
		return IIO_VAL_INT;

	default:
		return -EINVAL;
	}
}

static int ads125x_write_raw(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan,
			     int val, int val2, long mask)
{
	struct ads125x_state *st = iio_priv(indio_dev);
	const struct ads125x_chip_info *info = st->chip_info;
	unsigned int i;

	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		for (i = 0; i < info->num_drates; i++)
			if ((int)info->drates[i].sps == val)
				break;
		if (i == info->num_drates)
			return -EINVAL;

		guard(mutex)(&st->lock);
		st->drate_idx = i;
		return ads125x_set_drate(st, i);

	default:
		return -EINVAL;
	}
}

static int ads125x_read_avail(struct iio_dev *indio_dev,
			      struct iio_chan_spec const *chan,
			      const int **vals, int *type,
			      int *length, long mask)
{
	struct ads125x_state *st = iio_priv(indio_dev);
	const struct ads125x_chip_info *info = st->chip_info;

	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		*vals = info->sps_list;
		*type = IIO_VAL_INT;
		*length = info->num_drates;
		return IIO_AVAIL_LIST;
	default:
		return -EINVAL;
	}
}

/* Extended channel attributes (per-channel PGA gain) */

static ssize_t ads125x_gain_show(struct iio_dev *indio_dev, uintptr_t priv,
				 const struct iio_chan_spec *chan, char *buf)
{
	struct ads125x_state *st = iio_priv(indio_dev);

	return sysfs_emit(buf, "%u\n",
			  st->chip_info->pga_gains[st->gain_idx[chan->address]]);
}

static ssize_t ads125x_gain_store(struct iio_dev *indio_dev, uintptr_t priv,
				  const struct iio_chan_spec *chan,
				  const char *buf, size_t len)
{
	struct ads125x_state *st = iio_priv(indio_dev);
	unsigned int gain;
	int idx, ret;

	ret = kstrtouint(buf, 10, &gain);
	if (ret)
		return ret;

	idx = ads125x_gain_to_idx(st->chip_info, gain);
	if (idx < 0)
		return -EINVAL;

	guard(mutex)(&st->lock);
	st->gain_idx[chan->address] = idx;

	return len;
}

static ssize_t ads125x_gain_avail_show(struct iio_dev *indio_dev,
				       uintptr_t priv,
				       const struct iio_chan_spec *chan,
				       char *buf)
{
	struct ads125x_state *st = iio_priv(indio_dev);
	const struct ads125x_chip_info *info = st->chip_info;
	ssize_t len = 0;
	unsigned int i;

	for (i = 0; i < info->num_pga_gains; i++) {
		len += sysfs_emit_at(buf, len, "%u", info->pga_gains[i]);
		if (i < info->num_pga_gains - 1)
			len += sysfs_emit_at(buf, len, " ");
	}
	len += sysfs_emit_at(buf, len, "\n");

	return len;
}

static const struct iio_chan_spec_ext_info ads125x_ext_info[] = {
	{
		.name = "hardwaregain",
		.shared = IIO_SEPARATE,
		.read = ads125x_gain_show,
		.write = ads125x_gain_store,
	},
	{
		.name = "hardwaregain_available",
		.shared = IIO_SHARED_BY_TYPE,
		.read = ads125x_gain_avail_show,
	},
	{ }
};

/* Calibration sysfs attributes */

static ssize_t selfcal_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t len)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct ads125x_state *st = iio_priv(indio_dev);
	int ret;
	unsigned int dummy;

	ret = kstrtouint(buf, 10, &dummy);
	if (ret)
		return ret;

	guard(mutex)(&st->lock);

	if (st->chip_info->has_adc2) {
		/* Self offset calibration */
		ret = ads125x_exec_cmd(st, ADS1263_CMD_SFOCAL1);
		if (ret)
			return ret;
		msleep(ADS1256_SELFCAL_MS);
		/* Self gain calibration */
		ret = ads125x_exec_cmd(st, ADS1263_CMD_SYGCAL1);
	} else {
		ret = ads125x_exec_cmd(st, ADS1256_CMD_SELFCAL);
		if (ret)
			return ret;
		msleep(ADS1256_SELFCAL_MS);
	}

	return ret ? ret : (ssize_t)len;
}

static ssize_t sysocal_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t len)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct ads125x_state *st = iio_priv(indio_dev);
	unsigned int dummy;
	int ret;

	ret = kstrtouint(buf, 10, &dummy);
	if (ret)
		return ret;

	guard(mutex)(&st->lock);
	ret = ads125x_exec_cmd(st, st->chip_info->has_adc2 ?
				   ADS1263_CMD_SYOCAL1 : ADS1256_CMD_SYSOCAL);

	return ret ? ret : (ssize_t)len;
}

static ssize_t sysgcal_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t len)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct ads125x_state *st = iio_priv(indio_dev);
	unsigned int dummy;
	int ret;

	ret = kstrtouint(buf, 10, &dummy);
	if (ret)
		return ret;

	guard(mutex)(&st->lock);
	ret = ads125x_exec_cmd(st, st->chip_info->has_adc2 ?
				   ADS1263_CMD_SYGCAL1 : ADS1256_CMD_SYSGCAL);

	return ret ? ret : (ssize_t)len;
}

static IIO_DEVICE_ATTR(selfcal, 0200, NULL, selfcal_store, 0);
static IIO_DEVICE_ATTR(sysocal, 0200, NULL, sysocal_store, 0);
static IIO_DEVICE_ATTR(sysgcal, 0200, NULL, sysgcal_store, 0);

static struct attribute *ads125x_attributes[] = {
	&iio_dev_attr_selfcal.dev_attr.attr,
	&iio_dev_attr_sysocal.dev_attr.attr,
	&iio_dev_attr_sysgcal.dev_attr.attr,
	NULL,
};

static const struct attribute_group ads125x_attribute_group = {
	.attrs = ads125x_attributes,
};

/* IIO ops */

static const struct iio_info ads125x_iio_info = {
	.read_raw = ads125x_read_raw,
	.write_raw = ads125x_write_raw,
	.read_avail = ads125x_read_avail,
	.attrs = &ads125x_attribute_group,
};

/* Trigger / IRQ / buffer */

static int ads125x_set_trigger_state(struct iio_trigger *trig, bool state)
{
	struct iio_dev *indio_dev = iio_trigger_get_drvdata(trig);
	struct ads125x_state *st = iio_priv(indio_dev);
	int ret = 0;

	if (state) {
		/* Start continuous conversion */
		if (!st->chip_info->has_adc2)
			ret = ads125x_exec_cmd(st, ADS1256_CMD_RDATAC);
		else
			ret = ads125x_exec_cmd(st, ADS1263_CMD_START1);
		if (!ret)
			st->rdatac_active = true;
	} else {
		if (!st->chip_info->has_adc2)
			ret = ads125x_exec_cmd(st, ADS1256_CMD_SDATAC);
		else
			ret = ads125x_exec_cmd(st, ADS1263_CMD_STOP1);
		if (!ret)
			st->rdatac_active = false;
	}

	return ret;
}

static const struct iio_trigger_ops ads125x_trigger_ops = {
	.set_trigger_state = ads125x_set_trigger_state,
	.validate_device = iio_trigger_validate_own_device,
};

/*
 * Trigger handler — called from the IIO buffer thread when DRDY fires.
 * Reads one sample and pushes it to the IIO buffer.
 */
static irqreturn_t ads125x_trigger_handler(int irq, void *private)
{
	struct iio_poll_func *pf = private;
	struct iio_dev *indio_dev = pf->indio_dev;
	struct ads125x_state *st = iio_priv(indio_dev);
	int val, ret;

	guard(mutex)(&st->lock);

	if (!st->chip_info->has_adc2) {
		/*
		 * In RDATAC mode the chip continuously outputs data; each DRDY
		 * means new data is ready. Send RDATA to clock out the result.
		 */
		ret = ads1256_read_sample(st, &val);
	} else {
		ret = ads1263_read_sample(st, &val);
	}

	if (ret)
		goto out;

	st->scan.data[0] = (u8)(val >> 24);
	st->scan.data[1] = (u8)(val >> 16);
	st->scan.data[2] = (u8)(val >> 8);
	st->scan.data[3] = (u8)(val);

	iio_push_to_buffers_with_ts(indio_dev, &st->scan, sizeof(st->scan),
				    iio_get_time_ns(indio_dev));
out:
	iio_trigger_notify_done(indio_dev->trig);

	return IRQ_HANDLED;
}

/* DRDY falling-edge interrupt */
static irqreturn_t ads125x_interrupt(int irq, void *private)
{
	struct iio_dev *indio_dev = private;
	struct ads125x_state *st = iio_priv(indio_dev);

	if (iio_buffer_enabled(indio_dev) && iio_trigger_using_own(indio_dev))
		iio_trigger_poll(st->trig);
	else
		complete(&st->completion);

	return IRQ_HANDLED;
}

/* Channel allocation (from DT child nodes) */

static int ads125x_alloc_channels(struct iio_dev *indio_dev)
{
	struct ads125x_state *st = iio_priv(indio_dev);
	const struct ads125x_chip_info *info = st->chip_info;
	struct device *dev = &st->spi->dev;
	struct iio_chan_spec *channels;
	unsigned int num_channels, max_ch, ch, tmp;
	unsigned int i = 0;
	int ret;

	max_ch = info->num_channels;

	num_channels = device_get_child_node_count(dev);
	if (num_channels == 0) {
		/*
		 * No DT children: expose all channels with default settings
		 * as single-ended inputs.
		 */
		num_channels = max_ch;

		channels = devm_kcalloc(dev, num_channels,
					sizeof(*channels), GFP_KERNEL);
		if (!channels)
			return -ENOMEM;

		for (i = 0; i < num_channels; i++) {
			channels[i].type = IIO_VOLTAGE;
			channels[i].indexed = 1;
			channels[i].channel = i;
			channels[i].address = i;
			channels[i].info_mask_separate =
				BIT(IIO_CHAN_INFO_RAW) |
				BIT(IIO_CHAN_INFO_SCALE);
			channels[i].info_mask_shared_by_all =
				BIT(IIO_CHAN_INFO_SAMP_FREQ);
			channels[i].ext_info = ads125x_ext_info;
			channels[i].scan_index = i;
			channels[i].scan_type.sign = 's';
			channels[i].scan_type.realbits = info->bits;
			channels[i].scan_type.storagebits = 32;
			channels[i].scan_type.endianness = IIO_BE;
			st->gain_idx[i] = 0; /* gain = 1 */
			st->muxn[i] = info->has_adc2 ? ADS1263_MUX_AINCOM
						      : ADS1256_MUX_AINCOM;
		}

		indio_dev->channels = channels;
		indio_dev->num_channels = num_channels;

		return 0;
	}

	if (num_channels > max_ch) {
		dev_err(dev, "too many channel children (max %u)\n", max_ch);
		return -EINVAL;
	}

	channels = devm_kcalloc(dev, num_channels,
				sizeof(*channels), GFP_KERNEL);
	if (!channels)
		return -ENOMEM;

	i = 0;
	device_for_each_child_node_scoped(dev, fwnode) {
		ret = fwnode_property_read_u32(fwnode, "reg", &ch);
		if (ret) {
			dev_err(dev, "missing reg property on channel\n");
			return ret;
		}

		if (ch >= max_ch) {
			dev_err(dev, "channel %u out of range (max %u)\n",
				ch, max_ch - 1);
			return -EINVAL;
		}

		channels[i].type = IIO_VOLTAGE;
		channels[i].indexed = 1;
		channels[i].channel = ch;
		channels[i].address = i;

		/* Optional: differential channel2 (negative input) */
		if (!fwnode_property_read_u32(fwnode, "ti,mux-n", &tmp)) {
			channels[i].differential = 1;
			channels[i].channel2 = tmp;
			st->muxn[i] = tmp;
		} else {
			st->muxn[i] = info->has_adc2 ? ADS1263_MUX_AINCOM
						      : ADS1256_MUX_AINCOM;
		}

		/* Optional: per-channel PGA gain */
		if (!fwnode_property_read_u32(fwnode, "ti,gain", &tmp)) {
			ret = ads125x_gain_to_idx(info, tmp);
			if (ret < 0) {
				dev_err(dev,
					"invalid gain %u on channel %u\n",
					tmp, ch);
				return -EINVAL;
			}
			st->gain_idx[i] = ret;
		} else {
			st->gain_idx[i] = 0; /* default: gain=1 */
		}

		channels[i].info_mask_separate =
			BIT(IIO_CHAN_INFO_RAW) |
			BIT(IIO_CHAN_INFO_SCALE);
		channels[i].info_mask_shared_by_all =
			BIT(IIO_CHAN_INFO_SAMP_FREQ);
		channels[i].ext_info = ads125x_ext_info;
		channels[i].scan_index = i;
		channels[i].scan_type.sign = 's';
		channels[i].scan_type.realbits = info->bits;
		channels[i].scan_type.storagebits = 32;
		channels[i].scan_type.endianness = IIO_BE;

		i++;
	}

	indio_dev->channels = channels;
	indio_dev->num_channels = num_channels;

	return 0;
}

/* Hardware initialisation */

static int ads1256_init(struct ads125x_state *st)
{
	u8 status;
	int ret;

	/* Issue SDATAC in case the chip started in continuous mode */
	ret = ads125x_exec_cmd(st, ADS1256_CMD_SDATAC);
	if (ret)
		return ret;

	usleep_range(10, 20);

	/* Verify comms by reading the STATUS register */
	ret = ads1256_reg_read(st, ADS1256_REG_STATUS, &status);
	if (ret)
		return ret;

	/*
	 * Chip ID lives in STATUS[7:4]; ADS1256 should report 3.
	 * Other values indicate a wiring or chip fault — warn but continue.
	 */
	if (FIELD_GET(ADS1256_STATUS_ID_MASK, status) != 3)
		dev_warn(&st->spi->dev,
			 "unexpected chip ID 0x%x in STATUS register\n",
			 FIELD_GET(ADS1256_STATUS_ID_MASK, status));

	/* Enable input buffer, disable auto-calibration */
	status = ADS1256_STATUS_BUFEN;
	ret = ads1256_reg_write(st, ADS1256_REG_STATUS, status);
	if (ret)
		return ret;

	/* Set default data rate */
	ret = ads1256_set_drate(st, st->drate_idx);
	if (ret)
		return ret;

	/* Set default gain (1×) via ADCON */
	return ads1256_reg_write(st, ADS1256_REG_ADCON, 0x00);
}

static int ads1263_init(struct ads125x_state *st)
{
	int ret;

	/* Reset and wait */
	ret = ads125x_exec_cmd(st, ADS1263_CMD_RESET);
	if (ret)
		return ret;

	usleep_range(1000, 2000);

	/* Enable internal reference */
	ret = ads1263_reg_write(st, ADS1263_REG_POWER, ADS1263_POWER_INTREF);
	if (ret)
		return ret;

	/* Enable STATUS byte prefix; disable CRC for simpler transfers */
	ret = ads1263_reg_write(st, ADS1263_REG_INTERFACE,
				ADS1263_INTF_STATUS | ADS1263_INTF_CRC_OFF);
	if (ret)
		return ret;

	/* Set default data rate and gain */
	return ads1263_set_drate(st, st->drate_idx);
}

/* Probe / remove */

static void ads125x_regulator_disable(void *data)
{
	regulator_disable(data);
}

static int ads125x_probe(struct spi_device *spi)
{
	const struct ads125x_chip_info *info;
	struct ads125x_state *st;
	struct iio_dev *indio_dev;
	struct device *dev = &spi->dev;
	int ret;

	info = spi_get_device_match_data(spi);
	if (!info)
		return dev_err_probe(dev, -ENODEV, "failed to get match data\n");

	indio_dev = devm_iio_device_alloc(dev, sizeof(*st));
	if (!indio_dev)
		return -ENOMEM;

	st = iio_priv(indio_dev);
	st->spi = spi;
	st->chip_info = info;

	mutex_init(&st->lock);
	init_completion(&st->completion);

	/* Power supplies */
	st->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(st->avdd))
		return dev_err_probe(dev, PTR_ERR(st->avdd),
				     "failed to get avdd regulator\n");

	ret = regulator_enable(st->avdd);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to enable avdd regulator\n");

	ret = devm_add_action_or_reset(dev, ads125x_regulator_disable, st->avdd);
	if (ret)
		return ret;

	/* Optional external voltage reference */
	st->vref = devm_regulator_get_optional(dev, "vref");
	if (!IS_ERR(st->vref)) {
		ret = regulator_enable(st->vref);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to enable vref regulator\n");

		ret = devm_add_action_or_reset(dev, ads125x_regulator_disable,
					       st->vref);
		if (ret)
			return ret;

		ret = regulator_get_voltage(st->vref);
		if (ret < 0)
			return dev_err_probe(dev, ret,
					     "failed to get vref voltage\n");

		st->vref_mv = ret / 1000;
	} else {
		if (PTR_ERR(st->vref) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(st->vref),
					     "failed to get vref regulator\n");

		st->vref = NULL;
		/* ADS1256 AVDD/2 internal ref; ADS1263 2.5 V internal ref */
		if (info->has_adc2) {
			st->vref_mv = 2500;
		} else {
			ret = regulator_get_voltage(st->avdd);
			st->vref_mv = (ret > 0) ? (unsigned int)ret / 2000
						: 2500;
		}
	}

	/* Optional clock */
	st->clk = devm_clk_get_optional_enabled(dev, "adc-clk");
	if (IS_ERR(st->clk))
		return dev_err_probe(dev, PTR_ERR(st->clk),
				     "failed to get ADC clock\n");

	/* Optional reset GPIO */
	st->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(st->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(st->reset_gpio),
				     "failed to get reset GPIO\n");

	/* Default data rate: highest */
	st->drate_idx = 0;

	/* Hardware reset */
	if (st->reset_gpio) {
		usleep_range(100, 200);
		gpiod_set_value_cansleep(st->reset_gpio, 0);
		usleep_range(ADS1256_RESET_US, ADS1256_RESET_US + 10);
	}

	/* Chip-specific initialisation */
	if (info->has_adc2)
		ret = ads1263_init(st);
	else
		ret = ads1256_init(st);
	if (ret)
		return dev_err_probe(dev, ret, "chip initialisation failed\n");

	ret = ads125x_alloc_channels(indio_dev);
	if (ret)
		return dev_err_probe(dev, ret, "channel setup failed\n");

	indio_dev->name = info->name;
	indio_dev->info = &ads125x_iio_info;
	indio_dev->modes = INDIO_DIRECT_MODE;

	/* IRQ (DRDY) */
	if (!spi->irq)
		return dev_err_probe(dev, -ENODEV,
				     "DRDY IRQ is required\n");

	ret = devm_request_irq(dev, spi->irq, ads125x_interrupt,
			       IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
			       indio_dev->name, indio_dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ\n");

	/* IIO trigger */
	st->trig = devm_iio_trigger_alloc(dev, "%s-dev%d",
					  indio_dev->name,
					  iio_device_id(indio_dev));
	if (!st->trig)
		return -ENOMEM;

	st->trig->ops = &ads125x_trigger_ops;
	st->trig->dev.parent = dev;
	iio_trigger_set_drvdata(st->trig, indio_dev);

	ret = devm_iio_trigger_register(dev, st->trig);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register trigger\n");

	indio_dev->trig = iio_trigger_get(st->trig);

	/* IIO triggered buffer */
	ret = devm_iio_triggered_buffer_setup(dev, indio_dev, NULL,
					      ads125x_trigger_handler, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "failed to setup IIO buffer\n");

	return devm_iio_device_register(dev, indio_dev);
}

/* Chip variant tables */

static const struct ads125x_chip_info ads1256_chip_info = {
	.name		= "ads1256",
	.num_channels	= 8,
	.bits		= 24,
	.has_adc2	= false,
	.drates		= ads1256_drates,
	.num_drates	= ARRAY_SIZE(ads1256_drates),
	.sps_list	= ads1256_sps_list,
	.pga_gains	= ads1256_pga_gains,
	.num_pga_gains	= ARRAY_SIZE(ads1256_pga_gains),
	.max_spi_speed	= 1920000, /* fCLKIN / 4 */
};

static const struct ads125x_chip_info ads1263_chip_info = {
	.name		= "ads1263",
	.num_channels	= 10,
	.bits		= 32,
	.has_adc2	= true,
	.drates		= ads1263_drates,
	.num_drates	= ARRAY_SIZE(ads1263_drates),
	.sps_list	= ads1263_sps_list,
	.pga_gains	= ads1263_pga_gains,
	.num_pga_gains	= ARRAY_SIZE(ads1263_pga_gains),
	.max_spi_speed	= 10000000,
};

/* Module tables */

static const struct spi_device_id ads125x_id[] = {
	{ "ads1256", (kernel_ulong_t)&ads1256_chip_info },
	{ "ads1263", (kernel_ulong_t)&ads1263_chip_info },
	{ }
};
MODULE_DEVICE_TABLE(spi, ads125x_id);

static const struct of_device_id ads125x_of_match[] = {
	{ .compatible = "ti,ads1256", .data = &ads1256_chip_info },
	{ .compatible = "ti,ads1263", .data = &ads1263_chip_info },
	{ }
};
MODULE_DEVICE_TABLE(of, ads125x_of_match);

static struct spi_driver ads125x_driver = {
	.driver = {
		.name		= "ads125x",
		.of_match_table	= ads125x_of_match,
	},
	.probe		= ads125x_probe,
	.id_table	= ads125x_id,
};
module_spi_driver(ads125x_driver);

MODULE_AUTHOR("miketsukerman");
MODULE_DESCRIPTION("TI ADS1256/ADS1263 precision delta-sigma ADC driver");
MODULE_LICENSE("GPL");
