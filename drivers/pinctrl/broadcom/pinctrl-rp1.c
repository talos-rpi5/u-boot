// SPDX-License-Identifier: GPL-2.0+
/*
 * Pin control and GPIO driver for the Raspberry Pi RP1 I/O controller
 *
 * Copyright (C) 2024 EPAM Systems
 *
 * Derived from linux/drivers/pinctrl/pinctrl-rp1.c
 * Copyright (C) 2023 Raspberry Pi Ltd.
 */

#include <dm.h>
#include <errno.h>
#include <asm/gpio.h>
#include <asm/io.h>
#include <dm/device-internal.h>
#include <dm/device_compat.h>
#include <dm/lists.h>
#include <dm/pinctrl.h>
#include <linux/bitops.h>
#include <linux/kernel.h>

#define RP1_NUM_GPIOS			54
#define RP1_NUM_BANKS			3

#define RP1_SET_OFFSET			0x2000
#define RP1_CLR_OFFSET			0x3000

#define RP1_GPIO_CTRL			0x0004

#define RP1_GPIO_CTRL_FUNCSEL_LSB	0
#define RP1_GPIO_CTRL_FUNCSEL_MASK	0x0000001f
#define RP1_GPIO_CTRL_OUTOVER_LSB	12
#define RP1_GPIO_CTRL_OUTOVER_MASK	0x00003000
#define RP1_GPIO_CTRL_OEOVER_LSB	14
#define RP1_GPIO_CTRL_OEOVER_MASK	0x0000c000

#define RP1_PUD_OFF			0
#define RP1_PUD_DOWN			1
#define RP1_PUD_UP			2

#define RP1_FSEL_COUNT			9
#define RP1_FSEL_GPIO			0x05
#define RP1_FSEL_NONE			0x09
#define RP1_FSEL_NONE_HW		0x1f

#define RP1_DIR_OUTPUT			0
#define RP1_DIR_INPUT			1

#define RP1_OUTOVER_PERI		0
#define RP1_OEOVER_PERI			0
#define RP1_OEOVER_DISABLE		2

#define RP1_RIO_OUT			0x00
#define RP1_RIO_OE			0x04
#define RP1_RIO_IN			0x08

#define RP1_PAD_SLEWFAST_MASK		0x00000001
#define RP1_PAD_SCHMITT_MASK		0x00000002
#define RP1_PAD_PULL_MASK		0x0000000c
#define RP1_PAD_PULL_LSB		2
#define RP1_PAD_DRIVE_MASK		0x00000030
#define RP1_PAD_IN_ENABLE_MASK		0x00000040
#define RP1_PAD_OUT_DISABLE_MASK	0x00000080

#define RP1_PAD_DRIVE_2MA		0x00000000
#define RP1_PAD_DRIVE_4MA		0x00000010
#define RP1_PAD_DRIVE_8MA		0x00000020
#define RP1_PAD_DRIVE_12MA		0x00000030

#define FLD_GET(r, f) (((r) & (f ## _MASK)) >> (f ## _LSB))
#define FLD_SET(r, f, v) r = (((r) & ~(f ## _MASK)) | ((v) << (f ## _LSB)))

struct rp1_iobank_desc {
	int min_gpio;
	int num_gpios;
	int gpio_offset;
	int rio_offset;
	int pads_offset;
};

static const struct rp1_iobank_desc rp1_iobanks[RP1_NUM_BANKS] = {
	/*         gpio    rio     pads */
	{  0, 28, 0x0000, 0x0000, 0x0004 },
	{ 28,  6, 0x4000, 0x4000, 0x4004 },
	{ 34, 20, 0x8000, 0x8000, 0x8004 },
};

struct rp1_pin_info {
	u8 num;
	u8 offset;
	void __iomem *gpio;
	void __iomem *rio;
	void __iomem *pad;
};

struct rp1_pinctrl_priv {
	struct rp1_pin_info pins[RP1_NUM_GPIOS];
};

enum funcs {
	func_alt0,
	func_alt1,
	func_alt2,
	func_alt3,
	func_alt4,
	func_gpio,
	func_alt6,
	func_alt7,
	func_alt8,
	func_none,
	func_aaud,
	func_dcd0,
	func_dpi,
	func_dsi0_te_ext,
	func_dsi1_te_ext,
	func_dsr0,
	func_dtr0,
	func_gpclk0,
	func_gpclk1,
	func_gpclk2,
	func_gpclk3,
	func_gpclk4,
	func_gpclk5,
	func_i2c0,
	func_i2c1,
	func_i2c2,
	func_i2c3,
	func_i2c4,
	func_i2c5,
	func_i2c6,
	func_i2s0,
	func_i2s1,
	func_i2s2,
	func_ir,
	func_mic,
	func_pcie_clkreq_n,
	func_pio,
	func_proc_rio,
	func_pwm0,
	func_pwm1,
	func_ri0,
	func_sd0,
	func_sd1,
	func_spi0,
	func_spi1,
	func_spi2,
	func_spi3,
	func_spi4,
	func_spi5,
	func_spi6,
	func_spi7,
	func_spi8,
	func_uart0,
	func_uart1,
	func_uart2,
	func_uart3,
	func_uart4,
	func_uart5,
	func_vbus0,
	func_vbus1,
	func_vbus2,
	func_vbus3,
	func__,
	func_count = func__,
	func_invalid = func__,
};

#define FUNC(f) [func_##f] = #f

static const char * const rp1_func_names[] = {
	FUNC(alt0), FUNC(alt1), FUNC(alt2), FUNC(alt3), FUNC(alt4),
	FUNC(gpio), FUNC(alt6), FUNC(alt7), FUNC(alt8), FUNC(none),
	FUNC(aaud), FUNC(dcd0), FUNC(dpi), FUNC(dsi0_te_ext),
	FUNC(dsi1_te_ext), FUNC(dsr0), FUNC(dtr0), FUNC(gpclk0),
	FUNC(gpclk1), FUNC(gpclk2), FUNC(gpclk3), FUNC(gpclk4),
	FUNC(gpclk5), FUNC(i2c0), FUNC(i2c1), FUNC(i2c2), FUNC(i2c3),
	FUNC(i2c4), FUNC(i2c5), FUNC(i2c6), FUNC(i2s0), FUNC(i2s1),
	FUNC(i2s2), FUNC(ir), FUNC(mic), FUNC(pcie_clkreq_n), FUNC(pio),
	FUNC(proc_rio), FUNC(pwm0), FUNC(pwm1), FUNC(ri0), FUNC(sd0),
	FUNC(sd1), FUNC(spi0), FUNC(spi1), FUNC(spi2), FUNC(spi3),
	FUNC(spi4), FUNC(spi5), FUNC(spi6), FUNC(spi7), FUNC(spi8),
	FUNC(uart0), FUNC(uart1), FUNC(uart2), FUNC(uart3), FUNC(uart4),
	FUNC(uart5), FUNC(vbus0), FUNC(vbus1), FUNC(vbus2), FUNC(vbus3),
	[func_invalid] = "?"
};

struct rp1_pin_funcs {
	u8 funcs[RP1_FSEL_COUNT];
};

#define PIN(i, f0, f1, f2, f3, f4, f5, f6, f7, f8) \
	[i] = { \
		.funcs = { \
			func_##f0, func_##f1, func_##f2, func_##f3, \
			func_##f4, func_##f5, func_##f6, func_##f7, \
			func_##f8, \
		}, \
	}

static const struct rp1_pin_funcs rp1_gpio_pin_funcs[RP1_NUM_GPIOS] = {
	PIN(0, spi0, dpi, uart1, i2c0, _, gpio, proc_rio, pio, spi2),
	PIN(1, spi0, dpi, uart1, i2c0, _, gpio, proc_rio, pio, spi2),
	PIN(2, spi0, dpi, uart1, i2c1, ir, gpio, proc_rio, pio, spi2),
	PIN(3, spi0, dpi, uart1, i2c1, ir, gpio, proc_rio, pio, spi2),
	PIN(4, gpclk0, dpi, uart2, i2c2, ri0, gpio, proc_rio, pio, spi3),
	PIN(5, gpclk1, dpi, uart2, i2c2, dtr0, gpio, proc_rio, pio, spi3),
	PIN(6, gpclk2, dpi, uart2, i2c3, dcd0, gpio, proc_rio, pio, spi3),
	PIN(7, spi0, dpi, uart2, i2c3, dsr0, gpio, proc_rio, pio, spi3),
	PIN(8, spi0, dpi, uart3, i2c0, _, gpio, proc_rio, pio, spi4),
	PIN(9, spi0, dpi, uart3, i2c0, _, gpio, proc_rio, pio, spi4),
	PIN(10, spi0, dpi, uart3, i2c1, _, gpio, proc_rio, pio, spi4),
	PIN(11, spi0, dpi, uart3, i2c1, _, gpio, proc_rio, pio, spi4),
	PIN(12, pwm0, dpi, uart4, i2c2, aaud, gpio, proc_rio, pio, spi5),
	PIN(13, pwm0, dpi, uart4, i2c2, aaud, gpio, proc_rio, pio, spi5),
	PIN(14, pwm0, dpi, uart4, i2c3, uart0, gpio, proc_rio, pio, spi5),
	PIN(15, pwm0, dpi, uart4, i2c3, uart0, gpio, proc_rio, pio, spi5),
	PIN(16, spi1, dpi, dsi0_te_ext, _, uart0, gpio, proc_rio, pio, _),
	PIN(17, spi1, dpi, dsi1_te_ext, _, uart0, gpio, proc_rio, pio, _),
	PIN(18, spi1, dpi, i2s0, pwm0, i2s1, gpio, proc_rio, pio, gpclk1),
	PIN(19, spi1, dpi, i2s0, pwm0, i2s1, gpio, proc_rio, pio, _),
	PIN(20, spi1, dpi, i2s0, gpclk0, i2s1, gpio, proc_rio, pio, _),
	PIN(21, spi1, dpi, i2s0, gpclk1, i2s1, gpio, proc_rio, pio, _),
	PIN(22, sd0, dpi, i2s0, i2c3, i2s1, gpio, proc_rio, pio, _),
	PIN(23, sd0, dpi, i2s0, i2c3, i2s1, gpio, proc_rio, pio, _),
	PIN(24, sd0, dpi, i2s0, _, i2s1, gpio, proc_rio, pio, spi2),
	PIN(25, sd0, dpi, i2s0, mic, i2s1, gpio, proc_rio, pio, spi3),
	PIN(26, sd0, dpi, i2s0, mic, i2s1, gpio, proc_rio, pio, spi5),
	PIN(27, sd0, dpi, i2s0, mic, i2s1, gpio, proc_rio, pio, spi1),
	PIN(28, sd1, i2c4, i2s2, spi6, vbus0, gpio, proc_rio, _, _),
	PIN(29, sd1, i2c4, i2s2, spi6, vbus0, gpio, proc_rio, _, _),
	PIN(30, sd1, i2c5, i2s2, spi6, uart5, gpio, proc_rio, _, _),
	PIN(31, sd1, i2c5, i2s2, spi6, uart5, gpio, proc_rio, _, _),
	PIN(32, sd1, gpclk3, i2s2, spi6, uart5, gpio, proc_rio, _, _),
	PIN(33, sd1, gpclk4, i2s2, spi6, uart5, gpio, proc_rio, _, _),
	PIN(34, pwm1, gpclk3, vbus0, i2c4, mic, gpio, proc_rio, _, _),
	PIN(35, spi8, pwm1, vbus0, i2c4, mic, gpio, proc_rio, _, _),
	PIN(36, spi8, uart5, pcie_clkreq_n, i2c5, mic, gpio, proc_rio, _, _),
	PIN(37, spi8, uart5, mic, i2c5, pcie_clkreq_n, gpio, proc_rio, _, _),
	PIN(38, spi8, uart5, mic, i2c6, aaud, gpio, proc_rio, dsi0_te_ext, _),
	PIN(39, spi8, uart5, mic, i2c6, aaud, gpio, proc_rio, dsi1_te_ext, _),
	PIN(40, pwm1, uart5, i2c4, spi6, aaud, gpio, proc_rio, _, _),
	PIN(41, pwm1, uart5, i2c4, spi6, aaud, gpio, proc_rio, _, _),
	PIN(42, gpclk5, uart5, vbus1, spi6, i2s2, gpio, proc_rio, _, _),
	PIN(43, gpclk4, uart5, vbus1, spi6, i2s2, gpio, proc_rio, _, _),
	PIN(44, gpclk5, i2c5, pwm1, spi6, i2s2, gpio, proc_rio, _, _),
	PIN(45, pwm1, i2c5, spi7, spi6, i2s2, gpio, proc_rio, _, _),
	PIN(46, gpclk3, i2c4, spi7, mic, i2s2, gpio, proc_rio, dsi0_te_ext, _),
	PIN(47, gpclk5, i2c4, spi7, mic, i2s2, gpio, proc_rio, dsi1_te_ext, _),
	PIN(48, pwm1, pcie_clkreq_n, spi7, mic, uart5, gpio, proc_rio, _, _),
	PIN(49, spi8, spi7, i2c5, aaud, uart5, gpio, proc_rio, _, _),
	PIN(50, spi8, spi7, i2c5, aaud, vbus2, gpio, proc_rio, _, _),
	PIN(51, spi8, spi7, i2c6, aaud, vbus2, gpio, proc_rio, _, _),
	PIN(52, spi8, _, i2c6, aaud, vbus3, gpio, proc_rio, _, _),
	PIN(53, spi8, spi7, _, pcie_clkreq_n, vbus3, gpio, proc_rio, _, _),
};

static struct rp1_pin_info *rp1_get_pin(struct udevice *pctl,
					unsigned int offset)
{
	struct rp1_pinctrl_priv *priv = dev_get_priv(pctl);

	if (offset < RP1_NUM_GPIOS)
		return &priv->pins[offset];

	return NULL;
}

static void rp1_pad_update(struct rp1_pin_info *pin, u32 clr, u32 set)
{
	clrsetbits_le32(pin->pad, clr, set);
}

static void rp1_input_enable(struct rp1_pin_info *pin, int value)
{
	rp1_pad_update(pin, RP1_PAD_IN_ENABLE_MASK,
		       value ? RP1_PAD_IN_ENABLE_MASK : 0);
}

static void rp1_output_enable(struct rp1_pin_info *pin, int value)
{
	rp1_pad_update(pin, RP1_PAD_OUT_DISABLE_MASK,
		       value ? 0 : RP1_PAD_OUT_DISABLE_MASK);
}

static void rp1_set_pull(struct rp1_pin_info *pin, unsigned int pull)
{
	rp1_pad_update(pin, RP1_PAD_PULL_MASK,
		       (pull & 0x3) << RP1_PAD_PULL_LSB);
}

static u32 rp1_get_fsel(struct rp1_pin_info *pin)
{
	u32 ctrl = readl(pin->gpio + RP1_GPIO_CTRL);
	u32 oeover = FLD_GET(ctrl, RP1_GPIO_CTRL_OEOVER);
	u32 fsel = FLD_GET(ctrl, RP1_GPIO_CTRL_FUNCSEL);

	if (oeover != RP1_OEOVER_PERI || fsel >= RP1_FSEL_COUNT)
		fsel = RP1_FSEL_NONE;

	return fsel;
}

static void rp1_set_fsel(struct rp1_pin_info *pin, u32 fsel)
{
	u32 ctrl = readl(pin->gpio + RP1_GPIO_CTRL);

	if (fsel >= RP1_FSEL_COUNT)
		fsel = RP1_FSEL_NONE_HW;

	rp1_input_enable(pin, 1);
	rp1_output_enable(pin, 1);

	if (fsel == RP1_FSEL_NONE_HW) {
		FLD_SET(ctrl, RP1_GPIO_CTRL_OEOVER, RP1_OEOVER_DISABLE);
	} else {
		FLD_SET(ctrl, RP1_GPIO_CTRL_OUTOVER, RP1_OUTOVER_PERI);
		FLD_SET(ctrl, RP1_GPIO_CTRL_OEOVER, RP1_OEOVER_PERI);
	}
	FLD_SET(ctrl, RP1_GPIO_CTRL_FUNCSEL, fsel);

	writel(ctrl, pin->gpio + RP1_GPIO_CTRL);
}

static int rp1_get_dir(struct rp1_pin_info *pin)
{
	return !(readl(pin->rio + RP1_RIO_OE) & BIT(pin->offset)) ?
		RP1_DIR_INPUT : RP1_DIR_OUTPUT;
}

static void rp1_set_dir(struct rp1_pin_info *pin, bool is_input)
{
	int offset = is_input ? RP1_CLR_OFFSET : RP1_SET_OFFSET;

	writel(BIT(pin->offset), pin->rio + RP1_RIO_OE + offset);
}

static int rp1_get_value(struct rp1_pin_info *pin)
{
	return !!(readl(pin->rio + RP1_RIO_IN) & BIT(pin->offset));
}

static void rp1_set_value(struct rp1_pin_info *pin, int value)
{
	writel(BIT(pin->offset),
	       pin->rio + RP1_RIO_OUT + (value ? RP1_SET_OFFSET : RP1_CLR_OFFSET));
}

/* Translate a DT function name into a function select value for a pin */
static int rp1_func_to_fsel(unsigned int pin, const char *name)
{
	int func, fsel;

	for (func = 0; func < func_count; func++)
		if (!strcmp(rp1_func_names[func], name))
			break;

	if (func == func_count)
		return -EINVAL;

	if (func == func_none)
		return RP1_FSEL_NONE;

	/* "alt0".."alt8" and "gpio" are direct function select numbers */
	if (func < RP1_FSEL_COUNT)
		return func;

	for (fsel = 0; fsel < RP1_FSEL_COUNT; fsel++)
		if (rp1_gpio_pin_funcs[pin].funcs[fsel] == func)
			return fsel;

	return -EINVAL;
}

static int rp1_pinconf_pin(struct udevice *dev, struct rp1_pin_info *pin,
			   ofnode node)
{
	u32 val;

	if (ofnode_read_bool(node, "bias-disable"))
		rp1_set_pull(pin, RP1_PUD_OFF);
	if (ofnode_read_bool(node, "bias-pull-down"))
		rp1_set_pull(pin, RP1_PUD_DOWN);
	if (ofnode_read_bool(node, "bias-pull-up"))
		rp1_set_pull(pin, RP1_PUD_UP);

	if (ofnode_read_bool(node, "input-enable"))
		rp1_input_enable(pin, 1);
	if (ofnode_read_bool(node, "input-disable"))
		rp1_input_enable(pin, 0);
	if (ofnode_read_bool(node, "output-enable"))
		rp1_output_enable(pin, 1);
	if (ofnode_read_bool(node, "output-disable"))
		rp1_output_enable(pin, 0);

	if (ofnode_read_bool(node, "output-low") ||
	    ofnode_read_bool(node, "output-high")) {
		rp1_set_value(pin, ofnode_read_bool(node, "output-high"));
		rp1_set_dir(pin, RP1_DIR_OUTPUT);
		rp1_set_fsel(pin, RP1_FSEL_GPIO);
	}

	if (ofnode_read_bool(node, "input-schmitt-enable"))
		rp1_pad_update(pin, RP1_PAD_SCHMITT_MASK, RP1_PAD_SCHMITT_MASK);
	if (ofnode_read_bool(node, "input-schmitt-disable"))
		rp1_pad_update(pin, RP1_PAD_SCHMITT_MASK, 0);

	if (!ofnode_read_u32(node, "slew-rate", &val))
		rp1_pad_update(pin, RP1_PAD_SLEWFAST_MASK,
			       val ? RP1_PAD_SLEWFAST_MASK : 0);

	if (!ofnode_read_u32(node, "drive-strength", &val)) {
		switch (val) {
		case 2:
			val = RP1_PAD_DRIVE_2MA;
			break;
		case 4:
			val = RP1_PAD_DRIVE_4MA;
			break;
		case 8:
			val = RP1_PAD_DRIVE_8MA;
			break;
		case 12:
			val = RP1_PAD_DRIVE_12MA;
			break;
		default:
			dev_err(dev, "%s: invalid drive-strength %u\n",
				ofnode_get_name(node), val);
			return -EINVAL;
		}
		rp1_pad_update(pin, RP1_PAD_DRIVE_MASK, val);
	}

	return 0;
}

/* Apply one node with generic "pins" / "function" / pinconf properties */
static int rp1_pinctrl_config_node(struct udevice *dev, ofnode node)
{
	const char *function = NULL;
	int i, count, ret;

	count = ofnode_read_string_count(node, "pins");
	if (count <= 0)
		return 0;

	ofnode_read_string_index(node, "function", 0, &function);

	for (i = 0; i < count; i++) {
		struct rp1_pin_info *pin;
		const char *name;
		unsigned long num;

		ret = ofnode_read_string_index(node, "pins", i, &name);
		if (ret)
			return ret;

		if (strncmp(name, "gpio", 4) ||
		    strict_strtoul(name + 4, 10, &num) ||
		    num >= RP1_NUM_GPIOS) {
			dev_err(dev, "%s: invalid pin '%s'\n",
				ofnode_get_name(node), name);
			return -EINVAL;
		}
		pin = rp1_get_pin(dev, num);

		if (function) {
			int fsel = rp1_func_to_fsel(num, function);

			if (fsel < 0) {
				dev_err(dev, "%s: function '%s' not supported on %s\n",
					ofnode_get_name(node), function, name);
				return fsel;
			}
			rp1_set_fsel(pin, fsel);
		}

		ret = rp1_pinconf_pin(dev, pin, node);
		if (ret)
			return ret;
	}

	return 0;
}

static int rp1_pinctrl_set_state(struct udevice *dev, struct udevice *config)
{
	ofnode node = dev_ofnode(config);
	ofnode child;
	int ret;

	/* A state is either a single node or a node with per-group subnodes */
	ret = rp1_pinctrl_config_node(dev, node);
	if (ret)
		return ret;

	ofnode_for_each_subnode(child, node) {
		ret = rp1_pinctrl_config_node(dev, child);
		if (ret)
			return ret;
	}

	return 0;
}

static int rp1_pinctrl_get_pins_count(struct udevice *dev)
{
	return RP1_NUM_GPIOS;
}

static const char *rp1_pinctrl_get_pin_name(struct udevice *dev,
					    unsigned int selector)
{
	static char name[8];

	snprintf(name, sizeof(name), "gpio%u", selector);

	return name;
}

static int rp1_pinctrl_get_pin_muxing(struct udevice *dev,
				      unsigned int selector,
				      char *buf, int size)
{
	struct rp1_pin_info *pin = rp1_get_pin(dev, selector);
	u32 fsel;

	if (!pin)
		return -EINVAL;

	fsel = rp1_get_fsel(pin);
	if (fsel == RP1_FSEL_NONE)
		snprintf(buf, size, "none");
	else
		snprintf(buf, size, "%s",
			 rp1_func_names[rp1_gpio_pin_funcs[selector].funcs[fsel]]);

	return 0;
}

static const struct pinctrl_ops rp1_pinctrl_ops = {
	.set_state	= rp1_pinctrl_set_state,
	.get_pins_count	= rp1_pinctrl_get_pins_count,
	.get_pin_name	= rp1_pinctrl_get_pin_name,
	.get_pin_muxing	= rp1_pinctrl_get_pin_muxing,
};

static int rp1_pinctrl_probe(struct udevice *dev)
{
	struct rp1_pinctrl_priv *priv = dev_get_priv(dev);
	void __iomem *gpio_base, *rio_base, *pads_base;
	int i, j;

	gpio_base = dev_remap_addr_index(dev, 0);
	rio_base = dev_remap_addr_index(dev, 1);
	pads_base = dev_remap_addr_index(dev, 2);
	if (!gpio_base || !rio_base || !pads_base)
		return -EINVAL;

	for (i = 0; i < RP1_NUM_BANKS; i++) {
		const struct rp1_iobank_desc *bank = &rp1_iobanks[i];

		for (j = 0; j < bank->num_gpios; j++) {
			struct rp1_pin_info *pin =
				&priv->pins[bank->min_gpio + j];

			pin->num = bank->min_gpio + j;
			pin->offset = j;
			pin->gpio = gpio_base + bank->gpio_offset +
				    j * sizeof(u32) * 2;
			pin->rio = rio_base + bank->rio_offset;
			pin->pad = pads_base + bank->pads_offset +
				   j * sizeof(u32);
		}
	}

	return 0;
}

static int rp1_pinctrl_bind(struct udevice *dev)
{
	/*
	 * The same DT node is both the pin controller and the GPIO
	 * controller. Bind the GPIO device here (not in probe) so that
	 * "gpios" phandles to this node can be resolved before the pin
	 * controller is probed.
	 */
	return device_bind_driver_to_node(dev, "rp1_gpio", "rp1_gpio",
					  dev_ofnode(dev), NULL);
}

static const struct udevice_id rp1_pinctrl_ids[] = {
	{ .compatible = "raspberrypi,rp1-gpio" },
	{ }
};

U_BOOT_DRIVER(rp1_pinctrl) = {
	.name		= "rp1_pinctrl",
	.id		= UCLASS_PINCTRL,
	.of_match	= rp1_pinctrl_ids,
	.bind		= rp1_pinctrl_bind,
	.probe		= rp1_pinctrl_probe,
	.priv_auto	= sizeof(struct rp1_pinctrl_priv),
	.ops		= &rp1_pinctrl_ops,
};

/* GPIO driver, a child of the pin controller sharing its registers */

static struct rp1_pin_info *rp1_gpio_pin(struct udevice *dev,
					 unsigned int offset)
{
	return rp1_get_pin(dev_get_parent(dev), offset);
}

static int rp1_gpio_get(struct udevice *dev, unsigned int offset)
{
	struct rp1_pin_info *pin = rp1_gpio_pin(dev, offset);

	if (!pin)
		return -EINVAL;

	return rp1_get_value(pin);
}

static int rp1_gpio_set(struct udevice *dev, unsigned int offset, int value)
{
	struct rp1_pin_info *pin = rp1_gpio_pin(dev, offset);

	if (!pin)
		return -EINVAL;

	rp1_set_value(pin, value);

	return 0;
}

static int rp1_gpio_direction_input(struct udevice *dev, unsigned int offset)
{
	struct rp1_pin_info *pin = rp1_gpio_pin(dev, offset);

	if (!pin)
		return -EINVAL;

	rp1_set_dir(pin, RP1_DIR_INPUT);
	rp1_set_fsel(pin, RP1_FSEL_GPIO);

	return 0;
}

static int rp1_gpio_direction_output(struct udevice *dev, unsigned int offset,
				     int value)
{
	struct rp1_pin_info *pin = rp1_gpio_pin(dev, offset);

	if (!pin)
		return -EINVAL;

	rp1_set_value(pin, value);
	rp1_set_dir(pin, RP1_DIR_OUTPUT);
	rp1_set_fsel(pin, RP1_FSEL_GPIO);

	return 0;
}

static int rp1_gpio_get_function(struct udevice *dev, unsigned int offset)
{
	struct rp1_pin_info *pin = rp1_gpio_pin(dev, offset);

	if (!pin)
		return -EINVAL;

	if (rp1_get_fsel(pin) != RP1_FSEL_GPIO)
		return GPIOF_FUNC;

	return rp1_get_dir(pin) == RP1_DIR_OUTPUT ? GPIOF_OUTPUT : GPIOF_INPUT;
}

static const struct dm_gpio_ops rp1_gpio_ops = {
	.direction_input	= rp1_gpio_direction_input,
	.direction_output	= rp1_gpio_direction_output,
	.get_value		= rp1_gpio_get,
	.set_value		= rp1_gpio_set,
	.get_function		= rp1_gpio_get_function,
};

static int rp1_gpio_probe(struct udevice *dev)
{
	struct gpio_dev_priv *uc_priv = dev_get_uclass_priv(dev);

	uc_priv->gpio_count = RP1_NUM_GPIOS;
	uc_priv->bank_name = "rp1_gpio";

	return 0;
}

U_BOOT_DRIVER(rp1_gpio) = {
	.name		= "rp1_gpio",
	.id		= UCLASS_GPIO,
	.ops		= &rp1_gpio_ops,
	.probe		= rp1_gpio_probe,
};
