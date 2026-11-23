// SPDX-License-Identifier: GPL-2.0-only
/*
 * TI TUSB2E11 eUSB2 to USB 2.0 repeater
 *
 * The repeater either sits in the eUSB2 link of a port (plain PHY mode) or
 * is the port's role switch, powered from three board supplies and gating
 * the port's role. The registers and the 3 ms ready time follow Google's
 * GPL eusb_repeater driver for the Pixel 9a.
 */

#include <linux/bitmap.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/usb/role.h>

#define TUSB2E11_UART_PORT1		0x50
#define TUSB2E11_U_TX_ADJUST_PORT1	0x70
#define TUSB2E11_U_HS_TX_PRE_EMPH_P1	0x71
#define TUSB2E11_U_RX_ADJUST_PORT1	0x72
#define TUSB2E11_U_DISCONNECT_SQUELCH	0x73
#define TUSB2E11_E_HS_TX_PRE_EMPH_P1	0x77
#define TUSB2E11_E_TX_ADJUST_PORT1	0x78
#define TUSB2E11_E_RX_ADJUST_PORT1	0x79
#define TUSB2E11_REV_ID			0xb0
#define TUSB2E11_GLOBAL_CONFIG		0xb2
#define  TUSB2E11_GLOBAL_DISABLE_P1	BIT(6)

/* time from power-up until the repeater accepts I2C and RAP requests */
#define TUSB2E11_READY_US		3000
/* role-switch supplies have to settle before the port is enabled */
#define TUSB2E11_SETTLE_US		5000

static const char * const tusb2e11_supply_names[] = {
	"vdd33", "vdd18", "vdd-reset",
};

static const struct {
	const char *prop;
	u8 reg;
} tusb2e11_tunes[] = {
	{ "ti,uart-port1", TUSB2E11_UART_PORT1 },
	{ "ti,usb2-tx-adjust", TUSB2E11_U_TX_ADJUST_PORT1 },
	{ "ti,usb2-hs-tx-pre-emphasis", TUSB2E11_U_HS_TX_PRE_EMPH_P1 },
	{ "ti,usb2-rx-adjust", TUSB2E11_U_RX_ADJUST_PORT1 },
	{ "ti,usb2-disconnect-squelch", TUSB2E11_U_DISCONNECT_SQUELCH },
	{ "ti,eusb2-hs-tx-pre-emphasis", TUSB2E11_E_HS_TX_PRE_EMPH_P1 },
	{ "ti,eusb2-tx-adjust", TUSB2E11_E_TX_ADJUST_PORT1 },
	{ "ti,eusb2-rx-adjust", TUSB2E11_E_RX_ADJUST_PORT1 },
};

struct tusb2e11 {
	struct device *dev;
	struct regmap *regmap;
	struct regulator *vdd;
	struct regulator *supplies[ARRAY_SIZE(tusb2e11_supply_names)];
	unsigned int votes;
	struct usb_role_switch *role_switch;
	struct phy *phy;
	/* the board's tuning, one value per tusb2e11_tunes entry */
	u8 tune[ARRAY_SIZE(tusb2e11_tunes)];
	unsigned long tune_set;
};

/* Serialize callback entry with clearing a removed switch's private data. */
static DEFINE_MUTEX(tusb2e11_role_lock);

static int tusb2e11_start(struct tusb2e11 *tusb)
{
	unsigned int i;
	int ret;

	ret = regmap_clear_bits(tusb->regmap, TUSB2E11_GLOBAL_CONFIG,
				TUSB2E11_GLOBAL_DISABLE_P1);
	if (ret)
		return ret;

	for_each_set_bit(i, &tusb->tune_set, ARRAY_SIZE(tusb2e11_tunes)) {
		ret = regmap_write(tusb->regmap, tusb2e11_tunes[i].reg,
				   tusb->tune[i]);
		if (ret)
			return ret;
	}

	return 0;
}

static void tusb2e11_stop(struct tusb2e11 *tusb)
{
	regmap_set_bits(tusb->regmap, TUSB2E11_GLOBAL_CONFIG,
			TUSB2E11_GLOBAL_DISABLE_P1);
}

static int tusb2e11_init(struct phy *phy)
{
	struct tusb2e11 *tusb = phy_get_drvdata(phy);
	int ret;

	ret = regulator_enable(tusb->vdd);
	if (ret)
		return ret;
	fsleep(TUSB2E11_READY_US);

	ret = tusb2e11_start(tusb);
	if (ret)
		regulator_disable(tusb->vdd);
	return ret;
}

static int tusb2e11_exit(struct phy *phy)
{
	struct tusb2e11 *tusb = phy_get_drvdata(phy);

	tusb2e11_stop(tusb);
	return regulator_disable(tusb->vdd);
}

static const struct phy_ops tusb2e11_ops = {
	.init = tusb2e11_init,
	.exit = tusb2e11_exit,
	.owner = THIS_MODULE,
};

/* Drop the supplies named by @votes and keep the ones that fail to drop. */
static int tusb2e11_drop_votes(struct tusb2e11 *tusb, unsigned int votes)
{
	int ret = 0;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(tusb->supplies); i++) {
		int err;

		if (!(votes & BIT(i)))
			continue;
		err = regulator_disable(tusb->supplies[i]);
		if (err) {
			if (!ret)
				ret = err;
			continue;
		}
		tusb->votes &= ~BIT(i);
	}
	return ret;
}

static int tusb2e11_power_on(struct tusb2e11 *tusb)
{
	unsigned int previous = tusb->votes;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(tusb->supplies); i++) {
		if (tusb->votes & BIT(i))
			continue;
		ret = regulator_enable(tusb->supplies[i]);
		if (ret) {
			if (tusb2e11_drop_votes(tusb, tusb->votes & ~previous))
				dev_warn(tusb->dev, "failed to release repeater supplies\n");
			return ret;
		}
		tusb->votes |= BIT(i);
	}

	if (tusb->votes != previous)
		fsleep(TUSB2E11_SETTLE_US);
	return 0;
}

static int tusb2e11_set_role(struct usb_role_switch *sw, enum usb_role role)
{
	struct tusb2e11 *tusb;
	int ret;

	guard(mutex)(&tusb2e11_role_lock);
	tusb = usb_role_switch_get_drvdata(sw);
	if (!tusb)
		return -ENODEV;

	switch (role) {
	case USB_ROLE_NONE:
		tusb2e11_stop(tusb);
		return tusb2e11_drop_votes(tusb, tusb->votes);
	case USB_ROLE_HOST:
	case USB_ROLE_DEVICE:
		ret = tusb2e11_power_on(tusb);
		if (ret)
			return ret;
		return tusb2e11_start(tusb);
	default:
		return -EINVAL;
	}
}

static const struct regmap_config tusb2e11_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
};

static int tusb2e11_parse_tuning(struct tusb2e11 *tusb)
{
	struct device *dev = tusb->dev;
	unsigned int i;
	u32 val;

	for (i = 0; i < ARRAY_SIZE(tusb2e11_tunes); i++) {
		if (of_property_read_u32(dev->of_node, tusb2e11_tunes[i].prop, &val))
			continue;
		if (val > 0xff)
			return dev_err_probe(dev, -EINVAL, "%s out of range\n",
					     tusb2e11_tunes[i].prop);
		tusb->tune[i] = val;
		__set_bit(i, &tusb->tune_set);
	}

	return 0;
}

static int tusb2e11_probe_role(struct i2c_client *client, struct tusb2e11 *tusb)
{
	struct device *dev = &client->dev;
	struct usb_role_switch_desc role_desc = { };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(tusb2e11_supply_names); i++) {
		const char *name = tusb2e11_supply_names[i];

		/* Require a real regulator for each supply. */
		tusb->supplies[i] = devm_regulator_get_optional(dev, name);
		if (IS_ERR(tusb->supplies[i]))
			return dev_err_probe(dev, PTR_ERR(tusb->supplies[i]),
					     "no %s supply\n", name);
	}

	role_desc.fwnode = dev_fwnode(dev);
	role_desc.set = tusb2e11_set_role;
	role_desc.driver_data = tusb;

	tusb->role_switch = usb_role_switch_register(dev, &role_desc);
	if (IS_ERR(tusb->role_switch))
		return dev_err_probe(dev, PTR_ERR(tusb->role_switch),
				     "failed to register role switch\n");

	i2c_set_clientdata(client, tusb);
	return 0;
}

static int tusb2e11_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct phy_provider *provider;
	struct tusb2e11 *tusb;
	int ret;

	tusb = devm_kzalloc(dev, sizeof(*tusb), GFP_KERNEL);
	if (!tusb)
		return -ENOMEM;
	tusb->dev = dev;

	tusb->regmap = devm_regmap_init_i2c(client, &tusb2e11_regmap_config);
	if (IS_ERR(tusb->regmap))
		return PTR_ERR(tusb->regmap);

	ret = tusb2e11_parse_tuning(tusb);
	if (ret)
		return ret;

	if (of_property_read_bool(dev->of_node, "usb-role-switch"))
		return tusb2e11_probe_role(client, tusb);

	tusb->vdd = devm_regulator_get(dev, "vdd3v3");
	if (IS_ERR(tusb->vdd))
		return dev_err_probe(dev, PTR_ERR(tusb->vdd), "no vdd3v3 supply\n");

	tusb->phy = devm_phy_create(dev, dev->of_node, &tusb2e11_ops);
	if (IS_ERR(tusb->phy))
		return dev_err_probe(dev, PTR_ERR(tusb->phy), "failed to create PHY\n");
	phy_set_drvdata(tusb->phy, tusb);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);

	return PTR_ERR_OR_ZERO(provider);
}

static void tusb2e11_remove(struct i2c_client *client)
{
	struct tusb2e11 *tusb = i2c_get_clientdata(client);
	int ret;

	if (!tusb->role_switch)
		return;

	scoped_guard(mutex, &tusb2e11_role_lock) {
		usb_role_switch_set_drvdata(tusb->role_switch, NULL);
		/* Disable the port while the supplies are still up. */
		tusb2e11_stop(tusb);
		ret = tusb2e11_drop_votes(tusb, tusb->votes);
	}
	usb_role_switch_unregister(tusb->role_switch);
	if (ret)
		dev_warn(&client->dev, "failed to release repeater supplies\n");
}

static const struct of_device_id tusb2e11_of_match[] = {
	{ .compatible = "ti,tusb2e11" },
	{ }
};
MODULE_DEVICE_TABLE(of, tusb2e11_of_match);

static struct i2c_driver tusb2e11_driver = {
	.driver = {
		.name = "tusb2e11",
		.of_match_table = tusb2e11_of_match,
	},
	.probe = tusb2e11_probe,
	.remove = tusb2e11_remove,
};
module_i2c_driver(tusb2e11_driver);

MODULE_DESCRIPTION("TI TUSB2E11 eUSB2 repeater");
MODULE_LICENSE("GPL");
