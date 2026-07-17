/*
 * Bring-up driver for the Vivo PD1619 STM32L011 charge MCU.
 *
 * The MCU controls Vivo's direct-charge path. This driver deliberately
 * leaves that path disabled by default. Persistent mode follows the shipping
 * PD1619 CMS temperature/current tables while retaining additional fail-closed
 * timeouts and delayed upward current changes.
 */

#include <linux/delay.h>
#include <linux/fb.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

#include "stm32l011_ntc.h"

#define STM32L011_IRQ_A_REG		0x00
#define STM32L011_IRQ_REG_COUNT		4
#define STM32L011_CONTROL_REG		0x04
#define STM32L011_WATCHDOG_REG		0x07
#define STM32L011_PCB_CONN_TEMP_REG	0x10
#define STM32L011_BAT_CONN_TEMP_REG	0x12
#define STM32L011_ADAPTER_CONN_TEMP_REG	0x18
#define STM32L011_ADAPTER_TEMP_REG	0x1a
#define STM32L011_CURRENT_REG		0x21
#define STM32L011_USB_CONN_TEMP_REG	0x3f
#define STM32L011_BAT_TEMP_REG		0x41
#define STM32L011_VERSION_START		0x0d
#define STM32L011_VERSION_END		0x0f
#define STM32L011_DIAG_REG_END		0x23
#define STM32L011_HANDSHAKE_TIMEOUT_MS	8000
#define STM32L011_INIT_RETRIES		20
#define STM32L011_INIT_RETRY_MS		100
#define STM32L011_WATCHDOG_INTERVAL_MS	1000
#define STM32L011_POLICY_INTERVAL_MS	1000
#define STM32L011_POLICY_IDLE_MS		5000
#define STM32L011_POLICY_RETRY_MS	60000
#define STM32L011_POLICY_HANDSHAKE_MS	10000
#define STM32L011_POLICY_MAX_SESSION_MS	(30 * 60 * 1000)
#define STM32L011_PROBE_CURRENT_MA	2000
#define STM32L011_HANDSHAKE_CURRENT_MA	2500
#define STM32L011_CURRENT_STEP_MA	500
#define STM32L011_PRIMARY_CURRENT_MA	4000

#define STM32L011_ENTRY_TEMP_MIN		100
#define STM32L011_ENTRY_TEMP_MAX		500
#define STM32L011_EXIT_TEMP_MIN		50
#define STM32L011_EXIT_TEMP_MAX		550
#define STM32L011_ENTRY_BOARD_TEMP_MAX	550
#define STM32L011_EXIT_BOARD_TEMP_MAX	600
#define STM32L011_ENTRY_VOLTAGE_UV	4350000
#define STM32L011_STOCK_VOLTAGE_UV	4421000
#define STM32L011_HARD_VOLTAGE_UV	4451000
#define STM32L011_ENTRY_SOC_MAX		90
#define STM32L011_EXIT_SOC_MAX		95
#define STM32L011_ENTRY_SOC_MIN		5
#define STM32L011_DIRECT_CURRENT_MIN_UA	200000
#define STM32L011_DIRECT_CURRENT_MAX_UA	4701000
#define STM32L011_CURRENT_GRACE_MS	10000
#define STM32L011_LOW_CURRENT_LIMIT	3
#define STM32L011_EXCEPTION_LIMIT	4
#define STM32L011_CURRENT_RAISE_LIMIT	3
#define STM32L011_NTC_VALID_GRACE_MS	3000
#define STM32L011_FBON_DERATE_MS		30000
#define STM32L011_FBON_DCHG_SCALE	67
#define STM32L011_USB_CONN_TEMP_MAX	700
#define STM32L011_BAT_BOARD_TEMP_MAX	650
#define STM32L011_PCB_CONN_TEMP_MAX	1000
#define STM32L011_BAT_CONN_TEMP_MAX	1000

#define STM32L011_CONTROL_SET_CURRENT	BIT(2)
#define STM32L011_CONTROL_CHARGE_ENABLE	BIT(0)
#define STM32L011_CONTROL_DCHG_EXIT	BIT(4)

#define STM32L011_EVENT_INIT_DONE	BIT(7)
#define STM32L011_EVENT_HANDSHAKE_OK	BIT(6)
#define STM32L011_EVENT_HANDSHAKE_FAIL	BIT(5)
#define STM32L011_EVENT_PMI_SUSPEND	BIT(4)
#define STM32L011_EVENT_VBAT_GOOD	BIT(3)

#define STM32L011_EVENT_DCHG_EXIT	BIT(0)
#define STM32L011_EVENT_HIGH_VBAT	BIT(2)

enum stm32l011_policy_reason {
	STM32L011_REASON_DISABLED,
	STM32L011_REASON_IDLE,
	STM32L011_REASON_ACTIVE,
	STM32L011_REASON_USB,
	STM32L011_REASON_TEMPERATURE,
	STM32L011_REASON_VOLTAGE,
	STM32L011_REASON_SOC,
	STM32L011_REASON_HEALTH,
	STM32L011_REASON_MCU_EXIT,
	STM32L011_REASON_MCU_ERROR,
	STM32L011_REASON_HANDSHAKE_TIMEOUT,
	STM32L011_REASON_SESSION_TIMEOUT,
	STM32L011_REASON_LOW_CURRENT,
	STM32L011_REASON_OVERCURRENT,
	STM32L011_REASON_IO_ERROR,
};

struct stm32l011_metrics {
	int usb_type;
	int usb_present;
	int battery_present;
	int capacity;
	int voltage_uv;
	int current_ua;
	int temperature;
	int board_temperature;
	int health;
};

enum stm32l011_ntc_channel {
	STM32L011_NTC_PCB_CONN,
	STM32L011_NTC_BAT_CONN,
	STM32L011_NTC_ADAPTER_CONN,
	STM32L011_NTC_ADAPTER,
	STM32L011_NTC_USB_CONN,
	STM32L011_NTC_BAT_BOARD,
	STM32L011_NTC_COUNT,
};

enum stm32l011_ntc_table {
	STM32L011_NTC_TABLE1,
	STM32L011_NTC_TABLE2,
	STM32L011_NTC_TABLE4,
};

struct stm32l011_ntc_readings {
	unsigned long valid;
	int voltage_mv[STM32L011_NTC_COUNT];
	int temperature[STM32L011_NTC_COUNT];
};

struct stm32l011_ntc_desc {
	u8 reg;
	u8 high_mask;
	enum stm32l011_ntc_table table;
};

extern void qpnp_smbcharger_set_external_charging(bool active);

struct stm32l011_mcu {
	struct device *dev;
	struct i2c_client *client;
	struct mutex io_lock;
	struct mutex state_lock;
	struct mutex operation_lock;
	struct delayed_work handshake_restore_work;
	struct delayed_work watchdog_work;
	struct delayed_work policy_work;
	struct notifier_block power_supply_nb;
	struct notifier_block fb_nb;
	int power_gpio;
	int int_gpio;
	int usbsel_gpio;
	int shift_en_gpio;
	int irq;
	u8 irq_status[STM32L011_IRQ_REG_COUNT];
	u8 event_latch[STM32L011_IRQ_REG_COUNT];
	bool handshake_probe_active;
	bool current_requested;
	bool pmi_charging_suspended;
	bool direct_charge_enabled;
	bool persistent_mode;
	bool policy_enabled;
	bool screen_on;
	int requested_current_ma;
	int low_current_count;
	int overcurrent_count;
	int voltage_exception_count;
	int current_raise_count;
	struct stm32l011_ntc_readings ntc;
	enum stm32l011_policy_reason policy_reason;
	unsigned long session_start;
	unsigned long direct_start;
	unsigned long screen_on_since;
	unsigned long retry_after;
};

static int stm32l011_read(struct stm32l011_mcu *mcu, u8 reg)
{
	int ret;

	mutex_lock(&mcu->io_lock);
	ret = i2c_smbus_read_byte_data(mcu->client, reg);
	mutex_unlock(&mcu->io_lock);

	return ret;
}

static int stm32l011_write(struct stm32l011_mcu *mcu, u8 reg, u8 value)
{
	int ret;

	mutex_lock(&mcu->io_lock);
	ret = i2c_smbus_write_byte_data(mcu->client, reg, value);
	mutex_unlock(&mcu->io_lock);

	return ret;
}

static int stm32l011_masked_write(struct stm32l011_mcu *mcu, u8 reg,
				  u8 mask, u8 value)
{
	int ret;

	mutex_lock(&mcu->io_lock);
	ret = i2c_smbus_read_byte_data(mcu->client, reg);
	if (ret >= 0) {
		value = (ret & ~mask) | (value & mask);
		ret = i2c_smbus_write_byte_data(mcu->client, reg, value);
	}
	mutex_unlock(&mcu->io_lock);

	return ret;
}

static const struct stm32l011_ntc_desc stm32l011_ntc_descs[] = {
	[STM32L011_NTC_PCB_CONN] = {
		STM32L011_PCB_CONN_TEMP_REG, 0xff, STM32L011_NTC_TABLE1,
	},
	[STM32L011_NTC_BAT_CONN] = {
		STM32L011_BAT_CONN_TEMP_REG, 0xff, STM32L011_NTC_TABLE1,
	},
	[STM32L011_NTC_ADAPTER_CONN] = {
		STM32L011_ADAPTER_CONN_TEMP_REG, 0xff, STM32L011_NTC_TABLE4,
	},
	[STM32L011_NTC_ADAPTER] = {
		STM32L011_ADAPTER_TEMP_REG, 0xff, STM32L011_NTC_TABLE4,
	},
	[STM32L011_NTC_USB_CONN] = {
		STM32L011_USB_CONN_TEMP_REG, 0x7f, STM32L011_NTC_TABLE2,
	},
	[STM32L011_NTC_BAT_BOARD] = {
		STM32L011_BAT_TEMP_REG, 0x7f, STM32L011_NTC_TABLE2,
	},
};

static bool stm32l011_between(u32 first, u32 second, u32 value)
{
	return value >= min(first, second) && value <= max(first, second);
}

static int stm32l011_ntc_lookup(const struct pd1619_ntc_point *table,
		size_t count, int voltage_mv, int *temperature)
{
	u32 voltage_uv = voltage_mv * 1000;
	int index;

	for (index = count - 1; index >= 1; index--) {
		if (!stm32l011_between(table[index].voltage_uv,
				table[index - 1].voltage_uv, voltage_uv))
			continue;
		*temperature = table[index].temperature;
		return 0;
	}

	return -ERANGE;
}

static int stm32l011_ntc_temperature(enum stm32l011_ntc_table table,
		int voltage_mv, int *temperature)
{
	switch (table) {
	case STM32L011_NTC_TABLE1:
		return stm32l011_ntc_lookup(pd1619_ntc_table1,
			ARRAY_SIZE(pd1619_ntc_table1), voltage_mv, temperature);
	case STM32L011_NTC_TABLE2:
		return stm32l011_ntc_lookup(pd1619_ntc_table2,
			ARRAY_SIZE(pd1619_ntc_table2), voltage_mv, temperature);
	case STM32L011_NTC_TABLE4:
		return stm32l011_ntc_lookup(pd1619_ntc_table4,
			ARRAY_SIZE(pd1619_ntc_table4), voltage_mv, temperature);
	}

	return -EINVAL;
}

static int stm32l011_read_ntc(struct stm32l011_mcu *mcu,
		struct stm32l011_ntc_readings *readings)
{
	const struct stm32l011_ntc_desc *desc;
	int channel;
	int high;
	int low;
	int ret;

	memset(readings, 0, sizeof(*readings));
	for (channel = 0; channel < STM32L011_NTC_COUNT; channel++) {
		desc = &stm32l011_ntc_descs[channel];
		low = stm32l011_read(mcu, desc->reg);
		if (low < 0)
			return low;
		high = stm32l011_read(mcu, desc->reg + 1);
		if (high < 0)
			return high;

		readings->voltage_mv[channel] =
			((high & desc->high_mask) << 8) | low;
		if (!readings->voltage_mv[channel])
			continue;
		ret = stm32l011_ntc_temperature(desc->table,
				readings->voltage_mv[channel],
				&readings->temperature[channel]);
		if (!ret)
			set_bit(channel, &readings->valid);
	}

	return 0;
}

static int stm32l011_read_irq_status(struct stm32l011_mcu *mcu, u8 *status)
{
	int i;
	int ret;

	mutex_lock(&mcu->io_lock);
	for (i = 0; i < STM32L011_IRQ_REG_COUNT; i++) {
		ret = i2c_smbus_read_byte_data(mcu->client,
					       STM32L011_IRQ_A_REG + i);
		if (ret < 0)
			goto out;
		status[i] = ret;
	}
	ret = 0;
out:
	mutex_unlock(&mcu->io_lock);
	return ret;
}

static void stm32l011_latch_events(struct stm32l011_mcu *mcu,
				   const u8 *status)
{
	int i;

	mutex_lock(&mcu->state_lock);
	for (i = 0; i < STM32L011_IRQ_REG_COUNT; i++)
		mcu->event_latch[i] |= status[i];
	mutex_unlock(&mcu->state_lock);
}

static ssize_t firmware_version_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct stm32l011_mcu *mcu = dev_get_drvdata(dev);
	int version[3];
	int i;

	for (i = 0; i < ARRAY_SIZE(version); i++) {
		version[i] = stm32l011_read(mcu, STM32L011_VERSION_START + i);
		if (version[i] < 0)
			return version[i];
	}

	return scnprintf(buf, PAGE_SIZE, "0x%02x 0x%02x 0x%02x\n",
			 version[0], version[1], version[2]);
}

static ssize_t irq_status_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct stm32l011_mcu *mcu = dev_get_drvdata(dev);
	u8 status[STM32L011_IRQ_REG_COUNT];
	int ret;

	/* Reading these registers acknowledges pending MCU events. */
	ret = stm32l011_read_irq_status(mcu, status);
	if (ret)
		return ret;

	memcpy(mcu->irq_status, status, sizeof(status));
	return scnprintf(buf, PAGE_SIZE,
			 "irq_a=0x%02x irq_b=0x%02x irq_c=0x%02x irq_d=0x%02x\n",
			 status[0], status[1], status[2], status[3]);
}

static ssize_t control_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct stm32l011_mcu *mcu = dev_get_drvdata(dev);
	int ret;

	ret = stm32l011_read(mcu, STM32L011_CONTROL_REG);
	if (ret < 0)
		return ret;

	return scnprintf(buf, PAGE_SIZE, "0x%02x\n", ret);
}

static ssize_t gpio_state_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct stm32l011_mcu *mcu = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE,
			 "power=%d interrupt=%d usbsel=%d shift_en=%d\n",
			 gpio_get_value(mcu->power_gpio),
			 gpio_get_value(mcu->int_gpio),
			 gpio_get_value(mcu->usbsel_gpio),
			 gpio_get_value(mcu->shift_en_gpio));
}

static ssize_t registers_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct stm32l011_mcu *mcu = dev_get_drvdata(dev);
	ssize_t len = 0;
	int reg;
	int ret;

	for (reg = 0; reg <= STM32L011_DIAG_REG_END; reg++) {
		ret = stm32l011_read(mcu, reg);
		if (ret < 0)
			return ret;
		len += scnprintf(buf + len, PAGE_SIZE - len, "%02x:%02x%c",
				 reg, ret, (reg & 7) == 7 ? '\n' : ' ');
	}

	return len;
}

static int stm32l011_get_usb_type(void)
{
	struct power_supply *usb;
	union power_supply_propval val;
	int ret;

	usb = power_supply_get_by_name("usb");
	if (!usb)
		return -ENODEV;

	ret = usb->get_property(usb, POWER_SUPPLY_PROP_REAL_TYPE, &val);
	if (ret)
		return usb->type;

	return val.intval;
}

static const char *stm32l011_reason_name(enum stm32l011_policy_reason reason)
{
	switch (reason) {
	case STM32L011_REASON_DISABLED:
		return "disabled";
	case STM32L011_REASON_IDLE:
		return "idle";
	case STM32L011_REASON_ACTIVE:
		return "active";
	case STM32L011_REASON_USB:
		return "usb";
	case STM32L011_REASON_TEMPERATURE:
		return "temperature";
	case STM32L011_REASON_VOLTAGE:
		return "voltage";
	case STM32L011_REASON_SOC:
		return "soc";
	case STM32L011_REASON_HEALTH:
		return "health";
	case STM32L011_REASON_MCU_EXIT:
		return "mcu_exit";
	case STM32L011_REASON_MCU_ERROR:
		return "mcu_error";
	case STM32L011_REASON_HANDSHAKE_TIMEOUT:
		return "handshake_timeout";
	case STM32L011_REASON_SESSION_TIMEOUT:
		return "session_timeout";
	case STM32L011_REASON_LOW_CURRENT:
		return "low_current";
	case STM32L011_REASON_OVERCURRENT:
		return "overcurrent";
	case STM32L011_REASON_IO_ERROR:
		return "io_error";
	default:
		return "unknown";
	}
}

static int stm32l011_get_property(const char *name,
		enum power_supply_property property, int *value)
{
	struct power_supply *psy;
	union power_supply_propval val;
	int ret;

	psy = power_supply_get_by_name(name);
	if (!psy || !psy->get_property)
		return -ENODEV;

	ret = psy->get_property(psy, property, &val);
	if (!ret)
		*value = val.intval;
	return ret;
}

static int stm32l011_get_board_temperature(int *temperature)
{
	struct thermal_zone_device *tz;
	unsigned long value;
	int ret;

	tz = thermal_zone_get_zone_by_name("case_therm");
	if (IS_ERR(tz))
		return PTR_ERR(tz);

	ret = thermal_zone_get_temp(tz, &value);
	if (ret)
		return ret;

	/* Qualcomm thermal zones use either degrees C or milli-degrees C. */
	*temperature = value > 1000 ? value / 100 : value * 10;
	return 0;
}

static int stm32l011_read_metrics(struct stm32l011_metrics *metrics)
{
	int ret;

	memset(metrics, 0, sizeof(*metrics));
	metrics->usb_type = stm32l011_get_usb_type();
	if (metrics->usb_type < 0)
		return metrics->usb_type;

	ret = stm32l011_get_property("usb", POWER_SUPPLY_PROP_PRESENT,
				     &metrics->usb_present);
	ret |= stm32l011_get_property("battery", POWER_SUPPLY_PROP_PRESENT,
				      &metrics->battery_present);
	ret |= stm32l011_get_property("battery", POWER_SUPPLY_PROP_CAPACITY,
				      &metrics->capacity);
	ret |= stm32l011_get_property("battery", POWER_SUPPLY_PROP_VOLTAGE_NOW,
				      &metrics->voltage_uv);
	ret |= stm32l011_get_property("battery", POWER_SUPPLY_PROP_CURRENT_NOW,
				      &metrics->current_ua);
	ret |= stm32l011_get_property("battery", POWER_SUPPLY_PROP_TEMP,
				      &metrics->temperature);
	ret |= stm32l011_get_board_temperature(&metrics->board_temperature);
	ret |= stm32l011_get_property("battery", POWER_SUPPLY_PROP_HEALTH,
				      &metrics->health);

	return ret ? -EIO : 0;
}

static int stm32l011_battery_current_scale(int temperature)
{
	if (temperature >= 550 || temperature < 0)
		return 0;
	if (temperature >= 450)
		return 50;
	if (temperature >= 150)
		return 100;
	if (temperature >= 100)
		return 75;
	return 30;
}

static int stm32l011_board_current_limit(int temperature, bool screen_on)
{
	int temperature_c;

	if (!screen_on)
		return temperature <= 360 ? 4500 : 3500;

	temperature_c = temperature / 10;
	if (temperature_c <= 35)
		return 4500;
	if (temperature_c <= 37)
		return 3000;
	if (temperature_c <= 44)
		return 2500;
	return 2000;
}

static bool stm32l011_fbon_derated(bool screen_on,
		unsigned long screen_on_since)
{
	return screen_on && screen_on_since &&
		time_after_eq(jiffies, screen_on_since +
			msecs_to_jiffies(STM32L011_FBON_DERATE_MS));
}

static int stm32l011_select_current(const struct stm32l011_metrics *metrics,
		bool screen_on, bool fbon_derated)
{
	int board_limit;
	int current_ma;
	int scale;

	scale = stm32l011_battery_current_scale(metrics->temperature);
	board_limit = stm32l011_board_current_limit(
			metrics->board_temperature, screen_on);
	current_ma = STM32L011_PRIMARY_CURRENT_MA * scale / 100;
	current_ma = min(current_ma, board_limit);
	if (fbon_derated)
		current_ma = min(current_ma,
			STM32L011_PRIMARY_CURRENT_MA *
			STM32L011_FBON_DCHG_SCALE / 100);

	return current_ma / STM32L011_CURRENT_STEP_MA *
		STM32L011_CURRENT_STEP_MA;
}

static int stm32l011_program_current(struct stm32l011_mcu *mcu,
		int current_ma)
{
	int ret;

	ret = stm32l011_write(mcu, STM32L011_CURRENT_REG,
			      current_ma / STM32L011_CURRENT_STEP_MA);
	if (ret)
		return ret;

	return stm32l011_masked_write(mcu, STM32L011_CONTROL_REG,
				       STM32L011_CONTROL_SET_CURRENT,
				       STM32L011_CONTROL_SET_CURRENT);
}

static int stm32l011_set_pmi_charging(bool enable)
{
	struct power_supply *battery;
	union power_supply_propval val = { .intval = enable };

	battery = power_supply_get_by_name("battery");
	if (!battery || !battery->set_property)
		return -ENODEV;

	return battery->set_property(battery,
			POWER_SUPPLY_PROP_CHARGING_ENABLED, &val);
}

static void stm32l011_set_external_charging(bool enable)
{
	struct power_supply *battery;

	qpnp_smbcharger_set_external_charging(enable);
	battery = power_supply_get_by_name("battery");
	if (battery)
		power_supply_changed(battery);
}

static int stm32l011_get_pmi_charge_type(void)
{
	struct power_supply *battery;
	union power_supply_propval val;
	int ret;

	battery = power_supply_get_by_name("battery");
	if (!battery || !battery->get_property)
		return -ENODEV;

	ret = battery->get_property(battery, POWER_SUPPLY_PROP_CHARGE_TYPE,
				    &val);
	return ret ? ret : val.intval;
}

static void stm32l011_end_probe(struct stm32l011_mcu *mcu)
{
	bool request_exit;
	bool restore_pmi;
	int ret;

	mutex_lock(&mcu->state_lock);
	request_exit = mcu->current_requested;
	restore_pmi = mcu->pmi_charging_suspended;
	mcu->handshake_probe_active = false;
	mcu->current_requested = false;
	mcu->pmi_charging_suspended = false;
	mcu->direct_charge_enabled = false;
	mcu->persistent_mode = false;
	mcu->requested_current_ma = 0;
	mcu->low_current_count = 0;
	mcu->overcurrent_count = 0;
	mcu->voltage_exception_count = 0;
	mcu->current_raise_count = 0;
	mcu->session_start = 0;
	mcu->direct_start = 0;
	mutex_unlock(&mcu->state_lock);
	cancel_delayed_work_sync(&mcu->watchdog_work);
	stm32l011_set_external_charging(false);

	if (request_exit) {
		ret = stm32l011_masked_write(mcu, STM32L011_CONTROL_REG,
					       STM32L011_CONTROL_DCHG_EXIT,
					       STM32L011_CONTROL_DCHG_EXIT);
		if (ret)
			dev_err(mcu->dev, "failed to request direct-charge exit: %d\n",
				ret);
		msleep(100);
	}
	gpio_set_value(mcu->usbsel_gpio, 0);
	if (restore_pmi) {
		ret = stm32l011_set_pmi_charging(true);
		if (ret)
			dev_err(mcu->dev, "failed to restore PMI charging: %d\n", ret);
	}
}

static void stm32l011_restore_usb_work(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct stm32l011_mcu *mcu = container_of(dwork,
			struct stm32l011_mcu, handshake_restore_work);

	mutex_lock(&mcu->operation_lock);
	stm32l011_end_probe(mcu);
	mutex_unlock(&mcu->operation_lock);
	dev_info(mcu->dev, "handshake probe ended; USB restored to AP\n");
}

static void stm32l011_abort_from_watchdog(struct stm32l011_mcu *mcu)
{
	bool restore_pmi;
	bool persistent;

	mutex_lock(&mcu->state_lock);
	restore_pmi = mcu->pmi_charging_suspended;
	persistent = mcu->persistent_mode;
	mcu->handshake_probe_active = false;
	mcu->current_requested = false;
	mcu->pmi_charging_suspended = false;
	mcu->direct_charge_enabled = false;
	mcu->persistent_mode = false;
	mcu->requested_current_ma = 0;
	mcu->low_current_count = 0;
	mcu->overcurrent_count = 0;
	mcu->voltage_exception_count = 0;
	mcu->current_raise_count = 0;
	mcu->direct_start = 0;
	mcu->retry_after = jiffies +
		msecs_to_jiffies(STM32L011_POLICY_RETRY_MS);
	mutex_unlock(&mcu->state_lock);
	stm32l011_set_external_charging(false);

	stm32l011_masked_write(mcu, STM32L011_CONTROL_REG,
			       STM32L011_CONTROL_DCHG_EXIT,
			       STM32L011_CONTROL_DCHG_EXIT);
	gpio_set_value(mcu->usbsel_gpio, 0);
	if (restore_pmi)
		stm32l011_set_pmi_charging(true);
	if (persistent) {
		gpio_set_value(mcu->shift_en_gpio, 0);
		gpio_set_value(mcu->power_gpio, 0);
		schedule_delayed_work(&mcu->policy_work, 0);
	}
}

static void stm32l011_watchdog_work(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct stm32l011_mcu *mcu = container_of(dwork,
			struct stm32l011_mcu, watchdog_work);
	bool active;
	bool request_current;
	int requested_current_ma;
	int charge_type;
	int ret;

	mutex_lock(&mcu->state_lock);
	active = mcu->handshake_probe_active &&
		 !!(mcu->event_latch[0] & STM32L011_EVENT_PMI_SUSPEND);
	request_current = active && !mcu->current_requested;
	requested_current_ma = mcu->requested_current_ma;
	if (request_current)
		mcu->current_requested = true;
	mutex_unlock(&mcu->state_lock);
	if (!active)
		return;
	if (request_current) {
		ret = stm32l011_program_current(mcu, requested_current_ma);
		if (ret)
			goto current_error;
		ret = stm32l011_set_pmi_charging(false);
		if (ret)
			goto current_error;
		mutex_lock(&mcu->state_lock);
		mcu->pmi_charging_suspended = true;
		mutex_unlock(&mcu->state_lock);

		msleep(1000);
		charge_type = stm32l011_get_pmi_charge_type();
		if (charge_type < 0) {
			ret = charge_type;
			goto current_error;
		}
		if (charge_type != POWER_SUPPLY_CHARGE_TYPE_NONE) {
			dev_err(mcu->dev, "PMI charge type did not become NONE: %d\n",
				charge_type);
			ret = -EBUSY;
			goto current_error;
		}
		ret = stm32l011_masked_write(mcu, STM32L011_CONTROL_REG,
					       STM32L011_CONTROL_CHARGE_ENABLE,
					       STM32L011_CONTROL_CHARGE_ENABLE);
		if (ret)
			goto current_error;
		mutex_lock(&mcu->state_lock);
		mcu->direct_charge_enabled = true;
		mcu->direct_start = jiffies;
		mutex_unlock(&mcu->state_lock);
		stm32l011_set_external_charging(true);
		dev_info(mcu->dev, "requested %d mA direct-charge current\n",
			 requested_current_ma);
		dev_info(mcu->dev, "PMI stopped; direct-charge path enabled\n");
	}

	ret = stm32l011_write(mcu, STM32L011_WATCHDOG_REG, 1);
	if (ret) {
		dev_err(mcu->dev, "failed to kick MCU watchdog: %d\n", ret);
		mutex_lock(&mcu->state_lock);
		mcu->policy_reason = STM32L011_REASON_IO_ERROR;
		mutex_unlock(&mcu->state_lock);
		stm32l011_abort_from_watchdog(mcu);
		return;
	}

	dev_info(mcu->dev, "MCU watchdog kicked\n");
	schedule_delayed_work(&mcu->watchdog_work,
			      msecs_to_jiffies(STM32L011_WATCHDOG_INTERVAL_MS));
	return;

current_error:
	dev_err(mcu->dev, "failed to request direct-charge current: %d\n", ret);
	mutex_lock(&mcu->state_lock);
	mcu->policy_reason = STM32L011_REASON_IO_ERROR;
	mutex_unlock(&mcu->state_lock);
	stm32l011_abort_from_watchdog(mcu);
}

static int stm32l011_start_handshake(struct stm32l011_mcu *mcu,
		bool bounded, int current_ma)
{
	u8 status[STM32L011_IRQ_REG_COUNT];
	bool initialized = false;
	int retry;
	int ret;
	int usb_type;

	usb_type = stm32l011_get_usb_type();
	if (usb_type != POWER_SUPPLY_TYPE_USB_DCP) {
		dev_warn(mcu->dev, "refusing handshake for USB type %d\n",
			 usb_type);
		return -EPERM;
	}

	mutex_lock(&mcu->state_lock);
	memset(mcu->event_latch, 0, sizeof(mcu->event_latch));
	mcu->handshake_probe_active = false;
	mcu->current_requested = false;
	mcu->pmi_charging_suspended = false;
	mcu->direct_charge_enabled = false;
	mcu->persistent_mode = !bounded;
	mcu->requested_current_ma = current_ma;
	mcu->low_current_count = 0;
	mcu->overcurrent_count = 0;
	mcu->voltage_exception_count = 0;
	mcu->current_raise_count = 0;
	memset(&mcu->ntc, 0, sizeof(mcu->ntc));
	mcu->session_start = jiffies;
	mutex_unlock(&mcu->state_lock);

	/* Match stock unplug/plug handling so a failed handshake is not stale. */
	gpio_set_value(mcu->usbsel_gpio, 0);
	gpio_set_value(mcu->shift_en_gpio, 0);
	gpio_set_value(mcu->power_gpio, 0);
	msleep(100);
	gpio_set_value(mcu->power_gpio, 1);
	msleep(10);
	gpio_set_value(mcu->shift_en_gpio, 1);

	for (retry = 0; retry < STM32L011_INIT_RETRIES; retry++) {
		ret = stm32l011_read_irq_status(mcu, status);
		if (ret)
			goto fail;
		stm32l011_latch_events(mcu, status);
		mutex_lock(&mcu->state_lock);
		initialized = !!(mcu->event_latch[0] &
				 STM32L011_EVENT_INIT_DONE);
		mutex_unlock(&mcu->state_lock);
		if (initialized)
			break;
		msleep(STM32L011_INIT_RETRY_MS);
	}
	if (!initialized) {
		dev_err(mcu->dev, "MCU did not report INIT_DONE after reset\n");
		ret = -ETIMEDOUT;
		goto fail;
	}

	usb_type = stm32l011_get_usb_type();
	if (usb_type != POWER_SUPPLY_TYPE_USB_DCP) {
		dev_warn(mcu->dev, "USB type changed during MCU reset: %d\n",
			 usb_type);
		ret = -EAGAIN;
		goto fail;
	}

	mutex_lock(&mcu->state_lock);
	mcu->handshake_probe_active = true;
	gpio_set_value(mcu->usbsel_gpio, 1);
	mutex_unlock(&mcu->state_lock);
	if (bounded)
		schedule_delayed_work(&mcu->handshake_restore_work,
			msecs_to_jiffies(STM32L011_HANDSHAKE_TIMEOUT_MS));
	dev_info(mcu->dev, "%s handshake started at %d mA\n",
		 bounded ? "bounded" : "persistent", current_ma);
	return 0;

fail:
	mutex_lock(&mcu->state_lock);
	mcu->handshake_probe_active = false;
	mcu->current_requested = false;
	mcu->pmi_charging_suspended = false;
	mcu->direct_charge_enabled = false;
	mcu->persistent_mode = false;
	mcu->requested_current_ma = 0;
	mcu->low_current_count = 0;
	mcu->overcurrent_count = 0;
	mcu->voltage_exception_count = 0;
	mcu->current_raise_count = 0;
	memset(&mcu->ntc, 0, sizeof(mcu->ntc));
	mcu->session_start = 0;
	mcu->direct_start = 0;
	mutex_unlock(&mcu->state_lock);
	gpio_set_value(mcu->usbsel_gpio, 0);
	gpio_set_value(mcu->shift_en_gpio, 0);
	gpio_set_value(mcu->power_gpio, 0);
	return ret;
}

static ssize_t handshake_probe_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct stm32l011_mcu *mcu = dev_get_drvdata(dev);
	bool active;

	mutex_lock(&mcu->state_lock);
	active = mcu->handshake_probe_active;
	mutex_unlock(&mcu->state_lock);

	return scnprintf(buf, PAGE_SIZE, "%d\n", active);
}

static ssize_t handshake_probe_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct stm32l011_mcu *mcu = dev_get_drvdata(dev);
	int enable;
	int ret;

	if (kstrtoint(buf, 0, &enable))
		return -EINVAL;
	if (enable != 0 && enable != 1)
		return -EINVAL;

	mutex_lock(&mcu->operation_lock);
	cancel_delayed_work_sync(&mcu->handshake_restore_work);
	stm32l011_end_probe(mcu);
	if (!enable) {
		mutex_unlock(&mcu->operation_lock);
		return count;
	}
	ret = stm32l011_start_handshake(mcu, true,
					STM32L011_PROBE_CURRENT_MA);
	mutex_unlock(&mcu->operation_lock);
	if (ret)
		return ret;
	return count;
}

static ssize_t handshake_result_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct stm32l011_mcu *mcu = dev_get_drvdata(dev);
	u8 events[STM32L011_IRQ_REG_COUNT];
	bool pmi_stopped;
	bool direct_enabled;

	mutex_lock(&mcu->state_lock);
	memcpy(events, mcu->event_latch, sizeof(events));
	pmi_stopped = mcu->pmi_charging_suspended;
	direct_enabled = mcu->direct_charge_enabled;
	mutex_unlock(&mcu->state_lock);

	return scnprintf(buf, PAGE_SIZE,
			 "events=%02x %02x %02x %02x init=%d success=%d failed=%d vbat_good=%d pmi_suspend=%d pmi_stopped=%d direct_enabled=%d\n",
			 events[0], events[1], events[2], events[3],
			 !!(events[0] & STM32L011_EVENT_INIT_DONE),
			 !!(events[0] & STM32L011_EVENT_HANDSHAKE_OK),
			 !!(events[0] & STM32L011_EVENT_HANDSHAKE_FAIL),
			 !!(events[0] & STM32L011_EVENT_VBAT_GOOD),
			 !!(events[0] & STM32L011_EVENT_PMI_SUSPEND),
			 pmi_stopped, direct_enabled);
}

static enum stm32l011_policy_reason stm32l011_entry_reason(
		const struct stm32l011_metrics *metrics)
{
	if (!metrics->usb_present ||
	    metrics->usb_type != POWER_SUPPLY_TYPE_USB_DCP)
		return STM32L011_REASON_USB;
	if (!metrics->battery_present ||
	    metrics->health != POWER_SUPPLY_HEALTH_GOOD)
		return STM32L011_REASON_HEALTH;
	if (metrics->temperature < STM32L011_ENTRY_TEMP_MIN ||
	    metrics->temperature > STM32L011_ENTRY_TEMP_MAX)
		return STM32L011_REASON_TEMPERATURE;
	if (metrics->board_temperature > STM32L011_ENTRY_BOARD_TEMP_MAX)
		return STM32L011_REASON_TEMPERATURE;
	if (metrics->voltage_uv > STM32L011_ENTRY_VOLTAGE_UV)
		return STM32L011_REASON_VOLTAGE;
	if (metrics->capacity < STM32L011_ENTRY_SOC_MIN ||
	    metrics->capacity >= STM32L011_ENTRY_SOC_MAX)
		return STM32L011_REASON_SOC;
	return STM32L011_REASON_ACTIVE;
}

static enum stm32l011_policy_reason stm32l011_runtime_reason(
		const struct stm32l011_metrics *metrics, const u8 *events,
		unsigned long session_start)
{
	if (!metrics->usb_present ||
	    metrics->usb_type != POWER_SUPPLY_TYPE_USB_DCP)
		return STM32L011_REASON_USB;
	if (!metrics->battery_present ||
	    metrics->health != POWER_SUPPLY_HEALTH_GOOD)
		return STM32L011_REASON_HEALTH;
	if (metrics->temperature < STM32L011_EXIT_TEMP_MIN ||
	    metrics->temperature > STM32L011_EXIT_TEMP_MAX)
		return STM32L011_REASON_TEMPERATURE;
	if (metrics->board_temperature > STM32L011_EXIT_BOARD_TEMP_MAX)
		return STM32L011_REASON_TEMPERATURE;
	if (metrics->voltage_uv >= STM32L011_HARD_VOLTAGE_UV)
		return STM32L011_REASON_VOLTAGE;
	if (metrics->capacity >= STM32L011_EXIT_SOC_MAX)
		return STM32L011_REASON_SOC;
	if (events[0] & STM32L011_EVENT_HANDSHAKE_FAIL)
		return STM32L011_REASON_MCU_ERROR;
	if (events[1] & (STM32L011_EVENT_DCHG_EXIT |
			 STM32L011_EVENT_HIGH_VBAT))
		return STM32L011_REASON_MCU_EXIT;
	if (events[2] || events[3])
		return STM32L011_REASON_MCU_ERROR;
	if (time_after(jiffies, session_start +
		msecs_to_jiffies(STM32L011_POLICY_MAX_SESSION_MS)))
		return STM32L011_REASON_SESSION_TIMEOUT;
	return STM32L011_REASON_ACTIVE;
}

static enum stm32l011_policy_reason stm32l011_ntc_reason(
		const struct stm32l011_ntc_readings *ntc,
		unsigned long direct_start)
{
	const unsigned long required = BIT(STM32L011_NTC_PCB_CONN) |
		BIT(STM32L011_NTC_BAT_CONN);

	if ((ntc->valid & required) != required) {
		if (direct_start && time_after_eq(jiffies, direct_start +
			msecs_to_jiffies(STM32L011_NTC_VALID_GRACE_MS)))
			return STM32L011_REASON_MCU_ERROR;
		return STM32L011_REASON_ACTIVE;
	}
	if ((test_bit(STM32L011_NTC_USB_CONN, &ntc->valid) &&
	     ntc->temperature[STM32L011_NTC_USB_CONN] >
		STM32L011_USB_CONN_TEMP_MAX) ||
	    (test_bit(STM32L011_NTC_BAT_BOARD, &ntc->valid) &&
	     ntc->temperature[STM32L011_NTC_BAT_BOARD] >
		STM32L011_BAT_BOARD_TEMP_MAX) ||
	    ntc->temperature[STM32L011_NTC_PCB_CONN] >
		STM32L011_PCB_CONN_TEMP_MAX ||
	    ntc->temperature[STM32L011_NTC_BAT_CONN] >
		STM32L011_BAT_CONN_TEMP_MAX)
		return STM32L011_REASON_TEMPERATURE;

	return STM32L011_REASON_ACTIVE;
}

static void stm32l011_policy_stop(struct stm32l011_mcu *mcu,
		enum stm32l011_policy_reason reason)
{
	mutex_lock(&mcu->state_lock);
	mcu->policy_reason = reason;
	mcu->retry_after = jiffies +
		msecs_to_jiffies(STM32L011_POLICY_RETRY_MS);
	mutex_unlock(&mcu->state_lock);
	dev_warn(mcu->dev, "persistent direct charge stopped: %s\n",
		 stm32l011_reason_name(reason));
	stm32l011_end_probe(mcu);
	gpio_set_value(mcu->shift_en_gpio, 0);
	gpio_set_value(mcu->power_gpio, 0);
}

static void stm32l011_policy_work(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct stm32l011_mcu *mcu = container_of(dwork,
			struct stm32l011_mcu, policy_work);
	struct stm32l011_metrics metrics;
	struct stm32l011_ntc_readings ntc;
	enum stm32l011_policy_reason reason;
	u8 events[STM32L011_IRQ_REG_COUNT];
	bool active;
	bool adjust_current;
	bool direct_enabled;
	bool enabled;
	bool fbon_derated;
	bool persistent;
	bool screen_on;
	int current_ma;
	int requested_current_ma;
	int ret;
	unsigned long delay = msecs_to_jiffies(STM32L011_POLICY_IDLE_MS);
	unsigned long direct_start;
	unsigned long retry_after;
	unsigned long screen_on_since;
	unsigned long session_start;

	mutex_lock(&mcu->operation_lock);
	mutex_lock(&mcu->state_lock);
	enabled = mcu->policy_enabled;
	active = mcu->handshake_probe_active;
	persistent = mcu->persistent_mode;
	screen_on = mcu->screen_on;
	direct_enabled = mcu->direct_charge_enabled;
	requested_current_ma = mcu->requested_current_ma;
	direct_start = mcu->direct_start;
	retry_after = mcu->retry_after;
	screen_on_since = mcu->screen_on_since;
	session_start = mcu->session_start;
	memcpy(events, mcu->event_latch, sizeof(events));
	mutex_unlock(&mcu->state_lock);

	if (!enabled) {
		if (active && persistent)
			stm32l011_end_probe(mcu);
		if (!active || persistent) {
			gpio_set_value(mcu->usbsel_gpio, 0);
			gpio_set_value(mcu->shift_en_gpio, 0);
			gpio_set_value(mcu->power_gpio, 0);
		}
		mutex_lock(&mcu->state_lock);
		mcu->policy_reason = STM32L011_REASON_DISABLED;
		mutex_unlock(&mcu->state_lock);
		goto out_unlock;
	}

	ret = stm32l011_read_metrics(&metrics);
	if (ret) {
		if (active && persistent)
			stm32l011_policy_stop(mcu, STM32L011_REASON_IO_ERROR);
		else {
			mutex_lock(&mcu->state_lock);
			mcu->policy_reason = STM32L011_REASON_IO_ERROR;
			mutex_unlock(&mcu->state_lock);
		}
		goto out_reschedule;
	}

	if (active && !persistent)
		goto out_reschedule;
	fbon_derated = stm32l011_fbon_derated(screen_on, screen_on_since);

	if (active) {
		reason = stm32l011_runtime_reason(&metrics, events,
						 session_start);
		ret = stm32l011_read_ntc(mcu, &ntc);
		if (ret) {
			reason = STM32L011_REASON_IO_ERROR;
		} else {
			mutex_lock(&mcu->state_lock);
			mcu->ntc = ntc;
			mutex_unlock(&mcu->state_lock);
			if (reason == STM32L011_REASON_ACTIVE && direct_enabled)
				reason = stm32l011_ntc_reason(&ntc, direct_start);
		}
		if (reason == STM32L011_REASON_ACTIVE && !direct_enabled &&
		    time_after(jiffies, session_start +
			msecs_to_jiffies(STM32L011_POLICY_HANDSHAKE_MS)))
			reason = STM32L011_REASON_HANDSHAKE_TIMEOUT;

		if (reason == STM32L011_REASON_ACTIVE && direct_enabled) {
			current_ma = stm32l011_select_current(&metrics, screen_on,
							fbon_derated);
			if (current_ma <= 0)
				reason = STM32L011_REASON_TEMPERATURE;
			if (current_ma != requested_current_ma) {
				adjust_current = current_ma < requested_current_ma;

				mutex_lock(&mcu->state_lock);
				if (current_ma > requested_current_ma) {
					mcu->current_raise_count++;
					adjust_current = mcu->current_raise_count >=
						STM32L011_CURRENT_RAISE_LIMIT;
				} else {
					mcu->current_raise_count = 0;
				}
				mutex_unlock(&mcu->state_lock);

				if (reason == STM32L011_REASON_ACTIVE &&
				    adjust_current) {
					ret = stm32l011_program_current(mcu, current_ma);
					if (ret)
						reason = STM32L011_REASON_IO_ERROR;
					else {
						mutex_lock(&mcu->state_lock);
						mcu->requested_current_ma = current_ma;
						mcu->current_raise_count = 0;
						mutex_unlock(&mcu->state_lock);
						dev_info(mcu->dev,
							 "direct-charge current adjusted to %d mA (%s%s)\n",
							 current_ma,
							 screen_on ? "screen-on" : "screen-off",
							 fbon_derated ? ", fbon-derated" : "");
					}
				}
			} else {
				mutex_lock(&mcu->state_lock);
				mcu->current_raise_count = 0;
				mutex_unlock(&mcu->state_lock);
			}

			if (time_after(jiffies, direct_start +
				msecs_to_jiffies(STM32L011_CURRENT_GRACE_MS))) {
				mutex_lock(&mcu->state_lock);
				if (metrics.voltage_uv >= STM32L011_STOCK_VOLTAGE_UV)
					mcu->voltage_exception_count++;
				else
					mcu->voltage_exception_count = 0;
				if (mcu->voltage_exception_count >=
				    STM32L011_EXCEPTION_LIMIT)
					reason = STM32L011_REASON_VOLTAGE;

				if (metrics.current_ua >
				    STM32L011_DIRECT_CURRENT_MAX_UA)
					mcu->overcurrent_count++;
				else
					mcu->overcurrent_count = 0;
				if (mcu->overcurrent_count >=
				    STM32L011_EXCEPTION_LIMIT)
					reason = STM32L011_REASON_OVERCURRENT;

				if (metrics.current_ua <
				    STM32L011_DIRECT_CURRENT_MIN_UA)
					mcu->low_current_count++;
				else
					mcu->low_current_count = 0;
				if (mcu->low_current_count >=
				    STM32L011_LOW_CURRENT_LIMIT)
					reason = STM32L011_REASON_LOW_CURRENT;
				mutex_unlock(&mcu->state_lock);
			}
		}

		if (reason != STM32L011_REASON_ACTIVE) {
			stm32l011_policy_stop(mcu, reason);
			delay = msecs_to_jiffies(STM32L011_POLICY_IDLE_MS);
		} else {
			mutex_lock(&mcu->state_lock);
			mcu->policy_reason = STM32L011_REASON_ACTIVE;
			mutex_unlock(&mcu->state_lock);
			delay = msecs_to_jiffies(STM32L011_POLICY_INTERVAL_MS);
		}
		goto out_reschedule;
	}

	if (time_before(jiffies, retry_after))
		goto out_reschedule;

	reason = stm32l011_entry_reason(&metrics);
	if (reason != STM32L011_REASON_ACTIVE) {
		mutex_lock(&mcu->state_lock);
		mcu->policy_reason = reason;
		mutex_unlock(&mcu->state_lock);
		goto out_reschedule;
	}

	current_ma = stm32l011_select_current(&metrics, screen_on,
						fbon_derated);
	if (current_ma <= 0) {
		mutex_lock(&mcu->state_lock);
		mcu->policy_reason = STM32L011_REASON_TEMPERATURE;
		mutex_unlock(&mcu->state_lock);
		goto out_reschedule;
	}
	/*
	 * The PD1619 MCU only accepts the direct-charge handshake at the
	 * baseline current.  Raise to the temperature-selected target after
	 * the direct path is established and the PMI charger is suspended.
	 */
	ret = stm32l011_start_handshake(mcu, false,
					STM32L011_HANDSHAKE_CURRENT_MA);
	if (ret) {
		mutex_lock(&mcu->state_lock);
		mcu->policy_reason = ret == -EPERM ? STM32L011_REASON_USB :
			STM32L011_REASON_IO_ERROR;
		mcu->retry_after = jiffies +
			msecs_to_jiffies(STM32L011_POLICY_RETRY_MS);
		mutex_unlock(&mcu->state_lock);
	} else {
		mutex_lock(&mcu->state_lock);
		mcu->policy_reason = STM32L011_REASON_ACTIVE;
		mutex_unlock(&mcu->state_lock);
		delay = msecs_to_jiffies(STM32L011_POLICY_INTERVAL_MS);
	}

out_reschedule:
	schedule_delayed_work(&mcu->policy_work, delay);
out_unlock:
	mutex_unlock(&mcu->operation_lock);
}

static ssize_t fast_charge_enable_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct stm32l011_mcu *mcu = dev_get_drvdata(dev);
	bool enabled;

	mutex_lock(&mcu->state_lock);
	enabled = mcu->policy_enabled;
	mutex_unlock(&mcu->state_lock);
	return scnprintf(buf, PAGE_SIZE, "%d\n", enabled);
}

static ssize_t fast_charge_enable_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct stm32l011_mcu *mcu = dev_get_drvdata(dev);
	bool active;
	bool persistent;
	int enable;

	if (kstrtoint(buf, 0, &enable) || (enable != 0 && enable != 1))
		return -EINVAL;

	cancel_delayed_work_sync(&mcu->policy_work);
	mutex_lock(&mcu->operation_lock);
	mutex_lock(&mcu->state_lock);
	mcu->policy_enabled = enable;
	active = mcu->handshake_probe_active;
	persistent = mcu->persistent_mode;
	mcu->policy_reason = enable ? STM32L011_REASON_IDLE :
		STM32L011_REASON_DISABLED;
	mutex_unlock(&mcu->state_lock);
	if (!enable && active && persistent)
		stm32l011_end_probe(mcu);
	if (!enable && (!active || persistent)) {
		gpio_set_value(mcu->usbsel_gpio, 0);
		gpio_set_value(mcu->shift_en_gpio, 0);
		gpio_set_value(mcu->power_gpio, 0);
	}
	mutex_unlock(&mcu->operation_lock);

	if (enable)
		schedule_delayed_work(&mcu->policy_work, 0);
	return count;
}

static ssize_t fast_charge_status_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct stm32l011_mcu *mcu = dev_get_drvdata(dev);
	struct stm32l011_metrics metrics;
	struct stm32l011_ntc_readings ntc;
	enum stm32l011_policy_reason reason;
	bool active;
	bool direct;
	bool enabled;
	bool fbon_derated;
	bool pmi_stopped;
	bool screen_on;
	int current_ma;
	int overcurrent_count;
	int voltage_exception_count;
	int ret;
	unsigned long fbon_elapsed_ms;
	unsigned long screen_on_since;

	ret = stm32l011_read_metrics(&metrics);
	mutex_lock(&mcu->state_lock);
	enabled = mcu->policy_enabled;
	active = mcu->handshake_probe_active && mcu->persistent_mode;
	direct = mcu->direct_charge_enabled;
	pmi_stopped = mcu->pmi_charging_suspended;
	current_ma = mcu->requested_current_ma;
	overcurrent_count = mcu->overcurrent_count;
	voltage_exception_count = mcu->voltage_exception_count;
	screen_on = mcu->screen_on;
	screen_on_since = mcu->screen_on_since;
	ntc = mcu->ntc;
	reason = mcu->policy_reason;
	mutex_unlock(&mcu->state_lock);
	fbon_derated = stm32l011_fbon_derated(screen_on, screen_on_since);
	fbon_elapsed_ms = screen_on && screen_on_since ?
		jiffies_to_msecs(jiffies - screen_on_since) : 0;

	if (ret)
		return scnprintf(buf, PAGE_SIZE,
			"enabled=%d active=%d direct=%d pmi_stopped=%d current_ma=%d reason=%s metrics_error=%d\n",
			enabled, active, direct, pmi_stopped, current_ma,
			stm32l011_reason_name(reason), ret);

	return scnprintf(buf, PAGE_SIZE,
		"enabled=%d active=%d direct=%d pmi_stopped=%d current_ma=%d reason=%s screen_on=%d fbon_elapsed_ms=%lu fbon_derated=%d usb_type=%d usb_present=%d soc=%d voltage_uv=%d current_ua=%d temp=%d board_temp=%d voltage_count=%d overcurrent_count=%d health=%d ntc_valid=0x%lx pcb_conn_mv=%d pcb_conn_temp=%d bat_conn_mv=%d bat_conn_temp=%d usb_conn_mv=%d usb_conn_temp=%d bat_board_mv=%d bat_board_temp=%d adapter_conn_mv=%d adapter_conn_temp=%d adapter_mv=%d adapter_temp=%d\n",
		enabled, active, direct, pmi_stopped, current_ma,
		stm32l011_reason_name(reason), screen_on, fbon_elapsed_ms,
		fbon_derated, metrics.usb_type,
		metrics.usb_present, metrics.capacity, metrics.voltage_uv,
		metrics.current_ua, metrics.temperature,
		metrics.board_temperature, voltage_exception_count,
		overcurrent_count, metrics.health, ntc.valid,
		ntc.voltage_mv[STM32L011_NTC_PCB_CONN],
		ntc.temperature[STM32L011_NTC_PCB_CONN],
		ntc.voltage_mv[STM32L011_NTC_BAT_CONN],
		ntc.temperature[STM32L011_NTC_BAT_CONN],
		ntc.voltage_mv[STM32L011_NTC_USB_CONN],
		ntc.temperature[STM32L011_NTC_USB_CONN],
		ntc.voltage_mv[STM32L011_NTC_BAT_BOARD],
		ntc.temperature[STM32L011_NTC_BAT_BOARD],
		ntc.voltage_mv[STM32L011_NTC_ADAPTER_CONN],
		ntc.temperature[STM32L011_NTC_ADAPTER_CONN],
		ntc.voltage_mv[STM32L011_NTC_ADAPTER],
		ntc.temperature[STM32L011_NTC_ADAPTER]);
}

static int stm32l011_fb_notifier(struct notifier_block *nb,
		unsigned long event, void *data)
{
	struct stm32l011_mcu *mcu = container_of(nb, struct stm32l011_mcu,
						 fb_nb);
	struct fb_event *fb_event = data;
	bool changed;
	bool screen_on;
	int *blank;

	if (event != FB_EVENT_BLANK || !fb_event || !fb_event->data)
		return NOTIFY_OK;

	blank = fb_event->data;
	screen_on = *blank == FB_BLANK_UNBLANK;
	mutex_lock(&mcu->state_lock);
	changed = mcu->screen_on != screen_on;
	mcu->screen_on = screen_on;
	if (changed)
		mcu->screen_on_since = screen_on ? jiffies : 0;
	mutex_unlock(&mcu->state_lock);

	if (changed)
		schedule_delayed_work(&mcu->policy_work, 0);
	return NOTIFY_OK;
}

static int stm32l011_power_supply_notifier(struct notifier_block *nb,
		unsigned long event, void *data)
{
	struct stm32l011_mcu *mcu = container_of(nb, struct stm32l011_mcu,
						 power_supply_nb);
	struct power_supply *psy = data;

	if (event != PSY_EVENT_PROP_CHANGED || !psy || !psy->name)
		return NOTIFY_OK;
	if (!strcmp(psy->name, "usb") ||
	    (!strcmp(psy->name, "battery") && ACCESS_ONCE(mcu->policy_enabled)))
		schedule_delayed_work(&mcu->policy_work, 0);
	return NOTIFY_OK;
}

static DEVICE_ATTR(firmware_version, S_IRUGO, firmware_version_show, NULL);
static DEVICE_ATTR(irq_status, S_IRUGO, irq_status_show, NULL);
static DEVICE_ATTR(control, S_IRUGO, control_show, NULL);
static DEVICE_ATTR(gpio_state, S_IRUGO, gpio_state_show, NULL);
static DEVICE_ATTR(registers, S_IRUGO, registers_show, NULL);
static DEVICE_ATTR(handshake_probe, S_IRUGO | S_IWUSR,
		   handshake_probe_show, handshake_probe_store);
static DEVICE_ATTR(handshake_result, S_IRUGO, handshake_result_show, NULL);
static DEVICE_ATTR(fast_charge_enable, S_IRUGO | S_IWUSR,
		fast_charge_enable_show, fast_charge_enable_store);
static DEVICE_ATTR(fast_charge_status, S_IRUGO,
		fast_charge_status_show, NULL);

static struct attribute *stm32l011_attrs[] = {
	&dev_attr_firmware_version.attr,
	&dev_attr_irq_status.attr,
	&dev_attr_control.attr,
	&dev_attr_gpio_state.attr,
	&dev_attr_registers.attr,
	&dev_attr_handshake_probe.attr,
	&dev_attr_handshake_result.attr,
	&dev_attr_fast_charge_enable.attr,
	&dev_attr_fast_charge_status.attr,
	NULL,
};

static const struct attribute_group stm32l011_attr_group = {
	.attrs = stm32l011_attrs,
};

static irqreturn_t stm32l011_irq_thread(int irq, void *data)
{
	struct stm32l011_mcu *mcu = data;
	int ret;

	ret = stm32l011_read_irq_status(mcu, mcu->irq_status);
	if (ret) {
		dev_err(mcu->dev, "failed to read IRQ status: %d\n", ret);
		return IRQ_HANDLED;
	}
	stm32l011_latch_events(mcu, mcu->irq_status);
	if (mcu->irq_status[0] & STM32L011_EVENT_PMI_SUSPEND)
		schedule_delayed_work(&mcu->watchdog_work, 0);
	schedule_delayed_work(&mcu->policy_work, 0);

	dev_info(mcu->dev, "IRQ status: %02x %02x %02x %02x\n",
		 mcu->irq_status[0], mcu->irq_status[1],
		 mcu->irq_status[2], mcu->irq_status[3]);
	sysfs_notify(&mcu->dev->kobj, NULL, "irq_status");
	return IRQ_HANDLED;
}

static int stm32l011_get_gpios(struct stm32l011_mcu *mcu)
{
	struct device_node *np = mcu->dev->of_node;

	mcu->power_gpio = of_get_named_gpio(np, "vivo,power-gpio", 0);
	mcu->int_gpio = of_get_named_gpio(np, "vivo,int-gpio", 0);
	mcu->usbsel_gpio = of_get_named_gpio(np, "vivo,usbsel-gpio", 0);
	mcu->shift_en_gpio = of_get_named_gpio(np, "vivo,shift-en-gpio", 0);

	if (!gpio_is_valid(mcu->power_gpio) ||
	    !gpio_is_valid(mcu->int_gpio) ||
	    !gpio_is_valid(mcu->usbsel_gpio) ||
	    !gpio_is_valid(mcu->shift_en_gpio)) {
		dev_err(mcu->dev, "invalid GPIOs: power=%d int=%d usbsel=%d shift=%d\n",
			mcu->power_gpio, mcu->int_gpio, mcu->usbsel_gpio,
			mcu->shift_en_gpio);
		return -EINVAL;
	}

	return 0;
}

static int stm32l011_probe(struct i2c_client *client,
		const struct i2c_device_id *id)
{
	struct stm32l011_mcu *mcu;
	int ret;
	int version;

	if (!i2c_check_functionality(client->adapter,
				     I2C_FUNC_SMBUS_BYTE_DATA))
		return -EOPNOTSUPP;

	mcu = devm_kzalloc(&client->dev, sizeof(*mcu), GFP_KERNEL);
	if (!mcu)
		return -ENOMEM;

	mcu->dev = &client->dev;
	mcu->client = client;
	mutex_init(&mcu->io_lock);
	mutex_init(&mcu->state_lock);
	mutex_init(&mcu->operation_lock);
	INIT_DELAYED_WORK(&mcu->handshake_restore_work,
			  stm32l011_restore_usb_work);
	INIT_DELAYED_WORK(&mcu->watchdog_work, stm32l011_watchdog_work);
	INIT_DELAYED_WORK(&mcu->policy_work, stm32l011_policy_work);
	mcu->policy_reason = STM32L011_REASON_DISABLED;
	mcu->screen_on = true;
	mcu->screen_on_since = jiffies;
	mcu->power_supply_nb.notifier_call =
		stm32l011_power_supply_notifier;
	mcu->fb_nb.notifier_call = stm32l011_fb_notifier;
	i2c_set_clientdata(client, mcu);

	ret = stm32l011_get_gpios(mcu);
	if (ret)
		return ret;

	ret = devm_gpio_request_one(&client->dev, mcu->usbsel_gpio,
				    GPIOF_OUT_INIT_LOW,
				    "stm32l011_usbsel");
	if (ret)
		return ret;
	ret = devm_gpio_request_one(&client->dev, mcu->shift_en_gpio,
				    GPIOF_OUT_INIT_LOW,
				    "stm32l011_shift_en");
	if (ret)
		return ret;
	ret = devm_gpio_request_one(&client->dev, mcu->power_gpio,
				    GPIOF_OUT_INIT_LOW,
				    "stm32l011_power");
	if (ret)
		return ret;
	ret = devm_gpio_request_one(&client->dev, mcu->int_gpio, GPIOF_IN,
				    "stm32l011_interrupt");
	if (ret)
		return ret;

	msleep(100);
	gpio_set_value(mcu->power_gpio, 1);
	msleep(10);
	gpio_set_value(mcu->shift_en_gpio, 1);
	msleep(100);

	version = stm32l011_read(mcu, STM32L011_VERSION_END);
	if (version < 0) {
		dev_err(mcu->dev, "MCU did not respond: %d\n", version);
		return version;
	}

	ret = sysfs_create_group(&client->dev.kobj, &stm32l011_attr_group);
	if (ret)
		return ret;

	mcu->irq = gpio_to_irq(mcu->int_gpio);
	if (mcu->irq < 0) {
		ret = mcu->irq;
		goto remove_sysfs;
	}

	ret = devm_request_threaded_irq(&client->dev, mcu->irq, NULL,
					stm32l011_irq_thread,
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					"stm32l011-mcu", mcu);
	if (ret)
		goto remove_sysfs;

	ret = power_supply_reg_notifier(&mcu->power_supply_nb);
	if (ret)
		goto remove_sysfs;
	ret = fb_register_client(&mcu->fb_nb);
	if (ret)
		goto unregister_power_supply;

	dev_info(mcu->dev,
		 "PD1619 charge MCU detected, version register 0x0f=0x%02x; persistent direct charge disabled\n",
		 version);
	schedule_delayed_work(&mcu->policy_work, 0);
	return 0;

unregister_power_supply:
	power_supply_unreg_notifier(&mcu->power_supply_nb);
remove_sysfs:
	sysfs_remove_group(&client->dev.kobj, &stm32l011_attr_group);
	return ret;
}

static int stm32l011_remove(struct i2c_client *client)
{
	struct stm32l011_mcu *mcu = i2c_get_clientdata(client);

	fb_unregister_client(&mcu->fb_nb);
	power_supply_unreg_notifier(&mcu->power_supply_nb);
	cancel_delayed_work_sync(&mcu->policy_work);
	cancel_delayed_work_sync(&mcu->handshake_restore_work);
	mutex_lock(&mcu->operation_lock);
	stm32l011_end_probe(mcu);
	gpio_set_value(mcu->shift_en_gpio, 0);
	gpio_set_value(mcu->power_gpio, 0);
	mutex_unlock(&mcu->operation_lock);
	sysfs_remove_group(&client->dev.kobj, &stm32l011_attr_group);
	return 0;
}

static const struct of_device_id stm32l011_of_match[] = {
	{ .compatible = "st,stm32l011-mcu" },
	{ }
};
MODULE_DEVICE_TABLE(of, stm32l011_of_match);

static const struct i2c_device_id stm32l011_id[] = {
	{ "stm32l011-mcu", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, stm32l011_id);

static struct i2c_driver stm32l011_driver = {
	.driver = {
		.name = "stm32l011-mcu",
		.owner = THIS_MODULE,
		.of_match_table = stm32l011_of_match,
	},
	.probe = stm32l011_probe,
	.remove = stm32l011_remove,
	.id_table = stm32l011_id,
};

module_i2c_driver(stm32l011_driver);

MODULE_DESCRIPTION("Vivo PD1619 STM32L011 charge MCU diagnostic driver");
MODULE_LICENSE("GPL v2");
