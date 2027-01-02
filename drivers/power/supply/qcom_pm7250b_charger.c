// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PM7250B (SMB5) charger: minimal charge control.
 *
 * Exposes the state of the SMB5 charger block and lets userspace stop and
 * resume battery charging through the charge_behaviour property
 * ("auto" / "inhibit-charge"), so a USB powered device can run in bypass
 * mode. The only register this driver ever writes is the charge enable
 * command bit. No current, voltage or input suspend register is touched.
 *
 * If the device tree names a fuel gauge in "power-supplies", the driver also
 * implements a laptop style charge limit (charge_control_start_threshold and
 * charge_control_end_threshold): the gauge capacity is polled and charging
 * is inhibited once it reaches the end threshold and resumed when it falls
 * to the start threshold. When the gauge cannot be read, charging is left
 * enabled.
 *
 * The PM6150 has the same SMB5 block, but its bootloader leaves the input
 * limit at 500 mA and an input voltage window that rejects a 9 V USB PD
 * contract. On that chip only, the driver sets the input limit to what the
 * source offers (USB PD contract, Type-C current or the detected charger
 * type), selects the voltage window of the PD contract and keeps automatic
 * input current limiting on. The battery current stays at the bootloader's
 * value and a thermal cooling device may only lower it. The hardware
 * temperature protection (JEITA) and the float voltage are left as found.
 */

#include <linux/bits.h>
#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/interrupt.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/string.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

/* Offsets from the charger peripheral base (CHGR_BASE, DT "reg" = 0x1000) */
#define CHGR_STATUS_1			0x06
#define  CHGR_STATUS_MASK		GENMASK(2, 0)
#define  CHGR_INHIBIT			0
#define  CHGR_TRICKLE			1
#define  CHGR_PRE			2
#define  CHGR_FULLON			3
#define  CHGR_TAPER			4
#define  CHGR_TERMINATE			5
#define  CHGR_PAUSE			6
#define  CHGR_DISABLE			7
#define CHGR_STATUS_7			0x0d
#define  BAT_TEMP_HOT_SOFT_BIT		BIT(5)
#define  BAT_TEMP_COLD_SOFT_BIT		BIT(4)
#define  BAT_TEMP_TOO_HOT_BIT		BIT(3)
#define  BAT_TEMP_TOO_COLD_BIT		BIT(2)
#define CHARGING_ENABLE_CMD		0x42
#define  CHARGING_ENABLE_CMD_BIT	BIT(0)
#define CHGR_CFG2			0x51
#define  CHG_EN_SRC_BIT			BIT(7)
#define  CHG_EN_POLARITY_BIT		BIT(6)

#define FAST_CHARGE_CURRENT_CFG		0x61

/* DCDC_BASE = CHGR_BASE + 0x100 */
#define AICL_ICL_STATUS			0x108
#define  AICL_ICL_STEP_UA		50000
#define POWER_PATH_STATUS		0x10b
#define  USE_USBIN_BIT			BIT(4)
#define  VALID_INPUT_POWER_SRC_BIT	BIT(0)
#define DCDC_FSW_SEL			0x150
#define  DCDC_FSW_600KHZ		15
#define  DCDC_FSW_800KHZ		11
#define  DCDC_FSW_1050KHZ		8
#define  DCDC_FSW_1200KHZ		7

/* USBIN_BASE = CHGR_BASE + 0x300 */
#define APSD_STATUS			0x307
#define  APSD_DTC_STATUS_DONE_BIT	BIT(0)
#define APSD_RESULT_STATUS		0x308
#define  QC_3P0_BIT			BIT(6)
#define  QC_2P0_BIT			BIT(5)
#define  FLOAT_CHARGER_BIT		BIT(4)
#define  DCP_CHARGER_BIT		BIT(3)
#define  CDP_CHARGER_BIT		BIT(2)
#define  OCP_CHARGER_BIT		BIT(1)
#define USBIN_INT_RT_STS		0x310
#define  USBIN_PLUGIN_RT_STS_BIT	BIT(4)
#define CMD_ICL_OVERRIDE		0x342
#define  ICL_OVERRIDE_BIT		BIT(0)
#define USBIN_ADAPTER_ALLOW_OVERRIDE	0x344
#define  ALLOW_FORCE_NULL		0
#define  ALLOW_FORCE_5V			BIT(0)
#define  ALLOW_FORCE_9V			BIT(1)
#define  ALLOW_FORCE_12V		BIT(2)
#define  ALLOW_CONTINUOUS		BIT(3)
#define USBIN_LOAD_CFG			0x365
#define  ICL_OVERRIDE_AFTER_APSD_BIT	BIT(4)
#define USBIN_ICL_OPTIONS		0x366
#define  USBIN_MODE_CHG_BIT		BIT(0)
#define USBIN_CURRENT_LIMIT_CFG		0x370
#define USBIN_AICL_OPTIONS_CFG		0x380
#define  USBIN_AICL_PERIODIC_RERUN_BIT	BIT(4)
#define  USBIN_AICL_EN_BIT		BIT(2)
#define USBIN_CONT_AICL_THRESHOLD	0x384

/* FAST_CHARGE_CURRENT_CFG and USBIN_CURRENT_LIMIT_CFG count in 50 mA steps */
#define CURRENT_SCALE_FACTOR		50000

#define ICL_MIN_UA			100000
#define ICL_SDP_UA			500000
#define ICL_FLOAT_UA			1000000
#define ICL_CDP_UA			1500000
#define ICL_DCP_UA			2000000

#define VBUS_5V_UV			5000000
#define VBUS_9V_UV			9000000
#define VBUS_12V_UV			12000000

/* Continuous AICL threshold: 100 mV steps from 4 V, 200 mV steps from 5.6 V */
#define CONT_AICL_HEADROOM_MV		1000
#define CONT_AICL_MIN_MV		4000
#define CONT_AICL_MAX_MV		11800
#define CONT_AICL_RANGE2_MV		5600
#define CONT_AICL_RANGE2_OFFSET		16

#define TCPM_PSY_PREFIX			"tcpm-source-psy-"
#define TCPM_ONLINE_FIXED		1
#define INPUT_SYNC_MS			50
#define APSD_RETRY_MS			1000
#define APSD_MAX_RETRIES		5
#define FCC_MAX_LEVELS			32

#define CHG_LIMIT_POLL_MS		20000
/* How long the charger takes to settle on a state after a plug or a request */
#define CHG_STATUS_SETTLE_MS		1500
#define CHG_LIMIT_AUTO_HYST		5	/* resume this far below the end threshold */

struct pm7250b_chg_data {
	u32 max_icl_ua;		/* 0 = leave the input limit to the charger */
	u32 max_fcc_ua;
	const char *cdev_name;
};

struct pm7250b_chg {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct power_supply *gauge;	/* optional, for the charge limit */
	struct delayed_work limit_work;
	struct mutex lock;	/* protects the fields below and the enable bit */
	bool user_inhibit;	/* userspace asked for inhibit-charge */
	bool limit_hold;	/* charge limit reached */
	u8 start_thr;		/* 0 = end threshold minus CHG_LIMIT_AUTO_HYST */
	u8 end_thr;
	u32 base;
	bool sw_ctrl;		/* charge enable is driven by the command bit */
	int last_status;	/* the status userspace was last told about */

	/* PM6150 only */
	const struct pm7250b_chg_data *data;
	struct notifier_block psy_nb;
	struct delayed_work input_work;
	u32 icl_ua;		/* input limit last written, 0 = none */
	int vbus_uv;		/* PD voltage last applied, 0 = none */
	unsigned int allow;	/* adapter allowance last written */
	unsigned int apsd_retries;
	unsigned int boot_icl, boot_fsw, boot_cont_aicl, boot_load;
	u32 fcc_max_ua;		/* battery current without thermal limit */
	u32 *fcc_levels_ua;
	unsigned int fcc_num_levels;
	unsigned long fcc_state;
};

static int pm7250b_chg_read(struct pm7250b_chg *chg, unsigned int off,
			    unsigned int *val)
{
	return regmap_read(chg->regmap, chg->base + off, val);
}

static int pm7250b_chg_online(struct pm7250b_chg *chg, int *online)
{
	unsigned int stat;
	int ret;

	ret = pm7250b_chg_read(chg, POWER_PATH_STATUS, &stat);
	if (ret)
		return ret;

	*online = (stat & USE_USBIN_BIT) && (stat & VALID_INPUT_POWER_SRC_BIT);
	return 0;
}

static int pm7250b_chg_status(struct pm7250b_chg *chg, int *status)
{
	unsigned int stat;
	int online, ret;

	ret = pm7250b_chg_online(chg, &online);
	if (ret)
		return ret;

	ret = pm7250b_chg_read(chg, CHGR_STATUS_1, &stat);
	if (ret)
		return ret;

	stat = FIELD_GET(CHGR_STATUS_MASK, stat);

	if (!online) {
		*status = (stat == CHGR_TERMINATE || stat == CHGR_INHIBIT) ?
			  POWER_SUPPLY_STATUS_FULL :
			  POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}

	switch (stat) {
	case CHGR_TRICKLE:
	case CHGR_PRE:
	case CHGR_FULLON:
	case CHGR_TAPER:
		*status = POWER_SUPPLY_STATUS_CHARGING;
		break;
	case CHGR_TERMINATE:
	case CHGR_INHIBIT:
		*status = POWER_SUPPLY_STATUS_FULL;
		break;
	case CHGR_PAUSE:
	case CHGR_DISABLE:
		*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	default:
		*status = POWER_SUPPLY_STATUS_UNKNOWN;
		break;
	}

	return 0;
}

static int pm7250b_chg_charge_type(struct pm7250b_chg *chg, int *type)
{
	unsigned int stat;
	int ret;

	ret = pm7250b_chg_read(chg, CHGR_STATUS_1, &stat);
	if (ret)
		return ret;

	switch (FIELD_GET(CHGR_STATUS_MASK, stat)) {
	case CHGR_TRICKLE:
	case CHGR_PRE:
		*type = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	case CHGR_FULLON:
	case CHGR_TAPER:
		*type = POWER_SUPPLY_CHARGE_TYPE_FAST;
		break;
	default:
		*type = POWER_SUPPLY_CHARGE_TYPE_NONE;
		break;
	}

	return 0;
}

static int pm7250b_chg_behaviour(struct pm7250b_chg *chg, int *behaviour)
{
	unsigned int cmd, stat;
	int ret;

	if (!chg->sw_ctrl) {
		/* Pin controlled: the command bit is meaningless, use status */
		ret = pm7250b_chg_read(chg, CHGR_STATUS_1, &stat);
		if (ret)
			return ret;
		*behaviour = FIELD_GET(CHGR_STATUS_MASK, stat) == CHGR_DISABLE ?
			     POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE :
			     POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
		return 0;
	}

	ret = pm7250b_chg_read(chg, CHARGING_ENABLE_CMD, &cmd);
	if (ret)
		return ret;

	*behaviour = (cmd & CHARGING_ENABLE_CMD_BIT) ?
		     POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO :
		     POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
	return 0;
}

static int pm7250b_chg_start_thr(struct pm7250b_chg *chg)
{
	if (chg->start_thr)
		return chg->start_thr;

	return max_t(int, chg->end_thr - CHG_LIMIT_AUTO_HYST, 0);
}

/* Write the enable bit from the user and charge limit state, lock held */
static int pm7250b_chg_apply(struct pm7250b_chg *chg)
{
	bool inhibit = chg->user_inhibit || chg->limit_hold;
	int ret;

	if (!chg->sw_ctrl)
		return -EOPNOTSUPP;

	ret = regmap_update_bits(chg->regmap, chg->base + CHARGING_ENABLE_CMD,
				 CHARGING_ENABLE_CMD_BIT,
				 inhibit ? 0 : CHARGING_ENABLE_CMD_BIT);
	if (!ret)
		dev_dbg(chg->dev, "charging %s\n",
			inhibit ? "inhibited" : "enabled");
	return ret;
}

/* Update the charge limit state from the gauge, lock held */
static void pm7250b_chg_limit_eval(struct pm7250b_chg *chg)
{
	union power_supply_propval cap;
	bool hold = chg->limit_hold;

	if (chg->end_thr >= 100 || !chg->gauge ||
	    power_supply_get_property(chg->gauge, POWER_SUPPLY_PROP_CAPACITY,
				      &cap) ||
	    cap.intval < 0 || cap.intval > 100) {
		/* Limit off or gauge unusable: always allow charging */
		hold = false;
	} else if (cap.intval >= chg->end_thr) {
		hold = true;
	} else if (cap.intval <= pm7250b_chg_start_thr(chg)) {
		hold = false;
	}

	if (hold != chg->limit_hold) {
		chg->limit_hold = hold;
		dev_info(chg->dev, "charge limit %s\n",
			 hold ? "reached, charging stopped" : "released");
		pm7250b_chg_apply(chg);
	}
}

static int pm7250b_chg_write(struct pm7250b_chg *chg, unsigned int off,
			     unsigned int val)
{
	return regmap_write(chg->regmap, chg->base + off, val);
}

/* What the Type-C port manager knows about the attached source */
struct pm7250b_tcpm {
	bool pd;
	bool adjustable;	/* PPS or AVS contract in use */
	int icl_ua;
	int vbus_uv;
};

static bool pm7250b_is_tcpm(struct power_supply *psy)
{
	return !strncmp(psy->desc->name, TCPM_PSY_PREFIX,
			strlen(TCPM_PSY_PREFIX));
}

static int pm7250b_tcpm_get(struct power_supply *psy,
			    enum power_supply_property psp)
{
	union power_supply_propval val;

	if (power_supply_get_property(psy, psp, &val))
		return 0;
	return max(val.intval, 0);
}

static int pm7250b_tcpm_read(struct power_supply *psy, void *data)
{
	struct pm7250b_tcpm *tcpm = data;
	int online, type;

	if (!pm7250b_is_tcpm(psy))
		return 0;

	online = pm7250b_tcpm_get(psy, POWER_SUPPLY_PROP_ONLINE);
	if (!online)
		return 0;

	type = pm7250b_tcpm_get(psy, POWER_SUPPLY_PROP_USB_TYPE);
	tcpm->adjustable = online != TCPM_ONLINE_FIXED;
	tcpm->icl_ua = pm7250b_tcpm_get(psy, POWER_SUPPLY_PROP_CURRENT_NOW);
	tcpm->vbus_uv = pm7250b_tcpm_get(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW);
	/* TCPM reports the type before the first contract is in place */
	tcpm->pd = type >= POWER_SUPPLY_USB_TYPE_PD &&
		   type <= POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS &&
		   tcpm->icl_ua > 0 && tcpm->vbus_uv > 0;
	return 1;
}

/* Input current for the charger type the PMIC detected */
static int pm7250b_apsd_icl(struct pm7250b_chg *chg, u32 *icl_ua)
{
	unsigned int stat, res;
	int ret;

	*icl_ua = ICL_SDP_UA;

	ret = pm7250b_chg_read(chg, APSD_STATUS, &stat);
	if (ret)
		return ret;
	if (!(stat & APSD_DTC_STATUS_DONE_BIT))
		return -EAGAIN;

	ret = pm7250b_chg_read(chg, APSD_RESULT_STATUS, &res);
	if (ret)
		return ret;

	if (res & (DCP_CHARGER_BIT | OCP_CHARGER_BIT | QC_2P0_BIT | QC_3P0_BIT))
		*icl_ua = ICL_DCP_UA;
	else if (res & CDP_CHARGER_BIT)
		*icl_ua = ICL_CDP_UA;
	else if (res & FLOAT_CHARGER_BIT)
		*icl_ua = ICL_FLOAT_UA;

	return 0;
}

static unsigned int pm7250b_cont_aicl(int vbus_uv)
{
	int mv = clamp(vbus_uv / 1000 - CONT_AICL_HEADROOM_MV,
		       CONT_AICL_MIN_MV, CONT_AICL_MAX_MV);

	if (mv >= CONT_AICL_RANGE2_MV)
		return (mv - CONT_AICL_RANGE2_MV) / 200 +
		       CONT_AICL_RANGE2_OFFSET;
	return (mv - CONT_AICL_MIN_MV) / 100;
}

/*
 * Select the input voltage window and switching frequency for a USB PD
 * contract, or hand both back when there is none. Lock held.
 */
static int pm7250b_set_vbus(struct pm7250b_chg *chg, int vbus_uv,
			    bool adjustable)
{
	unsigned int allow, fsw, cont = chg->boot_cont_aicl;
	int ret;

	if (!vbus_uv) {
		allow = ALLOW_FORCE_NULL;
		fsw = chg->boot_fsw;
	} else {
		if (vbus_uv <= VBUS_5V_UV)
			fsw = DCDC_FSW_600KHZ;
		else if (vbus_uv < VBUS_9V_UV)
			fsw = DCDC_FSW_800KHZ;
		else if (vbus_uv < VBUS_12V_UV)
			fsw = DCDC_FSW_1050KHZ;
		else
			fsw = DCDC_FSW_1200KHZ;

		if (!adjustable && vbus_uv == VBUS_5V_UV) {
			allow = ALLOW_FORCE_5V;
		} else if (!adjustable && vbus_uv == VBUS_9V_UV) {
			allow = ALLOW_FORCE_9V;
		} else if (!adjustable && vbus_uv == VBUS_12V_UV) {
			allow = ALLOW_FORCE_12V;
		} else {
			allow = ALLOW_CONTINUOUS;
			cont = pm7250b_cont_aicl(vbus_uv);
		}
	}

	if (vbus_uv == chg->vbus_uv && allow == chg->allow)
		return 0;

	ret = pm7250b_chg_write(chg, DCDC_FSW_SEL, fsw);
	if (!ret)
		ret = pm7250b_chg_write(chg, USBIN_CONT_AICL_THRESHOLD, cont);
	if (!ret)
		ret = pm7250b_chg_write(chg, USBIN_ADAPTER_ALLOW_OVERRIDE, allow);
	if (ret)
		return ret;

	chg->vbus_uv = vbus_uv;
	chg->allow = allow;
	return 0;
}

/* Lock held */
static int pm7250b_set_icl(struct pm7250b_chg *chg, u32 icl_ua)
{
	int ret;

	icl_ua = clamp_t(u32, icl_ua, ICL_MIN_UA, chg->data->max_icl_ua);
	icl_ua = rounddown(icl_ua, CURRENT_SCALE_FACTOR);
	if (icl_ua == chg->icl_ua)
		return 0;

	ret = pm7250b_chg_write(chg, USBIN_CURRENT_LIMIT_CFG,
				icl_ua / CURRENT_SCALE_FACTOR);
	/* Make the written limit hold whatever charger type was detected */
	if (!ret)
		ret = regmap_set_bits(chg->regmap, chg->base + USBIN_LOAD_CFG,
				      ICL_OVERRIDE_AFTER_APSD_BIT);
	if (ret)
		return ret;

	chg->icl_ua = icl_ua;
	return 0;
}

static void pm7250b_input_work(struct work_struct *work)
{
	struct pm7250b_chg *chg = container_of(to_delayed_work(work),
					       struct pm7250b_chg, input_work);
	struct pm7250b_tcpm tcpm = {};
	unsigned int stat, prev_allow;
	bool retry = false, changed;
	u32 icl_ua = ICL_SDP_UA, prev_icl;
	int vbus_uv = 0, ret;

	ret = pm7250b_chg_read(chg, USBIN_INT_RT_STS, &stat);
	if (ret)
		return;

	if (stat & USBIN_PLUGIN_RT_STS_BIT) {
		power_supply_for_each_psy(&tcpm, pm7250b_tcpm_read);

		if (tcpm.pd) {
			icl_ua = tcpm.icl_ua;
			vbus_uv = tcpm.vbus_uv;
		} else {
			ret = pm7250b_apsd_icl(chg, &icl_ua);
			if (ret == -EAGAIN && chg->apsd_retries < APSD_MAX_RETRIES) {
				chg->apsd_retries++;
				retry = true;
			} else if (ret && ret != -EAGAIN) {
				return;
			}
			/* A Type-C source may offer more than its USB type */
			icl_ua = max_t(u32, icl_ua, tcpm.icl_ua);
		}
	} else {
		chg->apsd_retries = 0;
	}

	mutex_lock(&chg->lock);
	prev_icl = chg->icl_ua;
	prev_allow = chg->allow;
	/* Lower the current before moving the window, raise it after */
	if (icl_ua < chg->icl_ua)
		ret = pm7250b_set_icl(chg, icl_ua);
	else
		ret = 0;
	if (!ret)
		ret = pm7250b_set_vbus(chg, vbus_uv, tcpm.adjustable);
	if (!ret)
		ret = pm7250b_set_icl(chg, icl_ua);
	changed = prev_icl != chg->icl_ua || prev_allow != chg->allow;
	icl_ua = chg->icl_ua;
	mutex_unlock(&chg->lock);

	if (ret)
		dev_err_ratelimited(chg->dev, "cannot set input limits: %d\n", ret);

	if (changed) {
		dev_info(chg->dev, "input limit %u mA, PD %d mV\n",
			 icl_ua / 1000, vbus_uv / 1000);
		power_supply_changed(chg->psy);
		mod_delayed_work(system_percpu_wq, &chg->limit_work,
				 msecs_to_jiffies(CHG_STATUS_SETTLE_MS));
	}

	if (retry)
		queue_delayed_work(system_dfl_wq, &chg->input_work,
				   msecs_to_jiffies(APSD_RETRY_MS));
}

static void pm7250b_input_sync(struct pm7250b_chg *chg)
{
	if (chg->data->max_icl_ua)
		mod_delayed_work(system_dfl_wq, &chg->input_work,
				 msecs_to_jiffies(INPUT_SYNC_MS));
}

static int pm7250b_psy_notifier(struct notifier_block *nb,
				unsigned long event, void *ptr)
{
	struct pm7250b_chg *chg = container_of(nb, struct pm7250b_chg, psy_nb);

	if (event == PSY_EVENT_PROP_CHANGED && pm7250b_is_tcpm(ptr))
		pm7250b_input_sync(chg);

	return NOTIFY_OK;
}

static int pm7250b_chg_health(struct pm7250b_chg *chg, int *health)
{
	unsigned int stat;
	int ret;

	ret = pm7250b_chg_read(chg, CHGR_STATUS_7, &stat);
	if (ret)
		return ret;

	if (stat & BAT_TEMP_TOO_HOT_BIT)
		*health = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (stat & BAT_TEMP_TOO_COLD_BIT)
		*health = POWER_SUPPLY_HEALTH_COLD;
	else if (stat & BAT_TEMP_HOT_SOFT_BIT)
		*health = POWER_SUPPLY_HEALTH_WARM;
	else if (stat & BAT_TEMP_COLD_SOFT_BIT)
		*health = POWER_SUPPLY_HEALTH_COOL;
	else
		*health = POWER_SUPPLY_HEALTH_GOOD;
	return 0;
}

/* Lock held */
static int pm7250b_set_fcc(struct pm7250b_chg *chg, unsigned long state)
{
	u32 fcc_ua = chg->fcc_max_ua;

	if (state)
		fcc_ua = min(fcc_ua, chg->fcc_levels_ua[state - 1]);

	return pm7250b_chg_write(chg, FAST_CHARGE_CURRENT_CFG,
				 fcc_ua / CURRENT_SCALE_FACTOR);
}

static int pm7250b_fcc_get_max_state(struct thermal_cooling_device *cdev,
				     unsigned long *state)
{
	struct pm7250b_chg *chg = cdev->devdata;

	*state = chg->fcc_num_levels;
	return 0;
}

static int pm7250b_fcc_get_cur_state(struct thermal_cooling_device *cdev,
				     unsigned long *state)
{
	struct pm7250b_chg *chg = cdev->devdata;

	*state = chg->fcc_state;
	return 0;
}

static int pm7250b_fcc_set_cur_state(struct thermal_cooling_device *cdev,
				     unsigned long state)
{
	struct pm7250b_chg *chg = cdev->devdata;
	int ret;

	if (state > chg->fcc_num_levels)
		return -EINVAL;

	mutex_lock(&chg->lock);
	ret = pm7250b_set_fcc(chg, state);
	if (!ret)
		chg->fcc_state = state;
	mutex_unlock(&chg->lock);

	return ret;
}

static const struct thermal_cooling_device_ops pm7250b_fcc_cooling_ops = {
	.get_max_state = pm7250b_fcc_get_max_state,
	.get_cur_state = pm7250b_fcc_get_cur_state,
	.set_cur_state = pm7250b_fcc_set_cur_state,
};

static int pm7250b_fcc_cooling_init(struct pm7250b_chg *chg)
{
	const char *prop = "qcom,charge-current-limits-microamp";
	struct thermal_cooling_device *cdev;
	struct device *dev = chg->dev;
	int count, i, ret;

	if (!IS_ENABLED(CONFIG_THERMAL_OF) || !device_property_present(dev, prop))
		return 0;

	count = device_property_count_u32(dev, prop);
	if (count <= 0 || count > FCC_MAX_LEVELS)
		return dev_err_probe(dev, count < 0 ? count : -EINVAL,
				     "invalid %s\n", prop);

	chg->fcc_levels_ua = devm_kcalloc(dev, count, sizeof(u32), GFP_KERNEL);
	if (!chg->fcc_levels_ua)
		return -ENOMEM;

	ret = device_property_read_u32_array(dev, prop, chg->fcc_levels_ua, count);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read %s\n", prop);

	for (i = 0; i < count; i++) {
		if (chg->fcc_levels_ua[i] < CURRENT_SCALE_FACTOR ||
		    (i && chg->fcc_levels_ua[i] >= chg->fcc_levels_ua[i - 1]))
			return dev_err_probe(dev, -EINVAL,
					     "%s must be at least 50 mA and descending\n",
					     prop);
	}
	chg->fcc_num_levels = count;

	cdev = devm_thermal_of_cooling_device_register(dev, 0,
						       chg->data->cdev_name, chg,
						       &pm7250b_fcc_cooling_ops);
	if (IS_ERR(cdev))
		return dev_err_probe(dev, PTR_ERR(cdev),
				     "cannot register the cooling device\n");
	return 0;
}

/* Hand the charger back as found, so that a reload starts from the same */
static void pm7250b_pm6150_restore(void *data)
{
	struct pm7250b_chg *chg = data;

	pm7250b_chg_write(chg, USBIN_CURRENT_LIMIT_CFG, chg->boot_icl);
	pm7250b_chg_write(chg, USBIN_LOAD_CFG, chg->boot_load);
	pm7250b_set_vbus(chg, 0, false);
	pm7250b_set_fcc(chg, 0);
}

static void pm7250b_unreg_notifier(void *data)
{
	struct pm7250b_chg *chg = data;

	power_supply_unreg_notifier(&chg->psy_nb);
	/* limit_work is cancelled later and must not queue this again */
	disable_delayed_work_sync(&chg->input_work);
}

static int pm7250b_pm6150_init(struct pm7250b_chg *chg)
{
	struct device *dev = chg->dev;
	unsigned int fcc;
	int ret;

	ret = pm7250b_chg_read(chg, FAST_CHARGE_CURRENT_CFG, &fcc);
	if (!ret)
		ret = pm7250b_chg_read(chg, USBIN_CURRENT_LIMIT_CFG, &chg->boot_icl);
	if (!ret)
		ret = pm7250b_chg_read(chg, USBIN_LOAD_CFG, &chg->boot_load);
	if (!ret)
		ret = pm7250b_chg_read(chg, DCDC_FSW_SEL, &chg->boot_fsw);
	if (!ret)
		ret = pm7250b_chg_read(chg, USBIN_CONT_AICL_THRESHOLD,
				       &chg->boot_cont_aicl);
	if (!ret)
		ret = pm7250b_chg_write(chg, USBIN_ADAPTER_ALLOW_OVERRIDE,
					ALLOW_FORCE_NULL);
	if (!ret)
		ret = regmap_set_bits(chg->regmap,
				      chg->base + USBIN_AICL_OPTIONS_CFG,
				      USBIN_AICL_EN_BIT |
				      USBIN_AICL_PERIODIC_RERUN_BIT);
	if (ret)
		return dev_err_probe(dev, ret, "cannot set up input limiting\n");

	chg->boot_icl = min_t(u32, chg->boot_icl,
			      chg->data->max_icl_ua / CURRENT_SCALE_FACTOR);
	chg->fcc_max_ua = min(fcc * CURRENT_SCALE_FACTOR, chg->data->max_fcc_ua);
	ret = pm7250b_set_fcc(chg, 0);
	if (ret)
		return dev_err_probe(dev, ret, "cannot set the charge current\n");

	dev_info(dev, "charge current %u mA, input limit up to %u mA\n",
		 chg->fcc_max_ua / 1000, chg->data->max_icl_ua / 1000);

	return devm_add_action_or_reset(dev, pm7250b_pm6150_restore, chg);
}

/*
 * The charger changes state on its own (charging, full, paused) with no
 * interrupt this driver takes, and only settles some time after a plug-in
 * or a charge request. Tell userspace when the status it reads has changed.
 */
static void pm7250b_chg_limit_work(struct work_struct *work)
{
	struct pm7250b_chg *chg = container_of(to_delayed_work(work),
					       struct pm7250b_chg, limit_work);
	bool changed = false;
	int status;

	mutex_lock(&chg->lock);
	pm7250b_chg_limit_eval(chg);
	if (!pm7250b_chg_status(chg, &status) && status != chg->last_status) {
		chg->last_status = status;
		changed = true;
	}
	mutex_unlock(&chg->lock);

	if (changed)
		power_supply_changed(chg->psy);

	pm7250b_input_sync(chg);

	schedule_delayed_work(&chg->limit_work,
			      msecs_to_jiffies(CHG_LIMIT_POLL_MS));
}

static irqreturn_t pm7250b_chg_plugin_irq(int irq, void *data)
{
	struct pm7250b_chg *chg = data;

	power_supply_changed(chg->psy);
	pm7250b_input_sync(chg);
	mod_delayed_work(system_percpu_wq, &chg->limit_work,
			 msecs_to_jiffies(CHG_STATUS_SETTLE_MS));
	return IRQ_HANDLED;
}

static int pm7250b_chg_get_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    union power_supply_propval *val)
{
	struct pm7250b_chg *chg = power_supply_get_drvdata(psy);
	unsigned int stat;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		return pm7250b_chg_online(chg, &val->intval);
	case POWER_SUPPLY_PROP_PRESENT:
		ret = pm7250b_chg_read(chg, USBIN_INT_RT_STS, &stat);
		if (ret)
			return ret;
		val->intval = !!(stat & USBIN_PLUGIN_RT_STS_BIT);
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		return pm7250b_chg_status(chg, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		return pm7250b_chg_charge_type(chg, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return pm7250b_chg_behaviour(chg, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = chg->end_thr;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		val->intval = pm7250b_chg_start_thr(chg);
		return 0;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		/* The limit in force, after the input current limit search */
		ret = pm7250b_chg_read(chg, AICL_ICL_STATUS, &stat);
		if (ret)
			return ret;
		val->intval = stat * AICL_ICL_STEP_UA;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		/* The limit asked for, before that search */
		ret = pm7250b_chg_read(chg, USBIN_CURRENT_LIMIT_CFG, &stat);
		if (ret)
			return ret;
		val->intval = stat * CURRENT_SCALE_FACTOR;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = pm7250b_chg_read(chg, FAST_CHARGE_CURRENT_CFG, &stat);
		if (ret)
			return ret;
		val->intval = stat * CURRENT_SCALE_FACTOR;
		return 0;
	case POWER_SUPPLY_PROP_HEALTH:
		return pm7250b_chg_health(chg, &val->intval);
	default:
		return -EINVAL;
	}
}

static int pm7250b_chg_set_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    const union power_supply_propval *val)
{
	struct pm7250b_chg *chg = power_supply_get_drvdata(psy);
	int ret = 0;

	if (!chg->sw_ctrl)
		return -EOPNOTSUPP;

	mutex_lock(&chg->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		switch (val->intval) {
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
			chg->user_inhibit = false;
			break;
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
			chg->user_inhibit = true;
			break;
		default:
			ret = -EINVAL;
		}
		if (!ret) {
			ret = pm7250b_chg_apply(chg);
			if (!ret)
				dev_info(chg->dev, "charging %s by userspace request\n",
					 chg->user_inhibit ? "inhibited" : "enabled");
		}
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (val->intval < 1 || val->intval > 100 ||
		    (chg->start_thr && val->intval <= chg->start_thr)) {
			ret = -EINVAL;
			break;
		}
		chg->end_thr = val->intval;
		pm7250b_chg_limit_eval(chg);
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		if (val->intval < 0 || val->intval >= chg->end_thr) {
			ret = -EINVAL;
			break;
		}
		chg->start_thr = val->intval;
		pm7250b_chg_limit_eval(chg);
		break;
	default:
		ret = -EINVAL;
	}
	mutex_unlock(&chg->lock);

	if (!ret)
		mod_delayed_work(system_percpu_wq, &chg->limit_work,
				 msecs_to_jiffies(CHG_STATUS_SETTLE_MS));

	return ret;
}

static int pm7250b_chg_writeable(struct power_supply *psy,
				 enum power_supply_property psp)
{
	struct pm7250b_chg *chg = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_CURRENT_MAX:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_HEALTH:
		return 0;
	default:
		return chg->sw_ctrl;
	}
}

static const enum power_supply_property pm7250b_chg_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
};

static const struct power_supply_desc pm7250b_chg_desc = {
	.name = "pm7250b-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
	.properties = pm7250b_chg_props,
	.num_properties = ARRAY_SIZE(pm7250b_chg_props),
	.get_property = pm7250b_chg_get_property,
	.set_property = pm7250b_chg_set_property,
	.property_is_writeable = pm7250b_chg_writeable,
};

static const enum power_supply_property pm6150_chg_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_HEALTH,
};

static const struct power_supply_desc pm6150_chg_desc = {
	.name = "pm7250b-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
	.properties = pm6150_chg_props,
	.num_properties = ARRAY_SIZE(pm6150_chg_props),
	.get_property = pm7250b_chg_get_property,
	.set_property = pm7250b_chg_set_property,
	.property_is_writeable = pm7250b_chg_writeable,
};

static const struct pm7250b_chg_data pm7250b_chg_data;

static const struct pm7250b_chg_data pm6150_chg_data = {
	.max_icl_ua = 3000000,
	.max_fcc_ua = 3000000,
	.cdev_name = "pm6150-charger",
};

static int pm7250b_chg_probe(struct platform_device *pdev)
{
	const struct power_supply_desc *desc = &pm7250b_chg_desc;
	struct power_supply_config cfg = {};
	struct device *dev = &pdev->dev;
	struct pm7250b_chg *chg;
	unsigned int cfg2, cmd, stat;
	int irq, ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;
	chg->data = device_get_match_data(dev) ?: &pm7250b_chg_data;
	chg->end_thr = 100;
	mutex_init(&chg->lock);

	ret = devm_delayed_work_autocancel(dev, &chg->limit_work,
					   pm7250b_chg_limit_work);
	if (ret)
		return ret;

	chg->regmap = dev_get_regmap(dev->parent, NULL);
	if (!chg->regmap)
		return dev_err_probe(dev, -ENODEV, "no parent regmap\n");

	ret = device_property_read_u32(dev, "reg", &chg->base);
	if (ret)
		return dev_err_probe(dev, ret, "no reg property\n");

	/*
	 * Read-only look at how charge enable is wired. With CHG_EN_SRC = 0
	 * the command register decides (active high, polarity only applies
	 * to the hardware pin). Anything else: report only, never write.
	 */
	ret = pm7250b_chg_read(chg, CHGR_CFG2, &cfg2);
	if (!ret)
		ret = pm7250b_chg_read(chg, CHARGING_ENABLE_CMD, &cmd);
	if (!ret)
		ret = pm7250b_chg_read(chg, CHGR_STATUS_1, &stat);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read charger registers\n");

	chg->sw_ctrl = !(cfg2 & CHG_EN_SRC_BIT);

	/*
	 * The Pixel 5a's bootloader leaves the input current limit in USB
	 * mode (500 mA), which the charger then keeps whatever is plugged
	 * in. Let the charger set it from the adapter it
	 * detects, as the vendor driver does when nothing asks for a limit:
	 * 500 mA for a USB port, USBIN_CURRENT_LIMIT_CFG for a charger.
	 */
	ret = regmap_set_bits(chg->regmap, chg->base + USBIN_ICL_OPTIONS,
			      USBIN_MODE_CHG_BIT);
	if (!ret)
		ret = regmap_clear_bits(chg->regmap,
					chg->base + CMD_ICL_OVERRIDE,
					ICL_OVERRIDE_BIT);
	if (ret)
		return dev_err_probe(dev, ret,
				     "cannot set the input current limit mode\n");

	dev_info(dev,
		 "CHGR_CFG2=0x%02x (CHG_EN_SRC=%s, CHG_EN_POLARITY=%s) ENABLE_CMD=0x%02x STATUS_1=0x%02x: %s\n",
		 cfg2, (cfg2 & CHG_EN_SRC_BIT) ? "pin" : "command",
		 (cfg2 & CHG_EN_POLARITY_BIT) ? "1" : "0", cmd, stat,
		 chg->sw_ctrl ? "charge control via command bit (active high)" :
				"pin controlled, charge control disabled");

	if (chg->sw_ctrl && device_property_present(dev, "power-supplies")) {
		chg->gauge = devm_power_supply_get_by_reference(dev, "power-supplies");
		if (IS_ERR(chg->gauge))
			return dev_err_probe(dev, PTR_ERR(chg->gauge),
					     "cannot get the fuel gauge\n");
	}

	if (chg->data->max_icl_ua) {
		ret = pm7250b_pm6150_init(chg);
		if (ret)
			return ret;
		desc = &pm6150_chg_desc;
	}

	cfg.drv_data = chg;
	cfg.fwnode = dev_fwnode(dev);

	chg->psy = devm_power_supply_register(dev, desc, &cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "failed to register power supply\n");

	if (chg->data->max_icl_ua) {
		ret = pm7250b_fcc_cooling_init(chg);
		if (ret)
			return ret;

		ret = devm_delayed_work_autocancel(dev, &chg->input_work,
						   pm7250b_input_work);
		if (ret)
			return ret;

		chg->psy_nb.notifier_call = pm7250b_psy_notifier;
		ret = power_supply_reg_notifier(&chg->psy_nb);
		if (ret)
			return dev_err_probe(dev, ret,
					     "cannot watch the Type-C supply\n");
		ret = devm_add_action_or_reset(dev, pm7250b_unreg_notifier, chg);
		if (ret)
			return ret;
	}

	/*
	 * Without it nothing tells userspace about a plug or unplug, and the
	 * state it last read stays on screen.
	 */
	irq = platform_get_irq_byname_optional(pdev, "usb-plugin");
	if (irq > 0) {
		ret = devm_request_threaded_irq(dev, irq, NULL,
						pm7250b_chg_plugin_irq,
						IRQF_ONESHOT, "usb-plugin", chg);
		if (ret)
			return dev_err_probe(dev, ret,
					     "cannot request the plug-in interrupt\n");
	} else if (irq != -ENXIO) {
		return dev_err_probe(dev, irq, "no plug-in interrupt\n");
	}

	pm7250b_input_sync(chg);
	schedule_delayed_work(&chg->limit_work,
			      msecs_to_jiffies(CHG_LIMIT_POLL_MS));

	return 0;
}

static const struct of_device_id pm7250b_chg_of_match[] = {
	{ .compatible = "qcom,pm6150-charger", .data = &pm6150_chg_data },
	{ .compatible = "qcom,pm7250b-charger", .data = &pm7250b_chg_data },
	{ }
};
MODULE_DEVICE_TABLE(of, pm7250b_chg_of_match);

static struct platform_driver pm7250b_chg_driver = {
	.probe = pm7250b_chg_probe,
	.driver = {
		.name = "qcom-pm7250b-charger",
		.of_match_table = pm7250b_chg_of_match,
	},
};
module_platform_driver(pm7250b_chg_driver);

MODULE_DESCRIPTION("Qualcomm PM7250B charger status and charge inhibit control");
MODULE_LICENSE("GPL");
