// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2013, The Linux Foundation. All rights reserved.
 */

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/module.h>
#include <linux/reboot.h>
#include <linux/pm.h>

#include <linux/firmware/qcom/qcom_scm.h>

static void __iomem *msm_ps_hold;

/*
 * On some SoCs -- msm8998 is the one this was found on -- PS_HOLD is owned by
 * the secure world and the bare register write below is silently ignored, so
 * the platform never goes down. The vendor driver drops it with an SCM call
 * and keeps the write only as a fallback "in case the scm_call returns".
 *
 * Cached at probe because the availability query issues a sleeping SCM call
 * and the restart path runs with interrupts off.
 */
static bool scm_owns_ps_hold;

static int do_msm_poweroff(struct sys_off_data *data)
{
	if (scm_owns_ps_hold)
		qcom_scm_deassert_ps_hold();

	writel(0, msm_ps_hold);
	mdelay(10000);

	return NOTIFY_DONE;
}

static int msm_restart_probe(struct platform_device *pdev)
{
	msm_ps_hold = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(msm_ps_hold))
		return PTR_ERR(msm_ps_hold);

	scm_owns_ps_hold = qcom_scm_deassert_ps_hold_available();
	dev_info(&pdev->dev, "PS_HOLD deassert: %s\n",
		 scm_owns_ps_hold ? "secure world" : "register write only");

	devm_register_sys_off_handler(&pdev->dev, SYS_OFF_MODE_RESTART,
				      128, do_msm_poweroff, NULL);

	devm_register_sys_off_handler(&pdev->dev, SYS_OFF_MODE_POWER_OFF,
				      SYS_OFF_PRIO_DEFAULT, do_msm_poweroff,
				      NULL);

	return 0;
}

static const struct of_device_id of_msm_restart_match[] = {
	{ .compatible = "qcom,pshold", },
	{},
};
MODULE_DEVICE_TABLE(of, of_msm_restart_match);

static struct platform_driver msm_restart_driver = {
	.probe = msm_restart_probe,
	.driver = {
		.name = "msm-restart",
		.of_match_table = of_match_ptr(of_msm_restart_match),
	},
};
builtin_platform_driver(msm_restart_driver);
