/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __LINUX_PCIE_QCOM_H
#define __LINUX_PCIE_QCOM_H

#include <linux/errno.h>
#include <linux/types.h>

struct pci_dev;

#if IS_ENABLED(CONFIG_PCIE_QCOM)
int qcom_pcie_rp_sleep(struct pci_dev *rp, bool l23);
int qcom_pcie_rp_wake(struct pci_dev *rp);
#else
static inline int qcom_pcie_rp_sleep(struct pci_dev *rp, bool l23)
{
	return -ENODEV;
}
static inline int qcom_pcie_rp_wake(struct pci_dev *rp)
{
	return -ENODEV;
}
#endif

#endif
