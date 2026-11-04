// SPDX-License-Identifier: GPL-2.0
/*
 * Raspberry Pi RP1 peripheral controller (PCIe endpoint) driver
 *
 * Copyright (c) 2024 EPAM Systems
 *
 * Derived from linux rp1 driver
 * Copyright (c) 2018-22 Raspberry Pi Ltd.
 */

#include <dm.h>
#include <pci.h>
#include <asm/io.h>
#include <dm/device_compat.h>
#include <dt-bindings/mfd/rp1.h>
#include <linux/types.h>

#define RP1_C0_CHIP_ID		0x20001927

#define RP1_PLATFORM_FPGA	BIT(0)

#define SYSINFO_CHIP_ID_OFFSET	0x00000000
#define SYSINFO_PLATFORM_OFFSET	0x00000004

/*
 * BAR layout expected by the device tree. The "rp1" node maps the
 * peripheral block to PCI bus address 0 (BAR1, 4 MiB) and its dma-ranges
 * cover BAR1 and the shared SRAM (BAR2, 64 KiB) up to 0x410000. Linux
 * assigns the BARs by size, which ends up with this layout; U-Boot's
 * auto-configuration assigns them in index order, so reprogram them.
 */
#define RP1_BAR0_ADDR		0x410000	/* 16 KiB */
#define RP1_BAR1_ADDR		0x000000	/* 4 MiB, peripherals */
#define RP1_BAR2_ADDR		0x400000	/* 64 KiB, shared SRAM */

struct rp1_dev {
	void __iomem *regs;
};

static int rp1_probe(struct udevice *dev)
{
	struct rp1_dev *rp1 = dev_get_priv(dev);
	u32 chip_id, platform;

	/* Disable decoding while the BARs are moved so they never overlap */
	dm_pci_clrset_config16(dev, PCI_COMMAND,
			       PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER, 0);
	dm_pci_write_config32(dev, PCI_BASE_ADDRESS_1, RP1_BAR1_ADDR);
	dm_pci_write_config32(dev, PCI_BASE_ADDRESS_2, RP1_BAR2_ADDR);
	dm_pci_write_config32(dev, PCI_BASE_ADDRESS_0, RP1_BAR0_ADDR);
	dm_pci_clrset_config16(dev, PCI_COMMAND, 0,
			       PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER);

	rp1->regs = dm_pci_map_bar(dev, PCI_BASE_ADDRESS_1, 0, 0,
				   PCI_REGION_TYPE, PCI_REGION_MEM);
	if (!rp1->regs)
		return -ENOMEM;

	chip_id = readl(rp1->regs + RP1_SYSINFO_BASE + SYSINFO_CHIP_ID_OFFSET);
	platform = readl(rp1->regs + RP1_SYSINFO_BASE + SYSINFO_PLATFORM_OFFSET);
	dev_dbg(dev, "chip_id 0x%x%s\n", chip_id,
		(platform & RP1_PLATFORM_FPGA) ? " FPGA" : "");

	if (chip_id != RP1_C0_CHIP_ID) {
		dev_err(dev, "wrong chip id (%x)\n", chip_id);
		return -EINVAL;
	}

	return 0;
}

static int rp1_bind(struct udevice *dev)
{
	return device_set_name(dev, "rp1");
}

static const struct pci_device_id rp1_ids[] = {
	{ PCI_DEVICE(PCI_VENDOR_ID_RPI, PCI_DEVICE_ID_RP1_C0) },
	{ }
};

U_BOOT_DRIVER(rp1) = {
	.name		= "rp1",
	.id		= UCLASS_PCI_GENERIC,
	.bind		= rp1_bind,
	.probe		= rp1_probe,
	.priv_auto	= sizeof(struct rp1_dev),
};

U_BOOT_PCI_DEVICE(rp1, rp1_ids);
