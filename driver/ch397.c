/*
 * USB ethernet driver for USB2.0 to 100Mbps ethernet chip ch336/ch339/ch396/ch397.
 *
 * Copyright (C) 2025 Nanjing Qinheng Microelectronics Co., Ltd.
 * Web: http://wch.cn
 * Author: WCH <tech@wch.cn>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * Update Log:
 * V1.0 - initial version
 * V1.1 - add support for kernel version beyond 2.6.33
 * V1.2 - add usb packet protocol length judgment
 *      - add support for VLAN network
 *      - add support for ch396, ch339, ch336
 * V1.3 - add support for frame in multiple usb packets
 * V1.4 - add support for multicast setting and parameters saving when autoneg off
 * V1.5 - add support for mac address filtering and fix tx_fixup/rx_fixup functions
 * e396 - add 1a86:e396 profile; fix tx_fixup use-after-free and status length check
 *      - 1a86:e396: select the vendor configuration first; at 100 Mb send every
 *        frame shifted by one nibble (see ch397_frame.h); repair the bulk
 *        packet length registers of units that come up with 64
 *      - stop talking to a chip whose control requests time out; 1a86:e396:
 *        restart a chip that was configured before this driver loaded, and
 *        write the MAC configuration again when received data is misframed
 *      - add flow control
 */

#define DEBUG
#define VERBOSE

#undef DEBUG
#undef VERBOSE

#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/etherdevice.h>
#include <linux/ethtool.h>
#include <linux/mii.h>
#include <linux/usb.h>
#include <linux/usb/usbnet.h>
#include <linux/slab.h>
#include <linux/version.h>
#include <linux/if_vlan.h>
#include <linux/workqueue.h>
#include <linux/kernel.h>
#include <linux/crc32.h>

#include "ch397_frame.h"

#define DRIVER_AUTHOR "WCH"
#define DRIVER_DESC   "USB ethernet driver for ch336/ch339/ch396/ch397, etc."
#define VERSION_DESC  "V1.5 On 2025.04"

/* control requests */
#define CH397_USB_GET_INFO   0x10
#define CH397_USB_RD_REG     0x11
#define CH397_USB_WR_REG     0x12
#define CH397_USB_RD_OTP     0x13
#define CH397_USB_WR_OTP     0x14
#define CH397_USB_RD_PHY     0x15
#define CH397_USB_WR_PHY     0x16
#define CH397_RESET_CMD	     0x18	/* wValue 4: the chip restarts and re-enumerates */
#define CH397_WR_ETH_MACCFG  0x1E
#define CH397_WR_ETH_AUTONEG 0x1F

#define CH397_MAX_MCAST		12

#define CH397_TX_OVERHEAD 8
#define CH397_RX_OVERHEAD 8

#define CH397_ETH_MAC_CFG  0x40000700
#define CH397_ETH_MAC_H	   0x40000710
#define CH397_ETH_MAC_L	   0x40000714
#define CH397_ETH_BMSR	   0x00000740
#define CH397_ETH_MAC_HTHR 0x40000730
#define CH397_ETH_MAC_HTLR 0x40000734

#define CH397_LINK_STATUS (1 << 6)

#define CH397_MEDIUM_PS	  (1 << 7)
#define CH397_MEDIUM_FD	  (1 << 8)
#define CH397_FLOWCTRL_EN (1 << 11)
#define CH397_TX_CTRL_EN  (1 << 13)
#define CH397_RX_CTRL_EN  (1 << 14)
#define CH397_RX_CTRL_PLM (1 << 23)
#define CH397_RX_CTRL_PBD (1 << 22)
#define CH397_RX_CTRL_PUF (1 << 21)
#define CH397_RX_CTRL_PAM (1 << 20)
#define CH397_RX_CTRL_RA  (1 << 19)

#define CH397_USB_DELAY	 10
#define CH397_MT_DELAY	 10
#define CH397_WORK_DELAY 100

#define ETH_HEADER_SIZE 14 /* size of ethernet header */

#define ETH_MIN_DATA_SIZE   46 /* minimum eth data size */
#define ETH_MIN_PACKET_SIZE (ETH_HEADER_SIZE + ETH_MIN_DATA_SIZE)

#define ETH_DEF_DATA_SIZE   1500 /* default data size */
#define ETH_DEF_PACKET_SIZE (ETH_HEADER_SIZE + ETH_DEF_DATA_SIZE)

/* ch397 flags */
enum ch397_flags {
	CH397_SET_RX_MF = 0,
	CH397_SET_RX_MODE,
	CH397_LINK_CHG,
	CH397_CHECK_MAC,
};

struct ch397_int_data {
	u8 link;
	__le16 res1;
	__le16 res2;
	u8 status;
	__le16 res3;
} __packed;

typedef enum {
	STATE_S1 = 0,
	STATE_S2,
	STATE_S3,
} StateType;

struct ch397_chip_info {
	u8 chiptype;
	u8 hwver;
	u8 fwver;
	u8 sta;
	u8 reserved[4];
} __packed;

struct ch397_rx_fixup_info {
	struct sk_buff *ch397_skb;
	u32 header;
	u32 remaining;
	u32 remaining_header;
	u32 remaining_pad;
	u32 size;
	bool split_head;
	StateType state;
};

/* This structure cannot exceed sizeof(unsigned long [5]) AKA 20 bytes */
struct ch397_mac_cfg {
	u32 multi_filter[2];
};

struct ch397_common_private {
	struct usbnet *dev;
	struct delayed_work schedule_work;
	struct workqueue_struct *wq;
	unsigned long flags;
	u16 speed;
	u8 *intr_buff;
	u8 duplex;
	u8 autoneg;
	__le16 crc_num;
	__le32 presvd_mac_mask_set;
	__le32 presvd_mac_mask_clear;
	__le32 presvd_mac_cfg;
	struct ch397_chip_info chip_info;
	struct ch397_mac_cfg mac_cfg;
	struct ch397_rx_fixup_info rx_fixup_info;
	u8 (*shift_tbl)[CH397_SHIFT_STEER];	/* per frame length, tx_shift_100 profiles only */
	bool tx_shift;				/* link is at 100 Mb: use it */
	bool hung;				/* a control request timed out: see ch397_ctrl_done() */
};

/* Per-device differences, carried in driver_info->data. */
struct ch397_profile {
	bool fw_cmds;		/* firmware >= 0x37 implements CH397_WR_ETH_MACCFG/_AUTONEG */
	bool rx_len_has_fcs;	/* RX header length counts the trailing 4-byte FCS */
	u32 mac_cfg_clear;	/* CH397_ETH_MAC_CFG bits to clear on every MAC write */
	bool tx_shift_100;	/* 100 Mb transmit is one nibble out of step: see ch397_frame.h */
	bool fix_ep_maxlen;	/* see ch397_fix_ep_maxlen() */
};

static bool e396_tx_shift = true;
module_param(e396_tx_shift, bool, 0644);
MODULE_PARM_DESC(e396_tx_shift,
		 "1a86:e396 at 100 Mb: send frames shifted by one nibble (default on). Turn off for a link partner that accepts the chip's own framing.");

static const struct ch397_profile ch397_default_profile = {
	.fw_cmds = true,
};

/*
 * 1a86:e396 (bcdDevice 7.3a, fwver 0x3a): same 8-byte TX/RX framing, but the
 * firmware STALLs 0x1E/0x1F, so the MAC is configured with CH397_USB_WR_REG.
 */
static const struct ch397_profile ch397_e396_profile = {
	.fw_cmds = false,
	.rx_len_has_fcs = true,
	/*
	 * Firmware sets bit 3 after every link change; with it set, 802.3-length
	 * frames (e.g. STP BPDUs) arrive truncated and no FCS is appended. With it
	 * clear, every frame arrives whole with a valid FCS (verified 2026-12-21).
	 */
	.mac_cfg_clear = BIT(3),
	.tx_shift_100 = true,
	.fix_ep_maxlen = true,
};

static const struct ch397_profile *ch397_profile(struct usbnet *dev)
{
	const struct ch397_profile *p = (const void *)dev->driver_info->data;

	return p ? p : &ch397_default_profile;
}

static bool ch397_has_fw_cmds(struct usbnet *dev)
{
	struct ch397_common_private *dp = dev->driver_priv;

	return ch397_profile(dev)->fw_cmds && dp->chip_info.fwver >= 0x37;
}

#if (LINUX_VERSION_CODE < KERNEL_VERSION(3, 8, 0))

static int __usbnet_read_cmd(struct usbnet *dev, u8 cmd, u8 reqtype, u16 value, u16 index, void *data, u16 size)
{
	void *buf = NULL;
	int err = -ENOMEM;

	netdev_dbg(dev->net,
		   "usbnet_read_cmd cmd=0x%02x reqtype=%02x"
		   " value=0x%04x index=0x%04x size=%d\n",
		   cmd, reqtype, value, index, size);

	if (data) {
		buf = kmalloc(size, GFP_KERNEL);
		if (!buf)
			goto out;
	}

	err = usb_control_msg(dev->udev, usb_rcvctrlpipe(dev->udev, 0), cmd, reqtype, value, index, buf, size,
			      USB_CTRL_GET_TIMEOUT);
	if (err > 0 && err <= size)
		memcpy(data, buf, err);
	kfree(buf);
out:
	return err;
}

static int __usbnet_write_cmd(struct usbnet *dev, u8 cmd, u8 reqtype, u16 value, u16 index, const void *data, u16 size)
{
	void *buf = NULL;
	int err = -ENOMEM;

	netdev_dbg(dev->net,
		   "usbnet_write_cmd cmd=0x%02x reqtype=%02x"
		   " value=0x%04x index=0x%04x size=%d\n",
		   cmd, reqtype, value, index, size);

	if (data) {
		buf = kmemdup(data, size, GFP_KERNEL);
		if (!buf)
			goto out;
	}

	err = usb_control_msg(dev->udev, usb_sndctrlpipe(dev->udev, 0), cmd, reqtype, value, index, buf, size,
			      USB_CTRL_SET_TIMEOUT);
	kfree(buf);

out:
	return err;
}

/*
 * The function can't be called inside suspend/resume callback,
 * otherwise deadlock will be caused.
 */
int usbnet_read_cmd(struct usbnet *dev, u8 cmd, u8 reqtype, u16 value, u16 index, void *data, u16 size)
{
	int ret;

	if (usb_autopm_get_interface(dev->intf) < 0)
		return -ENODEV;
	ret = __usbnet_read_cmd(dev, cmd, reqtype, value, index, data, size);
	usb_autopm_put_interface(dev->intf);
	return ret;
}

/*
 * The function can't be called inside suspend/resume callback,
 * otherwise deadlock will be caused.
 */
int usbnet_write_cmd(struct usbnet *dev, u8 cmd, u8 reqtype, u16 value, u16 index, const void *data, u16 size)
{
	int ret;

	if (usb_autopm_get_interface(dev->intf) < 0)
		return -ENODEV;
	ret = __usbnet_write_cmd(dev, cmd, reqtype, value, index, data, size);
	usb_autopm_put_interface(dev->intf);
	return ret;
}

#endif

static bool ch397_hung(struct usbnet *dev)
{
	struct ch397_common_private *dp = dev->driver_priv;	/* NULL early in bind */

	return dp && dp->hung;
}

/*
 * A chip that stops answering makes every control request wait out its 5 s
 * timeout, and link queries (ethtool, sysfs speed) make three of them while
 * holding RTNL: one hung adapter then stalls all networking on the host. So
 * after the first timeout, take the interface away and send nothing more.
 * A chip in that state did not come back after its port was disabled and
 * enabled again (it no longer enumerates); it needs its power removed.
 */
static void ch397_ctrl_done(struct usbnet *dev, int err)
{
	struct ch397_common_private *dp = dev->driver_priv;

	if (err != -ETIMEDOUT || !dp || dp->hung)
		return;
	dp->hung = true;
	netif_device_detach(dev->net);
	netif_carrier_off(dev->net);
	netdev_err(dev->net, "adapter stopped answering control requests; leaving it down. Unplug it and plug it in again.\n");
}

static int ch397_read(struct usbnet *dev, u8 cmd, u32 reg, u16 length, void *data)
{
	int err, i;
	u16 value = (u16)(reg & 0xFFFF);
	u16 index = (u16)((reg >> 16) & 0xFFFF);

	if (ch397_hung(dev))
		return -ENODEV;

	err = usbnet_read_cmd(dev, cmd, USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_DEVICE, value, index, data, length);
	ch397_ctrl_done(dev, err);
	if (err != length && err >= 0)
		err = -EINVAL;

	dev_dbg(&dev->intf->dev, "ch397_read() cmd=0x%02x, reg=0x%08x, read=\n", cmd, reg);
	for (i = 0; i < length; i++)
		dev_dbg(&dev->intf->dev, "\t0x%2x\n", *((u8 *)data + i));

	msleep(CH397_USB_DELAY);

	return err;
}

#if (LINUX_VERSION_CODE >= KERNEL_VERSION(5, 17, 0))
static int ch397_write(struct usbnet *dev, u8 cmd, u32 reg, u16 length, const void *data)
#else
static int ch397_write(struct usbnet *dev, u8 cmd, u32 reg, u16 length, void *data)
#endif
{
	int err, i;
	u16 value = (u16)(reg & 0xFFFF);
	u16 index = (u16)((reg >> 16) & 0xFFFF);

	if (ch397_hung(dev))
		return -ENODEV;

	err = usbnet_write_cmd(dev, cmd, USB_DIR_OUT | USB_TYPE_VENDOR | USB_RECIP_DEVICE, value, index, data, length);
	ch397_ctrl_done(dev, err);
	if (err >= 0 && err < length)
		err = -EINVAL;

	dev_dbg(&dev->intf->dev, "ch397_write() cmd=0x%02x, reg=0x%08x, write=\n", cmd, reg);
	for (i = 0; i < length; i++)
		dev_dbg(&dev->intf->dev, "\t0x%2x\n", *((u8 *)data + i));

	msleep(CH397_USB_DELAY);

	return err;
}

static int ch397_read_shared_word(struct usbnet *dev, int phy, u8 reg, __le16 *value)
{
	int err;

	err = ch397_read(dev, CH397_USB_RD_PHY, CH397_ETH_BMSR | (reg << 16), 2, value);
	if (err < 0) {
		printk(KERN_ERR "Error reading phy reg, phy: 0x%x, reg: 0x%x.\n", phy, reg);
		return err;
	}

	return err;
}

static int ch397_write_shared_word(struct usbnet *dev, int phy, u8 reg, __le16 *value)
{
	int err;

	err = ch397_write(dev, CH397_USB_WR_PHY, CH397_ETH_BMSR | (reg << 16), 2, value);
	if (err < 0) {
		printk(KERN_ERR "Error writing phy reg, phy: 0x%x, reg: 0x%x.\n", phy, reg);
		return err;
	}

	return err;
}

static int ch397_mdio_read(struct net_device *net, int phy_id, int loc)
{
	struct usbnet *dev = netdev_priv(net);
	__le16 res = 0;	/* what a failed read returns */

	if (phy_id) {
		netdev_dbg(dev->net, "Only internal phy supported\n");
		return 0;
	}

	ch397_read_shared_word(dev, 1, loc, &res);

	netdev_dbg(dev->net, "ch397_mdio_read() phy_id=0x%02x, loc=0x%02x, returns=0x%04x\n", phy_id, loc,
		   le16_to_cpu(res));

	return le16_to_cpu(res);
}

static void ch397_mdio_write(struct net_device *net, int phy_id, int loc, int val)
{
	struct usbnet *dev = netdev_priv(net);
	__le16 res = cpu_to_le16(val);

	if (phy_id) {
		netdev_dbg(dev->net, "Only internal phy supported\n");
		return;
	}

	if (ch397_has_fw_cmds(dev)) {
		if ((res & ~(BMCR_SPEED100 | BMCR_ANENABLE | BMCR_ANRESTART | BMCR_FULLDPLX)) == 0x00) {
			if ((res & (BMCR_SPEED100 | BMCR_FULLDPLX)) == (BMCR_SPEED100 | BMCR_FULLDPLX)) {
				return;
			}
		}
	}

	ch397_write_shared_word(dev, 1, loc, &res);

	netdev_dbg(dev->net, "ch397_mdio_write() phy_id=0x%02x, loc=0x%02x, val=0x%04x\n", phy_id, loc, val);
}

static void ch397_get_drvinfo(struct net_device *net, struct ethtool_drvinfo *info)
{
	/* Inherit standard device info */
	usbnet_get_drvinfo(net, info);
}

static u32 ch397_get_link(struct net_device *net)
{
	struct usbnet *dev = netdev_priv(net);

	return mii_link_ok(&dev->mii);
}

static int ch397_ioctl(struct net_device *net, struct ifreq *rq, int cmd)
{
	struct usbnet *dev = netdev_priv(net);

	return generic_mii_ioctl(&dev->mii, if_mii(rq), cmd, NULL);
}

static int ch397_set_autoneg(struct usbnet *dev, bool autoneg)
{
	int err;

	if (autoneg)
		err = ch397_write(dev, CH397_WR_ETH_AUTONEG, 0xFA00, 0, NULL);
	else
		err = ch397_write(dev, CH397_WR_ETH_AUTONEG, 0xFA01, 0, NULL);

	return err;
}

#if (LINUX_VERSION_CODE >= KERNEL_VERSION(4, 12, 0))
static int ch397_set_settings(struct net_device *net, const struct ethtool_link_ksettings *cmd)
#else
static int ch397_set_settings(struct net_device *net, struct ethtool_cmd *cmd)
#endif
{
	struct usbnet *dev = netdev_priv(net);
	struct ch397_common_private *dp = dev->driver_priv;
	int ret;

#if (LINUX_VERSION_CODE >= KERNEL_VERSION(5, 13, 0))
	ret = usbnet_set_link_ksettings_mii(net, cmd);
#elif (LINUX_VERSION_CODE >= KERNEL_VERSION(4, 12, 0))
	ret = usbnet_set_link_ksettings(net, cmd);
#else
	ret = usbnet_set_settings(net, cmd);
#endif
	if (!ret) {
#if (LINUX_VERSION_CODE >= KERNEL_VERSION(4, 12, 0))
		dp->autoneg = cmd->base.autoneg;
		dp->speed = cmd->base.speed;
		dp->duplex = cmd->base.duplex;
#else
		dp->autoneg = cmd->autoneg;
		dp->speed = cmd->speed;
		dp->duplex = cmd->duplex;
#endif
	}

	if (ch397_has_fw_cmds(dev) && (dp->speed == SPEED_100) && (dp->duplex == DUPLEX_FULL)) {
		if (!dp->autoneg)
			ch397_set_autoneg(dev, false);
		else
			ch397_set_autoneg(dev, true);
	}

	return ret;
}

static const struct ethtool_ops ch397_ethtool_ops = {
	.get_drvinfo = ch397_get_drvinfo,
	.get_link = ch397_get_link,
	.get_msglevel = usbnet_get_msglevel,
	.set_msglevel = usbnet_set_msglevel,
	.nway_reset = usbnet_nway_reset,
#if (LINUX_VERSION_CODE >= KERNEL_VERSION(5, 13, 0))
	.get_link_ksettings = usbnet_get_link_ksettings_mii,
	.set_link_ksettings = ch397_set_settings,
#elif (LINUX_VERSION_CODE >= KERNEL_VERSION(4, 12, 0))
	.get_link_ksettings = usbnet_get_link_ksettings,
	.set_link_ksettings = ch397_set_settings,
#else
	.get_settings = usbnet_get_settings,
	.set_settings = ch397_set_settings,
#endif
};

static int ch397_get_mac_address(struct usbnet *dev, void *mac_addr)
{
	int err;
	u8 buf[4];

	memset(buf, 0, sizeof(buf));
	err = ch397_read(dev, CH397_USB_RD_REG, CH397_ETH_MAC_L, 4, buf);
	if (err < 0) {
		netdev_err(dev->net, "Error getting MAC low address.\n");
		return err;
	}
	memcpy(mac_addr, buf, 4);

	memset(buf, 0, sizeof(buf));
	err = ch397_read(dev, CH397_USB_RD_REG, CH397_ETH_MAC_H, 2, buf);
	if (err < 0) {
		netdev_err(dev->net, "Error getting MAC high address.\n");
		return err;
	}

	memcpy(mac_addr + 4, buf, 2);

	return 0;
}

static int ch397_get_info(struct usbnet *dev, void *chip_info)
{
	int err;
	u8 buf[8];

	memset(buf, 0, sizeof(buf));
	err = ch397_read(dev, CH397_USB_GET_INFO, 0x00, 8, buf);
	if (err < 0) {
		netdev_err(dev->net, "Error getting chip info.\n");
		return err;
	}
	memcpy(chip_info, buf, 8);

	return 0;
}

static void __ch397_set_mac_address(struct usbnet *dev)
{
#if (LINUX_VERSION_CODE >= KERNEL_VERSION(5, 17, 0))
	const u8 *dev_addr = dev->net->dev_addr;
#else
	u8 *dev_addr = dev->net->dev_addr;
#endif

	ch397_write(dev, CH397_USB_WR_REG, CH397_ETH_MAC_L, 4, dev_addr);
	ch397_write(dev, CH397_USB_WR_REG, CH397_ETH_MAC_H, 2, dev_addr + 4);
}

static int ch397_set_mac_address(struct net_device *net, void *p)
{
	struct sockaddr *addr = p;
	struct usbnet *dev = netdev_priv(net);

	if (!is_valid_ether_addr(addr->sa_data)) {
		dev_err(&net->dev, "not setting invalid mac address %pM\n", addr->sa_data);
		return -EINVAL;
	}

#if (LINUX_VERSION_CODE >= KERNEL_VERSION(5, 16, 0))
	eth_hw_addr_set(net, addr->sa_data);
#else
	memcpy(net->dev_addr, addr->sa_data, net->addr_len);
#endif
	__ch397_set_mac_address(dev);

	return 0;
}

static void ch397_set_multicast(struct net_device *net)
{
	struct usbnet *dev = netdev_priv(net);
	struct ch397_common_private *dp = dev->driver_priv;
	__le32 val_set = 0, val_clear = 0;
	struct netdev_hw_addr *ha;
	u32 crc_bits;

	if (net->flags & IFF_PROMISC) {
		netdev_dbg(dev->net, "ch397 promiscuous mode enabled\n");
		val_clear |= (CH397_RX_CTRL_PBD | CH397_RX_CTRL_PUF | CH397_RX_CTRL_PAM);
		val_set |= CH397_RX_CTRL_RA;
	} else {
		netdev_dbg(dev->net, "ch397 promiscuous mode disabled\n");
		val_set |= CH397_RX_CTRL_PBD | CH397_RX_CTRL_PUF;
		val_clear |= CH397_RX_CTRL_RA;
	}

	if (net->flags & IFF_ALLMULTI || netdev_mc_count(net) > CH397_MAX_MCAST) {
		/* Too many to filter perfectly -- accept all multicasts. */
		val_set |= CH397_RX_CTRL_PAM;
	}

	dp->mac_cfg.multi_filter[1] = 0xffffffff;
	dp->mac_cfg.multi_filter[0] = 0xffffffff;
	if (net->flags & IFF_PROMISC) {
	} else if (net->flags & IFF_ALLMULTI || netdev_mc_count(net) > CH397_MAX_MCAST) {
	} else if (netdev_mc_empty(net)) {
		/* just broadcast and directed */
	} else {
		/* Build the multicast hash filter. */
		dp->mac_cfg.multi_filter[1] = 0;
		dp->mac_cfg.multi_filter[0] = 0;

		netdev_for_each_mc_addr(ha, net) {
			crc_bits = crc32_le(~0, ha->addr, ETH_ALEN);
			crc_bits = bitrev32((~crc_bits)) >> 26;
			dp->mac_cfg.multi_filter[crc_bits >> 5] |= 1 << (crc_bits & 31);
		}
		val_set |= CH397_RX_CTRL_PLM;
	}

	dp->presvd_mac_mask_set = val_set;
	dp->presvd_mac_mask_clear = val_clear;

	set_bit(CH397_SET_RX_MF, &dp->flags);
	set_bit(CH397_SET_RX_MODE, &dp->flags);
	queue_delayed_work(dp->wq, &dp->schedule_work, msecs_to_jiffies(CH397_MT_DELAY));
}

static const struct net_device_ops ch397_netdev_ops = {
	.ndo_open = usbnet_open,
	.ndo_stop = usbnet_stop,
	.ndo_start_xmit = usbnet_start_xmit,
	.ndo_tx_timeout = usbnet_tx_timeout,
	.ndo_change_mtu = usbnet_change_mtu,
#if (LINUX_VERSION_CODE >= KERNEL_VERSION(5, 11, 0))
	.ndo_get_stats64 = dev_get_tstats64,
#elif (LINUX_VERSION_CODE >= KERNEL_VERSION(4, 12, 0))
	.ndo_get_stats64 = usbnet_get_stats64,
#endif
	.ndo_validate_addr = eth_validate_addr,
#if (LINUX_VERSION_CODE >= KERNEL_VERSION(5, 15, 0))
	.ndo_eth_ioctl = ch397_ioctl,
#else
	.ndo_do_ioctl = ch397_ioctl,
#endif
	.ndo_set_mac_address = ch397_set_mac_address,
	.ndo_set_rx_mode = ch397_set_multicast,
};

static int ch397_set_speed(struct ch397_common_private *dp, u8 autoneg, u16 speed, u8 duplex)
{
	u16 bmcr, anar;
	int ret = 0;

	anar = ch397_mdio_read(dp->dev->net, dp->dev->mii.phy_id, MII_ADVERTISE);
	anar &= ~(ADVERTISE_10HALF | ADVERTISE_10FULL | ADVERTISE_100HALF | ADVERTISE_100FULL);

	if (autoneg == AUTONEG_DISABLE) {
		if (speed == SPEED_10) {
			bmcr = 0;
			anar |= ADVERTISE_10HALF | ADVERTISE_10FULL;
		} else if (speed == SPEED_100) {
			bmcr = BMCR_SPEED100;
			anar |= ADVERTISE_100HALF | ADVERTISE_100FULL;
		} else {
			ret = -EINVAL;
			goto out;
		}
		if (duplex == DUPLEX_FULL)
			bmcr |= BMCR_FULLDPLX;
	} else {
		if (speed == SPEED_10) {
			if (duplex == DUPLEX_FULL)
				anar |= ADVERTISE_10HALF | ADVERTISE_10FULL;
			else
				anar |= ADVERTISE_10HALF;
		} else if (speed == SPEED_100) {
			if (duplex == DUPLEX_FULL) {
				anar |= ADVERTISE_10HALF | ADVERTISE_10FULL;
				anar |= ADVERTISE_100HALF | ADVERTISE_100FULL;
			} else {
				anar |= ADVERTISE_10HALF;
				anar |= ADVERTISE_100HALF;
			}
		} else {
			ret = -EINVAL;
			goto out;
		}
		bmcr = BMCR_ANENABLE | BMCR_ANRESTART;
	}

	ch397_mdio_write(dp->dev->net, dp->dev->mii.phy_id, MII_ADVERTISE, anar);
	ch397_mdio_write(dp->dev->net, dp->dev->mii.phy_id, MII_BMCR, bmcr);

out:
	return ret;
}

static __le32 swap_bytes(__le32 value) {
    __le32 byte1 = (value & 0xFFFF0000) >> 16;
    __le32 byte2 = (value & 0x0000FFFF) << 16;

    return byte1 | byte2;
}

static void work_func(struct work_struct *work)
{
	struct ch397_common_private *dp = container_of(work, struct ch397_common_private, schedule_work.work);
	__le32 value, hashval[2];
	int err;

	if (dp->hung)
		return;

	if (test_and_clear_bit(CH397_SET_RX_MF, &dp->flags)) {
		hashval[0] = swap_bytes(dp->mac_cfg.multi_filter[1]);
		hashval[1] = swap_bytes(dp->mac_cfg.multi_filter[0]);

		err = ch397_write(dp->dev, CH397_USB_WR_REG, CH397_ETH_MAC_HTHR, 4, &hashval[0]);
		if (err < 0) {
			netdev_err(dp->dev->net, "%s, Error setting mac hash high reg.\n", __func__);
			return;
		}

		err = ch397_write(dp->dev, CH397_USB_WR_REG, CH397_ETH_MAC_HTLR, 4, &hashval[1]);
		if (err < 0) {
			netdev_err(dp->dev->net, "%s, Error setting mac hash low reg.\n", __func__);
			return;
		}
	}

	if (test_and_clear_bit(CH397_SET_RX_MODE, &dp->flags) || test_and_clear_bit(CH397_CHECK_MAC, &dp->flags)) {
		if (ch397_read(dp->dev, CH397_USB_RD_REG, CH397_ETH_MAC_CFG, 4, &value) < 0) {
			netdev_err(dp->dev->net, "%s, Error setting mac configure value.\n", __func__);
			return;
		}
		dp->presvd_mac_cfg = (value | dp->presvd_mac_mask_set) & ~dp->presvd_mac_mask_clear;
		dp->presvd_mac_cfg &= ~ch397_profile(dp->dev)->mac_cfg_clear;

		if (test_and_clear_bit(CH397_CHECK_MAC, &dp->flags)) {
			if (!(dp->presvd_mac_cfg & CH397_RX_CTRL_EN) || !(dp->presvd_mac_cfg & CH397_TX_CTRL_EN))
				dp->presvd_mac_cfg |= CH397_RX_CTRL_EN | CH397_TX_CTRL_EN;
		}

		if (ch397_has_fw_cmds(dp->dev)) {
			err = ch397_write(dp->dev, CH397_WR_ETH_MACCFG, dp->presvd_mac_cfg, 0, NULL);
			if (err < 0) {
				netdev_err(dp->dev->net, "%s, Error setting mac-configure value.\n", __func__);
				return;
			}
		} else {
			err = ch397_write(dp->dev, CH397_USB_WR_REG, CH397_ETH_MAC_CFG, 4, &dp->presvd_mac_cfg);
			if (err < 0) {
				netdev_err(dp->dev->net, "%s, Error setting mac configure value.\n", __func__);
				return;
			}
		}
	}

	if (test_and_clear_bit(CH397_LINK_CHG, &dp->flags)) {
		err = ch397_set_speed(dp, dp->autoneg, dp->speed, dp->duplex);
		if (err)
			netdev_err(dp->dev->net, "ch397_set_speed error, err: %d\n", err);
	}
}

/*
 * Some 1a86:e396 units come up with these two words at 64, the full-speed
 * packet size, on a high-speed bus; bulk OUT then never completes (TX queue
 * timeouts, tx_packets stays 0). Working units read 512. The words are not
 * documented: they were found by comparing working and stuck units, and
 * writing 512 made every stuck unit transmit. Any other value is left alone.
 */
static void ch397_fix_ep_maxlen(struct usbnet *dev)
{
	static const u32 reg[] = { 0x40000648, 0x4000064c };
	__le32 v;
	int i;

	if (dev->udev->speed != USB_SPEED_HIGH)
		return;
	for (i = 0; i < ARRAY_SIZE(reg); i++) {
		if (ch397_read(dev, CH397_USB_RD_REG, reg[i], 4, &v) < 0 || le32_to_cpu(v) != 64)
			continue;
		v = cpu_to_le32(512);
		ch397_write(dev, CH397_USB_WR_REG, reg[i], 4, &v);
		dev_info(&dev->udev->dev, "bulk packet length word 0x%08x was 64, set to 512\n", reg[i]);
	}
}

static int ch397_bind(struct usbnet *dev, struct usb_interface *intf)
{
	int ret;
	u8 mac[ETH_ALEN];
	__le32 value;
	struct ch397_common_private *dp;

	ret = usbnet_get_endpoints(dev, intf);
	if (ret)
		goto out;

	msleep(CH397_USB_DELAY);

	/* Get the MAC address */
	if (ch397_get_mac_address(dev, mac) < 0) {
		printk(KERN_ERR "Error reading MAC address\n");
		ret = -ENODEV;
		goto out;
	}

	if (ch397_read(dev, CH397_USB_RD_REG, CH397_ETH_MAC_CFG, 4, &value) < 0) {
		printk(KERN_ERR "Error getting mac configure value.\n");
		ret = -ENODEV;
		goto out;
	}

	if (ch397_profile(dev)->fix_ep_maxlen)
		ch397_fix_ep_maxlen(dev);

	/*
	 * Overwrite the auto-generated address only with good ones.
	 */
	if (is_valid_ether_addr(mac)) {
#if (LINUX_VERSION_CODE >= KERNEL_VERSION(5, 16, 0))
		eth_hw_addr_set(dev->net, mac);
#else
		memcpy(dev->net->dev_addr, mac, ETH_ALEN);
#endif
	} else {
		printk(KERN_WARNING "ch397: No valid MAC address in EEPROM, using %pM\n", dev->net->dev_addr);
		__ch397_set_mac_address(dev);
	}

	dev->net->netdev_ops = &ch397_netdev_ops;
	dev->net->ethtool_ops = &ch397_ethtool_ops;
	dev->rx_urb_size = 1024 * 2;

	dev->net->needed_headroom = 8;
	dev->net->needed_tailroom = 4;

	dev->mii.dev = dev->net;
	dev->mii.mdio_read = ch397_mdio_read;
	dev->mii.mdio_write = ch397_mdio_write;
	dev->mii.phy_id_mask = 0x1f;
	dev->mii.reg_num_mask = 0x1f;
	dev->mii.phy_id = 0;

	dev->driver_priv = kzalloc(sizeof(struct ch397_common_private), GFP_KERNEL);
	if (!dev->driver_priv)
		return -ENOMEM;

	dp = dev->driver_priv;
	dp->dev = dev;
	if (ch397_profile(dev)->tx_shift_100) {
		dp->shift_tbl = kmalloc_array(CH397_SHIFT_ETH_MAX + 1, CH397_SHIFT_STEER, GFP_KERNEL);
		if (!dp->shift_tbl) {
			kfree(dp);
			return -ENOMEM;
		}
		ch397_shift_table(dp->shift_tbl, CH397_SHIFT_ETH_MAX);
		if (e396_tx_shift) {	/* shifted frames carry 14 bytes more: see CH397_SHIFT_ETH_MAX */
			dev->net->mtu = CH397_SHIFT_MTU;
			dev->net->max_mtu = CH397_SHIFT_MTU;
		}
	}
	dp->autoneg = AUTONEG_ENABLE;
	dp->speed = SPEED_100;
	dp->duplex = DUPLEX_FULL;
	dp->presvd_mac_cfg = value;

	dp->wq = create_workqueue("ch397_link_workqueue");
	if (!dp->wq) {
		printk(KERN_ERR "ch397 create link workqueue failed!\n");
		return -ENOMEM;
	}

	INIT_DELAYED_WORK(&dp->schedule_work, work_func);

	if (ch397_get_info(dev, &dp->chip_info) < 0) {
		printk(KERN_ERR "Error getting chip info\n");
		ret = -ENODEV;
		goto out;
	}
out:
	return ret;
}

static void ch397_unbind(struct usbnet *dev, struct usb_interface *intf)
{
	struct ch397_common_private *dp = dev->driver_priv;

	cancel_delayed_work(&dp->schedule_work);
	flush_workqueue(dp->wq);
	destroy_workqueue(dp->wq);
	kfree(dp->shift_tbl);
	kfree(dev->driver_priv);
}

static void reset_ch397_rx_fixup_info(struct ch397_rx_fixup_info *rx)
{
	if (rx->ch397_skb) {
		/* Discard any incomplete Ethernet frame in the netdev buffer */
		kfree_skb(rx->ch397_skb);
		rx->ch397_skb = NULL;
	}

	memset(rx, 0x00, sizeof(struct ch397_rx_fixup_info));
}

static int ch397_rx_fixup(struct usbnet *dev, struct sk_buff *skb)
{
	struct ch397_common_private *dp = dev->driver_priv;
	struct ch397_rx_fixup_info *rx = &dp->rx_fixup_info;
	u32 offset = 0;
	u32 copy_length = 0;
	void *data_tmp;

	if (rx->state == STATE_S2) {
		u32 header;
		if (rx->remaining_pad && (rx->remaining_pad + sizeof(u32) <= skb->len)) {
			offset = rx->remaining_pad;
			header = get_unaligned_le32(skb->data + offset);
			offset = 0;
			if (ch397_rx_frame_len(header, ch397_profile(dev)->rx_len_has_fcs) < 0) {
				netdev_err(dev->net, "%s : Bad Header Length in S2: 0x%x\n", __func__, header);
				reset_ch397_rx_fixup_info(rx);
			}
		}
	}

	while ((offset + sizeof(u32)) <= skb->len) {
		if (!rx->remaining) {
			if (skb->len - offset == sizeof(u32)) {
				rx->header = get_unaligned_le32(skb->data + offset);
				rx->split_head = true;
				offset += sizeof(u32);
				netdev_dbg(dev->net, "%s : ch397 fixup 1, rx->header: 0x%x\n", __func__, rx->header);
				break;
			}
			if (rx->split_head == true) {
				rx->split_head = false;
				offset += sizeof(u32);
			} else {
				rx->header = get_unaligned_le32(skb->data + offset);
				offset += CH397_RX_OVERHEAD;
				netdev_vdbg(dev->net, "%s : ch397 fixup 2, rx->header: 0x%x\n", __func__, rx->header);
			}

			/* get the packet length */
			rx->size = (rx->header + 3) & 0xFFFC;

			if (ch397_rx_frame_len(rx->header, ch397_profile(dev)->rx_len_has_fcs) < 0) {
				netdev_err(dev->net, "%s : Bad Header Length: 0x%x\n", __func__, rx->header);
				reset_ch397_rx_fixup_info(rx);
				/*
				 * 1a86:e396 frames its data this way when its MAC configuration
				 * is no longer the one written at link up (seen after the chip
				 * was moved from the CDC configuration without a restart, and
				 * then no frame is ever accepted): write it again.
				 */
				if (ch397_profile(dev)->mac_cfg_clear) {
					set_bit(CH397_CHECK_MAC, &dp->flags);
					queue_delayed_work(dp->wq, &dp->schedule_work,
							   msecs_to_jiffies(CH397_WORK_DELAY));
				}
				return 0;
			}

			if (rx->size > ((CH397_ETH_MAX + CH397_VLAN_HLEN + CH397_FCS_LEN + 3) & 0xFFFC)) {
				netdev_err(dev->net, "%s : Bad RX Length: 0x%x\n", __func__, rx->size);
				reset_ch397_rx_fixup_info(rx);
				return 0;
			}

			rx->ch397_skb = netdev_alloc_skb_ip_align(dev->net, rx->size);
			if (!rx->ch397_skb)
				return 0;

			rx->remaining = rx->remaining_header = rx->header;
			rx->remaining_pad = rx->size;
			rx->state = STATE_S1;
		}

		if (rx->remaining_pad > skb->len - offset) {
			copy_length = skb->len - offset;
			rx->remaining_header -= copy_length;
			rx->remaining_pad -= copy_length;
			rx->state = STATE_S2;
			netdev_dbg(
				dev->net,
				"%s : ch397 part of frame, copy_length: %d, remain_pad: %d, rx->size: %d, skb->len: %d, offset: %d\n",
				__func__, copy_length, rx->remaining_pad, rx->size, skb->len, offset);
		} else {
			if (rx->state == STATE_S2) {
				copy_length = rx->remaining_header;
				rx->state = STATE_S3;
			} else
				copy_length = rx->remaining;
			rx->remaining = 0;
		}

		if (rx->ch397_skb) {
			data_tmp = skb_put(rx->ch397_skb, copy_length);
			memcpy(data_tmp, skb->data + offset, copy_length);
			if (rx->state != STATE_S2) {
				if (ch397_profile(dev)->rx_len_has_fcs)
					skb_trim(rx->ch397_skb, ch397_rx_frame_len(rx->header, true));
				usbnet_skb_return(dev, rx->ch397_skb);
				rx->ch397_skb = NULL;
			}
		}

		if (rx->state == STATE_S2)
			offset += copy_length;
		else if (rx->state == STATE_S1)
			offset += rx->remaining_pad;
		else
			offset += rx->remaining_pad;
	}

	if (skb->len != offset) {
		netdev_err(dev->net, "%s : Bad SKB Length %d, offset: %d, state: %d\n", __func__, skb->len, offset,
			   rx->state);
		reset_ch397_rx_fixup_info(rx);
		return 0;
	}

	return 1;
}

/* 1a86:e396 at 100 Mb: the "nibble shift" in ch397_frame.h. */
static struct sk_buff *ch397_tx_fixup_shift(struct usbnet *dev, struct sk_buff *skb, gfp_t flags)
{
	struct ch397_common_private *dp = dev->driver_priv;
	unsigned int inner, packet_len, total;
	struct sk_buff *skb2;
	u8 *p;

	if (skb->len < ETH_HLEN || skb_linearize(skb))
		goto drop;
	if (ch397_tx_shift_lengths(skb->len, &inner, &packet_len, &total))
		goto drop;

	/* Always a fresh buffer: every byte is rewritten and skb may be a clone. */
	skb2 = alloc_skb(total, flags);
	if (!skb2)
		goto drop;
	p = skb_put(skb2, total);
	memset(p, 0, total);
	put_unaligned_le32(packet_len, p);
	ch397_shift_encode(skb->data, skb->len, inner, dp->shift_tbl[inner], p + CH397_TX_OVERHEAD);
	dev_kfree_skb_any(skb);

#if (LINUX_VERSION_CODE > KERNEL_VERSION(3, 18, 12))
	usbnet_set_skb_tx_stats(skb2, 1, 0);
#else
	dev->net->stats.tx_packets++;
	dev->net->stats.tx_bytes += skb2->len;
#endif

	return skb2;

drop:
	dev_kfree_skb_any(skb);
	return NULL;
}

static struct sk_buff *ch397_tx_fixup(struct usbnet *dev, struct sk_buff *skb, gfp_t flags)
{
	struct ch397_common_private *dp = dev->driver_priv;
	unsigned int packet_len, total;
	int pad, vlan;

	if (dp->tx_shift && e396_tx_shift)
		return ch397_tx_fixup_shift(dev, skb, flags);

	/* Read the EtherType now: skb may be replaced by skb_copy_expand() below. */
	if (skb->len < ETH_HLEN)
		goto drop;
	vlan = ((struct ethhdr *)skb->data)->h_proto == htons(ETH_P_8021Q);
	if (ch397_tx_lengths(skb->len, vlan, &packet_len, &total))
		goto drop;
	pad = total - CH397_TX_OVERHEAD - skb->len;

	if (skb_headroom(skb) < CH397_TX_OVERHEAD || skb_tailroom(skb) < pad) {
		struct sk_buff *skb2;

		skb2 = skb_copy_expand(skb, CH397_TX_OVERHEAD, pad, flags);
		dev_kfree_skb_any(skb);
		skb = skb2;
		if (!skb)
			return NULL;
	}

	__skb_push(skb, CH397_TX_OVERHEAD);
	if (pad) {
		memset(skb->data + skb->len, 0, pad);
		__skb_put(skb, pad);
	}

	memset(skb->data, 0, CH397_TX_OVERHEAD);
	put_unaligned_le32(packet_len, skb->data);

#if (LINUX_VERSION_CODE > KERNEL_VERSION(3, 18, 12))
	usbnet_set_skb_tx_stats(skb, 1, 0);
#else
	if (dev && dev->net) {
		dev->net->stats.tx_packets++;
		dev->net->stats.tx_bytes += skb->len;
	}
#endif

	return skb;

drop:
	dev_kfree_skb_any(skb);
	return NULL;
}

static void ch397_status(struct usbnet *dev, struct urb *urb)
{
	struct ch397_int_data *event;
	int link;
	struct ch397_common_private *dp = dev->driver_priv;
	__le16 crc_num;

	if (urb->actual_length < 8 || dp->hung)
		return;

	if (urb->actual_length >= 12) {
		crc_num = get_unaligned((__le16 *)((u8 *)urb->transfer_buffer + 10));
		if (crc_num != dp->crc_num) {
			netdev_dbg(dev->net, "ch397 rx crc: %d\n", le16_to_cpu(crc_num));
			dp->crc_num = crc_num;
		}
	}

	event = urb->transfer_buffer;
	link = !!(event->link & CH397_LINK_STATUS);
	if (netif_carrier_ok(dev->net) != link) {
		usbnet_link_change(dev, link, 1);
		netdev_dbg(dev->net, "Link Status is: %d\n", link);
		if (link == 0) {
			if (!ch397_has_fw_cmds(dev) || (dp->speed != SPEED_100) || (dp->duplex != DUPLEX_FULL)) {
				if (!dp->autoneg) {
					set_bit(CH397_LINK_CHG, &dp->flags);
					queue_delayed_work(dp->wq, &dp->schedule_work,
							   msecs_to_jiffies(CH397_WORK_DELAY));
				}
			}
		} else {
			set_bit(CH397_CHECK_MAC, &dp->flags);
			queue_delayed_work(dp->wq, &dp->schedule_work,
							   msecs_to_jiffies(CH397_WORK_DELAY));
		}
	}
}

static int ch397_link_reset(struct usbnet *dev)
{
	struct ethtool_cmd ecmd = { .cmd = ETHTOOL_GSET };
	struct ch397_common_private *dp = dev->driver_priv;
	u32 speed;
	__le32 value;
	int err;

	if (dp->hung)
		return -ENODEV;

	mii_check_media(&dev->mii, 1, 1);
	mii_ethtool_gset(&dev->mii, &ecmd);
	speed = ethtool_cmd_speed(&ecmd);

	err = ch397_read(dev, CH397_USB_RD_REG, CH397_ETH_MAC_CFG, 4, &value);
	if (err < 0) {
		netdev_err(dev->net, "Error getting mac configure value.\n");
		return err;
	}

	if (speed == SPEED_100)
		value |= CH397_MEDIUM_PS;
	else
		value &= ~CH397_MEDIUM_PS;

	if (ecmd.duplex == DUPLEX_FULL)
		value |= CH397_MEDIUM_FD;
	else
		value &= ~CH397_MEDIUM_FD;

	value |= CH397_FLOWCTRL_EN;
	value &= ~ch397_profile(dev)->mac_cfg_clear;

	if (ch397_has_fw_cmds(dev)) {
		err = ch397_write(dp->dev, CH397_WR_ETH_MACCFG, value, 0, NULL);
		if (err < 0) {
			netdev_err(dp->dev->net, "%s, Error setting mac-configure value.\n", __func__);
			return err;
		}
	} else {
		err = ch397_write(dp->dev, CH397_USB_WR_REG, CH397_ETH_MAC_CFG, 4, &value);
		if (err < 0) {
			netdev_err(dp->dev->net, "%s, Error setting mac configure value.\n", __func__);
			return err;
		}
	}

	dp->presvd_mac_cfg = value;
	dp->tx_shift = dp->shift_tbl && speed == SPEED_100;

	netdev_dbg(dev->net, "link_reset() speed: %u duplex: %d\n", ethtool_cmd_speed(&ecmd), ecmd.duplex);

	return 0;
}

static const struct driver_info ch397_info = {
	.description = "WCH CH397 USB2.0 Ethernet",
	.flags = FLAG_ETHER | FLAG_LINK_INTR | FLAG_MULTI_PACKET,
	.bind = ch397_bind,
	.unbind = ch397_unbind,
	.rx_fixup = ch397_rx_fixup,
	.tx_fixup = ch397_tx_fixup,
	.status = ch397_status,
	.link_reset = ch397_link_reset,
	.reset = ch397_link_reset,
};

static const struct driver_info ch397_e396_info = {
	.description = "WCH 1a86:e396 USB2.0 Ethernet",
	.flags = FLAG_ETHER | FLAG_LINK_INTR | FLAG_MULTI_PACKET,
	.bind = ch397_bind,
	.unbind = ch397_unbind,
	.rx_fixup = ch397_rx_fixup,
	.tx_fixup = ch397_tx_fixup,
	.status = ch397_status,
	.link_reset = ch397_link_reset,
	.reset = ch397_link_reset,
	.data = (unsigned long)&ch397_e396_profile,
};

static int ch397_probe(struct usb_interface *intf, const struct usb_device_id *id)
{
	struct usb_device *udev = interface_to_usbdev(intf);

	if (udev->actconfig->desc.bConfigurationValue != 1) {
		usb_driver_set_configuration(udev, 1);
		return -ENODEV;
	}

	printk(KERN_INFO "ch397 device probe, driver version: %s\n", VERSION_DESC);

	return usbnet_probe(intf, id);
}

static const struct usb_device_id ch397_ids[] = {
	{
		USB_DEVICE_INTERFACE_CLASS(0x1a86, 0x5397, USB_CLASS_VENDOR_SPEC), /* ch397 chip */
		.driver_info = (unsigned long)&ch397_info,
	},

	{
		USB_DEVICE(0x1a86, 0x5397), /* ch397 chip */
		.driver_info = (unsigned long)&ch397_info,
	},

	{
		USB_DEVICE_INTERFACE_CLASS(0x1a86, 0x5396, USB_CLASS_VENDOR_SPEC), /* ch396 chip */
		.driver_info = (unsigned long)&ch397_info,
	},

	{
		USB_DEVICE(0x1a86, 0x5396), /* ch396 chip */
		.driver_info = (unsigned long)&ch397_info,
	},

	{
		USB_DEVICE_INTERFACE_CLASS(0x1a86, 0x5395, USB_CLASS_VENDOR_SPEC), /* ch339 chip */
		.driver_info = (unsigned long)&ch397_info,
	},

	{
		USB_DEVICE(0x1a86, 0x5395), /* ch339 chip */
		.driver_info = (unsigned long)&ch397_info,
	},

	{
		USB_DEVICE_INTERFACE_CLASS(0x1a86, 0x5394, USB_CLASS_VENDOR_SPEC), /* ch336 chip */
		.driver_info = (unsigned long)&ch397_info,
	},

	{
		USB_DEVICE(0x1a86, 0x5394), /* ch336 chip */
		.driver_info = (unsigned long)&ch397_info,
	},

	/*
	 * Vendor-class interface only. The USB core would pick config 2 (CDC-ECM,
	 * cdc_ether); ch397_cfgselector_driver below asks it for config 1 instead.
	 */
	{
		USB_DEVICE_INTERFACE_CLASS(0x1a86, 0xe396, USB_CLASS_VENDOR_SPEC),
		.driver_info = (unsigned long)&ch397_e396_info,
	},

	{},
};

MODULE_DEVICE_TABLE(usb, ch397_ids);

static struct usb_driver ch397_driver = {
	.name = "usb_ch397",
	.id_table = ch397_ids,
	.probe = ch397_probe,
	.disconnect = usbnet_disconnect,
	.suspend = usbnet_suspend,
	.resume = usbnet_resume,
	.disable_hub_initiated_lpm = 1,
};

#if (LINUX_VERSION_CODE >= KERNEL_VERSION(6, 8, 0))
#define CH397_CFGSELECTOR
/*
 * 1a86:e396 has three configurations: 1 vendor, 2 CDC-ECM, 3 CDC-NCM. The USB
 * core picks 2, and this firmware drops off the bus when the configuration is
 * changed afterwards. So have the core select the vendor configuration first,
 * the way r8152 does.
 */
static const struct usb_device_id ch397_cfgselector_ids[] = {
	{ USB_DEVICE(0x1a86, 0xe396) },
	{},
};
MODULE_DEVICE_TABLE(usb, ch397_cfgselector_ids);

static unsigned long ch397_cfgselector_since;	/* jiffies when the selector was registered */

static int ch397_cfgselector_choose_configuration(struct usb_device *udev)
{
	int i;

	/*
	 * A device that was connected before the selector registered has already
	 * been given the core's choice (at boot, or when the module is loaded with
	 * adapters plugged in). The firmware is only stable when the vendor
	 * configuration is the first one after a restart, so restart the chip
	 * with the vendor's own reset request; it re-enumerates and comes back
	 * here as a new device. Until then the core's choice stands.
	 */
	if (time_before(udev->connect_time, ch397_cfgselector_since)) {
		dev_info(&udev->dev, "configured before this driver loaded: restarting the chip\n");
		usb_control_msg(udev, usb_sndctrlpipe(udev, 0), CH397_RESET_CMD,
				USB_DIR_OUT | USB_TYPE_VENDOR | USB_RECIP_DEVICE, 4, 0, NULL, 0, 1000);
		return -ENODEV;
	}

	for (i = 0; i < udev->descriptor.bNumConfigurations; i++) {
		struct usb_host_config *c = &udev->config[i];

		if (c->desc.bNumInterfaces &&
		    c->intf_cache[0]->altsetting->desc.bInterfaceClass == USB_CLASS_VENDOR_SPEC)
			return c->desc.bConfigurationValue;
	}

	return -ENODEV;	/* the core falls back to its own choice */
}

static struct usb_device_driver ch397_cfgselector_driver = {
	.name = "usb_ch397-cfgselector",
	.choose_configuration = ch397_cfgselector_choose_configuration,
	.id_table = ch397_cfgselector_ids,
	.generic_subclass = 1,
};
#endif

static int __init ch397_init(void)
{
	int ret;

#ifdef CH397_CFGSELECTOR
	ch397_cfgselector_since = jiffies;
	ret = usb_register_device_driver(&ch397_cfgselector_driver, THIS_MODULE);
	if (ret)
		return ret;
#endif
	ret = usb_register(&ch397_driver);
#ifdef CH397_CFGSELECTOR
	if (ret)
		usb_deregister_device_driver(&ch397_cfgselector_driver);
#endif
	return ret;
}

static void __exit ch397_exit(void)
{
	usb_deregister(&ch397_driver);
#ifdef CH397_CFGSELECTOR
	usb_deregister_device_driver(&ch397_cfgselector_driver);
#endif
}

module_init(ch397_init);
module_exit(ch397_exit);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_VERSION(VERSION_DESC);
MODULE_LICENSE("GPL");
