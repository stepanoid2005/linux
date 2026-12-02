/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * T6030 (Apple M3 Pro) system suspend-to-RAM profile. Included by sleep.c.
 *
 * Modeled on sleep-t8122.h (M3 generation) and traced write-for-write against
 * macOS 27.2 on J516s under aura's hypervisor (t29-mac-t331cap-8B9ClHbz,
 * first commit write rec 1398193 t=0x38a44b6535, recommits 1398197/1398242;
 * wake recs 1398251..1402320), plus ref/t6030-cpm-commit-state-macos-vs-linux.tsv
 * (mac-cpm-1) and ref/t6030-macos-wake-ps-order.tsv.
 */

static void t6030_t336_map(void);
static bool t336_on(void);
static void t6030_t336_at_display_off(struct apple_sleep *s);
static void t6030_t336_at_commit(struct apple_sleep *s);

static void t6030_t339_slc_off(void);
static void t6030_t339_slc_on(struct apple_sleep *s);
static void t6030_t336_undo(struct apple_sleep *s);

#include "sleep-t6030-b24-tables.h"
#include "sleep-t6030-b25-tables.h"
#include "sleep-t6030-gp-wake.h"

/* What the wake puts back: each word B25 lowered, as read just before */
static u32 t336_saved[ARRAY_SIZE(t336_lower_order)];
static u32 t336_lowered;
static u32 t336_extra_saved[ARRAY_SIZE(t336_all)];
static DECLARE_BITMAP(t336_extra_lowered, ARRAY_SIZE(t336_all));

/* ============================================================================
 * T6030 register offsets and constants
 * ============================================================================
 */
#define T6030_PS_GPIO			0x120
#define T6030_PS_AP_TMM			0x1a8
#define T6030_PS_SIO			0x1b8
#define T6030_PS_DISP_SYS		0x1c0
#define T6030_PS_SIO_CPU		0x1d0
#define T6030_PS_I2C6			0x220
#define T6030_PS_DISP_FE		0x258
#define T6030_PS_SPI2			0x270
#define T6030_PS_DISPEXT0_SYS		0x3b8
#define T6030_PS_DISPEXT1_SYS		0x3c0
#define T6030_PS_DISPEXT0_FE		0x3d8
#define T6030_PS_DISPEXT0_CPU		0x3e0
#define T6030_PS_DISPEXT1_FE		0x3f0
#define T6030_PS_DISPEXT1_CPU		0x3f8
#define T6030_PS_PMP			0x4c8
#define T6030_PS_PMS_SRAM		0x4d0
#define T6030_PS_ATC0_COMMON		0x4e0
#define T6030_PS_APCIE_GP		0x500
#define T6030_PS_ANS			0x510
#define T6030_PS_APCIE_SYS_GP		0x558
#define T6030_PS_APCIE_ST		0x568
#define T6030_PS_APCIE_SYS_ST		0x5b0
#define T6030_PS_APCIE_PHY_SW		0x5b8
#define T6030_PS_SEP			0xc00
#define T6030_PS_DISP_CPU		0x10000

#define T6030_AON_NUB_GPIO		0x098
#define T6030_AON_NUB_FABRIC		0x0a0
#define T6030_AON_ATC0_USB_AON		0x0b8
#define T6030_AON_ATC0_USB		0x0d8

#define T6030_CLUSTER_E			0x0
#define T6030_CLUSTER_P			0x4
#define T6030_CLLT_SLEEP		0x24
#define T6030_RECOMMIT_US		157

#define T6030_PWRGATE_E_CLUSTER		0x0
#define T6030_PWRGATE_P_CLUSTER		0x60
#define T6030_PWRGATE_ENABLE		BIT(31)
#define T6030_PWRGATE_DISPEXT1		0x16ec
#define T6030_PWRGATE_DISPEXT1_OFF	3

#define T6030_BLK_PS_GPU		13
#define T6030_PS_GPU_AFR		0x100
#define T6030_PS_GPU_AFR_ON		0x0f00000f
#define T6030_PS_GPU_AFR_AUTO		0x1f00000f
#define T6030_BLOCKS			24
#define T6030_NOTE_DRY_RUN		0x31

/*
 * SPMI / PMU chapelL1 (USID 0xb) registers (HV recs 3830..3867, 1397240..1397380,
 * 1398200..1398236)
 */
#define T6030_SPMI_EXT_WRITEL		0x30
#define T6030_SPMI_EXT_READL		0x38
#define T6030_SPMI_RX_EMPTY		BIT(24)
#define T6030_SPMI_DONE			BIT(0)
#define T6030_SPMI_MASK(n)		(0x20 + 4 * (n))
#define T6030_SPMI_ACK(n)		(0x60 + 4 * (n))
#define T6030_SPMI_POLL_US		1000
#define T6030_SPMI_A0_ENTRY_ACK3	BIT(1)
#define T6030_SPMI_WAKE_ACK0		BIT(2)
#define T6030_SPMI_WAKE_MASK0		BIT(12)
#define T6030_SPMI_A0_WAKE_ACK2		BIT(25)
#define T6030_SPMI_A0_WAKE_MASK2	BIT(31)

#define T6030_RTC_CTL			0x2000
#define T6030_RTC_CTL_ARMED		BIT(6)
#define T6030_RTC_CTL_FIRED		BIT(1)
#define T6030_RTC_COUNTER		0x2002
#define T6030_RTC_COMPARE		0x2008
#define T6030_RTC_MASK			0x200e

#define T6030_WAKE_MASK			0x08
#define T6030_WAKE_STATUS		0x24
#define T6030_WAKE_WORDS		7
#define T6030_WAKE_LAST_BITS		GENMASK(24, 0)
#define T6030_WAKE_RTC_WORD		4
#define T6030_WAKE_RTC_BIT		BIT(31)
#define T6030_LAST_I2C6			0x3f0

/* PTD request lifecycle (HV recs 1391237, 1394780, 1396840, 1397214, 1399116) */
#define T6030_PTD_READ_PA		0x3503c1000ULL
#define T6030_PTD_TGT_READ		0x180
#define T6030_PTD_ACTUAL		0x1c0
#define T6030_PTD_UPDATE_PA		0x3503d0000ULL
#define T6030_PTD_REQUEST		0x8c0
#define T6030_PTD_DVFS0			0x900
#define T6030_PTD_DVFS0_VOTE		(BIT_ULL(61) | 1)
#define T6030_PTD_CTRL_PA		0x3503d8000ULL
#define T6030_PTD_SLEEP_CTRL		0x328
#define T6030_PTD_SLEEP_CTRL_ENTRY	0x80000
#define T6030_MASK_AT_PMVC		0x10040ULL
#define T6030_MASK_LATE			0x10000ULL
#define T6030_PTD_ACK_US		50000
#define T6030_MASK_LATE_TO_SLPA_US	1036600
#define T6030_LAST_DVFS0_TO_SLPA_US	(15200 + 4200)
#define T6030_LATE_TO_SLPA_US		15200

/* PMP mailbox & DART-SEP / DART-MTP quiesce (HV recs 1394928..1394932, 1397438..1397487) */
#define T6030_PMP_MBOX_PA		0x350c08000ULL
#define T6030_MBOX_A2I_CONTROL		0x110
#define T6030_MBOX_I2A_CONTROL		0x114
#define T6030_MBOX_CONTROL_FULL		BIT(16)
#define T6030_MBOX_CONTROL_EMPTY	BIT(17)
#define T6030_MBOX_I2A_IRQ		BIT(0)
#define T6030_MBOX_A2I_SEND0		0x800
#define T6030_MBOX_A2I_SEND1		0x808
#define T6030_MBOX_I2A_RECV0		0x830
#define T6030_MBOX_I2A_RECV1		0x838
#define T6030_RTKIT_MGMT_TYPE		GENMASK_ULL(59, 52)
#define T6030_RTKIT_SET_IOP_PWR		0x6
#define T6030_RTKIT_SET_IOP_PWR_ACK	0x7
#define T6030_RTKIT_SET_AP_PWR		0xb
#define T6030_RTKIT_PWR_IDLE		0x201
#define T6030_PMP_ACK_US		10000
#define T6030_PMP_DRAIN			32
#define T6030_PMP_TO_SRAM_US		10680

#define T6030_DART_SEP_PA		0x29cac0000ULL
#define T6030_DART_ERROR		0x100
#define T6030_DART_ERROR_MASK		0x104
#define T6030_DART_704			0x704
#define T6030_DART_SEP_ERROR_MACOS	0x10000000
#define T6030_DART_MTP_ERROR_MACOS	0x10100000

/* GP PCIe PHY park & clock off (HV recs 1397517..1397556) */
#define T6030_GP_PHY_CTRL		0x0
#define T6030_GP_PHY_CFG		0x4
#define T6030_GP_PHYIP_6C		0x6c
#define T6030_GP_PHYIP_7C		0x7c
#define T6030_GP_AXI2AF_600		0x600
#define T6030_GP_CLK_CTRL		0x0
#define T6030_GP_CLK_BUSY		BIT(31)
#define T6030_GP_POLL_US		1000

/* CPM (ref/t6030-cpm-commit-state-macos-vs-linux.tsv, mac-cpm-1) */
#define T6030_CPM_E_PA			0x210e40000ULL
#define T6030_CPM_P_PA			0x211e40000ULL
#define T6030_CPM_SIZE			0xc000
#define T6030_CPM_CNT0			0x8000
#define T6030_CPM_CNT1			0x8008
#define T6030_CPM_CTL			0x8080
#define T6030_CPM_ENA			0x40f8
#define T6030_CPM_B63_0			0x8400
#define T6030_CPM_B63_1			0x8408
#define T6030_CPM_B63_2			0x0270
#define T6030_CPM_B63_3			0x0250
#define T6030_CPM_TABLE			0x4018
#define T6030_CPM_TABLE_STRIDE		0x10
#define T6030_CPM_CFG			0x4180
#define T6030_CPM_CFG_ON		3
#define T6030_CPM_B63			BIT_ULL(63)

/* CPU cache / WFI sysregs (M3 generation, matching sleep-t8122.h) */
#define T6030_HID4			sys_reg(3, 0, 15, 4, 0)
#define T6030_EHID4			sys_reg(3, 0, 15, 4, 1)
#define T6030_HID4_DISABLE_DC_MVA	BIT_ULL(11)
#define T6030_HID4_DISABLE_DC_SW_L2	BIT_ULL(44)
#define T6030_HID4_DC_MASK		(T6030_HID4_DISABLE_DC_MVA | T6030_HID4_DISABLE_DC_SW_L2)
#define T6030_MPIDR_PCORE		BIT_ULL(16)
#define T6030_CYC_OVRD			sys_reg(3, 5, 15, 5, 0)
#define T6030_CYC_OVRD_WFI_MODE		GENMASK_ULL(25, 24)
#define T6030_CYC_OVRD_DISABLE_WFI_RET	BIT_ULL(0)

/* ============================================================================
 * DT register-sequence engine (apple,seq-prepare/notice/commit/wake-early/wake)
 * ============================================================================
 */
enum {
	T6030_OP_WRITE, T6030_OP_READ, T6030_OP_SET, T6030_OP_CLEAR, T6030_OP_REWRITE,
	T6030_OP_WAIT_SET, T6030_OP_WAIT_CLEAR, T6030_OP_WRITE16, T6030_OP_WRITE64_HI,
	T6030_OP_CLEAR64, T6030_OP_SET64, T6030_OP_READ64, T6030_OP_RESTORE, T6030_OP_RESTORE64,
	T6030_OP_IF_SAVED, T6030_OP_IF_SAVED64,
};

#define T6030_OP_KIND		GENMASK(7, 0)
#define T6030_OP_OPTIONAL	BIT(8)
#define T6030_OP_RESERVED	GENMASK(15, 9)
#define T6030_OP_TIMEOUT	GENMASK(31, 16)
#define T6030_OP_SPAN		T6030_OP_TIMEOUT

struct t6030_seq {
	const u32 *op;
	unsigned int n;
	u64 *saved;
	bool have_saved;
};

static unsigned int t6030_op_width(u32 kind)
{
	switch (kind) {
	case T6030_OP_WRITE16:
		return 2;
	case T6030_OP_WRITE ... T6030_OP_WAIT_CLEAR:
	case T6030_OP_RESTORE:
	case T6030_OP_IF_SAVED:
		return 4;
	case T6030_OP_WRITE64_HI ... T6030_OP_READ64:
	case T6030_OP_RESTORE64:
	case T6030_OP_IF_SAVED64:
		return 8;
	default:
		return 0;
	}
}

static bool t6030_op_saved(u32 kind)
{
	return kind >= T6030_OP_RESTORE && kind <= T6030_OP_IF_SAVED64;
}

static int t6030_op_check(const u32 *op, unsigned int i, unsigned int n, u32 size, bool saves)
{
	const u32 *e = &op[4 * i];
	u32 kind = FIELD_GET(T6030_OP_KIND, e[0]), span = FIELD_GET(T6030_OP_SPAN, e[0]);
	unsigned int width = t6030_op_width(kind);
	bool wait = kind == T6030_OP_WAIT_SET || kind == T6030_OP_WAIT_CLEAR;
	bool guard = kind == T6030_OP_IF_SAVED || kind == T6030_OP_IF_SAVED64;

	if (!width || size < width || e[2] > size - width || (e[2] % width) ||
	    (e[0] & T6030_OP_RESERVED))
		return -ERANGE;
	if (((e[0] & T6030_OP_OPTIONAL) && !wait) || (span && !wait && !guard))
		return -ERANGE;
	if (t6030_op_saved(kind) && !saves)
		return -ERANGE;
	if ((kind == T6030_OP_RESTORE || kind == T6030_OP_RESTORE64) && e[3])
		return -ERANGE;
	if (guard && (!span || span >= n - i))
		return -ERANGE;
	return 0;
}

static int t6030_seq_check_spans(const u32 *op, unsigned int n)
{
	unsigned int i, j;

	for (i = 0; i < n; i++) {
		u32 kind = FIELD_GET(T6030_OP_KIND, op[4 * i]);
		u32 end = i + FIELD_GET(T6030_OP_SPAN, op[4 * i]);

		if (kind != T6030_OP_IF_SAVED && kind != T6030_OP_IF_SAVED64)
			continue;
		for (j = i + 1; j <= end && j < n; j++) {
			u32 inner = FIELD_GET(T6030_OP_KIND, op[4 * j]);

			if ((inner == T6030_OP_IF_SAVED || inner == T6030_OP_IF_SAVED64) &&
			    j + FIELD_GET(T6030_OP_SPAN, op[4 * j]) > end)
				return -ERANGE;
		}
	}
	return 0;
}

static int t6030_seq_get(struct apple_sleep *s, const char *name, struct t6030_seq *seq,
			 u32 (*block_size)(struct apple_sleep *s, u32 b), bool saves)
{
	int len = of_property_count_u32_elems(s->dev->of_node, name);
	bool saved = false;
	unsigned int i;
	u32 *op;

	seq->n = 0;
	seq->saved = NULL;
	seq->have_saved = false;
	if (len <= 0)
		return 0;
	if (len % 4)
		return dev_err_probe(s->dev, -EINVAL, "%s: not in fours\n", name);
	op = devm_kcalloc(s->dev, len, sizeof(*op), GFP_KERNEL);
	if (!op)
		return -ENOMEM;
	if (of_property_read_u32_array(s->dev->of_node, name, op, len))
		return -EINVAL;
	for (i = 0; i < len / 4; i++) {
		u32 kind = FIELD_GET(T6030_OP_KIND, op[4 * i]);
		u32 size = t6030_op_width(kind) ? block_size(s, op[4 * i + 1]) : 0;

		if (t6030_op_check(op, i, len / 4, size, saves)) {
			dev_warn(s->dev, "%s: entry %u malformed or out of bounds\n", name, i);
			devm_kfree(s->dev, op);
			return -ERANGE;
		}
		saved |= t6030_op_saved(kind);
	}
	if (t6030_seq_check_spans(op, len / 4)) {
		dev_warn(s->dev, "%s: guard spans cross\n", name);
		devm_kfree(s->dev, op);
		return -ERANGE;
	}
	if (saved) {
		seq->saved = devm_kcalloc(s->dev, len / 4, sizeof(*seq->saved), GFP_KERNEL);
		if (!seq->saved)
			return -ENOMEM;
	}
	seq->op = op;
	seq->n = len / 4;
	return 0;
}

static void t6030_seq_save(void __iomem *const *blk, struct t6030_seq *seq)
{
	unsigned int i;

	for (i = 0; i < seq->n; i++) {
		const u32 *op = &seq->op[4 * i];
		u32 kind = FIELD_GET(T6030_OP_KIND, op[0]);

		if (!t6030_op_saved(kind))
			continue;
		if (t6030_op_width(kind) == 8)
			seq->saved[i] = readq(blk[op[1]] + op[2]);
		else
			seq->saved[i] = readl(blk[op[1]] + op[2]);
	}
	seq->have_saved = true;
}

static int t6030_seq_run_strict(void __iomem *const *blk, const struct t6030_seq *seq,
				bool commit)
{
	unsigned int i;
	u32 v;

	for (i = 0; i < seq->n; i++) {
		const u32 *op = &seq->op[4 * i];
		void __iomem *reg = blk[op[1]] + op[2];
		u32 ms = FIELD_GET(T6030_OP_TIMEOUT, op[0]) ?: 10;
		u32 span = FIELD_GET(T6030_OP_SPAN, op[0]);
		int ret = 0;

		switch (FIELD_GET(T6030_OP_KIND, op[0])) {
		case T6030_OP_WRITE:
			writel(op[3], reg);
			/* WD0 off, immediately before the AMCC way-mask clears. */
			if (commit && op[1] == 6 && op[2] == 0xc && !op[3])
				t6030_t339_slc_off();
			break;
		case T6030_OP_READ:
			readl(reg);
			break;
		case T6030_OP_SET:
			writel(readl(reg) | op[3], reg);
			break;
		case T6030_OP_CLEAR:
			writel(readl(reg) & ~op[3], reg);
			/* Read both AMCC0 status words twice after the final DCS step. */
			if ((int)op[1] == sleep_t338_dcs_blk &&
			    op[2] == 0x588 && op[3] == 0x10 && sleep_t338_amcc_blk >= 0 &&
			    blk[sleep_t338_amcc_blk]) {
				readq(blk[sleep_t338_amcc_blk] + 0x27068);
				readq(blk[sleep_t338_amcc_blk] + 0x27068);
				readq(blk[sleep_t338_amcc_blk] + 0x27070);
				readq(blk[sleep_t338_amcc_blk] + 0x27070);
			}
			break;
		case T6030_OP_REWRITE:
			writel(readl(reg), reg);
			break;
		case T6030_OP_WAIT_SET:
			ret = readl_poll_timeout_atomic(reg, v, (v & op[3]) == op[3], 1, ms * 1000);
			break;
		case T6030_OP_WAIT_CLEAR:
			ret = readl_poll_timeout_atomic(reg, v, !(v & op[3]), 1, ms * 1000);
			break;
		case T6030_OP_WRITE16:
			writew(op[3], reg);
			break;
		case T6030_OP_WRITE64_HI:
			writeq((u64)op[3] << 32, reg);
			break;
		case T6030_OP_CLEAR64:
			/* B25e: an AMCC plane's way: macOS reads the way's word before and after */
			if ((int)op[1] == sleep_t338_amcc_blk &&
			    (op[2] == 0x24000 || op[2] == 0x64000 || op[2] == 0xa4000) &&
			    hweight32(op[3]) == 1) {
				void __iomem *way = blk[op[1]] + op[2] + 0x1000 + 8 * __ffs(op[3]);

				readq(way);
				writeq(readq(reg) & ~(u64)op[3], reg);
				readq(way);
				break;
			}
			writeq(readq(reg) & ~(u64)op[3], reg);
			break;
		case T6030_OP_SET64:
			writeq(readq(reg) | op[3], reg);
			break;
		case T6030_OP_READ64:
			readq(reg);
			break;
		case T6030_OP_RESTORE:
			if (seq->have_saved)
				writel(seq->saved[i], reg);
			else
				ret = -ENODATA;
			break;
		case T6030_OP_RESTORE64:
			if (seq->have_saved)
				writeq(seq->saved[i], reg);
			else
				ret = -ENODATA;
			break;
		case T6030_OP_IF_SAVED:
		case T6030_OP_IF_SAVED64:
			if (!seq->have_saved)
				ret = -ENODATA;
			if (ret || !(seq->saved[i] & op[3]))
				i += span;
			break;
		}
		if (ret && !(op[0] & T6030_OP_OPTIONAL))
			return ret;
	}
	return 0;
}

/* ============================================================================
 * T337 PS Parity Tables (macOS commit state in t29-mac-t331cap-8B9ClHbz)
 * ============================================================================
 */

/* Every power word in "ps" that the J516s ADT's pmgr devices name */
static const u32 t6030_ps_all[] = {
	0x0, 0x8, 0x10, 0x18, 0x20, 0x28, 0x30, 0x38, 0x40, 0x48,
	0x50, 0x58, 0x60, 0x68, 0x108, 0x110, 0x118, 0x120, 0x138, 0x140,
	0x148, 0x150, 0x158, 0x160, 0x168, 0x170, 0x178, 0x180, 0x190, 0x1a8,
	0x1b8, 0x1c0, 0x1c8, 0x1d0, 0x1d8, 0x1e0, 0x1e8, 0x1f0, 0x1f8, 0x200,
	0x208, 0x210, 0x218, 0x220, 0x228, 0x230, 0x238, 0x240, 0x248, 0x250,
	0x258, 0x260, 0x268, 0x270, 0x278, 0x280, 0x288, 0x290, 0x298, 0x2a0,
	0x2a8, 0x2b0, 0x2b8, 0x2c0, 0x2c8, 0x2d0, 0x2d8, 0x2e0, 0x2e8, 0x2f0,
	0x2f8, 0x300, 0x308, 0x388, 0x390, 0x398, 0x3a0, 0x3a8, 0x3b0, 0x3b8,
	0x3c0, 0x3c8, 0x3d0, 0x3d8, 0x3e0, 0x3e8, 0x3f0, 0x3f8, 0x408, 0x490,
	0x498, 0x4a0, 0x4a8, 0x4b0, 0x4b8, 0x4c0, 0x4c8, 0x4d0, 0x4d8, 0x4e0,
	0x4e8, 0x4f0, 0x4f8, 0x500, 0x508, 0x510, 0x518, 0x520, 0x528, 0x530,
	0x538, 0x540, 0x548, 0x550, 0x558, 0x560, 0x568, 0x570, 0x578, 0x580,
	0x588, 0x590, 0x598, 0x5a0, 0x5a8, 0x5b0, 0x5b8, 0xc00, 0x4000, 0x4008,
	0x4010, 0x4018, 0x4020, 0x4028, 0x8000, 0x8008, 0x8010, 0x8018, 0x8020, 0xc000,
	0xc008, 0xc010, 0xc018, 0x10000,
};

static const u32 t6030_ps_aon_all[] = {
	0x0, 0x58, 0x60, 0x68, 0x70, 0x78, 0x88, 0x90, 0x98, 0xa0,
	0xa8, 0xb0, 0xb8, 0xc0, 0xc8, 0xd0, 0xd8, 0xe0, 0xe8, 0xf0,
};

/*
 * T337 parity — 14 domains Linux turns off that macOS keeps ON with AUTO_ENABLE
 * (HV recs 2571..2757, 4292). Never lower these; raise to target 0xf + bit 28.
 */
static const u32 t6030_ps_macos_on[] = {
	0x120,					/* GPIO      (rec 2571: 0x100000ff) */
	0x1f0, 0x210, 0x228, 0x230,		/* I2C0/4/7/8 (recs 2596..2631) */
	0x260,					/* SPI0      (rec 2661: 0x100000ff) */
	0x2a8, 0x2b0, 0x2b8, 0x2c0, 0x2c8, 0x2d0, /* UART1-6 (recs 2671..2696) */
	0x408,					/* DPTX_PHY  (rec 2757: 0x100000ff) */
	0x118,					/* DWI       (rec 4292: 0x1000000f) */
};

/*
 * T337 parity — 11 domains already ON where only AUTO_ENABLE (bit 28) differs:
 * 9 in "ps" (HV recs 2566..2804) and 2 in "ps-aon" (HV recs 2546, 2551).
 */
static const u32 t6030_ps_boot_auto[] = {
	0x110,	/* AIC      (rec 2566: 0x100000ff) */
	0x170,	/* SOC_DPE  (rec 2576: 0x100000ff) */
	0x238,	/* SPI_P    (rec 2636: 0x100000ff) */
	0x240,	/* UART_P   (rec 2641: 0x100000ff) */
	0x248,	/* AUDIO_P  (rec 2646: 0x100000ff) */
	0x2a0,	/* UART0    (rec 2666: 0x100000ff) */
	0x2e0,	/* DPA0     (rec 2701: 0x100000ff) */
	0x500,	/* APCIE_GP (rec 2792: 0x100000ff) */
	0x568,	/* APCIE_ST (rec 2804: 0x100000ff) */
};

static const u32 t6030_ps_aon_boot_auto[] = {
	T6030_AON_NUB_GPIO,	/* NUB_GPIO   (rec 2546: 0x100000ff) */
	T6030_AON_NUB_FABRIC,	/* NUB_FABRIC (rec 2551: 0x1f0000ff) */
};

/*
 * T337 parity — 25 domains macOS has OFF at commit (12 clock-gated 4->0 and 13 ON f->0),
 * in macOS's lowering order (HV recs 2868..55925). LW31/LW30/LS3/IOA3 are ON in macOS
 * (recs 2762..2787) and intentionally excluded.
 *
 * In ps-aon, ATC0_USB (0xd8, rec 3040) and ATC0_USB_AON (0xb8, rec 3053/1392021) lower
 * before their parent ATC0_COMMON (ps 0x4e0, rec 2878).
 */
static const u32 t6030_ps_aon_macos_off[] = {
	T6030_AON_ATC0_USB,	/* ATC0_USB     (rec 3040: 0x3f0 -> 0x300) */
	T6030_AON_ATC0_USB_AON,	/* ATC0_USB_AON (rec 3053/1392021 -> 0x300) */
	0x090,			/* NUB_OCLA     (rec 3057: 0x340 -> 0x200) */
	0x088,			/* NUB_SPI0     (rec 3060: 0x340 -> 0x200) */
};

static const u32 t6030_ps_macos_off[] = {
	0x4f8,					/* ATC3_COMMON   (rec 2868: 0x2300) */
	0x4e0,					/* ATC0_COMMON   (rec 2878: 0x23f0) */
	0x300, 0x2f8, 0x2f0, 0x2e8,		/* DPA4..1       (recs 2906..2918) */
	/* I2C5, FPWM2/1, AFT0, PMGR_SOC_OCLA (recs 2951..2977) */
	0x218, 0x1e8, 0x1e0, 0x190, 0x178,
	0x158, 0x150, 0x148, 0x140, 0x138,	/* PMS_FPWM4..0  (recs 2989..3005) */
	0x108,					/* MSG           (rec 3013: 0x340) */
	0x398, 0x390,				/* MCA3, MCA2    (recs 3621, 4202) */
	0x4e8, 0x4f0,				/* ATC1/2_COMMON (recs 46809, 55925) */
};

/*
 * Coprocessor/PHY power words lowered in macOS's exact two-write form:
 * SIO_CPU (recs 1397430/1397432), PMP (1397457/1397459), PMS_SRAM (1397465/1397467),
 * APCIE_PHY_SW (1397537/1397541).
 */
enum { T6030_LOWER_SIO_CPU, T6030_LOWER_PMP, T6030_LOWER_PMS_SRAM, T6030_LOWER_PHY };

static const u32 t6030_lowered[] = {
	T6030_PS_SIO_CPU, T6030_PS_PMP, T6030_PS_PMS_SRAM, T6030_PS_APCIE_PHY_SW,
};

static const u32 t6030_lowered_macos[][2] = {
	{ 0x0400004f, 0x04000340 },	/* SIO_CPU */
	{ 0x0f0f00ff, 0x0f0f03f0 },	/* PMP */
	{ 0x0000000f, 0x00000300 },	/* PMS_SRAM */
	{ 0x0400004f, 0x04000340 },	/* APCIE_PHY_SW */
};

/* SIO and SIO_CPU: apple,seq-commit clears AUTO_ENABLE (recs 1398169, 1398172) */
static const u32 t6030_auto_off[] = { T6030_PS_SIO, T6030_PS_SIO_CPU };

/*
 * macOS wake PS restore order (ref/t6030-macos-wake-ps-order.tsv, HV recs 1398340..1402808),
 * split around seq-wake and the SPMI notify mask restore.
 */
#define T6030_AON(offset)		(SLEEP_PS_WAKE_AON | (offset))

static const u32 t6030_ps_wake_early[] = {
	0xc00, T6030_AON(0x98), 0x110, 0x118, 0x120, 0x170, 0x1b8, 0x1f0, 0x210, 0x228, 0x230,
	0x238, 0x240, 0x248, 0x260, 0x2a0, 0x2a8, 0x2b0, 0x2b8, 0x2c0, 0x2c8, 0x2d0, 0x2e0,
	0x408, 0x500, 0x510, 0x558, 0x568, 0x5b0,
};

static const u32 t6030_ps_wake_mid[] = {
	0x5b8, 0x2d8, 0x308, 0x388, 0x390, 0x398, T6030_PS_PMS_SRAM, T6030_PS_PMP, 0x1d0,
};

static const u32 t6030_ps_wake_late[] = {
	0x3b8, 0x3d8, 0x3e0, 0x3c0, 0x3f0, 0x3f8, 0x1c0, 0x258, 0x10000, 0x1f8, 0x208, 0x200,
	0x270,
};

static const u32 t6030_ps_wake_order[] = {
	0xc00, 0x110, 0x118, 0x120, 0x170, 0x1b8, 0x1f0, 0x210, 0x228, 0x230, 0x238, 0x240,
	0x248, 0x260, 0x2a0, 0x2a8, 0x2b0, 0x2b8, 0x2c0, 0x2c8, 0x2d0, 0x2e0, 0x408, 0x500,
	0x510, 0x558, 0x568, 0x5b0,
	0x5b8, 0x2d8, 0x308, 0x388, 0x390, 0x398, 0x4d0, 0x4c8, 0x1d0,
	0x3b8, 0x3d8, 0x3e0, 0x3c0, 0x3f0, 0x3f8, 0x1c0, 0x258, 0x10000, 0x1f8, 0x208, 0x200,
	0x270,
};

static const u32 t6030_ps_aon_wake_order[] = { T6030_AON_NUB_GPIO };

static const struct apple_sleep_words t6030_wake_early_words = SLEEP_WORDS(t6030_ps_wake_early);
static const struct apple_sleep_words t6030_wake_mid_words = SLEEP_WORDS(t6030_ps_wake_mid);
static const struct apple_sleep_words t6030_wake_late_words = SLEEP_WORDS(t6030_ps_wake_late);

/* ============================================================================
 * Profile state (singleton, matching sleep-t8122.h)
 * ============================================================================
 */
#define T6030_MEM_PAGE			SZ_16K
#define T6030_MEM_PAGES			24
#define T6030_T14_PORTS			4
#define T6030_T14_WORDS			(3 * T6030_T14_PORTS)

struct t6030_ps_wake_sample {
	u32 before, saved, active, after;
	u32 us;
};

static struct t6030_sleep {
	void __iomem *blk[T6030_BLOCKS];
	u32 blk_size[T6030_BLOCKS];
	struct t6030_seq prepare, notice, commit, wake_early, wake;

	void __iomem *gp_phy, *gp_phy_ip, *gp_clkgen, *gp_axi2af;
	int gp_park_ret;

	void __iomem *ptd_read, *ptd_update, *ptd_ctrl;
	void __iomem *pmp_mbox, *mtp_dart, *dart_sep;
	void __iomem *cpm[2];

	void __iomem *mem_va[T6030_MEM_PAGES];
	u64 mem_page[T6030_MEM_PAGES];
	bool mem_configured;

	u32 notify_saved[2];
	bool notify_staged;
	u32 wake_saved[T6030_WAKE_WORDS];
	bool wake_masks_staged;
	u32 wake_pending[T6030_WAKE_WORDS];
	u32 wake_status[T6030_WAKE_WORDS];

	u32 rtc_arm_masks[T6030_WAKE_WORDS];
	u32 rtc_ap_before;
	u32 rtc_ap_after;
	u32 rtc_spmi_before;
	u32 rtc_spmi_after;
	u32 rtc_other_armed;
	bool rtc_proof_valid;

	u8 alarm_compare[4];
	bool alarm_valid;
	bool pmu_wake_pending;

	u32 gate_dispext1_saved;
	bool gate_dispext1_staged;

	u32 lowered_saved[ARRAY_SIZE(t6030_lowered)];
	unsigned int nlowered;
	struct t6030_ps_wake_sample pms_sram_wake, pmp_wake;
	u32 pmp_wake_timeout;
	bool pmp_wake_sampled;
	u32 auto_saved[ARRAY_SIZE(t6030_auto_off)];
	bool auto_staged;

	/* T337 PS parity save/restore buffers */
	u32 parity_on_saved[ARRAY_SIZE(t6030_ps_macos_on)];
	u32 parity_auto_saved[ARRAY_SIZE(t6030_ps_boot_auto)];
	u32 parity_aon_auto_saved[ARRAY_SIZE(t6030_ps_aon_boot_auto)];
	u32 parity_off_saved[ARRAY_SIZE(t6030_ps_macos_off)];
	u32 parity_aon_off_saved[ARRAY_SIZE(t6030_ps_aon_macos_off)];
	bool parity_staged;

	/* Post-commit ATC0..3 drop (t14_atc0) */
	u32 atc_saved[T6030_T14_WORDS];
	u16 atc_lowered;

	/* B24 regions */
	void __iomem *t335_va[8];
} t6030;

static struct apple_sleep_smc_policy t6030_smc_policy;

/* ============================================================================
 * Cache maintenance (HID4/EHID4 unblocked PoP/PoC, matching sleep-t8122.h)
 * ============================================================================
 */
static __always_inline u64 t6030_dc_unblock(void)
{
	bool pcore = read_cpuid_mpidr() & T6030_MPIDR_PCORE;
	u64 hid4 = pcore ? read_sysreg_s(T6030_HID4) : read_sysreg_s(T6030_EHID4);

	if (hid4 & T6030_HID4_DC_MASK) {
		if (pcore)
			write_sysreg_s(hid4 & ~T6030_HID4_DC_MASK, T6030_HID4);
		else
			write_sysreg_s(hid4 & ~T6030_HID4_DC_MASK, T6030_EHID4);
		isb();
	}
	return hid4;
}

static __always_inline void t6030_dc_reblock(u64 hid4)
{
	if (!(hid4 & T6030_HID4_DC_MASK))
		return;
	if (read_cpuid_mpidr() & T6030_MPIDR_PCORE)
		write_sysreg_s(hid4, T6030_HID4);
	else
		write_sysreg_s(hid4, T6030_EHID4);
	isb();
}

static void t6030_clean_range(unsigned long start, unsigned long end)
{
	unsigned long line = 4UL << ((read_cpuid_cachetype() >> CTR_EL0_DminLine_SHIFT) & 0xf);
	unsigned int dpb = cpuid_feature_extract_unsigned_field(read_sysreg(id_aa64isar1_el1),
								ID_AA64ISAR1_EL1_DPB_SHIFT);
	unsigned long addr = start & ~(line - 1);

	if (dpb >= 2) {
		for (; addr < end; addr += line)
			asm volatile("sys #3, c7, c13, #1, %0" : : "r"(addr) : "memory");
	} else if (dpb >= 1) {
		for (; addr < end; addr += line)
			asm volatile("sys #3, c7, c12, #1, %0" : : "r"(addr) : "memory");
	} else {
		for (; addr < end; addr += line)
			asm volatile("dc civac, %0" : : "r"(addr) : "memory");
	}
	dsb(sy);
}

static __always_inline void t6030_clean_all_levels(void)
{
	u64 clidr, ccidx, lvl, ctype, ccsidr, lshift, way, mset, wshift, set, tmp;

	asm volatile(
		"dsb sy\n\t"
		"mrs %[clidr], clidr_el1\n\t"
		"mrs %[ccidx], id_aa64mmfr2_el1\n\t"
		"ubfx %[ccidx], %[ccidx], #20, #4\n\t"
		"mov %[lvl], #0\n\t"
		"1:\n\t"
		"cmp %[lvl], #7\n\t"
		"b.hs 5f\n\t"
		"add %[tmp], %[lvl], %[lvl], lsl #1\n\t"
		"lsr %[ctype], %[clidr], %[tmp]\n\t"
		"and %[ctype], %[ctype], #7\n\t"
		"cbz %[ctype], 5f\n\t"
		"cmp %[ctype], #2\n\t"
		"b.lo 4f\n\t"
		"cmp %[ctype], #4\n\t"
		"b.hi 4f\n\t"
		"lsl %[tmp], %[lvl], #1\n\t"
		"msr csselr_el1, %[tmp]\n\t"
		"isb\n\t"
		"mrs %[ccsidr], ccsidr_el1\n\t"
		"and %[lshift], %[ccsidr], #7\n\t"
		"add %[lshift], %[lshift], #4\n\t"
		"cbnz %[ccidx], 20f\n\t"
		"ubfx %[way], %[ccsidr], #3, #10\n\t"
		"ubfx %[mset], %[ccsidr], #13, #15\n\t"
		"b 21f\n\t"
		"20:\n\t"
		"ubfx %[way], %[ccsidr], #3, #21\n\t"
		"ubfx %[mset], %[ccsidr], #32, #24\n\t"
		"21:\n\t"
		"clz %w[wshift], %w[way]\n\t"
		"2:\n\t"
		"mov %[set], %[mset]\n\t"
		"lsl %[ctype], %[way], %[wshift]\n\t"
		"orr %[ctype], %[ctype], %[lvl], lsl #1\n\t"
		"3:\n\t"
		"lsl %[tmp], %[set], %[lshift]\n\t"
		"orr %[tmp], %[ctype], %[tmp]\n\t"
		"dc csw, %[tmp]\n\t"
		"subs %[set], %[set], #1\n\t"
		"b.ge 3b\n\t"
		"subs %[way], %[way], #1\n\t"
		"b.ge 2b\n\t"
		"dsb sy\n\t"
		"4:\n\t"
		"add %[lvl], %[lvl], #1\n\t"
		"b 1b\n\t"
		"5:\n\t"
		"msr csselr_el1, xzr\n\t"
		"dsb sy\n\t"
		"isb\n\t"
		: [clidr] "=&r"(clidr), [ccidx] "=&r"(ccidx), [lvl] "=&r"(lvl),
		  [ctype] "=&r"(ctype), [ccsidr] "=&r"(ccsidr), [lshift] "=&r"(lshift),
		  [way] "=&r"(way), [mset] "=&r"(mset), [wshift] "=&r"(wshift),
		  [set] "=&r"(set), [tmp] "=&r"(tmp)
		:
		: "cc", "memory");
}

static bool t6030_va_mapped(unsigned long addr)
{
	pgd_t *pgdp = pgd_offset_k(addr);
	p4d_t *p4dp;
	pud_t *pudp, pud;
	pmd_t *pmdp, pmd;

	if (pgd_none(READ_ONCE(*pgdp)) || pgd_bad(READ_ONCE(*pgdp)))
		return false;
	p4dp = p4d_offset(pgdp, addr);
	if (p4d_none(READ_ONCE(*p4dp)) || p4d_bad(READ_ONCE(*p4dp)))
		return false;
	pudp = pud_offset(p4dp, addr);
	pud = READ_ONCE(*pudp);
	if (pud_none(pud))
		return false;
	if (pud_leaf(pud))
		return pud_valid(pud);
	if (pud_bad(pud))
		return false;
	pmdp = pmd_offset(pudp, addr);
	pmd = READ_ONCE(*pmdp);
	if (pmd_none(pmd))
		return false;
	if (pmd_leaf(pmd))
		return pmd_valid(pmd);
	if (pmd_bad(pmd))
		return false;
	return pte_valid(READ_ONCE(*pte_offset_kernel(pmdp, addr)));
}

struct t6030_run {
	unsigned long start, end;
};

static void t6030_run_add(struct t6030_run *r, unsigned long va)
{
	if (r->start && va == r->end) {
		r->end += PAGE_SIZE;
		return;
	}
	if (r->start)
		t6030_clean_range(r->start, r->end);
	r->start = va;
	r->end = va + PAGE_SIZE;
}

static void t6030_run_end(struct t6030_run *r)
{
	if (r->start)
		t6030_clean_range(r->start, r->end);
	r->start = 0;
}

static void t6030_clean_obj(const void *p, size_t size)
{
	if (p && size)
		t6030_clean_range((unsigned long)p, (unsigned long)p + size);
}

static void t6030_sleep_clean_ram(void)
{
	struct t6030_run run = {};
	struct memblock_region *reg;
	unsigned long va;
	u64 hid4 = t6030_dc_unblock();

	for_each_mem_region(reg) {
		unsigned long pfn = PFN_UP(reg->base), end = PFN_DOWN(reg->base + reg->size);

		if (memblock_is_nomap(reg))
			continue;
		while (pfn < end) {
			struct page *page;
			unsigned long nr = 1;

			if (!pfn_valid(pfn)) {
				t6030_run_end(&run);
				pfn++;
				continue;
			}
			page = pfn_to_page(pfn);
			if (PageBuddy(page)) {
				unsigned long order = page_private(page);

				if (order <= MAX_PAGE_ORDER && IS_ALIGNED(pfn, 1UL << order))
					nr = min(1UL << order, end - pfn);
				t6030_run_end(&run);
				pfn += nr;
				continue;
			}
			va = (unsigned long)page_address(page);
			if (!PageOffline(page) && va && t6030_va_mapped(va))
				t6030_run_add(&run, va);
			else
				t6030_run_end(&run);
			pfn++;
		}
		t6030_run_end(&run);
	}
	for (va = (unsigned long)_text & PAGE_MASK; va < PAGE_ALIGN((unsigned long)_end);
	     va += PAGE_SIZE) {
		if (t6030_va_mapped(va))
			t6030_run_add(&run, va);
		else
			t6030_run_end(&run);
	}
	t6030_run_end(&run);
	t6030_dc_reblock(hid4);
}

static void t6030_sleep_clean(struct apple_sleep *s)
{
	const struct apple_sleep_soc *soc = s->soc;
	unsigned int i, stash_n = mpidr_hash_size();
	size_t pcpu = __per_cpu_end - __per_cpu_start;
	u64 hid4 = t6030_dc_unblock();

	t6030_clean_range((unsigned long)_sdata, (unsigned long)_end);
	for_each_possible_cpu(i)
		t6030_clean_obj(__per_cpu_start + per_cpu_offset(i), pcpu);
	t6030_clean_obj(task_stack_page(current), THREAD_SIZE);
	t6030_clean_obj(current, sizeof(*current));
	t6030_clean_obj(s, sizeof(*s));
	t6030_clean_obj(s->ps_commit, soc->ps_all.count * sizeof(*s->ps_commit));
	t6030_clean_obj(s->ps_aon_commit, soc->ps_aon_all.count * sizeof(*s->ps_aon_commit));
	if (s->pins_saved && s->npins)
		t6030_clean_obj(s->pins_saved, s->npins * sizeof(*s->pins_saved));
	if (s->pins_skip && s->npins)
		t6030_clean_obj(s->pins_skip,
				BITS_TO_LONGS(s->npins) * sizeof(*s->pins_skip));
	for (i = 0; i < 2; i++) {
		const struct t6030_seq *seq = i ? &t6030.wake : &t6030.wake_early;

		t6030_clean_obj(seq->op, 4 * seq->n * sizeof(*seq->op));
		if (seq->saved)
			t6030_clean_obj(seq->saved, seq->n * sizeof(*seq->saved));
	}
	t6030_clean_obj(&t6030, sizeof(t6030));
	if (sleep_save_stash) {
		t6030_clean_obj(sleep_save_stash, stash_n * sizeof(*sleep_save_stash));
		for (i = 0; i < stash_n; i++)
			t6030_clean_obj((void *)READ_ONCE(sleep_save_stash[i]),
					sizeof(struct sleep_stack_data));
	}
	t6030_clean_obj(&sleep_save_stash, sizeof(sleep_save_stash));
	t6030_clean_obj(&mpidr_hash, sizeof(mpidr_hash));
	t6030_clean_obj(s->mbox, sizeof(*s->mbox));
	t6030_clean_all_levels();
	t6030_dc_reblock(hid4);
}

/* ============================================================================
 * SPMI / PMU helpers (chapelL1 USID 0xb, HV recs 3830..3867, 1397240..1398236)
 * ============================================================================
 */
static int t6030_spmi_xfer(void __iomem *spmi, u8 usid, u32 mask, u8 opcode, u16 address,
			   const u8 *wr, u8 *rd, unsigned int len)
{
	u8 command = opcode | (len - 1);
	unsigned int i, n;
	u32 value, data;
	int ret = 0;

	if (!len || len > 8 || !!wr == !!rd)
		return -EINVAL;
	readl(spmi + SPMI_STATUS);
	writel(mask, spmi + SPMI_NOTIFY_ENABLE);
	writel((u32)address << 16 | SPMI_CMD_ACTIVE | (u32)usid << 8 | command,
	       spmi + SPMI_CMD);
	for (i = 0; wr && i < len; i += 4) {
		data = 0;
		for (n = 0; n < min(4U, len - i); n++)
			data |= (u32)wr[i + n] << (8 * n);
		writel(data, spmi + SPMI_CMD);
	}
	if (!readl_poll_timeout_atomic(spmi + SPMI_NOTIFY_ACK, value,
				       value & T6030_SPMI_DONE, 1, T6030_SPMI_POLL_US))
		writel(T6030_SPMI_DONE, spmi + SPMI_NOTIFY_ACK);
	if (readl_poll_timeout_atomic(spmi + SPMI_STATUS, value,
				      !(value & T6030_SPMI_RX_EMPTY), 1, T6030_SPMI_POLL_US))
		return -ETIMEDOUT;
	value = readl(spmi + SPMI_REPLY);
	if ((value & 0xff) != command || ((value >> 8) & 0x7f) != usid ||
	    (wr && !(value & SPMI_CMD_ACTIVE)))
		ret = -EIO;
	for (i = 0; !ret && rd && i < len; i += 4) {
		if (readl(spmi + SPMI_STATUS) & T6030_SPMI_RX_EMPTY) {
			ret = -EIO;
			break;
		}
		data = readl(spmi + SPMI_REPLY);
		for (n = 0; n < min(4U, len - i); n++)
			rd[i + n] = data >> (8 * n);
	}
	for (i = 0; i < SPMI_DRAIN_MAX && !(readl(spmi + SPMI_STATUS) & T6030_SPMI_RX_EMPTY); i++)
		readl(spmi + SPMI_REPLY);
	return ret;
}

static int t6030_pmu_xfer(struct apple_sleep *s, u32 mask, u8 opcode, u16 address,
			  const u8 *wr, u8 *rd, unsigned int len)
{
	return t6030_spmi_xfer(s->spmi, s->soc->pmu_usid, mask, opcode, address, wr, rd, len);
}

/* HV recs 3830, 3849, 3867: clear boot stage latch 0xf803 and 0xf808 (4 bytes) at probe */
static void t6030_last_pmu_boot(struct apple_sleep *s)
{
	u32 runtime = readl(s->spmi + SPMI_NOTIFY_ENABLE);
	u8 v = 0, zero[4] = {};

	t6030_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_READL, 0xf803, NULL, &v, 1);
	t6030_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_WRITEL, 0xf803, zero, NULL, 1);
	t6030_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_WRITEL, 0xf808, zero, NULL, 4);
	writel(runtime, s->spmi + SPMI_NOTIFY_ENABLE);
	dev_info(s->dev, "T6030: PMU 0xf803 was %#x, cleared with 0xf808\n", v);
}

/* HV recs 1397258..1397380 (entry) & 1401910..1401960 (wake): seven latched PMU status reads */
static void t6030_last_pmu_reads(struct apple_sleep *s)
{
	static const struct { u16 reg; u8 len; } reads[] = {
		{ 0xf801, 1 }, { 0xf808, 4 }, { 0xf802, 1 }, { 0xf818, 1 },
		{ 0xf819, 2 }, { 0xf800, 1 }, { 0xf81f, 1 },
	};
	u32 runtime = readl(s->spmi + SPMI_NOTIFY_ENABLE);
	u32 mask = runtime & ~T6030_SPMI_DONE;
	u8 buf[4];
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(reads); i++)
		t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_READL, reads[i].reg, NULL, buf,
			       reads[i].len);
	writel(runtime, s->spmi + SPMI_NOTIFY_ENABLE);
}

static void t6030_alarm_snapshot(struct apple_sleep *s, u32 runtime_mask)
{
	u32 mask = runtime_mask & ~T6030_SPMI_DONE;
	u8 ctl = 0, rmask = 0, ticks[6] = {};
	u32 compare, now;

	t6030.alarm_valid = false;
	if (t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_READL, T6030_RTC_CTL, NULL, &ctl, 1) ||
	    t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_READL, T6030_RTC_MASK, NULL, &rmask, 1) ||
	    t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_READL, T6030_RTC_COMPARE, NULL,
			   t6030.alarm_compare, 4) ||
	    t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_READL, T6030_RTC_COUNTER, NULL, ticks, 6))
		goto out;
	compare = get_unaligned_le32(t6030.alarm_compare);
	now = get_unaligned_le32(ticks + 2);
	t6030.alarm_valid = (ctl & T6030_RTC_CTL_ARMED) && !(rmask & BIT(0)) &&
			    (s32)(compare - now) > 0;
out:
	writel(runtime_mask, s->spmi + SPMI_NOTIFY_ENABLE);
}

static void t6030_last_alarm_disarm(struct apple_sleep *s)
{
	u32 runtime = readl(s->spmi + SPMI_NOTIFY_ENABLE);
	u8 v = 0x01;

	t6030_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_WRITEL, T6030_RTC_CTL,
		       &v, NULL, 1);
	writel(runtime, s->spmi + SPMI_NOTIFY_ENABLE);
}

/* ============================================================================
 * CPM, pwrgate, and AMCC/DCS memory configuration (boot + entry + wake tail)
 * ============================================================================
 */
static const u16 t6030_cpm_table[] = {
	0x8a0f, 0x800f, 0x8c0f, 0x9c0f, 0x9e0f, 0x810f, 0xb90f, 0xbe0f, 0xbf0f, 0xd40f, 0x980f,
};

static const u32 t6030_cpm_cfg[] = { 0, 0, 0xffffffff, 0, 0, 0, 0x6665, 0 };

static void t6030_cpm_b63(unsigned int c, u16 off, bool on)
{
	u64 v = readq(t6030.cpm[c] + off);

	writeq(on ? v | T6030_CPM_B63 : v & ~T6030_CPM_B63, t6030.cpm[c] + off);
}

static void __iomem *t6030_ioremap(struct device *dev, const struct resource *res)
{
	void __iomem *base;

	if (res->flags & IORESOURCE_MEM_NONPOSTED) {
		base = ioremap_np(res->start, resource_size(res));
		if (!base ||
		    devm_add_action_or_reset(dev, apple_sleep_iounmap, (void __force *)base))
			return NULL;
		return base;
	}
	return devm_ioremap(dev, res->start, resource_size(res));
}

/* ref/t6030-cpm-commit-state-macos-vs-linux.tsv (mac-cpm-1) */
static void t6030_cpm_probe(struct apple_sleep *s)
{
	static const u64 pa[2] = { T6030_CPM_E_PA, T6030_CPM_P_PA };
	struct resource res;
	unsigned int c, i;

	for (c = 0; c < 2; c++) {
		res = (struct resource)DEFINE_RES_MEM(pa[c], T6030_CPM_SIZE);
		res.flags |= IORESOURCE_MEM_NONPOSTED;
		t6030.cpm[c] = t6030_ioremap(s->dev, &res);
		if (!t6030.cpm[c])
			return;
	}
	for (c = 0; c < 2; c++) {
		writeq(0, t6030.cpm[c] + T6030_CPM_CNT0);
		writeq(0, t6030.cpm[c] + T6030_CPM_CNT1);
		writeq(readq(t6030.cpm[c] + T6030_CPM_CTL), t6030.cpm[c] + T6030_CPM_CTL);
		writeq(1, t6030.cpm[c] + T6030_CPM_ENA);
	}
	for (c = 0; c < 2; c++) {
		t6030_cpm_b63(c, T6030_CPM_B63_0, true);
		t6030_cpm_b63(c, T6030_CPM_B63_1, true);
	}
	for (c = 0; c < 2; c++)
		t6030_cpm_b63(c, T6030_CPM_B63_2, true);
	for (c = 0; c < 2; c++)
		t6030_cpm_b63(c, T6030_CPM_B63_3, true);
	for (c = 0; c < 2; c++) {
		writeq(1, t6030.cpm[c] + T6030_CPM_ENA);
		for (i = 0; i < ARRAY_SIZE(t6030_cpm_table); i++)
			writeq(t6030_cpm_table[i],
			       t6030.cpm[c] + T6030_CPM_TABLE + T6030_CPM_TABLE_STRIDE * i);
	}
	for (c = 0; c < 2; c++) {
		for (i = 0; i < ARRAY_SIZE(t6030_cpm_cfg); i++)
			writeq(t6030_cpm_cfg[i], t6030.cpm[c] + T6030_CPM_CFG + 8 * i);
		writeq(T6030_CPM_CFG_ON, t6030.cpm[c] + T6030_CPM_CFG);
	}
}

static void t6030_cpm_entry(void)
{
	unsigned int c;

	if (!t6030.cpm[0] || !t6030.cpm[1])
		return;
	for (c = 0; c < 2; c++)
		writeq(0, t6030.cpm[c] + T6030_CPM_CTL);
	for (c = 0; c < 2; c++)
		t6030_cpm_b63(c, T6030_CPM_B63_3, false);
	for (c = 0; c < 2; c++)
		t6030_cpm_b63(c, T6030_CPM_B63_2, false);
	for (c = 0; c < 2; c++) {
		t6030_cpm_b63(c, T6030_CPM_B63_0, false);
		t6030_cpm_b63(c, T6030_CPM_B63_1, false);
	}
}

/* HV recs 2509 (E) and 2511 (P): enable cluster power gates at boot */
static void t6030_pwrgate_boot(struct apple_sleep *s)
{
	u32 e, p;

	e = readl(s->pwrgate + T6030_PWRGATE_E_CLUSTER);
	writel(T6030_PWRGATE_ENABLE, s->pwrgate + T6030_PWRGATE_E_CLUSTER);
	p = readl(s->pwrgate + T6030_PWRGATE_P_CLUSTER);
	writel(T6030_PWRGATE_ENABLE, s->pwrgate + T6030_PWRGATE_P_CLUSTER);
	dev_info(s->dev, "T6030: cluster power gates E %#x -> %#x, P %#x -> %#x\n",
		 e, readl(s->pwrgate + T6030_PWRGATE_E_CLUSTER),
		 p, readl(s->pwrgate + T6030_PWRGATE_P_CLUSTER));
}

/* HV recs 59..425, 3630..3652 (boot) & 1399117..1399515 (wake): AMCC ways, stages, DCS, perf */
struct t6030_mem_write {
	u64 pa;
	u8 width;
	u64 val;
};

static const struct t6030_mem_write t6030_mem_config[] = {
	{ 0x220024010ULL, 64, 0x110000100501000ULL },
	{ 0x220024018ULL, 64, 0xff000000000ULL },
	{ 0x220024000ULL, 64, 0x1ULL },
	{ 0x220024020ULL, 64, 0x210000100501000ULL },
	{ 0x220024028ULL, 64, 0xff000000000ULL },
	{ 0x220024000ULL, 64, 0x3ULL },
	{ 0x220024030ULL, 64, 0x110000000500000ULL },
	{ 0x220024038ULL, 64, 0xff000000000ULL },
	{ 0x220024000ULL, 64, 0x7ULL },
	{ 0x220024040ULL, 64, 0x210000000500000ULL },
	{ 0x220024048ULL, 64, 0xff000000000ULL },
	{ 0x220024000ULL, 64, 0xfULL },
	{ 0x220024050ULL, 64, 0x11000311492a100ULL },
	{ 0x220024058ULL, 64, 0xff000000000ULL },
	{ 0x220024000ULL, 64, 0x1fULL },
	{ 0x220024060ULL, 64, 0x21000311492a100ULL },
	{ 0x220024068ULL, 64, 0xff000000000ULL },
	{ 0x220024000ULL, 64, 0x3fULL },
	{ 0x220024070ULL, 64, 0x11000121c4121c0ULL },
	{ 0x220024078ULL, 64, 0xff000000000ULL },
	{ 0x220024000ULL, 64, 0x7fULL },
	{ 0x220024080ULL, 64, 0x21000121c4121c0ULL },
	{ 0x220024088ULL, 64, 0xff000000000ULL },
	{ 0x220024000ULL, 64, 0xffULL },
	{ 0x220024090ULL, 64, 0x110001129b11280ULL },
	{ 0x220024098ULL, 64, 0xff000000000ULL },
	{ 0x220024000ULL, 64, 0x1ffULL },
	{ 0x2200240a0ULL, 64, 0x210001129b11280ULL },
	{ 0x2200240a8ULL, 64, 0xff000000000ULL },
	{ 0x220024000ULL, 64, 0x3ffULL },
	{ 0x2200240b0ULL, 64, 0x110001048310480ULL },
	{ 0x2200240b8ULL, 64, 0xff000000000ULL },
	{ 0x220024000ULL, 64, 0x7ffULL },
	{ 0x2200240c0ULL, 64, 0x210001048310480ULL },
	{ 0x2200240c8ULL, 64, 0xff000000000ULL },
	{ 0x220024000ULL, 64, 0xfffULL },
	{ 0x2200240d0ULL, 64, 0x110001263c12600ULL },
	{ 0x2200240d8ULL, 64, 0xff000000000ULL },
	{ 0x220024000ULL, 64, 0x1fffULL },
	{ 0x2200240e0ULL, 64, 0x210001263c12600ULL },
	{ 0x2200240e8ULL, 64, 0xff000000000ULL },
	{ 0x220024000ULL, 64, 0x3fffULL },
	{ 0x2200240f0ULL, 64, 0x11000104c5104c0ULL },
	{ 0x2200240f8ULL, 64, 0xff000000000ULL },
	{ 0x220024000ULL, 64, 0x7fffULL },
	{ 0x220024100ULL, 64, 0x21000104c5104c0ULL },
	{ 0x220024108ULL, 64, 0xff000000000ULL },
	{ 0x220024000ULL, 64, 0xffffULL },
	{ 0x220064010ULL, 64, 0x11000106c9106c0ULL },
	{ 0x220064018ULL, 64, 0xff000000000ULL },
	{ 0x220064000ULL, 64, 0x1ULL },
	{ 0x220064020ULL, 64, 0x21000106c9106c0ULL },
	{ 0x220064028ULL, 64, 0xff000000000ULL },
	{ 0x220064000ULL, 64, 0x3ULL },
	{ 0x220064030ULL, 64, 0x110001018410180ULL },
	{ 0x220064038ULL, 64, 0xff000000000ULL },
	{ 0x220064000ULL, 64, 0x7ULL },
	{ 0x220064040ULL, 64, 0x210001018410180ULL },
	{ 0x220064048ULL, 64, 0xff000000000ULL },
	{ 0x220064000ULL, 64, 0xfULL },
	{ 0x220064050ULL, 64, 0x110001131411300ULL },
	{ 0x220064058ULL, 64, 0xff000000000ULL },
	{ 0x220064000ULL, 64, 0x1fULL },
	{ 0x220064060ULL, 64, 0x210001131411300ULL },
	{ 0x220064068ULL, 64, 0xff000000000ULL },
	{ 0x220064000ULL, 64, 0x3fULL },
	{ 0x220064070ULL, 64, 0x110001135411340ULL },
	{ 0x220064078ULL, 64, 0xff000000000ULL },
	{ 0x220064000ULL, 64, 0x7fULL },
	{ 0x220064080ULL, 64, 0x210001135411340ULL },
	{ 0x220064088ULL, 64, 0xff000000000ULL },
	{ 0x220064000ULL, 64, 0xffULL },
	{ 0x220064090ULL, 64, 0x110001371e13700ULL },
	{ 0x220064098ULL, 64, 0xff000000000ULL },
	{ 0x220064000ULL, 64, 0x1ffULL },
	{ 0x2200640a0ULL, 64, 0x210001371e13700ULL },
	{ 0x2200640a8ULL, 64, 0xff000000000ULL },
	{ 0x220064000ULL, 64, 0x3ffULL },
	{ 0x2200640b0ULL, 64, 0x110001375e13740ULL },
	{ 0x2200640b8ULL, 64, 0xff000000000ULL },
	{ 0x220064000ULL, 64, 0x7ffULL },
	{ 0x2200640c0ULL, 64, 0x210001375e13740ULL },
	{ 0x2200640c8ULL, 64, 0xff000000000ULL },
	{ 0x220064000ULL, 64, 0xfffULL },
	{ 0x2200640d0ULL, 64, 0x110001379e13780ULL },
	{ 0x2200640d8ULL, 64, 0xff000000000ULL },
	{ 0x220064000ULL, 64, 0x1fffULL },
	{ 0x2200640e0ULL, 64, 0x210001379e13780ULL },
	{ 0x2200640e8ULL, 64, 0xff000000000ULL },
	{ 0x220064000ULL, 64, 0x3fffULL },
	{ 0x2200640f0ULL, 64, 0x11000137de137c0ULL },
	{ 0x2200640f8ULL, 64, 0xff000000000ULL },
	{ 0x220064000ULL, 64, 0x7fffULL },
	{ 0x220064100ULL, 64, 0x21000137de137c0ULL },
	{ 0x220064108ULL, 64, 0xff000000000ULL },
	{ 0x220064000ULL, 64, 0xffffULL },
	{ 0x2200a4010ULL, 64, 0x110001359713580ULL },
	{ 0x2200a4018ULL, 64, 0xff000000000ULL },
	{ 0x2200a4000ULL, 64, 0x1ULL },
	{ 0x2200a4020ULL, 64, 0x210001359713580ULL },
	{ 0x2200a4028ULL, 64, 0xff000000000ULL },
	{ 0x2200a4000ULL, 64, 0x3ULL },
	{ 0x2200a4030ULL, 64, 0x110001364713640ULL },
	{ 0x2200a4038ULL, 64, 0xff000000000ULL },
	{ 0x2200a4000ULL, 64, 0x7ULL },
	{ 0x2200a4040ULL, 64, 0x210001364713640ULL },
	{ 0x2200a4048ULL, 64, 0xff000000000ULL },
	{ 0x2200a4000ULL, 64, 0xfULL },
	{ 0x2200a4050ULL, 64, 0x11000102e9102c0ULL },
	{ 0x2200a4058ULL, 64, 0xff000000000ULL },
	{ 0x2200a4000ULL, 64, 0x1fULL },
	{ 0x2200a4060ULL, 64, 0x21000102e9102c0ULL },
	{ 0x2200a4068ULL, 64, 0xff000000000ULL },
	{ 0x2200a4000ULL, 64, 0x3fULL },
	{ 0x2200a4070ULL, 64, 0x110001340413400ULL },
	{ 0x2200a4078ULL, 64, 0xff000000000ULL },
	{ 0x2200a4000ULL, 64, 0x7fULL },
	{ 0x2200a4080ULL, 64, 0x210001340413400ULL },
	{ 0x2200a4088ULL, 64, 0xff000000000ULL },
	{ 0x2200a4000ULL, 64, 0xffULL },
	{ 0x2200a4090ULL, 64, 0x110001251012500ULL },
	{ 0x2200a4098ULL, 64, 0xff000000000ULL },
	{ 0x2200a4000ULL, 64, 0x1ffULL },
	{ 0x2200a40a0ULL, 64, 0x210001251012500ULL },
	{ 0x2200a40a8ULL, 64, 0xff000000000ULL },
	{ 0x2200a4000ULL, 64, 0x3ffULL },
	{ 0x2200a40b0ULL, 64, 0x110001120811200ULL },
	{ 0x2200a40b8ULL, 64, 0xff000000000ULL },
	{ 0x2200a4000ULL, 64, 0x7ffULL },
	{ 0x2200a40c0ULL, 64, 0x210001120811200ULL },
	{ 0x2200a40c8ULL, 64, 0xff000000000ULL },
	{ 0x2200a4000ULL, 64, 0xfffULL },
	{ 0x2200a40d0ULL, 64, 0x11000126bf12680ULL },
	{ 0x2200a40d8ULL, 64, 0xff000000000ULL },
	{ 0x2200a4000ULL, 64, 0x1fffULL },
	{ 0x2200a40e0ULL, 64, 0x21000126bf12680ULL },
	{ 0x2200a40e8ULL, 64, 0xff000000000ULL },
	{ 0x2200a4000ULL, 64, 0x3fffULL },
	{ 0x220024858ULL, 64, 0x100000000500000ULL },
	{ 0x220024810ULL, 64, 0x103fff00000000ULL },
	{ 0x220024860ULL, 64, 0xff000000000ULL },
	{ 0x220024800ULL, 64, 0x1ULL },
	{ 0x220024868ULL, 64, 0x200000000500000ULL },
	{ 0x220024870ULL, 64, 0xff000000000ULL },
	{ 0x220024800ULL, 64, 0x3ULL },
	{ 0x220064858ULL, 64, 0x10000311492a100ULL },
	{ 0x220064810ULL, 64, 0x103fff00000000ULL },
	{ 0x220064860ULL, 64, 0xff000000000ULL },
	{ 0x220064800ULL, 64, 0x1ULL },
	{ 0x220064868ULL, 64, 0x20000311492a100ULL },
	{ 0x220064870ULL, 64, 0xff000000000ULL },
	{ 0x220064800ULL, 64, 0x3ULL },
	{ 0x2200a4858ULL, 64, 0x100003ffff00000ULL },
	{ 0x2200a4810ULL, 64, 0x103fff00000000ULL },
	{ 0x2200a4860ULL, 64, 0xff000000000ULL },
	{ 0x2200a4800ULL, 64, 0x1ULL },
	{ 0x2200a4868ULL, 64, 0x200003ffff00000ULL },
	{ 0x2200a4870ULL, 64, 0xff000000000ULL },
	{ 0x2200a4800ULL, 64, 0x3ULL },
	{ 0x222024858ULL, 64, 0x100001129b11280ULL },
	{ 0x222024810ULL, 64, 0x103fff00000000ULL },
	{ 0x222024860ULL, 64, 0xff000000000ULL },
	{ 0x222024800ULL, 64, 0x1ULL },
	{ 0x222024868ULL, 64, 0x200001129b11280ULL },
	{ 0x222024870ULL, 64, 0xff000000000ULL },
	{ 0x222024800ULL, 64, 0x3ULL },
	{ 0x222064858ULL, 64, 0x100001251012500ULL },
	{ 0x222064810ULL, 64, 0x103fff00000000ULL },
	{ 0x222064860ULL, 64, 0xff000000000ULL },
	{ 0x222064800ULL, 64, 0x1ULL },
	{ 0x222064868ULL, 64, 0x200001251012500ULL },
	{ 0x222064870ULL, 64, 0xff000000000ULL },
	{ 0x222064800ULL, 64, 0x3ULL },
	{ 0x2220a4858ULL, 64, 0x100001120811200ULL },
	{ 0x2220a4810ULL, 64, 0x103fff00000000ULL },
	{ 0x2220a4860ULL, 64, 0xff000000000ULL },
	{ 0x2220a4800ULL, 64, 0x1ULL },
	{ 0x2220a4868ULL, 64, 0x200001120811200ULL },
	{ 0x2220a4870ULL, 64, 0xff000000000ULL },
	{ 0x2220a4800ULL, 64, 0x3ULL },
	{ 0x22040058cULL, 32, 0x3ff001aULL },
	{ 0x220400590ULL, 32, 0x0ULL },
	{ 0x220400594ULL, 32, 0x33ULL },
	{ 0x220400598ULL, 32, 0x0ULL },
	{ 0x22040059cULL, 32, 0x0ULL },
	{ 0x220400580ULL, 32, 0x71ULL },
	{ 0x220400584ULL, 32, 0x1ULL },
	{ 0x2204005a0ULL, 32, 0x3ff0039ULL },
	{ 0x2204005a4ULL, 32, 0x0ULL },
	{ 0x2204005a8ULL, 32, 0x33ULL },
	{ 0x2204005acULL, 32, 0x0ULL },
	{ 0x2204005b0ULL, 32, 0x0ULL },
	{ 0x220400580ULL, 32, 0x71ULL },
	{ 0x220400584ULL, 32, 0x3ULL },
	{ 0x2204005b4ULL, 32, 0x3ff003aULL },
	{ 0x2204005b8ULL, 32, 0x0ULL },
	{ 0x2204005bcULL, 32, 0x33ULL },
	{ 0x2204005c0ULL, 32, 0x0ULL },
	{ 0x2204005c4ULL, 32, 0x0ULL },
	{ 0x220400580ULL, 32, 0x71ULL },
	{ 0x220400584ULL, 32, 0x7ULL },
	{ 0x2204005c8ULL, 32, 0x3ff0013ULL },
	{ 0x2204005ccULL, 32, 0x0ULL },
	{ 0x2204005d0ULL, 32, 0x0ULL },
	{ 0x2204005d4ULL, 32, 0x0ULL },
	{ 0x2204005d8ULL, 32, 0x0ULL },
	{ 0x220400580ULL, 32, 0x71ULL },
	{ 0x220400584ULL, 32, 0xfULL },
	{ 0x2204005dcULL, 32, 0x3ff0016ULL },
	{ 0x2204005e0ULL, 32, 0x0ULL },
	{ 0x2204005e4ULL, 32, 0x0ULL },
	{ 0x2204005e8ULL, 32, 0x0ULL },
	{ 0x2204005ecULL, 32, 0x0ULL },
	{ 0x220400580ULL, 32, 0x71ULL },
	{ 0x220400584ULL, 32, 0x1fULL },
	{ 0x2204005f0ULL, 32, 0x3ff001aULL },
	{ 0x2204005f4ULL, 32, 0x0ULL },
	{ 0x2204005f8ULL, 32, 0x31ULL },
	{ 0x2204005fcULL, 32, 0x0ULL },
	{ 0x220400600ULL, 32, 0x0ULL },
	{ 0x220400580ULL, 32, 0x71ULL },
	{ 0x220400584ULL, 32, 0x3fULL },
	{ 0x220400604ULL, 32, 0x3ff001aULL },
	{ 0x220400608ULL, 32, 0x0ULL },
	{ 0x22040060cULL, 32, 0x32ULL },
	{ 0x220400610ULL, 32, 0x0ULL },
	{ 0x220400614ULL, 32, 0x0ULL },
	{ 0x220400580ULL, 32, 0x71ULL },
	{ 0x220400584ULL, 32, 0x7fULL },
	{ 0x220400618ULL, 32, 0x3ff0012ULL },
	{ 0x22040061cULL, 32, 0x0ULL },
	{ 0x220400620ULL, 32, 0x33ULL },
	{ 0x220400624ULL, 32, 0x0ULL },
	{ 0x220400628ULL, 32, 0x0ULL },
	{ 0x220400580ULL, 32, 0x71ULL },
	{ 0x220400584ULL, 32, 0xffULL },
	{ 0x22040062cULL, 32, 0x3ff0014ULL },
	{ 0x220400630ULL, 32, 0x0ULL },
	{ 0x220400634ULL, 32, 0x33ULL },
	{ 0x220400638ULL, 32, 0x0ULL },
	{ 0x22040063cULL, 32, 0x0ULL },
	{ 0x220400580ULL, 32, 0x71ULL },
	{ 0x220400584ULL, 32, 0x1ffULL },
	{ 0x220400588ULL, 32, 0x100ULL },
	{ 0x220400588ULL, 32, 0x1ULL },
	{ 0x220400588ULL, 32, 0x1001ULL },
	{ 0x220400588ULL, 32, 0x11ULL },
	/* Wake tail (index 247): +0x27000 and DCS channels +0x18 (HV recs 1399483..1399515) */
	{ 0x220027018ULL, 64, 0x10000000ULL },
	{ 0x220027008ULL, 64, 0x700ULL },
	{ 0x220027000ULL, 64, 0x11ULL },
	{ 0x220067008ULL, 64, 0x708ULL },
	{ 0x220067000ULL, 64, 0x1ULL },
	{ 0x2200a7008ULL, 64, 0x710ULL },
	{ 0x2200a7000ULL, 64, 0x1ULL },
	{ 0x222027008ULL, 64, 0x718ULL },
	{ 0x222027000ULL, 64, 0x1ULL },
	{ 0x220400018ULL, 32, 0x70a1100ULL },
	{ 0x220600018ULL, 32, 0x70a1100ULL },
	{ 0x220800018ULL, 32, 0x70a1100ULL },
	{ 0x220a00018ULL, 32, 0x70a1100ULL },
	{ 0x220c00018ULL, 32, 0x70a1100ULL },
	{ 0x220e00018ULL, 32, 0x70a1100ULL },
	{ 0x222400018ULL, 32, 0x70a1100ULL },
	{ 0x222600018ULL, 32, 0x70a1100ULL },
	{ 0x222800018ULL, 32, 0x70a1100ULL },
	{ 0x222a00018ULL, 32, 0x70a1100ULL },
	{ 0x222c00018ULL, 32, 0x70a1100ULL },
	{ 0x222e00018ULL, 32, 0x70a1100ULL },
};

#define T6030_MEM_CONFIG_TAIL		247
#define T6030_PERF_SOC_HI		GENMASK(15, 12)
#define T6030_PERF_SOC_HI_MACOS		4

static void __iomem *t6030_mem_reg(u64 pa, bool map)
{
	u64 p = pa & ~(u64)(T6030_MEM_PAGE - 1);
	int i;

	for (i = 0; i < T6030_MEM_PAGES && t6030.mem_va[i]; i++)
		if (t6030.mem_page[i] == p)
			return t6030.mem_va[i] + (pa - p);
	if (!map || i == T6030_MEM_PAGES)
		return NULL;
	t6030.mem_va[i] = ioremap_np(p, T6030_MEM_PAGE);
	t6030.mem_page[i] = p;
	return t6030.mem_va[i] ? t6030.mem_va[i] + (pa - p) : NULL;
}

static void t6030_mem_config_run(unsigned int from, unsigned int to)
{
	unsigned int i;

	for (i = from; i < to; i++) {
		const struct t6030_mem_write *w = &t6030_mem_config[i];
		void __iomem *r = t6030_mem_reg(w->pa, false);

		if (!r)
			continue;
		if (w->width == 64)
			writeq(w->val, r);
		else
			writel(w->val, r);
	}
}

static void t6030_mem_perf(struct apple_sleep *s)
{
	u32 v = readl(s->clk_perf + CLK_PERF_SOC);

	writel((v & ~T6030_PERF_SOC_HI) | FIELD_PREP(T6030_PERF_SOC_HI, T6030_PERF_SOC_HI_MACOS),
	       s->clk_perf + CLK_PERF_SOC);
	readl(s->clk_perf + CLK_PERF_SOC);
}

static void t6030_mem_config_apply(struct apple_sleep *s)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(t6030_mem_config); i++)
		if (!t6030_mem_reg(t6030_mem_config[i].pa, true))
			return;
	t6030_mem_config_run(0, ARRAY_SIZE(t6030_mem_config));
	t6030_mem_perf(s);
	t6030.mem_configured = true;
}

/* ============================================================================
 * B4 boot replay (macOS 27.2 boot writes Linux never makes; T301 boot trace)
 * ============================================================================
 */
static unsigned int t6030_replay_bad;

static u32 t6030_replay_rw(struct device *dev, void __iomem *va, u64 pa, u32 value,
			   const char *what)
{
	u32 before = readl(va), after;

	writel(value, va);
	after = readl(va);
	dev_info(dev, "boot replay: %s %#llx: %#x, wrote %#x, reads %#x\n",
		 what, pa, before, value, after);
	return after;
}

static bool t6030_replay_actual(void __iomem *va, u32 actual, unsigned int us)
{
	u32 v;

	return !readl_poll_timeout(va, v, FIELD_GET(PS_ACTUAL, v) == actual, 20, us);
}

static void t6030_replay_pulse(struct device *dev, void __iomem *ps, u32 off, const char *name,
			       unsigned int hold_us)
{
	u64 pa = 0x350700000ULL + off;
	void __iomem *va = ps + off;
	u32 v;

	t6030_replay_rw(dev, va, pa, 0xf, name);
	if (!t6030_replay_actual(va, 0xf, 10000)) {
		dev_err(dev, "boot replay: %s not on: %#x\n", name, readl(va));
		t6030_replay_bad++;
	}
	v = t6030_replay_rw(dev, va, pa, 0x1000000f, name);
	if ((v & (PS_AUTO_ENABLE | PS_TARGET)) != (PS_AUTO_ENABLE | 0xf))
		t6030_replay_bad++;
	fsleep(hold_us);
	t6030_replay_rw(dev, va, pa, 0x3f0, name);
	if (!t6030_replay_actual(va, 0, 10000)) {
		dev_err(dev, "boot replay: %s not off: %#x\n", name, readl(va));
		t6030_replay_bad++;
	}
	v = readl(va);
	if (v & (PS_AUTO_ENABLE | PS_TARGET))
		t6030_replay_bad++;
	dev_info(dev, "boot replay: %s ends %#x\n", name, v);
}

static void t6030_boot_replay(struct apple_sleep *s)
{
	static const struct { u32 off, value; } i2c6[] = {
		{ 0x38, 0x476673a9 }, { 0x30, 0x46340020 }, { 0x2c, 0x46336020 },
	};
	struct device *dev = s->dev;
	void __iomem *ps, *mca, *i2c;
	static bool done;
	unsigned int i;
	u32 v;

	if (done)
		return;
	done = true;
	ps = ioremap_np(0x350700000ULL, 0x1000);
	mca = ioremap_np(0x350040000ULL, 0x1000);
	i2c = ioremap_np(0x289028000ULL, 0x1000);
	if (!ps || !mca || !i2c) {
		t6030_replay_bad++;
		goto out;
	}
	/* DWI (HV boot trace: 0x340, 8.5 ms, 0xf, 0x1000000f) */
	t6030_replay_rw(dev, ps + 0x118, 0x350700118ULL, 0x340, "DWI");
	fsleep(8500);
	t6030_replay_rw(dev, ps + 0x118, 0x350700118ULL, 0xf, "DWI");
	if (!t6030_replay_actual(ps + 0x118, 0xf, 10000)) {
		dev_err(dev, "boot replay: DWI not on: %#x\n", readl(ps + 0x118));
		t6030_replay_bad++;
	}
	v = t6030_replay_rw(dev, ps + 0x118, 0x350700118ULL, 0x1000000f, "DWI");
	if ((v & (PS_AUTO_ENABLE | PS_TARGET)) != (PS_AUTO_ENABLE | 0xf))
		t6030_replay_bad++;
	/* MCA audio-clock switch words 0x3500400c0..cc */
	for (i = 0; i < 4; i++)
		if (t6030_replay_rw(dev, mca + 0xc0 + 4 * i, 0x3500400c0ULL + 4 * i, 0,
				    "MCA switch"))
			t6030_replay_bad++;
	/* ATC2_PCIE, then ATC1_PCIE */
	t6030_replay_pulse(dev, ps, 0x538, "ATC2_PCIE", 15200);
	t6030_replay_pulse(dev, ps, 0x528, "ATC1_PCIE", 8400);
	/* I2C6 ADT tunables with I2C6 powered */
	if (FIELD_GET(PS_ACTUAL, readl(ps + T6030_PS_I2C6)) != 0xf) {
		dev_err(dev, "boot replay: I2C6 not powered: %#x\n", readl(ps + T6030_PS_I2C6));
		t6030_replay_bad++;
	} else {
		for (i = 0; i < ARRAY_SIZE(i2c6); i++)
			if (t6030_replay_rw(dev, i2c + i2c6[i].off, 0x289028000ULL + i2c6[i].off,
					    i2c6[i].value, "I2C6") != i2c6[i].value)
				t6030_replay_bad++;
	}
out:
	if (ps)
		iounmap(ps);
	if (mca)
		iounmap(mca);
	if (i2c)
		iounmap(i2c);
	dev_info(dev, "boot replay: done, %u mismatches\n", t6030_replay_bad);
}

/* ============================================================================
 * B24 (T335) literal sequences at display_off (HV recs 1252187..1396914)
 * ============================================================================
 */

static const struct { u64 pa; u64 size; } t6030_t335_regions[] = {
	{ 0x594000000ULL, 0x10000 },	/* DART apcie0 + port0 */
	{ 0x595000000ULL, 0x10000 },	/* DART apcie1 + port1 */
	{ 0x59e020000ULL, 0x8000 },	/* phy0, phy1 */
	{ 0x347100000ULL, 0x1000 },	/* gpio0 pins */
	{ 0x28d30c000ULL, 0x4000 },	/* DART disp0 */
	{ 0x2d130c000ULL, 0x4000 },	/* DART dispext0 */
	{ 0x2d530c000ULL, 0x4000 },	/* DART dispext1 */
	{ 0x350724000ULL, 0x4000 },	/* pwrgate */
};

static void t6030_t335_map(void)
{
	unsigned int i;

	BUILD_BUG_ON(ARRAY_SIZE(t6030_t335_regions) != ARRAY_SIZE(t6030.t335_va));
	for (i = 0; i < ARRAY_SIZE(t6030_t335_regions); i++)
		t6030.t335_va[i] = ioremap_np(t6030_t335_regions[i].pa, t6030_t335_regions[i].size);
}

static void __iomem *t6030_t335_reg(u64 pa)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(t6030_t335_regions); i++)
		if (t6030.t335_va[i] && pa >= t6030_t335_regions[i].pa &&
		    pa < t6030_t335_regions[i].pa + t6030_t335_regions[i].size)
			return t6030.t335_va[i] + (pa - t6030_t335_regions[i].pa);
	return NULL;
}

static unsigned int t6030_t335_replay(const struct t335_w *w,
				      unsigned int n, u64 skip_pages[3])
{
	unsigned int i, j, d, done = 0;

	for (i = 0; i < n; i++) {
		void __iomem *r = t6030_t335_reg(w[i].pa);
		bool skip = false;

		for (j = 0; j < 3; j++)
			if (skip_pages && skip_pages[j] && (w[i].pa >> 14) == skip_pages[j])
				skip = true;
		if (!r || skip)
			continue;
		for (d = w[i].delay_us; d; d -= min(d, 1000U))
			udelay(min(d, 1000U));
		writel(w[i].val, r);
		readl(r);
		done++;
	}
	return done;
}

static void t6030_t335_at_display_off(struct apple_sleep *s)
{
	bool pcie_on = sleep_ps_on(s, T6030_PS_APCIE_GP) &&
		       sleep_ps_on(s, T6030_PS_APCIE_PHY_SW);
	u64 skip[3] = {};

	if (pcie_on) {
		t6030_t335_replay(t335_sd, ARRAY_SIZE(t335_sd), NULL);
		t6030_t335_replay(t335_wifi, ARRAY_SIZE(t335_wifi), NULL);
	}
	if (!sleep_ps_on(s, T6030_PS_DISP_SYS))
		skip[0] = 0x28d30c000ULL >> 14;
	if (!sleep_ps_on(s, T6030_PS_DISPEXT0_SYS))
		skip[1] = 0x2d130c000ULL >> 14;
	if (!sleep_ps_on(s, T6030_PS_DISPEXT1_SYS))
		skip[2] = 0x2d530c000ULL >> 14;
	t6030_t335_replay(t335_disp, ARRAY_SIZE(t335_disp), skip);
	t6030_t335_replay(t335_pins, ARRAY_SIZE(t335_pins), NULL);
}

/* ============================================================================
 * B25 (T336): PS parity with macOS at commit (T337-PS-PARITY.tsv / T331-2)
 * ============================================================================
 */
#define T336_BITS	(GENMASK(3, 0) | BIT(28))
#define T336_PS_PA	0x350700000ULL

static const struct { u64 pa; u64 size; } t336_regions[] = {
	{ 0x350700000ULL, 0x11000 },	/* ps, to DISP_CPU at +0x10000 */
	{ 0x364280000ULL, 0x1000 },	/* ps-aon */
};

static void __iomem *t336_va[ARRAY_SIZE(t336_regions)];

static void t6030_t336_map(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(t336_regions); i++)
		t336_va[i] = ioremap_np(t336_regions[i].pa, t336_regions[i].size);
}

static void __iomem *t336_reg(u64 pa)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(t336_regions); i++)
		if (t336_va[i] && pa >= t336_regions[i].pa &&
		    pa < t336_regions[i].pa + t336_regions[i].size)
			return t336_va[i] + (pa - t336_regions[i].pa);
	return NULL;
}

static bool t336_on(void)
{
	return of_machine_is_compatible("apple,j516s");
}

/* An ON word of the ps block: genpd leaves it as it is through the system sleep */
static bool t6030_t336_keeps(struct apple_sleep *s, int off)
{
	unsigned int i;

	if (!s || !t336_on())
		return false;
	for (i = 0; i < ARRAY_SIZE(t336_on_order); i++)
		if (t336_all[t336_on_order[i]].pa == T336_PS_PA + off)
			return true;
	return false;
}

/*
 * The target nibble and bit 28 to macOS's, the rest as read; false if its target doesn't read
 * back in 1 ms
 */
static bool t336_set(const struct t336_ps *w)
{
	void __iomem *r = t336_reg(w->pa);
	u32 v;

	if (!r)
		return false;
	v = readl(r);
	writel((v & ~T336_BITS) | (w->mac & T336_BITS), r);
	return !readl_poll_timeout_atomic(r, v, (v & GENMASK(3, 0)) == (w->mac & GENMASK(3, 0)),
					  1, 1000);
}

static void t6030_t336_at_display_off(struct apple_sleep *s)
{
	unsigned int i;
	u8 on_bad = 0, auto_bad = 0;

	if (!t336_on())
		return;
	for (i = 0; i < ARRAY_SIZE(t336_on_order); i++)
		on_bad += !t336_set(&t336_all[t336_on_order[i]]);
	for (i = 0; i < ARRAY_SIZE(t336_auto_order); i++)
		auto_bad += !t336_set(&t336_all[t336_auto_order[i]]);
	dev_info(s->dev, "T6030 display power: %u ON and %u AUTO words failed readback\n",
		 on_bad, auto_bad);
}

static bool t6030_usb_aon_kept_port(unsigned int port)
{
	return port < 4 &&
	       (READ_ONCE(sleep_usb_asleep) || (READ_ONCE(sleep_usb_aon_kept) & BIT(port)));
}

static bool t6030_usb_aon_kept_pa(u64 pa)
{
	u64 base = 0x364280000ULL + T6030_AON_ATC0_USB_AON;

	if (pa < base || pa >= base + 4 * 8 || ((pa - base) & 7))
		return false;
	return t6030_usb_aon_kept_port((pa - base) / 8);
}

/*
 * Last of .pre_commit: lower any remaining active OFF-target domains (such as
 * AES, ISP_SYS, or SCODEC held out of genpd unused power-off by unbound DT
 * consumers) in child-before-parent order, then apply t336_lower_order.
 * Leave any ATCn_USB_AON domain powered when USB wake or in-place hibernation
 * requested retention for that port.
 */
static void t6030_t336_at_commit(struct apple_sleep *s)
{
	unsigned int i;
	int j;

	if (!t336_on())
		return;
	bitmap_zero(t336_extra_lowered, ARRAY_SIZE(t336_all));
	for (j = ARRAY_SIZE(t336_all) - 1; j >= 0; j--) {
		const struct t336_ps *w = &t336_all[j];
		void __iomem *r;
		u32 v;

		if (w->group || (w->mac & GENMASK(3, 0)) || t6030_usb_aon_kept_pa(w->pa))
			continue;
		r = t336_reg(w->pa);
		if (!r)
			continue;
		v = readl(r);
		if (!(v & GENMASK(3, 0)) && !FIELD_GET(PS_ACTUAL, v))
			continue;
		t336_extra_saved[j] = v;
		__set_bit(j, t336_extra_lowered);
		t336_set(w);
		readl_poll_timeout_atomic(r, v, !FIELD_GET(PS_ACTUAL, v), 1, 1000);
	}
	for (i = 0; i < ARRAY_SIZE(t336_lower_order); i++) {
		const struct t336_ps *w = &t336_all[t336_lower_order[i]];
		void __iomem *r = t336_reg(w->pa);
		u32 v;

		if (!r || t6030_usb_aon_kept_pa(w->pa))
			continue;
		t336_saved[i] = readl(r);
		t336_lowered |= BIT(i);
		t336_set(w);
		readl_poll_timeout_atomic(r, v, FIELD_GET(PS_ACTUAL, v) == (w->mac & 0xf),
					  1, 1000);
	}
}

/* SLC state around apple,seq-commit, with multicast control on both AMCCs. */
#define T339_PLANE_STATUS	0x1c04
#define T339_STATUS_WAYS	0x3ff0
#define T339_STATUS_ON		0x2100
#define T339_PLANES		6

static void __iomem *t339_multicast[2];
static bool t339_slc_disabled;

static void __iomem *t339_plane(unsigned int p)
{
	void __iomem *amcc = t6030.blk[p < 3 ? 14 : 15];

	return amcc ? amcc + (p % 3) * 0x40000 : NULL;
}

static bool t339_slc_set(bool enable)
{
	unsigned int p;
	u32 v, target = enable ? T339_STATUS_ON : 0;
	bool ok = true;

	writel(enable, t339_multicast[0]);
	writel(enable, t339_multicast[1]);
	/* Complete both multicast writes before reading plane status. */
	mb();
	for (p = 0; p < T339_PLANES; p++) {
		void __iomem *pl = t339_plane(p);

		if (readl_poll_timeout_atomic(pl + T339_PLANE_STATUS, v, v == target, 1, 10000))
			ok = false;
	}
	return ok;
}

static void t6030_t339_slc_off(void)
{
	if (!t339_multicast[0])
		return;

	t339_slc_disabled = true;
	t339_slc_set(false);
}

/* Re-enable the SLC before restoring the remaining power domains. */
static void t6030_t339_slc_on(struct apple_sleep *s)
{
	if (t339_slc_disabled) {
		if (!t339_slc_set(true))
			dev_err(s->dev, "SLC did not return on wake\n");
		t339_slc_disabled = false;
	}
}

/* ============================================================================
 * Probe / register mapping & boot parity setup
 * ============================================================================
 */
static u32 t6030_block(struct apple_sleep *s, u32 b)
{
	struct resource res;

	if (b >= T6030_BLOCKS)
		return 0;
	if (t6030.blk[b])
		return t6030.blk_size[b];
	if (of_address_to_resource(s->dev->of_node, b, &res))
		return 0;
	t6030.blk[b] = t6030_ioremap(s->dev, &res);
	if (!t6030.blk[b])
		return 0;
	t6030.blk_size[b] = min_t(resource_size_t, resource_size(&res), U32_MAX);
	return t6030.blk_size[b];
}

static void __iomem *t6030_gp_block(struct apple_sleep *s, struct device_node *host,
				    const char *name)
{
	struct resource res;
	int i = of_property_match_string(host, "reg-names", name);

	if (i < 0 || of_address_to_resource(host, i, &res))
		return NULL;
	return t6030_ioremap(s->dev, &res);
}

/* The GP PCIe blocks only the wake uses: the CIO3 PLL, the root complex, the PHY's common block */
static void __iomem *t341_cio3pll, *t342_gpw_rc, *t342_gpw_common;

static void t6030_gp_map(struct apple_sleep *s)
{
	struct device_node *host = of_parse_phandle(s->dev->of_node, "apple,pcie-host", 0);

	if (!host)
		return;
	t6030.gp_phy = t6030_gp_block(s, host, "phy-shared");
	t6030.gp_phy_ip = t6030_gp_block(s, host, "phy-ip");
	t6030.gp_clkgen = t6030_gp_block(s, host, "clkgen");
	t6030.gp_axi2af = t6030_gp_block(s, host, "axi2af");
	t341_cio3pll = t6030_gp_block(s, host, "cio3pll");
	t342_gpw_rc = t6030_gp_block(s, host, "rc");
	t342_gpw_common = t6030_gp_block(s, host, "phy-common");
	of_node_put(host);
	if (!t6030.gp_phy || !t6030.gp_phy_ip || !t6030.gp_clkgen || !t6030.gp_axi2af) {
		dev_warn(s->dev, "T6030: GP PCIe PHY/clock blocks incomplete, park disabled\n");
		t6030.gp_phy = NULL;
	}
}

/* Set PS_AUTO_ENABLE on already-ON boot-auto words, matching macOS boot (HV recs 2546..2804) */
static void t6030_ps_auto_set(void __iomem *reg)
{
	u32 v = readl(reg);

	if (FIELD_GET(PS_ACTUAL, v) == 0xf && !(v & PS_AUTO_ENABLE)) {
		writel(v & ~PS_FLAGS, reg);
		readl(reg);
		writel((v & ~PS_FLAGS) | PS_AUTO_ENABLE, reg);
	}
}

static void t6030_boot_auto_probe(struct apple_sleep *s)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(t6030_ps_boot_auto); i++)
		t6030_ps_auto_set(s->ps + t6030_ps_boot_auto[i]);
	for (i = 0; i < ARRAY_SIZE(t6030_ps_aon_boot_auto); i++) {
		u32 off = t6030_ps_aon_boot_auto[i];

		if (off == T6030_AON_NUB_FABRIC)
			continue;
		t6030_ps_auto_set(s->ps_aon + off);
	}
}

static int t6030_sleep_map_regs(struct apple_sleep *s)
{
	static const struct {
		const char *name;
		size_t offset;
	} regs[] = {
		{ "ps", offsetof(struct apple_sleep, ps) },
		{ "pwrgate", offsetof(struct apple_sleep, pwrgate) },
		{ "cpu-start", offsetof(struct apple_sleep, cpu_start) },
		{ "cllt", offsetof(struct apple_sleep, cllt) },
		{ "cluster", offsetof(struct apple_sleep, cluster) },
		{ "commit", offsetof(struct apple_sleep, commit) },
		{ "wdt", offsetof(struct apple_sleep, wdt) },
		{ "wake", offsetof(struct apple_sleep, wake) },
		{ "spmi", offsetof(struct apple_sleep, spmi) },
		{ "ps-aon", offsetof(struct apple_sleep, ps_aon) },
		{ "spmi-a0", offsetof(struct apple_sleep, spmi_a0) },
		{ "clk-mux", offsetof(struct apple_sleep, clk_mux) },
		{ "clk-perf", offsetof(struct apple_sleep, clk_perf) },
	};
	struct device_node *np = s->dev->of_node, *mtp_np;
	u64 hid4;
	u32 v[6];
	unsigned int i;
	int ret;

	memset(&t6030, 0, sizeof(t6030));
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		void __iomem **field = (void __iomem **)((u8 *)s + regs[i].offset);

		*field = apple_sleep_map(s->dev, regs[i].name);
		if (IS_ERR(*field))
			return dev_err_probe(s->dev, PTR_ERR(*field), "no %s registers\n",
					     regs[i].name);
	}
	ret = of_address_to_resource(np, of_property_match_string(np, "reg-names", "ps"),
				     &s->ps_res);
	if (ret)
		return ret;
	s->driver_down = devm_bitmap_zalloc(s->dev, resource_size(&s->ps_res) / 4, GFP_KERNEL);
	if (!s->driver_down)
		return -ENOMEM;
	ret = apple_sleep_alloc_books(s);
	if (ret)
		return ret;

	if (of_property_read_u32_array(np, "apple,smc-sleep-policy", v, ARRAY_SIZE(v)))
		return dev_err_probe(s->dev, -ENODATA, "no apple,smc-sleep-policy in DT\n");
	t6030_smc_policy = (struct apple_sleep_smc_policy) {
		.pmvc = v[0], .warn_to_pmvc_us = v[1], .pmvc_to_slpa_us = v[2],
		.slpa_to_idle_us = v[3], .idle_to_timer_us = v[4], .waka_to_pmvc_us = v[5],
	};

	ret = t6030_seq_get(s, "apple,seq-prepare", &t6030.prepare, t6030_block, false) ?:
	      t6030_seq_get(s, "apple,seq-notice", &t6030.notice, t6030_block, false) ?:
	      t6030_seq_get(s, "apple,seq-commit", &t6030.commit, t6030_block, false) ?:
	      t6030_seq_get(s, "apple,seq-wake-early", &t6030.wake_early, t6030_block, true) ?:
	      t6030_seq_get(s, "apple,seq-wake", &t6030.wake, t6030_block, true);
	if (ret)
		return ret;

	/* Clean the EL1 WFI stub to PoC with HID4/EHID4 unblocked (as sleep-t8122.h) */
	hid4 = t6030_dc_unblock();
	t6030_clean_range((unsigned long)t8142_el1_wfi_stub,
			  (unsigned long)t8142_el1_wfi_stub_end);
	t6030_dc_reblock(hid4);

	t6030_gp_map(s);
	t6030.ptd_read = ioremap_np(T6030_PTD_READ_PA, 0x1000);
	t6030.ptd_update = ioremap_np(T6030_PTD_UPDATE_PA, 0x1000);
	t6030.ptd_ctrl = ioremap_np(T6030_PTD_CTRL_PA, 0x1000);
	t6030.pmp_mbox = ioremap_np(T6030_PMP_MBOX_PA, 0x1000);
	t6030.dart_sep = ioremap_np(T6030_DART_SEP_PA, 0x1000);
	mtp_np = of_find_node_by_path("/soc/iommu@37a808000");
	if (mtp_np && of_device_is_compatible(mtp_np, "apple,t6030-dart"))
		t6030.mtp_dart = of_iomap(mtp_np, 0);
	of_node_put(mtp_np);
	t6030_t335_map();
	t6030_t336_map();
	/* B25e: apple,seq-commit's AMCC0 (14) and DCS0 (16) blocks, J516s */
	if (of_machine_is_compatible("apple,j516s")) {
		/*
		 * The multicast registers lie outside the per-plane DT resources. Map them
		 * non-posted like everything else on this nonposted-mmio bus.
		 */
		struct resource mc0 = DEFINE_RES_MEM(0x2201c1c00ULL, sizeof(u32));
		struct resource mc1 = DEFINE_RES_MEM(0x2221c1c00ULL, sizeof(u32));
		void __iomem *amcc0, *amcc1;

		mc0.flags |= IORESOURCE_MEM_NONPOSTED;
		mc1.flags |= IORESOURCE_MEM_NONPOSTED;
		amcc0 = t6030_ioremap(s->dev, &mc0);
		amcc1 = t6030_ioremap(s->dev, &mc1);

		if (!amcc0 || !amcc1 || !t6030.blk[14] || !t6030.blk[15])
			return dev_err_probe(s->dev, -ENOMEM, "cannot map SLC controls\n");
		t339_multicast[0] = amcc0;
		t339_multicast[1] = amcc1;
		sleep_t338_amcc_blk = 14;
		sleep_t338_dcs_blk = 16;
	}

	t6030_boot_replay(s);
	t6030_pwrgate_boot(s);
	t6030_cpm_probe(s);
	t6030_boot_auto_probe(s);
	t6030_mem_config_apply(s);
	t6030_last_pmu_boot(s);

	return apple_sleep_read_wake_sources(s);
}

/* ============================================================================
 * Entry callbacks
 * ============================================================================
 */
static void t6030_sleep_failed(const char *what)
{
	panic("T6030 sleep: %s failed, not committing", what);
}

static void t6030_sleep_check_stops(void)
{
	struct apple_sleep_coproc *c = apple_sleep_coprocs_stop_failed();

	if (!c)
		return;
	sleep_note_at(apple_sleep, 4, min(-c->stop_ret, 0xff));
	panic("T6030 sleep: %s's stop failed (%d), not committing", dev_name(c->dev), c->stop_ret);
}

static int t6030_sleep_final_check(struct apple_sleep *s)
{
	int ret;

	if (!s->smc.held || !s->smc.saved_ops || !s->smc.saved_ops->check) {
		dev_info(s->dev, "final check: SMC scope held %d\n", s->smc.held);
		return -EBUSY;
	}
	ret = s->smc.saved_ops->check(s->smc.data);
	if (ret) {
		dev_info(s->dev, "final check: SMC check %d\n", ret);
		return ret;
	}
	if (s->soc->untested && !READ_ONCE(sleep_untested_commit)) {
		sleep_note(s, T6030_NOTE_DRY_RUN);
		return -EAGAIN;
	}
	return 0;
}

static int t6030_sleep_display_off(struct apple_sleep *s)
{
	/* B25: macOS's on-set and auto bits (t336_parity), before B24's gpio0 writes */
	t6030_t336_at_display_off(s);
	t6030_t335_at_display_off(s);
	return 0;
}

/* HV recs 1394928..1394932: DART-SEP quiesce right before SEP SLEEP */
static void t6030_sleep_before_enclave(struct apple_sleep *s)
{
	void __iomem *d = t6030.dart_sep;

	if (!d)
		return;
	writel(0xffffffff, d + T6030_DART_ERROR_MASK);
	readl(d + T6030_DART_ERROR_MASK);
	readl(d + T6030_DART_ERROR);
	writel(T6030_DART_SEP_ERROR_MACOS, d + T6030_DART_ERROR);
	readl(d + T6030_DART_ERROR);
	writel(0xffffffff, d + T6030_DART_704);
	readl(d + T6030_DART_704);
}

static void t6030_wake_masks_set(struct apple_sleep *s)
{
	u32 val[T6030_WAKE_WORDS];
	unsigned int i;

	if (t6030.wake_masks_staged)
		return;
	for (i = 0; i < T6030_WAKE_WORDS; i++) {
		t6030.wake_saved[i] = readl(s->wake + T6030_WAKE_MASK + 4 * i);
		val[i] = (i == T6030_WAKE_WORDS - 1) ?
			 T6030_WAKE_LAST_BITS : U32_MAX;
	}
	for (i = 0; i < s->wake_enable_count; i++) {
		u32 src = s->wake_enable[i];

		if (src < T6030_WAKE_WORDS * 32)
			val[src / 32] &= ~BIT(src % 32);
	}
	t6030.wake_masks_staged = true;
	/* HV recs 2475..2481 */
	for (i = 0; i < T6030_WAKE_WORDS; i++) {
		if (i < ARRAY_SIZE(s->wake_armed))
			s->wake_armed[i] = ~val[i];
		writel(val[i], s->wake + T6030_WAKE_MASK + 4 * i);
	}
	for (i = 0; i < T6030_WAKE_WORDS; i++)
		t6030.wake_pending[i] = readl(s->wake + T6030_WAKE_STATUS + 4 * i);
	{
		t6030.rtc_proof_valid = false;
		for (i = 0; i < T6030_WAKE_WORDS; i++)
			t6030.rtc_arm_masks[i] = readl(s->wake + T6030_WAKE_MASK + 4 * i);
		t6030.rtc_ap_before = t6030.wake_pending[T6030_WAKE_RTC_WORD];
		t6030.rtc_spmi_before = readl(s->spmi + T6030_SPMI_ACK(0));
	}
}

static void t6030_wake_masks_restore(struct apple_sleep *s)
{
	unsigned int i;

	if (!t6030.wake_masks_staged)
		return;
	for (i = 0; i < T6030_WAKE_WORDS; i++)
		writel(t6030.wake_saved[i], s->wake + T6030_WAKE_MASK + 4 * i);
	t6030.wake_masks_staged = false;
}

static void t6030_sleep_prepare_regs(struct apple_sleep *s)
{
	/* HV rec 1391237: PTD sleep ctrl 0x80000 */
	if (t6030.ptd_ctrl)
		writel(T6030_PTD_SLEEP_CTRL_ENTRY, t6030.ptd_ctrl + T6030_PTD_SLEEP_CTRL);
	/* HV recs 1392554, 1394565, 1395935: SPMI-A0 ack3, DISPEXT1 gate, SPI2 off */
	writel(T6030_SPMI_A0_ENTRY_ACK3, s->spmi_a0 + T6030_SPMI_ACK(3));
	t6030.gate_dispext1_saved = readl(s->pwrgate + T6030_PWRGATE_DISPEXT1);
	t6030.gate_dispext1_staged = true;
	writel(T6030_PWRGATE_DISPEXT1_OFF, s->pwrgate + T6030_PWRGATE_DISPEXT1);
	sleep_ps_lower(s, T6030_PS_SPI2);
	/* Clean used RAM + kernel image before the SMC idle-to-commit window */
	t6030_sleep_clean_ram();
}

static void t6030_sleep_undo_regs(struct apple_sleep *s)
{
	t6030_wake_masks_restore(s);
	if (t6030.notify_staged) {
		writel(t6030.notify_saved[1], s->spmi + SPMI_NOTIFY_ENABLE);
		writel(t6030.notify_saved[0], s->spmi_a0 + SPMI_NOTIFY_ENABLE);
		t6030.notify_staged = false;
	}
}

static void t6030_sleep_after_ans(struct apple_sleep *s)
{
	u64 ack = 0;

	/* HV recs 1394780 (0x10040) & 1396840 (0x10000): PTD request lifecycle */
	if (t6030.ptd_update) {
		writeq(T6030_MASK_AT_PMVC, t6030.ptd_update + T6030_PTD_REQUEST);
		if (t6030.ptd_read)
			readq_poll_timeout_atomic(t6030.ptd_read + T6030_PTD_ACTUAL, ack,
						  ack == T6030_MASK_AT_PMVC, 100, T6030_PTD_ACK_US);
		apple_sleep_smc_until_before_slpa(s, T6030_MASK_LATE_TO_SLPA_US);
		writeq(T6030_MASK_LATE, t6030.ptd_update + T6030_PTD_REQUEST);
	}
	/* HV rec 1397214: DVFS[0] vote 0x2000000000000001 */
	if (t6030.ptd_update) {
		apple_sleep_smc_until_before_slpa(s, T6030_LAST_DVFS0_TO_SLPA_US);
		writeq(T6030_PTD_DVFS0_VOTE, t6030.ptd_update + T6030_PTD_DVFS0);
	}
	apple_sleep_smc_until_before_slpa(s, T6030_LATE_TO_SLPA_US);
	/* HV recs 1397408..1397411: apple,seq-prepare */
	if (t6030_seq_run_strict(t6030.blk, &t6030.prepare, false))
		t6030_sleep_failed("apple,seq-prepare");
	t6030_alarm_snapshot(s, readl(s->spmi + SPMI_NOTIFY_ENABLE));
	if (t6030.alarm_valid)
		t6030_last_alarm_disarm(s);
	/* HV rec 1397237: WD0/WD1 counts = 0; rec 1397240: PMU 0xf801 = 0x50 */
	writel(0, s->wdt + WDT_WD0_COUNT);
	writel(0, s->wdt + WDT_WD1_COUNT);
	sleep_pmu_write(s, s->soc->pmu_sleep_reg, s->soc->pmu_sleep_val);
	t6030_last_pmu_reads(s);
	writel(T6030_LAST_I2C6, s->ps + T6030_PS_I2C6);
	readl(s->ps + T6030_PS_I2C6);
	t6030.notify_saved[0] = readl(s->spmi_a0 + SPMI_NOTIFY_ENABLE);
	t6030.notify_saved[1] = readl(s->spmi + SPMI_NOTIFY_ENABLE);
	t6030.notify_staged = true;
	t6030_wake_masks_set(s);
	/* HV recs 1397397 (spmi-a0) & 1397400 (spmi): notify mask 0x2000001 */
	writel(s->soc->spmi_notify_sleep, s->spmi_a0 + SPMI_NOTIFY_ENABLE);
	writel(s->soc->spmi_notify_sleep, s->spmi + SPMI_NOTIFY_ENABLE);
}

static int t6030_sleep_lower(struct apple_sleep *s, unsigned int from, unsigned int to)
{
	unsigned int i;

	for (i = from; i < to; i++) {
		t6030.lowered_saved[i] = readl(s->ps + t6030_lowered[i]);
		t6030.nlowered = i + 1;
		writel(t6030_lowered_macos[i][0], s->ps + t6030_lowered[i]);
		writel(t6030_lowered_macos[i][1], s->ps + t6030_lowered[i]);
		if (sleep_ps_wait_off(s, t6030_lowered[i])) {
			dev_err(s->dev, "power word %#x not off: %#x\n", t6030_lowered[i],
				readl(s->ps + t6030_lowered[i]));
			return -ETIMEDOUT;
		}
	}
	return 0;
}

static void t6030_sleep_after_early(struct apple_sleep *s)
{
	t6030_sleep_check_stops();
	/* HV recs 1397430..1397432 (SIO_CPU) & 1397435..1397437 (seq-notice) */
	if (t6030_sleep_lower(s, T6030_LOWER_SIO_CPU, T6030_LOWER_PMP))
		t6030_sleep_failed("SIO CPU power word");
	if (t6030_seq_run_strict(t6030.blk, &t6030.notice, false))
		t6030_sleep_failed("apple,seq-notice");
}

static int t6030_pmp_mgmt(void __iomem *mb, u64 type, u64 ack)
{
	unsigned int us, n = 0;
	u64 m0, m1;

	if (readl(mb + T6030_MBOX_A2I_CONTROL) & T6030_MBOX_CONTROL_FULL)
		return -EBUSY;
	writeq(FIELD_PREP(T6030_RTKIT_MGMT_TYPE, type) | T6030_RTKIT_PWR_IDLE,
	       mb + T6030_MBOX_A2I_SEND0);
	writeq(0, mb + T6030_MBOX_A2I_SEND1);
	readl(mb + T6030_MBOX_A2I_CONTROL);
	for (us = 0; us < T6030_PMP_ACK_US; us++) {
		if (readl(mb + T6030_MBOX_I2A_CONTROL) & T6030_MBOX_CONTROL_EMPTY) {
			udelay(1);
			continue;
		}
		m0 = readq(mb + T6030_MBOX_I2A_RECV0);
		m1 = readq(mb + T6030_MBOX_I2A_RECV1);
		if (!(m1 & 0xff) && FIELD_GET(T6030_RTKIT_MGMT_TYPE, m0) == ack)
			return 0;
		if (++n >= T6030_PMP_DRAIN)
			return -EPROTO;
	}
	return -ETIMEDOUT;
}

static struct apple_sleep_coproc *t6030_pmp_coproc(void)
{
	int i;

	for (i = 0; i < SLEEP_COPROCS; i++) {
		struct apple_sleep_coproc *c = &apple_sleep_coprocs[i];

		if (c->dev && c->ready &&
		    of_device_is_compatible(c->dev->of_node, "apple,t6030-pmp-v2"))
			return c;
	}
	return NULL;
}

/* HV recs 1397438..1397445: idle PMP if its driver didn't already stop it */
static void t6030_pmp_idle(struct apple_sleep *s)
{
	void __iomem *mb = t6030.pmp_mbox;

	if (t6030_pmp_coproc() || !mb || !sleep_ps_on(s, T6030_PS_PMP))
		return;
	if (!t6030_pmp_mgmt(mb, T6030_RTKIT_SET_AP_PWR, T6030_RTKIT_SET_AP_PWR))
		t6030_pmp_mgmt(mb, T6030_RTKIT_SET_IOP_PWR, T6030_RTKIT_SET_IOP_PWR_ACK);
	writel(readl(mb + T6030_MBOX_I2A_CONTROL) & ~T6030_MBOX_I2A_IRQ,
	       mb + T6030_MBOX_I2A_CONTROL);
	readl(mb);
}

/* HV recs 1397483..1397487: DART-MTP quiesce after SMC AP idle */
static void t6030_mtp_dart_quiet(void)
{
	void __iomem *d = t6030.mtp_dart;

	if (!d)
		return;
	writel(0xffffffff, d + T6030_DART_ERROR_MASK);
	readl(d + T6030_DART_ERROR_MASK);
	readl(d + T6030_DART_ERROR);
	writel(T6030_DART_MTP_ERROR_MACOS, d + T6030_DART_ERROR);
	writel(0xffffffff, d + T6030_DART_704);
	readl(d + T6030_DART_704);
}

static int t6030_sleep_commit_notice(struct apple_sleep *s)
{
	int ret;

	t6030_sleep_check_stops();
	t6030_pmp_idle(s);
	/* HV recs 1397457..1397467: PMP off, 10.68 ms gap, PMS_SRAM off */
	ret = t6030_sleep_lower(s, T6030_LOWER_PMP, T6030_LOWER_PMS_SRAM);
	if (ret)
		return ret;
	udelay(T6030_PMP_TO_SRAM_US);
	ret = t6030_sleep_lower(s, T6030_LOWER_PMS_SRAM, T6030_LOWER_PHY);
	if (ret)
		return ret;
	ret = apple_sleep_smc_commit_notice(s);
	if (ret)
		return ret;
	if (!s->smc_idle_sent || s->smc_idle_ack < s->smc_idle_sent)
		return -EPROTO;
	t6030_mtp_dart_quiet();
	return 0;
}

/* HV recs 1397517..1397533: GP PCIe PHY park before APCIE_PHY_SW off */
static void t6030_gp_phy_park(struct apple_sleep *s)
{
	void __iomem *phy = t6030.gp_phy;
	int ret = 0;
	u32 v;

	t6030.gp_park_ret = -ENODEV;
	if (!phy || !sleep_ps_on(s, T6030_PS_APCIE_SYS_GP) ||
	    !sleep_ps_on(s, T6030_PS_APCIE_PHY_SW))
		return;
	writel(readl(phy + T6030_GP_PHY_CTRL), phy + T6030_GP_PHY_CTRL);
	writel(readl(t6030.gp_phy_ip + T6030_GP_PHYIP_6C) & ~GENMASK(3, 2),
	       t6030.gp_phy_ip + T6030_GP_PHYIP_6C);
	readl(t6030.gp_phy_ip + T6030_GP_PHYIP_7C);
	writel(0x0f000000, t6030.gp_phy_ip + T6030_GP_PHYIP_7C);
	writel(readl(phy + T6030_GP_PHY_CTRL) | BIT(7), phy + T6030_GP_PHY_CTRL);
	writel(readl(phy + T6030_GP_PHY_CTRL) & ~BIT(1), phy + T6030_GP_PHY_CTRL);
	ret |= readl_poll_timeout_atomic(phy + T6030_GP_PHY_CTRL, v, !(v & BIT(3)), 1,
					 T6030_GP_POLL_US);
	writel(readl(phy + T6030_GP_PHY_CTRL) & ~BIT(0), phy + T6030_GP_PHY_CTRL);
	ret |= readl_poll_timeout_atomic(phy + T6030_GP_PHY_CTRL, v, !(v & BIT(2)), 1,
					 T6030_GP_POLL_US);
	writel(readl(phy + T6030_GP_PHY_CTRL) & ~BIT(9), phy + T6030_GP_PHY_CTRL);
	writel(readl(phy + T6030_GP_PHY_CFG) & ~BIT(4), phy + T6030_GP_PHY_CFG);
	writel(readl(phy + T6030_GP_PHY_CFG) & ~BIT(0), phy + T6030_GP_PHY_CFG);
	t6030.gp_park_ret = ret ? -ETIMEDOUT : 0;
}

/* HV recs 1397546..1397556: GP AXI2AF and clock generator off after APCIE_PHY_SW off */
static void t6030_gp_clk_off(void)
{
	void __iomem *clk = t6030.gp_clkgen;
	u32 v;

	if (t6030.gp_park_ret == -ENODEV)
		return;
	writel(readl(t6030.gp_axi2af + T6030_GP_AXI2AF_600) & ~BIT(16),
	       t6030.gp_axi2af + T6030_GP_AXI2AF_600);
	writel(readl(clk + T6030_GP_CLK_CTRL) & ~BIT(5), clk + T6030_GP_CLK_CTRL);
	writel(readl(clk + T6030_GP_CLK_CTRL) | BIT(1), clk + T6030_GP_CLK_CTRL);
	readl_poll_timeout_atomic(clk + T6030_GP_CLK_CTRL, v, v & T6030_GP_CLK_BUSY, 1,
				  T6030_GP_POLL_US);
	writel(readl(clk + T6030_GP_CLK_CTRL) & ~BIT(0), clk + T6030_GP_CLK_CTRL);
	if (readl_poll_timeout_atomic(clk + T6030_GP_CLK_CTRL, v, !(v & T6030_GP_CLK_BUSY), 1,
				      T6030_GP_POLL_US))
		t6030.gp_park_ret = -ETIMEDOUT;
	writel(readl(clk + T6030_GP_CLK_CTRL) | BIT(2), clk + T6030_GP_CLK_CTRL);
}

/* ============================================================================
 * T337 PS Parity enforcement at commit & exact restore at wake
 * ============================================================================
 */
static void t6030_ps_raise_auto(void __iomem *reg)
{
	u32 v = readl(reg), now;

	if (FIELD_GET(PS_ACTUAL, v) != 0xf || FIELD_GET(PS_TARGET, v) != 0xf) {
		writel((v & ~(PS_AUTO_ENABLE | PS_FLAGS | PS_TARGET)) | 0xf, reg);
		readl_poll_timeout_atomic(reg, now, FIELD_GET(PS_ACTUAL, now) == 0xf,
					  1, PS_OFF_TIMEOUT_US);
		v = readl(reg);
	}
	if (!(v & PS_AUTO_ENABLE)) {
		writel(v & ~PS_FLAGS, reg);
		readl(reg);
		writel((v & ~PS_FLAGS) | PS_AUTO_ENABLE, reg);
	}
}

static bool t6030_ps_lower_off(void __iomem *reg)
{
	u32 v = readl(reg), now;

	if (!FIELD_GET(PS_ACTUAL, v) && !FIELD_GET(PS_TARGET, v))
		return true;
	/* XNU write: target 0, AUTO_ENABLE clear; 1s in PS_FLAGS clear history */
	writel(v & ~(PS_AUTO_ENABLE | PS_TARGET), reg);
	return !readl_poll_timeout_atomic(reg, now, !FIELD_GET(PS_ACTUAL, now),
					  1, PS_OFF_TIMEOUT_US);
}

static bool t6030_is_atc0_ps(u32 off)
{
	return off == T6030_PS_ATC0_COMMON;
}

static bool t6030_is_atc0_aon(u32 off)
{
	return off == T6030_AON_ATC0_USB || off == T6030_AON_ATC0_USB_AON;
}

static void t6030_ps_parity_at_commit(struct apple_sleep *s)
{
	unsigned int i;

	/* 1. Raise 14 macOS-on domains with target 0xf + AUTO_ENABLE (HV recs 2571..4292) */
	for (i = 0; i < ARRAY_SIZE(t6030_ps_macos_on); i++) {
		void __iomem *reg = s->ps + t6030_ps_macos_on[i];

		t6030.parity_on_saved[i] = readl(reg);
		t6030_ps_raise_auto(reg);
	}

	/* 2. Ensure AUTO_ENABLE on 11 ON domains (9 ps + 2 ps-aon, HV recs 2546..2804) */
	for (i = 0; i < ARRAY_SIZE(t6030_ps_boot_auto); i++) {
		void __iomem *reg = s->ps + t6030_ps_boot_auto[i];

		t6030.parity_auto_saved[i] = readl(reg);
		t6030_ps_auto_set(reg);
	}
	for (i = 0; i < ARRAY_SIZE(t6030_ps_aon_boot_auto); i++) {
		u32 off = t6030_ps_aon_boot_auto[i];
		void __iomem *reg = s->ps_aon + off;

		t6030.parity_aon_auto_saved[i] = readl(reg);
		if (off == T6030_AON_NUB_FABRIC)
			continue;
		t6030_ps_auto_set(reg);
	}

	/*
	 * 3. Lower macOS-off domains in macOS order (ps-aon children before ps parents).
	 * ATC0 (USB/USB_AON/COMMON) is lowered after apple,seq-commit.
	 */
	for (i = 0; i < ARRAY_SIZE(t6030_ps_aon_macos_off); i++) {
		u32 off = t6030_ps_aon_macos_off[i];
		void __iomem *reg = s->ps_aon + off;

		t6030.parity_aon_off_saved[i] = readl(reg);
		if (t6030_is_atc0_aon(off))
			continue;
		t6030_ps_lower_off(reg);
	}
	for (i = 0; i < ARRAY_SIZE(t6030_ps_macos_off); i++) {
		u32 off = t6030_ps_macos_off[i];
		void __iomem *reg = s->ps + off;

		t6030.parity_off_saved[i] = readl(reg);
		if (t6030_is_atc0_ps(off))
			continue;
		t6030_ps_lower_off(reg);
	}
	t6030.parity_staged = true;
}

/* Word @i: port i/3 -> USB (ps-aon 0xd8+8n), USB_AON (ps-aon 0xb8+8n), COMMON (ps 0x4e0+8n) */
static void __iomem *t6030_atc_reg(struct apple_sleep *s, unsigned int i)
{
	unsigned int port = i / 3;

	switch (i % 3) {
	case 0:
		return s->ps_aon + T6030_AON_ATC0_USB + 8 * port;
	case 1:
		return s->ps_aon + T6030_AON_ATC0_USB_AON + 8 * port;
	default:
		return s->ps + T6030_PS_ATC0_COMMON + 8 * port;
	}
}

/* HV recs 3040, 3053/1392021, 2878: ATCn USB -> USB_AON -> COMMON off after apple,seq-commit */
static void t6030_atc_after_commit(struct apple_sleep *s)
{
	unsigned int i;

	t6030.atc_lowered = 0;
	for (i = 0; i < T6030_T14_WORDS; i++) {
		void __iomem *reg = t6030_atc_reg(s, i);
		u32 v = readl(reg);

		t6030.atc_saved[i] = v;
		if (i >= 3 || !FIELD_GET(PS_ACTUAL, v))
			continue;
		if (i % 3 == 1 && t6030_usb_aon_kept_port(i / 3))
			continue;
		t6030.atc_lowered |= BIT(i);
		if (!t6030_ps_lower_off(reg))
			t6030_sleep_failed("ATC0 power word failed to turn off");
	}
}

static void t6030_sleep_commit_regs(struct apple_sleep *s)
{
	unsigned int i;

	if (s->cpus_stop_ret)
		t6030_sleep_failed("the other cores' stop");

	if (!t336_on())
		t6030_ps_parity_at_commit(s);
	t6030_gp_phy_park(s);
	if (t6030_sleep_lower(s, T6030_LOWER_PHY, ARRAY_SIZE(t6030_lowered)))
		t6030_sleep_failed("storage PHY power word");
	t6030_gp_clk_off();

	for (i = 0; i < ARRAY_SIZE(t6030_auto_off); i++)
		t6030.auto_saved[i] = readl(s->ps + t6030_auto_off[i]);
	t6030.auto_staged = true;
	t6030_seq_save(t6030.blk, &t6030.wake_early);
	t6030_seq_save(t6030.blk, &t6030.wake);

	t6030_cpm_entry();

	/*
	 * HV recs 1397557..1398191: apple,seq-commit (keeps AFR=0 at rec 1398161; no GPU read
	 * after)
	 */
	if (t6030_seq_run_strict(t6030.blk, &t6030.commit, true))
		t6030_sleep_failed("apple,seq-commit");

	t6030_atc_after_commit(s);
	sleep_ps_save(s);
}

static void t6030_sleep_pre_commit(struct apple_sleep *s)
{
	u64 at = s->smc_idle_sent + (u64)arch_timer_get_cntfrq() *
		 s->soc->smc_policy->idle_to_timer_us / USEC_PER_SEC;

	t6030_sleep_clean(s);
	while (__arch_counter_get_cntpct() < at)
		cpu_relax();

	t6030_t336_at_commit(s);
}

/* HV recs 1398196..1398242: rearm RTC alarm after commit word, then CLLT + commit x2 */
static void t6030_sleep_post_timer(struct apple_sleep *s)
{
	u32 mask = s->soc->spmi_notify_sleep & ~T6030_SPMI_DONE;
	u8 ctl = 0, v;
	int ret;

	if (!t6030.alarm_valid)
		goto recommit;
	ret = t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_READL, T6030_RTC_CTL, NULL, &ctl, 1);
	if (!ret && (ctl & T6030_RTC_CTL_FIRED)) {
		v = 0x43;
		ret = t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_WRITEL, T6030_RTC_CTL, &v, NULL, 1);
	}
	if (!ret)
		ret = t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_WRITEL, T6030_RTC_COMPARE,
				     t6030.alarm_compare, NULL, 4);
	if (!ret) {
		v = 0;
		ret = t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_WRITEL, T6030_RTC_MASK, &v, NULL, 1);
	}
	if (!ret) {
		v = 0x41;
		t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_WRITEL, T6030_RTC_CTL, &v, NULL, 1);
	}
	writel(mask, s->spmi + SPMI_NOTIFY_ENABLE);
recommit:
	writel(readl(s->cllt + T6030_CLLT_SLEEP), s->cllt + T6030_CLLT_SLEEP);
	writel(1, s->commit);
	udelay(T6030_RECOMMIT_US);
	writel(readl(s->cllt + T6030_CLLT_SLEEP), s->cllt + T6030_CLLT_SLEEP);
	writel(1, s->commit);
}

static void t6030_sleep_wfi_again(struct apple_sleep *s)
{
	writel(readl(s->cllt + T6030_CLLT_SLEEP), s->cllt + T6030_CLLT_SLEEP);
	writel(1, s->commit);
}

/* ============================================================================
 * Wake callbacks (HV recs 1398251..1401960)
 * ============================================================================
 */
struct t6030_wake_write {
	u32 offset;
	u32 val;
};

/* HV recs 1398528, 1398533: restore GPU PMGR AFR word */
static void t6030_wake_afr_on(struct apple_sleep *s)
{
	void __iomem *gpu = t6030.blk[T6030_BLK_PS_GPU];
	u32 val;

	if (!gpu)
		return;
	writel(T6030_PS_GPU_AFR_ON, gpu + T6030_PS_GPU_AFR);
	if (readl_poll_timeout_atomic(gpu + T6030_PS_GPU_AFR, val,
				      FIELD_GET(PS_ACTUAL, val) == 0xf, 1, 2000))
		dev_warn(s->dev, "T6030 wake: AFR power word not on: %#x\n", val);
	writel(T6030_PS_GPU_AFR_AUTO, gpu + T6030_PS_GPU_AFR);
	readl(gpu + T6030_PS_GPU_AFR);
}

/* HV recs 1398552..1398723: lower domains the reset left on that were off at commit */
static const struct t6030_wake_write t6030_wake_lowered[] = {
	{ 0x5b8, 0x0f000340 }, { 0x4c8, 0x0f0003f0 },
	{ 0x398, 0x340 }, { 0x390, 0x340 }, { 0x388, 0x340 }, { 0x308, 0x340 },
	{ 0x2d8, 0x340 }, { 0x298, 0x340 }, { 0x290, 0x340 }, { 0x288, 0x340 },
	{ 0x280, 0x340 }, { 0x278, 0x340 }, { 0x270, 0x340 }, { 0x268, 0x340 },
	{ 0x250, 0x340 }, { 0x220, 0x340 }, { 0x208, 0x340 }, { 0x200, 0x340 },
	{ 0x1f8, 0x340 }, { 0x1d8, 0x340 }, { 0x1d0, 0x0f0003f0 },
	{ 0x180, 0x04000340 }, { 0x168, 0x3f0 }, { 0x160, 0x3f0 },
	{ T6030_AON(0xc0), 0x3f0 }, { T6030_AON(0xb8), 0x3f0 },
};

/* HV recs 1398780..1399109: GPU PMGR +0x10000 block restore */
static const struct t6030_wake_write t6030_wake_gpu[] = {
	{ 0x10834, 0x0 }, { 0x10820, 0x4 }, { 0x10874, 0x1 }, { 0x10860, 0x4 },
	{ 0x10854, 0x1 }, { 0x10840, 0x4 }, { 0x10110, 0x0 }, { 0x10114, 0x0 },
	{ 0x10100, 0x4 }, { 0x10130, 0x0 }, { 0x10134, 0x0 }, { 0x10120, 0x4 },
	{ 0x10154, 0x1 }, { 0x10140, 0x4 }, { 0x10170, 0x0 }, { 0x10174, 0x0 },
	{ 0x10160, 0x4 }, { 0x10190, 0x0 }, { 0x10194, 0x0 }, { 0x10180, 0x4 },
	{ 0x101b0, 0x0 }, { 0x101b4, 0x0 }, { 0x101a0, 0x4 }, { 0x101d0, 0x0 },
	{ 0x101d4, 0x0 }, { 0x101c0, 0x4 }, { 0x106f4, 0x0 }, { 0x106e0, 0x4 },
	{ 0x10714, 0x0 }, { 0x10700, 0x4 }, { 0x10734, 0x0 }, { 0x10720, 0x4 },
	{ 0x10754, 0x0 }, { 0x10740, 0x4 }, { 0x10774, 0x1 }, { 0x10760, 0x4 },
	{ 0x10794, 0x0 }, { 0x10780, 0x4 }, { 0x107b4, 0x0 }, { 0x107a0, 0x4 },
	{ 0x107d4, 0x1 }, { 0x107c0, 0x4 }, { 0x107f4, 0x0 }, { 0x107e0, 0x4 },
	{ 0x10814, 0x0 }, { 0x10800, 0x4 }, { 0x101f4, 0x1 }, { 0x101e0, 0x4 },
	{ 0x10214, 0x0 }, { 0x10200, 0x4 }, { 0x10234, 0x0 }, { 0x10220, 0x4 },
	{ 0x10274, 0x1 }, { 0x10250, 0x0 }, { 0x10254, 0x0 }, { 0x10260, 0x4 },
	{ 0x10240, 0x5 }, { 0x102b0, 0x0 }, { 0x102b4, 0x0 }, { 0x10290, 0x0 },
	{ 0x10294, 0x0 }, { 0x102a0, 0x4 }, { 0x10280, 0x5 }, { 0x102f0, 0x0 },
	{ 0x102f4, 0x0 }, { 0x102d0, 0x0 }, { 0x102d4, 0x0 }, { 0x102e0, 0x4 },
	{ 0x102c0, 0x5 }, { 0x10330, 0x0 }, { 0x10334, 0x0 }, { 0x10310, 0x0 },
	{ 0x10314, 0x0 }, { 0x10320, 0x4 }, { 0x10300, 0x5 }, { 0x10370, 0x0 },
	{ 0x10374, 0x0 }, { 0x10350, 0x0 }, { 0x10354, 0x0 }, { 0x10360, 0x4 },
	{ 0x10340, 0x5 }, { 0x103b0, 0x0 }, { 0x103b4, 0x0 }, { 0x10390, 0x0 },
	{ 0x10394, 0x0 }, { 0x103a0, 0x4 }, { 0x10380, 0x5 }, { 0x103f0, 0x0 },
	{ 0x103f4, 0x0 }, { 0x103d0, 0x0 }, { 0x103d4, 0x0 }, { 0x103e0, 0x4 },
	{ 0x103c0, 0x5 }, { 0x10430, 0x0 }, { 0x10434, 0x0 }, { 0x10410, 0x0 },
	{ 0x10414, 0x0 }, { 0x10420, 0x4 }, { 0x10400, 0x5 }, { 0x10450, 0x0 },
	{ 0x10454, 0x0 }, { 0x10440, 0x4 }, { 0x10470, 0x0 }, { 0x10474, 0x0 },
	{ 0x10460, 0x4 }, { 0x10490, 0x0 }, { 0x10494, 0x0 }, { 0x10480, 0x4 },
	{ 0x104b0, 0x0 }, { 0x104b4, 0x0 }, { 0x104a0, 0x4 }, { 0x104d0, 0x0 },
	{ 0x104d4, 0x0 }, { 0x104c0, 0x4 }, { 0x104f0, 0x0 }, { 0x104f4, 0x0 },
	{ 0x104e0, 0x4 }, { 0x10510, 0x0 }, { 0x10514, 0x0 }, { 0x10500, 0x4 },
	{ 0x10530, 0x0 }, { 0x10534, 0x0 }, { 0x10520, 0x4 }, { 0x10550, 0x0 },
	{ 0x10554, 0x0 }, { 0x10540, 0x4 }, { 0x10570, 0x0 }, { 0x10574, 0x0 },
	{ 0x10560, 0x4 }, { 0x10590, 0x0 }, { 0x10594, 0x0 }, { 0x10580, 0x4 },
	{ 0x105b0, 0x0 }, { 0x105b4, 0x0 }, { 0x105a0, 0x4 }, { 0x105d0, 0x0 },
	{ 0x105d4, 0x0 }, { 0x105c0, 0x4 }, { 0x105f0, 0x0 }, { 0x105f4, 0x0 },
	{ 0x105e0, 0x4 }, { 0x10610, 0x0 }, { 0x10614, 0x0 }, { 0x10600, 0x4 },
	{ 0x10630, 0x0 }, { 0x10634, 0x0 }, { 0x10620, 0x4 }, { 0x10650, 0x0 },
	{ 0x10654, 0x0 }, { 0x10640, 0x4 }, { 0x10670, 0x0 }, { 0x10674, 0x0 },
	{ 0x10660, 0x4 }, { 0x10694, 0x1 }, { 0x10680, 0x4 }, { 0x106b0, 0x0 },
	{ 0x106b4, 0x0 }, { 0x106a0, 0x4 }, { 0x106d4, 0x1 }, { 0x106c0, 0x4 },
	{ 0x10890, 0x0 }, { 0x10894, 0x0 }, { 0x10880, 0x4 }, { 0x108b4, 0x1 },
	{ 0x108a0, 0x4 }, { 0x108d4, 0x1 }, { 0x108c0, 0x4 }, { 0x108f4, 0x1 },
	{ 0x108e0, 0x4 }, { 0x10910, 0x0 }, { 0x10914, 0x0 }, { 0x10900, 0x4 },
	{ 0x10000, 0x30001 },
	{ 0x14000, 0x1 }, { 0x14400, 0x1 }, { 0x14800, 0x1 }, { 0x14c00, 0x1 }, { 0x15000, 0x1 },
};

static void t6030_sleep_unstage(struct apple_sleep *s, u32 offset, u32 before)
{
	const struct apple_sleep_words *all = &s->soc->ps_all;
	int i = sleep_ps_find(all->offset, all->count, offset);

	if (i >= 0)
		s->ps_commit[i] = before;
}

static void t6030_sleep_wake_seq(struct t6030_seq *seq, const char *name)
{
	int ret = t6030_seq_run_strict(t6030.blk, seq, false);

	seq->have_saved = false;
	if (ret)
		panic("T6030 wake: %s failed: %d", name, ret);
}

static void t6030_sleep_wake_check_ps(struct apple_sleep *s, const char *step)
{
	const u32 *all = s->soc->ps_all.offset;
	const u32 *aon = s->soc->ps_aon_all.offset;
	int i;

	for (i = 0; i < s->soc->ps_all.count; i++)
		if (s->ps_late[i])
			dev_err(s->dev, "wake, %s: power word %#x not on: %#x\n",
				step, all[i], readl(s->ps + all[i]));
	for (i = 0; i < s->soc->ps_aon_all.count; i++)
		if (s->ps_aon_late[i])
			dev_err(s->dev, "wake, %s: always-on word %#x not on: %#x\n",
				step, aon[i], readl(s->ps_aon + aon[i]));
}

static void t6030_ps_parity_unstage(struct apple_sleep *s)
{
	unsigned int i;

	if (!t6030.parity_staged)
		return;
	for (i = 0; i < ARRAY_SIZE(t6030_ps_macos_on); i++)
		t6030_sleep_unstage(s, t6030_ps_macos_on[i], t6030.parity_on_saved[i]);
	for (i = 0; i < ARRAY_SIZE(t6030_ps_boot_auto); i++)
		t6030_sleep_unstage(s, t6030_ps_boot_auto[i], t6030.parity_auto_saved[i]);
	for (i = 0; i < ARRAY_SIZE(t6030_ps_macos_off); i++)
		t6030_sleep_unstage(s, t6030_ps_macos_off[i], t6030.parity_off_saved[i]);
}

static void t6030_ps_aon_back(struct apple_sleep *s)
{
	int i;
	u32 now;

	/* Restore post-commit ATC words in reverse (COMMON -> USB_AON -> USB) */
	for (i = T6030_T14_WORDS - 1; i >= 0; i--) {
		void __iomem *reg = t6030_atc_reg(s, i);

		if (!(t6030.atc_lowered & BIT(i)))
			continue;
		writel(t6030.atc_saved[i] & ~PS_FLAGS, reg);
		if (readl_poll_timeout_atomic(reg, now, FIELD_GET(PS_ACTUAL, now), 1,
					      PS_OFF_TIMEOUT_US) && i < 3)
			t6030_sleep_failed("ATC0 power word failed to return");
	}
	t6030.atc_lowered = 0;

	if (!t6030.parity_staged)
		return;
	t6030.parity_staged = false;
	for (i = ARRAY_SIZE(t6030_ps_aon_macos_off) - 1; i >= 0; i--) {
		u32 off = t6030_ps_aon_macos_off[i];
		u32 v = t6030.parity_aon_off_saved[i];

		if (t6030_is_atc0_aon(off))
			continue;
		if (!FIELD_GET(PS_ACTUAL, v))
			continue;
		writel(v & ~PS_FLAGS, s->ps_aon + off);
		readl_poll_timeout_atomic(s->ps_aon + off, now, FIELD_GET(PS_ACTUAL, now), 1,
					  PS_OFF_TIMEOUT_US);
	}
	for (i = ARRAY_SIZE(t6030_ps_aon_boot_auto) - 1; i >= 0; i--) {
		u32 off = t6030_ps_aon_boot_auto[i];
		u32 v = t6030.parity_aon_auto_saved[i];

		if (FIELD_GET(PS_ACTUAL, v))
			writel(v & ~PS_FLAGS, s->ps_aon + off);
	}
}

static int t6030_ps_force_active_restore(void __iomem *reg, struct t6030_ps_wake_sample *sample)
{
	u64 start = __arch_counter_get_cntpct();
	u32 keep;
	int ret;

	/* Keep the live AUTO state and omit status bits, as in sleep_ps_restore(). */
	keep = sample->saved & ~(PS_AUTO_ENABLE | PS_AUTO_STATE | PS_PARENT_MISSING |
				 PS_DEV_DISABLE | PS_FLAGS | PS_ACTUAL | PS_TARGET);
	keep |= (sample->before & PS_AUTO_STATE) | PS_TARGET;
	writel(keep, reg);
	ret = readl_poll_timeout_atomic(reg, sample->active,
					(sample->active & PS_ACTUAL) == PS_ACTUAL,
					1, PS_OFF_TIMEOUT_US);
	if (!ret && (sample->saved & PS_AUTO_ENABLE))
		writel(keep | PS_AUTO_ENABLE, reg);
	sample->after = readl(reg);
	sample->us = div_u64((__arch_counter_get_cntpct() - start) * USEC_PER_SEC,
			     arch_timer_get_cntfrq());

	return ret;
}

static void t6030_ps_rewake_pmp(struct apple_sleep *s, int sram_idx, int pmp_idx)
{
	struct t6030_ps_wake_sample *sram = &t6030.pms_sram_wake, *pmp = &t6030.pmp_wake;
	struct apple_sleep_coproc *c;
	void __iomem *sram_reg = s->ps + T6030_PS_PMS_SRAM, *pmp_reg = s->ps + T6030_PS_PMP;
	bool retry = apple_sleep_pmp_wake_error();
	int ret;

	/* Own both words even on timeout so the generic passes cannot retry them. */
	s->ps_done[sram_idx] = true;
	s->ps_done[pmp_idx] = true;
	t6030.pmp_wake_sampled = true;
	t6030.pmp_wake_timeout = 0;
	/* A failed wake can leave the live target off. Keep the original AUTO policy. */
	if (!retry)
		sram->saved = s->ps_commit[sram_idx];
	sram->before = readl(sram_reg);
	s->ps_rewoken++;
	ret = t6030_ps_force_active_restore(sram_reg, sram);

	*pmp = (struct t6030_ps_wake_sample) {
		.before = readl(pmp_reg),
		.saved = retry ? pmp->saved : s->ps_commit[pmp_idx],
	};
	if (ret) {
		t6030.pmp_wake_timeout = T6030_PS_PMS_SRAM;
		pmp->after = pmp->before;
	} else {
		s->ps_rewoken++;
		ret = t6030_ps_force_active_restore(pmp_reg, pmp);
		if (ret)
			t6030.pmp_wake_timeout = T6030_PS_PMP;
	}
	WRITE_ONCE(pmp_sram_failed, t6030.pmp_wake_timeout == T6030_PS_PMS_SRAM);
	WRITE_ONCE(pmp_wake_error, ret);
	c = t6030_pmp_coproc();
	if (c)
		c->wake_err = ret;
}

static void t6030_ps_rewake_mid(struct apple_sleep *s)
{
	const struct apple_sleep_words *all = &s->soc->ps_all;
	struct apple_sleep_words word = { .count = 1 };
	int sram_idx, pmp_idx;
	unsigned int i;

	sram_idx = sleep_ps_find(all->offset, all->count, T6030_PS_PMS_SRAM);
	pmp_idx = sleep_ps_find(all->offset, all->count, T6030_PS_PMP);
	if (sram_idx < 0 || pmp_idx < 0 ||
	    (!(s->ps_commit[pmp_idx] & PS_TARGET) && !apple_sleep_pmp_wake_error())) {
		sleep_ps_rewake_words(s, &t6030_wake_mid_words, false);
		return;
	}

	for (i = 0; i < ARRAY_SIZE(t6030_ps_wake_mid); i++) {
		word.offset = &t6030_ps_wake_mid[i];
		if (*word.offset == T6030_PS_PMS_SRAM)
			t6030_ps_rewake_pmp(s, sram_idx, pmp_idx);
		else if (*word.offset != T6030_PS_PMP)
			sleep_ps_rewake_words(s, &word, false);
	}
}

static void t6030_sleep_wake(struct apple_sleep *s)
{
	void __iomem *gpu = t6030.blk[T6030_BLK_PS_GPU];
	unsigned int i;

	/* B25f/B25g: the SLC on again before anything else (owner rule: SLC ON always) */
	t6030_t339_slc_on(s);
	s->pins_lost = s->pins_saved_valid;
	/* Then what B25 lowered behind genpd's back, and the GP PCIe as macOS brings it back */
	t6030_t336_undo(s);

	sleep_note(s, 0x70);
	for (i = 0; i < T6030_WAKE_WORDS; i++) {
		t6030.wake_status[i] = readl(s->wake + T6030_WAKE_STATUS + 4 * i);
		if (i < ARRAY_SIZE(s->wake_status))
			s->wake_status[i] = t6030.wake_status[i];
	}
	t6030_sleep_wake_seq(&t6030.wake_early, "apple,seq-wake-early");
	sleep_note(s, 0x71);

	/* Restore pre-entry commit table so sleep_ps_rewake brings Linux's domains back */
	if (t6030.auto_staged)
		for (i = 0; i < ARRAY_SIZE(t6030_auto_off); i++)
			t6030_sleep_unstage(s, t6030_auto_off[i], t6030.auto_saved[i]);
	for (i = 0; i < t6030.nlowered; i++)
		t6030_sleep_unstage(s, t6030_lowered[i], t6030.lowered_saved[i]);
	t6030_ps_parity_unstage(s);
	t6030.auto_staged = false;
	t6030.nlowered = 0;

	sleep_ps_rewake_begin(s);
	sleep_ps_rewake_words(s, &t6030_wake_early_words, false);
	sleep_ps_rewake_settle(s);
	/* Every AP pin reset in the sleep: put them back once GPIO is on */
	apple_sleep_restore_pins();

	t6030_wake_afr_on(s);
	for (i = 0; i < ARRAY_SIZE(t6030_wake_lowered); i++) {
		u32 off = t6030_wake_lowered[i].offset;
		void __iomem *r = (off & SLEEP_PS_WAKE_AON) ?
				  s->ps_aon + (off & ~SLEEP_PS_WAKE_AON) : s->ps + off;

		writel(t6030_wake_lowered[i].val, r);
		readl(r);
	}
	for (i = 0; gpu && i < ARRAY_SIZE(t6030_wake_gpu); i++) {
		writel(t6030_wake_gpu[i].val, gpu + t6030_wake_gpu[i].offset);
		readl(gpu + t6030_wake_gpu[i].offset);
	}
	/* HV rec 1399116: PTD wake seed 0x10000 */
	if (t6030.ptd_update) {
		if (t6030.ptd_read)
			readq(t6030.ptd_read + T6030_PTD_TGT_READ);
		writeq(T6030_MASK_LATE, t6030.ptd_update + T6030_PTD_REQUEST);
	}
	t6030_sleep_wake_check_ps(s, "before the memory side");
	sleep_note(s, 0x72);

	t6030_sleep_wake_seq(&t6030.wake, "apple,seq-wake");
	if (t6030.mem_configured) {
		t6030_mem_config_run(T6030_MEM_CONFIG_TAIL, ARRAY_SIZE(t6030_mem_config));
		t6030_mem_perf(s);
	}
	sleep_note(s, 0x73);

	t6030_ps_rewake_mid(s);
	if (t6030.wake_masks_staged) {
		t6030.rtc_ap_after = t6030.wake_status[T6030_WAKE_RTC_WORD];
		t6030.rtc_spmi_after = readl(s->spmi + T6030_SPMI_ACK(0));
		t6030.rtc_other_armed = 0;
		for (i = 0; i < T6030_WAKE_WORDS; i++) {
			u32 armed = t6030.wake_status[i] & ~t6030.rtc_arm_masks[i];

			if (i == T6030_WAKE_RTC_WORD)
				armed &= ~T6030_WAKE_RTC_BIT;
			t6030.rtc_other_armed |= armed;
		}
		t6030.rtc_proof_valid = true;
	}
	/* HV recs 1400739..1400754: SPMI wake IRQ ack & mask restore */
	writel(T6030_SPMI_WAKE_ACK0, s->spmi + T6030_SPMI_ACK(0));
	writel(T6030_SPMI_WAKE_MASK0, s->spmi + T6030_SPMI_MASK(0));
	writel(T6030_SPMI_A0_WAKE_ACK2, s->spmi_a0 + T6030_SPMI_ACK(2));
	writel(T6030_SPMI_A0_WAKE_MASK2, s->spmi_a0 + T6030_SPMI_MASK(2));
	t6030_sleep_undo_regs(s);
	sleep_note(s, 0x74);

	sleep_ps_rewake_words(s, &t6030_wake_late_words, false);

	sleep_ps_rewake_rest(s);

	t6030_ps_aon_back(s);

	if (t6030.gate_dispext1_staged) {
		writel(t6030.gate_dispext1_saved, s->pwrgate + T6030_PWRGATE_DISPEXT1);
		t6030.gate_dispext1_staged = false;
	}

	t6030_sleep_wake_check_ps(s, "at the end");
	t6030.pmu_wake_pending = true;
	sleep_note(s, 0x75);
}

/* HV recs 1401872..1401960: PMU RTC control read, stage 0xf801 = 0xfe, 7 status reads */
static void t6030_sleep_pmu_wake(struct apple_sleep *s)
{
	u32 runtime;
	u8 ctl = 0, stage = 0xfe;
	int ret;

	if (t6030.pmp_wake_sampled) {
		const struct t6030_ps_wake_sample *sram = &t6030.pms_sram_wake;
		const struct t6030_ps_wake_sample *pmp = &t6030.pmp_wake;
		u32 timeout = t6030.pmp_wake_timeout;
		char buf[192];

		t6030.pmp_wake_sampled = false;
		snprintf(buf, sizeof(buf),
			 "PMP wake before/saved/active/after: 0x4d0 %08x/%08x/%08x/%08x %uus, 0x4c8 %08x/%08x/%08x/%08x %uus",
			 sram->before, sram->saved, sram->active, sram->after, sram->us,
			 pmp->before, pmp->saved, pmp->active, pmp->after, pmp->us);
		if (timeout)
			dev_err(s->dev, "%s, timeout at %#x%s\n", buf, timeout,
				timeout == T6030_PS_PMS_SRAM ? " (PMP skipped)" : "");
		else
			dev_info(s->dev, "%s\n", buf);
	}

	if (t6030.rtc_proof_valid) {
		t6030.rtc_proof_valid = false;
		dev_info(s->dev, "J516s RTC arm masks %08x %08x %08x %08x %08x %08x %08x\n",
			 t6030.rtc_arm_masks[0], t6030.rtc_arm_masks[1], t6030.rtc_arm_masks[2],
			 t6030.rtc_arm_masks[3], t6030.rtc_arm_masks[4], t6030.rtc_arm_masks[5],
			 t6030.rtc_arm_masks[6]);
		dev_info(s->dev,
			 "J516s RTC proof ap_before=%08x ap_after=%08x spmi_before=%08x spmi_after=%08x other_armed=%08x\n",
			 t6030.rtc_ap_before, t6030.rtc_ap_after, t6030.rtc_spmi_before,
			 t6030.rtc_spmi_after, t6030.rtc_other_armed);
	}

	if (!t6030.pmu_wake_pending)
		return;
	t6030.pmu_wake_pending = false;
	runtime = readl(s->spmi + SPMI_NOTIFY_ENABLE);
	ret = t6030_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_READL,
			     T6030_RTC_CTL, NULL, &ctl, 1);
	t6030_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_WRITEL, 0xf801,
		       &stage, NULL, 1);
	writel(runtime, s->spmi + SPMI_NOTIFY_ENABLE);
	t6030_last_pmu_reads(s);
	dev_info(s->dev, "T6030: PMU wake RTC control %#x (%d), stage 0xfe\n", ctl, ret);
}

/* ============================================================================
 * Per-core WFI arming (macOS literal 0x3000000 + EL1 WFI, matching sleep-t8122.h)
 * ============================================================================
 */
static int t6030_sleep_cpu_prepare(u64 mpidr)
{
	return 0;
}

static void t6030_sleep_cpu_restore(u64 mpidr)
{
}

static void t6030_deep_wfi_arm(void)
{
	sysreg_clear_set_s(T6030_CYC_OVRD,
			   T6030_CYC_OVRD_WFI_MODE | T6030_CYC_OVRD_DISABLE_WFI_RET,
			   FIELD_PREP(T6030_CYC_OVRD_WFI_MODE, 3));
	sysreg_clear_set_s(SYS_APL_DEEP_SLEEP, 0, DEEP_SLEEP_ENABLE);
	isb();
	if (is_kernel_in_hyp_mode()) {
		dsb(sy);
		t8142_el1_wfi();
	}
}

/* ============================================================================
 * Coprocessor gates & profile descriptor
 * ============================================================================
 */
static bool t6030_macos_off_at_commit(u32 offset)
{
	return sleep_ps_find(t6030_ps_macos_off, ARRAY_SIZE(t6030_ps_macos_off), offset) >= 0;
}

static const struct apple_sleep_gate_coproc t6030_gate_coprocs[] = {
	{ .path = "/soc/dcp@28ec00000", .must_stop = true, .ps = T6030_PS_DISP_CPU },
	{ .path = "/soc/dcp@2d2c00000", .must_stop = true, .ps = T6030_PS_DISPEXT0_CPU },
	{ .path = "/soc/dcp@2d6c00000", .must_stop = true, .ps = T6030_PS_DISPEXT1_CPU },
	{ .path = "/soc/dma-controller@289c00000", .must_stop = true, .ps = T6030_PS_SIO_CPU,
	  .explicit_run_index = true, .run_index = 0 },
	{ .path = "/soc/nvme@38dcc0000", .must_stop = true, .ps = T6030_PS_ANS,
	  .explicit_run_index = true, .run_index = 1 },
	{ .path = "/soc/sep@29e400000" },
	{ .path = "/soc/mtp@37a400000" },
	{ .path = "/soc/aop@374c00000" },
	{ .path = "/soc/smc@36c400000" },
	{ .path = "/soc/gpu@292400000" },
};

static const struct apple_sleep_word t6030_gate_off[] = {
	{ "ATC0_PCIE", 0x518 }, { "ATC0_CIO", 0x520 },
	{ "ATC1_PCIE", 0x528 }, { "ATC1_CIO", 0x530 },
	{ "ATC2_PCIE", 0x538 }, { "ATC2_CIO", 0x540 },
	{ "ATC3_PCIE", 0x548 }, { "ATC3_CIO", 0x550 },
	{ "ATC0_CIO_PCIE", 0x570 }, { "ATC0_CIO_USB", 0x578 },
	{ "ATC1_CIO_PCIE", 0x580 }, { "ATC1_CIO_USB", 0x588 },
	{ "ATC2_CIO_PCIE", 0x590 }, { "ATC2_CIO_USB", 0x598 },
	{ "ATC3_CIO_PCIE", 0x5a0 }, { "ATC3_CIO_USB", 0x5a8 },
};

/* ADT /arm-io/pmgr/ap-wake-sources on T6030 (J516s) */
static const struct apple_sleep_wake_name t6030_wake_names[] = {
	{ 3, "AOP.CPUWakeupAP" }, { 51, "AOP.OutboxNotEmpty" },
	{ 74, "AOP.SPMI0.SW3" }, { 83, "AOP.SPMI1.SW3" },
	{ 87, "ATC0.CIOWakeup" }, { 88, "ATC0.USBWakeup" },
	{ 89, "ATC1.CIOWakeup" }, { 90, "ATC1.USBWakeup" },
	{ 91, "ATC2.CIOWakeup" }, { 92, "ATC2.USBWakeup" },
	{ 93, "ATC3.CIOWakeup" }, { 94, "ATC3.USBWakeup" },
	{ 104, "MTP.DOCK.CHANNELS.AP0.IRQ" }, { 111, "MTP.GPIO.IRQ4" },
	{ 113, "MTP.GPIO.IRQ6" }, { 132, "NUB.APWakeupTime" },
	{ 133, "NUB.APWatchdog" }, { 147, "NUB.GPIO.IRQ6" },
	{ 159, "NUB.SPMI0.SW3" }, { 169, "NUB.SPMI1.SW3" },
	{ 185, "NUB.WakeupAP" }, { 190, "SMC.CPUWakeupAP" },
	{ 214, "SMC.OutboxNotEmpty" },
};

static const struct apple_sleep_ops t6030_sleep_ops = {
	.deep_wfi_arm = t6030_deep_wfi_arm,
	.resume = cpu_resume,
	.aic_mask_all = aic_sleep_mask_all,
	.aic_ack = aic_sleep_ack,
	.aic_restore = aic_sleep_restore,
	.map_regs = t6030_sleep_map_regs,
	.display_off = t6030_sleep_display_off,
	.before_enclave = t6030_sleep_before_enclave,
	.final_check = t6030_sleep_final_check,
	.prepare_regs = t6030_sleep_prepare_regs,
	.undo_regs = t6030_sleep_undo_regs,
	.after_ans = t6030_sleep_after_ans,
	.after_early = t6030_sleep_after_early,
	.commit_notice = t6030_sleep_commit_notice,
	.commit_regs = t6030_sleep_commit_regs,
	.pre_commit = t6030_sleep_pre_commit,
	.post_timer = t6030_sleep_post_timer,
	.wfi_again = t6030_sleep_wfi_again,
	.wake = t6030_sleep_wake,
	.pmu_wake = t6030_sleep_pmu_wake,
	.cpu_prepare = t6030_sleep_cpu_prepare,
	.cpu_restore = t6030_sleep_cpu_restore,
	.macos_off_at_commit = t6030_macos_off_at_commit,
};

static const struct apple_sleep_soc t6030_sleep_soc = {
	.ops = &t6030_sleep_ops,
	.smc_policy = &t6030_smc_policy,
	.early_context = true,
	.own_wake = true,
	.pen_deep = true,
	.el1_wfi = true,
	.no_wd2 = true,
	.gp_host_apart = true,
	.failed_stop_ends_sleep = true,
	.no_pmu_notes = true,
	.ps_aon_debug_switch = 0xb0,
	.wake_words = T6030_WAKE_WORDS,
	.wake_names = t6030_wake_names,
	.nwake_names = ARRAY_SIZE(t6030_wake_names),
	.pmu_usid = 0xb,
	.pmu_sleep_reg = 0xf801,
	.pmu_sleep_val = 0x50,
	.spmi_notify_sleep = 0x2000001,
	.cpu_cluster_affinity = 1,
	.cpu_clusters = 2,
	.cpu_cores_per_cluster = 6,
	.cpu_start_stride = 6,
	.cpu_start_every_cluster = true,
	.cluster_cpu = { T6030_CLUSTER_E, T6030_CLUSTER_P },
	.ncluster_cpu = 2,
	.ndisp = 3,
	.display_order = { 0, 2, 1 },
	.ps = {
		.disp = {
			{ T6030_PS_DISP_CPU, T6030_PS_DISP_FE, T6030_PS_DISP_SYS },
			{ T6030_PS_DISPEXT0_CPU, T6030_PS_DISPEXT0_FE, T6030_PS_DISPEXT0_SYS },
			{ T6030_PS_DISPEXT1_CPU, T6030_PS_DISPEXT1_FE, T6030_PS_DISPEXT1_SYS },
		},
		.sio_cpu = T6030_PS_SIO_CPU,
		.sep = T6030_PS_SEP,
		.ap_tmm = T6030_PS_AP_TMM,
		.gpio = T6030_PS_GPIO,
		.ans = T6030_PS_ANS,
		.apcie_gp = T6030_PS_APCIE_GP,
		.apcie_sys_gp = T6030_PS_APCIE_SYS_GP,
		.apcie_st = T6030_PS_APCIE_ST,
		.apcie_sys_st = T6030_PS_APCIE_SYS_ST,
		.apcie_phy_sw = T6030_PS_APCIE_PHY_SW,
	},
	.gate_coprocs = t6030_gate_coprocs,
	.ngate_coprocs = ARRAY_SIZE(t6030_gate_coprocs),
	.gate_off = t6030_gate_off,
	.ngate_off = ARRAY_SIZE(t6030_gate_off),
	.gate_fail_closed = true,
	.ps_all = SLEEP_WORDS(t6030_ps_all),
	.ps_aon_all = SLEEP_WORDS(t6030_ps_aon_all),
	.ps_macos_on = SLEEP_WORDS(t6030_ps_macos_on),
	.ps_macos_off = SLEEP_WORDS(t6030_ps_macos_off),
	.ps_aon_macos_off = SLEEP_WORDS(t6030_ps_aon_macos_off),
	.ps_boot_auto = SLEEP_WORDS(t6030_ps_boot_auto),
	.ps_aon_boot_auto = SLEEP_WORDS(t6030_ps_aon_boot_auto),
	.ps_wake_order = SLEEP_WORDS(t6030_ps_wake_order),
	.ps_aon_wake_order = SLEEP_WORDS(t6030_ps_aon_wake_order),
};

/* Restore the GP PCIe link after bringing the SLC back. */
static u8 t336_apcie_ran, t336_apcie_slow;
static u32 t336_apcie_phy = U32_MAX;

/*
 * Per step (0 APCIE_GP, 1 +0x510, 2 APCIE_SYS_GP, 3 APCIE_ST, 4 APCIE_SYS_ST, 5 PHY_SW down, 6
 * PHY_SW up)
 */
#define T340_STEPS	7
static unsigned int t340_step;
static u8 t340_slow_mask;
static u32 t340_before[T340_STEPS], t340_end[T340_STEPS];
static u16 t340_us[T340_STEPS];

/*
 * A PS word as macOS writes it at the wake, polled to @actual, then its second word (the auto
 * bit)
 */
static void t336_apcie_ps(u32 off, u32 first, u32 then, u32 actual)
{
	void __iomem *r = t336_reg(T336_PS_PA + off);
	unsigned int i = t340_step++, n;
	u32 v = 0;

	if (!r || i >= T340_STEPS)
		return;
	t340_before[i] = readl(r);
	writel(first, r);
	for (n = 0; n <= 1000; n++) {
		v = readl(r);
		if (FIELD_GET(PS_ACTUAL, v) == actual)
			break;
		udelay(1);
	}
	if (n > 1000) {
		t336_apcie_slow++;
		t340_slow_mask |= BIT(i);
	}
	t340_end[i] = v;
	t340_us[i] = n;
	if (then)
		writel(then, r);
}

/*
 * macOS's GP clocks before its PHY_SW raise (three captures, identical); what the wake reads
 * first, for the record
 */
static u8 t341_ran;
static u32 t341_seen[6];

static void t341_rw(void __iomem *base, u32 off, u32 val, u32 *seen)
{
	u32 v = readl(base + off);

	if (seen)
		*seen = v;
	writel(val, base + off);
}

static void t6030_t341_gp_clocks(void)
{
	void __iomem *a = t6030.gp_axi2af, *c = t341_cio3pll, *k = t6030.gp_clkgen;

	t341_ran = 0;
	if (!a || !c || !k)
		return;
	readl(a + 0x34);
	readl(a + 0x38);
	t341_rw(a, 0x0, 0x211, &t341_seen[0]);
	readl(a + 0xc);
	readl(a + 0x10);
	t341_rw(a, 0x108, 0x100031, NULL);
	readl(a + 0x10c);
	readl(a + 0x110);
	t341_rw(a, 0x600, 0xc0110001, &t341_seen[1]);
	t341_rw(a, 0xc00, 0x1ffffff, NULL);
	readl(a + 0xd48);
	readl(a + 0xe58);
	t341_rw(a, 0x1000, 0x101, &t341_seen[2]);
	t341_rw(c, 0x0, 0x81f55, &t341_seen[3]);
	t341_rw(c, 0x24, 0x818, NULL);
	t341_rw(c, 0x28, 0xb18, NULL);
	readl(c + 0x38);
	t341_rw(c, 0x4c, 0x1f800095, NULL);
	t341_rw(c, 0xe4, 0x1024201, NULL);
	t341_rw(c, 0xfc, 0x30b40b4, NULL);
	t341_rw(k, 0x0, 0x23d, &t341_seen[4]);
	t341_rw(k, 0x4, 0x80000030, &t341_seen[5]);
	t341_rw(k, 0x0, 0x239, NULL);
	readl(k + 0x0);
	readl(k + 0x0);
	writel(0x239, k + 0x0);
	t341_ran = 1;
}

/*
 * macOS's common up after its PHY_SW raise, in order (sleep-t6030-gp-wake.h). A write is
 * macOS's value; a read waits
 * up to 1 ms for macOS's value (its handshakes: a written request's acknowledge bit), counting
 * the ones that don't
 * come. +1 bit 0 ran, bit 1 the poll timed out, bit 7 a block not mapped.
 */
static u8 t342_flags;
static u16 t342_done, t342_miss, t342_first_miss = 0xffff;
static u32 t342_first_val, t342_rc_stat;

static void __iomem *t342_blk(u8 b)
{
	switch (b) {
	case T6030_GPW_RC:
		return t342_gpw_rc;
	case T6030_GPW_PHY_COMMON:
		return t342_gpw_common;
	case T6030_GPW_PHY_SHARED:
		return t6030.gp_phy;
	case T6030_GPW_PHY_IP:
		return t6030.gp_phy_ip;
	}
	return NULL;
}

static void t6030_t342_gp_common(void)
{
	unsigned int i, n;
	u8 b;

	t342_flags = 0;
	t342_done = 0;
	t342_miss = 0;
	t342_first_miss = 0xffff;
	for (b = 0; b < T6030_GPW_BLOCKS; b++)
		if (!t342_blk(b)) {
			t342_flags |= BIT(7);
			return;
		}
	t342_flags |= BIT(0);
	for (i = 0; i < ARRAY_SIZE(t6030_gp_wake); i++) {
		const struct t6030_gpw *g = &t6030_gp_wake[i];
		void __iomem *r = t342_blk(g->blk) + g->off;
		u32 v = 0;

		if (g->op == T6030_GPW_WRITE) {
			writel(g->val, r);
		} else {
			for (n = 0; n <= 1000; n++) {
				v = readl(r);
				if (v == g->val)
					break;
				udelay(1);
			}
			if (n > 1000) {
				if (!t342_miss++) {
					t342_first_miss = i;
					t342_first_val = v;
				}
				if (g->op == T6030_GPW_POLL)
					t342_flags |= BIT(1);
			}
		}
		t342_done = i + 1;
	}
	t342_rc_stat = readl(t342_gpw_rc + 0x58);
}

static void t6030_t336_apcie_steps(struct apple_sleep *s)
{
	void __iomem *p167 = t6030_t335_reg(0x34710029cULL), *p168 = t6030_t335_reg(0x3471002a0ULL);

	/* The pins only with GPIO on: B24's PERST# writes hung with it off */
	if (!sleep_ps_on(s, T6030_PS_GPIO)) {
		p167 = NULL;
		p168 = NULL;
		t336_apcie_slow |= BIT(7);
	}
	t336_apcie_ps(0x500, 0x4f, 0x1000004f, 0xf);		/* APCIE_GP */
	t336_apcie_ps(0x510, 0xf00200f, 0x1f00200f, 0xf);
	t336_apcie_ps(0x558, 0xf00200f, 0x1f00200f, 0xf);	/* APCIE_SYS_GP */
	t336_apcie_ps(0x568, 0xf, 0x1000000f, 0xf);		/* APCIE_ST */
	t336_apcie_ps(0x5b0, 0xf00000f, 0x1f00000f, 0xf);	/* APCIE_SYS_ST */
	t336_apcie_ps(0x5b8, 0xf000340, 0, 0);			/* APCIE_PHY_SW down */
	t336_apcie_ran |= BIT(0);
	/* macOS: 10.7 ms from PHY_SW down to the pins */
	mdelay(10);
	udelay(700);
	if (p167) {
		readl(p167);
		writel(0x76802, p167);
		writel(0x76a02, p167);
		t336_apcie_ran |= BIT(1);
	}
	if (p168) {
		readl(p168);
		writel(0x76802, p168);
		writel(0x76a02, p168);
		t336_apcie_ran |= BIT(2);
	}
	/* macOS: 1.6 ms from the pins to PHY_SW up, its GP clocks on right before it */
	udelay(1600);
	t6030_t341_gp_clocks();
	t336_apcie_ps(0x5b8, 0xf00000f, 0x1f00000f, 0xf);	/* APCIE_PHY_SW up, then auto */
	t336_apcie_ran |= BIT(3);
	/* macOS: its common up right after */
	if (!(t340_slow_mask & BIT(6)))
		t6030_t342_gp_common();
}

/* +6 bit 7 set: GPIO was off, the pins left alone */
static void t6030_t336_apcie_wake(struct apple_sleep *s)
{
	void __iomem *r = t336_reg(T336_PS_PA + 0x5b8);

	t336_apcie_ran = 0;
	t336_apcie_slow = 0;
	t340_step = 0;
	t340_slow_mask = 0;
	t6030_t336_apcie_steps(s);
	t336_apcie_phy = r ? readl(r) : U32_MAX;
}

static void t6030_t336_undo(struct apple_sleep *s)
{
	int i;

	for (i = ARRAY_SIZE(t336_lower_order) - 1; i >= 0; i--) {
		const struct t336_ps *w = &t336_all[t336_lower_order[i]];
		void __iomem *r = t336_reg(w->pa);
		u32 v;

		if (!r || !(t336_lowered & BIT(i)))
			continue;
		v = readl(r);
		writel((v & ~T336_BITS) | (t336_saved[i] & T336_BITS), r);
		readl_poll_timeout_atomic(r, v,
					  FIELD_GET(PS_ACTUAL, v) ==
						  (t336_saved[i] & GENMASK(3, 0)),
					  1, 1000);
	}
	t336_lowered = 0;
	{
		unsigned long bit;

		for_each_set_bit(bit, t336_extra_lowered, ARRAY_SIZE(t336_all)) {
			const struct t336_ps *w = &t336_all[bit];
			void __iomem *r = t336_reg(w->pa);
			u32 v;

			if (!r)
				continue;
			v = readl(r);
			writel((v & ~T336_BITS) | (t336_extra_saved[bit] & T336_BITS), r);
			readl_poll_timeout_atomic(r, v,
						  FIELD_GET(PS_ACTUAL, v) ==
							  (t336_extra_saved[bit] & GENMASK(3, 0)),
						  1, 1000);
		}
		bitmap_zero(t336_extra_lowered, ARRAY_SIZE(t336_all));
	}
	if (t336_on())
		for (i = 0; i < ARRAY_SIZE(t336_on_order); i++)
			t336_set(&t336_all[t336_on_order[i]]);
	if (sleep_ps_on(s, T6030_PS_GPIO))
		apple_sleep_restore_pins();
	t6030_t336_apcie_wake(s);
}
