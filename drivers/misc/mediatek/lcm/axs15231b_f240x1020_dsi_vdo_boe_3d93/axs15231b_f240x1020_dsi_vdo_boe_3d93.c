#ifndef BUILD_LK
#include <linux/string.h>
#include <linux/kernel.h>
#endif

#include "lcm_drv.h"

/*
 * axs15231b_f240x1020_dsi_vdo_boe_3d93
 *
 * The panel register table is applied by the bootloader; the stock
 * closed-source kernel only sends sleep-out / display-on (0x11, 0x29) on
 * init/resume and sleep-in (0x28, 0x10) on suspend, with the reset pulse and
 * delays below recovered from the stock lcm_init()/lcm_suspend().
 *
 * Earlier revisions replayed a full public AXS15231B register table and
 * toggled the reset pin inside lcm_suspend(), which left the panel unable to
 * come back after screen off.
 */

#define FRAME_WIDTH   (240)
#define FRAME_HEIGHT  (1020)

#define REGFLAG_DELAY        (0xFE)
#define REGFLAG_END_OF_TABLE (0xFF)

#ifndef TRUE
#define TRUE 1
#endif
#ifndef FALSE
#define FALSE 0
#endif

static LCM_UTIL_FUNCS lcm_util = {0};

#define SET_RESET_PIN(v) (lcm_util.set_reset_pin((v)))
#define UDELAY(n)        (lcm_util.udelay(n))
#define MDELAY(n)        (lcm_util.mdelay(n))

#define dsi_set_cmdq_V2(cmd, count, ppara, force_update) \
	lcm_util.dsi_set_cmdq_V2(cmd, count, ppara, force_update)
#define dsi_set_cmdq(pdata, queue_size, force_update) \
	lcm_util.dsi_set_cmdq(pdata, queue_size, force_update)
#define wrtie_cmd(cmd) lcm_util.dsi_write_cmd(cmd)
#define write_regs(addr, pdata, byte_nums) lcm_util.dsi_write_regs(addr, pdata, byte_nums)
#define read_reg(cmd) lcm_util.dsi_dcs_read_lcm_reg(cmd)
#define read_reg_v2(cmd, buffer, buffer_size) \
	lcm_util.dsi_dcs_read_lcm_reg_v2(cmd, buffer, buffer_size)

struct LCM_setting_table {
	unsigned int cmd;
	unsigned char count;
	unsigned char para_list[64];
};

static struct LCM_setting_table lcm_sleep_in_setting[] = {
	{0x28, 1, {0x00}},
	{REGFLAG_DELAY, 0, {120}},
	{0x10, 1, {0x00}},
	{REGFLAG_DELAY, 0, {120}},
	{REGFLAG_END_OF_TABLE, 0, {0}},
};

static struct LCM_setting_table lcm_init_setting[] = {
	{0x11, 1, {0x00}},
	{REGFLAG_DELAY, 0, {120}},
	{0x29, 1, {0x00}},
	{REGFLAG_DELAY, 0, {20}},
	{REGFLAG_END_OF_TABLE, 0, {0}},
};

static void push_table(struct LCM_setting_table *table, unsigned int count, unsigned char force_update)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		unsigned int cmd = table[i].cmd;
		switch (cmd) {
		case REGFLAG_DELAY:
			MDELAY(table[i].para_list[0]);
			break;
		case REGFLAG_END_OF_TABLE:
			break;
		default:
			dsi_set_cmdq_V2(cmd, table[i].count, table[i].para_list, force_update);
			MDELAY(1);
			break;
		}
	}
}

static void lcm_set_util_funcs(const LCM_UTIL_FUNCS *util)
{
	memcpy(&lcm_util, util, sizeof(LCM_UTIL_FUNCS));
}

static void lcm_get_params(LCM_PARAMS *params)
{
	memset(params, 0, sizeof(LCM_PARAMS));

	params->type = LCM_TYPE_DSI;
	params->width = FRAME_WIDTH;
	params->height = FRAME_HEIGHT;
	params->dbi.te_mode = LCM_DBI_TE_MODE_DISABLED;
	params->dbi.te_edge_polarity = LCM_POLARITY_RISING;

	params->dsi.mode = SYNC_PULSE_VDO_MODE;

	params->dsi.LANE_NUM = LCM_TWO_LANE;

	params->dsi.data_format.color_order = LCM_COLOR_ORDER_RGB;
	params->dsi.data_format.trans_seq = LCM_DSI_TRANS_SEQ_MSB_FIRST;
	params->dsi.data_format.padding = LCM_DSI_PADDING_ON_LSB;
	params->dsi.data_format.format = LCM_DSI_FORMAT_RGB888;

	params->dsi.PS = LCM_PACKED_PS_24BIT_RGB888;

	params->physical_width = 40;
	params->physical_height = 170;

	params->dsi.intermediat_buffer_num = 0;
	params->dsi.packet_size = 256;

	/* porch values extracted from the closed kernel lcm_get_params() */
	params->dsi.vertical_sync_active = 10;
	params->dsi.vertical_backporch = 60;
	params->dsi.vertical_frontporch = 120;
	params->dsi.vertical_active_line = FRAME_HEIGHT;

	params->dsi.horizontal_sync_active = 10;
	params->dsi.horizontal_backporch = 60;
	params->dsi.horizontal_frontporch = 40;
	params->dsi.horizontal_active_pixel = FRAME_WIDTH;

	params->dsi.PLL_CLOCK = 294;
	params->dsi.noncont_clock = 1;
	params->dsi.noncont_clock_period = 1;
}

static void lcm_init(void)
{
	SET_RESET_PIN(1);
	MDELAY(70);
	SET_RESET_PIN(0);
	MDELAY(70);
	SET_RESET_PIN(1);
	MDELAY(130);

	push_table(lcm_init_setting,
		sizeof(lcm_init_setting) / sizeof(struct LCM_setting_table), 1);
}

static void lcm_suspend(void)
{
	push_table(lcm_sleep_in_setting,
		sizeof(lcm_sleep_in_setting) / sizeof(struct LCM_setting_table), 1);
}

static void lcm_resume(void)
{
	lcm_init();
}

static unsigned int lcm_compare_id(void)
{
	/* Single panel project: always claim this driver */
	return 1;
}

LCM_DRIVER axs15231b_f240x1020_dsi_vdo_boe_3d93 = {
	.name = "axs15231b_f240x1020_dsi_vdo_boe_3d93",
	.set_util_funcs = lcm_set_util_funcs,
	.get_params = lcm_get_params,
	.init = lcm_init,
	.suspend = lcm_suspend,
	.resume = lcm_resume,
	.compare_id = lcm_compare_id,
};
