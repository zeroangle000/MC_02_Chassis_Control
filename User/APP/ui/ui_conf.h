#ifndef _UI_CONF_H
#define _UI_CONF_H

#include "lcd.h"
#include <stdint.h>

/*---------- 槽位与节拍常量 ----------*/

#define UI_SLOT_NUM         7u      //界面占用配色槽位数（需 <= LCD_REGION_COUNT）
#define UI_SLOT_TITLE       0u      //标题槽位
#define UI_SLOT_ROW0        1u      //内容首行槽位
#define UI_SLOT_FOOTER      6u      //底部提示槽位

#define UI_KEY_SCAN_MS      20u     //按键扫描周期 50Hz（与 lcd_key.c 一致）
#define UI_REFRESH_MS       200u    //实时监视页刷新周期 5Hz

/*---------- 布局常量（横屏 280x240） ----------*/

#define UI_MENU_NUM         4u      //主菜单条目数
#define UI_VISIBLE_ROWS     5u      //屏幕可显示内容行数

#define UI_TITLE_X          8u
#define UI_TITLE_Y          6u
#define UI_TITLE_SIZE       24u
#define UI_TITLE_LEN        22u

#define UI_ROW_X            8u
#define UI_ROW_Y0           42u
#define UI_ROW_BIG_STEP     34u     //24号字行距
#define UI_ROW_BIG_SIZE     24u
#define UI_ROW_BIG_LEN      22u     //8 + 22*12 = 272 <= 280

#define UI_ROW_SML_STEP     32u     //16号字行距
#define UI_ROW_SML_SIZE     16u
#define UI_ROW_SML_LEN      33u     //8 + 33*8 = 272 <= 280

#define UI_FOOTER_X         8u
#define UI_FOOTER_Y         216u
#define UI_FOOTER_SIZE      16u
#define UI_FOOTER_LEN       33u

/*---------- 配色主题 ----------*/

#define UI_COLOR_BG         BLACK
#define UI_COLOR_TITLE      CYAN
#define UI_COLOR_FOOTER     YELLOW
#define UI_COLOR_TEXT       GRAY
#define UI_COLOR_SEL_FG     WHITE
#define UI_COLOR_SEL_BG     BLUE
#define UI_COLOR_EDIT_FG    BLACK
#define UI_COLOR_EDIT_BG    YELLOW
#define UI_COLOR_OK         GREEN
#define UI_COLOR_WARN       YELLOW
#define UI_COLOR_ERR        RED
#define UI_COLOR_INFO       CYAN


#endif
