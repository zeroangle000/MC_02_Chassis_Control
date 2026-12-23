#include "ui.h"
#include "ui_conf.h"
#include "chassis_control.h"
#include "chassis_task.h"
#include "sbus.h"
#include "lcd.h"
#include "math_util.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/**
 * 由gemini生成，测试的时候先将就着用，
 * 之后考虑进行修改优化替代
 * 
 */

/* lcd.c 引用的全局配色区域表（0=标题栏，1..5=内容行，6=底部提示，7=预留） */
LcdColorRegion color_region[LCD_REGION_COUNT];
const uint8_t lcd_region_count = LCD_REGION_COUNT;

/*---------- 调参表定义 ----------*/

static const char *const Ui_Menu_Names[UI_MENU_NUM] =
{
    "PARAM",
    "STATUS",
    "SBUS",
    "EXIT"
};

static const Ui_Param_Item_t Ui_Param_Table[] =
{
    { .Name = "DJI_KP", .Value = &chassis_dji_control.Duo_Pid_Conf.Kp, .Step = 0.5f,  .Min = 0.0f, .Max = 100.0f, .Decimals = 1u },
    { .Name = "DJI_KI", .Value = &chassis_dji_control.Duo_Pid_Conf.Ki, .Step = 0.05f, .Min = 0.0f, .Max = 20.0f,  .Decimals = 2u },
    { .Name = "DJI_KD", .Value = &chassis_dji_control.Duo_Pid_Conf.Kd, .Step = 0.1f,  .Min = 0.0f, .Max = 20.0f,  .Decimals = 1u },
    { .Name = "DM_KP",  .Value = &chassis_dm_control.Duo_Pid_Conf.Kp,  .Step = 1.0f,  .Min = 0.0f, .Max = 200.0f, .Decimals = 1u },
    { .Name = "DM_KD",  .Value = &chassis_dm_control.Duo_Pid_Conf.Kd,  .Step = 0.1f,  .Min = 0.0f, .Max = 5.0f,   .Decimals = 1u },
    { .Name = "VX_MAX", .Value = &chassis_cmd_conf.Vx_Max,             .Step = 0.1f,  .Min = 0.1f, .Max = 3.0f,   .Decimals = 1u },
    { .Name = "VY_MAX", .Value = &chassis_cmd_conf.Vy_Max,             .Step = 0.1f,  .Min = 0.1f, .Max = 3.0f,   .Decimals = 1u },
    { .Name = "WZ_MAX", .Value = &chassis_cmd_conf.Wz_Max,             .Step = 0.2f,  .Min = 0.2f, .Max = 6.0f,   .Decimals = 1u },
    { .Name = "V_MAX",  .Value = &duo_control_conf.v_max,              .Step = 0.1f,  .Min = 0.2f, .Max = 4.0f,   .Decimals = 1u },
};

#define UI_PARAM_NUM  ((uint8_t)(sizeof(Ui_Param_Table) / sizeof(Ui_Param_Table[0])))

/*---------- 运行状态 ----------*/

Ui_Page_t Ui_Current_Page = Ui_Page_Menu;
Ui_Page_t Ui_Next_Page    = Ui_Page_Menu;

static Ui_Run_t Ui_Run;

static void Ui_Page_Menu_Init(void);
static void Ui_Page_Menu_Move(LcdKey Key);
static void Ui_Page_Param_Init(void);
static void Ui_Page_Param_Move(LcdKey Key);
static void Ui_Page_Status_Init(void);
static void Ui_Page_Status_Move(LcdKey Key);
static void Ui_Page_Sbus_Init(void);
static void Ui_Page_Sbus_Move(LcdKey Key);

static const Ui_Page_Table_t Ui_Page_Table[Ui_Page_MX] =
{
    { Ui_Page_Menu_Init,   Ui_Page_Menu_Move   },   //Ui_Page_Menu
    { Ui_Page_Param_Init,  Ui_Page_Param_Move  },   //Ui_Page_Param
    { Ui_Page_Status_Init, Ui_Page_Status_Move },   //Ui_Page_Status
    { Ui_Page_Sbus_Init,   Ui_Page_Sbus_Move   },   //Ui_Page_Sbus
};

/*---------- 绘图与格式化辅助 ----------*/

static void Ui_Draw_Slot(uint8_t Idx, uint16_t X, uint16_t Y, uint8_t Size_Y,
                         uint8_t Len, uint16_t Fcolor, uint16_t Bcolor,
                         const char *Text)
{
    if (Idx >= UI_SLOT_NUM || Text == NULL)
    {
        return;
    }

    snprintf(Ui_Run.Line_Buf[Idx], sizeof(Ui_Run.Line_Buf[Idx]), "%s", Text);

    Ui_Run.Slot[Idx].x                 = X;
    Ui_Run.Slot[Idx].y                 = Y;
    Ui_Run.Slot[Idx].size_y            = Size_Y;
    Ui_Run.Slot[Idx].str               = Ui_Run.Line_Buf[Idx];
    Ui_Run.Slot[Idx].len               = Len;
    Ui_Run.Slot[Idx].Fcolor            = Fcolor;
    Ui_Run.Slot[Idx].Bcolor            = Bcolor;
    Ui_Run.Slot[Idx].ColorRegion_index = Idx;

    LCD_ShowString(&Ui_Run.Slot[Idx]);
}

/* 整数缩放格式化浮点数，避免 nano.specs 未开启 _printf_float 时打印空白 */
static void Ui_Fmt_Float(char *Buf, uint8_t Buf_Size, float Val, uint8_t Decimals)
{
    uint32_t Scale = 1u;
    uint32_t Mag;
    uint32_t Int_Part;
    uint32_t Frac_Part;
    float    Abs_Val;
    const char *Sign;

    if (Buf == NULL || Buf_Size == 0u)
    {
        return;
    }
    if (!isfinite(Val))
    {
        snprintf(Buf, Buf_Size, "---");
        return;
    }

    if (Decimals > 3u)
    {
        Decimals = 3u;
    }
    for (uint8_t i = 0u; i < Decimals; i++)
    {
        Scale *= 10u;
    }

    Abs_Val = fabsf(Val);
    if (Abs_Val > 1000000.0f)
    {
        snprintf(Buf, Buf_Size, "OVR");
        return;
    }

    Mag       = (uint32_t)(Abs_Val * (float)Scale + 0.5f);
    Int_Part  = Mag / Scale;
    Frac_Part = Mag % Scale;
    Sign      = (Val < 0.0f && Mag != 0u) ? "-" : "";

    switch (Decimals)
    {
    case 0u:
        snprintf(Buf, Buf_Size, "%s%lu", Sign, (unsigned long)Int_Part);
        break;
    case 1u:
        snprintf(Buf, Buf_Size, "%s%lu.%01lu", Sign, (unsigned long)Int_Part, (unsigned long)Frac_Part);
        break;
    case 2u:
        snprintf(Buf, Buf_Size, "%s%lu.%02lu", Sign, (unsigned long)Int_Part, (unsigned long)Frac_Part);
        break;
    default:
        snprintf(Buf, Buf_Size, "%s%lu.%03lu", Sign, (unsigned long)Int_Part, (unsigned long)Frac_Part);
        break;
    }
}

static void Ui_Draw_Title(const char *Text)
{
    Ui_Draw_Slot(UI_SLOT_TITLE, UI_TITLE_X, UI_TITLE_Y,
                 UI_TITLE_SIZE, UI_TITLE_LEN, UI_COLOR_TITLE, UI_COLOR_BG, Text);
}

static void Ui_Draw_Footer(const char *Text)
{
    Ui_Draw_Slot(UI_SLOT_FOOTER, UI_FOOTER_X, UI_FOOTER_Y,
                 UI_FOOTER_SIZE, UI_FOOTER_LEN, UI_COLOR_FOOTER, UI_COLOR_BG, Text);
}

static const char *Ui_Sbus_State_Str(uint8_t Status, uint16_t *Color)
{
    switch (Status)
    {
    case SBUS_SIGNAL_OK:
        if (Color != NULL) { *Color = UI_COLOR_OK; }
        return "OK";
    case SBUS_SIGNAL_LOST:
        if (Color != NULL) { *Color = UI_COLOR_WARN; }
        return "LOST";
    default:
        if (Color != NULL) { *Color = UI_COLOR_ERR; }
        return "FS";
    }
}

/*---------- Menu ----------*/

static void Ui_Menu_Draw(void)
{
    char Line[32];

    for (uint8_t Row = 0u; Row < UI_VISIBLE_ROWS; Row++)
    {
        uint16_t Y = (uint16_t)(UI_ROW_Y0 + Row * UI_ROW_BIG_STEP);
        if (Row < UI_MENU_NUM)
        {
            uint8_t Selected = (Row == Ui_Run.Menu_Select) ? 1u : 0u;
            uint16_t Fcolor  = Selected ? UI_COLOR_SEL_FG : UI_COLOR_TEXT;
            uint16_t Bcolor  = Selected ? UI_COLOR_SEL_BG : UI_COLOR_BG;

            snprintf(Line, sizeof(Line), "%c %s", Selected ? '>' : ' ', Ui_Menu_Names[Row]);
            Ui_Draw_Slot((uint8_t)(UI_SLOT_ROW0 + Row), UI_ROW_X, Y,
                         UI_ROW_BIG_SIZE, UI_ROW_BIG_LEN, Fcolor, Bcolor, Line);
        }
        else
        {
            Ui_Draw_Slot((uint8_t)(UI_SLOT_ROW0 + Row), UI_ROW_X, Y,
                         UI_ROW_BIG_SIZE, UI_ROW_BIG_LEN, UI_COLOR_BG, UI_COLOR_BG, "");
        }
    }
}

static void Ui_Page_Menu_Init(void)
{
    Ui_Draw_Title("DUO DEBUG MENU");
    Ui_Menu_Draw();
    Ui_Draw_Footer("U/D:SEL  OK:GO  L:EXIT");
}

static void Ui_Page_Menu_Move(LcdKey Key)
{
    uint8_t Changed = 0u;

    switch (Key)
    {
    case LCD_KEY_UP:
        Ui_Run.Menu_Select = (Ui_Run.Menu_Select == 0u) ? (UI_MENU_NUM - 1u) : (uint8_t)(Ui_Run.Menu_Select - 1u);
        Changed = 1u;
        break;
    case LCD_KEY_DOWN:
        Ui_Run.Menu_Select = (uint8_t)((Ui_Run.Menu_Select + 1u) % UI_MENU_NUM);
        Changed = 1u;
        break;
    case LCD_KEY_CENTER:
    case LCD_KEY_RIGHT:
        if (Ui_Run.Menu_Select == 0u)      { Ui_Next_Page = Ui_Page_Param; }
        else if (Ui_Run.Menu_Select == 1u) { Ui_Next_Page = Ui_Page_Status; }
        else if (Ui_Run.Menu_Select == 2u) { Ui_Next_Page = Ui_Page_Sbus; }
        else                               { Ui_Run.Exit_Flag = 1u; }
        break;
    case LCD_KEY_LEFT:
        Ui_Run.Exit_Flag = 1u;
        break;
    default:
        break;
    }

    if (Changed != 0u)
    {
        Ui_Menu_Draw();
    }
}

/*---------- Param ----------*/

static void Ui_Param_Sync_Window(void)
{
    uint8_t Max_Top = (UI_PARAM_NUM > UI_VISIBLE_ROWS) ? (uint8_t)(UI_PARAM_NUM - UI_VISIBLE_ROWS) : 0u;

    if (Ui_Run.Param_Select < Ui_Run.Param_Top)
    {
        Ui_Run.Param_Top = Ui_Run.Param_Select;
    }
    else if (Ui_Run.Param_Select >= (uint8_t)(Ui_Run.Param_Top + UI_VISIBLE_ROWS))
    {
        Ui_Run.Param_Top = (uint8_t)(Ui_Run.Param_Select - UI_VISIBLE_ROWS + 1u);
    }

    if (Ui_Run.Param_Top > Max_Top)
    {
        Ui_Run.Param_Top = Max_Top;
    }
}

static void Ui_Param_Draw(void)
{
    char Title[32];
    char Val_Str[16];
    char Line[32];

    Ui_Param_Sync_Window();

    snprintf(Title, sizeof(Title), "PARAM %u/%u%s",
             (unsigned)(Ui_Run.Param_Select + 1u),
             (unsigned)UI_PARAM_NUM,
             (Ui_Run.Edit_Flag != 0u) ? " EDIT" : "");
    Ui_Draw_Title(Title);

    for (uint8_t Row = 0u; Row < UI_VISIBLE_ROWS; Row++)
    {
        uint8_t  Item_Idx = (uint8_t)(Ui_Run.Param_Top + Row);
        uint16_t Y        = (uint16_t)(UI_ROW_Y0 + Row * UI_ROW_BIG_STEP);

        if (Item_Idx < UI_PARAM_NUM)
        {
            const Ui_Param_Item_t *Item = &Ui_Param_Table[Item_Idx];
            uint8_t  Selected = (Item_Idx == Ui_Run.Param_Select) ? 1u : 0u;
            uint16_t Fcolor   = UI_COLOR_TEXT;
            uint16_t Bcolor   = UI_COLOR_BG;
            char     Prefix   = ' ';

            if (Selected != 0u)
            {
                if (Ui_Run.Edit_Flag != 0u)
                {
                    Fcolor = UI_COLOR_EDIT_FG;
                    Bcolor = UI_COLOR_EDIT_BG;
                    Prefix = '*';
                }
                else
                {
                    Fcolor = UI_COLOR_SEL_FG;
                    Bcolor = UI_COLOR_SEL_BG;
                    Prefix = '>';
                }
            }

            Ui_Fmt_Float(Val_Str, sizeof(Val_Str), *Item->Value, Item->Decimals);
            snprintf(Line, sizeof(Line), "%c %-7s %8s", Prefix, Item->Name, Val_Str);
            Ui_Draw_Slot((uint8_t)(UI_SLOT_ROW0 + Row), UI_ROW_X, Y,
                         UI_ROW_BIG_SIZE, UI_ROW_BIG_LEN, Fcolor, Bcolor, Line);
        }
        else
        {
            Ui_Draw_Slot((uint8_t)(UI_SLOT_ROW0 + Row), UI_ROW_X, Y,
                         UI_ROW_BIG_SIZE, UI_ROW_BIG_LEN, UI_COLOR_BG, UI_COLOR_BG, "");
        }
    }

    if (Ui_Run.Edit_Flag != 0u)
    {
        Ui_Draw_Footer("U/D:+-1  L/R:+-5  OK:DONE");
    }
    else
    {
        Ui_Draw_Footer("U/D:SEL  OK:EDIT  L:BACK");
    }
}

static void Ui_Param_Adjust(float Delta)
{
    const Ui_Param_Item_t *Item = &Ui_Param_Table[Ui_Run.Param_Select];
    float Next_Val = *Item->Value + Delta;

    if (Next_Val > Item->Max)
    {
        Next_Val = Item->Max;
    }
    else if (Next_Val < Item->Min)
    {
        Next_Val = Item->Min;
    }

    *Item->Value = Next_Val;
}

static void Ui_Page_Param_Init(void)
{
    Ui_Run.Edit_Flag = 0u;
    Ui_Param_Draw();
}

static void Ui_Page_Param_Move(LcdKey Key)
{
    const Ui_Param_Item_t *Item = &Ui_Param_Table[Ui_Run.Param_Select];
    uint8_t Changed = 0u;

    if (Ui_Run.Edit_Flag == 0u)
    {
        switch (Key)
        {
        case LCD_KEY_UP:
            Ui_Run.Param_Select = (Ui_Run.Param_Select == 0u) ? (uint8_t)(UI_PARAM_NUM - 1u) : (uint8_t)(Ui_Run.Param_Select - 1u);
            Changed = 1u;
            break;
        case LCD_KEY_DOWN:
            Ui_Run.Param_Select = (uint8_t)((Ui_Run.Param_Select + 1u) % UI_PARAM_NUM);
            Changed = 1u;
            break;
        case LCD_KEY_CENTER:
            Ui_Run.Edit_Flag = 1u;
            Changed = 1u;
            break;
        case LCD_KEY_LEFT:
            Ui_Next_Page = Ui_Page_Menu;
            break;
        default:
            break;
        }
    }
    else
    {
        switch (Key)
        {
        case LCD_KEY_UP:
            Ui_Param_Adjust(Item->Step);
            Changed = 1u;
            break;
        case LCD_KEY_DOWN:
            Ui_Param_Adjust(-Item->Step);
            Changed = 1u;
            break;
        case LCD_KEY_RIGHT:
            Ui_Param_Adjust(Item->Step * UI_PARAM_COARSE_MUL);
            Changed = 1u;
            break;
        case LCD_KEY_LEFT:
            Ui_Param_Adjust(-Item->Step * UI_PARAM_COARSE_MUL);
            Changed = 1u;
            break;
        case LCD_KEY_CENTER:
            Ui_Run.Edit_Flag = 0u;
            Changed = 1u;
            break;
        default:
            break;
        }
    }

    if (Changed != 0u)
    {
        Ui_Param_Draw();
    }
}

/*---------- Status ----------*/

static void Ui_Status_Draw(void)
{
    char     Line[40];
    char     Ang_Str[12];
    uint16_t Sbus_Color = UI_COLOR_ERR;
    const char *Sbus_Str;

    for (uint8_t i = 0u; i < Duo_Wheel_Num; i++)
    {
        uint16_t    Y      = (uint16_t)(UI_ROW_Y0 + i * UI_ROW_SML_STEP);
        uint16_t    Fcolor = UI_COLOR_TEXT;
        const char *Dm_Str = "--";
        int         Rpm    = 0;

        if (chassis_module[i].rudder != NULL)
        {
            uint8_t Dm_St = chassis_module[i].rudder->Dm_Rx_Data.dm_status;
            float   Deg   = Duo_Rudder_Chassis_Angle(&chassis_run.Duo_Chassis, i,
                                                     chassis_module[i].rudder->Dm_Rx_Data.dm_pos) * (180.0f / Pi);

            Ui_Fmt_Float(Ang_Str, sizeof(Ang_Str), Deg, 1u);

            if (Dm_St == Dm_OK)
            {
                Dm_Str = "OK";
                Fcolor = UI_COLOR_OK;
            }
            else if (Dm_St >= Dm_Overvoltage)
            {
                Dm_Str = "ER";
                Fcolor = UI_COLOR_ERR;
            }
            else
            {
                Dm_Str = "OF";
                Fcolor = UI_COLOR_WARN;
            }
        }
        else
        {
            snprintf(Ang_Str, sizeof(Ang_Str), "---");
        }

        if (chassis_module[i].wheel != NULL)
        {
            Rpm = (int)chassis_module[i].wheel->Dji_Rx_Data.dji_speed;
            snprintf(Line, sizeof(Line), "M%u %s A:%6s R:%6d",
                     (unsigned)(i + 1u), Dm_Str, Ang_Str, Rpm);
        }
        else
        {
            snprintf(Line, sizeof(Line), "M%u %s A:%6s R:   ---",
                     (unsigned)(i + 1u), Dm_Str, Ang_Str);
        }

        Ui_Draw_Slot((uint8_t)(UI_SLOT_ROW0 + i), UI_ROW_X, Y,
                     UI_ROW_SML_SIZE, UI_ROW_SML_LEN, Fcolor, UI_COLOR_BG, Line);
    }

    Sbus_Str = Ui_Sbus_State_Str(failsafe_status, &Sbus_Color);
    snprintf(Line, sizeof(Line), "SBUS:%-4s OK:%lu",
             Sbus_Str, (unsigned long)g_sbus_stat.ok_frames);
    Ui_Draw_Slot((uint8_t)(UI_SLOT_ROW0 + 4u), UI_ROW_X,
                 (uint16_t)(UI_ROW_Y0 + 4u * UI_ROW_SML_STEP),
                 UI_ROW_SML_SIZE, UI_ROW_SML_LEN, Sbus_Color, UI_COLOR_BG, Line);
}

static void Ui_Page_Status_Init(void)
{
    Ui_Run.Refresh_Tick = Chassis_Task_Get_Tick();
    Ui_Draw_Title("MODULE STATUS");
    Ui_Status_Draw();
    Ui_Draw_Footer("L / OK : BACK");
}

static void Ui_Page_Status_Move(LcdKey Key)
{
    uint32_t Tick_Now = Chassis_Task_Get_Tick();

    if (Key == LCD_KEY_LEFT || Key == LCD_KEY_CENTER)
    {
        Ui_Next_Page = Ui_Page_Menu;
        return;
    }

    if (Tick_Now - Ui_Run.Refresh_Tick >= UI_REFRESH_MS)
    {
        Ui_Run.Refresh_Tick = Tick_Now;
        Ui_Status_Draw();
    }
}

/*---------- Sbus ----------*/

static void Ui_Sbus_Draw(void)
{
    char        Line[40];
    uint16_t    Link_Color = UI_COLOR_ERR;
    const char *Link_Str   = Ui_Sbus_State_Str(failsafe_status, &Link_Color);

    snprintf(Line, sizeof(Line), "LINK:%-4s BAD_CNT:%u",
             Link_Str, (unsigned)g_sbus_stat.consec_bad_cnt);
    Ui_Draw_Slot((uint8_t)(UI_SLOT_ROW0 + 0u), UI_ROW_X,
                 (uint16_t)(UI_ROW_Y0 + 0u * UI_ROW_SML_STEP),
                 UI_ROW_SML_SIZE, UI_ROW_SML_LEN, Link_Color, UI_COLOR_BG, Line);

    snprintf(Line, sizeof(Line), "CH1:%4d  CH2:%4d",
             (int)g_sbus_channels[0], (int)g_sbus_channels[1]);
    Ui_Draw_Slot((uint8_t)(UI_SLOT_ROW0 + 1u), UI_ROW_X,
                 (uint16_t)(UI_ROW_Y0 + 1u * UI_ROW_SML_STEP),
                 UI_ROW_SML_SIZE, UI_ROW_SML_LEN, UI_COLOR_INFO, UI_COLOR_BG, Line);

    snprintf(Line, sizeof(Line), "CH3:%4d  CH4:%4d",
             (int)g_sbus_channels[2], (int)g_sbus_channels[3]);
    Ui_Draw_Slot((uint8_t)(UI_SLOT_ROW0 + 2u), UI_ROW_X,
                 (uint16_t)(UI_ROW_Y0 + 2u * UI_ROW_SML_STEP),
                 UI_ROW_SML_SIZE, UI_ROW_SML_LEN, UI_COLOR_INFO, UI_COLOR_BG, Line);

    snprintf(Line, sizeof(Line), "SW5:%4d SW6:%4d SW7:%4d",
             (int)g_sbus_channels[4], (int)g_sbus_channels[5], (int)g_sbus_channels[6]);
    Ui_Draw_Slot((uint8_t)(UI_SLOT_ROW0 + 3u), UI_ROW_X,
                 (uint16_t)(UI_ROW_Y0 + 3u * UI_ROW_SML_STEP),
                 UI_ROW_SML_SIZE, UI_ROW_SML_LEN, UI_COLOR_SEL_FG, UI_COLOR_BG, Line);

    snprintf(Line, sizeof(Line), "OK:%lu  BAD:%lu",
             (unsigned long)g_sbus_stat.ok_frames,
             (unsigned long)g_sbus_stat.bad_frames);
    Ui_Draw_Slot((uint8_t)(UI_SLOT_ROW0 + 4u), UI_ROW_X,
                 (uint16_t)(UI_ROW_Y0 + 4u * UI_ROW_SML_STEP),
                 UI_ROW_SML_SIZE, UI_ROW_SML_LEN, UI_COLOR_TEXT, UI_COLOR_BG, Line);
}

static void Ui_Page_Sbus_Init(void)
{
    Ui_Run.Refresh_Tick = Chassis_Task_Get_Tick();
    Ui_Draw_Title("SBUS MONITOR");
    Ui_Sbus_Draw();
    Ui_Draw_Footer("L / OK : BACK");
}

static void Ui_Page_Sbus_Move(LcdKey Key)
{
    uint32_t Tick_Now = Chassis_Task_Get_Tick();

    if (Key == LCD_KEY_LEFT || Key == LCD_KEY_CENTER)
    {
        Ui_Next_Page = Ui_Page_Menu;
        return;
    }

    if (Tick_Now - Ui_Run.Refresh_Tick >= UI_REFRESH_MS)
    {
        Ui_Run.Refresh_Tick = Tick_Now;
        Ui_Sbus_Draw();
    }
}

/*---------- 页面切换与对外接口 ----------*/

static void Ui_Page_Clear(void)
{
    Ui_Run.Edit_Flag     = 0u;
    Ui_Current_Page      = Ui_Next_Page;
    Ui_Run.Clear_Pending = 1u;
}

void Ui_App_Init(void)
{
    memset(color_region, 0, sizeof(color_region));
    memset(&Ui_Run, 0, sizeof(Ui_Run));

    Ui_Current_Page = Ui_Page_Menu;
    Ui_Next_Page    = Ui_Page_Menu;
}

void Ui_App_Enter(void)
{
    uint32_t Tick_Now = Chassis_Task_Get_Tick();

    Ui_Current_Page      = Ui_Page_Menu;
    Ui_Next_Page         = Ui_Page_Menu;
    Ui_Run.Edit_Flag     = 0u;
    Ui_Run.Exit_Flag     = 0u;
    Ui_Run.Clear_Pending = 1u;
    Ui_Run.Key_Tick      = Tick_Now;
    Ui_Run.Refresh_Tick  = Tick_Now;
}

uint8_t Ui_App_Loop(void)
{
    uint32_t Tick_Now = Chassis_Task_Get_Tick();
    LcdKey   Key      = LCD_KEY_NONE;

    if (Tick_Now - Ui_Run.Key_Tick >= UI_KEY_SCAN_MS)
    {
        Ui_Run.Key_Tick = Tick_Now;
        LcdKey_Scan();
    }
    Key = LcdKey_ReadKey();

    if (Ui_Current_Page != Ui_Next_Page)
    {
        Ui_Page_Clear();
    }

    if (Ui_Run.Clear_Pending != 0u)
    {
        if (!LCD_Clear())
        {
            return Ui_Run.Exit_Flag;    //清屏中止未完成，下一拍重试
        }
        Ui_Run.Clear_Pending = 0u;
        Ui_Page_Table[Ui_Current_Page].Page_Init();
        LCD_updata();
        return Ui_Run.Exit_Flag;
    }

    Ui_Page_Table[Ui_Current_Page].Page_Move(Key);
    LCD_updata();

    return Ui_Run.Exit_Flag;
}
