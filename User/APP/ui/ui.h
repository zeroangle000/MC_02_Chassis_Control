#ifndef _UI_H
#define _UI_H

#include "main.h"
#include "lcd_key.h"
#include <stdint.h>
#include "ui_conf.h"

#define UI_PARAM_COARSE_MUL 5.0f    //L/R 粗调步进倍率

typedef enum
{
    Ui_Page_Menu = 0,       //主菜单
    Ui_Page_Param,          //在线调参
    Ui_Page_Status,         //舵轮模块状态监视
    Ui_Page_Sbus,           //SBUS遥控通道监视
    Ui_Page_MX              //页面总数，状态表大小用
} Ui_Page_t;

typedef struct
{
    const char *Name;       //参数短名（建议<=7字符）
    float      *Value;      //直接指向运行参数地址，改一处立即生效
    float       Step;       //单步调整量（L/R 为 UI_PARAM_COARSE_MUL 倍）
    float       Min;        //下限
    float       Max;        //上限
    uint8_t     Decimals;   //显示小数位数（0..3）
} Ui_Param_Item_t;

typedef struct
{
    LcdShowStr Slot[UI_SLOT_NUM];           //各槽位绘制缓存
    char       Line_Buf[UI_SLOT_NUM][40];   //各槽位文本缓存

    uint8_t  Menu_Select;                   //主菜单选中项
    uint8_t  Param_Select;                  //调参页选中项
    uint8_t  Param_Top;                     //调参页滚动首行
    uint8_t  Edit_Flag;                     //1=参数编辑中
    uint8_t  Exit_Flag;                     //1=请求退出Debug
    uint8_t  Clear_Pending;                 //1=等待清屏完成

    uint32_t Key_Tick;                      //上次扫键时间 ms
    uint32_t Refresh_Tick;                  //上次刷新时间 ms
} Ui_Run_t;


//页面表：Init进页画一次，Move在页内每拍跑
typedef struct
{
    void (*Page_Init)(void);
    void (*Page_Move)(LcdKey Key);
} Ui_Page_Table_t;

extern Ui_Page_t Ui_Current_Page;   //当前页面
extern Ui_Page_t Ui_Next_Page;      //下一个页面

void Ui_App_Init(void);             //初始化UI上下文与配色区域，LcdKey_init之后调用
void Ui_App_Enter(void);            //进入Debug模式时调用，回到主菜单并触发清屏
uint8_t Ui_App_Loop(void);          //Debug模式每1ms调用，返回1表示请求退出Debug

#endif
