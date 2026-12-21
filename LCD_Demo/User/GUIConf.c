#include "GUI.h"

/* emWin 内部可用内存大小（字节）。F103VE 共 64KB RAM，留足栈与全局变量。 */
#define GUI_NUMBYTES   (0x6000)

void GUI_X_Config(void)
{
    static U32 aMemory[GUI_NUMBYTES / 4];

    GUI_ALLOC_AssignMemory(aMemory, GUI_NUMBYTES);
    GUI_SetDefaultFont(GUI_FONT_8X16);
}
