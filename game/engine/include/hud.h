#ifndef HUD_H
#define HUD_H

#include "render.h"
#include "sim.h"

/* 把人工地平线、准星、目标框、敌机、弹道画进 f 的像素缓冲。
 * 必须在 render_frame() 之后、frame_blocks()/frame_ansi() 之前调用。 */
void hud_draw(Frame *f, const Sim *s, const char *tip);

#endif
