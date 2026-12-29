#ifndef RASTER_SETUP_H
#define RASTER_SETUP_H

/* 把 world 项目的材质表转成 RasterWorld 用的扁平数组。
 * CPU 和显卡两条路都调用这一个函数，保证两边看到的材质完全一样。 */
#include "raster.h"

#ifdef __cplusplus
extern "C" {            /* 会被 nvcc 当 C++ 编，符号得是 C 链接 */
#endif

void raster_setup_world(RasterWorld *w,
                        const unsigned char *h,
                        const unsigned char *m,
                        const unsigned char *wtr,
                        int wx, int wz);

#ifdef __cplusplus
}
#endif

#endif
