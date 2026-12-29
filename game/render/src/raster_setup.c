#include "raster_setup.h"
#include "world.h"

#include <math.h>
#include <string.h>

/* 太阳方向模型里是斜着来的，这里归一化一次存进去 */
static const Vec3 SUN = {0.50f, 0.78f, 0.36f};

void raster_setup_world(RasterWorld *w,
                        const unsigned char *h,
                        const unsigned char *m,
                        const unsigned char *wtr,
                        int wx, int wz)
{
    memset(w, 0, sizeof(*w));

    w->h   = h;
    w->m   = m;
    w->wtr = wtr;
    w->wx  = wx;
    w->wz  = wz;
    w->wy  = WY;            /* 最高的柱子，再往上射线就进天空了 */

    float l = sqrtf(SUN.x * SUN.x + SUN.y * SUN.y + SUN.z * SUN.z);
    w->sun.x = SUN.x / l;
    w->sun.y = SUN.y / l;
    w->sun.z = SUN.z / l;

    for (int i = 0; i < 256; i++) {
        const Material *m = &g_mats[i];
        w->mat_r[i] = m->r;
        w->mat_g[i] = m->g;
        w->mat_b[i] = m->b;
        w->mat_emit[i] = m->emit;
        w->mat_opacity[i] = m->opacity;

        int len = 0;
        if (m->ramp) {
            while (m->ramp[len] && len < RAST_RAMP_MAX - 1) {
                w->ramp[i][len] = m->ramp[len];
                len++;
            }
        }
        w->ramp[i][len] = '\0';
        w->ramp_len[i] = (unsigned char)(len > 0 ? len : 1);
    }
}
