#ifndef RASTER_H
#define RASTER_H

/* ---------------------------------------------------------------
 * 着色核心：CPU 版和显卡版共用同一份代码。
 *
 * 这里面的函数不碰任何全局变量，世界、材质、太阳方向全部由
 * RasterWorld 传进来，所以同一份源码既能编成 C 的内联函数，
 * 也能编成 CUDA 的 __device__ 函数。改画面只改这一个文件，
 * CPU 和 GPU 不会长歪。
 *
 * 只依赖 render.h 里的 Vec3 / Camera，不依赖 world.h ——
 * 显卡那边拿不到宿主机的全局数组，只能用指针。
 * --------------------------------------------------------------- */

#include "render.h"

#ifndef __CUDACC__
#include <math.h>       /* floorf / expf / powf / sqrtf，CUDA 那边是内置的 */
#endif

#ifdef __CUDACC__
#define RAST_DEV __device__ __forceinline__
#define RAST_BOTH __host__ __device__ __forceinline__   /* 主机也要调的小工具 */
#else
#define RAST_DEV static inline
#define RAST_BOTH static inline
#endif

#define RAST_CLOUD_Y 200.0f     /* 云层高度（要高过最高的楼） */
#define RAST_EPS     1e-3f
#define RAST_RAMP_MAX 8         /* 字符梯度最长 8 个字符（含结尾） */

typedef struct {
    /* 世界是按列存的：每根柱子三条，长度都是 wx*wz，索引 x + wx*z。
     * h = 实心部分顶部（y < h 都实心），m = 顶面材质，wtr = 水面高度。 */
    const unsigned char *h;
    const unsigned char *m;
    const unsigned char *wtr;
    int   wx, wz;
    int   wy;                           /* 最高的柱子，再往上就是天空 */
    Vec3  sun;                          /* 太阳方向，已归一化 */

    unsigned char mat_r[256], mat_g[256], mat_b[256];
    float         mat_emit[256], mat_opacity[256];
    unsigned char ramp_len[256];
    char          ramp[256][RAST_RAMP_MAX];
} RasterWorld;

typedef struct {
    float         t;
    unsigned char mat;
    float         nx, ny, nz;           /* 撞到的那个面的法线 */
    int           x, y, z;              /* 撞到的格子 */
} RHit;

/* 相机的三个基向量。CPU 和显卡都用这一个，横滚绕视线转一下就有了。
 * 注意：方向向量 = fwd + right*px + up*py，没归一化，trace 里会归一化。 */
RAST_BOTH void rw_basis(const Camera *c, Vec3 *fwd, Vec3 *right, Vec3 *up)
{
    float cp = cosf(c->pitch), sp = sinf(c->pitch);
    float cy = cosf(c->yaw),   sy = sinf(c->yaw);
    float cr = cosf(c->roll),  sr = sinf(c->roll);

    Vec3 f = { cp * cy, sp, cp * sy };
    Vec3 r = { sy, 0.0f, -cy };      /* up × fwd：屏幕 +x 指向飞行员右手 */
    Vec3 u = { -sp * cy, cp, -sp * sy };     /* right × forward */

    if (sr != 0.0f) {
        Vec3 r2 = { r.x * cr + u.x * sr, r.y * cr + u.y * sr, r.z * cr + u.z * sr };
        Vec3 u2 = { u.x * cr - r.x * sr, u.y * cr - r.y * sr, u.z * cr - r.z * sr };
        r = r2;
        u = u2;
    }
    *fwd = f; *right = r; *up = u;
}

/* ---------------- 世界查询 ---------------- */

/* 查一个体素：柱子实心部分返回顶面材质，水面以下是水，其他是空气。
 * 只查两次内存，比原来算三维下标还快一点。 */
RAST_DEV unsigned char rw_at(const RasterWorld *w, int x, int y, int z)
{
    if (x < 0 || x >= w->wx || z < 0 || z >= w->wz)
        return 0;
    if (y < 0)
        return '#';
    int i = x + w->wx * z;
    if (y < (int)w->h[i])
        return w->m[i];
    if (y < (int)w->wtr[i])
        return '~';
    return 0;
}

/* 该格是否挡视线（不透明）。世界下方 y<0 视为实心地面 */
RAST_DEV int rw_solid(const RasterWorld *w, int x, int y, int z)
{
    if (y < 0)
        return 1;
    unsigned char c = rw_at(w, x, y, z);
    if (!c)
        return 0;
    return w->mat_opacity[c] > 0.85f;   /* 水不算实心，可以游进去 */
}

/* ---------------- 天上的云 ----------------
 * 把视线投到头顶一张水平面上，在落点上取二维噪声。
 * 这样云有透视（近大远小），而且转视角时会横向平移。 */
RAST_DEV float r_hash2(int x, int y, unsigned int s)
{
    unsigned int h = (unsigned int)x * 374761393u + (unsigned int)y * 668265263u + s * 2246822519u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return (float)((h ^ (h >> 16)) & 0xffffffu) / 16777215.0f;
}

RAST_DEV float r_vnoise2(float x, float y, unsigned int s)
{
    float fx = floorf(x), fy = floorf(y);
    int   ix = (int)fx, iy = (int)fy;
    float tx = x - fx, ty = y - fy;
    tx = tx * tx * (3.0f - 2.0f * tx);
    ty = ty * ty * (3.0f - 2.0f * ty);
    float a = r_hash2(ix, iy, s),     b = r_hash2(ix + 1, iy, s);
    float c = r_hash2(ix, iy + 1, s), d = r_hash2(ix + 1, iy + 1, s);
    return (a + (b - a) * tx) + ((c + (d - c) * tx) - (a + (b - a) * tx)) * ty;
}

RAST_DEV float r_fbm2(float x, float y, unsigned int s)
{
    float v = 0.0f, amp = 0.5f, f = 1.0f;
    for (int i = 0; i < 4; i++) {
        v += r_vnoise2(x * f, y * f, s + (unsigned int)i * 977u) * amp;
        f *= 2.07f;
        amp *= 0.5f;
    }
    return v;
}

/* ---------------- 体素 DDA ----------------
 * Amanatides & Woo 的网格步进：每次跨进下一个格子，谁先跨过边界
 * 就步进哪个轴，所以永远不会跳格。 */
RAST_DEV int rw_trace(const RasterWorld *w, Vec3 o, Vec3 d, float maxdist, RHit *hit)
{
    int x = (int)floorf(o.x);
    int y = (int)floorf(o.y);
    int z = (int)floorf(o.z);

    int stepx = d.x > 0 ? 1 : -1;
    int stepy = d.y > 0 ? 1 : -1;
    int stepz = d.z > 0 ? 1 : -1;

    float idx = (fabsf(d.x) > 1e-8f) ? 1.0f / fabsf(d.x) : 1e30f;
    float idy = (fabsf(d.y) > 1e-8f) ? 1.0f / fabsf(d.y) : 1e30f;
    float idz = (fabsf(d.z) > 1e-8f) ? 1.0f / fabsf(d.z) : 1e30f;

    float tmaxx = (d.x > 0 ? (float)(x + 1) - o.x : o.x - (float)x) * idx;
    float tmaxy = (d.y > 0 ? (float)(y + 1) - o.y : o.y - (float)y) * idy;
    float tmaxz = (d.z > 0 ? (float)(z + 1) - o.z : o.z - (float)z) * idz;

    float t = 0.0f;
    float nx = 0, ny = 0, nz = 0;

    for (int guard = 0; guard < 2048; guard++) {
        if (y < 0) {                        /* 世界底板当作实心石头 */
            hit->t = t; hit->mat = '#';
            hit->x = x; hit->y = 0; hit->z = z;
            hit->nx = 0; hit->ny = 1; hit->nz = 0;
            return 1;
        }
        if (y >= w->wy && stepy > 0)        /* 飞出世界顶部：天空 */
            return 0;
        if (x >= 0 && x < w->wx && z >= 0 && z < w->wz) {
            unsigned char c = rw_at(w, x, y, z);
            if (c) {
                hit->t = t; hit->mat = c;
                hit->x = x; hit->y = y; hit->z = z;
                hit->nx = nx; hit->ny = ny; hit->nz = nz;
                return 1;
            }
        }

        if (tmaxx < tmaxy && tmaxx < tmaxz) {
            x += stepx; t = tmaxx; tmaxx += idx;
            nx = (float)-stepx; ny = 0; nz = 0;
        } else if (tmaxy < tmaxz) {
            y += stepy; t = tmaxy; tmaxy += idy;
            nx = 0; ny = (float)-stepy; nz = 0;
        } else {
            z += stepz; t = tmaxz; tmaxz += idz;
            nx = 0; ny = 0; nz = (float)-stepz;
        }
        if (t > maxdist) return 0;
    }
    return 0;
}

/* 环境光遮蔽：看撞到的那个面周围的四个斜角有没有方块 */
RAST_DEV float rw_ao(const RasterWorld *w, const RHit *h)
{
    int nx = (int)h->nx, ny = (int)h->ny, nz = (int)h->nz;
    int fx = h->x + nx, fy = h->y + ny, fz = h->z + nz;
    int cnt = 0;

    for (int a = -1; a <= 1; a += 2) {
        for (int b = -1; b <= 1; b += 2) {
            int sx, sy, sz;
            if (ny != 0)      { sx = a; sy = 0; sz = b; }
            else if (nx != 0) { sx = 0; sy = a; sz = b; }
            else              { sx = a; sy = b; sz = 0; }
            if (rw_solid(w, fx + sx, fy + sy, fz + sz))
                cnt++;
        }
    }
    return 1.0f - 0.12f * (float)cnt;
}

/* 每个格子一点固定的亮度抖动，不然一大片平地会是同一个字符 */
RAST_DEV float rw_dither(int x, int y, int z)
{
    unsigned int h = (unsigned int)x * 374761393u
                   ^ (unsigned int)y * 2654435761u
                   ^ (unsigned int)z * 668265263u;
    h = (h ^ (h >> 13)) * 1274126177u;
    h ^= h >> 16;
    return (float)(h & 0xffffu) / 65535.0f;
}

/* 一个面的着色：漫反射 + 阴影射线 + AO + 自发光 */
RAST_DEV void rw_shade(const RasterWorld *w, const RHit *h, Vec3 *out)
{
    unsigned char mat = h->mat;

    /* 楼是实心柱子，没有单独的玻璃格子，所以窗带在这里现算：
     * 外墙每 5 层一条亮带，隔一列开一扇，看着就是一排排窗户。 */
    if (h->ny == 0) {
        int along = (h->nx != 0) ? h->z : h->x;
        if (mat == 'B' && (h->y % 5) == 0 && (along & 1) == 0)
            mat = 'G';
    } else if (h->ny > 0 && mat == 'B') {
        mat = 'R';                      /* 楼顶铺一层屋面砖 */
    }

    float ndl = h->nx * w->sun.x + h->ny * w->sun.y + h->nz * w->sun.z;
    if (ndl < 0) ndl = 0;

    float shadow = 0.0f;
    if (ndl > 0.01f && w->mat_opacity[mat] > 0.85f) {
        Vec3 so = { (float)h->x + 0.5f + h->nx * 0.02f,
                    (float)h->y + 0.5f + h->ny * 0.02f,
                    (float)h->z + 0.5f + h->nz * 0.02f };
        RHit sh;
        if (rw_trace(w, so, w->sun, 70.0f, &sh) && w->mat_opacity[sh.mat] > 0.85f)
            shadow = 1.0f;
    }

    /* 固定按朝向压一层明暗：顶面最亮，正负 z 面次之，底面最暗 */
    float face = 1.0f;
    if (h->ny > 0)      face = 1.05f;
    else if (h->ny < 0) face = 0.55f;
    else if (h->nz > 0) face = 0.86f;
    else if (h->nz < 0) face = 0.78f;
    else if (h->nx > 0) face = 0.93f;
    else                face = 0.84f;

    float ao  = rw_ao(w, h);
    float lum = 0.33f + 0.42f * ao + 1.24f * ndl * (1.0f - 0.75f * shadow) + w->mat_emit[mat];
    lum *= face;
    lum *= 0.82f + 0.36f * rw_dither(h->x, h->y, h->z);

    out->x = (float)w->mat_r[mat] / 255.0f * lum;
    out->y = (float)w->mat_g[mat] / 255.0f * lum;
    out->z = (float)w->mat_b[mat] / 255.0f * lum;
}

/* ---- 地面车辆 ----
 * 每辆 7 个数：x0, x1, y0, y1, z0, z1, 材质码。车只沿街道直行，
 * 所以永远是轴对齐的长方体，不需要旋转的包围盒。
 * 用射线-盒子求交单独处理，而不是写进柱子表 —— 世界表在显存里只传
 * 一次，车辆每帧都在动，塞进去就得每帧重传 192 MB。 */
#define RAST_VEH_STRIDE 7

RAST_DEV int rw_veh_hit(const float *veh, int nveh, Vec3 o, Vec3 d, float tmax, RHit *out)
{
    int   besti = -1, bestaxis = 0;
    float bestt = tmax, bestsgn = 1.0f;

    for (int i = 0; i < nveh; i++) {
        const float *b = veh + i * RAST_VEH_STRIDE;
        float lo[3], hi[3], oc[3], dc[3];
        lo[0] = b[0]; hi[0] = b[1];
        lo[1] = b[2]; hi[1] = b[3];
        lo[2] = b[4]; hi[2] = b[5];
        oc[0] = o.x;  oc[1] = o.y;  oc[2] = o.z;
        dc[0] = d.x;  dc[1] = d.y;  dc[2] = d.z;

        float tn = 0.0f, tf = bestt, sg = 1.0f;
        int   ax = -1;

        for (int k = 0; k < 3; k++) {
            if (dc[k] > -1e-6f && dc[k] < 1e-6f) {
                if (oc[k] < lo[k] || oc[k] > hi[k]) { ax = -1; tf = -1.0f; break; }
                continue;
            }
            float inv = 1.0f / dc[k];
            float t1 = (lo[k] - oc[k]) * inv;
            float t2 = (hi[k] - oc[k]) * inv;
            float s  = -1.0f;
            if (t1 > t2) { float tt = t1; t1 = t2; t2 = tt; s = 1.0f; }
            if (t1 > tn) { tn = t1; ax = k; sg = s; }
            if (t2 < tf) tf = t2;
            if (tn > tf) { ax = -1; break; }
        }

        if (ax >= 0 && tn < tf && tn > RAST_EPS && tn < bestt) {
            bestt = tn; besti = i; bestaxis = ax; bestsgn = sg;
        }
    }

    if (besti < 0)
        return 0;

    const float *b = veh + besti * RAST_VEH_STRIDE;
    out->t   = bestt;
    out->mat = (unsigned char)b[6];
    out->nx  = (bestaxis == 0) ? bestsgn : 0.0f;
    out->ny  = (bestaxis == 1) ? bestsgn : 0.0f;
    out->nz  = (bestaxis == 2) ? bestsgn : 0.0f;
    out->x   = (int)floorf(o.x + d.x * bestt);
    out->y   = (int)floorf(o.y + d.y * bestt);
    out->z   = (int)floorf(o.z + d.z * bestt);
    return 1;
}

/* 渲染一个像素：射一条射线，水这种半透明的就穿过去继续走。
 * ch 可以为 NULL（只出颜色，不出字符）。 */
RAST_DEV void rw_pixel(const RasterWorld *w, const Camera *cam, Vec3 d,
                       const float *veh, int nveh,
                       char *och, unsigned char *orgb)
{
    Vec3  o     = cam->pos;
    float cr = 0, cg = 0, cb = 0;
    float alpha = 1.0f;
    unsigned char lastmat = 0;

    for (int bounce = 0; bounce < 4; bounce++) {
        RHit h;
        int  got = rw_trace(w, o, d, cam->maxdist, &h);

        /* 车辆只在第一段路上查：它们很小，被水挡住的那些不追究了 */
        if (bounce == 0 && nveh > 0) {
            RHit vh;
            if (rw_veh_hit(veh, nveh, o, d, got ? h.t : cam->maxdist, &vh)) {
                h = vh;
                got = 1;
            }
        }
        if (!got)
            break;

        Vec3 c;
        rw_shade(w, &h, &c);

        /* 距离雾：远处淡进夜色里 */
        float fog = expf(-h.t * 0.0012f);
        c.x *= fog; c.y *= fog; c.z *= fog;

        float op = w->mat_opacity[h.mat];
        cr += c.x * alpha * op;
        cg += c.y * alpha * op;
        cb += c.z * alpha * op;

        if (!lastmat)
            lastmat = h.mat;

        alpha *= (1.0f - op);
        if (alpha < 0.04f)
            break;

        o.x += d.x * (h.t + RAST_EPS);
        o.y += d.y * (h.t + RAST_EPS);
        o.z += d.z * (h.t + RAST_EPS);
    }

    /* 没打到东西的地方是天：地平线辉光 + 太阳 + 一层云 */
    if (alpha > 0.0f) {
        float hy = 1.0f - fabsf(d.y);       /* 1 = 平视，0 = 垂直上下 */
        float glow = hy * hy * hy;
        float sr = 0.075f + 0.150f * glow;
        float sg = 0.090f + 0.145f * glow;
        float sb = 0.150f + 0.175f * glow;

        float sd = d.x * w->sun.x + d.y * w->sun.y + d.z * w->sun.z;
        if (sd > 0.0f) {
            float s2 = sd * sd, s4 = s2 * s2, s8 = s4 * s4;
            float s32 = s8 * s8 * s8 * s8;          /* 核心亮斑 */
            sr += 1.30f * s32 + 0.28f * s8;
            sg += 1.10f * s32 + 0.22f * s8;
            sb += 0.80f * s32 + 0.12f * s8;
        }

        /* 云：视线撞到 y = CLOUD_Y 那张平面，在落点取噪声 */
        if (d.y > 0.05f) {
            float tc = (RAST_CLOUD_Y - cam->pos.y) / d.y;
            if (tc > 0.0f && tc < 600.0f) {
                float px = (cam->pos.x + d.x * tc) * 0.011f;
                float pz = (cam->pos.z + d.z * tc) * 0.011f;
                float n = r_fbm2(px, pz, 17u);
                float cov = n * 1.55f - 0.62f;
                cov *= (d.y < 0.35f) ? (d.y - 0.05f) / 0.30f : 1.0f;
                if (cov > 0.0f) {
                    if (cov > 1.0f) cov = 1.0f;
                    if (sd > 0.0f) {            /* 云被太阳照到的边 */
                        float lit = sd * sd * sd;
                        float cr2 = 0.58f + 0.42f * lit;
                        float cg2 = 0.60f + 0.38f * lit;
                        float cb2 = 0.66f + 0.30f * lit;
                        sr += (cr2 - sr) * cov;
                        sg += (cg2 - sg) * cov;
                        sb += (cb2 - sb) * cov;
                    } else {
                        sr += (0.50f - sr) * cov;
                        sg += (0.52f - sg) * cov;
                        sb += (0.59f - sb) * cov;
                    }
                }
            }
        }

        cr += sr * alpha;
        cg += sg * alpha;
        cb += sb * alpha;
    }

    /* 提一点中间调，终端颜色本来就偏暗 */
    cr = powf(cr, 0.85f);
    cg = powf(cg, 0.85f);
    cb = powf(cb, 0.85f);

    if (cr < 0.0f) cr = 0.0f;
    if (cr > 1.0f) cr = 1.0f;
    if (cg < 0.0f) cg = 0.0f;
    if (cg > 1.0f) cg = 1.0f;
    if (cb < 0.0f) cb = 0.0f;
    if (cb > 1.0f) cb = 1.0f;

    orgb[0] = (unsigned char)(cr * 255.0f);
    orgb[1] = (unsigned char)(cg * 255.0f);
    orgb[2] = (unsigned char)(cb * 255.0f);

    if (!och)
        return;

    if (!lastmat) {
        *och = ' ';
        return;
    }

    /* 亮度决定用梯度里的哪一档字符 */
    float lum = sqrtf(0.30f * cr + 0.60f * cg + 0.10f * cb);
    const char *ramp = w->ramp[lastmat];
    int len = (int)w->ramp_len[lastmat];
    int k = (int)(lum * (float)(len - 1) + 0.5f);
    if (k < 0) k = 0;
    if (k >= len) k = len - 1;
    *och = ramp[k];
}

#endif /* RASTER_H */
