/* ---------------------------------------------------------------
 * 座舱仪表：人工地平线、俯仰梯、航向带、空速/高度带、油门、攻角、过载。
 *
 * 全部画进 Frame->rgb（像素级），因为终端是象限块渲染，一个格子里
 * 有 2×2 个亚像素，用像素画才够细。
 *
 * 投影和 raster.h 里逐像素射线一致，所以地平线和真实地面永远对得上。
 * --------------------------------------------------------------- */

#include "hud.h"

#include "raster.h"     /* rw_basis：和渲染共用同一套相机基向量 */
#include "sim.h"

#include <math.h>
#include <stdio.h>

#define CR 110          /* HUD 主色：偏绿的青色 */
#define CG 255
#define CB 170

#define WR 255          /* 警告色 */
#define WG 186
#define WB  60

#define BR 255          /* 危险色 */
#define BG  78
#define BB  64

/* 3×5 点阵数字，每个字节低 3 位是这一行 */
static const unsigned char FONT[10][5] = {
    { 7, 5, 5, 5, 7 }, { 2, 6, 2, 2, 7 }, { 7, 1, 7, 4, 7 }, { 7, 1, 7, 1, 7 },
    { 5, 5, 7, 1, 1 }, { 7, 4, 7, 1, 7 }, { 7, 4, 7, 5, 7 }, { 7, 1, 1, 1, 1 },
    { 7, 5, 7, 5, 7 }, { 7, 5, 7, 1, 7 },
};

/* ---------------- 基础画图 ---------------- */

/* 位图模式下，HUD 还是按字符格设计，但每个 HUD 像素要放大成 sc×sc 个屏幕像素 */
static void px(Frame *f, int x, int y, int r, int g, int b)
{
    if (x < 0 || x >= f->w || y < 0 || y >= f->h) return;
    unsigned char *p = f->rgb + ((size_t)y * f->w + x) * 3;
    p[0] = (unsigned char)r;
    p[1] = (unsigned char)g;
    p[2] = (unsigned char)b;
}

static void hline(Frame *f, int x0, int x1, int y, int r, int g, int b)
{
    if (x0 > x1) { int t = x0; x0 = x1; x1 = t; }
    for (int x = x0; x <= x1; x++) px(f, x, y, r, g, b);
}

static void vline(Frame *f, int x, int y0, int y1, int r, int g, int b)
{
    if (y0 > y1) { int t = y0; y0 = y1; y1 = t; }
    for (int y = y0; y <= y1; y++) px(f, x, y, r, g, b);
}

static int digit(Frame *f, int x, int y, int d, int sc, int r, int g, int b)
{
    if (d < 0 || d > 9) return 0;
    for (int row = 0; row < 5; row++) {
        unsigned char bits = FONT[d][row];
        for (int col = 0; col < 3; col++) {
            if (!(bits & (4 >> col))) continue;
            for (int dy = 0; dy < sc; dy++)
                for (int dx = 0; dx < sc; dx++)
                    px(f, x + col * sc + dx, y + row * sc + dy, r, g, b);
        }
    }
    return 3 * sc;
}

/* 整数，align=1 时 x 当作右边界 */
static void number(Frame *f, int x, int y, int v, int sc, int r, int g, int b, int align)
{
    char buf[16];
    int  n = snprintf(buf, sizeof(buf), "%d", v);
    int  cx = align ? x - n * 4 * sc : x;
    for (int i = 0; i < n; i++) {
        if (buf[i] == '-') {
            for (int dy = 0; dy < sc; dy++)
                for (int dx = 0; dx < 3 * sc; dx++)
                    px(f, cx + dx, y + 2 * sc + dy, r, g, b);
        } else {
            digit(f, cx, y, buf[i] - '0', sc, r, g, b);
        }
        cx += 4 * sc;
    }
}

/* 世界方向 → 屏幕像素，返回 0 表示在身后 */
static int project(const Frame *f, const Camera *c, Vec3 d, int *sx, int *sy)
{
    Vec3 fwd, right, up;
    rw_basis(c, &fwd, &right, &up);

    float zf = d.x * fwd.x + d.y * fwd.y + d.z * fwd.z;
    if (zf < 0.08f) return 0;
    float tanh = tanf(c->fov * 0.5f);
    float a = (d.x * right.x + d.y * right.y + d.z * right.z) / zf / tanh;
    float b = (d.x * up.x + d.y * up.y + d.z * up.z) / zf / (tanh * f->vscale);

    *sx = (int)((a + 1.0f) * 0.5f * f->w);
    *sy = (int)((1.0f - b) * 0.5f * f->h);
    return 1;
}

static float vlen3(Vec3 v) { return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z); }

static Vec3 dir_at(float az, float el)
{
    float ce = cosf(el);
    Vec3  d  = { -ce * sinf(az), sinf(el), ce * cosf(az) };
    return d;
}

/* ---------------- 主入口 ---------------- */

/* 开车：左下角速度大字，顶部中间航向，右下角一个小车速条 */
static void hud_draw_car(Frame *f, const Sim *s)
{
    int cx = f->w / 2;
    int kmh = (int)fabsf(sim_car_speed_kmh(s));

    number(f, 4, f->h - 18, kmh, 2, 90, 230, 150, 0);
    int hd = (int)(sim_car_heading(s) + 0.5f) % 360;
    number(f, cx, 4, hd, 1, 90, 230, 150, 1);

    /* 车速条：0..160 km/h */
    int bar = (int)((float)kmh / 160.0f * (float)(f->h / 3));
    if (bar > f->h / 3) bar = f->h / 3;
    for (int i = 0; i < bar; i++)
        vline(f, 4, f->h - 22 - i, f->h - 22 - i, 90, 230, 150);

    if (s->car.speed < -0.5f)
        vline(f, 8, f->h - 26, f->h - 26, 230, 120, 90);
}

void hud_draw(Frame *f, const Sim *s, const char *tip)
{
    (void)tip;

    /* 开车的时候不要飞行仪表，就留一条速度带和航向 */
    if (s->mode == 1)
        return hud_draw_car(f, s);

    Camera cam;
    sim_camera(s, &cam);

    Vec3 fwd, right, up;
    rw_basis(&cam, &fwd, &right, &up);

    const Aircraft *a = &s->player;
    float tanh = tanf(cam.fov * 0.5f);

    /* ---- 人工地平线 ---- */
    {
        float denom = up.y * tanh * f->vscale;
        if (fabsf(denom) > 1e-4f) {
            for (int x = 0; x < f->w; x++) {
                if (x > f->w / 2 - 22 && x < f->w / 2 + 22) continue;
                float aa = ((float)x + 0.5f) / f->w * 2.0f - 1.0f;
                float bb = -(fwd.y + right.y * aa * tanh) / denom;
                int   y  = (int)((1.0f - bb) * 0.5f * f->h);
                px(f, x, y, CR, CG, CB);
            }
        }
    }

    /* ---- 俯仰梯：每 5 度一道，中间留缺口 ---- */
    {
        float az = atan2f(fwd.x, fwd.z);
        const float HW = 0.20f;           /* 半宽，弧度 */
        int         gap = 11;             /* 中间给准星让出的空档 */
        int         cx  = f->w / 2;

        for (int deg = -30; deg <= 30; deg += 10) {
            if (deg == 0) continue;
            float el = (float)deg * 3.14159265f / 180.0f;
            int   x0, y0, x1, y1;
            if (!project(f, &cam, dir_at(az - HW, el), &x0, &y0)) continue;
            if (!project(f, &cam, dir_at(az + HW, el), &x1, &y1)) continue;
            if (y0 < 3 || y0 > f->h - 4) continue;

            /* 抬头（正角）画虚线，低头画实线 */
            for (int x = x0; x <= x1; x++) {
                if (x > cx - gap && x < cx + gap) continue;
                if (deg > 0 && ((x - x0) / 3) % 2) continue;
                px(f, x, y0, CR, CG, CB);
            }
            {
                int tx = (x1 < cx) ? x1 + 5 : x0 - 14;
                digit(f, tx, y0 - 2, (deg < 0) ? (-deg / 10) : (deg / 10), 1, CR, CG, CB);
            }
        }
    }

    /* ---- 横滚刻度：顶部弧线 + 指针 ---- */
    {
        int cx = f->w / 2, cy = f->h / 2;
        int R  = f->h / 5;
        if (R < 8) R = 8;
        static const int marks[] = { -60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60 };
        for (unsigned i = 0; i < sizeof(marks) / sizeof(marks[0]); i++) {
            float th = (float)marks[i] * 3.14159265f / 180.0f;
            int   x  = cx + (int)(sinf(th) * R);
            int   y  = cy - (int)(cosf(th) * R);
            int   len = (marks[i] % 30 == 0) ? 4 : 2;
            int   dx = x - cx, dy = y - cy;
            float l  = sqrtf((float)(dx * dx + dy * dy));
            if (l < 1.0f) continue;
            for (int k = 0; k < len; k++)
                px(f, x + (int)(dx / l * k), y + (int)(dy / l * k), CR, CG, CB);
        }
        /* 指针指在「当前横滚」那一格 */
        float th = -cam.roll;
        int   x  = cx + (int)(sinf(th) * (R - 6));
        int   y  = cy - (int)(cosf(th) * (R - 6));
        for (int k = -1; k <= 1; k++)
            for (int m = 0; m <= 2; m++)
                px(f, x + k * m, y - m, CR, CG, CB);
    }

    /* ---- 速度矢量标记（机头实际飞的方向）---- */
    if (vlen3(a->vel) > 8.0f) {
        Vec3 vd = a->vel;
        float l = vlen3(vd);
        vd.x /= l; vd.y /= l; vd.z /= l;
        int sx, sy;
        if (project(f, &cam, vd, &sx, &sy)) {
            for (int k = -3; k <= 3; k++) {
                px(f, sx + k, sy - 3, CR, CG, CB);
                px(f, sx + k, sy + 3, CR, CG, CB);
            }
            px(f, sx - 4, sy, CR, CG, CB);
            px(f, sx + 4, sy, CR, CG, CB);
            px(f, sx, sy, CR, CG, CB);
        }
    }

    /* ---- 左：空速带 ---- */
    {
        int  x  = 8;
        int  cy = f->h / 2;
        float kt = vlen3(a->vel) * 1.94384f;
        vline(f, x, cy - f->h / 3, cy + f->h / 3, CR, CG, CB);
        for (int k = 0; k <= 60; k += 10) {
            float v  = kt - 30.0f + (float)k;
            int   y  = cy - (int)((v - kt) * (float)f->h / 120.0f);
            hline(f, x, x + ((k % 20 == 0) ? 5 : 3), y, CR, CG, CB);
            if (k % 20 == 0 && v >= 0.0f)
                number(f, x + 7, y - 2, (int)v, 1, CR, CG, CB, 0);
        }
        /* 当前值放左上角，别压刻度 */
        number(f, 6, 6, (int)kt, 2, CR, CG, CB, 0);
    }

    /* ---- 右：高度带 ---- */
    {
        int   x  = f->w - 10;
        int   cy = f->h / 2;
        float ft = sim_altitude(s) * 3.28084f;
        vline(f, x, cy - f->h / 3, cy + f->h / 3, CR, CG, CB);
        for (int k = -40; k <= 40; k += 10) {
            float v = ft + (float)k;
            int   y = cy - (int)((v - ft) * (float)f->h / 400.0f);
            hline(f, x - ((fabsf((float)k) > 0.5f) ? 4 : 6), x, y, CR, CG, CB);
        }
        number(f, f->w - 6, 6, (int)ft, 2, CR, CG, CB, 1);

        /* 升降速度条：中点以上是爬升 */
        int bx = x - 24;
        int vs = (int)(sim_vspeed(s) * 196.85f);
        vline(f, bx, cy - f->h / 6, cy + f->h / 6, CR, CG, CB);
        int hh = cy - (int)((float)vs / 2000.0f * (float)(f->h / 6));
        if (hh < cy) vline(f, bx - 1, hh, cy, CR, CG, CB);
        else if (hh > cy) vline(f, bx - 1, cy, hh, CR, CG, CB);
    }

    /* ---- 顶：航向带 ---- */
    {
        int   y   = 3;
        float hdg = sim_heading(s);
        int   cx  = f->w / 2;
        for (int d = -40; d <= 40; d += 5) {
            int   x = cx + (int)((float)d * (float)f->w / 110.0f);
            hline(f, x, x, y, CR, CG, CB);
        }
        int hd = (int)hdg % 360;
        if (hd < 0) hd += 360;
        number(f, cx, y + 4, hd, 1, CR, CG, CB, 1);
    }

    /* ---- 左下：油门条 ---- */
    {
        int x = 18, y1 = f->h - 6, y0 = f->h - 26;
        vline(f, x - 3, y0, y1, CR, CG, CB);
        vline(f, x + 3, y0, y1, CR, CG, CB);
        int fill = y0 + (int)((1.0f - a->throttle) * (float)(y1 - y0));
        if (a->on_ground && a->throttle < 0.02f) {
            /* 停着的时候给个空槽提示 */
            hline(f, x - 2, x + 2, y1 - 2, WR, WG, WB);
        }
        for (int y = fill; y <= y1; y++) hline(f, x - 2, x + 2, y, CR, CG, CB);
        number(f, x + 6, y1 - 10, (int)(a->throttle * 100.0f), 1, CR, CG, CB, 0);
    }

    /* ---- 右下：攻角和过载 ---- */
    {
        int x = f->w - 40, y = f->h - 12;
        number(f, x, y, (int)(a->alpha * 57.29578f), 1, CR, CG, CB, 0);
        number(f, f->w - 12, y, (int)(a->g_load * 10.0f), 1, CR, CG, CB, 1);
    }

    /* ---- 失速警告：抖红框 ---- */
    if (a->stall > 0.05f && sinf(s->time * 22.0f) > 0.0f) {
        for (int x = 2; x < f->w - 2; x++) {
            px(f, x, 2, BR, BG, BB);
            px(f, x, f->h - 3, BR, BG, BB);
        }
        for (int y = 2; y < f->h - 3; y++) {
            px(f, 2, y, BR, BG, BB);
            px(f, f->w - 3, y, BR, BG, BB);
        }
    }

    /* ---- 坠机 ---- */
    if (a->crashed) {
        hline(f, f->w / 4, f->w * 3 / 4, f->h / 2 - 3, BR, BG, BB);
        hline(f, f->w / 4, f->w * 3 / 4, f->h / 2 + 3, BR, BG, BB);
    }
}
