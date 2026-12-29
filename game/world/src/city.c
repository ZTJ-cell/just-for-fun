/* ---------------------------------------------------------------
 * 城市地图：街道网格 + 楼群 + 河与桥 + 机场 + 地面目标。
 *
 * 世界是按列存的（见 world.h），所以这里的"盖楼"其实是把某一列的
 * 顶高抬起来、顺便换个顶面材质。楼没有悬空部分、没有空心大堂，
 * 但从飞机上看就是一片楼海，而且 4096×4096 只用 48 MB。
 *
 * 坐标约定：y 向上，GROUND 是第一层空气，所以 GROUND-1 是地面表皮。
 * 街区边长 BLOCK=32，车道宽 RW=6，剩下 26 格给楼房和人行道。
 * --------------------------------------------------------------- */

#include "world.h"

#include <math.h>
#include <string.h>

#define BLOCK 32
#define RW     6
#define WALK   2

/* 机场占的矩形：整块地推平，街区循环跳过这里 */
#define AP_X0  88
#define AP_X1 206
#define AP_Z0 160
#define AP_Z1 1740

/* 跑道（跟 world.c 里 world_runway 的数字保持一致） */
#define RWY_X0 128
#define RWY_X1 160
#define RWY_Z0 200
#define RWY_Z1 1700

/* ---- 随机数：种子定了地图就完全一样 ---- */

static unsigned long long g_rs;

static void rng_seed(unsigned int s)
{
    g_rs = 0x9e3779b97f4a7c15ull ^ ((unsigned long long)s * 0x2545f4914f6cdd1dull);
}

static unsigned int rng(void)
{
    g_rs += 0x9e3779b97f4a7c15ull;
    unsigned long long z = g_rs;
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
    z ^= z >> 31;
    return (unsigned int)(z >> 32);
}

static float frand(void)          { return (float)(rng() & 0xffffffu) / 16777216.0f; }
static int   irand(int a, int b)  { return a + (int)(frand() * (float)(b - a + 1)); }
static int   chance(float p)      { return frand() < p; }

/* ---- 目标锚点表 ---- */

static TargetAnchor g_anchors[WORLD_MAX_TARGETS];
static int          g_nanchors;

int world_targets(const TargetAnchor **out)
{
    if (out)
        *out = g_anchors;
    return g_nanchors;
}

static void add_anchor(int x, int y, int z, int kind)
{
    if (g_nanchors >= WORLD_MAX_TARGETS)
        return;
    g_anchors[g_nanchors].x    = (float)x + 0.5f;
    g_anchors[g_nanchors].y    = (float)y;
    g_anchors[g_nanchors].z    = (float)z + 0.5f;
    g_anchors[g_nanchors].kind = kind;
    g_nanchors++;
}

/* ---- 河 ---- */

static float river_z(float x)
{
    return (float)WZ * 0.455f + 42.0f * sinf(x * 0.0042f) + 16.0f * sinf(x * 0.011f + 1.3f);
}

static int in_river(int x, int z)
{
    return fabsf((float)z - river_z((float)x)) < 22.0f;
}

static int in_airfield(int x, int z)
{
    return x >= AP_X0 && x <= AP_X1 && z >= AP_Z0 && z <= AP_Z1;
}

/* ---- 写柱子的小工具 ---- */

static void col(int x, int z, int h, unsigned char m)
{
    world_col_set(x, z, h, m);
}

static void raise_col(int x, int z, int h, unsigned char m)
{
    world_col_raise(x, z, h, m);
}

static void fill_rect(int x0, int z0, int x1, int z1, int h, unsigned char m)
{
    for (int z = z0; z <= z1; z++)
        for (int x = x0; x <= x1; x++)
            col(x, z, h, m);
}

/* ---- 地面 ---- */

static void lay_ground(void)
{
    for (int z = 0; z < WZ; z++) {
        for (int x = 0; x < WX; x++) {
            int rx = x % BLOCK, rz = z % BLOCK;
            int road = (rx < RW || rz < RW);
            int walk = !road && (rx < RW + WALK || rz < RW + WALK);

            unsigned char top = road ? '=' : walk ? ':' : '.';
            int h = GROUND;

            /* 河道：挖下去灌水，水面跟河岸齐平 */
            if (in_river(x, z) && !road && !in_airfield(x, z)) {
                col(x, z, GROUND - 5, 'X');
                world_col_water(x, z, GROUND);
                continue;
            }

            col(x, z, h, top);
        }
    }
}

/* 河上的桥：路面抬高一格盖过水面 */
static void build_bridges(void)
{
    for (int z = 0; z < WZ; z++) {
        for (int x = 0; x < WX; x++) {
            if (!in_river(x, z))
                continue;
            int rx = x % BLOCK, rz = z % BLOCK;
            if (rx >= RW && rz >= RW)
                continue;
            col(x, z, GROUND + 2, '=');
        }
    }
}

/* ---- 楼 ---- */

/* 一栋楼：把足迹内的柱子抬到同一个高度 */
static void tower(int x0, int z0, int x1, int z1, int top, unsigned char mat)
{
    for (int z = z0; z <= z1; z++)
        for (int x = x0; x <= x1; x++)
            raise_col(x, z, top, mat);

    /* 楼顶一点设备，别让屋顶是一整块平砖 */
    if (top - GROUND > 30) {
        int cx = (x0 + x1) / 2, cz = (z0 + z1) / 2;
        if ((x1 - x0) > 5 && (z1 - z0) > 5) {
            raise_col(cx,     cz,     top + 3, 'M');
            raise_col(cx + 1, cz,     top + 3, 'M');
            raise_col(cx,     cz + 1, top + 3, 'M');
        }
        /* 高塔顶上立一根红色桅杆（材质是按列存的，所以整根桅杆就是信标） */
        if (top - GROUND > 80) {
            raise_col(cx, cz, top + 12, 'b');
            add_anchor(cx, top + 12, cz, 1);
        }
    }
}

/* 市中心楼更高：算个 0..1 的"城里程度" */
static float downtown(int x, int z)
{
    float cx = (float)WX * 0.5f, cz = (float)WZ * 0.5f;
    float dx = ((float)x - cx) / (float)WX, dz = ((float)z - cz) / (float)WZ;
    float d = sqrtf(dx * dx + dz * dz) * 2.2f;
    if (d > 1.0f) d = 1.0f;
    return 1.0f - d;
}

static void build_shed(int x0, int z0, int x1, int z1, int top)
{
    for (int z = z0; z <= z1; z++)
        for (int x = x0; x <= x1; x++)
            raise_col(x, z, top, 'M');
}

static void put_tree(int x, int z, int base)
{
    int h = base + 3 + irand(0, 4);
    col(x, z, h, '*');
}

static void fill_block(int bx, int bz)
{
    int x0 = bx * BLOCK + RW + WALK;
    int z0 = bz * BLOCK + RW + WALK;
    int x1 = (bx + 1) * BLOCK - 1;
    int z1 = (bz + 1) * BLOCK - 1;

    if (in_airfield(x0, z0) || in_airfield(x1, z1) ||
        in_airfield(x0, z1) || in_airfield(x1, z0))
        return;                      /* 机场那边自己会铺 */

    float r = frand();

    if (r < 0.13f) {                 /* 公园 */
        for (int z = z0; z <= z1; z++)
            for (int x = x0; x <= x1; x++)
                if (frand() < 0.06f)
                    put_tree(x, z, GROUND);
        return;
    }

    if (r < 0.22f) {                 /* 停车场 */
        for (int z = z0; z <= z1; z++)
            for (int x = x0; x <= x1; x++)
                col(x, z, GROUND, '=');
        for (int i = 0; i < 10; i++)
            raise_col(irand(x0, x1), irand(z0, z1), GROUND + 2, 'U');
        return;
    }

    if (r < 0.30f) {                 /* 广场 + 纪念碑 */
        fill_rect(x0, z0, x1, z1, GROUND, 'P');
        int mx = (x0 + x1) / 2, mz = (z0 + z1) / 2;
        for (int z = mz - 3; z <= mz + 3; z++)
            for (int x = mx - 3; x <= mx + 3; x++)
                raise_col(x, z, GROUND + 18, 'B');
        add_anchor(mx, GROUND + 18, mz, 1);
        return;
    }

    if (r < 0.38f) {                 /* 油库：几个圆罐 */
        fill_rect(x0, z0, x1, z1, GROUND, '=');
        int t = irand(2, 4);
        for (int i = 0; i < t; i++) {
            int cx = x0 + 6 + irand(0, 12), cz = z0 + 6 + irand(0, 12);
            int rad = irand(3, 5);
            for (int z = cz - rad; z <= cz + rad; z++) {
                for (int x = cx - rad; x <= cx + rad; x++) {
                    float dx = (float)(x - cx), dz = (float)(z - cz);
                    if (dx * dx + dz * dz > (float)(rad * rad))
                        continue;
                    raise_col(x, z, GROUND + 9, 'S');
                }
            }
            add_anchor(cx, GROUND + 9, cz, 2);
        }
        return;
    }

    if (r < 0.48f) {                 /* 工业区：低矮厂房 */
        for (int z = z0 + 2; z < z1 - 2; z += 12)
            for (int x = x0 + 2; x < x1 - 2; x += 14)
                build_shed(x, z, x + 9, z + 7, GROUND + irand(5, 9));
        return;
    }

    /* 剩下的盖楼：地皮切 1~4 块 */
    int nx = irand(1, 2), nz = irand(1, 2);
    int lw = (x1 - x0 + 1) / nx, lh = (z1 - z0 + 1) / nz;

    for (int j = 0; j < nz; j++) {
        for (int i = 0; i < nx; i++) {
            int lx0 = x0 + i * lw + 1, lz0 = z0 + j * lh + 1;
            int lx1 = x0 + (i + 1) * lw - 2, lz1 = z0 + (j + 1) * lh - 2;
            if (lx1 <= lx0 || lz1 <= lz0)
                continue;

            float t = downtown(lx0, lz0);
            int floors;
            if (chance(0.10f + 0.25f * t))
                floors = irand(40, (int)(120.0f * (0.5f + t)));
            else
                floors = irand(5, (int)(14.0f + 26.0f * t));

            unsigned char mat = chance(0.25f) ? 'G' : 'B';
            tower(lx0, lz0, lx1, lz1, GROUND + floors, mat);
        }
    }
}

/* ---- 机场 ---- */

static void build_airfield(void)
{
    /* 滑行道：从跑道中段通到停机坪 */
    fill_rect(RWY_X1 + 1, RWY_Z0 + 300, RWY_X1 + 26, RWY_Z0 + 316, GROUND, '=');

    /* 停机坪 */
    fill_rect(RWY_X1 + 24, RWY_Z0 + 80, AP_X1 - 8, RWY_Z0 + 420, GROUND, 'P');

    /* 跑道 */
    fill_rect(RWY_X0, RWY_Z0, RWY_X1, RWY_Z1, GROUND, '=');

    /* 中线虚线：每 24 格一段 12 格长的亮砖 */
    for (int z = RWY_Z0; z < RWY_Z1; z++)
        if ((z % 24) < 12)
            col((RWY_X0 + RWY_X1) / 2, z, GROUND, 'P');

    /* 跑道两侧的白色边线，没有这个从地面看不出这是跑道 */
    for (int z = RWY_Z0; z <= RWY_Z1; z++) {
        col(RWY_X0 + 1, z, GROUND, 'P');
        col(RWY_X1 - 1, z, GROUND, 'P');
    }

    /* 两端入口条 */
    for (int x = RWY_X0; x <= RWY_X1; x += 2) {
        col(x, RWY_Z0 + 3, GROUND, 'P');
        col(x, RWY_Z1 - 3, GROUND, 'P');
    }

    /* 跑道边灯：两边每 40 格一盏 */
    for (int z = RWY_Z0; z <= RWY_Z1; z += 40) {
        raise_col(RWY_X0 - 1, z, GROUND + 3, 'o');
        raise_col(RWY_X1 + 1, z, GROUND + 3, 'o');
    }

    /* 机库 */
    for (int i = 0; i < 3; i++) {
        int z = RWY_Z0 + 500 + i * 90;
        build_shed(RWY_X1 + 30, z, RWY_X1 + 46, z + 30, GROUND + 12);
        add_anchor(RWY_X1 + 38, GROUND + 12, z + 15, 3);
    }

    /* 塔台 */
    tower(RWY_X1 + 6, RWY_Z0 + 40, RWY_X1 + 14, RWY_Z0 + 48, GROUND + 54, 'B');
    add_anchor(RWY_X1 + 10, GROUND + 54, RWY_Z0 + 44, 1);
}

/* ---- 路灯 / 车辆 ---- */

static void place_lamps(void)
{
    for (int z = 0; z < WZ; z += BLOCK) {
        for (int x = 0; x < WX; x += BLOCK) {
            if (in_airfield(x, z))
                continue;
            raise_col(x + RW + WALK, z + 2, GROUND + 5, 'o');
        }
    }
}

static void place_vehicles(void)
{
    for (int i = 0; i < 12; i++) {
        int x = irand(0, WX - 1), z = irand(0, WZ - 1);
        if (in_airfield(x, z) || in_river(x, z))
            continue;
        raise_col(x, z, GROUND + 2, 'U');
        add_anchor(x, GROUND + 2, z, 0);
    }
}

/* ---- 主入口 ---- */

void world_generate_city(unsigned int seed)
{
    world_mats_init();
    rng_seed(seed);
    g_nanchors = 0;

    memset(g_col_h, 0, sizeof(g_col_h));
    memset(g_col_m, 0, sizeof(g_col_m));
    memset(g_col_w, 0, sizeof(g_col_w));

    lay_ground();
    build_bridges();
    build_airfield();

    for (int bz = 0; bz < WZ / BLOCK; bz++)
        for (int bx = 0; bx < WX / BLOCK; bx++)
            fill_block(bx, bz);

    /* 市中心两栋地标塔 */
    tower(WX / 2 - 14, WZ / 2 - 14, WX / 2 + 14, WZ / 2 + 14, GROUND + 150, 'G');
    tower(WX / 2 + 40, WZ / 2 - 20, WX / 2 + 70, WZ / 2 + 10, GROUND + 108, 'B');

    place_vehicles();
    place_lamps();
}

void world_generate(unsigned int seed)
{
    world_generate_city(seed);
}
