#include "world.h"

#include <math.h>
#include <string.h>

/* 三张按列排的表，一共 4096*4096*3 = 48 MB */
unsigned char g_col_h[WX * WZ];
unsigned char g_col_m[WX * WZ];
unsigned char g_col_w[WX * WZ];

Material g_mats[256];

/* 跑道：长度按公里算了，够 1500 格，起飞降落都能玩 */
#define RWY_X0 128
#define RWY_X1 160
#define RWY_Z0 200
#define RWY_Z1 1700

/* ---------------- 材质表 ---------------- */

static void def(unsigned char c, const char *name, const char *ramp,
                int r, int g, int b, float emit, float opacity)
{
    g_mats[c].name    = name;
    g_mats[c].ramp    = ramp;
    g_mats[c].r       = (unsigned char)r;
    g_mats[c].g       = (unsigned char)g;
    g_mats[c].b       = (unsigned char)b;
    g_mats[c].emit    = emit;
    g_mats[c].opacity = opacity;
}

void world_mats_init(void)
{
    memset(g_mats, 0, sizeof(g_mats));

    /* ---- 自然地貌 ---- */
    /* 名字, 字符梯度(暗->亮), 颜色, 自发光, 不透明度 */
    def('#' , "石头", " .,:;+*#",  132, 132, 138, 0.00f, 1.00f);
    def(',' , "泥土", " .:-=+*" ,  108,  78,  52, 0.00f, 1.00f);
    def('.' , "草"  , " `.,:;*" ,  104, 162,  74, 0.00f, 1.00f);
    def('~' , "水"  , " ~-~=~"  ,   46,  98, 168, 0.00f, 0.42f);
    def('T' , "树干", " .|I|#"  ,   96,  68,  42, 0.00f, 1.00f);
    def('*' , "树叶", " .,:*&"  ,   44, 104,  50, 0.00f, 1.00f);
    def('o' , "灯"  , " .:oO@" ,  255, 214, 128, 0.85f, 1.00f);

    /* ---- 城市 ---- */
    def('=' , "沥青", " .:-=+*#",   92,  92,  98, 0.00f, 1.00f);
    def(':' , "人行道"," .:-=+*" , 152, 148, 138, 0.00f, 1.00f);
    def('B' , "混凝土"," .,:;+*#", 178, 172, 158, 0.00f, 1.00f);
    def('G' , "玻璃", " .,:;+*#" ,   78, 108, 150, 0.02f, 1.00f);
    def('R' , "楼顶", " .:-=+*#" ,  120, 116, 110, 0.00f, 1.00f);
    def('M' , "金属", " .:-=+*#" ,  128, 132, 140, 0.00f, 1.00f);
    def('S' , "油罐", " .:=+*#@" ,  176, 178, 184, 0.00f, 1.00f);
    def('U' , "敌军车辆"," .,:;+*#", 150,  66,  48, 0.00f, 1.00f);
    def('X' , "废墟", " .,:=+*#" ,  110, 102,  92, 0.00f, 1.00f);
    def('b' , "信标", " .,:oO@" ,  255,  72,  56, 1.20f, 1.00f);
    def('P' , "广场砖"," .,:;+*" ,  164, 156, 142, 0.00f, 1.00f);
    def('w' , "窗台", " .:-=+"  ,  110, 108, 104, 0.00f, 1.00f);
}

const Material *world_material(unsigned char c)
{
    return &g_mats[c];
}

/* ---------------- 按列存取 ---------------- */

unsigned char world_at(int x, int y, int z)
{
    if (x < 0 || x >= WX || z < 0 || z >= WZ)
        return 0;
    int i = w_col(x, z);
    if (y < 0)
        return '#';
    if (y < (int)g_col_h[i])
        return g_col_m[i];
    if (y < (int)g_col_w[i])
        return '~';
    return 0;
}

int world_solid(int x, int y, int z)
{
    if (y < 0)
        return 1;                       /* 世界底板，别让镜头掉出去 */
    unsigned char c = world_at(x, y, z);
    if (!c)
        return 0;
    return g_mats[c].opacity > 0.85f;   /* 水不算实心，可以游进去 */
}

void world_col_set(int x, int z, int height, unsigned char mat)
{
    if (x < 0 || x >= WX || z < 0 || z >= WZ)
        return;
    if (height < 0) height = 0;
    if (height > 255) height = 255;
    int i = w_col(x, z);
    g_col_h[i] = (unsigned char)height;
    g_col_m[i] = (height > 0) ? mat : 0;
}

void world_col_water(int x, int z, int level)
{
    if (x < 0 || x >= WX || z < 0 || z >= WZ)
        return;
    if (level < 0) level = 0;
    if (level > 255) level = 255;
    g_col_w[w_col(x, z)] = (unsigned char)level;
}

void world_col_raise(int x, int z, int height, unsigned char mat)
{
    if (x < 0 || x >= WX || z < 0 || z >= WZ)
        return;
    if (height > 255) height = 255;
    if (height <= (int)g_col_h[w_col(x, z)])
        return;
    world_col_set(x, z, height, mat);
}

int world_surface(int x, int z)
{
    if (x < 0 || x >= WX || z < 0 || z >= WZ)
        return 0;
    return (int)g_col_h[w_col(x, z)];
}

int world_water(int x, int z)
{
    if (x < 0 || x >= WX || z < 0 || z >= WZ)
        return 0;
    return (int)g_col_w[w_col(x, z)];
}

/* ---------------- 爆炸 ---------------- */

int world_blast(float cx, float cy, float cz, float r)
{
    int n = 0;
    int x0 = (int)floorf(cx - r), x1 = (int)ceilf(cx + r);
    int z0 = (int)floorf(cz - r), z1 = (int)ceilf(cz + r);
    float r2 = r * r;

    for (int z = z0; z <= z1; z++) {
        if (z < 0 || z >= WZ)
            continue;
        for (int x = x0; x <= x1; x++) {
            if (x < 0 || x >= WX)
                continue;
            float dx = (float)x + 0.5f - cx;
            float dz = (float)z + 0.5f - cz;
            float d2 = dx * dx + dz * dz;
            if (d2 > r2)
                continue;

            /* 这一列上被炸掉的高度：球在这个 (x,z) 处的下半截 */
            float drop = sqrtf(r2 - d2);
            int top = (int)g_col_h[w_col(x, z)];
            int newtop = (int)floorf(cy - drop);
            if (newtop < 0)
                newtop = 0;
            if (newtop < top) {
                g_col_h[w_col(x, z)] = (unsigned char)newtop;
                g_col_m[w_col(x, z)] = newtop > 0 ? 'X' : 0;
                n += top - newtop;
            }
        }
    }
    return n;
}

/* ---------------- 噪声（地形用） ---------------- */

unsigned int world_hash(int x, int z, unsigned int seed)
{
    unsigned int h = (unsigned int)x * 374761393u
                   + (unsigned int)z * 668265263u
                   + seed * 362437u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return h ^ (h >> 16);
}

static float vnoise(float x, float z, unsigned int s)
{
    float fx = floorf(x), fz = floorf(z);
    int   ix = (int)fx, iz = (int)fz;
    float tx = x - fx, tz = z - fz;
    tx = tx * tx * (3.0f - 2.0f * tx);
    tz = tz * tz * (3.0f - 2.0f * tz);

    float a = (float)(world_hash(ix,     iz,     s) & 0xffffu) / 65535.0f;
    float b = (float)(world_hash(ix + 1, iz,     s) & 0xffffu) / 65535.0f;
    float c = (float)(world_hash(ix,     iz + 1, s) & 0xffffu) / 65535.0f;
    float d = (float)(world_hash(ix + 1, iz + 1, s) & 0xffffu) / 65535.0f;

    return (a + (b - a) * tx) + ((c + (d - c) * tx) - (a + (b - a) * tx)) * tz;
}

static float fbm(float x, float z, unsigned int s)
{
    float v = 0.0f, amp = 0.5f, f = 1.0f;
    for (int i = 0; i < 5; i++) {
        v += vnoise(x * f, z * f, s + (unsigned int)i * 977u) * amp;
        f *= 2.03f;
        amp *= 0.5f;
    }
    return v;
}

#define SEA_LEVEL (GROUND + 2)

void world_generate_terrain(unsigned int seed)
{
    world_mats_init();
    memset(g_col_h, 0, sizeof(g_col_h));
    memset(g_col_m, 0, sizeof(g_col_m));
    memset(g_col_w, 0, sizeof(g_col_w));

    for (int z = 0; z < WZ; z++) {
        for (int x = 0; x < WX; x++) {
            float n  = fbm((float)x * 0.006f, (float)z * 0.006f, seed);
            float n2 = fbm((float)x * 0.021f, (float)z * 0.021f, seed + 91u);
            n  = (n - 0.5f) * 2.6f + 0.5f;
            n2 = (n2 - 0.5f) * 1.4f + 0.5f;

            int h = GROUND + (int)(n * 34.0f + n2 * 8.0f);
            if (h < 2) h = 2;
            if (h > 250) h = 250;

            unsigned char top;
            if (h < SEA_LEVEL + 1)      top = ',';
            else if (h > GROUND + 26)   top = '#';
            else                        top = '.';

            world_col_set(x, z, h, top);
            if (h < SEA_LEVEL) {
                world_col_water(x, z, SEA_LEVEL);
                world_col_set(x, z, h, ',');
            }

            /* 树：坡地上稀疏长一点 */
            if (h > SEA_LEVEL + 1 && top == '.') {
                unsigned int r = world_hash(x >> 1, z >> 1, seed + 1234u);
                if ((r & 0xffffu) < 0x0d00u) {
                    int th = h + 2 + (int)((r >> 16) % 5u);
                    world_col_set(x, z, th, '*');
                }
            }
        }
    }
}

/* ---------------- 跑道 ---------------- */

int world_runway(float *x, float *z, float *dirx, float *dirz, float *len)
{
    if (x) *x = (float)(RWY_X0 + RWY_X1) * 0.5f;
    if (z) *z = (float)(RWY_Z0 + 40);
    if (dirx) *dirx = 0.0f;
    if (dirz) *dirz = 1.0f;
    if (len) *len = (float)(RWY_Z1 - RWY_Z0);
    return 1;
}
