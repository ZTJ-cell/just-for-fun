#ifndef WORLD_H
#define WORLD_H

/* ---------------------------------------------------------------
 * 世界是「一列一列」存的，不是整个立体数组。
 *
 * 为什么不是 int world[WX][WY][WZ]：
 *   1024×192×1024 的立体数组就是 192 MB，其中 95% 以上是空气；
 *   想做大场地只能把三个维度一起乘，内存长得比场地快得多。
 *   而这个游戏里的东西本来就是「柱子」——地面、楼、树、灯、油罐，
 *   全都从地面长上去，没有悬在半空的部分，所以每根柱子只要记三件事：
 *       顶高 g_col_h   （y < h 都是实心的）
 *       顶面材质 g_col_m
 *       水面高 g_col_w （h <= y < w 是水）
 *   4096×4096 = 16.7M 根柱子 × 3 字节 = 48 MB，跟原来 192 MB 比还省了。
 *
 * 坐标：y 向上，GROUND 是第一层空气，所以 GROUND-1 是地面表皮。
 * --------------------------------------------------------------- */

#define WX 8192
#define WZ 8192
#define WY 256              /* 柱子最高能长多高；射线飞出这个高度就是天空 */

/* 城市地图的地面高度：y < GROUND 是实心土层，GROUND 是第一层空气 */
#define GROUND 12

typedef struct {
    const char   *name;   /* 名字，调试用 */
    const char   *ramp;   /* 由暗到亮的字符梯度，最后一个字符是最亮档 */
    unsigned char r, g, b;/* 材质固有色 */
    float         emit;   /* 自发光，0 表示不发光 */
    float         opacity;/* 1 = 完全不透明，水大约 0.45 */
} Material;

/* 地面目标的锚点：城市生成时记下来，sim 模块照着这些位置摆单位 */
typedef struct {
    float x, y, z;
    int   kind;           /* 0 = 车辆, 1 = 雷达站, 2 = 油罐, 3 = 机库 */
} TargetAnchor;

#define WORLD_MAX_TARGETS 48

/* 三张按列排的表，长度都是 WX*WZ，索引 w_col(x,z) = x + WX*z */
extern unsigned char g_col_h[WX * WZ];   /* 实心部分顶部 y（0 = 空） */
extern unsigned char g_col_m[WX * WZ];   /* 顶面材质 */
extern unsigned char g_col_w[WX * WZ];   /* 水面 y（0 = 没水） */

extern Material g_mats[256];

/* x 变化最快，这样横着走的射线在内存里是连续的 */
static inline int w_col(int x, int z)
{
    return x + WX * z;
}

/* 把材质表填好（两个生成器都会调，重复调也没事） */
void world_mats_init(void);

/* 整数哈希，城市和地形都用它取随机数 */
unsigned int world_hash(int x, int z, unsigned int seed);

/* 取材质表项。传 0 会返回空气（空气的 opacity 是 0） */
const Material *world_material(unsigned char c);

/* 读一个体素：实心部分返回顶面材质，水面以下是 '~'，其他是 0 */
unsigned char world_at(int x, int y, int z);

/* 该格是否挡视线（不透明）。世界下方 y<0 视为实心地面 */
int world_solid(int x, int y, int z);

/* 写一根柱子。height 是实心部分顶部，mat 是顶面材质，water 是水面高度 */
void world_col_set(int x, int z, int height, unsigned char mat);
void world_col_water(int x, int z, int level);

/* 只往上长：已经有更高的柱子就不动。盖楼时用，免得把楼踩平 */
void world_col_raise(int x, int z, int height, unsigned char mat);

/* 某根柱子实心部分的顶部 y（没有东西返回 0） */
int world_surface(int x, int z);

/* 某根柱子的水面 y（没水返回 0） */
int world_water(int x, int z);

/* 城市：街道网格 + 楼群 + 河与桥 + 机场 + 地面目标 */
void world_generate_city(unsigned int seed);

/* 噪声地形：高度场 + 水 + 树（老地图） */
void world_generate_terrain(unsigned int seed);

/* 兼容老调用：等同于 world_generate_city() */
void world_generate(unsigned int seed);

/* 跑道：给 sim 用来摆飞机。返回 1 = 有跑道。
 * *x,*z 是跑道入口中心，*dirx,*dirz 是起飞方向（单位向量），*len 是跑道长度 */
int world_runway(float *x, float *z, float *dirx, float *dirz, float *len);

/* 城市里摆好的目标锚点，返回个数，同时把指针写进 *out */
int world_targets(const TargetAnchor **out);

/* 炸出一个坑：把半径内的柱子压低（不返回炸掉多少块了，没用） */
int world_blast(float cx, float cy, float cz, float r);

#endif
