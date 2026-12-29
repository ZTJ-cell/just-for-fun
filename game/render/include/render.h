#ifndef RENDER_H
#define RENDER_H

#ifdef __cplusplus
extern "C" {            /* 这个头文件也会被 nvcc 当 C++ 编，导出符号得是 C 链接 */
#endif

typedef struct { float x, y, z; } Vec3;

typedef struct {
    Vec3  pos;
    float yaw;      /* 水平角，弧度。0 = 朝 +x，PI/2 = 朝 +z */
    float pitch;    /* 俯仰角，弧度。负数往下看 */
    float roll;     /* 横滚角，弧度。0 = 天地正着，正数 = 顺时针转 */
    float fov;      /* 水平视场角，弧度 */
    float maxdist;  /* 最远看得多远 */
} Camera;

/* 一帧画面：每个像素一个字符 + 一个 RGB 颜色。
 * vscale 是「一个像素在屏幕上占多高」的补偿系数：字符模式下一格是 2:1 的
 * 竖长条所以 vscale=2；半格方块模式下像素是方的，vscale=1。 */
typedef struct {
    int            w, h;
    char          *ch;
    unsigned char *rgb;
    float          vscale;
    unsigned char *prev;        /* 上一帧每格的量化颜色，用来只重画变了的格子 */
    int            prevw, prevrows, have_prev;
    int            since_full;  /* 距离上次整屏重画过了多少帧 */
    int            quad;        /* 1 = 象限块模式：一个终端格子里有 2x2 个亚像素 */
} Frame;

void frame_resize(Frame *f, int w, int h);
void frame_free(Frame *f);

/* 核心：逐像素发射射线，把结果写进 f */
void render_frame(Frame *f, const Camera *cam);

/* 渲染线程数：0 = 按 CPU 核数自动取（默认），1 = 单线程（用来对比性能） */
void render_set_threads(int n);

/* 用 CPU 还是显卡算。0 = 自动（有显卡就用），1 = 强制 CPU，2 = 强制显卡。
 * 没有编进 CUDA 的版本里，选显卡也只是安静地退回 CPU。 */
void render_set_backend(int b);
int  render_backend(void);          /* 当前实际在用的：1 = CPU，2 = 显卡 */

/* 显卡这条路的三件小事（没编 CUDA 时是空实现） */
int         gpu_available(void);
const char *gpu_info(void);
int         gpu_render(Frame *f, const Camera *cam);
void        gpu_world_changed(void);

/* 世界数组的内容被重新生成过：材质表和显存里那份世界拷贝都要重做 */
void        render_world_changed(void);

/* 地面车辆：每辆 7 个数 x0,x1,y0,y1,z0,z1,材质码（轴对齐盒子），
 * 只传离相机最近的一小撮，射线里逐个求交。 */
void        render_set_vehicles(const float *boxes, int n);
int         render_vehicle_count(void);
int         render_vehicle_boxes(float *out, int maxn);

/* 输出成终端 ANSI 转义序列（整屏重绘，不闪烁） */
void frame_ansi(const Frame *f, int truecolor);

/* 输出成方块：一个终端格子对应 1x2（quad=0）或 2x2（quad=1）个像素，
 * 每格挑最接近的「两色 + 象限字符」，只重画变了的格子。 */
void frame_blocks(Frame *f, int truecolor, int quad);

/* 输出成纯文本，用来在管道里看效果 / 调试 */
void frame_ascii(const Frame *f);

/* 输出成 PPM 图片（按像素在真实终端里的宽高比补几行几列） */
int frame_ppm(const Frame *f, const char *path);

/* 输出成终端里的位图（kitty graphics protocol），不用逐格字符 */

#ifdef __cplusplus
}
#endif

#endif
