/* ---------------------------------------------------------------
 * 显卡版渲染：把 raster.h 里那同一套射线步进和着色编成 kernel，
 * 一个线程算一个像素（像素多就多开 block）。
 *
 * 画面含义和 CPU 版完全一样——因为它用的就是同一个 raster.h。
 * 这里只负责三件杂事：开设备、把世界拷进显存、把像素颜色拷回来。
 * 编码成 ANSI 转义序列仍然在 CPU 上做（终端只认字节流，绕不开）。
 * --------------------------------------------------------------- */
#include "render.h"
#include "raster.h"
#include "raster_setup.h"
#include "world.h"

#include <cuda_runtime.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static double gpu_now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

/* 宿主侧的世界描述；唯一特殊的是 world 指针填的是显存地址 */
static RasterWorld    h_rw;
static RasterWorld   *d_rw;
static unsigned char *d_h;
static unsigned char *d_m;
static unsigned char *d_wtr;
static unsigned char *d_rgb;
static char          *d_ch;
static float         *d_veh;        /* 车辆盒子，每帧重传一小段 */
#define MAX_VEH_BOXES 16
static float           g_veh_upload[MAX_VEH_BOXES * 7];
static size_t         d_rgb_cap;   /* rgb 和 ch 一起按像素数扩容 */
static int            g_state = -1;   /* -1 = 没试过，0 = 不可用，1 = 可用 */
static char           g_info[160] = "未初始化";

__global__ void raster_kernel(const RasterWorld *w, Camera cam, Vec3 fwd, Vec3 right, Vec3 up,
                              float tanh_, float vscale, int width, int height,
                              const float *veh, int nveh,
                              unsigned char *rgb, char *ch);

static void gpu_fail(const char *what, cudaError_t e)
{
    snprintf(g_info, sizeof(g_info), "%s: %s", what, cudaGetErrorString(e));
    g_state = 0;
}

int gpu_available(void)
{
    if (g_state >= 0)
        return g_state;

    int ndev = 0;
    cudaError_t e = cudaGetDeviceCount(&ndev);
    if (e != cudaSuccess || ndev < 1) {
        gpu_fail("找不到 CUDA 设备", e == cudaSuccess ? cudaErrorNoDevice : e);
        return 0;
    }

    cudaDeviceProp prop;
    e = cudaGetDeviceProperties(&prop, 0);
    if (e != cudaSuccess) { gpu_fail("读设备信息失败", e); return 0; }
    if (cudaSetDevice(0) != cudaSuccess) { gpu_fail("cudaSetDevice 失败", cudaGetLastError()); return 0; }

    /* 世界一次拷进显存，之后每帧只传相机参数和像素回来的颜色 */
    raster_setup_world(&h_rw, g_col_h, g_col_m, g_col_w, WX, WZ);
    if (cudaMalloc((void **)&d_h, sizeof(g_col_h)) != cudaSuccess ||
        cudaMalloc((void **)&d_m, sizeof(g_col_m)) != cudaSuccess ||
        cudaMalloc((void **)&d_wtr, sizeof(g_col_w)) != cudaSuccess) {
        gpu_fail("显存分配世界失败", cudaGetLastError()); return 0;
    }
    cudaMemcpy(d_h,   g_col_h, sizeof(g_col_h), cudaMemcpyHostToDevice);
    cudaMemcpy(d_m,   g_col_m, sizeof(g_col_m), cudaMemcpyHostToDevice);
    cudaMemcpy(d_wtr, g_col_w, sizeof(g_col_w), cudaMemcpyHostToDevice);
    h_rw.h = d_h; h_rw.m = d_m; h_rw.wtr = d_wtr;

    if (cudaMalloc((void **)&d_rw, sizeof(RasterWorld)) != cudaSuccess) {
        gpu_fail("显存分配材质表失败", cudaGetLastError()); return 0;
    }
    cudaMemcpy(d_rw, &h_rw, sizeof(RasterWorld), cudaMemcpyHostToDevice);

    snprintf(g_info, sizeof(g_info), "%s (sm_%d.%d, %d MB)",
             prop.name, prop.major, prop.minor, (int)(prop.totalGlobalMem >> 20));
    g_state = 1;
    return 1;
}

/* R 键换地图之后，显存里那份世界已经过期了；不重传就会渲染旧城市 */
void gpu_world_changed(void)
{
    if (g_state != 1 || !d_h)
        return;
    raster_setup_world(&h_rw, g_col_h, g_col_m, g_col_w, WX, WZ);
    h_rw.h = d_h; h_rw.m = d_m; h_rw.wtr = d_wtr;
    cudaMemcpy(d_h,   g_col_h, sizeof(g_col_h), cudaMemcpyHostToDevice);
    cudaMemcpy(d_m,   g_col_m, sizeof(g_col_m), cudaMemcpyHostToDevice);
    cudaMemcpy(d_wtr, g_col_w, sizeof(g_col_w), cudaMemcpyHostToDevice);
    cudaMemcpy(d_rw, &h_rw, sizeof(RasterWorld), cudaMemcpyHostToDevice);
}

const char *gpu_info(void)
{
    return g_info;
}

/* 渲染一帧，颜色写进 f->rgb。返回 0 成功，-1 失败（调用方退回 CPU） */
int gpu_render(Frame *f, const Camera *cam)
{
    if (!gpu_available())
        return -1;

    size_t npix = (size_t)f->w * (size_t)f->h;
    size_t need = npix * 3;
    if (need > d_rgb_cap) {
        if (d_rgb) cudaFree(d_rgb);
        if (d_ch)  cudaFree(d_ch);
        d_rgb = NULL; d_ch = NULL;
        if (cudaMalloc((void **)&d_rgb, need) != cudaSuccess ||
            cudaMalloc((void **)&d_ch, npix) != cudaSuccess) {
            gpu_fail("显存分配画面失败", cudaGetLastError());
            d_rgb_cap = 0;
            return -1;
        }
        d_rgb_cap = need;
    }

    float cy = cosf(cam->yaw),   sy = sinf(cam->yaw);
    float cp = cosf(cam->pitch), sp = sinf(cam->pitch);
    Vec3 fwd, right, up;
    rw_basis(cam, &fwd, &right, &up);
    float tanh_ = tanf(cam->fov * 0.5f);
    float vscale = (f->vscale > 0.0f) ? f->vscale : 2.0f;

    dim3 block(16, 16);
    dim3 grid((unsigned)((f->w + 15) / 16), (unsigned)((f->h + 15) / 16));

    double t0 = gpu_now();
    /* 车辆每帧都在动，单独往上拷一小段（几十个 float），不碰那 192 MB 的世界 */
    int nveh = render_vehicle_count();
    if (nveh > 0) {
        if (!d_veh) {
            if (cudaMalloc((void **)&d_veh, (size_t)MAX_VEH_BOXES * 7 * sizeof(float)) != cudaSuccess) {
                d_veh = NULL;
                nveh = 0;
            }
        }
        if (d_veh) {
            render_vehicle_boxes(g_veh_upload, nveh);
            cudaMemcpy(d_veh, g_veh_upload, (size_t)nveh * 7 * sizeof(float), cudaMemcpyHostToDevice);
        } else {
            nveh = 0;
        }
    }

    raster_kernel<<<grid, block>>>(d_rw, *cam, fwd, right, up, tanh_, vscale,
                                   f->w, f->h, d_veh, nveh, d_rgb, d_ch);
    cudaError_t e = cudaDeviceSynchronize();
    double t1 = gpu_now();
    if (e != cudaSuccess) { gpu_fail("kernel 执行失败", e); return -1; }

    if (cudaMemcpy(f->rgb, d_rgb, need, cudaMemcpyDeviceToHost) != cudaSuccess) {
        gpu_fail("拷回颜色失败", cudaGetLastError());
        return -1;
    }
    if (f->ch && cudaMemcpy(f->ch, d_ch, npix, cudaMemcpyDeviceToHost) != cudaSuccess) {
        gpu_fail("拷回字符失败", cudaGetLastError());
        return -1;
    }
    double t2 = gpu_now();
    if (getenv("GPU_DEBUG"))
        fprintf(stderr, "[gpu] kernel+sync %.3f ms, memcpy %.3f ms\n",
                (t1 - t0) * 1000.0, (t2 - t1) * 1000.0);
    return 0;
}

__global__ void raster_kernel(const RasterWorld *w, Camera cam, Vec3 fwd, Vec3 right, Vec3 up,
                              float tanh_, float vscale, int width, int height,
                              const float *veh, int nveh,
                              unsigned char *rgb, char *ch)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= width || y >= height)
        return;

    float py = (1.0f - 2.0f * ((float)y + 0.5f) / (float)height) * tanh_ * vscale;
    float px = (2.0f * ((float)x + 0.5f) / (float)width - 1.0f) * tanh_;

    Vec3 d = { fwd.x + right.x * px + up.x * py,
               fwd.y + right.y * px + up.y * py,
               fwd.z + right.z * px + up.z * py };
    float l = sqrtf(d.x * d.x + d.y * d.y + d.z * d.z);
    d.x /= l; d.y /= l; d.z /= l;

    unsigned char c[3];
    char          ch1 = ' ';
    rw_pixel(w, &cam, d, veh, nveh, &ch1, c);

    size_t p = (size_t)y * (size_t)width + (size_t)x;
    rgb[p * 3 + 0] = c[0];
    rgb[p * 3 + 1] = c[1];
    rgb[p * 3 + 2] = c[2];
    ch[p] = ch1;
}
