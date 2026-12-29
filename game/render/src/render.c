#include "render.h"
#include "world.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <pthread.h>

#include "raster.h"
#include "raster_setup.h"

static RasterWorld g_rw;
static int         g_rw_ready;
static int         g_want_backend = 0;   /* 0 自动，1 强制 CPU，2 强制显卡 */
static int         g_use_backend  = 1;   /* 实际在用：1 CPU，2 显卡 */

#ifndef HAVE_CUDA
/* 没编 CUDA 的版本（比如机器上没装 nvcc）：这三条是空实现，
 * 渲染永远走 CPU，行为和加显卡支持之前一模一样。 */
int gpu_available(void)                 { return 0; }
const char *gpu_info(void)              { return "这个版本没编 CUDA"; }
int gpu_render(Frame *f, const Camera *cam) { (void)f; (void)cam; return -1; }
#endif

/* 世界和材质表搬进 RasterWorld；显卡版也用这同一个函数，只是多一步拷到显存 */
void render_world_changed(void)
{
    g_rw_ready = 0;
    gpu_world_changed();
}

static void ensure_world(void)
{
    if (g_rw_ready)
        return;
    raster_setup_world(&g_rw, g_col_h, g_col_m, g_col_w, WX, WZ);
    g_rw_ready = 1;
}


/* ---------------- 对外接口 ---------------- */

void frame_resize(Frame *f, int w, int h)
{
    if (w < 1) w = 1;
    if (h < 1) h = 1;
    f->w = w;
    f->h = h;
    char *ch  = (char *)realloc(f->ch,  (size_t)w * h);
    unsigned char *rgb = (unsigned char *)realloc(f->rgb, (size_t)w * h * 3);
    if (!ch || !rgb) {              /* 内存不够时宁可干净退出，也不要越界写 */
        if (ch)  f->ch  = ch;
        if (rgb) f->rgb = rgb;
        fprintf(stderr, "画面缓冲区分配失败（%dx%d），退出\n", w, h);
        exit(1);
    }
    f->ch  = ch;
    f->rgb = rgb;
    if (f->vscale <= 0.0f) f->vscale = 2.0f;
    f->have_prev = 0;               /* 尺寸一变，上一帧就作废 */
}

void frame_free(Frame *f)
{
    free(f->ch);
    free(f->rgb);
    free(f->prev);
    f->ch = NULL;
    f->rgb = NULL;
    f->prev = NULL;
}

/* 一帧要用的所有数据，渲染时只读；每个线程算自己那一截行，互不重叠。 */
typedef struct {
    const Camera     *cam;
    const RasterWorld *rw;
    Frame            *f;
    Vec3          fwd, right, up;
    float         tanh;
    float         vscale;
    int           nchunk;
} RenderJob;

/* 地面车辆：每辆 7 个数（x0,x1,y0,y1,z0,z1,材质码），只保留离相机最近的
 * 一小撮，射线里逐个求交。数量压得低，是因为这是每个像素都要跑一遍的循环。 */
#define MAX_VEH 16

static float g_veh[MAX_VEH * 7];
static int   g_nveh;

int render_vehicle_count(void) { return g_nveh; }

int render_vehicle_boxes(float *out, int maxn)
{
    int n = (maxn < g_nveh) ? maxn : g_nveh;
    for (int i = 0; i < n * 7; i++)
        out[i] = g_veh[i];
    return n;
}

void render_set_vehicles(const float *boxes, int n)
{
    if (n > MAX_VEH) n = MAX_VEH;
    if (n < 0) n = 0;
    for (int i = 0; i < n * 7; i++)
        g_veh[i] = boxes[i];
    g_nveh = n;
}

static void render_rows(const RenderJob *job, int y0, int y1)
{
    const Frame *f = job->f;

    for (int y = y0; y < y1; y++) {
        float py = (1.0f - 2.0f * ((float)y + 0.5f) / (float)f->h) * job->tanh * job->vscale;
        for (int x = 0; x < f->w; x++) {
            float px = (2.0f * ((float)x + 0.5f) / (float)f->w - 1.0f) * job->tanh;

            Vec3 d = { job->fwd.x + job->right.x * px + job->up.x * py,
                       job->fwd.y + job->right.y * px + job->up.y * py,
                       job->fwd.z + job->right.z * px + job->up.z * py };
            float l = sqrtf(d.x * d.x + d.y * d.y + d.z * d.z);
            d.x /= l; d.y /= l; d.z /= l;

            int i = y * f->w + x;
            rw_pixel(job->rw, job->cam, d, g_veh, g_nveh, &f->ch[i], &f->rgb[i * 3]);
        }
    }
}

/* ---- 通用小工场：一帧切成几段，交给固定几个线程并行跑 ----
 * 每段只写自己那几行像素（或自己那几行字节），互不重叠，所以不需要锁来
 * 保护数据；锁只用来协调「这一帧干完了没」。线程只起一次，之后每帧唤醒一轮。 */
#define MAX_THREADS 32

typedef void (*JobFn)(int idx, void *arg);

static struct {
    pthread_mutex_t lock;
    pthread_cond_t  wake, done;
    pthread_t       tid[MAX_THREADS];
    int             nthread;
    int             started;
    int             quit;
    int             gen;        /* 每来一帧加一，线程靠它认出「有新活」 */
    int             finished;
    int             nchunk;
    JobFn           fn;
    void           *arg;
} g_pool = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .wake = PTHREAD_COND_INITIALIZER,
    .done = PTHREAD_COND_INITIALIZER,
};

static int g_force_threads;     /* >0 表示 --threads 指定的线程数，用来对比性能 */

static int cpu_count(void)
{
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    if (n < 1) n = 1;
    if (n > MAX_THREADS) n = MAX_THREADS;
    return (int)n;
}

static int thread_count(void)
{
    if (g_force_threads > 0)
        return (g_force_threads > MAX_THREADS) ? MAX_THREADS : g_force_threads;
    return cpu_count();
}

static void *pool_worker(void *arg)
{
    int i    = (int)(intptr_t)arg;
    int seen = 0;

    pthread_mutex_lock(&g_pool.lock);
    for (;;) {
        while (!g_pool.quit && g_pool.gen == seen)
            pthread_cond_wait(&g_pool.wake, &g_pool.lock);
        if (g_pool.quit) break;

        seen     = g_pool.gen;
        JobFn fn = g_pool.fn;
        void *a  = g_pool.arg;
        int   nc = g_pool.nchunk;
        int   me = i;
        pthread_mutex_unlock(&g_pool.lock);

        if (me < nc)
            fn(me, a);

        pthread_mutex_lock(&g_pool.lock);
        if (++g_pool.finished == g_pool.nthread)
            pthread_cond_signal(&g_pool.done);
    }
    pthread_mutex_unlock(&g_pool.lock);
    return NULL;
}

void render_set_threads(int n)
{
    g_force_threads = n;
}

/* 第一次要用时把线程拉起来。只有一个调用者，不用加锁。 */
static void pool_start(void)
{
    int n = thread_count();
    if (n > MAX_THREADS) n = MAX_THREADS;
    if (n < 1) n = 1;
    g_pool.nthread = n;
    for (int i = 0; i < n; i++) {
        if (pthread_create(&g_pool.tid[i], NULL, pool_worker, (void *)(intptr_t)i) != 0) {
            g_pool.nthread = (i > 0) ? i : 1;   /* 起不来就少用几个 */
            break;
        }
    }
    g_pool.started = 1;
}

/* 把活切成 nchunk 份并行跑。nchunk 由调用者按线程数算好并写进 arg。 */
static void pool_run(JobFn fn, void *arg, int nchunk)
{
    if (nchunk < 1) nchunk = 1;
    if (!g_pool.started)
        pool_start();

    if (g_pool.nthread <= 1 || nchunk == 1) {
        for (int i = 0; i < nchunk; i++)
            fn(i, arg);
        return;
    }

    pthread_mutex_lock(&g_pool.lock);
    g_pool.fn       = fn;
    g_pool.arg      = arg;
    g_pool.nchunk   = nchunk;
    g_pool.finished = 0;
    g_pool.gen++;
    pthread_cond_broadcast(&g_pool.wake);
    while (g_pool.finished < g_pool.nthread)
        pthread_cond_wait(&g_pool.done, &g_pool.lock);
    pthread_mutex_unlock(&g_pool.lock);
}

/* ---- 光栅化：按行切 ---- */
static void render_chunk(int idx, void *arg)
{
    const RenderJob *j = (const RenderJob *)arg;
    int y0 = j->f->h * idx / j->nchunk;
    int y1 = j->f->h * (idx + 1) / j->nchunk;
    render_rows(j, y0, y1);
}

void render_set_backend(int b)
{
    g_want_backend = b;
}

int render_backend(void)
{
    return g_use_backend;
}

void render_frame(Frame *f, const Camera *cam)
{
    ensure_world();

    if (g_want_backend != 1 && gpu_available() && gpu_render(f, cam) == 0) {
        g_use_backend = 2;
        return;
    }
    g_use_backend = 1;

    RenderJob job;
    job.cam     = cam;
    job.rw      = &g_rw;
    job.f       = f;
    rw_basis(cam, &job.fwd, &job.right, &job.up);
    job.tanh    = tanf(cam->fov * 0.5f);
    /* 终端字符是竖长的约 2:1，竖直方向要撑开才不变形；方块模式下像素是方的 */
    job.vscale  = (f->vscale > 0.0f) ? f->vscale : 2.0f;

    int nchunk = thread_count();
    if (nchunk > f->h) nchunk = f->h;
    if (nchunk < 1) nchunk = 1;
    job.nchunk = nchunk;

    pool_run(render_chunk, &job, nchunk);
}

static int to256(int r, int g, int b)
{
    int rr = (r * 5 + 127) / 255;
    int gg = (g * 5 + 127) / 255;
    int bb = (b * 5 + 127) / 255;
    return 16 + 36 * rr + 6 * gg + bb;
}


/* 往缓冲区里追加格式化文本：满了就丢掉，绝不越过 cap。
 * snprintf 返回的是「本来要写多长」，直接拿它累加会把 n 顶出缓冲区。 */
static size_t emit(char *buf, size_t n, size_t cap, const char *fmt, ...)
{
    if (n + 1 >= cap)
        return n;
    va_list ap;
    va_start(ap, fmt);
    int k = vsnprintf(buf + n, cap - n, fmt, ap);
    va_end(ap);
    if (k < 0)
        return n;
    if ((size_t)k >= cap - n)
        return cap - 1;
    return n + (size_t)k;
}


/* 把整块数据写完。write() 允许只写一部分（被信号打断、或者终端太慢），
 * 不循环写的话剩下的字节就丢了，而画面上那些格子会被当成「已经画过」，
 * 于是那一片永远停在旧画面，非要整屏重画才能恢复。 */
static void write_all(const char *buf, size_t n)
{
    size_t off = 0;
    while (off < n) {
        ssize_t k = write(STDOUT_FILENO, buf + off, n - off);
        if (k > 0) { off += (size_t)k; continue; }
        if (k < 0 && errno == EINTR) continue;
        break;
    }
}

void frame_ansi(const Frame *f, int truecolor)
{
    size_t cap = (size_t)f->w * (size_t)f->h * 24 + (size_t)f->h * 24 + 64;
    char  *buf = (char *)malloc(cap);
    if (!buf) return;
    size_t n = 0;
    int lc[3] = { -1, -1, -1 };

    for (int y = 0; y < f->h; y++) {
        n = emit(buf, n, cap, "\033[%d;1H", y + 1);
        for (int x = 0; x < f->w; x++) {
            int i = y * f->w + x;
            int c[3] = { f->rgb[(size_t)i * 3], f->rgb[(size_t)i * 3 + 1], f->rgb[(size_t)i * 3 + 2] };
            if (lc[0] != c[0] || lc[1] != c[1] || lc[2] != c[2]) {
                if (truecolor)
                    n = emit(buf, n, cap, "\033[38;2;%d;%d;%dm", c[0], c[1], c[2]);
                else
                    n = emit(buf, n, cap, "\033[38;5;%dm", to256(c[0], c[1], c[2]));
                lc[0] = c[0]; lc[1] = c[1]; lc[2] = c[2];
            }
            if (n + 1 < cap) buf[n++] = f->ch[i];
        }
    }
    n = emit(buf, n, cap, "\033[0m");
    write_all(buf, n);
    free(buf);
}

static const char QUAD_GLYPH[16][4] = {
    " ",     "\u2598", "\u259d", "\u2580",
    "\u2596", "\u258c", "\u259e", "\u259b",
    "\u2597", "\u259a", "\u2590", "\u259c",
    "\u2584", "\u2599", "\u259f", "\u2588",
};

/* 4 个亚像素 -> 最像的「前景色+背景色+一个方块字符」。
 * 掩码 1=左上 2=右上 4=左下 8=右下；前景背景对调的两半误差一样，
 * 所以只枚举带左上角的 8 种。返回掩码。 */
static int fit_cell(const unsigned char c[4][3], unsigned char fg[3], unsigned char bg[3])
{
    /* 4 个亚像素完全一样时整格一个颜色，用 █ 最省字节（不用发背景色）。
     * 注意别把这个情况塞进下面的枚举：m = 15 对应「全在前景组」，
     * 那样 nb 恒为 0，会在第一轮就以 err = 0 胜出，整屏退化成
     * 「一格一个平均色」的模糊画面。 */
    int same = 1;
    for (int i = 1; i < 4 && same; i++)
        for (int k = 0; k < 3; k++)
            if (c[i][k] != c[0][k]) { same = 0; break; }
    if (same) {
        fg[0] = c[0][0]; fg[1] = c[0][1]; fg[2] = c[0][2];
        bg[0] = bg[1] = bg[2] = 0;
        return 15;
    }

    long best = -1;
    int  bm   = 13;

    for (int m = 13; m >= 1; m -= 2) {
        long sum[3] = { 0, 0, 0 }, tot[3] = { 0, 0, 0 };
        int nf = 0, nb = 0;
        for (int i = 0; i < 4; i++) {
            for (int k = 0; k < 3; k++) tot[k] += c[i][k];
            if (m & (1 << i)) { nf++; for (int k = 0; k < 3; k++) sum[k] += c[i][k]; }
        }
        nb = 4 - nf;

        long err = 0;
        for (int k = 0; k < 3; k++) {
            long sf = sum[k], sb = tot[k] - sum[k];
            for (int i = 0; i < 4; i++) {
                long d = (m & (1 << i)) ? ((long)c[i][k] * nf - sf) : ((long)c[i][k] * nb - sb);
                err += d * d;
            }
        }
        if (best < 0 || err < best) { best = err; bm = m; }
    }

    int nf = 0, nb = 0;
    long sf[3] = { 0, 0, 0 }, sb[3] = { 0, 0, 0 };
    for (int i = 0; i < 4; i++) {
        if (bm & (1 << i)) { nf++; for (int k = 0; k < 3; k++) sf[k] += c[i][k]; }
        else               { nb++; for (int k = 0; k < 3; k++) sb[k] += c[i][k]; }
    }
    for (int k = 0; k < 3; k++) {
        fg[k] = (unsigned char)(nf ? (sf[k] + nf / 2) / nf : 0);
        bg[k] = (unsigned char)(nb ? (sb[k] + nb / 2) / nb : 0);
    }
    return bm;
}

/* 往缓冲区里直接写字和十进制数，比 vsnprintf 快一个数量级。 */
static inline char *put_str(char *p, const char *s)
{
    while (*s) *p++ = *s++;
    return p;
}

static inline char *put_u(char *p, unsigned v)
{
    char t[12];
    int  k = 0;
    do { t[k++] = (char)('0' + (int)(v % 10u)); v /= 10u; } while (v);
    while (k) *p++ = t[--k];
    return p;
}

/* 把一行终端格子编码成字节。返回长度，0 表示这一行一个格子都没变。
 * 每行自己从「颜色未知」开始，所以输出跟切成几段、几个线程都无关。 */
static size_t encode_row(Frame *f, int r, int cols, int quad, int truecolor, int have_prev,
                         char *out, size_t cap)
{
    char *p    = out;
    char *pend = out + cap;
    int   lf[3] = { -1, -1, -1 };   /* 上一次发出的前景色（5 位） */
    int   lb[3] = { -1, -1, -1 };   /* 上一次发出的背景色（5 位） */
    int   lastx = -1;

    p = put_str(p, "\033[");
    p = put_u(p, (unsigned)(r + 1));
    p = put_str(p, ";1H");

    for (int x = 0; x < cols; x++) {
        if (pend - p < 56) break;          /* 保险：理论上到不了这 */

        int px = quad ? x * 2 : x;
        const unsigned char *t = &f->rgb[((size_t)(r * 2)     * (size_t)f->w + (size_t)px) * 3];
        const unsigned char *b = &f->rgb[((size_t)(r * 2 + 1) * (size_t)f->w + (size_t)px) * 3];

        /* 4 个亚像素：左上、右上、左下、右下。半块模式下左右是同一个像素。 */
        unsigned char q[4][3];
        const unsigned char *src[4] = { t, quad ? t + 3 : t, b, quad ? b + 3 : b };
        for (int i = 0; i < 4; i++)
            for (int k = 0; k < 3; k++) q[i][k] = src[i][k] >> 3;

        unsigned char fg[3], bg[3];
        int           m = fit_cell(q, fg, bg);

        unsigned char *pc = &f->prev[((size_t)r * (size_t)cols + (size_t)x) * 8];
        unsigned char  rec[8] = { (unsigned char)m, fg[0], fg[1], fg[2], bg[0], bg[1], bg[2], 0 };
        if (have_prev && !memcmp(pc, rec, 7))
            continue;
        memcpy(pc, rec, 8);

        /* 把光标挪到这一格。这一行第一个要改的格子不在最左边时，
         * 得用绝对列定位，否则字会画到第 1 列、整行往左错位。 */
        if (lastx < 0) {
            if (x > 0) {
                p = put_str(p, "\033[");
                p = put_u(p, (unsigned)(x + 1));
                p = put_str(p, "G");
            }
        } else if (x > lastx + 1) {
            p = put_str(p, "\033[");
            p = put_u(p, (unsigned)(x - lastx - 1));
            p = put_str(p, "C");
        }

        int fr[3] = { fg[0] * 8 + 4, fg[1] * 8 + 4, fg[2] * 8 + 4 };
        if (m != 0 && (lf[0] != fr[0] || lf[1] != fr[1] || lf[2] != fr[2])) {
            if (truecolor) {
                p = put_str(p, "\033[38;2;");
                p = put_u(p, (unsigned)fr[0]); p = put_str(p, ";");
                p = put_u(p, (unsigned)fr[1]); p = put_str(p, ";");
                p = put_u(p, (unsigned)fr[2]); p = put_str(p, "m");
            } else {
                p = put_str(p, "\033[38;5;");
                p = put_u(p, (unsigned)to256(fr[0], fr[1], fr[2]));
                p = put_str(p, "m");
            }
            lf[0] = fr[0]; lf[1] = fr[1]; lf[2] = fr[2];
        }
        if (m != 15) {
            int br[3] = { bg[0] * 8 + 4, bg[1] * 8 + 4, bg[2] * 8 + 4 };
            if (lb[0] != br[0] || lb[1] != br[1] || lb[2] != br[2]) {
                if (truecolor) {
                    p = put_str(p, "\033[48;2;");
                    p = put_u(p, (unsigned)br[0]); p = put_str(p, ";");
                    p = put_u(p, (unsigned)br[1]); p = put_str(p, ";");
                    p = put_u(p, (unsigned)br[2]); p = put_str(p, "m");
                } else {
                    p = put_str(p, "\033[48;5;");
                    p = put_u(p, (unsigned)to256(br[0], br[1], br[2]));
                    p = put_str(p, "m");
                }
                lb[0] = br[0]; lb[1] = br[1]; lb[2] = br[2];
            }
        }
        int glen = (m == 0) ? 1 : 3;
        memcpy(p, QUAD_GLYPH[m], (size_t)glen);
        p += glen;
        lastx = x;
    }

    if (lastx < 0)                  /* 这一行一个格子都没变，前缀也别写了 */
        return 0;
    return (size_t)(p - out);
}

/* ---- 方块编码：也按行切，每行写进自己那段临时缓冲，最后拼起来一次写出去 ---- */
static char   *g_rbuf;
static size_t  g_rbuf_sz;
static char   *g_obuf;
static size_t  g_obuf_sz;
static size_t *g_rlen;
static size_t  g_rlen_n;

typedef struct {
    Frame *f;
    int    truecolor, quad, cols, rows, nchunk, have_prev;
    size_t stride;
    char  *rbuf;
    size_t *rlen;
} BlockJob;

static void encode_chunk(int idx, void *arg)
{
    BlockJob *j = (BlockJob *)arg;
    int r0 = j->rows * idx / j->nchunk;
    int r1 = j->rows * (idx + 1) / j->nchunk;
    for (int r = r0; r < r1; r++)
        j->rlen[r] = encode_row(j->f, r, j->cols, j->quad, j->truecolor, j->have_prev,
                               j->rbuf + (size_t)r * j->stride, j->stride);
}

void frame_blocks(Frame *f, int truecolor, int quad)
{
    int cols = quad ? f->w / 2 : f->w;
    int rows = f->h / 2;
    if (cols < 1 || rows < 1) return;

    size_t cells = (size_t)cols * (size_t)rows;

    /* 每隔一阵子整屏重画一次。万一终端那边因为什么原因跟我们记的不一致
     * （被别的程序写过、滚过屏、掉过字节），最多几秒就自己恢复。 */
    if (++f->since_full > 240) {
        f->since_full = 0;
        f->have_prev = 0;
    }

    if (!f->prev || f->prevw != cols || f->prevrows != rows) {
        free(f->prev);
        f->prev = (unsigned char *)calloc(cells * 8 + 1, 1);
        f->prevw = cols;
        f->prevrows = rows;
        f->have_prev = 0;
    }
    if (!f->prev) return;

    size_t stride = (size_t)cols * 56 + 16;
    size_t need   = (size_t)rows * stride;

    if (g_rbuf_sz < need) {
        free(g_rbuf);
        g_rbuf = (char *)malloc(need);
        g_rbuf_sz = g_rbuf ? need : 0;
    }
    if (g_obuf_sz < need) {
        free(g_obuf);
        g_obuf = (char *)malloc(need);
        g_obuf_sz = g_obuf ? need : 0;
    }
    if (g_rlen_n < (size_t)rows) {
        free(g_rlen);
        g_rlen = (size_t *)malloc((size_t)rows * sizeof(size_t));
        g_rlen_n = g_rlen ? (size_t)rows : 0;
    }
    if (!g_rbuf || !g_obuf || !g_rlen) return;

    int nchunk = thread_count();
    if (nchunk > rows) nchunk = rows;
    if (nchunk < 1) nchunk = 1;

    BlockJob jb;
    jb.f         = f;
    jb.truecolor = truecolor;
    jb.quad      = quad;
    jb.cols      = cols;
    jb.rows      = rows;
    jb.nchunk    = nchunk;
    jb.have_prev = f->have_prev;
    jb.stride    = stride;
    jb.rbuf      = g_rbuf;
    jb.rlen      = g_rlen;

    pool_run(encode_chunk, &jb, nchunk);

    size_t n = 0;
    for (int r = 0; r < rows; r++) {
        size_t k = g_rlen[r];
        if (!k) continue;
        memcpy(g_obuf + n, g_rbuf + (size_t)r * stride, k);
        n += k;
    }
    memcpy(g_obuf + n, "\033[0m", 4);
    n += 4;

    f->have_prev = 1;
    write_all(g_obuf, n);
}

/* 纯文本输出：一个终端行一个换行，调试和 --dump 用 */
void frame_ascii(const Frame *f)
{
    for (int y = 0; y < f->h; y++) {
        fwrite(&f->ch[(size_t)y * (size_t)f->w], 1, (size_t)f->w, stdout);
        fputc('\n', stdout);
    }
    fflush(stdout);
}

/* PPM 的像素是方的：字符模式的像素 8x16 要竖向复制两次；
 * 象限块的亚像素是 4x8，横向不动、竖向复制两次。 */
int frame_ppm(const Frame *f, const char *path)
{
    FILE *fp = fopen(path, "wb");
    if (!fp)
        return -1;

    /* 出图的像素必须是正方形：f->vscale 就是这幅帧的真实「高/宽」，
     * 所以先定横向放大两倍，再按 vscale 定纵向高度，最后按最近邻取样。
     * 这样字符/半块/象限块三种模式出来的比例都对。 */
    const int outw = f->w * 2;
    int outh = (int)((float)outw * f->vscale + 0.5f);
    if (outh < 1) outh = 1;

    fprintf(fp, "P6\n%d %d\n255\n", outw, outh);

    int ok = 1;
    for (int j = 0; j < outh && ok; j++) {
        int y = (int)((long)j * f->h / outh);
        if (y >= f->h) y = f->h - 1;
        const unsigned char *row = &f->rgb[(size_t)y * (size_t)f->w * 3];
        for (int i = 0; i < outw; i++) {
            int x = (int)((long)i * f->w / outw);
            if (x >= f->w) x = f->w - 1;
            if (fwrite(row + (size_t)x * 3, 1, 3, fp) != 3) { ok = 0; break; }
        }
    }
    fclose(fp);
    return ok ? 0 : -1;
}
