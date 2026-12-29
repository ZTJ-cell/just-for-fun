#include <execinfo.h>
#include <fcntl.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "engine.h"
#include "hud.h"
#include "render.h"
#include "sim.h"
#include "term.h"
#include "world.h"

#define PI 3.14159265358979f

/* 返回 double：秒数从开机算起已经上万，用 float 存的话精度只剩几毫秒，
 * 两帧相减就会把 dt 算成 8 ms 一跳。 */
static double now_sec(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

/* ---------------- 崩溃兜底 ---------------- */

/* 崩溃现场：信号处理里没法读主循环的局部变量，所以每帧把关键状态抄一份到全局，
 * 真崩了就能从日志里看出「崩在哪一帧、多大画面、哪个后端、飞机在哪」。 */
static struct {
    long  frame;
    int   w, h;
    int   backend;
    int   mode;         /* 0 字符 1 半块 2 象限块 */
    float px, py, pz;   /* 飞机位置（自由相机模式下是相机位置） */
    float speed, alt;
    int   last_key;
} g_diag;

/* 出错时最要紧的是别把用户的终端留在备用屏 + raw 模式里：
 * 看上去像「整个终端崩了」，其实只是没还原。顺手把栈打到日志里。 */
static void crash_report(int sig)
{
    static volatile sig_atomic_t in_handler = 0;
    if (in_handler)
        _exit(128 + sig);
    in_handler = 1;

    term_emergency_restore();

    int fd = open("/tmp/game_crash.log", O_WRONLY | O_CREAT | O_APPEND, 0644);
    if (fd >= 0) {
        char  head[192];
        int   n = snprintf(head, sizeof(head),
                           "\n==== 信号 %d 时间 %ld ====\n", sig, (long)time(NULL));
        if (n > 0 && write(fd, head, (size_t)n) < 0) { /* 日志写不进去就算了 */ }
        const char *hint = "(+0x... 是相对 game 的偏移，查源码行：addr2line -e game -f -C -i 0x27cf)\n";
        if (write(fd, hint, strlen(hint)) < 0) { /* 同上 */ }
        dprintf(fd,
                "帧 %ld  画面 %dx%d  后端 %s  模式 %d\n"
                "位置 %.1f, %.1f, %.1f  空速 %.1f  高度 %.1f  上一个键 %d\n",
                g_diag.frame, g_diag.w, g_diag.h,
                (g_diag.backend == 2) ? "显卡" : "CPU",
                g_diag.mode,
                (double)g_diag.px, (double)g_diag.py, (double)g_diag.pz,
                (double)g_diag.speed, (double)g_diag.alt, g_diag.last_key);

        void *bt[64];
        int   m = backtrace(bt, 64);
        backtrace_symbols_fd(bt, m, fd);
        close(fd);
    }

    const char *msg = "\r\n[game] 程序异常退出，终端状态已恢复；"
                      "崩溃信息在 /tmp/game_crash.log\r\n";
    if (write(STDERR_FILENO, msg, strlen(msg)) < 0) { /* 同上 */ }
    _exit(128 + sig);
}

static void quiet_exit(int sig)
{
    term_emergency_restore();
    _exit(sig == SIGINT ? 0 : 0);
}

static void install_handlers(void)
{
    static const int fatal[] = { SIGSEGV, SIGBUS, SIGFPE, SIGILL, SIGABRT };
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = SA_RESETHAND;
    sa.sa_handler = crash_report;
    for (size_t i = 0; i < sizeof(fatal) / sizeof(fatal[0]); i++)
        sigaction(fatal[i], &sa, NULL);

    struct sigaction qa;
    memset(&qa, 0, sizeof(qa));
    sigemptyset(&qa.sa_mask);
    qa.sa_handler = quiet_exit;
    sigaction(SIGTERM, &qa, NULL);
    sigaction(SIGHUP, &qa, NULL);
    sigaction(SIGINT, &qa, NULL);
}

/* ---------------- 自由飞行相机（--free） ---------------- */

static int is_move_key(int k)
{
    return k == 'w' || k == 's' || k == 'a' || k == 'd'
        || k == 'j' || k == 'l' || k == 'i' || k == 'k'
        || k == ' ' || k == 'c'
        || k == KEY_UP || k == KEY_DOWN || k == KEY_LEFT || k == KEY_RIGHT;
}

/* 碰撞：只有目标格子不实心才允许移动 */
static void try_move(Camera *cam, float dx, float dy, float dz)
{
    float nx = cam->pos.x + dx;
    float ny = cam->pos.y + dy;
    float nz = cam->pos.z + dz;

    if (!world_solid((int)floorf(nx), (int)floorf(cam->pos.y), (int)floorf(cam->pos.z)))
        cam->pos.x = nx;
    if (!world_solid((int)floorf(cam->pos.x), (int)floorf(ny), (int)floorf(cam->pos.z)))
        cam->pos.y = ny;
    if (!world_solid((int)floorf(cam->pos.x), (int)floorf(cam->pos.y), (int)floorf(nz)))
        cam->pos.z = nz;
}

/* 建帧：每格多少像素、竖直视场比例。
 * vscale 必须等于「帧的像素高 / 帧的像素宽」，否则画面横竖比例会失衡，
 * 所以这里用终端真实字符尺寸（term_aspect）乘上行列比例算出来。 */
static void frame_for(Frame *f, int w, int hcells, int mode)
{
    int quad = (mode == 2);
    frame_resize(f, quad ? w * 2 : w, (mode == 0) ? hcells : hcells * 2);
    f->vscale = term_aspect() * (float)hcells / (float)(hcells + 1);   /* 下面还有一行状态栏 */
    f->quad   = quad;
}

/* 终端没有「松开按键」事件，所以按下的键记一个过期时间，期间就算一直按着。
 * 用 double 存：开机秒数上万以后 float 精度只剩几十毫秒，会让按住提前失效。 */
static double g_held[128];

static void hold_key(int k, double until)
{
    if (k > 0 && k < 128 && until > g_held[k])
        g_held[k] = until;
}

static int is_held(int k, double t)
{
    return (k > 0 && k < 128) ? (g_held[k] > t) : 0;
}

/* 自由相机（--free）的移动/转向 */
static void apply_key(Camera *cam, int k, float dt)
{
    const float step = 42.0f * dt;
    const float turn = 1.9f * dt;
    float cy = cosf(cam->yaw), sy = sinf(cam->yaw);
    float cp = cosf(cam->pitch), sp = sinf(cam->pitch);

    switch (k) {
    case 'w': case KEY_UP:
        try_move(cam, cp * sy * step, sp * step, cp * cy * step);
        break;
    case 's': case KEY_DOWN:
        try_move(cam, -cp * sy * step, -sp * step, -cp * cy * step);
        break;
    case 'a': case KEY_LEFT:
        try_move(cam, cy * step, 0.0f, -sy * step);
        break;
    case 'd': case KEY_RIGHT:
        try_move(cam, -cy * step, 0.0f, sy * step);
        break;
    case ' ':
        try_move(cam, 0.0f, step, 0.0f);
        break;
    case 'c':
        try_move(cam, 0.0f, -step, 0.0f);
        break;
    case 'i': cam->pitch += turn; break;
    case 'k': cam->pitch -= turn; break;
    case 'j': cam->yaw   -= turn; break;
    case 'l': cam->yaw   += turn; break;
    }
    if (cam->pitch >  1.5f) cam->pitch =  1.5f;
    if (cam->pitch < -1.5f) cam->pitch = -1.5f;
}

int engine_main(int argc, char **argv)
{
    int dump = 0, seed = 1, force_256 = 0, force_true = 0, bench = 0;
    float warm = 1.0f;
    int mode   = 1;                 /* 0=字符 1=半块（默认） 2=象限块 */
    int threads = 0;                /* 0 = 按核数自动 */
    int backend = 0;                /* 0 = 自动，1 = CPU，2 = 显卡 */
    int free_cam = 0;               /* 1 = 老的自由相机 */
    int terrain  = 0;               /* 1 = 老的噪声地形地图 */
    int target_fps = 120;           /* 帧率上限 */
    const char *ppm = NULL;
    const char *camarg = NULL;

    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--seed") && i + 1 < argc)      seed = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--quad"))                 mode = 2;
        else if (!strcmp(argv[i], "--blocks"))               mode = 1;
        else if (!strcmp(argv[i], "--chars"))                mode = 0;
        else if (!strcmp(argv[i], "--free"))                 free_cam = 1;
        else if (!strcmp(argv[i], "--terrain"))              terrain = 1;
        else if (!strcmp(argv[i], "--city"))                 terrain = 0;
        else if (!strcmp(argv[i], "--fps") && i + 1 < argc)  target_fps = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--gpu"))                  backend = 2;
        else if (!strcmp(argv[i], "--cpu"))                  backend = 1;
        else if (!strcmp(argv[i], "--threads") && i + 1 < argc) threads = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--bench") && i + 1 < argc) bench = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--ppm") && i + 1 < argc)   ppm = argv[++i];
        else if (!strcmp(argv[i], "--dump"))                 dump = 1;
        else if (!strcmp(argv[i], "--cam") && i + 1 < argc)   camarg = argv[++i];
        else if (!strcmp(argv[i], "--warm") && i + 1 < argc)  warm = (float)atof(argv[++i]);
        else if (!strcmp(argv[i], "--256"))                   force_256 = 1;
        else if (!strcmp(argv[i], "--true"))                  force_true = 1;
        else if (!strcmp(argv[i], "--help") || !strcmp(argv[i], "-h")) {
            printf("用法: game [--seed N] [--city|--terrain] [--free] [--quad|--blocks|--chars]\n"
                   "            [--gpu|--cpu] [--threads N] [--bench 帧数] [--ppm 文件名] [--dump]\n"
                   "            [--fps N] [--warm 秒] [--cam x,y,z,yaw,pitch]\n"
                   "  W/S 升降舵（拉/推） A/D 副翼（左右滚） Q/E 方向舵\n"
                   "  Z/X 油门  空格或B 刹车  G 上下车  1/2 车种\n"
                   "  R 换地图  P 暂停  F 强制重画  Esc 退出\n"
                   "  --free       不玩模拟飞行，用老的自由相机（调试/看地图用）\n"
                   "  --city       城市地图（默认）\n"
                   "  --terrain    老的噪声地形地图\n"
                   "  --quad       象限块渲染（每个字符格 2x2 个亚像素）\n"
                   "  --blocks     半块渲染（默认，每个字符格 1x2 个方像素）\n"
                   "  --chars      字符梯度渲染（ASCII 风格，老终端用）\n"
                   "  --gpu/--cpu  强制用显卡 / CPU 算射线（默认自动）\n"
                   "  --threads N  CPU 渲染线程数\n"
                   "  --seed N     换地图种子\n"
                   "  --fps N      帧率上限（默认 120，跟不上的话调低）\n"
                   "  --warm N     出图前先自动飞 N 秒（配合 --ppm/--dump）\n"
                   "  --cam x,y,z,yaw,pitch  指定机位（只对 --free 有效）\n"
                   "  --256        强制 256 色（终端不支持真彩时用）\n"
                   "  --true       强制 24 位真彩\n"
                   "  --bench N    只渲染不显示，报告帧率\n"
                   "  --ppm 文件   渲染一帧写成 PPM 图片\n"
                   "  --dump       用字符画把一帧打到标准输出\n");
            return 0;
        } else {
            fprintf(stderr, "未知参数 %s（用 --help 看用法）\n", argv[i]);
            return 1;
        }
    }

    if (threads > 0) render_set_threads(threads);
    render_set_backend(backend);

    world_mats_init();
    if (terrain) world_generate_terrain((unsigned int)seed);
    else         world_generate_city((unsigned int)seed);
    render_world_changed();

    install_handlers();

    Sim sim;
    memset(&sim, 0, sizeof(sim));

    Camera cam;
    memset(&cam, 0, sizeof(cam));

    if (!free_cam) {
        sim_init(&sim, (unsigned int)seed);
        sim_camera(&sim, &cam);
    } else {
        cam.pos.x = (float)WX * 0.5f;
        cam.pos.z = (float)WZ * 0.125f;
        cam.pos.y = 70.0f;
        cam.yaw   = 84.0f * PI / 180.0f;
        cam.pitch = -12.0f * PI / 180.0f;
        cam.roll  = 0.0f;
        cam.fov   = 95.0f * PI / 180.0f;
        cam.maxdist = 1400.0f;
    }

    if (camarg) {
        float cx, cy, cz, cyaw, cpit;
        if (sscanf(camarg, "%f,%f,%f,%f,%f", &cx, &cy, &cz, &cyaw, &cpit) == 5) {
            cam.pos.x = cx; cam.pos.y = cy; cam.pos.z = cz;
            cam.yaw = cyaw * PI / 180.0f;
            cam.pitch = cpit * PI / 180.0f;
            cam.roll = 0.0f;
            free_cam = 1;
        } else {
            fprintf(stderr, "--cam 格式: x,y,z,yaw角度,pitch角度\n");
            return 1;
        }
    }

/* ---- 基准测试：只渲染不显示 ---- */
    if (bench > 0) {
        Frame f;
        memset(&f, 0, sizeof(f));
        int w = 120, h = 40;
        const char *cs = getenv("COLUMNS");
        const char *ls = getenv("LINES");
        if (cs) w = atoi(cs);
        if (ls) h = atoi(ls);
        if (w < 20) w = 120;
        if (h < 10) h = 40;
        frame_for(&f, w, h - 1, mode);

        SimControl nop = { 0, 0, 0, 0, 0 };
        nop.throttle = 1.0f;            /* 基准测试时让飞机在跑道上滑跑 */
        double t0 = now_sec(), trender = 0.0;
        for (int i = 0; i < bench; i++) {
            if (!free_cam) {
                sim_update(&sim, &nop, 1.0f / 40.0f);
                sim_camera(&sim, &cam);
            } else {
                cam.yaw += 0.01f;
            }
            double a = now_sec();
            render_frame(&f, &cam);
            if (!free_cam)
                hud_draw(&f, &sim, NULL);
            trender += now_sec() - a;
            if (mode) frame_blocks(&f, 1, mode == 2);
            else      frame_ansi(&f, 1);
        }
        double dt    = now_sec() - t0;
        float  per   = (float)(dt * 1000.0 / (double)bench);
        float  per_r = (float)(trender * 1000.0 / (double)bench);
        fprintf(stderr, "%dx%d, %d 帧, 共 %.3f 秒, %.1f fps, 单帧 %.2f ms（射线 %.2f + 编码输出 %.2f）\n",
                f.w, f.h, bench, dt, (float)bench / dt, per, per_r, per - per_r);
        frame_free(&f);
        return 0;
    }

    /* ---- 非交互模式：出图检查 ---- */
    if (dump || ppm) {
        Frame f;
        memset(&f, 0, sizeof(f));
        if (ppm) {
            int pw = 320, ph = 120;
            const char *cs = getenv("COLUMNS"), *ls = getenv("LINES");
            if (cs && ls) { pw = atoi(cs); ph = atoi(ls) - 1; }
            if (pw < 20) pw = 320;
            if (ph < 10) ph = 120;
            frame_for(&f, pw, ph, mode);
        } else {
            frame_resize(&f, 120, 40);
            f.vscale = 2.0f * 40.0f / 120.0f;   /* 字格 1:2，竖直角要开够 */
        }
        if (!free_cam) {
            /* 让飞机先飞一秒，画面里才有弹道和目标框 */
            /* 简单自驾：推满油门，速度够了拉杆，然后保持小的抬杆量巡航 */
            float step = 1.0f / 60.0f;
            int   n    = (int)(warm / step);
            if (n < 12) n = 12;
            for (int i = 0; i < n; i++) {
                SimControl ac = { 0, 0, 0, 1.0f, 0 };
                if (sim_speed(&sim) > 46.0f && sim_vspeed(&sim) < 8.0f)
                    ac.elevator = 0.55f;
                else if (sim_vspeed(&sim) > 14.0f)
                    ac.elevator = -0.25f;
                sim_update(&sim, &ac, step);
            }
            sim_camera(&sim, &cam);
        }
        {
            float boxes[16 * 7];
            int n = sim_vehicles_near(&sim, cam.pos, boxes, 16);
            render_set_vehicles(boxes, n);
        }
        render_frame(&f, &cam);
        if (!free_cam)
            hud_draw(&f, &sim, NULL);

        g_diag.w = f.w;  g_diag.h = f.h;
        g_diag.backend = render_backend();
        g_diag.mode = mode;
        g_diag.px = cam.pos.x; g_diag.py = cam.pos.y; g_diag.pz = cam.pos.z;
        if (!free_cam) {
            g_diag.speed = sim_speed(&sim);
            g_diag.alt   = sim_altitude(&sim);
        }
        if (ppm) {
            if (frame_ppm(&f, ppm) != 0) {
                fprintf(stderr, "写 %s 失败\n", ppm);
                return 1;
            }
            printf("已写出 %s\n", ppm);
        } else {
            frame_ascii(&f);
        }
        frame_free(&f);
        return 0;
    }

    /* ---- 交互模式 ---- */
    Term term = { 0, 0, 0, 0, 0 };
    if (term_init(&term) < 0) {
        fprintf(stderr, "不是终端，用不了交互模式。想先看效果可以跑 ./game --dump 或 --ppm out.ppm\n");
        return 1;
    }
    if (force_true) term.truecolor = 1;
    if (force_256)  term.truecolor = 0;

    Frame f;
    memset(&f, 0, sizeof(f));
    frame_for(&f, term.w, term.h - 1, mode);

    int   running = 1;
    double last = now_sec();
    float fps  = 0.0f;
    int   nframes = 0;
    int   active = 0;               /* 自由相机模式下的方向键 */
    int   paused = 0;               /* 暂停：飞机定住，HUD 还在 */
    float active_until = 0.0f;

    if (!free_cam) {
        snprintf(sim.msg, sizeof(sim.msg), "油门 X 推满，速度 60 以上拉杆 W 离地");
        sim.msg_time = 7.0f;
    }

    while (running) {
        double t0 = now_sec();
        float  dt = (float)(t0 - last);
        if (dt > 0.1f) dt = 0.1f;
        last = t0;

        if (term_size(&term) == 1)
            frame_for(&f, term.w, term.h - 1, mode);

        int k;
        while ((k = term_read_key(0)) > 0) {
            if (k == KEY_ESC) { running = 0; break; }
            if (!free_cam && (k == 'q' || k == 'e' || k == 'w' || k == 's'
                              || k == 'a' || k == 'd' || k == 'z' || k == 'x' || k == 'b')) {
                hold_key(k, t0 + 0.22);
                continue;
            }
            if ((k == ' ' || k == 'b') && !free_cam) { hold_key(k, t0 + 0.12); continue; }
            if (k == 'q' && free_cam) { running = 0; break; }
            if (k == 'r') {
                if (terrain) world_generate_terrain((unsigned int)(seed++));
                else         world_generate_city((unsigned int)(seed++));
                render_world_changed();
                if (!free_cam) sim_init(&sim, (unsigned int)seed);
                continue;
            }
            if (k == 'p' && !free_cam) { paused = !paused; continue; }
            if (k == 'g' && !free_cam) {
                sim_switch_mode(&sim, sim.mode ? 0 : 1);
                continue;
            }
            if (k == 'f') { f.have_prev = 0; continue; }
            if (is_move_key(k)) { active = k; active_until = (float)t0 + 0.20f; }
        }
        if (!running)
            break;

        if (free_cam) {
            if (active && t0 < active_until)
                apply_key(&cam, active, (float)dt);
        } else {
            SimControl c = { 0, 0, 0, 0, 0 };
            if (is_held('w', t0)) c.elevator += 1.0f;   /* 拉杆抬头 */
            if (is_held('s', t0)) c.elevator -= 1.0f;   /* 推杆压机头 */
            if (is_held('a', t0)) c.aileron  += 1.0f;   /* 左滚 */
            if (is_held('d', t0)) c.aileron  -= 1.0f;   /* 右滚 */
            if (is_held('q', t0)) c.rudder   -= 1.0f;   /* 左舵：机头往左偏 */
            if (is_held('e', t0)) c.rudder   += 1.0f;   /* 右舵：机头往右偏 */
            if (is_held('z', t0)) c.throttle -= 1.0f;
            if (is_held('x', t0)) c.throttle += 1.0f;
            c.brake = (is_held(' ', t0) || is_held('b', t0)) ? 1 : 0;

            if (!paused) {
                sim_update(&sim, &c, (float)dt);
            }
            sim_camera(&sim, &cam);
        }

        g_diag.frame = nframes;
        g_diag.w = f.w;  g_diag.h = f.h;
        g_diag.backend = render_backend();
        g_diag.mode = mode;
        g_diag.px = cam.pos.x; g_diag.py = cam.pos.y; g_diag.pz = cam.pos.z;
        if (!free_cam) {
            g_diag.speed = sim_speed(&sim);
            g_diag.alt   = sim_altitude(&sim);
        }

        {
            float boxes[16 * 7];
            int n = sim_vehicles_near(&sim, cam.pos, boxes, 16);
            render_set_vehicles(boxes, n);
        }
        render_frame(&f, &cam);

        if (!free_cam)
            hud_draw(&f, &sim, NULL);
        if (mode) frame_blocks(&f, term.truecolor && !force_256, mode == 2);
        else      frame_ansi(&f, term.truecolor && !force_256);

        /* 状态栏 */
        char hud[512];
        if (free_cam) {
            snprintf(hud, sizeof(hud),
                     " x%6.1f y%6.1f z%6.1f  yaw%5.0f  fps%4.0f  %s %s %s  自由相机",
                     cam.pos.x, cam.pos.y, cam.pos.z,
                     cam.yaw * 180.0f / PI, fps,
                     (mode == 0) ? "chars" : (mode == 1) ? "blocks" : "quad",
                     term.truecolor ? "truecolor" : "256",
                     (render_backend() == 2) ? "gpu" : "cpu");
        } else {
            char tip[96];
            tip[0] = 0;
            if (paused) {
                snprintf(tip, sizeof(tip), "  [暂停]");
            } else if (sim.msg_time > 0.0f) {
                snprintf(tip, sizeof(tip), "  %s", sim.msg);
            }
            int hd = (int)(sim_heading(&sim) + 0.5f) % 360;
            if (sim.mode == 1) {
                int chd = (int)(sim_car_heading(&sim) + 0.5f) % 360;
                snprintf(hud, sizeof(hud),
                         " 车速%4dkm/h 航向%3d 车种%s fps%4.0f %s%s%s",
                         (int)fabsf(sim_car_speed_kmh(&sim)), chd,
                         sim.car.kind ? "卡车" : "轿车",
                         fps,
                         (render_backend() == 2) ? "gpu" : "cpu",
                         (sim.car.speed < -0.5f) ? " 倒车" : "",
                         tip);
                goto status_done;
            }
            snprintf(hud, sizeof(hud),
                     " 空速%4dkt 高度%5dft 升降%+5d 航向%3d 油门%3d%% 攻角%2d %3.1fG fps%4.0f %s%s%s",
                     (int)(sim_speed(&sim) * 1.94384f),
                     (int)(sim_altitude(&sim) * 3.28084f),
                     (int)(sim_vspeed(&sim) * 196.85f),
                     hd,
                     (int)(sim.player.throttle * 100.0f),
                     (int)(sim.player.alpha * 57.29578f),
                     sim.player.g_load,
                     fps,
                     (sim.player.on_ground ? "GND" : "AIR"),
                     (render_backend() == 2) ? " gpu" : " cpu",
                     tip);
        }

    status_done:;
        int row = term.h;
        char line[1024];
        int n = snprintf(line, sizeof(line), "\033[%d;1H\033[0m\033[38;5;252m%.*s\033[K\033[0m",
                         row, f.w - 1, hud);
        if (write(STDOUT_FILENO, line, (size_t)n) < 0) { /* 忽略 */ }

        /* 帧率限制到约 40 帧 */
        float used = (float)(now_sec() - t0);
        if (target_fps < 10)  target_fps = 10;
        if (target_fps > 240) target_fps = 240;
        int wait_ms = (int)((1.0f / (float)target_fps - used) * 1000.0f);
        if (wait_ms < 1) wait_ms = 1;
        int idle = term_read_key(wait_ms);
        if (idle > 0) {
            g_diag.last_key = idle;
            if (idle == KEY_ESC || (idle == 'q' && free_cam)) {
                running = 0;
            } else if (!free_cam && (idle == 'q' || idle == 'e' || idle == 'w' || idle == 's'
                                     || idle == 'a' || idle == 'd' || idle == 'z' || idle == 'x'
                                     || idle == 'b')) {
                hold_key(idle, now_sec() + 0.22);
            } else if ((idle == ' ' || idle == 'b') && !free_cam) {
                hold_key(' ', now_sec() + 0.12);
            } else if (idle == 'r') {
                if (terrain) world_generate_terrain((unsigned int)(seed++));
                else         world_generate_city((unsigned int)(seed++));
                render_world_changed();
                if (!free_cam) sim_init(&sim, (unsigned int)seed);
            } else if (idle == 'p' && !free_cam) {
                paused = !paused;
            } else if (idle == 'g' && !free_cam) {
                sim_switch_mode(&sim, sim.mode ? 0 : 1);
            } else if ((idle == '1' || idle == '2') && !free_cam && sim.mode == 1) {
                sim_set_car_kind(&sim, idle == '2');
            } else if (idle == 'f') {
                f.have_prev = 0;
            } else if (is_move_key(idle)) {
                active = idle;
                active_until = (float)now_sec() + 0.20f;
            }
        }

        float fdt = (float)(now_sec() - t0);
        if (fdt > 1e-4f) {
            float inst = 1.0f / fdt;
            fps = (fps < 1.0f) ? inst : fps * 0.9f + inst * 0.1f;
        }
        nframes++;
    }

    frame_free(&f);
    term_shutdown();
    fprintf(stderr, "共渲染 %d 帧\n", nframes);
    return 0;
}
