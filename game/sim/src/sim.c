/* ---------------------------------------------------------------
 * 飞行模拟的物理：升力、阻力、推力、重力，加上失速和地面滑跑。
 *
 * 参数都是「手感优先」调出来的，不是真实飞机的气动数据：
 *   起飞速度 约 45 格/秒，巡航 90~110，失速 约 12 度攻角开始掉升力。
 * 想改手感就改下面这几个常量，别处不用动。
 * --------------------------------------------------------------- */

#include "sim.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define GRAV        9.81f       /* 重力加速度 */
#define THRUST_MAX  5.6f        /* 满油门推力加速度 */
#define THRUST_TAIL 0.35f       /* 高速时推力衰减的比例 */
#define LIFT_K      0.0130f     /* 升力系数：L = LIFT_K * V^2 * CL */
#define CL_SLOPE    4.6f        /* 升力线斜率：CL = CL_SLOPE * 攻角 */
#define ALPHA_MAX   0.44f       /* 满拉杆能拉到的攻角上限（只是参考值） */
#define ALPHA_STALL 0.30f       /* 失速攻角（约 17 度） */
#define CD0         0.024f      /* 零升阻力系数 */
#define CD_IND      0.060f      /* 诱导阻力系数 */
#define DRAG_K      6.4e-3f
#define GEAR_H      1.6f        /* 起落架高度：机身中心离地多高 */
#ifndef PI
#define PI 3.14159265358979f
#endif
#define PITCH_MAX   0.26f       /* 地面上抬轮最多抬这么多（约 15 度） */

/* ---------------- 向量小工具 ---------------- */

static Vec3 vmk(float x, float y, float z) { Vec3 v = { x, y, z }; return v; }
static Vec3 vadd(Vec3 a, Vec3 b)           { return vmk(a.x + b.x, a.y + b.y, a.z + b.z); }
static Vec3 vsub(Vec3 a, Vec3 b)           { return vmk(a.x - b.x, a.y - b.y, a.z - b.z); }
static Vec3 vscale(Vec3 a, float s)        { return vmk(a.x * s, a.y * s, a.z * s); }
static float vdot(Vec3 a, Vec3 b)          { return a.x * b.x + a.y * b.y + a.z * b.z; }
static Vec3 vcross(Vec3 a, Vec3 b)
{
    return vmk(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static float vlen(Vec3 a)                  { return sqrtf(vdot(a, a)); }
static Vec3 vnorm(Vec3 a)
{
    float l = vlen(a);
    return (l > 1e-6f) ? vscale(a, 1.0f / l) : vmk(0, 0, 1);
}
static Vec3 vperp(Vec3 a)                  { Vec3 b = vmk(0, a.z, -a.y); return vnorm(b); }
static float clampf(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }

/* 绕轴旋转（罗德里格斯公式） */
static void rot_axis(Vec3 *v, Vec3 axis, float a)
{
    float c = cosf(a), s = sinf(a);
    float d = vdot(*v, axis);
    Vec3  cr = vcross(axis, *v);
    *v = vadd(vscale(*v, c), vadd(vscale(cr, s), vscale(axis, d * (1.0f - c))));
}

/* 机体轴重新正交化 */
/* 已知机头和滚转角，把机翼朝向算回来。
 * 用和 bank_angle() 相同的参考系，保证 a->roll 和画面里的滚转是同一个角。 */
static void rebuild_up(Aircraft *a)
{
    Vec3 wup = vmk(0, 1, 0);
    Vec3 r0  = vcross(a->fwd, wup);
    if (vlen(r0) < 1e-3f)
        r0 = vcross(a->fwd, vperp(a->fwd));
    r0 = vnorm(r0);
    Vec3 u0 = vnorm(vcross(r0, a->fwd));
    a->up = vnorm(vadd(vscale(u0, cosf(a->roll)), vscale(r0,  sinf(a->roll))));
}

/* 该 (x,z) 处地面（第一层空气）的 y */
static float ground_top(float x, float z)
{
    int xi = (int)floorf(x), zi = (int)floorf(z);
    int s  = world_surface(xi, zi);
    return (float)s + 1.0f;
}

/* 机体滚转角，用来判断接地姿态 */
static float bank_angle(const Aircraft *a)
{
    Vec3 wup = vmk(0, 1, 0);
    Vec3 r0    = vcross(a->fwd, wup);
    if (vlen(r0) < 0.05f) r0 = vmk(1, 0, 0);
    r0 = vnorm(r0);
    Vec3 u0 = vnorm(vcross(r0, a->fwd));
    return atan2f(-vdot(a->up, r0), vdot(a->up, u0));
}

/* 起落架着地时先把飞机摆好 */
static void put_on_runway(Aircraft *a)
{
    float x, z, dx, dz, len;
    if (!world_runway(&x, &z, &dx, &dz, &len)) {
        x = WX * 0.5f; z = WZ * 0.25f; dx = 0.0f; dz = 1.0f;
    }
    a->pos = vmk(x, GROUND + GEAR_H, z);
    a->fwd = vmk(dx, 0.0f, dz);
    a->up  = vmk(0, 1, 0);
    a->vel = vmk(0, 0, 0);

    a->throttle    = 0.0f;
    a->roll        = 0.0f;
    a->alpha       = 0.0f;
    a->beta        = 0.0f;
    a->g_load      = 1.0f;
    a->stall       = 0.0f;
    a->stall_warn  = 0.0f;
    a->pitch_ground = 0.0f;
    a->on_ground   = 1;
    a->crashed     = 0;
    a->crash_timer = 0.0f;
}

static void say(Sim *s, const char *m)
{
    snprintf(s->msg, sizeof(s->msg), "%s", m);
    s->msg_time = 3.0f;
}

static void veh_init(Sim *s);
static void car_place(GroundCar *v, Vec3 at, float heading, int kind);

void sim_init(Sim *s, unsigned int seed)
{
    memset(s, 0, sizeof(*s));
    s->seed = seed;
    put_on_runway(&s->player);
    veh_init(s);
    car_place(&s->car, s->player.pos, 0.0f, 0);
    say(s, "油门 X 推满，速度到 45 拉杆 W 离地");
}

void sim_reset(Sim *s)
{
    put_on_runway(&s->player);
    s->time = 0.0f;
}

/* ---------------- 空中 ---------------- */

static void air_step(Sim *s, const SimControl *c, float h)
{
    Aircraft *a  = &s->player;
    float     V  = vlen(a->vel);
    Vec3      right = vnorm(vcross(a->fwd, a->up));
    Vec3      up    = a->up;
    float     qf = clampf(V / 70.0f, 0.10f, 1.25f);

    /* 攻角 / 侧滑角：机头相对气流的方向 */
    a->alpha = atan2f(-vdot(a->vel, a->up), vdot(a->vel, a->fwd));
    a->beta  = atan2f( vdot(a->vel, right),  vdot(a->vel, a->fwd));

    /* 升降舵给俯仰角速度；同时气流让机头追着来流走（气动稳定性）。
     * 松杆的平衡攻角是 0.075 弧度（约 4.3 度），对应约 68 格/秒的平飞速度。 */
    float pr = (c->elevator * 1.15f + 0.12f - a->alpha * 1.6f) * qf;
    rot_axis(&a->fwd, right, pr * h);

    /* 方向舵 + 侧滑自动回中 */
    float yr = (c->rudder * 0.6f - a->beta * 1.8f) * qf;
    rot_axis(&a->fwd, up, yr * h);

    /* 滚转是一个独立状态：只有副翼能动它，俯仰和偏航不会顺手把机翼带歪，
     * 也没有上反角自动回正 —— 压多少度就是多少度，要摆平得反打副翼。 */
    a->roll += c->aileron * 1.30f * qf * h;
    if (a->roll >  PI) a->roll -= 2.0f * PI;
    if (a->roll < -PI) a->roll += 2.0f * PI;

    /* 由机头和滚转角重新算出机翼朝向 */
    rebuild_up(a);

    /* 气动力 */
    right      = vnorm(vcross(a->fwd, a->up));
    a->alpha   = atan2f(-vdot(a->vel, a->up), vdot(a->vel, a->fwd));
    float cl   = CL_SLOPE * a->alpha;

    if (a->alpha > ALPHA_STALL) {
        float k = 1.0f - (a->alpha - ALPHA_STALL) * 2.2f;
        if (k < 0.35f) k = 0.35f;
        cl = CL_SLOPE * ALPHA_STALL * k;
        a->stall = clampf((a->alpha - ALPHA_STALL) * 4.0f, 0.0f, 1.0f);
    } else if (a->alpha < -ALPHA_STALL * 0.7f) {
        float k = 1.0f + (a->alpha + ALPHA_STALL * 0.7f) * 2.2f;
        if (k < 0.35f) k = 0.35f;
        cl = CL_SLOPE * (-ALPHA_STALL * 0.7f) * k;
        a->stall = clampf((-(a->alpha) - ALPHA_STALL * 0.7f) * 4.0f, 0.0f, 1.0f);
    } else {
        a->stall = 0.0f;
    }
    if (a->stall > 0.05f)
        a->stall_warn = 0.6f;

    float q  = V * V;
    Vec3  lift_dir;
    if (V > 1.0f)
        lift_dir = vnorm(vcross(right, vnorm(a->vel)));
    else
        lift_dir = a->up;
    if (vlen(lift_dir) < 0.5f)
        lift_dir = a->up;
    lift_dir = vnorm(lift_dir);

    float lift = LIFT_K * q * cl;
    float cd   = CD0 + CD_IND * cl * cl + fabsf(a->beta) * 0.12f + a->stall * 0.06f;
    float thrust = THRUST_MAX * a->throttle * (1.0f - THRUST_TAIL * clampf(V / 170.0f, 0.0f, 1.0f));

    Vec3 acc = vmk(0, -GRAV, 0);
    acc = vadd(acc, vscale(a->fwd, thrust));
    acc = vadd(acc, vscale(lift_dir, lift));
    if (V > 0.5f)
        acc = vsub(acc, vscale(vscale(a->vel, 1.0f / V), DRAG_K * q * cd));

    a->g_load = lift / GRAV;
    a->vel = vadd(a->vel, vscale(acc, h));
    a->pos = vadd(a->pos, vscale(a->vel, h));
}

/* ---------------- 地面 ---------------- */

static void ground_step(Sim *s, const SimControl *c, float h)
{
    Aircraft *a = &s->player;
    float     gt = ground_top(a->pos.x, a->pos.z);

    /* 机头水平朝向 */
    Vec3 hd = vnorm(vmk(a->fwd.x, 0.0f, a->fwd.z));
    if (vlen(hd) < 0.5f)
        hd = vmk(0, 0, 1);

    float speed = vdot(a->vel, hd);
    if (speed < 0.0f) speed = 0.0f;

    /* 前轮转向：速度越低越转不动 */
    float steer = c->rudder * clampf(speed / 35.0f, 0.0f, 1.0f) * 0.55f;
    rot_axis(&a->fwd, vmk(0, 1, 0), steer * h);
    a->fwd.y = 0.0f;
    hd = vnorm(a->fwd);

    /* 抬轮：拉杆把机头抬起来，松杆后停在原角度（像配平好的滑跑姿态） */
    a->pitch_ground += clampf(c->elevator, -1.0f, 1.0f) * 0.42f * h;
    a->pitch_ground  = clampf(a->pitch_ground, 0.0f, PITCH_MAX);

    /* 地面滑跑的力：推力 - 滚阻 - 刹车 - 空气阻力 */
    float thrust = THRUST_MAX * a->throttle * (1.0f - THRUST_TAIL * clampf(speed / 170.0f, 0.0f, 1.0f));
    float roll   = (speed > 0.5f) ? 0.30f : 0.0f;
    float brake  = c->brake ? 3.6f : 0.0f;
    float drag   = DRAG_K * speed * speed * (CD0 + 0.05f);
    float acc    = thrust - roll - brake - drag;
    if (speed <= 0.0f && acc < 0.0f) acc = 0.0f;
    speed += acc * h;
    if (speed < 0.0f) speed = 0.0f;

    /* 速度够了、机头抬起来、升力压过重量 → 离地 */
    float cl = CL_SLOPE * a->pitch_ground;
    float lift = LIFT_K * speed * speed * cl;
    if (lift > GRAV * 1.02f && speed > 26.0f) {
        a->on_ground = 0;
        a->fwd = vnorm(vmk(hd.x * cosf(a->pitch_ground), sinf(a->pitch_ground), hd.z * cosf(a->pitch_ground)));
        a->up  = vnorm(vcross(vnorm(vcross(a->fwd, vmk(0, 1, 0))), a->fwd));
        a->vel = vscale(a->fwd, speed);
        a->pos.y = gt + GEAR_H + 0.6f;
        say(s, "离地！按住 W 保持爬升，A/D 转弯");
        return;
    }

    a->vel = vscale(hd, speed);
    a->pos = vadd(a->pos, vscale(a->vel, h));
    a->pos.y = gt + GEAR_H;
    a->fwd = vnorm(vmk(hd.x * cosf(a->pitch_ground), sinf(a->pitch_ground), hd.z * cosf(a->pitch_ground)));
    a->up  = vnorm(vcross(vnorm(vcross(a->fwd, vmk(0, 1, 0))), a->fwd));
    a->alpha = a->pitch_ground;
    a->beta  = 0.0f;
    a->g_load = lift / GRAV;
    a->stall = 0.0f;
}

/* ---------------- 一步 ---------------- */


/* ---------------- 地面上自己开的车 ----------------
 * 一格一米，所以速度按格/秒算，1 格/秒 = 3.6 km/h。
 * 手感是街机式的：油门给加速度、松油门有滚动阻力、速度越高转向越有效。 */

#define CAR_ACCEL  13.0f        /* 格/秒² */
#define CAR_BRAKE  26.0f
#define CAR_DRAG    0.55f
#define CAR_TOP     58.0f       /* 轿车极速 ≈ 209 km/h */
#define CAR_TOP_TRK 34.0f       /* 卡车 ≈ 122 km/h */

static void car_place(GroundCar *v, Vec3 at, float heading, int kind)
{
    v->kind    = kind;
    v->len     = kind ? 11.0f : 5.0f;
    v->wid     = kind ? 3.4f  : 2.4f;
    v->hgt     = kind ? 3.8f  : 1.8f;
    v->heading = heading;
    v->speed   = 0.0f;
    v->steer   = 0.0f;
    v->pos.x   = at.x;
    v->pos.z   = at.z;
    v->pos.y   = ground_top(at.x, at.z);
}

/* 车身某一点会不会撞进实心的东西里：车头前面一个点、左右各一个点 */
static int car_blocked(const GroundCar *v, float nx, float nz)
{
    float fx = sinf(v->heading), fz = cosf(v->heading);
    float rx = fz, rz = -fx;                    /* 车身右方向 */
    int   y0 = GROUND, y1 = GROUND + (int)v->hgt;

    for (int yi = y0; yi <= y1; yi += 2) {
        if (world_solid((int)floorf(nx + fx * v->len * 0.55f), yi,
                        (int)floorf(nz + fz * v->len * 0.55f))) return 1;
        if (world_solid((int)floorf(nx + rx * v->wid * 0.55f), yi,
                        (int)floorf(nz + rz * v->wid * 0.55f))) return 1;
        if (world_solid((int)floorf(nx - rx * v->wid * 0.55f), yi,
                        (int)floorf(nz - rz * v->wid * 0.55f))) return 1;
    }
    return 0;
}

static void car_step(Sim *s, const SimControl *c, float h)
{
    GroundCar *v = &s->car;

    /* W 加速、S 刹车+倒车、空格手刹 */
    float acc = 0.0f;
    if (c->elevator > 0.0f)      acc =  CAR_ACCEL * c->elevator;
    else if (c->elevator < 0.0f) acc =  CAR_BRAKE * c->elevator * (v->speed > 0.05f ? 1.0f : 0.45f);
    v->speed += acc * h;
    v->speed -= v->speed * CAR_DRAG * h;
    if (c->brake) {
        float b = (v->speed > 0.0f) ? 34.0f : -34.0f;
        v->speed -= b * h;
        if (fabsf(v->speed) < 0.6f) v->speed = 0.0f;
    }

    float top = v->kind ? CAR_TOP_TRK : CAR_TOP;
    if (v->speed >  top)        v->speed =  top;
    if (v->speed < -top * 0.3f) v->speed = -top * 0.3f;

    /* 方向盘：越慢越打不动，倒车时反过来 */
    float want = c->aileron;                    /* +1 左，-1 右 */
    v->steer += (want - v->steer) * 7.0f * h;
    if (v->steer >  1.0f) v->steer =  1.0f;
    if (v->steer < -1.0f) v->steer = -1.0f;

    float sp   = fabsf(v->speed);
    float grip = (sp < 1.0f) ? 0.0f : (0.35f + 0.95f * (sp > 22.0f ? 1.0f : sp / 22.0f));
    float turn = v->steer * grip * 0.75f * ((v->speed < 0.0f) ? -1.0f : 1.0f);
    v->heading += turn * h;
    v->speed -= fabsf(turn) * sp * 0.05f * h;   /* 打方向会掉一点速度 */

    float fx = sinf(v->heading), fz = cosf(v->heading);
    float nx = v->pos.x + fx * v->speed * h;
    float nz = v->pos.z + fz * v->speed * h;

    if (nx < 4.0f || nz < 4.0f || nx > WX - 6.0f || nz > WZ - 6.0f || car_blocked(v, nx, nz)) {
        v->speed *= -0.22f;                     /* 撞墙：弹回来一点，别穿模 */
        nx = v->pos.x;
        nz = v->pos.z;
    }

    v->pos.x = nx;
    v->pos.z = nz;
    v->pos.y = ground_top(nx, nz);
}

void sim_set_car_kind(Sim *s, int kind)
{
    car_place(&s->car, s->car.pos, s->car.heading, kind ? 1 : 0);
    say(s, kind ? "换成卡车：慢但抗撞，R 不用按，G 回飞机" : "换成轿车：快，G 回飞机");
}

void sim_switch_mode(Sim *s, int mode)
{
    if (mode == s->mode)
        return;

    if (mode == 1) {
        /* 上地面载具：飞机在地面上就停在飞机旁边，否则回机场跑道头 */
        Vec3 at;
        float hd;
        if (s->player.on_ground && !s->player.crashed) {
            at = s->player.pos;
            hd = atan2f(s->player.fwd.x, s->player.fwd.z);
        } else {
            float x, z, dx, dz, len;
            if (!world_runway(&x, &z, &dx, &dz, &len)) { x = WX * 0.5f; z = WZ * 0.25f; dx = 0.0f; dz = 1.0f; }
            at.x = x - dx * 6.0f;
            at.z = z - dz * 6.0f;
            at.y = ground_top(at.x, at.z);
            hd = atan2f(dx, dz);
        }
        car_place(&s->car, at, hd, 0);
        say(s, "上车：W 加速 S 刹车 A/D 转向 空格手刹，G 回飞机");
    } else {
        say(s, "回到飞机：G 下车");
    }
    s->mode = mode;
}

float sim_car_speed_kmh(const Sim *s) { return s->car.speed * 3.6f; }
float sim_car_heading(const Sim *s)
{
    float deg = atan2f(sinf(s->car.heading), cosf(s->car.heading)) * 57.29578f;
    if (deg < 0.0f) deg += 360.0f;
    return deg;
}

static void step(Sim *s, const SimControl *c, float h)
{
    if (s->mode == 1) {
        car_step(s, c, h);
        return;
    }

    Aircraft *a = &s->player;

    if (a->crashed) {
        a->crash_timer -= h;
        if (a->crash_timer <= 0.0f) {
            sim_reset(s);
            say(s, "重新停在跑道头：油门 X 推满，速度 60 以上拉杆 W");
        }
        return;
    }

    a->throttle = clampf(a->throttle + c->throttle * 0.85f * h, 0.0f, 1.0f);
    if (a->stall_warn > 0.0f) a->stall_warn -= h;

    if (a->on_ground) {
        ground_step(s, c, h);
        return;
    }

    air_step(s, c, h);

    /* 撞楼 / 撞地 */
    Vec3 p = a->pos;
    float gt = ground_top(p.x, p.z);
    if (world_solid((int)floorf(p.x), (int)floorf(p.y), (int)floorf(p.z))) {
        a->crashed = 1;
        a->crash_timer = 2.5f;
        say(s, "撞上了");
        return;
    }

    if (p.y - GEAR_H <= gt) {
        float vs   = a->vel.y;
        float bank = bank_angle(a);
        float V    = vlen(a->vel);
        if (vs > -7.0f && fabsf(bank) < 0.35f && V > 30.0f) {
            /* 正常接地：速度降下来滑跑 */
            a->on_ground     = 1;
            a->pos.y         = gt + GEAR_H;
            a->pitch_ground  = 0.02f;
            Vec3 hd = vnorm(vmk(a->fwd.x, 0.0f, a->fwd.z));
            a->vel = vscale(hd, V);
            a->fwd = hd;
            a->up  = vmk(0, 1, 0);
            say(s, "接地，B 刹车减速");
        } else {
            a->crashed = 1;
            a->crash_timer = 2.5f;
            say(s, "接地太重 / 姿态太歪，坠机");
        }
    }
}


/* ---------------- 地面车辆 ----------------
 * 路网是正交的：每 BLOCK=32 格一个街区，街区内前 6 格宽是车道。
 * 车就沿某条车道直行，到路口有概率拐弯；出了地图或者开进机场就回收重放。 */

#define VB 32               /* 街区边长，跟 city.c 保持一致 */
#define VROAD 6             /* 车道宽 */

static unsigned long long g_vseed = 0x243f6a8885a308d3ull;

static float vrnd(void)
{
    g_vseed += 0x9e3779b97f4a7c15ull;
    unsigned long long z = g_vseed;
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
    z ^= z >> 31;
    return (float)((z >> 40) & 0xffffffu) / 16777216.0f;
}

/* +1 / -1 方向的右侧车道中心（靠右行驶） */
static float lane_for(int dir)
{
    return (dir > 0) ? 4.5f : 1.5f;
}

static void veh_place(Vehicle *v)
{
    for (int tries = 0; tries < 12; tries++) {
    /* 车流集中在城西到市中心这一带，机场附近也能碰到几辆 */
    int  bx = (int)(vrnd() * 78.0f);        /* 街区号 */
    int  bz = (int)(vrnd() * 78.0f);
    int  along_z = (vrnd() < 0.5f);
    int  dir     = (vrnd() < 0.5f) ? 1 : -1;
    int  k       = (int)(vrnd() * 3.0f);

    v->kind  = k;
    v->len   = (k == 1) ? 9.0f : (k == 2) ? 12.0f : 5.0f;
    v->wid   = (k == 1) ? 3.4f : (k == 2) ? 3.2f : 2.4f;
    v->hgt   = (k == 1) ? 3.6f : (k == 2) ? 3.4f : 1.8f;
    v->speed = (k == 1) ? 14.0f : (k == 2) ? 12.0f : 22.0f;

    if (along_z) {
        v->heading = (dir > 0) ? 0.0f : 3.14159265f;
        v->x = (float)(bx * VB) + lane_for(dir) + 0.5f;
        v->z = (float)(bz * VB) + vrnd() * (float)(VB - 8) + 4.0f;
    } else {
        v->heading = (dir > 0) ? 1.5707963f : -1.5707963f;
        v->x = (float)(bx * VB) + vrnd() * (float)(VB - 8) + 4.0f;
        v->z = (float)(bz * VB) + lane_for(dir) + 0.5f;
    }

        /* 跑道、停机坪、广场上一律不放车：只在沥青车道上跑 */
        if (world_at((int)v->x, GROUND - 1, (int)v->z) == '=') {
            v->x = floorf(v->x) + 0.5f;
            v->z = floorf(v->z) + 0.5f;
            return;
        }
    }
}

static void veh_init(Sim *s)
{
    s->nveh = SIM_MAX_VEHICLES;
    for (int i = 0; i < s->nveh; i++)
        veh_place(&s->veh[i]);
}

static void veh_step(Vehicle *v, float dt)
{
    float t = v->speed * dt;
    v->x += sinf(v->heading) * t;
    v->z += cosf(v->heading) * t;

    int ix = (int)v->x, iz = (int)v->z;
    if (ix < 4 || iz < 4 || ix >= WX - 8 || iz >= WZ - 8) {
        veh_place(v);
        return;
    }

    /* 开出了沥青（撞上停机坪、广场、河面）就当作到了地图边缘，重新部署 */
    if (world_at(ix, GROUND - 1, iz) != '=') {
        veh_place(v);
        return;
    }

    /* 到了路口就有机会拐弯；拐完把另一条轴对到车道中心上 */
    int rx = ix % VB, rz = iz % VB;
    if (rx < VROAD && rz < VROAD && vrnd() < 0.06f) {
        int sx = (int)v->x, sz = (int)v->z;
        int bx = sx - rx, bz = sz - rz;
        int dir = (vrnd() < 0.5f) ? 1 : -1;

        if (fabsf(sinf(v->heading)) > 0.5f) {      /* 现在沿 x 走，改成沿 z */
            v->heading = (dir > 0) ? 0.0f : 3.14159265f;
            v->x = (float)bx + lane_for(dir) + 0.5f;
        } else {                                    /* 现在沿 z 走，改成沿 x */
            v->heading = (dir > 0) ? 1.5707963f : -1.5707963f;
            v->z = (float)bz + lane_for(dir) + 0.5f;
        }
    }
}

int sim_vehicles_near(const Sim *s, Vec3 eye, float *out, int maxn)
{
    /* 只要最近的几辆：射线里是逐个求交的，一辆车就是每个像素多跑一次盒子 */
    float bd[16];
    int   bi[16];
    int   n = 0;

    if (maxn > 16) maxn = 16;
    for (int i = 0; i < s->nveh; i++) {
        const Vehicle *v = &s->veh[i];
        float dx = v->x - eye.x, dy = (float)GROUND - eye.y, dz = v->z - eye.z;
        float d2 = dx * dx + dy * dy + dz * dz;
        if (d2 > 700.0f * 700.0f) continue;

        if (n < maxn) {
            bd[n] = d2; bi[n] = i; n++;
        } else {
            int worst = 0;
            for (int k = 1; k < n; k++) if (bd[k] > bd[worst]) worst = k;
            if (d2 < bd[worst]) { bd[worst] = d2; bi[worst] = i; }
        }
    }

    for (int k = 0; k < n; k++) {
        const Vehicle *v = &s->veh[bi[k]];
        float hx = fabsf(sinf(v->heading)) > 0.5f ? v->len * 0.5f : v->wid * 0.5f;
        float hz = fabsf(sinf(v->heading)) > 0.5f ? v->wid * 0.5f : v->len * 0.5f;
        float *b = out + k * 7;
        b[0] = v->x - hx;  b[1] = v->x + hx;
        b[2] = (float)GROUND;
        b[3] = (float)GROUND + v->hgt;
        b[4] = v->z - hz;  b[5] = v->z + hz;
        b[6] = (float)((v->kind == 1) ? 'M' : (v->kind == 2) ? 'S' : 'U');
    }
    return n;
}

/* ---------------- 每帧推进 ---------------- */

void sim_update(Sim *s, const SimControl *c, float dt)
{
    if (dt <= 0.0f) return;
    if (dt > 0.25f) dt = 0.25f;

    int steps = (int)(dt / 0.008f) + 1;
    if (steps > 24) steps = 24;
    float h = dt / steps;
    for (int i = 0; i < steps; i++)
        step(s, c, h);

    s->time += dt;
    if (s->msg_time > 0.0f) s->msg_time -= dt;

    for (int i = 0; i < s->nveh; i++)
        veh_step(&s->veh[i], dt);
}

void sim_camera(const Sim *s, Camera *cam)
{
    if (s->mode == 1) {
        const GroundCar *v = &s->car;
        float h = v->heading;
        cam->pos   = vmk(v->pos.x, v->pos.y + v->hgt * 0.85f, v->pos.z);
        cam->yaw   = atan2f(cosf(h), sinf(h));   /* fwd = (sin h, 0, cos h) */
        cam->pitch = -0.03f;
        cam->roll  = 0.0f;
        cam->fov   = 75.0f * 3.14159265f / 180.0f;
        cam->maxdist = 1400.0f;
        return;
    }

    const Aircraft *a = &s->player;

    cam->pos   = a->pos;
    cam->pitch = asinf(clampf(a->fwd.y, -1.0f, 1.0f));
    cam->yaw   = atan2f(a->fwd.z, a->fwd.x);
    cam->roll  = -bank_angle(a);   /* rw_basis 里 roll>0 是左滚，取反 */
    cam->fov   = 75.0f * 3.14159265f / 180.0f;
    cam->maxdist = 1400.0f;
}

float sim_speed(const Sim *s)    { return vlen(s->player.vel); }
float sim_vspeed(const Sim *s)   { return s->player.vel.y; }

float sim_altitude(const Sim *s)
{
    const Aircraft *a = &s->player;
    return a->pos.y - GEAR_H - ground_top(a->pos.x, a->pos.z);
}

float sim_heading(const Sim *s)
{
    const Aircraft *a = &s->player;
    float deg = atan2f(a->fwd.x, a->fwd.z) * 57.29578f;
    if (deg < 0.0f) deg += 360.0f;
    return deg;
}
