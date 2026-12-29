#ifndef SIM_H
#define SIM_H

/* ---------------------------------------------------------------
 * 飞行模拟：一架塞斯纳级的轻型飞机，有真实的升力/阻力/失速，
 * 要从跑道上滑跑起飞，也能落回来。
 *
 * 这个模块不认识终端，也不认识渲染 —— 它只输出「东西在哪、朝向哪、
 * 仪表该显示什么」，由 hud.c 负责画到屏幕上。
 *
 * 单位：一格 = 一米，速度格/秒，角度弧度。
 * 依赖方向：world ← sim ← engine。
 * --------------------------------------------------------------- */

#include "render.h"     /* Vec3 */
#include "world.h"

/* 一帧的操纵输入。杆量 -1..1，油门是「每秒变化率」。 */
typedef struct {
    float elevator;     /* 拉杆 +（抬头），推杆 - */
    float aileron;      /* 右滚 + */
    float rudder;       /* 右舵 + */
    float throttle;     /* 油门变化率：+1 = 每秒推满 */
    int   brake;        /* 刹车 */
} SimControl;

typedef struct {
    Vec3  pos;          /* 机身中心，在起落架支架之上 */
    Vec3  fwd, up;      /* 正交机体轴，right = fwd × up */
    Vec3  vel;          /* 地速矢量，格/秒 */

    float throttle;     /* 0..1 */
    float roll;         /* 滚转角，弧度。只有副翼能改变它；正 = 左滚 */
    float alpha;        /* 攻角，弧度。机头相对气流抬起的角度 */
    float beta;         /* 侧滑角，弧度 */
    float g_load;       /* 过载 */
    float stall;        /* 0..1，失速程度 */
    float stall_warn;   /* 抖杆提示还剩多久 */
    float pitch_ground; /* 地面上机头的抬起角 */

    int   on_ground;
    int   crashed;
    float crash_timer;
} Aircraft;

/* 地面车辆：只沿街道直行，到路口有机会拐弯。
 * 车是轴对齐的长方体（路网是正交的，所以不需要旋转包围盒）。 */
typedef struct {
    float x, z;         /* 中心 */
    float heading;      /* 0 = 朝 +z */
    float speed;        /* 格/秒 */
    float len, wid, hgt;
    int   kind;         /* 0 轿车 1 卡车 2 大巴 */
} Vehicle;

#define SIM_MAX_VEHICLES 128

/* 玩家能开的地面载具：油门、刹车、转向，轮子贴着地面跑。
 * 比飞机简单得多，就是「加速-摩擦-转向」三件事。 */
typedef struct {
    Vec3  pos;
    float heading;      /* 0 = 朝 +z */
    float speed;        /* 沿车头方向，格/秒，可负（倒车） */
    float steer;        /* -1 左 .. +1 右，松开车轮回正 */
    int   kind;         /* 0 轿车 1 卡车 */
    float len, wid, hgt;
} GroundCar;

typedef struct {
    int       mode;             /* 0 = 开飞机，1 = 开地面载具 */
    GroundCar car;
    Aircraft player;
    Vehicle  veh[SIM_MAX_VEHICLES];
    int      nveh;
    float    time;
    float    msg_time;
    char     msg[80];
    unsigned seed;
} Sim;

void sim_init(Sim *s, unsigned int seed);
void sim_reset(Sim *s);                 /* 回到跑道头重新开始 */
void sim_update(Sim *s, const SimControl *c, float dt);
void sim_camera(const Sim *s, Camera *cam);

/* 在飞机和地面载具之间切换；切到载具时把车放在机场滑行道上 */
void sim_switch_mode(Sim *s, int mode);
float sim_car_speed_kmh(const Sim *s);
float sim_car_heading(const Sim *s);
void  sim_set_car_kind(Sim *s, int kind);   /* 0 轿车 1 卡车 */

/* 挑出离相机最近的几辆车，按 x0,x1,y0,y1,z0,z1,材质码 填进 out，
 * 返回辆数。渲染那边每帧只跑这一小撮。 */
int  sim_vehicles_near(const Sim *s, Vec3 eye, float *out, int maxn);

/* 仪表要用的换算（都基于当前状态） */
float sim_speed(const Sim *s);          /* 真空速，格/秒 */
float sim_altitude(const Sim *s);       /* 离地高度，格 */
float sim_vspeed(const Sim *s);         /* 升降速度，格/秒 */
float sim_heading(const Sim *s);        /* 0..360 度，0 = 朝 +z（北） */

#endif
