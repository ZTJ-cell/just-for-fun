#ifndef TERM_H
#define TERM_H

/* 方向键和 Esc 用这些值表示，其余按键直接返回字符本身 */
enum {
    KEY_UP = 1000,
    KEY_DOWN,
    KEY_LEFT,
    KEY_RIGHT,
    KEY_ESC
};

typedef struct {
    int w, h;
    int px_w, px_h;     /* 终端一个字符格占多少像素；0 表示终端不报 */
    int truecolor;
} Term;

/* 进入 raw 模式 + 备用屏幕 + 隐藏光标；退出时自动还原 */
int  term_init(Term *t);
void term_shutdown(void);

/* 异常退出时把终端还回去（可以在信号处理里调） */
void term_emergency_restore(void);

/* 重新读窗口尺寸，尺寸变了返回 1，没变返回 0，出错返回 -1 */
int term_size(Term *t);

/* 整个终端的高宽比（像素），渲染算竖直视场用 */
float term_aspect(void);

/* 等最多 timeout_ms 毫秒读一个键，超时或者没数据返回 -1 */
int term_read_key(int timeout_ms);

#endif
