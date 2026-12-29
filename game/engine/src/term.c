#include "term.h"

#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

static struct termios g_saved;
static int            g_saved_ok = 0;

static unsigned char g_buf[128];
static int           g_len = 0, g_pos = 0;

static const char ENTER_SEQ[]   = "\033[?1049h\033[?25l\033[2J";
static const char LEAVE_SEQ[]   = "\033[0m\033[?25h\033[?1049l";

static void term_restore(void)
{
    g_len = 0;
    g_pos = 0;
    if (g_saved_ok) {
        tcsetattr(STDIN_FILENO, TCSAFLUSH, &g_saved);
        g_saved_ok = 0;
    }
    if (write(STDOUT_FILENO, LEAVE_SEQ, sizeof(LEAVE_SEQ) - 1) < 0) {
        /* 退出路径上写失败无所谓 */
    }
}

int term_init(Term *t)
{
    if (!isatty(STDIN_FILENO))
        return -1;

    if (tcgetattr(STDIN_FILENO, &g_saved) < 0)
        return -1;
    g_saved_ok = 1;

    struct termios raw = g_saved;
    raw.c_iflag &= ~(tcflag_t)(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
    raw.c_oflag &= ~(tcflag_t)OPOST;
    raw.c_lflag &= ~(tcflag_t)(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
    raw.c_cflag &= ~(tcflag_t)(CSIZE | PARENB);
    raw.c_cflag |= (tcflag_t)CS8;
    raw.c_cc[VMIN]  = 0;
    raw.c_cc[VTIME] = 0;

    if (tcsetattr(STDIN_FILENO, TCSAFLUSH, &raw) < 0) {
        term_restore();
        return -1;
    }

    atexit(term_restore);
    if (write(STDOUT_FILENO, ENTER_SEQ, sizeof(ENTER_SEQ) - 1) < 0)
        return -1;

    const char *ct = getenv("COLORTERM");
    const char *tr = getenv("TERM");
    t->truecolor = 0;
    if ((ct && (strstr(ct, "truecolor") || strstr(ct, "24bit")))
        || (tr && (strstr(tr, "direct") || strstr(tr, "truecolor"))))
        t->truecolor = 1;

    return term_size(t) < 0 ? -1 : 0;
}

void term_shutdown(void)
{
    term_restore();
}

/* 崩溃/被信号杀掉时也要把终端还回去：不然备用屏和 raw 模式会留在那儿，
 * 看上去就像「整个终端崩了」。这个函数可以在信号处理里调用。 */
void term_emergency_restore(void)
{
    term_restore();
}

/* 整个终端的高宽比（像素）。终端不报像素尺寸时按「一格宽高比 1:2」估算。
 * 渲染要用它来算竖直视场，否则画面会被拉长、楼会朝中间倒。 */
float term_aspect(void)
{
    struct winsize ws;

    if (ioctl(STDOUT_FILENO, TIOCGWINSZ, &ws) == 0) {
        if (ws.ws_xpixel > 0 && ws.ws_ypixel > 0)
            return (float)ws.ws_ypixel / (float)ws.ws_xpixel;
        if (ws.ws_col > 0 && ws.ws_row > 0)
            return 2.0f * (float)ws.ws_row / (float)ws.ws_col;
    }
    /* 不是终端（比如 --ppm 出图）：如果环境变量给了行列数，按 1:2 字格估算 */
    {
        const char *cs = getenv("COLUMNS");
        const char *ls = getenv("LINES");
        int c = cs ? atoi(cs) : 0, r = ls ? atoi(ls) : 0;
        if (c > 0 && r > 0)
            return 2.0f * (float)r / (float)c;
    }
    return 0.5f;
}

int term_size(Term *t)
{
    struct winsize ws;
    int nw = 80, nh = 24;
    int pw = 0, ph = 0;

    if (ioctl(STDOUT_FILENO, TIOCGWINSZ, &ws) == 0) {
        if (ws.ws_col > 0) nw = ws.ws_col;
        if (ws.ws_row > 0) nh = ws.ws_row;
        if (ws.ws_xpixel > 0 && ws.ws_ypixel > 0) {
            /* 终端告诉我们整屏多少像素，除以格数就是每格尺寸 */
            pw = ws.ws_xpixel / nw;
            ph = ws.ws_ypixel / nh;
        }
    }
    int changed = (nw != t->w || nh != t->h || pw != t->px_w || ph != t->px_h);

    t->w = nw;
    t->h = nh;
    t->px_w = pw;
    t->px_h = ph;
    return changed ? 1 : 0;
}

/* 从缓冲区里解出一个按键；返回 -1 表示还没凑够字节 */
static int term_decode(void)
{
    unsigned char c = g_buf[g_pos++];

    if (c != 0x1b)
        return (int)c;

    /* 方向键是 ESC [ A 这样的三字节序列 */
    if (g_pos + 1 < g_len && g_buf[g_pos] == '[') {
        unsigned char k = g_buf[g_pos + 1];
        g_pos += 2;
        switch (k) {
        case 'A': return KEY_UP;
        case 'B': return KEY_DOWN;
        case 'C': return KEY_RIGHT;
        case 'D': return KEY_LEFT;
        default:  return -1;
        }
    }
    return KEY_ESC;
}

int term_read_key(int timeout_ms)
{
    if (g_pos >= g_len) {
        struct pollfd p;
        p.fd     = STDIN_FILENO;
        p.events = POLLIN;
        p.revents = 0;

        int r = poll(&p, 1, timeout_ms);
        if (r <= 0)
            return -1;

        ssize_t n = read(STDIN_FILENO, g_buf, sizeof(g_buf));
        if (n <= 0)
            return -1;
        g_len = (int)n;
        g_pos = 0;
    }
    return term_decode();
}
