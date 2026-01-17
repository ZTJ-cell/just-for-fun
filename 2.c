#include <stdlib.h>
#include <time.h>
#include <stdio.h>
#include <termios.h>
#include <unistd.h>
#include <signal.h>
#include <fcntl.h>
#define _GNU_SOURCE
static struct termios oldt, newt;
volatile sig_atomic_t keep_running = 1;
/* 进入原始模式：关闭回显、关闭规范模式，最小读取 1 字节 */
void set_raw_mode(void)
{
    tcgetattr(STDIN_FILENO, &oldt); /* 备份原设置 */
    newt = oldt;
    newt.c_lflag &= ~(ICANON | ECHO); /* 关闭规范模式和回显 */
    newt.c_cc[VMIN] = 1; /* 读最少 1 字节就返回 */
    newt.c_cc[VTIME] = 0;
    tcsetattr(STDIN_FILENO, TCSANOW, &newt);
}
/* 恢复原来的终端设置 */
void restore_mode(void)
{
    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
}
void handle_sigint(int sig) 
{
    keep_running = 0;
}
int input(void)
{
    int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);
    int c =getchar();
    if (c == 'q') 
    return 5; /* 退出 */
    if (c == 0x1B)  /* 可能是方向键的开头 */
    {
        c = getchar();
        if (c == '[') /* 确实是方向键 */
        {
            c = getchar();
        }
    }
    fcntl(STDIN_FILENO, F_SETFL, flags);
    switch (c) /* 第三个字节决定方向 */
    { 
    case 'A': return 1;
    case 'B': return 2;
    case 'C': return 3; 
    case 'D': return 4; 
    }
}
int rand_time_nember()
{
    return rand() % 10;
}
int zzz(int z[20])
{
    int a;
    a=rand_time_nember();
    for ( int i = 0; i < 10; i++)
    {
        z[2*i]=1;
    }
    z[2*a]=2;
}
int car(int c[20],int x)
{
    int j=0;
    if(x==4 || x==3)
    {
        for ( int i = 0; i < 10; i++)
        {
            if (c[2*i] == 2)
            {
                j=i;
            }
        }
        if (j == 0)
        {
            if(x==3)
            {
                c[2*j]=1;
                c[2*j+2]=2;
            }
        }
        if(j == 9)
        {
            if(x==4)
            {
                c[2*j]=1;
                c[2*j-2]=2;
            }
        }
        if (j>0 && j<9)
        {
            if (x==3)
            {
                c[2*j]=1;
                c[2*j+2]=2;
            }
            else if (x==4)
            {
                c[2*j]=1;
                c[2*j-2]=2;
            }
        }
    }
}
int initalize (int s[20][30], int c[20])
{
    for ( int j = 0; j < 30; j++)
    {
        for ( int i = 0; i < 10; i++)
        {
            s[2*i+1][j]=0;
            s[2*i][j]=1;
        }
    }
    for ( int i = 0; i < 10; i++)
    {
        c[2*i]=1;
        c[2*i+1]=0;
    }
    c[0]=2;
}
int store (int z[20],int s[20][30])
{
    for ( int j = 28; j >= 0; j--)
    {
        for (int i = 0; i < 20; i++)
        {
            s[i][j+1]=s[i][j];
            s[i][0]=z[i];
        }
    }
}
void outputs(int s[20][30])
{
    for ( int j = 0; j < 30; j++)
    {
        for ( int i = 0; i < 20; i++)
            {
                if( s[i][j] == 1)
                printf(" ");
                else if ( s[i][j] == 2)
                printf("O");
                else if ( s[i][j] == 0)
                printf("|");
            }
    printf("\n");
    }
}
void outputc(int c[20])
{
    for ( int i = 0; i < 20; i++)
    {
        if ( c[i] == 1)
        printf(" ");
        if ( c[i] == 0)
        printf("|");
        else if ( c[i] == 2)
        printf("A");
    }
}
int game(int c[20],int s[20][30])
{
    
}
int main(void)
{
    signal(SIGINT, handle_sigint); // 1. 注册信号处理函数
    set_raw_mode();
    int c[20]={0};
    int z[20] = {0};
    int s[20][30]={0};
    int x = 1;
    int i = 0;
    int j = 0;
    initalize(s,c);
    while (keep_running)
    {
        if (x == 5) break;
        if (i == 20)
        {
        i =0;
        zzz(z);
        store(z,s);
        printf("%d",j);
        }
        outputs(s);
        x = input();
        car(c,x);
        outputc(c);

        printf("\n");
        usleep(50000);
        system("clear");
        i++;
        j++;
    }
    restore_mode();
}
//srand((unsigned)time(NULL)); 
            // zzz(z);
            // store(z,s);
            // output(s);
            // sleep(1);
