#include "engine.h"

/* 真正的入口只做一件事：把控制权交给引擎 */
int main(int argc, char **argv)
{
    return engine_main(argc, argv);
}
