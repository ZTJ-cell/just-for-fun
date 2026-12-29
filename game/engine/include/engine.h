#ifndef ENGINE_H
# define ENGINE_H

/* 主引擎：解析命令行、生成世界、驱动相机和主循环。
 * 它不关心世界长什么样（world 库负责），也不关心一个像素怎么算出来
 * （render 库负责），只负责把两边和终端接起来。 */
int engine_main(int argc, char **argv);

#endif
