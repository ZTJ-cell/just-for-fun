CC      ?= gcc
AR      ?= ar
CFLAGS  ?= -O2 -g -std=c11 -Wall -Wextra -D_POSIX_C_SOURCE=200809L
LDLIBS  := -lm

# 四个子项目，靠头文件互相依赖：
#   world  ←  render  ←  sim  ←  engine
# 编译顺序也按这个来，engine 是唯一生成可执行文件的那个。

# ---- CUDA 是可选的：没有 nvcc 就编成纯 CPU 版，代码里 HAVE_CUDA 没定义，
# ---- 显卡那条路会自动空实现，行为跟以前一模一样。
NVCC      := $(shell command -v nvcc 2>/dev/null)
CUDA_HOME := $(if $(NVCC),$(realpath $(dir $(NVCC))..),)
CUDA_LIB  := $(CUDA_HOME)/lib64

# 想支持的显卡架构。CUDA 13 已经不支持 Maxwell / Pascal 了，
# 所以从 Turing（sm_75）到 Blackwell（sm_120）都在列表里。
# 最后那条 compute_75 是 PTX 兜底：以后出的新卡如果没有对应的 cubin，
# 驱动会拿这份 PTX 现场编出能跑的代码，不用重新编译。
CUDA_ARCHS ?= 75 80 86 89 120
CUDA_GENCODE := $(foreach a,$(CUDA_ARCHS),-gencode arch=compute_$(a),code=sm_$(a)) \
                -gencode arch=compute_75,code=compute_75
# --fmad=false：别把乘加合并成 FMA，这样显卡算出来的数和 CPU 更接近
NVCCFLAGS := -O3 -std=c++17 --fmad=false -Xcompiler -O3 -Xcompiler -fno-strict-aliasing

ifdef NVCC
CFLAGS    += -DHAVE_CUDA
# -lstdc++：kernel 用 nvcc 当 C++ 编，链接时得带上 C++ 运行时
LDLIBS    += -L$(CUDA_LIB) -lcudart -Wl,-rpath,$(CUDA_LIB) -lstdc++
GPU_OBJ   := render/src/render_gpu.o
else
GPU_OBJ   :=
endif

INCS := -Iworld/include -Irender/include -Isim/include -Iengine/include -Irender/src

WORLD_OBJ  := world/src/world.o world/src/city.o
RENDER_OBJ := render/src/render.o render/src/raster_setup.o
SIM_OBJ    := sim/src/sim.o
ENGINE_OBJ := engine/src/main.o engine/src/engine.o engine/src/term.o engine/src/hud.o

.PHONY: all clean info
all: game

info:
	@echo "CC      = $(CC)"
	@echo "NVCC    = $(if $(NVCC),$(NVCC)，架构 $(CUDA_ARCHS),未找到)"
	@echo "CUDA_LIB= $(CUDA_LIB)"

# 世界模型库：三维字符数组、材质表、地形生成
world/libworld.a: $(WORLD_OBJ)
	$(AR) rcs $@ $^

# 渲染库：射线步进、着色、字符/方块输出（CPU 和 CUDA 共用 raster.h）
render/librender.a: $(RENDER_OBJ) $(GPU_OBJ)
	$(AR) rcs $@ $^

# 主引擎：可执行文件
# 空战模拟库：飞机运动/武器/AI/地面目标
sim/libsim.a: $(SIM_OBJ)
	$(AR) rcs $@ $^

game: $(ENGINE_OBJ) sim/libsim.a render/librender.a world/libworld.a
	$(CC) $(CFLAGS) -rdynamic -o $@ $(ENGINE_OBJ) sim/libsim.a render/librender.a world/libworld.a $(LDLIBS)

%.o: %.c
	$(CC) $(CFLAGS) $(INCS) -c $< -o $@

render/src/render_gpu.o: render/src/render_gpu.cu
	$(NVCC) $(NVCCFLAGS) $(INCS) -c $< -o $@

clean:
	rm -f $(WORLD_OBJ) $(RENDER_OBJ) $(SIM_OBJ) $(ENGINE_OBJ) $(GPU_OBJ) \
	      world/libworld.a render/librender.a sim/libsim.a game

# 头文件改动后自动重编，省得手动 make clean
$(WORLD_OBJ):  world/include/world.h
$(RENDER_OBJ): render/include/render.h world/include/world.h \
               render/src/raster.h render/src/raster_setup.h
$(SIM_OBJ):    sim/include/sim.h world/include/world.h render/include/render.h
$(ENGINE_OBJ): engine/include/engine.h engine/include/term.h engine/include/hud.h \
               sim/include/sim.h render/include/render.h world/include/world.h
render/src/render_gpu.o: render/include/render.h world/include/world.h \
               render/src/raster.h render/src/raster_setup.h
