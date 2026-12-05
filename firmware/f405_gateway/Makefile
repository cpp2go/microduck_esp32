# STM32F405 网关 — 主机联调 +（可选）ARM 固件
#
#   make test          # 协议 / S288 编解码 + host smoke（无需交叉编译器）
#   make firmware      # 需 arm-none-eabi-gcc 与 STM32 HAL（见 CubeMX/README.md）
#
ROOT := $(abspath .)
BUILD := $(ROOT)/build
INC := -I$(ROOT)/include

CC ?= gcc
CFLAGS ?= -std=c11 -O2 -Wall -Wextra -Werror -DF405_HOST_SIM
LDFLAGS_HOST ?= -lm

CORE_SRCS := \
	src/f405_proto.c \
	src/s288_codec.c \
	src/s288_bus.c \
	src/imu_icm42688.c \
	src/vl53.c \
	src/gateway.c

HOST_HAL := src/board_hal_host.c

.PHONY: all test clean firmware dirs

all: test

dirs:
	@mkdir -p $(BUILD)

$(BUILD)/proto_test: host_test/proto_test.c src/f405_proto.c | dirs
	$(CC) $(CFLAGS) $(INC) -o $@ host_test/proto_test.c src/f405_proto.c $(LDFLAGS_HOST)

$(BUILD)/s288_codec_test: host_test/s288_codec_test.c src/s288_codec.c | dirs
	$(CC) $(CFLAGS) $(INC) -o $@ host_test/s288_codec_test.c src/s288_codec.c $(LDFLAGS_HOST)

$(BUILD)/host_smoke: src/main.c $(CORE_SRCS) $(HOST_HAL) | dirs
	$(CC) $(CFLAGS) $(INC) -o $@ src/main.c $(CORE_SRCS) $(HOST_HAL) $(LDFLAGS_HOST)

test: $(BUILD)/proto_test $(BUILD)/s288_codec_test $(BUILD)/host_smoke
	$(BUILD)/proto_test
	$(BUILD)/s288_codec_test
	$(BUILD)/host_smoke

# --- 可选：交叉编译（需本机工具链与 HAL）---
ARM_CC ?= arm-none-eabi-gcc
ARM_CFLAGS ?= -std=c11 -O2 -Wall -Wextra -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
	-DF405_USE_STM32_HAL -DSTM32F405xx
HAL_ROOT ?= $(ROOT)/CubeMX/Drivers
CMSIS_ROOT ?= $(ROOT)/CubeMX/Drivers/CMSIS
ARM_INC := $(INC) -I$(ROOT)/CubeMX/Core/Inc -I$(HAL_ROOT)/STM32F4xx_HAL_Driver/Inc \
	-I$(CMSIS_ROOT)/Device/ST/STM32F4xx/Include -I$(CMSIS_ROOT)/Include

FW_SRCS := $(CORE_SRCS) src/board_hal_stm32.c src/main.c

firmware:
	@command -v $(ARM_CC) >/dev/null || { echo "缺少 $(ARM_CC)；请先 make test，或安装工具链并按 CubeMX/README.md 接 HAL"; exit 1; }
	@test -d $(HAL_ROOT)/STM32F4xx_HAL_Driver || { echo "缺少 HAL：请按 CubeMX/README.md 生成/放置 Drivers"; exit 1; }
	@mkdir -p $(BUILD)/fw
	@echo "ARM 工程骨架就绪；请在 Cube 工程中编入 App 源文件，或在此扩展链接脚本与启动文件。"
	@echo "FW_SRCS=$(FW_SRCS)"
	@echo "示例: $(ARM_CC) $(ARM_CFLAGS) $(ARM_INC) -c src/f405_proto.c -o $(BUILD)/fw/f405_proto.o"

clean:
	rm -rf $(BUILD)
