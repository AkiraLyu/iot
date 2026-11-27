# 便捷构建、测试与代码格式化入口封装（底层委托 CMake + Ninja + CTest）
BUILD_DIR ?= build
BUILD_TYPE ?= RelWithDebInfo

.PHONY: all build gen debug release test test_code test_camera run format clean

all: build

# 生成 Ninja 构建系统配置
gen:
	cmake -G Ninja -B $(BUILD_DIR) -S . -DCMAKE_BUILD_TYPE=$(BUILD_TYPE)

# 编译守护进程与测试目标
build: gen
	cmake --build $(BUILD_DIR)

# 调试构建（保留完整调试符号，关闭优化）
debug:
	$(MAKE) BUILD_TYPE=Debug build

# 发布构建（开启优化）
release:
	$(MAKE) BUILD_TYPE=Release build

# 运行完整 CTest 单元与集成测试套件
test: build
	ctest --test-dir $(BUILD_DIR) --output-on-failure -V

# 兼容旧版单独运行编码测试目标
test_code: build
	./$(BUILD_DIR)/test_coder

# 兼容旧版单独运行视觉测试目标
test_camera: build
	./$(BUILD_DIR)/test_camera test/road.jpg

# 启动边缘控制器主程序
run: build
	./$(BUILD_DIR)/iot

# 调用 clang-format 统一格式化全仓源码与头文件
format:
	clang-format -i include/*.h src/*.c src/*.cpp test/*.h test/*.c test/*.cpp

# 清理构建产物与编译器索引缓存
clean:
	rm -rf $(BUILD_DIR) .cache
