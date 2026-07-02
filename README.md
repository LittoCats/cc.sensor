# sensor

传感器数据处理流水线框架，提供**紧凑内存管理**、**有向图处理器调度**与**零拷贝数据传递**能力。适用于加速度计、陀螺仪、磁力计等多通道时序数据的实时处理场景。

## 架构概览

```
┌─────────────────────────────────────────────────────────────┐
│  sensor::context — 有向图处理器流水线运行环境                │
│  ┌──────────┐     ┌──────────┐     ┌──────────┐            │
│  │ Source   │────>│ Filter   │────>│ Sink     │            │
│  │ Processor│     │ Processor│     │ Processor│            │
│  └──────────┘     └──────────┘     └──────────┘            │
│        │                │                                      │
│        └────────>┌──────────┐                                 │
│                  │ Feature  │                                 │
│                  │ Extractor│                                 │
│                  └──────────┘                                 │
└─────────────────────────────────────────────────────────────┘
                           │
                           ▼
              ┌────────────────────────┐
              │  sensor::buffer        │
              │  单次分配 · 类型擦除    │
              │  通道优先 · 16B 对齐    │
              └────────────────────────┘
```

三大核心组件：

| 组件 | 职责 |
|------|------|
| `buffer` | 传感器时序数据的紧凑内存缓冲区（侵入式单块分配） |
| `processable` | 数据处理节点的抽象接口，函数式数据流语义 |
| `context` | 管理 processable 有向图、生命周期与数据调度 |

---

## sensor::buffer — 内存与类型管理

### 设计特点

- **单次分配**：元数据（buffer 对象）与数据区在连续内存中，一次 `new[]` 完成
- **类型擦除**：通过 `type<T>()` 编译期类型标识支持泛型访问，编码格式 `(sign << 5) | sizeof(T)`
- **零拷贝视图**：通过 `std::span<T>` 提供类型安全的连续数据视图
- **RAII 安全**：基于 `std::shared_ptr` 的自定义删除器管理生命周期
- **缓存友好**：元数据紧邻数据区，减少 cache miss

### 内存布局

```
┌──────────────────────────────────────────────────────────────────┐
│ 单个 uint8_t[] 连续内存块                                        │
├───────────────────────┬───┬──────────────────────────────────────┤
│ buffer 元数据         │pad│ 数据区（含末尾 16B 对齐 padding）     │
│ (sizeof(buffer) 字节) │   │ (channels × count × item_size)       │
├───────────────────────┴───┴──────────────────────────────────────┤
│ ▲                        ▲                                       │
│ memo (new[])             m_buff = align_up(memo+sizeof(buffer),16)│
└──────────────────────────────────────────────────────────────────┘
```

数据按**通道优先**排列：`[Ch0_F0, Ch0_F1, ..., Ch0_Fn, Ch1_F0, ..., ChN_Fn]`

### 快速开始

```cpp
#include "sensor/context.h"
using namespace sensor;

// 创建 3 通道、50 帧、起始帧号 100、采样率 1000Hz 的 float 缓冲区
auto buf = buffer::make<float>(1000.0, 3, 100, 50);

// 获取类型安全的可写视图（150 个元素）
auto data = buf->span<float>();
data[0]  = 1.0f;   // 通道 0，帧 0
data[50] = 2.0f;   // 通道 1，帧 0

// 元数据查询
buf->sample_rate();  // 1000.0
buf->channels();     // 3
buf->stamp();        // 100
buf->count();        // 50
buf->item_size();    // 4 (sizeof(float))
buf->item_type();    // buffer::type<float>()

// 原始字节访问（序列化/网络传输）
const uint8_t* raw = buf->bytes();
size_t len         = buf->length();  // 600 = 3 × 50 × sizeof(float)
```

### 类型编码

通过 `buffer::type<T>()` 获取编译期类型标识：

| 类型 | 编码值 |
|------|--------|
| `float` | 0x04 |
| `double` | 0x08 |
| `int8_t` | 0x21 |
| `int16_t` | 0x22 |
| `int32_t` | 0x24 |
| `int64_t` | 0x28 |
| `uint8_t` | 0x41 |
| `uint16_t` | 0x42 |
| `uint32_t` | 0x44 |
| `uint64_t` | 0x48 |

---

## sensor::processable — 数据处理器

所有数据处理器的抽象基类。子类只需实现 `process()` 方法，专注于单节点逻辑，无需关心调度、线程同步或下游分发。

### 设计语义

```cpp
virtual const std::shared_ptr<const buffer> process(
    const std::shared_ptr<const buffer>& buff) = 0;
```

- **`const buffer`**：输入数据在多个 processable / 多线程间共享，要求下游只读。若需变换数据，processable 应创建新 buffer（函数式数据流语义）。
- **`const shared_ptr`**：返回的引用句柄本身也不可修改，避免意外 reset/reassign，进一步保证共享数据在多线程环境下的安全性。

### 示例：自定义处理器

```cpp
class filter_proc : public processable
{
  public:
    explicit filter_proc(const std::shared_ptr<context>& ctx) : processable(ctx) {}

    const std::shared_ptr<const buffer> process(
        const std::shared_ptr<const buffer>& buff) override
    {
        // 创建输出 buffer（函数式：不修改输入）
        auto out = buffer::make<float>(
            buff->sample_rate(), buff->channels(), buff->stamp(), buff->count());

        auto src = buff->span<float>();
        auto dst = out->span<float>();

        for (size_t i = 0; i < src.size(); ++i)
            dst[i] = src[i] * 0.5f;  // 衰减滤波

        return out;
    }
};
```

---

## sensor::context — 流水线运行环境

管理一组 `processable` 实例，形成**入度 ≤ 1、出度任意**的有向处理图。支持 fan-out（广播到多个下游），禁止隐式 fan-in（合并需由专用 merge processable 实现）。

### 图模型约束

| 约束 | 说明 |
|------|------|
| 入度 ≤ 1 | 每个 processable 最多一个上游 |
| 出度任意 | 每个 processable 可有任意多个下游 |
| start 后冻结 | `start()` 后 `connect` / `disconnect` 返回 `false`，图结构不再变更 |
| 孤立节点移除 | `disconnect` 后无上下游的节点自动从 context 中移除 |

### 调度语义

- `schedule(proc, buff)` 将数据提交给指定 processable，自动驱动下游链式执行
- 同一 processable 的所有 `process()` 调用保证**串行执行**（通过 relay 同键亲和调度）
- 采用**调度时快照**策略：已提交任务看到的是提交时刻的拓扑，不受后续改图影响
- 稳态下子任务派发几乎**零锁开销**（版本化 children 缓存）

### 完整示例

```cpp
#include "sensor/context.h"
using namespace sensor;

// 1. 创建上下文（传入 relay 调度器）
auto ctx = context::make([](size_t type, auto&& task) {
    relay::dispatch(type, std::move(task));
});

// 2. 创建处理器
auto src   = std::make_shared<source_proc>(ctx);
auto filt  = std::make_shared<filter_proc>(ctx);
auto feat  = std::make_shared<feature_proc>(ctx);
auto sink  = std::make_shared<sink_proc>(ctx);

// 3. 构建处理图（start 前完成）
ctx->connect(src, filt);
ctx->connect(filt, feat);
ctx->connect(feat, sink);

// 4. 启动流水线
ctx->start();

// 5. 提交数据（自动驱动下游链式执行）
auto buf = buffer::make<float>(1000.0, 3, 0, 100);
ctx->schedule(src.get(), buf);
```

---

## 构建

```bash
cmake -B build -G "Visual Studio 17 2022"
cmake --build build --config Release
```

## 安装

本库为头文件-only（header-only）库，安装后会将头文件与 CMake 配置导出到指定目录。

```bash
# 默认安装到 ../__cc__（可通过 CMAKE_INSTALL_PREFIX 修改）
cmake --install build --config Release

# 或指定自定义安装路径
cmake --install build --config Release --prefix /path/to/install
```

安装内容：

| 路径 | 说明 |
|------|------|
| `<prefix>/include/sensor/context.h` | 唯一公共头文件 |
| `<prefix>/lib/cmake/sensor/sensor-targets.cmake` | 导出 target 定义 |
| `<prefix>/lib/cmake/sensor/sensor-config.cmake` | `find_package(sensor)` 入口 |
| `<prefix>/lib/cmake/sensor/sensor-config-version.cmake` | 版本兼容性检查 |

### 在下游项目中使用

```cmake
find_package(sensor REQUIRED)

target_link_libraries(your_target PRIVATE sensor::context)
```

```cpp
#include "sensor/context.h"
```

## 运行测试

```bash
build\Release\test.exe
```

## 设计约束

- `channels` ≤ 16384
- `count` < 16384
- `item_size` ≤ 16 字节
- C++23

## 依赖

- C++23
- [doctest](https://github.com/doctest/doctest)（仅测试）
