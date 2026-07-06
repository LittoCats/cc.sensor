# sensor

传感器数据处理流水线框架，提供**紧凑内存管理**、**有向图处理器调度**与**零拷贝数据传递**能力。适用于 ECoG、加速度计、陀螺仪、磁力计等多通道时序数据的实时处理场景。

## 架构概览

```
┌─────────────────────────────────────────────────────────────┐
│  sensor::context — 有向图处理器流水线运行环境                │
│  ┌──────────┐     ┌──────────┐     ┌──────────┐            │
│  │ Source   │────>│ Filter   │────>│ Sink     │            │
│  │processable│    │processable│    │processable│           │
│  └──────────┘     └──────────┘     └──────────┘            │
│        │                │                                      │
│        └────────>┌──────────┐                                 │
│                  │ Feature  │                                 │
│                  │processable│                                │
│                  └──────────┘                                 │
└─────────────────────────────────────────────────────────────┘
                           │
                           ▼
              ┌────────────────────────┐
              │  sensor::buffer        │
              │  单次分配 · 类型擦除    │
              │  帧优先   · cache line  │
              └────────────────────────┘
```

三大核心组件：

| 组件 | 头文件 | 职责 |
|------|--------|------|
| `buffer` | `<sensor/buffer.h>` | 传感器时序数据的紧凑内存缓冲区（侵入式单块分配） |
| `processable` | `<sensor/processable.h>` | 数据处理节点的纯虚接口，函数式数据流语义 |
| `context` | `<sensor/context.h>` | 管理 `processable` 有向图、生命周期与数据调度 |

可选扩展头：

| 头文件 | 功能 |
|--------|------|
| `<sensor/buffer+scalar.h>` | `frame` 的标量/逐元素算术、行列广播、原地转置 |

---

## sensor::buffer — 内存与类型管理

### 设计特点

- **单次分配**：元数据（buffer 对象）与数据区在连续内存中，一次 `new[]` 完成
- **类型擦除**：通过 `type<T>()` 编译期类型标识支持泛型访问，编码格式 `(sign << 5) | sizeof(T)`
- **零拷贝视图**：通过 `std::span<T>` 提供类型安全的连续数据视图
- **RAII 安全**：基于 `std::shared_ptr` 的自定义删除器管理生命周期
- **缓存友好**：元数据紧邻数据区，按 cache line 对齐，减少 cache miss
- **额外数据区**：支持附加任意字节元数据（`extra()`）

### 内存布局

```
┌──────────────────────────────────────────────────────────────────┐
│ 单个 uint8_t[] 连续内存块                                        │
├───────────────────────┬───┬──────────────────────────┬───────────┤
│ buffer 元数据         │pad│ 数据区（含末尾 padding）  │ extra     │
│ (sizeof(buffer) 字节) │   │ (channels × count × item_size)       │
├───────────────────────┴───┴──────────────────────────┴───────────┤
│ ▲                        ▲                         ▲            │
│ memo (new[])             data_start               extra_start    │
└──────────────────────────────────────────────────────────────────┘
```

数据按**帧优先（Frame-Major）**排列：同一帧内通道连续，跨帧 stride = channels。

```
[Ch0_F0, Ch1_F0, Ch2_F0, ..., Ch0_F1, Ch1_F1, Ch2_F1, ...]
```

访问公式：`sample(frame=i, channel=c) → data[i * channels + c]`

### 快速开始

```cpp
#include <sensor/buffer.h>
using namespace sensor;

// 创建 3 通道、50 帧、起始帧号 100、采样率 1000Hz 的 float 缓冲区
auto buf = buffer::make<float>(1000.0, 3, 100, 50);

// 获取类型安全的可写视图（3 × 50 = 150 个元素）
auto data = buf->view<float>();
data[0] = 1.0f;   // 通道 0，帧 0
data[3] = 2.0f;   // 通道 0，帧 1

// 元数据查询
buf->sample_rate();  // 1000.0
buf->channels();     // 3
buf->stamp();        // 100
buf->count();        // 50
buf->item_size();    // 4 (sizeof(float))
buf->item_type();    // buffer::type<float>()

// 原始字节访问（序列化/网络传输）
auto raw = buf->bytes();
size_t len = raw.size();  // 600 = 3 × 50 × sizeof(float)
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

## buffer::frame — 连续多帧视图

`buffer::operator[]` 返回一段连续帧的**只读视图**（`const frame`）；也可通过 `frame::make<T>()` 创建拥有独立数据区的 `frame`。

```cpp
auto buf = buffer::make<float>(1000.0, 3, 0, 100);

// 取第 10 帧开始的 5 帧（形状 5 × 3）
const auto& f = (*buf)[10, 5];
auto v = f.view<float>();
```

详细用法见 `<sensor/buffer.h>` 内文档。

---

## sensor::processable — 数据处理器纯虚接口

所有数据处理器的抽象基类。子类只需实现 `process()` 方法，专注于单节点逻辑，无需关心调度、线程同步或下游分发。

`processable` 是一个纯虚接口，**不持有任何 context 引用**，不关心由哪个 context 调度自己。类似 `runnable` / `callable` 的概念：只定义处理能力，不定义执行环境。

### 设计语义

```cpp
virtual const buffer process(const buffer& buff) = 0;
```

- **`const buffer`**：输入数据在多个 processable / 多线程间共享，要求下游只读。若需变换数据，processable 应创建新 buffer（函数式数据流语义）。
- **`const shared_ptr`**：返回的引用句柄本身也不可修改，避免意外 `reset`/`reassign`，进一步保证共享数据在多线程环境下的安全性。

### 示例：自定义处理器

```cpp
#include <sensor/context.h>

class filter_proc : public sensor::processable
{
  public:
    const sensor::processable::buffer process(
        const sensor::processable::buffer& buff) override
    {
        auto out = sensor::buffer::make<float>(
            buff->sample_rate(), buff->channels(), buff->stamp(), buff->count());

        auto src = buff->view<float>();
        auto dst = out->view<float>();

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
- 同一 processable 的所有 `process()` 调用保证**串行执行**（由外部调度器以 processable 地址为键实现）
- 采用**调度时快照**策略：已提交任务看到的是提交时刻的拓扑，不受后续改图影响
- 稳态下子任务派发几乎**零锁开销**（版本化 children 缓存）

### 完整示例

```cpp
#include <sensor/context.h>
using namespace sensor;

// 1. 创建上下文（传入调度器；这里用一个简单同步调度器示例）
auto ctx = std::make_shared<context>([](size_t type, auto&& task) {
    task();  // 实际项目中可替换为 relay::dispatch(type, std::move(task))
});

// 2. 创建处理器（processable 不绑定 context，可直接构造）
auto src  = std::make_shared<source_proc>();
auto filt = std::make_shared<filter_proc>();
auto feat = std::make_shared<feature_proc>();
auto sink = std::make_shared<sink_proc>();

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

## buffer+scalar.h — 帧级算术扩展

可选扩展头，提供 `buffer::frame` 的标量/逐元素算术、行列广播与转置。

```cpp
#include <sensor/buffer+scalar.h>

auto a = buffer::frame::make<float>(10, 3);
auto b = buffer::frame::make<float>(1, 3);   // 行向量
auto c = buffer::frame::make<float>(10, 1);  // 列向量

auto r1 = a + b;   // 行广播：每行都加同一组通道系数
auto r2 = a * c;   // 列广播：每列都乘同一时间序列

a.transpose();     // 原地转置
```

---

## 构建

```powershell
# Windows（推荐）
.\build.ps1 -r            # 重新配置并构建 Debug
.\build.ps1 --config Release

# 或直接使用 CMake
cmake -B build -S . -G "Ninja Multi-Config"
cmake --build build --config Release
```

## 安装

本库为头文件-only（header-only）库，安装后会将头文件与 CMake 配置导出到指定目录。

```powershell
# 默认安装到 ../__cc__（可通过 CMAKE_INSTALL_PREFIX 修改）
cmake --install build --config Release

# 或指定自定义安装路径
cmake --install build --config Release --prefix /path/to/install
```

安装内容：

| 路径 | 说明 |
|------|------|
| `<prefix>/include/sensor/context.h` | 流水线上下文 |
| `<prefix>/include/sensor/processable.h` | 处理器纯虚接口 |
| `<prefix>/include/sensor/buffer.h` | 缓冲区与 frame 视图 |
| `<prefix>/include/sensor/buffer+scalar.h` | 帧级算术扩展（可选） |
| `<prefix>/lib/cmake/sensor/sensor-targets.cmake` | 导出 target 定义 |
| `<prefix>/lib/cmake/sensor/sensor-config.cmake` | `find_package(sensor)` 入口 |
| `<prefix>/lib/cmake/sensor/sensor-config-version.cmake` | 版本兼容性检查 |

### 在下游项目中使用

```cmake
find_package(sensor REQUIRED)

target_link_libraries(your_target PRIVATE sensor::context)
```

```cpp
#include <sensor/buffer.h>
#include <sensor/processable.h>
#include <sensor/context.h>
```

## 运行测试

```powershell
.\build.ps1 --config Release
.\build\Release\test.exe
```

## 设计约束

- `channels` ≤ 16384
- `count` < 16384
- `item_size` ≤ 16 字节
- C++23

## 依赖

- C++23
- [doctest](https://github.com/doctest/doctest)（仅测试）