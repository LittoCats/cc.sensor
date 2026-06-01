# sensor::buffer

传感器数据的高性能紧凑内存缓冲区，采用侵入式分配（intrusive allocation）策略，适用于加速度计、陀螺仪、磁力计等多通道时序数据场景。

## 设计特点

- **单次分配**：元数据（buffer 对象）与数据区在连续内存中，一次 `new[]` 分配完成
- **类型擦除**：通过 `type<T>()` 编译期类型标识支持泛型访问，编码格式 `(sign << 5) | sizeof(T)`
- **零拷贝视图**：通过 `std::span<T>` 提供类型安全的连续数据视图
- **RAII 安全**：基于 `std::shared_ptr` 的自定义删除器管理生命周期
- **缓存友好**：元数据（48 字节）在一个 cache line（64 字节）内，数据区紧随其后

## 内存布局

```
┌──────────────────────────────────────────────────────────────────┐
│ 单个 uint8_t[] 连续内存块                                        │
├───────────────────────┬──────────────────────────────────────────┤
│ buffer 元数据         │ 数据区（含末尾 16B 对齐 padding）         │
│ (48 字节)             │ (channels × count × item_size)           │
├───────────────────────┴──────────────────────────────────────────┤
│ ▲                    ▲                                           │
│ memo (new[])         m_buff = memo + sizeof(buffer)              │
└──────────────────────────────────────────────────────────────────┘
```

数据按**通道优先**排列：`[Ch0_F0, Ch0_F1, ..., Ch0_Fn, Ch1_F0, ..., ChN_Fn]`

## 快速开始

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

## API 概览

### 工厂方法

| 方法 | 说明 |
|------|------|
| `buffer::make<T>(rate, channels, stamp, count)` | 类型推导版本 |
| `buffer::make(type, rate, channels, stamp, count)` | 显式类型版本 |

### 元数据访问器

| 方法 | 返回类型 | 说明 |
|------|---------|------|
| `sample_rate()` | `double` | 采样率（Hz），-1 表示无固定采样率 |
| `channels()` | `size_t` | 数据通道数 |
| `stamp()` | `size_t` | 起始帧序号 |
| `count()` | `size_t` | 帧组数量 |
| `item_size()` | `size_t` | 元素字节大小（从 `item_type` 低 5 位派生） |
| `item_type()` | `size_t` | 类型标识编码 |

### 数据访问

| 方法 | 说明 |
|------|------|
| `span<T>()` | 可写 `std::span<T>` 视图 |
| `span<T>() const` | 只读 `std::span<const T>` 视图 |
| `bytes()` | 数据区原始字节指针 |
| `length()` | 有效数据字节长度 |

### 类型编码

通过 `buffer::type<T>()` 获取编译期类型标识，编码格式：`(sign << 5) | (sizeof(T) & 0x1f)`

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

## 构建

```bash
cmake -B build -G "Visual Studio 17 2022"
cmake --build build --config Release
```

## 运行测试

```bash
build\Release\test.exe
```

## 参数约束

- `channels` ≤ 16384
- `count` < 16384
- `item_size` ≤ 16 字节

## 依赖

- C++23
- [doctest](https://github.com/doctest/doctest)（仅测试）