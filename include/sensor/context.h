/**
 * @author      : 程巍巍 (littocats@gmail.com)
 * @file        : context
 * @created     : Friday May 15, 2026 16:38:13
 *
 * @uuid        : 9cfdd2392f4d8814ed98884348ad3a92
 */

#ifndef SENSOR_CONTEXT_H
#define SENSOR_CONTEXT_H

#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <shared_mutex>
#include <span>
#include <type_traits>
#include <unordered_map>
#include <vector>

namespace sensor
{

class context;

/**
 * @class buffer
 * @brief 传感器数据的紧凑内存缓冲区，采用侵入式分配（intrusive allocation）策略
 *
 * ============================================================================
 *  一、设计目标
 * ============================================================================
 * 为传感器时序数据提供高性能、缓存友好的内存管理方案。典型场景如加速度计、
 * 陀螺仪、磁力计等多通道传感器，每个通道以固定采样率持续产生数据。
 *
 * 【核心需求】
 * - 单次分配：元数据（buffer 对象）与数据（原始字节）在连续内存中
 * - 类型擦除：通过编译期类型标识（type<T>()）支持泛型访问
 * - 零拷贝视图：通过 std::span<T> 提供类型安全的连续数据视图
 * - RAII 安全：使用 std::shared_ptr 的自定义删除器管理生命周期
 *
 *
 * ============================================================================
 *  二、内存布局
 * ============================================================================
 * 整个 buffer 通过 placement new 分配在单一的 uint8_t[] 数组上，布局如下：
 *
 * ┌──────────────────────────────────────────────────────────────────────────┐
 * │ 单个 uint8_t[] 连续内存块                                                │
 * ├───────────────────────┬───┬──────────────────────────────────────────────┤
 * │ buffer 元数据         │pad│ 数据区（含末尾 padding）                      │
 * │ (sizeof(buffer) 字节) │   │ (channels × count × item_size，按 16B 对齐)  │
 * ├───────────────────────┴───┴──────────────────────────────────────────────┤
 * │ ▲                        ▲                                             │
 * │ memo (new[])             m_buff = align_up(memo + sizeof(buffer), 16)    │
 * └──────────────────────────────────────────────────────────────────────────┘
 *
 * 【数据区排列】
 * 数据按"通道优先"方式连续排列，每个通道内按帧顺序存储：
 *
 *   [Ch0_F0, Ch0_F1, ..., Ch0_Fn, Ch1_F0, Ch1_F1, ..., ChN_Fn]
 *   ├── count 个元素 ──┤├── count 个元素 ───┤
 *   ├───── channels × count 个元素 ─────────┤
 *
 *
 * ============================================================================
 *  三、生命周期管理
 * ============================================================================
 * ┌──────────────────────────────────────────────────────────────────────────┐
 * │  1. 分配：new uint8_t[bytes] 分配原始内存                                │
 * │  2. 构造：placement new 在原始内存上构造 buffer 对象                     │
 * │  3. 使用：shared_ptr 管理引用计数                                        │
 * │  4. 释放：自定义删除器 delete[] 原始内存                                 │
 * └──────────────────────────────────────────────────────────────────────────┘
 *
 * 【为什么不用 vector / unique_ptr<T[]>？】
 * - 减少内存碎片：一次分配替代两次（元数据 + 数据分离的分配）
 * - 缓存局部性：访问元数据后立即访问数据，减少 cache miss
 * - 原子性：分配或失败整体成功/失败，不存在部分构造状态
 *
 *
 * ============================================================================
 *  四、使用示例
 * ============================================================================
 * @code
 * // 创建一个 3 通道、50 帧、起始帧号 100、采样率 1000Hz 的 float 缓冲区
 * auto buff = buffer::make<float>(1000.0, 3, 100, 50);
 *
 * // 获取类型安全的视图（channels × count = 3 × 50 = 150 个元素）
 * auto data = buff->span<float>();
 * data[0] = 1.0f;    // 通道 0，帧 0
 * data[1] = 2.0f;    // 通道 0，帧 1
 * data[50] = 3.0f;   // 通道 1，帧 0
 *
 * // 按字节访问（常用于序列化/网络传输）
 * const uint8_t* raw = buff->bytes(); // 数据区首地址
 * size_t len         = buff->length(); // 600 = 3 × 50 × sizeof(float)
 *
 * // 查询元数据
 * double rate = buff->sample_rate();  // 1000.0
 * size_t ch   = buff->channels();     // 3
 * size_t seq  = buff->stamp();        // 100 （起始帧序号）
 * size_t n    = buff->count();        // 50  （帧组数量）
 * size_t id   = buff->item_type();    // type<float>()
 * @endcode
 */
class buffer final
{
    /**
     * @brief 私有构造函数，仅由静态工厂方法 make() 通过 placement new 调用
     *
     * 构造函数仅初始化元数据字段，不分配独立的数据内存。
     * 数据区指针 m_buff 由 make() 计算并传入，通常为 16B 对齐地址。
     *
     * @param type        编译期类型标识（type<T>() 的返回值，低 5 位包含元素字节大小）
     * @param sample_rate 采样率（Hz），-1 表示无固定采样率
     * @param channels    数据通道数
     * @param stamp       缓冲区中第一帧的帧序号
     * @param count       批次帧组数量
     * @param data_ptr    数据区起始指针（由 make() 保证 16B 对齐）
     */
    buffer(size_t type, double sample_rate, size_t channels, size_t stamp, size_t count, uint8_t* data_ptr) noexcept
        : m_sample_rate(sample_rate), m_channels(channels), m_stamp(stamp), m_count(count), m_type(type), m_buff(data_ptr)
    {
    }

  public:
    /**
     * @brief 创建传感器数据缓冲区的工厂方法（显式类型参数版本）
     *
     * 这是核心工厂方法，执行"单次分配 + placement new"策略：
     * 1. 校验参数约束：channels <= 16384, count < 16384, item_size <= 16
     * 2. 计算所需总内存：sizeof(buffer) + padding + aligned_data
     *    （padding 用于保证数据区 16B 对齐，aligned_data 为数据区按 16B 上对齐后的大小）
     * 3. 分配对齐的连续内存块
     * 4. 在内存块头部 placement new 构造 buffer 对象
     * 5. 利用自定义删除器包装为 std::shared_ptr
     *
     * 【参数约束】
     * - channels  <= 16384 ：通道数上限
     * - count     <  16384 ：帧组数上限
     * - item_size <= 16    ：单个元素字节大小上限（含 16 字节，如 int64_t[2]）
     *
     * 【异常安全保证】
     * - 参数校验仅在 Debug 模式下通过 assert 进行；Release 构建不做运行时检查
     * - 内存分配失败时，new 抛出 std::bad_alloc
     * - buffer 构造函数为 noexcept，不会在 placement new 阶段抛出
     *
     * 【自定义删除器说明】
     * std::shared_ptr<buffer>(buff, [memo](buffer*) { delete[] memo; })
     * 当引用计数归零时，不直接 delete buff（placement new 构造的对象不能单独 delete），
     * 而是 delete[] 整个原始内存块 memo，同时释放元数据区和数据区。
     *
     * @param item_type   编译期类型标识，由 type<T>() 生成（低 5 位包含元素字节大小）
     * @param sample_rate 采样率，单位 Hz。-1 表示无固定采样率
     * @param channels    数据通道数，必须 <= 16384
     * @param stamp       缓冲区中第一帧的帧序号
     * @param count       批次帧组数量，必须 < 16384
     * @return std::shared_ptr<buffer> 管理 buffer 生命周期的共享指针
     */
    static std::shared_ptr<buffer> make(size_t item_type, double sample_rate, size_t channels, size_t stamp, size_t count)
    {
        auto item_size = item_type & 0x1f;

        // Debug-only 参数校验
        assert(channels <= 16384 && count < 16384 && item_size <= 16 &&
               "buffer::make: channels <= 16384, count < 16384, item_size <= 16 required");

        auto data_bytes   = channels * count * item_size;
        auto aligned_data = (data_bytes + 15) & ~size_t(15); // 数据区按 16B 对齐，允许末尾安全批量读写
        auto bytes        = sizeof(buffer) + 15 + aligned_data; // 预留对齐 padding
        auto memo         = new uint8_t[bytes];

        // 计算 16B 对齐的数据区起始地址
        uint8_t* data_ptr = memo + sizeof(buffer);
        auto misalign = reinterpret_cast<uintptr_t>(data_ptr) % 16;
        if (misalign != 0) data_ptr += (16 - misalign);

        auto buff = new (memo) buffer(item_type, sample_rate, channels, stamp, count, data_ptr);

        // buffer 为 trivial 类型，无需显式调用析构函数
        return {buff, [memo](buffer*) { delete[] memo; }};
    }

    /**
     * @brief 创建传感器数据缓冲区的工厂方法（类型自动推导版本）
     *
     * 便捷包装器，自动从类型 T 推导模板参数：
     * - item_type ← type<T>()   （编译期类型编码）
     * - item_size ← sizeof(T)   （元素字节大小）
     *
     * @tparam T 数据元素类型（如 float, int16_t, int32_t, double 等算术类型）
     * @param sample_rate 采样率，单位 Hz
     * @param channels    数据通道数
     * @param stamp       缓冲区中第一帧的帧序号
     * @param count       批次帧组数量
     * @return std::shared_ptr<buffer> 管理 buffer 生命周期的共享指针
     */
    template <class T>
        requires std::is_arithmetic_v<T>
    static std::shared_ptr<buffer> make(double sample_rate, size_t channels, size_t stamp, size_t count)
    {
        return make(type<T>(), sample_rate, channels, stamp, count);
    }

    /**
     * @brief 获取数据区的只读类型安全连续视图
     *
     * 将内部原始字节指针 m_buff 重新解释为 const T*，并包装为 std::span<const T>。
     * span 的大小为 count() × channels() 个元素。
     *
     * 【数据排列约定】
     * 数据按"通道优先"顺序存储（row-major）：
     *   [Ch0_F0, Ch0_F1, ..., Ch0_Fn, Ch1_F0, ..., ChN_Fn]
     *
     * 【安全保证】
     * - Debug-only：通过 assert 检查 T 与构造时的类型是否匹配。
     * - Release 不做运行时检查，调用方须保证类型一致，否则行为未定义。
     *
     * @tparam T 期望的数据元素类型
     * @return std::span<const T> 数据区的只读连续视图
     */
    template <class T>
        requires std::is_arithmetic_v<T>
    std::span<const T> span() const noexcept
    {
        // Debug-only 类型校验
        assert(m_type == type<T>() && "span<T>(): type mismatch, T does not match the buffer's element type");
        return {reinterpret_cast<const T*>(m_buff), m_count * m_channels};
    }

    /**
     * @brief 获取数据区的可写类型安全连续视图
     *
     * 非 const 版本，返回可写的 std::span<T>。
     *
     * 【安全保证】
     * - Debug-only：通过 assert 检查 T 与构造时的类型是否匹配。
     * - Release 不做运行时检查，调用方须保证类型一致，否则行为未定义。
     *
     * @tparam T 期望的数据元素类型
     * @return std::span<T> 数据区的可写连续视图
     */
    template <class T>
        requires std::is_arithmetic_v<T>
    std::span<T> span() noexcept
    {
        // Debug-only 类型校验
        assert(m_type == type<T>() && "span<T>(): type mismatch, T does not match the buffer's element type");
        return {reinterpret_cast<T*>(m_buff), m_count * m_channels};
    }

    /** @brief 获取采样率（Hz）。返回 -1 表示无固定采样率。 */
    double sample_rate() const noexcept { return m_sample_rate; }
    /** @brief 获取数据通道数量 */
    size_t channels() const noexcept { return m_channels; }
    /** @brief 获取第一帧的帧序号 */
    size_t stamp() const noexcept { return m_stamp; }
    /** @brief 获取批次帧组数量 */
    size_t count() const noexcept { return m_count; }
    /** @brief 获取每个数据元素的字节大小（即 sizeof(T)），从 item_type 低 5 位派生 */
    size_t item_size() const noexcept { return m_type & 0x1f; }
    /**
     * @brief 获取数据元素的编译期类型标识
     *
     * 返回值由 type<T>() 生成，采用紧凑编码：(sign << 5) | (sizeof(T) & 0x1f)。
     * 仅适用于算术类型，可覆盖所有常见数值类型（int8~int64, float, double）。
     *
     * @code
     * if (buff->item_type() == buffer::type<float>()) {
     *     auto view = buff->span<float>();
     *     // 安全地处理 float 数据...
     * }
     * @endcode
     *
     * @return size_t 类型标识编码值
     */
    size_t item_type() const noexcept { return m_type; }

    /**
     * @brief 获取数据区首地址（只读）
     *
     * 适用于序列化、网络传输等按字节拷贝的场景。
     *
     * @return const uint8_t* 数据区起始地址
     */
    const uint8_t* bytes() const noexcept { return m_buff; }

    /**
     * @brief 获取数据区首地址（可写）
     *
     * @return uint8_t* 数据区起始地址
     */
    uint8_t* bytes() noexcept { return m_buff; }

    /**
     * @brief 获取数据区的有效字节长度
     *
     * 等于 channels × count × item_size。注意：实际分配长度按 16B 向上对齐，
     * 因此 bytes() 起始的连续可用内存可能大于返回值，但业务逻辑应以该长度为准。
     *
     * @return size_t 有效数据字节长度
     */
    size_t length() const noexcept { return m_channels * m_count * item_size(); }

  private:
    /**
     * @name 元数据字段
     *
     * 所有元数据在构造时通过 placement new 一次初始化，之后只读。
     * 这些字段与数据区位于同一连续内存块，提供优异的缓存局部性。
     */
    ///@{
    double   m_sample_rate;    ///< 采样率（Hz）。-1 表示无固定采样率
    size_t   m_channels;       ///< 数据通道数（如加速度计三轴为 3）
    size_t   m_stamp;          ///< 缓冲区中第一帧的帧序号
    size_t   m_count;          ///< 批次帧组数量
    size_t   m_type;           ///< 编译期类型标识（type<T>() 的编码值，低 5 位包含元素字节大小）
    uint8_t* m_buff = nullptr; ///< 数据区起始指针，由 make() 保证 16B 对齐
                               ///@}

  public:
    /**
     * @brief 返回算术类型的紧凑编译期标识
     *
     * 编码格式：(sign << 5) | (sizeof(numeric) & 0x1f)
     * - sign = 0 (float), 1 (signed), 2 (unsigned)
     * - size 占 5 bit，范围 0~31
     *
     * 常见类型的编码值：
     *   float:  0x08, double: 0x09
     *   int8_t: 0x21, int16_t: 0x22, int32_t: 0x24, int64_t: 0x28
     *   uint8_t: 0x41, uint16_t: 0x42, uint32_t: 0x44, uint64_t: 0x48
     */
    template <class numeric>
        requires std::is_arithmetic_v<numeric>
    consteval static size_t type() noexcept
    {
        constexpr size_t size = sizeof(numeric);
        constexpr size_t sign = []() -> uint8_t
        {
            if constexpr (std::is_floating_point_v<numeric>)
                return 0; // 浮点
            else if constexpr (std::is_signed_v<numeric>)
                return 1; // 有符号整数
            else
                return 2; // 无符号整数
        }();
        return (sign << 5) | (size & 0x1f);
    }
};

/**
 * @class processor
 * @brief 所有数据处理器的抽象基类
 *
 * ============================================================================
 *  一、核心设计思想
 * ============================================================================
 * - 纯虚函数 process() 作为处理入口，子类必须实现
 * - 持有 Context 弱引用，避免循环引用导致内存泄漏
 * ============================================================================
 *  二、继承规范
 * ============================================================================
 * 1. 构造函数必须接收 shared_ptr<context> 参数并传递给基类
 * 2. process() 不应抛出异常；错误应通过返回空 buffer 表示
 *    （调用方未做异常捕获，若抛出将直接传播到 relay worker 线程）
 * 3. 子类析构函数必须是 noexcept
 * 4. 不可在构造函数中执行异步操作
 *
 *
 * ============================================================================
 *  三、线程模型与流水线执行
 * ============================================================================
 * - process() 永远在 Context 管理的序列化上下文中执行（同一 processor 实例
 *   不会被并发调用，由 relay 以 processor 地址作为 type 键保证）
 * - 当 process() 返回非空 buffer 时，Context 会自动把该 buffer 作为输入，
 *   调度给该 processor 在提交时刻的所有直接下游（fan-out 自动完成，稳态下极低开销）
 * - 处理器在图中的生命周期由 connect/disconnect 管理：当一个 processor 通过
 *   disconnect 不再有任何上游和下游时，会被 Context 自动移除（释放其强引用）
 *
 * 因此 processor 作者只需专注实现单节点的 process() 逻辑，无需关心
 * 上下游调度、线程同步、下游 fan-out 或节点移除问题。
 */
class processor
{
  public:
    explicit processor(const std::shared_ptr<context>& ctx) : m_ctx(ctx) { }
    virtual ~processor() = default;

    /** @brief 获取持有的 Context 实例（弱引用提升，可能返回 nullptr） */
    const std::shared_ptr<context> context() const { return m_ctx.lock(); }

    /**
     * @brief 数据处理入口纯虚函数
     * @param buff 输入数据缓冲区，生命周期由 Context 管理
     * @return 输出数据缓冲区，返回 nullptr 表示终止处理链
     *
     * 【为什么使用 const std::shared_ptr<const buffer>？】
     * - const buffer：buffer 在多个 processor / 多线程间共享，要求下游只读。
     *   若需变换数据，processor 应创建新 buffer（函数式数据流语义）。
     * - const shared_ptr：返回的引用句柄本身也不可修改，避免意外 reset/reassign，
     *   进一步保证共享数据在多线程环境下的安全性。
     *
     * 执行保证：
     * - 同一处理器实例不会被并发调用
     * - 输入 Buffer 内存保证在函数返回前有效
     *
     * 性能要求：
     * - 单次调用执行时间应 < 10ms
     * - 禁止在该方法内执行阻塞 IO
     * - 大计算量任务建议拆分分批处理
     */
    virtual const std::shared_ptr<const buffer> process(const std::shared_ptr<const buffer>& buff) = 0;

  private:
    /** @brief Context 弱引用，避免循环引用 */
    std::weak_ptr<sensor::context> m_ctx;
};

/**
 * @class context
 * @brief 传感器数据处理上下文 —— 有向图处理器流水线运行环境
 *
 * ============================================================================
 *  一、整体架构定位
 * ============================================================================
 * context 是 sensor 模块的核心抽象，负责：
 *   - 管理一组 processor 实例，形成有向处理图（pipeline / DAG with restrictions）
 *   - 提供 buffer 的生命周期管理（侵入式分配由 buffer 类实现）
 *   - 通过 schedule() 将数据推入图，并自动驱动下游处理器链式执行
 *   - 保证同一 processor 的 process() 调用永远是串行的（通过 relay 亲和调度实现）
 *
 * 典型用法：
 *   auto ctx = context::make([](size_t type, auto&& task) { relay::dispatch(type, std::move(task)); });
 *   auto src = std::make_shared<SomeSourceProcessor>(ctx);
 *   auto proc0 = std::make_shared<FilterProcessor>(ctx);
 *   auto proc1 = std::make_shared<FeatureExtractor>(ctx);
 *   ctx->connect(src, proc0);
 *   ctx->connect(proc0, proc1);
 *   ctx->start();
 *   ctx->schedule(src.get(), someBuffer);   // 启动流水线
 *
 * ============================================================================
 *  二、处理器图模型（关键设计约束）
 * ============================================================================
 * 本上下文强制以下不变式：
 *
 *   - dst 只能有一个 src（入度 ≤ 1）
 *     - 形成树/森林结构，支持 fan-out（一个节点的输出可同时送给多个下游）
 *     - 禁止任意 fan-in（多个上游合并到一个 dst）。如需合并，请在图中插入
 *       一个显式的 merge/join processor 作为唯一上游。
 *   - src 可以拥有任意多个 dst（出度无限制）
 *   - connect() 和 disconnect() 是动态管理处理器图的唯一方式
 *   - start() 后禁止改图：connect / disconnect 在 is_running() 时返回 false
 *   - disconnect(src, dst) 移除指定有向边；若边不存在则返回 false
 *   - 断开后，若 src 或 dst 不再有任何上游和下游，会被自动从 context 中移除（从 m_nodes 释放强引用，不再被管理）
 *
 * 为什么采用"入度≤1"模型而非任意 DAG？
 *   - 传感器流水线最常见的拓扑是"源 → 多级变换 → 多路输出"
 *   - 入度>0 的合并场景极少，且合并逻辑通常需要显式状态管理，由专用
 *     processor 实现比隐式在 context 里做 fan-in 更清晰、更易测试
 *   - 简化了下游自动派发逻辑和一致性保证
 *
 * ============================================================================
 *  三、执行模型与串行化保证
 * ============================================================================
 *   - 每个 processor 的 process() 永远在"其专属序列化上下文"中执行
 *     （通过 relay::dispatch 把 processor 地址作为 type 键，利用 relay 的
 *      同键任务串行执行特性实现：同一 processor 同一时刻最多只有一个任务在跑）
 *   - 当一个 processor 的 process() 返回非空 buffer 时，context 会自动把该
 *     buffer 作为输入，调度给其所有直接下游（children）
 *   - 下游调度采用"调度时快照"策略：保证已提交的任务看到的是 enqueue 时刻的拓扑。
 *     实现上使用"每处理器版本化缓存"（shared_ptr<vector>），稳态下子任务派发
 *     几乎零开销（无锁 + 无 vector 拷贝，仅廉价的 shared_ptr 拷贝 + map 查找）。
 *   - 整个链路零阻塞：schedule() 只做 enqueue，实际处理在 relay worker 线程
 *
 * ============================================================================
 *  四、线程安全与生命周期
 * ============================================================================
 *   - connect() 和 disconnect() 仅在 start 前使用，均使用独占锁保护图结构修改
 *   - start() 后图结构冻结，schedule 读路径无需担心并发写
 *   - schedule() 快路径（缓存命中）零锁；慢路径（缓存重建）使用独占锁保证原子性。
 *     允许多个生产者高效并发提交数据。
 *   - processor 持有 context 的弱引用，context 通过内部结构持有 processor
 *     的强引用，配合边上使用 weak_ptr，避免循环引用
 *   - 节点可通过 disconnect 动态移除：当一个节点不再有任何上游和下游时，会被自动从 context 中移除（释放其强引用）
 *   - 只要节点还在图中（通过 connect 加入且未被 disconnect 移除），只要 context 还活着，它就不会被析构
 *
 * ============================================================================
 *  五、核心设计原理与方案选择原因
 * ============================================================================
 *
 * 0. 处理器图模型（有向图，入度≤1、出度任意）
 *    - dst 只能有一个 src（通过 m_parents 强制），src 可有多个 dst（m_children）。
 *    - 这天然形成树/森林结构，支持 fan-out（一个处理器结果广播给多个下游），
 *      但禁止 fan-in（多个上游合并到同一个 dst）。这样简化了数据流一致性模型，
 *      避免了需要显式 join/merge 节点的复杂性。
 *    - 为什么不采用任意 DAG？因为传感器流水线典型场景是"源→多级变换→多路输出”，
 *      入度>0 的合并需求极少，且合并通常由专用 merge processor 承担。
 *
 * 1. 调度时快照（snapshot at enqueue time）而非执行时查图
 *    - 通过"版本号 + 每处理器 children 缓存"实现：在 schedule 时先检查版本，
 *      命中则直接使用缓存的 children 列表（零锁 + 零 vector 拷贝，仅 shared_ptr 拷贝）。
 *    - 仅当版本不匹配时，才在 unique_lock 下从 m_children 重建快照并更新缓存。
 *    - 原因：
 *      a) 一致性：一个 buffer 进入某个 processor 时，它的"下游"在那一刻就确定了。
 *         后续即使有人调用 connect 修改图，已排队的任务也不会看到新/删的节点。
 *      b) 性能：稳态下子任务派发几乎零开销。
 *      c) 避免在 worker 线程里持锁做 relay::dispatch。
 *
 * 2. 子任务派发方式演进
 *    - 早期曾考虑让 lambda 通过基类虚接口 ctx->schedule(raw, out) 派发子任务
 *      （使用 self->context() 获取上下文后调用虚函数）。
 *    - 该方案优点是封装性好，但存在重复查找和虚调用开销。
 *    - 最终采用私有 schedule 重载方案（详见第 5 点），性能更优。
 *
 * 3. 共享资源串行化
 *    - 直接把 processor 原始指针 reinterpret_cast 成 size_t 作为 relay::dispatch 的 type。
 *    - 利用 relay "相同 type 的任务同一时刻只会有一个在跑"的特性，
 *      天然保证同一个 processor 的 process() 永远是串行的（即使不同 buffer）。
 *    - 这比自己维护 per-processor mutex 更轻量，且复用了 relay 的 lane 亲和性调度。
 *
 * 4. 线程安全与锁策略
 *    - connect / disconnect 仅在 start 前调用，采用 shared_mutex 独占锁保护。
 *    - start 后图结构冻结，schedule 读路径无需担心并发写。
 *    - 稳态下 schedule 的下游查找为零锁热路径（版本化缓存命中）。
 *      仅当版本不匹配时才使用 unique_lock 重建缓存。
 *    - 没有追求完全 lock-free map，是因为：
 *      - 传感器一个 context 里 processor 数量通常只有几十个，锁开销可忽略。
 *      - shared_mutex 在现代编译器/系统上 reader 路径已经非常轻量。
 *      - 真正的瓶颈在 relay 的任务队列和 processor 内部计算，而非图查询。
 *
 * 5. 子任务派发优化（Fast Path + 版本化缓存）
 *    - 对外 schedule(const processor*) 仅做一次 m_nodes 查找 + 所有权校验。
 *    - 内部采用"版本号 + 每处理器 children 缓存"：
 *        - 快速路径：版本匹配则**零锁 + 零 vector 拷贝**（通过 shared_ptr 共享 vector）。
 *        - 慢速路径：直接 unique_lock，在独占锁下原子完成"读 m_children + 建列表 + 写缓存"。
 *    - 稳态下子任务派发开销极低（仅 shared_ptr 拷贝 + map 查找）。
 *    - 仍保留"调度时快照"的一致性语义。
 *
 * 6. 所有权与生命周期
 *    - context 通过 m_nodes 持有强引用，graph 边（m_children/m_parents）只存 weak_ptr。
 *    - 既避免了循环引用（processor 持 weak context，context 持 weak 边），
 *      又保证了"只要还在图里，processor 就不会被意外析构"。
 */
class context final
{
  public:
    static std::shared_ptr<context> make(std::function<void(size_t, std::function<void()>&&)> dispatch)
    {
        auto ctx      = std::shared_ptr<context>(new context(std::move(dispatch)));
        ctx->m_shared = ctx;
        return ctx;
    }
    /**
     * @brief 获取自身的 shared_ptr
     * @return shared_ptr<context>
     */
    std::shared_ptr<context> shared() { return m_shared.lock(); }

    bool is_running() const { return m_running.load(std::memory_order_relaxed); }

    void start() { m_running.store(true, std::memory_order_release); }

    void stop() { m_running.store(false, std::memory_order_release); }
    /**
     * @brief 在当前上下文中建立处理器之间的有向连接（边）
     *
     * 契约与设计说明：
     * - context 必须处于未运行状态（!is_running()），否则返回 false
     * - src 和 dst 必须都属于本 context（通过 processor::context() 检查）
     * - dst 只能有一个上游（入度≤1），违反此规则时 connect 返回 false
     * - src 可以拥有多个下游（出度无限制）
     * - 连接立即生效；已处于调度中的 buffer 不会受本次 connect 影响
     *   （因为采用“调度时快照”策略）
     * - 线程安全：内部使用独占锁保护
     *
     * @return 连接是否成功建立
     *
     * 为什么不在此处做“如果 dst 已有 src 就自动断开旧边”？
     * - 显式失败比静默修改图更安全，调用者（通常是 JS 侧）能清楚知道接线冲突。
     */
    bool connect(const std::shared_ptr<processor>& src, const std::shared_ptr<processor>& dst)
    {
        if (is_running()) return false;
        if (!src || !dst || src.get() == dst.get()) return false;
        if (src->context().get() != this || dst->context().get() != this) return false;

        std::unique_lock lock(m_graph_mtx);
        // dst 只能有一个 src
        auto p_it = m_parents.find(dst.get());
        if (p_it != m_parents.end())
        {
            auto existing = p_it->second.lock();
            if (existing && existing.get() != src.get()) return false;
        }

        m_nodes[src.get()]   = src;
        m_nodes[dst.get()]   = dst;
        m_parents[dst.get()] = src;

        auto& ch     = m_children[src.get()];
        bool  exists = false;
        for (auto& w : ch)
        {
            if (auto s = w.lock(); s && s.get() == dst.get())
            {
                exists = true;
                break;
            }
        }
        if (!exists) ch.emplace_back(dst);

        // 拓扑发生变化 → 版本号递增，并清理受影响节点的缓存
        m_graph_version.fetch_add(1, std::memory_order_release);
        m_children_cache.erase(src.get()); // 只有 src 的下游列表发生变化

        return true;
    }
    /**
     * @brief 断开处理器之间的有向连接（边）
     *
     * 契约与设计说明：
     * - context 必须处于未运行状态（!is_running()），否则返回 false
     * - src 和 dst 必须都属于本 context
     * - 如果指定的边不存在，disconnect 返回 false
     * - 断开后，如果 src 或 dst 不再有任何上游和下游，会被自动从 context 中移除
     * - 线程安全：内部使用独占锁保护
     *
     * @return 是否成功断开该边
     */
    bool disconnect(const std::shared_ptr<processor>& src, const std::shared_ptr<processor>& dst)
    {
        if (is_running()) return false;
        if (!src || !dst || src.get() == dst.get()) return false;
        if (src->context().get() != this || dst->context().get() != this) return false;

        std::unique_lock lock(m_graph_mtx);
        // 1. 检查边是否存在
        auto ch_it = m_children.find(src.get());
        if (ch_it == m_children.end()) return false;

        auto& children = ch_it->second;
        auto  child_it = std::find_if(children.begin(), children.end(),
                                      [&](const std::weak_ptr<processor>& w)
                                      {
                                         auto s = w.lock();
                                         return s && s.get() == dst.get();
                                     });

        if (child_it == children.end()) return false;
        // 2. 移除边
        children.erase(child_it);
        // 3. 清理 parents（如果 dst 的唯一上游正是 src）
        if (auto p_it = m_parents.find(dst.get()); p_it != m_parents.end() && p_it->second.lock().get() == src.get())
        {
            m_parents.erase(p_it);
        }
        // 4. 清理缓存
        m_children_cache.erase(src.get());
        m_children_cache.erase(dst.get());
        // 5. 版本递增
        m_graph_version.fetch_add(1, std::memory_order_release);
        // 6. 检查 src 和 dst 是否已变成孤立节点（无上游 + 无下游），如果是则移除
        auto try_remove_isolated = [&](const std::shared_ptr<processor>& p)
        {
            if (!p) return;

            bool has_parent = false;
            if (auto p_it = m_parents.find(p.get()); p_it != m_parents.end() && !p_it->second.expired())
                has_parent = true;

            bool has_child = false;
            if (auto c_it = m_children.find(p.get()); c_it != m_children.end() && !c_it->second.empty())
                has_child = true;

            if (!has_parent && !has_child)
            {
                m_nodes.erase(p.get());
                m_children.erase(p.get());
                m_parents.erase(p.get());
                m_children_cache.erase(p.get());
            }
        };

        try_remove_isolated(src);
        try_remove_isolated(dst);

        return true;
    }
    /**
     * @brief 把一个 buffer 提交给指定的 processor 开始处理，并自动驱动下游
     *
     * 设计要点：
     * - context 必须处于运行状态（is_running()），否则返回 false
     * - 如果 proc 不在本 context 管理的图中，立即返回 false
     * - 提交后，context 会负责在合适的 relay worker 上序列化执行 proc->process()
     * - 当 process() 返回非空 buffer 时，会自动把该 buffer 作为输入，
     *   调度给该 processor 在“提交时刻”记录的所有直接下游（children）
     * - 使用 processor 地址作为 relay dispatch 的 type 键，保证同一
     *   processor 的所有任务永远是串行执行的（即使不同 buffer）
     * - 线程安全：快路径零锁（版本化缓存命中）；慢路径使用独占锁原子重建缓存。
     *   实际工作通过 relay 异步派发。
     * - 子任务派发通过版本化缓存机制，避免重复查找和锁竞争。
     *
     * 流程：
     * 1. 检查 is_running() 状态
     * 2. shared_lock + m_nodes 查找（验证归属）
     * 3. 委托给私有 schedule(shared_ptr<const buffer>&)（内部使用版本化缓存实现快速 fan-out）
     *
     * @param proc  目标处理器的原始指针（必须是本 context 之前 connect 过的节点）
     * @param buff  要处理的数据缓冲区（共享所有权，只读）
     *                  类型为 const buffer，确保数据在 fan-out 到多个下游时不会被修改
     * @return      是否成功提交（proc 存在且属于本 context）
     */
    bool schedule(const processor* proc, const std::shared_ptr<const buffer>& buff)
    {
        if (!is_running()) return false;
        if (proc == nullptr) return false;
        std::shared_ptr<processor> self;
        {
            std::shared_lock lock(m_graph_mtx);
            auto             it = m_nodes.find(proc);
            if (it != m_nodes.end()) self = it->second;
        }
        if (!self) return false;
        return schedule(self, buff);
    }

  private:
    bool schedule(const std::shared_ptr<processor>& proc, const std::shared_ptr<const buffer>& buff)
    {
        if (!is_running()) return false;
        if (proc == nullptr) return false;

        std::shared_ptr<std::vector<std::shared_ptr<processor>>> children_vec;
        // ========== 版本化 Children 缓存（稳态快速路径）==========
        // 快路径：零锁 + 零 vector 拷贝（通过 shared_ptr 共享）
        // 慢路径：unique_lock 下原子完成重建 + 写缓存
        uint64_t current_ver = m_graph_version.load(std::memory_order_acquire);
        // 快速路径：缓存命中且版本有效
        if (auto it = m_children_cache.find(proc.get()); it != m_children_cache.end() && it->second.second >= current_ver)
        {
            children_vec = it->second.first; // 仅拷贝 shared_ptr（极廉价）
        }
        else
        {
            // 慢速路径
            std::unique_lock lock(m_graph_mtx);

            uint64_t latest_ver = m_graph_version.load(std::memory_order_acquire);
            auto&    entry      = m_children_cache[proc.get()];

            if (entry.second >= latest_ver)
            {
                // 其他线程已完成重建
                children_vec = entry.first;
            }
            else
            {
                // 本线程重建
                std::vector<std::shared_ptr<processor>> nexts;
                auto                                    it = m_children.find(proc.get());
                if (it != m_children.end())
                {
                    for (auto& w : it->second)
                    {
                        if (auto p = w.lock()) nexts.emplace_back(p);
                    }
                }

                children_vec = std::make_shared<std::vector<std::shared_ptr<processor>>>(std::move(nexts));
                entry        = {children_vec, latest_ver};
            }
        }

        std::weak_ptr<processor> welf = proc;
        std::weak_ptr<context>   wctx = m_shared;
        // 使用 processor 地址作为 relay type，保证同一 processor 任务串行
        m_dispatch(reinterpret_cast<size_t>(proc.get()),
                   [welf, wctx, buff, children_vec = std::move(children_vec)]()
                   {
                       auto self = welf.lock();
                       if (self == nullptr) return;
                       auto out = self->process(buff);
                       if (out == nullptr) return;

                       auto ctx = wctx.lock();
                       if (ctx == nullptr) return;

                       if (children_vec)
                       {
                           for (auto& nxt : *children_vec)
                           {
                               ctx->schedule(nxt, out);
                           }
                       }
                   });
        return true;
    }

  private:
    explicit context(std::function<void(size_t, std::function<void()>&&)> dispatch)
        : m_dispatch(std::move(dispatch))
    {
    }

    std::atomic<bool>                                    m_running{false};
    std::weak_ptr<context>                               m_shared;   ///< 自身的弱引用
    std::function<void(size_t, std::function<void()>&&)> m_dispatch; ///< 分发给调度程序执行

    // ========== 处理器图存储结构与设计理由 ==========
    // m_graph_mtx：读写锁。connect 极少写，schedule 频繁读 → 允许多 reader 并发。
    // m_nodes：提供 O(1) 原始指针 → shared_ptr 的查找，满足 schedule(const processor*) 需求。
    //          同时承担“图内所有 processor 的强所有权”职责。
    // m_children：src → 其直接下游列表（weak）。支持一个节点多个输出。
    // m_parents：dst → 其唯一上游（weak）。用于 connect 时快速判断“dst 是否已有 src”。
    //
    // 为什么用 weak_ptr 存边，而不是 shared_ptr？
    // - 避免循环引用：processor 内部持 weak<context>，context 不能再持 strong<processor> 于边上。
    // - 所有权统一由 m_nodes 管理，边只描述“逻辑连接”关系。
    // - 当 processor 从外部释放最后强引用后，若它还在图里，m_nodes 仍能保活它（符合预期）。
    std::shared_mutex                                                           m_graph_mtx;
    std::unordered_map<const processor*, std::shared_ptr<processor>>            m_nodes;
    std::unordered_map<const processor*, std::vector<std::weak_ptr<processor>>> m_children;
    std::unordered_map<const processor*, std::weak_ptr<processor>>              m_parents;

    /// 图版本号：每次成功修改拓扑（connect）后递增（release 语义）
    std::atomic<uint64_t> m_graph_version{0};

    /// 每处理器 children 缓存（稳态快速路径核心）
    /// - 命中且版本有效：零锁 + 零 vector 拷贝（通过 shared_ptr 共享）
    /// - 未命中/过期：直接在 unique_lock 下完成「读 m_children + 写缓存」
    /// pair.first  = shared_ptr<vector>（避免拷贝大 vector）
    /// pair.second = 对应的 m_graph_version
    std::unordered_map<const processor*, std::pair<std::shared_ptr<std::vector<std::shared_ptr<processor>>>, uint64_t>>
        m_children_cache;
};

} // namespace sensor

#endif // SENSOR_CONTEXT_H