/**
 * @author      : 程巍巍 (littocats@gmail.com)
 * @file        : context
 * @created     : Friday May 15, 2026 16:38:13
 *
 * @uuid        : 9cfdd2392f4d8814ed98884348ad3a92
 */

#ifndef SENSOR_CONTEXT_H
#define SENSOR_CONTEXT_H

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <shared_mutex>
#include <span>
#include <type_traits>
#include <vector>

namespace sensor
{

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
 * • 单次分配：元数据（buffer 对象）与数据（原始字节）在连续内存中
 * • 类型擦除：通过编译期类型标识（type<T>()）支持泛型访问
 * • 零拷贝视图：通过 std::span<T> 提供类型安全的连续数据视图
 * • RAII 安全：使用 std::shared_ptr 的自定义删除器管理生命周期
 *
 *
 * ============================================================================
 *  二、内存布局
 * ============================================================================
 * 整个 buffer 通过 placement new 分配在单一的 uint8_t[] 数组上，布局如下：
 *
 * ┌──────────────────────────────────────────────────────────────────────────┐
 * │ 单个 uint8_t[] 连续内存块                                                │
 * ├───────────────────────┬──────────────────────────────────────────────────┤
 * │ buffer 元数据         │ 数据区（含末尾 padding）                          │
 * │ (sizeof(buffer) 字节) │ (channels × count × item_size，按 16B 对齐)      │
 * ├───────────────────────┴──────────────────────────────────────────────────┤
 * │ ▲                    ▲                                                 │
 * │ memo (new[])         m_buff = memo + sizeof(buffer)                      │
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
 * • 减少内存碎片：一次分配替代两次（元数据 + 数据分离的分配）
 * • 缓存局部性：访问元数据后立即访问数据，减少 cache miss
 * • 原子性：分配或失败整体成功/失败，不存在部分构造状态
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
     * 数据区指针 m_buff 指向 `this + sizeof(buffer)`，
     * 即紧随对象之后的连续内存地址。
     *
     * @param type        编译期类型标识（type<T>() 的返回值，低 5 位包含元素字节大小）
     * @param sample_rate 采样率（Hz），-1 表示无固定采样率
     * @param channels    数据通道数
     * @param stamp       缓冲区中第一帧的帧序号
     * @param count       批次帧组数数量
     */
    buffer(size_t type, double sample_rate, size_t channels, size_t stamp, size_t count) noexcept
        : m_sample_rate(sample_rate), m_channels(channels), m_stamp(stamp), m_count(count), m_type(type)
    {
        m_buff = reinterpret_cast<uint8_t*>(this) + sizeof(*this);
    }

  public:
    /**
     * @brief 创建传感器数据缓冲区的工厂方法（显式类型参数版本）
     *
     * 这是核心工厂方法，执行"单次分配 + placement new"策略：
     * 1. 校验参数约束：channels <= 16384, count < 16384, item_size <= 16
     * 2. 计算所需总内存：sizeof(buffer) + channels × count × item_size
     * 3. 分配对齐的连续内存块
     * 4. 在内存块头部 placement new 构造 buffer 对象
     * 5. 利用自定义删除器包装为 std::shared_ptr
     *
     * 【参数约束】
     * • channels  <= 16384 ：通道数上限
     * • count     <  16384 ：帧组数上限
     * • item_size <= 16    ：单个元素字节大小上限（含 16 字节，如 int64_t[2]）
     *
     * 【异常安全保证】
     * • 参数校验仅在 Debug 模式下通过 assert 进行；Release 构建不做运行时检查
     * • 内存分配失败时，new 抛出 std::bad_alloc
     * • buffer 构造函数为 noexcept，不会在 placement new 阶段抛出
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
        auto bytes        = sizeof(buffer) + aligned_data;
        auto memo         = new uint8_t[bytes];

        auto buff = new (memo) buffer(item_type, sample_rate, channels, stamp, count);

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
     * • Debug-only：通过 assert 检查 T 与构造时的类型是否匹配。
     * • Release 不做运行时检查，调用方须保证类型一致，否则行为未定义。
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
     * • Debug-only：通过 assert 检查 T 与构造时的类型是否匹配。
     * • Release 不做运行时检查，调用方须保证类型一致，否则行为未定义。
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
    uint8_t* m_buff = nullptr; ///< 数据区起始指针，指向对象末尾连续内存
                               ///@}

  public:
    friend class context;

    /**
     * @brief 返回算术类型的紧凑编译期标识
     *
     * 编码格式：(sign << 5) | (sizeof(numeric) & 0x1f)
     * • sign = 0 (float), 1 (signed), 2 (unsigned)
     * • size 占 5 bit，范围 0~31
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

} // namespace sensor

#endif // SENSOR_CONTEXT_H