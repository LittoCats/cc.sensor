/**
 * @author      : 程巍巍 (littocats@gmail.com)
 * @file        : buffer
 * @created     : Thursday Jul 02, 2026 15:30:15
 *
 * @uuid        : 2e5990ddedfc72434d1bb2bcc4060633
 */

#ifndef SENSOR_BUFFER_H
#define SENSOR_BUFFER_H

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <new>
#include <span>
#include <type_traits>

namespace sensor
{
class buffer;
}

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
 * ├───────────────────────┬───┬──────────────────────────┬───────────────────┤
 * │ buffer 元数据         │pad│ 数据区（含末尾 padding） │ extra 额外数据区  │
 * │ (sizeof(buffer) 字节) │   │ (channels×count×item_sz, │ (extra.size 字节) │
 * │                       │   │  按 cache line 对齐)     │                   │
 * ├───────────────────────┴───┴──────────────────────────┴───────────────────┤
 * │ ▲                        ▲                         ▲                  │
 * │ memo (new[])             data_start                extra_start           │
 * └──────────────────────────────────────────────────────────────────────────┘
 *
 * 【数据区排列】
 * 数据按"帧优先 (Frame-Major / Channel-Interleaved)"方式连续排列：
 * 同帧内通道连续，跨帧 stride = channels。
 *
 * ┌───── frame 0 ──────────┐ ┌───── frame 1 ──────────┐ ┌─ ... ─┐
 * │ C0,F0 C1,F0 C2,F0 ...  │ │ C0,F1 C1,F1 C2,F1 ...  │ │  ...  │
 * └────────────────────────┘ └────────────────────────┘ └───────┘
 * ├──────── channels ──────┤
 * ├──────────────── channels × count 个元素 ────────────────────┤
 *
 * 访问公式：sample(frame=i, channel=c) → data[i * channels + c]
 * - stride_channel = 1（同帧跨通道连续 ⇒ SIMD 向量化友好）
 * - stride_frame = channels（跨帧间隔 channels 个元素）
 *
 * 设计动机：详见 docs/sensor/simd-evaluation.md。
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
 * auto data = buff->view<float>();
 * data[0] = 1.0f;    // 通道 0，帧 0
 * data[1] = 2.0f;    // 通道 1，帧 0
 * data[3] = 3.0f;    // 通道 0，帧 1
 *
 * // 按字节访问（常用于序列化/网络传输）
 * auto raw = buff->bytes();            // 数据区字节视图
 * size_t len = raw.size();             // 600 = 3 × 50 × sizeof(float)
 *
 * // 查询元数据
 * double rate = buff->sample_rate();  // 1000.0
 * size_t ch   = buff->channels();     // 3
 * size_t seq  = buff->stamp();        // 100 （起始帧序号）
 * size_t n    = buff->count();        // 50  （帧组数量）
 * size_t id   = buff->item_type();    // type<float>()
 * @endcode
 */
class sensor::buffer
{

  public:
    template <class numeric>
        requires std::is_arithmetic_v<numeric>
    consteval static size_t type() noexcept;

    static std::shared_ptr<buffer> make(size_t item_type, double sample_rate, size_t channels, size_t stamp, size_t count,
                                        std::span<uint8_t> extra = {});

    template <class T, typename E = uint8_t>
        requires std::is_arithmetic_v<T>
    static std::shared_ptr<buffer> make(double sample_rate, size_t channels, size_t stamp, size_t count,
                                        std::span<E> extra = {});
    /**
     * @brief 获取数据区的只读类型安全连续视图
     *
     * 将数据区原始字节重新解释为 const T*，并包装为 std::span<const T>。
     * span 的大小为 count() × channels() 个元素。
     *
     * 【数据排列约定】
     *  数据按"帧优先 (Frame-Major)"顺序存储（每帧内 channels 连续）（row-major）：
     *   [Ch0_F0, Ch1_F0, Ch2_F0, ..., Ch0_F1, Ch1_F1, Ch2_F1 ..., ChN_Fn]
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
    std::span<const T> view() const noexcept
    {
        // Debug-only 类型校验
        assert(m_type == type<T>() && "view<T>(): type mismatch, T does not match the buffer's element type");
        return {reinterpret_cast<const T*>(this->bytes().data()), m_count * m_channels};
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
    std::span<T> view() noexcept
    {
        // Debug-only 类型校验
        assert(m_type == type<T>() && "view<T>(): type mismatch, T does not match the buffer's element type");
        return {reinterpret_cast<T*>(this->bytes().data()), m_count * m_channels};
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
     * @brief 获取数据区首地址（可写）
     *
     * @return uint8_t* 数据区起始地址
     */
    std::span<uint8_t> bytes() noexcept
    {
        return {reinterpret_cast<uint8_t*>(this) + data_offset(reinterpret_cast<uint8_t*>(this)),
                m_channels * m_count * item_size()};
    }
    std::span<const uint8_t> bytes() const noexcept
    {
        return {reinterpret_cast<const uint8_t*>(this) + data_offset(reinterpret_cast<uint8_t*>(const_cast<buffer*>(this))),
                m_channels * m_count * item_size()};
    }

    /**
     * @brief 获取额外元数据区的可写视图
     * 额外元数据区由 make() 传入，大小由
     * @return std::span<uint8_t> 额外元数据区的可写连续视图
     */
    std::span<uint8_t> extra() noexcept
    {
        auto data_off = data_offset(reinterpret_cast<uint8_t*>(this));
        auto offset   = data_off + align_cache(m_channels * m_count * item_size());
        return {reinterpret_cast<uint8_t*>(this) + offset, m_size - offset};
    }
    std::span<const uint8_t> extra() const noexcept
    {
        auto data_off = data_offset(reinterpret_cast<uint8_t*>(const_cast<buffer*>(this)));
        auto offset   = data_off + align_cache(m_channels * m_count * item_size());
        return {reinterpret_cast<const uint8_t*>(this) + offset, m_size - offset};
    }

    size_t size() const noexcept { return m_size; }

    /**
     * @class frame
     * @brief 连续多帧数据的视图
     *
     * frame 表示一段连续的 rows × cols 数据，其中 cols 为每帧的通道数，rows 为帧数。
     * 它可以引用 buffer 数据的一部分（无所有权），也可以通过 make() 拥有自己的数据区。
     * frame 为 move-only 类型，禁止复制，允许移动。
     *
     * 所有权约定：
     * - m_size > 0：frame 拥有 m_data 指向的内存，析构时 delete[]
     * - m_size == 0：frame 引用外部数据，不拥有所有权
     */
    class frame
    {
      public:
        /**
         * @brief 构造一个 frame
         *
         * @param type 编译期类型标识
         * @param data 数据区首地址
         * @param size 数据区字节大小；为 0 时表示 frame 不拥有 data 指向的内存
         * @param rows 帧数
         * @param cols 每帧通道数
         */
        frame(size_t type, uint8_t* data, size_t size, size_t rows, size_t cols) noexcept
            : m_type(type), m_data(data), m_size(size), m_rows(rows), m_cols(cols)
        {
        }

        ~frame() noexcept
        {
            if (m_size > 0) delete[] m_data;
        }

        frame(const frame&)            = delete;
        frame& operator=(const frame&) = delete;

        frame(frame&& other) noexcept
            : m_type(other.m_type), m_data(other.m_data), m_size(other.m_size), m_rows(other.m_rows),
              m_cols(other.m_cols)
        {
            other.m_size = 0;
        }

        frame& operator=(frame&& other) noexcept
        {
            if (this != &other)
            {
                if (m_size > 0) delete[] m_data;
                m_type = other.m_type;
                m_data = other.m_data;
                m_size = other.m_size;
                m_rows = other.m_rows;
                m_cols = other.m_cols;
                other.m_size = 0;
            }
            return *this;
        }

        /**
         * @brief 获取 frame 的可写类型安全视图
         *
         * @tparam T 期望的元素类型
         * @return std::span<T> 包含 rows * cols 个元素的视图
         */
        template <class T>
            requires std::is_arithmetic_v<T>
        std::span<T> view() noexcept
        {
            assert(m_type == buffer::type<T>() && "frame::view<T>(): type mismatch");
            return {reinterpret_cast<T*>(bytes().data()), m_rows * m_cols};
        }

        /**
         * @brief 获取 frame 的只读类型安全视图
         *
         * @tparam T 期望的元素类型
         * @return std::span<const T> 包含 rows * cols 个元素的视图
         */
        template <class T>
            requires std::is_arithmetic_v<T>
        std::span<const T> view() const noexcept
        {
            assert(m_type == buffer::type<T>() && "frame::view<T>(): type mismatch");
            return {reinterpret_cast<const T*>(bytes().data()), m_rows * m_cols};
        }

        /** @brief 获取总元素数量（rows * cols） */
        size_t size() const noexcept { return m_rows * m_cols; }
        /** @brief 获取帧数 */
        size_t rows() const noexcept { return m_rows; }
        /** @brief 获取每帧通道数 */
        size_t cols() const noexcept { return m_cols; }
        /**
         * @brief 获取数据区的字节视图
         *
         * 视图长度由 rows * cols * item_size() 计算得到。
         *
         * @return std::span<uint8_t> 数据区字节视图
         */
        std::span<uint8_t> bytes() noexcept { return {m_data, m_rows * m_cols * item_size()}; }
        /**
         * @brief 获取数据区的只读字节视图
         *
         * 视图长度由 rows * cols * item_size() 计算得到。
         *
         * @return std::span<const uint8_t> 数据区只读字节视图
         */
        std::span<const uint8_t> bytes() const noexcept { return {m_data, m_rows * m_cols * item_size()}; }
        /** @brief 获取元素字节大小 */
        size_t item_size() const noexcept { return m_type & 0x1f; }
        /** @brief 获取类型标识 */
        size_t item_type() const noexcept { return m_type; }
        /** @brief 是否拥有独立的数据区 */
        bool owning() const noexcept { return m_size > 0; }

        static frame make(size_t item_type, size_t rows, size_t cols);

        template <class T>
            requires std::is_arithmetic_v<T>
        static frame make(size_t rows, size_t cols);

        /**
         * @brief 转置 frame，返回新的 owning frame
         *
         * 声明在核心头文件中，实现在可选扩展头 <sensor/buffer+scalar.h> 里。
         */
        frame transpose() const;

        /**
         * @brief 原地转置 frame
         *
         * 声明在核心头文件中，实现在可选扩展头 <sensor/buffer+scalar.h> 里。
         */
        frame& transpose();

      private:
        size_t   m_type; ///< 编译期类型标识
        uint8_t* m_data; ///< 数据区首地址
        size_t   m_size; ///< 数据区字节大小；为 0 表示不拥有 data 指向的内存
        size_t   m_rows; ///< 帧数
        size_t   m_cols; ///< 每帧通道数
    };

    /**
     * @brief 获取从指定帧开始的连续 rows 帧的只读视图
     *
     * 返回的 frame 引用 buffer 数据，不拥有所有权（m_size == 0），因此不能复制或移动，
     * 只能作为临时对象使用或绑定到 const 引用。
     *
     * @param index 起始帧序号
     * @param rows  连续帧数，默认为 1
     * @return const frame 引用 buffer 数据的只读 frame
     */
    const frame operator[](size_t index, size_t rows = 1) const noexcept
    {
        assert(index + rows <= m_count && "buffer::operator[]: index or rows out of range");
        auto offset = index * m_channels * item_size();
        return {m_type, const_cast<uint8_t*>(bytes().data()) + offset, 0, rows, m_channels};
    }

  private:
    /**
     * @name 元数据字段
     *
     * 所有元数据在构造时通过 placement new 一次初始化，之后只读。
     * 这些字段与数据区位于同一连续内存块，提供优异的缓存局部性。
     */
    ///@{
    double m_sample_rate; ///< 采样率（Hz）。-1 表示无固定采样率
    size_t m_channels;    ///< 数据通道数（如加速度计三轴为 3）
    size_t m_stamp;       ///< 缓冲区中第一帧的帧序号
    size_t m_count;       ///< 批次帧组数量
    size_t m_type;        ///< 编译期类型标识（type<T>() 的编码值，低 5 位包含元素字节大小）
    size_t m_size;        ///< 当前 buffer 分配的总内存大小
                          ///@}

    /**
     * @brief 私有构造函数，仅由静态工厂方法 make() 通过 placement new 调用
     *
     * 构造函数仅初始化元数据字段，不分配独立的数据内存。
     * 数据区指针 m_buff 由 make() 计算并传入，通常为 64B 对齐地址。
     *
     * @param type        编译期类型标识（type<T>() 的返回值，低 5 位包含元素字节大小）
     * @param sample_rate 采样率（Hz），-1 表示无固定采样率
     * @param channels    数据通道数
     * @param stamp       缓冲区中第一帧的帧序号
     * @param count       批次帧组数量
     * @param size        当前 buffer 分配的总内存大小（含元数据、padding、数据区与 extra）
     */
    buffer(size_t type, double sample_rate, size_t channels, size_t stamp, size_t count, size_t size) noexcept
        : m_sample_rate(sample_rate), m_channels(channels), m_stamp(stamp), m_count(count), m_type(type), m_size(size)
    {
    }

    // 禁止拷贝和移动
    buffer(const buffer&)            = delete;
    buffer& operator=(const buffer&) = delete;
    buffer(buffer&&)                 = delete;
    buffer& operator=(buffer&&)      = delete;

    // align 到  cache line
    static size_t align_cache(size_t offset)
    {
        constexpr size_t align = std::hardware_constructive_interference_size;
        if constexpr (align == 0)
            return offset;
        else
            return ((offset + align - 1) / align) * align;
    }

    // 根据实际地址计算数据区相对于 buffer 对象起始地址的偏移，保证数据区按 cache line 对齐
    static size_t data_offset(uint8_t* base) noexcept
    {
        constexpr size_t align = std::hardware_constructive_interference_size;
        if constexpr (align == 0)
            return sizeof(buffer);

        auto data_addr = reinterpret_cast<uintptr_t>(base + sizeof(buffer));
        auto misalign  = data_addr % align;
        return sizeof(buffer) + (misalign == 0 ? 0 : align - misalign);
    }
};

/**
 * @brief 返回算术类型的紧凑编译期标识
 *
 * 编码格式：(sign << 5) | (sizeof(numeric) & 0x1f)
 * - sign = 0 (float), 1 (signed), 2 (unsigned)
 * - size 占 5 bit，范围 0~31
 *
 * 常见类型的编码值：
 *   float:  0x04, double: 0x08
 *   int8_t: 0x21, int16_t: 0x22, int32_t: 0x24, int64_t: 0x28
 *   uint8_t: 0x41, uint16_t: 0x42, uint32_t: 0x44, uint64_t: 0x48
 */
template <class numeric>
    requires std::is_arithmetic_v<numeric>
consteval inline size_t sensor::buffer::type() noexcept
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

/**
 * @brief 创建传感器数据缓冲区的工厂方法（显式类型参数版本）
 *
 * 这是核心工厂方法，执行"单次分配 + placement new"策略：
 * 1. 校验参数约束：channels <= 16384, count < 16384, item_size <= 16
 * 2. 计算所需总内存：sizeof(buffer) + padding + aligned_data
 *    （padding 用于保证数据区 64B 对齐，aligned_data 为数据区按 64B 上对齐后的大小）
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
inline std::shared_ptr<sensor::buffer> sensor::buffer::make(size_t item_type, double sample_rate, size_t channels, size_t stamp,
                                                            size_t count, std::span<uint8_t> extra)
{
    auto item_size = item_type & 0x1f;

    // Debug-only 参数校验
    assert(channels <= 16384 && count < 16384 && item_size <= 16 &&
           "buffer::make: channels <= 16384, count < 16384, item_size <= 16 required");

    // 数据区按 cache line 对齐，允许末尾安全批量读写
    auto data_bytes = align_cache(channels * count * item_size);
    // 先按最大可能偏移分配，placement new 后再根据实际地址计算真实 data_offset
    auto memo = new uint8_t[sizeof(buffer) + align_cache(1) + data_bytes + extra.size()]();

    auto data_offset = buffer::data_offset(memo);
    auto bytes       = data_offset + data_bytes + extra.size();
    auto buff        = new (memo) buffer(item_type, sample_rate, channels, stamp, count, bytes);

    // copy extra 到缓冲区
    if (!extra.empty()) std::memcpy(memo + data_offset + data_bytes, extra.data(), extra.size());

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
template <class T, typename E>
    requires std::is_arithmetic_v<T>
inline std::shared_ptr<sensor::buffer> sensor::buffer::make(double sample_rate, size_t channels, size_t stamp, size_t count,
                                                            std::span<E> extra)
{
    return make(type<T>(), sample_rate, channels, stamp, count,
                {reinterpret_cast<uint8_t*>(extra.data()), extra.size() * sizeof(E)});
}

/**
 * @brief 创建独立 owning frame 的工厂方法（显式类型参数版本）
 *
 * 返回的 frame 拥有独立的数据区，析构时自动释放。
 *
 * @param item_type 编译期类型标识
 * @param rows      帧数
 * @param cols      每帧通道数
 * @return frame 拥有独立数据区的 frame 值对象
 */
inline sensor::buffer::frame sensor::buffer::frame::make(size_t item_type, size_t rows, size_t cols)
{
    auto item_size = item_type & 0x1f;
    assert(rows <= 16384 && cols <= 16384 && item_size <= 16 &&
           "frame::make: rows <= 16384, cols <= 16384, item_size <= 16 required");

    auto data_bytes = rows * cols * item_size;
    auto data       = data_bytes > 0 ? new uint8_t[data_bytes]() : nullptr;
    return {item_type, data, data_bytes, rows, cols};
}

/**
 * @brief 创建独立 owning frame 的工厂方法（类型自动推导版本）
 *
 * @tparam T 数据元素类型
 * @param rows 帧数
 * @param cols 每帧通道数
 * @return frame 拥有独立数据区的 frame 值对象
 */
template <class T>
    requires std::is_arithmetic_v<T>
inline sensor::buffer::frame sensor::buffer::frame::make(size_t rows, size_t cols)
{
    return make(buffer::type<T>(), rows, cols);
}
#endif /* end of include guard SENSOR_BUFFER_H */
