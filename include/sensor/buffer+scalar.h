/**
 * @author      : 程巍巍 (littocats@gmail.com)
 * @file        : buffer+scalar
 * @created     : Thursday Jul 02, 2026 16:48:36
 *
 * @uuid        : 2e5990ddedfc72434d1bb2bcc4060634
 *
 * @note 关于 include guard
 *
 * 本文件与后续 buffer+simd.h、buffer+wgpu.h 等扩展头共享同一个 include guard：
 *   SENSOR_BUFFER_FRAME_HELPER
 *
 * 原因：这些头文件都为 buffer::frame 的同一组扩展方法（如标量/帧算术、转置等）
 * 提供不同实现（标量循环、SIMD、GPU）。它们彼此之间是互斥的，不能同时被 include，
 * 否则会导致 frame 扩展方法的重复定义。共享 guard 可确保任意时刻只有一个实现生效。
 */

#ifndef SENSOR_BUFFER_FRAME_HELPER
#define SENSOR_BUFFER_FRAME_HELPER

#include <sensor/buffer.h>

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <utility>
#include <vector>
#include <numeric>
#include <algorithm>

#include <type_traits>

namespace sensor
{
namespace detail
{
/**
 * @note 关于性能
 *
 * 下面的 scalar_op / frame_op 等辅助函数使用模板参数 Op 接收 lambda。
 * 由于 Op 是编译期确定的类型，且这些函数均为 inline，编译器会把 lambda 体直接内联展开，
 * 运行时不会产生额外的函数调用开销。当前实现为普通标量循环，未使用 SIMD，
 * 目的是保留后续替换为 SIMD/向量化实现的空间。
 *
 * 实际运行时的主要开销来自：
 * - frame_op / frame_assign_op 中按 item_type() 进行运行时类型分派
 * - 标量循环本身
 */

/**
 * @brief frame 与标量的二元运算辅助函数
 *
 * 结果 frame 的元素类型与标量类型 S 一致，要求源 frame 的 item_type 也匹配 S。
 *
 * @tparam S 标量类型（算术类型）
 * @tparam Op 二元运算仿函数
 * @param f 源 frame
 * @param scalar 标量值
 * @param op 二元运算
 * @return buffer::frame 保存运算结果的新 owning frame
 */
template <class S, class Op>
    requires std::is_arithmetic_v<S>
buffer::frame scalar_op(const buffer::frame& f, S scalar, Op op)
{
    assert(f.item_type() == buffer::type<S>() && "scalar_op: type mismatch");
    auto result = buffer::frame::make<S>(f.rows(), f.cols());
    auto src    = f.view<S>();
    auto dst    = result.template view<S>();
    for (size_t i = 0; i < src.size(); ++i) dst[i] = op(src[i], scalar);
    return result;
}

/**
 * @brief frame 与标量的复合赋值运算辅助函数
 *
 * 直接修改 f 的数据，要求 f 的 item_type 与标量类型 S 一致。
 *
 * @tparam S 标量类型（算术类型）
 * @tparam Op 复合赋值运算仿函数
 * @param f 被修改的 frame
 * @param scalar 标量值
 * @param op 复合赋值运算
 * @return buffer::frame& 返回 f 自身
 */
template <class S, class Op>
    requires std::is_arithmetic_v<S>
buffer::frame& scalar_assign_op(buffer::frame& f, S scalar, Op op)
{
    assert(f.item_type() == buffer::type<S>() && "scalar_assign_op: type mismatch");
    auto view = f.view<S>();
    for (size_t i = 0; i < view.size(); ++i) op(view[i], scalar);
    return f;
}

/**
 * @brief 两个 frame 之间的元素级运算辅助函数（支持广播）
 *
 * 支持三种形状关系：
 *
 * 1. 形状完全相同：
 *      out[i] = op(a_view[i], b[i])
 *
 * 2. b 只有一行（b.rows() == 1）：将 b 的单一行广播到 a 的每一行
 *      out[r * cols + c] = op(a_view[r * cols + c], b[c])
 *
 * 3. b 只有一列（b.cols() == 1）：将 b 的单一列广播到 a 的每一列
 *      out[r * cols + c] = op(a_view[r * cols + c], b[r])
 *
 * 1×1 的 b 同时满足行/列广播，结果等价于标量广播。
 *
 * @tparam T 元素类型
 * @tparam Op 二元运算仿函数
 * @param a_view 左操作数元素的只读视图
 * @param b 右操作数 frame
 * @param out 输出 span，长度至少为 a.rows() * a.cols()
 * @param op 二元运算
 */
template <class T, class Op>
void frame_elementwise_op(std::span<const T> a_view, const buffer::frame& b, std::span<T> out, Op op)
{
    auto bv = b.view<T>(); // span<const T>

    if (a_view.size() == bv.size())
    {
        for (size_t i = 0; i < a_view.size(); ++i) out[i] = op(a_view[i], bv[i]);
    }
    else if (b.cols() == 1)
    {
        // b 只有一列，按列广播
        auto rows = b.rows();
        auto cols = a_view.size() / rows;
        for (size_t r = 0; r < rows; ++r)
        {
            for (size_t c = 0; c < cols; ++c)
            {
                out[r * cols + c] = op(a_view[r * cols + c], bv[r]);
            }
        }
    }
    else
    {
        // b.rows() == 1，按行广播
        auto cols = b.cols();
        auto rows = a_view.size() / cols;
        for (size_t r = 0; r < rows; ++r)
        {
            for (size_t c = 0; c < cols; ++c)
            {
                out[r * cols + c] = op(a_view[r * cols + c], bv[c]);
            }
        }
    }
}

/**
 * @brief 两个 frame 之间的二元运算辅助函数
 *
 * 运行时根据 item_type 分派到具体算术类型。
 * 支持三种形状关系：
 * - a 与 b 形状完全相同
 * - b 只有一行（行广播）
 * - b 只有一列（列广播）
 *
 * @tparam Op 二元运算仿函数
 * @param a 左操作数 frame
 * @param b 右操作数 frame
 * @param op 二元运算
 * @return buffer::frame 保存运算结果的新 owning frame，形状与 a 相同
 */
template <class Op>
buffer::frame frame_op(const buffer::frame& a, const buffer::frame& b, Op op)
{
    assert(a.item_type() == b.item_type() && "frame_op: type mismatch");
    assert((a.rows() == b.rows() || b.rows() == 1) && "frame_op: rows mismatch");
    assert((a.cols() == b.cols() || b.cols() == 1) && "frame_op: cols mismatch");

    auto result = buffer::frame::make(a.item_type(), a.rows(), a.cols());

    switch (a.item_type())
    {
        case buffer::type<float>():
            frame_elementwise_op<float>(a.view<float>(), b, result.template view<float>(), op);
            break;
        case buffer::type<double>():
            frame_elementwise_op<double>(a.view<double>(), b, result.template view<double>(), op);
            break;
        case buffer::type<int8_t>():
            frame_elementwise_op<int8_t>(a.view<int8_t>(), b, result.template view<int8_t>(), op);
            break;
        case buffer::type<int16_t>():
            frame_elementwise_op<int16_t>(a.view<int16_t>(), b, result.template view<int16_t>(), op);
            break;
        case buffer::type<int32_t>():
            frame_elementwise_op<int32_t>(a.view<int32_t>(), b, result.template view<int32_t>(), op);
            break;
        case buffer::type<int64_t>():
            frame_elementwise_op<int64_t>(a.view<int64_t>(), b, result.template view<int64_t>(), op);
            break;
        case buffer::type<uint8_t>():
            frame_elementwise_op<uint8_t>(a.view<uint8_t>(), b, result.template view<uint8_t>(), op);
            break;
        case buffer::type<uint16_t>():
            frame_elementwise_op<uint16_t>(a.view<uint16_t>(), b, result.template view<uint16_t>(), op);
            break;
        case buffer::type<uint32_t>():
            frame_elementwise_op<uint32_t>(a.view<uint32_t>(), b, result.template view<uint32_t>(), op);
            break;
        case buffer::type<uint64_t>():
            frame_elementwise_op<uint64_t>(a.view<uint64_t>(), b, result.template view<uint64_t>(), op);
            break;
        default:
            assert(false && "frame_op: unsupported item_type");
    }

    return result;
}

/**
 * @brief 两个 frame 之间的复合赋值运算辅助函数
 *
 * 运行时根据 item_type 分派到具体算术类型。
 * 支持三种形状关系：
 * - a 与 b 形状完全相同
 * - b 只有一行（行广播）
 * - b 只有一列（列广播）
 *
 * @tparam Op 复合赋值运算仿函数
 * @param a 被修改的 frame
 * @param b 右操作数 frame
 * @param op 复合赋值运算
 * @return buffer::frame& 返回 a 自身
 */
template <class Op>
buffer::frame& frame_assign_op(buffer::frame& a, const buffer::frame& b, Op op)
{
    assert(a.item_type() == b.item_type() && "frame_assign_op: type mismatch");
    assert((a.rows() == b.rows() || b.rows() == 1) && "frame_assign_op: rows mismatch");
    assert((a.cols() == b.cols() || b.cols() == 1) && "frame_assign_op: cols mismatch");

    switch (a.item_type())
    {
        case buffer::type<float>():
            frame_elementwise_op<float>(a.view<float>(), b, a.view<float>(), op);
            break;
        case buffer::type<double>():
            frame_elementwise_op<double>(a.view<double>(), b, a.view<double>(), op);
            break;
        case buffer::type<int8_t>():
            frame_elementwise_op<int8_t>(a.view<int8_t>(), b, a.view<int8_t>(), op);
            break;
        case buffer::type<int16_t>():
            frame_elementwise_op<int16_t>(a.view<int16_t>(), b, a.view<int16_t>(), op);
            break;
        case buffer::type<int32_t>():
            frame_elementwise_op<int32_t>(a.view<int32_t>(), b, a.view<int32_t>(), op);
            break;
        case buffer::type<int64_t>():
            frame_elementwise_op<int64_t>(a.view<int64_t>(), b, a.view<int64_t>(), op);
            break;
        case buffer::type<uint8_t>():
            frame_elementwise_op<uint8_t>(a.view<uint8_t>(), b, a.view<uint8_t>(), op);
            break;
        case buffer::type<uint16_t>():
            frame_elementwise_op<uint16_t>(a.view<uint16_t>(), b, a.view<uint16_t>(), op);
            break;
        case buffer::type<uint32_t>():
            frame_elementwise_op<uint32_t>(a.view<uint32_t>(), b, a.view<uint32_t>(), op);
            break;
        case buffer::type<uint64_t>():
            frame_elementwise_op<uint64_t>(a.view<uint64_t>(), b, a.view<uint64_t>(), op);
            break;
        default:
            assert(false && "frame_assign_op: unsupported item_type");
    }

    return a;
}

/**
 * @brief 按元素将 rows × cols 数据转置写入 cols × rows 的目标缓冲区
 *
 * 按字节搬运，因此适用于任何 item_type。
 */
inline void transpose_copy(const uint8_t* src, uint8_t* dst, size_t rows, size_t cols, size_t item_size)
{
    for (size_t r = 0; r < rows; ++r)
    {
        for (size_t c = 0; c < cols; ++c)
        {
            std::memcpy(dst + (c * rows + r) * item_size,
                        src + (r * cols + c) * item_size,
                        item_size);
        }
    }
}

/**
 * @brief 原地转置 rows × cols 的字节块矩阵
 *
 * 按字节搬运，因此适用于任何 item_type。
 *
 * - rows == 1 或 cols == 1 时无需移动数据，调用方只需交换 rows/cols。
 * - rows == cols 时使用分块原地交换。
 * - 其他情况使用 cycle-leader 算法，额外内存为一个位图（total/8 字节）
 *   加一个元素的临时缓冲区。
 */
inline void transpose_inplace(uint8_t* data, size_t rows, size_t cols, size_t item_size)
{
    if (rows == 0 || cols == 0 || data == nullptr || rows == 1 || cols == 1) return;

    const size_t total = rows * cols;

    if (rows == cols)
    {
        const size_t BLOCK = 64;
        for (size_t i = 0; i < rows; i += BLOCK)
        {
            for (size_t j = i + 1; j < cols; j += BLOCK)
            {
                const size_t i_end = std::min(i + BLOCK, rows);
                const size_t j_end = std::min(j + BLOCK, cols);
                for (size_t ii = i; ii < i_end; ++ii)
                {
                    const size_t row_start = std::max(j, ii + 1);
                    for (size_t jj = row_start; jj < j_end; ++jj)
                    {
                        uint8_t* p = data + (ii * cols + jj) * item_size;
                        uint8_t* q = data + (jj * cols + ii) * item_size;
                        for (size_t k = 0; k < item_size; ++k) std::swap(p[k], q[k]);
                    }
                }
            }
        }
        return;
    }

    // cycle-leader：位图记录已归位的元素
    // next = (curr % rows) * cols + (curr / rows) 是转置映射的逆，
    // 沿该逆映射移动元素即可得到正确的原地转置。
    std::vector<uint64_t> visited((total + 63) >> 6, 0);
    std::vector<uint8_t>  temp(item_size);

    for (size_t start = 0; start < total; ++start)
    {
        if (visited[start >> 6] & (1ULL << (start & 63))) continue;

        std::memcpy(temp.data(), data + start * item_size, item_size);
        size_t curr = start;

        while (true)
        {
            visited[curr >> 6] |= (1ULL << (curr & 63));

            const size_t next = (curr % rows) * cols + (curr / rows);

            if (next == start)
            {
                std::memcpy(data + curr * item_size, temp.data(), item_size);
                break;
            }

            std::memcpy(data + curr * item_size, data + next * item_size, item_size);
            curr = next;
        }
    }
}
} // namespace detail

// ============================================================================
// frame op scalar
// ============================================================================

template <class S>
    requires std::is_arithmetic_v<S>
inline buffer::frame operator+(const buffer::frame& f, S scalar)
{
    return detail::scalar_op(f, scalar, [](S a, S b) { return a + b; });
}

template <class S>
    requires std::is_arithmetic_v<S>
inline buffer::frame operator-(const buffer::frame& f, S scalar)
{
    return detail::scalar_op(f, scalar, [](S a, S b) { return a - b; });
}

template <class S>
    requires std::is_arithmetic_v<S>
inline buffer::frame operator*(const buffer::frame& f, S scalar)
{
    return detail::scalar_op(f, scalar, [](S a, S b) { return a * b; });
}

template <class S>
    requires std::is_arithmetic_v<S>
inline buffer::frame operator/(const buffer::frame& f, S scalar)
{
    return detail::scalar_op(f, scalar, [](S a, S b) { return a / b; });
}

// ============================================================================
// frame op frame
// ============================================================================

/**
 * @note frame 与 frame 的运算说明
 *
 * 支持三种形状关系：
 *
 * 1. 形状完全相同（a.rows() == b.rows() 且 a.cols() == b.cols()）：
 *    按元素逐个运算：
 *      result[i] = a[i] op b[i]
 *
 * 2. b 只有一行（b.rows() == 1 且 a.cols() == b.cols()）：
 *    将 b 的单一行广播到 a 的每一行：
 *      result[r * cols + c] = a[r * cols + c] op b[c]
 *
 * 3. b 只有一列（b.cols() == 1 且 a.rows() == b.rows()）：
 *    将 b 的单一列广播到 a 的每一列：
 *      result[r * cols + c] = a[r * cols + c] op b[r]
 *
 * 1×1 的 b 同时满足行/列广播，效果等价于标量广播。
 *
 * 乘法 (*) 为哈达玛积（Hadamard product），即逐元素相乘，不是矩阵点积。
 * 除法 (/) 也是逐元素相除。
 *
 * 返回一个新的 owning frame，形状与 a 相同，不修改输入 frame。
 */

inline buffer::frame operator+(const buffer::frame& a, const buffer::frame& b)
{
    return detail::frame_op(a, b, [](auto x, auto y) { return x + y; });
}

inline buffer::frame operator-(const buffer::frame& a, const buffer::frame& b)
{
    return detail::frame_op(a, b, [](auto x, auto y) { return x - y; });
}

inline buffer::frame operator*(const buffer::frame& a, const buffer::frame& b)
{
    return detail::frame_op(a, b, [](auto x, auto y) { return x * y; });
}

inline buffer::frame operator/(const buffer::frame& a, const buffer::frame& b)
{
    return detail::frame_op(a, b, [](auto x, auto y) { return x / y; });
}

// ============================================================================
// compound assignment: scalar
// ============================================================================

template <class S>
    requires std::is_arithmetic_v<S>
inline buffer::frame& operator+=(buffer::frame& f, S scalar)
{
    return detail::scalar_assign_op(f, scalar, [](S& a, S b) { a += b; });
}

template <class S>
    requires std::is_arithmetic_v<S>
inline buffer::frame& operator-=(buffer::frame& f, S scalar)
{
    return detail::scalar_assign_op(f, scalar, [](S& a, S b) { a -= b; });
}

template <class S>
    requires std::is_arithmetic_v<S>
inline buffer::frame& operator*=(buffer::frame& f, S scalar)
{
    return detail::scalar_assign_op(f, scalar, [](S& a, S b) { a *= b; });
}

template <class S>
    requires std::is_arithmetic_v<S>
inline buffer::frame& operator/=(buffer::frame& f, S scalar)
{
    return detail::scalar_assign_op(f, scalar, [](S& a, S b) { a /= b; });
}

// ============================================================================
// compound assignment: frame
// ============================================================================

inline buffer::frame& operator+=(buffer::frame& a, const buffer::frame& b)
{
    return detail::frame_assign_op(a, b, [](auto x, auto y) { return x + y; });
}

inline buffer::frame& operator-=(buffer::frame& a, const buffer::frame& b)
{
    return detail::frame_assign_op(a, b, [](auto x, auto y) { return x - y; });
}

inline buffer::frame& operator*=(buffer::frame& a, const buffer::frame& b)
{
    return detail::frame_assign_op(a, b, [](auto x, auto y) { return x * y; });
}

inline buffer::frame& operator/=(buffer::frame& a, const buffer::frame& b)
{
    return detail::frame_assign_op(a, b, [](auto x, auto y) { return x / y; });
}

// ============================================================================
// frame transpose
// ============================================================================

/**
 * @brief 转置 frame，返回新的 owning frame
 *
 * 原 frame 保持不变，结果形状为 cols × rows。
 */
inline buffer::frame buffer::frame::transpose() const
{
    const size_t rows      = m_rows;
    const size_t cols      = m_cols;
    const size_t item_size = this->item_size();
    const size_t byte_size = rows * cols * item_size;

    auto* new_data = new uint8_t[byte_size];
    detail::transpose_copy(bytes().data(), new_data, rows, cols, item_size);

    return {m_type, new_data, byte_size, cols, rows};
}

/**
 * @brief 原地转置 frame
 *
 * - rows == 1 或 cols == 1 时，数据布局不变，只交换 rows/cols。
 * - 拥有独立数据区时，原地重排内存。
 * - 否则分配新的 owning frame 并通过移动赋值更新自身。
 */
inline buffer::frame& buffer::frame::transpose()
{
    if (m_rows == 1 || m_cols == 1)
    {
        std::swap(m_rows, m_cols);
        return *this;
    }

    if (owning())
    {
        detail::transpose_inplace(bytes().data(), m_rows, m_cols, item_size());
        std::swap(m_rows, m_cols);
        return *this;
    }

    buffer::frame transposed = static_cast<const buffer::frame&>(*this).transpose();
    *this                    = std::move(transposed);
    return *this;
}

} // namespace sensor

#endif /* end of include guard SENSOR_BUFFER_FRAME_HELPER */
