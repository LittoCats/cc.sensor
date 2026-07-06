/**
 * @author      : 程巍巍 (littocats@gmail.com)
 * @file        : processor
 * @created     : Friday May 15, 2026 16:38:13
 *
 * @uuid        : 06a763754dfbcbc57cd0d799ec80172c
 */

#ifndef SENSOR_PROCESSOR_H
#define SENSOR_PROCESSOR_H

#include <sensor/buffer.h>

#include <memory>

namespace sensor
{
class context;

/**
 * @class processor
 * @brief 所有数据处理器的抽象基类
 *
 * ============================================================================
 *  一、核心设计思想
 * ============================================================================
 * - 纯虚函数 process() 作为处理入口，子类必须实现
 * - 持有 context 弱引用，避免循环引用导致内存泄漏
 * - 函数式数据流语义：输入 buffer 为只读，输出为新 buffer 或 nullptr
 *
 * ============================================================================
 *  二、继承规范
 * ============================================================================
 * 1. 构造函数必须接收 shared_ptr<context> 参数并传递给基类
 * 2. process() 不应抛出异常；错误应通过返回空 buffer 表示
 *    （调用方未做异常捕获，若抛出将直接传播到调度器工作线程）
 * 3. 子类析构函数必须是 noexcept
 * 4. 不可在构造函数中执行异步操作
 *
 *
 * ============================================================================
 *  三、线程模型与流水线执行
 * ============================================================================
 * - process() 永远在 context 管理的序列化上下文中执行（同一 processor 实例
 *   不会被并发调用，由调度器以 processor 地址作为键保证）
 * - 当 process() 返回非空 buffer 时，context 会自动把该 buffer 作为输入，
 *   调度给该 processor 在提交时刻的所有直接下游（fan-out 自动完成）
 * - 处理器在图中的生命周期由 connect/disconnect 管理：当一个 processor 通过
 *   disconnect 不再有任何上游和下游时，会被 context 自动移除
 *
 * 因此 processor 作者只需专注实现单节点的 process() 逻辑，无需关心
 * 上下游调度、线程同步、下游 fan-out 或节点移除问题。
 */
class processor
{
  public:
    explicit processor(const std::shared_ptr<context>& ctx)
        : m_ctx(ctx)
    {
    }

    virtual ~processor() = default;

    /** @brief 获取持有的 context 实例（弱引用提升，可能返回 nullptr） */
    const std::shared_ptr<context> context() const { return m_ctx.lock(); }

    using buffer = std::shared_ptr<const sensor::buffer>;

    /**
     * @brief 数据处理入口纯虚函数
     *
     * @param buff 输入数据缓冲区，生命周期由 context 管理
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
     * - 输入 buffer 内存保证在函数返回前有效
     *
     * 性能要求：
     * - 单次调用执行时间应 < 10ms
     * - 禁止在该方法内执行阻塞 IO
     * - 大计算量任务建议拆分分批处理
     */
    virtual const buffer process(const buffer& buff) = 0;

  private:
    /** @brief context 弱引用，避免循环引用 */
    std::weak_ptr<sensor::context> m_ctx;
};

} // namespace sensor

#endif // SENSOR_PROCESSOR_H
