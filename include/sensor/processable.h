/**
 * @author      : 程巍巍 (littocats@gmail.com)
 * @file        : processable
 * @created     : Friday May 15, 2026 16:38:13
 *
 * @uuid        : 06a763754dfbcbc57cd0d799ec80172c
 */

#ifndef SENSOR_PROCESSABLE_H
#define SENSOR_PROCESSABLE_H

#include <sensor/buffer.h>

#include <memory>

namespace sensor
{

/**
 * @class processable
 * @brief 所有数据处理器的抽象基类
 *
 * ============================================================================
 *  一、核心设计思想
 * ============================================================================
 * - processable 是一个纯虚接口，只关注"如何处理数据"
 * - 不持有任何 context 引用，不关心由哪个 context 调度自己
 * - 类似 runnable / callable 的概念：只定义处理能力，不定义执行环境
 * - 函数式数据流语义：输入 buffer 为只读，输出为新 buffer 或 nullptr
 *
 * ============================================================================
 *  二、继承规范
 * ============================================================================
 * 1. process() 不应抛出异常；错误应通过返回空 buffer 表示
 *    （调用方未做异常捕获，若抛出将直接传播到调度器工作线程）
 * 2. 子类析构函数必须是 noexcept
 * 3. 不可在构造函数中执行异步操作
 *
 * ============================================================================
 *  三、线程模型与流水线执行
 * ============================================================================
 * - process() 永远在 context 管理的序列化上下文中执行（同一 processable 实例
 *   不会被并发调用，由调度器以 processable 地址作为键保证）
 * - 当 process() 返回非空 buffer 时，context 会自动把该 buffer 作为输入，
 *   调度给该 processable 在提交时刻的所有直接下游（fan-out 自动完成）
 * - processable 在图中的生命周期由 connect/disconnect 管理：当一个 processable
 *   通过 disconnect 不再有任何上游和下游时，会被 context 自动移除
 *
 * 因此 processable 作者只需专注实现单节点的 process() 逻辑，无需关心
 * 上下游调度、线程同步、下游 fan-out 或节点移除问题。
 */
class processable
{
  public:
    virtual ~processable() = default;

    using buffer = std::shared_ptr<const sensor::buffer>;

    /**
     * @brief 数据处理入口纯虚函数
     *
     * @param buff 输入数据缓冲区，生命周期由 context 管理
     * @return 输出数据缓冲区，返回 nullptr 表示终止处理链
     *
     * 【为什么使用 const std::shared_ptr<const buffer>？】
     * - const buffer：buffer 在多个 processable / 多线程间共享，要求下游只读。
     *   若需变换数据，processable 应创建新 buffer（函数式数据流语义）。
     * - const shared_ptr：返回的引用句柄本身也不可修改，避免意外 reset/reassign，
     *   进一步保证共享数据在多线程环境下的安全性。
     *
     * 执行保证：
     * - 同一 processable 实例不会被并发调用
     * - 输入 buffer 内存保证在函数返回前有效
     *
     * 性能要求：
     * - 单次调用执行时间应 < 10ms
     * - 禁止在该方法内执行阻塞 IO
     * - 大计算量任务建议拆分分批处理
     */
    virtual const buffer process(const buffer& buff) = 0;
};

} // namespace sensor

#endif // SENSOR_PROCESSABLE_H