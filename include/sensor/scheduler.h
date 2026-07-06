/**
 * @author      : 程巍巍 (littocats@gmail.com)
 * @file        : scheduler
 * @created     : Monday Jul 06, 2026 12:10:46
 *
 * @uuid        : cae89c208dab386fd405ece79cffb967
 */

#ifndef SENSOR_SCHEDULER_H
#define SENSOR_SCHEDULER_H

#include <functional>
#include <queue>
#include <utility>

namespace sensor
{

/**
 * @brief 任务调度器类型
 *
 * scheduler 是 context 的抽象依赖，context 通过 scheduler 将 processable
 * 的 process() 调用提交给外部线程池或调度器执行。
 *
 * 设计目标：
 * - context 不关心具体实现，只要求提供一个调度接口
 * - 必须保证同一 processable 的 process() 调用永远是串行的
 *   （通过 type 键实现亲和调度）
 * - 必须是线程安全的，允许多个生产者并发提交任务
 * - 必须支持异步执行，context 调用 schedule() 后立即返回，不阻塞调用线程
 * - 必须支持任务队列的动态增长，避免因队列满而丢弃任务
 *
 * @param type 调度键，用于保证同一 processable 的任务串行执行
 * @param task 要执行的任务
 */
using scheduler = std::function<void(size_t type, std::function<void()>&& task)>;

/**
 * @brief 同步 no-op 调度器：在当前调用线程立即执行任务
 *
 * scheduler_noop 是一种内建的、用于测试与单线程场景的调度器实现。
 * 它满足 scheduler 概念：以 type 为调度键、接受一个可调用任务；
 * 但不把任务派发到任何外部线程池，而是直接在当前线程同步执行。
 *
 * 核心行为：
 * - 任务按 FIFO 顺序在当前线程执行。
 * - 使用 thread_local 队列，因此每个线程拥有独立的任务队列，互不干扰。
 * - 当任务在执行过程中又通过 scheduler_noop 递归提交新任务时，
 *   新任务会被加入同一线程队列并由当前 while 循环立即取出执行；
 *   所有内层递归任务完成后，外层任务才继续执行。thread_local 队列起到
 *   统一收口的作用，避免任务直接递归调用导致栈帧无限增长。
 * - type 参数被忽略：scheduler_noop 本身已在单线程内天然串行，
 *   不需要再按 type 做亲和分发。
 *
 * 适用场景：
 * - 单元测试：需要确定性、可预测的执行顺序。
 * - 简单单线程程序：不需要真正的并发调度。
 *
 * 注意事项：
 * - 调用 scheduler_noop 会阻塞当前线程，直到本次提交的任务及其递归提交的任务全部完成。
 * - 不提供跨线程调度能力；若需要并发或线程池，应使用外部调度器。
 * - 若队列中某个任务抛出异常，scheduler_noop 会记录第一个异常，继续清空队列中
 *   剩余任务，最后重新抛出该异常。这保证 thread_local 队列不会残留，后续任务
 *   也不会因一次异常而永远丢失。
 *
 * @param task 要执行的任务
 * @throw 任务抛出的任何异常都会被重新抛出
 */
inline void scheduler_noop(size_t, std::function<void()>&& task)
{
    thread_local std::queue<std::function<void()>> task_queue;
    task_queue.push(std::move(task));
    if (task_queue.size() > 1) return;

    std::exception_ptr exception;
    while (!task_queue.empty())
    {
        auto task = std::move(task_queue.front());
        task_queue.pop();
        try
        {
            task();
        }
        catch (...)
        {
            if (!exception) exception = std::current_exception();
        }
    }

    if (exception) std::rethrow_exception(exception);
}

} // namespace sensor

#endif /* end of include guard SENSOR_SCHEDULER_H */