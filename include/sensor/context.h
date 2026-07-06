/**
 * @author      : 程巍巍 (littocats@gmail.com)
 * @file        : context
 * @created     : Friday May 15, 2026 16:38:13
 *
 * @uuid        : 9cfdd2392f4d8814ed98884348ad3a92
 */

#ifndef SENSOR_CONTEXT_H
#define SENSOR_CONTEXT_H

#include <sensor/buffer.h>
#include <sensor/processor.h>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <shared_mutex>
#include <unordered_map>
#include <vector>

namespace sensor
{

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
 *   - 保证同一 processor 的 process() 调用永远是串行的（通过调度器同键亲和实现）
 *
 * 典型用法：
 * @code
 *   auto ctx = std::make_shared<context>([](size_t type, auto&& task) {
 *       relay::dispatch(type, std::move(task));
 *   });
 *   auto src  = std::make_shared<SomeSourceProcessor>(ctx);
 *   auto proc = std::make_shared<FilterProcessor>(ctx);
 *   auto sink = std::make_shared<SinkProcessor>(ctx);
 *
 *   ctx->connect(src, proc);
 *   ctx->connect(proc, sink);
 *   ctx->start();
 *   ctx->schedule(src.get(), someBuffer);   // 启动流水线
 * @endcode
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
 *   - 断开后，若 src 或 dst 不再有任何上游和下游，会被自动从 context 中移除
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
 *     （由外部调度器以 processor 地址作为 type 键实现：同一 processor 同一时刻
 *      最多只有一个任务在跑）
 *   - 当一个 processor 的 process() 返回非空 buffer 时，context 会自动把该
 *     buffer 作为输入，调度给其所有直接下游（children）
 *   - 下游调度采用"调度时快照"策略：保证已提交的任务看到的是 enqueue 时刻的拓扑。
 *     实现上使用"每处理器版本化缓存"（shared_ptr<vector>），稳态下子任务派发
 *     几乎零开销（无锁 + 无 vector 拷贝，仅廉价的 shared_ptr 拷贝 + map 查找）。
 *   - 整个链路零阻塞：schedule() 只做 enqueue，实际处理在调度器工作线程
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
 *   - 节点可通过 disconnect 动态移除：当一个节点不再有任何上游和下游时，会被自动从 context 中移除
 *   - 只要节点还在图中（通过 connect 加入且未被 disconnect 移除），只要 context 还活着，它就不会被析构
 */
class context final : public std::enable_shared_from_this<context>
{
  public:
    context(const context&)            = delete;
    context& operator=(const context&) = delete;
    context(context&&)                 = delete;
    context& operator=(context&&)      = delete;

    /** @brief 当前是否处于运行状态 */
    bool is_running() const { return m_running.load(std::memory_order_relaxed); }

    /** @brief 启动流水线。启动后 connect/disconnect 将返回 false */
    void start() { m_running.store(true, std::memory_order_release); }

    /** @brief 停止流水线 */
    void stop() { m_running.store(false, std::memory_order_release); }

    /**
     * @brief 在当前上下文中建立处理器之间的有向连接（边）
     *
     * 契约：
     * - context 必须处于未运行状态（!is_running()），否则返回 false
     * - src 和 dst 必须都属于本 context（通过 processor::context() 检查）
     * - dst 只能有一个上游（入度≤1），违反此规则时 connect 返回 false
     * - src 可以拥有多个下游（出度无限制）
     * - 连接立即生效；已处于调度中的 buffer 不会受本次 connect 影响
     *   （因为采用“调度时快照”策略）
     * - 线程安全：内部使用独占锁保护
     *
     * @return 连接是否成功建立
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
     * 契约：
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
        if (auto p_it = m_parents.find(dst.get());
            p_it != m_parents.end() && p_it->second.lock().get() == src.get())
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
     * - 提交后，context 会负责在调度器上序列化执行 proc->process()
     * - 当 process() 返回非空 buffer 时，会自动把该 buffer 作为输入，
     *   调度给该 processor 在“提交时刻”记录的所有直接下游（children）
     * - 使用 processor 地址作为调度 type 键，保证同一 processor 的所有任务永远串行
     * - 线程安全：快路径零锁（版本化缓存命中）；慢路径使用独占锁原子重建缓存。
     *   实际工作通过外部调度器异步派发。
     *
     * @param proc 目标处理器的原始指针（必须是本 context 之前 connect 过的节点）
     * @param buff 要处理的数据缓冲区（共享所有权，只读）
     * @return 是否成功提交（proc 存在且属于本 context）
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
        if (auto it = m_children_cache.find(proc.get());
            it != m_children_cache.end() && it->second.second >= current_ver)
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
        std::weak_ptr<context>   wctx = shared_from_this();
        // 使用 processor 地址作为调度 type，保证同一 processor 任务串行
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

  public:
    /**
     * @brief 创建 context 实例
     *
     * @param dispatch 外部任务调度器，签名与 relay::dispatch 一致：
     *                 void(size_t type, std::function<void()>&& task)
     *                 type 用于保证同一 processor 的任务串行执行
     *
     * @note context 必须由 std::shared_ptr 管理（继承 enable_shared_from_this），
     *       推荐通过 std::make_shared<context>(dispatch) 创建。
     *       若直接栈构造或裸 new，调用 shared_from_this() 将抛出 std::bad_weakptr。
     */
    explicit context(std::function<void(size_t, std::function<void()>&&)> dispatch)
        : m_dispatch(std::move(dispatch))
    {
    }

    ~context() = default;

  private:
    std::atomic<bool>                                    m_running{false};
    std::function<void(size_t, std::function<void()>&&)> m_dispatch; ///< 外部调度器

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
