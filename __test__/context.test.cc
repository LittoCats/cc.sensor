#include "sensor/context.h"
#include "doctest.h"
#include <atomic>
#include <vector>

using namespace sensor;

// 避免 processor::context() 成员函数名隐藏 sensor::context 类型
using context_ptr = std::shared_ptr<sensor::context>;

// ============================================================================
// 同步 dispatch —— 在同线程立即执行任务，确保测试确定性
// ============================================================================
static std::function<void(size_t, std::function<void()>&&)> sync_dispatch()
{
    return [](size_t, std::function<void()>&& task) { task(); };
}

// ============================================================================
// Mock processors
// ============================================================================

/** 透传 processor：原样返回输入 buffer */
class pass_through final : public processor
{
  public:
    explicit pass_through(const context_ptr& ctx) : processor(ctx) {}

    const std::shared_ptr<const buffer> process(const std::shared_ptr<const buffer>& buff) override
    {
        return buff;
    }
};

/** 空 sink processor：返回 nullptr，终止处理链 */
class null_sink final : public processor
{
  public:
    explicit null_sink(const context_ptr& ctx) : processor(ctx) {}

    const std::shared_ptr<const buffer> process(const std::shared_ptr<const buffer>&) override
    {
        return nullptr;
    }
};

/** 计数 processor：记录被调用次数，原样返回 buffer */
class counting_proc final : public processor
{
  public:
    explicit counting_proc(const context_ptr& ctx) : processor(ctx) {}

    int call_count = 0;

    const std::shared_ptr<const buffer> process(const std::shared_ptr<const buffer>& buff) override
    {
        ++call_count;
        return buff;
    }
};

/**
 * 改标 processor：函数式数据流风格示例
 *
 * 由于 process() 接收/返回的都是 const buffer，不能原地修改输入数据。
 * 此 processor 创建新 buffer，将变换结果写入后返回，体现"只读输入、产生新输出"的语义。
 */
class mutating_proc final : public processor
{
  public:
    explicit mutating_proc(const context_ptr& ctx) : processor(ctx) {}

    float multiplier = 2.0f;

    const std::shared_ptr<const buffer> process(const std::shared_ptr<const buffer>& buff) override
    {
        auto out = buffer::make<float>(buff->sample_rate(), buff->channels(), buff->stamp(), buff->count());
        auto src = buff->view<float>();
        auto dst = out->view<float>();
        for (size_t i = 0; i < src.size(); ++i)
        {
            dst[i] = src[i] * multiplier;
        }
        return out;
    }
};

/** 验证 processor：记录收到的 buffer 指针 */
class verify_buffer_proc final : public processor
{
  public:
    explicit verify_buffer_proc(const context_ptr& ctx) : processor(ctx) {}

    std::shared_ptr<const buffer> received;

    const std::shared_ptr<const buffer> process(const std::shared_ptr<const buffer>& buff) override
    {
        received = buff;
        return buff;
    }
};

// ============================================================================
// context 基本生命周期
// ============================================================================
TEST_CASE("context creation and lifecycle")
{
    auto ctx = std::make_shared<context>(sync_dispatch());
    CHECK(ctx.get() != nullptr);
    CHECK_FALSE(ctx->is_running());

    ctx->start();
    CHECK(ctx->is_running());

    ctx->stop();
    CHECK_FALSE(ctx->is_running());
}

// ============================================================================
// connect 基本功能与校验
// ============================================================================
TEST_CASE("context connect basic")
{
    auto ctx = std::make_shared<context>(sync_dispatch());
    auto src = std::make_shared<pass_through>(ctx);
    auto dst = std::make_shared<null_sink>(ctx);

    CHECK(ctx->connect(src, dst));
    CHECK(ctx->connect(src, dst)); // 幂等：重复连接同一边返回 true
}

TEST_CASE("context connect validation")
{
    auto ctx = std::make_shared<context>(sync_dispatch());
    auto src = std::make_shared<pass_through>(ctx);

    CHECK_FALSE(ctx->connect(nullptr, src));
    CHECK_FALSE(ctx->connect(src, nullptr));
    CHECK_FALSE(ctx->connect(src, src)); // 自环禁止
}

TEST_CASE("context connect rejects multiple parents")
{
    auto ctx = std::make_shared<context>(sync_dispatch());
    auto src1 = std::make_shared<pass_through>(ctx);
    auto src2 = std::make_shared<pass_through>(ctx);
    auto dst  = std::make_shared<null_sink>(ctx);

    CHECK(ctx->connect(src1, dst));
    CHECK_FALSE(ctx->connect(src2, dst)); // dst 入度已超过 1
}

TEST_CASE("context connect rejects foreign processors")
{
    auto ctx1 = std::make_shared<context>(sync_dispatch());
    auto ctx2 = std::make_shared<context>(sync_dispatch());
    auto src  = std::make_shared<pass_through>(ctx1);
    auto dst  = std::make_shared<null_sink>(ctx2);

    CHECK_FALSE(ctx1->connect(src, dst));
    CHECK_FALSE(ctx2->connect(src, dst));
}

// ============================================================================
// start 后禁止改图
// ============================================================================
TEST_CASE("context start prevents connect and disconnect")
{
    auto ctx = std::make_shared<context>(sync_dispatch());
    auto src = std::make_shared<pass_through>(ctx);
    auto dst = std::make_shared<null_sink>(ctx);

    CHECK(ctx->connect(src, dst));
    ctx->start();

    auto extra = std::make_shared<null_sink>(ctx);
    CHECK_FALSE(ctx->connect(src, extra));
    CHECK_FALSE(ctx->disconnect(src, dst));

    ctx->stop();
    CHECK(ctx->connect(src, extra)); // stop 后恢复可用
}

// ============================================================================
// disconnect 基本功能与孤立节点移除
// ============================================================================
TEST_CASE("context disconnect basic")
{
    auto ctx = std::make_shared<context>(sync_dispatch());
    auto src = std::make_shared<pass_through>(ctx);
    auto dst = std::make_shared<null_sink>(ctx);

    CHECK(ctx->connect(src, dst));
    CHECK(ctx->disconnect(src, dst));
    CHECK_FALSE(ctx->disconnect(src, dst)); // 重复断开返回 false
}

TEST_CASE("context disconnect removes isolated nodes")
{
    auto ctx = std::make_shared<context>(sync_dispatch());
    auto src = std::make_shared<pass_through>(ctx);
    auto dst = std::make_shared<counting_proc>(ctx);

    CHECK(ctx->connect(src, dst));
    CHECK(ctx->disconnect(src, dst));

    ctx->start();
    auto buf = buffer::make<float>(1000.0, 1, 0, 1);
    CHECK_FALSE(ctx->schedule(src.get(), buf));
    CHECK_FALSE(ctx->schedule(dst.get(), buf));
}

// ============================================================================
// schedule 基本调度
// ============================================================================
TEST_CASE("context schedule single processor")
{
    auto ctx = std::make_shared<context>(sync_dispatch());
    auto src = std::make_shared<pass_through>(ctx);
    auto p   = std::make_shared<counting_proc>(ctx);

    CHECK(ctx->connect(src, p));
    ctx->start();
    auto buf = buffer::make<float>(1000.0, 1, 0, 1);
    CHECK(ctx->schedule(src.get(), buf));
    CHECK(p->call_count == 1);
}

TEST_CASE("context schedule returns false when not running")
{
    auto ctx = std::make_shared<context>(sync_dispatch());
    auto p   = std::make_shared<pass_through>(ctx);

    auto buf = buffer::make<float>(1000.0, 1, 0, 1);
    CHECK_FALSE(ctx->schedule(p.get(), buf));
}

TEST_CASE("context schedule returns false for unknown processor")
{
    auto ctx1 = std::make_shared<context>(sync_dispatch());
    auto ctx2 = std::make_shared<context>(sync_dispatch());
    auto p    = std::make_shared<pass_through>(ctx2);

    ctx1->start();
    auto buf = buffer::make<float>(1000.0, 1, 0, 1);
    CHECK_FALSE(ctx1->schedule(p.get(), buf));
}

TEST_CASE("context schedule returns false for nullptr processor")
{
    auto ctx = std::make_shared<context>(sync_dispatch());
    ctx->start();

    auto buf = buffer::make<float>(1000.0, 1, 0, 1);
    CHECK_FALSE(ctx->schedule(nullptr, buf));
}

// ============================================================================
// fan-out：一个 processor 多个下游
// ============================================================================
TEST_CASE("context schedule fan-out")
{
    auto ctx  = std::make_shared<context>(sync_dispatch());
    auto src  = std::make_shared<pass_through>(ctx);
    auto dst1 = std::make_shared<counting_proc>(ctx);
    auto dst2 = std::make_shared<counting_proc>(ctx);

    CHECK(ctx->connect(src, dst1));
    CHECK(ctx->connect(src, dst2));
    ctx->start();

    auto buf = buffer::make<float>(1000.0, 1, 0, 1);
    CHECK(ctx->schedule(src.get(), buf));

    CHECK(dst1->call_count == 1);
    CHECK(dst2->call_count == 1);
}

// ============================================================================
// 链式执行
// ============================================================================
TEST_CASE("context schedule chain")
{
    auto ctx = std::make_shared<context>(sync_dispatch());
    auto p1  = std::make_shared<pass_through>(ctx);
    auto p2  = std::make_shared<pass_through>(ctx);
    auto p3  = std::make_shared<counting_proc>(ctx);

    CHECK(ctx->connect(p1, p2));
    CHECK(ctx->connect(p2, p3));
    ctx->start();

    auto buf = buffer::make<float>(1000.0, 1, 0, 1);
    CHECK(ctx->schedule(p1.get(), buf));

    CHECK(p3->call_count == 1);
}

// ============================================================================
// 返回 nullptr 终止处理链
// ============================================================================
TEST_CASE("context schedule nullptr stops chain")
{
    auto ctx = std::make_shared<context>(sync_dispatch());
    auto p1  = std::make_shared<null_sink>(ctx);
    auto p2  = std::make_shared<counting_proc>(ctx);

    CHECK(ctx->connect(p1, p2));
    ctx->start();

    auto buf = buffer::make<float>(1000.0, 1, 0, 1);
    CHECK(ctx->schedule(p1.get(), buf));

    CHECK(p2->call_count == 0);
}

// ============================================================================
// processor 接收到的 buffer 内容验证
// ============================================================================
TEST_CASE("context processor receives correct buffer")
{
    auto ctx = std::make_shared<context>(sync_dispatch());
    auto src = std::make_shared<pass_through>(ctx);
    auto p   = std::make_shared<verify_buffer_proc>(ctx);

    CHECK(ctx->connect(src, p));
    ctx->start();

    auto buf = buffer::make<float>(1000.0, 2, 42, 10);
    CHECK(ctx->schedule(src.get(), buf));

    CHECK(p->received.get() == buf.get());
    CHECK(p->received->sample_rate() == doctest::Approx(1000.0));
    CHECK(p->received->stamp() == 42);
    CHECK(p->received->channels() == 2);
    CHECK(p->received->count() == 10);
}

// ============================================================================
// 链式数据变换
// ============================================================================
TEST_CASE("context schedule mutating chain")
{
    auto ctx = std::make_shared<context>(sync_dispatch());
    auto mul = std::make_shared<mutating_proc>(ctx);
    auto rec = std::make_shared<verify_buffer_proc>(ctx);

    mul->multiplier = 3.0f;
    CHECK(ctx->connect(mul, rec));
    ctx->start();

    auto buf  = buffer::make<float>(1000.0, 1, 0, 3);
    auto view = buf->view<float>();
    view[0]   = 1.0f;
    view[1]   = 2.0f;
    view[2]   = 3.0f;

    CHECK(ctx->schedule(mul.get(), buf));

    CHECK(rec->received.get() != nullptr);
    auto result = rec->received->view<float>();
    CHECK(result[0] == doctest::Approx(3.0f));
    CHECK(result[1] == doctest::Approx(6.0f));
    CHECK(result[2] == doctest::Approx(9.0f));
}

// ============================================================================
// children 缓存版本化验证
// ============================================================================
TEST_CASE("context children cache versioning")
{
    auto ctx  = std::make_shared<context>(sync_dispatch());
    auto src  = std::make_shared<pass_through>(ctx);
    auto dst1 = std::make_shared<counting_proc>(ctx);
    auto dst2 = std::make_shared<counting_proc>(ctx);

    CHECK(ctx->connect(src, dst1));
    ctx->start();

    auto buf = buffer::make<float>(1000.0, 1, 0, 1);
    CHECK(ctx->schedule(src.get(), buf));
    CHECK(dst1->call_count == 1);
    CHECK(dst2->call_count == 0);

    ctx->stop();
    CHECK(ctx->disconnect(src, dst1));
    CHECK(ctx->connect(src, dst2));
    ctx->start();

    CHECK(ctx->schedule(src.get(), buf));
    CHECK(dst1->call_count == 1); // 旧下游不再被调用
    CHECK(dst2->call_count == 1); // 新下游被调用
}

// ============================================================================
// 复杂拓扑：fan-out + chain 混合
// ============================================================================
TEST_CASE("context schedule complex topology")
{
    auto ctx = std::make_shared<context>(sync_dispatch());
    auto src = std::make_shared<pass_through>(ctx);
    auto a   = std::make_shared<counting_proc>(ctx);
    auto b   = std::make_shared<counting_proc>(ctx);
    auto c1  = std::make_shared<counting_proc>(ctx);
    auto c2  = std::make_shared<counting_proc>(ctx);

    // src -> a -> c1
    // src -> b -> c2
    CHECK(ctx->connect(src, a));
    CHECK(ctx->connect(src, b));
    CHECK(ctx->connect(a, c1));
    CHECK(ctx->connect(b, c2));
    ctx->start();

    auto buf = buffer::make<float>(1000.0, 1, 0, 1);
    CHECK(ctx->schedule(src.get(), buf));

    CHECK(a->call_count == 1);
    CHECK(b->call_count == 1);
    CHECK(c1->call_count == 1);
    CHECK(c2->call_count == 1);
}

// ============================================================================
// shared_ptr 生命周期：context 持有强引用保证图中 processor 存活
// ============================================================================
TEST_CASE("context keeps connected processors alive")
{
    auto ctx = std::make_shared<context>(sync_dispatch());
    auto src = std::make_shared<pass_through>(ctx);
    auto dst = std::make_shared<counting_proc>(ctx);

    CHECK(ctx->connect(src, dst));
    ctx->start();

    // 释放测试代码中的 shared_ptr，context 仍应持有强引用
    std::weak_ptr<processor> weak_src = src;
    std::weak_ptr<processor> weak_dst = dst;
    src.reset();
    dst.reset();

    CHECK_FALSE(weak_src.expired());
    CHECK_FALSE(weak_dst.expired());

    auto buf = buffer::make<float>(1000.0, 1, 0, 1);
    CHECK(ctx->schedule(weak_src.lock().get(), buf));
    CHECK(std::dynamic_pointer_cast<counting_proc>(weak_dst.lock())->call_count == 1);
}
