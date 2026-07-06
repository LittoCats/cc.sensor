#include "doctest.h"
#include <sensor/scheduler.h>

#include <atomic>
#include <stdexcept>
#include <thread>
#include <vector>

using namespace sensor;

// ============================================================================
// scheduler_noop 基本执行语义
// ============================================================================
TEST_CASE("scheduler_noop executes task synchronously")
{
    int value = 0;
    scheduler_noop(0, [&value]() { value = 42; });

    CHECK(value == 42);
}

TEST_CASE("scheduler_noop executes multiple tasks in order")
{
    std::vector<int> values;

    scheduler_noop(0, [&values]() { values.push_back(1); });
    scheduler_noop(0, [&values]() { values.push_back(2); });
    scheduler_noop(0, [&values]() { values.push_back(3); });

    CHECK(values.size() == 3);
    CHECK(values[0] == 1);
    CHECK(values[1] == 2);
    CHECK(values[2] == 3);
}

// ============================================================================
// scheduler_noop 递归提交：避免栈溢出并按 FIFO 继续执行
// ============================================================================
TEST_CASE("scheduler_noop handles recursive scheduling without stack overflow")
{
    int value = 0;

    scheduler_noop(0, [&value]() { scheduler_noop(1, [&value]() { scheduler_noop(2, [&value]() { value = 123; }); }); });

    CHECK(value == 123);
}

TEST_CASE("scheduler_noop nested recursive tasks execute before outer task resumes")
{
    std::vector<int> order;

    scheduler_noop(0,
                   [&order]()
                   {
                       order.push_back(1);
                       scheduler_noop(0,
                                      [&order]()
                                      {
                                          order.push_back(2);
                                          scheduler_noop(0, [&order]() { order.push_back(3); });
                                      });
                       // 内层递归任务在同步执行模型下会先全部完成，外层任务才继续
                       order.push_back(4);
                   });

    // 期望顺序：外层开始 1 → 中层 2 → 内层 3 → 外层继续 4
    CHECK(order.size() == 4);
    CHECK(order[0] == 1);
    CHECK(order[1] == 2);
    CHECK(order[2] == 3);
    CHECK(order[3] == 4);
}

// ============================================================================
// scheduler_noop 异常处理：清空队列并重新抛出
// ============================================================================
TEST_CASE("scheduler_noop rethrows task exception")
{
    bool thrown = false;
    try
    {
        scheduler_noop(0, []() { throw std::runtime_error("boom"); });
    }
    catch (const std::runtime_error& e)
    {
        thrown = true;
        CHECK(std::string(e.what()) == "boom");
    }

    CHECK(thrown);
}

TEST_CASE("scheduler_noop continues remaining tasks after exception")
{
    std::vector<int> order;
    bool             thrown = false;

    try
    {
        scheduler_noop(0,
                       [&order]()
                       {
                           order.push_back(1);
                           scheduler_noop(0, [&order]() { order.push_back(2); });
                           throw std::runtime_error("boom");
                       });
    }
    catch (const std::runtime_error&)
    {
        thrown = true;
    }

    CHECK(thrown);
    REQUIRE(order.size() == 2);
    CHECK(order[0] == 1);
    CHECK(order[1] == 2);
}

TEST_CASE("scheduler_noop queue is clean after exception")
{
    bool thrown = false;
    try
    {
        scheduler_noop(0, []() { throw std::runtime_error("boom"); });
    }
    catch (...)
    {
        thrown = true;
    }
    CHECK(thrown);

    int value = 0;
    scheduler_noop(0, [&value]() { value = 42; });
    CHECK(value == 42);
}

// ============================================================================
// scheduler_noop thread_local 队列：线程间互不干扰
// ============================================================================
TEST_CASE("scheduler_noop uses per-thread queue")
{
    std::atomic<int> counter{0};

    std::thread worker([&counter]() { scheduler_noop(0, [&counter]() { counter.fetch_add(1); }); });

    scheduler_noop(0, [&counter]() { counter.fetch_add(10); });
    worker.join();

    CHECK(counter == 11);
}

// ============================================================================
// scheduler_noop 忽略 type 参数
// ============================================================================
TEST_CASE("scheduler_noop ignores type parameter")
{
    const auto      main_id = std::this_thread::get_id();
    std::thread::id captured_id;

    // 传入任意 type，任务仍在当前调用线程执行
    scheduler_noop(0xDEADBEEF, [&captured_id]() { captured_id = std::this_thread::get_id(); });

    CHECK(captured_id == main_id);
}
