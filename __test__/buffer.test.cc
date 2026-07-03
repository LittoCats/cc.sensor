#include <sensor/buffer.h>
#include "doctest.h"
#include <cmath>
#include <numbers>

using namespace sensor;

// ============================================================================
// type<T>() 编译期类型标识编码测试
// ============================================================================
TEST_CASE("type<T>() type encoding")
{
    SUBCASE("float encoding")
    {
        // is_floating_point_v<float>=true => sign=0, sizeof(float)=4 => (0<<5)|4 = 4
        CHECK(buffer::type<float>() == 4);
    }
    SUBCASE("double encoding")
    {
        // is_floating_point_v<double>=true => sign=0, sizeof(double)=8 => (0<<5)|8 = 8
        CHECK(buffer::type<double>() == 8);
    }
    SUBCASE("int8_t encoding")
    {
        // sign=1, sizeof(int8_t)=1 => (1<<5)|1 = 33 = 0x21
        CHECK(buffer::type<int8_t>() == 0x21);
    }
    SUBCASE("int16_t encoding")
    {
        // sign=1, sizeof(int16_t)=2 => (1<<5)|2 = 34 = 0x22
        CHECK(buffer::type<int16_t>() == 0x22);
    }
    SUBCASE("int32_t encoding")
    {
        // sign=1, sizeof(int32_t)=4 => (1<<5)|4 = 36 = 0x24
        CHECK(buffer::type<int32_t>() == 0x24);
    }
    SUBCASE("int64_t encoding")
    {
        // sign=1, sizeof(int64_t)=8 => (1<<5)|8 = 40 = 0x28
        CHECK(buffer::type<int64_t>() == 0x28);
    }
    SUBCASE("uint8_t encoding")
    {
        // sign=2, sizeof(uint8_t)=1 => (2<<5)|1 = 65 = 0x41
        CHECK(buffer::type<uint8_t>() == 0x41);
    }
    SUBCASE("uint16_t encoding")
    {
        // sign=2, sizeof(uint16_t)=2 => (2<<5)|2 = 66 = 0x42
        CHECK(buffer::type<uint16_t>() == 0x42);
    }
    SUBCASE("uint32_t encoding")
    {
        // sign=2, sizeof(uint32_t)=4 => (2<<5)|4 = 68 = 0x44
        CHECK(buffer::type<uint32_t>() == 0x44);
    }
    SUBCASE("uint64_t encoding")
    {
        // sign=2, sizeof(uint64_t)=8 => (2<<5)|8 = 72 = 0x48
        CHECK(buffer::type<uint64_t>() == 0x48);
    }
    SUBCASE("char encoding")
    {
        // char is unsigned on most platforms: sign=2, sizeof(char)=1 => 0x41
        // 注意：char 的符号性是实现定义的
        // 此处仅验证编译期可获取类型标识
        constexpr auto t = buffer::type<char>();
        CHECK(t > 0);
    }
}

// ============================================================================
// make() 工厂方法 — 基本创建与元数据
// ============================================================================
TEST_CASE("buffer::make() basic creation and metadata")
{
    SUBCASE("float buffer with 3 channels, 50 frames, stamp 100, 1000Hz")
    {
        auto buf = buffer::make<float>(1000.0, 3, 100, 50);

        CHECK(buf.get() != nullptr);
        CHECK(buf->sample_rate() == doctest::Approx(1000.0));
        CHECK(buf->channels() == 3);
        CHECK(buf->stamp() == 100);
        CHECK(buf->count() == 50);
        CHECK(buf->item_size() == sizeof(float));
        CHECK(buf->item_type() == buffer::type<float>());
    }

    SUBCASE("double buffer")
    {
        auto buf = buffer::make<double>(500.0, 2, 0, 100);

        CHECK(buf->sample_rate() == doctest::Approx(500.0));
        CHECK(buf->channels() == 2);
        CHECK(buf->stamp() == 0);
        CHECK(buf->count() == 100);
        CHECK(buf->item_size() == sizeof(double));
        CHECK(buf->item_type() == buffer::type<double>());
    }

    SUBCASE("int16_t buffer")
    {
        auto buf = buffer::make<int16_t>(200.0, 6, 500, 200);

        CHECK(buf->sample_rate() == doctest::Approx(200.0));
        CHECK(buf->channels() == 6);
        CHECK(buf->stamp() == 500);
        CHECK(buf->count() == 200);
        CHECK(buf->item_size() == sizeof(int16_t));
        CHECK(buf->item_type() == buffer::type<int16_t>());
    }

    SUBCASE("negative sample_rate (-1 means no fixed rate)")
    {
        auto buf = buffer::make<float>(-1.0, 1, 0, 10);
        CHECK(buf->sample_rate() == doctest::Approx(-1.0));
    }
}

// ============================================================================
// make() 工厂方法 — 显式类型参数版本
// ============================================================================
TEST_CASE("buffer::make() explicit type parameters")
{
    auto buf = buffer::make(buffer::type<int32_t>(), 1000.0, 4, 0, 64);

    CHECK(buf.get() != nullptr);
    CHECK(buf->item_type() == buffer::type<int32_t>());
    CHECK(buf->item_size() == sizeof(int32_t));
    CHECK(buf->channels() == 4);
    CHECK(buf->count() == 64);
}

// ============================================================================
// bytes().size() 数据区有效字节长度
// ============================================================================
TEST_CASE("buffer::bytes().size()")
{
    SUBCASE("float 3ch x 50 frames")
    {
        auto buf = buffer::make<float>(1000.0, 3, 0, 50);
        // 3 * 50 * sizeof(float) = 600
        CHECK(buf->bytes().size() == 3 * 50 * sizeof(float));
    }

    SUBCASE("int8_t 1ch x 1 frame")
    {
        auto buf = buffer::make<int8_t>(1.0, 1, 0, 1);
        CHECK(buf->bytes().size() == 1);
    }

    SUBCASE("double 4ch x 25 frames")
    {
        auto buf = buffer::make<double>(100.0, 4, 0, 25);
        CHECK(buf->bytes().size() == 4 * 25 * sizeof(double));
    }

    SUBCASE("single channel, single count")
    {
        auto buf = buffer::make<uint8_t>(10.0, 1, 0, 1);
        CHECK(buf->bytes().size() == sizeof(uint8_t));
    }
}

// ============================================================================
// bytes() 原始字节访问
// ============================================================================
TEST_CASE("buffer::bytes()")
{
    SUBCASE("bytes data pointer is not null")
    {
        auto buf = buffer::make<float>(1000.0, 2, 0, 10);
        CHECK(buf->bytes().data() != nullptr);
    }

    SUBCASE("mutable and const bytes access")
    {
        auto buf = buffer::make<int32_t>(100.0, 1, 0, 5);
        // 非 const 版本
        uint8_t* mutable_bytes = buf->bytes().data();
        CHECK(mutable_bytes != nullptr);

        // const 版本
        const auto& cbuf = *buf;
        const uint8_t* const_bytes = cbuf.bytes().data();
        CHECK(const_bytes != nullptr);

        // 两者地址相同
        CHECK(mutable_bytes == const_bytes);
    }

    SUBCASE("bytes offset from buffer object")
    {
        auto buf = buffer::make<float>(1000.0, 1, 0, 10);
        // bytes() 指向 buffer 对象之后按 cache line 对齐的位置
        auto* obj_addr  = reinterpret_cast<uint8_t*>(buf.get());
        auto* data_addr = buf->bytes().data();
        CHECK(data_addr >= obj_addr + sizeof(buffer));
        CHECK(reinterpret_cast<uintptr_t>(data_addr) % std::hardware_constructive_interference_size == 0);
    }
}

// ============================================================================
// view<T>() 可写视图 — 写入与读取
// ============================================================================
TEST_CASE("buffer::view<T>() mutable")
{
    SUBCASE("write and read back float data")
    {
        constexpr size_t channels = 3;
        constexpr size_t count    = 4;
        auto buf = buffer::make<float>(1000.0, channels, 0, count);

        auto view = buf->view<float>();
        CHECK(view.size() == channels * count);

        // 写入数据
        for (size_t i = 0; i < view.size(); ++i)
        {
            view[i] = static_cast<float>(i) * 1.5f;
        }

        // 读回验证
        for (size_t i = 0; i < view.size(); ++i)
        {
            CHECK(view[i] == doctest::Approx(static_cast<float>(i) * 1.5f));
        }
    }

    SUBCASE("write and read back int16_t data")
    {
        auto buf = buffer::make<int16_t>(100.0, 2, 10, 8);
        auto view = buf->view<int16_t>();

        for (size_t i = 0; i < view.size(); ++i)
        {
            view[i] = static_cast<int16_t>(i * 100);
        }

        for (size_t i = 0; i < view.size(); ++i)
        {
            CHECK(view[i] == static_cast<int16_t>(i * 100));
        }
    }

    SUBCASE("single element buffer")
    {
        auto buf = buffer::make<double>(1.0, 1, 0, 1);
        auto view = buf->view<double>();
        CHECK(view.size() == 1);
        view[0] = 3.14159;
        CHECK(view[0] == doctest::Approx(3.14159));
    }
}

// ============================================================================
// view<T>() const 只读视图
// ============================================================================
TEST_CASE("buffer::view<T>() const")
{
    auto buf = buffer::make<float>(1000.0, 2, 0, 5);

    // 先通过可写视图写入数据
    auto mut_view = buf->view<float>();
    for (size_t i = 0; i < mut_view.size(); ++i)
    {
        mut_view[i] = static_cast<float>(i);
    }

    // 通过 const 引用获取只读视图
    const auto& cbuf = *buf;
    auto const_view  = cbuf.view<float>();
    CHECK(const_view.size() == 10);

    for (size_t i = 0; i < const_view.size(); ++i)
    {
        CHECK(const_view[i] == doctest::Approx(static_cast<float>(i)));
    }
}

// ============================================================================
// 数据布局验证 — 通道优先 (channel-priority / row-major)
// ============================================================================
TEST_CASE("buffer data layout - frame major (channel-interleaved)")
{
    constexpr size_t channels = 3;
    constexpr size_t count    = 4;
    auto buf = buffer::make<int32_t>(1000.0, channels, 0, count);
    auto view = buf->view<int32_t>();

    // 按通道优先写入: [Ch0_F0, Ch0_F1, Ch0_F2, Ch0_F3, Ch1_F0, ...]
    for (size_t ch = 0; ch < channels; ++ch)
    {
        for (size_t f = 0; f < count; ++f)
        {
            view[f * channels + ch] = static_cast<int32_t>(ch * 1000 + f);
        }
    }

    // 验证读取
    for (size_t ch = 0; ch < channels; ++ch)
    {
        for (size_t f = 0; f < count; ++f)
        {
            CHECK(view[f * channels + ch] == static_cast<int32_t>(ch * 1000 + f));
        }
    }

    // 通过 bytes() 验证原始内存布局一致
    const int32_t* raw = reinterpret_cast<const int32_t*>(buf->bytes().data());
    for (size_t i = 0; i < channels * count; ++i)
    {
        CHECK(raw[i] == view[i]);
    }
}

// ============================================================================
// bytes() / view<T>() 数据一致性
// ============================================================================
TEST_CASE("bytes/view consistency")
{
    auto buf = buffer::make<uint8_t>(10.0, 5, 0, 10);
    auto view = buf->view<uint8_t>();

    // 通过 view 写入
    for (size_t i = 0; i < view.size(); ++i)
    {
        view[i] = static_cast<uint8_t>(i & 0xFF);
    }

    // 通过 bytes() 逐字节验证
    const uint8_t* raw = buf->bytes().data();
    CHECK(buf->bytes().size() == 5 * 10 * sizeof(uint8_t));
    for (size_t i = 0; i < buf->bytes().size(); ++i)
    {
        CHECK(raw[i] == static_cast<uint8_t>(i & 0xFF));
    }
}

// ============================================================================
// extra 额外数据区
// ============================================================================
TEST_CASE("buffer::make() with extra data")
{
    SUBCASE("typed extra is copied")
    {
        int extra_data[] = {0x01020304, 0x05060708, 0x090A0B0C};
        auto buf         = buffer::make<float>(1000.0, 2, 0, 4, std::span<int>{extra_data});

        auto ex = buf->extra();
        CHECK(ex.size() == sizeof(extra_data));

        const int* copied = reinterpret_cast<const int*>(ex.data());
        for (size_t i = 0; i < std::size(extra_data); ++i)
        {
            CHECK(copied[i] == extra_data[i]);
        }
    }

    SUBCASE("const buffer can read extra")
    {
        uint8_t extra[] = {0xAA, 0xBB, 0xCC};
        auto buf        = buffer::make<int32_t>(100.0, 1, 0, 2, std::span<uint8_t>{extra});

        const auto& cbuf = *buf;
        auto cex         = cbuf.extra();
        CHECK(cex.size() == 3);
        CHECK(cex[0] == 0xAA);
        CHECK(cex[1] == 0xBB);
        CHECK(cex[2] == 0xCC);
    }

    SUBCASE("empty extra by default")
    {
        auto buf = buffer::make<double>(500.0, 1, 0, 10);
        CHECK(buf->extra().size() == 0);
    }

    SUBCASE("extra does not overlap data area")
    {
        uint8_t extra[] = {1, 2, 3, 4};
        auto buf        = buffer::make<uint8_t>(1.0, 2, 0, 4, std::span<uint8_t>{extra});

        // 写入数据区
        auto view = buf->view<uint8_t>();
        for (size_t i = 0; i < view.size(); ++i)
        {
            view[i] = static_cast<uint8_t>(i);
        }

        // extra 内容应保持不变
        auto ex = buf->extra();
        for (size_t i = 0; i < ex.size(); ++i)
        {
            CHECK(ex[i] == extra[i]);
        }
    }
}

// ============================================================================
// frame 单帧视图
// ============================================================================
TEST_CASE("buffer::frame")
{
    SUBCASE("operator[] returns correct frame data")
    {
        constexpr size_t channels = 3;
        constexpr size_t count    = 4;
        auto buf = buffer::make<float>(1000.0, channels, 0, count);
        auto view = buf->view<float>();

        // 按帧写入: [F0_C0, F0_C1, F0_C2, F1_C0, ...]
        for (size_t f = 0; f < count; ++f)
        {
            for (size_t ch = 0; ch < channels; ++ch)
            {
                view[f * channels + ch] = static_cast<float>(f * 100 + ch);
            }
        }

        // 通过 frame 读取每一帧
        for (size_t f = 0; f < count; ++f)
        {
            auto frame = (*buf)[f];
            auto fview = frame.view<float>();
            CHECK(fview.size() == channels);
            for (size_t ch = 0; ch < channels; ++ch)
            {
                CHECK(fview[ch] == doctest::Approx(static_cast<float>(f * 100 + ch)));
            }
        }
    }

    SUBCASE("frame view references buffer data")
    {
        auto buf = buffer::make<int32_t>(100.0, 2, 0, 3);
        auto view = buf->view<int32_t>();
        view[0] = 10;
        view[1] = 20;

        auto frame = (*buf)[0];
        auto fview = frame.view<int32_t>();
        CHECK(fview[0] == 10);
        CHECK(fview[1] == 20);

        // 通过 frame 修改应反映到 buffer
        fview[0] = 99;
        CHECK(view[0] == 99);
    }

    SUBCASE("const buffer returns read-only frame")
    {
        auto buf = buffer::make<float>(1000.0, 2, 0, 3);
        buf->view<float>()[0] = 1.5f;
        buf->view<float>()[1] = 2.5f;

        const auto& cbuf = *buf;
        auto cframe      = cbuf[0];
        auto cfview      = cframe.view<float>();
        CHECK(cfview[0] == doctest::Approx(1.5f));
        CHECK(cfview[1] == doctest::Approx(2.5f));
    }

    SUBCASE("frame metadata")
    {
        auto buf = buffer::make<double>(100.0, 4, 0, 10);
        auto frame = (*buf)[0];

        CHECK(frame.item_type() == buffer::type<double>());
        CHECK(frame.item_size() == sizeof(double));
        CHECK(frame.rows() == 1);
        CHECK(frame.cols() == 4);
        CHECK(frame.size() == 4);
        CHECK(frame.bytes() == 4 * sizeof(double));
    }

    SUBCASE("multi-frame operator[]")
    {
        constexpr size_t channels = 3;
        constexpr size_t count    = 5;
        auto buf = buffer::make<int32_t>(100.0, channels, 0, count);
        auto view = buf->view<int32_t>();

        // 写入 [F0_C0, F0_C1, F0_C2, F1_C0, ...]
        for (size_t i = 0; i < view.size(); ++i)
        {
            view[i] = static_cast<int32_t>(i);
        }

        // 取从第 1 帧开始的 2 帧
        auto frame = (*buf)[1, 2];
        auto fview = frame.view<int32_t>();

        CHECK(frame.rows() == 2);
        CHECK(frame.cols() == channels);
        CHECK(fview.size() == 2 * channels);

        // 第 1 帧起始偏移为 1 * channels = 3
        CHECK(fview[0] == 3);
        CHECK(fview[1] == 4);
        CHECK(fview[2] == 5);
        CHECK(fview[3] == 6);
        CHECK(fview[4] == 7);
        CHECK(fview[5] == 8);
    }

    SUBCASE("frame::make creates owning frame")
    {
        auto frame = buffer::frame::make<float>(2, 3);
        CHECK(frame.get() != nullptr);
        CHECK(frame->item_type() == buffer::type<float>());
        CHECK(frame->item_size() == sizeof(float));
        CHECK(frame->rows() == 2);
        CHECK(frame->cols() == 3);
        CHECK(frame->size() == 6);

        auto view = frame->view<float>();
        for (size_t i = 0; i < view.size(); ++i)
        {
            view[i] = static_cast<float>(i) * 1.5f;
        }

        for (size_t i = 0; i < view.size(); ++i)
        {
            CHECK(view[i] == doctest::Approx(static_cast<float>(i) * 1.5f));
        }
    }
}

// ============================================================================
// shared_ptr 生命周期管理
// ============================================================================
TEST_CASE("buffer shared_ptr lifetime")
{
    SUBCASE("multiple shared_ptr copies keep buffer alive")
    {
        std::shared_ptr<buffer> copy;
        {
            auto buf = buffer::make<float>(1000.0, 2, 0, 10);
            copy     = buf;
            CHECK(copy.use_count() == 2);
        }
        // buf 离开作用域，但 copy 仍持有引用
        CHECK(copy.use_count() == 1);
        CHECK(copy->channels() == 2);
        CHECK(copy->count() == 10);
    }

    SUBCASE("reference count tracking")
    {
        auto buf  = buffer::make<int32_t>(100.0, 1, 0, 5);
        auto buf2 = buf;
        auto buf3 = buf;
        CHECK(buf.use_count() == 3);

        buf2.reset();
        CHECK(buf.use_count() == 2);

        buf3.reset();
        CHECK(buf.use_count() == 1);
    }
}

// ============================================================================
// 各种算术类型的 roundtrip 测试
// ============================================================================
TEST_CASE("roundtrip for various arithmetic types")
{
    SUBCASE("uint8_t")
    {
        auto buf = buffer::make<uint8_t>(1.0, 2, 0, 3);
        auto v   = buf->view<uint8_t>();
        v[0] = 0;
        v[1] = 127;
        v[2] = 255;
        v[3] = 42;
        v[4] = 1;
        v[5] = 0;
        CHECK(v[0] == 0);
        CHECK(v[1] == 127);
        CHECK(v[2] == 255);
        CHECK(v[3] == 42);
        CHECK(v[4] == 1);
        CHECK(v[5] == 0);
    }

    SUBCASE("int8_t")
    {
        auto buf = buffer::make<int8_t>(1.0, 1, 0, 4);
        auto v   = buf->view<int8_t>();
        v[0] = -128;
        v[1] = -1;
        v[2] = 0;
        v[3] = 127;
        CHECK(v[0] == -128);
        CHECK(v[1] == -1);
        CHECK(v[2] == 0);
        CHECK(v[3] == 127);
    }

    SUBCASE("uint16_t")
    {
        auto buf = buffer::make<uint16_t>(1.0, 1, 0, 3);
        auto v   = buf->view<uint16_t>();
        v[0] = 0;
        v[1] = 65535;
        v[2] = 12345;
        CHECK(v[0] == 0);
        CHECK(v[1] == 65535);
        CHECK(v[2] == 12345);
    }

    SUBCASE("int32_t")
    {
        auto buf = buffer::make<int32_t>(1.0, 1, 0, 3);
        auto v   = buf->view<int32_t>();
        v[0] = -2147483648;
        v[1] = 0;
        v[2] = 2147483647;
        CHECK(v[0] == -2147483648);
        CHECK(v[1] == 0);
        CHECK(v[2] == 2147483647);
    }

    SUBCASE("uint64_t")
    {
        auto buf = buffer::make<uint64_t>(1.0, 1, 0, 2);
        auto v   = buf->view<uint64_t>();
        v[0] = 0;
        v[1] = UINT64_MAX;
        CHECK(v[0] == 0);
        CHECK(v[1] == UINT64_MAX);
    }

    SUBCASE("int64_t")
    {
        auto buf = buffer::make<int64_t>(1.0, 1, 0, 2);
        auto v   = buf->view<int64_t>();
        v[0] = INT64_MIN;
        v[1] = INT64_MAX;
        CHECK(v[0] == INT64_MIN);
        CHECK(v[1] == INT64_MAX);
    }

    SUBCASE("double")
    {
        auto buf = buffer::make<double>(1.0, 1, 0, 3);
        auto v   = buf->view<double>();
        v[0] = 3.141592653589793;
        v[1] = -2.718281828459045;
        v[2] = 0.0;
        CHECK(v[0] == doctest::Approx(3.141592653589793));
        CHECK(v[1] == doctest::Approx(-2.718281828459045));
        CHECK(v[2] == doctest::Approx(0.0));
    }
}

// ============================================================================
// 边界条件
// ============================================================================
TEST_CASE("edge cases")
{
    SUBCASE("single channel, single count")
    {
        auto buf = buffer::make<float>(100.0, 1, 0, 1);
        CHECK(buf->channels() == 1);
        CHECK(buf->count() == 1);
        CHECK(buf->bytes().size() == sizeof(float));
        auto v = buf->view<float>();
        CHECK(v.size() == 1);
        v[0] = 42.0f;
        CHECK(v[0] == doctest::Approx(42.0f));
    }

    SUBCASE("stamp = 0")
    {
        auto buf = buffer::make<int32_t>(10.0, 2, 0, 10);
        CHECK(buf->stamp() == 0);
    }

    SUBCASE("large stamp value")
    {
        auto buf = buffer::make<int32_t>(10.0, 2, 1000000, 10);
        CHECK(buf->stamp() == 1000000);
    }

    SUBCASE("sample_rate is exactly -1")
    {
        auto buf = buffer::make<float>(-1.0, 1, 0, 5);
        CHECK(buf->sample_rate() == doctest::Approx(-1.0));
    }
}

// ============================================================================
// 与 context 友元类无关的独立性 — 确保 buffer 自身功能完整
// ============================================================================
TEST_CASE("buffer independence - no context needed")
{
    auto buf = buffer::make<float>(44100.0, 2, 0, 1024);
    CHECK(buf->sample_rate() == doctest::Approx(44100.0));
    CHECK(buf->channels() == 2);
    CHECK(buf->count() == 1024);
    CHECK(buf->bytes().size() == 2 * 1024 * sizeof(float));

    auto view = buf->view<float>();
    CHECK(view.size() == 2048);

    // 写入正弦波数据模拟
    for (size_t i = 0; i < 1024; ++i)
    {
        view[i]         = std::sin(2.0 * std::numbers::pi * 440.0 * i / 44100.0);
        view[1024 + i]  = std::cos(2.0 * std::numbers::pi * 440.0 * i / 44100.0);
    }

    CHECK(view[0] == doctest::Approx(0.0).epsilon(1e-6));
    CHECK(view[1024] == doctest::Approx(1.0).epsilon(1e-6));
}