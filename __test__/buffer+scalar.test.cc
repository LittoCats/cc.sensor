#include <sensor/buffer.h>
#include <sensor/buffer+scalar.h>
#include "doctest.h"

using namespace sensor;

// ============================================================================
// frame op scalar
// ============================================================================
TEST_CASE("frame scalar arithmetic")
{
    SUBCASE("frame + scalar")
    {
        auto f = buffer::frame::make<float>(2, 3);
        auto v = f.view<float>();
        for (size_t i = 0; i < v.size(); ++i) v[i] = static_cast<float>(i);

        auto r = f + 2.0f;
        auto rv = r.view<float>();
        for (size_t i = 0; i < rv.size(); ++i)
        {
            CHECK(rv[i] == doctest::Approx(static_cast<float>(i) + 2.0f));
        }
    }

    SUBCASE("frame - scalar")
    {
        auto f = buffer::frame::make<float>(2, 3);
        auto v = f.view<float>();
        for (size_t i = 0; i < v.size(); ++i) v[i] = static_cast<float>(i);

        auto r = f - 2.0f;
        auto rv = r.view<float>();
        for (size_t i = 0; i < rv.size(); ++i)
        {
            CHECK(rv[i] == doctest::Approx(static_cast<float>(i) - 2.0f));
        }
    }

    SUBCASE("frame * scalar")
    {
        auto f = buffer::frame::make<float>(2, 3);
        auto v = f.view<float>();
        for (size_t i = 0; i < v.size(); ++i) v[i] = static_cast<float>(i);

        auto r = f * 3.0f;
        auto rv = r.view<float>();
        for (size_t i = 0; i < rv.size(); ++i)
        {
            CHECK(rv[i] == doctest::Approx(static_cast<float>(i) * 3.0f));
        }
    }

    SUBCASE("frame / scalar")
    {
        auto f = buffer::frame::make<float>(2, 3);
        auto v = f.view<float>();
        for (size_t i = 0; i < v.size(); ++i) v[i] = static_cast<float>(i + 1);

        auto r = f / 2.0f;
        auto rv = r.view<float>();
        for (size_t i = 0; i < rv.size(); ++i)
        {
            CHECK(rv[i] == doctest::Approx(static_cast<float>(i + 1) / 2.0f));
        }
    }
}

// ============================================================================
// frame op frame
// ============================================================================
TEST_CASE("frame frame arithmetic")
{
    SUBCASE("frame + frame")
    {
        auto a = buffer::frame::make<int32_t>(2, 2);
        auto b = buffer::frame::make<int32_t>(2, 2);

        auto av = a.view<int32_t>();
        auto bv = b.view<int32_t>();
        for (size_t i = 0; i < av.size(); ++i)
        {
            av[i] = static_cast<int32_t>(i);
            bv[i] = static_cast<int32_t>(i * 10);
        }

        auto r = a + b;
        auto rv = r.view<int32_t>();
        for (size_t i = 0; i < rv.size(); ++i)
        {
            CHECK(rv[i] == static_cast<int32_t>(i + i * 10));
        }
    }

    SUBCASE("frame - frame")
    {
        auto a = buffer::frame::make<int32_t>(2, 2);
        auto b = buffer::frame::make<int32_t>(2, 2);

        auto av = a.view<int32_t>();
        auto bv = b.view<int32_t>();
        for (size_t i = 0; i < av.size(); ++i)
        {
            av[i] = static_cast<int32_t>(i * 10);
            bv[i] = static_cast<int32_t>(i);
        }

        auto r = a - b;
        auto rv = r.view<int32_t>();
        for (size_t i = 0; i < rv.size(); ++i)
        {
            CHECK(rv[i] == static_cast<int32_t>(i * 10 - i));
        }
    }

    SUBCASE("frame * frame")
    {
        auto a = buffer::frame::make<float>(2, 2);
        auto b = buffer::frame::make<float>(2, 2);

        auto av = a.view<float>();
        auto bv = b.view<float>();
        for (size_t i = 0; i < av.size(); ++i)
        {
            av[i] = static_cast<float>(i + 1);
            bv[i] = static_cast<float>(i + 2);
        }

        auto r = a * b;
        auto rv = r.view<float>();
        for (size_t i = 0; i < rv.size(); ++i)
        {
            CHECK(rv[i] == doctest::Approx(static_cast<float>(i + 1) * static_cast<float>(i + 2)));
        }
    }

    SUBCASE("frame / frame")
    {
        auto a = buffer::frame::make<float>(2, 2);
        auto b = buffer::frame::make<float>(2, 2);

        auto av = a.view<float>();
        auto bv = b.view<float>();
        for (size_t i = 0; i < av.size(); ++i)
        {
            av[i] = static_cast<float>((i + 1) * 10);
            bv[i] = static_cast<float>(i + 1);
        }

        auto r = a / b;
        auto rv = r.view<float>();
        for (size_t i = 0; i < rv.size(); ++i)
        {
            CHECK(rv[i] == doctest::Approx(10.0f));
        }
    }
}

// ============================================================================
// compound assignment: scalar
// ============================================================================
TEST_CASE("frame compound assignment scalar")
{
    SUBCASE("frame += scalar")
    {
        auto f = buffer::frame::make<float>(2, 2);
        auto v = f.view<float>();
        for (size_t i = 0; i < v.size(); ++i) v[i] = static_cast<float>(i);

        f += 5.0f;
        for (size_t i = 0; i < v.size(); ++i)
        {
            CHECK(v[i] == doctest::Approx(static_cast<float>(i) + 5.0f));
        }
    }

    SUBCASE("frame -= scalar")
    {
        auto f = buffer::frame::make<float>(2, 2);
        auto v = f.view<float>();
        for (size_t i = 0; i < v.size(); ++i) v[i] = static_cast<float>(i + 10);

        f -= 2.0f;
        for (size_t i = 0; i < v.size(); ++i)
        {
            CHECK(v[i] == doctest::Approx(static_cast<float>(i + 10) - 2.0f));
        }
    }

    SUBCASE("frame *= scalar")
    {
        auto f = buffer::frame::make<float>(2, 2);
        auto v = f.view<float>();
        for (size_t i = 0; i < v.size(); ++i) v[i] = static_cast<float>(i);

        f *= 3.0f;
        for (size_t i = 0; i < v.size(); ++i)
        {
            CHECK(v[i] == doctest::Approx(static_cast<float>(i) * 3.0f));
        }
    }

    SUBCASE("frame /= scalar")
    {
        auto f = buffer::frame::make<float>(2, 2);
        auto v = f.view<float>();
        for (size_t i = 0; i < v.size(); ++i) v[i] = static_cast<float>((i + 1) * 6);

        f /= 3.0f;
        for (size_t i = 0; i < v.size(); ++i)
        {
            CHECK(v[i] == doctest::Approx(static_cast<float>((i + 1) * 2)));
        }
    }
}

// ============================================================================
// compound assignment: frame
// ============================================================================
TEST_CASE("frame compound assignment frame")
{
    SUBCASE("frame += frame")
    {
        auto a = buffer::frame::make<int32_t>(2, 2);
        auto b = buffer::frame::make<int32_t>(2, 2);

        auto av = a.view<int32_t>();
        auto bv = b.view<int32_t>();
        for (size_t i = 0; i < av.size(); ++i)
        {
            av[i] = static_cast<int32_t>(i);
            bv[i] = static_cast<int32_t>(i * 2);
        }

        a += b;
        for (size_t i = 0; i < av.size(); ++i)
        {
            CHECK(av[i] == static_cast<int32_t>(i + i * 2));
        }
    }
}

// ============================================================================
// frame broadcasting: row / col / scalar
// ============================================================================
TEST_CASE("frame broadcasting")
{
    SUBCASE("frame + single-row frame")
    {
        auto a = buffer::frame::make<float>(3, 2);
        auto b = buffer::frame::make<float>(1, 2);

        auto av = a.view<float>();
        auto bv = b.view<float>();
        for (size_t i = 0; i < av.size(); ++i) av[i] = static_cast<float>(i);
        bv[0] = 10.0f;
        bv[1] = 20.0f;

        auto r = a + b;
        auto rv = r.view<float>();
        CHECK(rv.size() == 6);
        CHECK(rv[0] == doctest::Approx(10.0f));
        CHECK(rv[1] == doctest::Approx(21.0f));
        CHECK(rv[2] == doctest::Approx(12.0f));
        CHECK(rv[3] == doctest::Approx(23.0f));
        CHECK(rv[4] == doctest::Approx(14.0f));
        CHECK(rv[5] == doctest::Approx(25.0f));
    }

    SUBCASE("frame * single-row frame (Hadamard)")
    {
        auto a = buffer::frame::make<float>(3, 2);
        auto b = buffer::frame::make<float>(1, 2);

        auto av = a.view<float>();
        auto bv = b.view<float>();
        for (size_t i = 0; i < av.size(); ++i) av[i] = static_cast<float>(i + 1);
        bv[0] = 2.0f;
        bv[1] = 3.0f;

        auto r = a * b;
        auto rv = r.view<float>();
        // row 0: [1*2, 2*3] = [2, 6]
        // row 1: [3*2, 4*3] = [6, 12]
        // row 2: [5*2, 6*3] = [10, 18]
        CHECK(rv[0] == doctest::Approx(2.0f));
        CHECK(rv[1] == doctest::Approx(6.0f));
        CHECK(rv[2] == doctest::Approx(6.0f));
        CHECK(rv[3] == doctest::Approx(12.0f));
        CHECK(rv[4] == doctest::Approx(10.0f));
        CHECK(rv[5] == doctest::Approx(18.0f));
    }

    SUBCASE("frame /= single-row frame")
    {
        auto a = buffer::frame::make<float>(2, 3);
        auto b = buffer::frame::make<float>(1, 3);

        auto av = a.view<float>();
        auto bv = b.view<float>();
        for (size_t i = 0; i < av.size(); ++i) av[i] = static_cast<float>((i + 1) * 2);
        bv[0] = 2.0f;
        bv[1] = 2.0f;
        bv[2] = 2.0f;

        a /= b;
        CHECK(av[0] == doctest::Approx(1.0f));
        CHECK(av[1] == doctest::Approx(2.0f));
        CHECK(av[2] == doctest::Approx(3.0f));
        CHECK(av[3] == doctest::Approx(4.0f));
        CHECK(av[4] == doctest::Approx(5.0f));
        CHECK(av[5] == doctest::Approx(6.0f));
    }

    SUBCASE("frame + single-col frame")
    {
        auto a = buffer::frame::make<float>(3, 2);
        auto b = buffer::frame::make<float>(3, 1);

        auto av = a.view<float>();
        auto bv = b.view<float>();
        for (size_t i = 0; i < av.size(); ++i) av[i] = static_cast<float>(i);
        bv[0] = 10.0f;
        bv[1] = 20.0f;
        bv[2] = 30.0f;

        auto r = a + b;
        auto rv = r.view<float>();
        // row 0: [0+10, 1+10]
        // row 1: [2+20, 3+20]
        // row 2: [4+30, 5+30]
        CHECK(rv[0] == doctest::Approx(10.0f));
        CHECK(rv[1] == doctest::Approx(11.0f));
        CHECK(rv[2] == doctest::Approx(22.0f));
        CHECK(rv[3] == doctest::Approx(23.0f));
        CHECK(rv[4] == doctest::Approx(34.0f));
        CHECK(rv[5] == doctest::Approx(35.0f));
    }

    SUBCASE("frame *= single-col frame")
    {
        auto a = buffer::frame::make<float>(2, 3);
        auto b = buffer::frame::make<float>(2, 1);

        auto av = a.view<float>();
        auto bv = b.view<float>();
        for (size_t i = 0; i < av.size(); ++i) av[i] = static_cast<float>(i + 1);
        bv[0] = 2.0f;
        bv[1] = 3.0f;

        a *= b;
        // row 0: [1*2, 2*2, 3*2] = [2, 4, 6]
        // row 1: [4*3, 5*3, 6*3] = [12, 15, 18]
        CHECK(av[0] == doctest::Approx(2.0f));
        CHECK(av[1] == doctest::Approx(4.0f));
        CHECK(av[2] == doctest::Approx(6.0f));
        CHECK(av[3] == doctest::Approx(12.0f));
        CHECK(av[4] == doctest::Approx(15.0f));
        CHECK(av[5] == doctest::Approx(18.0f));
    }

    SUBCASE("frame + single-element frame")
    {
        auto a = buffer::frame::make<float>(2, 3);
        auto b = buffer::frame::make<float>(1, 1);

        auto av = a.view<float>();
        auto bv = b.view<float>();
        for (size_t i = 0; i < av.size(); ++i) av[i] = static_cast<float>(i);
        bv[0] = 100.0f;

        auto r = a + b;
        auto rv = r.view<float>();
        for (size_t i = 0; i < rv.size(); ++i)
        {
            CHECK(rv[i] == doctest::Approx(static_cast<float>(i) + 100.0f));
        }
    }
}

// ============================================================================
// frame transpose
// ============================================================================
TEST_CASE("frame transpose")
{
    SUBCASE("const transpose rectangular")
    {
        auto f = buffer::frame::make<int32_t>(2, 3);
        auto v = f.view<int32_t>();
        for (size_t i = 0; i < v.size(); ++i) v[i] = static_cast<int32_t>(i + 1);

        auto t = static_cast<const buffer::frame&>(f).transpose();

        CHECK(t.rows() == 3);
        CHECK(t.cols() == 2);
        CHECK(t.item_type() == f.item_type());

        auto tv = t.view<int32_t>();
        //  1 2 3      1 4
        //  4 5 6  ->  2 5
        //              3 6
        CHECK(tv[0] == 1);
        CHECK(tv[1] == 4);
        CHECK(tv[2] == 2);
        CHECK(tv[3] == 5);
        CHECK(tv[4] == 3);
        CHECK(tv[5] == 6);

        CHECK(v[0] == 1);
        CHECK(v[5] == 6);
    }

    SUBCASE("const transpose single row")
    {
        auto f = buffer::frame::make<float>(1, 4);
        auto v = f.view<float>();
        for (size_t i = 0; i < v.size(); ++i) v[i] = static_cast<float>(i + 1);

        auto t = static_cast<const buffer::frame&>(f).transpose();
        CHECK(t.rows() == 4);
        CHECK(t.cols() == 1);

        auto tv = t.view<float>();
        CHECK(tv[0] == doctest::Approx(1.0f));
        CHECK(tv[1] == doctest::Approx(2.0f));
        CHECK(tv[2] == doctest::Approx(3.0f));
        CHECK(tv[3] == doctest::Approx(4.0f));
    }

    SUBCASE("mutable transpose square in place")
    {
        auto f = buffer::frame::make<int32_t>(3, 3);
        auto v = f.view<int32_t>();
        for (size_t i = 0; i < v.size(); ++i) v[i] = static_cast<int32_t>(i + 1);

        auto* old_data = f.bytes().data();
        auto& ref      = f.transpose();

        CHECK(&ref == &f);
        CHECK(f.rows() == 3);
        CHECK(f.cols() == 3);
        CHECK(f.bytes().data() == old_data);

        CHECK(v[0] == 1);
        CHECK(v[1] == 4);
        CHECK(v[2] == 7);
        CHECK(v[3] == 2);
        CHECK(v[4] == 5);
        CHECK(v[5] == 8);
        CHECK(v[6] == 3);
        CHECK(v[7] == 6);
        CHECK(v[8] == 9);
    }

    SUBCASE("mutable transpose rectangular in place")
    {
        auto f = buffer::frame::make<float>(2, 4);
        auto v = f.view<float>();
        for (size_t i = 0; i < v.size(); ++i) v[i] = static_cast<float>(i + 1);

        auto* old_data = f.bytes().data();
        f.transpose();

        CHECK(f.bytes().data() == old_data);
        CHECK(f.rows() == 4);
        CHECK(f.cols() == 2);

        auto tv = f.view<float>();
        //  1 2 3 4      1 5
        //  5 6 7 8  ->  2 6
        //                3 7
        //                4 8
        CHECK(tv[0] == doctest::Approx(1.0f));
        CHECK(tv[1] == doctest::Approx(5.0f));
        CHECK(tv[2] == doctest::Approx(2.0f));
        CHECK(tv[3] == doctest::Approx(6.0f));
        CHECK(tv[4] == doctest::Approx(3.0f));
        CHECK(tv[5] == doctest::Approx(7.0f));
        CHECK(tv[6] == doctest::Approx(4.0f));
        CHECK(tv[7] == doctest::Approx(8.0f));
    }

    SUBCASE("mutable transpose vector in place")
    {
        auto f = buffer::frame::make<int32_t>(1, 5);
        auto v = f.view<int32_t>();
        for (size_t i = 0; i < v.size(); ++i) v[i] = static_cast<int32_t>(i + 1);

        auto* old_data = f.bytes().data();
        f.transpose();

        CHECK(f.bytes().data() == old_data);
        CHECK(f.rows() == 5);
        CHECK(f.cols() == 1);

        auto tv = f.view<int32_t>();
        CHECK(tv[0] == 1);
        CHECK(tv[1] == 2);
        CHECK(tv[2] == 3);
        CHECK(tv[3] == 4);
        CHECK(tv[4] == 5);
    }
}

// ============================================================================
// buffer frame with scalar operators
// ============================================================================
TEST_CASE("buffer frame scalar integration")
{
    auto buf = buffer::make<float>(1000.0, 3, 0, 4);
    auto view = buf->view<float>();
    for (size_t i = 0; i < view.size(); ++i) view[i] = static_cast<float>(i);

    const auto& f = (*buf)[1, 2];
    auto r = f + 1.0f;
    auto rv = r.view<float>();

    // frame f starts at index 3 (frame 1, 3 channels), covers 2 frames
    CHECK(rv[0] == doctest::Approx(4.0f));
    CHECK(rv[1] == doctest::Approx(5.0f));
    CHECK(rv[2] == doctest::Approx(6.0f));
    CHECK(rv[3] == doctest::Approx(7.0f));
    CHECK(rv[4] == doctest::Approx(8.0f));
    CHECK(rv[5] == doctest::Approx(9.0f));
}
