#pragma once

// doctest printing of ByteMath types, so failed checks show the values.

#include <bytee/math/quat.hpp>
#include <bytee/math/vec.hpp>

#include <doctest/doctest.h>

#include <initializer_list>

namespace bytee::tests {

inline doctest::String join(std::initializer_list<float> values) {
    doctest::String text = "(";
    bool first = true;
    for (const float value : values) {
        text += first ? "" : ", ";
        text += doctest::toString(value);
        first = false;
    }
    return text + ")";
}

} // namespace bytee::tests

template <>
struct doctest::StringMaker<bytee::math::Vec2> {
    static doctest::String convert(const bytee::math::Vec2& v) { return bytee::tests::join({v.x, v.y}); }
};
template <>
struct doctest::StringMaker<bytee::math::Vec3> {
    static doctest::String convert(const bytee::math::Vec3& v) { return bytee::tests::join({v.x, v.y, v.z}); }
};
template <>
struct doctest::StringMaker<bytee::math::Vec4> {
    static doctest::String convert(const bytee::math::Vec4& v) { return bytee::tests::join({v.x, v.y, v.z, v.w}); }
};
template <>
struct doctest::StringMaker<bytee::math::Quat> {
    static doctest::String convert(const bytee::math::Quat& q) { return bytee::tests::join({q.x, q.y, q.z, q.w}); }
};
