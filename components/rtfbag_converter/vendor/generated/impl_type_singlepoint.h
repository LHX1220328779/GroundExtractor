/*
 * Copyright (c) Shenzhen Yinwang Intelligent Technologies Co., Ltd. 2024-2026. All rights reserved.
 */

#ifndef IMPL_TYPE_SINGLEPOINT_H
#define IMPL_TYPE_SINGLEPOINT_H

#include <cfloat>
#include <cmath>
#include "impl_type_float.h"
#include "impl_type_uint32.h"
#include "impl_type_uint16.h"
#include "impl_type_double.h"

struct SinglePoint {
    ::Float x{ 0.0F };
    ::Float y{ 0.0F };
    ::Float z{ 0.0F };
    ::Float intensity{ 0.0F };
    ::UInt32 ring{ 0U };
    ::UInt16 column{ 0U };
    ::Double timestamp{ 0.0 };

    static bool IsPlane()
    {
        return true;
    }


    using IsEnumerableTag = void;
    template<typename F>
    void enumerate(F& fun)
    {
        fun(x);
        fun(y);
        fun(z);
        fun(intensity);
        fun(ring);
        fun(column);
        fun(timestamp);
    }

    template<typename F>
    void enumerate(F& fun) const
    {
        fun(x);
        fun(y);
        fun(z);
        fun(intensity);
        fun(ring);
        fun(column);
        fun(timestamp);
    }

    template<typename F>
    void enumerate_internal(F& fun)
    {
        fun("x", x);
        fun("y", y);
        fun("z", z);
        fun("intensity", intensity);
        fun("ring", ring);
        fun("column", column);
        fun("timestamp", timestamp);
    }

    template<typename F>
    void enumerate_internal(F& fun) const
    {
        fun("x", x);
        fun("y", y);
        fun("z", z);
        fun("intensity", intensity);
        fun("ring", ring);
        fun("column", column);
        fun("timestamp", timestamp);
    }

    friend bool operator==(const ::SinglePoint& lhs, const ::SinglePoint& rhs) noexcept
    {
        return (fabs(static_cast<double>(lhs.x - rhs.x)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.y - rhs.y)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.z - rhs.z)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.intensity - rhs.intensity)) < DBL_EPSILON) && (lhs.ring == rhs.ring) && (lhs.column == rhs.column) && (fabs(static_cast<double>(lhs.timestamp - rhs.timestamp)) < DBL_EPSILON);
    }
};


#endif // IMPL_TYPE_SINGLEPOINT_H
