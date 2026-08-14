/*
 * Copyright (c) Shenzhen Yinwang Intelligent Technologies Co., Ltd. 2024-2026. All rights reserved.
 */

#ifndef IMPL_TYPE_TSTDRIVERLIDARMSG_H
#define IMPL_TYPE_TSTDRIVERLIDARMSG_H

#include "impl_type_header.h"
#include "impl_type_uint32.h"
#include "impl_type_pointcloud2.h"

struct tstDriverLidarMsg {
    ::Header st_header;
    ::UInt32 u32_height{ 0U };
    ::UInt32 u32_width{ 0U };
    bool bo_is_bigendian{ false };
    bool bo_is_dense{ false };
    ::UInt32 u32_point_step{ 0U };
    ::UInt32 u32_row_step{ 0U };
    ::PointCloud2 st_data;

    static bool IsPlane()
    {
        return false;
    }


    using IsEnumerableTag = void;
    template<typename F>
    void enumerate(F& fun)
    {
        fun(st_header);
        fun(u32_height);
        fun(u32_width);
        fun(bo_is_bigendian);
        fun(bo_is_dense);
        fun(u32_point_step);
        fun(u32_row_step);
        fun(st_data);
    }

    template<typename F>
    void enumerate(F& fun) const
    {
        fun(st_header);
        fun(u32_height);
        fun(u32_width);
        fun(bo_is_bigendian);
        fun(bo_is_dense);
        fun(u32_point_step);
        fun(u32_row_step);
        fun(st_data);
    }

    template<typename F>
    void enumerate_internal(F& fun)
    {
        fun("st_header", st_header);
        fun("u32_height", u32_height);
        fun("u32_width", u32_width);
        fun("bo_is_bigendian", bo_is_bigendian);
        fun("bo_is_dense", bo_is_dense);
        fun("u32_point_step", u32_point_step);
        fun("u32_row_step", u32_row_step);
        fun("st_data", st_data);
    }

    template<typename F>
    void enumerate_internal(F& fun) const
    {
        fun("st_header", st_header);
        fun("u32_height", u32_height);
        fun("u32_width", u32_width);
        fun("bo_is_bigendian", bo_is_bigendian);
        fun("bo_is_dense", bo_is_dense);
        fun("u32_point_step", u32_point_step);
        fun("u32_row_step", u32_row_step);
        fun("st_data", st_data);
    }

    friend bool operator==(const ::tstDriverLidarMsg& lhs, const ::tstDriverLidarMsg& rhs) noexcept
    {
        return (lhs.st_header == rhs.st_header) && (lhs.u32_height == rhs.u32_height) && (lhs.u32_width == rhs.u32_width) && (lhs.bo_is_bigendian == rhs.bo_is_bigendian) && (lhs.bo_is_dense == rhs.bo_is_dense) && (lhs.u32_point_step == rhs.u32_point_step) && (lhs.u32_row_step == rhs.u32_row_step) && (lhs.st_data == rhs.st_data);
    }
};


#endif // IMPL_TYPE_TSTDRIVERLIDARMSG_H
