/*
 * Copyright (c) Shenzhen Yinwang Intelligent Technologies Co., Ltd. 2024-2026. All rights reserved.
 */

#ifndef ARA_CAMERA_IMPL_TYPE_CAMERAHEADTIMESTRUCT_H
#define ARA_CAMERA_IMPL_TYPE_CAMERAHEADTIMESTRUCT_H

#include "impl_type_uint32.h"

namespace ara {
namespace camera {
struct CameraHeadTimeStruct {
    ::UInt32 Sec{ 0U };
    ::UInt32 Nsec{ 0U };
    ::UInt32 ExpStartS{ 0U };
    ::UInt32 ExpStartNs{ 0U };
    ::UInt32 ExpEndS{ 0U };
    ::UInt32 ExpEndNs{ 0U };
    ::UInt32 Shutter1{ 0U };
    ::UInt32 Shutter2{ 0U };

    static bool IsPlane()
    {
        return true;
    }


    using IsEnumerableTag = void;
    template<typename F>
    void enumerate(F& fun)
    {
        fun(Sec);
        fun(Nsec);
        fun(ExpStartS);
        fun(ExpStartNs);
        fun(ExpEndS);
        fun(ExpEndNs);
        fun(Shutter1);
        fun(Shutter2);
    }

    template<typename F>
    void enumerate(F& fun) const
    {
        fun(Sec);
        fun(Nsec);
        fun(ExpStartS);
        fun(ExpStartNs);
        fun(ExpEndS);
        fun(ExpEndNs);
        fun(Shutter1);
        fun(Shutter2);
    }

    template<typename F>
    void enumerate_internal(F& fun)
    {
        fun("Sec", Sec);
        fun("Nsec", Nsec);
        fun("ExpStartS", ExpStartS);
        fun("ExpStartNs", ExpStartNs);
        fun("ExpEndS", ExpEndS);
        fun("ExpEndNs", ExpEndNs);
        fun("Shutter1", Shutter1);
        fun("Shutter2", Shutter2);
    }

    template<typename F>
    void enumerate_internal(F& fun) const
    {
        fun("Sec", Sec);
        fun("Nsec", Nsec);
        fun("ExpStartS", ExpStartS);
        fun("ExpStartNs", ExpStartNs);
        fun("ExpEndS", ExpEndS);
        fun("ExpEndNs", ExpEndNs);
        fun("Shutter1", Shutter1);
        fun("Shutter2", Shutter2);
    }

    friend bool operator==(const ::ara::camera::CameraHeadTimeStruct& lhs, const ::ara::camera::CameraHeadTimeStruct& rhs) noexcept
    {
        return (lhs.Sec == rhs.Sec) && (lhs.Nsec == rhs.Nsec) && (lhs.ExpStartS == rhs.ExpStartS) && (lhs.ExpStartNs == rhs.ExpStartNs) && (lhs.ExpEndS == rhs.ExpEndS) && (lhs.ExpEndNs == rhs.ExpEndNs) && (lhs.Shutter1 == rhs.Shutter1) && (lhs.Shutter2 == rhs.Shutter2);
    }
};
} // namespace camera
} // namespace ara


#endif // ARA_CAMERA_IMPL_TYPE_CAMERAHEADTIMESTRUCT_H
