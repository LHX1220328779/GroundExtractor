/*
 * Copyright (c) Shenzhen Yinwang Intelligent Technologies Co., Ltd. 2024-2026. All rights reserved.
 */

#ifndef ARA_CAMERA_IMPL_TYPE_CAMERAPUBLISHDECODEDSTRUCT_H
#define ARA_CAMERA_IMPL_TYPE_CAMERAPUBLISHDECODEDSTRUCT_H

#include "impl_type_uint32.h"
#include "ara/camera/impl_type_pointdatastruct.h"
#include "ara/camera/impl_type_cameraheaderstruct.h"

namespace ara {
namespace camera {
struct CameraPublishDecodedStruct {
    ::UInt32 Height{ 0U };
    ::UInt32 Width{ 0U };
    ::UInt32 SendTimeHigh{ 0U };
    ::UInt32 SendTimeLow{ 0U };
    ::UInt32 FrameType{ 0U };
    ::UInt32 DataSize{ 0U };
    ::ara::camera::PointDataStruct RawData;
    ::ara::camera::CameraHeaderStruct CameraHeader;

    static bool IsPlane()
    {
        return false;
    }


    using IsEnumerableTag = void;
    template<typename F>
    void enumerate(F& fun)
    {
        fun(Height);
        fun(Width);
        fun(SendTimeHigh);
        fun(SendTimeLow);
        fun(FrameType);
        fun(DataSize);
        fun(RawData);
        fun(CameraHeader);
    }

    template<typename F>
    void enumerate(F& fun) const
    {
        fun(Height);
        fun(Width);
        fun(SendTimeHigh);
        fun(SendTimeLow);
        fun(FrameType);
        fun(DataSize);
        fun(RawData);
        fun(CameraHeader);
    }

    template<typename F>
    void enumerate_internal(F& fun)
    {
        fun("Height", Height);
        fun("Width", Width);
        fun("SendTimeHigh", SendTimeHigh);
        fun("SendTimeLow", SendTimeLow);
        fun("FrameType", FrameType);
        fun("DataSize", DataSize);
        fun("RawData", RawData);
        fun("CameraHeader", CameraHeader);
    }

    template<typename F>
    void enumerate_internal(F& fun) const
    {
        fun("Height", Height);
        fun("Width", Width);
        fun("SendTimeHigh", SendTimeHigh);
        fun("SendTimeLow", SendTimeLow);
        fun("FrameType", FrameType);
        fun("DataSize", DataSize);
        fun("RawData", RawData);
        fun("CameraHeader", CameraHeader);
    }

    friend bool operator==(const ::ara::camera::CameraPublishDecodedStruct& lhs, const ::ara::camera::CameraPublishDecodedStruct& rhs) noexcept
    {
        return (lhs.Height == rhs.Height) && (lhs.Width == rhs.Width) && (lhs.SendTimeHigh == rhs.SendTimeHigh) && (lhs.SendTimeLow == rhs.SendTimeLow) && (lhs.FrameType == rhs.FrameType) && (lhs.DataSize == rhs.DataSize) && (lhs.RawData == rhs.RawData) && (lhs.CameraHeader == rhs.CameraHeader);
    }
};
} // namespace camera
} // namespace ara


#endif // ARA_CAMERA_IMPL_TYPE_CAMERAPUBLISHDECODEDSTRUCT_H
