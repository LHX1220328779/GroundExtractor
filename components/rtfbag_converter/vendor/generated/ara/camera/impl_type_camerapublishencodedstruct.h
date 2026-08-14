/*
 * Copyright (c) Shenzhen Yinwang Intelligent Technologies Co., Ltd. 2024-2026. All rights reserved.
 */

#ifndef ARA_CAMERA_IMPL_TYPE_CAMERAPUBLISHENCODEDSTRUCT_H
#define ARA_CAMERA_IMPL_TYPE_CAMERAPUBLISHENCODEDSTRUCT_H

#include "impl_type_uint32.h"
#include "impl_type_string.h"
#include "ara/camera/impl_type_pointdatastruct.h"
#include "ara/camera/impl_type_cameraheaderstruct.h"

namespace ara {
namespace camera {
struct CameraPublishEncodedStruct {
    ::UInt32 DataSize{ 0U };
    ::UInt32 SendTimeHigh{ 0U };
    ::UInt32 SendTimeLow{ 0U };
    ::UInt32 FrameType{ 0U };
    ::String VideoFormat;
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
        fun(DataSize);
        fun(SendTimeHigh);
        fun(SendTimeLow);
        fun(FrameType);
        fun(VideoFormat);
        fun(RawData);
        fun(CameraHeader);
    }

    template<typename F>
    void enumerate(F& fun) const
    {
        fun(DataSize);
        fun(SendTimeHigh);
        fun(SendTimeLow);
        fun(FrameType);
        fun(VideoFormat);
        fun(RawData);
        fun(CameraHeader);
    }

    template<typename F>
    void enumerate_internal(F& fun)
    {
        fun("DataSize", DataSize);
        fun("SendTimeHigh", SendTimeHigh);
        fun("SendTimeLow", SendTimeLow);
        fun("FrameType", FrameType);
        fun("VideoFormat", VideoFormat);
        fun("RawData", RawData);
        fun("CameraHeader", CameraHeader);
    }

    template<typename F>
    void enumerate_internal(F& fun) const
    {
        fun("DataSize", DataSize);
        fun("SendTimeHigh", SendTimeHigh);
        fun("SendTimeLow", SendTimeLow);
        fun("FrameType", FrameType);
        fun("VideoFormat", VideoFormat);
        fun("RawData", RawData);
        fun("CameraHeader", CameraHeader);
    }

    friend bool operator==(const ::ara::camera::CameraPublishEncodedStruct& lhs, const ::ara::camera::CameraPublishEncodedStruct& rhs) noexcept
    {
        return (lhs.DataSize == rhs.DataSize) && (lhs.SendTimeHigh == rhs.SendTimeHigh) && (lhs.SendTimeLow == rhs.SendTimeLow) && (lhs.FrameType == rhs.FrameType) && (lhs.VideoFormat == rhs.VideoFormat) && (lhs.RawData == rhs.RawData) && (lhs.CameraHeader == rhs.CameraHeader);
    }
};
} // namespace camera
} // namespace ara


#endif // ARA_CAMERA_IMPL_TYPE_CAMERAPUBLISHENCODEDSTRUCT_H
