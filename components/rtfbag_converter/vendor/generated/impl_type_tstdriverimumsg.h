/*
 * Copyright (c) Shenzhen Yinwang Intelligent Technologies Co., Ltd. 2024-2026. All rights reserved.
 */

#ifndef IMPL_TYPE_TSTDRIVERIMUMSG_H
#define IMPL_TYPE_TSTDRIVERIMUMSG_H

#include <cfloat>
#include <cmath>
#include "impl_type_float.h"
#include "impl_type_double.h"
#include "impl_type_int8.h"
#include "impl_type_point3d.h"
#include "impl_type_uint8.h"
#include "impl_type_uint16.h"

struct tstDriverImuMsg {
    ::Float f_pos_alt{ 0.0F };
    ::Double d_time{ 0.0 };
    ::Double d_pos_lon{ 0.0 };
    ::Double d_pos_lat{ 0.0 };
    ::Float f_vel_lateral{ 0.0F };
    ::Float f_vel_forward{ 0.0F };
    ::Float f_accel_z{ 0.0F };
    ::Float f_accel_y{ 0.0F };
    ::Float f_accel_x{ 0.0F };
    ::Float f_angle_roll{ 0.0F };
    ::Float f_angle_pitch{ 0.0F };
    ::Float f_angle_heading{ 0.0F };
    ::Float f_angle_rate_z{ 0.0F };
    ::Float f_angle_rate_y{ 0.0F };
    ::Float f_angle_rate_x{ 0.0F };
    ::Int8 i8_ins_pos_mode{ 0 };
    ::Float f_vel_under{ 0.0F };
    ::Int8 i8_time_hour{ 0 };
    ::Int8 i8_time_minute{ 0 };
    ::Int8 i8_time_second{ 0 };
    ::Float f_time_h_second{ 0.0F };
    ::Int8 i8_time_day{ 0 };
    ::Int8 i8_time_month{ 0 };
    ::Int8 i8_time_century{ 0 };
    ::Int8 i8_time_year{ 0 };
    ::Float f_vel_base{ 0.0F };
    ::Point3D st_point_3d;
    ::UInt8 u8_gps_num_sats{ 0U };
    ::Float f_angle_rate_raw_z{ 0.0F };
    ::Float f_angle_rate_raw_x{ 0.0F };
    ::Float f_angle_rate_raw_y{ 0.0F };
    ::Float f_accel_raw_x{ 0.0F };
    ::Float f_accel_raw_y{ 0.0F };
    ::Float f_accel_raw_z{ 0.0F };
    ::Float f_pos_e_sigma{ 0.0F };
    ::Float f_pos_n_sigma{ 0.0F };
    ::Float f_pos_u_sigma{ 0.0F };
    ::Float f_vel_sigma{ 0.0F };
    ::Float f_angle_heading_sigma{ 0.0F };
    ::Float f_angle_pitch_sigma{ 0.0F };
    ::Float f_roll_sigma{ 0.0F };
    ::Double d_wheel_speed_fl{ 0.0 };
    ::Double d_wheel_speed_fr{ 0.0 };
    ::Double d_wheel_speed_rl{ 0.0 };
    ::Double d_wheel_speed_rr{ 0.0 };
    ::UInt16 ui16_wheel_pluse_counter_lf{ 0U };
    ::UInt16 ui16_wheel_pluse_counter_lr{ 0U };
    ::UInt16 ui16_wheel_pluse_counter_rf{ 0U };
    ::UInt16 ui16_wheel_pluse_counter_rr{ 0U };

    static bool IsPlane()
    {
        return true;
    }


    using IsEnumerableTag = void;
    template<typename F>
    void enumerate(F& fun)
    {
        fun(f_pos_alt);
        fun(d_time);
        fun(d_pos_lon);
        fun(d_pos_lat);
        fun(f_vel_lateral);
        fun(f_vel_forward);
        fun(f_accel_z);
        fun(f_accel_y);
        fun(f_accel_x);
        fun(f_angle_roll);
        fun(f_angle_pitch);
        fun(f_angle_heading);
        fun(f_angle_rate_z);
        fun(f_angle_rate_y);
        fun(f_angle_rate_x);
        fun(i8_ins_pos_mode);
        fun(f_vel_under);
        fun(i8_time_hour);
        fun(i8_time_minute);
        fun(i8_time_second);
        fun(f_time_h_second);
        fun(i8_time_day);
        fun(i8_time_month);
        fun(i8_time_century);
        fun(i8_time_year);
        fun(f_vel_base);
        fun(st_point_3d);
        fun(u8_gps_num_sats);
        fun(f_angle_rate_raw_z);
        fun(f_angle_rate_raw_x);
        fun(f_angle_rate_raw_y);
        fun(f_accel_raw_x);
        fun(f_accel_raw_y);
        fun(f_accel_raw_z);
        fun(f_pos_e_sigma);
        fun(f_pos_n_sigma);
        fun(f_pos_u_sigma);
        fun(f_vel_sigma);
        fun(f_angle_heading_sigma);
        fun(f_angle_pitch_sigma);
        fun(f_roll_sigma);
        fun(d_wheel_speed_fl);
        fun(d_wheel_speed_fr);
        fun(d_wheel_speed_rl);
        fun(d_wheel_speed_rr);
        fun(ui16_wheel_pluse_counter_lf);
        fun(ui16_wheel_pluse_counter_lr);
        fun(ui16_wheel_pluse_counter_rf);
        fun(ui16_wheel_pluse_counter_rr);
    }

    template<typename F>
    void enumerate(F& fun) const
    {
        fun(f_pos_alt);
        fun(d_time);
        fun(d_pos_lon);
        fun(d_pos_lat);
        fun(f_vel_lateral);
        fun(f_vel_forward);
        fun(f_accel_z);
        fun(f_accel_y);
        fun(f_accel_x);
        fun(f_angle_roll);
        fun(f_angle_pitch);
        fun(f_angle_heading);
        fun(f_angle_rate_z);
        fun(f_angle_rate_y);
        fun(f_angle_rate_x);
        fun(i8_ins_pos_mode);
        fun(f_vel_under);
        fun(i8_time_hour);
        fun(i8_time_minute);
        fun(i8_time_second);
        fun(f_time_h_second);
        fun(i8_time_day);
        fun(i8_time_month);
        fun(i8_time_century);
        fun(i8_time_year);
        fun(f_vel_base);
        fun(st_point_3d);
        fun(u8_gps_num_sats);
        fun(f_angle_rate_raw_z);
        fun(f_angle_rate_raw_x);
        fun(f_angle_rate_raw_y);
        fun(f_accel_raw_x);
        fun(f_accel_raw_y);
        fun(f_accel_raw_z);
        fun(f_pos_e_sigma);
        fun(f_pos_n_sigma);
        fun(f_pos_u_sigma);
        fun(f_vel_sigma);
        fun(f_angle_heading_sigma);
        fun(f_angle_pitch_sigma);
        fun(f_roll_sigma);
        fun(d_wheel_speed_fl);
        fun(d_wheel_speed_fr);
        fun(d_wheel_speed_rl);
        fun(d_wheel_speed_rr);
        fun(ui16_wheel_pluse_counter_lf);
        fun(ui16_wheel_pluse_counter_lr);
        fun(ui16_wheel_pluse_counter_rf);
        fun(ui16_wheel_pluse_counter_rr);
    }

    template<typename F>
    void enumerate_internal(F& fun)
    {
        fun("f_pos_alt", f_pos_alt);
        fun("d_time", d_time);
        fun("d_pos_lon", d_pos_lon);
        fun("d_pos_lat", d_pos_lat);
        fun("f_vel_lateral", f_vel_lateral);
        fun("f_vel_forward", f_vel_forward);
        fun("f_accel_z", f_accel_z);
        fun("f_accel_y", f_accel_y);
        fun("f_accel_x", f_accel_x);
        fun("f_angle_roll", f_angle_roll);
        fun("f_angle_pitch", f_angle_pitch);
        fun("f_angle_heading", f_angle_heading);
        fun("f_angle_rate_z", f_angle_rate_z);
        fun("f_angle_rate_y", f_angle_rate_y);
        fun("f_angle_rate_x", f_angle_rate_x);
        fun("i8_ins_pos_mode", i8_ins_pos_mode);
        fun("f_vel_under", f_vel_under);
        fun("i8_time_hour", i8_time_hour);
        fun("i8_time_minute", i8_time_minute);
        fun("i8_time_second", i8_time_second);
        fun("f_time_h_second", f_time_h_second);
        fun("i8_time_day", i8_time_day);
        fun("i8_time_month", i8_time_month);
        fun("i8_time_century", i8_time_century);
        fun("i8_time_year", i8_time_year);
        fun("f_vel_base", f_vel_base);
        fun("st_point_3d", st_point_3d);
        fun("u8_gps_num_sats", u8_gps_num_sats);
        fun("f_angle_rate_raw_z", f_angle_rate_raw_z);
        fun("f_angle_rate_raw_x", f_angle_rate_raw_x);
        fun("f_angle_rate_raw_y", f_angle_rate_raw_y);
        fun("f_accel_raw_x", f_accel_raw_x);
        fun("f_accel_raw_y", f_accel_raw_y);
        fun("f_accel_raw_z", f_accel_raw_z);
        fun("f_pos_e_sigma", f_pos_e_sigma);
        fun("f_pos_n_sigma", f_pos_n_sigma);
        fun("f_pos_u_sigma", f_pos_u_sigma);
        fun("f_vel_sigma", f_vel_sigma);
        fun("f_angle_heading_sigma", f_angle_heading_sigma);
        fun("f_angle_pitch_sigma", f_angle_pitch_sigma);
        fun("f_roll_sigma", f_roll_sigma);
        fun("d_wheel_speed_fl", d_wheel_speed_fl);
        fun("d_wheel_speed_fr", d_wheel_speed_fr);
        fun("d_wheel_speed_rl", d_wheel_speed_rl);
        fun("d_wheel_speed_rr", d_wheel_speed_rr);
        fun("ui16_wheel_pluse_counter_lf", ui16_wheel_pluse_counter_lf);
        fun("ui16_wheel_pluse_counter_lr", ui16_wheel_pluse_counter_lr);
        fun("ui16_wheel_pluse_counter_rf", ui16_wheel_pluse_counter_rf);
        fun("ui16_wheel_pluse_counter_rr", ui16_wheel_pluse_counter_rr);
    }

    template<typename F>
    void enumerate_internal(F& fun) const
    {
        fun("f_pos_alt", f_pos_alt);
        fun("d_time", d_time);
        fun("d_pos_lon", d_pos_lon);
        fun("d_pos_lat", d_pos_lat);
        fun("f_vel_lateral", f_vel_lateral);
        fun("f_vel_forward", f_vel_forward);
        fun("f_accel_z", f_accel_z);
        fun("f_accel_y", f_accel_y);
        fun("f_accel_x", f_accel_x);
        fun("f_angle_roll", f_angle_roll);
        fun("f_angle_pitch", f_angle_pitch);
        fun("f_angle_heading", f_angle_heading);
        fun("f_angle_rate_z", f_angle_rate_z);
        fun("f_angle_rate_y", f_angle_rate_y);
        fun("f_angle_rate_x", f_angle_rate_x);
        fun("i8_ins_pos_mode", i8_ins_pos_mode);
        fun("f_vel_under", f_vel_under);
        fun("i8_time_hour", i8_time_hour);
        fun("i8_time_minute", i8_time_minute);
        fun("i8_time_second", i8_time_second);
        fun("f_time_h_second", f_time_h_second);
        fun("i8_time_day", i8_time_day);
        fun("i8_time_month", i8_time_month);
        fun("i8_time_century", i8_time_century);
        fun("i8_time_year", i8_time_year);
        fun("f_vel_base", f_vel_base);
        fun("st_point_3d", st_point_3d);
        fun("u8_gps_num_sats", u8_gps_num_sats);
        fun("f_angle_rate_raw_z", f_angle_rate_raw_z);
        fun("f_angle_rate_raw_x", f_angle_rate_raw_x);
        fun("f_angle_rate_raw_y", f_angle_rate_raw_y);
        fun("f_accel_raw_x", f_accel_raw_x);
        fun("f_accel_raw_y", f_accel_raw_y);
        fun("f_accel_raw_z", f_accel_raw_z);
        fun("f_pos_e_sigma", f_pos_e_sigma);
        fun("f_pos_n_sigma", f_pos_n_sigma);
        fun("f_pos_u_sigma", f_pos_u_sigma);
        fun("f_vel_sigma", f_vel_sigma);
        fun("f_angle_heading_sigma", f_angle_heading_sigma);
        fun("f_angle_pitch_sigma", f_angle_pitch_sigma);
        fun("f_roll_sigma", f_roll_sigma);
        fun("d_wheel_speed_fl", d_wheel_speed_fl);
        fun("d_wheel_speed_fr", d_wheel_speed_fr);
        fun("d_wheel_speed_rl", d_wheel_speed_rl);
        fun("d_wheel_speed_rr", d_wheel_speed_rr);
        fun("ui16_wheel_pluse_counter_lf", ui16_wheel_pluse_counter_lf);
        fun("ui16_wheel_pluse_counter_lr", ui16_wheel_pluse_counter_lr);
        fun("ui16_wheel_pluse_counter_rf", ui16_wheel_pluse_counter_rf);
        fun("ui16_wheel_pluse_counter_rr", ui16_wheel_pluse_counter_rr);
    }

    friend bool operator==(const ::tstDriverImuMsg& lhs, const ::tstDriverImuMsg& rhs) noexcept
    {
        return (fabs(static_cast<double>(lhs.f_pos_alt - rhs.f_pos_alt)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.d_time - rhs.d_time)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.d_pos_lon - rhs.d_pos_lon)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.d_pos_lat - rhs.d_pos_lat)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_vel_lateral - rhs.f_vel_lateral)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_vel_forward - rhs.f_vel_forward)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_accel_z - rhs.f_accel_z)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_accel_y - rhs.f_accel_y)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_accel_x - rhs.f_accel_x)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_angle_roll - rhs.f_angle_roll)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_angle_pitch - rhs.f_angle_pitch)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_angle_heading - rhs.f_angle_heading)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_angle_rate_z - rhs.f_angle_rate_z)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_angle_rate_y - rhs.f_angle_rate_y)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_angle_rate_x - rhs.f_angle_rate_x)) < DBL_EPSILON) && (lhs.i8_ins_pos_mode == rhs.i8_ins_pos_mode) && (fabs(static_cast<double>(lhs.f_vel_under - rhs.f_vel_under)) < DBL_EPSILON) && (lhs.i8_time_hour == rhs.i8_time_hour) && (lhs.i8_time_minute == rhs.i8_time_minute) && (lhs.i8_time_second == rhs.i8_time_second) && (fabs(static_cast<double>(lhs.f_time_h_second - rhs.f_time_h_second)) < DBL_EPSILON) && (lhs.i8_time_day == rhs.i8_time_day) && (lhs.i8_time_month == rhs.i8_time_month) && (lhs.i8_time_century == rhs.i8_time_century) && (lhs.i8_time_year == rhs.i8_time_year) && (fabs(static_cast<double>(lhs.f_vel_base - rhs.f_vel_base)) < DBL_EPSILON) && (lhs.st_point_3d == rhs.st_point_3d) && (lhs.u8_gps_num_sats == rhs.u8_gps_num_sats) && (fabs(static_cast<double>(lhs.f_angle_rate_raw_z - rhs.f_angle_rate_raw_z)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_angle_rate_raw_x - rhs.f_angle_rate_raw_x)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_angle_rate_raw_y - rhs.f_angle_rate_raw_y)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_accel_raw_x - rhs.f_accel_raw_x)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_accel_raw_y - rhs.f_accel_raw_y)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_accel_raw_z - rhs.f_accel_raw_z)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_pos_e_sigma - rhs.f_pos_e_sigma)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_pos_n_sigma - rhs.f_pos_n_sigma)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_pos_u_sigma - rhs.f_pos_u_sigma)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_vel_sigma - rhs.f_vel_sigma)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_angle_heading_sigma - rhs.f_angle_heading_sigma)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_angle_pitch_sigma - rhs.f_angle_pitch_sigma)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.f_roll_sigma - rhs.f_roll_sigma)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.d_wheel_speed_fl - rhs.d_wheel_speed_fl)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.d_wheel_speed_fr - rhs.d_wheel_speed_fr)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.d_wheel_speed_rl - rhs.d_wheel_speed_rl)) < DBL_EPSILON) && (fabs(static_cast<double>(lhs.d_wheel_speed_rr - rhs.d_wheel_speed_rr)) < DBL_EPSILON) && (lhs.ui16_wheel_pluse_counter_lf == rhs.ui16_wheel_pluse_counter_lf) && (lhs.ui16_wheel_pluse_counter_lr == rhs.ui16_wheel_pluse_counter_lr) && (lhs.ui16_wheel_pluse_counter_rf == rhs.ui16_wheel_pluse_counter_rf) && (lhs.ui16_wheel_pluse_counter_rr == rhs.ui16_wheel_pluse_counter_rr);
    }
};


#endif // IMPL_TYPE_TSTDRIVERIMUMSG_H
