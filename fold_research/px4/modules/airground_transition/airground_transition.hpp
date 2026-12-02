/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file airground_transition.hpp
 *
 * 空中 → 地面过渡外部模式（EXT2）。
 *
 * 与 ground_drive（EXT1）的区别只有一个，但很关键：
 *   EXT1 进入前要求 `!armed || landed`；
 *   EXT2 **不要求落地**，因此可以在触地前 0.25 s 就先接管 4 个电机通道。
 *
 * 激活后的时间线（AT_PROP_S / AT_OVERLAP_S）：
 *   [0, t_prop)                     桨单独      —— 原样重放锁存的电机指令
 *   [t_prop, t_prop+t_overlap)      桨+轮重叠   —— 仍然原样重放
 *   [t_prop+t_overlap, +inf)        轮单独      —— 差速驱动，直到模式被切走
 *
 * 重要：过渡结束后**不**交回 ground_drive，本模块一直管到地面跟踪结束。
 *       EXT1 保留给手动摇杆。
 */

#pragma once

#include <perf/perf_counter.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>

#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/actuator_servos.h>
#include <uORB/topics/arming_check_reply.h>
#include <uORB/topics/arming_check_request.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/register_ext_component_reply.h>
#include <uORB/topics/register_ext_component_request.h>
#include <uORB/topics/setpoint_config.h>
#include <uORB/topics/setpoint_config_reply.h>
#include <uORB/topics/trajectory_setpoint.h>
#include <uORB/topics/unregister_ext_component.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>

using namespace time_literals;

class AirGroundTransition : public ModuleBase, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	AirGroundTransition();
	~AirGroundTransition() override;

	static Descriptor desc;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	int print_status() override;
	bool init();

private:
	/** 时间线阶段 */
	enum Phase : int {
		PHASE_IDLE = -1,
		PHASE_PROP = 0,      //!< 桨单独
		PHASE_OVERLAP = 1,   //!< 桨+轮重叠
		PHASE_WHEEL = 2,     //!< 轮单独
	};

	void Run() override;

	// ① 注册 / 注销
	void tryRegister();
	void registerExternalMode();
	void handleRegistrationReply();
	void unregisterExternalMode();

	// ② arming check —— 这里就是与 EXT1 的本质区别
	void replyToArmingCheck(uint8_t request_id);

	// ③ 激活 / 退出
	void activateMode();
	void deactivateMode();
	void publishSetpointConfig();
	void checkSetpointConfigReply();

	// ④ 过渡时间线
	void updateLatch();                       //!< 未激活时持续捕获 actuator_motors
	void updateLocalPosition();               //!< 缓存最新 vehicle_local_position
	void updateGroundRef();                   //!< 未解锁时采样地面参考高度
	float heightAboveGround();                //!< 距地高度 (m)，拿不到返回 NAN
	void stepTimeline(hrt_abstime now);
	void publishRaw(hrt_abstime now, const float c[4]);
	void driveWheels(hrt_abstime now);
	void publishMotors(hrt_abstime now, float ctrl_a, float ctrl_b);

	// ⑤ land detector 输入补偿（只在轮阶段发，空中发会误判落地）
	void publishThrustZero(hrt_abstime now);

	static constexpr uint64_t kRequestId{0x6167726F756E6454ULL};  //!< 'agroundT'
	static constexpr char kModeName[]{"AIRGROUND_TRANS"};
	static constexpr uint8_t kMaxMsgPerCycle{8};

	// 注册状态
	bool         _reg_request_sent{false};
	bool         _registered{false};
	int8_t       _arming_check_id{-1};
	int8_t       _mode_id{-1};
	uint32_t     _register_attempts{0};
	hrt_abstime  _reg_request_time{0};

	// 模式状态
	bool         _mode_active{false};
	bool         _sp_confirmed{false};
	hrt_abstime  _last_sp_config_pub{0};
	vehicle_status_s _vehicle_status{};

	// 时间线
	hrt_abstime  _entry_time{0};
	int          _phase{PHASE_IDLE};
	float        _latch[4]{};           //!< 锁存的 4 路电机指令
	bool         _latch_valid{false};

	// 高度触发
	float        _z_ground{0.f};        //!< 地面参考高度（NED z，未解锁时采样）
	bool         _ground_ref_valid{false};
	float        _last_above{0.f};
	bool         _above_valid{false};

	// 速度闭环
	vehicle_local_position_s _lp{};
	bool         _lp_ok{false};
	vehicle_land_detected_s _land{};
	float        _i_v{0.f};             //!< 前向速度误差积分（m/s）
	float        _v_meas_f{0.f};        //!< 滤波后的前向速度测量
	bool         _v_meas_init{false};

	//! 位置差分窗口：100 Hz、32 个样本 ≈ 0.32 s
	//! EKF 的【瞬时】速度噪声很大（实测均速 0.608 时末帧读到 1.244），
	//! 用位置差分会天然平滑，且与标定时用的“位移/时间”是同一个量。
	static constexpr int kWinN{32};
	float        _win_x[kWinN]{};
	float        _win_y[kWinN]{};
	hrt_abstime  _win_t[kWinN]{};
	int          _win_i{0};
	int          _win_cnt{0};
	uint32_t     _jump_count{0};        //!< EKF 位置跳变次数（诊断用）
	float        _v_last_good{0.f};     //!< 上一个有效的窗口速度
	hrt_abstime  _v_good_t{0};
	hrt_abstime  _last_log_time{0};     //!< 诊断日志节流
	hrt_abstime  _last_wheel_time{0};
	float        _last_v_sp{0.f};
	float        _last_v_meas{0.f};
	uint8_t      _last_spd_src{0};
	float        _arm_deg{0.f};          //!< 当前摆臂角（由 actuator_servos[0] 解出）
	bool         _arm_valid{false};

	// 调试
	float        _last_v_cmd{0.f};
	float        _last_w_cmd{0.f};
	float        _last_ctrl_a{0.f};
	float        _last_ctrl_b{0.f};
	uint64_t     _thrust_sp_count{0};

	perf_counter_t _cycle_perf{nullptr};

	// Subscriptions
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uORB::Subscription _reg_reply_sub{ORB_ID(register_ext_component_reply)};
	uORB::Subscription _arming_check_req_sub{ORB_ID(arming_check_request)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _manual_control_sub{ORB_ID(manual_control_setpoint)};
	uORB::Subscription _sp_reply_sub{ORB_ID(setpoint_config_reply)};
	uORB::Subscription _actuator_motors_sub{ORB_ID(actuator_motors)};
	uORB::Subscription _actuator_servos_sub{ORB_ID(actuator_servos)};
	uORB::Subscription _local_pos_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _traj_sp_sub{ORB_ID(trajectory_setpoint)};

	// Publications
	uORB::Publication<register_ext_component_request_s> _reg_req_pub{ORB_ID(register_ext_component_request)};
	uORB::Publication<unregister_ext_component_s>       _unreg_pub{ORB_ID(unregister_ext_component)};
	uORB::Publication<arming_check_reply_s>             _arming_check_reply_pub{ORB_ID(arming_check_reply)};
	uORB::Publication<setpoint_config_s>                _setpoint_config_pub{ORB_ID(setpoint_config)};
	uORB::Publication<actuator_motors_s>                _actuator_motors_pub{ORB_ID(actuator_motors)};
	uORB::Publication<vehicle_thrust_setpoint_s>        _vehicle_thrust_sp_pub{ORB_ID(vehicle_thrust_setpoint)};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::AT_USE_Z>)         _param_use_z,
		(ParamFloat<px4::params::AT_CUT_H>)       _param_cut_h,
		(ParamFloat<px4::params::AT_WHEEL_H>)     _param_wheel_h,
		(ParamFloat<px4::params::AT_PROP_S>)      _param_prop_s,
		(ParamFloat<px4::params::AT_OVERLAP_S>)   _param_overlap_s,
		(ParamInt<px4::params::AT_LATCH_EN>)      _param_latch_en,
		(ParamFloat<px4::params::AT_HOVER_CTRL>)  _param_hover_ctrl,
		(ParamFloat<px4::params::AT_DESC_CTRL>)   _param_desc_ctrl,
		(ParamFloat<px4::params::AT_MAX_SPEED>)   _param_max_speed,
		(ParamInt<px4::params::AT_SPD_SRC>)       _param_spd_src,
		(ParamFloat<px4::params::AT_SPD_P>)       _param_spd_p,
		(ParamFloat<px4::params::AT_SPD_I>)       _param_spd_i,
		(ParamFloat<px4::params::AT_SPD_IMAX>)    _param_spd_imax,
		(ParamFloat<px4::params::AT_SPD_TAU>)     _param_spd_tau,
		(ParamInt<px4::params::AT_SPD_FB>)        _param_spd_fb,
		(ParamFloat<px4::params::AT_LOG_HZ>)      _param_log_hz,
		(ParamFloat<px4::params::AT_ARM_MIN_DEG>) _param_arm_min_deg,
		(ParamFloat<px4::params::AT_ARM_MAX_DEG>) _param_arm_max_deg,
		(ParamFloat<px4::params::AT_WHEEL_TRACK>) _param_wheel_track,
		(ParamFloat<px4::params::AT_YAW_GAIN>)    _param_yaw_gain,
		(ParamFloat<px4::params::AT_MAX_OMEGA>)   _param_motor_max,
		(ParamFloat<px4::params::AT_GEAR_RATIO>)  _param_gear_ratio,
		(ParamFloat<px4::params::AT_WHEEL_R>)     _param_wheel_r,
		(ParamFloat<px4::params::AT_STICK_DZ>)    _param_stick_dz,
		(ParamFloat<px4::params::AT_TURN_SLOW>)   _param_turn_slow,
		(ParamInt<px4::params::CA_R_REV>)         _param_r_rev
	)
};
