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

#include "airground_transition.hpp"

#include <math.h>
#include <string.h>

#include <mathlib/mathlib.h>
#include <px4_platform_common/px4_config.h>

ModuleBase::Descriptor AirGroundTransition::desc{task_spawn, custom_command, print_usage};

namespace
{
float applyStickDeadzone(float v, float dz)
{
	if (dz <= 0.f) {
		return math::constrain(v, -1.f, 1.f);
	}

	const float a = fabsf(v);

	if (a <= dz) {
		return 0.f;
	}

	const float s = (v > 0.f) ? 1.f : -1.f;
	return math::constrain(s * (a - dz) / (1.f - dz), -1.f, 1.f);
}
} // namespace

AirGroundTransition::AirGroundTransition() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers),
	_cycle_perf(perf_alloc(PC_ELAPSED, MODULE_NAME ": cycle"))
{
	updateParams();
}

AirGroundTransition::~AirGroundTransition()
{
	perf_free(_cycle_perf);
}

bool AirGroundTransition::init()
{
	// 100 Hz：重叠阶段只有 0.1 s，10 ms 分辨率足够，也给 arming check 留出余量。
	ScheduleOnInterval(10_ms);
	return true;
}

void AirGroundTransition::Run()
{
	if (should_exit()) {
		if (_reg_request_sent) {
			unregisterExternalMode();
		}

		exit_and_cleanup(desc);
		return;
	}

	perf_begin(_cycle_perf);

	if (_parameter_update_sub.updated()) {
		updateParams();
	}

	// ① 本地位置缓存 + 地面参考（未解锁且在地面时持续刷新，起飞后冻结）
	updateLocalPosition();
	updateGroundRef();

	// ② 注册
	if (!_registered) {
		tryRegister();
		handleRegistrationReply();
	}

	// ② arming check —— 必须在每周期最前面回复（50 ms 超时）
	if (_arming_check_id >= 0) {
		arming_check_request_s req;

		for (int i = 0; i < kMaxMsgPerCycle; i++) {
			if (!_arming_check_req_sub.update(&req)) {
				break;
			}

			replyToArmingCheck(req.request_id);
		}
	}

	// ③ 未激活时持续捕获控制分配器的输出，作为锁存值
	if (!_mode_active) {
		updateLatch();
	}

	// ④ 激活 / 退出
	vehicle_status_s vs;

	if (_vehicle_status_sub.update(&vs)) {
		_vehicle_status = vs;

		const bool active = _registered && (_mode_id >= 0) && (vs.nav_state == (uint8_t)_mode_id);

		if (active && !_mode_active) {
			activateMode();

		} else if (!active && _mode_active) {
			deactivateMode();
		}
	}

	// ⑤ 激活期间：维持 setpoint_config + 跑时间线
	if (_mode_active) {
		const hrt_abstime now = hrt_absolute_time();

		if ((_last_sp_config_pub == 0) || (hrt_elapsed_time(&_last_sp_config_pub) > 200_ms)) {
			publishSetpointConfig();
		}

		checkSetpointConfigReply();
		stepTimeline(now);

		// land detector 补偿：只在轮阶段发。空中发 0 推力会让它误判「已落地」，
		// 进而触发 "Takeoff detected" / 自动上锁。
		if (_sp_confirmed && (_phase >= PHASE_OVERLAP)) {
			publishThrustZero(now);
		}
	}

	perf_end(_cycle_perf);
}

// ──────────────────────────────────────────────────────────── ① 注册

void AirGroundTransition::tryRegister()
{
	if (_reg_request_sent && (hrt_elapsed_time(&_reg_request_time) < 1_s)) {
		return;
	}

	registerExternalMode();
}

void AirGroundTransition::registerExternalMode()
{
	register_ext_component_request_s req{};
	req.timestamp = hrt_absolute_time();
	strncpy(req.name, kModeName, sizeof(req.name) - 1);
	req.request_id = kRequestId;
	req.px4_ros2_api_version = register_ext_component_request_s::LATEST_PX4_ROS2_API_VERSION;
	req.register_arming_check = true;   // register_mode 依赖它
	req.register_mode = true;
	req.register_mode_executor = false;
	req.enable_replace_internal_mode = false;
	req.activate_mode_immediately = false;
	req.not_user_selectable = false;
	// ★ 必须为 true：地面段的速度目标要从 trajectory_setpoint 取，
	//   而 mavlink_receiver 只在 vehicle_status.accepts_offboard_setpoints
	//   为真时才把 SET_POSITION_TARGET_LOCAL_NED 转成 trajectory_setpoint；
	//   这个位对【外部模式】完全由本字段决定
	//   （ModeManagement::currentModeAcceptsOffboardSetpoints）。
	//   实测设为 false 时，ext1 里 trajectory_setpoint 永远收不到数据，
	//   driveWheels() 只能落回摇杆 → 没有摇杆就输出 0，车根本不动。
	req.request_offboard_setpoints = true;

	_reg_req_pub.publish(req);

	_reg_request_sent = true;
	_reg_request_time = req.timestamp;
	_register_attempts++;

	if (_register_attempts == 1) {
		PX4_INFO("airground_transition: registration request sent (%s)", kModeName);

	} else if ((_register_attempts % 10) == 0) {
		PX4_WARN("airground_transition: still not registered (%u attempts)", (unsigned)_register_attempts);
	}
}

void AirGroundTransition::handleRegistrationReply()
{
	register_ext_component_reply_s rep;

	for (int i = 0; i < kMaxMsgPerCycle; i++) {
		if (!_reg_reply_sub.update(&rep)) {
			break;
		}

		if (rep.request_id != kRequestId) {
			continue;
		}

		if (!rep.success) {
			PX4_ERR("airground_transition: registration FAILED");
			return;
		}

		_arming_check_id = rep.arming_check_id;
		_mode_id = rep.mode_id;
		_registered = true;

		PX4_INFO("airground_transition: registered — mode_id=%d arming_check_id=%d",
			 (int)_mode_id, (int)_arming_check_id);
		PX4_INFO("airground_transition: enter with `commander mode ext%d`",
			 (int)_mode_id - (int)vehicle_status_s::NAVIGATION_STATE_EXTERNAL1 + 1);
		return;
	}
}

void AirGroundTransition::unregisterExternalMode()
{
	unregister_ext_component_s req{};
	req.timestamp = hrt_absolute_time();
	strncpy(req.name, kModeName, sizeof(req.name) - 1);
	req.arming_check_id = _arming_check_id;
	req.mode_id = _mode_id;
	req.mode_executor_id = -1;

	_unreg_pub.publish(req);

	PX4_INFO("airground_transition: unregistered");
}

// ────────────────────────────────────────────── ② arming check 门控

void AirGroundTransition::replyToArmingCheck(uint8_t request_id)
{
	arming_check_reply_s rep{};
	rep.timestamp = hrt_absolute_time();
	rep.request_id = request_id;
	rep.registration_id = (uint8_t)_arming_check_id;
	rep.health_component_index = arming_check_reply_s::HEALTH_COMPONENT_INDEX_NONE;
	rep.num_events = 0;

	// ★ 与 ground_drive 的唯一本质区别：
	//   EXT1 = mode_ok && (!armed || landed)
	//   EXT2 = true
	// 过渡模式就是要在【空中、已解锁】时被切进来，所以这里不设 landed 条件。
	// 真正的安全由调用方（桥接节点 / 状态机）保证：只在 -0.25 s 窗口内切进来。
	rep.can_arm_and_run = true;

	rep.mode_req_angular_velocity        = false;
	rep.mode_req_attitude                = false;
	rep.mode_req_local_alt               = false;
	rep.mode_req_local_position          = false;
	rep.mode_req_local_position_relaxed  = false;
	rep.mode_req_global_position         = false;
	rep.mode_req_global_position_relaxed = false;
	rep.mode_req_mission                 = false;
	rep.mode_req_home_position           = false;
	rep.mode_req_prevent_arming          = false;
	rep.mode_req_manual_control          = false;   // 过渡模式不强制要求 RC：phase0/1 用锁存指令，phase2 无摇杆则输出 0

	_arming_check_reply_pub.publish(rep);
}

// ──────────────────────────────────────────────────────── ③ 激活 / 退出

void AirGroundTransition::activateMode()
{
	_mode_active = true;
	_sp_confirmed = false;
	_last_sp_config_pub = 0;
	_entry_time = hrt_absolute_time();
	_phase = PHASE_IDLE;

	if (!_param_latch_en.get() || !_latch_valid) {
		for (int i = 0; i < 4; i++) {
			_latch[i] = _param_hover_ctrl.get();
		}
	}

	publishSetpointConfig();

	PX4_INFO("airground_transition: mode ACTIVE — latch=[%.4f %.4f %.4f %.4f] (valid=%d)",
		 (double)_latch[0], (double)_latch[1], (double)_latch[2], (double)_latch[3],
		 (int)_latch_valid);
}

void AirGroundTransition::deactivateMode()
{
	_mode_active = false;
	_sp_confirmed = false;
	_phase = PHASE_IDLE;
	PX4_INFO("airground_transition: mode INACTIVE — control_allocator 重新接管");
}

void AirGroundTransition::publishSetpointConfig()
{
	setpoint_config_s sc{};
	sc.timestamp = hrt_absolute_time();
	sc.source_id = (uint8_t)_mode_id;
	sc.type = setpoint_config_s::TYPE_DIRECT_ACTUATORS;
	sc.should_apply = true;
	sc.timeout_ms = 0;   // 失联由 arming check 的 unresponsive 路径兜底

	_setpoint_config_pub.publish(sc);

	_last_sp_config_pub = sc.timestamp;
}

void AirGroundTransition::checkSetpointConfigReply()
{
	setpoint_config_reply_s rep;

	for (int i = 0; i < kMaxMsgPerCycle; i++) {
		if (!_sp_reply_sub.update(&rep)) {
			break;
		}

		if (rep.source_id != (uint8_t)_mode_id) {
			continue;
		}

		const bool ok = (rep.result == setpoint_config_reply_s::RESULT_SUCCESS);

		if (!ok) {
			if (_sp_confirmed) {
				PX4_ERR("airground_transition: setpoint_config 已失效 (result=%u) → 停止驱动",
					(unsigned)rep.result);

			} else {
				PX4_ERR("airground_transition: setpoint_config REJECTED (result=%u)", (unsigned)rep.result);
			}

		} else if (!_sp_confirmed) {
			PX4_INFO("airground_transition: setpoint_config accepted → control_allocator 应已停发");
		}

		_sp_confirmed = ok;
	}
}

// ──────────────────────────────────────────────────────── ④ 过渡时间线

void AirGroundTransition::updateLatch()
{
	actuator_motors_s am;

	for (int i = 0; i < kMaxMsgPerCycle; i++) {
		if (!_actuator_motors_sub.update(&am)) {
			break;
		}

		for (int c = 0; c < 4; c++) {
			_latch[c] = PX4_ISFINITE(am.control[c]) ? am.control[c] : _param_hover_ctrl.get();
		}

		_latch_valid = true;
	}
}

void AirGroundTransition::updateLocalPosition()
{
	vehicle_local_position_s lp;

	if (_local_pos_sub.copy(&lp)) {
		_lp = lp;
		_lp_ok = true;
	}

	vehicle_land_detected_s land;

	if (_land_detected_sub.copy(&land)) {
		_land = land;
	}

	// 摆臂角：servo1（下标 0）的归一化值 [-1,1] 线性映射到 [MINA1, MAXA1]
	actuator_servos_s sv;

	if (_actuator_servos_sub.copy(&sv) && PX4_ISFINITE(sv.control[0])) {
		const float lo = _param_arm_min_deg.get();
		const float hi = _param_arm_max_deg.get();
		_arm_deg = lo + (hi - lo) * math::constrain(sv.control[0], -1.f, 1.f) * 0.5f
			   + (hi - lo) * 0.5f;
		_arm_valid = true;
	}
}

void AirGroundTransition::updateGroundRef()
{
	// 在地面就刷新参考：未解锁 **或** land_detected 判定已落地。
	//
	// ⚠️ 不能只看 !armed：摆臂从 0° 放到 34° 工作角本身就会把机身抬高 ~88 mm，
	//    而摆臂指令是解锁后才生效的。只按“未解锁采样”的话，地面段会算出
	//    above = 0.088 m > AT_CUT_H，模块一直卡在 PHASE_PROP 不驱轮。
	const bool on_ground = (_vehicle_status.arming_state != vehicle_status_s::ARMING_STATE_ARMED)
			       || _land.landed;

	if (!on_ground) {
		return;
	}

	if (!_lp_ok || !_lp.z_valid) {
		return;
	}

	_z_ground = _lp.z;
	_ground_ref_valid = true;
}

float AirGroundTransition::heightAboveGround()
{
	if (!_lp_ok || !_lp.z_valid) {
		return NAN;
	}

	// 优先用起飞前采样的地面参考。NED 里 z 向下为正，所以是「参考 - 当前」
	if (_ground_ref_valid) {
		return _z_ground - _lp.z;
	}

	// 热重启等拿不到参考时，退回 EKF 的地形相对高度
	if (_lp.dist_bottom_valid && PX4_ISFINITE(_lp.dist_bottom)) {
		return _lp.dist_bottom;
	}

	return NAN;
}

void AirGroundTransition::stepTimeline(hrt_abstime now)
{
	const float t = hrt_elapsed_time(&_entry_time) * 1e-6f;
	const float t_prop = math::max(_param_prop_s.get(), 0.f);
	const float t_overlap = math::max(_param_overlap_s.get(), 0.f);

	const float above = heightAboveGround();
	const bool have_height = PX4_ISFINITE(above);

	if (have_height) {
		_last_above = above;
		_above_valid = true;
	}

	int phase;

	if (_param_use_z.get() && have_height) {
		// ★ 高度触发：与下降率无关。下降快 3 倍也只会在同一高度切换，
		//   不会再出现「先接地、后断桨」的时序倒挂。
		const float h_cut = math::max(_param_cut_h.get(), 0.f);
		const float h_wheel = math::max(_param_wheel_h.get(), 0.f);

		phase = PHASE_PROP;

		if (above <= h_cut) {
			phase = PHASE_OVERLAP;
		}

		if (above <= h_wheel) {
			phase = PHASE_WHEEL;
		}

	} else {
		// 时间兜底：拿不到高度时退回原逻辑
		if (t < t_prop) {
			phase = PHASE_PROP;

		} else if (t < t_prop + t_overlap) {
			phase = PHASE_OVERLAP;

		} else {
			phase = PHASE_WHEEL;
		}
	}

	// 阶段单调不回退：接地后高度抖动反弹，不能把桨重新打开
	phase = math::max(phase, _phase);

	if (phase != _phase) {
		PX4_INFO("airground_transition: phase %d -> %d at t=%.3f s  above=%.3f m",
			 _phase, phase, (double)t, (double)above);
		_phase = phase;
	}

	if (_phase == PHASE_PROP) {
		// 桨阶段：恒定推力。
		//   AT_DESC_CTRL > 0 → 用 AT_HOVER_CTRL × AT_DESC_CTRL（<1 即主动下降），
		//     模块自己把高度压到 AT_CUT_H，不需要调用方再发下降指令。
		//   AT_DESC_CTRL = 0 → 原样重放锁存指令，推力被冻结，不受 PX4 外环扰动。
		const float desc_f = _param_desc_ctrl.get();

		if (desc_f > 0.f) {
			const float c = math::constrain(_param_hover_ctrl.get() * desc_f, 0.f, 1.f);
			const float cmd[4] = {c, c, c, c};
			publishRaw(now, cmd);

		} else {
			publishRaw(now, _latch);
		}

	} else {
		// 重叠 / 轮阶段：直接给目标轮速。断桨的同时轮子就在空中预转，
		// 接地瞬间已经处在正确的转速上，所以不需要再加速 → 不掉速。
		driveWheels(now);
	}
}

void AirGroundTransition::publishRaw(hrt_abstime now, const float c[4])
{
	actuator_motors_s am{};
	am.timestamp = now;
	am.timestamp_sample = now;
	am.reversible_flags = (uint16_t)_param_r_rev.get();

	am.control[0] = c[0];
	am.control[1] = c[1];
	am.control[2] = c[2];
	am.control[3] = c[3];

	for (int i = 4; i < actuator_motors_s::NUM_CONTROLS; i++) {
		am.control[i] = NAN;
	}

	_actuator_motors_pub.publish(am);
}

void AirGroundTransition::driveWheels(hrt_abstime now)
{
	// ── ① 目标层：先看外部速度指令（trajectory_setpoint），再退回摇杆 ──
	float v_sp = 0.f;
	float w_sp = 0.f;
	bool have_target = false;

	const int src = _param_spd_src.get();     // 0=仅摇杆 1=自动 2=仅外部
	_last_spd_src = 0;

	if (src != 0) {
		trajectory_setpoint_s tsp;

		if (_traj_sp_sub.copy(&tsp)
		    && (hrt_elapsed_time(&tsp.timestamp) < 500_ms)
		    && PX4_ISFINITE(tsp.velocity[0]) && PX4_ISFINITE(tsp.velocity[1])) {

			// trajectory_setpoint 的速度在 NED 水平面内，投影到当前航向 → 前向速度
			const float hdg = _lp_ok ? _lp.heading : 0.f;
			v_sp = tsp.velocity[0] * cosf(hdg) + tsp.velocity[1] * sin(hdg);
			w_sp = PX4_ISFINITE(tsp.yawspeed) ? tsp.yawspeed : 0.f;
			have_target = true;
			_last_spd_src = 1;
		}
	}

	if (!have_target && (src != 2)) {
		manual_control_setpoint_s mcs;

		if (_manual_control_sub.copy(&mcs) && mcs.valid) {
			// 与 ground_drive 完全一致的摇杆映射：
			//   前进 = throttle + pitch（饱和求和），转向 = roll
			const float dz  = _param_stick_dz.get();
			const float thr = applyStickDeadzone(mcs.throttle, dz);
			const float pit = applyStickDeadzone(mcs.pitch, dz);
			const float rol = applyStickDeadzone(mcs.roll, dz);

			const float fwd = math::constrain(pit + thr, -1.f, 1.f);
			w_sp = _param_yaw_gain.get() * rol;
			v_sp = _param_max_speed.get() * fwd * (1.f - _param_turn_slow.get() * fabsf(rol));
			have_target = true;
			_last_spd_src = 2;
		}
	}

	if (!have_target) {
		_i_v = 0.f;
		_last_v_sp = 0.f;
		_last_v_meas = 0.f;
		_last_v_cmd = 0.f;
		_last_w_cmd = 0.f;
		_last_ctrl_a = 0.f;
		_last_ctrl_b = 0.f;
		publishMotors(now, 0.f, 0.f);
		return;
	}

	// AT_MAX_SPEED 在这里是【真正的限幅】，不再是“满杆对应多少”的标定常数
	const float vmax = _param_max_speed.get();
	v_sp = math::constrain(v_sp, -vmax, vmax);

	// ── ② 速度闭环：PI 修正前向速度 ──
	float v_meas = 0.f;
	float v_used = v_sp;
	float i_prev = _i_v;        // 供饱和时回滚（条件积分）

	const float kp = _param_spd_p.get();
	const float ki = _param_spd_i.get();

	if (_lp_ok && _lp.v_xy_valid && ((kp > 0.f) || (ki > 0.f))) {
		float v_raw = _lp.vx * cosf(_lp.heading) + _lp.vy * sinf(_lp.heading);

		// ★ 位置差分窗口（AT_SPD_FB=1，默认）
		//   EKF 瞬时速度噪声很大，位置差分天然平滑，且和标定用的
		//   “位移/时间”一致。窗口 = kWinN × 10 ms ≈ 0.32 s。
		if (_param_spd_fb.get() != 0 && _lp.xy_valid) {
			const int prev = (_win_i - 1 + kWinN) % kWinN;

			// ★ EKF 位置跳变检测
			//   实测抓到一次 0.2 s 内 x 跳 -2.47 m、y 跳 -1.88 m（EKF reset/定位毛刺）。
			//   跳变会把窗口速度算成 ~8 m/s，直接把控制器打饱和。
			//   检测到就重建整个窗口，并本拍沿用上一拍的滤波值。
			constexpr float kJumpM{0.05f};   // 100 Hz 下 0.05 m/拍 = 5 m/s

			if ((_win_cnt > 0)
			    && ((fabsf(_lp.x - _win_x[prev]) > kJumpM)
				|| (fabsf(_lp.y - _win_y[prev]) > kJumpM))) {
				for (int i = 0; i < kWinN; i++) {
					_win_x[i] = _lp.x;
					_win_y[i] = _lp.y;
					_win_t[i] = now;
				}

				_win_cnt = 0;
				_jump_count++;
			}

			_win_x[_win_i] = _lp.x;
			_win_y[_win_i] = _lp.y;
			_win_t[_win_i] = now;

			const int old = (_win_i + 1) % kWinN;
			_win_i = (_win_i + 1) % kWinN;

			if (_win_cnt < kWinN) {
				_win_cnt++;
			}

			if (_win_cnt >= kWinN) {
				const float wdt = hrt_elapsed_time(&_win_t[old]) * 1e-6f;

				if (wdt > 0.05f) {
					const float dx = _lp.x - _win_x[old];
					const float dy = _lp.y - _win_y[old];
					const float v_win = (dx * cosf(_lp.heading) + dy * sinf(_lp.heading)) / wdt;

					// 窗口有效 → 更新“最近一个好值”
					v_raw = v_win;
					_v_last_good = v_win;
					_v_good_t = now;
				}

			} else if ((_v_good_t != 0) && (hrt_elapsed_time(&_v_good_t) < 2_s)) {
				// 刚跳过或刚开始跑，窗口还没填满：
				// ★ 必须【保持上一个有效值】，不能回退到 EKF 瞬时速度 ——
				//   跳变时 EKF 自己的速度也会归零，拿 0 当反馈会让 PI 以为车停了，
				//   ctrl 瞬间饱和到 1.0（实测曲线就是这样振荡的）。
				v_raw = _v_last_good;
			}
		}

		// 限幅：无论如何不让反馈超过运动学顶速的2倍（跳变残留也会被拦下）
		const float v_lim = _param_max_speed.get() * 2.f + 0.5f;
		v_raw = math::constrain(v_raw, -v_lim, v_lim);

		float dt = 0.01f;

		if (_last_wheel_time != 0) {
			dt = math::constrain(hrt_elapsed_time(&_last_wheel_time) * 1e-6f, 0.001f, 0.05f);
		}

		// ★ 一阶低通：EKF 的【瞬时】速度噪声很大（实测均速 0.608 时末帧读到 1.244），
		//   不过滤就直接进 PI，控制器是在追噪声，表现就是多级台阶忽高忽低。
		const float tau = _param_spd_tau.get();

		if (!_v_meas_init) {
			_v_meas_f = v_raw;
			_v_meas_init = true;

		} else if (tau > 0.f) {
			const float a = math::constrain(dt / (tau + dt), 0.f, 1.f);
			_v_meas_f += a * (v_raw - _v_meas_f);

		} else {
			_v_meas_f = v_raw;
		}

		v_meas = _v_meas_f;

		const float err = math::constrain(v_sp - v_meas, -1.5f, 1.5f);

		_i_v = math::constrain(i_prev + ki * err * dt,
				       -_param_spd_imax.get(), _param_spd_imax.get());
		v_used = v_sp + kp * err + _i_v;

	} else {
		_i_v = 0.f;
		i_prev = 0.f;
		_v_meas_init = false;
	}

	_last_wheel_time = now;

	// ── ③ 运动学分配（左右差速），饱和时整体等比缩放保转向 ──
	//
	// 注意：轮子装在摆臂上、关节轴是斜的，但滚动速度仍是 v = ω·R，
	// 没有 sin(θ) 因子。推导：摆臂 θ 时轮轴 n = (0,sinθ,cosθ)，
	// 倾斜轮的接地点在【轮缘最低点】 r = R·(0,cosθ,-sinθ)，
	//   v = ω n × r → v_x = -ωR(sin²θ+cos²θ) = -ωR
	// （若错用“接地点在正下方” r=(0,0,-R) 就会多出一个 sinθ，偏小 1.79 倍）
	// 实测也确认：34°/40°/46°/52° 四个角度的顶速基本一致（~1.2 m/s @ cmd 1.2）。
	const float half_track = 0.5f * _param_wheel_track.get();
	float ctrl_a = 0.f;
	float ctrl_b = 0.f;

	const float gear = _param_gear_ratio.get();
	const float radius = _param_wheel_r.get();
	const float max_omega = _param_motor_max.get();

	bool saturated = false;

	if ((radius > 0.f) && (max_omega > 0.f)) {
		const float k = gear / (radius * max_omega);
		ctrl_a = (v_used - w_sp * half_track) * k;
		ctrl_b = (v_used + w_sp * half_track) * k;

		const float peak = fmaxf(fabsf(ctrl_a), fabsf(ctrl_b));

		if (peak > 1.f) {
			ctrl_a /= peak;
			ctrl_b /= peak;
			saturated = true;
		}
	}

	// 饱和时回滚积分（条件积分反算）：轮子打滑/被卡住时最容易积分风up
	if (saturated) {
		_i_v = i_prev;
	}

	_last_v_sp = v_sp;
	_last_v_meas = v_meas;
	_last_v_cmd = v_used;
	_last_w_cmd = w_sp;
	_last_ctrl_a = ctrl_a;
	_last_ctrl_b = ctrl_b;

	// ── 诊断日志（AT_LOG_HZ > 0 时按该频率打一行，从 SITL stdout 抓时序）──
	//    grep 'ATDBG' <sitl.log> 即可拿到 v_sp / v_meas / 积分 / 输出 / 跳变计数。
	const float log_hz = _param_log_hz.get();

	if (log_hz > 0.f) {
		const uint32_t period_ms = (uint32_t)math::constrain(1000.f / log_hz, 1.f, 10000.f);

		if ((_last_log_time == 0) || (hrt_elapsed_time(&_last_log_time) >= period_ms * 1000ULL)) {
			_last_log_time = now;
			PX4_INFO("ATDBG t=%.3f v_sp=%+.3f v_meas=%+.3f i=%+.3f ctrl=%+.3f jumps=%u arm=%.1f",
				 (double)now * 1e-6, (double)v_sp, (double)v_meas, (double)_i_v,
				 (double)ctrl_a, (unsigned)_jump_count, (double)_arm_deg);
		}
	}

	publishMotors(now, ctrl_a, ctrl_b);
}

void AirGroundTransition::publishMotors(hrt_abstime now, float ctrl_a, float ctrl_b)
{
	actuator_motors_s am{};
	am.timestamp = now;
	am.timestamp_sample = now;
	am.reversible_flags = (uint16_t)_param_r_rev.get();

	am.control[0] = ctrl_a;   // joint3（桨）/ joint7（轮）
	am.control[1] = ctrl_b;   // joint4（桨）/ joint8（轮）
	am.control[2] = ctrl_a;   // joint5（桨）/ joint9（轮）
	am.control[3] = ctrl_b;   // joint6（桨）/ joint10（轮）

	for (int i = 4; i < actuator_motors_s::NUM_CONTROLS; i++) {
		am.control[i] = NAN;
	}

	_actuator_motors_pub.publish(am);
}

// ───────────────────────────────────── ⑤ land detector 输入补偿

void AirGroundTransition::publishThrustZero(hrt_abstime now)
{
	vehicle_thrust_setpoint_s sp{};
	sp.timestamp = now;
	sp.timestamp_sample = now;

	// 必须写 0，不能写 NAN：NAN 会被解释成「停止该轴所有电机」
	sp.xyz[0] = 0.f;
	sp.xyz[1] = 0.f;
	sp.xyz[2] = 0.f;

	_vehicle_thrust_sp_pub.publish(sp);
	_thrust_sp_count++;
}

// ────────────────────────────────────────────────────────── 模块样板

int AirGroundTransition::print_status()
{
	PX4_INFO("registered      : %s", _registered ? "yes" : "no");

	if (_registered) {
		PX4_INFO("mode_id         : %d  (`commander mode ext%d`)",
			 (int)_mode_id, (int)_mode_id - (int)vehicle_status_s::NAVIGATION_STATE_EXTERNAL1 + 1);
		PX4_INFO("arming_check_id : %d", (int)_arming_check_id);
	}

	PX4_INFO("active          : %s  sp_confirmed=%s",
		 _mode_active ? "yes" : "no", _sp_confirmed ? "yes" : "no");

	if (_mode_active) {
		const float t = hrt_elapsed_time(&_entry_time) * 1e-6f;
		PX4_INFO("phase           : %d  t=%.3f s  (prop %.2f / overlap %.2f)",
			 _phase, (double)t, (double)_param_prop_s.get(), (double)_param_overlap_s.get());
	PX4_INFO("above ground    : %.3f m  valid=%d  z_ground=%+.3f  landed=%d  (mode=%s, cut %.3f / wheel %.3f)",
		 (double)_last_above, (int)_above_valid, (double)_z_ground, (int)_land.landed,
			 _param_use_z.get() ? "height" : "time",
			 (double)_param_cut_h.get(), (double)_param_wheel_h.get());
		PX4_INFO("latch           : [%.4f %.4f %.4f %.4f] valid=%d",
			 (double)_latch[0], (double)_latch[1], (double)_latch[2], (double)_latch[3],
			 (int)_latch_valid);
	}

	PX4_INFO("cmd             : v=%+.3f m/s  w=%+.3f rad/s  ctrl=[%+.3f %+.3f]",
		 (double)_last_v_cmd, (double)_last_w_cmd, (double)_last_ctrl_a, (double)_last_ctrl_b);
	PX4_INFO("speed loop      : src=%s  v_sp=%+.3f  v_meas=%+.3f  i=%+.3f  jumps=%u  (P=%.2f I=%.2f imax=%.2f fb=%d)",
		 _last_spd_src == 1 ? "ext" : (_last_spd_src == 2 ? "stick" : "none"),
		 (double)_last_v_sp, (double)_last_v_meas, (double)_i_v, (unsigned)_jump_count,
		 (double)_param_spd_p.get(), (double)_param_spd_i.get(), (double)_param_spd_imax.get(),
		 (int)_param_spd_fb.get());
	PX4_INFO("arm angle       : %.1f° valid=%d  （仅供参考：滚动速度与摆臂角无关）",
		 (double)_arm_deg, (int)_arm_valid);
	PX4_INFO("speed ceiling   : %.2f m/s = wheel_max_omega/gear·R = %.0f/%.0f·%.3f",
		 (double)(_param_motor_max.get() * _param_wheel_r.get() / _param_gear_ratio.get()),
		 (double)_param_motor_max.get(), (double)_param_gear_ratio.get(), (double)_param_wheel_r.get());
	PX4_INFO("thrust sp       : %llu 条已发（land detector 输入补偿）",
		 (unsigned long long)_thrust_sp_count);
	perf_print_counter(_cycle_perf);

	return 0;
}

int AirGroundTransition::task_spawn(int argc, char *argv[])
{
	AirGroundTransition *instance = new AirGroundTransition();

	if (instance) {
		desc.object.store(instance);
		desc.task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	desc.object.store(nullptr);
	desc.task_id = -1;

	return PX4_ERROR;
}

int AirGroundTransition::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int AirGroundTransition::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Airborne-to-ground transition external mode (EXT2).

Registers the external mode AIRGROUND_TRANS. While active it publishes
setpoint_config{TYPE_DIRECT_ACTUATORS}, which makes the control allocator
relinquish actuator_motors, so this module becomes the only writer.

Timeline after activation (AT_USE_Z=1, default) is driven by the height above
 ground, so it does not depend on the descent rate:
  above > AT_CUT_H              prop only  replay the latched motor command
  AT_WHEEL_H < above <= AT_CUT_H  pre-spin  wheels driven in the air
  above <= AT_WHEEL_H           wheel only differential drive from the sticks

With AT_USE_Z=0 the legacy time-based timeline is used instead:
  AT_PROP_S                prop only      replay the latched motor command
  AT_PROP_S+AT_OVERLAP_S   prop+wheel     replay the latched motor command
  afterwards                wheel only     differential drive from the sticks

Ground phase:
  the forward speed target comes from trajectory_setpoint.velocity (projected on
  the current heading) when it is fresh, otherwise from the sticks. A PI on the
  measured forward velocity (vehicle_local_position vx/vy) corrects it, and
  AT_MAX_SPEED becomes a real limit instead of a calibration constant.
  AT_SPD_SRC: 0 = sticks only, 1 = external if fresh else sticks, 2 = external only.

The phase never goes backwards, so a height bounce after touchdown cannot
re-enable the props.

Unlike ground_drive this mode can be entered while airborne: the arming check
does not require "landed".
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("airground_transition", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int airground_transition_main(int argc, char *argv[])
{
	return ModuleBase::main(AirGroundTransition::desc, argc, argv);
}
