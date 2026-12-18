#include "ControlManager.h"
#include <cmath>

namespace {
constexpr float DEG2RAD = static_cast<float>(M_PI) / 180.0f;
constexpr float RAD2DEG = 180.0f / static_cast<float>(M_PI);
constexpr float MM2M    = 0.001f;

// Bloqueo temporal en hardware: false = inmovilizado con 0% PWM (solo M2 y M3 activos)
constexpr bool P4_MOTOR_ENABLED[4] = { true, true, true, true };

inline MotorDir charToMotorDir(char d) {
    if (d == 'H' || d == 'h') return MotorDir::FORWARD;
    if (d == 'A' || d == 'a') return MotorDir::REVERSE;
    return MotorDir::STOP;
}

// Factor de velocidad pico del perfil para que 'v' sea el pico real y no el promedio
inline float profilePeakFactor(char profile) {
    switch (profile) {
        case 'i': return 1.875f;                          // Quíntico
        case 'c': return 1.500f;                          // Cúbico
        case 's': return 0.5f * static_cast<float>(M_PI); // Senoidal
        default:  return 1.000f;                          // Lineal
    }
}
} // namespace

// ============================================================================
// CONSTRUCTOR (SIN LLAMADAS A HARDWARE/TIMERS ANTES DE setup())
// ============================================================================
ControlManager::ControlManager(Kinematic* kinPtr, SystemConfig* sysPtr, const ControlSystemConfig& cfg)
    : _kinematic(kinPtr), _sys(sysPtr) {

    _dt_pos_us            = cfg.dt_pos_us;
    _dt_curr_us           = cfg.dt_curr_us;
    _dt_tune_us           = cfg.dt_tune_us;
    _max_vel_rad          = cfg.max_vel_deg_s * DEG2RAD;
    _max_pwm              = cfg.max_pwm;
    _soft_wall_margin_rad = cfg.soft_wall_margin_deg * DEG2RAD;
    _pos_tol_rad          = cfg.pos_tol_deg * DEG2RAD;
    _v_supply             = cfg.v_supply_nominal;
    _use_current_loop     = cfg.use_current_loop;
    traj_profile          = cfg.traj_profile;

    _Kp_cart_xyz = Eigen::Vector3f(cfg.Kp_cart_xyz[0], cfg.Kp_cart_xyz[1], cfg.Kp_cart_xyz[2]);
    _Kd_cart_xyz = Eigen::Vector3f(cfg.Kd_cart_xyz[0], cfg.Kd_cart_xyz[1], cfg.Kd_cart_xyz[2]);
    _Ki_cart_xyz = Eigen::Vector3f(cfg.Ki_cart_xyz[0], cfg.Ki_cart_xyz[1], cfg.Ki_cart_xyz[2]);
    _Kp_cart_phi = cfg.Kp_cart_phi;
    _Kd_cart_phi = cfg.Kd_cart_phi;
    _Kd_null     = cfg.Kd_null;

    _Q_curr = cfg.kf_Q_curr;
    _R_curr = cfg.kf_R_curr;

    for (int k = 0; k < 3; k++) _int_cart_xyz[k] = { 0.0f, 0.0f };

    for (int i = 0; i < 4; i++) {
        _tau_grav[i]   = cfg.tau_grav[i];
        _min_angles[i] = cfg.joints[i].min_angle_deg * DEG2RAD;
        _max_angles[i] = cfg.joints[i].max_angle_deg * DEG2RAD;
        _home_q_rad[i] = cfg.home_q_deg[i] * DEG2RAD;
        _home_z_rad[i] = cfg.home_z_deg[i] * DEG2RAD;

        joints[i].Kp_ang        = cfg.joints[i].Kp_ang;
        joints[i].Ki_ang        = cfg.joints[i].Ki_ang;
        joints[i].Kd_ang        = cfg.joints[i].Kd_ang;
        joints[i].tau_max       = cfg.joints[i].tau_max;
        joints[i].fric_up_tau   = cfg.joints[i].fric_up_tau;
        joints[i].fric_down_tau = cfg.joints[i].fric_down_tau;

        joints[i].kt_eff   = cfg.joints[i].kt_eff;
        joints[i].Kp_curr  = cfg.joints[i].Kp_curr;
        joints[i].Ki_curr  = cfg.joints[i].Ki_curr;
        joints[i].k_ff_r   = cfg.joints[i].k_ff_r;
        joints[i].k_ff_emf = cfg.joints[i].k_ff_emf;
        joints[i].i_max    = cfg.joints[i].i_max;
        joints[i].i_offset = cfg.joints[i].i_offset;
        joints[i].i_scale  = cfg.joints[i].i_scale;
        joints[i].settled  = true;

        float ppr       = (_sys != nullptr) ? _sys->getMotorPPR(i) : 44000.0f;
        float dq        = (2.0f * static_cast<float>(M_PI)) / std::max(1.0f, ppr);
        _R_pos[i]       = std::max((dq * dq) / 12.0f, 1e-7f);
        _sigma_a_sq[i]  = cfg.joints[i].kf_sigma_a_sq;
        _kf_init[i]     = false;
        _x_est[i]       << 0.0f, 0.0f;
        _P_cov[i]       << 1e-2f, 0.0f, 0.0f, 1.0f;

        _i_est[i]  = 0.0f;
        _P_curr[i] = 0.1f;
    }

    last_time_pos  = 0;
    last_time_curr = 0;
    last_time_tune = 0;
}

// ============================================================================
// SENSORES Y FILTROS DE KALMAN ÓPTIMOS
// ============================================================================
bool ControlManager::joinSensors(float* q_ptr, float* q_dot_ptr, float* i_meas_ptr, float* v_fuente_ptr) {
    if (!q_ptr || !q_dot_ptr || !i_meas_ptr) return false;
    sensor_q        = q_ptr;
    sensor_q_dot    = q_dot_ptr;
    sensor_i_meas   = i_meas_ptr;
    sensor_v_fuente = v_fuente_ptr;

    unsigned long now = micros();
    last_time_pos  = now;
    last_time_curr = now;
    last_time_tune = now;
    return true;
}

void ControlManager::resetKalman(int id) {
    if (id >= 0 && id < 4) {
        _kf_init[id] = false;
        _x_est[id]   << 0.0f, 0.0f;
        _P_cov[id]   << 1e-2f, 0.0f, 0.0f, 1.0f;
        _i_est[id]   = 0.0f;
        _P_curr[id]  = 0.1f;
        return;
    }
    for (int i = 0; i < 4; i++) resetKalman(i);
}

void ControlManager::updateVelocityKalman(int id, float z_measured, float dt) {
    if (!_kf_init[id]) {
        _x_est[id](0) = z_measured;
        _x_est[id](1) = 0.0f;
        _P_cov[id] << _R_pos[id], 0.0f, 0.0f, 0.5f;
        _kf_init[id] = true;
        return;
    }

    float q_pred  = _x_est[id](0) + dt * _x_est[id](1);
    float dq_pred = _x_est[id](1);

    float p00 = _P_cov[id](0, 0);
    float p01 = _P_cov[id](0, 1);
    float p11 = _P_cov[id](1, 1);

    float dt2 = dt * dt;
    float dt3 = dt2 * dt;
    float dt4 = dt2 * dt2;
    float sa2 = _sigma_a_sq[id];

    float pp00 = p00 + dt * (2.0f * p01 + dt * p11) + 0.25f * dt4 * sa2;
    float pp01 = p01 + dt * p11 + 0.50f * dt3 * sa2;
    float pp11 = p11 + dt2 * sa2;

    float y    = z_measured - q_pred;
    float invS = 1.0f / (pp00 + _R_pos[id]);
    float k0   = pp00 * invS;
    float k1   = pp01 * invS;

    _x_est[id](0) = q_pred  + k0 * y;
    _x_est[id](1) = dq_pred + k1 * y;

    float one_m_k0 = 1.0f - k0;
    float np00     = one_m_k0 * pp00;
    float np01     = one_m_k0 * pp01;
    float np11     = std::max(1e-9f, pp11 - k1 * pp01);

    _P_cov[id](0, 0) = np00;
    _P_cov[id](0, 1) = np01;
    _P_cov[id](1, 0) = np01;
    _P_cov[id](1, 1) = np11;
}

float ControlManager::updateCurrentKalman(int id, float i_raw_signed) {
    float p_pred = _P_curr[id] + _Q_curr;
    float K      = p_pred / (p_pred + _R_curr);
    _i_est[id]   = _i_est[id] + K * (i_raw_signed - _i_est[id]);
    _P_curr[id]  = (1.0f - K) * p_pred;
    return _i_est[id];
}

void ControlManager::updateSensors(float dt) {
    if (!_sys || !sensor_q || !sensor_q_dot) return;
    dt = constrain(dt, 0.0002f, 0.05f);

    for (int i = 0; i < 4; i++) {
        float q_raw = _sys->getAngle(i);
        updateVelocityKalman(i, q_raw, dt);
        sensor_q[i]     = _x_est[i](0);
        sensor_q_dot[i] = _x_est[i](1);

        float i_mag = (_sys->getCurrent(i) - joints[i].i_offset) * joints[i].i_scale;
        if (i_mag < 0.0f) i_mag = 0.0f;

        float sign = 0.0f;
        if (joints[i].pwm_last > 0.5f)       sign =  1.0f;
        else if (joints[i].pwm_last < -0.5f) sign = -1.0f;

        joints[i].i_filt = updateCurrentKalman(i, sign * i_mag);
        if (sensor_i_meas) sensor_i_meas[i] = joints[i].i_filt;
    }

    if (sensor_v_fuente) *sensor_v_fuente = _v_supply;
}

// ============================================================================
// CALIBRACIÓN IPROPI
// ============================================================================
void ControlManager::calibrateCurrentSensors(int samples) {
    if (!_sys || samples <= 0) return;
    stopRobot();
    delay(40);

    for (int i = 0; i < 4; i++) {
        float acc = 0.0f;
        for (int s = 0; s < samples; s++) {
            acc += _sys->getCurrent(i);
            delayMicroseconds(250);
        }
        joints[i].i_offset = acc / static_cast<float>(samples);
        _i_est[i]          = 0.0f;
        _P_curr[i]         = 0.1f;
    }
    Serial.printf("[+] Offset IPROPI calibrado: [%.3f, %.3f, %.3f, %.3f] A\n",
                  joints[0].i_offset, joints[1].i_offset, joints[2].i_offset, joints[3].i_offset);
}

void ControlManager::setCurrentCalibration(int id, float scale, float offset) {
    if (id < 0 || id >= 4) return;
    joints[id].i_scale  = std::max(0.05f, scale);
    joints[id].i_offset = offset;
}

void ControlManager::setCurrentLoopEnabled(bool enabled) {
    _use_current_loop = enabled;
    resetIntegrators(-1);
}

// ============================================================================
// SEGURIDAD UNIFICADA Y ACTUACIÓN
// ============================================================================
bool ControlManager::angleLimits(int id) const {
    if (!sensor_q) return false;
    if (id >= 0 && id < 4) {
        return (sensor_q[id] >= _min_angles[id] && sensor_q[id] <= _max_angles[id]);
    }
    for (int i = 0; i < 4; i++) {
        if (sensor_q[i] < _min_angles[i] || sensor_q[i] > _max_angles[i]) return false;
    }
    return true;
}

void ControlManager::resetIntegrators(int id) {
    if (id >= 0 && id < 4) {
        joints[id].int_pos_state  = { 0.0f, 0.0f };
        joints[id].int_curr_state = { 0.0f, 0.0f };
        return;
    }
    for (int i = 0; i < 4; i++) {
        joints[i].int_pos_state  = { 0.0f, 0.0f };
        joints[i].int_curr_state = { 0.0f, 0.0f };
    }
    for (int k = 0; k < 3; k++) _int_cart_xyz[k] = { 0.0f, 0.0f };
}

void ControlManager::applySafeActuation(int id, float pwm_signed) {
    if (!_sys || id < 0 || id >= _sys->getNumMotors()) return;

    // Candado fisico temporal: fuerza 0% PWM en ejes deshabilitados (M1 y M4)
    if (id < 4 && !P4_MOTOR_ENABLED[id]) {
        pwm_signed = 0.0f;
        resetIntegrators(id);
    }

    if (id < 4 && sensor_q) {
        if ((sensor_q[id] >= _max_angles[id] && pwm_signed > 0.0f) ||
            (sensor_q[id] <= _min_angles[id] && pwm_signed < 0.0f)) {
            pwm_signed = 0.0f;
            resetIntegrators(id);
        }
    }

    pwm_signed = constrain(pwm_signed, -_max_pwm, _max_pwm);

    MotorDir dir = MotorDir::STOP;
    float mag = std::abs(pwm_signed);
    if (mag > 0.1f) {
        dir = (pwm_signed > 0.0f) ? MotorDir::FORWARD : MotorDir::REVERSE;
    } else {
        mag        = 0.0f;
        pwm_signed = 0.0f;
    }

    if (id < 4) joints[id].pwm_last = pwm_signed;
    _sys->applyMotor(id, mag, dir);
}

void ControlManager::setMotor(int id, float pwm, char dir) {
    if (!_sys || id < 0 || id >= _sys->getNumMotors()) return;

    MotorDir mdir = charToMotorDir(dir);
    if (mdir == MotorDir::STOP || pwm <= 0.0f) {
        if (id < 4) {
            traj_space         = 'M';
            joints[id].settled = true;
            joints[id].tau_ref = 0.0f;
            joints[id].i_ref   = 0.0f;
            resetIntegrators(id);
        }
        applySafeActuation(id, 0.0f);
        return;
    }

    if (id < 4) {
        traj_space         = 'M';
        joints[id].settled = false;
    }
    float signed_pwm = (mdir == MotorDir::FORWARD) ? std::abs(pwm) : -std::abs(pwm);
    applySafeActuation(id, signed_pwm);
}

void ControlManager::zeroJoint(int id) {
    if (!_sys) return;
    if (id < 0) {
        for (int i = 0; i < _sys->getNumMotors(); i++) _sys->zeroEncoder(i);
        resetKalman(-1);
        if (sensor_q && sensor_q_dot) {
            for (int i = 0; i < 4; i++) { sensor_q[i] = 0.0f; sensor_q_dot[i] = 0.0f; }
        }
    } else if (id < _sys->getNumMotors()) {
        _sys->zeroEncoder(id);
        if (id < 4) {
            resetKalman(id);
            if (sensor_q)     sensor_q[id]     = 0.0f;
            if (sensor_q_dot) sensor_q_dot[id] = 0.0f;
        }
    }
}

void ControlManager::stopRobot() {
    is_tuning            = false;
    _tune_state          = 0;
    _tune_last           = -1;
    _tune_motor          = 0;
    traj_space           = 'S';
    enable_interpolation = false;
    resetIntegrators(-1);

    int n = _sys ? _sys->getNumMotors() : 4;
    for (int i = 0; i < n; i++) {
        if (i < 4) {
            jog_vel_rad[i]    = 0.0f;
            joints[i].settled = true;
            joints[i].tau_ref = 0.0f;
            joints[i].i_ref   = 0.0f;
        }
        applySafeActuation(i, 0.0f);
    }
    if (_sys) _sys->saveAllPositionsNow();
}

void ControlManager::applyVirtualWalls() {
    if (!sensor_q) return;
    for (int i = 0; i < 4; i++) {
        bool pushing_high = (sensor_q[i] >= (_max_angles[i] - _soft_wall_margin_rad)) && (joints[i].tau_ref > 0.0f);
        bool pushing_low  = (sensor_q[i] <= (_min_angles[i] + _soft_wall_margin_rad)) && (joints[i].tau_ref < 0.0f);
        if (pushing_high || pushing_low) {
            stopRobot();
            Serial.printf("\n[!] ALARMA: Pared virtual alcanzada en M%d. Trayectoria detenida.\n", i + 1);
            return;
        }
    }
}

// ============================================================================
// CONTROLADOR MAESTRO EN CASCADA
// ============================================================================
bool ControlManager::CascadeControl() {
    if (!sensor_q || !sensor_q_dot || !_kinematic) return false;
    unsigned long t_now = micros();
    bool status = true;

    if (is_tuning) {
        if (t_now - last_time_tune >= _dt_tune_us) {
            float dt = constrain((t_now - last_time_tune) * 1e-6f, 0.0005f, 0.05f);
            last_time_tune = t_now;
            AutoTuneLoop(dt);
        }
        return true;
    }

    if (traj_space == 'M') return true;

    // 1. Lazo Externo (100 Hz): Referencia de Torque [N*m]
    if (t_now - last_time_pos >= _dt_pos_us) {
        float dt_pos = constrain((t_now - last_time_pos) * 1e-6f, 0.001f, 0.05f);
        last_time_pos = t_now;

        if (traj_space == 'C' || traj_space == 'D') {
            status &= CartesianTorqueLoop(dt_pos);
        } else if (traj_space == 'Q' || traj_space == 'L' || traj_space == 'O') {
            status &= AngleTorqueLoop(dt_pos);
        } else if (traj_space == 'V') {
            status &= VelocityJogLoop(dt_pos);
        } else {
            for (int i = 0; i < 4; i++) {
                joints[i].settled = true;
                joints[i].tau_ref = 0.0f;
            }
        }
        applyVirtualWalls();
    }

    // 2. Lazo Interno (500 Hz): Torque -> Corriente (PI + FF) -> PWM
    if (t_now - last_time_curr >= _dt_curr_us) {
        float dt_curr = constrain((t_now - last_time_curr) * 1e-6f, 0.0002f, 0.02f);
        last_time_curr = t_now;
        status &= TorqueCurrentLoop(dt_curr);
    }

    return status;
}

// ============================================================================
// CONTROLADOR 1: ÁNGULO -> TORQUE (SUAVE AL DESPEGAR + CORTE SINFÍN)
// ============================================================================
bool ControlManager::AngleTorqueLoop(float dt) {
    float s     = 1.0f;
    float ds_dt = 0.0f;

    if (enable_interpolation && traj_duration > 0.0f) {
        traj_time += dt;
        if (traj_time >= traj_duration) {
            traj_time            = traj_duration;
            enable_interpolation = false;
        }
        float tau = traj_time / traj_duration;
        s         = evaluateProfile(traj_profile, tau);
        ds_dt     = evaluateVelocityProfile(traj_profile, tau, traj_duration);
    }

    if (traj_space == 'L' || traj_space == 'O') {
        Eigen::Vector3f target_xyz;
        if (traj_space == 'L') {
            target_xyz = start_XYZ + (final_target_XYZ - start_XYZ) * s;
        } else {
            float theta = circ_total_angle * s;
            target_xyz  = circ_center
                        + circ_radius * cosf(theta) * circ_vx
                        + circ_radius * sinf(theta) * circ_vy;
        }

        float th1 = 0.0f, th2 = 0.0f, th3 = 0.0f, th4 = 0.0f;
        bool ik_ok = false;

        if (control_mode == 1) {
            float phi_deg = (start_Phi + (final_target_Phi - start_Phi) * s) * RAD2DEG;
            ik_ok = _kinematic->pos2Angle(target_xyz(0), target_xyz(1), target_xyz(2),
                                          th1, th2, th3, th4, phi_deg, traj_elbow_up);
        } else {
            ik_ok = _kinematic->pos2Angle(target_xyz(0), target_xyz(1), target_xyz(2),
                                          th1, th2, th3, 0.0f, traj_elbow_up);
        }

        if (!ik_ok) {
            stopRobot();
            Serial.println(F("\n[!] ALARMA: Singularidad en IK. Trayectoria abortada."));
            return false;
        }

        final_target_Q[0] = th1 * DEG2RAD;
        final_target_Q[1] = th2 * DEG2RAD;
        final_target_Q[2] = th3 * DEG2RAD;
        final_target_Q[3] = th4 * DEG2RAD;
        for (int i = 0; i < 4; i++) start_Q[i] = final_target_Q[i];
        s     = 1.0f;
        ds_dt = 0.0f;
    }

    bool all_settled = true;

    for (int i = 0; i < 4; i++) {
        if (joints[i].settled) {
            joints[i].tau_ref = 0.0f;
            joints[i].i_ref   = 0.0f;
            continue;
        }

        float q_ref  = start_Q[i] + (final_target_Q[i] - start_Q[i]) * s;
        float dq_ref = (traj_space == 'Q') ? (final_target_Q[i] - start_Q[i]) * ds_dt : 0.0f;

        float err_q  = q_ref  - sensor_q[i];
        float err_dq = dq_ref - sensor_q_dot[i];

        // Corte limpio sinfín al entrar en tolerancia
        if (!enable_interpolation && std::abs(err_q) <= _pos_tol_rad) {
            joints[i].settled        = true;
            joints[i].tau_ref        = 0.0f;
            joints[i].i_ref          = 0.0f;
            joints[i].int_pos_state  = { 0.0f, 0.0f };
            joints[i].int_curr_state = { 0.0f, 0.0f };
            continue;
        }

        all_settled = false;

        float int_val   = 0.0f;
        float int_limit = (joints[i].Ki_ang > 1e-4f) ? (0.45f * joints[i].tau_max / joints[i].Ki_ang) : 0.0f;
        integrateTrapezoidal(err_q, joints[i].int_pos_state, dt, int_limit, int_val);

        float tau_vel_ff = (joints[i].Kd_ang * 1.5f) * dq_ref;
        float tau_pid    = joints[i].Kp_ang * err_q
                         + joints[i].Kd_ang * err_dq
                         + joints[i].Ki_ang * int_val
                         + tau_vel_ff;
        float tau_g      = computeGravityTorque(i, sensor_q);
        float tau_fric   = computeFrictionTorque(i, dq_ref, err_q);

        joints[i].tau_ref = constrain(tau_pid + tau_g + tau_fric,
                                      -joints[i].tau_max, joints[i].tau_max);
    }

    if (!enable_interpolation && all_settled) {
        traj_space = 'S';
    }

    return true;
}

// ============================================================================
// CONTROLADOR 3: JOG CONTINUO POR VELOCIDAD (FLUIDO + FRENO INSTANTANEO)
// ============================================================================
void ControlManager::setJogVelocity(float v1_deg_s, float v2_deg_s, float v3_deg_s, float v4_deg_s) {
    if (!sensor_q) return;

    float v_deg[4] = { v1_deg_s, v2_deg_s, v3_deg_s, v4_deg_s };
    last_jog_cmd_ms = millis();
    bool any_active = false;

    for (int i = 0; i < 4; i++) {
        float v_rad = constrain(v_deg[i] * DEG2RAD, -_max_vel_rad, _max_vel_rad);

        if (!P4_MOTOR_ENABLED[i] || std::abs(v_rad) < 0.002f) {
            jog_vel_rad[i]     = 0.0f;
            joints[i].settled  = true;
            joints[i].tau_ref  = 0.0f;
            joints[i].i_ref    = 0.0f;
            resetIntegrators(i);
            applySafeActuation(i, 0.0f); // Freno instantaneo al soltar
        } else {
            // Si el eje estaba quieto, engancha la referencia en su angulo actual sin saltos
            if (traj_space != 'V' || joints[i].settled) {
                jog_q_ref[i] = sensor_q[i];
                resetIntegrators(i);
            }
            jog_vel_rad[i]    = v_rad;
            joints[i].settled = false;
            any_active        = true;
        }
    }

    enable_interpolation = false;
    traj_space = any_active ? 'V' : 'S';
}

bool ControlManager::VelocityJogLoop(float dt) {
    // Watchdog de seguridad: si dejan de llegar comandos por 450 ms, frena el brazo
    if (millis() - last_jog_cmd_ms > 450) {
        stopRobot();
        return true;
    }

    constexpr float MAX_TRACK_LEAD = 8.0f * DEG2RAD;
    bool any_active = false;

    for (int i = 0; i < 4; i++) {
        if (!P4_MOTOR_ENABLED[i] || joints[i].settled || std::abs(jog_vel_rad[i]) < 0.002f) {
            joints[i].settled = true;
            joints[i].tau_ref = 0.0f;
            joints[i].i_ref   = 0.0f;
            continue;
        }

        // Tope suave antes de la pared virtual para frenar limpio sin alarma
        float low_lim  = _min_angles[i] + _soft_wall_margin_rad + (0.5f * DEG2RAD);
        float high_lim = _max_angles[i] - _soft_wall_margin_rad - (0.5f * DEG2RAD);

        if ((sensor_q[i] >= high_lim && jog_vel_rad[i] > 0.0f) ||
            (sensor_q[i] <= low_lim  && jog_vel_rad[i] < 0.0f)) {
            jog_vel_rad[i]    = 0.0f;
            joints[i].settled = true;
            joints[i].tau_ref = 0.0f;
            joints[i].i_ref   = 0.0f;
            resetIntegrators(i);
            continue;
        }

        any_active = true;
        jog_q_ref[i] += jog_vel_rad[i] * dt;
        jog_q_ref[i]  = constrain(jog_q_ref[i], low_lim, high_lim);
        jog_q_ref[i]  = constrain(jog_q_ref[i], sensor_q[i] - MAX_TRACK_LEAD,
                                                sensor_q[i] + MAX_TRACK_LEAD);

        float err_q  = jog_q_ref[i]   - sensor_q[i];
        float err_dq = jog_vel_rad[i] - sensor_q_dot[i];

        float int_val   = 0.0f;
        float int_limit = (joints[i].Ki_ang > 1e-4f) ? (0.45f * joints[i].tau_max / joints[i].Ki_ang) : 0.0f;
        integrateTrapezoidal(err_q, joints[i].int_pos_state, dt, int_limit, int_val);

        float tau_vel_ff = (joints[i].Kd_ang * 1.5f) * jog_vel_rad[i];
        float tau_pid    = joints[i].Kp_ang * err_q
                         + joints[i].Kd_ang * err_dq
                         + joints[i].Ki_ang * int_val
                         + tau_vel_ff;
        float tau_g      = computeGravityTorque(i, sensor_q);
        float tau_fric   = computeFrictionTorque(i, jog_vel_rad[i], err_q);

        joints[i].tau_ref = constrain(tau_pid + tau_g + tau_fric,
                                      -joints[i].tau_max, joints[i].tau_max);
    }

    if (!any_active) {
        traj_space = 'S';
    }
    return true;
}

bool ControlManager::TorqueCurrentLoop(float dt) {
    bool status = true;
    constexpr float MAX_PWM_SLEW_PER_SEC = 260.0f; // Respuesta agil al despegar sin golpe

    for (int i = 0; i < 4; i++) {
        // Corte instantáneo a 0% al llegar o detenerse (sinfín frena en seco sin chattering)
        if (traj_space == 'S' || joints[i].settled || std::abs(joints[i].tau_ref) < 1e-4f) {
            joints[i].tau_ref        = 0.0f;
            joints[i].i_ref          = 0.0f;
            joints[i].int_curr_state = { 0.0f, 0.0f };
            applySafeActuation(i, 0.0f);
            continue;
        }

        float kt        = std::max(0.05f, joints[i].kt_eff);
        joints[i].i_ref = constrain(joints[i].tau_ref / kt, -joints[i].i_max, joints[i].i_max);

        float pwm_cmd = (joints[i].k_ff_r * joints[i].i_ref)
                      + (joints[i].k_ff_emf * sensor_q_dot[i]);

        if (_use_current_loop) {
            float err_i     = joints[i].i_ref - joints[i].i_filt;
            float int_i     = 0.0f;
            float int_limit = (joints[i].Ki_curr > 1e-4f) ? (60.0f / joints[i].Ki_curr) : 0.0f;
            if (!integrateTrapezoidal(err_i, joints[i].int_curr_state, dt, int_limit, int_i)) {
                status = false;
            }
            pwm_cmd += (joints[i].Kp_curr * err_i) + (joints[i].Ki_curr * int_i);
        }

        // Suavizado físico de aceleración al despegar o cambiar de sentido
        float max_delta  = MAX_PWM_SLEW_PER_SEC * dt;
        float pwm_smooth = constrain(pwm_cmd,
                                     joints[i].pwm_last - max_delta,
                                     joints[i].pwm_last + max_delta);

        applySafeActuation(i, pwm_smooth);
    }

    return status;
}

float ControlManager::computeFrictionTorque(int id, float vel_ref, float dir_hint) const {
    float drive = (std::abs(vel_ref) > 0.005f) ? vel_ref : dir_hint;
    if (std::abs(drive) < 1e-4f) return 0.0f;

    float Fs    = (drive > 0.0f) ? joints[id].fric_up_tau : joints[id].fric_down_tau;
    float Fc    = Fs * 0.70f;
    float ws    = 0.05f;
    float ratio = std::abs(sensor_q_dot[id]) / ws;
    float f_mag = Fc + (Fs - Fc) * expf(-(ratio * ratio));
    return (drive > 0.0f) ? f_mag : -f_mag;
}

// ============================================================================
// CONTROLADOR 2: POSICIÓN CARTESIANA -> TORQUE POR JACOBIANO (tau = J^T * F + G)
// ============================================================================
bool ControlManager::CartesianTorqueLoop(float dt) {
    float s     = 1.0f;
    float ds_dt = 0.0f;

    if (enable_interpolation && traj_duration > 0.0f) {
        traj_time += dt;
        if (traj_time >= traj_duration) {
            traj_time            = traj_duration;
            enable_interpolation = false;
        }
        float tau = traj_time / traj_duration;
        s         = evaluateProfile(traj_profile, tau);
        ds_dt     = evaluateVelocityProfile(traj_profile, tau, traj_duration);
    }

    float q_deg[4] = {
        sensor_q[0] * RAD2DEG, sensor_q[1] * RAD2DEG,
        sensor_q[2] * RAD2DEG, sensor_q[3] * RAD2DEG
    };

    Kinematic::Matrix4f T_curr;
    _kinematic->angle2Pos(q_deg[0], q_deg[1], q_deg[2], q_deg[3], T_curr);
    Eigen::Vector3f curr_xyz_mm(T_curr(0, 3), T_curr(1, 3), T_curr(2, 3));

    Eigen::Vector3f des_xyz_mm;
    Eigen::Vector3f des_vel_mm_s;

    if (traj_space == 'C') {
        des_xyz_mm   = start_XYZ + (final_target_XYZ - start_XYZ) * s;
        des_vel_mm_s = (final_target_XYZ - start_XYZ) * ds_dt;
    } else {
        float theta     = circ_total_angle * s;
        float dtheta_dt = circ_total_angle * ds_dt;
        des_xyz_mm      = circ_center
                        + circ_radius * cosf(theta) * circ_vx
                        + circ_radius * sinf(theta) * circ_vy;
        des_vel_mm_s    = circ_radius * (-sinf(theta) * dtheta_dt) * circ_vx
                        + circ_radius * ( cosf(theta) * dtheta_dt) * circ_vy;
    }

    Eigen::Vector3f err_pos_m = (des_xyz_mm - curr_xyz_mm) * MM2M;
    Eigen::Vector3f des_vel_m = des_vel_mm_s * MM2M;

    bool cart_done = !enable_interpolation && (err_pos_m.norm() <= 0.002f);
    if (cart_done && control_mode == 1) {
        float phi_err = std::abs(final_target_Phi - (sensor_q[1] + sensor_q[2] + sensor_q[3]));
        if (phi_err > _pos_tol_rad) cart_done = false;
    }
    if (cart_done) {
        for (int i = 0; i < 4; i++) {
            joints[i].settled = true;
            joints[i].tau_ref = 0.0f;
            joints[i].i_ref   = 0.0f;
        }
        resetIntegrators(-1);
        traj_space = 'S';
        return true;
    }

    Eigen::Vector4f q_dot_vec(sensor_q_dot[0], sensor_q_dot[1], sensor_q_dot[2], sensor_q_dot[3]);
    Kinematic::Matrix3x4f J_pos_m = _kinematic->Jacobian3x4(q_deg[0], q_deg[1], q_deg[2], q_deg[3]) * MM2M;
    Eigen::Vector3f curr_vel_m    = J_pos_m * q_dot_vec;
    Eigen::Vector3f err_vel_m     = des_vel_m - curr_vel_m;

    Eigen::Vector3f F_xyz;
    for (int k = 0; k < 3; k++) {
        float int_k = 0.0f;
        integrateTrapezoidal(err_pos_m(k), _int_cart_xyz[k], dt, 0.25f, int_k);
        F_xyz(k) = _Kp_cart_xyz(k) * err_pos_m(k)
                 + _Kd_cart_xyz(k) * err_vel_m(k)
                 + _Ki_cart_xyz(k) * int_k;
    }

    Eigen::Vector4f tau_task = Eigen::Vector4f::Zero();

    if (control_mode == 1) {
        float phi_curr  = sensor_q[1] + sensor_q[2] + sensor_q[3];
        float dphi_curr = sensor_q_dot[1] + sensor_q_dot[2] + sensor_q_dot[3];
        float phi_des   = start_Phi + (final_target_Phi - start_Phi) * s;
        float dphi_des  = (final_target_Phi - start_Phi) * ds_dt;

        float M_phi = _Kp_cart_phi * (phi_des - phi_curr) + _Kd_cart_phi * (dphi_des - dphi_curr);

        Kinematic::Matrix4f J4 = _kinematic->Jacobian4x4(q_deg[0], q_deg[1], q_deg[2], q_deg[3]);
        J4.topRows<3>() *= MM2M;

        Eigen::Vector4f wrench(F_xyz(0), F_xyz(1), F_xyz(2), M_phi);
        tau_task = J4.transpose() * wrench;
    } else {
        tau_task = J_pos_m.transpose() * F_xyz - (_Kd_null * q_dot_vec);

        if (control_mode == 2) {
            float th4_des  = start_Theta4 + (final_target_Theta4 - start_Theta4) * s;
            float dth4_des = (final_target_Theta4 - start_Theta4) * ds_dt;
            tau_task(3)   += _Kp_cart_phi * (th4_des - sensor_q[3])
                           + _Kd_cart_phi * (dth4_des - sensor_q_dot[3]);
        }
    }

    for (int i = 0; i < 4; i++) {
        float tau_g    = computeGravityTorque(i, sensor_q);
        float tau_fric = computeFrictionTorque(i, sensor_q_dot[i], tau_task(i));
        joints[i].tau_ref = constrain(tau_task(i) + tau_g + tau_fric,
                                      -joints[i].tau_max, joints[i].tau_max);
    }

    return true;
}

// ============================================================================
// AUXILIARES MATEMÁTICOS Y DINÁMICOS
// ============================================================================
bool ControlManager::integrateTrapezoidal(float current_err, IntegratorState &st, float dt, float limit, float &result) {
    float I_new = st.I_prev + 0.5f * dt * (current_err + st.e1);
    if (std::isnan(I_new) || std::isinf(I_new)) return false;
    I_new     = constrain(I_new, -limit, limit);
    st.I_prev = I_new;
    st.e1     = current_err;
    result    = I_new;
    return true;
}

float ControlManager::computeGravityTorque(int id, const float* q) const {
    if (!q) return 0.0f;
    if (id == 1) return _tau_grav[1] * cosf(q[1]);
    if (id == 2) return _tau_grav[2] * cosf(q[1] + q[2]);
    if (id == 3) return _tau_grav[3] * cosf(q[1] + q[2] + q[3]);
    return 0.0f;
}

float ControlManager::evaluateProfile(char profile, float tau) const {
    tau = constrain(tau, 0.0f, 1.0f);
    switch (profile) {
        case 's': return 0.5f * (1.0f - cosf(static_cast<float>(M_PI) * tau));
        case 'c': return tau * tau * (3.0f - 2.0f * tau);
        case 'i': return tau * tau * tau * (tau * (tau * 6.0f - 15.0f) + 10.0f);
        default:  return tau;
    }
}

float ControlManager::evaluateVelocityProfile(char profile, float tau, float duration) const {
    if (duration <= 0.0001f) return 0.0f;
    tau = constrain(tau, 0.0f, 1.0f);
    float ds_dtau = 1.0f;
    switch (profile) {
        case 's': ds_dtau = 0.5f * static_cast<float>(M_PI) * sinf(static_cast<float>(M_PI) * tau); break;
        case 'c': ds_dtau = 6.0f * tau * (1.0f - tau); break;
        case 'i': ds_dtau = 30.0f * tau * tau * (1.0f - 2.0f * tau + tau * tau); break;
        default:  ds_dtau = 1.0f; break;
    }
    return ds_dtau / duration;
}

bool ControlManager::setupCircleMath(Eigen::Vector3f P1, Eigen::Vector3f P2, Eigen::Vector3f P3) {
    Eigen::Vector3f u = P2 - P1;
    Eigen::Vector3f w = P3 - P1;
    Eigen::Vector3f N = u.cross(w);
    float normN2 = N.squaredNorm();
    if (normN2 < 1e-6f) return false;

    Eigen::Vector3f term1 = u.squaredNorm() * w;
    Eigen::Vector3f term2 = w.squaredNorm() * u;
    circ_center = P1 + (term1 - term2).cross(N) / (2.0f * normN2);
    circ_radius = (P1 - circ_center).norm();

    circ_vx = (P1 - circ_center).normalized();
    Eigen::Vector3f vz = N.normalized();
    circ_vy = vz.cross(circ_vx).normalized();

    Eigen::Vector3f p3_local = P3 - circ_center;
    circ_total_angle = atan2f(p3_local.dot(circ_vy), p3_local.dot(circ_vx));
    if (circ_total_angle < 0.0f) circ_total_angle += 2.0f * static_cast<float>(M_PI);
    return true;
}

// ============================================================================
// AUTO-TUNE IN-SITU
// ============================================================================
void ControlManager::startAutoTune() {
    stopRobot();
    _tune_state    = 0;
    _tune_last     = -1;
    _tune_motor    = 0;
    _tune_timer    = 0.0f;
    _tune_pwm      = 0.0f;
    _tune_fric_up  = 0.0f;
    _tune_fric_dn  = 0.0f;
    _tune_peak_vel = 0.0f;
    last_time_tune = micros();
    is_tuning      = true;
}

void ControlManager::AutoTuneLoop(float dt) {
    constexpr float RAMP_RATE     = 10.0f;
    constexpr float VEL_THRESHOLD = 0.03f;

    if (!angleLimits()) {
        stopRobot();
        Serial.println(F("\n[-] [AUTO-TUNE] ABORTADO: Limite articular excedido."));
        return;
    }

    bool near_limit = (sensor_q[_tune_motor] >= _max_angles[_tune_motor] - 0.15f) ||
                      (sensor_q[_tune_motor] <= _min_angles[_tune_motor] + 0.15f);

    if (_tune_state != _tune_last) {
        Serial.printf("\n[TUNE] M%d | ", _tune_motor + 1);
        switch (_tune_state) {
            case 0: Serial.print("Calibrando offset IPROPI..."); break;
            case 1: Serial.print("Estabilizando..."); break;
            case 2: Serial.print("Buscando friccion UP..."); break;
            case 3: Serial.print("Buscando friccion DOWN..."); break;
            case 4: Serial.print("Escalon de identificacion..."); break;
            case 5: Serial.print("Calculando ganancias y guardando..."); break;
            case 6: Serial.print("Siguiente eje..."); break;
        }
        _tune_last = _tune_state;
    }

    switch (_tune_state) {
        case 0:
            calibrateCurrentSensors(32);
            is_tuning   = true;
            _tune_timer = 0.0f;
            _tune_pwm   = 0.0f;
            _tune_state = 1;
            break;

        case 1:
            applySafeActuation(_tune_motor, 0.0f);
            _tune_timer += dt;
            if (_tune_timer > 0.5f) { _tune_timer = 0.0f; _tune_pwm = 0.0f; _tune_state = 2; }
            break;

        case 2:
            if (near_limit) {
                _tune_fric_up = std::max(0.05f, std::abs(joints[_tune_motor].i_filt) * joints[_tune_motor].kt_eff);
                _tune_state   = 3; _tune_pwm = 0.0f;
                break;
            }
            _tune_pwm += RAMP_RATE * dt;
            applySafeActuation(_tune_motor, _tune_pwm);
            if (std::abs(sensor_q_dot[_tune_motor]) > VEL_THRESHOLD || _tune_pwm >= 60.0f) {
                _tune_fric_up = std::max(0.05f, std::abs(joints[_tune_motor].i_filt) * joints[_tune_motor].kt_eff);
                applySafeActuation(_tune_motor, 0.0f);
                Serial.printf(" %.2f Nm", _tune_fric_up);
                _tune_timer = 0.0f; _tune_pwm = 0.0f; _tune_state = 3;
            }
            break;

        case 3:
            _tune_timer += dt;
            if (_tune_timer < 0.4f) return;
            if (near_limit) {
                _tune_fric_dn = std::max(0.05f, std::abs(joints[_tune_motor].i_filt) * joints[_tune_motor].kt_eff);
                _tune_state   = 4; _tune_timer = 0.0f;
                break;
            }
            _tune_pwm += RAMP_RATE * dt;
            applySafeActuation(_tune_motor, -_tune_pwm);
            if (std::abs(sensor_q_dot[_tune_motor]) > VEL_THRESHOLD || _tune_pwm >= 60.0f) {
                _tune_fric_dn = std::max(0.05f, std::abs(joints[_tune_motor].i_filt) * joints[_tune_motor].kt_eff);
                applySafeActuation(_tune_motor, 0.0f);
                Serial.printf(" %.2f Nm", _tune_fric_dn);
                _tune_peak_vel = 0.0f; _tune_timer = 0.0f; _tune_state = 4;
            }
            break;

        case 4:
            _tune_timer += dt;
            applySafeActuation(_tune_motor, 35.0f);
            _tune_peak_vel = std::max(_tune_peak_vel, std::abs(sensor_q_dot[_tune_motor]));
            if (_tune_timer > 0.8f || near_limit) {
                applySafeActuation(_tune_motor, 0.0f);
                _tune_state = 5;
            }
            break;

        case 5:
            joints[_tune_motor].fric_up_tau   = _tune_fric_up;
            joints[_tune_motor].fric_down_tau = _tune_fric_dn;
            if (_tune_peak_vel > 0.02f) {
                float kp_est = constrain(2.5f / _tune_peak_vel, 3.0f, 25.0f);
                float ki_est = constrain(kp_est * 0.18f, 0.5f, 6.0f);
                joints[_tune_motor].Kp_ang = kp_est;
                joints[_tune_motor].Ki_ang = ki_est;
                joints[_tune_motor].Kd_ang = kp_est * 0.14f;
                if (_sys) _sys->saveGains(_tune_motor, kp_est, ki_est, _tune_fric_up, _tune_fric_dn);
                Serial.printf("\n    -> Kp=%.2f | Ki=%.2f | Kd=%.2f | Fric=%.2f/%.2f Nm\n",
                              joints[_tune_motor].Kp_ang, joints[_tune_motor].Ki_ang,
                              joints[_tune_motor].Kd_ang, _tune_fric_up, _tune_fric_dn);
            }
            _tune_timer = 0.0f; _tune_state = 6;
            break;

        case 6:
            _tune_timer += dt;
            if (_tune_timer > 0.6f) {
                _tune_motor++; _tune_timer = 0.0f;
                if (_tune_motor > 3) {
                    stopRobot();
                    Serial.println(F("\n[=== AUTO-TUNE COMPLETADO ===]"));
                } else {
                    _tune_state = 1;
                }
            }
            break;
    }
}

// ============================================================================
// GANANCIAS (NVS)
// ============================================================================
void ControlManager::setGains(int id, float kp, float ki, float fup, float fdown) {
    if (id < 0 || id >= 4) return;
    joints[id].Kp_ang        = kp;
    joints[id].Ki_ang        = ki;
    joints[id].fric_up_tau   = fup;
    joints[id].fric_down_tau = fdown;
    if (_sys) _sys->saveGains(id, kp, ki, fup, fdown);
}

void ControlManager::loadAllGains() {
    if (!_sys) return;
    for (int i = 0; i < 4; i++) {
        _sys->loadGains(i, joints[i].Kp_ang, joints[i].Ki_ang,
                        joints[i].fric_up_tau, joints[i].fric_down_tau);
    }
}

void ControlManager::printGains() const {
    Serial.println(F("\n================ GANANCIAS TORQUE-PID E IPROPI ================"));
    for (int i = 0; i < 4; i++) {
        Serial.printf("M%d | Kp:%5.2f Ki:%4.2f Kd:%4.2f | Fric:%.2f/%.2f Nm | Kt:%.2f | I_cal:(x%.2f, off %.3f)\n",
                      i + 1, joints[i].Kp_ang, joints[i].Ki_ang, joints[i].Kd_ang,
                      joints[i].fric_up_tau, joints[i].fric_down_tau,
                      joints[i].kt_eff, joints[i].i_scale, joints[i].i_offset);
    }
    Serial.printf("Lazo de corriente: %s\n", _use_current_loop ? "ACTIVO" : "FEEDFORWARD (LAZO ABIERTO)");
}

// ============================================================================
// COMANDOS DE MOVIMIENTO
// ============================================================================
void ControlManager::movMPWM(int id, float pwm, char dir) {
    setMotor(id, pwm, dir);
}

void ControlManager::movMPWMT(int id, float pwm, char dir, int ms) {
    if (!_sys || id < 0 || id >= _sys->getNumMotors()) return;
    if (dir == 'H' || dir == 'A' || dir == 'h' || dir == 'a') {
        ms = constrain(ms, 5, 2000);
        setMotor(id, pwm, dir);
        delay(ms);
        setMotor(id, 0.0f, 'S');
        _sys->saveAllPositionsNow();
    }
}

bool ControlManager::movA(float q1, float q2, float q3, float q4, float speed_deg_s) {
    float target_rad[4] = { q1, q2, q3, q4 };
    float max_diff = 0.0f;

    for (int i = 0; i < 4; i++) {
        if (!P4_MOTOR_ENABLED[i]) {
            start_Q[i]        = sensor_q[i];
            final_target_Q[i] = sensor_q[i];
            joints[i].settled = true;
            continue;
        }
        if (target_rad[i] < _min_angles[i] || target_rad[i] > _max_angles[i]) return false;
        float diff = std::abs(target_rad[i] - sensor_q[i]);
        max_diff   = std::max(max_diff, diff);
    }

    const bool isLiveJog = (max_diff <= 12.0f * DEG2RAD);

    for (int i = 0; i < 4; i++) {
        if (!P4_MOTOR_ENABLED[i]) continue;
        start_Q[i]        = sensor_q[i];
        final_target_Q[i] = target_rad[i];
        float diff        = std::abs(final_target_Q[i] - sensor_q[i]);
        joints[i].settled = (diff <= _pos_tol_rad);
    }

    if (isLiveJog) {
        if (traj_space != 'Q') resetIntegrators(-1);
        traj_space           = 'Q';
        traj_duration        = 0.0f;
        traj_time            = 0.0f;
        enable_interpolation = false;
    } else {
        resetIntegrators(-1);
        float speed_rad_s    = constrain(speed_deg_s * DEG2RAD, 0.02f, _max_vel_rad);
        traj_duration        = std::max(0.1f, (max_diff * profilePeakFactor(traj_profile)) / speed_rad_s);
        traj_space           = 'Q';
        traj_time            = 0.0f;
        enable_interpolation = true;
    }
    return true;
}

bool ControlManager::movJ(float x, float y, float z, float speed_mm_s, bool elbowUp) {
    float th1, th2, th3;
    if (!_kinematic->pos2Angle(x, y, z, th1, th2, th3, 0.0f, elbowUp)) return false;

    float target_rad[4] = { th1 * DEG2RAD, th2 * DEG2RAD, th3 * DEG2RAD, 0.0f };
    for (int i = 0; i < 4; i++) {
        if (target_rad[i] < _min_angles[i] || target_rad[i] > _max_angles[i]) return false;
    }

    Kinematic::Matrix4f T;
    _kinematic->angle2Pos(sensor_q[0] * RAD2DEG, sensor_q[1] * RAD2DEG,
                          sensor_q[2] * RAD2DEG, sensor_q[3] * RAD2DEG, T);

    float dist     = (Eigen::Vector3f(x, y, z) - Eigen::Vector3f(T(0, 3), T(1, 3), T(2, 3))).norm();
    float max_diff = 0.0f;
    for (int i = 0; i < 4; i++) {
        start_Q[i]        = sensor_q[i];
        final_target_Q[i] = target_rad[i];
        float diff        = std::abs(target_rad[i] - sensor_q[i]);
        joints[i].settled = (diff <= _pos_tol_rad);
        max_diff          = std::max(max_diff, diff);
    }

    resetIntegrators(-1);
    float peak           = profilePeakFactor(traj_profile);
    traj_duration        = std::max(0.1f, std::max((dist * peak) / std::max(1.0f, speed_mm_s),
                                                   (max_diff * peak) / _max_vel_rad));
    traj_space           = 'Q';
    traj_time            = 0.0f;
    enable_interpolation = true;
    return true;
}

bool ControlManager::movJ(float x, float y, float z, float speed_mm_s, float phi_rad, bool elbowUp) {
    float th1, th2, th3, th4;
    if (!_kinematic->pos2Angle(x, y, z, th1, th2, th3, th4, phi_rad * RAD2DEG, elbowUp)) return false;

    float target_rad[4] = { th1 * DEG2RAD, th2 * DEG2RAD, th3 * DEG2RAD, th4 * DEG2RAD };
    for (int i = 0; i < 4; i++) {
        if (target_rad[i] < _min_angles[i] || target_rad[i] > _max_angles[i]) return false;
    }

    Kinematic::Matrix4f T;
    _kinematic->angle2Pos(sensor_q[0] * RAD2DEG, sensor_q[1] * RAD2DEG,
                          sensor_q[2] * RAD2DEG, sensor_q[3] * RAD2DEG, T);

    float dist     = (Eigen::Vector3f(x, y, z) - Eigen::Vector3f(T(0, 3), T(1, 3), T(2, 3))).norm();
    float max_diff = 0.0f;
    for (int i = 0; i < 4; i++) {
        start_Q[i]        = sensor_q[i];
        final_target_Q[i] = target_rad[i];
        float diff        = std::abs(target_rad[i] - sensor_q[i]);
        joints[i].settled = (diff <= _pos_tol_rad);
        max_diff          = std::max(max_diff, diff);
    }

    resetIntegrators(-1);
    float peak           = profilePeakFactor(traj_profile);
    traj_duration        = std::max(0.1f, std::max((dist * peak) / std::max(1.0f, speed_mm_s),
                                                   (max_diff * peak) / _max_vel_rad));
    traj_space           = 'Q';
    traj_time            = 0.0f;
    enable_interpolation = true;
    return true;
}

bool ControlManager::movLJc(float x, float y, float z, float speed_mm_s) {
    Kinematic::Matrix4f T;
    _kinematic->angle2Pos(sensor_q[0] * RAD2DEG, sensor_q[1] * RAD2DEG,
                          sensor_q[2] * RAD2DEG, sensor_q[3] * RAD2DEG, T);
    start_XYZ        << T(0, 3), T(1, 3), T(2, 3);
    final_target_XYZ << x, y, z;

    resetIntegrators(-1);
    for (int i = 0; i < 4; i++) joints[i].settled = false;
    float dist           = (final_target_XYZ - start_XYZ).norm();
    traj_duration        = std::max(0.1f, (dist * profilePeakFactor(traj_profile)) / std::max(1.0f, speed_mm_s));
    traj_space           = 'C';
    control_mode         = 0;
    traj_time            = 0.0f;
    enable_interpolation = true;
    return true;
}

bool ControlManager::movLJc(float x, float y, float z, float speed_mm_s, float phi_rad) {
    Kinematic::Matrix4f T;
    _kinematic->angle2Pos(sensor_q[0] * RAD2DEG, sensor_q[1] * RAD2DEG,
                          sensor_q[2] * RAD2DEG, sensor_q[3] * RAD2DEG, T);
    start_XYZ        << T(0, 3), T(1, 3), T(2, 3);
    final_target_XYZ << x, y, z;
    start_Phi         = sensor_q[1] + sensor_q[2] + sensor_q[3];
    final_target_Phi  = phi_rad;

    resetIntegrators(-1);
    for (int i = 0; i < 4; i++) joints[i].settled = false;
    float dist           = (final_target_XYZ - start_XYZ).norm();
    traj_duration        = std::max(0.1f, (dist * profilePeakFactor(traj_profile)) / std::max(1.0f, speed_mm_s));
    traj_space           = 'C';
    control_mode         = 1;
    traj_time            = 0.0f;
    enable_interpolation = true;
    return true;
}

bool ControlManager::movL(float x, float y, float z, float speed_mm_s, bool elbowUp) {
    float th1, th2, th3;
    if (!_kinematic->pos2Angle(x, y, z, th1, th2, th3, 0.0f, elbowUp)) return false;

    Kinematic::Matrix4f T;
    _kinematic->angle2Pos(sensor_q[0] * RAD2DEG, sensor_q[1] * RAD2DEG,
                          sensor_q[2] * RAD2DEG, sensor_q[3] * RAD2DEG, T);
    start_XYZ        << T(0, 3), T(1, 3), T(2, 3);
    final_target_XYZ << x, y, z;

    resetIntegrators(-1);
    for (int i = 0; i < 4; i++) joints[i].settled = false;
    float dist           = (final_target_XYZ - start_XYZ).norm();
    traj_elbow_up        = elbowUp;
    traj_duration        = std::max(0.1f, (dist * profilePeakFactor(traj_profile)) / std::max(1.0f, speed_mm_s));
    traj_space           = 'L';
    control_mode         = 0;
    traj_time            = 0.0f;
    enable_interpolation = true;
    return true;
}

bool ControlManager::movL(float x, float y, float z, float speed_mm_s, float phi_rad, bool elbowUp) {
    float th1, th2, th3, th4;
    if (!_kinematic->pos2Angle(x, y, z, th1, th2, th3, th4, phi_rad * RAD2DEG, elbowUp)) return false;

    Kinematic::Matrix4f T;
    _kinematic->angle2Pos(sensor_q[0] * RAD2DEG, sensor_q[1] * RAD2DEG,
                          sensor_q[2] * RAD2DEG, sensor_q[3] * RAD2DEG, T);
    start_XYZ        << T(0, 3), T(1, 3), T(2, 3);
    final_target_XYZ << x, y, z;
    start_Phi         = sensor_q[1] + sensor_q[2] + sensor_q[3];
    final_target_Phi  = phi_rad;

    resetIntegrators(-1);
    for (int i = 0; i < 4; i++) joints[i].settled = false;
    float dist           = (final_target_XYZ - start_XYZ).norm();
    traj_elbow_up        = elbowUp;
    traj_duration        = std::max(0.1f, (dist * profilePeakFactor(traj_profile)) / std::max(1.0f, speed_mm_s));
    traj_space           = 'L';
    control_mode         = 1;
    traj_time            = 0.0f;
    enable_interpolation = true;
    return true;
}

bool ControlManager::movC(float x_via, float y_via, float z_via,
                          float x_end, float y_end, float z_end,
                          float speed_mm_s, bool elbowUp) {
    float t1, t2, t3;
    if (!_kinematic->pos2Angle(x_via, y_via, z_via, t1, t2, t3, 0.0f, elbowUp) ||
        !_kinematic->pos2Angle(x_end, y_end, z_end, t1, t2, t3, 0.0f, elbowUp)) return false;

    Kinematic::Matrix4f T;
    _kinematic->angle2Pos(sensor_q[0] * RAD2DEG, sensor_q[1] * RAD2DEG,
                          sensor_q[2] * RAD2DEG, sensor_q[3] * RAD2DEG, T);
    start_XYZ << T(0, 3), T(1, 3), T(2, 3);
    Eigen::Vector3f via(x_via, y_via, z_via);
    final_target_XYZ << x_end, y_end, z_end;

    if (!setupCircleMath(start_XYZ, via, final_target_XYZ)) return false;

    resetIntegrators(-1);
    for (int i = 0; i < 4; i++) joints[i].settled = false;
    float arc_len        = circ_radius * circ_total_angle;
    traj_elbow_up        = elbowUp;
    traj_duration        = std::max(0.1f, (arc_len * profilePeakFactor(traj_profile)) / std::max(1.0f, speed_mm_s));
    traj_space           = 'O';
    control_mode         = 0;
    traj_time            = 0.0f;
    enable_interpolation = true;
    return true;
}

bool ControlManager::movC(float x_via, float y_via, float z_via,
                          float x_end, float y_end, float z_end,
                          float speed_mm_s, float phi_rad, bool elbowUp) {
    float t1, t2, t3, t4;
    float p_deg = phi_rad * RAD2DEG;
    if (!_kinematic->pos2Angle(x_via, y_via, z_via, t1, t2, t3, t4, p_deg, elbowUp) ||
        !_kinematic->pos2Angle(x_end, y_end, z_end, t1, t2, t3, t4, p_deg, elbowUp)) return false;

    Kinematic::Matrix4f T;
    _kinematic->angle2Pos(sensor_q[0] * RAD2DEG, sensor_q[1] * RAD2DEG,
                          sensor_q[2] * RAD2DEG, sensor_q[3] * RAD2DEG, T);
    start_XYZ << T(0, 3), T(1, 3), T(2, 3);
    Eigen::Vector3f via(x_via, y_via, z_via);
    final_target_XYZ << x_end, y_end, z_end;

    if (!setupCircleMath(start_XYZ, via, final_target_XYZ)) return false;

    start_Phi        = sensor_q[1] + sensor_q[2] + sensor_q[3];
    final_target_Phi = phi_rad;
    resetIntegrators(-1);
    for (int i = 0; i < 4; i++) joints[i].settled = false;
    float arc_len        = circ_radius * circ_total_angle;
    traj_elbow_up        = elbowUp;
    traj_duration        = std::max(0.1f, (arc_len * profilePeakFactor(traj_profile)) / std::max(1.0f, speed_mm_s));
    traj_space           = 'O';
    control_mode         = 1;
    traj_time            = 0.0f;
    enable_interpolation = true;
    return true;
}

bool ControlManager::movCJc(float x_via, float y_via, float z_via,
                            float x_end, float y_end, float z_end,
                            float speed_mm_s) {
    Kinematic::Matrix4f T;
    _kinematic->angle2Pos(sensor_q[0] * RAD2DEG, sensor_q[1] * RAD2DEG,
                          sensor_q[2] * RAD2DEG, sensor_q[3] * RAD2DEG, T);
    start_XYZ << T(0, 3), T(1, 3), T(2, 3);
    Eigen::Vector3f via(x_via, y_via, z_via);
    final_target_XYZ << x_end, y_end, z_end;

    if (!setupCircleMath(start_XYZ, via, final_target_XYZ)) return false;

    resetIntegrators(-1);
    for (int i = 0; i < 4; i++) joints[i].settled = false;
    float arc_len        = circ_radius * circ_total_angle;
    traj_duration        = std::max(0.1f, (arc_len * profilePeakFactor(traj_profile)) / std::max(1.0f, speed_mm_s));
    traj_space           = 'D';
    control_mode         = 0;
    traj_time            = 0.0f;
    enable_interpolation = true;
    return true;
}

bool ControlManager::movCJc(float x_via, float y_via, float z_via,
                            float x_end, float y_end, float z_end,
                            float speed_mm_s, float phi_rad) {
    Kinematic::Matrix4f T;
    _kinematic->angle2Pos(sensor_q[0] * RAD2DEG, sensor_q[1] * RAD2DEG,
                          sensor_q[2] * RAD2DEG, sensor_q[3] * RAD2DEG, T);
    start_XYZ << T(0, 3), T(1, 3), T(2, 3);
    Eigen::Vector3f via(x_via, y_via, z_via);
    final_target_XYZ << x_end, y_end, z_end;

    if (!setupCircleMath(start_XYZ, via, final_target_XYZ)) return false;

    start_Phi        = sensor_q[1] + sensor_q[2] + sensor_q[3];
    final_target_Phi = phi_rad;
    resetIntegrators(-1);
    for (int i = 0; i < 4; i++) joints[i].settled = false;
    float arc_len        = circ_radius * circ_total_angle;
    traj_duration        = std::max(0.1f, (arc_len * profilePeakFactor(traj_profile)) / std::max(1.0f, speed_mm_s));
    traj_space           = 'D';
    control_mode         = 1;
    traj_time            = 0.0f;
    enable_interpolation = true;
    return true;
}

bool ControlManager::movZ(float z, float speed_mm_s, float phi_rad) {
    Kinematic::Matrix4f T;
    _kinematic->angle2Pos(sensor_q[0] * RAD2DEG, sensor_q[1] * RAD2DEG,
                          sensor_q[2] * RAD2DEG, sensor_q[3] * RAD2DEG, T);
    return movL(T(0, 3), T(1, 3), z, speed_mm_s, phi_rad);
}

bool ControlManager::movZJc(float z, float speed_mm_s, float phi_rad) {
    Kinematic::Matrix4f T;
    _kinematic->angle2Pos(sensor_q[0] * RAD2DEG, sensor_q[1] * RAD2DEG,
                          sensor_q[2] * RAD2DEG, sensor_q[3] * RAD2DEG, T);
    return movLJc(T(0, 3), T(1, 3), z, speed_mm_s, phi_rad);
}

bool ControlManager::homZ(float speed_deg_s) {
    return movA(_home_z_rad[0], _home_z_rad[1], _home_z_rad[2], _home_z_rad[3], speed_deg_s);
}

bool ControlManager::hom(float speed_deg_s) {
    return movA(_home_q_rad[0], _home_q_rad[1], _home_q_rad[2], _home_q_rad[3], speed_deg_s);
}