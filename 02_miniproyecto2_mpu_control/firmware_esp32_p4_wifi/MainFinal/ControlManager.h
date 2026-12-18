#ifndef CONTROLMANAGER_H
#define CONTROLMANAGER_H

#include <Arduino.h>
#include <ArduinoEigenDense.h>
#include "Kinematic.h"
#include "SystemConfig.h"

struct IntegratorState {
    float I_prev = 0.0f;
    float e1     = 0.0f;
};

struct JointConfig {
    float min_angle_deg;
    float max_angle_deg;
    float Kp_ang;
    float Ki_ang;
    float Kd_ang;
    float tau_max;
    float fric_up_tau;
    float fric_down_tau;
    float kt_eff;
    float Kp_curr;
    float Ki_curr;
    float k_ff_r;
    float k_ff_emf;
    float i_max;
    float i_offset;
    float i_scale;
    float kf_sigma_a_sq;
};

struct ControlSystemConfig {
    uint32_t    dt_pos_us;
    uint32_t    dt_curr_us;
    uint32_t    dt_tune_us;
    float       max_vel_deg_s;
    float       max_pwm;
    float       soft_wall_margin_deg;
    float       pos_tol_deg;
    float       v_supply_nominal;
    bool        use_current_loop;
    char        traj_profile;
    float       tau_grav[4];
    float       Kp_cart_xyz[3];
    float       Kd_cart_xyz[3];
    float       Ki_cart_xyz[3];
    float       Kp_cart_phi;
    float       Kd_cart_phi;
    float       Kd_null;
    float       kf_Q_curr;
    float       kf_R_curr;
    float       home_q_deg[4];
    float       home_z_deg[4];
    JointConfig joints[4];
};

struct JointRuntime {
    // Parámetros activos
    float Kp_ang        = 10.0f;
    float Ki_ang        = 1.5f;
    float Kd_ang        = 1.2f;
    float tau_max       = 3.0f;
    float fric_up_tau   = 0.15f;
    float fric_down_tau = 0.15f;

    float kt_eff        = 1.4f;
    float Kp_curr       = 20.0f;
    float Ki_curr       = 80.0f;
    float k_ff_r        = 18.0f;
    float k_ff_emf      = 10.0f;
    float i_max         = 2.5f;
    float i_offset      = 0.0f;
    float i_scale       = 1.0f;

    // Variables de estado del lazo
    bool            settled  = true;
    float           tau_ref  = 0.0f;
    float           i_ref    = 0.0f;
    float           i_filt   = 0.0f;
    float           pwm_last = 0.0f;
    IntegratorState int_pos_state;
    IntegratorState int_curr_state;
};

class ControlManager {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

private:
    Kinematic*    _kinematic;
    SystemConfig* _sys;

    float* sensor_q        = nullptr;
    float* sensor_q_dot    = nullptr;
    float* sensor_i_meas   = nullptr;
    float* sensor_v_fuente = nullptr;

    // Filtro de Kalman (Posición/Velocidad CWNA + Corriente 1D)
    Eigen::Vector2f _x_est[4];
    Eigen::Matrix2f _P_cov[4];
    float           _R_pos[4]      = { 1e-6f, 1e-6f, 1e-6f, 1e-6f };
    float           _sigma_a_sq[4] = { 15.0f, 12.0f, 15.0f, 15.0f };
    bool            _kf_init[4]    = { false, false, false, false };

    float _i_est[4]  = { 0.0f, 0.0f, 0.0f, 0.0f };
    float _P_curr[4] = { 0.1f, 0.1f, 0.1f, 0.1f };
    float _Q_curr    = 0.04f;
    float _R_curr    = 0.09f;

    // Constantes del controlador
    uint32_t _dt_pos_us;
    uint32_t _dt_curr_us;
    uint32_t _dt_tune_us;

    float _max_vel_rad;
    float _max_pwm;
    float _soft_wall_margin_rad;
    float _pos_tol_rad;
    float _v_supply;
    bool  _use_current_loop;

    float _tau_grav[4];
    float _min_angles[4];
    float _max_angles[4];
    float _home_q_rad[4];
    float _home_z_rad[4];

    // Ganancias del controlador Cartesiano por Jacobiano (SI)
    Eigen::Vector3f _Kp_cart_xyz;
    Eigen::Vector3f _Kd_cart_xyz;
    Eigen::Vector3f _Ki_cart_xyz;
    float           _Kp_cart_phi;
    float           _Kd_cart_phi;
    float           _Kd_null;
    IntegratorState _int_cart_xyz[3];

    // Estado de trayectorias y lazos
    JointRuntime  joints[4];
    char          traj_space           = 'S';
    bool          enable_interpolation = false;
    int           control_mode         = 0;
    bool          traj_elbow_up        = true;
    char          traj_profile         = 'i';
    float         traj_duration        = 0.0f;
    float         traj_time            = 0.0f;

    unsigned long last_time_tune = 0;
    unsigned long last_time_pos  = 0;
    unsigned long last_time_curr = 0;

    float start_Q[4]        = { 0.0f, 0.0f, 0.0f, 0.0f };
    float final_target_Q[4] = { 0.0f, 0.0f, 0.0f, 0.0f };

    // Modo Jog continuo por velocidad (JV)
    float         jog_vel_rad[4]  = { 0.0f, 0.0f, 0.0f, 0.0f };
    float         jog_q_ref[4]    = { 0.0f, 0.0f, 0.0f, 0.0f };
    unsigned long last_jog_cmd_ms = 0;

    Eigen::Vector3f start_XYZ           = Eigen::Vector3f::Zero();
    Eigen::Vector3f final_target_XYZ    = Eigen::Vector3f::Zero();
    float           start_Phi           = 0.0f;
    float           final_target_Phi    = 0.0f;
    float           start_Theta4        = 0.0f;
    float           final_target_Theta4 = 0.0f;

    // Geometría circular
    Eigen::Vector3f circ_center      = Eigen::Vector3f::Zero();
    Eigen::Vector3f circ_vx          = Eigen::Vector3f::UnitX();
    Eigen::Vector3f circ_vy          = Eigen::Vector3f::UnitY();
    float           circ_radius      = 0.0f;
    float           circ_total_angle = 0.0f;

    // Estado de AutoTune
    bool  is_tuning      = false;
    int   _tune_state    = 0;
    int   _tune_last     = -1;
    int   _tune_motor    = 0;
    float _tune_timer    = 0.0f;
    float _tune_pwm      = 0.0f;
    float _tune_fric_up  = 0.0f;
    float _tune_fric_dn  = 0.0f;
    float _tune_peak_vel = 0.0f;

    // Métodos internos
    void  applySafeActuation(int id, float pwm_signed);
    void  applyVirtualWalls();
    void  resetIntegrators(int id = -1);
    float updateCurrentKalman(int id, float i_raw_signed);

    bool  AngleTorqueLoop(float dt);
    bool  VelocityJogLoop(float dt);
    bool  CartesianTorqueLoop(float dt);
    bool  TorqueCurrentLoop(float dt);
    void  AutoTuneLoop(float dt);

    bool  integrateTrapezoidal(float current_err, IntegratorState &st, float dt, float limit, float &result);
    float computeGravityTorque(int id, const float* q) const;
    float computeFrictionTorque(int id, float vel_ref, float dir_hint) const;
    float evaluateProfile(char profile, float tau) const;
    float evaluateVelocityProfile(char profile, float tau, float duration) const;
    bool  setupCircleMath(Eigen::Vector3f P1, Eigen::Vector3f P2, Eigen::Vector3f P3);

public:
    ControlManager(Kinematic* kinPtr, SystemConfig* sysPtr, const ControlSystemConfig& cfg);

    bool joinSensors(float* q_ptr, float* q_dot_ptr, float* i_meas_ptr, float* v_fuente_ptr = nullptr);
    void updateSensors(float dt);
    void updateVelocityKalman(int id, float z_measured, float dt);
    void resetKalman(int id = -1);

    // Seguridad y control manual
    bool angleLimits(int id = -1) const;
    void setMotor(int id, float pwm, char dir);
    void movMPWM(int id, float pwm, char dir);
    void movMPWMT(int id, float pwm, char dir, int ms);
    void zeroJoint(int id);
    void stopRobot();
    void setJogVelocity(float v1_deg_s, float v2_deg_s, float v3_deg_s, float v4_deg_s);

    // Lazo maestro en cascada
    bool CascadeControl();

    // Calibración de corriente IPROPI y ganancias
    void calibrateCurrentSensors(int samples = 64);
    void setCurrentCalibration(int id, float scale, float offset);
    void setCurrentLoopEnabled(bool enabled);
    bool isCurrentLoopEnabled() const { return _use_current_loop; }

    void startAutoTune();
    void setGains(int id, float kp, float ki, float fup, float fdown);
    void loadAllGains();
    void printGains() const;

    // Diagnóstico rápido
    float getTorqueRef(int id) const  { return (id >= 0 && id < 4) ? joints[id].tau_ref : 0.0f; }
    float getCurrentRef(int id) const { return (id >= 0 && id < 4) ? joints[id].i_ref   : 0.0f; }

    // Movimientos básicos (PID Ángulo -> Torque)
    bool movA(float q1, float q2, float q3, float q4, float speed_deg_s);
    bool movJ(float x, float y, float z, float speed_mm_s, bool elbowUp = true);
    bool movJ(float x, float y, float z, float speed_mm_s, float phi_rad, bool elbowUp = true);
    bool movL(float x, float y, float z, float speed_mm_s, bool elbowUp = true);
    bool movL(float x, float y, float z, float speed_mm_s, float phi_rad, bool elbowUp = true);
    bool movC(float x_via, float y_via, float z_via, float x_end, float y_end, float z_end, float speed_mm_s, bool elbowUp = true);
    bool movC(float x_via, float y_via, float z_via, float x_end, float y_end, float z_end, float speed_mm_s, float phi_rad, bool elbowUp = true);
    bool movZ(float z, float speed_mm_s, float phi_rad);
    bool homZ(float speed_deg_s = 30.0f);
    bool hom(float speed_deg_s = 30.0f);

    // Movimientos Cartesianos por Jacobiano (Posición -> Torque J^T)
    bool movLJc(float x, float y, float z, float speed_mm_s);
    bool movLJc(float x, float y, float z, float speed_mm_s, float phi_rad);
    bool movCJc(float x_via, float y_via, float z_via, float x_end, float y_end, float z_end, float speed_mm_s);
    bool movCJc(float x_via, float y_via, float z_via, float x_end, float y_end, float z_end, float speed_mm_s, float phi_rad);
    bool movZJc(float z, float speed_mm_s, float phi_rad);
};

#endif