#include "Kinematic.h"
#include <cmath>

namespace {
constexpr float DEG2RAD = static_cast<float>(PI) / 180.0f;
constexpr float RAD2DEG = 180.0f / static_cast<float>(PI);
}

Kinematic::Kinematic(float _l1, float _l2, float _l3,
                     float _w1, float _w2, float _w3,
                     float _l4, float _w4)
    : l1(_l1), l2(_l2), l3(_l3), l4(_l4),
      w1(_w1), w2(_w2), w3(_w3), w4(_w4) {}

bool Kinematic::pos2Angle(float x, float y, float z,
                          float &th1, float &th2, float &th3,
                          float theta4_in, bool elbowUp) {
    float W       = w2 + w3 + w4;
    float r_xy_sq = (x * x) + (y * y);
    if (r_xy_sq < (W * W)) return false;

    float raiz_w = sqrtf(r_xy_sq - (W * W));
    float t1     = atan2f(y, x) + atan2f(W, raiz_w);

    float zRel = z - l1;
    float R    = (x * cosf(t1)) + (y * sinf(t1)) - w1;

    float theta4_rad = theta4_in * DEG2RAD;
    float L_virt     = sqrtf((l3 * l3) + (l4 * l4) + (2.0f * l3 * l4 * cosf(theta4_rad)));
    float D          = ((R * R) + (zRel * zRel) - (l2 * l2) - (L_virt * L_virt)) / (2.0f * l2 * L_virt);
    if (std::abs(D) > 1.0f) return false;

    float elbowSign = elbowUp ? -1.0f : 1.0f;
    float gamma     = atan2f(elbowSign * sqrtf(std::max(0.0f, 1.0f - (D * D))), D);
    float beta      = atan2f(l4 * sinf(theta4_rad), l3 + l4 * cosf(theta4_rad));

    float t3 = gamma - beta;
    float t2 = atan2f(zRel, R) - atan2f(L_virt * sinf(gamma), l2 + L_virt * cosf(gamma));

    th1 = t1 * RAD2DEG;
    th2 = t2 * RAD2DEG;
    th3 = t3 * RAD2DEG;
    return true;
}

bool Kinematic::pos2Angle(float x, float y, float z,
                          float &th1, float &th2, float &th3, float &th4,
                          float phi_val, bool elbowUp) {
    float W       = w2 + w3 + w4;
    float r_xy_sq = (x * x) + (y * y);
    if (r_xy_sq < (W * W)) return false;

    float raiz_w = sqrtf(r_xy_sq - (W * W));
    float t1     = atan2f(y, x) + atan2f(W, raiz_w);

    float zRel    = z - l1;
    float R       = (x * cosf(t1)) + (y * sinf(t1)) - w1;
    float phi_rad = phi_val * DEG2RAD;
    float Rj      = R - l4 * cosf(phi_rad);
    float zj      = zRel - l4 * sinf(phi_rad);

    float D = ((Rj * Rj) + (zj * zj) - (l2 * l2) - (l3 * l3)) / (2.0f * l2 * l3);
    if (std::abs(D) > 1.0f) return false;

    float elbowSign = elbowUp ? -1.0f : 1.0f;
    float t3        = atan2f(elbowSign * sqrtf(std::max(0.0f, 1.0f - (D * D))), D);
    float t2        = atan2f(zj, Rj) - atan2f(l3 * sinf(t3), l2 + l3 * cosf(t3));
    float t4_rad    = phi_rad - (t2 + t3);

    th1 = t1 * RAD2DEG;
    th2 = t2 * RAD2DEG;
    th3 = t3 * RAD2DEG;
    th4 = atan2f(sinf(t4_rad), cosf(t4_rad)) * RAD2DEG;
    return true;
}

bool Kinematic::angle2Pos(float theta1, float theta2, float theta3, float theta4_val, Matrix4f &resMatrix) {
    float t1 = theta1     * DEG2RAD;
    float t2 = theta2     * DEG2RAD;
    float t3 = theta3     * DEG2RAD;
    float t4 = theta4_val * DEG2RAD;

    Matrix4f m1 = getDH(t1, static_cast<float>(PI) * 0.5f, l1, w1);
    Matrix4f m2 = getDH(t2, 0.0f, w2, l2);
    Matrix4f m3 = getDH(t3, 0.0f, w3, l3);
    Matrix4f m4 = getDH(t4, 0.0f, w4, l4);
    resMatrix   = m1 * m2 * m3 * m4;
    return true;
}

Kinematic::Matrix3x4f Kinematic::Jacobian3x4(float th1, float th2, float th3, float th4) {
    float t1 = th1 * DEG2RAD;
    float t2 = th2 * DEG2RAD;
    float t3 = th3 * DEG2RAD;
    float t4 = th4 * DEG2RAD;

    float s1 = sinf(t1), c1 = cosf(t1);
    float s2 = sinf(t2), c2 = cosf(t2);
    float s23 = sinf(t2 + t3), c23 = cosf(t2 + t3);
    float s234 = sinf(t2 + t3 + t4), c234 = cosf(t2 + t3 + t4);

    float W = w2 + w3 + w4;
    float R = l2 * c2 + l3 * c23 + l4 * c234;

    float X = (R + w1) * c1 + W * s1;
    float Y = (R + w1) * s1 - W * c1;

    float dR_dt2 = -l2 * s2 - l3 * s23 - l4 * s234;
    float dR_dt3 = -l3 * s23 - l4 * s234;
    float dR_dt4 = -l4 * s234;

    Matrix3x4f J;
    J(0, 0) = -Y;
    J(0, 1) = dR_dt2 * c1;
    J(0, 2) = dR_dt3 * c1;
    J(0, 3) = dR_dt4 * c1;

    J(1, 0) = X;
    J(1, 1) = dR_dt2 * s1;
    J(1, 2) = dR_dt3 * s1;
    J(1, 3) = dR_dt4 * s1;

    J(2, 0) = 0.0f;
    J(2, 1) = l2 * c2 + l3 * c23 + l4 * c234;
    J(2, 2) = l3 * c23 + l4 * c234;
    J(2, 3) = l4 * c234;
    return J;
}

Kinematic::Matrix4f Kinematic::Jacobian4x4(float th1, float th2, float th3, float th4) {
    Matrix4f J4x4;
    J4x4.topRows<3>() = Jacobian3x4(th1, th2, th3, th4);
    J4x4(3, 0) = 0.0f;
    J4x4(3, 1) = 1.0f;
    J4x4(3, 2) = 1.0f;
    J4x4(3, 3) = 1.0f;
    return J4x4;
}

Eigen::MatrixXf Kinematic::pseudoInverse(const Eigen::MatrixXf& M) {
    Eigen::JacobiSVD<Eigen::MatrixXf> svd(M, Eigen::ComputeThinU | Eigen::ComputeThinV);
    Eigen::VectorXf singularValues = svd.singularValues();
    Eigen::MatrixXf S_inv = Eigen::MatrixXf::Zero(M.cols(), M.rows());

    constexpr float tolerance = 1e-4f;
    for (int i = 0; i < singularValues.size(); ++i) {
        if (singularValues(i) > tolerance) {
            S_inv(i, i) = 1.0f / singularValues(i);
        }
    }
    return svd.matrixV() * S_inv * svd.matrixU().transpose();
}

Kinematic::Matrix4f Kinematic::getDH(float theta, float alpha, float d, float a) {
    Matrix4f MTH;
    float ct = cosf(theta), st = sinf(theta);
    float ca = cosf(alpha), sa = sinf(alpha);
    MTH << ct, -ca * st,  sa * st, a * ct,
           st,  ca * ct, -sa * ct, a * st,
           0,   sa,       ca,      d,
           0,   0,        0,       1;
    return MTH;
}
