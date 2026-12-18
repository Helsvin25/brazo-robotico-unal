#ifndef KINEMATIC_H
#define KINEMATIC_H

#include <Arduino.h>
#include <ArduinoEigenDense.h>

#ifndef PI
#define PI 3.14159265358979323846
#endif

class Kinematic {
private:
    float l1, l2, l3, l4;
    float w1, w2, w3, w4;

public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    using Matrix4f   = Eigen::Matrix4f;
    using Matrix3x4f = Eigen::Matrix<float, 3, 4>;

    Kinematic(float _l1, float _l2, float _l3,
              float _w1, float _w2, float _w3,
              float _l4, float _w4);

    bool pos2Angle(float x, float y, float z,
                   float &th1, float &th2, float &th3,
                   float theta4_in = 0.0f, bool elbowUp = true);

    bool pos2Angle(float x, float y, float z,
                   float &th1, float &th2, float &th3, float &th4,
                   float phi_in, bool elbowUp = true);

    bool angle2Pos(float theta1, float theta2, float theta3, float theta4, Matrix4f &resMatrix);

    Matrix3x4f Jacobian3x4(float th1, float th2, float th3, float th4);
    Matrix4f   Jacobian4x4(float th1, float th2, float th3, float th4);
    Eigen::MatrixXf pseudoInverse(const Eigen::MatrixXf& M);

    Matrix4f getDH(float theta, float alpha, float d, float a);
};

#endif
