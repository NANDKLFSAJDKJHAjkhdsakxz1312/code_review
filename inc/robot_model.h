#pragma once
#include <Eigen/Dense>

namespace controller
{

    class RobotModel
    {
    public:
        RobotModel();
        ~RobotModel() = default;

        void setModelParam(std::array<double, 7> m, std::array<double, 7> rx);

        // 1.更新变换矩阵
        void updateJoints(const std::array<double, 7> &q);

        // 2.获取变换矩阵
        const Eigen::Matrix4d getJointPoseInWorld(int32_t joint_idx) const
        {
            return T_base_to_joint_origin_[joint_idx];
        };

        // 3.获取Z轴旋转轴的夹角
        const double getJointZAxisIntersectionAngle(int32_t joint_ind);

        // Eigen::Matrix<double, 7, 3> getJointVelocityJacobian(int32_t joint_idx);
        double getJointGravityTorque(int32_t joint_idx);


    private:
        std::array<Eigen::Matrix4d, 7> T_;

        std::array<Eigen::Matrix4d, 7> T_base_to_joint_origin_;

        std::array<Eigen::Matrix4d, 7> Rzq_;

        std::array<double, 7> q_;

        // URDF 参数
        Eigen::Matrix<double, 7, 3> RPY_;
        Eigen::Matrix<double, 7, 3> XYZ_;

        // 动力学参数
        std::array<double, 7> m_;          // 质量
        std::array<Eigen::Vector3d, 7> r_; // 质心
    };

} // namespace controller