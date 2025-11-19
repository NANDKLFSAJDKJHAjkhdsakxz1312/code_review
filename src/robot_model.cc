#include "robot_model.h"
#include <iostream>
#include <iomanip>

namespace controller
{
    // 构造函数
    RobotModel::RobotModel()
    {
        // clang-format off
        RPY_ << 1,-1, 0,
                1, 2, 0,
                1, 2, 1,
                2,-1, 0,
                0, 1, 0,
                2,-1, 0,
               -1, 0, 0;

        // RPY_ << 0, 1, 0,
        //         0, 0, 0,
        //         0, 0, 0,
        //         0, 0, 0,
        //         0, 0, 0,
        //         0, 0, 0,
        //         0, 0, 0;

        XYZ_ <<     0, -0.095,     0,
                    0,      0,     0,
                    0,      0,     0,
                    0,      0, 0.360,
                    0,      0,     0,
                    0,      0, 0.288,
                0.062,      0,     0;
        
        for (int i = 0; i < 7; ++i)
        {
            // 将欧拉角转换为弧度 (1 = 90度 = π/2)
            double roll = RPY_(i, 0) * M_PI / 2.0;  // X轴旋转
            double pitch = RPY_(i, 1) * M_PI / 2.0; // Y轴旋转
            double yaw = RPY_(i, 2) * M_PI / 2.0;   // Z轴旋转

            // if (i == 0)
            // {
            //     printf("roll0:%.3f, pitch0:%.3f, yaw0:%.3f\n", roll, pitch, yaw);
            // }

            // ZYX顺序的欧拉角转旋转矩阵
            Eigen::Matrix3d rotation = (
                Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())
                ).toRotationMatrix();

            // 创建4x4齐次变换矩阵
            T_[i] = Eigen::Matrix4d::Identity();
            T_[i].block<3, 3>(0, 0) = rotation;    // 旋转部分
            T_[i].block<3, 1>(0, 3) = XYZ_.row(i); // 平移部分
        }
        // clang-format on
    }

    void RobotModel::setModelParam(std::array<double, 7> m, std::array<double, 7> rx)
    {
        printf("setModelParam\n");
        m_ = m;
        for(int i = 0; i < 7; ++i)
        {
            r_.at(i) = Eigen::Vector3d(rx.at(i), 0, 0);
        }
    }

    // 1.更新变换矩阵
    void RobotModel::updateJoints(const std::array<double, 7> &q)
    {
        q_ = q;
        for (int i = 0; i < 7; ++i)
        {
            // clang-format off
            Rzq_[i] << 
                std::cos(q_[i]), -std::sin(q_[i]), 0, 0,
                std::sin(q_[i]),  std::cos(q_[i]), 0, 0,
                0,                0,               1, 0,
                0,                0,               0, 1;
        }
        for (int i = 0; i < 7; ++i)
        {
            // clang-format on
            if (i == 0)
            {
                T_base_to_joint_origin_[i] = T_[i];
            }
            else
            {
                T_base_to_joint_origin_[i] = T_base_to_joint_origin_[i - 1] * Rzq_[i - 1] * T_[i];
                // if (i == 1)
                // {
                //     std::cout << "T_base_to_joint_origin_[i]:"
                //               << i << ":\n"
                //               << T_base_to_joint_origin_[i] << std::endl;
                // }
            }
        }
    }

    // 3.获取Z轴旋转轴的夹角
    const double RobotModel::getJointZAxisIntersectionAngle(int32_t joint_idx)
    {
        if (joint_idx < 0 || joint_idx >= 7)
        {
            throw std::out_of_range("Joint index out of range");
        }

        // 获取关节i在基坐标系下的变换矩阵
        Eigen::Matrix4d T_0_i = T_base_to_joint_origin_.at(joint_idx);

        // 提取关节i的z轴方向向量（变换矩阵的第三列）
        Eigen::Vector3d z_i = T_0_i.block<3, 1>(0, 2);

        // 基坐标系的z轴方向
        Eigen::Vector3d z_0(0, 0, 1);

        // 计算两个向量之间的夹角
        double dot_product = z_i.dot(z_0);
        double cos_angle = dot_product; // 因为两个向量都是单位向量

        // 处理浮点误差
        cos_angle = std::clamp(cos_angle, -1.0, 1.0);

        // 返回夹角（弧度）
        return std::acos(cos_angle);
    }

    double RobotModel::getJointGravityTorque(int32_t joint_idx)
    {
        double tau_g = 0.0;

        // 关节 joint_idx 在基坐标系中的位置和方向
        const Eigen::Matrix4d T_0_joint = T_base_to_joint_origin_.at(joint_idx) * Rzq_[joint_idx];
        const Eigen::Matrix3d R_0_to_joint = T_0_joint.block<3, 3>(0, 0);
        const Eigen::Vector3d p_0_to_joint = T_0_joint.block<3, 1>(0, 3);

        // std::cout << "T_0_joint:\n"
        //           << T_0_joint << ":\n";

        const Eigen::Vector3d z_0_to_joint = R_0_to_joint * Eigen::Vector3d(0, 0, 1);

        const Eigen::Vector3d g0(0, 0, -9.81);

        for (int link_i = joint_idx; link_i < 7; ++link_i) // 只考虑受影响的连杆
        {
            // 计算第 link_i 个质心在基坐标系中的位置
            const Eigen::Matrix4d T_0_link = T_base_to_joint_origin_.at(link_i) * Rzq_[link_i];
            const Eigen::Matrix3d R_0_to_link = T_0_link.block<3, 3>(0, 0);
            const Eigen::Vector3d p_0_to_link = T_0_link.block<3, 1>(0, 3);

            const Eigen::Vector3d p_0_to_ci = p_0_to_link + R_0_to_link * r_.at(link_i);

            // 关节 joint_idx 运动对质心 link_i 速度的影响
            const Eigen::Vector3d Jv_ij = z_0_to_joint.cross(p_0_to_ci - p_0_to_joint);

            // 累加重力贡献
            const double tau_add = m_[link_i] * g0.dot(Jv_ij);

            // std::cout << "link: " << link_i + 1 << "\t\ttau_add: " << tau_add << "\n";
            // if (link_i == 1)
            // {
            //     std::cout << std::fixed << std::setprecision(4);
            //     std::cout << "\n";
            //     std::cout << "z_0_to_joint:\t" << z_0_to_joint.transpose() << "\t YES\n";
            //     std::cout << "p_0_to_joint:\t" << p_0_to_joint.transpose() << "\t YES\n";
            //     std::cout << "p_0_to_ci:\t" << p_0_to_ci.transpose() << "\t YES\n";

            //     std::cout << "tau_add:\t\t" << tau_add << "\t \n";
            //     std::cout << "Jv_ij:\t\t" << Jv_ij.transpose() << "\t \n";
            //     std::cout << "m_[1]:\t\t" << m_[link_i] << "\nr_[1]:\t\t" << r_.at(link_i).transpose() << "\n\n";
            // }
            tau_g += tau_add;
        }

        return -tau_g;
    }

} // namespace controller