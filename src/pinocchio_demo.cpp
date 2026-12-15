#include<iostream>
#include<string>
#include<vector>
#include<Eigen/Dense>

#include<pinocchio/parsers/urdf.hpp>
#include<pinocchio/multibody/joint/joint-free-flyer.hpp>

#include<pinocchio/algorithm/kinematics.hpp>
#include<pinocchio/algorithm/frames.hpp>
#include<pinocchio/algorithm/jacobian.hpp>
#include<pinocchio/algorithm/joint-configuration.hpp>

#include<pinocchio/algorithm/center-of-mass.hpp>
#include<pinocchio/algorithm/crba.hpp>
#include<pinocchio/algorithm/rnea.hpp>
#include<pinocchio/algorithm/centroidal.hpp>

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::cerr<<"Usage: pinocchio_demo robot.urdf\n";
        return 1;
    }

    std::string urdfPath = argv[1];

    pinocchio::Model model;
    
    pinocchio::urdf::buildModel(urdfPath, pinocchio::JointModelFreeFlyer(), model, false, true);

    pinocchio::Data data(model);

    std::cout<<"Robot:"<<model.name<<"\n";
    std::cout<<"nq:"<<model.nq<<"\n";
    std::cout<<"nv:"<<model.nv<<"\n";

    Eigen::VectorXd q = pinocchio::neutral(model);
    q(2) = 0.32; // base height

    Eigen::VectorXd a = Eigen::VectorXd::Zero(model.nv);
    std::cout<<q.transpose()<<std::endl;
    std::cout<<a.transpose()<<std::endl;

    return 0;
}