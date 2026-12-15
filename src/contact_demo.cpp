#include <iostream>

#include "mpc_tutorials/contact_constraints.hpp"

int main()
{
    using namespace ocs2;
    using namespace mpc_tutorials;

    auto manager = std::make_shared<ReferenceManager>();

    ContactForceConstraint friction(manager, 0, false, 0.6);

    ContactForceConstraint zeroForce(manager, 0, true);

    PreComputation preComp;

    vector_t x = vector_t::Zero(24);
    vector_t u = vector_t::Zero(24);

    // Test a feasible stance force
    u.segment<3>(0) << 10, 5, 50;

    auto h = friction.getValue(0.0, x, u, preComp);

    std::cout << "Friction values: "
              << h.transpose() << "\n";

    std::cout << "Feasible: "
              << std::boolalpha
              << (h.array() >= 0).all()
              << "\n";

    // Test an infeasible stance force
    u.segment<3>(0) << 40, 5, 50;

    h = friction.getValue(
        0.0, x, u, preComp);

    std::cout << "Friction values: "
              << h.transpose() << "\n";

    std::cout << "Feasible: "
              << (h.array() >= 0).all()
              << "\n";

    std::cout << "Zero-force residual: "
              << zeroForce.getValue(0.0, x, u, preComp).transpose()
              << "\n";

    return 0;
}