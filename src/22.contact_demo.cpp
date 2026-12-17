#include <iostream>

#include "mpc_fundamental/22.contact_constraints.hpp"

int main()
{
    using namespace ocs2;
    using namespace mpc_fundamental;

    // Stand until t = 1, then lift FL while the other three feet remain in stance.
    auto manager = std::make_shared<ReferenceManager>(
        TargetTrajectories(), ModeSchedule({1.0}, {15, 7}));

    ContactForceConstraint friction(manager, 0, false, 0.6);

    ContactForceConstraint zeroForce(manager, 0, true);

    PreComputation preComp;

    vector_t x = vector_t::Zero(24);
    vector_t u = vector_t::Zero(24);

    if (!friction.isActive(0.0) || zeroForce.isActive(0.0) ||
        friction.isActive(2.0) || !zeroForce.isActive(2.0))
    {
        std::cerr << "Contact mode did not activate the expected constraints\n";
        return 1;
    }

    // Test a feasible stance force
    u.segment<3>(0) << 10, 5, 50;

    auto h = friction.getValue(0.0, x, u, preComp);

    std::cout << "Friction values: "
              << h.transpose() << "\n";

    const bool feasible = (h.array() >= 0).all();
    std::cout << "Feasible: "
              << std::boolalpha
              << feasible
              << "\n";

    // Test an infeasible stance force
    u.segment<3>(0) << 40, 5, 50;

    h = friction.getValue(
        0.0, x, u, preComp);

    std::cout << "Friction values: "
              << h.transpose() << "\n";

    const bool infeasible = (h.array() < 0).any();
    std::cout << "Feasible: "
              << !infeasible
              << "\n";

    const vector_t swingResidual = zeroForce.getValue(2.0, x, u, preComp);
    std::cout << "Swing residual with stale stance force: "
              << swingResidual.transpose() << "\n";

    u.segment<3>(0).setZero();
    const vector_t zeroResidual = zeroForce.getValue(2.0, x, u, preComp);
    std::cout << "Swing residual after clearing force: " << zeroResidual.transpose() << "\n";

    return feasible && infeasible && !swingResidual.isZero() && zeroResidual.isZero() ? 0 : 1;
}