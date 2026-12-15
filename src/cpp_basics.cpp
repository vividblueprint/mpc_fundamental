#include <iostream>
#include <memory>

class Dynamics {
public:
    virtual ~Dynamics() = default;

    virtual double compute(
        double x,
        double u
    ) const = 0;
};

class IntegratorDynamics : public Dynamics {
public:
    double compute(
        double x,
        double u
    ) const override {
        return u;
    }
};

class LinearDynamics : public Dynamics {
public:
    double compute(
        double x,
        double u
    ) const override {
        return -x + u;
    }
};

class Controller {
private:
    std::unique_ptr<Dynamics> dynamics_;

public:
    Controller(std::unique_ptr<Dynamics> dynamics)
        : dynamics_(std::move(dynamics)) {}

    double step(double x, double u, double dt) {
        double dx = dynamics_->compute(x, u);

        return x + dt * dx;
    }
};

int main() {
    Controller controller(
        std::make_unique<LinearDynamics>()
    );

    double x = 0.0;
    double u = 1.0;
    double dt = 0.1;

    for (int i = 0; i < 20; ++i) {
        x = controller.step(x, u, dt);

        std::cout << "Step: " << i
                  << " State: " << x
                  << std::endl;
    }

    return 0;
}