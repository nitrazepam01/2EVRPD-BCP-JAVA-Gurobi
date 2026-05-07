package evrpd;

final class BranchConstraint {
    enum Type { VEHICLE_COUNT, DRONE_COUNT, DRONE_LEVEL_COUNT, TRUCK_ARC, DRONE_DISPATCH }

    final Type type;
    final char sense;
    final double rhs;
    final int a;
    final int b;

    BranchConstraint(Type type, char sense, double rhs, int a, int b) {
        this.type = type;
        this.sense = sense;
        this.rhs = rhs;
        this.a = a;
        this.b = b;
    }

    double coeff(RouteColumn route) {
        switch (type) {
            case VEHICLE_COUNT:
                return 1.0;
            case DRONE_COUNT:
                return route.droneCount;
            case DRONE_LEVEL_COUNT:
                return route.droneCount == a ? 1.0 : 0.0;
            case TRUCK_ARC:
                return route.directedTruckArcCoeff(a, b);
            case DRONE_DISPATCH:
                return route.droneDispatchCoeff(a, b);
            default:
                return 0.0;
        }
    }

    String name(int idx) {
        return type.name().toLowerCase() + "_" + idx + "_" + sense + "_" + rhs + "_" + a + "_" + b;
    }
}
