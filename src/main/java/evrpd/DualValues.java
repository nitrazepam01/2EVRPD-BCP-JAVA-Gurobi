package evrpd;

final class DualValues {
    final double[] customer;
    final double vehicle;
    final double drone;
    final double[] cutDuals;
    final double[] subsetRowDuals;
    final double[] branchDuals;

    DualValues(double[] customer, double vehicle, double drone, double[] cutDuals,
               double[] subsetRowDuals, double[] branchDuals) {
        this.customer = customer;
        this.vehicle = vehicle;
        this.drone = drone;
        this.cutDuals = cutDuals;
        this.subsetRowDuals = subsetRowDuals;
        this.branchDuals = branchDuals;
    }

    static DualValues blend(DualValues current, DualValues center, double alpha) {
        if (center == null || alpha >= 1.0 - 1e-12) {
            return current;
        }
        if (alpha <= 1e-12) {
            return center;
        }
        double beta = 1.0 - alpha;
        double[] customer = new double[current.customer.length];
        for (int i = 0; i < customer.length; i++) {
            customer[i] = alpha * current.customer[i] + beta * center.customer[i];
        }
        double[] cutDuals = new double[current.cutDuals.length];
        for (int i = 0; i < cutDuals.length; i++) {
            double old = i < center.cutDuals.length ? center.cutDuals[i] : 0.0;
            cutDuals[i] = alpha * current.cutDuals[i] + beta * old;
        }
        double[] subsetRowDuals = new double[current.subsetRowDuals.length];
        for (int i = 0; i < subsetRowDuals.length; i++) {
            double old = i < center.subsetRowDuals.length ? center.subsetRowDuals[i] : 0.0;
            subsetRowDuals[i] = alpha * current.subsetRowDuals[i] + beta * old;
        }
        double[] branchDuals = new double[current.branchDuals.length];
        for (int i = 0; i < branchDuals.length; i++) {
            double old = i < center.branchDuals.length ? center.branchDuals[i] : 0.0;
            branchDuals[i] = alpha * current.branchDuals[i] + beta * old;
        }
        return new DualValues(customer,
                alpha * current.vehicle + beta * center.vehicle,
                alpha * current.drone + beta * center.drone,
                cutDuals,
                subsetRowDuals,
                branchDuals);
    }
}
