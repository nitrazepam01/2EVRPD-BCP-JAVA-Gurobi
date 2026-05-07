package evrpd;

import com.gurobi.gurobi.GRB;
import com.gurobi.gurobi.GRBColumn;
import com.gurobi.gurobi.GRBConstr;
import com.gurobi.gurobi.GRBEnv;
import com.gurobi.gurobi.GRBException;
import com.gurobi.gurobi.GRBLinExpr;
import com.gurobi.gurobi.GRBModel;
import com.gurobi.gurobi.GRBVar;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

final class MasterProblem implements AutoCloseable {
    final InstanceData data;
    final List<RouteColumn> routes = new ArrayList<>();
    final List<AdaptedRoundedCapacityCut> cuts = new ArrayList<>();
    final List<SubsetRowCut> subsetRowCuts = new ArrayList<>();
    final List<BranchConstraint> branchConstraints;
    final List<GRBVar> routeVars = new ArrayList<>();
    final List<GRBVar> dummyVars = new ArrayList<>();
    final List<GRBConstr> cutRows = new ArrayList<>();
    final List<GRBConstr> subsetRowRows = new ArrayList<>();
    final List<GRBConstr> branchRows = new ArrayList<>();

    private final GRBEnv env;
    private final GRBModel model;
    private final GRBConstr[] coverRows;
    private final GRBConstr vehicleRow;
    private final GRBConstr droneRow;
    private final double penalty;
    private boolean solved;

    MasterProblem(InstanceData data, List<RouteColumn> initialRoutes,
                  List<BranchConstraint> branchConstraints, SolverConfig config) throws GRBException {
        this.data = data;
        this.branchConstraints = branchConstraints == null ? List.of() : new ArrayList<>(branchConstraints);
        this.penalty = data.routePenalty();
        this.env = new GRBEnv(true);
        env.set(GRB.IntParam.OutputFlag, 0);
        env.start();
        this.model = new GRBModel(env);
        model.set(GRB.IntParam.OutputFlag, 0);
        model.set(GRB.IntParam.Threads, 1);
        model.set(GRB.IntParam.Presolve, 0);
        model.set(GRB.IntParam.Method, 0);

        coverRows = new GRBConstr[data.n + 1];
        for (int i = 1; i <= data.n; i++) {
            coverRows[i] = model.addConstr(new GRBLinExpr(), GRB.EQUAL, 1.0, "cover_" + i);
        }
        vehicleRow = model.addConstr(new GRBLinExpr(), GRB.LESS_EQUAL, data.vehicleLimit, "vehicle_limit");
        droneRow = model.addConstr(new GRBLinExpr(), GRB.LESS_EQUAL, data.droneLimit, "drone_limit");
        for (int i = 0; i < this.branchConstraints.size(); i++) {
            BranchConstraint bc = this.branchConstraints.get(i);
            branchRows.add(model.addConstr(new GRBLinExpr(), bc.sense, bc.rhs, bc.name(i)));
        }
        model.update();

        for (int i = 1; i <= data.n; i++) {
            GRBColumn col = new GRBColumn();
            col.addTerm(1.0, coverRows[i]);
            dummyVars.add(model.addVar(0.0, GRB.INFINITY, penalty, GRB.CONTINUOUS, col, "dummy_" + i));
        }
        for (int i = 0; i < this.branchConstraints.size(); i++) {
            BranchConstraint bc = this.branchConstraints.get(i);
            if (bc.sense == GRB.GREATER_EQUAL) {
                GRBColumn col = new GRBColumn();
                col.addTerm(1.0, branchRows.get(i));
                dummyVars.add(model.addVar(0.0, GRB.INFINITY, penalty, GRB.CONTINUOUS, col, "bdummy_" + i));
            }
        }
        if (initialRoutes != null) {
            for (RouteColumn route : initialRoutes) {
                addRoute(route);
            }
        }
        model.update();
    }

    void addRoute(RouteColumn route) throws GRBException {
        routes.add(route);
        GRBColumn col = routeColumn(route);
        GRBVar var = model.addVar(0.0, 1.0, route.cost, GRB.CONTINUOUS, col,
                "r_" + (routes.size() - 1));
        routeVars.add(var);
        solved = false;
    }

    boolean addCut(AdaptedRoundedCapacityCut cut) throws GRBException {
        for (AdaptedRoundedCapacityCut existing : cuts) {
            if (existing.key.equals(cut.key)) {
                return false;
            }
        }
        GRBLinExpr expr = new GRBLinExpr();
        for (int i = 0; i < routes.size(); i++) {
            double coeff = routes.get(i).arccVisitCoeff(cut);
            if (Math.abs(coeff) > 1e-9) {
                expr.addTerm(coeff, routeVars.get(i));
            }
        }
        GRBConstr row = model.addConstr(expr, GRB.GREATER_EQUAL, cut.rhs, "arcc_" + cuts.size());
        cuts.add(cut);
        cutRows.add(row);
        model.update();
        solved = false;
        return true;
    }

    boolean addSubsetRowCut(SubsetRowCut cut) throws GRBException {
        for (SubsetRowCut existing : subsetRowCuts) {
            if (existing.key.equals(cut.key)) {
                return false;
            }
        }
        GRBLinExpr expr = new GRBLinExpr();
        for (int i = 0; i < routes.size(); i++) {
            int coeff = cut.coeff(routes.get(i));
            if (coeff != 0) {
                expr.addTerm(coeff, routeVars.get(i));
            }
        }
        GRBConstr row = model.addConstr(expr, GRB.LESS_EQUAL, cut.rhs,
                "sr_" + subsetRowCuts.size());
        subsetRowCuts.add(cut);
        subsetRowRows.add(row);
        model.update();
        solved = false;
        return true;
    }

    Double solveLp() throws GRBException {
        model.update();
        model.optimize();
        int status = model.get(GRB.IntAttr.Status);
        solved = status == GRB.OPTIMAL;
        if (!solved) {
            return null;
        }
        return model.get(GRB.DoubleAttr.ObjVal);
    }

    DualValues duals() throws GRBException {
        double[] customer = new double[data.n + 1];
        for (int i = 1; i <= data.n; i++) {
            customer[i] = coverRows[i].get(GRB.DoubleAttr.Pi);
        }
        double vehicle = vehicleRow.get(GRB.DoubleAttr.Pi);
        double drone = droneRow.get(GRB.DoubleAttr.Pi);
        double[] cutDuals = new double[cutRows.size()];
        for (int i = 0; i < cutRows.size(); i++) {
            cutDuals[i] = cutRows.get(i).get(GRB.DoubleAttr.Pi);
        }
        double[] subsetRowDuals = new double[subsetRowRows.size()];
        for (int i = 0; i < subsetRowRows.size(); i++) {
            subsetRowDuals[i] = subsetRowRows.get(i).get(GRB.DoubleAttr.Pi);
        }
        double[] branchDuals = new double[branchRows.size()];
        for (int i = 0; i < branchRows.size(); i++) {
            branchDuals[i] = branchRows.get(i).get(GRB.DoubleAttr.Pi);
        }
        return new DualValues(customer, vehicle, drone, cutDuals, subsetRowDuals, branchDuals);
    }

    double reducedCost(RouteColumn route, DualValues duals) {
        double rc = route.cost;
        for (int i = route.covered.nextSetBit(1); i >= 0; i = route.covered.nextSetBit(i + 1)) {
            rc -= duals.customer[i];
        }
        rc -= duals.vehicle;
        rc -= route.droneCount * duals.drone;
        for (int c = 0; c < cuts.size(); c++) {
            rc -= route.arccVisitCoeff(cuts.get(c)) * duals.cutDuals[c];
        }
        for (int c = 0; c < subsetRowCuts.size(); c++) {
            rc -= subsetRowCuts.get(c).coeff(route) * duals.subsetRowDuals[c];
        }
        for (int b = 0; b < branchConstraints.size(); b++) {
            rc -= branchConstraints.get(b).coeff(route) * duals.branchDuals[b];
        }
        return rc;
    }

    List<SolutionValue> solutionValues() throws GRBException {
        List<SolutionValue> values = new ArrayList<>();
        for (int i = 0; i < routes.size(); i++) {
            double x = routeVars.get(i).get(GRB.DoubleAttr.X);
            if (x > 1e-8) {
                values.add(new SolutionValue(routes.get(i), x));
            }
        }
        return values;
    }

    boolean hasPositiveDummy() throws GRBException {
        for (GRBVar dummy : dummyVars) {
            if (dummy.get(GRB.DoubleAttr.X) > 1e-6) {
                return true;
            }
        }
        return false;
    }

    boolean isIntegerSolution() throws GRBException {
        if (hasPositiveDummy()) {
            return false;
        }
        for (GRBVar var : routeVars) {
            double x = var.get(GRB.DoubleAttr.X);
            if (x > 1e-6 && x < 1.0 - 1e-6) {
                return false;
            }
        }
        return true;
    }

    IntegerSolveResult solveInteger(double timeLimitSeconds) throws GRBException {
        GRBModel mip = new GRBModel(env);
        mip.set(GRB.IntParam.OutputFlag, 0);
        mip.set(GRB.IntParam.Threads, 1);
        if (timeLimitSeconds > 0) {
            mip.set(GRB.DoubleParam.TimeLimit, timeLimitSeconds);
        }
        GRBConstr[] cover = new GRBConstr[data.n + 1];
        for (int i = 1; i <= data.n; i++) {
            cover[i] = mip.addConstr(new GRBLinExpr(), GRB.EQUAL, 1.0, "cover_" + i);
        }
        GRBConstr veh = mip.addConstr(new GRBLinExpr(), GRB.LESS_EQUAL, data.vehicleLimit, "veh");
        GRBConstr dr = mip.addConstr(new GRBLinExpr(), GRB.LESS_EQUAL, data.droneLimit, "dr");
        List<GRBConstr> cutRowsMip = new ArrayList<>();
        for (int i = 0; i < cuts.size(); i++) {
            cutRowsMip.add(mip.addConstr(new GRBLinExpr(), GRB.GREATER_EQUAL, cuts.get(i).rhs, "cut_" + i));
        }
        List<GRBConstr> subsetRowsMip = new ArrayList<>();
        for (int i = 0; i < subsetRowCuts.size(); i++) {
            subsetRowsMip.add(mip.addConstr(new GRBLinExpr(), GRB.LESS_EQUAL,
                    subsetRowCuts.get(i).rhs, "sr_" + i));
        }
        List<GRBConstr> branchRowsMip = new ArrayList<>();
        for (int i = 0; i < branchConstraints.size(); i++) {
            BranchConstraint bc = branchConstraints.get(i);
            branchRowsMip.add(mip.addConstr(new GRBLinExpr(), bc.sense, bc.rhs, "branch_" + i));
        }
        mip.update();
        List<GRBVar> vars = new ArrayList<>();
        for (RouteColumn route : routes) {
            GRBColumn col = new GRBColumn();
            for (int i = route.covered.nextSetBit(1); i >= 0; i = route.covered.nextSetBit(i + 1)) {
                col.addTerm(1.0, cover[i]);
            }
            col.addTerm(1.0, veh);
            col.addTerm(route.droneCount, dr);
            for (int i = 0; i < cuts.size(); i++) {
                double coeff = route.arccVisitCoeff(cuts.get(i));
                if (Math.abs(coeff) > 1e-9) {
                    col.addTerm(coeff, cutRowsMip.get(i));
                }
            }
            for (int i = 0; i < subsetRowCuts.size(); i++) {
                int coeff = subsetRowCuts.get(i).coeff(route);
                if (coeff != 0) {
                    col.addTerm(coeff, subsetRowsMip.get(i));
                }
            }
            for (int i = 0; i < branchConstraints.size(); i++) {
                double coeff = branchConstraints.get(i).coeff(route);
                if (Math.abs(coeff) > 1e-9) {
                    col.addTerm(coeff, branchRowsMip.get(i));
                }
            }
            vars.add(mip.addVar(0.0, 1.0, route.cost, GRB.BINARY, col, "x_" + vars.size()));
        }
        mip.update();
        mip.optimize();
        int status = mip.get(GRB.IntAttr.Status);
        List<SolutionValue> sol = new ArrayList<>();
        double obj = Double.POSITIVE_INFINITY;
        if (status == GRB.OPTIMAL || status == GRB.TIME_LIMIT || status == GRB.SUBOPTIMAL) {
            int solCount = mip.get(GRB.IntAttr.SolCount);
            if (solCount > 0) {
                obj = mip.get(GRB.DoubleAttr.ObjVal);
                for (int i = 0; i < vars.size(); i++) {
                    double x = vars.get(i).get(GRB.DoubleAttr.X);
                    if (x > 0.5) {
                        sol.add(new SolutionValue(routes.get(i), x));
                    }
                }
            }
        }
        mip.dispose();
        return new IntegerSolveResult(obj, sol, status);
    }

    List<RouteColumn> routes() {
        return Collections.unmodifiableList(routes);
    }

    List<AdaptedRoundedCapacityCut> cuts() {
        return Collections.unmodifiableList(cuts);
    }

    List<SubsetRowCut> subsetRowCuts() {
        return Collections.unmodifiableList(subsetRowCuts);
    }

    List<BranchConstraint> branchConstraints() {
        return Collections.unmodifiableList(branchConstraints);
    }

    private GRBColumn routeColumn(RouteColumn route) {
        GRBColumn col = new GRBColumn();
        for (int i = route.covered.nextSetBit(1); i >= 0; i = route.covered.nextSetBit(i + 1)) {
            col.addTerm(1.0, coverRows[i]);
        }
        col.addTerm(1.0, vehicleRow);
        col.addTerm(route.droneCount, droneRow);
        for (int i = 0; i < cuts.size(); i++) {
            double coeff = route.arccVisitCoeff(cuts.get(i));
            if (Math.abs(coeff) > 1e-9) {
                col.addTerm(coeff, cutRows.get(i));
            }
        }
        for (int i = 0; i < subsetRowCuts.size(); i++) {
            int coeff = subsetRowCuts.get(i).coeff(route);
            if (coeff != 0) {
                col.addTerm(coeff, subsetRowRows.get(i));
            }
        }
        for (int i = 0; i < branchConstraints.size(); i++) {
            double coeff = branchConstraints.get(i).coeff(route);
            if (Math.abs(coeff) > 1e-9) {
                col.addTerm(coeff, branchRows.get(i));
            }
        }
        return col;
    }

    @Override
    public void close() {
        model.dispose();
        try {
            env.dispose();
        } catch (GRBException ignored) {
            // Nothing useful can be done during resource cleanup.
        }
    }

    static final class SolutionValue {
        final RouteColumn route;
        final double value;

        SolutionValue(RouteColumn route, double value) {
            this.route = route;
            this.value = value;
        }
    }

    static final class IntegerSolveResult {
        final double objective;
        final List<SolutionValue> solution;
        final int status;

        IntegerSolveResult(double objective, List<SolutionValue> solution, int status) {
            this.objective = objective;
            this.solution = solution;
            this.status = status;
        }
    }
}
