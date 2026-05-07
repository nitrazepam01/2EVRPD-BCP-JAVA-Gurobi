package evrpd;

import com.gurobi.gurobi.GRB;
import com.gurobi.gurobi.GRBEnv;
import com.gurobi.gurobi.GRBException;
import com.gurobi.gurobi.GRBLinExpr;
import com.gurobi.gurobi.GRBModel;
import com.gurobi.gurobi.GRBVar;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

final class MipPricingSolver {
    private MipPricingSolver() {
    }

    static PricingSolver.PricingResult price(InstanceData data,
                                             DroneScheduleEnumerator schedules,
                                             SolverConfig config,
                                             DualValues duals,
                                             MasterProblem master,
                                             Set<String> existingSignatures,
                                             Set<String> forbiddenTruckArcs,
                                             Set<String> forbiddenDroneDispatches,
                                             Set<String> requiredTruckArcs,
                                             Set<String> requiredDroneDispatches,
                                             double timeLimitSeconds) {
        long start = System.currentTimeMillis();
        PricingSolver.PricingStats stats = new PricingSolver.PricingStats();
        stats.proofMode = true;
        stats.mipProofPricing = true;
        if (timeLimitSeconds <= 0.0) {
            stats.timeInterrupted = true;
            return new PricingSolver.PricingResult(List.of(), true, List.of(), stats);
        }
        int maxD = config.effectiveMaxDrones(data);
        List<RouteColumn> columns = new ArrayList<>();
        try {
            for (int d = 0; d <= maxD; d++) {
                double remaining = timeLimitSeconds - elapsed(start);
                if (remaining <= 0.0) {
                    stats.timeInterrupted = true;
                    break;
                }
                MipResult result = solveForDroneCount(data, schedules, config, duals, master, d,
                        existingSignatures, forbiddenTruckArcs, forbiddenDroneDispatches,
                        requiredTruckArcs, requiredDroneDispatches, remaining);
                stats.labelsProcessed += result.exploredNodes;
                if (result.route != null) {
                    columns.add(result.route);
                    break;
                }
                if (!result.proven) {
                    if (result.interrupted) {
                        stats.timeInterrupted = true;
                    }
                    break;
                }
            }
        } catch (GRBException e) {
            stats.timeInterrupted = true;
        }

        stats.candidateRoutes = columns.size();
        stats.selectedRoutes = columns.size();
        stats.neighborhoodTruncated = schedules.hasNeighborhoodTruncation();
        stats.provenNoNegative = columns.isEmpty()
                && !stats.timeInterrupted
                && !stats.labelLimitHit
                && !stats.scheduleLimitHit
                && !stats.bucketTrimmed()
                && !stats.neighborhoodTruncated;
        return new PricingSolver.PricingResult(columns, stats.timeInterrupted, columns, stats);
    }

    private static MipResult solveForDroneCount(InstanceData data,
                                                DroneScheduleEnumerator schedules,
                                                SolverConfig config,
                                                DualValues duals,
                                                MasterProblem master,
                                                int d,
                                                Set<String> existingSignatures,
                                                Set<String> forbiddenTruckArcs,
                                                Set<String> forbiddenDroneDispatches,
                                                Set<String> requiredTruckArcs,
                                                Set<String> requiredDroneDispatches,
                                                double timeLimitSeconds) throws GRBException {
        boolean[][] forbiddenTruck = parseArcMatrix(data.n, forbiddenTruckArcs);
        boolean[][] forbiddenDrone = parseArcMatrix(data.n, forbiddenDroneDispatches);

        List<DroneSchedule> scheduleList = new ArrayList<>();
        for (int launch = 1; launch <= data.n; launch++) {
            for (DroneSchedule schedule : schedules.schedules(launch, d)) {
                if (!schedule.isEmpty() && !droneForbidden(schedule, forbiddenDrone)) {
                    scheduleList.add(schedule);
                }
            }
        }

        GRBEnv env = new GRBEnv(true);
        env.set(GRB.IntParam.OutputFlag, 0);
        env.start();
        GRBModel model = new GRBModel(env);
        model.set(GRB.IntParam.OutputFlag, 0);
        model.set(GRB.IntParam.Threads, 1);
        model.set(GRB.DoubleParam.TimeLimit, Math.max(0.1, timeLimitSeconds));
        model.set(GRB.IntAttr.ModelSense, GRB.MINIMIZE);

        char decisionType = config.mipProofInteger ? GRB.BINARY : GRB.CONTINUOUS;
        GRBVar[][] x = new GRBVar[data.n + 1][data.n + 1];
        for (int i = 0; i <= data.n; i++) {
            for (int j = 0; j <= data.n; j++) {
                if (i == j || forbiddenTruck[i][j]) {
                    continue;
                }
                if (j == 0) {
                    if (i > 0) {
                        x[i][j] = model.addVar(0.0, 1.0, 0.0, decisionType, "x_" + i + "_" + j);
                    }
                } else if (data.truckArcPossible[i][j]) {
                    x[i][j] = model.addVar(0.0, 1.0, 0.0, decisionType, "x_" + i + "_" + j);
                }
            }
        }
        GRBVar[] y = new GRBVar[data.n + 1];
        GRBVar[] t = new GRBVar[data.n + 1];
        GRBVar[] u = new GRBVar[data.n + 1];
        for (int i = 1; i <= data.n; i++) {
            y[i] = model.addVar(0.0, 1.0, 0.0, decisionType, "y_" + i);
            t[i] = model.addVar(0.0, safeHorizon(data), 0.0, GRB.CONTINUOUS, "t_" + i);
            u[i] = model.addVar(0.0, data.n, 0.0, GRB.CONTINUOUS, "u_" + i);
        }
        GRBVar[] z = new GRBVar[scheduleList.size()];
        for (int s = 0; s < scheduleList.size(); s++) {
            z[s] = model.addVar(0.0, 1.0, 0.0, decisionType, "z_" + s);
        }
        GRBVar[] sr = new GRBVar[master.subsetRowCuts().size()];
        for (int c = 0; c < sr.length; c++) {
            sr[c] = model.addVar(0.0, master.subsetRowCuts().get(c).rhs, 0.0,
                    GRB.CONTINUOUS, "sr_" + c);
        }
        model.update();

        addFlowConstraints(data, model, x, y);
        addOrderConstraints(data, model, x, y, u);
        addCapacityConstraint(data, model, y, z, scheduleList, d);
        addScheduleConstraints(data, model, y, t, z, scheduleList);
        addCoverageConstraints(data, model, y, z, scheduleList);
        addSubsetRowConstraints(data, model, y, z, scheduleList, master.subsetRowCuts(), sr);
        addTimeConstraints(data, model, x, y, t, z, scheduleList);
        addRequiredTruckConstraints(data, model, x, requiredTruckArcs);
        addRequiredDroneConstraints(data, model, z, scheduleList, requiredDroneDispatches);

        double constant = -duals.vehicle - d * duals.drone;
        GRBLinExpr obj = new GRBLinExpr();
        addTruckObjective(data, master, duals, obj, x, y, d);
        addScheduleObjective(data, master, duals, obj, z, scheduleList, d);
        addSubsetRowObjective(duals, obj, sr);
        constant += branchConstant(master, duals, d);
        model.setObjective(obj, GRB.MINIMIZE);
        model.update();
        model.optimize();

        int status = model.get(GRB.IntAttr.Status);
        int nodeCount = (int) Math.round(model.get(GRB.DoubleAttr.NodeCount));
        RouteColumn route = null;
        boolean interrupted = status == GRB.TIME_LIMIT;
        boolean proven = status == GRB.INFEASIBLE;
        if (status == GRB.OPTIMAL || status == GRB.TIME_LIMIT || status == GRB.SUBOPTIMAL) {
            int solCount = model.get(GRB.IntAttr.SolCount);
            if (solCount > 0) {
                double reducedObjective = model.get(GRB.DoubleAttr.ObjVal) + constant;
                if (status == GRB.OPTIMAL && reducedObjective >= -1e-6) {
                    proven = true;
                } else if (config.mipProofInteger && reducedObjective < -1e-6) {
                    RouteColumn candidate = reconstruct(data, x, y, z, scheduleList, d);
                    if (candidate != null) {
                        double rc = master.reducedCost(candidate, duals);
                        if (rc < -1e-6 && !existingSignatures.contains(candidate.signature)) {
                            route = candidate;
                        }
                    }
                }
            }
        }
        model.dispose();
        env.dispose();
        return new MipResult(route, proven, interrupted, nodeCount);
    }

    private static void addFlowConstraints(InstanceData data, GRBModel model,
                                           GRBVar[][] x, GRBVar[] y) throws GRBException {
        GRBLinExpr outDepot = new GRBLinExpr();
        GRBLinExpr inDepot = new GRBLinExpr();
        for (int i = 1; i <= data.n; i++) {
            if (x[0][i] != null) {
                outDepot.addTerm(1.0, x[0][i]);
            }
            if (x[i][0] != null) {
                inDepot.addTerm(1.0, x[i][0]);
            }
        }
        model.addConstr(outDepot, GRB.EQUAL, 1.0, "depot_out");
        model.addConstr(inDepot, GRB.EQUAL, 1.0, "depot_in");

        for (int i = 1; i <= data.n; i++) {
            GRBLinExpr out = new GRBLinExpr();
            GRBLinExpr in = new GRBLinExpr();
            for (int j = 0; j <= data.n; j++) {
                if (x[i][j] != null) {
                    out.addTerm(1.0, x[i][j]);
                }
                if (x[j][i] != null) {
                    in.addTerm(1.0, x[j][i]);
                }
            }
            out.addTerm(-1.0, y[i]);
            in.addTerm(-1.0, y[i]);
            model.addConstr(out, GRB.EQUAL, 0.0, "flow_out_" + i);
            model.addConstr(in, GRB.EQUAL, 0.0, "flow_in_" + i);
        }
    }

    private static void addOrderConstraints(InstanceData data, GRBModel model,
                                            GRBVar[][] x, GRBVar[] y, GRBVar[] u) throws GRBException {
        for (int i = 1; i <= data.n; i++) {
            GRBLinExpr lb = new GRBLinExpr();
            lb.addTerm(1.0, u[i]);
            lb.addTerm(-1.0, y[i]);
            model.addConstr(lb, GRB.GREATER_EQUAL, 0.0, "u_lb_" + i);
            GRBLinExpr ub = new GRBLinExpr();
            ub.addTerm(1.0, u[i]);
            ub.addTerm(-data.n, y[i]);
            model.addConstr(ub, GRB.LESS_EQUAL, 0.0, "u_ub_" + i);
        }
        for (int i = 1; i <= data.n; i++) {
            for (int j = 1; j <= data.n; j++) {
                if (i == j || x[i][j] == null) {
                    continue;
                }
                GRBLinExpr expr = new GRBLinExpr();
                expr.addTerm(1.0, u[i]);
                expr.addTerm(-1.0, u[j]);
                expr.addTerm(data.n, x[i][j]);
                model.addConstr(expr, GRB.LESS_EQUAL, data.n - 1, "mtz_" + i + "_" + j);
            }
        }
    }

    private static void addCapacityConstraint(InstanceData data, GRBModel model,
                                              GRBVar[] y, GRBVar[] z,
                                              List<DroneSchedule> schedules,
                                              int d) throws GRBException {
        GRBLinExpr expr = new GRBLinExpr();
        for (int i = 1; i <= data.n; i++) {
            expr.addTerm(data.demand[i], y[i]);
        }
        for (int s = 0; s < schedules.size(); s++) {
            expr.addTerm(schedules.get(s).demand, z[s]);
        }
        model.addConstr(expr, GRB.LESS_EQUAL,
                data.truckCapacity - d * data.droneEquipmentWeight, "capacity");
    }

    private static void addScheduleConstraints(InstanceData data, GRBModel model,
                                               GRBVar[] y, GRBVar[] t, GRBVar[] z,
                                               List<DroneSchedule> schedules) throws GRBException {
        double bigM = safeHorizon(data) + 1_000.0;
        for (int launch = 1; launch <= data.n; launch++) {
            GRBLinExpr choose = new GRBLinExpr();
            for (int s = 0; s < schedules.size(); s++) {
                DroneSchedule schedule = schedules.get(s);
                if (schedule.launch == launch) {
                    choose.addTerm(1.0, z[s]);
                    GRBLinExpr latest = new GRBLinExpr();
                    latest.addTerm(1.0, t[launch]);
                    latest.addTerm(bigM, z[s]);
                    model.addConstr(latest, GRB.LESS_EQUAL,
                            schedule.latestStart + bigM, "latest_" + s);
                }
            }
            choose.addTerm(-1.0, y[launch]);
            model.addConstr(choose, GRB.LESS_EQUAL, 0.0, "schedule_launch_" + launch);
        }
    }

    private static void addCoverageConstraints(InstanceData data, GRBModel model,
                                               GRBVar[] y, GRBVar[] z,
                                               List<DroneSchedule> schedules) throws GRBException {
        for (int c = 1; c <= data.n; c++) {
            GRBLinExpr cover = new GRBLinExpr();
            cover.addTerm(1.0, y[c]);
            for (int s = 0; s < schedules.size(); s++) {
                if ((schedules.get(s).customerMask & customerBit(c)) != 0L) {
                    cover.addTerm(1.0, z[s]);
                }
            }
            model.addConstr(cover, GRB.LESS_EQUAL, 1.0, "cover_once_" + c);
        }
    }

    private static void addSubsetRowConstraints(InstanceData data, GRBModel model,
                                                GRBVar[] y, GRBVar[] z,
                                                List<DroneSchedule> schedules,
                                                List<SubsetRowCut> cuts,
                                                GRBVar[] sr) throws GRBException {
        for (int c = 0; c < cuts.size(); c++) {
            SubsetRowCut cut = cuts.get(c);
            for (int threshold = 1; threshold <= cut.rhs; threshold++) {
                int subsetSize = threshold * 2;
                int[] chosen = new int[subsetSize];
                addSubsetRowThresholdConstraints(data, model, y, z, schedules, sr[c],
                        cut.customers, chosen, 0, 0, subsetSize, threshold, c);
            }
        }
    }

    private static void addSubsetRowThresholdConstraints(InstanceData data, GRBModel model,
                                                        GRBVar[] y, GRBVar[] z,
                                                        List<DroneSchedule> schedules,
                                                        GRBVar sr,
                                                        int[] cutCustomers,
                                                        int[] chosen,
                                                        int depth,
                                                        int start,
                                                        int subsetSize,
                                                        int threshold,
                                                        int cutIndex) throws GRBException {
        if (depth == subsetSize) {
            GRBLinExpr expr = new GRBLinExpr();
            for (int customer : chosen) {
                addCoverageTerms(data, expr, y, z, schedules, customer, threshold);
            }
            expr.addTerm(-1.0, sr);
            model.addConstr(expr, GRB.LESS_EQUAL, threshold * (subsetSize - 1),
                    "sr_lb_" + cutIndex + "_" + threshold + "_" + chosen[0]);
            return;
        }
        int remaining = subsetSize - depth - 1;
        for (int p = start; p <= cutCustomers.length - remaining - 1; p++) {
            chosen[depth] = cutCustomers[p];
            addSubsetRowThresholdConstraints(data, model, y, z, schedules, sr,
                    cutCustomers, chosen, depth + 1, p + 1, subsetSize, threshold, cutIndex);
        }
    }

    private static void addCoverageTerms(InstanceData data, GRBLinExpr expr,
                                         GRBVar[] y, GRBVar[] z,
                                         List<DroneSchedule> schedules,
                                         int customer, double coeff) {
        expr.addTerm(coeff, y[customer]);
        long bit = customerBit(customer);
        for (int s = 0; s < schedules.size(); s++) {
            if ((schedules.get(s).customerMask & bit) != 0L) {
                expr.addTerm(coeff, z[s]);
            }
        }
    }

    private static void addTimeConstraints(InstanceData data, GRBModel model,
                                           GRBVar[][] x, GRBVar[] y, GRBVar[] t,
                                           GRBVar[] z, List<DroneSchedule> schedules) throws GRBException {
        double bigM = safeHorizon(data) + maxTravel(data) + maxDwell(data, schedules) + 1_000.0;
        for (int j = 1; j <= data.n; j++) {
            if (x[0][j] != null) {
                GRBLinExpr expr = new GRBLinExpr();
                expr.addTerm(1.0, t[j]);
                expr.addTerm(-bigM, x[0][j]);
                model.addConstr(expr, GRB.GREATER_EQUAL,
                        data.truckTime[0][j] - bigM, "time_0_" + j);
            }
            GRBLinExpr deadline = new GRBLinExpr();
            deadline.addTerm(1.0, t[j]);
            deadline.addTerm(bigM, y[j]);
            model.addConstr(deadline, GRB.LESS_EQUAL, data.deadline[j] + bigM,
                    "deadline_" + j);
        }
        for (int i = 1; i <= data.n; i++) {
            for (int j = 1; j <= data.n; j++) {
                if (x[i][j] == null) {
                    continue;
                }
                GRBLinExpr expr = new GRBLinExpr();
                expr.addTerm(1.0, t[j]);
                expr.addTerm(-1.0, t[i]);
                expr.addTerm(-data.truckService[i], y[i]);
                addDwellExtras(data, expr, z, schedules, i);
                expr.addTerm(-bigM, x[i][j]);
                model.addConstr(expr, GRB.GREATER_EQUAL,
                        data.truckTime[i][j] - bigM, "time_" + i + "_" + j);
            }
            if (x[i][0] != null) {
                GRBLinExpr ret = new GRBLinExpr();
                ret.addTerm(1.0, t[i]);
                ret.addTerm(data.truckService[i], y[i]);
                addPositiveDwellExtras(data, ret, z, schedules, i);
                ret.addTerm(bigM, x[i][0]);
                model.addConstr(ret, GRB.LESS_EQUAL,
                        data.deadline[0] - data.truckTime[i][0] + bigM,
                        "return_" + i);
            }
        }
    }

    private static void addRequiredTruckConstraints(InstanceData data, GRBModel model,
                                                    GRBVar[][] x,
                                                    Set<String> requiredTruckArcs) throws GRBException {
        if (requiredTruckArcs == null) {
            return;
        }
        for (String key : requiredTruckArcs) {
            int[] arc = parseArc(key);
            GRBLinExpr expr = new GRBLinExpr();
            if (arc[0] >= 0 && arc[0] <= data.n && arc[1] >= 0 && arc[1] <= data.n
                    && x[arc[0]][arc[1]] != null) {
                expr.addTerm(1.0, x[arc[0]][arc[1]]);
            }
            model.addConstr(expr, GRB.EQUAL, 1.0, "required_truck_" + key.replace(',', '_'));
        }
    }

    private static void addRequiredDroneConstraints(InstanceData data, GRBModel model,
                                                    GRBVar[] z, List<DroneSchedule> schedules,
                                                    Set<String> requiredDroneDispatches) throws GRBException {
        if (requiredDroneDispatches == null) {
            return;
        }
        for (String key : requiredDroneDispatches) {
            int[] arc = parseArc(key);
            GRBLinExpr expr = new GRBLinExpr();
            for (int s = 0; s < schedules.size(); s++) {
                DroneSchedule schedule = schedules.get(s);
                if (schedule.launch == arc[0] && (schedule.customerMask & customerBit(arc[1])) != 0L) {
                    expr.addTerm(1.0, z[s]);
                }
            }
            model.addConstr(expr, GRB.EQUAL, 1.0, "required_drone_" + key.replace(',', '_'));
        }
    }

    private static void addTruckObjective(InstanceData data, MasterProblem master, DualValues duals,
                                          GRBLinExpr obj, GRBVar[][] x, GRBVar[] y, int d) {
        for (int i = 0; i <= data.n; i++) {
            for (int j = 0; j <= data.n; j++) {
                if (x[i][j] == null) {
                    continue;
                }
                double coeff = data.truckTime[i][j] + truckArcDualTerm(master, duals, i, j, d);
                obj.addTerm(coeff, x[i][j]);
            }
        }
        for (int i = 1; i <= data.n; i++) {
            obj.addTerm(data.truckService[i] - duals.customer[i], y[i]);
        }
    }

    private static void addScheduleObjective(InstanceData data, MasterProblem master, DualValues duals,
                                             GRBLinExpr obj, GRBVar[] z,
                                             List<DroneSchedule> schedules, int d) {
        for (int s = 0; s < schedules.size(); s++) {
            DroneSchedule schedule = schedules.get(s);
            double coeff = Math.max(data.truckService[schedule.launch], schedule.makespan)
                    - data.truckService[schedule.launch];
            for (int c : schedule.customers) {
                coeff -= duals.customer[c];
            }
            coeff += scheduleCutAndBranchTerm(master, duals, schedule, d);
            obj.addTerm(coeff, z[s]);
        }
    }

    private static void addSubsetRowObjective(DualValues duals, GRBLinExpr obj, GRBVar[] sr) {
        for (int c = 0; c < sr.length; c++) {
            obj.addTerm(-duals.subsetRowDuals[c], sr[c]);
        }
    }

    private static double branchConstant(MasterProblem master, DualValues duals, int d) {
        double constant = 0.0;
        List<BranchConstraint> branches = master.branchConstraints();
        for (int b = 0; b < branches.size(); b++) {
            BranchConstraint bc = branches.get(b);
            if (bc.type == BranchConstraint.Type.VEHICLE_COUNT) {
                constant -= duals.branchDuals[b];
            } else if (bc.type == BranchConstraint.Type.DRONE_COUNT) {
                constant -= d * duals.branchDuals[b];
            } else if (bc.type == BranchConstraint.Type.DRONE_LEVEL_COUNT && bc.a == d) {
                constant -= duals.branchDuals[b];
            }
        }
        return constant;
    }

    private static double truckArcDualTerm(MasterProblem master, DualValues duals,
                                           int from, int to, int d) {
        double term = 0.0;
        List<AdaptedRoundedCapacityCut> cuts = master.cuts();
        for (int c = 0; c < cuts.size(); c++) {
            AdaptedRoundedCapacityCut cut = cuts.get(c);
            boolean inFrom = cut.containsByMask(from);
            boolean inTo = cut.containsByMask(to);
            if (inFrom != inTo) {
                term -= 0.5 * cut.multiplierForDroneCount(d) * duals.cutDuals[c];
            }
        }
        List<BranchConstraint> branches = master.branchConstraints();
        for (int b = 0; b < branches.size(); b++) {
            BranchConstraint bc = branches.get(b);
            if (bc.type == BranchConstraint.Type.TRUCK_ARC && bc.a == from && bc.b == to) {
                term -= duals.branchDuals[b];
            }
        }
        return term;
    }

    private static double scheduleCutAndBranchTerm(MasterProblem master, DualValues duals,
                                                   DroneSchedule schedule, int d) {
        double term = 0.0;
        long launchBit = customerBit(schedule.launch);
        List<AdaptedRoundedCapacityCut> cuts = master.cuts();
        for (int c = 0; c < cuts.size(); c++) {
            AdaptedRoundedCapacityCut cut = cuts.get(c);
            if ((cut.customerMask & launchBit) == 0L
                    && (cut.customerMask & schedule.customerMask) != 0L) {
                term -= cut.multiplierForDroneCount(d) * duals.cutDuals[c];
            }
        }
        List<BranchConstraint> branches = master.branchConstraints();
        for (int b = 0; b < branches.size(); b++) {
            BranchConstraint bc = branches.get(b);
            if (bc.type != BranchConstraint.Type.DRONE_DISPATCH || bc.a != schedule.launch) {
                continue;
            }
            if ((schedule.customerMask & customerBit(bc.b)) != 0L) {
                term -= duals.branchDuals[b];
            }
        }
        return term;
    }

    private static RouteColumn reconstruct(InstanceData data, GRBVar[][] x, GRBVar[] y,
                                           GRBVar[] z, List<DroneSchedule> schedules,
                                           int d) throws GRBException {
        List<Integer> stops = new ArrayList<>();
        stops.add(0);
        int current = 0;
        Set<Integer> seen = new HashSet<>();
        while (true) {
            int next = -1;
            for (int j = 0; j <= data.n; j++) {
                if (x[current][j] != null && x[current][j].get(GRB.DoubleAttr.X) > 0.5) {
                    next = j;
                    break;
                }
            }
            if (next < 0) {
                return null;
            }
            stops.add(next);
            if (next == 0) {
                break;
            }
            if (!seen.add(next)) {
                return null;
            }
            current = next;
        }
        List<DroneSchedule> selected = new ArrayList<>();
        for (int s = 0; s < schedules.size(); s++) {
            if (z[s].get(GRB.DoubleAttr.X) > 0.5) {
                selected.add(schedules.get(s));
            }
        }
        BitSet truckVisits = new BitSet(data.n + 1);
        for (int i = 1; i <= data.n; i++) {
            if (y[i].get(GRB.DoubleAttr.X) > 0.5) {
                truckVisits.set(i);
            }
        }
        RouteColumn route = InitialColumns.makeRoute(data, stops, selected, d);
        if (route == null || route.covered.cardinality() == 0) {
            return null;
        }
        return RouteRefiner.refine(data, route);
    }

    private static void addDwellExtras(InstanceData data, GRBLinExpr expr, GRBVar[] z,
                                       List<DroneSchedule> schedules, int launch) {
        for (int s = 0; s < schedules.size(); s++) {
            DroneSchedule schedule = schedules.get(s);
            if (schedule.launch == launch) {
                double extra = Math.max(data.truckService[launch], schedule.makespan)
                        - data.truckService[launch];
                expr.addTerm(-extra, z[s]);
            }
        }
    }

    private static void addPositiveDwellExtras(InstanceData data, GRBLinExpr expr, GRBVar[] z,
                                               List<DroneSchedule> schedules, int launch) {
        for (int s = 0; s < schedules.size(); s++) {
            DroneSchedule schedule = schedules.get(s);
            if (schedule.launch == launch) {
                double extra = Math.max(data.truckService[launch], schedule.makespan)
                        - data.truckService[launch];
                expr.addTerm(extra, z[s]);
            }
        }
    }

    private static boolean droneForbidden(DroneSchedule schedule, boolean[][] forbiddenDrone) {
        for (int c : schedule.customers) {
            if (forbiddenDrone[schedule.launch][c]) {
                return true;
            }
        }
        return false;
    }

    private static boolean[][] parseArcMatrix(int n, Set<String> keys) {
        boolean[][] matrix = new boolean[n + 1][n + 1];
        if (keys == null) {
            return matrix;
        }
        for (String key : keys) {
            int[] arc = parseArc(key);
            if (arc[0] >= 0 && arc[0] <= n && arc[1] >= 0 && arc[1] <= n) {
                matrix[arc[0]][arc[1]] = true;
            }
        }
        return matrix;
    }

    private static int[] parseArc(String key) {
        int comma = key.indexOf(',');
        return new int[] {
                Integer.parseInt(key.substring(0, comma)),
                Integer.parseInt(key.substring(comma + 1))
        };
    }

    private static double safeHorizon(InstanceData data) {
        if (data.deadline[0] < 1e8) {
            return data.deadline[0];
        }
        double horizon = 0.0;
        for (int i = 1; i <= data.n; i++) {
            horizon = Math.max(horizon,
                    data.deadline[i] + data.truckService[i] + data.truckTime[i][0]);
        }
        return Math.max(1.0, horizon);
    }

    private static double maxTravel(InstanceData data) {
        double max = 0.0;
        for (int i = 0; i <= data.n; i++) {
            for (int j = 0; j <= data.n; j++) {
                max = Math.max(max, data.truckTime[i][j]);
            }
        }
        return max;
    }

    private static double maxDwell(InstanceData data, List<DroneSchedule> schedules) {
        double max = 0.0;
        for (int i = 1; i <= data.n; i++) {
            max = Math.max(max, data.truckService[i]);
        }
        for (DroneSchedule schedule : schedules) {
            max = Math.max(max, schedule.makespan);
        }
        return max;
    }

    private static long customerBit(int customer) {
        return 1L << (customer - 1);
    }

    private static double elapsed(long start) {
        return (System.currentTimeMillis() - start) / 1000.0;
    }

    private static final class MipResult {
        final RouteColumn route;
        final boolean proven;
        final boolean interrupted;
        final int exploredNodes;

        MipResult(RouteColumn route, boolean proven, boolean interrupted, int exploredNodes) {
            this.route = route;
            this.proven = proven;
            this.interrupted = interrupted;
            this.exploredNodes = exploredNodes;
        }
    }
}
