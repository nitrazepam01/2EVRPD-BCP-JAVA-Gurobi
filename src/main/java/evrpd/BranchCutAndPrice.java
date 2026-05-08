package evrpd;

import com.gurobi.gurobi.GRB;
import com.gurobi.gurobi.GRBException;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.EnumMap;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.PriorityQueue;
import java.util.Set;

final class BranchCutAndPrice {
    private static final Comparator<BranchCandidate> SIMPLE_BRANCH_ORDER =
            Comparator.comparingInt((BranchCandidate c) -> c.strategy.ordinal())
                    .thenComparing((BranchCandidate c) -> c.fractionality, Comparator.reverseOrder());

    private static final Comparator<BranchCandidate> PHASE2_ORDER =
            Comparator.comparingDouble((BranchCandidate c) -> c.phase2Score).reversed()
                    .thenComparing((BranchCandidate c) -> c.phase2Tiebreak, Comparator.reverseOrder())
                    .thenComparing((BranchCandidate c) -> c.fractionality, Comparator.reverseOrder());

    private static final Comparator<BranchCandidate> BEST_BRANCH_ORDER =
            Comparator.comparingDouble((BranchCandidate c) -> c.bestScore()).reversed()
                    .thenComparing((BranchCandidate c) -> c.bestTiebreak(), Comparator.reverseOrder())
                    .thenComparing((BranchCandidate c) -> c.fractionality, Comparator.reverseOrder());

    static SolveResult solve(InstanceData data, DroneScheduleEnumerator schedules,
                             List<RouteColumn> initialRoutes, SolverConfig config) throws GRBException {
        long start = System.currentTimeMillis();
        SolveResult best = new SolveResult(Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY,
                List.of(), 0, 0, false, "not solved");

        try (MasterProblem initialMaster = new MasterProblem(data, initialRoutes, List.of(), config)) {
            MasterProblem.IntegerSolveResult ir = initialMaster.solveInteger(initialIntegerTimeLimit(config));
            if (!Double.isInfinite(ir.objective)) {
                long repairDeadline = incumbentRepairDeadline(start, config);
                IncumbentCandidate candidate = improveIncumbent(data, schedules, config,
                        ir.objective, ir.solution, repairDeadline);
                candidate = improveIncumbentWithAlternateSpr(data, schedules, config,
                        candidate, repairDeadline);
                best = best.withPrimal(candidate.objective, candidate.solution);
                System.out.printf("Initial integer RMP UB: %.4f using %d routes%n",
                        ir.objective, ir.solution.size());
                if (candidate.objective + 1e-7 < ir.objective) {
                    System.out.printf("Improved initial UB: %.4f%n", candidate.objective);
                }
            }
        }

        if (!config.useBranching) {
            if (elapsed(start) >= config.timeLimitSeconds) {
                return best.withNotProvenReason("overall time limit").withFinished(false);
            }
            SolverConfig rootConfig = nodeConfigWithinRemaining(config, start);
            ColumnGeneration.Result root = ColumnGeneration.solveNode(data, schedules, initialRoutes,
                    List.of(), Set.of(), Set.of(), Set.of(), Set.of(), rootConfig);
            boolean rootProven = false;
            if (root.lpBound != null) {
                if (root.pricingProven) {
                    best = best.withDual(root.lpBound);
                    rootProven = true;
                } else {
                    best = best.withNotProvenReason(root.notProvenReason);
                }
                best = best.withNodes(1);
                double remaining = config.timeLimitSeconds - elapsed(start);
                if (remaining > 0.25) {
                    MasterProblem.IntegerSolveResult ir = root.master.solveInteger(Math.max(0.1, remaining));
                    if (!Double.isInfinite(ir.objective)) {
                        IncumbentCandidate candidate = improveIncumbent(data, schedules, config,
                                ir.objective, ir.solution, incumbentRepairDeadline(start, config));
                        best = best.withPrimal(candidate.objective, candidate.solution);
                    }
                }
            }
            if (root.master != null) {
                root.master.close();
            }
            if (rootProven && !Double.isInfinite(best.primalBound)
                    && !Double.isInfinite(best.dualBound)
                    && best.dualBound >= best.primalBound - 1e-7) {
                best = best.withDual(best.primalBound);
            }
            return best.withFinished(rootProven);
        }

        PriorityQueue<Node> queue = new PriorityQueue<>((a, b) -> Double.compare(a.bound, b.bound));
        queue.add(new Node(initialRoutes, List.of(), Set.of(), Set.of(), Set.of(), Set.of(),
                0, Double.NEGATIVE_INFINITY));
        int processed = 0;
        double globalLb = Double.NEGATIVE_INFINITY;
        boolean proofAborted = false;
        StrongBranchingState strongBranching = new StrongBranchingState();

        while (!queue.isEmpty() && elapsed(start) < config.timeLimitSeconds && processed < config.maxBcpNodes) {
            Node node = queue.poll();
            if (node.bound >= best.primalBound - 1e-7) {
                continue;
            }
            processed++;
            if (config.verbose) {
                System.out.printf("%nBCP node %d depth=%d open=%d incumbent=%.4f%n",
                        processed, node.depth, queue.size(), best.primalBound);
            }
            SolverConfig nodeConfig = nodeConfigWithinRemaining(config, start);
            ColumnGeneration.Result cg = ColumnGeneration.solveNode(data, schedules, node.initialRoutes,
                    node.constraints, node.forbiddenTruckArcs, node.forbiddenDroneDispatches,
                    node.requiredTruckArcs, node.requiredDroneDispatches, nodeConfig);
            if (cg.lpBound == null) {
                cg.master.close();
                continue;
            }
            if (cg.pricingProven) {
                globalLb = globalLb == Double.NEGATIVE_INFINITY ? cg.lpBound : Math.min(globalLb, cg.lpBound);
                best = best.withDual(globalLb);
            }
            best = best.withNodes(processed);
            if (cg.pricingProven && cg.lpBound >= best.primalBound - 1e-7) {
                cg.master.close();
                continue;
            }
            double remainingForInteger = config.timeLimitSeconds - elapsed(start);
            if (remainingForInteger > 0.25) {
                MasterProblem.IntegerSolveResult ir = cg.master.solveInteger(Math.min(3.0, remainingForInteger));
                if (!Double.isInfinite(ir.objective) && ir.objective < best.primalBound - 1e-7) {
                    IncumbentCandidate candidate = improveIncumbent(data, schedules, config,
                            ir.objective, ir.solution, incumbentRepairDeadline(start, config));
                    best = best.withPrimal(candidate.objective, candidate.solution);
                    System.out.printf("  New incumbent %.4f at node %d%n", candidate.objective, processed);
                }
            }
            if (!cg.pricingProven) {
                best = best.withNotProvenReason(cg.notProvenReason);
                cg.master.close();
                proofAborted = true;
                break;
            }
            if (cg.integer) {
                List<MasterProblem.SolutionValue> sol = cg.master.solutionValues();
                if (cg.lpBound < best.primalBound - 1e-7) {
                    IncumbentCandidate candidate = improveIncumbent(data, schedules, config,
                            cg.lpBound, sol, incumbentRepairDeadline(start, config));
                    best = best.withPrimal(candidate.objective, candidate.solution);
                    System.out.printf("  Integral LP incumbent %.4f%n", candidate.objective);
                }
                cg.master.close();
                continue;
            }
            BranchDecision decision = chooseBranch(data, schedules, node, cg.master, cg.lpBound,
                    config, strongBranching, Math.max(0.0, config.timeLimitSeconds - elapsed(start)));
            if (decision != null) {
                List<RouteColumn> childInitialRoutes = new ArrayList<>(cg.master.routes());
                queue.add(decision.left(node, cg.lpBound, childInitialRoutes));
                queue.add(decision.right(node, cg.lpBound, childInitialRoutes));
                if (config.verbose) {
                    System.out.println("  Branch: " + decision.description);
                }
            }
            cg.master.close();
        }
        boolean finished = queue.isEmpty() && !proofAborted;
        if (finished && !Double.isInfinite(best.primalBound) && !Double.isInfinite(best.dualBound)) {
            best = best.withDual(best.primalBound);
        } else if (!finished && Double.isInfinite(best.dualBound) && best.notProvenReason.isEmpty()) {
            best = best.withNotProvenReason(elapsed(start) >= config.timeLimitSeconds
                    ? "overall time limit"
                    : "BCP proof aborted");
        }
        return best.withFinished(finished);
    }

    private static double initialIntegerTimeLimit(SolverConfig config) {
        double cap = Math.min(20.0, config.timeLimitSeconds);
        if (config.timeLimitSeconds <= 60.0) {
            cap = Math.min(cap, Math.max(1.0, 0.25 * config.timeLimitSeconds));
        }
        return Math.max(0.1, cap);
    }

    private static SolverConfig nodeConfigWithinRemaining(SolverConfig config, long solveStart) {
        double remaining = Math.max(0.1, config.timeLimitSeconds - elapsed(solveStart));
        SolverConfig nodeConfig = config.copy();
        nodeConfig.nodeTimeLimitSeconds = Math.max(0.1,
                Math.min(config.nodeTimeLimitSeconds, remaining));
        nodeConfig.pricingTimeLimitSeconds = Math.max(0.1,
                Math.min(config.pricingTimeLimitSeconds, nodeConfig.nodeTimeLimitSeconds));
        nodeConfig.mipProofTimeLimitSeconds = Math.max(0.1,
                Math.min(config.mipProofTimeLimitSeconds, nodeConfig.nodeTimeLimitSeconds));
        nodeConfig.finalProofReserveSeconds = Math.min(config.finalProofReserveSeconds,
                Math.max(0.0, 0.25 * nodeConfig.nodeTimeLimitSeconds));
        return nodeConfig;
    }

    private static BranchDecision chooseBranch(InstanceData data,
                                               DroneScheduleEnumerator schedules,
                                               Node node,
                                               MasterProblem master,
                                               double parentBound,
                                               SolverConfig config,
                                               StrongBranchingState history,
                                               double remainingTimeSeconds) throws GRBException {
        List<BranchCandidate> candidates = collectBranchCandidates(master, config);
        if (candidates.isEmpty()) {
            return null;
        }
        if (!config.useStrongBranching || remainingTimeSeconds < config.strongBranchMinRemainingTimeSeconds) {
            return chooseSimpleBranch(candidates);
        }

        int phase1Limit = scaledStrongBranchLimit(config.strongBranchPhase1Candidates, node.depth);
        List<BranchCandidate> phase1 = selectPhase1Candidates(candidates, history, phase1Limit);
        if (phase1.isEmpty()) {
            return chooseSimpleBranch(candidates);
        }

        List<RouteColumn> currentRoutes = new ArrayList<>(master.routes());
        List<AdaptedRoundedCapacityCut> currentCuts = new ArrayList<>(master.cuts());
        List<SubsetRowCut> currentSubsetCuts = new ArrayList<>(master.subsetRowCuts());

        for (BranchCandidate candidate : phase1) {
            evaluateRestrictedMasterCandidate(data, node, candidate, currentRoutes,
                    currentCuts, currentSubsetCuts, parentBound, config);
        }
        phase1.sort(PHASE2_ORDER);
        int phase2Limit = Math.min(phase1.size(),
                scaledStrongBranchLimit(config.strongBranchPhase2Candidates, node.depth));
        if (phase2Limit <= 0) {
            return chooseSimpleBranch(candidates);
        }
        List<BranchCandidate> phase2 = new ArrayList<>(phase1.subList(0, phase2Limit));

        SolverConfig phase3Config = strongBranchingPhase3Config(config, node.depth,
                remainingTimeSeconds, phase2.size());
        int phase3Limit = Math.min(phase2.size(),
                scaledStrongBranchLimit(config.strongBranchPhase3Candidates, node.depth));
        if (phase3Limit > 0 && phase3Config.nodeTimeLimitSeconds > 0.0) {
            for (int i = 0; i < phase3Limit; i++) {
                evaluateHeuristicCgCandidate(data, schedules, node, phase2.get(i), currentRoutes,
                        currentCuts, currentSubsetCuts, parentBound, phase3Config);
            }
        }
        for (BranchCandidate candidate : phase2) {
            history.record(candidate);
        }
        phase2.sort(BEST_BRANCH_ORDER);
        return phase2.get(0).decision;
    }

    private static List<BranchCandidate> collectBranchCandidates(MasterProblem master,
                                                                 SolverConfig config) throws GRBException {
        List<MasterProblem.SolutionValue> vals = master.solutionValues();
        List<BranchCandidate> candidates = new ArrayList<>();
        double vehicles = 0.0;
        double drones = 0.0;
        int maxD = master.data.maxDronesPerTruck;
        double[] byDroneCount = new double[maxD + 1];
        for (MasterProblem.SolutionValue v : vals) {
            vehicles += v.value;
            drones += v.value * v.route.droneCount;
            if (v.route.droneCount >= 0 && v.route.droneCount <= maxD) {
                byDroneCount[v.route.droneCount] += v.value;
            }
        }
        if (frac(vehicles)) {
            int fl = (int) Math.floor(vehicles);
            candidates.add(new BranchCandidate("vehicles", BranchStrategy.VEHICLE_COUNT,
                    fractionality(vehicles),
                    BranchDecision.simple("vehicles=" + vehicles,
                            new BranchConstraint(BranchConstraint.Type.VEHICLE_COUNT, GRB.LESS_EQUAL, fl, 0, 0),
                            new BranchConstraint(BranchConstraint.Type.VEHICLE_COUNT, GRB.GREATER_EQUAL, fl + 1, 0, 0),
                            null, null)));
        }
        if (frac(drones)) {
            int fl = (int) Math.floor(drones);
            candidates.add(new BranchCandidate("drones", BranchStrategy.DRONE_COUNT,
                    fractionality(drones),
                    BranchDecision.simple("drones=" + drones,
                            new BranchConstraint(BranchConstraint.Type.DRONE_COUNT, GRB.LESS_EQUAL, fl, 0, 0),
                            new BranchConstraint(BranchConstraint.Type.DRONE_COUNT, GRB.GREATER_EQUAL, fl + 1, 0, 0),
                            null, null)));
        }
        for (int d = 0; d <= maxD; d++) {
            if (!frac(byDroneCount[d])) {
                continue;
            }
            int fl = (int) Math.floor(byDroneCount[d]);
            candidates.add(new BranchCandidate("u^" + d, BranchStrategy.DRONE_LEVEL_COUNT,
                    fractionality(byDroneCount[d]),
                    BranchDecision.simple("u^" + d + "=" + byDroneCount[d],
                            new BranchConstraint(BranchConstraint.Type.DRONE_LEVEL_COUNT, GRB.LESS_EQUAL, fl, d, 0),
                            new BranchConstraint(BranchConstraint.Type.DRONE_LEVEL_COUNT, GRB.GREATER_EQUAL, fl + 1, d, 0),
                            null, null)));
        }
        candidates.addAll(collectTruckArcCandidates(master.data, vals, config));
        candidates.addAll(collectDroneDispatchCandidates(master.data, vals, config));
        return candidates;
    }

    private static List<BranchCandidate> collectTruckArcCandidates(InstanceData data,
                                                                   List<MasterProblem.SolutionValue> vals,
                                                                   SolverConfig config) {
        List<BranchCandidate> candidates = new ArrayList<>();
        for (int i = 0; i <= data.n; i++) {
            for (int j = 0; j <= data.n; j++) {
                if (i == j) {
                    continue;
                }
                double flow = 0.0;
                for (MasterProblem.SolutionValue v : vals) {
                    flow += v.value * v.route.directedTruckArcCoeff(i, j);
                }
                double frac = fractionality(flow);
                if (frac <= 1e-6) {
                    continue;
                }
                String key = PricingSolver.key(i, j);
                candidates.add(new BranchCandidate("truck:" + key, BranchStrategy.TRUCK_ARC, frac,
                        BranchDecision.simple("truckArc(" + i + "," + j + ")=" + flow,
                                new BranchConstraint(BranchConstraint.Type.TRUCK_ARC, GRB.LESS_EQUAL, 0.0, i, j),
                                new BranchConstraint(BranchConstraint.Type.TRUCK_ARC, GRB.GREATER_EQUAL, 1.0, i, j),
                                key, null)));
            }
        }
        candidates.sort(Comparator.comparingDouble((BranchCandidate c) -> c.fractionality).reversed());
        if (candidates.size() > config.strongBranchMaxArcCandidates) {
            return new ArrayList<>(candidates.subList(0, config.strongBranchMaxArcCandidates));
        }
        return candidates;
    }

    private static List<BranchCandidate> collectDroneDispatchCandidates(InstanceData data,
                                                                        List<MasterProblem.SolutionValue> vals,
                                                                        SolverConfig config) {
        List<BranchCandidate> candidates = new ArrayList<>();
        for (int i = 1; i <= data.n; i++) {
            for (int j = 1; j <= data.n; j++) {
                if (i == j) {
                    continue;
                }
                double flow = 0.0;
                for (MasterProblem.SolutionValue v : vals) {
                    flow += v.value * v.route.droneDispatchCoeff(i, j);
                }
                double frac = fractionality(flow);
                if (frac <= 1e-6) {
                    continue;
                }
                String key = PricingSolver.key(i, j);
                candidates.add(new BranchCandidate("drone:" + key, BranchStrategy.DRONE_DISPATCH, frac,
                        BranchDecision.simple("drone(" + i + "," + j + ")=" + flow,
                                new BranchConstraint(BranchConstraint.Type.DRONE_DISPATCH, GRB.LESS_EQUAL, 0.0, i, j),
                                new BranchConstraint(BranchConstraint.Type.DRONE_DISPATCH, GRB.GREATER_EQUAL, 1.0, i, j),
                                null, key)));
            }
        }
        candidates.sort(Comparator.comparingDouble((BranchCandidate c) -> c.fractionality).reversed());
        if (candidates.size() > Math.max(2, config.strongBranchPhase1Candidates / 2)) {
            return new ArrayList<>(candidates.subList(0, Math.max(2, config.strongBranchPhase1Candidates / 2)));
        }
        return candidates;
    }

    private static BranchDecision chooseSimpleBranch(List<BranchCandidate> candidates) {
        candidates.sort(SIMPLE_BRANCH_ORDER);
        return candidates.isEmpty() ? null : candidates.get(0).decision;
    }

    private static List<BranchCandidate> selectPhase1Candidates(List<BranchCandidate> candidates,
                                                                StrongBranchingState history,
                                                                int limit) {
        limit = Math.min(limit, candidates.size());
        List<BranchCandidate> selected = new ArrayList<>();
        Set<String> picked = new HashSet<>();

        List<BranchCandidate> historical = new ArrayList<>();
        for (BranchCandidate candidate : candidates) {
            if (history.has(candidate)) {
                historical.add(candidate);
            }
        }
        historical.sort((a, b) -> Double.compare(history.selectionScore(b), history.selectionScore(a)));
        int historySlots = Math.min(limit / 2, historical.size());
        for (int i = 0; i < historySlots; i++) {
            BranchCandidate candidate = historical.get(i);
            if (picked.add(candidate.key)) {
                selected.add(candidate);
            }
        }

        Map<BranchStrategy, List<BranchCandidate>> byStrategy = new HashMap<>();
        for (BranchStrategy strategy : BranchStrategy.values()) {
            byStrategy.put(strategy, new ArrayList<>());
        }
        for (BranchCandidate candidate : candidates) {
            byStrategy.get(candidate.strategy).add(candidate);
        }
        for (List<BranchCandidate> group : byStrategy.values()) {
            group.sort((a, b) -> Double.compare(history.selectionScore(b), history.selectionScore(a)));
        }

        boolean progress = true;
        while (selected.size() < limit && progress) {
            progress = false;
            for (BranchStrategy strategy : BranchStrategy.values()) {
                List<BranchCandidate> group = byStrategy.get(strategy);
                for (BranchCandidate candidate : group) {
                    if (picked.add(candidate.key)) {
                        selected.add(candidate);
                        progress = true;
                        break;
                    }
                }
                if (selected.size() >= limit) {
                    break;
                }
            }
        }
        return selected;
    }

    private static void evaluateRestrictedMasterCandidate(InstanceData data,
                                                          Node node,
                                                          BranchCandidate candidate,
                                                          List<RouteColumn> currentRoutes,
                                                          List<AdaptedRoundedCapacityCut> currentCuts,
                                                          List<SubsetRowCut> currentSubsetCuts,
                                                          double parentBound,
                                                          SolverConfig config) throws GRBException {
        Node left = candidate.decision.left(node, parentBound, currentRoutes);
        Node right = candidate.decision.right(node, parentBound, currentRoutes);
        double leftBound = solveRestrictedMasterChild(data, left, currentCuts, currentSubsetCuts, config);
        double rightBound = solveRestrictedMasterChild(data, right, currentCuts, currentSubsetCuts, config);
        candidate.recordPhase2(parentBound, leftBound, rightBound);
    }

    private static double solveRestrictedMasterChild(InstanceData data,
                                                     Node node,
                                                     List<AdaptedRoundedCapacityCut> currentCuts,
                                                     List<SubsetRowCut> currentSubsetCuts,
                                                     SolverConfig config) throws GRBException {
        try (MasterProblem child = new MasterProblem(data, node.initialRoutes, node.constraints, config)) {
            seedCuts(child, currentCuts, currentSubsetCuts);
            Double lp = child.solveLp();
            return lp == null ? Double.POSITIVE_INFINITY : lp;
        }
    }

    private static void evaluateHeuristicCgCandidate(InstanceData data,
                                                     DroneScheduleEnumerator schedules,
                                                     Node node,
                                                     BranchCandidate candidate,
                                                     List<RouteColumn> currentRoutes,
                                                     List<AdaptedRoundedCapacityCut> currentCuts,
                                                     List<SubsetRowCut> currentSubsetCuts,
                                                     double parentBound,
                                                     SolverConfig phase3Config) throws GRBException {
        Node left = candidate.decision.left(node, parentBound, currentRoutes);
        Node right = candidate.decision.right(node, parentBound, currentRoutes);
        double leftBound = solveHeuristicCgChild(data, schedules, left, currentCuts, currentSubsetCuts,
                phase3Config);
        double rightBound = solveHeuristicCgChild(data, schedules, right, currentCuts, currentSubsetCuts,
                phase3Config);
        candidate.recordPhase3(parentBound, leftBound, rightBound);
    }

    private static double solveHeuristicCgChild(InstanceData data,
                                                DroneScheduleEnumerator schedules,
                                                Node node,
                                                List<AdaptedRoundedCapacityCut> currentCuts,
                                                List<SubsetRowCut> currentSubsetCuts,
                                                SolverConfig phase3Config) throws GRBException {
        ColumnGeneration.Result result = ColumnGeneration.solveNode(data, schedules, node.initialRoutes,
                node.constraints, node.forbiddenTruckArcs, node.forbiddenDroneDispatches,
                node.requiredTruckArcs, node.requiredDroneDispatches,
                phase3Config, currentCuts, currentSubsetCuts, false);
        try {
            return result.lpBound == null ? Double.POSITIVE_INFINITY : result.lpBound;
        } finally {
            if (result.master != null) {
                result.master.close();
            }
        }
    }

    private static void seedCuts(MasterProblem master,
                                 List<AdaptedRoundedCapacityCut> currentCuts,
                                 List<SubsetRowCut> currentSubsetCuts) throws GRBException {
        for (AdaptedRoundedCapacityCut cut : currentCuts) {
            master.addCut(cut);
        }
        for (SubsetRowCut cut : currentSubsetCuts) {
            master.addSubsetRowCut(cut);
        }
    }

    private static SolverConfig strongBranchingPhase3Config(SolverConfig base,
                                                            int depth,
                                                            double remainingTimeSeconds,
                                                            int candidateCount) {
        SolverConfig c = base.copy();
        double depthScale = 1.0 / (1.0 + 0.5 * Math.max(0, depth));
        double budgetCap = remainingTimeSeconds / Math.max(6.0, 2.0 * Math.max(1, candidateCount));
        double nodeBudget = Math.min(base.strongBranchPhase3NodeTimeSeconds * depthScale, budgetCap);
        if (nodeBudget <= 0.0) {
            c.nodeTimeLimitSeconds = 0.0;
            return c;
        }
        c.useBranching = false;
        c.useStrongBranching = false;
        c.useFinalProofPricing = false;
        c.useMipProofPricing = false;
        c.useMipPricingPrecheck = false;
        c.useInspectionPool = false;
        c.useProofInspectionPool = false;
        c.useRouteEliminationImprover = false;
        c.useSolutionImprover = false;
        c.useDeepSolutionImprover = false;
        c.verbose = false;
        c.nodeTimeLimitSeconds = Math.max(0.5, nodeBudget);
        c.pricingTimeLimitSeconds = Math.max(0.25, Math.min(
                base.strongBranchPhase3PricingTimeSeconds * depthScale, 0.5 * c.nodeTimeLimitSeconds));
        c.maxCgIterations = Math.min(base.maxCgIterations, 40);
        return c;
    }

    private static int scaledStrongBranchLimit(int base, int depth) {
        if (base <= 1) {
            return 1;
        }
        double scaled = base / (1.0 + 0.5 * Math.max(0, depth));
        return Math.max(1, (int) Math.ceil(scaled));
    }

    private static double productRule(double parentBound, double leftBound, double rightBound) {
        return branchGain(parentBound, leftBound) * branchGain(parentBound, rightBound);
    }

    private static double branchGain(double parentBound, double childBound) {
        if (Double.isInfinite(childBound)) {
            return Math.max(1.0, Math.abs(parentBound) + 1.0);
        }
        return Math.max(1e-4, childBound - parentBound);
    }

    private static double fractionality(double value) {
        return Math.abs(value - Math.rint(value));
    }

    private static boolean frac(double x) {
        return Math.abs(x - Math.rint(x)) > 1e-5;
    }

    private static double elapsed(long start) {
        return (System.currentTimeMillis() - start) / 1000.0;
    }

    private static long incumbentRepairDeadline(long start, SolverConfig config) {
        double remaining = config.timeLimitSeconds - elapsed(start);
        double reserve = config.useSolutionImprover ? 35.0 : 5.0;
        if (remaining <= reserve + 0.25) {
            return System.currentTimeMillis();
        }
        return System.currentTimeMillis() + (long) ((remaining - reserve) * 1000.0);
    }

    private static IncumbentCandidate improveIncumbent(InstanceData data, DroneScheduleEnumerator schedules,
                                                       SolverConfig config, double objective,
                                                       List<MasterProblem.SolutionValue> solution,
                                                       long deadlineMillis) {
        double bestObjective = objective;
        List<MasterProblem.SolutionValue> bestSolution = solution;
        if (config.useRouteEliminationImprover) {
            SolutionImprover.Result merged = SolutionImprover.improveByRouteElimination(
                    data, schedules, config, bestSolution, deadlineMillis);
            if (merged != null && merged.objective + 1e-7 < bestObjective) {
                bestObjective = merged.objective;
                bestSolution = merged.solution;
            }
        }
        if (config.useSolutionImprover) {
            SolutionImprover.Result improved = SolutionImprover.improve(data, schedules, config,
                    bestSolution, deadlineMillis);
            if (improved != null && improved.objective + 1e-7 < bestObjective) {
                bestObjective = improved.objective;
                bestSolution = improved.solution;
            }
        }
        return new IncumbentCandidate(bestObjective, bestSolution);
    }

    private static IncumbentCandidate improveIncumbentWithAlternateSpr(InstanceData data,
                                                                       DroneScheduleEnumerator schedules,
                                                                       SolverConfig config,
                                                                       IncumbentCandidate candidate,
                                                                       long deadlineMillis) {
        int limit = config.alternateSprRepairCustomerLimit;
        if (System.currentTimeMillis() >= deadlineMillis || data.n < 20
                || limit <= 0 || !config.useSprPruning || config.exactMode
                || limit <= config.sprExactCustomerLimit) {
            return candidate;
        }
        SolverConfig alt = config.copy();
        alt.sprExactCustomerLimit = limit;
        alt.useFullMixedSpr = false;
        DroneScheduleEnumerator altSchedules = new DroneScheduleEnumerator(data, alt);
        altSchedules.enumerate();
        IncumbentCandidate repaired = improveIncumbent(data, altSchedules, config,
                candidate.objective, candidate.solution, deadlineMillis);
        if (repaired.objective + 1e-7 < candidate.objective) {
            return repaired;
        }
        return candidate;
    }

    private enum BranchStrategy {
        VEHICLE_COUNT,
        DRONE_COUNT,
        DRONE_LEVEL_COUNT,
        TRUCK_ARC,
        DRONE_DISPATCH
    }

    private static final class IncumbentCandidate {
        final double objective;
        final List<MasterProblem.SolutionValue> solution;

        IncumbentCandidate(double objective, List<MasterProblem.SolutionValue> solution) {
            this.objective = objective;
            this.solution = solution;
        }
    }

    private static final class BranchCandidate {
        final String key;
        final BranchStrategy strategy;
        final double fractionality;
        final BranchDecision decision;
        double phase2Score = Double.NEGATIVE_INFINITY;
        double phase2Tiebreak = Double.NEGATIVE_INFINITY;
        double phase2LeftGain = Double.NEGATIVE_INFINITY;
        double phase2RightGain = Double.NEGATIVE_INFINITY;
        double phase3Score = Double.NEGATIVE_INFINITY;
        double phase3Tiebreak = Double.NEGATIVE_INFINITY;
        double phase3LeftGain = Double.NEGATIVE_INFINITY;
        double phase3RightGain = Double.NEGATIVE_INFINITY;

        BranchCandidate(String key, BranchStrategy strategy, double fractionality, BranchDecision decision) {
            this.key = key;
            this.strategy = strategy;
            this.fractionality = fractionality;
            this.decision = decision;
        }

        double bestScore() {
            return Double.isFinite(phase3Score) ? phase3Score : phase2Score;
        }

        double bestTiebreak() {
            return Double.isFinite(phase3Tiebreak) ? phase3Tiebreak : phase2Tiebreak;
        }

        double bestLeftGain() {
            return Double.isFinite(phase3LeftGain) ? phase3LeftGain : phase2LeftGain;
        }

        double bestRightGain() {
            return Double.isFinite(phase3RightGain) ? phase3RightGain : phase2RightGain;
        }

        private void recordPhase2(double parentBound, double leftBound, double rightBound) {
            phase2LeftGain = branchGain(parentBound, leftBound);
            phase2RightGain = branchGain(parentBound, rightBound);
            phase2Score = phase2LeftGain * phase2RightGain;
            phase2Tiebreak = phase2LeftGain + phase2RightGain;
        }

        private void recordPhase3(double parentBound, double leftBound, double rightBound) {
            phase3LeftGain = branchGain(parentBound, leftBound);
            phase3RightGain = branchGain(parentBound, rightBound);
            phase3Score = phase3LeftGain * phase3RightGain;
            phase3Tiebreak = phase3LeftGain + phase3RightGain;
        }
    }

    private static final class StrongBranchingState {
        final Map<String, HistoryEntry> keyHistory = new HashMap<>();
        final EnumMap<BranchStrategy, HistoryEntry> strategyHistory = new EnumMap<>(BranchStrategy.class);

        boolean has(BranchCandidate candidate) {
            return keyHistory.containsKey(candidate.key) || strategyHistory.containsKey(candidate.strategy);
        }

        double selectionScore(BranchCandidate candidate) {
            HistoryEntry keyEntry = keyHistory.get(candidate.key);
            HistoryEntry strategyEntry = strategyHistory.get(candidate.strategy);
            double historical = Double.NEGATIVE_INFINITY;
            if (keyEntry != null) {
                historical = keyEntry.selectionScore();
            } else if (strategyEntry != null) {
                historical = 0.75 * strategyEntry.selectionScore();
            }
            double fractionality = Math.max(1e-6, candidate.fractionality);
            if (!Double.isFinite(historical) || historical <= 0.0) {
                return fractionality;
            }
            return historical * (0.5 + fractionality) + 1e-3 * fractionality;
        }

        void record(BranchCandidate candidate) {
            double score = candidate.bestScore();
            double leftGain = candidate.bestLeftGain();
            double rightGain = candidate.bestRightGain();
            if (!Double.isFinite(score) || !Double.isFinite(leftGain) || !Double.isFinite(rightGain)) {
                return;
            }
            keyHistory.computeIfAbsent(candidate.key, k -> new HistoryEntry())
                    .record(score, leftGain, rightGain);
            strategyHistory.computeIfAbsent(candidate.strategy, k -> new HistoryEntry())
                    .record(score, leftGain, rightGain);
        }
    }

    private static final class HistoryEntry {
        int observations;
        double averageScore;
        double averageLeftGain;
        double averageRightGain;
        double lastScore;

        void record(double score, double leftGain, double rightGain) {
            double weight = observations == 0 ? 1.0 : 0.30;
            averageScore = smooth(averageScore, score, weight, observations);
            averageLeftGain = smooth(averageLeftGain, leftGain, weight, observations);
            averageRightGain = smooth(averageRightGain, rightGain, weight, observations);
            lastScore = score;
            observations++;
        }

        double selectionScore() {
            if (observations == 0) {
                return Double.NEGATIVE_INFINITY;
            }
            double balancedGain = Math.min(averageLeftGain, averageRightGain)
                    + 0.05 * (averageLeftGain + averageRightGain);
            return 0.70 * averageScore + 0.20 * balancedGain + 0.10 * lastScore;
        }

        private static double smooth(double oldValue, double newValue, double weight, int observations) {
            if (observations == 0 || !Double.isFinite(oldValue)) {
                return newValue;
            }
            return weight * newValue + (1.0 - weight) * oldValue;
        }
    }

    static final class Node {
        final List<RouteColumn> initialRoutes;
        final List<BranchConstraint> constraints;
        final Set<String> forbiddenTruckArcs;
        final Set<String> forbiddenDroneDispatches;
        final Set<String> requiredTruckArcs;
        final Set<String> requiredDroneDispatches;
        final int depth;
        final double bound;

        Node(List<RouteColumn> initialRoutes, List<BranchConstraint> constraints, Set<String> forbiddenTruckArcs,
             Set<String> forbiddenDroneDispatches, Set<String> requiredTruckArcs,
             Set<String> requiredDroneDispatches, int depth, double bound) {
            this.initialRoutes = new ArrayList<>(initialRoutes);
            this.constraints = new ArrayList<>(constraints);
            this.forbiddenTruckArcs = new HashSet<>(forbiddenTruckArcs);
            this.forbiddenDroneDispatches = new HashSet<>(forbiddenDroneDispatches);
            this.requiredTruckArcs = new HashSet<>(requiredTruckArcs);
            this.requiredDroneDispatches = new HashSet<>(requiredDroneDispatches);
            this.depth = depth;
            this.bound = bound;
        }
    }

    static final class BranchDecision {
        final String description;
        final BranchConstraint left;
        final BranchConstraint right;
        final String forbiddenTruck;
        final String forbiddenDrone;

        BranchDecision(String description, BranchConstraint left, BranchConstraint right,
                       String forbiddenTruck, String forbiddenDrone) {
            this.description = description;
            this.left = left;
            this.right = right;
            this.forbiddenTruck = forbiddenTruck;
            this.forbiddenDrone = forbiddenDrone;
        }

        static BranchDecision simple(String description, BranchConstraint left, BranchConstraint right,
                                     String forbiddenTruck, String forbiddenDrone) {
            return new BranchDecision(description, left, right, forbiddenTruck, forbiddenDrone);
        }

        Node left(Node parent, double bound, List<RouteColumn> childInitialRoutes) {
            List<BranchConstraint> cs = new ArrayList<>(parent.constraints);
            cs.add(left);
            Set<String> ft = new HashSet<>(parent.forbiddenTruckArcs);
            Set<String> fd = new HashSet<>(parent.forbiddenDroneDispatches);
            Set<String> rt = new HashSet<>(parent.requiredTruckArcs);
            Set<String> rd = new HashSet<>(parent.requiredDroneDispatches);
            if (forbiddenTruck != null) {
                ft.add(forbiddenTruck);
            }
            if (forbiddenDrone != null) {
                fd.add(forbiddenDrone);
            }
            return new Node(childInitialRoutes, cs, ft, fd, rt, rd, parent.depth + 1, bound);
        }

        Node right(Node parent, double bound, List<RouteColumn> childInitialRoutes) {
            List<BranchConstraint> cs = new ArrayList<>(parent.constraints);
            cs.add(right);
            Set<String> rt = new HashSet<>(parent.requiredTruckArcs);
            Set<String> rd = new HashSet<>(parent.requiredDroneDispatches);
            return new Node(childInitialRoutes, cs, parent.forbiddenTruckArcs, parent.forbiddenDroneDispatches,
                    rt, rd, parent.depth + 1, bound);
        }
    }

    static final class SolveResult {
        final double primalBound;
        final double dualBound;
        final List<MasterProblem.SolutionValue> solution;
        final int nodes;
        final int status;
        final boolean finished;
        final String notProvenReason;

        SolveResult(double primalBound, double dualBound, List<MasterProblem.SolutionValue> solution,
                    int nodes, int status, boolean finished, String notProvenReason) {
            this.primalBound = primalBound;
            this.dualBound = dualBound;
            this.solution = solution;
            this.nodes = nodes;
            this.status = status;
            this.finished = finished;
            this.notProvenReason = notProvenReason == null ? "" : notProvenReason;
        }

        SolveResult withPrimal(double ub, List<MasterProblem.SolutionValue> sol) {
            if (ub >= primalBound - 1e-7) {
                return this;
            }
            return new SolveResult(ub, dualBound, sol, nodes, status, finished, notProvenReason);
        }

        SolveResult withDual(double lb) {
            return new SolveResult(primalBound, lb, solution, nodes, status, finished, "");
        }

        SolveResult withNodes(int n) {
            return new SolveResult(primalBound, dualBound, solution, n, status, finished, notProvenReason);
        }

        SolveResult withFinished(boolean done) {
            return new SolveResult(primalBound, dualBound, solution, nodes, status, done, notProvenReason);
        }

        SolveResult withNotProvenReason(String reason) {
            if (reason == null || reason.isBlank()) {
                return this;
            }
            return new SolveResult(primalBound, dualBound, solution, nodes, status, finished, reason);
        }

        double gapPct() {
            if (Double.isInfinite(primalBound) || Double.isInfinite(dualBound) || primalBound == 0.0) {
                return Double.POSITIVE_INFINITY;
            }
            return Math.max(0.0, 100.0 * (primalBound - dualBound) / Math.abs(primalBound));
        }
    }
}
