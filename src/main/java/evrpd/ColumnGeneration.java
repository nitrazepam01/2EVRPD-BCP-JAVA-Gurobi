package evrpd;

import com.gurobi.gurobi.GRBException;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.Comparator;
import java.util.List;
import java.util.Set;

final class ColumnGeneration {
    static Result solveNode(InstanceData data, DroneScheduleEnumerator scheduleEnumerator,
                            List<RouteColumn> initialRoutes,
                            List<BranchConstraint> branchConstraints,
                            Set<String> forbiddenTruckArcs,
                            Set<String> forbiddenDroneDispatches,
                            Set<String> requiredTruckArcs,
                            Set<String> requiredDroneDispatches,
                            SolverConfig config) throws GRBException {
        return solveNode(data, scheduleEnumerator, initialRoutes, branchConstraints,
                forbiddenTruckArcs, forbiddenDroneDispatches,
                requiredTruckArcs, requiredDroneDispatches,
                config, List.of(), List.of(), true);
    }

    static Result solveNode(InstanceData data, DroneScheduleEnumerator scheduleEnumerator,
                            List<RouteColumn> initialRoutes,
                            List<BranchConstraint> branchConstraints,
                            Set<String> forbiddenTruckArcs,
                            Set<String> forbiddenDroneDispatches,
                            Set<String> requiredTruckArcs,
                            Set<String> requiredDroneDispatches,
                            SolverConfig config,
                            List<AdaptedRoundedCapacityCut> initialCuts,
                            List<SubsetRowCut> initialSubsetRowCuts,
                            boolean allowCutGeneration) throws GRBException {
        MasterProblem master = new MasterProblem(data, initialRoutes, branchConstraints, config);
        seedCuts(master, initialCuts, initialSubsetRowCuts);
        PricingSolver pricing = new PricingSolver(data, scheduleEnumerator, config);
        PricingSolver alternatePricing = buildAlternatePricing(data, config);
        long start = System.currentTimeMillis();
        Set<String> signatures = new HashSet<>();
        for (RouteColumn route : initialRoutes) {
            signatures.add(route.signature);
        }
        Double lp = null;
        StabilizationState stabilization = new StabilizationState(config);
        List<RouteColumn> inspectionPool = new ArrayList<>();
        PricingSolver.PricingStats previousPricingStats = null;
        double previousLp = Double.NaN;
        for (int iter = 1; iter <= config.maxCgIterations; iter++) {
            if ((System.currentTimeMillis() - start) / 1000.0 > config.nodeTimeLimitSeconds) {
                boolean integer = false;
                Double finalLp = master.solveLp();
                if (finalLp != null) {
                    lp = finalLp;
                    integer = master.isIntegerSolution();
                }
                return new Result(lp, master, integer, false, "node time limit");
            }
            lp = master.solveLp();
            if (lp == null) {
                return new Result(null, master, false, false, "LP solve failed");
            }
            DualValues duals = master.duals();
            List<RouteColumn> inspectionColumns = inspectPool(config, master, signatures, duals,
                    inspectionPool, config.useInspectionPool);
            if (!inspectionColumns.isEmpty()) {
                for (RouteColumn route : inspectionColumns) {
                    signatures.add(route.signature);
                    master.addRoute(route);
                }
                if (config.verbose && (iter <= 5 || iter % 10 == 0)) {
                    System.out.printf("  CG iter %d: lp=%.4f inspect add=%d pool=%d cuts=%d%n",
                            iter, lp, inspectionColumns.size(), inspectionPool.size(), master.cuts().size());
                }
                if (config.printPricingStats) {
                    System.out.printf("  Pricing stats iter %d: inspect add=%d pool=%d%n",
                            iter, inspectionColumns.size(), inspectionPool.size());
                }
                stabilization.accept(duals);
                previousPricingStats = null;
                continue;
            }
            if (shouldReserveFinalProof(config, start)) {
                PricingSolver.PricingResult proofResult = runFinalProofPricing(data, scheduleEnumerator,
                        config, pricing, master, signatures, duals, inspectionPool,
                        forbiddenTruckArcs, forbiddenDroneDispatches,
                        requiredTruckArcs, requiredDroneDispatches, start, iter);
                if (!proofResult.columns.isEmpty()) {
                    List<RouteColumn> proofColumns = enumeratedRoutesToAdd(config, proofResult);
                    for (RouteColumn route : proofColumns) {
                        signatures.add(route.signature);
                        master.addRoute(route);
                    }
                    archiveInspectionPool(config, inspectionPool, proofResult.pool, signatures);
                    previousPricingStats = proofResult.stats;
                    if (config.verbose && (iter <= 5 || iter % 10 == 0)) {
                        System.out.printf("  CG iter %d: lp=%.4f reserve-proof add=%d cuts=%d%n",
                                iter, lp, proofColumns.size(), master.cuts().size());
                    }
                    continue;
                }
                archiveInspectionPool(config, inspectionPool, proofResult.pool, signatures);
                if (proofResult.provesNoNegativeColumns()) {
                    previousPricingStats = proofResult.stats;
                    if (addCuts(data, master, config, iter, lp, allowCutGeneration)) {
                        continue;
                    }
                    boolean integer = master.isIntegerSolution();
                    return new Result(lp, master, integer, true, "");
                }
                boolean integer = master.isIntegerSolution();
                String reason = proofResult.stats == null
                        ? "final proof pricing did not complete"
                        : proofResult.stats.notProvenReasons();
                return new Result(lp, master, integer, false, reason);
            }
            stabilization.beginIteration(duals, lp, previousLp);
            boolean mipPrecheckOnly = false;
            PricingSolver.PricingResult pricingResult = runMipPrecheckPricing(data, scheduleEnumerator,
                    config, master, signatures, duals, previousPricingStats,
                    forbiddenTruckArcs, forbiddenDroneDispatches,
                    requiredTruckArcs, requiredDroneDispatches, start, iter);
            if (pricingResult == null) {
                pricingResult = priceInStages(config, pricing, master, signatures,
                        duals, stabilization, forbiddenTruckArcs, forbiddenDroneDispatches,
                        requiredTruckArcs, requiredDroneDispatches, iter);
                pricingResult = mergeAlternatePricing(config, alternatePricing, master, signatures,
                        duals, stabilization, forbiddenTruckArcs, forbiddenDroneDispatches,
                        requiredTruckArcs, requiredDroneDispatches, iter, pricingResult);
            } else {
                mipPrecheckOnly = true;
            }
            if (config.printPricingStats && pricingResult.stats != null) {
                System.out.printf("  Pricing stats iter %d: %s%n", iter, pricingResult.stats.summary());
            }
            List<RouteColumn> columns = pricingResult.columns;
            if (!columns.isEmpty()) {
                stabilization.accept(duals);
                List<RouteColumn> routesToAdd = enumeratedRoutesToAdd(config, pricingResult);
                for (RouteColumn route : routesToAdd) {
                    signatures.add(route.signature);
                    master.addRoute(route);
                }
                archiveInspectionPool(config, inspectionPool, pricingResult.pool, signatures);
                if (shouldAttemptEarlyProofPricing(config, pricingResult, iter)) {
                    PricingSolver.PricingResult proofResult = runFinalProofPricing(data, scheduleEnumerator,
                            config, pricing, master, signatures, duals, inspectionPool,
                            forbiddenTruckArcs, forbiddenDroneDispatches,
                            requiredTruckArcs, requiredDroneDispatches, start, iter);
                    if (!proofResult.columns.isEmpty()) {
                        List<RouteColumn> proofColumns = enumeratedRoutesToAdd(config, proofResult);
                        for (RouteColumn route : proofColumns) {
                            signatures.add(route.signature);
                            master.addRoute(route);
                        }
                        archiveInspectionPool(config, inspectionPool, proofResult.pool, signatures);
                        if (config.verbose && (iter <= 5 || iter % 10 == 0)) {
                            System.out.printf("  CG iter %d: lp=%.4f early-proof add=%d cuts=%d%n",
                                    iter, lp, proofColumns.size(), master.cuts().size());
                        }
                    }
                }
                previousPricingStats = pricingResult.stats;
                previousLp = lp;
                if (config.verbose && (iter <= 5 || iter % 10 == 0)) {
                    System.out.printf("  CG iter %d: lp=%.4f cols=%d add=%d cuts=%d%n",
                            iter, lp, master.routes().size(), routesToAdd.size(), master.cuts().size());
                }
                continue;
            }
            archiveInspectionPool(config, inspectionPool, pricingResult.pool, signatures);
            if (!pricingResult.provesNoNegativeColumns()) {
                stabilization.reject(duals);
                PricingSolver.PricingResult proofResult = runFinalProofPricing(data, scheduleEnumerator,
                        config, pricing, master, signatures, duals, inspectionPool,
                        forbiddenTruckArcs, forbiddenDroneDispatches,
                        requiredTruckArcs, requiredDroneDispatches, start, iter);
                if (!proofResult.columns.isEmpty()) {
                    List<RouteColumn> proofColumns = enumeratedRoutesToAdd(config, proofResult);
                    for (RouteColumn route : proofColumns) {
                        signatures.add(route.signature);
                        master.addRoute(route);
                    }
                    archiveInspectionPool(config, inspectionPool, proofResult.pool, signatures);
                    if (config.verbose && (iter <= 5 || iter % 10 == 0)) {
                        System.out.printf("  CG iter %d: lp=%.4f final-proof add=%d cuts=%d%n",
                                iter, lp, proofColumns.size(), master.cuts().size());
                    }
                    previousPricingStats = proofResult.stats;
                    previousLp = lp;
                    continue;
                }
                archiveInspectionPool(config, inspectionPool, proofResult.pool, signatures);
                if (!proofResult.provesNoNegativeColumns()) {
                    boolean integer = master.isIntegerSolution();
                    String reason = proofResult.stats == null
                            ? "final proof pricing did not complete"
                            : proofResult.stats.notProvenReasons();
                    return new Result(lp, master, integer, false, reason);
                }
                pricingResult = proofResult;
            }
            previousPricingStats = pricingResult.stats;
            stabilization.accept(duals);
            if (addCuts(data, master, config, iter, lp, allowCutGeneration)) {
                previousLp = lp;
                continue;
            }
            if (mipPrecheckOnly) {
                previousPricingStats = null;
                previousLp = lp;
                continue;
            }
            boolean integer = master.isIntegerSolution();
            return new Result(lp, master, integer, pricingResult.provesNoNegativeColumns(),
                    pricingResult.provesNoNegativeColumns() ? "" : pricingResult.stats.notProvenReasons());
        }
        boolean integer = master.isIntegerSolution();
        return new Result(lp, master, integer, false, "CG iteration limit");
    }

    private static void seedCuts(MasterProblem master,
                                 List<AdaptedRoundedCapacityCut> initialCuts,
                                 List<SubsetRowCut> initialSubsetRowCuts) throws GRBException {
        if (initialCuts != null) {
            for (AdaptedRoundedCapacityCut cut : initialCuts) {
                master.addCut(cut);
            }
        }
        if (initialSubsetRowCuts != null) {
            for (SubsetRowCut cut : initialSubsetRowCuts) {
                master.addSubsetRowCut(cut);
            }
        }
    }

    private static boolean addCuts(InstanceData data, MasterProblem master, SolverConfig config,
                                   int iter, double lp, boolean allowCutGeneration) throws GRBException {
        if (!allowCutGeneration) {
            return false;
        }
        if (config.useArcc) {
            List<AdaptedRoundedCapacityCut> cuts = ArccSeparator.separate(data, master, config);
            int added = 0;
            for (AdaptedRoundedCapacityCut cut : cuts) {
                if (master.addCut(cut)) {
                    added++;
                }
            }
            if (added > 0) {
                if (config.verbose) {
                    System.out.printf("  CG iter %d: lp=%.4f add ARCC=%d totalCuts=%d%n",
                            iter, lp, added, master.cuts().size());
                }
                return true;
            }
        }
        if (config.useSubsetRowCuts) {
            List<SubsetRowCut> cuts = SubsetRowCutSeparator.separate(data, master, config);
            int added = 0;
            for (SubsetRowCut cut : cuts) {
                if (master.addSubsetRowCut(cut)) {
                    added++;
                }
            }
            if (added > 0) {
                if (config.verbose) {
                    System.out.printf("  CG iter %d: lp=%.4f add SR=%d totalSR=%d%n",
                            iter, lp, added, master.subsetRowCuts().size());
                }
                return true;
            }
        }
        return false;
    }

    private static List<RouteColumn> inspectPool(SolverConfig config, MasterProblem master,
                                                 Set<String> signatures, DualValues duals,
                                                 List<RouteColumn> inspectionPool,
                                                 boolean enabled) {
        List<RouteColumn> out = new ArrayList<>();
        if (!enabled || inspectionPool.isEmpty()) {
            return out;
        }
        List<ScoredRoute> scored = new ArrayList<>();
        for (RouteColumn route : inspectionPool) {
            if (signatures.contains(route.signature)) {
                continue;
            }
            double reducedCost = master.reducedCost(route, duals);
            if (reducedCost < -1e-6) {
                scored.add(new ScoredRoute(route, reducedCost));
            }
        }
        scored.sort(Comparator.comparingDouble(s -> s.reducedCost));
        int limit = Math.min(config.columnsPerPricing, scored.size());
        for (int i = 0; i < limit; i++) {
            out.add(scored.get(i).route);
        }
        return out;
    }

    private static void archiveInspectionPool(SolverConfig config, List<RouteColumn> inspectionPool,
                                              List<RouteColumn> candidates, Set<String> signatures) {
        if ((!config.useInspectionPool && !config.useProofInspectionPool)
                || config.inspectionPoolLimit <= 0 || candidates == null) {
            return;
        }
        for (RouteColumn route : candidates) {
            if (signatures.contains(route.signature)) {
                continue;
            }
            boolean seen = false;
            for (RouteColumn old : inspectionPool) {
                if (old.signature.equals(route.signature)) {
                    seen = true;
                    break;
                }
            }
            if (!seen) {
                inspectionPool.add(route);
                if (inspectionPool.size() > config.inspectionPoolLimit) {
                    inspectionPool.remove(0);
                }
            }
        }
    }

    private static boolean shouldAttemptEarlyProofPricing(SolverConfig config,
                                                          PricingSolver.PricingResult pricingResult,
                                                          int iter) {
        if (!config.useFinalProofPricing || pricingResult == null || pricingResult.stats == null) {
            return false;
        }
        if (pricingResult.provesNoNegativeColumns()) {
            return false;
        }
        if (iter >= 4 && pricingResult.stats.timeInterrupted) {
            return true;
        }
        int tinyColumnThreshold = Math.max(12, config.columnsPerPricing / 3);
        boolean heavilyCapped = pricingResult.stats.scheduleLimitHit
                || pricingResult.stats.bucketTrimmed()
                || pricingResult.stats.neighborhoodTruncated
                || pricingResult.stats.labelLimitHit
                || pricingResult.stats.timeInterrupted;
        return iter >= 6 && heavilyCapped && pricingResult.columns.size() <= tinyColumnThreshold;
    }

    private static PricingSolver.PricingResult runMipPrecheckPricing(
            InstanceData data,
            DroneScheduleEnumerator scheduleEnumerator,
            SolverConfig config,
            MasterProblem master,
            Set<String> signatures,
            DualValues duals,
            PricingSolver.PricingStats previousStats,
            Set<String> forbiddenTruckArcs,
            Set<String> forbiddenDroneDispatches,
            Set<String> requiredTruckArcs,
            Set<String> requiredDroneDispatches,
            long nodeStart,
            int iter) {
        if (!shouldRunMipPrecheck(data, scheduleEnumerator, config, previousStats, iter)) {
            return null;
        }
        double remaining = config.nodeTimeLimitSeconds
                - (System.currentTimeMillis() - nodeStart) / 1000.0;
        double timeLimit = Math.min(config.mipPricingPrecheckTimeLimitSeconds, remaining);
        if (timeLimit <= 0.0) {
            return null;
        }
        SolverConfig mipConfig = config.copy();
        mipConfig.mipProofInteger = false;
        PricingSolver.PricingResult result = MipPricingSolver.price(data, scheduleEnumerator,
                mipConfig, duals, master, signatures,
                forbiddenTruckArcs, forbiddenDroneDispatches,
                requiredTruckArcs, requiredDroneDispatches, timeLimit);
        if (config.printPricingStats && result.stats != null) {
            System.out.printf("  Pricing stats iter %d mip-precheck: %s", iter, result.stats.summary());
            if (!result.provesNoNegativeColumns()) {
                System.out.printf(" reason=%s", result.stats.notProvenReasons());
            }
            System.out.println();
        }
        return result.provesNoNegativeColumns() ? result : null;
    }

    private static boolean shouldRunMipPrecheck(InstanceData data,
                                                DroneScheduleEnumerator scheduleEnumerator,
                                                SolverConfig config,
                                                PricingSolver.PricingStats previousStats,
                                                int iter) {
        if (!config.useMipPricingPrecheck || !config.useMipProofPricing
                || config.exactMode || config.useSplitBidirectional) {
            return false;
        }
        if (data.n < 20 || iter < config.mipPricingPrecheckStartIteration) {
            return false;
        }
        if (scheduleEnumerator.hasNeighborhoodTruncation() || config.heuristicMode) {
            return false;
        }
        if (previousStats == null) {
            return false;
        }
        if (previousStats.timeInterrupted || previousStats.labelLimitHit || previousStats.scheduleLimitHit) {
            return false;
        }
        return previousStats.selectedRoutes <= config.mipPricingPrecheckColumnThreshold
                && !previousStats.candidatePoolSaturatedStop;
    }

    private static boolean shouldReserveFinalProof(SolverConfig config, long nodeStart) {
        if (!config.useFinalProofPricing) {
            return false;
        }
        double remaining = config.nodeTimeLimitSeconds - (System.currentTimeMillis() - nodeStart) / 1000.0;
        return remaining <= config.pricingTimeLimitSeconds + config.finalProofReserveSeconds;
    }

    private static PricingSolver.PricingResult runFinalProofPricing(
            InstanceData data,
            DroneScheduleEnumerator scheduleEnumerator,
            SolverConfig config,
            PricingSolver regularPricing,
            MasterProblem master,
            Set<String> signatures,
            DualValues duals,
            List<RouteColumn> inspectionPool,
            Set<String> forbiddenTruckArcs,
            Set<String> forbiddenDroneDispatches,
            Set<String> requiredTruckArcs,
            Set<String> requiredDroneDispatches,
            long nodeStart,
            int iter) {
        if (!config.useFinalProofPricing) {
            PricingSolver.PricingStats stats = new PricingSolver.PricingStats();
            stats.provenNoNegative = false;
            return new PricingSolver.PricingResult(List.of(), true, List.of(), stats);
        }
        List<RouteColumn> inspectionColumns = inspectPool(config, master, signatures, duals,
                inspectionPool, config.useProofInspectionPool);
        if (!inspectionColumns.isEmpty()) {
            PricingSolver.PricingStats stats = new PricingSolver.PricingStats();
            stats.candidateRoutes = inspectionColumns.size();
            stats.selectedRoutes = inspectionColumns.size();
            stats.provenNoNegative = false;
            if (config.printPricingStats) {
                System.out.printf("  Pricing stats iter %d final-proof inspect add=%d pool=%d%n",
                        iter, inspectionColumns.size(), inspectionPool.size());
            }
            return new PricingSolver.PricingResult(inspectionColumns, false, List.of(), stats);
        }
        double remaining = config.nodeTimeLimitSeconds
                - (System.currentTimeMillis() - nodeStart) / 1000.0;
        if (remaining <= 0.0) {
            PricingSolver.PricingStats stats = new PricingSolver.PricingStats();
            stats.timeInterrupted = true;
            stats.proofMode = true;
            return new PricingSolver.PricingResult(List.of(), true, List.of(), stats);
        }
        SolverConfig proofConfig = config.proofPricingCopy(remaining);
        DroneScheduleEnumerator proofSchedules = scheduleEnumerator;
        if (scheduleEnumerator.hasNeighborhoodTruncation() || config.heuristicMode) {
            proofSchedules = new DroneScheduleEnumerator(data, proofConfig);
            proofSchedules.enumerate();
        }
        if (config.useMipProofPricing && !config.useSplitBidirectional) {
            double mipTime = Math.min(config.mipProofTimeLimitSeconds, remaining);
            PricingSolver.PricingResult mipResult = MipPricingSolver.price(data, proofSchedules,
                    proofConfig, duals, master, signatures,
                    forbiddenTruckArcs, forbiddenDroneDispatches,
                    requiredTruckArcs, requiredDroneDispatches, mipTime);
            if (config.printPricingStats && mipResult.stats != null) {
                System.out.printf("  Pricing stats iter %d final-proof-mip: %s", iter,
                        mipResult.stats.summary());
                if (!mipResult.provesNoNegativeColumns()) {
                    System.out.printf(" reason=%s", mipResult.stats.notProvenReasons());
                }
                System.out.println();
            }
            if (!mipResult.columns.isEmpty() || mipResult.provesNoNegativeColumns()) {
                return mipResult;
            }
            remaining = config.nodeTimeLimitSeconds
                    - (System.currentTimeMillis() - nodeStart) / 1000.0;
            if (remaining <= 0.0) {
                return mipResult;
            }
            proofConfig = config.proofPricingCopy(remaining);
        }
        PricingSolver proofPricing = new PricingSolver(data, proofSchedules, proofConfig);
        PricingSolver.PricingResult result = proofPricing.price(duals, master, signatures,
                forbiddenTruckArcs, forbiddenDroneDispatches,
                requiredTruckArcs, requiredDroneDispatches, true);
        if (config.printPricingStats && result.stats != null) {
            System.out.printf("  Pricing stats iter %d final-proof: %s", iter, result.stats.summary());
            if (!result.provesNoNegativeColumns()) {
                System.out.printf(" reason=%s", result.stats.notProvenReasons());
            }
            System.out.println();
        }
        return result;
    }

    private static PricingSolver.PricingResult priceInStages(
            SolverConfig config,
            PricingSolver pricing,
            MasterProblem master,
            Set<String> signatures,
            DualValues duals,
            StabilizationState stabilization,
            Set<String> forbiddenTruckArcs,
            Set<String> forbiddenDroneDispatches,
            Set<String> requiredTruckArcs,
            Set<String> requiredDroneDispatches,
            int iter) {
        if (config.exactMode || !config.useThreeStagePricing) {
            return priceOnce(config, pricing, master, signatures, duals, stabilization,
                    forbiddenTruckArcs, forbiddenDroneDispatches, requiredTruckArcs, requiredDroneDispatches);
        }
        if (config.stagedPricingMinNeighborhoodForCaps > 0
                && master.data.maxNeighborhood < config.stagedPricingMinNeighborhoodForCaps) {
            return priceOnce(config, pricing, master, signatures, duals, stabilization,
                    forbiddenTruckArcs, forbiddenDroneDispatches, requiredTruckArcs, requiredDroneDispatches);
        }
        int originalColumns = config.columnsPerPricing;
        int stageColumns = 0;
        if (iter <= config.stage1Iterations) {
            stageColumns = Math.min(originalColumns, config.stage1Columns);
        } else if (iter <= config.stage2Iterations) {
            stageColumns = Math.min(originalColumns, config.stage2Columns);
        }
        if (stageColumns > 0 && stageColumns < originalColumns) {
            try {
                config.columnsPerPricing = stageColumns;
                PricingSolver.PricingResult heuristic = priceOnce(config, pricing, master, signatures,
                        duals, stabilization, forbiddenTruckArcs, forbiddenDroneDispatches,
                        requiredTruckArcs, requiredDroneDispatches);
                if (!heuristic.columns.isEmpty()) {
                    return heuristic;
                }
            } finally {
                config.columnsPerPricing = originalColumns;
            }
        }
        return priceOnce(config, pricing, master, signatures, duals, stabilization,
                forbiddenTruckArcs, forbiddenDroneDispatches, requiredTruckArcs, requiredDroneDispatches);
    }

    private static PricingSolver.PricingResult priceOnce(
            SolverConfig config,
            PricingSolver pricing,
            MasterProblem master,
            Set<String> signatures,
            DualValues duals,
            StabilizationState stabilization,
            Set<String> forbiddenTruckArcs,
            Set<String> forbiddenDroneDispatches,
            Set<String> requiredTruckArcs,
            Set<String> requiredDroneDispatches) {
        if (stabilization != null && stabilization.enabled()) {
            DualValues smoothed = stabilization.smoothedDuals(duals);
            Set<String> trialSignatures = new HashSet<>(signatures);
            PricingSolver.PricingResult smoothedResult = pricing.price(smoothed, master, trialSignatures,
                    forbiddenTruckArcs, forbiddenDroneDispatches,
                    requiredTruckArcs, requiredDroneDispatches);
            List<ScoredRoute> accepted = new ArrayList<>();
            Set<String> acceptedSignatures = new HashSet<>();
            for (RouteColumn route : smoothedResult.columns) {
                double reducedCost = master.reducedCost(route, duals);
                if (reducedCost < -1e-6
                        && !signatures.contains(route.signature)
                        && acceptedSignatures.add(route.signature)) {
                    accepted.add(new ScoredRoute(route, reducedCost));
                }
            }
            if (!accepted.isEmpty()) {
                stabilization.recordSmoothedSuccess(duals);
                accepted.sort(Comparator.comparingDouble(s -> s.reducedCost));
                List<RouteColumn> routes = new ArrayList<>(accepted.size());
                for (ScoredRoute candidate : accepted) {
                    routes.add(candidate.route);
                }
                PricingSolver.PricingStats stats = smoothedResult.stats;
                if (stats != null) {
                    stats.selectedRoutes = routes.size();
                    stats.markStabilized();
                }
                return new PricingSolver.PricingResult(routes, smoothedResult.interrupted,
                        smoothedResult.pool, stats);
            }
            stabilization.recordSmoothedFailure();
        }
        PricingSolver.PricingResult result = pricing.price(duals, master, signatures,
                forbiddenTruckArcs, forbiddenDroneDispatches,
                requiredTruckArcs, requiredDroneDispatches);
        if (stabilization != null && stabilization.enabled()) {
            if (result.columns.isEmpty()) {
                stabilization.recordNoColumnResult(duals);
            } else {
                stabilization.recordRealSuccess(duals);
            }
        }
        return result;
    }

    private static PricingSolver buildAlternatePricing(InstanceData data, SolverConfig config) {
        int limit = config.alternateSprPricingCustomerLimit;
        if (limit <= 0 || !config.useSprPruning || config.exactMode
                || limit <= config.sprExactCustomerLimit) {
            return null;
        }
        SolverConfig altConfig = config.copy();
        altConfig.sprExactCustomerLimit = limit;
        altConfig.useFullMixedSpr = false;
        DroneScheduleEnumerator altSchedules = new DroneScheduleEnumerator(data, altConfig);
        altSchedules.enumerate();
        return new PricingSolver(data, altSchedules, config);
    }

    private static PricingSolver.PricingResult mergeAlternatePricing(
            SolverConfig config,
            PricingSolver alternatePricing,
            MasterProblem master,
            Set<String> signatures,
            DualValues duals,
            StabilizationState stabilization,
            Set<String> forbiddenTruckArcs,
            Set<String> forbiddenDroneDispatches,
            Set<String> requiredTruckArcs,
            Set<String> requiredDroneDispatches,
            int iter,
            PricingSolver.PricingResult primary) {
        if (alternatePricing == null || primary.provesNoNegativeColumns()) {
            return primary;
        }
        Set<String> altSignatures = new HashSet<>(signatures);
        for (RouteColumn route : primary.columns) {
            altSignatures.add(route.signature);
        }
        PricingSolver.PricingResult alternate = priceInStages(config, alternatePricing, master,
                altSignatures, duals, stabilization, forbiddenTruckArcs,
                forbiddenDroneDispatches, requiredTruckArcs, requiredDroneDispatches, iter);
        if (alternate.columns.isEmpty() && alternate.pool.isEmpty()) {
            return primary;
        }
        List<RouteColumn> selected = mergeSelectedByReducedCost(config, master, duals,
                primary.columns, alternate.columns);
        List<RouteColumn> pool = mergePools(primary.pool, alternate.pool);
        PricingSolver.PricingStats stats = mergeStats(primary.stats, alternate.stats,
                selected.size(), pool.size());
        return new PricingSolver.PricingResult(selected,
                primary.interrupted || alternate.interrupted, pool, stats);
    }

    private static List<RouteColumn> mergeSelectedByReducedCost(SolverConfig config,
                                                                MasterProblem master,
                                                                DualValues duals,
                                                                List<RouteColumn> primary,
                                                                List<RouteColumn> alternate) {
        List<ScoredRoute> scored = new ArrayList<>();
        Set<String> seen = new HashSet<>();
        addScored(master, duals, scored, seen, primary);
        addScored(master, duals, scored, seen, alternate);
        scored.sort(Comparator.comparingDouble(s -> s.reducedCost));
        int limit = Math.min(scored.size(), config.columnsPerPricing);
        List<RouteColumn> out = new ArrayList<>(limit);
        for (int i = 0; i < limit; i++) {
            out.add(scored.get(i).route);
        }
        return out;
    }

    private static void addScored(MasterProblem master, DualValues duals,
                                  List<ScoredRoute> scored, Set<String> seen,
                                  List<RouteColumn> routes) {
        for (RouteColumn route : routes) {
            if (route != null && seen.add(route.signature)) {
                double reducedCost = master.reducedCost(route, duals);
                if (reducedCost < -1e-6) {
                    scored.add(new ScoredRoute(route, reducedCost));
                }
            }
        }
    }

    private static List<RouteColumn> mergePools(List<RouteColumn> primary, List<RouteColumn> alternate) {
        List<RouteColumn> out = new ArrayList<>(primary.size() + alternate.size());
        Set<String> seen = new HashSet<>();
        for (RouteColumn route : primary) {
            if (route != null && seen.add(route.signature)) {
                out.add(route);
            }
        }
        for (RouteColumn route : alternate) {
            if (route != null && seen.add(route.signature)) {
                out.add(route);
            }
        }
        return out;
    }

    private static List<RouteColumn> enumeratedRoutesToAdd(SolverConfig config,
                                                           PricingSolver.PricingResult result) {
        if (result == null || result.pool == null || result.pool.isEmpty() || result.stats == null) {
            return result == null ? List.of() : result.columns;
        }
        if (config.inspectionPoolLimit <= 0 || result.pool.size() > config.inspectionPoolLimit) {
            return result.columns;
        }
        if (!result.stats.completeImprovingRouteEnumeration()) {
            return result.columns;
        }
        return result.pool;
    }

    private static PricingSolver.PricingStats mergeStats(PricingSolver.PricingStats primary,
                                                         PricingSolver.PricingStats alternate,
                                                         int selectedRoutes,
                                                         int candidateRoutes) {
        if (primary == null) {
            return alternate;
        }
        if (alternate != null) {
            primary.labelsProcessed += alternate.labelsProcessed;
            primary.inactiveLabelsSkipped += alternate.inactiveLabelsSkipped;
            primary.labelsDominatedOnInsert += alternate.labelsDominatedOnInsert;
            primary.labelsRemovedByDominance += alternate.labelsRemovedByDominance;
            primary.labelsTrimmedBeforeQueue += alternate.labelsTrimmedBeforeQueue;
            primary.bucketTrimEvents += alternate.bucketTrimEvents;
            primary.negativeRoutesSeen += alternate.negativeRoutesSeen;
            primary.duplicateRoutesSkipped += alternate.duplicateRoutesSkipped;
            primary.poolInsertions += alternate.poolInsertions;
            primary.poolRejections += alternate.poolRejections;
            primary.interrupted |= alternate.interrupted;
            primary.labelLimitHit |= alternate.labelLimitHit;
            primary.scheduleLimitHit |= alternate.scheduleLimitHit;
            primary.neighborhoodTruncated |= alternate.neighborhoodTruncated;
            primary.timeInterrupted |= alternate.timeInterrupted;
            primary.candidatePoolSaturatedStop |= alternate.candidatePoolSaturatedStop;
            primary.alternatePricing = true;
        }
        primary.candidateRoutes = candidateRoutes;
        primary.selectedRoutes = selectedRoutes;
        primary.provenNoNegative = false;
        return primary;
    }

    private static final class ScoredRoute {
        final RouteColumn route;
        final double reducedCost;

        ScoredRoute(RouteColumn route, double reducedCost) {
            this.route = route;
            this.reducedCost = reducedCost;
        }
    }

    private static final class StabilizationState {
        private final SolverConfig config;
        private DualValues center;
        private double alpha;
        private int consecutiveFailures;

        StabilizationState(SolverConfig config) {
            this.config = config;
            this.alpha = clamp(config.dualStabilizationAlpha,
                    config.dualStabilizationMinAlpha, config.dualStabilizationMaxAlpha);
        }

        boolean enabled() {
            return config.useDualStabilization && !config.exactMode;
        }

        void beginIteration(DualValues duals, double lp, double previousLp) {
            if (!enabled()) {
                return;
            }
            ensureCenter(duals);
            if (Double.isFinite(previousLp) && Double.isFinite(lp) && lp > previousLp + 1e-7) {
                moveCenter(duals, config.dualStabilizationCenterWeight * 0.5);
            }
        }

        DualValues smoothedDuals(DualValues current) {
            if (!enabled()) {
                return current;
            }
            ensureCenter(current);
            return DualValues.blend(current, center, alpha);
        }

        void accept(DualValues duals) {
            if (!enabled()) {
                return;
            }
            ensureCenter(duals);
            moveCenter(duals, config.dualStabilizationCenterWeight);
            consecutiveFailures = 0;
        }

        void reject(DualValues duals) {
            if (!enabled()) {
                return;
            }
            ensureCenter(duals);
            consecutiveFailures++;
            increaseAlpha();
        }

        void recordSmoothedSuccess(DualValues duals) {
            if (!enabled()) {
                return;
            }
            ensureCenter(duals);
            moveCenter(duals, config.dualStabilizationCenterWeight);
            consecutiveFailures = 0;
            decreaseAlpha();
        }

        void recordSmoothedFailure() {
            if (!enabled()) {
                return;
            }
            consecutiveFailures++;
            increaseAlpha();
        }

        void recordNoColumnResult(DualValues duals) {
            if (!enabled()) {
                return;
            }
            ensureCenter(duals);
            consecutiveFailures++;
            increaseAlpha();
        }

        void recordRealSuccess(DualValues duals) {
            if (!enabled()) {
                return;
            }
            ensureCenter(duals);
            moveCenter(duals, config.dualStabilizationCenterWeight * 0.5);
            consecutiveFailures = 0;
        }

        private void ensureCenter(DualValues duals) {
            if (center == null) {
                center = duals;
            }
        }

        private void moveCenter(DualValues duals, double weight) {
            if (duals == null) {
                return;
            }
            if (center == null) {
                center = duals;
                return;
            }
            double effectiveWeight = clamp(weight, 0.0, 1.0);
            center = DualValues.blend(duals, center, effectiveWeight);
        }

        private void decreaseAlpha() {
            alpha = clamp(alpha - Math.max(0.0, config.dualStabilizationAlphaStep),
                    config.dualStabilizationMinAlpha, config.dualStabilizationMaxAlpha);
        }

        private void increaseAlpha() {
            double multiplier = consecutiveFailures >= 2 ? 1.5 : 1.0;
            alpha = clamp(alpha + multiplier * Math.max(0.0, config.dualStabilizationAlphaStep),
                    config.dualStabilizationMinAlpha, config.dualStabilizationMaxAlpha);
        }

        private static double clamp(double value, double min, double max) {
            double lo = Math.min(min, max);
            double hi = Math.max(min, max);
            if (Double.isNaN(value)) {
                return hi;
            }
            return Math.max(lo, Math.min(hi, value));
        }
    }

    static final class Result {
        final Double lpBound;
        final MasterProblem master;
        final boolean integer;
        final boolean pricingProven;
        final String notProvenReason;

        Result(Double lpBound, MasterProblem master, boolean integer, boolean pricingProven,
               String notProvenReason) {
            this.lpBound = lpBound;
            this.master = master;
            this.integer = integer;
            this.pricingProven = pricingProven;
            this.notProvenReason = notProvenReason == null ? "" : notProvenReason;
        }
    }
}
