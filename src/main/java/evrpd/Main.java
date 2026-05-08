package evrpd;

import java.io.File;
import java.util.List;

public final class Main {
    private Main() {
    }

    public static void main(String[] args) throws Exception {
        if (args.length == 0 || has(args, "--help")) {
            printUsage();
            return;
        }
        String instance = args[0];
        SolverConfig config = parseConfig(args);
        long start = System.currentTimeMillis();

        InstanceData data = InstanceData.load(instance);
        data.printSummary();
        DroneScheduleEnumerator scheduleEnumerator = new DroneScheduleEnumerator(data, config);
        scheduleEnumerator.enumerate();
        List<RouteColumn> initialRoutes = InitialColumns.build(data, scheduleEnumerator, config);
        initialRoutes = addAlternateSprInitialColumns(data, initialRoutes, config);
        System.out.printf("Initial columns: %d%n", initialRoutes.size());

        BranchCutAndPrice.SolveResult result = BranchCutAndPrice.solve(data, scheduleEnumerator,
                initialRoutes, config);
        double elapsed = (System.currentTimeMillis() - start) / 1000.0;
        printResult(data, result, elapsed);
    }

    private static SolverConfig parseConfig(String[] args) {
        SolverConfig c = new SolverConfig();
        for (int i = 1; i < args.length; i++) {
            String a = args[i];
            if ("--time".equals(a) && i + 1 < args.length) {
                c.timeLimitSeconds = Double.parseDouble(args[++i]);
                c.nodeTimeLimitSeconds = Math.min(c.nodeTimeLimitSeconds, c.timeLimitSeconds);
            } else if ("--node-time".equals(a) && i + 1 < args.length) {
                c.nodeTimeLimitSeconds = Double.parseDouble(args[++i]);
            } else if ("--pricing-time".equals(a) && i + 1 < args.length) {
                c.pricingTimeLimitSeconds = Double.parseDouble(args[++i]);
            } else if ("--nodes".equals(a) && i + 1 < args.length) {
                c.maxBcpNodes = Integer.parseInt(args[++i]);
            } else if ("--cg-iters".equals(a) && i + 1 < args.length) {
                c.maxCgIterations = Integer.parseInt(args[++i]);
            } else if ("--cols".equals(a) && i + 1 < args.length) {
                c.columnsPerPricing = Integer.parseInt(args[++i]);
            } else if ("--no-three-stage".equals(a)) {
                c.useThreeStagePricing = false;
            } else if ("--inspection".equals(a)) {
                c.useInspectionPool = true;
            } else if ("--no-inspection".equals(a)) {
                c.useInspectionPool = false;
            } else if ("--inspection-pool".equals(a) && i + 1 < args.length) {
                c.inspectionPoolLimit = Integer.parseInt(args[++i]);
            } else if ("--stage1-cols".equals(a) && i + 1 < args.length) {
                c.stage1Columns = Integer.parseInt(args[++i]);
            } else if ("--stage2-cols".equals(a) && i + 1 < args.length) {
                c.stage2Columns = Integer.parseInt(args[++i]);
            } else if ("--stage1-iters".equals(a) && i + 1 < args.length) {
                c.stage1Iterations = Integer.parseInt(args[++i]);
            } else if ("--stage2-iters".equals(a) && i + 1 < args.length) {
                c.stage2Iterations = Integer.parseInt(args[++i]);
            } else if ("--stage-cap-neighborhood".equals(a) && i + 1 < args.length) {
                c.stagedPricingMinNeighborhoodForCaps = Integer.parseInt(args[++i]);
            } else if ("--price-pool".equals(a) && i + 1 < args.length) {
                c.pricingPoolMultiplier = Math.max(1, Integer.parseInt(args[++i]));
            } else if ("--labels".equals(a) && i + 1 < args.length) {
                c.labelLimitPerPricing = Integer.parseInt(args[++i]);
            } else if ("--heur-cols".equals(a) && i + 1 < args.length) {
                c.heuristicPoolColumns = Integer.parseInt(args[++i]);
            } else if ("--init-routes".equals(a) && i + 1 < args.length) {
                c.maxInitialRoutes = Integer.parseInt(args[++i]);
            } else if ("--bucket".equals(a) && i + 1 < args.length) {
                c.maxLabelsPerBucket = Integer.parseInt(args[++i]);
            } else if ("--split-load-buckets".equals(a) && i + 1 < args.length) {
                c.splitPricingLoadBuckets = Integer.parseInt(args[++i]);
            } else if ("--scheds".equals(a) && i + 1 < args.length) {
                c.maxSchedulesPerExtension = Integer.parseInt(args[++i]);
            } else if ("--max-neighborhood".equals(a) && i + 1 < args.length) {
                c.maxExactNeighborhood = Integer.parseInt(args[++i]);
            } else if ("--no-arcc".equals(a)) {
                c.useArcc = false;
            } else if ("--arcc-rhs-q".equals(a)) {
                c.arccPaperRhs = false;
            } else if ("--arcc-rhs-q1d".equals(a)) {
                c.arccPaperRhs = true;
            } else if ("--r1c".equals(a) || "--subset-row-cuts".equals(a)) {
                c.useSubsetRowCuts = true;
            } else if ("--lm-r1c".equals(a)) {
                c.useSubsetRowCuts = true;
                c.useLimitedMemoryRankOne = true;
            } else if ("--lm-r1c-full".equals(a)) {
                c.useSubsetRowCuts = true;
                c.useLimitedMemoryRankOne = true;
                c.subsetRowSupportUniverseLimit = Math.max(c.subsetRowSupportUniverseLimit, 1024);
                c.subsetRowSupportEnumerationLimit = Math.max(c.subsetRowSupportEnumerationLimit, 1_000_000);
                c.subsetRowExactSupportUniverseSize = Math.max(c.subsetRowExactSupportUniverseSize, 20);
                c.subsetRowRouteTopRoutes = Math.max(c.subsetRowRouteTopRoutes, 48);
                c.subsetRowSupportNeighborhoodLimit = Math.max(c.subsetRowSupportNeighborhoodLimit, 48);
            } else if ("--sr-cuts".equals(a) && i + 1 < args.length) {
                c.subsetRowMaxCutsPerRound = Integer.parseInt(args[++i]);
            } else if ("--sr-per-customer".equals(a) && i + 1 < args.length) {
                c.subsetRowMaxCutsPerCustomerPerRound = Integer.parseInt(args[++i]);
            } else if ("--sr-total".equals(a) && i + 1 < args.length) {
                c.subsetRowMaxTotalCuts = Integer.parseInt(args[++i]);
            } else if ("--sr-size".equals(a) && i + 1 < args.length) {
                c.subsetRowMaxSetSize = Integer.parseInt(args[++i]);
            } else if ("--sr-min-viol".equals(a) && i + 1 < args.length) {
                c.subsetRowViolationTolerance = Double.parseDouble(args[++i]);
            } else if ("--sr-universes".equals(a) && i + 1 < args.length) {
                c.subsetRowSupportUniverseLimit = Integer.parseInt(args[++i]);
            } else if ("--sr-support-budget".equals(a) && i + 1 < args.length) {
                c.subsetRowSupportEnumerationLimit = Integer.parseInt(args[++i]);
            } else if ("--sr-max-denom".equals(a) && i + 1 < args.length) {
                c.subsetRowMaxWeightDenominator = Integer.parseInt(args[++i]);
            } else if ("--sr-weight-budget".equals(a) && i + 1 < args.length) {
                c.subsetRowExactWeightAssignmentLimit = Long.parseLong(args[++i]);
            } else if ("--sr-memory-exact-size".equals(a) && i + 1 < args.length) {
                c.subsetRowExactMemoryUniverseSize = Integer.parseInt(args[++i]);
            } else if ("--spr".equals(a)) {
                c.useSprPruning = true;
            } else if ("--no-spr".equals(a)) {
                c.useSprPruning = false;
            } else if ("--spr-exact-customers".equals(a) && i + 1 < args.length) {
                c.sprExactCustomerLimit = Integer.parseInt(args[++i]);
            } else if ("--spr-hybrid-customers".equals(a) && i + 1 < args.length) {
                c.sprHybridCustomerLimit = Integer.parseInt(args[++i]);
            } else if ("--spr-full".equals(a)) {
                c.useFullMixedSpr = true;
                c.sprExactLabelLimit = Long.MAX_VALUE;
            } else if ("--no-spr-full".equals(a)) {
                c.useFullMixedSpr = false;
            } else if ("--spr-label-budget".equals(a) && i + 1 < args.length) {
                c.sprExactLabelLimit = Long.parseLong(args[++i]);
            } else if ("--alt-spr-init".equals(a) && i + 1 < args.length) {
                c.alternateSprInitialCustomerLimit = Integer.parseInt(args[++i]);
            } else if ("--no-alt-spr-init".equals(a)) {
                c.alternateSprInitialCustomerLimit = 0;
            } else if ("--alt-spr-pricing".equals(a) && i + 1 < args.length) {
                c.alternateSprPricingCustomerLimit = Integer.parseInt(args[++i]);
            } else if ("--no-alt-spr-pricing".equals(a)) {
                c.alternateSprPricingCustomerLimit = 0;
            } else if ("--alt-spr-repair".equals(a) && i + 1 < args.length) {
                c.alternateSprRepairCustomerLimit = Integer.parseInt(args[++i]);
            } else if ("--no-alt-spr-repair".equals(a)) {
                c.alternateSprRepairCustomerLimit = 0;
            } else if ("--stabilization".equals(a)) {
                c.useDualStabilization = true;
            } else if ("--no-stabilization".equals(a)) {
                c.useDualStabilization = false;
            } else if ("--split-pricing".equals(a)) {
                c.useSplitNodePricing = true;
            } else if ("--split-bidirectional".equals(a)) {
                c.useSplitNodePricing = true;
                c.useSplitBidirectional = true;
            } else if ("--slot-bidirectional".equals(a)) {
                c.useSplitNodePricing = true;
                c.useSplitBidirectional = true;
                c.useSlotBidirectionalPricing = true;
            } else if ("--stab-alpha".equals(a) && i + 1 < args.length) {
                c.dualStabilizationAlpha = Double.parseDouble(args[++i]);
            } else if ("--stab-min-alpha".equals(a) && i + 1 < args.length) {
                c.dualStabilizationMinAlpha = Double.parseDouble(args[++i]);
            } else if ("--stab-max-alpha".equals(a) && i + 1 < args.length) {
                c.dualStabilizationMaxAlpha = Double.parseDouble(args[++i]);
            } else if ("--stab-step".equals(a) && i + 1 < args.length) {
                c.dualStabilizationAlphaStep = Double.parseDouble(args[++i]);
            } else if ("--stab-center-weight".equals(a) && i + 1 < args.length) {
                c.dualStabilizationCenterWeight = Double.parseDouble(args[++i]);
            } else if ("--pricing-stats".equals(a)) {
                c.printPricingStats = true;
            } else if ("--mip-proof".equals(a)) {
                c.useMipProofPricing = true;
            } else if ("--no-mip-proof".equals(a)) {
                c.useMipProofPricing = false;
            } else if ("--mip-proof-integer".equals(a)) {
                c.useMipProofPricing = true;
                c.mipProofInteger = true;
            } else if ("--mip-proof-time".equals(a) && i + 1 < args.length) {
                c.mipProofTimeLimitSeconds = Double.parseDouble(args[++i]);
            } else if ("--exact".equals(a)) {
                c.exactMode = true;
                c.useSplitNodePricing = true;
                c.useThreeStagePricing = false;
                c.useInspectionPool = true;
                c.useProofInspectionPool = true;
                c.useDualStabilization = false;
                c.useSprPruning = true;
                c.useMipProofPricing = false;
                c.useMipPricingPrecheck = false;
                c.maxExactNeighborhood = -1;
                c.maxSchedulesPerExtension = -1;
                c.maxLabelsPerBucket = Integer.MAX_VALUE;
                c.labelLimitPerPricing = Integer.MAX_VALUE;
                c.subsetRowSupportUniverseLimit = Math.max(c.subsetRowSupportUniverseLimit, 1024);
                c.subsetRowSupportEnumerationLimit = Math.max(c.subsetRowSupportEnumerationLimit, 1_000_000);
                c.subsetRowExactSupportUniverseSize = Math.max(c.subsetRowExactSupportUniverseSize, 20);
                c.subsetRowRouteTopRoutes = Math.max(c.subsetRowRouteTopRoutes, 48);
                c.subsetRowSupportNeighborhoodLimit = Math.max(c.subsetRowSupportNeighborhoodLimit, 48);
                c.columnsPerPricing = Integer.MAX_VALUE / 4;
                c.pricingPoolMultiplier = 1;
                c.maxCgIterations = Math.max(c.maxCgIterations, 2000);
                c.maxBcpNodes = Math.max(c.maxBcpNodes, 10000);
            } else if ("--root-only".equals(a)) {
                c.useBranching = false;
            } else if ("--improve-solution".equals(a)) {
                c.useSolutionImprover = true;
            } else if ("--deep-improve-solution".equals(a)) {
                c.useSolutionImprover = true;
                c.useDeepSolutionImprover = true;
            } else if ("--no-route-elim".equals(a)) {
                c.useRouteEliminationImprover = false;
            } else if ("--route-elim".equals(a)) {
                c.useRouteEliminationImprover = true;
            } else if ("--improve-evals".equals(a) && i + 1 < args.length) {
                c.solutionImproverEvalLimit = Integer.parseInt(args[++i]);
            } else if ("--quiet".equals(a)) {
                c.verbose = false;
            } else if ("--heuristic".equals(a)) {
                c.heuristicMode = true;
            } else if ("--Dh".equals(a) && i + 1 < args.length) {
                c.heuristicMode = true;
                c.heuristicD = Integer.parseInt(args[++i]);
            } else if ("--wh".equals(a) && i + 1 < args.length) {
                c.heuristicMode = true;
                c.heuristicW = Integer.parseInt(args[++i]);
            } else if ("--kh".equals(a) && i + 1 < args.length) {
                c.heuristicMode = true;
                c.heuristicK = Integer.parseInt(args[++i]);
            } else if ("--ph".equals(a) && i + 1 < args.length) {
                c.heuristicMode = true;
                c.heuristicP = Integer.parseInt(args[++i]);
            }
        }
        return c;
    }

    private static List<RouteColumn> addAlternateSprInitialColumns(InstanceData data,
                                                                   List<RouteColumn> initialRoutes,
                                                                   SolverConfig config) {
        int limit = config.alternateSprInitialCustomerLimit;
        if (limit <= 0 || !config.useSprPruning || config.exactMode
                || limit <= config.sprExactCustomerLimit) {
            return initialRoutes;
        }
        SolverConfig altConfig = config.copy();
        altConfig.sprExactCustomerLimit = limit;
        altConfig.useFullMixedSpr = false;
        DroneScheduleEnumerator altSchedules = new DroneScheduleEnumerator(data, altConfig);
        altSchedules.enumerate();
        List<RouteColumn> altRoutes = InitialColumns.build(data, altSchedules, altConfig);
        List<RouteColumn> merged = InitialColumns.merge(initialRoutes, altRoutes, config.maxInitialRoutes);
        int added = merged.size() - initialRoutes.size();
        System.out.printf("Alternate SPR initial columns: +%d (sprExactCustomers=%d)%n", added, limit);
        return merged;
    }

    private static boolean has(String[] args, String flag) {
        for (String a : args) {
            if (flag.equals(a)) {
                return true;
            }
        }
        return false;
    }

    private static void printResult(InstanceData data, BranchCutAndPrice.SolveResult result, double elapsed) {
        System.out.println();
        System.out.println("========== RESULT ==========");
        System.out.println("Instance: " + data.name);
        System.out.printf("Primal bound: %.6f%n", result.primalBound);
        if (Double.isInfinite(result.dualBound) || !result.finished) {
            System.out.println("Dual bound: not proven");
            if (!Double.isInfinite(result.dualBound)) {
                System.out.printf("Best processed bound: %.6f%n", result.dualBound);
            }
            if (result.notProvenReason != null && !result.notProvenReason.isBlank()) {
                System.out.println("Not proven reason: " + result.notProvenReason);
            } else if (!result.finished) {
                System.out.println("Not proven reason: tree not finished");
            }
            System.out.println("Gap: not proven");
        } else {
            System.out.printf("Dual bound: %.6f%n", result.dualBound);
            System.out.printf("Gap: %.4f%%%n", result.gapPct());
        }
        System.out.printf("Nodes: %d%n", result.nodes);
        System.out.printf("Elapsed: %.2fs%n", elapsed);
        System.out.println("Finished tree: " + result.finished);
        System.out.println("Selected routes:");
        int idx = 1;
        for (MasterProblem.SolutionValue sv : result.solution) {
            if (sv.value > 1e-6) {
                System.out.printf("  %02d x=%.4f %s%n", idx++, sv.value, sv.route.routeText());
            }
        }
    }

    private static void printUsage() {
        System.out.println("Usage:");
        System.out.println("  java evrpd.Main <instance-file> [options]");
        System.out.println();
        System.out.println("Options:");
        System.out.println("  --time SEC             overall time limit, default 10800");
        System.out.println("  --node-time SEC        column generation time cap per BCP node");
        System.out.println("  --pricing-time SEC     time cap per pricing call");
        System.out.println("  --root-only            run root branch-cut-and-price plus final integer RMP");
        System.out.println("  --no-arcc              disable adapted rounded capacity cuts");
        System.out.println("  --arcc-rhs-q1d         use paper Eq. (12) RHS ceil(sum q_i / q_1^d), default");
        System.out.println("  --arcc-rhs-q           use legacy RHS ceil(sum q_i / Q) for compatibility");
        System.out.println("  --r1c                  enable subset-row rank-one cuts");
        System.out.println("  --lm-r1c               enable limited-memory rank-one cut mode");
        System.out.println("  --lm-r1c-full          enable unrestricted lm-R1C separation budgets");
        System.out.println("  --sr-cuts N            max subset-row cuts per round, default 30");
        System.out.println("  --sr-per-customer N    max subset-row cuts per customer per round, default unlimited");
        System.out.println("  --sr-total N           max total subset-row cuts at a node, default unlimited");
        System.out.println("  --sr-size N            max odd subset-row set size, default 5");
        System.out.println("  --sr-min-viol X        minimum subset-row violation, default 1e-5");
        System.out.println("  --sr-universes N       lm-R1C support universe cap, <=0 unlimited");
        System.out.println("  --sr-support-budget N  lm-R1C support enumeration budget, <=0 unlimited");
        System.out.println("  --sr-max-denom N       lm-R1C max rank-one denominator, default 11");
        System.out.println("  --sr-weight-budget N   exact weight-assignment budget, <=0 unlimited");
        System.out.println("  --sr-memory-exact-size N");
        System.out.println("                         cardinality exact memory search threshold, default 11");
        System.out.println("  --spr                  enable conservative SPR drone-schedule pruning");
        System.out.println("  --no-spr               disable conservative SPR drone-schedule pruning");
        System.out.println("  --spr-exact-customers N");
        System.out.println("                         enable mixed SPR DP for schedules with up to N customers");
        System.out.println("  --spr-hybrid-customers N");
        System.out.println("                         enable hybrid SPR replacement up to N customers");
        System.out.println("  --spr-full             try full mixed SPR before hybrid/truck fallback");
        System.out.println("  --no-spr-full          disable budgeted full mixed SPR fallback");
        System.out.println("  --spr-label-budget N   max exact SPR labels for large masks before fallback");
        System.out.println("  --alt-spr-init N       add initial columns from alternate SPR exact threshold");
        System.out.println("  --no-alt-spr-init      disable alternate SPR initial columns");
        System.out.println("  --alt-spr-pricing N    add regular-pricing columns from alternate SPR threshold");
        System.out.println("  --no-alt-spr-pricing   disable alternate SPR regular pricing");
        System.out.println("  --alt-spr-repair N     run incumbent repair with alternate SPR threshold");
        System.out.println("  --no-alt-spr-repair    disable alternate SPR incumbent repair");
        System.out.println("  --stabilization        enable automatic smoothed-dual pricing, default on");
        System.out.println("  --no-stabilization     disable automatic smoothed-dual pricing");
        System.out.println("  --split-pricing        use explicit V/V' split-node pricing graph (experimental)");
        System.out.println("  --split-bidirectional  enable backward frontier expansion on split-pricing (experimental)");
        System.out.println("  --slot-bidirectional   enable reference-style per-drone-slot bidirectional pricing/proof");
        System.out.println("  --stab-alpha A         smoothing weight on current duals, default 0.65");
        System.out.println("  --stab-min-alpha A     lower automatic smoothing alpha, default 0.35");
        System.out.println("  --stab-max-alpha A     upper automatic smoothing alpha, default 0.95");
        System.out.println("  --stab-step A          automatic smoothing alpha step, default 0.08");
        System.out.println("  --stab-center-weight A center update weight on accepted/current duals, default 0.20");
        System.out.println("  --pricing-stats        print pricing label/candidate/proof statistics");
        System.out.println("  --mip-proof            enable Gurobi LP-relaxation proof fallback, default on");
        System.out.println("  --no-mip-proof         disable Gurobi proof fallback");
        System.out.println("  --mip-proof-integer    solve fallback pricing as integer MIP");
        System.out.println("  --mip-proof-time SEC   time cap for MIP proof pricing, default 120");
        System.out.println("  --cols N               max columns added per pricing round");
        System.out.println("  --no-three-stage       disable staged pricing");
        System.out.println("  --split-load-buckets N split-pricing load bucket count, default 16");
        System.out.println("  --inspection           enable enumerated route inspection pool");
        System.out.println("  --no-inspection        disable enumerated route inspection pool");
        System.out.println("  --inspection-pool N    max routes kept for inspection pricing, default 5000");
        System.out.println("  --stage1-cols N        columns in first pricing stage, default 30");
        System.out.println("  --stage2-cols N        columns in second pricing stage, default 30");
        System.out.println("  --stage-cap-neighborhood N");
        System.out.println("                         only use staged column caps when max |N_i| >= N, default 6");
        System.out.println("  --stage1-iters N       iterations in first pricing stage, default 15");
        System.out.println("  --stage2-iters N       iterations through second pricing stage, default 35");
        System.out.println("  --price-pool M         collect up to M*cols candidates before selecting");
        System.out.println("  --labels N             max labels processed per pricing subproblem");
        System.out.println("  --scheds N             max drone schedules tried per truck extension");
        System.out.println("  --exact                disable heuristic pricing caps and staged pricing");
        System.out.println("  --heur-cols N          deterministic randomized route-pool columns");
        System.out.println("  --init-routes N        max initial columns kept before column generation");
        System.out.println("  --improve-solution     run optional cross-route incumbent local search");
        System.out.println("  --deep-improve-solution");
        System.out.println("                         include expensive 2-for-2 solution neighborhoods");
        System.out.println("  --route-elim           enable lightweight route-merging incumbent improvement");
        System.out.println("  --no-route-elim        disable lightweight route-merging incumbent improvement");
        System.out.println("  --improve-evals N      cap optional solution-neighborhood evaluations");
        System.out.println("  --max-neighborhood N   cap exact drone-reachable neighborhood enumeration");
        System.out.println("  --heuristic --Dh D --wh W --kh K --ph P");
        System.out.println("                         paper Section 6 style restricted BCP");
    }
}
