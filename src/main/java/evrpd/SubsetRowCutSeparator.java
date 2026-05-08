package evrpd;

import com.gurobi.gurobi.GRBException;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

final class SubsetRowCutSeparator {
    private SubsetRowCutSeparator() {
    }

    static List<SubsetRowCut> separate(InstanceData data, MasterProblem master,
                                       SolverConfig config) throws GRBException {
        if (config.subsetRowMaxCutsPerRound <= 0) {
            return List.of();
        }
        int remainingTotal = config.subsetRowMaxTotalCuts <= 0
                ? Integer.MAX_VALUE
                : config.subsetRowMaxTotalCuts - master.subsetRowCuts().size();
        if (remainingTotal <= 0) {
            return List.of();
        }
        List<MasterProblem.SolutionValue> values = master.solutionValues();
        List<ScoredCut> candidates = new ArrayList<>();
        Set<String> existing = new HashSet<>();
        for (SubsetRowCut cut : master.subsetRowCuts()) {
            existing.add(cut.key);
        }
        int maxSize = Math.min(data.n, Math.max(3, config.subsetRowMaxSetSize));
        for (int size = 3; size <= maxSize; size++) {
            enumerateCandidates(data, values, existing, candidates, size,
                    config);
        }
        if (config.useLimitedMemoryRankOne) {
            if (!addExactTopPoolCandidates(data, values, existing, candidates, config)) {
                addGreedyOddCandidates(data, values, existing, candidates, config);
                addGreedyWeightedCandidates(data, values, existing, candidates, config);
            }
        }
        candidates.sort(Comparator.comparingDouble((ScoredCut c) -> c.violation).reversed());
        int limit = Math.min(config.subsetRowMaxCutsPerRound, remainingTotal);
        int perCustomerLimit = config.subsetRowMaxCutsPerCustomerPerRound <= 0
                ? Integer.MAX_VALUE
                : config.subsetRowMaxCutsPerCustomerPerRound;
        int[] perCustomer = new int[data.n + 1];
        List<SubsetRowCut> out = new ArrayList<>();
        for (ScoredCut candidate : candidates) {
            if (out.size() >= limit) {
                break;
            }
            SubsetRowCut cut = candidate.cut;
            if (hitsPerCustomerLimit(cut, perCustomer, perCustomerLimit)) {
                continue;
            }
            out.add(cut);
            for (int customer : cut.customers) {
                perCustomer[customer]++;
            }
        }
        return out;
    }

    private static void enumerateCandidates(InstanceData data,
                                            List<MasterProblem.SolutionValue> values,
                                            Set<String> existing,
                                            List<ScoredCut> candidates,
                                            int size,
                                            SolverConfig config) {
        int[] chosen = new int[size];
        enumerateCandidates(data, values, existing, candidates, chosen, 0, 1, size, config);
    }

    private static void addGreedyOddCandidates(InstanceData data,
                                               List<MasterProblem.SolutionValue> values,
                                               Set<String> existing,
                                               List<ScoredCut> candidates,
                                               SolverConfig config) {
        int maxSize = Math.min(data.n, Math.max(3, config.subsetRowGreedyMaxSetSize));
        if (maxSize <= Math.max(3, config.subsetRowMaxSetSize)) {
            return;
        }
        int top = Math.min(data.n, Math.max(0, config.subsetRowGreedyTopCustomers));
        if (top < 3) {
            return;
        }
        int[] ranked = rankCustomers(values, data.n);
        for (int support = Math.max(3, config.subsetRowMaxSetSize + 1); support <= maxSize; support++) {
            if ((support & 1) == 0 || support > top) {
                continue;
            }
            for (int start = 0; start + support <= top; start++) {
                int[] chosen = Arrays.copyOfRange(ranked, start, start + support);
                Arrays.sort(chosen);
                double tolerance = config.subsetRowViolationTolerance;
                int[] unitWeights = new int[chosen.length];
                Arrays.fill(unitWeights, 1);
                SubsetRowCut cut = selectLimitedMemoryCut(data, values, chosen, unitWeights, 2, tolerance, config);
                if (cut != null) {
                    addIfViolated(values, existing, candidates, cut, tolerance);
                }
            }
        }
    }

    private static boolean addExactTopPoolCandidates(InstanceData data,
                                                     List<MasterProblem.SolutionValue> values,
                                                     Set<String> existing,
                                                     List<ScoredCut> candidates,
                                                     SolverConfig config) {
        int top = Math.min(data.n, Math.max(0, config.subsetRowGreedyTopCustomers));
        int maxSize = Math.min(data.n, Math.max(3, config.subsetRowGreedyMaxSetSize));
        int minSize = Math.max(3, config.subsetRowMaxSetSize + 1);
        if (top < minSize || top > 11 || maxSize < minSize) {
            return false;
        }
        int[] ranked = rankCustomers(values, data.n);
        int[] pool = Arrays.copyOf(ranked, top);
        for (int size = minSize; size <= maxSize; size++) {
            int[] chosen = new int[size];
            enumerateExactTopPoolCandidates(data, values, existing, candidates, pool, chosen,
                    0, 0, size, config);
        }
        return true;
    }

    private static void enumerateExactTopPoolCandidates(InstanceData data,
                                                        List<MasterProblem.SolutionValue> values,
                                                        Set<String> existing,
                                                        List<ScoredCut> candidates,
                                                        int[] pool,
                                                        int[] chosen,
                                                        int depth,
                                                        int start,
                                                        int size,
                                                        SolverConfig config) {
        if (depth == size) {
            int[] support = Arrays.copyOf(chosen, chosen.length);
            Arrays.sort(support);
            double tolerance = config.subsetRowViolationTolerance;
            if ((support.length & 1) == 1) {
                int[] unitWeights = new int[support.length];
                Arrays.fill(unitWeights, 1);
                SubsetRowCut cut = selectLimitedMemoryCut(data, values, support, unitWeights, 2, tolerance, config);
                if (cut != null) {
                    addIfViolated(values, existing, candidates, cut, tolerance);
                }
            }
            if (support.length >= 4) {
                if (support.length <= 4) {
                    enumerateExactWeightedAssignments(data, values, existing, candidates, support,
                            3, tolerance, config);
                    enumerateExactWeightedAssignments(data, values, existing, candidates, support,
                            4, tolerance, config);
                } else if (support.length == 5) {
                    enumerateExactWeightedAssignments(data, values, existing, candidates, support,
                            3, tolerance, config);
                    enumerateExactWeightedAssignments(data, values, existing, candidates, support,
                            4, tolerance, config);
                } else if (support.length == 6) {
                    enumerateExactWeightedAssignments(data, values, existing, candidates, support,
                            3, tolerance, config);
                    enumerateExactWeightedAssignments(data, values, existing, candidates, support,
                            4, tolerance, config);
                } else if (support.length == 7) {
                    enumerateExactWeightedAssignments(data, values, existing, candidates, support,
                            3, tolerance, config);
                    enumerateExactWeightedAssignments(data, values, existing, candidates, support,
                            4, tolerance, config);
                } else if (support.length == 8) {
                    enumerateExactWeightedAssignments(data, values, existing, candidates, support,
                            3, tolerance, config);
                }
                tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                        uniformWeights(support.length, 1), 3, tolerance, config);
                tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                        uniformWeights(support.length, 2), 3, tolerance, config);
                tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                        uniformWeights(support.length, 3), 4, tolerance, config);
                tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                        uniformWeights(support.length, 4), 5, tolerance, config);
                tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                        uniformWeights(support.length, 5), 6, tolerance, config);
                tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                        uniformWeights(support.length, 6), 7, tolerance, config);
                tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                        uniformWeights(support.length, 7), 8, tolerance, config);
                tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                        uniformWeights(support.length, 8), 9, tolerance, config);
                tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                        uniformWeights(support.length, 9), 10, tolerance, config);
                tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                        uniformWeights(support.length, 10), 11, tolerance, config);
                for (int pivot = 0; pivot < support.length; pivot++) {
                    int[] mixedThirds = uniformWeights(support.length, 1);
                    mixedThirds[pivot] = 2;
                    tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                            mixedThirds, 3, tolerance, config);

                    int[] mixedQuarters = uniformWeights(support.length, 1);
                    mixedQuarters[pivot] = 3;
                    tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                            mixedQuarters, 4, tolerance, config);

                    int[] mixedFifths = uniformWeights(support.length, 1);
                    mixedFifths[pivot] = 4;
                    tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                            mixedFifths, 5, tolerance, config);

                    int[] mixedSixths = uniformWeights(support.length, 1);
                    mixedSixths[pivot] = 5;
                    tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                            mixedSixths, 6, tolerance, config);

                    int[] mixedSevenths = uniformWeights(support.length, 1);
                    mixedSevenths[pivot] = 6;
                    tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                            mixedSevenths, 7, tolerance, config);

                    int[] mixedEighths = uniformWeights(support.length, 1);
                    mixedEighths[pivot] = 7;
                    tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                            mixedEighths, 8, tolerance, config);

                    int[] mixedNinths = uniformWeights(support.length, 1);
                    mixedNinths[pivot] = 8;
                    tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                            mixedNinths, 9, tolerance, config);

                    int[] mixedTenths = uniformWeights(support.length, 1);
                    mixedTenths[pivot] = 9;
                    tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                            mixedTenths, 10, tolerance, config);

                    int[] mixedElevenths = uniformWeights(support.length, 1);
                    mixedElevenths[pivot] = 10;
                    tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                            mixedElevenths, 11, tolerance, config);
                }
                for (int pivotA = 0; pivotA < support.length; pivotA++) {
                    for (int pivotB = pivotA + 1; pivotB < support.length; pivotB++) {
                        int[] pairThirds = uniformWeights(support.length, 1);
                        pairThirds[pivotA] = 2;
                        pairThirds[pivotB] = 2;
                        tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                                pairThirds, 3, tolerance, config);

                        int[] pairQuarters = uniformWeights(support.length, 1);
                        pairQuarters[pivotA] = 3;
                        pairQuarters[pivotB] = 3;
                        tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                                pairQuarters, 4, tolerance, config);

                        int[] pairFifths = uniformWeights(support.length, 1);
                        pairFifths[pivotA] = 4;
                        pairFifths[pivotB] = 4;
                        tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                                pairFifths, 5, tolerance, config);

                        int[] pairSixths = uniformWeights(support.length, 1);
                        pairSixths[pivotA] = 5;
                        pairSixths[pivotB] = 5;
                        tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                                pairSixths, 6, tolerance, config);

                        int[] pairSevenths = uniformWeights(support.length, 1);
                        pairSevenths[pivotA] = 6;
                        pairSevenths[pivotB] = 6;
                        tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                                pairSevenths, 7, tolerance, config);

                        int[] pairEighths = uniformWeights(support.length, 1);
                        pairEighths[pivotA] = 7;
                        pairEighths[pivotB] = 7;
                        tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                                pairEighths, 8, tolerance, config);

                        int[] pairNinths = uniformWeights(support.length, 1);
                        pairNinths[pivotA] = 8;
                        pairNinths[pivotB] = 8;
                        tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                                pairNinths, 9, tolerance, config);

                        int[] pairTenths = uniformWeights(support.length, 1);
                        pairTenths[pivotA] = 9;
                        pairTenths[pivotB] = 9;
                        tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                                pairTenths, 10, tolerance, config);

                        int[] pairElevenths = uniformWeights(support.length, 1);
                        pairElevenths[pivotA] = 10;
                        pairElevenths[pivotB] = 10;
                        tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                                pairElevenths, 11, tolerance, config);
                    }
                }
            }
            return;
        }
        int remaining = size - depth - 1;
        for (int idx = start; idx <= pool.length - remaining - 1; idx++) {
            chosen[depth] = pool[idx];
            enumerateExactTopPoolCandidates(data, values, existing, candidates, pool, chosen,
                    depth + 1, idx + 1, size, config);
        }
    }

    private static void enumerateExactWeightedAssignments(InstanceData data,
                                                          List<MasterProblem.SolutionValue> values,
                                                          Set<String> existing,
                                                          List<ScoredCut> candidates,
                                                          int[] support,
                                                          int denominator,
                                                          double tolerance,
                                                          SolverConfig config) {
        int[] weights = new int[support.length];
        enumerateExactWeightedAssignments(data, values, existing, candidates, support,
                denominator, tolerance, config, weights, 0);
    }

    private static void enumerateExactWeightedAssignments(InstanceData data,
                                                          List<MasterProblem.SolutionValue> values,
                                                          Set<String> existing,
                                                          List<ScoredCut> candidates,
                                                          int[] support,
                                                          int denominator,
                                                          double tolerance,
                                                          SolverConfig config,
                                                          int[] weights,
                                                          int depth) {
        if (depth == weights.length) {
            tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                    Arrays.copyOf(weights, weights.length), denominator, tolerance, config);
            return;
        }
        for (int weight = 1; weight < denominator; weight++) {
            weights[depth] = weight;
            enumerateExactWeightedAssignments(data, values, existing, candidates, support,
                    denominator, tolerance, config, weights, depth + 1);
        }
    }

    private static void addGreedyWeightedCandidates(InstanceData data,
                                                    List<MasterProblem.SolutionValue> values,
                                                    Set<String> existing,
                                                    List<ScoredCut> candidates,
                                                    SolverConfig config) {
        int maxSize = Math.min(data.n, Math.max(3, config.subsetRowGreedyMaxSetSize));
        int top = Math.min(data.n, Math.max(0, config.subsetRowGreedyTopCustomers));
        if (top < 4 || maxSize <= Math.max(3, config.subsetRowMaxSetSize)) {
            return;
        }
        int[] ranked = rankCustomers(values, data.n);
        double tolerance = config.subsetRowViolationTolerance;
        for (int support = Math.max(4, config.subsetRowMaxSetSize + 1); support <= maxSize; support++) {
            if (support > top) {
                continue;
            }
            for (int start = 0; start + support <= top; start++) {
                int[] chosen = Arrays.copyOfRange(ranked, start, start + support);
                Arrays.sort(chosen);
                tryGreedyWeightedTemplate(data, values, existing, candidates, chosen,
                        uniformWeights(chosen.length, 1), 3, tolerance, config);
                tryGreedyWeightedTemplate(data, values, existing, candidates, chosen,
                        uniformWeights(chosen.length, 2), 3, tolerance, config);
                tryGreedyWeightedTemplate(data, values, existing, candidates, chosen,
                        uniformWeights(chosen.length, 3), 4, tolerance, config);
            }
        }
    }

    private static void tryGreedyWeightedTemplate(InstanceData data,
                                                  List<MasterProblem.SolutionValue> values,
                                                  Set<String> existing,
                                                  List<ScoredCut> candidates,
                                                  int[] chosen,
                                                  int[] weights,
                                                  int denominator,
                                                  double tolerance,
                                                  SolverConfig config) {
        SubsetRowCut cut = selectLimitedMemoryCut(data, values, chosen, weights, denominator, tolerance, config);
        if (cut != null) {
            addIfViolated(values, existing, candidates, cut, tolerance);
        }
    }

    private static void enumerateCandidates(InstanceData data,
                                            List<MasterProblem.SolutionValue> values,
                                            Set<String> existing,
                                            List<ScoredCut> candidates,
                                            int[] chosen,
                                            int depth,
                                            int start,
                                            int size,
                                            SolverConfig config) {
        if (depth == size) {
            evaluateTemplates(data, values, existing, candidates, chosen, config);
            return;
        }
        int remaining = size - depth - 1;
        for (int customer = start; customer <= data.n - remaining; customer++) {
            chosen[depth] = customer;
            enumerateCandidates(data, values, existing, candidates, chosen,
                    depth + 1, customer + 1, size, config);
        }
    }

    private static boolean hitsPerCustomerLimit(SubsetRowCut cut, int[] perCustomer, int limit) {
        for (int customer : cut.customers) {
            if (perCustomer[customer] >= limit) {
                return true;
            }
        }
        return false;
    }

    private static void evaluateTemplates(InstanceData data,
                                          List<MasterProblem.SolutionValue> values,
                                          Set<String> existing,
                                          List<ScoredCut> candidates,
                                          int[] chosen,
                                          SolverConfig config) {
        double tolerance = config.subsetRowViolationTolerance;
        if ((chosen.length & 1) == 1) {
            if (config.useLimitedMemoryRankOne) {
                int[] unitWeights = new int[chosen.length];
                Arrays.fill(unitWeights, 1);
                SubsetRowCut cut = selectLimitedMemoryCut(data, values, chosen, unitWeights, 2, tolerance, config);
                if (cut != null) {
                    addIfViolated(values, existing, candidates, cut, tolerance);
                }
            } else {
                addIfViolated(values, existing, candidates, new SubsetRowCut(chosen), tolerance);
            }
        }
        if (chosen.length > 5) {
            return;
        }
        int size = chosen.length;
        int[] weights = new int[size];

        Arrays.fill(weights, 2);
        addRankOneTemplate(data, values, existing, candidates, chosen, weights, 3, config);

        Arrays.fill(weights, 1);
        for (int i = 0; i < size; i++) {
            weights[i] = 2;
            addRankOneTemplate(data, values, existing, candidates, chosen, weights, 3, config);
            weights[i] = 1;
        }

        Arrays.fill(weights, 1);
        for (int i = 0; i < size; i++) {
            for (int j = i + 1; j < size; j++) {
                weights[i] = 2;
                weights[j] = 2;
                addRankOneTemplate(data, values, existing, candidates, chosen, weights, 3, config);
                weights[i] = 1;
                weights[j] = 1;
            }
        }

        Arrays.fill(weights, 3);
        addRankOneTemplate(data, values, existing, candidates, chosen, weights, 4, config);

        Arrays.fill(weights, 1);
        for (int i = 0; i < size; i++) {
            weights[i] = 3;
            addRankOneTemplate(data, values, existing, candidates, chosen, weights, 4, config);
            weights[i] = 1;
        }

        Arrays.fill(weights, 1);
        for (int i = 0; i < size; i++) {
            for (int j = i + 1; j < size; j++) {
                weights[i] = 3;
                weights[j] = 3;
                addRankOneTemplate(data, values, existing, candidates, chosen, weights, 4, config);
                weights[i] = 1;
                weights[j] = 1;
            }
        }
    }

    private static void addRankOneTemplate(InstanceData data,
                                           List<MasterProblem.SolutionValue> values,
                                           Set<String> existing,
                                            List<ScoredCut> candidates,
                                            int[] chosen,
                                            int[] weights,
                                            int denominator,
                                            SolverConfig config) {
        double tolerance = config.subsetRowViolationTolerance;
        boolean limitedMemoryMode = config.useLimitedMemoryRankOne;
        if (!limitedMemoryMode) {
            addIfViolated(values, existing, candidates,
                    new SubsetRowCut(chosen, weights, denominator, false), tolerance);
            return;
        }
        SubsetRowCut cut = selectLimitedMemoryCut(data, values, chosen, weights, denominator, tolerance, config);
        if (cut == null) {
            return;
        }
        addIfViolated(values, existing, candidates, cut, tolerance);
    }

    private static double addIfViolated(List<MasterProblem.SolutionValue> values,
                                        Set<String> existing,
                                        List<ScoredCut> candidates,
                                        SubsetRowCut cut,
                                        double tolerance) {
        if (!existing.add(cut.key)) {
            return Double.NEGATIVE_INFINITY;
        }
        double violation = violation(values, cut);
        if (violation > tolerance) {
            candidates.add(new ScoredCut(cut, violation));
        }
        return violation;
    }

    private static double violation(List<MasterProblem.SolutionValue> values,
                                    SubsetRowCut cut) {
        double lhs = 0.0;
        for (MasterProblem.SolutionValue sv : values) {
            lhs += sv.value * cut.coeff(sv.route);
        }
        return lhs - cut.rhs;
    }

    private static SubsetRowCut selectLimitedMemoryCut(InstanceData data,
                                                       List<MasterProblem.SolutionValue> values,
                                                       int[] chosen,
                                                       int[] weights,
                                                       int denominator,
                                                       double tolerance,
                                                       SolverConfig config) {
        int[] fullMemory = allCustomers(data.n);
        MemoryCandidate fullCandidate = evaluateMemory(values, chosen, weights, denominator, fullMemory);
        if (fullCandidate.violation <= tolerance) {
            return null;
        }
        double targetViolation = targetViolation(fullCandidate.violation, tolerance, config);
        MemorySearchContext context = buildMemorySearchContext(data.n, values, chosen);
        List<int[]> seeds = buildSeedMemories(data.n, chosen, context, config);
        MemoryCandidate best = fullCandidate;
        for (int[] seed : seeds) {
            MemoryCandidate candidate = pruneMemory(values, chosen, weights, denominator,
                    seed, targetViolation, context.inCore);
            if (candidate.violation <= tolerance) {
                continue;
            }
            candidate = improveMemoryBySwaps(values, chosen, weights, denominator,
                    candidate, targetViolation, tolerance, context, config);
            if (betterMemory(candidate, best, targetViolation)) {
                best = candidate;
            }
        }
        MemoryCandidate exact = exactSearchMemory(values, chosen, weights, denominator,
                targetViolation, context, best, config);
        if (exact != null && betterMemory(exact, best, targetViolation)) {
            best = exact;
        }
        return new SubsetRowCut(chosen, weights, denominator, true, best.memory);
    }

    private static MemoryCandidate improveMemoryBySwaps(List<MasterProblem.SolutionValue> values,
                                                        int[] chosen,
                                                        int[] weights,
                                                        int denominator,
                                                        MemoryCandidate start,
                                                        double targetViolation,
                                                        double tolerance,
                                                        MemorySearchContext context,
                                                        SolverConfig config) {
        MemoryCandidate best = start;
        List<Integer> current = new ArrayList<>();
        for (int customer : start.memory) {
            current.add(customer);
        }
        int rounds = Math.max(0, config.subsetRowMemorySwapRounds);
        int candidateLimit = Math.min(context.rankedExtras.length,
                Math.max(0, config.subsetRowMemoryCandidatePool));
        for (int round = 0; round < rounds; round++) {
            MemoryCandidate bestRound = best;
            List<Integer> bestRoundMemory = null;
            Set<Integer> currentSet = new HashSet<>(current);
            for (int idx = 0; idx < current.size(); idx++) {
                int removed = current.get(idx);
                if (context.inCore[removed]) {
                    continue;
                }
                for (int p = 0; p < candidateLimit; p++) {
                    int added = context.rankedExtras[p];
                    if (currentSet.contains(added)) {
                        continue;
                    }
                    List<Integer> swapped = new ArrayList<>(current);
                    swapped.set(idx, added);
                    int[] swappedMemory = toSortedArray(swapped);
                    MemoryCandidate candidate = evaluateMemory(values, chosen, weights, denominator, swappedMemory);
                    if (candidate.violation <= tolerance) {
                        continue;
                    }
                    candidate = pruneMemory(values, chosen, weights, denominator,
                            candidate.memory, targetViolation, context.inCore);
                    if (candidate.violation <= tolerance) {
                        continue;
                    }
                    if (betterMemory(candidate, bestRound, targetViolation)) {
                        bestRound = candidate;
                        bestRoundMemory = new ArrayList<>();
                        for (int customer : candidate.memory) {
                            bestRoundMemory.add(customer);
                        }
                    }
                }
            }
            if (bestRound == best || bestRoundMemory == null) {
                break;
            }
            best = bestRound;
            current = bestRoundMemory;
        }
        return best;
    }

    private static MemoryCandidate pruneMemory(List<MasterProblem.SolutionValue> values,
                                               int[] chosen,
                                               int[] weights,
                                               int denominator,
                                               int[] memory,
                                               double targetViolation,
                                               boolean[] inCore) {
        List<Integer> current = new ArrayList<>();
        for (int customer : memory) {
            current.add(customer);
        }
        MemoryCandidate best = evaluateMemory(values, chosen, weights, denominator, memory);
        boolean improved = true;
        while (improved) {
            improved = false;
            MemoryCandidate bestRemoval = null;
            int bestRemovalIdx = -1;
            for (int idx = 0; idx < current.size(); idx++) {
                int customer = current.get(idx);
                if (inCore[customer]) {
                    continue;
                }
                int[] candidateMemory = removeAt(current, idx);
                MemoryCandidate candidate = evaluateMemory(values, chosen, weights, denominator, candidateMemory);
                if (candidate.violation + 1e-9 < targetViolation) {
                    continue;
                }
                if (bestRemoval == null
                        || candidate.violation > bestRemoval.violation + 1e-9
                        || (Math.abs(candidate.violation - bestRemoval.violation) <= 1e-9
                        && candidate.memory.length < bestRemoval.memory.length)) {
                    bestRemoval = candidate;
                    bestRemovalIdx = idx;
                }
            }
            if (bestRemovalIdx >= 0 && bestRemoval != null) {
                current.remove(bestRemovalIdx);
                best = bestRemoval;
                improved = true;
            }
        }
        return best;
    }

    private static MemoryCandidate evaluateMemory(List<MasterProblem.SolutionValue> values,
                                                  int[] chosen,
                                                  int[] weights,
                                                  int denominator,
                                                  int[] memory) {
        int[] sorted = Arrays.copyOf(memory, memory.length);
        Arrays.sort(sorted);
        SubsetRowCut cut = new SubsetRowCut(chosen, weights, denominator, true, sorted);
        return new MemoryCandidate(sorted, violation(values, cut));
    }

    private static boolean betterMemory(MemoryCandidate candidate,
                                        MemoryCandidate incumbent,
                                        double targetViolation) {
        boolean candidateHitsTarget = candidate.violation + 1e-9 >= targetViolation;
        boolean incumbentHitsTarget = incumbent.violation + 1e-9 >= targetViolation;
        if (candidateHitsTarget != incumbentHitsTarget) {
            return candidateHitsTarget;
        }
        if (candidateHitsTarget) {
            if (candidate.memory.length != incumbent.memory.length) {
                return candidate.memory.length < incumbent.memory.length;
            }
            return candidate.violation > incumbent.violation + 1e-9;
        }
        if (candidate.violation > incumbent.violation + 1e-9) {
            return true;
        }
        if (Math.abs(candidate.violation - incumbent.violation) <= 1e-9) {
            return candidate.memory.length < incumbent.memory.length;
        }
        return false;
    }

    private static double targetViolation(double fullViolation,
                                          double tolerance,
                                          SolverConfig config) {
        if (config.subsetRowMemoryRetention >= 1.0 - 1e-9) {
            return Math.max(tolerance + 1e-9, fullViolation - tolerance);
        }
        return Math.max(tolerance + 1e-9, fullViolation * config.subsetRowMemoryRetention);
    }

    private static MemoryCandidate exactSearchMemory(List<MasterProblem.SolutionValue> values,
                                                     int[] chosen,
                                                     int[] weights,
                                                     int denominator,
                                                     double targetViolation,
                                                     MemorySearchContext context,
                                                     MemoryCandidate incumbent,
                                                     SolverConfig config) {
        int[] universe = exactMemoryUniverse(chosen, context, incumbent, config);
        if (universe.length == 0) {
            return incumbent.violation + 1e-9 >= targetViolation ? incumbent : null;
        }
        if (universe.length > 11) {
            return null;
        }
        int incumbentExtraCount = incumbent == null ? universe.length
                : Math.max(0, incumbent.memory.length - chosen.length);
        int extraLimit = Math.min(universe.length, incumbentExtraCount);
        for (int extraCount = 0; extraCount <= extraLimit; extraCount++) {
            MemoryCandidate bestAtCardinality = exactMemoryAtCardinality(values, chosen, weights, denominator,
                    targetViolation, universe, extraCount);
            if (bestAtCardinality != null) {
                return bestAtCardinality;
            }
        }
        return null;
    }

    private static MemoryCandidate exactMemoryAtCardinality(List<MasterProblem.SolutionValue> values,
                                                            int[] chosen,
                                                            int[] weights,
                                                            int denominator,
                                                            double targetViolation,
                                                            int[] universe,
                                                            int extraCount) {
        MemoryCandidate[] best = new MemoryCandidate[1];
        enumerateExactMemoryAtCardinality(values, chosen, weights, denominator, targetViolation,
                universe, 0, extraCount, 0L, best);
        return best[0];
    }

    private static void enumerateExactMemoryAtCardinality(List<MasterProblem.SolutionValue> values,
                                                          int[] chosen,
                                                          int[] weights,
                                                          int denominator,
                                                          double targetViolation,
                                                          int[] universe,
                                                          int start,
                                                          int remaining,
                                                          long mask,
                                                          MemoryCandidate[] best) {
        if (remaining == 0) {
            int[] memory = mergeSupportWithMaskedExtras(chosen, universe, mask);
            MemoryCandidate candidate = evaluateMemory(values, chosen, weights, denominator, memory);
            if (candidate.violation + 1e-9 < targetViolation) {
                return;
            }
            if (best[0] == null || candidate.violation > best[0].violation + 1e-9) {
                best[0] = candidate;
            }
            return;
        }
        for (int idx = start; idx <= universe.length - remaining; idx++) {
            enumerateExactMemoryAtCardinality(values, chosen, weights, denominator, targetViolation,
                    universe, idx + 1, remaining - 1, mask | (1L << idx), best);
        }
    }

    private static int[] exactMemoryUniverse(int[] chosen,
                                             MemorySearchContext context,
                                             MemoryCandidate incumbent,
                                             SolverConfig config) {
        int extraLimit = Math.min(context.rankedExtras.length,
                Math.max(0, config.subsetRowMemoryCandidatePool));
        boolean[] selected = new boolean[context.inCore.length];
        int count = 0;
        for (int i = 0; i < extraLimit; i++) {
            int customer = context.rankedExtras[i];
            if (!selected[customer]) {
                selected[customer] = true;
                count++;
            }
        }
        if (incumbent != null) {
            for (int customer : incumbent.memory) {
                if (!context.inCore[customer] && !selected[customer]) {
                    selected[customer] = true;
                    count++;
                }
            }
        }
        int[] universe = new int[count];
        int p = 0;
        for (int customer = 1; customer < selected.length; customer++) {
            if (selected[customer]) {
                universe[p++] = customer;
            }
        }
        return universe;
    }

    private static int[] mergeSupportWithMaskedExtras(int[] chosen,
                                                      int[] extras,
                                                      long mask) {
        int extraCount = Long.bitCount(mask);
        int[] memory = Arrays.copyOf(chosen, chosen.length + extraCount);
        int p = chosen.length;
        for (int i = 0; i < extras.length; i++) {
            if ((mask & (1L << i)) != 0L) {
                memory[p++] = extras[i];
            }
        }
        Arrays.sort(memory);
        return dedupeSorted(memory);
    }

    private static List<int[]> buildSeedMemories(int n,
                                                 int[] chosen,
                                                 MemorySearchContext context,
                                                 SolverConfig config) {
        List<int[]> seeds = new ArrayList<>();
        Set<Long> seen = new HashSet<>();
        addSeed(seeds, seen, chosen);
        int prefixLimit = Math.min(context.rankedExtras.length,
                Math.max(0, config.subsetRowMemorySeedPrefixes));
        for (int len = 1; len <= prefixLimit; len++) {
            addSeed(seeds, seen, mergeSupportWithExtras(chosen, context.rankedExtras, len));
        }
        int pairLimit = Math.min(context.rankedExtras.length,
                Math.min(4, Math.max(0, config.subsetRowMemoryCandidatePool)));
        for (int i = 0; i < pairLimit; i++) {
            addSeed(seeds, seen, mergeSupportWithExplicitExtras(chosen,
                    context.rankedExtras[i]));
            for (int j = i + 1; j < pairLimit; j++) {
                addSeed(seeds, seen, mergeSupportWithExplicitExtras(chosen,
                        context.rankedExtras[i], context.rankedExtras[j]));
            }
        }
        addSeed(seeds, seen, allCustomers(n));
        return seeds;
    }

    private static void addSeed(List<int[]> seeds, Set<Long> seen, int[] memory) {
        long mask = customerMask(memory);
        if (seen.add(mask)) {
            seeds.add(memory);
        }
    }

    private static MemorySearchContext buildMemorySearchContext(int n,
                                                                List<MasterProblem.SolutionValue> values,
                                                                int[] chosen) {
        boolean[] inCore = new boolean[n + 1];
        for (int customer : chosen) {
            inCore[customer] = true;
        }
        double[] scores = new double[n + 1];
        for (MasterProblem.SolutionValue sv : values) {
            RouteColumn route = sv.route;
            double value = sv.value;
            int supportHits = 0;
            for (int customer : chosen) {
                if (route.covers(customer)) {
                    supportHits++;
                }
            }
            if (supportHits == 0) {
                continue;
            }
            double base = value * supportHits;
            for (int customer = route.covered.nextSetBit(1);
                 customer >= 0;
                 customer = route.covered.nextSetBit(customer + 1)) {
                if (!inCore[customer]) {
                    scores[customer] += base;
                }
            }
            int firstSupportPos = Integer.MAX_VALUE;
            int lastSupportPos = -1;
            for (int idx = 1; idx < route.truckStops.size() - 1; idx++) {
                int customer = route.truckStops.get(idx);
                if (customer > 0 && inCore[customer]) {
                    firstSupportPos = Math.min(firstSupportPos, idx);
                    lastSupportPos = idx;
                }
            }
            if (lastSupportPos > firstSupportPos) {
                for (int idx = firstSupportPos; idx <= lastSupportPos; idx++) {
                    int customer = route.truckStops.get(idx);
                    if (customer > 0 && !inCore[customer]) {
                        scores[customer] += 0.5 * value;
                    }
                }
            }
            for (DroneSchedule schedule : route.schedules) {
                if (schedule.isEmpty()) {
                    continue;
                }
                boolean supportRelated = schedule.launch > 0 && inCore[schedule.launch];
                if (!supportRelated) {
                    for (int customer : schedule.customers) {
                        if (inCore[customer]) {
                            supportRelated = true;
                            break;
                        }
                    }
                }
                if (!supportRelated) {
                    continue;
                }
                if (schedule.launch > 0 && !inCore[schedule.launch]) {
                    scores[schedule.launch] += 0.5 * base;
                }
                for (int customer : schedule.customers) {
                    if (!inCore[customer]) {
                        scores[customer] += 0.5 * base;
                    }
                }
            }
        }
        List<Integer> ranked = new ArrayList<>();
        for (int customer = 1; customer <= n; customer++) {
            if (!inCore[customer] && scores[customer] > 1e-9) {
                ranked.add(customer);
            }
        }
        ranked.sort((a, b) -> {
            int cmp = Double.compare(scores[b], scores[a]);
            return cmp != 0 ? cmp : Integer.compare(a, b);
        });
        int[] rankedExtras = new int[ranked.size()];
        for (int i = 0; i < ranked.size(); i++) {
            rankedExtras[i] = ranked.get(i);
        }
        return new MemorySearchContext(inCore, rankedExtras);
    }

    private static int[] rankCustomers(List<MasterProblem.SolutionValue> values, int n) {
        double[] scores = new double[n + 1];
        for (MasterProblem.SolutionValue sv : values) {
            double value = sv.value;
            for (int customer = sv.route.covered.nextSetBit(1);
                 customer >= 0;
                 customer = sv.route.covered.nextSetBit(customer + 1)) {
                scores[customer] += value;
            }
        }
        Integer[] boxed = new Integer[n];
        for (int i = 0; i < n; i++) {
            boxed[i] = i + 1;
        }
        Arrays.sort(boxed, (a, b) -> {
            int cmp = Double.compare(scores[b], scores[a]);
            return cmp != 0 ? cmp : Integer.compare(a, b);
        });
        int[] ranked = new int[n];
        for (int i = 0; i < n; i++) {
            ranked[i] = boxed[i];
        }
        return ranked;
    }

    private static int[] mergeSupportWithExtras(int[] chosen, int[] rankedExtras, int extraCount) {
        int[] memory = Arrays.copyOf(chosen, chosen.length + extraCount);
        for (int i = 0; i < extraCount; i++) {
            memory[chosen.length + i] = rankedExtras[i];
        }
        Arrays.sort(memory);
        return dedupeSorted(memory);
    }

    private static int[] mergeSupportWithExplicitExtras(int[] chosen, int... extras) {
        int[] memory = Arrays.copyOf(chosen, chosen.length + extras.length);
        for (int i = 0; i < extras.length; i++) {
            memory[chosen.length + i] = extras[i];
        }
        Arrays.sort(memory);
        return dedupeSorted(memory);
    }

    private static int[] dedupeSorted(int[] values) {
        if (values.length <= 1) {
            return values;
        }
        int write = 1;
        for (int read = 1; read < values.length; read++) {
            if (values[read] != values[write - 1]) {
                values[write++] = values[read];
            }
        }
        return Arrays.copyOf(values, write);
    }

    private static int[] uniformWeights(int n, int weight) {
        int[] out = new int[n];
        Arrays.fill(out, weight);
        return out;
    }

    private static int[] removeAt(List<Integer> values, int idx) {
        int[] out = new int[values.size() - 1];
        int p = 0;
        for (int i = 0; i < values.size(); i++) {
            if (i != idx) {
                out[p++] = values.get(i);
            }
        }
        return out;
    }

    private static int[] toSortedArray(List<Integer> values) {
        int[] out = new int[values.size()];
        for (int i = 0; i < values.size(); i++) {
            out[i] = values.get(i);
        }
        Arrays.sort(out);
        return dedupeSorted(out);
    }

    private static long customerMask(int[] customers) {
        long mask = 0L;
        for (int customer : customers) {
            mask |= 1L << (customer - 1);
        }
        return mask;
    }

    private static int[] allCustomers(int n) {
        int[] out = new int[n];
        for (int i = 0; i < n; i++) {
            out[i] = i + 1;
        }
        return out;
    }

    private static final class ScoredCut {
        final SubsetRowCut cut;
        final double violation;

        ScoredCut(SubsetRowCut cut, double violation) {
            this.cut = cut;
            this.violation = violation;
        }
    }

    private static final class MemoryCandidate {
        final int[] memory;
        final double violation;

        MemoryCandidate(int[] memory, double violation) {
            this.memory = memory;
            this.violation = violation;
        }
    }

    private static final class MemorySearchContext {
        final boolean[] inCore;
        final int[] rankedExtras;

        MemorySearchContext(boolean[] inCore, int[] rankedExtras) {
            this.inCore = inCore;
            this.rankedExtras = rankedExtras;
        }
    }
}
