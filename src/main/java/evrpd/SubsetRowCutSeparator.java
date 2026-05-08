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
            if (!addUnrestrictedSupportCandidates(data, values, existing, candidates, config)) {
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

    private static boolean addUnrestrictedSupportCandidates(InstanceData data,
                                                            List<MasterProblem.SolutionValue> values,
                                                            Set<String> existing,
                                                            List<ScoredCut> candidates,
                                                            SolverConfig config) {
        int maxSize = Math.min(data.n, Math.max(3, config.subsetRowGreedyMaxSetSize));
        int minSize = Math.max(3, config.subsetRowMaxSetSize + 1);
        if (maxSize < minSize) {
            return false;
        }
        SupportSeparationContext context = buildSupportSeparationContext(data.n, values, minSize, maxSize, config);
        Set<Long> seenSupports = new HashSet<>();
        int[] budget = new int[]{separationBudget(config)};
        boolean added = false;
        for (SupportUniverse universe : context.universes) {
            if (budget[0] <= 0) {
                break;
            }
            int upper = Math.min(maxSize, universe.customers.length);
            for (int size = minSize; size <= upper; size++) {
                int[] chosen = new int[size];
                added |= enumerateRouteSupportCandidates(data, values, existing, candidates,
                        universe.customers, seenSupports, budget, chosen, 0, 0, size, config);
                if (budget[0] <= 0) {
                    break;
                }
            }
        }
        if (!added && context.rankedCustomers.length >= minSize) {
            int fallbackSize = Math.min(context.rankedCustomers.length,
                    Math.max(minSize, Math.min(data.n, exactSupportUniverseSize(data.n, config))));
            int[] fallback = Arrays.copyOf(context.rankedCustomers, fallbackSize);
            for (int size = minSize; size <= Math.min(maxSize, fallback.length); size++) {
                int[] chosen = new int[size];
                added |= enumerateRouteSupportCandidates(data, values, existing, candidates,
                        fallback, seenSupports, budget, chosen, 0, 0, size, config);
                if (budget[0] <= 0) {
                    break;
                }
            }
        }
        return added;
    }

    private static int[] routeCustomers(RouteColumn route) {
        int[] out = new int[route.covered.cardinality()];
        int p = 0;
        for (int customer = route.covered.nextSetBit(1);
             customer >= 0;
             customer = route.covered.nextSetBit(customer + 1)) {
            out[p++] = customer;
        }
        Arrays.sort(out);
        return out;
    }

    private static SupportSeparationContext buildSupportSeparationContext(int n,
                                                                          List<MasterProblem.SolutionValue> values,
                                                                          int minSize,
                                                                          int maxSize,
                                                                          SolverConfig config) {
        double[] customerScores = new double[n + 1];
        double[][] pairScores = new double[n + 1][n + 1];
        List<MasterProblem.SolutionValue> activeRoutes = new ArrayList<>();
        for (MasterProblem.SolutionValue sv : values) {
            if (sv.value <= 1e-9) {
                continue;
            }
            activeRoutes.add(sv);
            int[] customers = routeCustomers(sv.route);
            for (int customer : customers) {
                customerScores[customer] += sv.value;
            }
            for (int i = 0; i < customers.length; i++) {
                for (int j = i + 1; j < customers.length; j++) {
                    int a = customers[i];
                    int b = customers[j];
                    pairScores[a][b] += sv.value;
                    pairScores[b][a] += sv.value;
                }
            }
        }
        activeRoutes.sort(Comparator.comparingDouble((MasterProblem.SolutionValue sv) -> sv.value).reversed());
        int[] rankedCustomers = rankByScores(customerScores, n);

        List<SupportUniverse> universes = new ArrayList<>();
        Set<Long> seen = new HashSet<>();
        int globalLimit = Math.min(n, Math.max(Math.max(config.subsetRowGreedyTopCustomers, maxSize),
                exactSupportUniverseSize(n, config)));
        addSupportUniverse(universes, seen, Arrays.copyOf(rankedCustomers, globalLimit),
                customerScores, pairScores, minSize, "global-top");

        int activeLimit = n;
        addSupportUniverse(universes, seen, Arrays.copyOf(rankedCustomers, activeLimit),
                customerScores, pairScores, minSize, "global-active");

        int topRoutes = Math.min(activeRoutes.size(), routeTopRoutes(activeRoutes.size(), config));
        List<int[]> routeSupports = new ArrayList<>();
        for (int i = 0; i < topRoutes; i++) {
            MasterProblem.SolutionValue sv = activeRoutes.get(i);
            int[] routeSupport = rankUniverse(routeCustomers(sv.route), customerScores, pairScores);
            routeSupports.add(routeSupport);
            addSupportUniverse(universes, seen, routeSupport, customerScores, pairScores, minSize, "route");
            for (int[] span : routeTruckSpans(sv.route, minSize, maxSize + 2, customerScores, pairScores)) {
                addSupportUniverse(universes, seen, span, customerScores, pairScores, minSize, "route-span");
            }
        }
        int unionLimit = supportNeighborhoodLimit(n, config);
        for (int i = 0; i < routeSupports.size(); i++) {
            int[] left = routeSupports.get(i);
            for (int j = i + 1; j < routeSupports.size(); j++) {
                int[] union = rankUniverse(unionSorted(left, routeSupports.get(j)), customerScores, pairScores);
                addSupportUniverse(universes, seen, union, customerScores, pairScores, minSize, "route-union");
            }
        }
        for (int seed : rankedCustomers) {
            if (customerScores[seed] <= 1e-9) {
                continue;
            }
            int[] neighborhood = supportNeighborhood(seed, rankedCustomers, customerScores, pairScores, unionLimit);
            addSupportUniverse(universes, seen, neighborhood, customerScores, pairScores, minSize, "pair-neighborhood");
        }

        universes.sort((a, b) -> {
            int cmp = Double.compare(b.score, a.score);
            return cmp != 0 ? cmp : Integer.compare(a.customers.length, b.customers.length);
        });
        int universeLimit = supportUniverseLimit(config);
        if (universes.size() > universeLimit) {
            universes = new ArrayList<>(universes.subList(0, universeLimit));
        }
        return new SupportSeparationContext(rankedCustomers, universes);
    }

    private static List<int[]> routeTruckSpans(RouteColumn route,
                                               int minSize,
                                               int maxSize,
                                               double[] customerScores,
                                               double[][] pairScores) {
        List<Integer> stops = new ArrayList<>();
        for (int idx = 1; idx < route.truckStops.size() - 1; idx++) {
            int customer = route.truckStops.get(idx);
            if (customer > 0) {
                stops.add(customer);
            }
        }
        List<int[]> spans = new ArrayList<>();
        for (int start = 0; start < stops.size(); start++) {
            List<Integer> span = new ArrayList<>();
            for (int end = start; end < stops.size() && span.size() < maxSize; end++) {
                span.add(stops.get(end));
                if (span.size() >= minSize) {
                    spans.add(rankUniverse(toSortedArray(span), customerScores, pairScores));
                }
            }
        }
        return spans;
    }

    private static void addSupportUniverse(List<SupportUniverse> universes,
                                           Set<Long> seen,
                                           int[] rawCustomers,
                                           double[] customerScores,
                                           double[][] pairScores,
                                           int minSize,
                                           String source) {
        int[] customers = rankUniverse(rawCustomers, customerScores, pairScores);
        if (customers.length < minSize) {
            return;
        }
        long key = customerMask(customers);
        if (seen.add(key)) {
            universes.add(new SupportUniverse(customers,
                    supportUniverseScore(customers, customerScores, pairScores), source));
        }
    }

    private static int[] supportNeighborhood(int seed,
                                             int[] rankedCustomers,
                                             double[] customerScores,
                                             double[][] pairScores,
                                             int limit) {
        int[] raw = new int[Math.min(limit, rankedCustomers.length)];
        raw[0] = seed;
        int p = 1;
        for (int customer : rankedCustomers) {
            if (customer == seed) {
                continue;
            }
            raw[p++] = customer;
            if (p >= raw.length) {
                break;
            }
        }
        Integer[] boxed = new Integer[p];
        for (int i = 0; i < p; i++) {
            boxed[i] = raw[i];
        }
        Arrays.sort(boxed, (a, b) -> {
            double scoreA = (a == seed ? 1.0 : 0.0) + pairScores[seed][a] + 0.1 * customerScores[a];
            double scoreB = (b == seed ? 1.0 : 0.0) + pairScores[seed][b] + 0.1 * customerScores[b];
            int cmp = Double.compare(scoreB, scoreA);
            return cmp != 0 ? cmp : Integer.compare(a, b);
        });
        int[] out = new int[p];
        for (int i = 0; i < p; i++) {
            out[i] = boxed[i];
        }
        return out;
    }

    private static int[] trimUniverse(int[] universe, int limit) {
        if (universe.length <= limit) {
            return universe;
        }
        return Arrays.copyOf(universe, limit);
    }

    private static int[] rankUniverse(int[] rawCustomers,
                                      double[] customerScores,
                                      double[][] pairScores) {
        boolean[] seen = new boolean[customerScores.length];
        List<Integer> customers = new ArrayList<>();
        for (int customer : rawCustomers) {
            if (customer > 0 && customer < seen.length && !seen[customer]) {
                seen[customer] = true;
                customers.add(customer);
            }
        }
        customers.sort((a, b) -> {
            double scoreA = customerScores[a] + pairScoreSum(a, customers, pairScores);
            double scoreB = customerScores[b] + pairScoreSum(b, customers, pairScores);
            int cmp = Double.compare(scoreB, scoreA);
            return cmp != 0 ? cmp : Integer.compare(a, b);
        });
        int[] ranked = new int[customers.size()];
        for (int i = 0; i < customers.size(); i++) {
            ranked[i] = customers.get(i);
        }
        return ranked;
    }

    private static double supportUniverseScore(int[] customers,
                                               double[] customerScores,
                                               double[][] pairScores) {
        double score = 0.0;
        for (int i = 0; i < customers.length; i++) {
            score += customerScores[customers[i]];
            for (int j = i + 1; j < customers.length; j++) {
                score += 0.25 * pairScores[customers[i]][customers[j]];
            }
        }
        return score / (1.0 + 0.15 * customers.length);
    }

    private static double pairScoreSum(int customer,
                                       List<Integer> customers,
                                       double[][] pairScores) {
        double score = 0.0;
        for (int other : customers) {
            if (other != customer) {
                score += pairScores[customer][other];
            }
        }
        return score;
    }

    private static int[] rankByScores(double[] scores, int n) {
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

    private static int supportUniverseLimit(SolverConfig config) {
        if (config.subsetRowSupportUniverseLimit <= 0) {
            return Integer.MAX_VALUE;
        }
        return config.subsetRowSupportUniverseLimit;
    }

    private static int separationBudget(SolverConfig config) {
        if (config.subsetRowSupportEnumerationLimit <= 0) {
            return Integer.MAX_VALUE;
        }
        return config.subsetRowSupportEnumerationLimit;
    }

    private static int exactSupportUniverseSize(int n, SolverConfig config) {
        if (config.subsetRowExactSupportUniverseSize <= 0) {
            return n;
        }
        return Math.min(n, config.subsetRowExactSupportUniverseSize);
    }

    private static int exactMemoryUniverseSize(int n, SolverConfig config) {
        if (config.subsetRowExactMemoryUniverseSize <= 0) {
            return n;
        }
        return Math.min(n, config.subsetRowExactMemoryUniverseSize);
    }

    private static int routeTopRoutes(int activeRouteCount, SolverConfig config) {
        if (config.subsetRowRouteTopRoutes <= 0) {
            return activeRouteCount;
        }
        return Math.max(12, Math.min(activeRouteCount, config.subsetRowRouteTopRoutes));
    }

    private static int supportNeighborhoodLimit(int n, SolverConfig config) {
        if (config.subsetRowSupportNeighborhoodLimit <= 0) {
            return n;
        }
        return Math.min(n, config.subsetRowSupportNeighborhoodLimit);
    }

    private static int maxWeightDenominator(SolverConfig config) {
        if (config.subsetRowMaxWeightDenominator <= 0) {
            return Integer.MAX_VALUE;
        }
        return Math.max(2, config.subsetRowMaxWeightDenominator);
    }

    private static long exactWeightAssignmentLimit(SolverConfig config) {
        if (config.subsetRowExactWeightAssignmentLimit <= 0L) {
            return Long.MAX_VALUE;
        }
        return config.subsetRowExactWeightAssignmentLimit;
    }

    private static boolean enumerateRouteSupportCandidates(InstanceData data,
                                                           List<MasterProblem.SolutionValue> values,
                                                           Set<String> existing,
                                                           List<ScoredCut> candidates,
                                                           int[] universe,
                                                           Set<Long> seenSupports,
                                                           int[] budget,
                                                           int[] chosen,
                                                           int depth,
                                                           int start,
                                                           int size,
                                                           SolverConfig config) {
        if (budget[0] <= 0) {
            return false;
        }
        if (depth == size) {
            budget[0]--;
            int[] support = Arrays.copyOf(chosen, chosen.length);
            Arrays.sort(support);
            if (!seenSupports.add(customerMask(support))) {
                return false;
            }
            evaluateExactSupportTemplates(data, values, existing, candidates, support, config);
            return true;
        }
        int remaining = size - depth - 1;
        boolean added = false;
        for (int idx = start; idx <= universe.length - remaining - 1; idx++) {
            chosen[depth] = universe[idx];
            added |= enumerateRouteSupportCandidates(data, values, existing, candidates, universe, seenSupports,
                    budget, chosen, depth + 1, idx + 1, size, config);
            if (budget[0] <= 0) {
                break;
            }
        }
        return added;
    }

    private static void evaluateExactSupportTemplates(InstanceData data,
                                                      List<MasterProblem.SolutionValue> values,
                                                      Set<String> existing,
                                                      List<ScoredCut> candidates,
                                                      int[] support,
                                                      SolverConfig config) {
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
            evaluateWeightedFamily(data, values, existing, candidates, support, tolerance, config);
        }
    }

    private static void evaluateWeightedFamily(InstanceData data,
                                               List<MasterProblem.SolutionValue> values,
                                               Set<String> existing,
                                               List<ScoredCut> candidates,
                                               int[] support,
                                               double tolerance,
                                               SolverConfig config) {
        Set<String> seenWeights = new HashSet<>();
        int maxDenominator = maxWeightDenominator(config);
        for (int denominator = 3; denominator <= maxDenominator; denominator++) {
            if (exactWeightAssignmentsAllowed(support.length, denominator, config)) {
                int[] weights = new int[support.length];
                enumerateSystematicWeightedAssignments(data, values, existing, candidates, support,
                        denominator, tolerance, config, weights, 0, seenWeights);
            } else {
                addStructuredWeightedAssignments(data, values, existing, candidates, support,
                        denominator, tolerance, config, seenWeights);
            }
        }
    }

    private static boolean exactWeightAssignmentsAllowed(int supportSize,
                                                         int denominator,
                                                         SolverConfig config) {
        long count = 1L;
        long limit = exactWeightAssignmentLimit(config);
        for (int i = 0; i < supportSize; i++) {
            if (count > limit / Math.max(1L, denominator - 1L)) {
                return false;
            }
            count *= (denominator - 1L);
            if (count > limit) {
                return false;
            }
        }
        return true;
    }

    private static void enumerateSystematicWeightedAssignments(InstanceData data,
                                                               List<MasterProblem.SolutionValue> values,
                                                               Set<String> existing,
                                                               List<ScoredCut> candidates,
                                                               int[] support,
                                                               int denominator,
                                                               double tolerance,
                                                               SolverConfig config,
                                                               int[] weights,
                                                               int depth,
                                                               Set<String> seenWeights) {
        if (depth == weights.length) {
            addWeightedTemplate(data, values, existing, candidates, support,
                    Arrays.copyOf(weights, weights.length), denominator, tolerance, config, seenWeights);
            return;
        }
        for (int weight = 1; weight < denominator; weight++) {
            weights[depth] = weight;
            enumerateSystematicWeightedAssignments(data, values, existing, candidates, support,
                    denominator, tolerance, config, weights, depth + 1, seenWeights);
        }
    }

    private static void addStructuredWeightedAssignments(InstanceData data,
                                                         List<MasterProblem.SolutionValue> values,
                                                         Set<String> existing,
                                                         List<ScoredCut> candidates,
                                                         int[] support,
                                                         int denominator,
                                                         double tolerance,
                                                         SolverConfig config,
                                                         Set<String> seenWeights) {
        int n = support.length;
        for (int weight = 1; weight < denominator; weight++) {
            addWeightedTemplate(data, values, existing, candidates, support,
                    uniformWeights(n, weight), denominator, tolerance, config, seenWeights);
        }
        for (int base = 1; base < denominator; base++) {
            for (int pivotWeight = 1; pivotWeight < denominator; pivotWeight++) {
                if (pivotWeight == base) {
                    continue;
                }
                for (int pivot = 0; pivot < n; pivot++) {
                    int[] weights = uniformWeights(n, base);
                    weights[pivot] = pivotWeight;
                    addWeightedTemplate(data, values, existing, candidates, support,
                            weights, denominator, tolerance, config, seenWeights);
                }
                for (int pivotA = 0; pivotA < n; pivotA++) {
                    for (int pivotB = pivotA + 1; pivotB < n; pivotB++) {
                        int[] weights = uniformWeights(n, base);
                        weights[pivotA] = pivotWeight;
                        weights[pivotB] = pivotWeight;
                        addWeightedTemplate(data, values, existing, candidates, support,
                                weights, denominator, tolerance, config, seenWeights);
                    }
                }
            }
        }
        for (int phase = 0; phase < denominator - 1; phase++) {
            int[] forward = new int[n];
            int[] reverse = new int[n];
            for (int i = 0; i < n; i++) {
                forward[i] = 1 + ((i + phase) % (denominator - 1));
                reverse[n - i - 1] = forward[i];
            }
            addWeightedTemplate(data, values, existing, candidates, support,
                    forward, denominator, tolerance, config, seenWeights);
            addWeightedTemplate(data, values, existing, candidates, support,
                    reverse, denominator, tolerance, config, seenWeights);
        }
    }

    private static void addWeightedTemplate(InstanceData data,
                                            List<MasterProblem.SolutionValue> values,
                                            Set<String> existing,
                                            List<ScoredCut> candidates,
                                            int[] support,
                                            int[] weights,
                                            int denominator,
                                            double tolerance,
                                            SolverConfig config,
                                            Set<String> seenWeights) {
        String key = weightKey(weights, denominator);
        if (!seenWeights.add(key)) {
            return;
        }
        tryGreedyWeightedTemplate(data, values, existing, candidates, support,
                weights, denominator, tolerance, config);
    }

    private static String weightKey(int[] weights, int denominator) {
        StringBuilder sb = new StringBuilder();
        sb.append(denominator).append(':');
        for (int weight : weights) {
            sb.append(weight).append(',');
        }
        return sb.toString();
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
        int size = chosen.length;
        int[] weights = new int[size];
        if (size <= 8) {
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
        MemorySearchContext context = buildMemorySearchContext(data.n, values, chosen, config);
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
        int candidateLimit = memoryCandidateLimit(context.rankedExtras.length, config);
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
        if (universe.length > exactMemoryUniverseSize(context.inCore.length - 1, config)) {
            return branchAndBoundMemory(values, chosen, weights, denominator,
                    targetViolation, universe, incumbent);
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

    private static MemoryCandidate branchAndBoundMemory(List<MasterProblem.SolutionValue> values,
                                                        int[] chosen,
                                                        int[] weights,
                                                        int denominator,
                                                        double targetViolation,
                                                        int[] universe,
                                                        MemoryCandidate incumbent) {
        MemoryCandidate[] best = new MemoryCandidate[]{incumbent};
        List<Integer> extras = new ArrayList<>();
        branchAndBoundMemory(values, chosen, weights, denominator, targetViolation,
                universe, 0, extras, best);
        return best[0];
    }

    private static void branchAndBoundMemory(List<MasterProblem.SolutionValue> values,
                                             int[] chosen,
                                             int[] weights,
                                             int denominator,
                                             double targetViolation,
                                             int[] universe,
                                             int index,
                                             List<Integer> extras,
                                             MemoryCandidate[] best) {
        int bestExtraCount = best[0] == null ? Integer.MAX_VALUE
                : Math.max(0, best[0].memory.length - chosen.length);
        if (extras.size() >= bestExtraCount) {
            return;
        }

        int[] currentMemory = mergeSupportWithExtras(chosen, extras);
        MemoryCandidate current = evaluateMemory(values, chosen, weights, denominator, currentMemory);
        if (current.violation + 1e-9 >= targetViolation) {
            if (best[0] == null || betterMemory(current, best[0], targetViolation)) {
                best[0] = current;
            }
            return;
        }
        if (index >= universe.length) {
            return;
        }

        int[] optimisticMemory = mergeSupportWithExtrasAndSuffix(chosen, extras, universe, index);
        MemoryCandidate optimistic = evaluateMemory(values, chosen, weights, denominator, optimisticMemory);
        if (optimistic.violation + 1e-9 < targetViolation) {
            return;
        }

        branchAndBoundMemory(values, chosen, weights, denominator, targetViolation,
                universe, index + 1, extras, best);

        extras.add(universe[index]);
        branchAndBoundMemory(values, chosen, weights, denominator, targetViolation,
                universe, index + 1, extras, best);
        extras.remove(extras.size() - 1);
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
        boolean[] selected = new boolean[context.inCore.length];
        List<Integer> ordered = new ArrayList<>();
        for (int customer : context.searchExtras) {
            appendMemoryCustomer(ordered, selected, context.inCore, customer);
        }
        for (int[] memory : context.routeSeedMemories) {
            for (int customer : memory) {
                appendMemoryCustomer(ordered, selected, context.inCore, customer);
            }
        }
        for (int[] memory : context.routeUnionSeedMemories) {
            for (int customer : memory) {
                appendMemoryCustomer(ordered, selected, context.inCore, customer);
            }
        }
        if (incumbent != null) {
            for (int customer : incumbent.memory) {
                appendMemoryCustomer(ordered, selected, context.inCore, customer);
            }
        }
        for (int customer = 1; customer < selected.length; customer++) {
            if (!context.inCore[customer]) {
                appendMemoryCustomer(ordered, selected, context.inCore, customer);
            }
        }
        int[] universe = new int[ordered.size()];
        for (int i = 0; i < ordered.size(); i++) {
            universe[i] = ordered.get(i);
        }
        return universe;
    }

    private static void appendMemoryCustomer(List<Integer> ordered,
                                             boolean[] selected,
                                             boolean[] inCore,
                                             int customer) {
        if (customer > 0 && customer < selected.length && !inCore[customer] && !selected[customer]) {
            selected[customer] = true;
            ordered.add(customer);
        }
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
        int prefixLimit = memorySeedPrefixLimit(context.rankedExtras.length, config);
        for (int len = 1; len <= prefixLimit; len++) {
            addSeed(seeds, seen, mergeSupportWithExtras(chosen, context.rankedExtras, len));
        }
        int pairLimit = memoryPairLimit(context.rankedExtras.length, config);
        for (int i = 0; i < pairLimit; i++) {
            addSeed(seeds, seen, mergeSupportWithExplicitExtras(chosen,
                    context.rankedExtras[i]));
            for (int j = i + 1; j < pairLimit; j++) {
                addSeed(seeds, seen, mergeSupportWithExplicitExtras(chosen,
                        context.rankedExtras[i], context.rankedExtras[j]));
            }
        }
        for (int[] memory : context.routeSeedMemories) {
            addSeed(seeds, seen, memory);
        }
        for (int[] memory : context.routeUnionSeedMemories) {
            addSeed(seeds, seen, memory);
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
                                                                int[] chosen,
                                                                SolverConfig config) {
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
        int[] searchExtras = memorySearchOrder(scores, inCore);
        List<int[]> routeSeeds = new ArrayList<>();
        List<int[]> routeUnionSeeds = new ArrayList<>();
        Set<Long> seenSeeds = new HashSet<>();
        List<MasterProblem.SolutionValue> rankedRoutes = new ArrayList<>(values);
        rankedRoutes.sort(Comparator.comparingDouble((MasterProblem.SolutionValue sv) -> sv.value).reversed());
        int topRoutes = memoryRouteSeedLimit(rankedRoutes.size(), config);
        for (int i = 0; i < topRoutes; i++) {
            MasterProblem.SolutionValue sv = rankedRoutes.get(i);
            if (sv.value <= 1e-9) {
                continue;
            }
            int[] memory = routeMemorySeed(sv.route, inCore, chosen);
            if (memory.length <= chosen.length) {
                continue;
            }
            long key = customerMask(memory);
            if (seenSeeds.add(key)) {
                routeSeeds.add(memory);
            }
        }
        for (int i = 0; i < topRoutes; i++) {
            MasterProblem.SolutionValue left = rankedRoutes.get(i);
            if (left.value <= 1e-9) {
                continue;
            }
            int[] leftMemory = routeMemorySeed(left.route, inCore, chosen);
            for (int j = i + 1; j < topRoutes; j++) {
                MasterProblem.SolutionValue right = rankedRoutes.get(j);
                if (right.value <= 1e-9) {
                    continue;
                }
                int[] union = unionSorted(leftMemory, routeMemorySeed(right.route, inCore, chosen));
                if (union.length <= chosen.length) {
                    continue;
                }
                long key = customerMask(union);
                if (seenSeeds.add(key)) {
                    routeUnionSeeds.add(union);
                }
            }
        }
        sortMemorySeeds(routeSeeds, inCore, scores);
        sortMemorySeeds(routeUnionSeeds, inCore, scores);
        return new MemorySearchContext(inCore, rankedExtras, searchExtras, scores,
                routeSeeds.toArray(new int[0][]),
                routeUnionSeeds.toArray(new int[0][]));
    }

    private static int memoryCandidateLimit(int available, SolverConfig config) {
        if (config.subsetRowMemoryCandidatePool <= 0) {
            return available;
        }
        return Math.min(available, config.subsetRowMemoryCandidatePool);
    }

    private static int memorySeedPrefixLimit(int available, SolverConfig config) {
        if (config.subsetRowMemorySeedPrefixes <= 0) {
            return available;
        }
        return Math.min(available, config.subsetRowMemorySeedPrefixes);
    }

    private static int memoryPairLimit(int available, SolverConfig config) {
        int candidateLimit = memoryCandidateLimit(available, config);
        if (config.subsetRowMemoryCandidatePool <= 0) {
            return candidateLimit;
        }
        return Math.min(4, candidateLimit);
    }

    private static int memoryRouteSeedLimit(int activeRouteCount, SolverConfig config) {
        if (config.subsetRowRouteTopRoutes <= 0) {
            return activeRouteCount;
        }
        int base = config.useLmR1cFullBudget ? routeTopRoutes(activeRouteCount, config) : 12;
        return Math.min(activeRouteCount, Math.min(24, base));
    }

    private static int[] memorySearchOrder(double[] scores, boolean[] inCore) {
        List<Integer> customers = new ArrayList<>();
        for (int customer = 1; customer < scores.length; customer++) {
            if (!inCore[customer]) {
                customers.add(customer);
            }
        }
        customers.sort((a, b) -> {
            int cmp = Double.compare(scores[a], scores[b]);
            return cmp != 0 ? cmp : Integer.compare(a, b);
        });
        int[] out = new int[customers.size()];
        for (int i = 0; i < customers.size(); i++) {
            out[i] = customers.get(i);
        }
        return out;
    }

    private static void sortMemorySeeds(List<int[]> memories,
                                        boolean[] inCore,
                                        double[] scores) {
        memories.sort((a, b) -> {
            int cmp = Double.compare(memorySeedScore(b, inCore, scores), memorySeedScore(a, inCore, scores));
            if (cmp != 0) {
                return cmp;
            }
            cmp = Integer.compare(a.length, b.length);
            if (cmp != 0) {
                return cmp;
            }
            return Long.compare(customerMask(a), customerMask(b));
        });
    }

    private static double memorySeedScore(int[] memory,
                                          boolean[] inCore,
                                          double[] scores) {
        double score = 0.0;
        for (int customer : memory) {
            if (customer > 0 && customer < scores.length && !inCore[customer]) {
                score += scores[customer];
            }
        }
        return score;
    }

    private static int[] routeMemorySeed(RouteColumn route, boolean[] inCore, int[] chosen) {
        List<Integer> extras = new ArrayList<>();
        for (int customer = route.covered.nextSetBit(1);
             customer >= 0;
             customer = route.covered.nextSetBit(customer + 1)) {
            if (!inCore[customer]) {
                extras.add(customer);
            }
        }
        return mergeSupportWithExtras(chosen, extras);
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

    private static int[] mergeSupportWithExtras(int[] chosen, List<Integer> extras) {
        int[] memory = Arrays.copyOf(chosen, chosen.length + extras.size());
        for (int i = 0; i < extras.size(); i++) {
            memory[chosen.length + i] = extras.get(i);
        }
        Arrays.sort(memory);
        return dedupeSorted(memory);
    }

    private static int[] mergeSupportWithExtrasAndSuffix(int[] chosen, List<Integer> extras,
                                                         int[] universe, int suffixStart) {
        int[] memory = Arrays.copyOf(chosen, chosen.length + extras.size() + (universe.length - suffixStart));
        int p = chosen.length;
        for (int customer : extras) {
            memory[p++] = customer;
        }
        for (int idx = suffixStart; idx < universe.length; idx++) {
            memory[p++] = universe[idx];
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

    private static int[] unionSorted(int[] a, int[] b) {
        int[] merged = Arrays.copyOf(a, a.length + b.length);
        System.arraycopy(b, 0, merged, a.length, b.length);
        Arrays.sort(merged);
        return dedupeSorted(merged);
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
        final int[] searchExtras;
        final double[] scores;
        final int[][] routeSeedMemories;
        final int[][] routeUnionSeedMemories;

        MemorySearchContext(boolean[] inCore, int[] rankedExtras,
                            int[] searchExtras, double[] scores,
                            int[][] routeSeedMemories,
                            int[][] routeUnionSeedMemories) {
            this.inCore = inCore;
            this.rankedExtras = rankedExtras;
            this.searchExtras = searchExtras;
            this.scores = scores;
            this.routeSeedMemories = routeSeedMemories;
            this.routeUnionSeedMemories = routeUnionSeedMemories;
        }
    }

    private static final class SupportUniverse {
        final int[] customers;
        final double score;
        final String source;

        SupportUniverse(int[] customers, double score, String source) {
            this.customers = customers;
            this.score = score;
            this.source = source;
        }
    }

    private static final class SupportSeparationContext {
        final int[] rankedCustomers;
        final List<SupportUniverse> universes;

        SupportSeparationContext(int[] rankedCustomers, List<SupportUniverse> universes) {
            this.rankedCustomers = rankedCustomers;
            this.universes = universes;
        }
    }
}
