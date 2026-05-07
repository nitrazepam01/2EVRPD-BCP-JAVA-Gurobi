package evrpd;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Random;
import java.util.Set;

final class HeuristicColumnPool {
    private HeuristicColumnPool() {
    }

    static List<RouteColumn> generate(InstanceData data, DroneScheduleEnumerator schedules,
                                       SolverConfig config, int limit) {
        List<RouteColumn> candidates = new ArrayList<>();
        if (limit <= 0) {
            return candidates;
        }
        Set<String> seen = new HashSet<>();
        List<List<Integer>> orders = new ArrayList<>();
        List<Integer> customers = new ArrayList<>();
        for (int i = 1; i <= data.n; i++) {
            customers.add(i);
        }

        List<Integer> byDeadline = new ArrayList<>(customers);
        byDeadline.sort(Comparator.comparingDouble(i -> data.deadline[i]));
        orders.add(byDeadline);

        List<Integer> byDepot = new ArrayList<>(customers);
        byDepot.sort(Comparator.comparingDouble(i -> data.truckTime[0][i]));
        orders.add(byDepot);

        List<Integer> farDepot = new ArrayList<>(customers);
        farDepot.sort(Comparator.comparingDouble((Integer i) -> data.truckTime[0][i]).reversed());
        orders.add(farDepot);

        List<Integer> byDemand = new ArrayList<>(customers);
        byDemand.sort(Comparator.comparingDouble((Integer i) -> data.demand[i]).reversed()
                .thenComparingDouble(i -> data.deadline[i]));
        orders.add(byDemand);

        for (int seed = 1; seed <= data.n && orders.size() < 4 + Math.min(data.n, 25); seed++) {
            orders.add(nearestNeighborOrder(data, seed));
        }

        Random rnd = new Random(20250505L);
        for (int k = 0; k < Math.min(160, Math.max(20, data.n * 6)); k++) {
            List<Integer> shuffled = new ArrayList<>(customers);
            Collections.shuffle(shuffled, rnd);
            if (k % 3 == 0) {
                shuffled.sort(Comparator.comparingDouble(i -> data.deadline[i] + 0.25 * rnd.nextDouble()));
            } else if (k % 3 == 1) {
                shuffled = randomizedNearestOrder(data, shuffled.get(0), rnd);
            }
            orders.add(shuffled);
        }

        int maxD = config.effectiveMaxDrones(data);
        int maxLen = data.n <= 25 ? 14 : 18;
        int candidateMultiplier = data.n < 20 ? 5 : 20;
        int candidateExtra = data.n < 20 ? 2_000 : 10_000;
        int candidateCap = Math.max(limit,
                Math.min(Math.max(limit * candidateMultiplier, limit + candidateExtra), 100_000));
        for (List<Integer> order : orders) {
            if (candidates.size() >= candidateCap) {
                break;
            }
            for (int start = 0; start < order.size(); start++) {
                List<Integer> segment = new ArrayList<>();
                for (int end = start; end < order.size() && segment.size() < maxLen; end++) {
                    segment.add(order.get(end));
                    RouteColumn base = InitialColumns.makeTruckOnlyRoute(data, segment, 0);
                    if (base == null) {
                        if (data.n >= 20 && segment.size() >= 4) {
                            emitDroneAssistedVariants(data, schedules, segment, maxD,
                                    candidates, seen, candidateCap);
                            if (candidates.size() >= candidateCap) {
                                break;
                            }
                        }
                        continue;
                    }
                    emitVariants(data, schedules, base, maxD, candidates, seen, candidateCap);
                    if (candidates.size() >= candidateCap) {
                        break;
                    }
                }
                if (candidates.size() >= candidateCap) {
                    break;
                }
            }
            for (RouteColumn route : insertionPartitionRoutes(data, schedules, order, maxD)) {
                add(candidates, seen, route, candidateCap);
                if (candidates.size() >= candidateCap) {
                    break;
                }
            }
        }
        if (data.n >= 20) {
            for (int d = 1; d <= maxD && candidates.size() < candidateCap; d++) {
                for (int variant = 0; variant < 2 && candidates.size() < candidateCap; variant++) {
                    for (RouteColumn route : reachabilityInsertionRoutes(data, schedules, d, variant)) {
                        add(candidates, seen, route, candidateCap);
                        if (candidates.size() >= candidateCap) {
                            break;
                        }
                    }
                }
            }
        }
        return select(data, schedules, candidates, limit);
    }

    private static void emitDroneAssistedVariants(InstanceData data, DroneScheduleEnumerator schedules,
                                                  List<Integer> segment, int maxD,
                                                  List<RouteColumn> out, Set<String> seen,
                                                  int limit) {
        Set<Integer> segmentSet = new HashSet<>(segment);
        for (int d = 1; d <= maxD; d++) {
            for (int launch : segment) {
                int checked = 0;
                for (DroneSchedule schedule : schedules.schedules(launch, d)) {
                    if (checked++ >= 300) {
                        break;
                    }
                    if (schedule.isEmpty() || !canServeFromSegment(schedule, segmentSet)) {
                        continue;
                    }
                    List<Integer> stops = removeScheduledCustomers(segment, schedule);
                    if (stops.size() == segment.size()) {
                        continue;
                    }
                    stops.add(0, 0);
                    stops.add(0);
                    RouteColumn candidate = InitialColumns.makeRoute(data, stops, List.of(schedule), d);
                    candidate = RouteRefiner.refine(data, candidate);
                    add(out, seen, candidate, limit);
                    if (out.size() >= limit) {
                        return;
                    }
                    RouteColumn improved = RouteOptimizer.improveWithDrones(data, schedules, candidate, d);
                    add(out, seen, improved, limit);
                    if (out.size() >= limit) {
                        return;
                    }
                }
            }
        }
    }

    private static boolean canServeFromSegment(DroneSchedule schedule, Set<Integer> segmentSet) {
        if (!segmentSet.contains(schedule.launch)) {
            return false;
        }
        for (int c : schedule.customers) {
            if (c == schedule.launch || !segmentSet.contains(c)) {
                return false;
            }
        }
        return true;
    }

    private static List<Integer> removeScheduledCustomers(List<Integer> segment, DroneSchedule schedule) {
        List<Integer> stops = new ArrayList<>();
        for (int node : segment) {
            boolean remove = false;
            for (int c : schedule.customers) {
                if (node == c) {
                    remove = true;
                    break;
                }
            }
            if (!remove) {
                stops.add(node);
            }
        }
        return stops;
    }

    private static List<Integer> nearestNeighborOrder(InstanceData data, int seed) {
        List<Integer> order = new ArrayList<>();
        boolean[] used = new boolean[data.n + 1];
        int current = seed;
        for (int count = 0; count < data.n; count++) {
            order.add(current);
            used[current] = true;
            int best = -1;
            double bestCost = Double.POSITIVE_INFINITY;
            for (int j = 1; j <= data.n; j++) {
                if (!used[j] && data.truckTime[current][j] < bestCost) {
                    bestCost = data.truckTime[current][j];
                    best = j;
                }
            }
            if (best < 0) {
                break;
            }
            current = best;
        }
        for (int j = 1; j <= data.n; j++) {
            if (!used[j]) {
                order.add(j);
            }
        }
        return order;
    }

    private static List<Integer> randomizedNearestOrder(InstanceData data, int seed, Random rnd) {
        List<Integer> order = new ArrayList<>();
        boolean[] used = new boolean[data.n + 1];
        int current = seed;
        for (int count = 0; count < data.n; count++) {
            order.add(current);
            used[current] = true;
            List<Integer> nearest = new ArrayList<>();
            for (int j = 1; j <= data.n; j++) {
                if (!used[j]) {
                    nearest.add(j);
                }
            }
            if (nearest.isEmpty()) {
                break;
            }
            final int currentNode = current;
            nearest.sort(Comparator.comparingDouble(j -> data.truckTime[currentNode][j]));
            current = nearest.get(rnd.nextInt(Math.min(4, nearest.size())));
        }
        for (int j = 1; j <= data.n; j++) {
            if (!used[j]) {
                order.add(j);
            }
        }
        return order;
    }

    private static void emitVariants(InstanceData data, DroneScheduleEnumerator schedules,
                                     RouteColumn base, int maxD, List<RouteColumn> out,
                                     Set<String> seen, int limit) {
        RouteColumn optimized = RouteRefiner.refine(data, base);
        add(out, seen, optimized, limit);
        if (out.size() >= limit) {
            return;
        }
        for (int d = 1; d <= maxD; d++) {
            RouteColumn seed = InitialColumns.makeRoute(data, optimized.truckStops, optimized.schedules, d);
            if (seed == null) {
                seed = InitialColumns.makeRoute(data, base.truckStops, base.schedules, d);
            }
            if (seed == null) {
                continue;
            }
            RouteColumn improved = droneify(data, schedules, seed, d);
            improved = RouteRefiner.refine(data, improved);
            add(out, seen, improved, limit);
            if (out.size() >= limit) {
                return;
            }
            if (data.n >= 20) {
                emitExternalDroneAttachments(data, schedules, seed, d, out, seen, limit);
                if (out.size() >= limit) {
                    return;
                }
            }
        }
    }

    private static void emitExternalDroneAttachments(InstanceData data, DroneScheduleEnumerator schedules,
                                                     RouteColumn base, int d,
                                                     List<RouteColumn> out, Set<String> seen,
                                                     int limit) {
        if (base == null || d <= 0) {
            return;
        }
        Set<Integer> launchesWithSchedule = new HashSet<>();
        for (DroneSchedule schedule : base.schedules) {
            if (!schedule.isEmpty()) {
                launchesWithSchedule.add(schedule.launch);
            }
        }
        for (int idx = 1; idx < base.truckStops.size() - 1; idx++) {
            int launch = base.truckStops.get(idx);
            if (launchesWithSchedule.contains(launch)) {
                continue;
            }
            int checked = 0;
            for (DroneSchedule schedule : schedules.schedules(launch, d)) {
                if (checked++ >= 300) {
                    break;
                }
                if (schedule.isEmpty() || overlapsCovered(base, schedule)) {
                    continue;
                }
                List<DroneSchedule> newSchedules = new ArrayList<>(base.schedules);
                newSchedules.add(schedule);
                RouteColumn candidate = InitialColumns.makeRoute(data, base.truckStops, newSchedules, d);
                candidate = RouteRefiner.refine(data, candidate);
                add(out, seen, candidate, limit);
                if (out.size() >= limit) {
                    return;
                }
            }
        }
    }

    private static boolean overlapsCovered(RouteColumn route, DroneSchedule schedule) {
        for (int c : schedule.customers) {
            if (route.covered.get(c)) {
                return true;
            }
        }
        return false;
    }

    private static List<RouteColumn> insertionPartitionRoutes(InstanceData data, DroneScheduleEnumerator schedules,
                                                              List<Integer> order, int maxD) {
        List<List<Integer>> routes = new ArrayList<>();
        for (int k = 0; k < data.vehicleLimit; k++) {
            routes.add(new ArrayList<>());
        }
        for (int customer : order) {
            double bestDelta = Double.POSITIVE_INFINITY;
            int bestRoute = -1;
            int bestPos = -1;
            for (int r = 0; r < routes.size(); r++) {
                List<Integer> base = routes.get(r);
                RouteColumn old = base.isEmpty() ? null : InitialColumns.makeTruckOnlyRoute(data, base, 0);
                double oldCost = old == null ? 0.0 : old.cost;
                for (int pos = 0; pos <= base.size(); pos++) {
                    List<Integer> trial = new ArrayList<>(base);
                    trial.add(pos, customer);
                    RouteColumn col = InitialColumns.makeTruckOnlyRoute(data, trial, 0);
                    if (col == null) {
                        continue;
                    }
                    double delta = col.cost - oldCost;
                    if (delta < bestDelta) {
                        bestDelta = delta;
                        bestRoute = r;
                        bestPos = pos;
                    }
                }
            }
            if (bestRoute < 0) {
                List<Integer> singleton = new ArrayList<>();
                singleton.add(customer);
                routes.add(singleton);
            } else {
                routes.get(bestRoute).add(bestPos, customer);
            }
        }

        List<RouteColumn> out = new ArrayList<>();
        Set<String> seen = new HashSet<>();
        int cap = Math.max(20, data.vehicleLimit * Math.max(1, maxD + 1));
        for (List<Integer> route : routes) {
            if (route.isEmpty()) {
                continue;
            }
            RouteColumn base = InitialColumns.makeTruckOnlyRoute(data, route, 0);
            if (base == null) {
                continue;
            }
            emitVariants(data, schedules, base, maxD, out, seen, cap);
        }
        return out;
    }

    private static List<RouteColumn> reachabilityInsertionRoutes(InstanceData data,
                                                                 DroneScheduleEnumerator schedules,
                                                                 int d, int variant) {
        List<RouteState> states = new ArrayList<>();
        for (int k = 0; k < Math.max(1, data.vehicleLimit); k++) {
            states.add(new RouteState(d));
        }
        Set<Integer> unserved = new HashSet<>();
        for (int i = 1; i <= data.n; i++) {
            unserved.add(i);
        }

        while (!unserved.isEmpty()) {
            int hub = chooseReachabilityHub(data, schedules, unserved, d, variant);
            if (hub < 0) {
                break;
            }
            InsertChoice choice = bestReachabilityInsertion(data, schedules, states, unserved, hub, d);
            if (choice == null) {
                RouteColumn singleton = InitialColumns.makeTruckOnlyRoute(data, List.of(hub), 0);
                if (singleton == null) {
                    unserved.remove(hub);
                    continue;
                }
                RouteState extra = new RouteState(0);
                extra.stops.clear();
                extra.stops.addAll(singleton.truckStops);
                states.add(extra);
                unserved.remove(hub);
                continue;
            }
            RouteState state = states.get(choice.routeIndex);
            state.stops = choice.stops;
            state.schedules = choice.schedules;
            unserved.remove(hub);
            if (choice.schedule != null && !choice.schedule.isEmpty()) {
                for (int c : choice.schedule.customers) {
                    unserved.remove(c);
                }
            }
        }

        List<RouteColumn> out = new ArrayList<>();
        Set<String> seen = new HashSet<>();
        for (RouteState state : states) {
            if (state.stops.size() <= 2) {
                continue;
            }
            RouteColumn route = InitialColumns.makeRoute(data, state.stops, state.schedules, state.droneCount);
            add(out, seen, route, Math.max(1, data.vehicleLimit * 8));
            RouteColumn improved = RouteOptimizer.improveWithDrones(data, schedules, route, state.droneCount);
            add(out, seen, improved, Math.max(1, data.vehicleLimit * 8));
        }
        return out;
    }

    private static int chooseReachabilityHub(InstanceData data, DroneScheduleEnumerator schedules,
                                             Set<Integer> unserved, int d, int variant) {
        int best = -1;
        double bestScore = Double.NEGATIVE_INFINITY;
        for (int c : unserved) {
            int reachable = 0;
            double saving = 0.0;
            int checked = 0;
            for (DroneSchedule schedule : schedules.schedules(c, d)) {
                if (checked++ >= 400) {
                    break;
                }
                if (schedule.isEmpty()) {
                    continue;
                }
                boolean ok = true;
                for (int customer : schedule.customers) {
                    if (!unserved.contains(customer)) {
                        ok = false;
                        break;
                    }
                }
                if (!ok) {
                    continue;
                }
                reachable = Math.max(reachable, schedule.customers.length);
                double localSaving = 0.0;
                for (int customer : schedule.customers) {
                    localSaving += data.truckTime[0][customer] + data.truckService[customer]
                            + data.truckTime[customer][0];
                }
                saving = Math.max(saving, localSaving - Math.max(data.truckService[c], schedule.makespan));
            }
            double score = variant == 0
                    ? reachable * 10_000.0 - data.deadline[c] - 0.001 * data.truckTime[0][c]
                    : saving - 0.1 * data.deadline[c] - 0.001 * data.truckTime[0][c];
            if (score > bestScore) {
                bestScore = score;
                best = c;
            }
        }
        return best;
    }

    private static InsertChoice bestReachabilityInsertion(InstanceData data,
                                                          DroneScheduleEnumerator schedules,
                                                          List<RouteState> states,
                                                          Set<Integer> unserved,
                                                          int hub,
                                                          int d) {
        InsertChoice best = null;
        for (int r = 0; r < states.size(); r++) {
            RouteState state = states.get(r);
            if (state.droneCount != d) {
                continue;
            }
            RouteColumn oldRoute = InitialColumns.makeRoute(data, state.stops, state.schedules, state.droneCount);
            double oldCost = oldRoute == null ? 0.0 : oldRoute.cost;
            for (int pos = 1; pos < state.stops.size(); pos++) {
                List<Integer> trialStops = new ArrayList<>(state.stops);
                trialStops.add(pos, hub);
                best = considerInsertion(data, best, r, trialStops,
                        new ArrayList<>(state.schedules), DroneSchedule.EMPTY, oldCost, 1, d);

                int checked = 0;
                for (DroneSchedule schedule : schedules.schedules(hub, d)) {
                    if (checked++ >= 400) {
                        break;
                    }
                    if (schedule.isEmpty() || !allUnserved(schedule, unserved)) {
                        continue;
                    }
                    List<DroneSchedule> trialSchedules = new ArrayList<>(state.schedules);
                    trialSchedules.add(schedule);
                    int covered = 1 + schedule.customers.length;
                    best = considerInsertion(data, best, r, trialStops,
                            trialSchedules, schedule, oldCost, covered, d);
                }
            }
        }
        return best;
    }

    private static InsertChoice considerInsertion(InstanceData data, InsertChoice currentBest,
                                                  int routeIndex, List<Integer> stops,
                                                  List<DroneSchedule> schedules,
                                                  DroneSchedule schedule, double oldCost,
                                                  int covered, int droneCount) {
        RouteColumn route = InitialColumns.makeRoute(data, stops, schedules, droneCount);
        if (route == null) {
            return currentBest;
        }
        double delta = route.cost - oldCost;
        double score = delta / Math.max(1, covered) - 1e-4 * covered;
        if (currentBest == null || score < currentBest.score - 1e-9
                || (Math.abs(score - currentBest.score) <= 1e-9 && route.cost < currentBest.cost)) {
            return new InsertChoice(routeIndex, new ArrayList<>(stops),
                    new ArrayList<>(schedules), schedule, score, route.cost);
        }
        return currentBest;
    }

    private static boolean allUnserved(DroneSchedule schedule, Set<Integer> unserved) {
        for (int c : schedule.customers) {
            if (!unserved.contains(c)) {
                return false;
            }
        }
        return true;
    }

    private static RouteColumn droneify(InstanceData data, DroneScheduleEnumerator schedules,
                                        RouteColumn base, int d) {
        RouteColumn best = InitialColumns.makeRoute(data, base.truckStops, base.schedules, d);
        if (best == null) {
            return null;
        }
        best = RouteRefiner.refine(data, best);
        boolean improved = true;
        while (improved) {
            improved = false;
            RouteColumn bestCandidate = best;
            List<Integer> truckOrder = new ArrayList<>();
            Set<Integer> truckSet = new HashSet<>();
            for (int i = 1; i < best.truckStops.size() - 1; i++) {
                int node = best.truckStops.get(i);
                truckOrder.add(node);
                truckSet.add(node);
            }
            Set<Integer> alreadyDrone = new HashSet<>();
            for (DroneSchedule s : best.schedules) {
                for (int c : s.customers) {
                    alreadyDrone.add(c);
                }
            }
            for (int launch : truckOrder) {
                int checked = 0;
                for (DroneSchedule s : schedules.schedules(launch, d)) {
                    if (checked++ > 250) {
                        break;
                    }
                    if (s.isEmpty()) {
                        continue;
                    }
                    boolean ok = true;
                    for (int c : s.customers) {
                        if (c == launch || !truckSet.contains(c) || alreadyDrone.contains(c)) {
                            ok = false;
                            break;
                        }
                    }
                    if (!ok) {
                        continue;
                    }
                    List<Integer> newStops = new ArrayList<>();
                    for (int node : best.truckStops) {
                        boolean remove = false;
                        for (int c : s.customers) {
                            if (node == c) {
                                remove = true;
                                break;
                            }
                        }
                        if (!remove) {
                            newStops.add(node);
                        }
                    }
                    List<DroneSchedule> newSchedules = new ArrayList<>(best.schedules);
                    newSchedules.add(s);
                    RouteColumn candidate = InitialColumns.makeRoute(data, newStops, newSchedules, d);
                    if (candidate != null && candidate.cost + 1e-7 < bestCandidate.cost) {
                        bestCandidate = candidate;
                    }
                }
            }
            if (bestCandidate != best && bestCandidate.cost + 1e-7 < best.cost) {
                best = RouteRefiner.refine(data, bestCandidate);
                improved = true;
            }
        }
        return best.schedules.isEmpty() ? null : best;
    }

    private static List<RouteColumn> select(InstanceData data, DroneScheduleEnumerator schedules,
                                            List<RouteColumn> candidates, int limit) {
        if (candidates.size() <= limit) {
            return candidates;
        }
        int reserve = data.n < 20 ? 0 : Math.min(300, Math.max(25, limit / 20));
        int coreLimit = Math.max(1, limit - reserve);
        List<RouteColumn> out = new ArrayList<>();
        Set<String> seen = new HashSet<>();
        List<RouteColumn> byAverage = new ArrayList<>(candidates);
        byAverage.sort(Comparator
                .comparingDouble((RouteColumn r) -> r.cost / Math.max(1, r.covered.cardinality()))
                .thenComparingDouble(r -> r.cost));
        addMany(out, seen, byAverage, Math.max(1, (int) Math.round(coreLimit * 0.45)));

        List<RouteColumn> byCost = new ArrayList<>(candidates);
        byCost.sort(Comparator.comparingDouble(r -> r.cost));
        addMany(out, seen, byCost, Math.max(out.size(), (int) Math.round(coreLimit * 0.65)));

        List<RouteColumn> bySavings = new ArrayList<>(candidates);
        bySavings.sort(Comparator
                .comparingDouble((RouteColumn r) -> -savingsScore(data, r))
                .thenComparingDouble(r -> r.cost));
        addMany(out, seen, bySavings, Math.max(out.size(), (int) Math.round(coreLimit * 0.70)));

        addByCardinalitySavings(data, out, seen, candidates, coreLimit, 160);

        List<RouteColumn> byCoverage = new ArrayList<>(candidates);
        byCoverage.sort(Comparator
                .comparingInt((RouteColumn r) -> -r.covered.cardinality())
                .thenComparingDouble(r -> r.cost));
        addMany(out, seen, byCoverage, coreLimit);
        addOptimizedSelected(data, schedules, out, seen, limit, reserve);
        addMany(out, seen, byCoverage, limit);
        return out;
    }

    private static void addOptimizedSelected(InstanceData data, DroneScheduleEnumerator schedules,
                                             List<RouteColumn> out, Set<String> seen,
                                             int limit, int budget) {
        List<RouteColumn> seeds = new ArrayList<>(out);
        seeds.sort(Comparator
                .comparingDouble((RouteColumn r) -> r.cost / Math.max(1, r.covered.cardinality()))
                .thenComparingDouble((RouteColumn r) -> -savingsScore(data, r)));
        SolverConfig optimizerConfig = new SolverConfig();
        optimizerConfig.maxExactNeighborhood = -1;
        optimizerConfig.maxSchedulesPerExtension = -1;
        int optimized = 0;
        for (RouteColumn seed : seeds) {
            if (out.size() >= limit || optimized >= budget) {
                return;
            }
            int card = seed.covered.cardinality();
            if (card < 5 || card > 11) {
                continue;
            }
            RouteColumn route = RouteOptimizer.bestForCustomers(data, schedules, optimizerConfig,
                    customerSet(seed), seed);
            optimized++;
            add(out, seen, route, limit);
        }
    }

    private static Set<Integer> customerSet(RouteColumn route) {
        Set<Integer> out = new HashSet<>();
        for (int c = route.covered.nextSetBit(1); c >= 0; c = route.covered.nextSetBit(c + 1)) {
            out.add(c);
        }
        return out;
    }

    private static void addByCardinalitySavings(InstanceData data, List<RouteColumn> out,
                                                Set<String> seen, List<RouteColumn> candidates,
                                                int target, int perCardinality) {
        int maxCardinality = 0;
        for (RouteColumn route : candidates) {
            maxCardinality = Math.max(maxCardinality, route.covered.cardinality());
        }
        List<List<RouteColumn>> buckets = new ArrayList<>();
        for (int i = 0; i <= maxCardinality; i++) {
            buckets.add(new ArrayList<>());
        }
        for (RouteColumn route : candidates) {
            int card = route.covered.cardinality();
            if (card >= 2) {
                buckets.get(card).add(route);
            }
        }
        for (int card = 2; card <= maxCardinality; card++) {
            buckets.get(card).sort(Comparator
                    .comparingDouble((RouteColumn r) -> -savingsScore(data, r))
                    .thenComparingDouble(r -> r.cost));
        }
        for (int rank = 0; rank < perCardinality && out.size() < target; rank++) {
            for (int card = maxCardinality; card >= 2 && out.size() < target; card--) {
                List<RouteColumn> bucket = buckets.get(card);
                if (rank < bucket.size()) {
                    add(out, seen, bucket.get(rank), target);
                }
            }
        }
    }

    private static double savingsScore(InstanceData data, RouteColumn route) {
        double singleton = 0.0;
        for (int c = route.covered.nextSetBit(1); c >= 0; c = route.covered.nextSetBit(c + 1)) {
            singleton += data.truckTime[0][c] + data.truckService[c] + data.truckTime[c][0];
        }
        return singleton - route.cost;
    }

    private static void addMany(List<RouteColumn> out, Set<String> seen, List<RouteColumn> from, int target) {
        for (RouteColumn route : from) {
            if (out.size() >= target) {
                return;
            }
            add(out, seen, route, target);
        }
    }

    private static void add(List<RouteColumn> out, Set<String> seen, RouteColumn route, int limit) {
        if (route != null && out.size() < limit && seen.add(route.signature)) {
            out.add(route);
        }
    }

    private static final class RouteState {
        final int droneCount;
        List<Integer> stops = new ArrayList<>(List.of(0, 0));
        List<DroneSchedule> schedules = new ArrayList<>();

        RouteState(int droneCount) {
            this.droneCount = droneCount;
        }
    }

    private static final class InsertChoice {
        final int routeIndex;
        final List<Integer> stops;
        final List<DroneSchedule> schedules;
        final DroneSchedule schedule;
        final double score;
        final double cost;

        InsertChoice(int routeIndex, List<Integer> stops,
                     List<DroneSchedule> schedules, DroneSchedule schedule,
                     double score, double cost) {
            this.routeIndex = routeIndex;
            this.stops = stops;
            this.schedules = schedules;
            this.schedule = schedule;
            this.score = score;
            this.cost = cost;
        }
    }
}
