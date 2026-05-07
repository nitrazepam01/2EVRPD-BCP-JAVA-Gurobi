package evrpd;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

final class SolutionImprover {
    private SolutionImprover() {
    }

    static Result improveByRouteElimination(InstanceData data, DroneScheduleEnumerator schedules,
                                             SolverConfig config,
                                             List<MasterProblem.SolutionValue> incumbent) {
        return improveByRouteElimination(data, schedules, config, incumbent, Long.MAX_VALUE);
    }

    static Result improveByRouteElimination(InstanceData data, DroneScheduleEnumerator schedules,
                                             SolverConfig config,
                                             List<MasterProblem.SolutionValue> incumbent,
                                             long deadlineMillis) {
        if (incumbent == null || incumbent.isEmpty()) {
            return null;
        }
        List<RouteColumn> routes = selectedRoutes(incumbent);
        if (routes.size() < 2) {
            return null;
        }

        double old = objective(routes);
        Map<String, RouteColumn> cache = new HashMap<>();
        SearchBudget budget = new SearchBudget(Math.max(100, config.solutionImproverEvalLimit),
                deadlineMillis);
        boolean changed = true;
        int passes = 0;
        while (changed && passes++ < 4 && routes.size() > 1) {
            changed = false;
            MergeMove best = bestRouteEliminationMove(data, schedules, config, routes, cache, budget);
            if (best != null && best.delta < -1e-7) {
                routes.set(best.targetRoute, best.merged);
                routes.remove(best.sourceRoute);
                changed = true;
            }
            if (budget.exhausted()) {
                break;
            }
        }

        double obj = objective(routes);
        if (obj + 1e-7 >= old || !coversAll(data, routes)) {
            return null;
        }
        return new Result(obj, solutionValues(routes));
    }

    static Result improve(InstanceData data, DroneScheduleEnumerator schedules, SolverConfig config,
                          List<MasterProblem.SolutionValue> incumbent) {
        return improve(data, schedules, config, incumbent, Long.MAX_VALUE);
    }

    static Result improve(InstanceData data, DroneScheduleEnumerator schedules, SolverConfig config,
                          List<MasterProblem.SolutionValue> incumbent, long deadlineMillis) {
        if (incumbent == null || incumbent.isEmpty()) {
            return null;
        }
        List<RouteColumn> routes = selectedRoutes(incumbent);
        if (routes.isEmpty()) {
            return null;
        }

        Map<String, RouteColumn> cache = new HashMap<>();
        SearchBudget budget = new SearchBudget(config.solutionImproverEvalLimit, deadlineMillis);
        boolean changed = true;
        int passes = 0;
        while (changed && passes++ < 8 && !budget.exhausted()) {
            changed = false;
            for (int r = 0; r < routes.size(); r++) {
                if (!budget.tryConsume()) {
                    break;
                }
                Set<Integer> routeCustomers = customers(routes.get(r));
                RouteColumn optimized = optimize(data, schedules, config, routeCustomers, routes.get(r), cache);
                if (optimized != null && optimized.cost + 1e-7 < routes.get(r).cost) {
                    routes.set(r, optimized);
                    changed = true;
                }
            }
            Move bestMove = bestNeighborhoodMove(data, schedules, config, routes, cache, budget);
            if (bestMove != null && bestMove.delta < -1e-7) {
                routes.set(bestMove.firstRoute, bestMove.first);
                routes.set(bestMove.secondRoute, bestMove.second);
                changed = true;
            }
        }

        double obj = objective(routes);
        double old = 0.0;
        for (MasterProblem.SolutionValue sv : incumbent) {
            if (sv.value > 0.5) {
                old += sv.route.cost;
            }
        }
        if (obj + 1e-7 >= old || !coversAll(data, routes)) {
            return null;
        }
        return new Result(obj, solutionValues(routes));
    }

    private static MergeMove bestRouteEliminationMove(InstanceData data, DroneScheduleEnumerator schedules,
                                                      SolverConfig config, List<RouteColumn> routes,
                                                      Map<String, RouteColumn> cache,
                                                      SearchBudget budget) {
        MergeMove best = null;
        for (int source = 0; source < routes.size(); source++) {
            Set<Integer> sourceSet = customers(routes.get(source));
            for (int target = 0; target < routes.size(); target++) {
                if (source == target || !budget.tryConsume()) {
                    if (budget.exhausted()) {
                        return best;
                    }
                    continue;
                }
                Set<Integer> union = new HashSet<>(sourceSet);
                union.addAll(customers(routes.get(target)));
                RouteColumn merged = optimizeMergedRoute(data, schedules, config,
                        union, routes.get(source), routes.get(target), cache);
                if (merged == null) {
                    continue;
                }
                double delta = merged.cost - routes.get(source).cost - routes.get(target).cost;
                if (delta < -1e-7 && (best == null || delta < best.delta)) {
                    best = new MergeMove(source, target, merged, delta);
                }
            }
        }
        return best;
    }

    private static RouteColumn optimizeMergedRoute(InstanceData data, DroneScheduleEnumerator schedules,
                                                   SolverConfig config, Set<Integer> customers,
                                                   RouteColumn source, RouteColumn target,
                                                   Map<String, RouteColumn> cache) {
        String key = "merge:" + key(customers);
        RouteColumn cached = cache.get(key);
        if (cached != null) {
            return cached;
        }
        RouteColumn seed = mergedSeed(data, source, target);
        RouteColumn route = RouteOptimizer.bestForCustomers(data, schedules, config, customers,
                seed != null ? seed : target);
        if (route != null) {
            cache.put(key, route);
        }
        return route;
    }

    private static RouteColumn mergedSeed(InstanceData data, RouteColumn source, RouteColumn target) {
        List<Integer> stops = new ArrayList<>();
        stops.add(0);
        appendTruckCustomers(stops, source);
        appendTruckCustomers(stops, target);
        stops.add(0);

        List<DroneSchedule> routeSchedules = new ArrayList<>();
        routeSchedules.addAll(source.schedules);
        routeSchedules.addAll(target.schedules);
        int droneCount = Math.max(source.droneCount, target.droneCount);
        return InitialColumns.makeRoute(data, stops, routeSchedules, droneCount);
    }

    private static void appendTruckCustomers(List<Integer> stops, RouteColumn route) {
        for (int idx = 1; idx < route.truckStops.size() - 1; idx++) {
            int node = route.truckStops.get(idx);
            if (!stops.contains(node)) {
                stops.add(node);
            }
        }
    }

    private static List<RouteColumn> selectedRoutes(List<MasterProblem.SolutionValue> incumbent) {
        List<RouteColumn> routes = new ArrayList<>();
        for (MasterProblem.SolutionValue sv : incumbent) {
            if (sv.value > 0.5) {
                routes.add(sv.route);
            }
        }
        return routes;
    }

    private static List<MasterProblem.SolutionValue> solutionValues(List<RouteColumn> routes) {
        List<MasterProblem.SolutionValue> values = new ArrayList<>();
        for (RouteColumn route : routes) {
            values.add(new MasterProblem.SolutionValue(route, 1.0));
        }
        return values;
    }

    private static Move bestNeighborhoodMove(InstanceData data, DroneScheduleEnumerator schedules,
                                             SolverConfig config, List<RouteColumn> routes,
                                             Map<String, RouteColumn> cache, SearchBudget budget) {
        Move best = null;
        for (int a = 0; a < routes.size(); a++) {
            Set<Integer> setA = customers(routes.get(a));
            if (setA.size() <= 1) {
                continue;
            }
            for (int b = 0; b < routes.size(); b++) {
                if (a == b) {
                    continue;
                }
                Set<Integer> setB = customers(routes.get(b));
                for (int customer : setA) {
                    Set<Integer> newA = new HashSet<>(setA);
                    Set<Integer> newB = new HashSet<>(setB);
                    newA.remove(customer);
                    newB.add(customer);
                    best = consider(data, schedules, config, routes, cache, budget, best, a, b, newA, newB);
                    if (budget.exhausted()) {
                        return best;
                    }
                }
            }
        }
        for (int a = 0; a < routes.size(); a++) {
            Set<Integer> setA = customers(routes.get(a));
            if (setA.size() <= 2) {
                continue;
            }
            List<Integer> listA = new ArrayList<>(setA);
            for (int b = 0; b < routes.size(); b++) {
                if (a == b) {
                    continue;
                }
                Set<Integer> setB = customers(routes.get(b));
                for (int i = 0; i < listA.size(); i++) {
                    for (int j = i + 1; j < listA.size(); j++) {
                        Set<Integer> newA = new HashSet<>(setA);
                        Set<Integer> newB = new HashSet<>(setB);
                        newA.remove(listA.get(i));
                        newA.remove(listA.get(j));
                        newB.add(listA.get(i));
                        newB.add(listA.get(j));
                        best = consider(data, schedules, config, routes, cache, budget, best, a, b, newA, newB);
                        if (budget.exhausted()) {
                            return best;
                        }
                    }
                }
            }
        }
        for (int a = 0; a < routes.size(); a++) {
            Set<Integer> setA = customers(routes.get(a));
            for (int b = a + 1; b < routes.size(); b++) {
                Set<Integer> setB = customers(routes.get(b));
                for (int ca : setA) {
                    for (int cb : setB) {
                        Set<Integer> newA = new HashSet<>(setA);
                        Set<Integer> newB = new HashSet<>(setB);
                        newA.remove(ca);
                        newB.remove(cb);
                        newA.add(cb);
                        newB.add(ca);
                        best = consider(data, schedules, config, routes, cache, budget, best, a, b, newA, newB);
                        if (budget.exhausted()) {
                            return best;
                        }
                    }
                }
            }
        }
        for (int a = 0; a < routes.size(); a++) {
            Set<Integer> setA = customers(routes.get(a));
            if (setA.size() <= 2) {
                continue;
            }
            List<Integer> listA = new ArrayList<>(setA);
            for (int b = 0; b < routes.size(); b++) {
                if (a == b) {
                    continue;
                }
                Set<Integer> setB = customers(routes.get(b));
                for (int i = 0; i < listA.size(); i++) {
                    for (int j = i + 1; j < listA.size(); j++) {
                        for (int cb : setB) {
                            Set<Integer> newA = new HashSet<>(setA);
                            Set<Integer> newB = new HashSet<>(setB);
                            newA.remove(listA.get(i));
                            newA.remove(listA.get(j));
                            newB.remove(cb);
                            newA.add(cb);
                            newB.add(listA.get(i));
                            newB.add(listA.get(j));
                            best = consider(data, schedules, config, routes, cache, budget, best, a, b, newA, newB);
                            if (budget.exhausted()) {
                                return best;
                            }
                        }
                    }
                }
            }
        }
        if (!config.useDeepSolutionImprover) {
            return best;
        }
        for (int a = 0; a < routes.size(); a++) {
            Set<Integer> setA = customers(routes.get(a));
            if (setA.size() <= 3) {
                continue;
            }
            List<Integer> listA = new ArrayList<>(setA);
            for (int b = 0; b < routes.size(); b++) {
                if (a == b) {
                    continue;
                }
                Set<Integer> setB = customers(routes.get(b));
                for (int ia = 0; ia < listA.size(); ia++) {
                    for (int ja = ia + 1; ja < listA.size(); ja++) {
                        for (int ka = ja + 1; ka < listA.size(); ka++) {
                            Set<Integer> newA = new HashSet<>(setA);
                            Set<Integer> newB = new HashSet<>(setB);
                            newA.remove(listA.get(ia));
                            newA.remove(listA.get(ja));
                            newA.remove(listA.get(ka));
                            newB.add(listA.get(ia));
                            newB.add(listA.get(ja));
                            newB.add(listA.get(ka));
                            best = consider(data, schedules, config, routes, cache, budget, best, a, b, newA, newB);
                            if (budget.exhausted()) {
                                return best;
                            }
                        }
                    }
                }
            }
        }
        for (int a = 0; a < routes.size(); a++) {
            Set<Integer> setA = customers(routes.get(a));
            if (setA.size() <= 2) {
                continue;
            }
            List<Integer> listA = new ArrayList<>(setA);
            for (int b = a + 1; b < routes.size(); b++) {
                Set<Integer> setB = customers(routes.get(b));
                if (setB.size() <= 2) {
                    continue;
                }
                List<Integer> listB = new ArrayList<>(setB);
                for (int ia = 0; ia < listA.size(); ia++) {
                    for (int ja = ia + 1; ja < listA.size(); ja++) {
                        for (int ib = 0; ib < listB.size(); ib++) {
                            for (int jb = ib + 1; jb < listB.size(); jb++) {
                                Set<Integer> newA = new HashSet<>(setA);
                                Set<Integer> newB = new HashSet<>(setB);
                                newA.remove(listA.get(ia));
                                newA.remove(listA.get(ja));
                                newB.remove(listB.get(ib));
                                newB.remove(listB.get(jb));
                                newA.add(listB.get(ib));
                                newA.add(listB.get(jb));
                                newB.add(listA.get(ia));
                                newB.add(listA.get(ja));
                                best = consider(data, schedules, config, routes, cache, budget, best, a, b, newA, newB);
                                if (budget.exhausted()) {
                                    return best;
                                }
                            }
                        }
                    }
                }
            }
        }
        return best;
    }

    private static Move consider(InstanceData data, DroneScheduleEnumerator schedules,
                                 SolverConfig config, List<RouteColumn> routes,
                                 Map<String, RouteColumn> cache, SearchBudget budget, Move best,
                                 int a, int b, Set<Integer> newA, Set<Integer> newB) {
        if (!budget.tryConsume()) {
            return best;
        }
        RouteColumn routeA = optimize(data, schedules, config, newA, routes.get(a), cache);
        if (routeA == null) {
            return best;
        }
        RouteColumn routeB = optimize(data, schedules, config, newB, routes.get(b), cache);
        if (routeB == null) {
            return best;
        }
        double delta = routeA.cost + routeB.cost - routes.get(a).cost - routes.get(b).cost;
        if (delta < -1e-7 && (best == null || delta < best.delta)) {
            return new Move(a, b, routeA, routeB, delta);
        }
        return best;
    }

    private static RouteColumn optimize(InstanceData data, DroneScheduleEnumerator schedules,
                                        SolverConfig config, Set<Integer> customers,
                                        RouteColumn seed, Map<String, RouteColumn> cache) {
        String key = key(customers);
        RouteColumn cached = cache.get(key);
        if (cached != null) {
            return cached;
        }
        RouteColumn route = RouteOptimizer.bestForCustomers(data, schedules, config, customers, seed);
        if (route != null) {
            cache.put(key, route);
        }
        return route;
    }

    private static Set<Integer> customers(RouteColumn route) {
        Set<Integer> out = new HashSet<>();
        for (int i = route.covered.nextSetBit(1); i >= 0; i = route.covered.nextSetBit(i + 1)) {
            out.add(i);
        }
        return out;
    }

    private static boolean coversAll(InstanceData data, List<RouteColumn> routes) {
        BitSet covered = new BitSet(data.n + 1);
        for (RouteColumn route : routes) {
            BitSet overlap = (BitSet) covered.clone();
            overlap.and(route.covered);
            if (!overlap.isEmpty()) {
                return false;
            }
            covered.or(route.covered);
        }
        for (int i = 1; i <= data.n; i++) {
            if (!covered.get(i)) {
                return false;
            }
        }
        return true;
    }

    private static double objective(List<RouteColumn> routes) {
        double total = 0.0;
        for (RouteColumn route : routes) {
            total += route.cost;
        }
        return total;
    }

    private static String key(Set<Integer> customers) {
        List<Integer> sorted = new ArrayList<>(customers);
        sorted.sort(Integer::compareTo);
        return sorted.toString();
    }

    static final class Result {
        final double objective;
        final List<MasterProblem.SolutionValue> solution;

        Result(double objective, List<MasterProblem.SolutionValue> solution) {
            this.objective = objective;
            this.solution = solution;
        }
    }

    private static final class Move {
        final int firstRoute;
        final int secondRoute;
        final RouteColumn first;
        final RouteColumn second;
        final double delta;

        Move(int firstRoute, int secondRoute, RouteColumn first, RouteColumn second, double delta) {
            this.firstRoute = firstRoute;
            this.secondRoute = secondRoute;
            this.first = first;
            this.second = second;
            this.delta = delta;
        }
    }

    private static final class MergeMove {
        final int sourceRoute;
        final int targetRoute;
        final RouteColumn merged;
        final double delta;

        MergeMove(int sourceRoute, int targetRoute, RouteColumn merged, double delta) {
            this.sourceRoute = sourceRoute;
            this.targetRoute = targetRoute;
            this.merged = merged;
            this.delta = delta;
        }
    }

    private static final class SearchBudget {
        private final int limit;
        private final long deadlineMillis;
        private int used;

        SearchBudget(int limit) {
            this(limit, Long.MAX_VALUE);
        }

        SearchBudget(int limit, long deadlineMillis) {
            this.limit = Math.max(0, limit);
            this.deadlineMillis = deadlineMillis;
        }

        boolean tryConsume() {
            if (exhausted()) {
                return false;
            }
            used++;
            return true;
        }

        boolean exhausted() {
            return used >= limit || System.currentTimeMillis() >= deadlineMillis;
        }
    }
}
