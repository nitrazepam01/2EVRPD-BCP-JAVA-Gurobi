package evrpd;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashSet;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Random;
import java.util.Set;

final class RouteOptimizer {
    private RouteOptimizer() {
    }

    static RouteColumn bestForCustomers(InstanceData data, DroneScheduleEnumerator schedules,
                                        SolverConfig config, Set<Integer> customers,
                                        RouteColumn seed) {
        if (customers == null || customers.isEmpty()) {
            return null;
        }
        int maxD = config.effectiveMaxDrones(data);
        RouteColumn best = null;
        List<List<Integer>> orders = candidateOrders(data, customers, seed);
        for (int d = 0; d <= maxD; d++) {
            best = better(data, best, ExactRouteSearch.solve(data, schedules, customers, d));
        }
        if (seed != null && sameCustomers(seed, customers)) {
            best = better(data, best, seed);
            best = better(data, best, improveWithDrones(data, schedules, seed, seed.droneCount));
        }
        for (List<Integer> order : orders) {
            for (int d = 0; d <= maxD; d++) {
                RouteColumn base = InitialColumns.makeTruckOnlyRoute(data, order, d);
                if (base == null) {
                    continue;
                }
                base = RouteRefiner.refine(data, base);
                best = better(data, best, base);
                if (d > 0) {
                    best = better(data, best, improveWithDrones(data, schedules, base, d));
                }
            }
        }
        return best != null && sameCustomers(best, customers) ? best : null;
    }

    static RouteColumn improveWithDrones(InstanceData data, DroneScheduleEnumerator schedules,
                                         RouteColumn base, int d) {
        if (base == null || d <= 0) {
            return base;
        }
        RouteColumn best = InitialColumns.makeRoute(data, base.truckStops, base.schedules, d);
        if (best == null) {
            return null;
        }
        best = RouteRefiner.refine(data, best);
        boolean improved = true;
        while (improved) {
            improved = false;
            RouteColumn bestCandidate = best;
            List<Integer> truckOrder = truckStops(best);
            Set<Integer> truckSet = truckSet(best);
            Set<Integer> alreadyDrone = droneSet(best);
            for (int launch : truckOrder) {
                int checked = 0;
                for (DroneSchedule s : schedules.schedules(launch, d)) {
                    if (checked++ > 1000) {
                        break;
                    }
                    if (s.isEmpty() || !canApplySchedule(s, truckSet, alreadyDrone)) {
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
                    candidate = RouteRefiner.refine(data, candidate);
                    if (candidate != null && candidate.cost + 1e-7 < bestCandidate.cost) {
                        bestCandidate = candidate;
                    }
                }
            }
            if (bestCandidate != best && bestCandidate.cost + 1e-7 < best.cost) {
                best = bestCandidate;
                improved = true;
            }
        }
        return best;
    }

    private static List<List<Integer>> candidateOrders(InstanceData data, Set<Integer> customers,
                                                       RouteColumn seed) {
        List<List<Integer>> orders = new ArrayList<>();
        Set<String> seen = new HashSet<>();
        if (seed != null) {
            addOrder(orders, seen, seedExpandedOrder(seed, customers));
            addOrder(orders, seen, truckOrder(seed, customers));
        }

        List<Integer> byDeadline = new ArrayList<>(customers);
        byDeadline.sort(Comparator.comparingDouble(i -> data.deadline[i]));
        addOrder(orders, seen, byDeadline);

        List<Integer> byDepot = new ArrayList<>(customers);
        byDepot.sort(Comparator.comparingDouble(i -> data.truckTime[0][i]));
        addOrder(orders, seen, byDepot);

        List<Integer> farDepot = new ArrayList<>(customers);
        farDepot.sort(Comparator.comparingDouble((Integer i) -> data.truckTime[0][i]).reversed());
        addOrder(orders, seen, farDepot);

        for (int start : customers) {
            addOrder(orders, seen, nearestOrder(data, customers, start));
        }

        Random rnd = new Random(20250505L + customers.hashCode());
        List<Integer> base = new ArrayList<>(customers);
        for (int k = 0; k < Math.min(30, Math.max(8, customers.size() * 3)); k++) {
            List<Integer> shuffled = new ArrayList<>(base);
            java.util.Collections.shuffle(shuffled, rnd);
            if ((k & 1) == 0) {
                shuffled.sort(Comparator.comparingDouble(i -> data.deadline[i] + rnd.nextDouble()));
            }
            addOrder(orders, seen, shuffled);
        }
        return orders;
    }

    private static List<Integer> seedExpandedOrder(RouteColumn seed, Set<Integer> customers) {
        LinkedHashSet<Integer> order = new LinkedHashSet<>();
        for (int node : seed.truckStops) {
            if (node > 0 && customers.contains(node)) {
                order.add(node);
            }
            for (DroneSchedule s : seed.schedules) {
                if (s.launch == node) {
                    for (int c : s.customers) {
                        if (customers.contains(c)) {
                            order.add(c);
                        }
                    }
                }
            }
        }
        for (int c : customers) {
            order.add(c);
        }
        return new ArrayList<>(order);
    }

    private static List<Integer> truckOrder(RouteColumn seed, Set<Integer> customers) {
        LinkedHashSet<Integer> order = new LinkedHashSet<>();
        for (int node : seed.truckStops) {
            if (node > 0 && customers.contains(node)) {
                order.add(node);
            }
        }
        for (int c : customers) {
            order.add(c);
        }
        return new ArrayList<>(order);
    }

    private static List<Integer> nearestOrder(InstanceData data, Set<Integer> customers, int start) {
        List<Integer> order = new ArrayList<>();
        Set<Integer> unused = new HashSet<>(customers);
        int current = start;
        while (!unused.isEmpty()) {
            order.add(current);
            unused.remove(current);
            int best = -1;
            double bestCost = Double.POSITIVE_INFINITY;
            for (int c : unused) {
                if (data.truckTime[current][c] < bestCost) {
                    bestCost = data.truckTime[current][c];
                    best = c;
                }
            }
            current = best;
        }
        return order;
    }

    private static void addOrder(List<List<Integer>> orders, Set<String> seen, List<Integer> order) {
        if (order == null || order.isEmpty()) {
            return;
        }
        String key = order.toString();
        if (seen.add(key)) {
            orders.add(order);
        }
    }

    private static RouteColumn better(InstanceData data, RouteColumn best, RouteColumn candidate) {
        candidate = RouteRefiner.refine(data, candidate);
        if (candidate == null) {
            return best;
        }
        return best == null || candidate.cost + 1e-7 < best.cost ? candidate : best;
    }

    private static boolean canApplySchedule(DroneSchedule s, Set<Integer> truckSet, Set<Integer> alreadyDrone) {
        for (int c : s.customers) {
            if (c == s.launch || !truckSet.contains(c) || alreadyDrone.contains(c)) {
                return false;
            }
        }
        return true;
    }

    private static Set<Integer> truckSet(RouteColumn route) {
        Set<Integer> set = new HashSet<>();
        for (int i = 1; i < route.truckStops.size() - 1; i++) {
            set.add(route.truckStops.get(i));
        }
        return set;
    }

    private static List<Integer> truckStops(RouteColumn route) {
        List<Integer> out = new ArrayList<>();
        for (int i = 1; i < route.truckStops.size() - 1; i++) {
            out.add(route.truckStops.get(i));
        }
        return out;
    }

    private static Set<Integer> droneSet(RouteColumn route) {
        Set<Integer> set = new HashSet<>();
        for (DroneSchedule s : route.schedules) {
            for (int c : s.customers) {
                set.add(c);
            }
        }
        return set;
    }

    private static boolean sameCustomers(RouteColumn route, Set<Integer> customers) {
        if (route == null || route.covered.cardinality() != customers.size()) {
            return false;
        }
        for (int c : customers) {
            if (!route.covered.get(c)) {
                return false;
            }
        }
        return true;
    }
}
