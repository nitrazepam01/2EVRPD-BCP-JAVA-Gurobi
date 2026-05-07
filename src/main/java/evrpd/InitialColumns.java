package evrpd;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

final class InitialColumns {
    static List<RouteColumn> build(InstanceData data, DroneScheduleEnumerator schedules, SolverConfig config) {
        List<RouteColumn> out = new ArrayList<>();
        Set<String> seen = new HashSet<>();

        for (int i = 1; i <= data.n; i++) {
            RouteColumn r = makeTruckOnlyRoute(data, List.of(i), 0);
            add(data, out, seen, r);
        }

        List<RouteColumn> greedy = greedyRoutes(data, schedules, config);
        for (RouteColumn r : greedy) {
            add(data, out, seen, r);
        }

        int maxD = config.effectiveMaxDrones(data);
        for (int i = 1; i <= data.n; i++) {
            for (int d = 1; d <= maxD; d++) {
                int count = 0;
                for (DroneSchedule s : schedules.schedules(i, d)) {
                    if (count++ >= 12) {
                        break;
                    }
                    RouteColumn r = makeRoute(data, List.of(0, i, 0), List.of(s), d);
                    if (r != null) {
                        add(data, out, seen, r);
                    }
                }
            }
        }
        int heuristicLimit = data.n < 20
                ? Math.max(0, config.heuristicPoolColumns - out.size())
                : Math.max(0, config.heuristicPoolColumns);
        int heuristicAdded = 0;
        for (RouteColumn route : HeuristicColumnPool.generate(data, schedules, config,
                heuristicLimit)) {
            add(data, out, seen, route);
            heuristicAdded++;
            if (heuristicAdded >= heuristicLimit
                    || out.size() >= config.maxInitialRoutes) {
                break;
            }
        }
        if (out.size() > config.maxInitialRoutes) {
            return new ArrayList<>(out.subList(0, config.maxInitialRoutes));
        }
        return out;
    }

    static List<RouteColumn> merge(List<RouteColumn> primary, List<RouteColumn> extra, int maxRoutes) {
        List<RouteColumn> out = new ArrayList<>();
        Set<String> seen = new HashSet<>();
        int limit = maxRoutes <= 0 ? Integer.MAX_VALUE : maxRoutes;
        for (RouteColumn route : primary) {
            if (route != null && seen.add(route.signature)) {
                out.add(route);
                if (out.size() >= limit) {
                    return out;
                }
            }
        }
        for (RouteColumn route : extra) {
            if (route != null && seen.add(route.signature)) {
                out.add(route);
                if (out.size() >= limit) {
                    return out;
                }
            }
        }
        return out;
    }

    static RouteColumn makeTruckOnlyRoute(InstanceData data, List<Integer> customers, int d) {
        List<Integer> stops = new ArrayList<>();
        stops.add(0);
        stops.addAll(customers);
        stops.add(0);
        return makeRoute(data, stops, List.of(), d);
    }

    static RouteColumn makeRoute(InstanceData data, List<Integer> stops, List<DroneSchedule> scheduleList, int d) {
        BitSet covered = new BitSet(data.n + 1);
        Set<Integer> truckStops = new HashSet<>();
        for (int idx = 1; idx < stops.size() - 1; idx++) {
            int stop = stops.get(idx);
            if (stop < 1 || stop > data.n) {
                return null;
            }
            truckStops.add(stop);
        }
        Set<Integer> launchesWithSchedule = new HashSet<>();
        for (DroneSchedule s : scheduleList) {
            if (!s.isEmpty()) {
                if (s.droneCount > d || !truckStops.contains(s.launch)
                        || !launchesWithSchedule.add(s.launch)) {
                    return null;
                }
            }
        }
        double load = d * data.droneEquipmentWeight;
        double time = 0.0;
        double arrival = 0.0;
        for (int idx = 1; idx < stops.size(); idx++) {
            int prev = stops.get(idx - 1);
            int cur = stops.get(idx);
            time += data.truckTime[prev][cur];
            arrival = time;
            if (cur == 0) {
                if (arrival > data.deadline[0] + 1e-7) {
                    return null;
                }
                continue;
            }
            if (arrival > data.deadline[cur] + 1e-7 || covered.get(cur)) {
                return null;
            }
            covered.set(cur);
            load += data.demand[cur];
            double dwell = data.truckService[cur];
            for (DroneSchedule s : scheduleList) {
                if (s.launch != cur || s.isEmpty()) {
                    continue;
                }
                if (arrival > s.latestStart + 1e-7) {
                    return null;
                }
                dwell = Math.max(dwell, s.makespan);
                for (int c : s.customers) {
                    if (covered.get(c)) {
                        return null;
                    }
                    covered.set(c);
                    load += data.demand[c];
                }
            }
            if (load > data.truckCapacity + 1e-7) {
                return null;
            }
            time += dwell;
        }
        if (covered.cardinality() == 0 || load > data.truckCapacity + 1e-7) {
            return null;
        }
        return new RouteColumn(stops, scheduleList, d, time, load, covered);
    }

    private static List<RouteColumn> greedyRoutes(InstanceData data, DroneScheduleEnumerator schedules, SolverConfig config) {
        List<List<Integer>> routes = new ArrayList<>();
        for (int k = 0; k < data.vehicleLimit; k++) {
            List<Integer> route = new ArrayList<>();
            route.add(0);
            route.add(0);
            routes.add(route);
        }
        List<Integer> remaining = new ArrayList<>();
        for (int i = 1; i <= data.n; i++) {
            remaining.add(i);
        }

        while (!remaining.isEmpty()) {
            int bestCustomer = -1;
            int bestRoute = -1;
            int bestPos = -1;
            double bestDelta = Double.POSITIVE_INFINITY;
            for (int c : remaining) {
                for (int r = 0; r < routes.size(); r++) {
                    List<Integer> base = routes.get(r);
                    for (int p = 1; p < base.size(); p++) {
                        List<Integer> trial = new ArrayList<>(base);
                        trial.add(p, c);
                        RouteColumn col = makeTruckOnlyRoute(data, withoutDepots(trial), 0);
                        if (col == null) {
                            continue;
                        }
                        RouteColumn old = makeTruckOnlyRoute(data, withoutDepots(base), 0);
                        double delta = col.cost - (old == null ? 0.0 : old.cost);
                        if (delta < bestDelta) {
                            bestDelta = delta;
                            bestCustomer = c;
                            bestRoute = r;
                            bestPos = p;
                        }
                    }
                }
            }
            if (bestCustomer < 0) {
                int c = remaining.get(0);
                List<Integer> singleton = new ArrayList<>();
                singleton.add(0);
                singleton.add(c);
                singleton.add(0);
                routes.add(singleton);
                remaining.remove(Integer.valueOf(c));
            } else {
                routes.get(bestRoute).add(bestPos, bestCustomer);
                remaining.remove(Integer.valueOf(bestCustomer));
            }
        }

        List<RouteColumn> out = new ArrayList<>();
        int maxD = config.effectiveMaxDrones(data);
        for (List<Integer> route : routes) {
            if (route.size() <= 2) {
                continue;
            }
            RouteColumn base = makeTruckOnlyRoute(data, withoutDepots(route), 0);
            if (base != null) {
                out.add(base);
            }
            if (maxD > 0) {
                RouteColumn withDrones = improveWithSimpleDrones(data, schedules, route, maxD);
                if (withDrones != null) {
                    out.add(withDrones);
                }
            }
        }
        return out;
    }

    private static RouteColumn improveWithSimpleDrones(InstanceData data, DroneScheduleEnumerator schedules,
                                                       List<Integer> route, int d) {
        Set<Integer> truckSet = new HashSet<>(withoutDepots(route));
        List<DroneSchedule> chosen = new ArrayList<>();
        List<Integer> stops = new ArrayList<>(route);
        for (int launch : withoutDepots(route)) {
            if (!truckSet.contains(launch)) {
                continue;
            }
            List<DroneSchedule> options = new ArrayList<>(schedules.schedules(launch, d));
            options.sort(Comparator.comparingInt((DroneSchedule s) -> -s.customers.length)
                    .thenComparingDouble(s -> s.makespan));
            for (DroneSchedule s : options) {
                boolean ok = true;
                for (int c : s.customers) {
                    if (!truckSet.contains(c)) {
                        ok = false;
                        break;
                    }
                }
                if (!ok || s.customers.length == 0) {
                    continue;
                }
                for (int c : s.customers) {
                    if (c != launch) {
                        truckSet.remove(c);
                    }
                }
                chosen.add(s);
                break;
            }
        }
        if (chosen.isEmpty()) {
            return null;
        }
        stops.clear();
        stops.add(0);
        for (int i = 1; i < route.size() - 1; i++) {
            int c = route.get(i);
            if (truckSet.contains(c)) {
                stops.add(c);
            }
        }
        stops.add(0);
        return makeRoute(data, stops, chosen, d);
    }

    private static List<Integer> withoutDepots(List<Integer> route) {
        List<Integer> out = new ArrayList<>();
        for (int x : route) {
            if (x != 0) {
                out.add(x);
            }
        }
        return out;
    }

    private static void add(InstanceData data, List<RouteColumn> out, Set<String> seen, RouteColumn r) {
        r = RouteRefiner.refine(data, r);
        if (r != null && seen.add(r.signature)) {
            out.add(r);
        }
    }
}
