package evrpd;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.BitSet;
import java.util.Comparator;
import java.util.List;
import java.util.PriorityQueue;
import java.util.Set;

final class ExactRouteSearch {
    private static final int MAX_CUSTOMERS = 12;
    private static final int MAX_PROCESSED = 4_000_000;

    private ExactRouteSearch() {
    }

    static RouteColumn solve(InstanceData data, DroneScheduleEnumerator schedules,
                             Set<Integer> customerSet, int droneCount) {
        int m = customerSet.size();
        if (m == 0 || m > MAX_CUSTOMERS) {
            return null;
        }
        if (droneCount < 0 || droneCount > data.maxDronesPerTruck) {
            return null;
        }
        List<Integer> customers = new ArrayList<>(customerSet);
        customers.sort(Integer::compareTo);
        int[] bitIndex = new int[data.n + 1];
        Arrays.fill(bitIndex, -1);
        for (int i = 0; i < customers.size(); i++) {
            bitIndex[customers.get(i)] = i;
        }

        int fullMask = (1 << m) - 1;
        @SuppressWarnings("unchecked")
        List<Label>[][] buckets = new List[data.n + 1][1 << m];
        PriorityQueue<Label> queue = new PriorityQueue<>(Comparator.comparingDouble(l -> l.time));
        Label root = Label.root(droneCount * data.droneEquipmentWeight);
        addLabel(buckets, queue, root);

        RouteColumn best = null;
        int processed = 0;
        while (!queue.isEmpty() && processed++ < MAX_PROCESSED) {
            Label label = queue.poll();
            if (best != null && label.time >= best.cost - 1e-7) {
                continue;
            }
            if (label.mask == fullMask && label.current != 0) {
                RouteColumn candidate = complete(data, label, droneCount);
                if (candidate != null && (best == null || candidate.cost + 1e-7 < best.cost)) {
                    best = candidate;
                }
                continue;
            }
            for (int next : customers) {
                int bit = 1 << bitIndex[next];
                if ((label.mask & bit) != 0) {
                    continue;
                }
                double arrival = label.time + data.truckTime[label.current][next];
                if (arrival > data.deadline[next] + 1e-7) {
                    continue;
                }
                extend(data, buckets, queue, label, next, bit, DroneSchedule.EMPTY, droneCount, fullMask, best);
                if (droneCount > 0) {
                    for (DroneSchedule schedule : schedules.schedules(next, droneCount)) {
                        if (schedule.isEmpty() || arrival > schedule.latestStart + 1e-7) {
                            continue;
                        }
                        int scheduleMask = scheduleMask(schedule, bitIndex, label.mask, next);
                        if (scheduleMask < 0) {
                            continue;
                        }
                        extend(data, buckets, queue, label, next, bit | scheduleMask,
                                schedule, droneCount, fullMask, best);
                    }
                }
            }
        }
        return best;
    }

    private static int scheduleMask(DroneSchedule schedule, int[] bitIndex, int currentMask, int launch) {
        int mask = 0;
        for (int c : schedule.customers) {
            if (c == launch || c >= bitIndex.length || bitIndex[c] < 0) {
                return -1;
            }
            int bit = 1 << bitIndex[c];
            if ((currentMask & bit) != 0 || (mask & bit) != 0) {
                return -1;
            }
            mask |= bit;
        }
        return mask;
    }

    private static void extend(InstanceData data, List<Label>[][] buckets, PriorityQueue<Label> queue,
                               Label label, int next, int addedMask, DroneSchedule schedule, int droneCount,
                               int fullMask, RouteColumn best) {
        double arrival = label.time + data.truckTime[label.current][next];
        double load = label.load + data.demand[next] + schedule.demand;
        if (load > data.truckCapacity + 1e-7 || arrival > data.deadline[next] + 1e-7
                || arrival > schedule.latestStart + 1e-7) {
            return;
        }
        double dwell = Math.max(data.truckService[next], schedule.makespan);
        double time = arrival + dwell;
        if (time + data.truckTime[next][0] > data.deadline[0] + 1e-7) {
            return;
        }
        if (best != null && time >= best.cost - 1e-7 && (label.mask | addedMask) != fullMask) {
            return;
        }
        List<Integer> stops = new ArrayList<>(label.stops);
        stops.add(next);
        List<DroneSchedule> routeSchedules = new ArrayList<>(label.schedules);
        if (!schedule.isEmpty()) {
            routeSchedules.add(schedule);
        }
        Label nextLabel = new Label(next, label.mask | addedMask, time, load, stops, routeSchedules);
        addLabel(buckets, queue, nextLabel);
    }

    private static void addLabel(List<Label>[][] buckets, PriorityQueue<Label> queue, Label label) {
        List<Label> bucket = buckets[label.current][label.mask];
        if (bucket == null) {
            bucket = new ArrayList<>();
            buckets[label.current][label.mask] = bucket;
        }
        for (Label old : bucket) {
            if (old.time <= label.time + 1e-9 && old.load <= label.load + 1e-9) {
                return;
            }
        }
        bucket.removeIf(old -> label.time <= old.time + 1e-9 && label.load <= old.load + 1e-9);
        bucket.add(label);
        queue.add(label);
    }

    private static RouteColumn complete(InstanceData data, Label label, int droneCount) {
        List<Integer> stops = new ArrayList<>(label.stops);
        stops.add(0);
        RouteColumn route = InitialColumns.makeRoute(data, stops, label.schedules, droneCount);
        route = RouteRefiner.refine(data, route);
        if (route == null) {
            return null;
        }
        BitSet covered = route.covered;
        if (covered.cardinality() != Integer.bitCount(label.mask)) {
            return null;
        }
        return route;
    }

    private static final class Label {
        final int current;
        final int mask;
        final double time;
        final double load;
        final List<Integer> stops;
        final List<DroneSchedule> schedules;

        Label(int current, int mask, double time, double load,
              List<Integer> stops, List<DroneSchedule> schedules) {
            this.current = current;
            this.mask = mask;
            this.time = time;
            this.load = load;
            this.stops = stops;
            this.schedules = schedules;
        }

        static Label root(double initialLoad) {
            List<Integer> stops = new ArrayList<>();
            stops.add(0);
            return new Label(0, 0, 0.0, initialLoad, stops, new ArrayList<>());
        }
    }
}
