package evrpd;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

final class DroneSchedule {
    static final DroneSchedule EMPTY = new DroneSchedule(0, 0, 0, new int[0], 0.0,
            0.0, Double.POSITIVE_INFINITY, Collections.emptyList());

    final int launch;
    final int droneCount;
    final int localMask;
    final int[] customers;
    final long customerMask;
    final double demand;
    final double makespan;
    final double latestStart;
    final List<List<Integer>> dronePaths;

    DroneSchedule(
            int launch,
            int droneCount,
            int localMask,
            int[] customers,
            double demand,
            double makespan,
            double latestStart,
            List<List<Integer>> dronePaths) {
        this.launch = launch;
        this.droneCount = droneCount;
        this.localMask = localMask;
        this.customers = customers;
        long mask = 0L;
        for (int c : customers) {
            if (c >= 1 && c <= 63) {
                mask |= 1L << (c - 1);
            }
        }
        this.customerMask = mask;
        this.demand = demand;
        this.makespan = makespan;
        this.latestStart = latestStart;
        List<List<Integer>> copy = new ArrayList<>();
        for (List<Integer> path : dronePaths) {
            copy.add(Collections.unmodifiableList(new ArrayList<>(path)));
        }
        this.dronePaths = Collections.unmodifiableList(copy);
    }

    boolean isEmpty() {
        return customers.length == 0;
    }

    static DroneSchedule combine(int launch, int d, int mask, DroneSchedule a, DroneSchedule b) {
        int[] customers = new int[a.customers.length + b.customers.length];
        System.arraycopy(a.customers, 0, customers, 0, a.customers.length);
        System.arraycopy(b.customers, 0, customers, a.customers.length, b.customers.length);
        double demand = a.demand + b.demand;
        double makespan = Math.max(a.makespan, b.makespan);
        double latest = Math.min(a.latestStart, b.latestStart);
        List<List<Integer>> paths = new ArrayList<>();
        paths.addAll(a.dronePaths);
        paths.addAll(b.dronePaths);
        return new DroneSchedule(launch, d, mask, customers, demand, makespan, latest, paths);
    }
}
