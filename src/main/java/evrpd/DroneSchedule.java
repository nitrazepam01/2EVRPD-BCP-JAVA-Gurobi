package evrpd;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

final class DroneSchedule {
    static final DroneSchedule EMPTY = new DroneSchedule(0, 0, 0, new int[0], 0.0,
            0.0, Double.POSITIVE_INFINITY, Collections.emptyList(), new double[0], new double[0]);

    final int launch;
    final int droneCount;
    final int localMask;
    final int[] customers;
    final long customerMask;
    final double demand;
    final double makespan;
    final double latestStart;
    final List<List<Integer>> dronePaths;
    final double[] pathDurations;
    final double[] pathLatestStarts;
    final double[] pathDurationsSorted;
    final double[] pathLatestStartsSorted;

    DroneSchedule(
            int launch,
            int droneCount,
            int localMask,
            int[] customers,
            double demand,
            double makespan,
            double latestStart,
            List<List<Integer>> dronePaths,
            double[] pathDurations,
            double[] pathLatestStarts) {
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
        this.pathDurations = java.util.Arrays.copyOf(pathDurations, pathDurations.length);
        this.pathLatestStarts = java.util.Arrays.copyOf(pathLatestStarts, pathLatestStarts.length);
        this.pathDurationsSorted = sortedCopy(this.pathDurations);
        this.pathLatestStartsSorted = sortedCopy(this.pathLatestStarts);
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
        double[] pathDurations = new double[a.pathDurations.length + b.pathDurations.length];
        System.arraycopy(a.pathDurations, 0, pathDurations, 0, a.pathDurations.length);
        System.arraycopy(b.pathDurations, 0, pathDurations, a.pathDurations.length, b.pathDurations.length);
        double[] pathLatestStarts = new double[a.pathLatestStarts.length + b.pathLatestStarts.length];
        System.arraycopy(a.pathLatestStarts, 0, pathLatestStarts, 0, a.pathLatestStarts.length);
        System.arraycopy(b.pathLatestStarts, 0, pathLatestStarts, a.pathLatestStarts.length, b.pathLatestStarts.length);
        return new DroneSchedule(launch, d, mask, customers, demand, makespan, latest, paths,
                pathDurations, pathLatestStarts);
    }

    private static double[] sortedCopy(double[] values) {
        double[] out = java.util.Arrays.copyOf(values, values.length);
        if (out.length <= 8) {
            for (int i = 1; i < out.length; i++) {
                double value = out[i];
                int j = i - 1;
                while (j >= 0 && out[j] > value) {
                    out[j + 1] = out[j];
                    j--;
                }
                out[j + 1] = value;
            }
        } else {
            java.util.Arrays.sort(out);
        }
        return out;
    }
}
