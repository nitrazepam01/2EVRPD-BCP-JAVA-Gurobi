package evrpd;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.Collections;
import java.util.List;

final class RouteColumn {
    final List<Integer> truckStops;
    final List<DroneSchedule> schedules;
    final int droneCount;
    final double cost;
    final double load;
    final BitSet covered;
    final String signature;

    RouteColumn(List<Integer> truckStops, List<DroneSchedule> schedules, int droneCount,
                double cost, double load, BitSet covered) {
        this.truckStops = Collections.unmodifiableList(new ArrayList<>(truckStops));
        this.schedules = Collections.unmodifiableList(new ArrayList<>(schedules));
        this.droneCount = droneCount;
        this.cost = cost;
        this.load = load;
        this.covered = (BitSet) covered.clone();
        this.signature = buildSignature();
    }

    boolean covers(int customer) {
        return covered.get(customer);
    }

    int truckArcCoeff(int a, int b) {
        int count = 0;
        for (int i = 0; i < truckStops.size() - 1; i++) {
            int u = truckStops.get(i);
            int v = truckStops.get(i + 1);
            if ((u == a && v == b) || (u == b && v == a)) {
                count++;
            }
        }
        return count;
    }

    int directedTruckArcCoeff(int a, int b) {
        int count = 0;
        for (int i = 0; i < truckStops.size() - 1; i++) {
            if (truckStops.get(i) == a && truckStops.get(i + 1) == b) {
                count++;
            }
        }
        return count;
    }

    int droneDispatchCoeff(int launch, int customer) {
        int count = 0;
        for (DroneSchedule schedule : schedules) {
            if (schedule.launch != launch || schedule.isEmpty()) {
                continue;
            }
            for (int c : schedule.customers) {
                if (c == customer) {
                    count++;
                }
            }
        }
        return count;
    }

    double arccVisitCoeff(AdaptedRoundedCapacityCut cut) {
        double h = 0.0;
        for (int i = 0; i < truckStops.size() - 1; i++) {
            int a = truckStops.get(i);
            int b = truckStops.get(i + 1);
            boolean inA = cut.containsByMask(a);
            boolean inB = cut.containsByMask(b);
            if (inA != inB) {
                h += 0.5;
            }
        }
        for (DroneSchedule schedule : schedules) {
            if (schedule.isEmpty()) {
                continue;
            }
            boolean launchInside = cut.containsByMask(schedule.launch);
            if (launchInside) {
                continue;
            }
            if ((schedule.customerMask & cut.customerMask) != 0L) {
                h += 1.0;
            } else {
                for (int c : schedule.customers) {
                    if (c > 63 && cut.contains(c)) {
                        h += 1.0;
                        break;
                    }
                }
            }
        }
        return h * cut.multiplierForDroneCount(droneCount);
    }

    String routeText() {
        StringBuilder sb = new StringBuilder();
        sb.append("truck=").append(truckStops).append(" d=").append(droneCount);
        List<String> ops = new ArrayList<>();
        for (DroneSchedule s : schedules) {
            if (!s.isEmpty()) {
                ops.add(s.launch + "->" + s.dronePaths);
            }
        }
        if (!ops.isEmpty()) {
            sb.append(" drone=").append(ops);
        }
        sb.append(String.format(" cost=%.4f", cost));
        return sb.toString();
    }

    private String buildSignature() {
        StringBuilder sb = new StringBuilder();
        sb.append("d=").append(droneCount).append("|t=");
        for (int x : truckStops) {
            sb.append(x).append(',');
        }
        sb.append("|s=");
        for (DroneSchedule s : schedules) {
            if (!s.isEmpty()) {
                sb.append(s.launch).append(':');
                for (int c : s.customers) {
                    sb.append(c).append('.');
                }
                sb.append(';');
            }
        }
        return sb.toString();
    }
}
