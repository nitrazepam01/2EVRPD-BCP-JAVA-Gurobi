package evrpd;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

final class RouteRefiner {
    private RouteRefiner() {
    }

    static RouteColumn refine(InstanceData data, RouteColumn route) {
        if (route == null || route.truckStops.size() <= 4) {
            return route;
        }
        RouteColumn best = route;
        boolean improved = true;
        int passes = 0;
        while (improved && passes++ < 4) {
            improved = false;
            int m = best.truckStops.size() - 1;
            for (int i = 1; i < m - 1; i++) {
                for (int j = i + 1; j < m; j++) {
                    List<Integer> stops = new ArrayList<>(best.truckStops);
                    Collections.reverse(stops.subList(i, j + 1));
                    RouteColumn candidate = InitialColumns.makeRoute(data, stops, best.schedules, best.droneCount);
                    if (candidate != null && candidate.cost + 1e-7 < best.cost) {
                        best = candidate;
                        improved = true;
                    }
                }
            }
            m = best.truckStops.size() - 1;
            for (int from = 1; from < m; from++) {
                int node = best.truckStops.get(from);
                for (int to = 1; to < m; to++) {
                    if (to == from || to == from + 1) {
                        continue;
                    }
                    List<Integer> stops = new ArrayList<>(best.truckStops);
                    stops.remove(from);
                    int insert = to > from ? to - 1 : to;
                    stops.add(insert, node);
                    RouteColumn candidate = InitialColumns.makeRoute(data, stops, best.schedules, best.droneCount);
                    if (candidate != null && candidate.cost + 1e-7 < best.cost) {
                        best = candidate;
                        improved = true;
                    }
                }
            }
        }
        return best;
    }
}
