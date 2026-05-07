package evrpd;

import java.io.BufferedReader;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;

final class InstanceData {
    final String filePath;
    final String name;
    final int n;
    final int vehicleLimit;
    final int droneLimit;
    final int maxDronesPerTruck;
    final double truckCapacity;
    final double droneEquipmentWeight;
    final double droneWeight;
    final double setupTime;
    final double truckSpeed;
    final double droneSpeed;
    final double batteryCapacity;
    final double powerFactor;

    final double[] x;
    final double[] y;
    final double[] demand;
    final double[] deadline;
    final double[] truckService;
    final double[] droneService;
    final boolean[] droneEligible;
    final boolean[] launchAllowed;
    final double[][] distance;
    final double[][] truckTime;
    final double[][] droneTime;
    final boolean[][] truckArcPossible;
    final int[][] truckSuccessors;
    final int[][] truckPredecessors;
    final boolean[][] droneReachable;
    final int[][] droneNeighbors;
    final int maxNeighborhood;

    private InstanceData(
            String filePath,
            String name,
            int n,
            int vehicleLimit,
            int droneLimit,
            int maxDronesPerTruck,
            double truckCapacity,
            double droneEquipmentWeight,
            double droneWeight,
            double setupTime,
            double truckSpeed,
            double droneSpeed,
            double batteryCapacity,
            double powerFactor,
            double[] x,
            double[] y,
            double[] demand,
            double[] deadline,
            double[] truckService,
            double[] droneService,
            boolean[] droneEligible,
            boolean[] launchAllowed,
            double[][] distance) {
        this.filePath = filePath;
        this.name = name;
        this.n = n;
        this.vehicleLimit = vehicleLimit;
        this.droneLimit = droneLimit;
        this.maxDronesPerTruck = maxDronesPerTruck;
        this.truckCapacity = truckCapacity;
        this.droneEquipmentWeight = droneEquipmentWeight;
        this.droneWeight = droneWeight;
        this.setupTime = setupTime;
        this.truckSpeed = truckSpeed;
        this.droneSpeed = droneSpeed;
        this.batteryCapacity = batteryCapacity;
        this.powerFactor = powerFactor;
        this.x = x;
        this.y = y;
        this.demand = demand;
        this.deadline = deadline;
        this.truckService = truckService;
        this.droneService = droneService;
        this.droneEligible = droneEligible;
        this.launchAllowed = launchAllowed;
        this.distance = distance;
        this.truckTime = new double[n + 1][n + 1];
        this.droneTime = new double[n + 1][n + 1];
        this.truckArcPossible = new boolean[n + 1][n + 1];
        this.truckSuccessors = new int[n + 1][];
        this.truckPredecessors = new int[n + 1][];
        this.droneReachable = new boolean[n + 1][n + 1];
        this.droneNeighbors = new int[n + 1][];

        for (int i = 0; i <= n; i++) {
            for (int j = 0; j <= n; j++) {
                truckTime[i][j] = distance[i][j] / truckSpeed;
                droneTime[i][j] = distance[i][j] / droneSpeed;
            }
        }

        for (int i = 0; i <= n; i++) {
            List<Integer> successors = new ArrayList<>();
            for (int j = 1; j <= n; j++) {
                if (i != j && isTruckArcPossible(i, j)) {
                    truckArcPossible[i][j] = true;
                    successors.add(j);
                }
            }
            truckSuccessors[i] = successors.stream().mapToInt(Integer::intValue).toArray();
        }
        for (int j = 0; j <= n; j++) {
            List<Integer> predecessors = new ArrayList<>();
            for (int i = 0; i <= n; i++) {
                if (i == j) {
                    continue;
                }
                if (j == 0) {
                    if (i > 0) {
                        predecessors.add(i);
                    }
                } else if (truckArcPossible[i][j]) {
                    predecessors.add(i);
                }
            }
            truckPredecessors[j] = predecessors.stream().mapToInt(Integer::intValue).toArray();
        }

        int maxN = 0;
        for (int i = 1; i <= n; i++) {
            List<Integer> neighbors = new ArrayList<>();
            if (launchAllowed[i]) {
                for (int j = 1; j <= n; j++) {
                    if (i != j && isDroneReachable(i, j)) {
                        droneReachable[i][j] = true;
                        neighbors.add(j);
                    }
                }
            }
            final int launch = i;
            neighbors.sort(Comparator.comparingDouble(j -> droneTime[launch][j]));
            droneNeighbors[i] = neighbors.stream().mapToInt(Integer::intValue).toArray();
            maxN = Math.max(maxN, droneNeighbors[i].length);
        }
        this.maxNeighborhood = maxN;
    }

    private boolean isTruckArcPossible(int from, int to) {
        double earliestDepartureFrom = truckTime[0][from] + (from == 0 ? 0.0 : truckService[from]);
        double earliestArrivalTo = earliestDepartureFrom + truckTime[from][to];
        if (earliestArrivalTo > deadline[to] + 1e-7) {
            return false;
        }
        return earliestArrivalTo + truckService[to] + truckTime[to][0] <= deadline[0] + 1e-7;
    }

    static InstanceData load(String filePath) throws IOException {
        List<String> lines = new ArrayList<>();
        try (BufferedReader br = new BufferedReader(new FileReader(filePath))) {
            String line;
            while ((line = br.readLine()) != null) {
                line = line.trim();
                if (!line.isEmpty()) {
                    lines.add(line);
                }
            }
        }
        if (lines.size() < 14) {
            throw new IOException("Instance file is too short: " + filePath);
        }

        int pos = 0;
        int n = Integer.parseInt(lines.get(pos++));
        int vehicleLimit = Integer.parseInt(lines.get(pos++));
        int droneLimit = Integer.parseInt(lines.get(pos++));
        int maxDronesPerTruck = Integer.parseInt(lines.get(pos++));
        double truckCapacity = Double.parseDouble(lines.get(pos++));
        double droneEquipmentWeight = Double.parseDouble(lines.get(pos++));
        double droneWeight = Double.parseDouble(lines.get(pos++));
        double setupTime = Double.parseDouble(lines.get(pos++));
        double truckSpeed = Double.parseDouble(lines.get(pos++));
        double droneSpeed = Double.parseDouble(lines.get(pos++));
        double batteryCapacity = Double.parseDouble(lines.get(pos++));
        double powerFactor = Double.parseDouble(lines.get(pos++));

        String[] probe = split(lines.get(pos));
        boolean hasMatrix = probe.length >= n + 1;

        double[] x = new double[n + 1];
        double[] y = new double[n + 1];
        double[] demand = new double[n + 1];
        double[] deadline = new double[n + 1];
        double[] truckService = new double[n + 1];
        double[] droneService = new double[n + 1];
        boolean[] droneEligible = new boolean[n + 1];
        boolean[] launchAllowed = new boolean[n + 1];
        double[][] distance = new double[n + 1][n + 1];

        if (hasMatrix) {
            for (int i = 0; i <= n; i++) {
                String[] parts = split(lines.get(pos++));
                if (parts.length < n + 1) {
                    throw new IOException("Bad distance matrix row " + i + " in " + filePath);
                }
                for (int j = 0; j <= n; j++) {
                    distance[i][j] = Double.parseDouble(parts[j]);
                }
            }
            for (int row = 0; row <= n && pos < lines.size(); row++, pos++) {
                String[] parts = split(lines.get(pos));
                if (parts.length < 8) {
                    continue;
                }
                int id = Integer.parseInt(parts[0]);
                if (id < 0 || id > n) {
                    continue;
                }
                demand[id] = Double.parseDouble(parts[3]);
                deadline[id] = Double.parseDouble(parts[5]);
                truckService[id] = Double.parseDouble(parts[6]);
                droneService[id] = Double.parseDouble(parts[7]);
                droneEligible[id] = id > 0 && "1".equals(parts[2]) && demand[id] <= 10.0 + 1e-9;
                launchAllowed[id] = id > 0;
            }
        } else {
            for (int row = 0; row <= n && pos < lines.size(); row++, pos++) {
                String[] parts = split(lines.get(pos));
                if (parts.length < 7) {
                    throw new IOException("Bad coordinate row " + row + " in " + filePath);
                }
                int id = Integer.parseInt(parts[0]);
                if (id < 0 || id > n) {
                    continue;
                }
                x[id] = Double.parseDouble(parts[1]);
                y[id] = Double.parseDouble(parts[2]);
                demand[id] = Double.parseDouble(parts[3]);
                deadline[id] = Double.parseDouble(parts[5]);
                truckService[id] = Double.parseDouble(parts[6]);
                droneService[id] = Math.floor(0.5 * truckService[id]);
                droneEligible[id] = id > 0 && demand[id] <= 10.0 + 1e-9;
                launchAllowed[id] = id > 0;
            }
            for (int i = 0; i <= n; i++) {
                for (int j = 0; j <= n; j++) {
                    double dx = x[i] - x[j];
                    double dy = y[i] - y[j];
                    distance[i][j] = Math.hypot(dx, dy);
                }
            }
        }

        if (deadline[0] <= 0.0) {
            deadline[0] = 1e9;
        }
        String normalized = filePath.replace('\\', '/');
        int slash = normalized.lastIndexOf('/');
        String name = slash >= 0 ? normalized.substring(slash + 1) : normalized;
        return new InstanceData(filePath, name, n, vehicleLimit, droneLimit, maxDronesPerTruck,
                truckCapacity, droneEquipmentWeight, droneWeight, setupTime, truckSpeed, droneSpeed,
                batteryCapacity, powerFactor, x, y, demand, deadline, truckService, droneService,
                droneEligible, launchAllowed, distance);
    }

    private boolean isDroneReachable(int launch, int customer) {
        if (!launchAllowed[launch] || !droneEligible[customer]) {
            return false;
        }
        if (demand[launch] + droneEquipmentWeight + demand[customer] > truckCapacity + 1e-7) {
            return false;
        }
        double loadPower = Math.pow(droneWeight + demand[customer], 1.5) * powerFactor;
        double emptyPower = Math.pow(droneWeight, 1.5) * powerFactor;
        double energy = loadPower * droneTime[launch][customer] + emptyPower * droneTime[customer][launch];
        if (energy > batteryCapacity + 1e-7) {
            return false;
        }
        return truckTime[0][launch] + setupTime + droneTime[launch][customer] <= deadline[customer] + 1e-7;
    }

    double routePenalty() {
        double max = 0.0;
        for (int i = 1; i <= n; i++) {
            max = Math.max(max, truckTime[0][i] + truckTime[i][0] + truckService[i]);
        }
        return Math.max(1_000_000.0, 1000.0 * Math.max(1.0, max));
    }

    double demandSum(int[] customers) {
        double sum = 0.0;
        for (int c : customers) {
            sum += demand[c];
        }
        return sum;
    }

    int[] customers() {
        int[] out = new int[n];
        for (int i = 0; i < n; i++) {
            out[i] = i + 1;
        }
        return out;
    }

    void printSummary() {
        System.out.printf("Instance %s: n=%d, trucks=%d, drones=%d, D=%d, Q=%.1f, max |N_i|=%d%n",
                name, n, vehicleLimit, droneLimit, maxDronesPerTruck, truckCapacity, maxNeighborhood);
        long eligible = Arrays.stream(customers()).filter(i -> droneEligible[i]).count();
        System.out.printf("Drone eligible customers: %d/%d%n", eligible, n);
    }

    private static String[] split(String s) {
        return s.trim().split("\\s+");
    }
}
