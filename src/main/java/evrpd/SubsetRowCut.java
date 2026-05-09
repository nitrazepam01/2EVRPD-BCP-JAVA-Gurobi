package evrpd;

import java.util.Arrays;
import java.util.List;

final class SubsetRowCut {
    final int[] customers;
    final int[] weights;
    final int denominator;
    final boolean limitedMemory;
    final long customerMask;
    final long memoryMask;
    final int rhs;
    final String key;
    private final int[] weightByCustomer;

    SubsetRowCut(int a, int b, int c) {
        this(new int[]{a, b, c});
    }

    SubsetRowCut(int[] customers) {
        this(customers, unitWeights(customers == null ? 0 : customers.length), 2, false, customers);
    }

    SubsetRowCut(int[] customers, int[] weights, int denominator) {
        this(customers, weights, denominator, false, customers);
    }

    SubsetRowCut(int[] customers, int[] weights, int denominator, boolean limitedMemory) {
        this(customers, weights, denominator, limitedMemory, customers);
    }

    SubsetRowCut(int[] customers, int[] weights, int denominator, boolean limitedMemory, int[] memoryCustomers) {
        if (customers == null || weights == null || customers.length != weights.length
                || customers.length < 3 || denominator <= 1) {
            throw new IllegalArgumentException("Rank-one cuts require matching customer/weight arrays");
        }
        if (memoryCustomers == null || memoryCustomers.length < customers.length) {
            throw new IllegalArgumentException("Memory set must contain the cut support");
        }
        if (isPureSubsetRow(weights, denominator)
                && (customers.length & 1) == 0) {
            throw new IllegalArgumentException("Subset-row cuts require an odd set of at least 3 customers");
        }
        this.customers = Arrays.copyOf(customers, customers.length);
        this.weights = Arrays.copyOf(weights, weights.length);
        this.denominator = denominator;
        this.limitedMemory = limitedMemory;
        sortByCustomer(this.customers, this.weights);
        this.weightByCustomer = new int[maxCustomer(this.customers) + 1];
        int[] memory = Arrays.copyOf(memoryCustomers, memoryCustomers.length);
        Arrays.sort(memory);
        long mask = 0L;
        long memMask = 0L;
        StringBuilder sb = new StringBuilder();
        int weightSum = 0;
        for (int i = 0; i < this.customers.length; i++) {
            int customer = this.customers[i];
            if (i > 0 && customer <= this.customers[i - 1]) {
                throw new IllegalArgumentException("Subset-row customers must be unique");
            }
            int weight = this.weights[i];
            if (weight <= 0 || weight >= denominator) {
                throw new IllegalArgumentException("Rank-one cut weights must satisfy 0 < rho_i < 1");
            }
            mask |= bit(customer);
            if (customer < weightByCustomer.length) {
                weightByCustomer[customer] = weight;
            }
            if (i > 0) {
                sb.append(',');
            }
            sb.append(customer).append(':').append(weight).append('/').append(denominator);
            weightSum += weight;
        }
        this.customerMask = mask;
        for (int customer : memory) {
            memMask |= bit(customer);
        }
        if ((memMask & mask) != mask) {
            throw new IllegalArgumentException("Memory set must be a superset of the cut support");
        }
        this.memoryMask = memMask;
        this.rhs = weightSum / denominator;
        StringBuilder memSb = new StringBuilder();
        for (int i = 0; i < memory.length; i++) {
            if (i > 0) {
                memSb.append(',');
            }
            memSb.append(memory[i]);
        }
        this.key = (limitedMemory ? "lm|" : "rob|") + sb + "|M=" + memSb;
    }

    int coeff(RouteColumn route) {
        if (limitedMemory) {
            return limitedMemoryCoeff(route);
        }
        int weightedCount = 0;
        for (int i = 0; i < customers.length; i++) {
            if (route.covers(customers[i])) {
                weightedCount += weights[i];
            }
        }
        return coeff(weightedCount);
    }

    int coeff(long coveredMask) {
        if (limitedMemory) {
            return robustWeightedCoeff(coveredMask);
        }
        return robustWeightedCoeff(coveredMask);
    }

    boolean usesLimitedMemory() {
        return limitedMemory;
    }

    int transition(int residue, int previousCustomer, int customer) {
        if (!arcInMemory(previousCustomer, customer)) {
            residue = 0;
        }
        if (!contains(customer)) {
            return packTransition(0, residue);
        }
        int sum = residue + weightOf(customer);
        return packTransition(sum / denominator, sum % denominator);
    }

    int transition(int residue, int previousCustomer, int truckCustomer, List<List<Integer>> dronePaths) {
        int alpha = 0;
        int packed = transition(residue, previousCustomer, truckCustomer);
        alpha += unpackAlpha(packed);
        int nextResidue = unpackResidue(packed);
        if (dronePaths != null) {
            for (List<Integer> path : dronePaths) {
                int prev = truckCustomer;
                for (int customer : path) {
                    packed = transition(nextResidue, prev, customer);
                    alpha += unpackAlpha(packed);
                    nextResidue = unpackResidue(packed);
                    prev = customer;
                }
                if (prev != truckCustomer && !arcInMemory(prev, truckCustomer)) {
                    nextResidue = 0;
                }
            }
        }
        return packTransition(alpha, nextResidue);
    }

    int initialResidue() {
        return 0;
    }

    private int robustWeightedCoeff(long coveredMask) {
        int weightedCount = 0;
        long overlap = coveredMask & customerMask;
        if (overlap == 0L) {
            return 0;
        }
        for (int i = 0; i < customers.length; i++) {
            if ((overlap & bit(customers[i])) != 0L) {
                weightedCount += weights[i];
            }
        }
        return coeff(weightedCount);
    }

    int size() {
        return customers.length;
    }

    private int coeff(int coveredWeight) {
        return coveredWeight / denominator;
    }

    private static long bit(int customer) {
        return 1L << (customer - 1);
    }

    private int limitedMemoryCoeff(RouteColumn route) {
        int residue = 0;
        int alpha = 0;
        int previousCustomer = 0;
        for (int idx = 1; idx < route.truckStops.size() - 1; idx++) {
            int truckCustomer = route.truckStops.get(idx);
            List<List<Integer>> dronePaths = null;
            for (DroneSchedule schedule : route.schedules) {
                if (!schedule.isEmpty() && schedule.launch == truckCustomer) {
                    dronePaths = schedule.dronePaths;
                    break;
                }
            }
            int packed = transition(residue, previousCustomer, truckCustomer, dronePaths);
            alpha += unpackAlpha(packed);
            residue = unpackResidue(packed);
            previousCustomer = truckCustomer;
        }
        return alpha;
    }

    private boolean contains(int customer) {
        return customer > 0 && (customerMask & bit(customer)) != 0L;
    }

    private boolean containsMemory(int customer) {
        return customer > 0 && (memoryMask & bit(customer)) != 0L;
    }

    private boolean arcInMemory(int previousCustomer, int customer) {
        return containsMemory(previousCustomer) && containsMemory(customer);
    }

    private int weightOf(int customer) {
        return customer > 0 && customer < weightByCustomer.length ? weightByCustomer[customer] : 0;
    }

    private static int packTransition(int alpha, int residue) {
        return (alpha << 8) | (residue & 0xff);
    }

    static int unpackAlpha(int packed) {
        return packed >>> 8;
    }

    static int unpackResidue(int packed) {
        return packed & 0xff;
    }

    private static int[] unitWeights(int n) {
        int[] out = new int[n];
        Arrays.fill(out, 1);
        return out;
    }

    private static boolean isPureSubsetRow(int[] weights, int denominator) {
        if (denominator != 2) {
            return false;
        }
        for (int weight : weights) {
            if (weight != 1) {
                return false;
            }
        }
        return true;
    }

    private static int maxCustomer(int[] customers) {
        int max = 0;
        for (int customer : customers) {
            max = Math.max(max, customer);
        }
        return max;
    }

    private static void sortByCustomer(int[] customers, int[] weights) {
        for (int i = 1; i < customers.length; i++) {
            int customer = customers[i];
            int weight = weights[i];
            int j = i - 1;
            while (j >= 0 && customers[j] > customer) {
                customers[j + 1] = customers[j];
                weights[j + 1] = weights[j];
                j--;
            }
            customers[j + 1] = customer;
            weights[j + 1] = weight;
        }
    }
}
