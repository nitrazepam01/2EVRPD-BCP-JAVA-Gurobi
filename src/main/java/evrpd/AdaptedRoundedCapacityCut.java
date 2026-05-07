package evrpd;

import java.util.BitSet;

final class AdaptedRoundedCapacityCut {
    final BitSet customers;
    final long customerMask;
    final double rhs;
    final int k;
    final String key;

    AdaptedRoundedCapacityCut(BitSet customers, double rhs, int k) {
        this.customers = (BitSet) customers.clone();
        long mask = 0L;
        for (int i = this.customers.nextSetBit(1); i >= 0 && i <= 63; i = this.customers.nextSetBit(i + 1)) {
            mask |= 1L << (i - 1);
        }
        this.customerMask = mask;
        this.rhs = rhs;
        this.k = k;
        this.key = this.customers.toString();
    }

    boolean contains(int customer) {
        return customers.get(customer);
    }

    boolean containsByMask(int customer) {
        if (customer <= 0) {
            return false;
        }
        if (customer > 63) {
            return customers.get(customer);
        }
        return (customerMask & (1L << (customer - 1))) != 0L;
    }

    double multiplierForDroneCount(int d) {
        return Math.max(0, k - d);
    }
}
