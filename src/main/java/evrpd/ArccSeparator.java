package evrpd;

import com.gurobi.gurobi.GRBException;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

final class ArccSeparator {
    static List<AdaptedRoundedCapacityCut> separate(InstanceData data, MasterProblem master,
                                                    SolverConfig config) throws GRBException {
        List<MasterProblem.SolutionValue> values = master.solutionValues();
        List<AdaptedRoundedCapacityCut> cuts = new ArrayList<>();
        Set<String> existing = new HashSet<>();
        for (AdaptedRoundedCapacityCut c : master.cuts()) {
            existing.add(c.key);
        }
        int k = Math.max(1, (int) Math.floor(data.truckCapacity / data.droneEquipmentWeight));
        for (int seed = 1; seed <= data.n && cuts.size() < config.arccMaxCutsPerRound; seed++) {
            BitSet set = new BitSet(data.n + 1);
            set.set(seed);
            boolean improved = true;
            while (improved && set.cardinality() < data.n && cuts.size() < config.arccMaxCutsPerRound) {
                improved = false;
                int best = -1;
                double bestViolation = violation(data, values, set, k, config);
                for (int j = 1; j <= data.n; j++) {
                    if (set.get(j)) {
                        continue;
                    }
                    set.set(j);
                    double v = violation(data, values, set, k, config);
                    set.clear(j);
                    if (v > bestViolation + 1e-9) {
                        bestViolation = v;
                        best = j;
                    }
                }
                if (best >= 0) {
                    set.set(best);
                    improved = true;
                    if (bestViolation > config.arccViolationTolerance) {
                        AdaptedRoundedCapacityCut cut = buildCut(data, set, k, config);
                        if (existing.add(cut.key)) {
                            cuts.add(cut);
                        }
                    }
                }
            }
        }
        return cuts;
    }

    private static AdaptedRoundedCapacityCut buildCut(InstanceData data, BitSet set, int k,
                                                      SolverConfig config) {
        double demand = 0.0;
        for (int i = set.nextSetBit(1); i >= 0; i = set.nextSetBit(i + 1)) {
            demand += data.demand[i];
        }
        double denominator = config.arccPaperRhs ? data.droneEquipmentWeight : data.truckCapacity;
        double rhs = Math.ceil(demand / denominator - 1e-9);
        return new AdaptedRoundedCapacityCut(set, rhs, k);
    }

    private static double violation(InstanceData data, List<MasterProblem.SolutionValue> values,
                                    BitSet set, int k, SolverConfig config) {
        AdaptedRoundedCapacityCut cut = buildCut(data, set, k, config);
        double lhs = 0.0;
        for (MasterProblem.SolutionValue sv : values) {
            lhs += sv.value * sv.route.arccVisitCoeff(cut);
        }
        return cut.rhs - lhs;
    }
}
