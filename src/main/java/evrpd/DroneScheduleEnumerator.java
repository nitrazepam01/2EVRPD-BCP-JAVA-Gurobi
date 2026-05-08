package evrpd;

import java.util.ArrayList;
import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

final class DroneScheduleEnumerator {
    final InstanceData data;
    final SolverConfig config;
    final List<DroneSchedule>[][] schedulesByLaunchAndD;
    final List<DroneSchedule>[][] schedulesByLaunchAndDLatestStart;
    final List<DroneSchedule>[][] schedulesByLaunchAndUpToDLatestStart;
    final Map<Long, List<DroneSchedule>>[][] schedulesByLaunchDAndMask;
    final int[] neighborhoodSize;
    final Map<SprKey, MixedSprProfile> sprProfileCache = new HashMap<>();
    final Map<TruckProfileKey, TruckProfile> truckProfileCache = new HashMap<>();
    int totalSchedules;
    int totalDroneArcs;
    int sprPrunedSchedules;
    int sprExactProfiles;
    int sprExactProfileFallbacks;
    boolean neighborhoodTruncated;

    @SuppressWarnings("unchecked")
    DroneScheduleEnumerator(InstanceData data, SolverConfig config) {
        this.data = data;
        this.config = config;
        this.schedulesByLaunchAndD = new List[data.n + 1][data.maxDronesPerTruck + 1];
        this.schedulesByLaunchAndDLatestStart = new List[data.n + 1][data.maxDronesPerTruck + 1];
        this.schedulesByLaunchAndUpToDLatestStart = new List[data.n + 1][data.maxDronesPerTruck + 1];
        this.schedulesByLaunchDAndMask = new Map[data.n + 1][data.maxDronesPerTruck + 1];
        this.neighborhoodSize = new int[data.n + 1];
        for (int i = 0; i <= data.n; i++) {
            for (int d = 0; d <= data.maxDronesPerTruck; d++) {
                schedulesByLaunchAndD[i][d] = new ArrayList<>();
                schedulesByLaunchAndDLatestStart[i][d] = new ArrayList<>();
                schedulesByLaunchAndUpToDLatestStart[i][d] = new ArrayList<>();
            }
        }
    }

    void enumerate() {
        long t0 = System.currentTimeMillis();
        for (int launch = 1; launch <= data.n; launch++) {
            enumerateLaunch(launch);
        }
        buildScheduleIndex();
        if (config.useSprPruning) {
            applySprPruning();
        }
        buildUpToDLatestStartIndex();
        totalSchedules = 0;
        totalDroneArcs = 0;
        for (int i = 1; i <= data.n; i++) {
            for (int d = 1; d <= data.maxDronesPerTruck; d++) {
                totalSchedules += schedulesByLaunchAndD[i][d].size();
                totalDroneArcs += schedulesByLaunchAndD[i][d].size();
            }
        }
        double sec = (System.currentTimeMillis() - t0) / 1000.0;
        if (config.useSprPruning) {
            System.out.printf("Drone schedule DP: schedules=%d, sprPruned=%d, sprExact=%d, sprFallback=%d, max |N_i|=%d, time=%.2fs%n",
                    totalSchedules, sprPrunedSchedules, sprExactProfiles, sprExactProfileFallbacks,
                    Arrays.stream(neighborhoodSize).max().orElse(0), sec);
        } else {
            System.out.printf("Drone schedule DP: schedules=%d, max |N_i|=%d, time=%.2fs%n",
                    totalSchedules, Arrays.stream(neighborhoodSize).max().orElse(0), sec);
        }
    }

    List<DroneSchedule> schedules(int launch, int d) {
        if (launch < 1 || launch > data.n || d < 1 || d > data.maxDronesPerTruck) {
            return List.of();
        }
        return schedulesByLaunchAndD[launch][d];
    }

    List<DroneSchedule> schedulesByLatestStart(int launch, int d) {
        if (launch < 1 || launch > data.n || d < 1 || d > data.maxDronesPerTruck) {
            return List.of();
        }
        return schedulesByLaunchAndDLatestStart[launch][d];
    }

    List<DroneSchedule> schedulesByLatestStartUpTo(int launch, int d) {
        if (launch < 1 || launch > data.n || d < 1 || d > data.maxDronesPerTruck) {
            return List.of();
        }
        return schedulesByLaunchAndUpToDLatestStart[launch][d];
    }

    boolean hasNeighborhoodTruncation() {
        return neighborhoodTruncated;
    }

    private void enumerateLaunch(int launch) {
        int[] base = data.droneNeighbors[launch];
        int limit = base.length;
        if (config.heuristicMode && config.heuristicK > 0) {
            limit = Math.min(limit, config.heuristicK);
        }
        if (config.maxExactNeighborhood > 0) {
            limit = Math.min(limit, config.maxExactNeighborhood);
        }
        if (limit > 30) {
            limit = 30;
        }
        if (limit < base.length) {
            neighborhoodTruncated = true;
        }
        int[] neigh = Arrays.copyOf(base, limit);
        neighborhoodSize[launch] = neigh.length;
        if (neigh.length == 0) {
            return;
        }
        int masks = 1 << neigh.length;
        double[] maskDemand = maskDemands(neigh, masks);
        @SuppressWarnings("unchecked")
        List<DroneSchedule>[][] dp = new List[data.maxDronesPerTruck + 1][masks];
        for (int d = 0; d <= data.maxDronesPerTruck; d++) {
            for (int m = 0; m < masks; m++) {
                dp[d][m] = new ArrayList<>();
            }
            dp[d][0].add(DroneSchedule.EMPTY);
        }

        for (int mask = 1; mask < masks; mask++) {
            double demand = maskDemand[mask];
            if (payloadInfeasible(launch, 1, demand)) {
                continue;
            }
            DroneSchedule s = singleDroneSchedule(launch, neigh, mask, demand);
            if (s != null) {
                addPareto(dp[1][mask], s);
            }
        }

        for (int d = 2; d <= data.maxDronesPerTruck; d++) {
            for (int mask = 1; mask < masks; mask++) {
                if (payloadInfeasible(launch, d, maskDemand[mask])) {
                    continue;
                }
                List<DroneSchedule> out = dp[d][mask];
                for (int sub = mask; sub > 0; sub = (sub - 1) & mask) {
                    List<DroneSchedule> lefts = dp[1][sub];
                    if (lefts.isEmpty()) {
                        continue;
                    }
                    int rem = mask ^ sub;
                    List<DroneSchedule> rights = dp[d - 1][rem];
                    if (rights.isEmpty()) {
                        continue;
                    }
                    for (DroneSchedule left : lefts) {
                        for (DroneSchedule right : rights) {
                            if (left.makespan + 1e-9 < right.makespan) {
                                continue;
                            }
                            DroneSchedule combined = DroneSchedule.combine(launch, d, mask, left, right);
                            addPareto(out, combined);
                        }
                    }
                }
                capPareto(out);
            }
        }

        for (int d = 1; d <= data.maxDronesPerTruck; d++) {
            List<DroneSchedule> flat = schedulesByLaunchAndD[launch][d];
            int maxSubsetSize = config.heuristicMode && config.heuristicW > 0
                    ? Math.min(config.heuristicW, neigh.length) : neigh.length;
            if (maxSubsetSize < neigh.length) {
                neighborhoodTruncated = true;
            }
            for (int mask = 1; mask < masks; mask++) {
                if (Integer.bitCount(mask) > maxSubsetSize) {
                    continue;
                }
                flat.addAll(dp[d][mask]);
            }
            flat.sort(Comparator
                    .comparingInt((DroneSchedule s) -> -s.customers.length)
                    .thenComparingDouble(s -> s.makespan)
                    .thenComparingDouble(s -> -s.latestStart));
            List<DroneSchedule> latest = schedulesByLaunchAndDLatestStart[launch][d];
            latest.addAll(flat);
            latest.sort(Comparator
                    .comparingDouble((DroneSchedule s) -> -s.latestStart)
                    .thenComparingInt(s -> -s.customers.length)
                    .thenComparingDouble(s -> s.makespan));
        }
    }

    private double[] maskDemands(int[] neigh, int masks) {
        double[] out = new double[masks];
        for (int mask = 1; mask < masks; mask++) {
            int bit = mask & -mask;
            int idx = Integer.numberOfTrailingZeros(bit);
            out[mask] = out[mask ^ bit] + data.demand[neigh[idx]];
        }
        return out;
    }

    private void buildScheduleIndex() {
        for (int launch = 1; launch <= data.n; launch++) {
            for (int d = 1; d <= data.maxDronesPerTruck; d++) {
                Map<Long, List<DroneSchedule>> byMask = new HashMap<>();
                for (DroneSchedule schedule : schedulesByLaunchAndD[launch][d]) {
                    byMask.computeIfAbsent(schedule.customerMask, k -> new ArrayList<>()).add(schedule);
                }
                for (List<DroneSchedule> list : byMask.values()) {
                    list.sort(Comparator
                            .comparingDouble((DroneSchedule s) -> -s.latestStart)
                            .thenComparingDouble(s -> s.makespan));
                }
                schedulesByLaunchDAndMask[launch][d] = byMask;
            }
        }
    }

    private boolean payloadInfeasible(int launch, int d, double scheduleDemand) {
        return data.demand[launch] + d * data.droneEquipmentWeight + scheduleDemand
                > data.truckCapacity + 1e-9;
    }

    private void applySprPruning() {
        sprPrunedSchedules = 0;
        sprExactProfiles = 0;
        sprExactProfileFallbacks = 0;
        sprProfileCache.clear();
        truckProfileCache.clear();
        for (int launch = 1; launch <= data.n; launch++) {
            for (int d = 1; d <= data.maxDronesPerTruck; d++) {
                List<DroneSchedule> flat = schedulesByLaunchAndD[launch][d];
                boolean[] dominated = new boolean[flat.size()];
                Set<DroneSchedule> protectedSchedules = new HashSet<>();
                for (int read = 0; read < flat.size(); read++) {
                    SprEvaluation eval = sprDominated(flat.get(read));
                    dominated[read] = eval.dominated;
                    if (eval.dominated) {
                        protectedSchedules.addAll(eval.witnesses);
                    }
                }
                int write = 0;
                int size = flat.size();
                for (int read = 0; read < size; read++) {
                    DroneSchedule schedule = flat.get(read);
                    if (dominated[read] && !protectedSchedules.contains(schedule)) {
                        sprPrunedSchedules++;
                    } else {
                        flat.set(write++, schedule);
                    }
                }
                for (int i = size - 1; i >= write; i--) {
                    flat.remove(i);
                }
                flat.sort(Comparator
                        .comparingInt((DroneSchedule s) -> -s.customers.length)
                        .thenComparingDouble(s -> s.makespan)
                        .thenComparingDouble(s -> -s.latestStart));
                List<DroneSchedule> latest = schedulesByLaunchAndDLatestStart[launch][d];
                latest.clear();
                latest.addAll(flat);
                latest.sort(Comparator
                        .comparingDouble((DroneSchedule s) -> -s.latestStart)
                        .thenComparingInt(s -> -s.customers.length)
                        .thenComparingDouble(s -> s.makespan));
            }
        }
    }

    private void buildUpToDLatestStartIndex() {
        for (int launch = 1; launch <= data.n; launch++) {
            List<DroneSchedule> aggregate = new ArrayList<>();
            for (int d = 1; d <= data.maxDronesPerTruck; d++) {
                aggregate.addAll(schedulesByLaunchAndDLatestStart[launch][d]);
                List<DroneSchedule> upTo = schedulesByLaunchAndUpToDLatestStart[launch][d];
                upTo.clear();
                upTo.addAll(aggregate);
                upTo.sort(Comparator
                        .comparingDouble((DroneSchedule s) -> -s.latestStart)
                        .thenComparingInt(s -> -s.customers.length)
                        .thenComparingDouble(s -> s.makespan)
                        .thenComparingInt(s -> s.droneCount));
            }
        }
    }

    private SprEvaluation sprDominated(DroneSchedule schedule) {
        if (schedule.isEmpty()) {
            return SprEvaluation.notDominated();
        }
        int launch = schedule.launch;
        long scheduleMask = schedule.customerMask;
        MixedSprProfile profile = mixedSprProfile(launch, schedule.droneCount, scheduleMask);
        Set<DroneSchedule> witnesses = new HashSet<>();

        for (int j = 0; j <= data.n; j++) {
            if (j == launch || (j > 0 && (scheduleMask & customerBit(j)) != 0L)) {
                continue;
            }
            double demandJ = j == 0 ? 0.0 : data.demand[j];
            if (data.demand[launch] + schedule.droneCount * data.droneEquipmentWeight
                    + schedule.demand + demandJ > data.truckCapacity + 1e-9) {
                continue;
            }
            double original = schedule.makespan + data.truckTime[launch][j];
            if (data.truckTime[0][launch] + original > data.deadline[j] + 1e-7) {
                continue;
            }
            RouteOption best = profile.bestOption(j, schedule.latestStart);
            if (best == null || !(best.duration + 1e-7 < original)) {
                return SprEvaluation.notDominated();
            }
            if (best.witnesses != null) {
                witnesses.addAll(best.witnesses);
            }
        }
        return SprEvaluation.dominated(witnesses);
    }

    private MixedSprProfile mixedSprProfile(int launch, int d, long customerMask) {
        SprKey key = new SprKey(launch, d, customerMask);
        MixedSprProfile cached = sprProfileCache.get(key);
        if (cached != null) {
            return cached;
        }
        MixedSprProfile built = buildMixedSprProfile(launch, d, customerMask);
        sprProfileCache.put(key, built);
        return built;
    }

    private MixedSprProfile buildMixedSprProfile(int launch, int d, long customerMask) {
        int customerCount = Long.bitCount(customerMask);
        if (customerCount == 0) {
            return buildTruckOnlySprProfile(launch, customerMask);
        }
        if (customerCount <= config.sprExactCustomerLimit || config.useFullMixedSpr) {
            long exactBudget = customerCount <= config.sprExactCustomerLimit
                    || !config.useFullMixedSpr
                    || config.sprExactLabelLimit <= 0
                    ? Long.MAX_VALUE
                    : config.sprExactLabelLimit;
            MixedSprProfile exact = buildExactSprProfile(launch, d, customerMask, exactBudget);
            if (!exact.truncated) {
                sprExactProfiles++;
                return exact;
            }
            sprExactProfileFallbacks++;
        }
        if (customerCount <= config.sprHybridCustomerLimit) {
            return buildHybridSprProfile(launch, d, customerMask);
        }
        return buildTruckOnlySprProfile(launch, customerMask);
    }

    private MixedSprProfile buildHybridSprProfile(int launch, int d, long customerMask) {
        MixedSprProfile profile = new MixedSprProfile(data.n);
        int[] customers = customersFromMask(customerMask);
        int m = customers.length;
        int fullMask = (1 << m) - 1;

        long[] globalMaskByLocal = new long[1 << m];
        for (int mask = 1; mask <= fullMask; mask++) {
            int bit = mask & -mask;
            int idx = Integer.numberOfTrailingZeros(bit);
            globalMaskByLocal[mask] = globalMaskByLocal[mask ^ bit] | customerBit(customers[idx]);
        }

        for (int droneMask = 0; droneMask <= fullMask; droneMask++) {
            long droneGlobalMask = globalMaskByLocal[droneMask];
            long truckGlobalMask = customerMask & ~droneGlobalMask;
            List<DroneSchedule> schedules = droneMask == 0
                    ? List.of(DroneSchedule.EMPTY)
                    : droneSchedulesForMask(launch, d, droneGlobalMask);
            if (schedules.isEmpty()) {
                continue;
            }
            TruckProfile truckProfile = truckProfile(launch, truckGlobalMask);
            for (DroneSchedule schedule : schedules) {
                for (int end = 0; end <= data.n; end++) {
                    if (end == launch || (customerMask & customerBit(end)) != 0L) {
                        continue;
                    }
                    for (RouteOption truckOption : truckProfile.optionsByEnd[end]) {
                        double duration = schedule.makespan + truckOption.duration;
                        double latest = Math.min(schedule.latestStart,
                                truckOption.latestStart - schedule.makespan);
                        if (latest + 1e-7 < data.truckTime[0][launch]) {
                            continue;
                        }
                        List<DroneSchedule> witnesses = schedule.isEmpty()
                                ? List.of()
                                : List.of(schedule);
                        profile.add(end, new RouteOption(duration, latest, witnesses));
                    }
                }
            }
        }
        profile.finish();
        return profile;
    }

    private MixedSprProfile buildTruckOnlySprProfile(int launch, long customerMask) {
        MixedSprProfile profile = new MixedSprProfile(data.n);
        TruckProfile truckOnly = truckProfile(launch, customerMask);
        for (int end = 0; end <= data.n; end++) {
            if (end == launch || (customerMask & customerBit(end)) != 0L) {
                continue;
            }
            for (RouteOption truckOption : truckOnly.optionsByEnd[end]) {
                profile.add(end, new RouteOption(truckOption.duration, truckOption.latestStart, List.of()));
            }
        }
        profile.finish();
        return profile;
    }

    private MixedSprProfile buildExactSprProfile(int launch, int d, long customerMask) {
        return buildExactSprProfile(launch, d, customerMask, Long.MAX_VALUE);
    }

    private MixedSprProfile buildExactSprProfile(int launch, int d, long customerMask, long labelLimit) {
        MixedSprProfile profile = new MixedSprProfile(data.n);
        int[] customers = customersFromMask(customerMask);
        int m = customers.length;
        if (m >= 31) {
            profile.truncated = true;
            return profile;
        }
        int fullMask = (1 << m) - 1;
        double launchThreshold = data.truckTime[0][launch];
        int[] localBitByCustomer = new int[data.n + 1];
        for (int idx = 0; idx < m; idx++) {
            localBitByCustomer[customers[idx]] = 1 << idx;
        }
        @SuppressWarnings("unchecked")
        List<SprScheduleChoice>[] scheduleChoicesByCurrent = new List[m + 1];
        for (int currentIdx = 0; currentIdx <= m; currentIdx++) {
            int current = currentIdx == 0 ? launch : customers[currentIdx - 1];
            List<SprScheduleChoice> choices = new ArrayList<>();
            choices.add(new SprScheduleChoice(0, DroneSchedule.EMPTY));
            Map<Long, List<DroneSchedule>> byMask = schedulesByLaunchDAndMask[current][d];
            if (byMask != null) {
                for (Map.Entry<Long, List<DroneSchedule>> entry : byMask.entrySet()) {
                    long globalMask = entry.getKey();
                    if ((globalMask & ~customerMask) != 0L) {
                        continue;
                    }
                    int localMask = localMaskFromGlobal(globalMask, localBitByCustomer);
                    if (localMask <= 0) {
                        continue;
                    }
                    for (DroneSchedule schedule : entry.getValue()) {
                        if (schedule == null || schedule.isEmpty()) {
                            continue;
                        }
                        choices.add(new SprScheduleChoice(localMask, schedule));
                    }
                }
            }
            scheduleChoicesByCurrent[currentIdx] = choices;
        }

        ArrayDeque<PartialSprLabel> queue = new ArrayDeque<>();
        Map<Long, List<PartialSprLabel>> frontier = new HashMap<>();
        long[] insertedLabels = new long[1];

        for (SprScheduleChoice choice : scheduleChoicesByCurrent[0]) {
            if (profile.truncated) {
                break;
            }
            DroneSchedule schedule = choice.schedule;
            double latest = schedule.latestStart;
            if (latest + 1e-7 < launchThreshold) {
                continue;
            }
            double time = schedule.makespan;
            List<DroneSchedule> witnesses = schedule.isEmpty()
                    ? List.of()
                    : List.of(schedule);
            PartialSprLabel label = new PartialSprLabel(0, choice.localMask, time, latest, witnesses);
            insertSprLabel(frontier, queue, label, insertedLabels, labelLimit, profile);
        }

        while (!queue.isEmpty() && !profile.truncated) {
            PartialSprLabel label = queue.pollFirst();
            if (!label.active) {
                continue;
            }
            int current = label.currentIdx == 0 ? launch : customers[label.currentIdx - 1];
            int remaining = fullMask ^ label.coveredMask;
            if (remaining == 0) {
                addTerminalSprOptions(profile, launch, customerMask, current, label, launchThreshold);
                continue;
            }

            int rem = remaining;
            while (rem != 0 && !profile.truncated) {
                int nextBit = rem & -rem;
                rem ^= nextBit;
                int nextLocalIdx = Integer.numberOfTrailingZeros(nextBit);
                int nextCustomer = customers[nextLocalIdx];
                int nextIdx = nextLocalIdx + 1;
                int remainingWithoutNext = remaining ^ nextBit;
                double arrival = label.time + data.truckTime[current][nextCustomer];
                if (arrival > data.deadline[nextCustomer] + 1e-7) {
                    continue;
                }
                for (SprScheduleChoice choice : scheduleChoicesByCurrent[nextIdx]) {
                    if (profile.truncated) {
                        break;
                    }
                    int droneMask = choice.localMask;
                    if ((droneMask & ~remainingWithoutNext) != 0) {
                        continue;
                    }
                    DroneSchedule schedule = choice.schedule;
                    if (!schedule.isEmpty() && arrival > schedule.latestStart + 1e-7) {
                        continue;
                    }
                    double dwell = Math.max(data.truckService[nextCustomer], schedule.makespan);
                    double latest = Math.min(label.latestStart, schedule.latestStart - arrival);
                    latest = Math.min(latest, data.deadline[nextCustomer] - arrival);
                    if (latest + 1e-7 < launchThreshold) {
                        continue;
                    }
                    double time = arrival + dwell;
                    List<DroneSchedule> witnesses = schedule.isEmpty()
                            ? label.witnesses
                            : appendWitness(label.witnesses, schedule);
                    PartialSprLabel next = new PartialSprLabel(nextIdx,
                            label.coveredMask | nextBit | droneMask, time, latest, witnesses);
                    insertSprLabel(frontier, queue, next, insertedLabels, labelLimit, profile);
                }
            }
        }

        if (!profile.truncated) {
            profile.finish();
        }
        return profile;
    }

    private void addTerminalSprOptions(MixedSprProfile profile, int launch, long customerMask,
                                       int current, PartialSprLabel label,
                                       double launchThreshold) {
        for (int end = 0; end <= data.n; end++) {
            if (end == launch || (customerMask & customerBit(end)) != 0L) {
                continue;
            }
            double duration = label.time + data.truckTime[current][end];
            if (duration > data.deadline[end] + 1e-7) {
                continue;
            }
            double latest = Math.min(label.latestStart, data.deadline[end] - duration);
            if (latest + 1e-7 < launchThreshold) {
                continue;
            }
            profile.add(end, new RouteOption(duration, latest, label.witnesses));
        }
    }

    private static boolean insertSprLabel(Map<Long, List<PartialSprLabel>> frontier,
                                          ArrayDeque<PartialSprLabel> queue,
                                          PartialSprLabel candidate,
                                          long[] insertedLabels,
                                          long labelLimit,
                                          MixedSprProfile profile) {
        if (profile.truncated) {
            return false;
        }
        if (labelLimit > 0 && insertedLabels[0] >= labelLimit) {
            profile.truncated = true;
            return false;
        }
        long key = sprStateKey(candidate.currentIdx, candidate.coveredMask);
        List<PartialSprLabel> bucket = frontier.computeIfAbsent(key, k -> new ArrayList<>());
        for (PartialSprLabel old : bucket) {
            if (dominatesSprLabel(old, candidate)) {
                return false;
            }
        }
        int write = 0;
        int size = bucket.size();
        for (int read = 0; read < size; read++) {
            PartialSprLabel old = bucket.get(read);
            if (dominatesSprLabel(candidate, old)) {
                old.active = false;
            } else {
                bucket.set(write++, old);
            }
        }
        for (int i = size - 1; i >= write; i--) {
            bucket.remove(i);
        }
        bucket.add(candidate);
        queue.addLast(candidate);
        insertedLabels[0]++;
        return true;
    }

    private static boolean dominatesSprLabel(PartialSprLabel a, PartialSprLabel b) {
        if (a.currentIdx != b.currentIdx || a.coveredMask != b.coveredMask) {
            return false;
        }
        if (Math.abs(a.time - b.time) <= 1e-9
                && Math.abs(a.latestStart - b.latestStart) <= 1e-9) {
            return true;
        }
        return a.time <= b.time + 1e-9
                && a.latestStart + 1e-9 >= b.latestStart;
    }

    private static long sprStateKey(int currentIdx, int coveredMask) {
        return (((long) currentIdx) << 32) | (coveredMask & 0xffffffffL);
    }

    private static List<DroneSchedule> appendWitness(List<DroneSchedule> witnesses,
                                                     DroneSchedule schedule) {
        List<DroneSchedule> out = new ArrayList<>(witnesses.size() + 1);
        out.addAll(witnesses);
        out.add(schedule);
        return List.copyOf(out);
    }

    private TruckProfile truckProfile(int launch, long truckMask) {
        TruckProfileKey key = new TruckProfileKey(launch, truckMask);
        TruckProfile cached = truckProfileCache.get(key);
        if (cached != null) {
            return cached;
        }
        TruckProfile built = buildTruckProfile(launch, truckMask);
        truckProfileCache.put(key, built);
        return built;
    }

    private TruckProfile buildTruckProfile(int launch, long truckMask) {
        TruckProfile profile = new TruckProfile(data.n);
        if (truckMask == 0L) {
            for (int end = 0; end <= data.n; end++) {
                if (end == launch) {
                    continue;
                }
                double duration = data.truckTime[launch][end];
                if (duration > data.deadline[end] + 1e-7) {
                    continue;
                }
                profile.add(end, new RouteOption(duration, data.deadline[end] - duration, List.of()));
            }
            profile.finish();
            return profile;
        }

        int[] customers = customersFromMask(truckMask);
        int m = customers.length;
        int states = 1 << m;
        @SuppressWarnings("unchecked")
        List<TruckState>[][] dp = new List[states][m];
        for (int mask = 0; mask < states; mask++) {
            for (int last = 0; last < m; last++) {
                dp[mask][last] = new ArrayList<>();
            }
        }

        for (int p = 0; p < m; p++) {
            int c = customers[p];
            double arrival = data.truckTime[launch][c];
            if (arrival > data.deadline[c] + 1e-7) {
                continue;
            }
            addTruckState(dp[1 << p][p],
                    new TruckState(arrival + data.truckService[c], data.deadline[c] - arrival));
        }

        for (int mask = 1; mask < states; mask++) {
            for (int last = 0; last < m; last++) {
                for (TruckState state : dp[mask][last]) {
                    for (int next = 0; next < m; next++) {
                        int bit = 1 << next;
                        if ((mask & bit) != 0) {
                            continue;
                        }
                        int from = customers[last];
                        int to = customers[next];
                        double arrival = state.duration + data.truckTime[from][to];
                        if (arrival > data.deadline[to] + 1e-7) {
                            continue;
                        }
                        double duration = arrival + data.truckService[to];
                        double latest = Math.min(state.latestStart, data.deadline[to] - arrival);
                        addTruckState(dp[mask | bit][next], new TruckState(duration, latest));
                    }
                }
            }
        }

        int full = states - 1;
        for (int last = 0; last < m; last++) {
            int from = customers[last];
            for (TruckState state : dp[full][last]) {
                for (int end = 0; end <= data.n; end++) {
                    if (end == launch || (truckMask & customerBit(end)) != 0L) {
                        continue;
                    }
                    double arrival = state.duration + data.truckTime[from][end];
                    if (arrival > data.deadline[end] + 1e-7) {
                        continue;
                    }
                    double latest = Math.min(state.latestStart, data.deadline[end] - arrival);
                    profile.add(end, new RouteOption(arrival, latest, List.of()));
                }
            }
        }
        profile.finish();
        return profile;
    }

    private List<DroneSchedule> droneSchedulesForMask(int launch, int d, long customerMask) {
        if (customerMask == 0L) {
            return List.of(DroneSchedule.EMPTY);
        }
        if (launch < 1 || launch > data.n || d < 1 || d > data.maxDronesPerTruck) {
            return List.of();
        }
        Map<Long, List<DroneSchedule>> byMask = schedulesByLaunchDAndMask[launch][d];
        if (byMask == null) {
            return List.of();
        }
        List<DroneSchedule> candidates = byMask.get(customerMask);
        return candidates == null ? List.of() : candidates;
    }

    private static int[] customersFromMask(long mask) {
        int[] out = new int[Long.bitCount(mask)];
        int p = 0;
        for (int c = 1; c <= 63; c++) {
            if ((mask & customerBit(c)) != 0L) {
                out[p++] = c;
            }
        }
        return out;
    }

    private static int localMaskFromGlobal(long globalMask, int[] localBitByCustomer) {
        int localMask = 0;
        long remaining = globalMask;
        while (remaining != 0L) {
            int bit = Long.numberOfTrailingZeros(remaining);
            int customer = bit + 1;
            if (customer >= localBitByCustomer.length || localBitByCustomer[customer] == 0) {
                return -1;
            }
            localMask |= localBitByCustomer[customer];
            remaining &= remaining - 1;
        }
        return localMask;
    }

    private static void addTruckState(List<TruckState> bucket, TruckState candidate) {
        for (TruckState old : bucket) {
            if (dominates(old, candidate)) {
                return;
            }
        }
        int write = 0;
        int size = bucket.size();
        for (int read = 0; read < size; read++) {
            TruckState old = bucket.get(read);
            if (!dominates(candidate, old)) {
                bucket.set(write++, old);
            }
        }
        for (int i = size - 1; i >= write; i--) {
            bucket.remove(i);
        }
        bucket.add(candidate);
    }

    private static void addOption(List<RouteOption> bucket, RouteOption candidate) {
        for (RouteOption old : bucket) {
            if (same(old, candidate) || dominates(old, candidate)) {
                return;
            }
        }
        int write = 0;
        int size = bucket.size();
        for (int read = 0; read < size; read++) {
            RouteOption old = bucket.get(read);
            if (!dominates(candidate, old)) {
                bucket.set(write++, old);
            }
        }
        for (int i = size - 1; i >= write; i--) {
            bucket.remove(i);
        }
        bucket.add(candidate);
    }

    private static boolean dominates(TruckState a, TruckState b) {
        return a.duration <= b.duration + 1e-9
                && a.latestStart + 1e-9 >= b.latestStart
                && (a.duration < b.duration - 1e-9 || a.latestStart > b.latestStart + 1e-9);
    }

    private static boolean dominates(RouteOption a, RouteOption b) {
        return a.duration <= b.duration + 1e-9
                && a.latestStart + 1e-9 >= b.latestStart
                && (a.duration < b.duration - 1e-9 || a.latestStart > b.latestStart + 1e-9);
    }

    private static boolean same(RouteOption a, RouteOption b) {
        return Math.abs(a.duration - b.duration) <= 1e-9
                && Math.abs(a.latestStart - b.latestStart) <= 1e-9;
    }

    private static final class SprKey {
        final int launch;
        final int d;
        final long mask;

        SprKey(int launch, int d, long mask) {
            this.launch = launch;
            this.d = d;
            this.mask = mask;
        }

        @Override
        public boolean equals(Object obj) {
            if (this == obj) {
                return true;
            }
            if (!(obj instanceof SprKey)) {
                return false;
            }
            SprKey other = (SprKey) obj;
            return launch == other.launch && d == other.d && mask == other.mask;
        }

        @Override
        public int hashCode() {
            int h = Integer.hashCode(launch);
            h = 31 * h + Integer.hashCode(d);
            h = 31 * h + Long.hashCode(mask);
            return h;
        }
    }

    private static final class TruckProfileKey {
        final int launch;
        final long mask;

        TruckProfileKey(int launch, long mask) {
            this.launch = launch;
            this.mask = mask;
        }

        @Override
        public boolean equals(Object obj) {
            if (this == obj) {
                return true;
            }
            if (!(obj instanceof TruckProfileKey)) {
                return false;
            }
            TruckProfileKey other = (TruckProfileKey) obj;
            return launch == other.launch && mask == other.mask;
        }

        @Override
        public int hashCode() {
            int h = Integer.hashCode(launch);
            h = 31 * h + Long.hashCode(mask);
            return h;
        }
    }

    private static final class MixedSprProfile {
        final List<RouteOption>[] optionsByEnd;
        boolean truncated;

        @SuppressWarnings("unchecked")
        MixedSprProfile(int n) {
            this.optionsByEnd = new List[n + 1];
            for (int i = 0; i <= n; i++) {
                optionsByEnd[i] = new ArrayList<>();
            }
        }

        void add(int end, RouteOption option) {
            addOption(optionsByEnd[end], option);
        }

        void finish() {
            for (List<RouteOption> options : optionsByEnd) {
                options.sort(Comparator
                        .comparingDouble((RouteOption o) -> -o.latestStart)
                        .thenComparingDouble(o -> o.duration));
            }
        }

        RouteOption bestOption(int end, double latestStartThreshold) {
            RouteOption best = null;
            for (RouteOption option : optionsByEnd[end]) {
                if (option.latestStart + 1e-7 < latestStartThreshold) {
                    break;
                }
                if (best == null || option.duration < best.duration - 1e-9) {
                    best = option;
                }
            }
            return best;
        }
    }

    private static final class TruckProfile {
        final List<RouteOption>[] optionsByEnd;

        @SuppressWarnings("unchecked")
        TruckProfile(int n) {
            this.optionsByEnd = new List[n + 1];
            for (int i = 0; i <= n; i++) {
                optionsByEnd[i] = new ArrayList<>();
            }
        }

        void add(int end, RouteOption option) {
            addOption(optionsByEnd[end], option);
        }

        void finish() {
            for (List<RouteOption> options : optionsByEnd) {
                options.sort(Comparator
                        .comparingDouble((RouteOption o) -> -o.latestStart)
                        .thenComparingDouble(o -> o.duration));
            }
        }
    }

    private static final class TruckState {
        final double duration;
        final double latestStart;

        TruckState(double duration, double latestStart) {
            this.duration = duration;
            this.latestStart = latestStart;
        }
    }

    private static final class PartialSprLabel {
        final int currentIdx;
        final int coveredMask;
        final double time;
        final double latestStart;
        final List<DroneSchedule> witnesses;
        boolean active = true;

        PartialSprLabel(int currentIdx, int coveredMask, double time, double latestStart,
                        List<DroneSchedule> witnesses) {
            this.currentIdx = currentIdx;
            this.coveredMask = coveredMask;
            this.time = time;
            this.latestStart = latestStart;
            this.witnesses = witnesses;
        }
    }

    private static final class RouteOption {
        final double duration;
        final double latestStart;
        final List<DroneSchedule> witnesses;

        RouteOption(double duration, double latestStart, List<DroneSchedule> witnesses) {
            this.duration = duration;
            this.latestStart = latestStart;
            this.witnesses = witnesses;
        }
    }

    private static final class SprScheduleChoice {
        final int localMask;
        final DroneSchedule schedule;

        SprScheduleChoice(int localMask, DroneSchedule schedule) {
            this.localMask = localMask;
            this.schedule = schedule;
        }
    }

    private static long customerBit(int customer) {
        return 1L << (customer - 1);
    }

    private static final class SprEvaluation {
        final boolean dominated;
        final Set<DroneSchedule> witnesses;

        private SprEvaluation(boolean dominated, Set<DroneSchedule> witnesses) {
            this.dominated = dominated;
            this.witnesses = witnesses;
        }

        static SprEvaluation dominated(Set<DroneSchedule> witnesses) {
            return new SprEvaluation(true, witnesses);
        }

        static SprEvaluation notDominated() {
            return new SprEvaluation(false, Set.of());
        }
    }

    private DroneSchedule singleDroneSchedule(int launch, int[] neigh, int mask, double totalDemand) {
        int size = Integer.bitCount(mask);
        Integer[] local = new Integer[size];
        int p = 0;
        for (int b = 0; b < neigh.length; b++) {
            if ((mask & (1 << b)) != 0) {
                int c = neigh[b];
                local[p++] = c;
            }
        }
        if (data.demand[launch] + data.droneEquipmentWeight + totalDemand > data.truckCapacity + 1e-9) {
            return null;
        }
        Arrays.sort(local, Comparator.comparingDouble(c ->
                data.deadline[c] + data.droneService[c] + data.droneTime[c][launch]));
        double completion = 0.0;
        double latest = Double.POSITIVE_INFINITY;
        List<Integer> path = new ArrayList<>();
        int[] customers = new int[size];
        for (int idx = 0; idx < local.length; idx++) {
            int c = local[idx];
            customers[idx] = c;
            path.add(c);
            completion += data.setupTime + data.droneTime[launch][c] + data.droneService[c] + data.droneTime[c][launch];
            double latestForJob = data.deadline[c] + data.droneService[c] + data.droneTime[c][launch] - completion;
            latest = Math.min(latest, latestForJob);
        }
        if (latest + 1e-7 < data.truckTime[0][launch]) {
            return null;
        }
        List<List<Integer>> paths = new ArrayList<>();
        paths.add(path);
        return new DroneSchedule(launch, 1, mask, customers, totalDemand, completion, latest, paths,
                new double[]{completion}, new double[]{latest});
    }

    private void addPareto(List<DroneSchedule> list, DroneSchedule candidate) {
        if (candidate.latestStart + 1e-7 < data.truckTime[0][candidate.launch]) {
            return;
        }
        if (data.demand[candidate.launch] + candidate.droneCount * data.droneEquipmentWeight
                + candidate.demand > data.truckCapacity + 1e-9) {
            return;
        }
        for (DroneSchedule s : list) {
            if (sameResources(s, candidate)) {
                return;
            }
            if (dominates(s, candidate)) {
                return;
            }
        }
        int write = 0;
        int size = list.size();
        for (int read = 0; read < size; read++) {
            DroneSchedule old = list.get(read);
            if (!dominates(candidate, old)) {
                list.set(write++, old);
            }
        }
        for (int i = size - 1; i >= write; i--) {
            list.remove(i);
        }
        list.add(candidate);
    }

    private static boolean sameResources(DroneSchedule a, DroneSchedule b) {
        return Math.abs(a.makespan - b.makespan) <= 1e-9
                && Math.abs(a.latestStart - b.latestStart) <= 1e-9;
    }

    private static boolean dominates(DroneSchedule a, DroneSchedule b) {
        return a.makespan <= b.makespan + 1e-9
                && a.latestStart + 1e-9 >= b.latestStart
                && (a.makespan < b.makespan - 1e-9 || a.latestStart > b.latestStart + 1e-9);
    }

    private void capPareto(List<DroneSchedule> out) {
        if (!config.heuristicMode || config.heuristicP <= 0 || out.size() <= config.heuristicP) {
            return;
        }
        neighborhoodTruncated = true;
        out.sort(Comparator.comparingDouble((DroneSchedule s) -> -s.latestStart)
                .thenComparingDouble(s -> s.makespan));
        Set<String> keepKeys = new HashSet<>();
        List<DroneSchedule> kept = new ArrayList<>();
        for (DroneSchedule s : out) {
            String key = s.makespan + ":" + s.latestStart;
            if (keepKeys.add(key)) {
                kept.add(s);
                if (kept.size() >= config.heuristicP) {
                    break;
                }
            }
        }
        out.clear();
        out.addAll(kept);
    }
}
