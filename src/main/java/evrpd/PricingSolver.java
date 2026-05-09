package evrpd;

import java.util.ArrayList;
import java.util.ArrayDeque;
import java.util.BitSet;
import java.util.Collections;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.PriorityQueue;
import java.util.Set;

final class PricingSolver {
    private final InstanceData data;
    private final DroneScheduleEnumerator schedules;
    private final SolverConfig config;

    PricingSolver(InstanceData data, DroneScheduleEnumerator schedules, SolverConfig config) {
        if (data.n > 63) {
            throw new IllegalArgumentException("Bit-mask pricing supports at most 63 customers; n=" + data.n);
        }
        this.data = data;
        this.schedules = schedules;
        this.config = config;
    }

    PricingResult price(DualValues duals, MasterProblem master, Set<String> existingSignatures,
                        Set<String> forbiddenTruckArcs, Set<String> forbiddenDroneDispatches,
                        Set<String> requiredTruckArcs, Set<String> requiredDroneDispatches) {
        return price(duals, master, existingSignatures, forbiddenTruckArcs, forbiddenDroneDispatches,
                requiredTruckArcs, requiredDroneDispatches, false);
    }

    PricingResult price(DualValues duals, MasterProblem master, Set<String> existingSignatures,
                        Set<String> forbiddenTruckArcs, Set<String> forbiddenDroneDispatches,
                        Set<String> requiredTruckArcs, Set<String> requiredDroneDispatches,
                        boolean proofMode) {
        if (config.useSplitNodePricing) {
            return priceSplit(duals, master, existingSignatures, forbiddenTruckArcs, forbiddenDroneDispatches,
                    requiredTruckArcs, requiredDroneDispatches, proofMode);
        }
        long start = System.currentTimeMillis();
        PricingStats stats = new PricingStats();
        stats.proofMode = proofMode;
        stats.splitBidirectional = config.useSplitBidirectional;
        int maxD = config.effectiveMaxDrones(data);
        int baseCandidateLimit = config.exactMode ? Integer.MAX_VALUE
                : Math.max(config.columnsPerPricing,
                        config.columnsPerPricing * Math.max(1, config.pricingPoolMultiplier));
        int candidateLimit = baseCandidateLimit;
        if (!config.exactMode) {
            boolean useEnumerationPool = (proofMode && config.useProofInspectionPool) || config.useInspectionPool;
            if (useEnumerationPool) {
                candidateLimit = Math.max(candidateLimit, config.inspectionPoolLimit);
            }
        }
        CandidatePool candidatePool = new CandidatePool(candidateLimit);
        ForbiddenContext forbidden = new ForbiddenContext(data.n, forbiddenTruckArcs, forbiddenDroneDispatches);
        RequiredContext required = new RequiredContext(requiredTruckArcs, requiredDroneDispatches);
        Set<String> generatedSignatures = new HashSet<>();

        boolean interrupted = false;
        for (int d = 0; d <= maxD; d++) {
            if (elapsed(start) > config.pricingTimeLimitSeconds) {
                stats.timeInterrupted = true;
                interrupted = true;
                break;
            }
            boolean done = priceForDroneCount(d, duals, master, existingSignatures, start,
                    candidatePool, forbidden, required, generatedSignatures, stats);
            if (!done) {
                interrupted = true;
                break;
            }
        }

        List<RouteColumn> pool = candidatePool.toSortedRoutes();
        stats.candidateRoutes = pool.size();
        stats.neighborhoodTruncated = schedules.hasNeighborhoodTruncation();
        stats.provenNoNegative = pool.isEmpty()
                && !interrupted
                && !stats.timeInterrupted
                && !stats.labelLimitHit
                && !stats.scheduleLimitHit
                && !stats.bucketTrimmed()
                && !stats.neighborhoodTruncated;
        List<RouteColumn> selected;
        if (pool.size() > config.columnsPerPricing) {
            selected = new ArrayList<>(pool.subList(0, config.columnsPerPricing));
        } else {
            selected = new ArrayList<>(pool);
        }
        stats.selectedRoutes = selected.size();
        return new PricingResult(selected, interrupted || stats.timeInterrupted, pool, stats);
    }

    private boolean priceForDroneCount(int d, DualValues duals, MasterProblem master,
                                       Set<String> existingSignatures,
                                       long pricingStart,
                                       CandidatePool candidatePool,
                                       ForbiddenContext forbidden,
                                       RequiredContext required,
                                       Set<String> generatedSignatures,
                                       PricingStats stats) {
        PriorityQueue<Label> queue = new PriorityQueue<>();
        int bucketCount = Math.max(1, config.pricingTimeBuckets);
        int loadBucketCount = Math.max(1, config.splitPricingLoadBuckets);
        double bucketWidth = pricingTimeBucketWidth(bucketCount);
        double loadBucketWidth = pricingLoadBucketWidth(loadBucketCount);
        @SuppressWarnings("unchecked")
        List<Label>[][] buckets = new List[data.n + 1][bucketCount];

        PricingContext context = new PricingContext(data, master, duals, d,
                bucketCount, bucketWidth, loadBucketCount, loadBucketWidth);
        ScheduleBucketProfile scheduleProfile = new ScheduleBucketProfile(d, bucketCount, bucketWidth,
                loadBucketCount, loadBucketWidth, false);
        Label root = Label.root(context);
        queue.add(root);
        bucketList(buckets, 0, 0).add(root);

        int processed = 0;
        while (!queue.isEmpty() && processed < config.labelLimitPerPricing) {
            if (elapsed(pricingStart) > config.pricingTimeLimitSeconds) {
                stats.timeInterrupted = true;
                return false;
            }
            Label label = queue.poll();
            if (!label.active) {
                stats.inactiveLabelsSkipped++;
                continue;
            }
            processed++;
            stats.labelsProcessed++;
            if (!stats.proofMode && shouldStopOnSaturatedPool(candidatePool, pricingStart, stats)) {
                stats.candidatePoolSaturatedStop = true;
                return false;
            }

            if (label.current != 0) {
                double rcComplete = label.reducedCostSoFar + data.truckTime[label.current][0]
                        + context.truckArcTerm(label.current, 0)
                        - duals.vehicle - d * duals.drone + context.branchConstantTerm();
                if (rcComplete < -1e-6) {
                    RouteColumn route = label.toRoute(data, d, label.time + data.truckTime[label.current][0]);
                    rcComplete = master.reducedCost(route, duals);
                    if (rcComplete < -1e-6) {
                        RouteColumn refined = RouteRefiner.refine(data, route);
                        double refinedRc = master.reducedCost(refined, duals);
                        if (refinedRc < rcComplete + 1e-7) {
                            route = refined;
                            rcComplete = refinedRc;
                        }
                        addCandidate(route, rcComplete, existingSignatures, generatedSignatures,
                                forbidden, required, candidatePool, stats);
                    }
                }
            }

            for (int next : context.successors(label.current, label.time, label.load)) {
                long nextBit = customerBit(next);
                if ((label.coveredMask & nextBit) != 0L) {
                    continue;
                }
                if (forbidden.truck(label.current, next)) {
                    continue;
                }
                double arrival = label.time + data.truckTime[label.current][next];
                if (arrival > data.deadline[next] + 1e-7) {
                    continue;
                }
                tryExtend(label, next, arrival, DroneSchedule.EMPTY, d, queue, buckets,
                        bucketCount, bucketWidth, context, forbidden, stats);
                if (d > 0) {
                    int considered = 0;
                    for (DroneSchedule schedule : scheduleProfile.forwardSchedules(next, arrival, label.load)) {
                        if ((label.coveredMask & schedule.customerMask) != 0L
                                || (schedule.customerMask & nextBit) != 0L
                                || forbidden.droneConflict(next, schedule.customerMask)) {
                            continue;
                        }
                        double exactLoad = label.load + data.demand[next] + schedule.demand;
                        if (label.depth == 0) {
                            exactLoad += d * data.droneEquipmentWeight;
                        }
                        if (exactLoad > data.truckCapacity + 1e-7
                                || arrival > schedule.latestStart + 1e-7) {
                            continue;
                        }
                        if (config.maxSchedulesPerExtension >= 0
                                && considered++ >= config.maxSchedulesPerExtension) {
                            stats.scheduleLimitHit = true;
                            break;
                        }
                        tryExtend(label, next, arrival, schedule, d, queue, buckets,
                                bucketCount, bucketWidth, context, forbidden, stats);
                    }
                }
            }
        }
        if (!queue.isEmpty()) {
            stats.labelLimitHit = true;
            return false;
        }
        return true;
    }

    private void addCandidate(RouteColumn route, double reducedCost,
                              Set<String> existingSignatures,
                              Set<String> generatedSignatures,
                              ForbiddenContext forbidden,
                              RequiredContext required,
                              CandidatePool candidatePool,
                              PricingStats stats) {
        stats.negativeRoutesSeen++;
        if (!respectsForbidden(route, forbidden) || !satisfiesRequired(route, required)) {
            return;
        }
        if (existingSignatures.contains(route.signature) || !generatedSignatures.add(route.signature)) {
            stats.duplicateRoutesSkipped++;
            return;
        }
        if (candidatePool.add(route, reducedCost)) {
            stats.poolInsertions++;
        } else {
            stats.poolRejections++;
        }
    }

    private static int latestStartPrefix(List<DroneSchedule> schedules, double arrival) {
        int lo = 0;
        int hi = schedules.size();
        while (lo < hi) {
            int mid = (lo + hi) >>> 1;
            if (schedules.get(mid).latestStart + 1e-7 >= arrival) {
                lo = mid + 1;
            } else {
                hi = mid;
            }
        }
        return lo;
    }

    private void tryExtend(Label label, int next, double arrival, DroneSchedule schedule, int d,
                           PriorityQueue<Label> queue,
                           List<Label>[][] buckets,
                           int bucketCount,
                           double bucketWidth,
                           PricingContext context,
                           ForbiddenContext forbidden,
                           PricingStats stats) {
        if (!schedule.isEmpty() && forbidden.droneConflict(next, schedule.customerMask)) {
            return;
        }
        double load = label.load + data.demand[next] + schedule.demand;
        if (label.depth == 0) {
            load += d * data.droneEquipmentWeight;
        }
        if (load > data.truckCapacity + 1e-7 || arrival > data.deadline[next] + 1e-7
                || arrival > schedule.latestStart + 1e-7) {
            return;
        }
        double dwell = Math.max(data.truckService[next], schedule.makespan);
        double time = arrival + dwell;
        if (time + data.truckTime[next][0] > data.deadline[0] + 1e-7) {
            return;
        }
        long coveredMask = label.coveredMask | customerBit(next);
        long scheduleMask = schedule.customerMask;
        long addedMask = customerBit(next) | scheduleMask;
        int[] nextResidues = label.subsetRowResidues == null ? null : new int[label.subsetRowResidues.length];
        double rc = label.reducedCostSoFar + data.truckTime[label.current][next] + dwell
                - context.customerDual(next)
                + context.truckArcTerm(label.current, next) + context.scheduleTerm(schedule)
                + context.subsetRowTerm(label.coveredMask, addedMask, label, label.current,
                next, schedule, nextResidues);
        if ((coveredMask & scheduleMask) != 0L) {
            return;
        }
        coveredMask |= scheduleMask;
        Label nextLabel = new Label(next, coveredMask, label, schedule, time, load, rc, nextResidues);
        if (isDominated(buckets, nextLabel, bucketCount, bucketWidth)) {
            stats.labelsDominatedOnInsert++;
            return;
        }
        removeDominated(buckets, nextLabel, bucketCount, bucketWidth, stats);
        int bucketIdx = timeBucketIndex(nextLabel.time, bucketWidth, bucketCount);
        List<Label> bucket = bucketList(buckets, next, bucketIdx);
        bucket.add(nextLabel);
        trimBucket(bucket, nextLabel, stats);
        if (nextLabel.active) {
            queue.add(nextLabel);
        }
    }

    private PricingResult priceSplit(DualValues duals, MasterProblem master, Set<String> existingSignatures,
                                     Set<String> forbiddenTruckArcs, Set<String> forbiddenDroneDispatches,
                                     Set<String> requiredTruckArcs, Set<String> requiredDroneDispatches,
                                     boolean proofMode) {
        if ((config.exactMode || !config.useSplitBidirectional) && !config.useSlotBidirectionalPricing) {
            return splitForwardExact(duals, master, existingSignatures,
                    forbiddenTruckArcs, forbiddenDroneDispatches,
                    requiredTruckArcs, requiredDroneDispatches, proofMode);
        }

        PricingResult slotBidirectional = null;
        if (config.useSlotBidirectionalPricing) {
            slotBidirectional = priceSlotBidirectional(duals, master, existingSignatures,
                    forbiddenTruckArcs, forbiddenDroneDispatches,
                    requiredTruckArcs, requiredDroneDispatches, proofMode);
            if (!slotBidirectional.columns.isEmpty()
                    && !slotBidirectional.interrupted
                    && !shouldRefineBidirectional(slotBidirectional)) {
                return slotBidirectional;
            }
            if (proofMode && slotBidirectional.provesNoNegativeColumns()) {
                return slotBidirectional;
            }
            if (proofMode && !slotBidirectional.columns.isEmpty()) {
                return slotBidirectional;
            }
        }

        if (proofMode) {
            return splitForwardExact(duals, master, existingSignatures,
                    forbiddenTruckArcs, forbiddenDroneDispatches,
                    requiredTruckArcs, requiredDroneDispatches, true);
        }

        PricingResult bidirectional = priceSplitInternal(duals, master, existingSignatures,
                forbiddenTruckArcs, forbiddenDroneDispatches,
                requiredTruckArcs, requiredDroneDispatches, false);
        if (slotBidirectional != null && !slotBidirectional.columns.isEmpty()) {
            return mergeSelectedByReducedCost(master, duals, slotBidirectional, bidirectional);
        }
        if (bidirectional.columns.isEmpty()) {
            return splitForwardExact(duals, master, existingSignatures,
                    forbiddenTruckArcs, forbiddenDroneDispatches,
                    requiredTruckArcs, requiredDroneDispatches, false);
        }
        if (shouldRefineBidirectional(bidirectional)) {
            PricingResult forwardPass = splitForwardExact(duals, master, existingSignatures,
                    forbiddenTruckArcs, forbiddenDroneDispatches,
                    requiredTruckArcs, requiredDroneDispatches, false);
            if (!forwardPass.columns.isEmpty()) {
                return mergeSelectedByReducedCost(master, duals, bidirectional, forwardPass);
            }
        }
        return bidirectional;
    }

    private PricingResult splitForwardExact(DualValues duals, MasterProblem master, Set<String> existingSignatures,
                                            Set<String> forbiddenTruckArcs, Set<String> forbiddenDroneDispatches,
                                            Set<String> requiredTruckArcs, Set<String> requiredDroneDispatches,
                                            boolean proofMode) {
        SolverConfig forwardOnly = config.copy();
        forwardOnly.useSplitBidirectional = false;
        PricingSolver fallback = new PricingSolver(data, schedules, forwardOnly);
        return fallback.priceSplitInternal(duals, master, existingSignatures,
                forbiddenTruckArcs, forbiddenDroneDispatches,
                requiredTruckArcs, requiredDroneDispatches, proofMode);
    }

    private boolean shouldRefineBidirectional(PricingResult bidirectional) {
        if (bidirectional == null || bidirectional.stats == null || bidirectional.stats.timeInterrupted) {
            return false;
        }
        int threshold = Math.max(4, Math.min(8, Math.max(1, config.columnsPerPricing / 30)));
        return bidirectional.stats.selectedRoutes <= threshold;
    }

    private PricingResult priceSlotBidirectional(DualValues duals, MasterProblem master,
                                                 Set<String> existingSignatures,
                                                 Set<String> forbiddenTruckArcs,
                                                 Set<String> forbiddenDroneDispatches,
                                                 Set<String> requiredTruckArcs,
                                                 Set<String> requiredDroneDispatches,
                                                 boolean proofMode) {
        long start = System.currentTimeMillis();
        PricingStats stats = new PricingStats();
        stats.proofMode = proofMode;
        stats.splitBidirectional = true;
        stats.slotExpandedBidirectional = true;
        int maxD = config.effectiveMaxDrones(data);
        int baseCandidateLimit = config.exactMode ? Integer.MAX_VALUE
                : Math.max(config.columnsPerPricing,
                config.columnsPerPricing * Math.max(1, config.pricingPoolMultiplier));
        int candidateLimit = baseCandidateLimit;
        if (!config.exactMode) {
            boolean useEnumerationPool = (proofMode && config.useProofInspectionPool) || config.useInspectionPool;
            if (useEnumerationPool) {
                candidateLimit = Math.max(candidateLimit, config.inspectionPoolLimit);
            }
        }
        CandidatePool candidatePool = new CandidatePool(candidateLimit);
        ForbiddenContext forbidden = new ForbiddenContext(data.n, forbiddenTruckArcs, forbiddenDroneDispatches);
        RequiredContext required = new RequiredContext(requiredTruckArcs, requiredDroneDispatches);
        Set<String> generatedSignatures = new HashSet<>();

        boolean interrupted = false;
        double slotTimeLimitSeconds = slotBidirectionalTimeLimitSeconds(proofMode);
        for (int d = 0; d <= maxD; d++) {
            if (elapsed(start) > slotTimeLimitSeconds) {
                stats.timeInterrupted = true;
                interrupted = true;
                break;
            }
            boolean done = priceForDroneCountSlotBidirectional(d, duals, master, existingSignatures,
                    start, slotTimeLimitSeconds, candidatePool, forbidden, required,
                    generatedSignatures, stats);
            if (!done) {
                interrupted = true;
                break;
            }
        }

        List<RouteColumn> pool = candidatePool.toSortedRoutes();
        stats.candidateRoutes = pool.size();
        stats.provenNoNegative = pool.isEmpty()
                && !interrupted
                && !stats.timeInterrupted
                && !stats.labelLimitHit
                && !stats.scheduleLimitHit
                && !stats.bucketTrimmed()
                && !stats.neighborhoodTruncated
                && stats.poolRejections == 0;
        List<RouteColumn> selected = pool.size() > config.columnsPerPricing
                ? new ArrayList<>(pool.subList(0, config.columnsPerPricing))
                : new ArrayList<>(pool);
        stats.selectedRoutes = selected.size();
        return new PricingResult(selected, interrupted || stats.timeInterrupted, pool, stats);
    }

    private double slotBidirectionalTimeLimitSeconds(boolean proofMode) {
        double base = config.pricingTimeLimitSeconds > 0.0 ? config.pricingTimeLimitSeconds : 1.0;
        if (proofMode || config.exactMode) {
            return Math.max(0.1, base);
        }
        double cap = data.n <= 15 ? 2.0 : 1.0;
        return Math.max(0.1, Math.min(base, cap));
    }

    private boolean priceForDroneCountSlotBidirectional(int d, DualValues duals, MasterProblem master,
                                                        Set<String> existingSignatures,
                                                        long pricingStart,
                                                        double pricingTimeLimitSeconds,
                                                        CandidatePool candidatePool,
                                                        ForbiddenContext forbidden,
                                                        RequiredContext required,
                                                        Set<String> generatedSignatures,
                                                        PricingStats stats) {
        int timeBucketCount = Math.max(1, config.pricingTimeBuckets);
        int loadBucketCount = Math.max(1, config.splitPricingLoadBuckets);
        double timeBucketWidth = pricingTimeBucketWidth(timeBucketCount);
        double loadBucketWidth = pricingLoadBucketWidth(loadBucketCount);
        PricingContext context = new PricingContext(data, master, duals, d,
                timeBucketCount, timeBucketWidth, loadBucketCount, loadBucketWidth);

        @SuppressWarnings("unchecked")
        List<SlotForwardLabel>[] forwardBySigma = new List[data.n + 1];
        @SuppressWarnings("unchecked")
        List<SlotBackwardLabel>[] backwardBySigma = new List[data.n + 1];
        for (int i = 0; i <= data.n; i++) {
            forwardBySigma[i] = new ArrayList<>();
            backwardBySigma[i] = new ArrayList<>();
        }

        ArrayDeque<SlotForwardLabel> forwardQueue = new ArrayDeque<>();
        ArrayDeque<SlotBackwardLabel> backwardQueue = new ArrayDeque<>();
        SlotForwardLabel forwardRoot = slotForwardRoot(d, context, forbidden);
        SlotBackwardLabel backwardRoot = slotBackwardRoot(d, context, forbidden);
        forwardBySigma[0].add(forwardRoot);
        backwardBySigma[0].add(backwardRoot);
        forwardQueue.add(forwardRoot);
        backwardQueue.add(backwardRoot);

        double halfTime = data.deadline[0] > 0.0 && data.deadline[0] < 1e8
                ? 0.5 * data.deadline[0]
                : Double.POSITIVE_INFINITY;
        int processed = 0;
        while ((!forwardQueue.isEmpty() || !backwardQueue.isEmpty())
                && processed < config.labelLimitPerPricing) {
            if (!forwardQueue.isEmpty()) {
                if (elapsed(pricingStart) > pricingTimeLimitSeconds) {
                    stats.timeInterrupted = true;
                    return false;
                }
                SlotForwardLabel label = forwardQueue.pollFirst();
                if (!label.active) {
                    stats.inactiveLabelsSkipped++;
                } else {
                    processed++;
                    stats.labelsProcessed++;
                    tryCompleteSlotForward(label, d, duals, master, existingSignatures,
                            generatedSignatures, forbidden, required, candidatePool, stats);
                    if (slotForwardCutoff(label, d) < halfTime - 1e-9) {
                        extendSlotForwardTruck(label, d, forwardQueue, forwardBySigma,
                                context, forbidden, stats);
                        if (d > 0) {
                            extendSlotForwardDrone(label, d, forwardQueue, forwardBySigma,
                                    context, forbidden, stats);
                        }
                    }
                }
            }

            if (!backwardQueue.isEmpty() && processed < config.labelLimitPerPricing) {
                if (elapsed(pricingStart) > pricingTimeLimitSeconds) {
                    stats.timeInterrupted = true;
                    return false;
                }
                SlotBackwardLabel label = backwardQueue.pollFirst();
                if (!label.active) {
                    stats.inactiveLabelsSkipped++;
                } else {
                    processed++;
                    stats.backwardLabelsProcessed++;
                    if (slotBackwardCutoff(label, d) > halfTime + 1e-9) {
                        extendSlotBackwardTruck(label, d, backwardQueue, backwardBySigma,
                                context, forbidden, stats);
                        if (d > 0) {
                            extendSlotBackwardDrone(label, d, backwardQueue, backwardBySigma,
                                    context, forbidden, stats);
                        }
                    }
                }
            }
        }

        joinSlotFrontiers(d, duals, master, existingSignatures, generatedSignatures,
                forbidden, required, candidatePool, stats, forwardBySigma, backwardBySigma);
        if (!forwardQueue.isEmpty() || !backwardQueue.isEmpty()) {
            stats.labelLimitHit = true;
            return false;
        }
        return true;
    }

    private SlotForwardLabel slotForwardRoot(int d, PricingContext context, ForbiddenContext forbidden) {
        double[] pi = new double[d + 1];
        double kappa = data.truckCapacity - d * data.droneEquipmentWeight;
        long omegaTruck = slotForwardTruckMask(0, 0L, 0.0, kappa, forbidden);
        long omegaDrone = d > 0 ? slotForwardDroneMask(0, 0L, 0.0, kappa, d, forbidden) : 0L;
        return new SlotForwardLabel(null, 0, 0, 0, 0, pi, kappa, 0.0,
                0L, omegaTruck, omegaDrone, d);
    }

    private SlotBackwardLabel slotBackwardRoot(int d, PricingContext context, ForbiddenContext forbidden) {
        double[] pi = new double[d + 1];
        java.util.Arrays.fill(pi, data.deadline[0]);
        double[] rho = new double[d + 1];
        double kappa = data.truckCapacity - d * data.droneEquipmentWeight;
        long omegaTruck = slotBackwardTruckMask(0, 0L, data.deadline[0], kappa, forbidden);
        long omegaDrone = d > 0 ? slotBackwardDroneMask(0, 0L, pi, kappa, d, forbidden) : 0L;
        return new SlotBackwardLabel(null, 0, 0, 0, 0, pi, rho, kappa,
                0.0, 0.0, 0L, omegaTruck, omegaDrone);
    }

    private void extendSlotForwardTruck(SlotForwardLabel label, int d,
                                        ArrayDeque<SlotForwardLabel> queue,
                                        List<SlotForwardLabel>[] labelsBySigma,
                                        PricingContext context,
                                        ForbiddenContext forbidden,
                                        PricingStats stats) {
        long candidates = label.omegaTruck;
        while (candidates != 0L) {
            int next = Long.numberOfTrailingZeros(candidates) + 1;
            candidates &= ~customerBit(next);
            if ((label.coveredMask & customerBit(next)) != 0L || forbidden.truck(label.sigma, next)) {
                continue;
            }
            double newKappa = label.kappa - data.demand[next];
            if (newKappa < -1e-9) {
                continue;
            }
            double arrival = label.maxPi + data.truckTime[label.sigma][next];
            if (arrival > data.deadline[next] + 1e-7) {
                continue;
            }
            double[] newPi = new double[d + 1];
            newPi[0] = arrival + data.truckService[next];
            for (int i = 1; i <= d; i++) {
                newPi[i] = arrival;
            }
            long newMask = label.coveredMask | customerBit(next);
            double maxPi = maxOf(newPi);
            double minDronePi = d > 0 ? minDronePi(newPi, d) : Double.POSITIVE_INFINITY;
            long omegaTruck = slotForwardTruckMask(next, newMask, maxPi, newKappa, forbidden);
            long omegaDrone = d > 0 ? slotForwardDroneMask(next, newMask, minDronePi, newKappa, d, forbidden) : 0L;
            double newCredit = label.credit + context.customerDual(next) - context.truckArcTerm(label.sigma, next);
            SlotForwardLabel nextLabel = new SlotForwardLabel(label, 1, next, 0,
                    next, newPi, newKappa, newCredit, newMask, omegaTruck, omegaDrone, d);
            tryAddSlotForward(nextLabel, labelsBySigma[next], queue, d, stats);
        }
    }

    private void extendSlotForwardDrone(SlotForwardLabel label, int d,
                                        ArrayDeque<SlotForwardLabel> queue,
                                        List<SlotForwardLabel>[] labelsBySigma,
                                        PricingContext context,
                                        ForbiddenContext forbidden,
                                        PricingStats stats) {
        if (d <= 0 || label.sigma == 0) {
            return;
        }
        long candidates = label.omegaDrone;
        while (candidates != 0L) {
            int customer = Long.numberOfTrailingZeros(candidates) + 1;
            candidates &= ~customerBit(customer);
            long bit = customerBit(customer);
            if ((label.coveredMask & bit) != 0L || forbidden.droneConflict(label.sigma, bit)) {
                continue;
            }
            double newKappa = label.kappa - data.demand[customer];
            if (newKappa < -1e-9 || !data.droneReachable[label.sigma][customer]) {
                continue;
            }
            int slot = minDroneSlot(label.pi, d);
            double slotReady = label.pi[slot];
            double customerArrival = slotReady + data.setupTime + data.droneTime[label.sigma][customer];
            if (customerArrival > data.deadline[customer] + 1e-7) {
                continue;
            }
            double[] newPi = java.util.Arrays.copyOf(label.pi, label.pi.length);
            newPi[slot] = slotReady + data.setupTime + data.droneTime[label.sigma][customer]
                    + data.droneService[customer] + data.droneTime[customer][label.sigma];
            long newMask = label.coveredMask | bit;
            double maxPi = maxOf(newPi);
            double minDronePi = minDronePi(newPi, d);
            long omegaTruck = slotForwardTruckMaskFromCandidates(label.sigma, label.omegaTruck & ~bit,
                    newMask, maxPi, newKappa, forbidden);
            long omegaDrone = slotForwardDroneMaskFromCandidates(label.sigma, label.omegaDrone & ~bit,
                    newMask, minDronePi, newKappa, d, forbidden);
            double newCredit = label.credit + context.droneCustomerCredit(label.sigma, customer);
            SlotForwardLabel nextLabel = new SlotForwardLabel(label, 2, customer, slot,
                    label.sigma, newPi, newKappa, newCredit, newMask, omegaTruck, omegaDrone, d);
            tryAddSlotForward(nextLabel, labelsBySigma[label.sigma], queue, d, stats);
        }
    }

    private void extendSlotBackwardTruck(SlotBackwardLabel label, int d,
                                         ArrayDeque<SlotBackwardLabel> queue,
                                         List<SlotBackwardLabel>[] labelsBySigma,
                                         PricingContext context,
                                         ForbiddenContext forbidden,
                                         PricingStats stats) {
        long candidates = label.omegaTruck;
        while (candidates != 0L) {
            int prev = Long.numberOfTrailingZeros(candidates) + 1;
            candidates &= ~customerBit(prev);
            if ((label.coveredMask & customerBit(prev)) != 0L || forbidden.truck(prev, label.sigma)) {
                continue;
            }
            double newKappa = label.kappa - data.demand[prev];
            if (newKappa < -1e-9) {
                continue;
            }
            double available = label.minPi - data.truckTime[prev][label.sigma] - data.truckService[prev];
            if (available < data.truckTime[0][prev] - 1e-9) {
                continue;
            }
            double[] newPi = new double[d + 1];
            newPi[0] = Math.min(available, data.deadline[prev]);
            for (int i = 1; i <= d; i++) {
                newPi[i] = label.minPi - data.truckTime[prev][label.sigma];
            }
            if (newPi[0] < -1e-9) {
                continue;
            }
            double[] newRho = new double[d + 1];
            newRho[0] = data.truckService[prev];
            long newMask = label.coveredMask | customerBit(prev);
            double newMinPi = minOf(newPi);
            long omegaTruck = slotBackwardTruckMask(prev, newMask, newMinPi, newKappa, forbidden);
            long omegaDrone = d > 0 ? slotBackwardDroneMask(prev, newMask, newPi, newKappa, d, forbidden) : 0L;
            double newCredit = label.credit + context.customerDual(prev) - context.truckArcTerm(prev, label.sigma);
            double newTail = maxOf(label.rho) + data.truckTime[prev][label.sigma] + label.durationTail;
            SlotBackwardLabel next = new SlotBackwardLabel(label, 1, prev, 0,
                    prev, newPi, newRho, newKappa, newCredit, newTail, newMask, omegaTruck, omegaDrone);
            tryAddSlotBackward(next, labelsBySigma[prev], queue, d, stats);
        }
    }

    private void extendSlotBackwardDrone(SlotBackwardLabel label, int d,
                                         ArrayDeque<SlotBackwardLabel> queue,
                                         List<SlotBackwardLabel>[] labelsBySigma,
                                         PricingContext context,
                                         ForbiddenContext forbidden,
                                         PricingStats stats) {
        if (d <= 0 || label.sigma == 0) {
            return;
        }
        long candidates = label.omegaDrone;
        while (candidates != 0L) {
            int customer = Long.numberOfTrailingZeros(candidates) + 1;
            candidates &= ~customerBit(customer);
            long bit = customerBit(customer);
            if ((label.coveredMask & bit) != 0L || forbidden.droneConflict(label.sigma, bit)
                    || !data.droneReachable[label.sigma][customer]) {
                continue;
            }
            double newKappa = label.kappa - data.demand[customer];
            if (newKappa < -1e-9) {
                continue;
            }
            int slot = bestBackwardDroneSlot(label, customer, d);
            if (slot <= 0) {
                continue;
            }
            double latestLaunch = backwardDroneLatestLaunch(label, customer, slot);
            double[] newPi = java.util.Arrays.copyOf(label.pi, label.pi.length);
            newPi[slot] = latestLaunch;
            double[] newRho = java.util.Arrays.copyOf(label.rho, label.rho.length);
            newRho[slot] += data.setupTime + data.droneTime[label.sigma][customer]
                    + data.droneService[customer] + data.droneTime[customer][label.sigma];
            long newMask = label.coveredMask | bit;
            double newMinPi = minOf(newPi);
            long omegaTruck = slotBackwardTruckMaskFromCandidates(label.sigma, label.omegaTruck & ~bit,
                    newMask, newMinPi, newKappa, forbidden);
            long omegaDrone = slotBackwardDroneMaskFromCandidates(label.sigma, label.omegaDrone & ~bit,
                    newMask, newPi, newKappa, d, forbidden);
            double newCredit = label.credit + context.droneCustomerCredit(label.sigma, customer);
            SlotBackwardLabel next = new SlotBackwardLabel(label, 2, customer, slot,
                    label.sigma, newPi, newRho, newKappa, newCredit, label.durationTail,
                    newMask, omegaTruck, omegaDrone);
            tryAddSlotBackward(next, labelsBySigma[label.sigma], queue, d, stats);
        }
    }

    private void tryCompleteSlotForward(SlotForwardLabel label, int d, DualValues duals, MasterProblem master,
                                        Set<String> existingSignatures, Set<String> generatedSignatures,
                                        ForbiddenContext forbidden, RequiredContext required,
                                        CandidatePool candidatePool, PricingStats stats) {
        if (label.sigma == 0 || label.maxPi + data.truckTime[label.sigma][0] > data.deadline[0] + 1e-7) {
            return;
        }
        RouteColumn route = buildSlotForwardRoute(label, d);
        if (route == null) {
            return;
        }
        double rc = master.reducedCost(route, duals);
        if (rc < -1e-6) {
            RouteColumn refined = RouteRefiner.refine(data, route);
            double refinedRc = master.reducedCost(refined, duals);
            if (refinedRc < rc + 1e-7) {
                route = refined;
                rc = refinedRc;
            }
            addCandidate(route, rc, existingSignatures, generatedSignatures,
                    forbidden, required, candidatePool, stats);
        }
    }

    private long slotForwardTruckMask(int sigma, long coveredMask, double maxPi,
                                      double kappa, ForbiddenContext forbidden) {
        return slotForwardTruckMaskFromCandidates(sigma, allCustomerMask(), coveredMask, maxPi, kappa, forbidden);
    }

    private long slotForwardTruckMaskFromCandidates(int sigma, long candidates, long coveredMask,
                                                    double maxPi, double kappa,
                                                    ForbiddenContext forbidden) {
        long mask = 0L;
        candidates &= allCustomerMask() & ~coveredMask;
        while (candidates != 0L) {
            int customer = Long.numberOfTrailingZeros(candidates) + 1;
            long bit = customerBit(customer);
            candidates &= ~bit;
            if (forbidden.truck(sigma, customer)) {
                continue;
            }
            if (kappa - data.demand[customer] < -1e-9) {
                continue;
            }
            if (sigma != 0 && !data.truckArcPossible[sigma][customer]) {
                continue;
            }
            double arrival = maxPi + data.truckTime[sigma][customer];
            if (arrival > data.deadline[customer] + 1e-7) {
                continue;
            }
            if (arrival + data.truckService[customer] + data.truckTime[customer][0] > data.deadline[0] + 1e-7) {
                continue;
            }
            mask |= bit;
        }
        return mask;
    }

    private long slotForwardDroneMask(int sigma, long coveredMask, double minDronePi,
                                      double kappa, int d, ForbiddenContext forbidden) {
        return slotForwardDroneMaskFromCandidates(sigma, allCustomerMask(), coveredMask,
                minDronePi, kappa, d, forbidden);
    }

    private long slotForwardDroneMaskFromCandidates(int sigma, long candidates, long coveredMask,
                                                    double minDronePi, double kappa, int d,
                                                    ForbiddenContext forbidden) {
        if (d <= 0 || sigma == 0 || !data.launchAllowed[sigma]) {
            return 0L;
        }
        long mask = 0L;
        candidates &= allCustomerMask() & ~coveredMask;
        while (candidates != 0L) {
            int customer = Long.numberOfTrailingZeros(candidates) + 1;
            long bit = customerBit(customer);
            candidates &= ~bit;
            if (forbidden.droneConflict(sigma, bit) || !data.droneReachable[sigma][customer]) {
                continue;
            }
            if (kappa - data.demand[customer] < -1e-9) {
                continue;
            }
            double arrival = minDronePi + data.setupTime + data.droneTime[sigma][customer];
            if (arrival <= data.deadline[customer] + 1e-7) {
                mask |= bit;
            }
        }
        return mask;
    }

    private long slotBackwardTruckMask(int sigma, long coveredMask, double minPi,
                                       double kappa, ForbiddenContext forbidden) {
        return slotBackwardTruckMaskFromCandidates(sigma, allCustomerMask(), coveredMask, minPi, kappa, forbidden);
    }

    private long slotBackwardTruckMaskFromCandidates(int sigma, long candidates, long coveredMask,
                                                     double minPi, double kappa,
                                                     ForbiddenContext forbidden) {
        long mask = 0L;
        candidates &= allCustomerMask() & ~coveredMask;
        while (candidates != 0L) {
            int customer = Long.numberOfTrailingZeros(candidates) + 1;
            long bit = customerBit(customer);
            candidates &= ~bit;
            if (forbidden.truck(customer, sigma)) {
                continue;
            }
            if (kappa - data.demand[customer] < -1e-9) {
                continue;
            }
            if (sigma != 0 && !data.truckArcPossible[customer][sigma]) {
                continue;
            }
            double latestArrival = minPi - data.truckTime[customer][sigma] - data.truckService[customer];
            if (latestArrival + 1e-9 < data.truckTime[0][customer]) {
                continue;
            }
            mask |= bit;
        }
        return mask;
    }

    private long slotBackwardDroneMask(int sigma, long coveredMask, double[] pi,
                                       double kappa, int d, ForbiddenContext forbidden) {
        return slotBackwardDroneMaskFromCandidates(sigma, allCustomerMask(), coveredMask,
                pi, kappa, d, forbidden);
    }

    private long slotBackwardDroneMaskFromCandidates(int sigma, long candidates, long coveredMask,
                                                     double[] pi, double kappa, int d,
                                                     ForbiddenContext forbidden) {
        if (d <= 0 || sigma == 0 || !data.launchAllowed[sigma]) {
            return 0L;
        }
        long mask = 0L;
        candidates &= allCustomerMask() & ~coveredMask;
        while (candidates != 0L) {
            int customer = Long.numberOfTrailingZeros(candidates) + 1;
            long bit = customerBit(customer);
            candidates &= ~bit;
            if (forbidden.droneConflict(sigma, bit) || !data.droneReachable[sigma][customer]) {
                continue;
            }
            if (kappa - data.demand[customer] < -1e-9) {
                continue;
            }
            boolean feasible = false;
            for (int slot = 1; slot <= d; slot++) {
                double latestLaunch = backwardDroneLatestLaunch(pi, sigma, customer, slot);
                if (latestLaunch >= -1e-9) {
                    feasible = true;
                    break;
                }
            }
            if (feasible) {
                mask |= bit;
            }
        }
        return mask;
    }

    private long allCustomerMask() {
        return data.n >= 63 ? Long.MAX_VALUE : (1L << data.n) - 1L;
    }

    private int bestBackwardDroneSlot(SlotBackwardLabel label, int customer, int d) {
        int bestSlot = -1;
        double bestLatest = Double.NEGATIVE_INFINITY;
        for (int slot = 1; slot <= d; slot++) {
            double latestLaunch = backwardDroneLatestLaunch(label, customer, slot);
            if (latestLaunch >= -1e-9 && latestLaunch > bestLatest) {
                bestLatest = latestLaunch;
                bestSlot = slot;
            }
        }
        return bestSlot;
    }

    private double backwardDroneLatestLaunch(SlotBackwardLabel label, int customer, int slot) {
        return backwardDroneLatestLaunch(label.pi, label.sigma, customer, slot);
    }

    private double backwardDroneLatestLaunch(double[] pi, int sigma, int customer, int slot) {
        return Math.min(pi[slot] - data.droneTime[customer][sigma] - data.droneService[customer],
                data.deadline[customer]) - data.droneTime[sigma][customer] - data.setupTime;
    }

    private boolean tryAddSlotForward(SlotForwardLabel candidate, List<SlotForwardLabel> bucket,
                                      ArrayDeque<SlotForwardLabel> queue, int d, PricingStats stats) {
        for (SlotForwardLabel old : bucket) {
            if (old.active && dominatesSlotForward(old, candidate, d)) {
                stats.labelsDominatedOnInsert++;
                return false;
            }
        }
        int write = 0;
        int size = bucket.size();
        for (int read = 0; read < size; read++) {
            SlotForwardLabel old = bucket.get(read);
            if (old.active && dominatesSlotForward(candidate, old, d)) {
                old.active = false;
                stats.labelsRemovedByDominance++;
            } else {
                bucket.set(write++, old);
            }
        }
        for (int i = size - 1; i >= write; i--) {
            bucket.remove(i);
        }
        bucket.add(candidate);
        queue.add(candidate);
        return true;
    }

    private boolean tryAddSlotBackward(SlotBackwardLabel candidate, List<SlotBackwardLabel> bucket,
                                       ArrayDeque<SlotBackwardLabel> queue, int d, PricingStats stats) {
        for (SlotBackwardLabel old : bucket) {
            if (old.active && dominatesSlotBackward(old, candidate, d)) {
                stats.labelsDominatedOnInsert++;
                return false;
            }
        }
        int write = 0;
        int size = bucket.size();
        for (int read = 0; read < size; read++) {
            SlotBackwardLabel old = bucket.get(read);
            if (old.active && dominatesSlotBackward(candidate, old, d)) {
                old.active = false;
                stats.labelsRemovedByDominance++;
            } else {
                bucket.set(write++, old);
            }
        }
        for (int i = size - 1; i >= write; i--) {
            bucket.remove(i);
        }
        bucket.add(candidate);
        queue.add(candidate);
        return true;
    }

    private boolean dominatesSlotForward(SlotForwardLabel a, SlotForwardLabel b, int d) {
        if (a.sigma != b.sigma || a.kappa + 1e-9 < b.kappa) {
            return false;
        }
        if ((a.coveredMask & ~b.coveredMask) != 0L) {
            return false;
        }
        if ((a.omegaTruck & b.omegaTruck) != b.omegaTruck
                || (a.omegaDrone & b.omegaDrone) != b.omegaDrone) {
            return false;
        }
        double diffCredit = a.credit - b.credit;
        if (a.pi[0] - b.pi[0] > diffCredit + 1e-9) {
            return false;
        }
        if (d > 0) {
            double[] api = a.sortedDronePi();
            double[] bpi = b.sortedDronePi();
            for (int i = 0; i < d; i++) {
                if (api[i] - bpi[i] > diffCredit + 1e-9) {
                    return false;
                }
            }
        }
        return true;
    }

    private boolean dominatesSlotBackward(SlotBackwardLabel a, SlotBackwardLabel b, int d) {
        if (a.sigma != b.sigma || a.kappa + 1e-9 < b.kappa) {
            return false;
        }
        if ((a.coveredMask & ~b.coveredMask) != 0L) {
            return false;
        }
        if ((a.omegaTruck & b.omegaTruck) != b.omegaTruck
                || (a.omegaDrone & b.omegaDrone) != b.omegaDrone) {
            return false;
        }
        for (int i = 0; i <= d; i++) {
            if (a.pi[i] + 1e-9 < b.pi[i]) {
                return false;
            }
        }
        double adjA = a.durationTail - a.credit;
        double adjB = b.durationTail - b.credit;
        for (int i = 0; i <= d; i++) {
            if (a.rho[i] + adjA > b.rho[i] + adjB + 1e-9) {
                return false;
            }
        }
        return true;
    }

    private double slotForwardCutoff(SlotForwardLabel label, int d) {
        if (d > 0) {
            return label.minDronePi;
        }
        return label.sigma == 0 ? 0.0 : Math.max(0.0, label.pi[0] - data.truckService[label.sigma]);
    }

    private double slotBackwardCutoff(SlotBackwardLabel label, int d) {
        return d > 0 ? minDronePi(label.pi, d) : label.pi[0];
    }

    private static int minDroneSlot(double[] pi, int d) {
        int best = 1;
        double value = pi[1];
        for (int i = 2; i <= d; i++) {
            if (pi[i] < value) {
                value = pi[i];
                best = i;
            }
        }
        return best;
    }

    private static double minDronePi(double[] pi, int d) {
        double value = pi[1];
        for (int i = 2; i <= d; i++) {
            value = Math.min(value, pi[i]);
        }
        return value;
    }

    private static double maxOf(double[] values) {
        double max = values[0];
        for (int i = 1; i < values.length; i++) {
            max = Math.max(max, values[i]);
        }
        return max;
    }

    private static double minOf(double[] values) {
        double min = values[0];
        for (int i = 1; i < values.length; i++) {
            min = Math.min(min, values[i]);
        }
        return min;
    }

    private static double[] sortedCopy(double[] values) {
        double[] out = java.util.Arrays.copyOf(values, values.length);
        sortSmall(out);
        return out;
    }

    private static void sortSmall(double[] values) {
        if (values.length <= 8) {
            for (int i = 1; i < values.length; i++) {
                double value = values[i];
                int j = i - 1;
                while (j >= 0 && values[j] > value) {
                    values[j + 1] = values[j];
                    j--;
                }
                values[j + 1] = value;
            }
        } else {
            java.util.Arrays.sort(values);
        }
    }

    private void joinSlotFrontiers(int d, DualValues duals, MasterProblem master,
                                   Set<String> existingSignatures, Set<String> generatedSignatures,
                                   ForbiddenContext forbidden, RequiredContext required,
                                   CandidatePool candidatePool, PricingStats stats,
                                   List<SlotForwardLabel>[] forwardBySigma,
                                   List<SlotBackwardLabel>[] backwardBySigma) {
        for (int sigma = 1; sigma <= data.n; sigma++) {
            List<SlotForwardLabel> forward = forwardBySigma[sigma];
            List<SlotBackwardLabel> backward = backwardBySigma[sigma];
            if (forward == null || backward == null || forward.isEmpty() || backward.isEmpty()) {
                continue;
            }
            for (SlotForwardLabel fwd : forward) {
                if (!fwd.active) {
                    continue;
                }
                for (SlotBackwardLabel bwd : backward) {
                    if (!bwd.active || !compatibleSlotJoin(fwd, bwd, d)) {
                        continue;
                    }
                    RouteColumn route = joinSlotLabels(fwd, bwd, d);
                    if (route == null) {
                        continue;
                    }
                    double rc = master.reducedCost(route, duals);
                    if (rc < -1e-6) {
                        RouteColumn refined = RouteRefiner.refine(data, route);
                        double refinedRc = master.reducedCost(refined, duals);
                        if (refinedRc < rc + 1e-7) {
                            route = refined;
                            rc = refinedRc;
                        }
                        addCandidate(route, rc, existingSignatures, generatedSignatures,
                                forbidden, required, candidatePool, stats);
                    }
                }
            }
        }
    }

    private boolean compatibleSlotJoin(SlotForwardLabel forward, SlotBackwardLabel backward, int d) {
        if (forward.sigma != backward.sigma) {
            return false;
        }
        for (int i = 0; i <= d; i++) {
            if (forward.pi[i] > backward.pi[i] + 1e-9) {
                return false;
            }
        }
        double capacityCheck = forward.kappa + backward.kappa + data.demand[forward.sigma]
                + d * data.droneEquipmentWeight;
        if (capacityCheck < data.truckCapacity - 1e-9) {
            return false;
        }
        long allowedOverlap = customerBit(forward.sigma);
        return ((forward.coveredMask & backward.coveredMask) & ~allowedOverlap) == 0L;
    }

    private RouteColumn buildSlotForwardRoute(SlotForwardLabel label, int d) {
        List<Integer> stops = reconstructSlotForwardStops(label);
        stops.add(0);
        List<DroneSchedule> scheduleList = schedulesFromSlotPaths(reconstructSlotForwardDronePaths(label), d);
        if (scheduleList == null) {
            return null;
        }
        return InitialColumns.makeRoute(data, stops, scheduleList, d);
    }

    private RouteColumn joinSlotLabels(SlotForwardLabel forward, SlotBackwardLabel backward, int d) {
        List<Integer> stops = reconstructSlotForwardStops(forward);
        List<Integer> suffix = reconstructSlotBackwardStops(backward);
        if (suffix.size() > 1) {
            stops.addAll(suffix.subList(1, suffix.size()));
        }
        Map<Integer, List<List<Integer>>> paths = reconstructSlotForwardDronePaths(forward);
        Map<Integer, List<List<Integer>>> backwardPaths = reconstructSlotBackwardDronePaths(backward);
        if (d > 0) {
            int[][] pairs = pairSlotDroneRoutes(forward, backward, d);
            if (pairs == null) {
                return null;
            }
            mergeSlotDronePaths(paths, backwardPaths, forward.sigma, pairs, d);
        } else {
            mergeSlotDronePaths(paths, backwardPaths, forward.sigma, null, d);
        }
        List<DroneSchedule> scheduleList = schedulesFromSlotPaths(paths, d);
        if (scheduleList == null) {
            return null;
        }
        return InitialColumns.makeRoute(data, stops, scheduleList, d);
    }

    private List<Integer> reconstructSlotForwardStops(SlotForwardLabel label) {
        List<SlotForwardLabel> chain = new ArrayList<>();
        SlotForwardLabel cursor = label;
        while (cursor != null) {
            chain.add(cursor);
            cursor = cursor.parent;
        }
        Collections.reverse(chain);
        List<Integer> stops = new ArrayList<>();
        stops.add(0);
        for (SlotForwardLabel state : chain) {
            if (state.extType == 1 && state.extNode != 0) {
                stops.add(state.extNode);
            }
        }
        return stops;
    }

    private List<Integer> reconstructSlotBackwardStops(SlotBackwardLabel label) {
        List<Integer> stops = new ArrayList<>();
        SlotBackwardLabel cursor = label;
        while (cursor != null) {
            if (cursor.extType == 1 || cursor.extType == 0) {
                stops.add(cursor.extNode);
            }
            cursor = cursor.parent;
        }
        if (stops.isEmpty() || stops.get(stops.size() - 1) != 0) {
            stops.add(0);
        }
        return stops;
    }

    private Map<Integer, List<List<Integer>>> reconstructSlotForwardDronePaths(SlotForwardLabel label) {
        List<SlotForwardLabel> chain = new ArrayList<>();
        SlotForwardLabel cursor = label;
        while (cursor != null) {
            chain.add(cursor);
            cursor = cursor.parent;
        }
        Collections.reverse(chain);
        Map<Integer, List<List<Integer>>> paths = new HashMap<>();
        for (SlotForwardLabel state : chain) {
            if (state.extType == 2) {
                ensureSlotPaths(paths, state.sigma, state.slotCount)
                        .get(state.extDroneIdx - 1).add(state.extNode);
            }
        }
        return paths;
    }

    private Map<Integer, List<List<Integer>>> reconstructSlotBackwardDronePaths(SlotBackwardLabel label) {
        Map<Integer, List<List<Integer>>> paths = new HashMap<>();
        SlotBackwardLabel cursor = label;
        while (cursor != null) {
            if (cursor.extType == 2) {
                ensureSlotPaths(paths, cursor.sigma, cursor.slotCount())
                        .get(cursor.extDroneIdx - 1).add(cursor.extNode);
            }
            cursor = cursor.parent;
        }
        return paths;
    }

    private List<List<Integer>> ensureSlotPaths(Map<Integer, List<List<Integer>>> paths, int launch, int d) {
        return paths.computeIfAbsent(launch, key -> {
            List<List<Integer>> out = new ArrayList<>();
            for (int i = 0; i < d; i++) {
                out.add(new ArrayList<>());
            }
            return out;
        });
    }

    private int[][] pairSlotDroneRoutes(SlotForwardLabel forward, SlotBackwardLabel backward, int d) {
        Integer[] fIdx = new Integer[d];
        Integer[] bIdx = new Integer[d];
        for (int i = 0; i < d; i++) {
            fIdx[i] = i + 1;
            bIdx[i] = i + 1;
        }
        java.util.Arrays.sort(fIdx, (a, b) -> Double.compare(forward.pi[b], forward.pi[a]));
        java.util.Arrays.sort(bIdx, Comparator.comparingDouble(a -> backward.rho[a]));
        int[][] pairs = new int[d][2];
        boolean[] used = new boolean[d + 1];
        for (int i = 0; i < d; i++) {
            int f = fIdx[i];
            int chosen = -1;
            for (int b : bIdx) {
                if (!used[b] && forward.pi[f] <= backward.pi[b] + 1e-9) {
                    chosen = b;
                    break;
                }
            }
            if (chosen <= 0) {
                return null;
            }
            used[chosen] = true;
            pairs[i][0] = f;
            pairs[i][1] = chosen;
        }
        return pairs;
    }

    private void mergeSlotDronePaths(Map<Integer, List<List<Integer>>> forwardPaths,
                                     Map<Integer, List<List<Integer>>> backwardPaths,
                                     int sigma, int[][] pairs, int d) {
        for (Map.Entry<Integer, List<List<Integer>>> entry : backwardPaths.entrySet()) {
            int launch = entry.getKey();
            List<List<Integer>> bPaths = entry.getValue();
            List<List<Integer>> target = ensureSlotPaths(forwardPaths, launch, d);
            if (launch == sigma && pairs != null) {
                for (int[] pair : pairs) {
                    target.get(pair[0] - 1).addAll(bPaths.get(pair[1] - 1));
                }
            } else {
                for (int i = 0; i < Math.min(target.size(), bPaths.size()); i++) {
                    target.get(i).addAll(bPaths.get(i));
                }
            }
        }
    }

    private List<DroneSchedule> schedulesFromSlotPaths(Map<Integer, List<List<Integer>>> pathsByLaunch, int d) {
        List<DroneSchedule> out = new ArrayList<>();
        for (Map.Entry<Integer, List<List<Integer>>> entry : pathsByLaunch.entrySet()) {
            DroneSchedule schedule = scheduleFromSlotPaths(entry.getKey(), entry.getValue(), d);
            if (schedule == null) {
                return null;
            }
            if (!schedule.isEmpty()) {
                out.add(schedule);
            }
        }
        out.sort(Comparator.comparingInt(s -> s.launch));
        return out;
    }

    private DroneSchedule scheduleFromSlotPaths(int launch, List<List<Integer>> slotPaths, int d) {
        List<List<Integer>> nonEmpty = new ArrayList<>();
        List<Integer> customerList = new ArrayList<>();
        List<Double> durations = new ArrayList<>();
        List<Double> latestStarts = new ArrayList<>();
        double demand = 0.0;
        double makespan = 0.0;
        double latest = Double.POSITIVE_INFINITY;
        long seen = 0L;
        for (List<Integer> path : slotPaths) {
            if (path.isEmpty()) {
                continue;
            }
            double duration = 0.0;
            double pathLatest = Double.POSITIVE_INFINITY;
            List<Integer> copy = new ArrayList<>();
            for (int customer : path) {
                long bit = customerBit(customer);
                if ((seen & bit) != 0L || !data.droneReachable[launch][customer]) {
                    return null;
                }
                seen |= bit;
                copy.add(customer);
                customerList.add(customer);
                demand += data.demand[customer];
                duration += data.setupTime + data.droneTime[launch][customer]
                        + data.droneService[customer] + data.droneTime[customer][launch];
                double latestForJob = data.deadline[customer] + data.droneService[customer]
                        + data.droneTime[customer][launch] - duration;
                pathLatest = Math.min(pathLatest, latestForJob);
            }
            if (pathLatest + 1e-7 < data.truckTime[0][launch]) {
                return null;
            }
            makespan = Math.max(makespan, duration);
            latest = Math.min(latest, pathLatest);
            nonEmpty.add(copy);
            durations.add(duration);
            latestStarts.add(pathLatest);
        }
        if (nonEmpty.isEmpty()) {
            return DroneSchedule.EMPTY;
        }
        if (nonEmpty.size() > d) {
            return null;
        }
        int[] customers = new int[customerList.size()];
        for (int i = 0; i < customerList.size(); i++) {
            customers[i] = customerList.get(i);
        }
        double[] pathDurations = new double[durations.size()];
        double[] pathLatestStarts = new double[latestStarts.size()];
        for (int i = 0; i < durations.size(); i++) {
            pathDurations[i] = durations.get(i);
            pathLatestStarts[i] = latestStarts.get(i);
        }
        if (data.demand[launch] + nonEmpty.size() * data.droneEquipmentWeight + demand
                > data.truckCapacity + 1e-9) {
            return null;
        }
        return new DroneSchedule(launch, nonEmpty.size(), 0, customers, demand,
                makespan, latest, nonEmpty, pathDurations, pathLatestStarts);
    }

    private PricingResult priceSplitInternal(DualValues duals, MasterProblem master, Set<String> existingSignatures,
                                             Set<String> forbiddenTruckArcs, Set<String> forbiddenDroneDispatches,
                                             Set<String> requiredTruckArcs, Set<String> requiredDroneDispatches,
                                             boolean proofMode) {
        long start = System.currentTimeMillis();
        PricingStats stats = new PricingStats();
        stats.proofMode = proofMode;
        stats.splitBidirectional = config.useSplitBidirectional;
        int maxD = config.effectiveMaxDrones(data);
        int baseCandidateLimit = config.exactMode ? Integer.MAX_VALUE
                : Math.max(config.columnsPerPricing,
                config.columnsPerPricing * Math.max(1, config.pricingPoolMultiplier));
        int candidateLimit = baseCandidateLimit;
        if (!config.exactMode) {
            boolean useEnumerationPool = (proofMode && config.useProofInspectionPool) || config.useInspectionPool;
            if (useEnumerationPool) {
                candidateLimit = Math.max(candidateLimit, config.inspectionPoolLimit);
            }
        }
        CandidatePool candidatePool = new CandidatePool(candidateLimit);
        ForbiddenContext forbidden = new ForbiddenContext(data.n, forbiddenTruckArcs, forbiddenDroneDispatches);
        RequiredContext required = new RequiredContext(requiredTruckArcs, requiredDroneDispatches);
        Set<String> generatedSignatures = new HashSet<>();

        boolean interrupted = false;
        for (int d = 0; d <= maxD; d++) {
            if (elapsed(start) > config.pricingTimeLimitSeconds) {
                stats.timeInterrupted = true;
                interrupted = true;
                break;
            }
            boolean done = priceForDroneCountSplit(d, duals, master, existingSignatures, start,
                    candidatePool, forbidden, required, generatedSignatures, stats);
            if (!done) {
                interrupted = true;
                break;
            }
        }

        List<RouteColumn> pool = candidatePool.toSortedRoutes();
        stats.candidateRoutes = pool.size();
        stats.neighborhoodTruncated = schedules.hasNeighborhoodTruncation();
        stats.provenNoNegative = pool.isEmpty()
                && !interrupted
                && !stats.timeInterrupted
                && !stats.labelLimitHit
                && !stats.scheduleLimitHit
                && !stats.bucketTrimmed()
                && !stats.neighborhoodTruncated;
        List<RouteColumn> selected;
        if (pool.size() > config.columnsPerPricing) {
            selected = new ArrayList<>(pool.subList(0, config.columnsPerPricing));
        } else {
            selected = new ArrayList<>(pool);
        }
        stats.selectedRoutes = selected.size();
        return new PricingResult(selected, interrupted || stats.timeInterrupted, pool, stats);
    }

    private PricingResult mergeSelectedByReducedCost(MasterProblem master, DualValues duals,
                                                     PricingResult primary, PricingResult fallback) {
        List<ScoredRoute> scored = new ArrayList<>();
        Set<String> seen = new HashSet<>();
        addScored(master, duals, scored, seen, primary.columns);
        addScored(master, duals, scored, seen, fallback.columns);
        scored.sort(Comparator.comparingDouble(s -> s.reducedCost));
        int limit = Math.min(scored.size(), config.columnsPerPricing);
        List<RouteColumn> selected = new ArrayList<>(limit);
        for (int i = 0; i < limit; i++) {
            selected.add(scored.get(i).route);
        }
        List<RouteColumn> pool = mergePools(primary.pool, fallback.pool);
        PricingStats stats = fallback.stats != null ? fallback.stats : primary.stats;
        if (stats != null) {
            if (primary.stats != null) {
                stats.slotExpandedBidirectional |= primary.stats.slotExpandedBidirectional;
            }
            stats.selectedRoutes = selected.size();
            stats.candidateRoutes = pool.size();
        }
        return new PricingResult(selected,
                primary.interrupted || fallback.interrupted, pool, stats);
    }

    private void addScored(MasterProblem master, DualValues duals,
                           List<ScoredRoute> scored, Set<String> seen,
                           List<RouteColumn> routes) {
        for (RouteColumn route : routes) {
            if (route != null && seen.add(route.signature)) {
                double reducedCost = master.reducedCost(route, duals);
                if (reducedCost < -1e-6) {
                    scored.add(new ScoredRoute(route, reducedCost));
                }
            }
        }
    }

    private List<RouteColumn> mergePools(List<RouteColumn> primary, List<RouteColumn> fallback) {
        List<RouteColumn> out = new ArrayList<>(primary.size() + fallback.size());
        Set<String> seen = new HashSet<>();
        for (RouteColumn route : primary) {
            if (route != null && seen.add(route.signature)) {
                out.add(route);
            }
        }
        for (RouteColumn route : fallback) {
            if (route != null && seen.add(route.signature)) {
                out.add(route);
            }
        }
        return out;
    }

    private boolean priceForDroneCountSplit(int d, DualValues duals, MasterProblem master,
                                            Set<String> existingSignatures,
                                            long pricingStart,
                                            CandidatePool candidatePool,
                                            ForbiddenContext forbidden,
                                            RequiredContext required,
                                            Set<String> generatedSignatures,
                                            PricingStats stats) {
        PriorityQueue<SplitLabel> queue = new PriorityQueue<>(Comparator.comparingDouble(l -> l.reducedCostSoFar));
        int timeBucketCount = Math.max(1, config.pricingTimeBuckets);
        int loadBucketCount = Math.max(1, config.splitPricingLoadBuckets);
        double timeBucketWidth = pricingTimeBucketWidth(timeBucketCount);
        double loadBucketWidth = pricingLoadBucketWidth(loadBucketCount);
        @SuppressWarnings("unchecked")
        List<SplitLabel>[][][][] buckets = new List[data.n + 1][2][timeBucketCount][loadBucketCount];
        @SuppressWarnings("unchecked")
        List<BackwardSplitLabel>[][][][] backwardBuckets = config.useSplitBidirectional
                ? new List[data.n + 1][2][timeBucketCount][loadBucketCount]
                : null;
        @SuppressWarnings("unchecked")
        List<BackwardSplitLabel>[][] backwardStateLabels = config.useSplitBidirectional
                ? new List[data.n + 1][2]
                : null;
        @SuppressWarnings("unchecked")
        List<SplitLabel>[][] forwardStateLabels = config.useSplitBidirectional
                ? new List[data.n + 1][2]
                : null;
        ArrayDeque<BackwardSplitLabel> backwardQueue = config.useSplitBidirectional ? new ArrayDeque<>() : null;

        PricingContext context = new PricingContext(data, master, duals, d,
                timeBucketCount, timeBucketWidth, loadBucketCount, loadBucketWidth);
        ScheduleBucketProfile scheduleProfile = new ScheduleBucketProfile(d, timeBucketCount, timeBucketWidth,
                loadBucketCount, loadBucketWidth, true);
        SplitBucketReachability reachability = new SplitBucketReachability(d, context, scheduleProfile, forbidden, stats);
        SplitLabel root = SplitLabel.root(context, d);
        queue.add(root);
        splitBucketList(buckets, 0, true, 0, 0).add(root);
        double halfTime = data.deadline[0] > 0.0 && data.deadline[0] < 1e8
                ? 0.5 * data.deadline[0]
                : Double.POSITIVE_INFINITY;
        if (config.useSplitBidirectional && backwardQueue != null && backwardBuckets != null) {
            BackwardSplitLabel backwardRoot = BackwardSplitLabel.root(data, d);
            backwardQueue.add(backwardRoot);
            int timeBucketIdx = timeBucketIndex(Math.max(0.0, data.deadline[0] - backwardRoot.latestTime),
                    timeBucketWidth, timeBucketCount);
            int loadBucketIdx = loadBucketIndex(Math.max(0.0, data.truckCapacity - backwardRoot.remainingLoad),
                    loadBucketWidth, loadBucketCount);
            backwardSplitBucketList(backwardBuckets, 0, false, timeBucketIdx, loadBucketIdx).add(backwardRoot);
            initBackwardStateLabels(backwardStateLabels);
            initForwardStateLabels(forwardStateLabels);
            backwardStateLabels[0][0].add(backwardRoot);
            forwardStateLabels[0][1].add(root);
        }

        int processed = 0;
        while ((!queue.isEmpty() || (config.useSplitBidirectional && backwardQueue != null && !backwardQueue.isEmpty()))
                && processed < config.labelLimitPerPricing) {
            if (!queue.isEmpty()) {
                if (elapsed(pricingStart) > config.pricingTimeLimitSeconds) {
                    stats.timeInterrupted = true;
                    return false;
                }
                SplitLabel label = queue.poll();
                if (!label.active) {
                    stats.inactiveLabelsSkipped++;
                } else {
                    processed++;
                    stats.labelsProcessed++;
                    if (!reachability.live(label.current, label.atPrime, label.time, label.load)) {
                        continue;
                    }

                    if (label.atPrime && label.current != 0) {
                        double rcComplete = label.reducedCostSoFar + data.truckTime[label.current][0]
                                + context.truckArcTerm(label.current, 0)
                                - duals.vehicle - d * duals.drone + context.branchConstantTerm();
                        if (rcComplete < -1e-6) {
                            RouteColumn route = label.toRoute(data, d, label.time + data.truckTime[label.current][0]);
                            rcComplete = master.reducedCost(route, duals);
                            if (rcComplete < -1e-6) {
                                RouteColumn refined = RouteRefiner.refine(data, route);
                                double refinedRc = master.reducedCost(refined, duals);
                                if (refinedRc < rcComplete + 1e-7) {
                                    route = refined;
                                    rcComplete = refinedRc;
                                }
                                addCandidate(route, rcComplete, existingSignatures, generatedSignatures,
                                        forbidden, required, candidatePool, stats);
                            }
                        }
                    }

                    if (label.atPrime) {
                        if (!(config.useSplitBidirectional && forwardCutoff(label) >= halfTime - 1e-9)) {
                            for (int next : reachability.forwardSuccessors(label.current, label.time, label.load)) {
                                long nextBit = customerBit(next);
                                if ((label.coveredMask & nextBit) != 0L) {
                                    continue;
                                }
                                double arrival = label.time + data.truckTime[label.current][next];
                                if (arrival > data.deadline[next] + 1e-7) {
                                    continue;
                                }
                                tryDriveSplit(label, next, arrival, d, queue, buckets,
                                        timeBucketCount, timeBucketWidth, loadBucketCount, loadBucketWidth,
                                        context, forbidden, reachability, stats, forwardStateLabels, scheduleProfile);
                            }
                        }
                    } else {
                        tryServeSplit(label, DroneSchedule.EMPTY, d, queue, buckets,
                                timeBucketCount, timeBucketWidth, loadBucketCount, loadBucketWidth,
                                context, forbidden, reachability, stats, forwardStateLabels);
                        if (d > 0) {
                            for (DroneSchedule schedule : reachability.forwardSchedules(label.current, label.time, label.load)) {
                                if ((label.coveredMask & schedule.customerMask) != 0L
                                        || forbidden.droneConflict(label.current, schedule.customerMask)) {
                                    continue;
                                }
                                tryServeSplit(label, schedule, d, queue, buckets,
                                        timeBucketCount, timeBucketWidth, loadBucketCount, loadBucketWidth,
                                        context, forbidden, reachability, stats, forwardStateLabels);
                            }
                        }
                    }
                }
            }

            if (config.useSplitBidirectional && backwardQueue != null && !backwardQueue.isEmpty()
                    && processed < config.labelLimitPerPricing) {
                if (elapsed(pricingStart) > config.pricingTimeLimitSeconds) {
                    stats.timeInterrupted = true;
                    return false;
                }
                BackwardSplitLabel backward = backwardQueue.pollFirst();
                if (backward != null && backward.active) {
                    processed++;
                    stats.backwardLabelsProcessed++;
                    if (reachability.reachableFromSource(backward.current, backward.atPrime,
                            backward.latestTime, backward.remainingLoad)
                            && backwardCutoff(backward) > halfTime + 1e-9) {
                        extendBackwardSplit(backward, d, backwardQueue, backwardBuckets,
                                timeBucketCount, timeBucketWidth, loadBucketCount, loadBucketWidth,
                                context, forbidden, backwardStateLabels, scheduleProfile, reachability);
                    }
                }
            }
        }
        if (config.useSplitBidirectional && forwardStateLabels != null && backwardStateLabels != null) {
            joinSplitFrontiers(d, duals, master, existingSignatures, generatedSignatures,
                    forbidden, required, candidatePool, stats, context, forwardStateLabels, backwardStateLabels);
        }
        if (!queue.isEmpty()) {
            stats.labelLimitHit = true;
            return false;
        }
        return true;
    }

    private double forwardCutoff(SplitLabel label) {
        if (label.atPrime) {
            return label.time;
        }
        return label.current == 0 ? 0.0 : Math.max(0.0, label.time - data.truckService[label.current]);
    }

    private double backwardCutoff(BackwardSplitLabel label) {
        return label.backwardMinPi;
    }

    private BackwardResourceState backwardTruckResources(BackwardSplitLabel label, double truckTime) {
        double[] pi = new double[label.backwardPi.length];
        for (int i = 0; i < pi.length; i++) {
            pi[i] = label.backwardPi[i] - truckTime;
        }
        double[] rho = new double[label.backwardRho.length];
        return new BackwardResourceState(pi, rho, label.backwardC1,
                label.backwardC2 + label.backwardMaxRho + truckTime);
    }

    private BackwardResourceState backwardServiceResources(BackwardSplitLabel label, DroneSchedule schedule,
                                                           PricingContext context) {
        double[] pi = new double[label.backwardPi.length];
        double[] rho = new double[label.backwardRho.length];
        rho[0] = data.truckService[label.current];
        pi[0] = Math.min(data.deadline[label.current], label.backwardPi[0] - rho[0]);
        int droneSlots = label.backwardPi.length - 1;
        int active = schedule == null ? 0 : Math.min(droneSlots, schedule.pathDurationsSorted.length);
        int idle = Math.max(0, droneSlots - active);
        for (int i = 0; i < idle; i++) {
            pi[i + 1] = label.backwardPi[i + 1];
        }
        for (int i = 0; i < active; i++) {
            int slot = idle + i + 1;
            double duration = schedule.pathDurationsSorted[i];
            rho[slot] = duration;
            double latestStart = label.backwardPi[slot] - duration;
            if (!schedule.isEmpty()) {
                latestStart = Math.min(latestStart, schedule.latestStart);
            }
            pi[slot] = latestStart;
        }
        double c1 = label.backwardC1 + (label.current == 0 ? 0.0 : context.customerDual(label.current));
        if (schedule != null) {
            for (int customer : schedule.customers) {
                c1 += context.customerDual(customer);
            }
        }
        return new BackwardResourceState(pi, rho, c1, label.backwardC2);
    }

    private void tryDriveSplit(SplitLabel label, int next, double arrival, int d,
                               PriorityQueue<SplitLabel> queue,
                               List<SplitLabel>[][][][] buckets,
                               int timeBucketCount,
                               double timeBucketWidth,
                               int loadBucketCount,
                               double loadBucketWidth,
                               PricingContext context,
                               ForbiddenContext forbidden,
                               SplitBucketReachability reachability,
                               PricingStats stats,
                               List<SplitLabel>[][] forwardStateLabels,
                               ScheduleBucketProfile scheduleProfile) {
        double load = label.load + data.demand[next];
        if (label.current == 0) {
            load += d * data.droneEquipmentWeight;
        }
        if (load > data.truckCapacity + 1e-7) {
            return;
        }
        if (arrival + data.truckService[next] + data.truckTime[next][0] > data.deadline[0] + 1e-7) {
            return;
        }
        int[] nextResidues = copyResidues(label.subsetRowResidues);
        double rc = label.reducedCostSoFar + data.truckTime[label.current][next]
                + context.truckArcTerm(label.current, next);
        if (!reachability.live(next, false, arrival, load)) {
            return;
        }
        SplitLabel nextLabel = new SplitLabel(next, false, label.coveredMask, label, DroneSchedule.EMPTY,
                arrival, load, rc, nextResidues,
                0L, reachableDroneMask(next, label.coveredMask, arrival, load, d, scheduleProfile, forbidden, reachability),
                readyTimesAfterArrival(arrival, d));
        if (isDominatedSplit(buckets, nextLabel, timeBucketCount, timeBucketWidth,
                loadBucketCount, loadBucketWidth)) {
            stats.labelsDominatedOnInsert++;
            return;
        }
        removeDominatedSplit(buckets, nextLabel, timeBucketCount, timeBucketWidth,
                loadBucketCount, loadBucketWidth, stats);
        int timeBucketIdx = timeBucketIndex(nextLabel.time, timeBucketWidth, timeBucketCount);
        int loadBucketIdx = loadBucketIndex(nextLabel.load, loadBucketWidth, loadBucketCount);
        List<SplitLabel> bucket = splitBucketList(buckets, next, false, timeBucketIdx, loadBucketIdx);
        bucket.add(nextLabel);
        if (forwardStateLabels != null) {
            forwardStateLabels[next][0].add(nextLabel);
        }
        trimSplitBucket(bucket, nextLabel, stats);
        if (nextLabel.active) {
            queue.add(nextLabel);
        }
    }

    private void tryServeSplit(SplitLabel label, DroneSchedule schedule, int d,
                               PriorityQueue<SplitLabel> queue,
                               List<SplitLabel>[][][][] buckets,
                               int timeBucketCount,
                               double timeBucketWidth,
                               int loadBucketCount,
                               double loadBucketWidth,
                               PricingContext context,
                               ForbiddenContext forbidden,
                               SplitBucketReachability reachability,
                               PricingStats stats,
                               List<SplitLabel>[][] forwardStateLabels) {
        if (!schedule.isEmpty() && forbidden.droneConflict(label.current, schedule.customerMask)) {
            return;
        }
        if (label.time > schedule.latestStart + 1e-7) {
            return;
        }
        double load = label.load + schedule.demand;
        if (load > data.truckCapacity + 1e-7) {
            return;
        }
        double dwell = Math.max(data.truckService[label.current], schedule.makespan);
        double time = label.time + dwell;
        if (time + data.truckTime[label.current][0] > data.deadline[0] + 1e-7) {
            return;
        }
        long coveredMask = label.coveredMask | customerBit(label.current);
        long scheduleMask = schedule.customerMask;
        if ((coveredMask & scheduleMask) != 0L) {
            return;
        }
        coveredMask |= scheduleMask;
        long addedMask = customerBit(label.current) | scheduleMask;
        int[] nextResidues = label.subsetRowResidues == null ? null : new int[label.subsetRowResidues.length];
        int previousCustomer = label.parent == null ? 0 : label.parent.current;
        double rc = label.reducedCostSoFar + dwell
                - context.customerDual(label.current)
                + context.scheduleTerm(schedule)
                + context.subsetRowTerm(label.coveredMask, addedMask, label.asBaseLabel(),
                previousCustomer, label.current, schedule, nextResidues);
        if (!reachability.live(label.current, true, time, load)) {
            return;
        }
        SplitLabel nextLabel = new SplitLabel(label.current, true, coveredMask, label, schedule,
                time, load, rc, nextResidues,
                reachableTruckMask(label.current, coveredMask, time, load, d, context, reachability), 0L,
                readyTimesAfterService(label.time, schedule, d));
        if (isDominatedSplit(buckets, nextLabel, timeBucketCount, timeBucketWidth,
                loadBucketCount, loadBucketWidth)) {
            stats.labelsDominatedOnInsert++;
            return;
        }
        removeDominatedSplit(buckets, nextLabel, timeBucketCount, timeBucketWidth,
                loadBucketCount, loadBucketWidth, stats);
        int timeBucketIdx = timeBucketIndex(nextLabel.time, timeBucketWidth, timeBucketCount);
        int loadBucketIdx = loadBucketIndex(nextLabel.load, loadBucketWidth, loadBucketCount);
        List<SplitLabel> bucket = splitBucketList(buckets, label.current, true, timeBucketIdx, loadBucketIdx);
        bucket.add(nextLabel);
        if (forwardStateLabels != null) {
            forwardStateLabels[label.current][1].add(nextLabel);
        }
        trimSplitBucket(bucket, nextLabel, stats);
        if (nextLabel.active) {
            queue.add(nextLabel);
        }
    }

    private boolean isDominatedSplit(List<SplitLabel>[][][][] buckets, SplitLabel candidate,
                                     int timeBucketCount, double timeBucketWidth,
                                     int loadBucketCount, double loadBucketWidth) {
        int current = candidate.current;
        int phase = candidate.atPrime ? 1 : 0;
        int timeLimit = timeBucketIndex(candidate.time, timeBucketWidth, timeBucketCount);
        int loadLimit = loadBucketIndex(candidate.load, loadBucketWidth, loadBucketCount);
        for (int tb = 0; tb <= timeLimit; tb++) {
            for (int lb = 0; lb <= loadLimit; lb++) {
                List<SplitLabel> bucket = buckets[current][phase][tb][lb];
                if (bucket == null) {
                    continue;
                }
                for (SplitLabel old : bucket) {
                    if (old.active && dominatesSplit(old, candidate)) {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    private void removeDominatedSplit(List<SplitLabel>[][][][] buckets, SplitLabel candidate,
                                      int timeBucketCount, double timeBucketWidth,
                                      int loadBucketCount, double loadBucketWidth,
                                      PricingStats stats) {
        int current = candidate.current;
        int phase = candidate.atPrime ? 1 : 0;
        int startTime = timeBucketIndex(candidate.time, timeBucketWidth, timeBucketCount);
        int startLoad = loadBucketIndex(candidate.load, loadBucketWidth, loadBucketCount);
        for (int tb = startTime; tb < timeBucketCount; tb++) {
            for (int lb = startLoad; lb < loadBucketCount; lb++) {
                List<SplitLabel> bucket = buckets[current][phase][tb][lb];
                if (bucket == null || bucket.isEmpty()) {
                    continue;
                }
                int write = 0;
                int size = bucket.size();
                for (int read = 0; read < size; read++) {
                    SplitLabel old = bucket.get(read);
                    if (old.active && dominatesSplit(candidate, old)) {
                        old.active = false;
                        stats.labelsRemovedByDominance++;
                    } else {
                        bucket.set(write++, old);
                    }
                }
                for (int i = size - 1; i >= write; i--) {
                    bucket.remove(i);
                }
            }
        }
    }

    private boolean dominatesSplit(SplitLabel a, SplitLabel b) {
        if (a.current != b.current || a.atPrime != b.atPrime) {
            return false;
        }
        if ((a.coveredMask & ~b.coveredMask) != 0L) {
            return false;
        }
        if ((a.reachableTruckMask & b.reachableTruckMask) != b.reachableTruckMask) {
            return false;
        }
        if ((a.reachableDroneMask & b.reachableDroneMask) != b.reachableDroneMask) {
            return false;
        }
        if (!dominatesSubsetRowStateSplit(a, b)) {
            return false;
        }
        if (a.droneSlotReadyTimes.length != b.droneSlotReadyTimes.length) {
            return false;
        }
        for (int i = 0; i < a.droneSlotReadyTimes.length; i++) {
            if (a.droneSlotReadyTimes[i] > b.droneSlotReadyTimes[i] + 1e-9) {
                return false;
            }
        }
        return a.time <= b.time + 1e-9 && a.load <= b.load + 1e-9
                && a.reducedCostSoFar <= b.reducedCostSoFar + 1e-9;
    }

    private static boolean dominatesSubsetRowStateSplit(SplitLabel a, SplitLabel b) {
        if (a.subsetRowResidues == null || b.subsetRowResidues == null) {
            return a.subsetRowResidues == b.subsetRowResidues;
        }
        if (a.subsetRowResidueScore > b.subsetRowResidueScore) {
            return false;
        }
        if (a.subsetRowResidues.length != b.subsetRowResidues.length) {
            return false;
        }
        for (int i = 0; i < a.subsetRowResidues.length; i++) {
            if (a.subsetRowResidues[i] > b.subsetRowResidues[i]) {
                return false;
            }
        }
        return true;
    }

    private List<SplitLabel> splitBucketList(List<SplitLabel>[][][][] buckets, int node, boolean atPrime,
                                             int timeBucketIdx, int loadBucketIdx) {
        int phase = atPrime ? 1 : 0;
        List<SplitLabel> bucket = buckets[node][phase][timeBucketIdx][loadBucketIdx];
        if (bucket == null) {
            bucket = new ArrayList<>();
            buckets[node][phase][timeBucketIdx][loadBucketIdx] = bucket;
        }
        return bucket;
    }

    private void trimSplitBucket(List<SplitLabel> bucket, SplitLabel candidate, PricingStats stats) {
        if (config.maxLabelsPerBucket <= 0 || bucket.size() <= config.maxLabelsPerBucket) {
            return;
        }
        bucket.sort(Comparator.comparingDouble(l -> l.reducedCostSoFar + 0.001 * l.time));
        while (bucket.size() > config.maxLabelsPerBucket) {
            SplitLabel removed = bucket.remove(bucket.size() - 1);
            removed.active = false;
            stats.bucketTrimEvents++;
        }
        if (!candidate.active) {
            stats.labelsTrimmedBeforeQueue++;
        }
    }

    private static int[] copyResidues(int[] residues) {
        return residues == null ? null : java.util.Arrays.copyOf(residues, residues.length);
    }

    private static double[] readyTimesAfterArrival(double arrival, int d) {
        if (d <= 0) {
            return new double[0];
        }
        double[] ready = new double[d];
        java.util.Arrays.fill(ready, arrival);
        return ready;
    }

    private static double[] readyTimesAfterService(double arrival, DroneSchedule schedule, int d) {
        if (d <= 0) {
            return new double[0];
        }
        double[] ready = new double[d];
        int active = schedule == null ? 0 : Math.min(d, schedule.pathDurations.length);
        int idle = d - active;
        java.util.Arrays.fill(ready, 0, idle, arrival);
        for (int i = 0; i < active; i++) {
            ready[idle + i] = arrival + schedule.pathDurations[i];
        }
        return ready;
    }

    private static double[] backwardReadyTimesAfterArrival(double latestTime, int d) {
        if (d <= 0) {
            return new double[0];
        }
        double[] ready = new double[d];
        java.util.Arrays.fill(ready, latestTime);
        return ready;
    }

    private static double[] backwardReadyTimesAfterService(double latestTime, DroneSchedule schedule, int d) {
        if (d <= 0) {
            return new double[0];
        }
        double[] ready = new double[d];
        int active = schedule == null ? 0 : Math.min(d, schedule.pathLatestStarts.length);
        int idle = d - active;
        java.util.Arrays.fill(ready, 0, idle, latestTime);
        if (schedule != null) {
            for (int i = 0; i < active; i++) {
                ready[idle + i] = schedule.pathLatestStarts[i];
            }
        }
        return ready;
    }

    private static double[] backwardAdjustedDroneCarries(double adjustedOffset, DroneSchedule schedule, int d) {
        if (d <= 0) {
            return new double[0];
        }
        double[] carry = new double[d];
        int active = schedule == null ? 0 : Math.min(d, schedule.pathDurations.length);
        int idle = d - active;
        java.util.Arrays.fill(carry, 0, idle, adjustedOffset);
        if (schedule != null) {
            for (int i = 0; i < active; i++) {
                carry[idle + i] = adjustedOffset + schedule.pathDurations[i];
            }
        }
        return carry;
    }

    private long reachableTruckMask(int current, long coveredMask, double time, double load, int d,
                                    PricingContext context,
                                    SplitBucketReachability reachability) {
        long mask = 0L;
        for (int next : context.successors(current, time, load)) {
            long bit = customerBit(next);
            if ((coveredMask & bit) != 0L) {
                continue;
            }
            double arrival = time + data.truckTime[current][next];
            if (arrival > data.deadline[next] + 1e-7) {
                continue;
            }
            double nextLoad = load + data.demand[next];
            if (current == 0) {
                nextLoad += d * data.droneEquipmentWeight;
            }
            if (nextLoad > data.truckCapacity + 1e-7) {
                continue;
            }
            if (arrival + data.truckService[next] + data.truckTime[next][0] > data.deadline[0] + 1e-7) {
                continue;
            }
            if (!reachability.live(next, false, arrival, nextLoad)) {
                continue;
            }
            mask |= bit;
        }
        return mask;
    }

    private long reachableDroneMask(int launch, long coveredMask, double arrival, double load, int d,
                                    ScheduleBucketProfile scheduleProfile,
                                    ForbiddenContext forbidden,
                                    SplitBucketReachability reachability) {
        if (launch <= 0 || d <= 0) {
            return 0L;
        }
        long mask = 0L;
        for (DroneSchedule schedule : scheduleProfile.forwardSchedules(launch, arrival, load)) {
            if ((coveredMask & schedule.customerMask) != 0L) {
                continue;
            }
            if (forbidden.droneConflict(launch, schedule.customerMask)) {
                continue;
            }
            double nextLoad = load + schedule.demand;
            double nextTime = arrival + Math.max(data.truckService[launch], schedule.makespan);
            if (!reachability.live(launch, true, nextTime, nextLoad)) {
                continue;
            }
            mask |= schedule.customerMask;
        }
        return mask;
    }

    private long reachableBackwardTruckMask(int current, long coveredMask, double latestTime, double remainingLoad,
                                            int d, PricingContext context,
                                            SplitBucketReachability reachability) {
        long mask = 0L;
        for (int prev : context.predecessors(current, latestTime, remainingLoad)) {
            long bit = customerBit(prev);
            if ((coveredMask & bit) != 0L) {
                continue;
            }
            double truckDemand = prev == 0 ? 0.0 : data.demand[prev];
            if (remainingLoad - truckDemand < -1e-9) {
                continue;
            }
            double departPrev = latestTime - data.truckTime[prev][current];
            if (prev != 0 && departPrev > data.deadline[prev] + 1e-7) {
                continue;
            }
            if (prev == 0) {
                if (departPrev < -1e-9) {
                    continue;
                }
            } else {
                if (departPrev < data.truckTime[0][prev] - 1e-9) {
                    continue;
                }
            }
            if (!reachability.reachableFromSource(prev, true, departPrev, remainingLoad - truckDemand)) {
                continue;
            }
            mask |= bit;
        }
        return mask;
    }

    private long reachableBackwardDroneMask(int launch, long coveredMask, double latestTime, double remainingLoad,
                                            int d, ScheduleBucketProfile scheduleProfile,
                                            ForbiddenContext forbidden,
                                            SplitBucketReachability reachability) {
        if (launch <= 0 || d <= 0) {
            return 0L;
        }
        long mask = 0L;
        for (DroneSchedule schedule : scheduleProfile.backwardSchedules(launch, latestTime, remainingLoad)) {
            if ((coveredMask & schedule.customerMask) != 0L) {
                continue;
            }
            if (forbidden.droneConflict(launch, schedule.customerMask)) {
                continue;
            }
            double nextRemaining = remainingLoad - schedule.demand;
            double nextLatest = backwardLatestTimeAfterService(launch, latestTime, schedule);
            if (!reachability.reachableFromSource(launch, false, nextLatest, nextRemaining)) {
                continue;
            }
            mask |= schedule.customerMask;
        }
        return mask;
    }

    private double backwardLatestTimeAfterService(int current, double latestTime, DroneSchedule schedule) {
        double dwell = Math.max(data.truckService[current], schedule.makespan);
        double adjusted = Math.min(latestTime - dwell, data.deadline[current]);
        if (!schedule.isEmpty()) {
            adjusted = Math.min(adjusted, schedule.latestStart);
        }
        return adjusted;
    }

    private void extendBackwardSplit(BackwardSplitLabel label, int d,
                                     ArrayDeque<BackwardSplitLabel> queue,
                                     List<BackwardSplitLabel>[][][][] buckets,
                                     int timeBucketCount, double timeBucketWidth,
                                     int loadBucketCount, double loadBucketWidth,
                                     PricingContext context,
                                     ForbiddenContext forbidden,
                                     List<BackwardSplitLabel>[][] backwardStateLabels,
                                     ScheduleBucketProfile scheduleProfile,
                                     SplitBucketReachability reachability) {
        if (!label.atPrime) {
            for (int prev : reachability.backwardPredecessors(label.current, label.latestTime, label.remainingLoad)) {
                if (prev == label.current) {
                    continue;
                }
                long bit = prev == 0 ? 0L : customerBit(prev);
                if (bit != 0L && (label.coveredMask & bit) != 0L) {
                    continue;
                }
                double demandPrev = prev == 0 ? 0.0 : data.demand[prev];
                double remainingLoad = label.remainingLoad - demandPrev;
                if (remainingLoad < -1e-9) {
                    continue;
                }
                double truckTime = data.truckTime[prev][label.current];
                BackwardResourceState resourceState = backwardTruckResources(label, truckTime);
                double latestTime = Math.min(label.latestTime - truckTime, resourceState.minPi);
                if (prev == 0) {
                    if (latestTime < -1e-9) {
                        continue;
                    }
                } else {
                    if (latestTime < data.truckTime[0][prev] - 1e-9) {
                        continue;
                    }
                }
                if (!reachability.reachableFromSource(prev, true, latestTime, remainingLoad)) {
                    continue;
                }
                BackwardSplitLabel next = new BackwardSplitLabel(
                        prev,
                        true,
                        label.coveredMask,
                        label,
                        DroneSchedule.EMPTY,
                        label.depth + 1,
                        latestTime,
                        remainingLoad,
                        0.0,
                        0.0,
                        d,
                        label.customerDualCredit + (prev == 0 ? 0.0 : context.customerDual(prev)),
                        label.futureReducedCost + data.truckTime[prev][label.current] + context.truckArcTerm(prev, label.current),
                        0L,
                        reachableBackwardDroneMask(prev, label.coveredMask, latestTime, remainingLoad, d, scheduleProfile, forbidden, reachability),
                        resourceState
                );
                insertBackwardSplit(next, queue, buckets, timeBucketCount, timeBucketWidth, loadBucketCount, loadBucketWidth,
                        backwardStateLabels);
            }
        } else {
            extendBackwardService(label, DroneSchedule.EMPTY, d, queue, buckets,
                    timeBucketCount, timeBucketWidth, loadBucketCount, loadBucketWidth,
                    context, forbidden, backwardStateLabels, reachability);
            if (d > 0) {
                for (DroneSchedule schedule : reachability.backwardSchedules(label.current, label.latestTime, label.remainingLoad)) {
                    if ((label.coveredMask & schedule.customerMask) != 0L
                            || forbidden.droneConflict(label.current, schedule.customerMask)) {
                        continue;
                    }
                    extendBackwardService(label, schedule, d, queue, buckets,
                            timeBucketCount, timeBucketWidth, loadBucketCount, loadBucketWidth,
                            context, forbidden, backwardStateLabels, reachability);
                }
            }
        }
    }

    private void extendBackwardService(BackwardSplitLabel label, DroneSchedule schedule, int d,
                                       ArrayDeque<BackwardSplitLabel> queue,
                                       List<BackwardSplitLabel>[][][][] buckets,
                                       int timeBucketCount, double timeBucketWidth,
                                       int loadBucketCount, double loadBucketWidth,
                                       PricingContext context,
                                       ForbiddenContext forbidden,
                                       List<BackwardSplitLabel>[][] backwardStateLabels,
                                       SplitBucketReachability reachability) {
        if (!schedule.isEmpty() && forbidden.droneConflict(label.current, schedule.customerMask)) {
            return;
        }
        if (label.current == 0) {
            return;
        }
        double remainingLoad = label.remainingLoad - schedule.demand;
        if (remainingLoad < -1e-9) {
            return;
        }
        double dwell = Math.max(data.truckService[label.current], schedule.makespan);
        BackwardResourceState resourceState = backwardServiceResources(label, schedule, context);
        double latestTime = resourceState.minPi;
        if (latestTime < data.truckTime[0][label.current] - 1e-9) {
            return;
        }
        if (!reachability.reachableFromSource(label.current, false, latestTime, remainingLoad)) {
            return;
        }
        long coveredMask = label.coveredMask | customerBit(label.current);
        if ((coveredMask & schedule.customerMask) != 0L) {
            return;
        }
        coveredMask |= schedule.customerMask;
        BackwardSplitLabel next = new BackwardSplitLabel(
                label.current,
                false,
                coveredMask,
                label,
                schedule,
                label.depth + 1,
                latestTime,
                remainingLoad,
                dwell,
                data.truckService[label.current],
                d,
                label.customerDualCredit + context.customerDual(label.current),
                label.futureReducedCost + dwell - context.customerDual(label.current) + context.scheduleTerm(schedule),
                reachableBackwardTruckMask(label.current, coveredMask, latestTime, remainingLoad, d, context, reachability),
                0L,
                resourceState
        );
        insertBackwardSplit(next, queue, buckets, timeBucketCount, timeBucketWidth, loadBucketCount, loadBucketWidth,
                backwardStateLabels);
    }

    private void insertBackwardSplit(BackwardSplitLabel candidate, ArrayDeque<BackwardSplitLabel> queue,
                                     List<BackwardSplitLabel>[][][][] buckets,
                                     int timeBucketCount, double timeBucketWidth,
                                     int loadBucketCount, double loadBucketWidth,
                                     List<BackwardSplitLabel>[][] backwardStateLabels) {
        if (isDominatedBackwardSplit(buckets, candidate, timeBucketCount, timeBucketWidth, loadBucketCount, loadBucketWidth)) {
            return;
        }
        removeDominatedBackwardSplit(buckets, candidate, timeBucketCount, timeBucketWidth, loadBucketCount, loadBucketWidth);
        int timeBucketIdx = timeBucketIndex(Math.max(0.0, data.deadline[0] - candidate.latestTime),
                timeBucketWidth, timeBucketCount);
        int loadBucketIdx = loadBucketIndex(Math.max(0.0, data.truckCapacity - candidate.remainingLoad),
                loadBucketWidth, loadBucketCount);
        backwardSplitBucketList(buckets, candidate.current, candidate.atPrime, timeBucketIdx, loadBucketIdx).add(candidate);
        if (backwardStateLabels != null) {
            backwardStateLabels[candidate.current][candidate.atPrime ? 1 : 0].add(candidate);
        }
        queue.addLast(candidate);
    }

    private void initBackwardStateLabels(List<BackwardSplitLabel>[][] backwardStateLabels) {
        for (int i = 0; i <= data.n; i++) {
            backwardStateLabels[i][0] = new ArrayList<>();
            backwardStateLabels[i][1] = new ArrayList<>();
        }
    }

    private void initForwardStateLabels(List<SplitLabel>[][] forwardStateLabels) {
        for (int i = 0; i <= data.n; i++) {
            forwardStateLabels[i][0] = new ArrayList<>();
            forwardStateLabels[i][1] = new ArrayList<>();
        }
    }

    private void tryJoinSplit(SplitLabel forwardLabel, int d, DualValues duals, MasterProblem master,
                              Set<String> existingSignatures, Set<String> generatedSignatures,
                              ForbiddenContext forbidden, RequiredContext required,
                              CandidatePool candidatePool, PricingStats stats,
                              PricingContext context,
                              List<BackwardSplitLabel> backwardLabels) {
        if (backwardLabels == null || backwardLabels.isEmpty()) {
            return;
        }
        for (BackwardSplitLabel backward : backwardLabels) {
            if (!backward.active) {
                continue;
            }
            if (backward.current != forwardLabel.current || backward.atPrime != forwardLabel.atPrime) {
                continue;
            }
            long overlap = forwardLabel.coveredMask & backward.coveredMask;
            if (forwardLabel.atPrime) {
                if (overlap != 0L) {
                    continue;
                }
            } else {
                long allowedOverlap = customerBit(forwardLabel.current);
                if ((overlap & ~allowedOverlap) != 0L) {
                    continue;
                }
            }
            if (forwardLabel.time > backward.latestTime + 1e-7) {
                continue;
            }
            if (!compatibleJoinReadyTimes(forwardLabel, backward)) {
                continue;
            }
            if (forwardLabel.atPrime && backward.atPrime
                    && !forwardLabel.schedule.isEmpty()
                    && !backward.schedule.isEmpty()) {
                int forwardPaths = forwardLabel.schedule.dronePaths.size();
                int backwardPaths = backward.schedule.dronePaths.size();
                if (forwardPaths > backwardPaths) {
                    continue;
                }
                if (!canPairDronePaths(forwardLabel, backward)) {
                    continue;
                }
            } else if (!forwardLabel.atPrime && !backward.schedule.isEmpty()) {
                if (forwardLabel.time > backward.schedule.latestStart + 1e-7) {
                    continue;
                }
            }
            double joinLoadLimit = backward.remainingLoad + data.demand[forwardLabel.current];
            if (!forwardLabel.atPrime && !backward.schedule.isEmpty()) {
                if (backward.schedule.launch != forwardLabel.current) {
                    continue;
                }
                joinLoadLimit += backward.schedule.demand;
            }
            if (forwardLabel.load > joinLoadLimit + 1e-9) {
                continue;
            }
            double rcLowerBound = forwardLabel.reducedCostSoFar + backward.futureReducedCost
                    - duals.vehicle - d * duals.drone + context.branchConstantTerm();
            if (rcLowerBound >= -1e-9) {
                continue;
            }
            RouteColumn joined = joinSplitLabels(forwardLabel, backward, d);
            if (joined == null) {
                continue;
            }
            double rc = master.reducedCost(joined, duals);
            if (rc < -1e-6) {
                addCandidate(joined, rc, existingSignatures, generatedSignatures,
                        forbidden, required, candidatePool, stats);
            }
        }
    }

    private void compactActiveStateLabels(List<SplitLabel>[][] forwardStateLabels,
                                          List<BackwardSplitLabel>[][] backwardStateLabels) {
        if (forwardStateLabels != null) {
            for (int node = 0; node <= data.n; node++) {
                for (int phase = 0; phase <= 1; phase++) {
                    compactActiveSplitLabels(forwardStateLabels[node][phase]);
                }
            }
        }
        if (backwardStateLabels != null) {
            for (int node = 0; node <= data.n; node++) {
                for (int phase = 0; phase <= 1; phase++) {
                    compactActiveBackwardLabels(backwardStateLabels[node][phase]);
                }
            }
        }
    }

    private void joinSplitFrontiers(int d, DualValues duals, MasterProblem master,
                                    Set<String> existingSignatures, Set<String> generatedSignatures,
                                    ForbiddenContext forbidden, RequiredContext required,
                                    CandidatePool candidatePool, PricingStats stats,
                                    PricingContext context,
                                    List<SplitLabel>[][] forwardStateLabels,
                                    List<BackwardSplitLabel>[][] backwardStateLabels) {
        compactActiveStateLabels(forwardStateLabels, backwardStateLabels);
        for (int node = 1; node <= data.n; node++) {
            for (int phase = 0; phase <= 1; phase++) {
                List<SplitLabel> forward = forwardStateLabels[node][phase];
                List<BackwardSplitLabel> backward = backwardStateLabels[node][phase];
                if (forward == null || backward == null || forward.isEmpty() || backward.isEmpty()) {
                    continue;
                }
                for (SplitLabel fwd : forward) {
                    if (!fwd.active) {
                        continue;
                    }
                    tryJoinSplit(fwd, d, duals, master, existingSignatures, generatedSignatures,
                            forbidden, required, candidatePool, stats, context, backward);
                }
            }
        }
    }

    private RouteColumn joinSplitLabels(SplitLabel forwardLabel, BackwardSplitLabel backwardLabel, int d) {
        PathFragment prefix = reconstructForwardPrefix(forwardLabel);
        PathFragment suffix = reconstructBackwardSuffix(backwardLabel);
        if (prefix == null || suffix == null) {
            return null;
        }
        List<Integer> stops = new ArrayList<>(prefix.stops.size() + suffix.stops.size());
        stops.addAll(prefix.stops);
        stops.addAll(suffix.stops);
        List<DroneSchedule> allSchedules = new ArrayList<>(prefix.schedules.size() + suffix.schedules.size());
        allSchedules.addAll(prefix.schedules);
        if (!forwardLabel.atPrime && backwardLabel.current != 0 && !backwardLabel.schedule.isEmpty()) {
            allSchedules.add(backwardLabel.schedule);
        }
        allSchedules.addAll(suffix.schedules);
        return InitialColumns.makeRoute(data, stops, allSchedules, d);
    }

    private PathFragment reconstructForwardPrefix(SplitLabel label) {
        List<SplitLabel> chain = new ArrayList<>();
        SplitLabel cursor = label;
        while (cursor != null) {
            chain.add(cursor);
            cursor = cursor.parent;
        }
        Collections.reverse(chain);
        List<Integer> stops = new ArrayList<>();
        stops.add(0);
        List<DroneSchedule> schedules = new ArrayList<>();
        for (SplitLabel state : chain) {
            if (!state.atPrime && state.current != 0) {
                stops.add(state.current);
            } else if (state.atPrime && !state.schedule.isEmpty()) {
                schedules.add(state.schedule);
            }
        }
        return new PathFragment(stops, schedules);
    }

    private PathFragment reconstructBackwardSuffix(BackwardSplitLabel label) {
        List<Integer> stops = new ArrayList<>();
        List<DroneSchedule> schedules = new ArrayList<>();
        BackwardSplitLabel cursor = label.parent;
        while (cursor != null) {
            if (!cursor.atPrime) {
                if (cursor.current == 0) {
                    stops.add(0);
                    break;
                }
                stops.add(cursor.current);
                if (!cursor.schedule.isEmpty()) {
                    schedules.add(cursor.schedule);
                }
            }
            cursor = cursor.parent;
        }
        if (stops.isEmpty() || stops.get(stops.size() - 1) != 0) {
            stops.add(0);
        }
        return new PathFragment(stops, schedules);
    }

    private static void compactActiveSplitLabels(List<SplitLabel> labels) {
        if (labels == null || labels.isEmpty()) {
            return;
        }
        int write = 0;
        int size = labels.size();
        for (int read = 0; read < size; read++) {
            SplitLabel label = labels.get(read);
            if (label.active) {
                labels.set(write++, label);
            }
        }
        for (int i = size - 1; i >= write; i--) {
            labels.remove(i);
        }
    }

    private static void compactActiveBackwardLabels(List<BackwardSplitLabel> labels) {
        if (labels == null || labels.isEmpty()) {
            return;
        }
        int write = 0;
        int size = labels.size();
        for (int read = 0; read < size; read++) {
            BackwardSplitLabel label = labels.get(read);
            if (label.active) {
                labels.set(write++, label);
            }
        }
        for (int i = size - 1; i >= write; i--) {
            labels.remove(i);
        }
    }

    private boolean canPairDronePaths(SplitLabel forwardLabel, BackwardSplitLabel backwardLabel) {
        DroneSchedule forward = forwardLabel.schedule;
        DroneSchedule backward = backwardLabel.schedule;
        if (forward.isEmpty() || backward.isEmpty()) {
            return true;
        }
        double forwardArrival = forwardLabel.time - Math.max(data.truckService[forwardLabel.current], forward.makespan);
        double[] forwardReady = new double[forward.pathDurations.length];
        for (int i = 0; i < forward.pathDurations.length; i++) {
            forwardReady[i] = forwardArrival + forward.pathDurations[i];
        }
        double[] backwardLatest = backward.pathLatestStartsSorted;
        java.util.Arrays.sort(forwardReady);
        int bi = 0;
        for (double ready : forwardReady) {
            while (bi < backwardLatest.length && backwardLatest[bi] + 1e-7 < ready) {
                bi++;
            }
            if (bi >= backwardLatest.length) {
                return false;
            }
            bi++;
        }
        return true;
    }

    private static boolean compatibleJoinReadyTimes(SplitLabel forwardLabel, BackwardSplitLabel backwardLabel) {
        if (backwardLabel.backwardPi.length != forwardLabel.droneSlotReadyTimes.length + 1) {
            return false;
        }
        if (forwardLabel.time > backwardLabel.backwardPi[0] + 1e-9) {
            return false;
        }
        if (forwardLabel.droneSlotReadyTimes.length != backwardLabel.backwardSlotReadyTimes.length) {
            return false;
        }
        for (int i = 0; i < forwardLabel.droneSlotReadyTimes.length; i++) {
            if (forwardLabel.droneSlotReadyTimes[i] > backwardLabel.backwardSlotReadyTimes[i] + 1e-9) {
                return false;
            }
            if (forwardLabel.droneSlotReadyTimes[i] > backwardLabel.backwardPi[i + 1] + 1e-9) {
                return false;
            }
        }
        return true;
    }

    private boolean isDominatedBackwardSplit(List<BackwardSplitLabel>[][][][] buckets, BackwardSplitLabel candidate,
                                             int timeBucketCount, double timeBucketWidth,
                                             int loadBucketCount, double loadBucketWidth) {
        int current = candidate.current;
        int phase = candidate.atPrime ? 1 : 0;
        int timeStart = timeBucketIndex(Math.max(0.0, data.deadline[0] - candidate.latestTime),
                timeBucketWidth, timeBucketCount);
        int loadStart = loadBucketIndex(Math.max(0.0, data.truckCapacity - candidate.remainingLoad),
                loadBucketWidth, loadBucketCount);
        for (int tb = timeStart; tb < timeBucketCount; tb++) {
            for (int lb = loadStart; lb < loadBucketCount; lb++) {
                List<BackwardSplitLabel> bucket = buckets[current][phase][tb][lb];
                if (bucket == null) {
                    continue;
                }
                for (BackwardSplitLabel old : bucket) {
                    if (old.active && dominatesBackwardSplit(old, candidate)) {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    private void removeDominatedBackwardSplit(List<BackwardSplitLabel>[][][][] buckets, BackwardSplitLabel candidate,
                                              int timeBucketCount, double timeBucketWidth,
                                              int loadBucketCount, double loadBucketWidth) {
        int current = candidate.current;
        int phase = candidate.atPrime ? 1 : 0;
        int timeLimit = timeBucketIndex(Math.max(0.0, data.deadline[0] - candidate.latestTime),
                timeBucketWidth, timeBucketCount);
        int loadLimit = loadBucketIndex(Math.max(0.0, data.truckCapacity - candidate.remainingLoad),
                loadBucketWidth, loadBucketCount);
        for (int tb = 0; tb <= timeLimit; tb++) {
            for (int lb = 0; lb <= loadLimit; lb++) {
                List<BackwardSplitLabel> bucket = buckets[current][phase][tb][lb];
                if (bucket == null || bucket.isEmpty()) {
                    continue;
                }
                int write = 0;
                int size = bucket.size();
                for (int read = 0; read < size; read++) {
                    BackwardSplitLabel old = bucket.get(read);
                    if (old.active && dominatesBackwardSplit(candidate, old)) {
                        old.active = false;
                    } else {
                        bucket.set(write++, old);
                    }
                }
                for (int i = size - 1; i >= write; i--) {
                    bucket.remove(i);
                }
            }
        }
    }

    private boolean dominatesBackwardSplit(BackwardSplitLabel a, BackwardSplitLabel b) {
        if (a.current != b.current || a.atPrime != b.atPrime) {
            return false;
        }
        if ((a.coveredMask & ~b.coveredMask) != 0L) {
            return false;
        }
        if (a.remainingLoad + 1e-9 < b.remainingLoad) {
            return false;
        }
        if (a.latestTime + 1e-9 < b.latestTime) {
            return false;
        }
        if (!dominatesBackwardReferenceState(a, b)) {
            return false;
        }
        if (a.adjustedVehicleReducedCost > b.adjustedVehicleReducedCost + 1e-9) {
            return false;
        }
        if (!dominatesBackwardScheduleState(a, b)) {
            return false;
        }
        if ((a.reachableTruckMask & b.reachableTruckMask) != b.reachableTruckMask) {
            return false;
        }
        if ((a.reachableDroneMask & b.reachableDroneMask) != b.reachableDroneMask) {
            return false;
        }
        return a.futureReducedCost <= b.futureReducedCost + 1e-9;
    }

    private static boolean dominatesBackwardReferenceState(BackwardSplitLabel a, BackwardSplitLabel b) {
        if (a.backwardPi.length != b.backwardPi.length || a.backwardRho.length != b.backwardRho.length) {
            return false;
        }
        for (int i = 0; i < a.backwardPi.length; i++) {
            if (a.backwardPi[i] + 1e-9 < b.backwardPi[i]) {
                return false;
            }
        }
        double adjustedA = a.backwardC2 - a.backwardC1;
        double adjustedB = b.backwardC2 - b.backwardC1;
        for (int i = 0; i < a.backwardRho.length; i++) {
            if (a.backwardRho[i] + adjustedA > b.backwardRho[i] + adjustedB + 1e-9) {
                return false;
            }
        }
        return true;
    }

    private static boolean dominatesBackwardScheduleState(BackwardSplitLabel a, BackwardSplitLabel b) {
        if (a.backwardSlotReadyTimes.length != b.backwardSlotReadyTimes.length) {
            return false;
        }
        for (int i = 0; i < a.backwardSlotReadyTimes.length; i++) {
            if (a.backwardSlotReadyTimes[i] + 1e-9 < b.backwardSlotReadyTimes[i]) {
                return false;
            }
        }
        if (a.adjustedDroneReducedCosts.length != b.adjustedDroneReducedCosts.length) {
            return false;
        }
        for (int i = 0; i < a.adjustedDroneReducedCosts.length; i++) {
            if (a.adjustedDroneReducedCosts[i] > b.adjustedDroneReducedCosts[i] + 1e-9) {
                return false;
            }
        }
        return true;
    }

    private List<BackwardSplitLabel> backwardSplitBucketList(List<BackwardSplitLabel>[][][][] buckets, int node,
                                                             boolean atPrime, int timeBucketIdx, int loadBucketIdx) {
        int phase = atPrime ? 1 : 0;
        List<BackwardSplitLabel> bucket = buckets[node][phase][timeBucketIdx][loadBucketIdx];
        if (bucket == null) {
            bucket = new ArrayList<>();
            buckets[node][phase][timeBucketIdx][loadBucketIdx] = bucket;
        }
        return bucket;
    }

    private boolean isDominated(List<Label>[][] buckets, Label candidate,
                                int bucketCount, double bucketWidth) {
        int current = candidate.current;
        int limit = timeBucketIndex(candidate.time, bucketWidth, bucketCount);
        for (int b = 0; b <= limit; b++) {
            List<Label> bucket = buckets[current][b];
            if (bucket == null) {
                continue;
            }
            for (Label old : bucket) {
                if (old.active && dominates(old, candidate)) {
                    return true;
                }
            }
        }
        return false;
    }

    private void removeDominated(List<Label>[][] buckets, Label candidate,
                                 int bucketCount, double bucketWidth,
                                 PricingStats stats) {
        int current = candidate.current;
        int start = timeBucketIndex(candidate.time, bucketWidth, bucketCount);
        for (int b = start; b < bucketCount; b++) {
            List<Label> bucket = buckets[current][b];
            if (bucket == null || bucket.isEmpty()) {
                continue;
            }
            int write = 0;
            int size = bucket.size();
            for (int read = 0; read < size; read++) {
                Label old = bucket.get(read);
                if (old.active && dominates(candidate, old)) {
                    old.active = false;
                    stats.labelsRemovedByDominance++;
                } else {
                    bucket.set(write++, old);
                }
            }
            for (int i = size - 1; i >= write; i--) {
                bucket.remove(i);
            }
        }
    }

    private void trimBucket(List<Label> bucket, Label candidate, PricingStats stats) {
        if (config.maxLabelsPerBucket <= 0 || bucket.size() <= config.maxLabelsPerBucket) {
            return;
        }
        bucket.sort(Comparator.comparingDouble(l -> l.reducedCostSoFar + 0.001 * l.time));
        while (bucket.size() > config.maxLabelsPerBucket) {
            Label removed = bucket.remove(bucket.size() - 1);
            removed.active = false;
            stats.bucketTrimEvents++;
        }
        if (!candidate.active) {
            stats.labelsTrimmedBeforeQueue++;
        }
    }

    private boolean dominates(Label a, Label b) {
        if ((a.coveredMask & ~b.coveredMask) != 0L) {
            return false;
        }
        if (!dominatesSubsetRowState(a, b)) {
            return false;
        }
        return a.time <= b.time + 1e-9 && a.load <= b.load + 1e-9
                && a.reducedCostSoFar <= b.reducedCostSoFar + 1e-9;
    }

    private static boolean dominatesSubsetRowState(Label a, Label b) {
        if (a.subsetRowResidues == null || b.subsetRowResidues == null) {
            return a.subsetRowResidues == b.subsetRowResidues;
        }
        if (a.subsetRowResidueScore > b.subsetRowResidueScore) {
            return false;
        }
        if (a.subsetRowResidues.length != b.subsetRowResidues.length) {
            return false;
        }
        for (int i = 0; i < a.subsetRowResidues.length; i++) {
            if (a.subsetRowResidues[i] > b.subsetRowResidues[i]) {
                return false;
            }
        }
        return true;
    }

    private static int residueScore(int[] residues) {
        if (residues == null) {
            return 0;
        }
        int sum = 0;
        for (int residue : residues) {
            sum += residue;
        }
        return sum;
    }

    private List<Label> bucketList(List<Label>[][] buckets, int node, int bucketIdx) {
        List<Label> bucket = buckets[node][bucketIdx];
        if (bucket == null) {
            bucket = new ArrayList<>();
            buckets[node][bucketIdx] = bucket;
        }
        return bucket;
    }

    private double pricingTimeBucketWidth(int bucketCount) {
        double horizon = 0.0;
        for (int i = 1; i <= data.n; i++) {
            horizon = Math.max(horizon, data.deadline[i] + data.truckService[i] + data.truckTime[i][0]);
        }
        return Math.max(1.0, horizon / Math.max(1, bucketCount));
    }

    private double pricingLoadBucketWidth(int bucketCount) {
        return Math.max(1.0, data.truckCapacity / Math.max(1, bucketCount));
    }

    private static int timeBucketIndex(double time, double bucketWidth, int bucketCount) {
        if (time <= 0.0) {
            return 0;
        }
        int idx = (int) Math.floor(time / bucketWidth);
        if (idx < 0) {
            return 0;
        }
        if (idx >= bucketCount) {
            return bucketCount - 1;
        }
        return idx;
    }

    private static int loadBucketIndex(double load, double bucketWidth, int bucketCount) {
        if (load <= 0.0) {
            return 0;
        }
        int idx = (int) Math.floor(load / bucketWidth);
        if (idx < 0) {
            return 0;
        }
        if (idx >= bucketCount) {
            return bucketCount - 1;
        }
        return idx;
    }

    private static long customerBit(int customer) {
        return 1L << (customer - 1);
    }

    private static BitSet bitSetFromMask(long mask, int n) {
        BitSet covered = new BitSet(n + 1);
        for (int c = 1; c <= n; c++) {
            if ((mask & customerBit(c)) != 0L) {
                covered.set(c);
            }
        }
        return covered;
    }

    private static boolean respectsForbidden(RouteColumn route, ForbiddenContext forbidden) {
        for (int i = 0; i < route.truckStops.size() - 1; i++) {
            if (forbidden.truck(route.truckStops.get(i), route.truckStops.get(i + 1))) {
                return false;
            }
        }
        for (DroneSchedule schedule : route.schedules) {
            if (!schedule.isEmpty() && forbidden.droneConflict(schedule.launch, schedule.customerMask)) {
                return false;
            }
        }
        return true;
    }

    private static boolean satisfiesRequired(RouteColumn route, RequiredContext required) {
        for (Arc arc : required.truckArcs) {
            if (route.truckArcCoeff(arc.a, arc.b) <= 0) {
                return false;
            }
        }
        for (Arc arc : required.droneDispatches) {
            if (route.droneDispatchCoeff(arc.a, arc.b) <= 0) {
                return false;
            }
        }
        return true;
    }

    static String key(int a, int b) {
        return a + "," + b;
    }

    private static double elapsed(long start) {
        return (System.currentTimeMillis() - start) / 1000.0;
    }

    private boolean shouldStopOnSaturatedPool(CandidatePool candidatePool, long pricingStart,
                                              PricingStats stats) {
        if (config.exactMode || config.pricingTimeLimitSeconds <= 0.0) {
            return false;
        }
        int defaultLimit = Math.max(config.columnsPerPricing,
                config.columnsPerPricing * Math.max(1, config.pricingPoolMultiplier));
        if (candidatePool.limit > defaultLimit) {
            return false;
        }
        if (!candidatePool.isFull() || stats.negativeRoutesSeen < candidatePool.limit * 2) {
            return false;
        }
        double minSeconds = Math.min(4.0, Math.max(0.75, 0.05 * config.pricingTimeLimitSeconds));
        return stats.labelsProcessed >= 30_000 && elapsed(pricingStart) >= minSeconds;
    }

    static final class PricingResult {
        final List<RouteColumn> columns;
        final boolean interrupted;
        final List<RouteColumn> pool;
        final PricingStats stats;

        PricingResult(List<RouteColumn> columns, boolean interrupted, List<RouteColumn> pool,
                      PricingStats stats) {
            this.columns = columns;
            this.interrupted = interrupted;
            this.pool = pool;
            this.stats = stats;
        }

        boolean provesNoNegativeColumns() {
            return columns.isEmpty() && stats.provenNoNegative;
        }
    }

    private static final class ScoredRoute {
        final RouteColumn route;
        final double reducedCost;

        ScoredRoute(RouteColumn route, double reducedCost) {
            this.route = route;
            this.reducedCost = reducedCost;
        }
    }

    static final class PricingStats {
        int labelsProcessed;
        int inactiveLabelsSkipped;
        int labelsDominatedOnInsert;
        int labelsRemovedByDominance;
        int labelsTrimmedBeforeQueue;
        int bucketTrimEvents;
        int negativeRoutesSeen;
        int duplicateRoutesSkipped;
        int poolInsertions;
        int poolRejections;
        int candidateRoutes;
        int selectedRoutes;
        int backwardLabelsProcessed;
        int bucketArcIterations;
        int bucketArcTruckPruned;
        int bucketArcSchedulePruned;
        boolean interrupted;
        boolean labelLimitHit;
        boolean scheduleLimitHit;
        boolean neighborhoodTruncated;
        boolean provenNoNegative;
        boolean stabilizedPricing;
        boolean timeInterrupted;
        boolean proofMode;
        boolean candidatePoolSaturatedStop;
        boolean mipProofPricing;
        boolean alternatePricing;
        boolean splitBidirectional;
        boolean slotExpandedBidirectional;

        boolean bucketTrimmed() {
            return bucketTrimEvents > 0;
        }

        boolean completeImprovingRouteEnumeration() {
            return !interrupted
                    && !timeInterrupted
                    && !labelLimitHit
                    && !scheduleLimitHit
                    && !bucketTrimmed()
                    && !neighborhoodTruncated
                    && !candidatePoolSaturatedStop
                    && poolRejections == 0;
        }

        void markStabilized() {
            stabilizedPricing = true;
            provenNoNegative = false;
        }

        String notProvenReasons() {
            List<String> reasons = new ArrayList<>();
            if (timeInterrupted) {
                reasons.add("pricing time limit");
            }
            if (labelLimitHit) {
                reasons.add("label limit");
            }
            if (scheduleLimitHit) {
                reasons.add("schedule cap");
            }
            if (bucketTrimmed()) {
                reasons.add("bucket trim");
            }
            if (neighborhoodTruncated) {
                reasons.add("neighborhood truncation");
            }
            if (stabilizedPricing) {
                reasons.add("stabilized pricing pass");
            }
            if (candidatePoolSaturatedStop) {
                reasons.add("candidate pool saturated");
            }
            if (poolRejections > 0) {
                reasons.add("inspection pool cap");
            }
            if (reasons.isEmpty() && !provenNoNegative) {
                reasons.add("pricing did not prove absence of negative columns");
            }
            return String.join(", ", reasons);
        }

        String summary() {
            return String.format(
                    "labels=%d bwd=%d inactive=%d cand=%d selected=%d neg=%d dup=%d poolReject=%d trim=%d barc=%d/%d/%d schedCap=%s labelCap=%s neighCap=%s time=%s poolStop=%s proof=%s%s%s",
                    labelsProcessed,
                    backwardLabelsProcessed,
                    inactiveLabelsSkipped,
                    candidateRoutes,
                    selectedRoutes,
                    negativeRoutesSeen,
                    duplicateRoutesSkipped,
                    poolRejections,
                    bucketTrimEvents,
                    bucketArcIterations,
                    bucketArcTruckPruned,
                    bucketArcSchedulePruned,
                    scheduleLimitHit,
                    labelLimitHit,
                    neighborhoodTruncated,
                    timeInterrupted,
                    candidatePoolSaturatedStop,
                    provenNoNegative,
                    proofMode ? " finalProof" : "",
                    stabilizedPricing ? " stabilized" : "")
                    + (mipProofPricing ? " mipProof" : "")
                    + (alternatePricing ? " altSpr" : "")
                    + (splitBidirectional ? " splitBidir" : "")
                    + (slotExpandedBidirectional ? " slotBidir" : "");
        }
    }

    private static final class CandidatePool {
        final int limit;
        private final PriorityQueue<CandidateRoute> heap;

        CandidatePool(int limit) {
            this.limit = Math.max(1, limit);
            this.heap = new PriorityQueue<>((a, b) -> Double.compare(b.reducedCost, a.reducedCost));
        }

        boolean isFull() {
            return heap.size() >= limit;
        }

        boolean add(RouteColumn route, double reducedCost) {
            CandidateRoute candidate = new CandidateRoute(route, reducedCost);
            if (heap.size() < limit) {
                heap.add(candidate);
                return true;
            }
            CandidateRoute worst = heap.peek();
            if (worst != null && reducedCost < worst.reducedCost - 1e-9) {
                heap.poll();
                heap.add(candidate);
                return true;
            }
            return false;
        }

        List<RouteColumn> toSortedRoutes() {
            List<CandidateRoute> candidates = new ArrayList<>(heap);
            candidates.sort(Comparator.comparingDouble(c -> c.reducedCost));
            List<RouteColumn> out = new ArrayList<>(candidates.size());
            for (CandidateRoute candidate : candidates) {
                out.add(candidate.route);
            }
            return out;
        }
    }

    private static final class CandidateRoute {
        final RouteColumn route;
        final double reducedCost;

        CandidateRoute(RouteColumn route, double reducedCost) {
            this.route = route;
            this.reducedCost = reducedCost;
        }
    }

    private static final class BackwardResourceState {
        final double[] pi;
        final double[] rho;
        final double c1;
        final double c2;
        final double minPi;
        final double maxRho;

        BackwardResourceState(double[] pi, double[] rho, double c1, double c2) {
            this.pi = java.util.Arrays.copyOf(pi, pi.length);
            this.rho = java.util.Arrays.copyOf(rho, rho.length);
            this.c1 = c1;
            this.c2 = c2;
            double min = this.pi.length == 0 ? Double.POSITIVE_INFINITY : this.pi[0];
            for (int i = 1; i < this.pi.length; i++) {
                if (this.pi[i] < min) {
                    min = this.pi[i];
                }
            }
            this.minPi = min;
            double max = 0.0;
            for (double value : this.rho) {
                if (value > max) {
                    max = value;
                }
            }
            this.maxRho = max;
        }

        static BackwardResourceState root(double latestDepot, int droneSlotCount) {
            double[] pi = new double[droneSlotCount + 1];
            java.util.Arrays.fill(pi, latestDepot);
            return new BackwardResourceState(pi, new double[droneSlotCount + 1], 0.0, 0.0);
        }
    }

    private final class ScheduleBucketProfile {
        private final List<DroneSchedule>[][][] forwardSchedules;
        private final List<DroneSchedule>[][][] backwardSchedules;
        private final long[][][] forwardMaskUnion;
        private final long[][][] backwardMaskUnion;
        private final int timeBucketCount;
        private final int loadBucketCount;
        private final double timeBucketWidth;
        private final double loadBucketWidth;

        @SuppressWarnings("unchecked")
        ScheduleBucketProfile(int d, int timeBucketCount, double timeBucketWidth,
                              int loadBucketCount, double loadBucketWidth,
                              boolean upToD) {
            this.timeBucketCount = Math.max(1, timeBucketCount);
            this.loadBucketCount = Math.max(1, loadBucketCount);
            this.timeBucketWidth = Math.max(1.0, timeBucketWidth);
            this.loadBucketWidth = Math.max(1.0, loadBucketWidth);
            this.forwardSchedules = new List[data.n + 1][this.timeBucketCount][this.loadBucketCount];
            this.backwardSchedules = new List[data.n + 1][this.timeBucketCount][this.loadBucketCount];
            this.forwardMaskUnion = new long[data.n + 1][this.timeBucketCount][this.loadBucketCount];
            this.backwardMaskUnion = new long[data.n + 1][this.timeBucketCount][this.loadBucketCount];
            if (d <= 0) {
                return;
            }
            for (int launch = 1; launch <= data.n; launch++) {
                List<DroneSchedule> all = upToD
                        ? schedules.schedulesByLatestStartUpTo(launch, d)
                        : schedules.schedulesByLatestStart(launch, d);
                if (all.isEmpty()) {
                    continue;
                }
                for (int tb = 0; tb < this.timeBucketCount; tb++) {
                    double arrivalLower = tb * this.timeBucketWidth;
                    double latestUpper = Math.max(0.0, data.deadline[0] - tb * this.timeBucketWidth);
                    for (int lb = 0; lb < this.loadBucketCount; lb++) {
                        double loadLower = lb * this.loadBucketWidth;
                        double remainingUpper = Math.max(0.0, data.truckCapacity - lb * this.loadBucketWidth);
                        List<DroneSchedule> forward = new ArrayList<>();
                        List<DroneSchedule> backward = new ArrayList<>();
                        int feasibleByStart = latestStartPrefix(all, arrivalLower);
                        for (int si = 0; si < feasibleByStart; si++) {
                            DroneSchedule schedule = all.get(si);
                            if (loadLower + schedule.demand <= data.truckCapacity + 1e-7) {
                                forward.add(schedule);
                            }
                        }
                        for (DroneSchedule schedule : all) {
                            if (remainingUpper - schedule.demand < -1e-9) {
                                continue;
                            }
                            double latestBeforePrev = backwardLatestTimeAfterService(launch, latestUpper, schedule);
                            if (latestBeforePrev < data.truckTime[0][launch] - 1e-9) {
                                continue;
                            }
                            backward.add(schedule);
                        }
                        forwardSchedules[launch][tb][lb] = forward;
                        backwardSchedules[launch][tb][lb] = backward;
                        forwardMaskUnion[launch][tb][lb] = maskUnion(forward);
                        backwardMaskUnion[launch][tb][lb] = maskUnion(backward);
                    }
                }
            }
        }

        List<DroneSchedule> forwardSchedules(int launch, double arrival, double load) {
            if (launch <= 0 || launch > data.n) {
                return List.of();
            }
            int tb = timeBucketIndex(arrival, timeBucketWidth, timeBucketCount);
            int lb = loadBucketIndex(load, loadBucketWidth, loadBucketCount);
            List<DroneSchedule> out = forwardSchedules[launch][tb][lb];
            return out == null ? List.of() : out;
        }

        List<DroneSchedule> backwardSchedules(int launch, double latestTime, double remainingLoad) {
            if (launch <= 0 || launch > data.n) {
                return List.of();
            }
            int tb = timeBucketIndex(Math.max(0.0, data.deadline[0] - latestTime), timeBucketWidth, timeBucketCount);
            int lb = loadBucketIndex(Math.max(0.0, data.truckCapacity - remainingLoad), loadBucketWidth, loadBucketCount);
            List<DroneSchedule> out = backwardSchedules[launch][tb][lb];
            return out == null ? List.of() : out;
        }

        long forwardMaskUnion(int launch, double arrival, double load) {
            if (launch <= 0 || launch > data.n) {
                return 0L;
            }
            int tb = timeBucketIndex(arrival, timeBucketWidth, timeBucketCount);
            int lb = loadBucketIndex(load, loadBucketWidth, loadBucketCount);
            return forwardMaskUnion[launch][tb][lb];
        }

        long backwardMaskUnion(int launch, double latestTime, double remainingLoad) {
            if (launch <= 0 || launch > data.n) {
                return 0L;
            }
            int tb = timeBucketIndex(Math.max(0.0, data.deadline[0] - latestTime), timeBucketWidth, timeBucketCount);
            int lb = loadBucketIndex(Math.max(0.0, data.truckCapacity - remainingLoad), loadBucketWidth, loadBucketCount);
            return backwardMaskUnion[launch][tb][lb];
        }

        private long maskUnion(List<DroneSchedule> schedules) {
            long mask = 0L;
            if (schedules == null) {
                return 0L;
            }
            for (DroneSchedule schedule : schedules) {
                if (schedule != null) {
                    mask |= schedule.customerMask;
                }
            }
            return mask;
        }
    }

    private final class SplitBucketReachability {
        private final boolean[][][] primeLive;
        private final boolean[][][] vehicleLive;
        private final boolean[][][] primeSourceReach;
        private final boolean[][][] vehicleSourceReach;
        private final boolean[][][] primeSourcePrefix;
        private final boolean[][][] vehicleSourcePrefix;
        private final int[][][][] forwardSuccessors;
        private final int[][][][] backwardPredecessors;
        private final List<DroneSchedule>[][][] forwardLiveSchedules;
        private final List<DroneSchedule>[][][] backwardLiveSchedules;
        private final int timeBucketCount;
        private final int loadBucketCount;
        private final double timeBucketWidth;
        private final double loadBucketWidth;

        @SuppressWarnings("unchecked")
        SplitBucketReachability(int d, PricingContext context,
                                ScheduleBucketProfile scheduleProfile,
                                ForbiddenContext forbidden,
                                PricingStats stats) {
            this.timeBucketCount = Math.max(1, config.pricingTimeBuckets);
            this.loadBucketCount = Math.max(1, config.splitPricingLoadBuckets);
            this.timeBucketWidth = pricingTimeBucketWidth(timeBucketCount);
            this.loadBucketWidth = pricingLoadBucketWidth(loadBucketCount);
            this.primeLive = new boolean[data.n + 1][timeBucketCount][loadBucketCount];
            this.vehicleLive = new boolean[data.n + 1][timeBucketCount][loadBucketCount];
            this.primeSourceReach = new boolean[data.n + 1][timeBucketCount][loadBucketCount];
            this.vehicleSourceReach = new boolean[data.n + 1][timeBucketCount][loadBucketCount];
            this.primeSourcePrefix = new boolean[data.n + 1][timeBucketCount][loadBucketCount];
            this.vehicleSourcePrefix = new boolean[data.n + 1][timeBucketCount][loadBucketCount];
            this.forwardSuccessors = new int[data.n + 1][timeBucketCount][loadBucketCount][];
            this.backwardPredecessors = new int[data.n + 1][timeBucketCount][loadBucketCount][];
            this.forwardLiveSchedules = new List[data.n + 1][timeBucketCount][loadBucketCount];
            this.backwardLiveSchedules = new List[data.n + 1][timeBucketCount][loadBucketCount];

            buildInitialForwardTruckArcProfiles(d, context, forbidden);
            buildInitialForwardScheduleArcProfiles(scheduleProfile, forbidden);
            int iterations = runBucketArcElimination(d, stats);
            if (stats != null) {
                stats.bucketArcIterations += iterations;
            }
            buildBackwardArcProfiles(context, forbidden);
            buildBackwardScheduleProfiles(scheduleProfile, forbidden);
        }

        boolean live(int node, boolean atPrime, double time, double load) {
            int tb = timeBucketIndex(time, timeBucketWidth, timeBucketCount);
            int lb = loadBucketIndex(load, loadBucketWidth, loadBucketCount);
            return atPrime ? primeStateUsable(node, tb, lb) : vehicleStateUsable(node, tb, lb);
        }

        boolean reachableFromSource(int node, boolean atPrime, double latestTime, double remainingLoad) {
            int tb = timeBucketIndex(Math.max(0.0, latestTime), timeBucketWidth, timeBucketCount);
            int lb = loadBucketIndex(Math.max(0.0, remainingLoad), loadBucketWidth, loadBucketCount);
            return atPrime ? primeSourcePrefix[node][tb][lb] : vehicleSourcePrefix[node][tb][lb];
        }

        int[] forwardSuccessors(int node, double time, double load) {
            int tb = timeBucketIndex(time, timeBucketWidth, timeBucketCount);
            int lb = loadBucketIndex(load, loadBucketWidth, loadBucketCount);
            int[] out = forwardSuccessors[node][tb][lb];
            return out == null ? new int[0] : out;
        }

        int[] backwardPredecessors(int node, double latestTime, double remainingLoad) {
            int tb = timeBucketIndex(Math.max(0.0, data.deadline[0] - latestTime), timeBucketWidth, timeBucketCount);
            int lb = loadBucketIndex(Math.max(0.0, data.truckCapacity - remainingLoad), loadBucketWidth, loadBucketCount);
            int[] out = backwardPredecessors[node][tb][lb];
            return out == null ? new int[0] : out;
        }

        List<DroneSchedule> forwardSchedules(int node, double time, double load) {
            int tb = timeBucketIndex(time, timeBucketWidth, timeBucketCount);
            int lb = loadBucketIndex(load, loadBucketWidth, loadBucketCount);
            List<DroneSchedule> out = forwardLiveSchedules[node][tb][lb];
            return out == null ? List.of() : out;
        }

        List<DroneSchedule> backwardSchedules(int node, double latestTime, double remainingLoad) {
            int tb = timeBucketIndex(Math.max(0.0, data.deadline[0] - latestTime), timeBucketWidth, timeBucketCount);
            int lb = loadBucketIndex(Math.max(0.0, data.truckCapacity - remainingLoad), loadBucketWidth, loadBucketCount);
            List<DroneSchedule> out = backwardLiveSchedules[node][tb][lb];
            return out == null ? List.of() : out;
        }

        private void buildInitialForwardTruckArcProfiles(int d, PricingContext context, ForbiddenContext forbidden) {
            for (int node = 0; node <= data.n; node++) {
                for (int tb = 0; tb < timeBucketCount; tb++) {
                    double timeLower = tb * timeBucketWidth;
                    for (int lb = 0; lb < loadBucketCount; lb++) {
                        double loadLower = lb * loadBucketWidth;
                        int[] candidates = context.successors(node, timeLower, loadLower);
                        int[] tmp = new int[candidates.length];
                        int count = 0;
                        for (int next : candidates) {
                            if (forbidden.truck(node, next)) {
                                continue;
                            }
                            if (truckTargetBucket(node, next, timeLower, loadLower, d) >= 0) {
                                tmp[count++] = next;
                            }
                        }
                        forwardSuccessors[node][tb][lb] = java.util.Arrays.copyOf(tmp, count);
                    }
                }
            }
        }

        private void buildInitialForwardScheduleArcProfiles(ScheduleBucketProfile scheduleProfile,
                                                            ForbiddenContext forbidden) {
            for (int node = 0; node <= data.n; node++) {
                for (int tb = 0; tb < timeBucketCount; tb++) {
                    for (int lb = 0; lb < loadBucketCount; lb++) {
                        forwardLiveSchedules[node][tb][lb] = List.of();
                    }
                }
            }
            for (int node = 1; node <= data.n; node++) {
                for (int tb = 0; tb < timeBucketCount; tb++) {
                    double timeLower = tb * timeBucketWidth;
                    for (int lb = 0; lb < loadBucketCount; lb++) {
                        double loadLower = lb * loadBucketWidth;
                        List<DroneSchedule> forward = new ArrayList<>();
                        for (DroneSchedule schedule : scheduleProfile.forwardSchedules(node, timeLower, loadLower)) {
                            if (forbidden.droneConflict(node, schedule.customerMask)) {
                                continue;
                            }
                            if (serviceTargetBucket(node, timeLower, loadLower, schedule) >= 0) {
                                forward.add(schedule);
                            }
                        }
                        forwardLiveSchedules[node][tb][lb] = forward;
                    }
                }
            }
        }

        private int runBucketArcElimination(int d, PricingStats stats) {
            int iterations = 0;
            boolean pruned;
            do {
                iterations++;
                recomputeSinkReachabilityFromCurrentArcs(d);
                recomputeSourceReachabilityFromCurrentArcs(d);
                buildSourcePrefixes(primeSourceReach, primeSourcePrefix);
                buildSourcePrefixes(vehicleSourceReach, vehicleSourcePrefix);
                pruned = pruneCurrentBucketArcs(d, stats);
            } while (pruned);
            recomputeSinkReachabilityFromCurrentArcs(d);
            recomputeSourceReachabilityFromCurrentArcs(d);
            buildSourcePrefixes(primeSourceReach, primeSourcePrefix);
            buildSourcePrefixes(vehicleSourceReach, vehicleSourcePrefix);
            return iterations;
        }

        private void recomputeSinkReachabilityFromCurrentArcs(int d) {
            clearBooleanCube(primeLive);
            clearBooleanCube(vehicleLive);
            boolean changed = true;
            while (changed) {
                changed = false;
                for (int tb = timeBucketCount - 1; tb >= 0; tb--) {
                    double timeLower = tb * timeBucketWidth;
                    for (int lb = loadBucketCount - 1; lb >= 0; lb--) {
                        double loadLower = lb * loadBucketWidth;
                        for (int node = 0; node <= data.n; node++) {
                            if (!primeLive[node][tb][lb]
                                    && primeCanReachSinkFromCurrentArcs(node, tb, lb, timeLower, loadLower, d)) {
                                primeLive[node][tb][lb] = true;
                                changed = true;
                            }
                        }
                        for (int node = 1; node <= data.n; node++) {
                            if (!vehicleLive[node][tb][lb]
                                    && vehicleCanReachSinkFromCurrentArcs(node, tb, lb, timeLower, loadLower)) {
                                vehicleLive[node][tb][lb] = true;
                                changed = true;
                            }
                        }
                    }
                }
            }
        }

        private boolean primeCanReachSinkFromCurrentArcs(int node, int tb, int lb,
                                                         double timeLower, double loadLower, int d) {
            if (node != 0 && timeLower + data.truckTime[node][0] <= data.deadline[0] + 1e-7) {
                return true;
            }
            int[] arcs = forwardSuccessors[node][tb][lb];
            if (arcs == null) {
                return false;
            }
            for (int next : arcs) {
                int packed = truckTargetBucket(node, next, timeLower, loadLower, d);
                if (packed < 0) {
                    continue;
                }
                int ntb = packed >>> 16;
                int nlb = packed & 0xffff;
                if (vehicleLive[next][ntb][nlb]) {
                    return true;
                }
            }
            return false;
        }

        private boolean vehicleCanReachSinkFromCurrentArcs(int node, int tb, int lb,
                                                           double timeLower, double loadLower) {
            int emptyTarget = serviceTargetBucket(node, timeLower, loadLower, DroneSchedule.EMPTY);
            if (emptyTarget >= 0) {
                int ntb = emptyTarget >>> 16;
                int nlb = emptyTarget & 0xffff;
                if (primeLive[node][ntb][nlb]) {
                    return true;
                }
            }
            List<DroneSchedule> schedules = forwardLiveSchedules[node][tb][lb];
            if (schedules == null || schedules.isEmpty()) {
                return false;
            }
            for (DroneSchedule schedule : schedules) {
                int packed = serviceTargetBucket(node, timeLower, loadLower, schedule);
                if (packed < 0) {
                    continue;
                }
                int ntb = packed >>> 16;
                int nlb = packed & 0xffff;
                if (primeLive[node][ntb][nlb]) {
                    return true;
                }
            }
            return false;
        }

        private void recomputeSourceReachabilityFromCurrentArcs(int d) {
            clearBooleanCube(primeSourceReach);
            clearBooleanCube(vehicleSourceReach);
            clearBooleanCube(primeSourcePrefix);
            clearBooleanCube(vehicleSourcePrefix);
            if (!primeLive[0][0][0]) {
                return;
            }
            primeSourceReach[0][0][0] = true;
            boolean changed = true;
            while (changed) {
                changed = false;
                for (int tb = 0; tb < timeBucketCount; tb++) {
                    double timeLower = tb * timeBucketWidth;
                    for (int lb = 0; lb < loadBucketCount; lb++) {
                        double loadLower = lb * loadBucketWidth;
                        for (int node = 0; node <= data.n; node++) {
                            if (primeSourceReach[node][tb][lb]
                                    && primeLive[node][tb][lb]
                                    && propagatePrimeSourceThroughCurrentArcs(node, tb, lb, timeLower, loadLower, d)) {
                                changed = true;
                            }
                        }
                        for (int node = 1; node <= data.n; node++) {
                            if (vehicleSourceReach[node][tb][lb]
                                    && vehicleLive[node][tb][lb]
                                    && propagateVehicleSourceThroughCurrentArcs(node, tb, lb, timeLower, loadLower)) {
                                changed = true;
                            }
                        }
                    }
                }
            }
        }

        private boolean propagatePrimeSourceThroughCurrentArcs(int node, int tb, int lb,
                                                               double timeLower, double loadLower, int d) {
            boolean changed = false;
            int[] arcs = forwardSuccessors[node][tb][lb];
            if (arcs == null) {
                return false;
            }
            for (int next : arcs) {
                int packed = truckTargetBucket(node, next, timeLower, loadLower, d);
                if (packed < 0) {
                    continue;
                }
                int ntb = packed >>> 16;
                int nlb = packed & 0xffff;
                if (vehicleLive[next][ntb][nlb] && !vehicleSourceReach[next][ntb][nlb]) {
                    vehicleSourceReach[next][ntb][nlb] = true;
                    changed = true;
                }
            }
            return changed;
        }

        private boolean propagateVehicleSourceThroughCurrentArcs(int node, int tb, int lb,
                                                                 double timeLower, double loadLower) {
            boolean changed = false;
            int emptyTarget = serviceTargetBucket(node, timeLower, loadLower, DroneSchedule.EMPTY);
            if (emptyTarget >= 0) {
                int ntb = emptyTarget >>> 16;
                int nlb = emptyTarget & 0xffff;
                if (primeLive[node][ntb][nlb] && !primeSourceReach[node][ntb][nlb]) {
                    primeSourceReach[node][ntb][nlb] = true;
                    changed = true;
                }
            }
            List<DroneSchedule> schedules = forwardLiveSchedules[node][tb][lb];
            if (schedules == null || schedules.isEmpty()) {
                return changed;
            }
            for (DroneSchedule schedule : schedules) {
                int packed = serviceTargetBucket(node, timeLower, loadLower, schedule);
                if (packed < 0) {
                    continue;
                }
                int ntb = packed >>> 16;
                int nlb = packed & 0xffff;
                if (primeLive[node][ntb][nlb] && !primeSourceReach[node][ntb][nlb]) {
                    primeSourceReach[node][ntb][nlb] = true;
                    changed = true;
                }
            }
            return changed;
        }

        private boolean pruneCurrentBucketArcs(int d, PricingStats stats) {
            int truckPruned = 0;
            int schedulePruned = 0;
            for (int node = 0; node <= data.n; node++) {
                for (int tb = 0; tb < timeBucketCount; tb++) {
                    double timeLower = tb * timeBucketWidth;
                    for (int lb = 0; lb < loadBucketCount; lb++) {
                        double loadLower = lb * loadBucketWidth;
                        int[] arcs = forwardSuccessors[node][tb][lb];
                        if (arcs != null && arcs.length > 0) {
                            int write = 0;
                            boolean tailUsable = primeStateUsable(node, tb, lb);
                            for (int next : arcs) {
                                if (tailUsable && truckArcTargetUsable(node, next, timeLower, loadLower, d)) {
                                    arcs[write++] = next;
                                }
                            }
                            if (write < arcs.length) {
                                truckPruned += arcs.length - write;
                                forwardSuccessors[node][tb][lb] = java.util.Arrays.copyOf(arcs, write);
                            }
                        }
                    }
                }
            }

            for (int node = 1; node <= data.n; node++) {
                for (int tb = 0; tb < timeBucketCount; tb++) {
                    double timeLower = tb * timeBucketWidth;
                    for (int lb = 0; lb < loadBucketCount; lb++) {
                        double loadLower = lb * loadBucketWidth;
                        List<DroneSchedule> schedules = forwardLiveSchedules[node][tb][lb];
                        if (schedules == null || schedules.isEmpty()) {
                            continue;
                        }
                        int write = 0;
                        int size = schedules.size();
                        boolean tailUsable = vehicleStateUsable(node, tb, lb);
                        for (int read = 0; read < size; read++) {
                            DroneSchedule schedule = schedules.get(read);
                            if (tailUsable && serviceArcTargetUsable(node, timeLower, loadLower, schedule)) {
                                schedules.set(write++, schedule);
                            }
                        }
                        if (write < size) {
                            schedulePruned += size - write;
                            for (int i = size - 1; i >= write; i--) {
                                schedules.remove(i);
                            }
                        }
                    }
                }
            }
            if (stats != null) {
                stats.bucketArcTruckPruned += truckPruned;
                stats.bucketArcSchedulePruned += schedulePruned;
            }
            return truckPruned > 0 || schedulePruned > 0;
        }

        private boolean truckArcTargetUsable(int node, int next, double timeLower, double loadLower, int d) {
            int packed = truckTargetBucket(node, next, timeLower, loadLower, d);
            if (packed < 0) {
                return false;
            }
            int ntb = packed >>> 16;
            int nlb = packed & 0xffff;
            return vehicleStateUsable(next, ntb, nlb);
        }

        private boolean serviceArcTargetUsable(int node, double timeLower, double loadLower,
                                               DroneSchedule schedule) {
            int packed = serviceTargetBucket(node, timeLower, loadLower, schedule);
            if (packed < 0) {
                return false;
            }
            int ntb = packed >>> 16;
            int nlb = packed & 0xffff;
            return primeStateUsable(node, ntb, nlb);
        }

        private boolean primeStateUsable(int node, int tb, int lb) {
            return primeLive[node][tb][lb] && primeSourcePrefix[node][tb][lb];
        }

        private boolean vehicleStateUsable(int node, int tb, int lb) {
            return vehicleLive[node][tb][lb] && vehicleSourcePrefix[node][tb][lb];
        }

        private int truckTargetBucket(int node, int next, double timeLower, double loadLower, int d) {
            double arrival = timeLower + data.truckTime[node][next];
            if (arrival > data.deadline[next] + 1e-7) {
                return -1;
            }
            double nextLoad = loadLower + data.demand[next];
            if (node == 0) {
                nextLoad += d * data.droneEquipmentWeight;
            }
            if (nextLoad > data.truckCapacity + 1e-7) {
                return -1;
            }
            if (arrival + data.truckService[next] + data.truckTime[next][0] > data.deadline[0] + 1e-7) {
                return -1;
            }
            int ntb = timeBucketIndex(arrival, timeBucketWidth, timeBucketCount);
            int nlb = loadBucketIndex(nextLoad, loadBucketWidth, loadBucketCount);
            return (ntb << 16) | nlb;
        }

        private int serviceTargetBucket(int node, double timeLower, double loadLower,
                                        DroneSchedule schedule) {
            if (node <= 0) {
                return -1;
            }
            if (!schedule.isEmpty() && timeLower > schedule.latestStart + 1e-7) {
                return -1;
            }
            double nextLoad = loadLower + schedule.demand;
            if (nextLoad > data.truckCapacity + 1e-7) {
                return -1;
            }
            double dwell = Math.max(data.truckService[node], schedule.makespan);
            double nextTime = timeLower + dwell;
            if (nextTime + data.truckTime[node][0] > data.deadline[0] + 1e-7) {
                return -1;
            }
            int ntb = timeBucketIndex(nextTime, timeBucketWidth, timeBucketCount);
            int nlb = loadBucketIndex(nextLoad, loadBucketWidth, loadBucketCount);
            return (ntb << 16) | nlb;
        }

        private void buildBackwardArcProfiles(PricingContext context, ForbiddenContext forbidden) {
            for (int node = 0; node <= data.n; node++) {
                for (int tb = 0; tb < timeBucketCount; tb++) {
                    double latestUpper = Math.max(0.0, data.deadline[0] - tb * timeBucketWidth);
                    for (int lb = 0; lb < loadBucketCount; lb++) {
                        double remainingUpper = Math.max(0.0, data.truckCapacity - lb * loadBucketWidth);
                        backwardPredecessors[node][tb][lb] =
                                buildBackwardPredecessors(node, latestUpper, remainingUpper, context, forbidden);
                    }
                }
            }
        }

        private void buildBackwardScheduleProfiles(ScheduleBucketProfile scheduleProfile,
                                                   ForbiddenContext forbidden) {
            for (int node = 0; node <= data.n; node++) {
                for (int tb = 0; tb < timeBucketCount; tb++) {
                    for (int lb = 0; lb < loadBucketCount; lb++) {
                        backwardLiveSchedules[node][tb][lb] = List.of();
                    }
                }
            }
            for (int node = 1; node <= data.n; node++) {
                for (int tb = 0; tb < timeBucketCount; tb++) {
                    double latestUpper = Math.max(0.0, data.deadline[0] - tb * timeBucketWidth);
                    for (int lb = 0; lb < loadBucketCount; lb++) {
                        double remainingUpper = Math.max(0.0, data.truckCapacity - lb * loadBucketWidth);
                        List<DroneSchedule> backward = new ArrayList<>();
                        for (DroneSchedule schedule : scheduleProfile.backwardSchedules(node, latestUpper, remainingUpper)) {
                            if (forbidden.droneConflict(node, schedule.customerMask)) {
                                continue;
                            }
                            double nextRemaining = remainingUpper - schedule.demand;
                            double nextLatest = backwardLatestTimeAfterService(node, latestUpper, schedule);
                            if (reachableFromSource(node, false, nextLatest, nextRemaining)) {
                                backward.add(schedule);
                            }
                        }
                        backwardLiveSchedules[node][tb][lb] = backward;
                    }
                }
            }
        }

        private int[] buildBackwardPredecessors(int node, double latestUpper, double remainingUpper,
                                                PricingContext context, ForbiddenContext forbidden) {
            int[] candidates = context.predecessors(node, latestUpper, remainingUpper);
            int[] tmp = new int[candidates.length];
            int count = 0;
            for (int prev : candidates) {
                if (forbidden.truck(prev, node)) {
                    continue;
                }
                double truckDemand = prev == 0 ? 0.0 : data.demand[prev];
                double departPrev = latestUpper - data.truckTime[prev][node];
                double remaining = remainingUpper - truckDemand;
                if (reachableFromSource(prev, true, departPrev, remaining)) {
                    tmp[count++] = prev;
                }
            }
            return java.util.Arrays.copyOf(tmp, count);
        }

        private void buildSourcePrefixes(boolean[][][] base, boolean[][][] prefix) {
            clearBooleanCube(prefix);
            for (int node = 0; node <= data.n; node++) {
                for (int tb = 0; tb < timeBucketCount; tb++) {
                    for (int lb = 0; lb < loadBucketCount; lb++) {
                        boolean value = base[node][tb][lb];
                        if (tb > 0) {
                            value |= prefix[node][tb - 1][lb];
                        }
                        if (lb > 0) {
                            value |= prefix[node][tb][lb - 1];
                        }
                        prefix[node][tb][lb] = value;
                    }
                }
            }
        }

        private void clearBooleanCube(boolean[][][] values) {
            for (int node = 0; node < values.length; node++) {
                for (int tb = 0; tb < values[node].length; tb++) {
                    java.util.Arrays.fill(values[node][tb], false);
                }
            }
        }
    }

    private static final class PathFragment {
        final List<Integer> stops;
        final List<DroneSchedule> schedules;

        PathFragment(List<Integer> stops, List<DroneSchedule> schedules) {
            this.stops = stops;
            this.schedules = schedules;
        }
    }

    private static final class Label implements Comparable<Label> {
        final int current;
        final long coveredMask;
        final Label parent;
        final DroneSchedule schedule;
        final int depth;
        final int scheduleCount;
        final double time;
        final double load;
        final double reducedCostSoFar;
        final int[] subsetRowResidues;
        final int subsetRowResidueScore;
        boolean active = true;

        Label(int current, long coveredMask, Label parent, DroneSchedule schedule,
              double time, double load, double reducedCostSoFar, int[] subsetRowResidues) {
            this.current = current;
            this.coveredMask = coveredMask;
            this.parent = parent;
            this.schedule = schedule;
            this.depth = parent == null ? 0 : parent.depth + 1;
            this.scheduleCount = parent == null ? 0
                    : parent.scheduleCount + (schedule.isEmpty() ? 0 : 1);
            this.time = time;
            this.load = load;
            this.reducedCostSoFar = reducedCostSoFar;
            this.subsetRowResidues = subsetRowResidues;
            this.subsetRowResidueScore = residueScore(subsetRowResidues);
        }

        static Label root(PricingContext context) {
            int[] residues = null;
            if (!context.subsetRowCuts.isEmpty()) {
                residues = new int[context.subsetRowCuts.size()];
                for (int i = 0; i < residues.length; i++) {
                    residues[i] = context.subsetRowCuts.get(i).initialResidue();
                }
            }
            return new Label(0, 0L, null, DroneSchedule.EMPTY, 0.0, 0.0, 0.0, residues);
        }

        @Override
        public int compareTo(Label other) {
            return Double.compare(this.reducedCostSoFar, other.reducedCostSoFar);
        }

        RouteColumn toRoute(InstanceData data, int d, double cost) {
            List<Integer> stops = new ArrayList<>(depth + 2);
            for (int i = 0; i < depth + 2; i++) {
                stops.add(0);
            }
            Label cursor = this;
            for (int i = depth; i >= 1; i--) {
                stops.set(i, cursor.current);
                cursor = cursor.parent;
            }

            List<DroneSchedule> schedules = new ArrayList<>(scheduleCount);
            if (scheduleCount > 0) {
                DroneSchedule[] ordered = new DroneSchedule[scheduleCount];
                cursor = this;
                int p = scheduleCount - 1;
                while (cursor != null) {
                    if (!cursor.schedule.isEmpty()) {
                        ordered[p--] = cursor.schedule;
                    }
                    cursor = cursor.parent;
                }
                for (DroneSchedule schedule : ordered) {
                    schedules.add(schedule);
                }
            }
            return new RouteColumn(stops, schedules, d, cost, load, bitSetFromMask(coveredMask, data.n));
        }
    }

    private static final class SplitLabel {
        final int current;
        final boolean atPrime;
        final long coveredMask;
        final SplitLabel parent;
        final DroneSchedule schedule;
        final int depth;
        final int truckStopCount;
        final int scheduleCount;
        final double time;
        final double load;
        final double reducedCostSoFar;
        final int[] subsetRowResidues;
        final int subsetRowResidueScore;
        final long reachableTruckMask;
        final long reachableDroneMask;
        final double[] droneSlotReadyTimes;
        final double[] droneReadyTimesSorted;
        boolean active = true;

        SplitLabel(int current, boolean atPrime, long coveredMask, SplitLabel parent, DroneSchedule schedule,
                   double time, double load, double reducedCostSoFar, int[] subsetRowResidues,
                   long reachableTruckMask, long reachableDroneMask, double[] droneSlotReadyTimes) {
            this.current = current;
            this.atPrime = atPrime;
            this.coveredMask = coveredMask;
            this.parent = parent;
            this.schedule = schedule;
            this.depth = parent == null ? 0 : parent.depth + 1;
            this.truckStopCount = parent == null ? 0
                    : parent.truckStopCount + ((!atPrime && current != 0) ? 1 : 0);
            this.scheduleCount = parent == null ? 0
                    : parent.scheduleCount + ((atPrime && !schedule.isEmpty()) ? 1 : 0);
            this.time = time;
            this.load = load;
            this.reducedCostSoFar = reducedCostSoFar;
            this.subsetRowResidues = subsetRowResidues;
            this.subsetRowResidueScore = residueScore(subsetRowResidues);
            this.reachableTruckMask = reachableTruckMask;
            this.reachableDroneMask = reachableDroneMask;
            this.droneSlotReadyTimes = droneSlotReadyTimes == null ? new double[0]
                    : java.util.Arrays.copyOf(droneSlotReadyTimes, droneSlotReadyTimes.length);
            this.droneReadyTimesSorted = sortedCopy(this.droneSlotReadyTimes);
        }

        static SplitLabel root(PricingContext context, int d) {
            int[] residues = null;
            if (!context.subsetRowCuts.isEmpty()) {
                residues = new int[context.subsetRowCuts.size()];
                for (int i = 0; i < residues.length; i++) {
                    residues[i] = context.subsetRowCuts.get(i).initialResidue();
                }
            }
            return new SplitLabel(0, true, 0L, null, DroneSchedule.EMPTY, 0.0, 0.0, 0.0, residues,
                    0L, 0L, readyTimesAfterArrival(0.0, d));
        }

        Label asBaseLabel() {
            return new Label(current, coveredMask, null, schedule, time, load, reducedCostSoFar, subsetRowResidues);
        }

        RouteColumn toRoute(InstanceData data, int d, double cost) {
            List<Integer> stops = new ArrayList<>(truckStopCount + 2);
            for (int i = 0; i < truckStopCount + 2; i++) {
                stops.add(0);
            }
            SplitLabel cursor = this;
            int pos = truckStopCount;
            while (cursor != null) {
                if (!cursor.atPrime && cursor.current != 0) {
                    stops.set(pos--, cursor.current);
                }
                cursor = cursor.parent;
            }

            List<DroneSchedule> schedules = new ArrayList<>(scheduleCount);
            if (scheduleCount > 0) {
                DroneSchedule[] ordered = new DroneSchedule[scheduleCount];
                cursor = this;
                int p = scheduleCount - 1;
                while (cursor != null) {
                    if (cursor.atPrime && !cursor.schedule.isEmpty()) {
                        ordered[p--] = cursor.schedule;
                    }
                    cursor = cursor.parent;
                }
                Collections.addAll(schedules, ordered);
            }
            return new RouteColumn(stops, schedules, d, cost, load, bitSetFromMask(coveredMask, data.n));
        }
    }

    // Backward split labels mirror the split V/V' graph in reverse.
    // The current state keeps the exact local schedule for the join node plus
    // reduced-cost-adjusted path carries, so dominance can stay closer to the
    // reference rho/C2-C1 comparisons without abandoning schedule batching.
    //   node in V  <-(reverse truck arc)-  node in V'
    //   node in V' <-(reverse service/schedule)- node in V
    private static final class BackwardSplitLabel {
        private static final double[] EMPTY_DOUBLES = new double[0];
        final int current;
        final boolean atPrime;
        final long coveredMask;
        final BackwardSplitLabel parent;
        final DroneSchedule schedule;
        final int depth;
        final double latestTime;
        final double remainingLoad;
        final double localDwell;
        final double vehicleServiceTime;
        final double customerDualCredit;
        final double futureReducedCost;
        final double adjustedVehicleReducedCost;
        final double[] adjustedDroneReducedCosts;
        final double[] adjustedDroneReducedCostsSorted;
        final double[] schedulePathLatestStartsSorted;
        final double[] backwardSlotReadyTimes;
        final double[] droneReadyTimesSorted;
        final long reachableTruckMask;
        final long reachableDroneMask;
        final double[] backwardPi;
        final double[] backwardRho;
        final double backwardC1;
        final double backwardC2;
        final double backwardMinPi;
        final double backwardMaxRho;
        boolean active = true;

        private static double[] dronePiTail(BackwardResourceState resources) {
            if (resources.pi.length <= 1) {
                return EMPTY_DOUBLES;
            }
            return java.util.Arrays.copyOfRange(resources.pi, 1, resources.pi.length);
        }

        BackwardSplitLabel(int current, boolean atPrime, long coveredMask, BackwardSplitLabel parent,
                           DroneSchedule schedule, int depth, double latestTime, double remainingLoad,
                           double localDwell, double vehicleServiceTime, int droneSlotCount, double customerDualCredit,
                           double futureReducedCost, long reachableTruckMask, long reachableDroneMask,
                           BackwardResourceState resources) {
            this.current = current;
            this.atPrime = atPrime;
            this.coveredMask = coveredMask;
            this.parent = parent;
            this.schedule = schedule;
            this.depth = depth;
            this.latestTime = latestTime;
            this.remainingLoad = remainingLoad;
            this.localDwell = localDwell;
            this.vehicleServiceTime = vehicleServiceTime;
            this.customerDualCredit = customerDualCredit;
            this.futureReducedCost = futureReducedCost;
            this.backwardPi = resources.pi;
            this.backwardRho = resources.rho;
            this.backwardC1 = resources.c1;
            this.backwardC2 = resources.c2;
            this.backwardMinPi = resources.minPi;
            this.backwardMaxRho = resources.maxRho;
            double adjustedOffset = futureReducedCost - localDwell;
            double[] slotPi = dronePiTail(resources);
            if (!atPrime && current != 0) {
                this.adjustedVehicleReducedCost = adjustedOffset + vehicleServiceTime;
                this.adjustedDroneReducedCosts = backwardAdjustedDroneCarries(adjustedOffset, schedule, droneSlotCount);
                this.adjustedDroneReducedCostsSorted = sortedCopy(this.adjustedDroneReducedCosts);
                this.schedulePathLatestStartsSorted = schedule.isEmpty() ? EMPTY_DOUBLES : schedule.pathLatestStartsSorted;
            } else {
                this.adjustedVehicleReducedCost = futureReducedCost;
                this.adjustedDroneReducedCosts = backwardAdjustedDroneCarries(adjustedOffset, DroneSchedule.EMPTY, droneSlotCount);
                this.adjustedDroneReducedCostsSorted = sortedCopy(this.adjustedDroneReducedCosts);
                this.schedulePathLatestStartsSorted = EMPTY_DOUBLES;
            }
            this.backwardSlotReadyTimes = slotPi;
            this.droneReadyTimesSorted = sortedCopy(slotPi);
            this.reachableTruckMask = reachableTruckMask;
            this.reachableDroneMask = reachableDroneMask;
        }

        static BackwardSplitLabel root(InstanceData data, int d) {
            return new BackwardSplitLabel(
                    0,
                    false,
                    0L,
                    null,
                    DroneSchedule.EMPTY,
                    0,
                    data.deadline[0],
                    data.truckCapacity - d * data.droneEquipmentWeight,
                    0.0,
                    0.0,
                    d,
                    0.0,
                    0.0,
                    0L,
                    0L,
                    BackwardResourceState.root(data.deadline[0], d)
            );
        }
    }

    private static final class SlotForwardLabel {
        final SlotForwardLabel parent;
        final int extType;
        final int extNode;
        final int extDroneIdx;
        final int sigma;
        final double[] pi;
        final double kappa;
        final double credit;
        final long coveredMask;
        final long omegaTruck;
        final long omegaDrone;
        final int slotCount;
        final double maxPi;
        final double minDronePi;
        private double[] sortedDronePi;
        boolean active = true;

        SlotForwardLabel(SlotForwardLabel parent, int extType, int extNode, int extDroneIdx,
                         int sigma, double[] pi, double kappa, double credit,
                         long coveredMask, long omegaTruck, long omegaDrone, int slotCount) {
            this.parent = parent;
            this.extType = extType;
            this.extNode = extNode;
            this.extDroneIdx = extDroneIdx;
            this.sigma = sigma;
            this.pi = pi;
            this.kappa = kappa;
            this.credit = credit;
            this.coveredMask = coveredMask;
            this.omegaTruck = omegaTruck;
            this.omegaDrone = omegaDrone;
            this.slotCount = slotCount;
            double max = pi[0];
            for (int i = 1; i < pi.length; i++) {
                max = Math.max(max, pi[i]);
            }
            this.maxPi = max;
            if (slotCount > 0) {
                double min = pi[1];
                for (int i = 2; i <= slotCount; i++) {
                    min = Math.min(min, pi[i]);
                }
                this.minDronePi = min;
            } else {
                this.minDronePi = Double.POSITIVE_INFINITY;
            }
        }

        double[] sortedDronePi() {
            if (sortedDronePi == null) {
                sortedDronePi = new double[slotCount];
                if (slotCount > 0) {
                    System.arraycopy(pi, 1, sortedDronePi, 0, slotCount);
                    sortSmall(sortedDronePi);
                }
            }
            return sortedDronePi;
        }
    }

    private static final class SlotBackwardLabel {
        final SlotBackwardLabel parent;
        final int extType;
        final int extNode;
        final int extDroneIdx;
        final int sigma;
        final double[] pi;
        final double[] rho;
        final double kappa;
        final double credit;
        final double durationTail;
        final long coveredMask;
        final long omegaTruck;
        final long omegaDrone;
        final double minPi;
        boolean active = true;

        SlotBackwardLabel(SlotBackwardLabel parent, int extType, int extNode, int extDroneIdx,
                          int sigma, double[] pi, double[] rho, double kappa,
                          double credit, double durationTail,
                          long coveredMask, long omegaTruck, long omegaDrone) {
            this.parent = parent;
            this.extType = extType;
            this.extNode = extNode;
            this.extDroneIdx = extDroneIdx;
            this.sigma = sigma;
            this.pi = pi;
            this.rho = rho;
            this.kappa = kappa;
            this.credit = credit;
            this.durationTail = durationTail;
            this.coveredMask = coveredMask;
            this.omegaTruck = omegaTruck;
            this.omegaDrone = omegaDrone;
            double min = pi[0];
            for (int i = 1; i < pi.length; i++) {
                min = Math.min(min, pi[i]);
            }
            this.minPi = min;
        }

        int slotCount() {
            return Math.max(0, pi.length - 1);
        }
    }

    private static final class PricingContext {
        private final InstanceData data;
        private final List<AdaptedRoundedCapacityCut> cuts;
        private final List<SubsetRowCut> subsetRowCuts;
        private final double[] weightedCutDuals;
        private final double[] subsetRowDuals;
        private final double[][] truckArcTerm;
        private final double[][] droneDispatchTerm;
        private final double[] customerDuals;
        private final int[][] sortedSuccessors;
        private final int[][] sortedPredecessors;
        private final int[][][][] bucketedSuccessors;
        private final int[][][][] bucketedPredecessors;
        private final int timeBucketCount;
        private final int loadBucketCount;
        private final double timeBucketWidth;
        private final double loadBucketWidth;
        private double branchConstantTerm;
        private final Map<DroneSchedule, Double> scheduleCache = new HashMap<>();

        PricingContext(InstanceData data, MasterProblem master, DualValues duals, int d,
                       int timeBucketCount, double timeBucketWidth,
                       int loadBucketCount, double loadBucketWidth) {
            this.data = data;
            this.cuts = master.cuts();
            this.subsetRowCuts = master.subsetRowCuts();
            this.weightedCutDuals = new double[cuts.size()];
            this.subsetRowDuals = duals.subsetRowDuals;
            this.truckArcTerm = new double[data.n + 1][data.n + 1];
            this.droneDispatchTerm = new double[data.n + 1][data.n + 1];
            this.customerDuals = duals.customer;
            this.sortedSuccessors = new int[data.n + 1][];
            this.sortedPredecessors = new int[data.n + 1][];
            this.timeBucketCount = Math.max(1, timeBucketCount);
            this.loadBucketCount = Math.max(1, loadBucketCount);
            this.timeBucketWidth = Math.max(1.0, timeBucketWidth);
            this.loadBucketWidth = Math.max(1.0, loadBucketWidth);
            this.bucketedSuccessors = new int[data.n + 1][this.timeBucketCount][this.loadBucketCount][];
            this.bucketedPredecessors = new int[data.n + 1][this.timeBucketCount][this.loadBucketCount][];

            for (int c = 0; c < cuts.size(); c++) {
                AdaptedRoundedCapacityCut cut = cuts.get(c);
                double weightedDual = cut.multiplierForDroneCount(d) * duals.cutDuals[c];
                weightedCutDuals[c] = weightedDual;
                if (Math.abs(weightedDual) <= 1e-12) {
                    continue;
                }
                for (int i = 0; i <= data.n; i++) {
                    boolean inI = cut.containsByMask(i);
                    for (int j = 0; j <= data.n; j++) {
                        boolean inJ = cut.containsByMask(j);
                        if (inI != inJ) {
                            truckArcTerm[i][j] -= 0.5 * weightedDual;
                        }
                    }
                }
            }

            List<BranchConstraint> branchConstraints = master.branchConstraints();
            for (int b = 0; b < branchConstraints.size(); b++) {
                BranchConstraint bc = branchConstraints.get(b);
                double dual = duals.branchDuals[b];
                if (Math.abs(dual) <= 1e-12) {
                    continue;
                }
                if (bc.type == BranchConstraint.Type.TRUCK_ARC) {
                    truckArcTerm[bc.a][bc.b] -= dual;
                } else if (bc.type == BranchConstraint.Type.DRONE_DISPATCH) {
                    droneDispatchTerm[bc.a][bc.b] -= dual;
                } else if (bc.type == BranchConstraint.Type.VEHICLE_COUNT) {
                    branchConstantTerm -= dual;
                } else if (bc.type == BranchConstraint.Type.DRONE_COUNT) {
                    branchConstantTerm -= d * dual;
                } else if (bc.type == BranchConstraint.Type.DRONE_LEVEL_COUNT && bc.a == d) {
                    branchConstantTerm -= dual;
                }
            }
            for (int i = 0; i <= data.n; i++) {
                Integer[] boxed = new Integer[data.truckSuccessors[i].length];
                for (int p = 0; p < boxed.length; p++) {
                    boxed[p] = data.truckSuccessors[i][p];
                }
                final int from = i;
                java.util.Arrays.sort(boxed, Comparator.comparingDouble(j ->
                        data.truckTime[from][j] + truckArcTerm[from][j] - customerDuals[j]));
                sortedSuccessors[i] = new int[boxed.length];
                for (int p = 0; p < boxed.length; p++) {
                    sortedSuccessors[i][p] = boxed[p];
                }
            }
            for (int j = 0; j <= data.n; j++) {
                Integer[] boxed = new Integer[data.truckPredecessors[j].length];
                for (int p = 0; p < boxed.length; p++) {
                    boxed[p] = data.truckPredecessors[j][p];
                }
                final int to = j;
                java.util.Arrays.sort(boxed, Comparator.comparingDouble(i ->
                        data.truckTime[i][to] + truckArcTerm[i][to] - customerDuals[to]));
                sortedPredecessors[j] = new int[boxed.length];
                for (int p = 0; p < boxed.length; p++) {
                    sortedPredecessors[j][p] = boxed[p];
                }
            }
            buildBucketArcProfiles(d);
        }

        double truckArcTerm(int from, int to) {
            return truckArcTerm[from][to];
        }

        int[] successors(int current, double time, double load) {
            int timeBucketIdx = timeBucketIndex(time, timeBucketWidth, timeBucketCount);
            int loadBucketIdx = loadBucketIndex(load, loadBucketWidth, loadBucketCount);
            return bucketedSuccessors[current][timeBucketIdx][loadBucketIdx];
        }

        int[] predecessors(int current, double latestTime, double remainingLoad) {
            int timeBucketIdx = timeBucketIndex(Math.max(0.0, data.deadline[0] - latestTime),
                    timeBucketWidth, timeBucketCount);
            int loadBucketIdx = loadBucketIndex(Math.max(0.0, data.truckCapacity - remainingLoad),
                    loadBucketWidth, loadBucketCount);
            return bucketedPredecessors[current][timeBucketIdx][loadBucketIdx];
        }

        double branchConstantTerm() {
            return branchConstantTerm;
        }

        double customerDual(int customer) {
            return customerDuals[customer];
        }

        double droneCustomerCredit(int launch, int customer) {
            return customerDuals[customer] - droneDispatchTerm[launch][customer];
        }

        double subsetRowTerm(long oldMask, long addedMask, Label label,
                             int previousCustomer,
                             int truckCustomer, DroneSchedule schedule,
                             int[] nextResidues) {
            if (subsetRowCuts.isEmpty()) {
                return 0.0;
            }
            long newMask = oldMask | addedMask;
            double term = 0.0;
            for (int i = 0; i < subsetRowCuts.size(); i++) {
                double dual = subsetRowDuals[i];
                SubsetRowCut cut = subsetRowCuts.get(i);
                if (Math.abs(dual) <= 1e-12) {
                    if (nextResidues != null && label.subsetRowResidues != null) {
                        nextResidues[i] = label.subsetRowResidues[i];
                    }
                    continue;
                }
                int delta;
                if (cut.usesLimitedMemory() && label.subsetRowResidues != null && nextResidues != null) {
                    int packed = cut.transition(label.subsetRowResidues[i], previousCustomer, truckCustomer,
                            schedule.dronePaths);
                    delta = SubsetRowCut.unpackAlpha(packed);
                    nextResidues[i] = SubsetRowCut.unpackResidue(packed);
                } else {
                    int oldCoeff = cut.coeff(oldMask);
                    int newCoeff = cut.coeff(newMask);
                    delta = newCoeff - oldCoeff;
                    if (nextResidues != null && label.subsetRowResidues != null) {
                        nextResidues[i] = label.subsetRowResidues[i];
                    }
                }
                if (delta != 0) {
                    term -= delta * dual;
                }
            }
            return term;
        }

        double scheduleTerm(DroneSchedule schedule) {
            if (schedule.isEmpty()) {
                return 0.0;
            }
            long scheduleMask = schedule.customerMask;
            Double cached = scheduleCache.get(schedule);
            if (cached != null) {
                return cached;
            }
            double term = 0.0;
            long launchBit = customerBit(schedule.launch);
            for (int c = 0; c < cuts.size(); c++) {
                AdaptedRoundedCapacityCut cut = cuts.get(c);
                if ((cut.customerMask & launchBit) != 0L || Math.abs(weightedCutDuals[c]) <= 1e-12) {
                    continue;
                }
                if ((cut.customerMask & scheduleMask) != 0L) {
                    term -= weightedCutDuals[c];
                }
            }
            for (int customer : schedule.customers) {
                term -= customerDuals[customer];
                term += droneDispatchTerm[schedule.launch][customer];
            }
            scheduleCache.put(schedule, term);
            return term;
        }

        private void buildBucketArcProfiles(int d) {
            for (int current = 0; current <= data.n; current++) {
                for (int timeBucketIdx = 0; timeBucketIdx < timeBucketCount; timeBucketIdx++) {
                    double timeLower = timeBucketIdx * timeBucketWidth;
                    double latestUpper = Math.max(0.0, data.deadline[0] - timeBucketIdx * timeBucketWidth);
                    for (int loadBucketIdx = 0; loadBucketIdx < loadBucketCount; loadBucketIdx++) {
                        double loadLower = loadBucketIdx * loadBucketWidth;
                        double remainingUpper = Math.max(0.0, data.truckCapacity - loadBucketIdx * loadBucketWidth);
                        bucketedSuccessors[current][timeBucketIdx][loadBucketIdx] =
                                buildBucketedSuccessors(current, timeLower, loadLower, d);
                        bucketedPredecessors[current][timeBucketIdx][loadBucketIdx] =
                                buildBucketedPredecessors(current, latestUpper, remainingUpper);
                    }
                }
            }
        }

        private int[] buildBucketedSuccessors(int current, double timeLower, double loadLower, int d) {
            int[] ordered = sortedSuccessors[current];
            int[] tmp = new int[ordered.length];
            int count = 0;
            double baseLoad = loadLower + (current == 0 ? d * data.droneEquipmentWeight : 0.0);
            for (int next : ordered) {
                double arrival = timeLower + data.truckTime[current][next];
                if (arrival > data.deadline[next] + 1e-7) {
                    continue;
                }
                if (baseLoad + data.demand[next] > data.truckCapacity + 1e-7) {
                    continue;
                }
                if (arrival + data.truckService[next] + data.truckTime[next][0] > data.deadline[0] + 1e-7) {
                    continue;
                }
                tmp[count++] = next;
            }
            return java.util.Arrays.copyOf(tmp, count);
        }

        private int[] buildBucketedPredecessors(int current, double latestUpper, double remainingUpper) {
            int[] ordered = sortedPredecessors[current];
            int[] tmp = new int[ordered.length];
            int count = 0;
            for (int prev : ordered) {
                double truckDemand = prev == 0 ? 0.0 : data.demand[prev];
                if (remainingUpper - truckDemand < -1e-9) {
                    continue;
                }
                double latestPrev = latestUpper - data.truckTime[prev][current];
                if (prev == 0) {
                    if (latestPrev < -1e-9) {
                        continue;
                    }
                } else {
                    latestPrev = Math.min(latestPrev, data.deadline[prev]);
                    if (latestPrev < data.truckTime[0][prev] - 1e-9) {
                        continue;
                    }
                }
                tmp[count++] = prev;
            }
            return java.util.Arrays.copyOf(tmp, count);
        }
    }

    private static final class ForbiddenContext {
        private final boolean[][] truck;
        private final boolean[][] drone;
        private final long[] droneMaskByLaunch;
        private final boolean hasTruck;
        private final boolean hasDrone;

        ForbiddenContext(int n, Set<String> forbiddenTruckArcs, Set<String> forbiddenDroneDispatches) {
            this.truck = new boolean[n + 1][n + 1];
            this.drone = new boolean[n + 1][n + 1];
            this.droneMaskByLaunch = new long[n + 1];
            this.hasTruck = forbiddenTruckArcs != null && !forbiddenTruckArcs.isEmpty();
            this.hasDrone = forbiddenDroneDispatches != null && !forbiddenDroneDispatches.isEmpty();
            if (hasTruck) {
                for (String s : forbiddenTruckArcs) {
                    int comma = s.indexOf(',');
                    int a = Integer.parseInt(s.substring(0, comma));
                    int b = Integer.parseInt(s.substring(comma + 1));
                    truck[a][b] = true;
                }
            }
            if (hasDrone) {
                for (String s : forbiddenDroneDispatches) {
                    int comma = s.indexOf(',');
                    int a = Integer.parseInt(s.substring(0, comma));
                    int b = Integer.parseInt(s.substring(comma + 1));
                    drone[a][b] = true;
                    if (b >= 1 && b <= 63) {
                        droneMaskByLaunch[a] |= 1L << (b - 1);
                    }
                }
            }
        }

        boolean truck(int a, int b) {
            return hasTruck && truck[a][b];
        }

        boolean hasDrone() {
            return hasDrone;
        }

        boolean droneConflict(int launch, long customerMask) {
            return hasDrone && (droneMaskByLaunch[launch] & customerMask) != 0L;
        }
    }

    private static final class RequiredContext {
        final Arc[] truckArcs;
        final Arc[] droneDispatches;

        RequiredContext(Set<String> requiredTruckArcs, Set<String> requiredDroneDispatches) {
            this.truckArcs = parseArcs(requiredTruckArcs);
            this.droneDispatches = parseArcs(requiredDroneDispatches);
        }

        private static Arc[] parseArcs(Set<String> keys) {
            if (keys == null || keys.isEmpty()) {
                return new Arc[0];
            }
            Arc[] arcs = new Arc[keys.size()];
            int i = 0;
            for (String s : keys) {
                int comma = s.indexOf(',');
                int a = Integer.parseInt(s.substring(0, comma));
                int b = Integer.parseInt(s.substring(comma + 1));
                arcs[i++] = new Arc(a, b);
            }
            return arcs;
        }
    }

    private static final class Arc {
        final int a;
        final int b;

        Arc(int a, int b) {
            this.a = a;
            this.b = b;
        }
    }
}
