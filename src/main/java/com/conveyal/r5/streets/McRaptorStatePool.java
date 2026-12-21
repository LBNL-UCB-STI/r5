package com.conveyal.r5.streets;

import com.conveyal.r5.profile.DominatingList;
import com.conveyal.r5.profile.McRaptorSuboptimalPathProfileRouter;

import java.util.ArrayList;
import java.util.List;
import java.util.function.IntFunction;

public class McRaptorStatePool {
    private final McRaptorSuboptimalPathProfileRouter.McRaptorState[] pool;
    private int nextAvailable;

    // Overall stats
    private long borrowCount = 0;
    private long exhaustionCount = 0;
    private int maxInUse = 0;
    private int currentlyInUse = 0;

    // Per-route tracking (reset before each route)
    private int exhaustionsSinceReset = 0;

    private List<McRaptorSuboptimalPathProfileRouter.McRaptorStateBag> stateBagPool = new ArrayList<>(5000);
    private int nextStateBag = 0;
    private int maxStateBagsInUse = 0;
    private IntFunction<DominatingList> lastListSupplier = null;
    private int lastDepartureTime = Integer.MIN_VALUE;
    private DominatingList lastExample = null;

    public McRaptorStatePool(int poolSize) {
        this.pool = new McRaptorSuboptimalPathProfileRouter.McRaptorState[poolSize];

        // Pre-populate entire pool
        for (int i = 0; i < poolSize; i++) {
            pool[i] = new McRaptorSuboptimalPathProfileRouter.McRaptorState();
        }
        this.nextAvailable = poolSize;
    }

    public McRaptorSuboptimalPathProfileRouter.McRaptorState borrow() {
        borrowCount++;
        currentlyInUse++;

        if (currentlyInUse > maxInUse) {
            maxInUse = currentlyInUse;
        }

        if (nextAvailable > 0) {
            return pool[--nextAvailable];
        }

        // Pool exhausted - allocate non-pooled state
        exhaustionCount++;
        exhaustionsSinceReset++;
        return new McRaptorSuboptimalPathProfileRouter.McRaptorState();
    }

    public void returnState(McRaptorSuboptimalPathProfileRouter.McRaptorState s) {
        currentlyInUse--;
        if (nextAvailable < pool.length) {
            s.reset();
            pool[nextAvailable++] = s;
        }
        // Otherwise discard (pool is full or state was non-pooled)
    }

    public McRaptorSuboptimalPathProfileRouter.McRaptorStateBag borrowStateBag(IntFunction<DominatingList> listSupplier, int departureTime) {
        if (nextStateBag < stateBagPool.size()) {
            McRaptorSuboptimalPathProfileRouter.McRaptorStateBag bag = stateBagPool.get(nextStateBag++);
            // Check if the existing lists in the bag are compatible with the new supplier.
            // If the search type changed (e.g. from suboptimal to fare-based), we must re-create the bag
            // to ensure the correct dominance rules are applied.
            // Reuse a single example DominatingList per (listSupplier, departureTime) to avoid
            // allocating a throwaway list for every pooled bag reuse. Callers must keep
            // listSupplier configuration immutable between reset()/resetStateBags() calls.
            DominatingList example;
            if (lastExample != null && lastListSupplier == listSupplier && lastDepartureTime == departureTime) {
                example = lastExample;
            } else {
                example = listSupplier.apply(departureTime);
                lastListSupplier = listSupplier;
                lastDepartureTime = departureTime;
                lastExample = example;
            }
            if (bag.isCompatible(example)) {
                bag.reset(departureTime);  // Reset and reconfigure
                bag.updateFrom(example);
            } else {
                // Incompatible search type, create a new bag and replace in pool.
                // This shouldn't happen often if the caller partitions pools by search type.
                bag = new McRaptorSuboptimalPathProfileRouter.McRaptorStateBag(() -> listSupplier.apply(departureTime));
                stateBagPool.set(nextStateBag - 1, bag);
            }
            if (nextStateBag > maxStateBagsInUse) maxStateBagsInUse = nextStateBag;
            return bag;
        } else {
            // Pool exhausted, create new
            McRaptorSuboptimalPathProfileRouter.McRaptorStateBag bag = new McRaptorSuboptimalPathProfileRouter.McRaptorStateBag(() -> listSupplier.apply(departureTime));
            stateBagPool.add(bag);
            nextStateBag++;
            if (nextStateBag > maxStateBagsInUse) maxStateBagsInUse = nextStateBag;
            return bag;
        }
    }

    public void reset() {
        // Only reset states that are currently checked out from the pooled segment.
        // States already returned via returnState(...) were reset on return.
        // Borrowed pooled states occupy indices [nextAvailable, pool.length).
        for (int i = nextAvailable; i < pool.length; i++) {
            pool[i].reset();
        }
        nextAvailable = pool.length;
        // Reset StateBag pool
        nextStateBag = 0;
        clearExampleCache();
        // Reset per-route counter
        exhaustionsSinceReset = 0;
        currentlyInUse = 0;
    }

    /** Rewind state-bag borrow cursor without touching the state pool itself. */
    public void resetStateBags() {
        nextStateBag = 0;
        clearExampleCache();
    }

    private void clearExampleCache() {
        lastListSupplier = null;
        lastDepartureTime = Integer.MIN_VALUE;
        lastExample = null;
    }

    // Getters for stats
    public int getPoolSize() {
        return pool.length;
    }

    public int getAvailableCount() {
        return nextAvailable;
    }

    public int getInUseCount() {
        return pool.length - nextAvailable;
    }

    public long getBorrowCount() {
        return borrowCount;
    }

    public long getExhaustionCount() {
        return exhaustionCount;
    }

    public int getMaxInUse() {
        return maxInUse;
    }

    public double getExhaustionRate() {
        return borrowCount > 0 ? (exhaustionCount * 100.0) / borrowCount : 0.0;
    }

    public int getExhaustionsSinceReset() {
        return exhaustionsSinceReset;
    }
}
