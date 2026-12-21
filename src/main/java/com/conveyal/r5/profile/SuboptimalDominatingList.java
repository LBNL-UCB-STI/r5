package com.conveyal.r5.profile;

import com.conveyal.r5.api.util.LegMode;

import java.util.*;
import java.util.function.Consumer;

/**
 * An implementation of DominatingList that conserves some sub-optimal states to obtain a wider variety of paths.
 * This is used for customer-facing routing (e.g. in Modeify) where people might actually want to take a path that is
 * technically suboptimal for some personal reason.
 *
 * We may also end up using this to establish choice sets in traffic modeling. See dominates() function below.
 */
public class SuboptimalDominatingList implements DominatingList {
    public SuboptimalDominatingList (int suboptimalMinutes) {
        this.suboptimalSeconds = suboptimalMinutes * 60;
    }

    /** The best time of any state in this bag */
    public int bestTime = Integer.MAX_VALUE;

    /** the number of seconds a state can be worse without being dominated. */
    public int suboptimalSeconds;

    private List<McRaptorSuboptimalPathProfileRouter.McRaptorState> states = new ArrayList<>(128);
    private LegMode singleAccessMode = null;
    private boolean mixedAccessModes = false;

    @Override
    public void reset() {
        states.clear();  // Clears but keeps 128 capacity
        bestTime = Integer.MAX_VALUE;  // Reset to initial value
        singleAccessMode = null;
        mixedAccessModes = false;
        // suboptimalSeconds stays the same (it's configuration)
    }

    @Override
    public void updateFrom(DominatingList other) {
        if (other instanceof SuboptimalDominatingList) {
            this.suboptimalSeconds = ((SuboptimalDominatingList) other).suboptimalSeconds;
        }
    }

    private void swapAndRemove(int index, Consumer<McRaptorSuboptimalPathProfileRouter.McRaptorState> evictionCallback) {
        int lastIdx = states.size() - 1;
        McRaptorSuboptimalPathProfileRouter.McRaptorState evicted = states.get(index);
        if (index != lastIdx) {
            states.set(index, states.get(lastIdx));
        }
        states.remove(lastIdx);
        evictionCallback.accept(evicted);
    }

    @Override
    public boolean add (McRaptorSuboptimalPathProfileRouter.McRaptorState newState, Consumer<McRaptorSuboptimalPathProfileRouter.McRaptorState> evictionCallback) {
        // apply strict dominance if there is a state at the previous round on the same previous pattern arriving at this
        // stop (prevents reboarding/hopping between routes on common trunks)
        // For example, consider the red line in DC, which runs from Shady Grove to Glenmont. At rush hour, every other
        // train is a short-turn pattern running from Grosvenor to Silver Spring. While these are clearly separate
        // patterns, there's never a reason to get off the Silver Spring train and get on the Glenmont train, unless
        // you want to go past Silver Spring. These trains are running every two minutes, so you can jump between them
        // a few times before the suboptimal dominance will cut off the search.

        // We don't just want to cut off switching to another vehicle on the same route direction; consider the Rush+
        // yellow line in DC. One pattern runs from Fort Totten to Huntington, while the other runs from Greenbelt
        // to Franconia-Springfield. Suppose you wanted to go from Greenbelt to Huntington. It would make complete sense
        // to transfer from one yellow line train to another.

        // We also don't want to cut off switching between vehicles on common trunks. Consider the L2 and the Red Line
        // in DC, which both serve Connecticut Ave between Van Ness-UDC and Farragut Square. The Red Line is much faster
        // so it makes sense to transfer to it if you get on the L2 somewhere outside the common trunk.

        // In this particular case, the L2 and the red line don't serve the same stops; however, this is still important.
        // Suppose you wanted to get on the circulator, which meets the red line and L2 at Woodley Park. It could make
        // sense to take L2 -> Red -> Circulator, even though the L2 would have taken you all the way. That's why we
        // apply strict dominance, rather than just forbidding this situation.

        // We only look back one pattern; the reason for this is that we want to avoid a lot of looping in a function
        // that gets called a lot, and it seems unlikely that there would be time to take two other patterns and still
        // slip into the window of suboptimality. I haven't tested it though to see its effect on response times.

        final int newTime = newState.time;
        final int newRound = newState.round;
        final LegMode newAccessMode = newState.accessMode;

        // Exact O(1) fast-reject: use tight 1x threshold when every live state shares
        // newAccessMode, otherwise fall back to the loosest 5x cross-mode threshold.
        if (bestTime != Integer.MAX_VALUE && suboptimalSeconds >= 0) {
            long maxSlack = (!mixedAccessModes && newAccessMode == singleAccessMode)
                    ? (long) suboptimalSeconds
                    : (long) suboptimalSeconds * 5L;
            if ((long) newTime > (long) bestTime + maxSlack) {
                return false;
            }
        }

        int i = states.size() - 1;
        while (i >= 0) {
            McRaptorSuboptimalPathProfileRouter.McRaptorState oldState = states.get(i);

            // Fast path: reject exact-equivalent states to prevent pathological duplication.
            // Duplicates can otherwise accumulate under suboptimal dominance and explode runtime.
            if (oldState.time == newState.time &&
                    oldState.round == newState.round &&
                    oldState.stop == newState.stop &&
                    oldState.pattern == newState.pattern &&
                    oldState.trip == newState.trip &&
                    oldState.boardStopPosition == newState.boardStopPosition &&
                    oldState.alightStopPosition == newState.alightStopPosition &&
                    oldState.accessMode == newState.accessMode &&
                    oldState.egressMode == newState.egressMode &&
                    oldState.back == newState.back) {
                return false;
            }

            // Inline dominance check to avoid function call overhead
            boolean sameAccessMode = oldState.accessMode == newAccessMode;

            // Check if old dominates new
            if (sameAccessMode && oldState.round < newRound && oldState.time <= newTime) {
                return false; // Dominated
            }

            int threshold = sameAccessMode ? suboptimalSeconds : suboptimalSeconds * 5;
            if (oldState.time + threshold < newTime) {
                return false; // Dominated
            }

            // Check if new dominates old
            boolean removed = false;
            if (sameAccessMode && newRound < oldState.round && newTime <= oldState.time) {
                swapAndRemove(i, evictionCallback);// Safe to remove since looping backwards
                removed = true;
            } else if (newTime + threshold < oldState.time) {
                swapAndRemove(i, evictionCallback);
                removed = true;
            }

            // Only decrement if we didn't remove (if we removed, check the swapped element)
            if (!removed || i >= states.size()) {
                i--;
            }
        }

        // Update the best time and access-mode tracking at this location.
        if (newTime < bestTime) bestTime = newTime;
        if (!mixedAccessModes) {
            if (singleAccessMode == null) {
                singleAccessMode = newAccessMode;
            } else if (singleAccessMode != newAccessMode) {
                mixedAccessModes = true;
            }
        }

        // The new state is non-dominated. Keep it.
        states.add(newState);

        return true;
    }

    /**
     * This function is the core logic that makes it different from "normal" Raptor, and should be explained should we
     * want to document how R5 finds sub-optimal paths in detail.
     * TODO ADD explanation of why we're running multiple access mode searches at once
     */
    public boolean dominates (McRaptorSuboptimalPathProfileRouter.McRaptorState newState, McRaptorSuboptimalPathProfileRouter.McRaptorState oldState) {
        boolean sameAccessMode = oldState.accessMode == newState.accessMode;

        // If there is any way to reach this location with less rides and the same or less time, throw away the old state
        // iff they used the same access mode.
        if (sameAccessMode && newState.round < oldState.round && newState.time <= oldState.time) return true;

        // looser dominance rules for states with different access modes
        // this is more efficient than what we used to do, which was to treat different access modes as completely incomparable
        // this eliminates a lot of trips that drive out into the sticks and take transit back in, which are slow to compute
        // TODO this *5 nonsense is a huge clooge. Make separate fields for suboptimalSecondsSameMode and suboptimalSecondsDifferentMode.
        int threshold = sameAccessMode ? suboptimalSeconds : suboptimalSeconds * 5;

        if (newState.time + threshold < oldState.time) return true;

        return false;
    }

    public Collection<McRaptorSuboptimalPathProfileRouter.McRaptorState> getNonDominatedStates () {
        // We used to prune here, but now we prune on add.
        // I've observed in the past that pruning on add slows the algorithm down due to all of the looping.
        // I also tried pruning once per round, but that also slows the algorithm down (perhaps because it's doing
        // so many pairwise comparisons).
        return states;
    }
}
