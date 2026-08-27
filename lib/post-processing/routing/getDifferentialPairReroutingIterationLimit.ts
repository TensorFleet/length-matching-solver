import type { InternalPostProcessingParams } from "../types"

// One routing attempt may legitimately explore 100,000 graph states. Budget
// at least that amount per declared pair plus one lifecycle step; the former
// 75k/80k caps guaranteed truncation on a five-pair six-layer fixture even
// when every individual session had a valid route.
export const MAXIMUM_REROUTING_ITERATIONS_PER_PAIR = 100_001
export const MAXIMUM_TOTAL_REROUTING_ITERATIONS = 1_000_000

/** Keep best-effort rerouting bounded when a large search cannot improve a pair. */
export const getDifferentialPairReroutingIterationLimit = (
  params: InternalPostProcessingParams,
): number => {
  const pairScaledLimit =
    params.simpleRouteJson.differentialPairs.length *
    MAXIMUM_REROUTING_ITERATIONS_PER_PAIR
  if (!Number.isSafeInteger(pairScaledLimit))
    throw new Error(
      "PostProcessingSolver: derived rerouting iteration bound exceeds the safe integer range",
    )
  const limit = Math.min(pairScaledLimit, MAXIMUM_TOTAL_REROUTING_ITERATIONS)
  return Math.max(1, limit)
}
