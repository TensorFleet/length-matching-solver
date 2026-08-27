import type { PostProcessingSolverParams } from "../lib"
import { createPostProcessingModel } from "../lib/post-processing/binding/createPostProcessingModel"
import { DifferentialPairRoutingError } from "../lib/post-processing/errors/DifferentialPairRoutingError"
import { DifferentialPairRoutingSession } from "../lib/post-processing/routing/DifferentialPairRoutingSession"
import { getConnectionNetAliases } from "../lib/post-processing/routing/getConnectionNetAliases"
import { getSimplifiedTraceLength } from "../lib/post-processing/length-matching/getSimplifiedTraceLength"

const inputPath =
  process.argv[2] ??
  "fixtures/tensorfleet-b2.23-j802/post-processing-input.json"
const params = (await Bun.file(inputPath).json()) as PostProcessingSolverParams
if (process.env.DROP_FRESH_PADS === "1")
  params.obstacles = params.obstacles.filter(
    (obstacle) => !obstacle.obstacleId?.startsWith("pad_fresh_"),
  )
if (process.env.EXPERIMENTAL_LAYER_COUNT === "6" && params.layerCount === 2) {
  params.layerCount = 6
  for (const route of params.hdRoutes) {
    for (const point of route.route) {
      if (point.z === 1) point.z = 5
    }
  }
  for (const obstacle of params.obstacles) {
    const remap = (layers: number[] | undefined) =>
      layers?.map((layer) => (layer === 1 ? 5 : layer))
    const mappedLayers = obstacle.obstacleId?.startsWith("via_")
      ? [0, 1, 2, 3, 4, 5]
      : remap(obstacle.zLayers)
    obstacle.zLayers = mappedLayers
    obstacle.__zLayers = mappedLayers
    if (obstacle.layers) {
      obstacle.layers = obstacle.layers.map((layer) =>
        layer === "bottom" ? "bottom" : layer,
      )
    }
  }
}
const model = createPostProcessingModel(params)
if (process.env.REROUTING_CACHE_PATH) {
  const cached = (await Bun.file(process.env.REROUTING_CACHE_PATH).json()) as {
    traces: typeof model.params.simpleRouteJson.traces
  }
  model.params.simpleRouteJson.traces = cached.traces
}
const reports: unknown[] = []
const pairIndex = Number(process.argv[3] ?? -1)
const replaceableTraceConnectionNames = new Set(
  model.params.simpleRouteJson.differentialPairs.flatMap(
    (pair) => pair.connectionNames,
  ),
)
const replaceableTrackConnectionNames = new Set(
  [...replaceableTraceConnectionNames].flatMap(getConnectionNetAliases),
)
const bundleGuideAxis = process.env.BUNDLE_GUIDE_AXIS as "x" | "y" | undefined
const bundleGuideSide =
  process.env.BUNDLE_GUIDE_SIDE === undefined
    ? undefined
    : (Number(process.env.BUNDLE_GUIDE_SIDE) as -1 | 0 | 1)

for (const [
  index,
  pair,
] of model.params.simpleRouteJson.differentialPairs.entries()) {
  if (pairIndex >= 0 && pairIndex !== index) continue
  const session = new DifferentialPairRoutingSession({
    pair,
    traces: model.params.simpleRouteJson.traces,
    obstacles: model.params.simpleRouteJson.obstacles,
    bounds: model.params.simpleRouteJson.bounds,
    layerCount: model.params.simpleRouteJson.layerCount,
    routingGrid: model.params.routingGrid,
    replaceableTraceConnectionNames:
      process.env.RESERVE_OTHER_PAIRS === "1"
        ? new Set(pair.connectionNames)
        : replaceableTraceConnectionNames,
    replaceableTrackConnectionNames,
    bundleGuideAxis,
    bundleGuideSide,
  })
  if (
    process.env.FIRST_ATTEMPT_ONLY === "1" ||
    process.env.ATTEMPT_INDEX !== undefined
  ) {
    const prepared = (
      session as unknown as {
        prepared: { attempts: unknown[] }
      }
    ).prepared
    const attemptIndex = Number(process.env.ATTEMPT_INDEX ?? 0)
    prepared.attempts = prepared.attempts.slice(attemptIndex, attemptIndex + 1)
    if (process.env.SKIP_COMPLETE_PATH_GATE === "1")
      for (const attempt of prepared.attempts)
        (
          attempt as { input: { isCompletePathValid?: unknown } }
        ).input.isCompletePathValid = undefined
  }
  const startedAt = performance.now()
  let error: unknown
  if (process.env.PREPARE_ONLY !== "1") {
    try {
      if (process.env.GUIDED_ONLY === "1") session.step()
      else while (!session.isComplete()) session.step()
    } catch (caught) {
      error = caught
    }
  }
  reports.push({
    connectionNames: pair.connectionNames,
    elapsedMs: Math.round((performance.now() - startedAt) * 100) / 100,
    accepted: session.isComplete(),
    error:
      error instanceof DifferentialPairRoutingError
        ? { reason: error.reason, message: error.message }
        : error instanceof Error
          ? { reason: "unexpected", message: error.message }
          : null,
    preparation: session.getPreparationDiagnostics(),
    guidedPaths: session.getGuidedPathDiagnostics(),
    attemptPlan: (
      session as unknown as {
        prepared: {
          attempts: Array<{
            edgeGap: number
            side: 1 | -1
            endSide: 1 | -1
            guidedPath?: Array<{ x: number; y: number; layer: string }>
          }>
        }
      }
    ).prepared.attempts.map(({ edgeGap, side, endSide, guidedPath }) => ({
      edgeGap,
      side,
      endSide,
      guidedPath,
    })),
    attempts: session.getAttemptDiagnostics(),
    result: session.isComplete()
      ? (() => {
          const candidate = session.getResult().candidate
          const firstLength = getSimplifiedTraceLength(candidate.firstParsed)
          const secondLength = getSimplifiedTraceLength(candidate.secondParsed)
          return {
            firstLength,
            secondLength,
            residualMm: Math.abs(firstLength - secondLength),
          }
        })()
      : null,
  })
}

console.log(JSON.stringify(reports, null, 2))
