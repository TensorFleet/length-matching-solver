import type { PostProcessingSolverParams } from "../lib"
import { createPostProcessingModel } from "../lib/post-processing/binding/createPostProcessingModel"
import { validateCandidateGeometry } from "../lib/post-processing/geometry/validateCandidateGeometry"
import { parseSimplifiedPcbTrace } from "../lib/post-processing/model/parseSimplifiedPcbTrace"
import { getConnectionNetAliases } from "../lib/post-processing/routing/getConnectionNetAliases"

const inputPath =
  process.argv[2] ??
  "fixtures/tensorfleet-b2.23-j802/post-processing-input-six-layer.json"
const params = (await Bun.file(inputPath).json()) as PostProcessingSolverParams
const model = createPostProcessingModel(params)
const pairNames = new Set(
  model.params.simpleRouteJson.differentialPairs.flatMap(
    (pair) => pair.connectionNames,
  ),
)
const trackAliases = new Set([...pairNames].flatMap(getConnectionNetAliases))
const immutableTraces = model.params.simpleRouteJson.traces.filter(
  (trace) => !pairNames.has(trace.connection_name),
)
const reports = model.params.simpleRouteJson.differentialPairs.map((pair) => {
  const traces = pair.connectionNames.map((name) =>
    model.params.simpleRouteJson.traces.find(
      (trace) => trace.connection_name === name,
    ),
  )
  if (!traces[0] || !traces[1]) return { pair: pair.connectionNames, valid: false }
  const diagnostics: string[] = []
  const parsed = traces.map((trace) =>
    parseSimplifiedPcbTrace(trace!, model.params.simpleRouteJson.layerCount, {
      allowThroughObstacle: true,
    }),
  )
  const valid = validateCandidateGeometry(parsed[0]!, parsed[1]!, {
    immutableTraces,
    obstacles: model.params.simpleRouteJson.obstacles,
    bounds: model.params.simpleRouteJson.bounds,
    layerCount: model.params.simpleRouteJson.layerCount,
    obstacleMargin: 0.1,
    circularViaObstacles: true,
    allowViaLeadInOverlap: true,
    replaceableTrackConnectionNames: trackAliases,
    diagnostics,
  })
  return { pair: pair.connectionNames, valid, diagnostics }
})
console.log(JSON.stringify(reports, null, 2))
