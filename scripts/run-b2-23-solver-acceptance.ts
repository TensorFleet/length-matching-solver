import { mkdir } from "node:fs/promises"
import { dirname } from "node:path"
import { PostProcessingSolver, type PostProcessingSolverParams } from "../lib"
import {
  findConnectionRouteIndexes,
  getConnectionLength,
} from "../lib/length-matching/connection-routes"

const EXPECTED_INPUT_SHA256 =
  "64256db849253f08e7ae417d2e8fc091c87f13e15f7efd70a500e15be9bdea6f"
const DEFAULT_INPUT =
  "fixtures/tensorfleet-b2.23-j802/post-processing-input-six-layer.json"
const DEFAULT_REPORT = "reports/b2-23-solver-acceptance.json"

const [inputPath = DEFAULT_INPUT, reportPath = DEFAULT_REPORT, maxMsRaw] =
  process.argv.slice(2)
const maxMs = Number(maxMsRaw ?? 600_000)
if (!Number.isFinite(maxMs) || maxMs <= 0)
  throw new Error("MAX_MS must be a positive finite number")

const inputBytes = await Bun.file(inputPath).arrayBuffer()
const inputSha256 = new Bun.CryptoHasher("sha256")
  .update(inputBytes)
  .digest("hex")
const params = JSON.parse(
  new TextDecoder().decode(inputBytes),
) as PostProcessingSolverParams
const inputRouteByName = new Map(
  params.hdRoutes.map((route) => [route.connectionName, route]),
)
const endpointKey = (route: (typeof params.hdRoutes)[number]): string => {
  const endpoints = [route.route[0], route.route.at(-1)]
  if (!endpoints[0] || !endpoints[1]) return "missing"
  return endpoints
    .map((point) => `${point.x.toFixed(8)},${point.y.toFixed(8)},${point.z}`)
    .sort()
    .join("|")
}

const solver = new PostProcessingSolver(params)
const startedAt = performance.now()
const progressIntervalMs = Number(process.env.PROGRESS_INTERVAL_MS ?? 30_000)
let nextProgressAt = progressIntervalMs
let thrown: unknown
try {
  while (
    !solver.solved &&
    !solver.failed &&
    performance.now() - startedAt < maxMs
  ) {
    solver.step()
    const elapsedMs = performance.now() - startedAt
    if (elapsedMs >= nextProgressAt) {
      console.error(
        JSON.stringify({
          elapsedMs: Math.round(elapsedMs * 100) / 100,
          iterations: solver.iterations,
          progress: solver.progress,
          stats: solver.stats,
        }),
      )
      nextProgressAt += progressIntervalMs
    }
  }
} catch (error) {
  thrown = error
}

const elapsedMs = performance.now() - startedAt
const output = solver.solved && !solver.failed ? solver.getOutput() : undefined
const endpointResults = (output?.hdRoutes ?? []).map((route) => {
  const inputRoute = inputRouteByName.get(route.connectionName)
  return {
    connectionName: route.connectionName,
    valid:
      inputRoute !== undefined &&
      endpointKey(inputRoute) === endpointKey(route),
  }
})
const pairResults = params.differentialPairs.map((pair) => {
  const residualMm = output
    ? Math.abs(
        getConnectionLength(
          output.hdRoutes,
          findConnectionRouteIndexes(output.hdRoutes, pair.connectionNames[0]),
        ) -
          getConnectionLength(
            output.hdRoutes,
            findConnectionRouteIndexes(
              output.hdRoutes,
              pair.connectionNames[1],
            ),
          ),
      )
    : null
  return {
    connectionNames: pair.connectionNames,
    residualMm,
    toleranceMm: pair.lengthTolerance,
    valid: residualMm !== null && residualMm <= pair.lengthTolerance + 1e-8,
  }
})
const pairConnectionNames = new Set(
  params.differentialPairs.flatMap((pair) => pair.connectionNames),
)
const expectedThroughViaLayers = Array.from(
  { length: params.layerCount },
  (_, index) => index,
)
const generatedViaResults = (output?.hdRoutes ?? [])
  .filter((route) => pairConnectionNames.has(route.connectionName))
  .flatMap((route) =>
    route.vias.map((via, index) => ({
      connectionName: route.connectionName,
      viaIndex: index,
      zLayers: via.zLayers ?? [],
      valid:
        via.zLayers?.length === expectedThroughViaLayers.length &&
        expectedThroughViaLayers.every((layer) => via.zLayers!.includes(layer)),
    })),
  )
const throughViaProvenanceAccepted = generatedViaResults.every(
  (result) => result.valid,
)
const solverStageAccepted =
  inputSha256 === EXPECTED_INPUT_SHA256 &&
  params.layerCount === 6 &&
  params.hdRoutes.length === 15 &&
  params.differentialPairs.length === 5 &&
  output !== undefined &&
  output.hdRoutes.length === 15 &&
  output.postProcessingErrors.length === 0 &&
  endpointResults.length === 15 &&
  endpointResults.every((result) => result.valid) &&
  pairResults.every((result) => result.valid) &&
  throughViaProvenanceAccepted &&
  thrown === undefined
const report = {
  gate: "TensorFleet B2.23 J802 zero-KiCad-routing acceptance",
  accepted: false,
  solverStageAccepted,
  runtime: {
    bun: Bun.version,
    elapsedMs: Math.round(elapsedMs * 100) / 100,
    iterations: solver.iterations,
    progress: solver.progress,
  },
  input: {
    path: inputPath,
    sha256: inputSha256,
    expectedSha256: EXPECTED_INPUT_SHA256,
    immutableFixture: inputSha256 === EXPECTED_INPUT_SHA256,
    routeCount: params.hdRoutes.length,
    differentialPairCount: params.differentialPairs.length,
    layerCount: params.layerCount,
    obstacleCount: params.obstacles.length,
  },
  solver: {
    solved: solver.solved,
    failed: solver.failed,
    timedOut: !solver.solved && !solver.failed,
    routeCount: output?.hdRoutes.length ?? 0,
    endpointResults,
    pairResults,
    throughViaProvenanceAccepted,
    generatedViaResults,
    postProcessingErrors: output?.postProcessingErrors ?? [],
    thrownError:
      thrown instanceof Error ? thrown.message : String(thrown ?? ""),
  },
  downstream: {
    unchangedKiCadImport: "not_run",
    copperProvenance: "not_run",
    kicadDrc: "not_run",
    kicadUnconnected: "not_run",
    endpointAudit: "not_run",
    pairSkewAudit: "not_run",
    carrierReleaseGates: "not_run",
    reason: solverStageAccepted
      ? "solver stage passed; run carrier-side unchanged-import gate"
      : "solver stage failed; importing or repairing copper is forbidden",
  },
}
await mkdir(dirname(reportPath), { recursive: true })
await Bun.write(reportPath, `${JSON.stringify(report, null, 2)}\n`)
console.log(JSON.stringify(report, null, 2))
process.exitCode = solverStageAccepted ? 0 : 2
