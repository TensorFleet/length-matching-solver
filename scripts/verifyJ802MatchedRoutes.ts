import { getPngBufferFromGraphicsObject } from "graphics-debug"
import type {
  DifferentialPair,
  LengthMatchingSolverParams,
  Obstacle,
  PostProcessingSolverParams,
} from "../lib"
import {
  findConnectionRouteIndexes,
  getConnectionLength,
} from "../lib/length-matching/connection-routes"
import { createPostProcessingModel } from "../lib/post-processing/binding/createPostProcessingModel"
import { validateCandidateGeometry } from "../lib/post-processing/geometry/validateCandidateGeometry"
import { parseSimplifiedPcbTrace } from "../lib/post-processing/model/parseSimplifiedPcbTrace"
import { createPostProcessingVisualization } from "../lib/post-processing/visualization/createPostProcessingVisualization"

const main = async () => {
  const [inputPath, baselinePath, outputSummaryPath, visualizationPath] =
    process.argv.slice(2)
  if (!inputPath || !baselinePath || !outputSummaryPath || !visualizationPath)
    throw new Error(
      "usage: bun run scripts/verifyJ802MatchedRoutes.ts MATCHED.json BASELINE.json SUMMARY.json OUTPUT.png",
    )

  const input = (await Bun.file(inputPath).json()) as LengthMatchingSolverParams
  const baseline = (await Bun.file(
    baselinePath,
  ).json()) as LengthMatchingSolverParams
  for (const [label, params] of [
    ["matched", input],
    ["baseline", baseline],
  ] as const) {
    if (
      !params.differentialPairs ||
      !params.obstacles ||
      !params.bounds ||
      !params.layerCount
    )
      throw new Error(`${label} input is missing geometry constraints`)
  }

  const createModel = (params: LengthMatchingSolverParams) =>
    createPostProcessingModel({
      hdRoutes: params.hdRoutes,
      differentialPairs: params.differentialPairs,
      obstacles: params.obstacles,
      bounds: params.bounds,
      layerCount: params.layerCount,
    } as PostProcessingSolverParams)
  const model = createModel(input)
  const baselineModel = createModel(baseline)

  const endpointResults = input.originalConnections.map((connection) => {
    const routes = input.hdRoutes.filter(
      (route) =>
        (route.rootConnectionName ?? route.connectionName) === connection.name,
    )
    if (routes.length !== 1)
      return {
        connectionName: connection.name,
        valid: false,
        reason: `route-count-${routes.length}`,
      }
    const route = routes[0]!
    const routeEnds = [route.route[0], route.route.at(-1)]
    const expected = connection.pointsToConnect
    const pointMatches = (
      routePoint: (typeof routeEnds)[number],
      connectionPoint: (typeof expected)[number],
    ) => {
      if (!routePoint || !connectionPoint || !("layer" in connectionPoint))
        return false
      const layer =
        routePoint.z === 0
          ? "top"
          : routePoint.z === input.layerCount! - 1
            ? "bottom"
            : `inner${routePoint.z}`
      return (
        Math.hypot(
          routePoint.x - connectionPoint.x,
          routePoint.y - connectionPoint.y,
        ) <= 5e-6 && layer === connectionPoint.layer
      )
    }
    const valid =
      expected.length === 2 &&
      ((pointMatches(routeEnds[0], expected[0]) &&
        pointMatches(routeEnds[1], expected[1])) ||
        (pointMatches(routeEnds[0], expected[1]) &&
          pointMatches(routeEnds[1], expected[0])))
    return {
      connectionName: connection.name,
      valid,
      reason: valid ? "" : "endpoint-mismatch",
    }
  })

  const getPairTraces = (
    sourceModel: ReturnType<typeof createModel>,
    pair: DifferentialPair,
  ) => {
    const names = new Set(pair.connectionNames)
    const traces = sourceModel.params.simpleRouteJson.traces.filter((trace) =>
      names.has(trace.connection_name),
    )
    if (traces.length !== 2)
      throw new Error(
        `expected two traces for ${pair.connectionNames.join("/")}`,
      )
    return traces
  }

  const collectFixedObstacleDiagnostics = (params: {
    traces: ReturnType<typeof getPairTraces>
    pair: DifferentialPair
    source: LengthMatchingSolverParams
  }): string[] => {
    const parsed = params.traces.map((trace) =>
      parseSimplifiedPcbTrace(trace, params.source.layerCount!, {
        allowThroughObstacle: true,
      }),
    )
    let remaining = [...params.source.obstacles!]
    const diagnostics: string[] = []
    for (
      let iteration = 0;
      iteration <= params.source.obstacles!.length;
      iteration++
    ) {
      const current: string[] = []
      const valid = validateCandidateGeometry(parsed[0]!, parsed[1]!, {
        immutableTraces: [],
        obstacles: remaining,
        bounds: params.source.bounds!,
        layerCount: params.source.layerCount!,
        obstacleMargin: params.source.obstacleMargin ?? 0.1,
        diagnostics: current,
        allowViaLeadInOverlap: true,
        replaceableTrackConnectionNames: new Set(params.pair.connectionNames),
        circularViaObstacles: true,
      })
      if (valid) break
      const collision = current.find((item) => item.includes("-obstacle-"))
      if (!collision) {
        diagnostics.push(...current)
        break
      }
      diagnostics.push(collision)
      const obstacleId = collision.slice(collision.indexOf("-obstacle-") + 10)
      const next = remaining.filter(
        (obstacle: Obstacle) => obstacle.obstacleId !== obstacleId,
      )
      if (next.length === remaining.length) {
        diagnostics.push(`unresolved-obstacle-${obstacleId}`)
        break
      }
      remaining = next
    }
    return diagnostics
  }

  const geometryResults = input.differentialPairs!.map((pair) => {
    const pairNames = new Set(pair.connectionNames)
    const traces = getPairTraces(model, pair)
    const parsed = traces.map((trace) =>
      parseSimplifiedPcbTrace(trace, input.layerCount!, {
        allowThroughObstacle: true,
      }),
    )
    const baseContext = {
      bounds: input.bounds!,
      layerCount: input.layerCount!,
      obstacleMargin: input.obstacleMargin ?? 0.1,
      allowViaLeadInOverlap: true,
      replaceableTrackConnectionNames: pairNames,
      circularViaObstacles: true,
    }
    const selfDiagnostics: string[] = []
    const selfGeometryValid = validateCandidateGeometry(
      parsed[0]!,
      parsed[1]!,
      {
        ...baseContext,
        immutableTraces: [],
        obstacles: [],
        diagnostics: selfDiagnostics,
      },
    )
    const fixedObstacleDiagnostics = collectFixedObstacleDiagnostics({
      traces,
      pair,
      source: input,
    })
    const baselineFixedObstacleDiagnostics = collectFixedObstacleDiagnostics({
      traces: getPairTraces(baselineModel, pair),
      pair,
      source: baseline,
    })
    const newFixedObstacleDiagnostics = fixedObstacleDiagnostics.filter(
      (diagnostic) => !baselineFixedObstacleDiagnostics.includes(diagnostic),
    )
    const crossRouteDiagnostics: string[] = []
    const crossRouteGeometryValid = validateCandidateGeometry(
      parsed[0]!,
      parsed[1]!,
      {
        ...baseContext,
        immutableTraces: model.params.simpleRouteJson.traces.filter(
          (trace) => !pairNames.has(trace.connection_name),
        ),
        obstacles: [],
        diagnostics: crossRouteDiagnostics,
      },
    )
    const residualMm = Math.abs(
      getConnectionLength(
        input.hdRoutes,
        findConnectionRouteIndexes(input.hdRoutes, pair.connectionNames[0]),
      ) -
        getConnectionLength(
          input.hdRoutes,
          findConnectionRouteIndexes(input.hdRoutes, pair.connectionNames[1]),
        ),
    )
    return {
      connectionNames: pair.connectionNames,
      residualMm,
      toleranceMm: pair.lengthTolerance,
      withinTolerance: residualMm <= pair.lengthTolerance + 1e-8,
      selfGeometryValid,
      selfDiagnostics,
      fixedObstacleDiagnostics,
      baselineFixedObstacleDiagnostics,
      newFixedObstacleDiagnostics,
      fixedObstacleRegressionFree: newFixedObstacleDiagnostics.length === 0,
      crossRouteGeometryValid,
      crossRouteDiagnostics,
    }
  })

  const finiteRoutePoints = input.hdRoutes.every((route) =>
    route.route.every(
      (point) =>
        Number.isFinite(point.x) &&
        Number.isFinite(point.y) &&
        Number.isInteger(point.z) &&
        point.z >= 0 &&
        point.z < input.layerCount!,
    ),
  )
  const verified =
    input.hdRoutes.length === 15 &&
    finiteRoutePoints &&
    endpointResults.every((result) => result.valid) &&
    geometryResults.every(
      (result) =>
        result.withinTolerance &&
        result.selfGeometryValid &&
        result.fixedObstacleRegressionFree &&
        result.crossRouteGeometryValid,
    )
  const summary = {
    verified,
    routeCount: input.hdRoutes.length,
    finiteRoutePoints,
    endpointResults,
    obstacleCount: input.obstacles!.length,
    obstacleMarginMm: input.obstacleMargin ?? 0.1,
    geometryResults,
  }
  await Bun.write(outputSummaryPath, `${JSON.stringify(summary, null, 2)}\n`)
  await Bun.write(
    visualizationPath,
    await getPngBufferFromGraphicsObject(
      createPostProcessingVisualization({
        traces: model.params.simpleRouteJson.traces,
        obstacles: input.obstacles!,
        bounds: input.bounds!,
        layerCount: input.layerCount!,
        activeConnectionNames: null,
        previewPath: null,
      }),
      { backgroundColor: "#ffffff", pngWidth: 1600, pngHeight: 1200 },
    ),
  )
  console.log(JSON.stringify(summary, null, 2))
  if (!verified) process.exitCode = 2
}

await main()
