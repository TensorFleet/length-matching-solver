import { LengthMatchingSolver } from "../lib"
import type { LengthMatchingSolverParams } from "../lib"
import {
  findConnectionRouteIndexes,
  getConnectionLength,
} from "../lib/length-matching/connection-routes"
import { getPngBufferFromGraphicsObject } from "graphics-debug"

type BenchmarkResult = {
  solved: boolean
  failed: boolean
  timedOut: boolean
  elapsedMs: number
  iterations: number
  progress: number
  stats: Record<string, unknown>
  pairResiduals: Array<{
    connectionNames: [string, string]
    residualMm: number
    toleranceMm: number
  }>
}

const runCapturedLengthMatcher = async (): Promise<void> => {
  const inputPath = process.argv[2]
  if (!inputPath)
    throw new Error(
      "usage: bun run scripts/runCapturedLengthMatcher.ts INPUT.json [MAX_MS] [OUTPUT.json] [OUTPUT.png]",
    )
  const maxMs = Number(process.argv[3] ?? 60_000)
  if (!Number.isFinite(maxMs) || maxMs <= 0)
    throw new Error("MAX_MS must be a positive finite number")
  const outputPath = process.argv[4]
  const visualizationPath = process.argv[5]
  const params = (await Bun.file(
    inputPath,
  ).json()) as LengthMatchingSolverParams
  if (process.env.OBSTACLE_MARGIN) {
    const obstacleMargin = Number(process.env.OBSTACLE_MARGIN)
    if (!Number.isFinite(obstacleMargin) || obstacleMargin < 0)
      throw new Error("OBSTACLE_MARGIN must be a non-negative finite number")
    params.obstacleMargin = obstacleMargin
  }
  if (process.env.SORT_PAIRS_BY_INITIAL_RESIDUAL === "1")
    params.differentialPairs?.sort((left, right) => {
      const residual = (pair: typeof left): number =>
        Math.abs(
          getConnectionLength(
            params.hdRoutes,
            findConnectionRouteIndexes(
              params.hdRoutes,
              pair.connectionNames[0],
            ),
          ) -
            getConnectionLength(
              params.hdRoutes,
              findConnectionRouteIndexes(
                params.hdRoutes,
                pair.connectionNames[1],
              ),
            ),
        )
      return residual(right) - residual(left)
    })
  if (process.env.SORT_PAIRS_BY_INITIAL_RESIDUAL === "1")
    console.error(
      JSON.stringify({
        pairOrder: params.differentialPairs?.map((pair) => ({
          connectionNames: pair.connectionNames,
          initialResidualMm: Math.abs(
            getConnectionLength(
              params.hdRoutes,
              findConnectionRouteIndexes(
                params.hdRoutes,
                pair.connectionNames[0],
              ),
            ) -
              getConnectionLength(
                params.hdRoutes,
                findConnectionRouteIndexes(
                  params.hdRoutes,
                  pair.connectionNames[1],
                ),
              ),
          ),
        })),
      }),
    )
  const solver = new LengthMatchingSolver(params)
  if (process.env.FORCE_DUAL_PLAN === "1") {
    solver.step()
    const activePair = (solver as any).activePair
    if (!activePair)
      throw new Error("diagnostic dual-plan run did not initialize a pair")
    activePair.hasMinimumHeightBlockedAttempt = true
    activePair.candidateIndex = activePair.candidates.length
  }
  const startedAt = performance.now()
  const progressIntervalMs = Number(process.env.PROGRESS_INTERVAL_MS ?? 30_000)
  let nextProgressAt = progressIntervalMs
  let error: unknown
  try {
    while (
      !solver.solved &&
      !solver.failed &&
      performance.now() - startedAt < maxMs
    ) {
      solver.step()
      const elapsed = performance.now() - startedAt
      if (elapsed >= nextProgressAt) {
        console.error(
          JSON.stringify({
            elapsedMs: Math.round(elapsed * 100) / 100,
            iterations: solver.iterations,
            progress: solver.progress,
            stats: solver.stats,
          }),
        )
        nextProgressAt += progressIntervalMs
      }
    }
  } catch (caught) {
    error = caught
  }
  const elapsedMs = performance.now() - startedAt
  const result: BenchmarkResult = {
    solved: solver.solved,
    failed: solver.failed,
    timedOut: !solver.solved && !solver.failed,
    elapsedMs: Math.round(elapsedMs * 100) / 100,
    iterations: solver.iterations,
    progress: solver.progress,
    stats: solver.stats,
    pairResiduals: params.differentialPairs.map((pair) => ({
      connectionNames: pair.connectionNames,
      residualMm: Math.abs(
        getConnectionLength(
          solver.matchedHdRoutes,
          findConnectionRouteIndexes(
            solver.matchedHdRoutes,
            pair.connectionNames[0],
          ),
        ) -
          getConnectionLength(
            solver.matchedHdRoutes,
            findConnectionRouteIndexes(
              solver.matchedHdRoutes,
              pair.connectionNames[1],
            ),
          ),
      ),
      toleranceMm: pair.lengthTolerance,
    })),
  }
  if (outputPath && solver.solved && !solver.failed)
    await Bun.write(
      outputPath,
      `${JSON.stringify(
        { ...params, hdRoutes: solver.matchedHdRoutes },
        null,
        2,
      )}\n`,
    )
  if (visualizationPath)
    await Bun.write(
      visualizationPath,
      await getPngBufferFromGraphicsObject(solver.visualize(), {
        backgroundColor: "#ffffff",
        pngWidth: 1600,
        pngHeight: 1200,
      }),
    )
  console.log(
    JSON.stringify(
      {
        ...result,
        error: error instanceof Error ? error.message : String(error ?? ""),
        obstacleMargin: params.obstacleMargin,
      },
      null,
      2,
    ),
  )
  if (error || !solver.solved || solver.failed) process.exitCode = 2
}

await runCapturedLengthMatcher()
