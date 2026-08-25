import { LengthMatchingSolver } from "../lib"
import type { LengthMatchingSolverParams } from "../lib"
import {
  findConnectionRouteIndexes,
  getConnectionLength,
} from "../lib/length-matching/connection-routes"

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
      "usage: bun run scripts/runCapturedLengthMatcher.ts INPUT.json [MAX_MS]",
    )
  const maxMs = Number(process.argv[3] ?? 60_000)
  const params = (await Bun.file(inputPath).json()) as LengthMatchingSolverParams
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
  while (
    !solver.solved &&
    !solver.failed &&
    performance.now() - startedAt < maxMs
  )
    solver.step()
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
  console.log(JSON.stringify(result, null, 2))
  if (!solver.solved || solver.failed) process.exitCode = 2
}

await runCapturedLengthMatcher()
