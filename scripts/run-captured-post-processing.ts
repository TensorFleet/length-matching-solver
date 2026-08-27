import { getPngBufferFromGraphicsObject } from "graphics-debug"
import { PostProcessingSolver, type PostProcessingSolverParams } from "../lib"

const [inputPath, maxMsRaw, outputPath, visualizationPath] =
  process.argv.slice(2)
if (!inputPath || !outputPath)
  throw new Error(
    "usage: bun run scripts/runCapturedPostProcessing.ts INPUT.json [MAX_MS] OUTPUT.json [OUTPUT.png]",
  )

const maxMs = Number(maxMsRaw ?? 600_000)
if (!Number.isFinite(maxMs) || maxMs <= 0)
  throw new Error("MAX_MS must be a positive finite number")
const params = (await Bun.file(inputPath).json()) as PostProcessingSolverParams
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
if (output) await Bun.write(outputPath, `${JSON.stringify(output, null, 2)}\n`)
if (visualizationPath)
  await Bun.write(
    visualizationPath,
    await getPngBufferFromGraphicsObject(solver.visualize(), {
      backgroundColor: "#ffffff",
      pngWidth: 1600,
      pngHeight: 1200,
    }),
  )
const accepted =
  Boolean(output) && output!.postProcessingErrors.length === 0 && !thrown
console.log(
  JSON.stringify(
    {
      accepted,
      solved: solver.solved,
      failed: solver.failed,
      timedOut: !solver.solved && !solver.failed,
      elapsedMs: Math.round(elapsedMs * 100) / 100,
      iterations: solver.iterations,
      progress: solver.progress,
      stats: solver.stats,
      routeCount: output?.hdRoutes.length,
      postProcessingErrors: output?.postProcessingErrors,
      error: thrown instanceof Error ? thrown.message : String(thrown ?? ""),
    },
    null,
    2,
  ),
)
if (!accepted) process.exitCode = 2
