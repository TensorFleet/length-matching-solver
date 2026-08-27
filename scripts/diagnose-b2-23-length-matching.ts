import type { PostProcessingSolverParams } from "../lib"
import { LengthMatchingSolver } from "../lib/length-matching-solver"
import { createLengthMatchingBinding } from "../lib/post-processing/binding/createLengthMatchingBinding"
import { createPostProcessingModel } from "../lib/post-processing/binding/createPostProcessingModel"
import { reconstructSimplifiedPcbTraces } from "../lib/post-processing/binding/reconstructSimplifiedPcbTraces"
import { DifferentialPairReroutingSolver } from "../lib/post-processing/solvers/DifferentialPairReroutingSolver"
import type { DifferentialPairReroutingOutput } from "../lib/post-processing/solvers/DifferentialPairReroutingSolver"
import { FortyFiveDegreeSimplificationSolver } from "../lib/post-processing/solvers/FortyFiveDegreeSimplificationSolver"

const inputPath =
  process.argv[2] ??
  "fixtures/tensorfleet-b2.23-j802/post-processing-input-six-layer.json"
const cachePath =
  process.env.REROUTING_CACHE_PATH ?? "/private/tmp/b223-rerouted-output.json"
const params = (await Bun.file(inputPath).json()) as PostProcessingSolverParams
const model = createPostProcessingModel(params)

let rerouted: DifferentialPairReroutingOutput
if (await Bun.file(cachePath).exists()) {
  rerouted = (await Bun.file(
    cachePath,
  ).json()) as DifferentialPairReroutingOutput
} else {
  const solver = new DifferentialPairReroutingSolver(model.params)
  while (!solver.solved && !solver.failed) solver.step()
  if (!solver.solved) throw solver.error ?? new Error("rerouting failed")
  rerouted = solver.getOutput()
  await Bun.write(cachePath, JSON.stringify(rerouted))
}

const { obstacles, bounds, layerCount } = model.params.simpleRouteJson
const simplifier = new FortyFiveDegreeSimplificationSolver({
  ...rerouted,
  obstacles,
  bounds,
  layerCount,
})
while (!simplifier.solved && !simplifier.failed) simplifier.step()
if (!simplifier.solved)
  throw simplifier.error ?? new Error("simplification failed")
const binding = createLengthMatchingBinding({
  result: simplifier.getOutput(),
  params: model.params,
})
const matcher = new LengthMatchingSolver(binding.solverParams)
const outcomeCounts = new Map<string, number>()
const samplesByOutcome = new Map<string, unknown>()
const recentStats: unknown[] = []
let previousStats = ""
let thrownError: unknown
while (!matcher.solved && !matcher.failed) {
  try {
    matcher.step()
  } catch (error) {
    thrownError = error
    break
  }
  const serialized = JSON.stringify(matcher.stats)
  if (serialized !== previousStats) {
    const current = matcher.stats as Record<string, unknown>
    const key = [
      current.pair ?? "no-pair",
      current.accepted === true
        ? "accepted"
        : (current.invalidReason ?? "not-evaluated"),
    ].join("|")
    outcomeCounts.set(key, (outcomeCounts.get(key) ?? 0) + 1)
    if (!samplesByOutcome.has(key))
      samplesByOutcome.set(key, structuredClone(matcher.stats))
    recentStats.push(structuredClone(matcher.stats))
    if (recentStats.length > 20) recentStats.shift()
  }
  previousStats = serialized
}
let reconstruction: { accepted: boolean; error: string | null } = {
  accepted: false,
  error: "length matcher did not solve",
}
if (matcher.solved) {
  try {
    reconstructSimplifiedPcbTraces({
      binding,
      result: matcher.getOutput(),
      simplified: simplifier.getOutput(),
      params: model.params,
    })
    reconstruction = { accepted: true, error: null }
  } catch (error) {
    reconstruction = {
      accepted: false,
      error: error instanceof Error ? error.message : String(error),
    }
  }
}

console.log(
  JSON.stringify(
    {
      cachePath,
      solved: matcher.solved,
      failed: matcher.failed,
      error:
        thrownError instanceof Error
          ? { name: thrownError.name, message: thrownError.message }
          : matcher.error,
      iterations: matcher.iterations,
      outcomeCounts: Object.fromEntries(outcomeCounts),
      samplesByOutcome: Object.fromEntries(samplesByOutcome),
      recentStats,
      obstacleCount: binding.solverParams.obstacles?.length ?? 0,
      output: matcher.getBestEffortOutput(),
      reconstruction,
    },
    null,
    2,
  ),
)
