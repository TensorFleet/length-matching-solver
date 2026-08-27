import type { PostProcessingSolverParams } from "../lib"
import { createPostProcessingModel } from "../lib/post-processing/binding/createPostProcessingModel"
import { DifferentialPairReroutingSolver } from "../lib/post-processing/solvers/DifferentialPairReroutingSolver"

const inputPath =
  process.argv[2] ??
  "fixtures/tensorfleet-b2.23-j802/post-processing-input-six-layer.json"
const params = (await Bun.file(inputPath).json()) as PostProcessingSolverParams
const model = createPostProcessingModel(params)
const solver = new DifferentialPairReroutingSolver(model.params)
if (process.env.ROUTING_PAIR_INDEX_ORDER) {
  const order = process.env.ROUTING_PAIR_INDEX_ORDER.split(",").map(Number)
  ;(
    solver as unknown as {
      routingPairs: typeof model.params.simpleRouteJson.differentialPairs
    }
  ).routingPairs = order.map(
    (index) => model.params.simpleRouteJson.differentialPairs[index]!,
  )
}
const startedAt = performance.now()
let nextReport = 10_000
while (!solver.solved && !solver.failed) {
  solver.step()
  if (solver.iterations >= nextReport) {
    console.error(
      JSON.stringify({
        elapsedMs: Math.round((performance.now() - startedAt) * 100) / 100,
        iterations: solver.iterations,
        progress: solver.progress,
        stats: solver.stats,
      }),
    )
    nextReport += 10_000
  }
}
console.log(
  JSON.stringify(
    {
      elapsedMs: Math.round((performance.now() - startedAt) * 100) / 100,
      iterations: solver.iterations,
      solved: solver.solved,
      failed: solver.failed,
      error: solver.error,
      output: solver.getBestEffortOutput(),
    },
    null,
    2,
  ),
)
