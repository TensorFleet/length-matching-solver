import { createLengthMatchingBinding } from "../lib/post-processing/binding/createLengthMatchingBinding"
import type { FortyFiveDegreeSimplificationOutput } from "../lib/post-processing/solvers/FortyFiveDegreeSimplificationSolver"
import type { InternalPostProcessingParams } from "../lib/post-processing/types"

const createCapturedLengthMatcherInput = async (): Promise<void> => {
  const [simplificationPath, simpleRouteJsonPath, outputPath] =
    process.argv.slice(2)
  if (!simplificationPath || !simpleRouteJsonPath || !outputPath)
    throw new Error(
      "usage: bun run scripts/createCapturedLengthMatcherInput.ts SIMPLIFIED.json SRJ.json OUTPUT.json",
    )
  const result = (await Bun.file(
    simplificationPath,
  ).json()) as FortyFiveDegreeSimplificationOutput
  const simpleRouteJson = (await Bun.file(
    simpleRouteJsonPath,
  ).json()) as InternalPostProcessingParams["simpleRouteJson"]
  const binding = createLengthMatchingBinding({
    result,
    params: { simpleRouteJson },
  })
  await Bun.write(
    outputPath,
    `${JSON.stringify(binding.solverParams, null, 2)}\n`,
  )
  console.log(
    JSON.stringify(
      {
        outputPath,
        differentialPairCount: binding.solverParams.differentialPairs.length,
        connectionNames: binding.solverParams.differentialPairs.map(
          (pair) => pair.connectionNames,
        ),
      },
      null,
      2,
    ),
  )
}

await createCapturedLengthMatcherInput()
