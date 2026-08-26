import type {
  LengthMatchingSolverParams,
  PostProcessingSolverParams,
} from "../lib"

const [postProcessingInputPath, obstacleSourcePath, outputPath] =
  process.argv.slice(2)
if (!postProcessingInputPath || !obstacleSourcePath || !outputPath)
  throw new Error(
    "usage: bun run scripts/createJ802AllPairsMatcherFromPostProcessing.ts POST_PROCESSING.json OBSTACLE_SRJ.json OUTPUT.json",
  )
const post = (await Bun.file(
  postProcessingInputPath,
).json()) as PostProcessingSolverParams
const obstacleSource = (await Bun.file(obstacleSourcePath).json()) as {
  obstacles: LengthMatchingSolverParams["obstacles"]
}
const nameByPad = new Map<string, string>()
for (const route of post.hdRoutes) {
  const match = /^J802_(\d+)_/.exec(route.connectionName)
  if (match) nameByPad.set(match[1]!, route.connectionName)
}
const padPairs = [
  ["2", "3"],
  ["5", "6"],
  ["8", "9"],
  ["11", "12"],
  ["14", "15"],
] as const
const template = post.differentialPairs[0]
if (!template) throw new Error("post-processing input has no pair template")
const differentialPairs = padPairs.map(([negativePad, positivePad]) => {
  const negative = nameByPad.get(negativePad)
  const positive = nameByPad.get(positivePad)
  if (!negative || !positive)
    throw new Error(
      `post-processing input is missing J802 pads ${negativePad}/${positivePad}`,
    )
  return { ...template, connectionNames: [negative, positive] }
})
const selectedNames = new Set(
  differentialPairs.flatMap((pair) => pair.connectionNames),
)
const layerName = (z: number): string =>
  z === 0 ? "top" : z === post.layerCount - 1 ? "bottom" : `inner${z}`
const originalConnections = post.hdRoutes
  .filter((route) => selectedNames.has(route.connectionName))
  .map((route) => {
    const start = route.route[0]
    const end = route.route.at(-1)
    if (!start || !end)
      throw new Error(`route ${route.connectionName} has no endpoints`)
    return {
      name: route.connectionName,
      pointsToConnect: [
        { x: start.x, y: start.y, layer: layerName(start.z) },
        { x: end.x, y: end.y, layer: layerName(end.z) },
      ],
    }
  })
if (originalConnections.length !== 10)
  throw new Error(
    `expected ten pair connections, found ${originalConnections.length}`,
  )
const output: LengthMatchingSolverParams = {
  hdRoutes: structuredClone(post.hdRoutes),
  originalConnections,
  differentialPairs,
  obstacles: obstacleSource.obstacles,
  bounds: post.bounds,
  obstacleMargin: 0.1,
  layerCount: post.layerCount,
}
await Bun.write(outputPath, `${JSON.stringify(output, null, 2)}\n`)
console.log(
  JSON.stringify(
    {
      outputPath,
      routeCount: output.hdRoutes.length,
      connectionCount: output.originalConnections.length,
      pairCount: output.differentialPairs?.length,
      obstacleCount: output.obstacles?.length,
      obstacleMargin: output.obstacleMargin,
    },
    null,
    2,
  ),
)
