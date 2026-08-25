import type { LengthMatchingSolverParams } from "../lib"

const [inputPath, outputPath] = process.argv.slice(2)
if (!inputPath || !outputPath)
  throw new Error(
    "usage: bun run scripts/sanitizeCapturedRouteBacktracks.ts INPUT.json OUTPUT.json",
  )
const params = (await Bun.file(inputPath).json()) as LengthMatchingSolverParams
const selectedNames = new Set(
  params.differentialPairs.flatMap((pair) => pair.connectionNames),
)
const removals: Array<{
  connectionName: string
  point: { x: number; y: number; z: number }
}> = []
for (const route of params.hdRoutes) {
  const logicalName = route.rootConnectionName ?? route.connectionName
  if (!selectedNames.has(logicalName)) continue
  let changed = true
  while (changed) {
    changed = false
    for (let index = 1; index < route.route.length - 1; index++) {
      const previous = route.route[index - 1]!
      const point = route.route[index]!
      const next = route.route[index + 1]!
      if (
        previous.z !== point.z ||
        point.z !== next.z ||
        previous.toNextSegmentType ||
        point.toNextSegmentType
      )
        continue
      const incoming = { x: point.x - previous.x, y: point.y - previous.y }
      const outgoing = { x: next.x - point.x, y: next.y - point.y }
      const incomingLength = Math.hypot(incoming.x, incoming.y)
      const outgoingLength = Math.hypot(outgoing.x, outgoing.y)
      if (incomingLength <= 1e-10 || outgoingLength <= 1e-10) {
        removals.push({ connectionName: logicalName, point })
        route.route.splice(index, 1)
        changed = true
        break
      }
      const cross = incoming.x * outgoing.y - incoming.y * outgoing.x
      const dot = incoming.x * outgoing.x + incoming.y * outgoing.y
      if (
        Math.abs(cross) <= incomingLength * outgoingLength * 1e-8 &&
        dot < 0
      ) {
        removals.push({ connectionName: logicalName, point })
        route.route.splice(index, 1)
        changed = true
        break
      }
    }
  }
}
await Bun.write(outputPath, `${JSON.stringify(params, null, 2)}\n`)
console.log(
  JSON.stringify(
    { outputPath, removedPointCount: removals.length, removals },
    null,
    2,
  ),
)
