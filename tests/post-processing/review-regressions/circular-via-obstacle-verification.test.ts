import { expect, test } from "bun:test"
import type { SimplifiedPcbTrace } from "../../../lib"
import { validateCandidateGeometry } from "../../../lib/post-processing/geometry/validateCandidateGeometry"
import { parseSimplifiedPcbTrace } from "../../../lib/post-processing/model/parseSimplifiedPcbTrace"

test("can verify exported via obstacles with their physical circular copper", () => {
  const createTrace = (
    connectionName: string,
    start: { x: number; y: number },
    end: { x: number; y: number },
  ): SimplifiedPcbTrace => ({
    type: "pcb_trace",
    pcb_trace_id: `trace_${connectionName}`,
    connection_name: connectionName,
    route: [start, end].map((point) => ({
      route_type: "wire",
      ...point,
      width: 0.15,
      layer: "top",
    })),
  })
  const first = parseSimplifiedPcbTrace(
    createTrace("P", { x: 0.3, y: 0.3 }, { x: 0.5, y: 0.3 }),
    2,
  )
  const second = parseSimplifiedPcbTrace(
    createTrace("N", { x: 0.3, y: 1.5 }, { x: 0.5, y: 1.5 }),
    2,
  )
  const context = {
    immutableTraces: [],
    obstacles: [
      {
        type: "rect" as const,
        obstacleId: "via_299",
        center: { x: 0, y: 0 },
        width: 0.45,
        height: 0.45,
        layers: ["top", "bottom"],
        connectedTo: ["OTHER"],
      },
    ],
    bounds: { minX: -1, maxX: 2, minY: -1, maxY: 2 },
    layerCount: 2,
    obstacleMargin: 0.1,
  }

  expect(validateCandidateGeometry(first, second, context)).toBe(false)
  expect(
    validateCandidateGeometry(first, second, {
      ...context,
      circularViaObstacles: true,
    }),
  ).toBe(true)
})
