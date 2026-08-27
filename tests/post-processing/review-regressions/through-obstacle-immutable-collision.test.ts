import { expect, test } from "bun:test"
import type { SimplifiedPcbTrace } from "../../../lib"
import { validateCandidateGeometry } from "../../../lib/post-processing/geometry/validateCandidateGeometry"
import { parseSimplifiedPcbTrace } from "../../../lib/post-processing/model/parseSimplifiedPcbTrace"

test("checks through-obstacle copper against immutable copper on every spanned layer", () => {
  const first: SimplifiedPcbTrace = {
    type: "pcb_trace",
    pcb_trace_id: "first",
    connection_name: "PAIR_N",
    route: [
      { route_type: "wire", x: 0, y: 0, width: 0.15, layer: "top" },
      {
        route_type: "through_obstacle",
        start: { x: 0, y: 0 },
        end: { x: 2, y: 0 },
        from_layer: "top",
        to_layer: "bottom",
        width: 0.15,
      },
      { route_type: "wire", x: 3, y: 0, width: 0.15, layer: "bottom" },
    ],
  }
  const second: SimplifiedPcbTrace = {
    type: "pcb_trace",
    pcb_trace_id: "second",
    connection_name: "PAIR_P",
    route: [
      { route_type: "wire", x: 0, y: 3, width: 0.15, layer: "top" },
      { route_type: "wire", x: 3, y: 3, width: 0.15, layer: "top" },
    ],
  }
  const immutable: SimplifiedPcbTrace = {
    type: "pcb_trace",
    pcb_trace_id: "immutable",
    connection_name: "OTHER",
    route: [
      { route_type: "wire", x: 1, y: -1, width: 0.15, layer: "bottom" },
      { route_type: "wire", x: 1, y: 1, width: 0.15, layer: "bottom" },
    ],
  }
  const diagnostics: string[] = []

  expect(
    validateCandidateGeometry(
      parseSimplifiedPcbTrace(first, 2, { allowThroughObstacle: true }),
      parseSimplifiedPcbTrace(second, 2, { allowThroughObstacle: true }),
      {
        immutableTraces: [immutable],
        obstacles: [],
        bounds: { minX: -2, maxX: 4, minY: -2, maxY: 4 },
        layerCount: 2,
        obstacleMargin: 0.1,
        diagnostics,
      },
    ),
  ).toBe(false)
  expect(diagnostics).toContain("segment-PAIR_N-trace-OTHER")
})
