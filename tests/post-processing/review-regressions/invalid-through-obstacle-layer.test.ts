import { expect, test } from "bun:test"
import type { SimplifiedPcbTrace } from "../../../lib"
import { parseSimplifiedPcbTrace } from "../../../lib/post-processing/model/parseSimplifiedPcbTrace"

test("rejects an unknown through-obstacle destination layer", () => {
  const trace: SimplifiedPcbTrace = {
    type: "pcb_trace",
    pcb_trace_id: "invalid-layer",
    connection_name: "PAIR_N",
    route: [
      { route_type: "wire", x: 0, y: 0, width: 0.15, layer: "top" },
      {
        route_type: "through_obstacle",
        start: { x: 0, y: 0 },
        end: { x: 1, y: 0 },
        from_layer: "top",
        to_layer: "unknown",
        width: 0.15,
      },
      { route_type: "wire", x: 2, y: 0, width: 0.15, layer: "bottom" },
    ],
  }

  expect(() =>
    parseSimplifiedPcbTrace(trace, 2, { allowThroughObstacle: true }),
  ).toThrow(/invalid through-obstacle transition/)
})
