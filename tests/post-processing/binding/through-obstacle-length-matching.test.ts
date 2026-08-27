import { expect, test } from "bun:test"
import type { DifferentialPair, SimplifiedPcbTrace } from "../../../lib"
import { getLengthMatchingPairs } from "../../../lib/post-processing/binding/getLengthMatchingPairs"

const traces: SimplifiedPcbTrace[] = [
  {
    type: "pcb_trace",
    pcb_trace_id: "first",
    connection_name: "PAIR_N",
    route: [
      { route_type: "wire", x: 0, y: 0, width: 0.15, layer: "top" },
      {
        route_type: "through_obstacle",
        start: { x: 1, y: 0 },
        end: { x: 1, y: 0 },
        from_layer: "top",
        to_layer: "bottom",
        width: 0.15,
      },
      {
        route_type: "wire",
        x: 2,
        y: 0,
        width: 0.15,
        layer: "bottom",
      },
    ],
  },
  {
    type: "pcb_trace",
    pcb_trace_id: "second",
    connection_name: "PAIR_P",
    route: [
      { route_type: "wire", x: 0, y: 1, width: 0.15, layer: "bottom" },
      { route_type: "wire", x: 1.5, y: 1, width: 0.15, layer: "bottom" },
    ],
  },
]

const pair: DifferentialPair = {
  connectionNames: ["PAIR_N", "PAIR_P"],
  lengthTolerance: 0.01,
}

test("selects an unresolved pair that contains through-obstacle copper", () => {
  expect(
    getLengthMatchingPairs({
      traces,
      declaredPairs: [pair],
      reroutedPairs: [],
      layerCount: 2,
    }),
  ).toEqual([pair])
})
