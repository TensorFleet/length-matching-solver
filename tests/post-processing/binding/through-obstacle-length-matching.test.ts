import { expect, test } from "bun:test"
import type { DifferentialPair, SimplifiedPcbTrace } from "../../../lib"
import { createLengthMatchingBinding } from "../../../lib/post-processing/binding/createLengthMatchingBinding"
import { getLengthMatchingPairs } from "../../../lib/post-processing/binding/getLengthMatchingPairs"
import { reconstructSimplifiedPcbTraces } from "../../../lib/post-processing/binding/reconstructSimplifiedPcbTraces"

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

const simpleRouteJson = {
  traces,
  differentialPairs: [pair],
  obstacles: [],
  bounds: { minX: -1, maxX: 3, minY: -1, maxY: 2 },
  layerCount: 2,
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

test("preserves a bound through-obstacle transition during reconstruction", () => {
  const binding = createLengthMatchingBinding({
    result: { traces, reroutedPairs: [] },
    params: { simpleRouteJson },
  })
  const pairPBinding = binding.traceBindings.find(
    (traceBinding) =>
      binding.solverParams.hdRoutes[traceBinding.matchedRouteIndex]
        ?.connectionName === "PAIR_P",
  )!
  const matchedHdRoutes = structuredClone(binding.solverParams.hdRoutes)
  matchedHdRoutes[pairPBinding.matchedRouteIndex]!.route = [
    { x: 0, y: 1, z: 1, traceThickness: 0.15 },
    { x: 0.75, y: 1, z: 1, traceThickness: 0.15 },
    { x: 0.75, y: 1.25, z: 1, traceThickness: 0.15 },
    { x: 1.5, y: 1.25, z: 1, traceThickness: 0.15 },
    { x: 1.5, y: 1, z: 1, traceThickness: 0.15 },
  ]

  const rebuilt = reconstructSimplifiedPcbTraces({
    binding,
    result: { matchedHdRoutes },
    simplified: { traces, reroutedPairs: [] },
    params: { simpleRouteJson },
  })
  expect(
    rebuilt[0]!.route.filter(
      (entry) => entry.route_type === "through_obstacle",
    ),
  ).toEqual([
    {
      route_type: "through_obstacle",
      start: { x: 1, y: 0 },
      end: { x: 1, y: 0 },
      from_layer: "top",
      to_layer: "bottom",
      width: 0.15,
    },
  ])
})
