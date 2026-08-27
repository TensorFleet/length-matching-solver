import { expect, test } from "bun:test"
import type { SimplifiedPcbTrace } from "../../../lib"
import { DifferentialPairRoutingSession } from "../../../lib/post-processing/routing/DifferentialPairRoutingSession"

test("routes a pair whose terminal lane axes are orthogonal", () => {
  const trace = (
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
  const session = new DifferentialPairRoutingSession({
    pair: {
      connectionNames: ["N", "P"],
      lengthTolerance: 0.15,
      maxUncoupledLength: 3,
      minimumCenterlineDistance: 0.35,
      maximumCenterlineDistance: 0.35,
    },
    traces: [
      trace("N", { x: 0, y: 0 }, { x: 10, y: 10 }),
      trace("P", { x: 0.5, y: 0 }, { x: 10, y: 10.5 }),
    ],
    obstacles: [],
    bounds: { minX: -1, maxX: 12, minY: -1, maxY: 12 },
    layerCount: 2,
  })

  while (!session.isComplete()) session.step()

  expect(session.getResult().status).toBe("accepted")
  expect(
    session
      .getPreparationDiagnostics()
      .some((diagnostic) => diagnostic.outcome === "ready"),
  ).toBe(true)
})
