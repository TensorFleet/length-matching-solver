import type {
  SimplifiedPcbTrace,
  SimplifiedPcbTraceRoutePoint,
  SimplifiedPcbTraceWireRoutePoint,
} from "../../types"
import type { PairCandidate, ParsedTrace, Point } from "../model/internal-types"
import { getLayerName } from "../geometry/getLayerName"
import { getSimplifiedTraceLength } from "../length-matching/getSimplifiedTraceLength"
import { parseSimplifiedPcbTrace } from "../model/parseSimplifiedPcbTrace"
import type { CoupledPathPoint } from "./types"

/** Convert a layered spine into two corresponding offset simplified traces. */
export const createCoupledPairCandidate = (input: {
  first: ParsedTrace
  second: ParsedTrace
  reverseSecond: boolean
  path: CoupledPathPoint[]
  centerlineSpacing: number
  edgeGap: number
  side: 1 | -1
  endSide?: 1 | -1
  swapSegmentRank?: number
  layerCount: number
  terminalFanout?: boolean
  lengthTolerance?: number
  maxUncoupledLength?: number
  lengthCompensationVariant?: number
}): PairCandidate => {
  const samePoint = (left: Point, right: Point): boolean =>
    Math.hypot(left.x - right.x, left.y - right.y) <= 1e-8
  if (input.path.length < 2)
    throw new Error(
      "PostProcessingSolver: coupled path has fewer than two stations",
    )
  const requestedEndSide = input.endSide ?? input.side
  const needsLaneSwap = requestedEndSide !== input.side
  if (needsLaneSwap && input.layerCount < 3)
    throw new Error(
      "PostProcessingSolver: a lane-order crossover requires at least three copper layers",
    )
  // Preserve the exact layer topology selected by the search.  Relocating a
  // transition after collision checking invalidates both clearance and route
  // provenance.  If a transition needs more lead-in, the search must reject
  // that transition and find a different one.
  let path = input.path
  let swapStartIndex: number | null = null
  let swapEndIndex: number | null = null
  let swapLayers: [string, string] | null = null
  if (needsLaneSwap) {
    // Give the two through-via pairs enough longitudinal separation that the
    // diagonal crossover traces cannot run back through either via field.
    const minimumSwapLength = Math.max(1.5, input.centerlineSpacing)
    const segments = path
      .slice(0, -1)
      .map((start, index) => {
        const end = path[index + 1]!
        return {
          index,
          start,
          end,
          length:
            start.layer === end.layer
              ? Math.hypot(end.x - start.x, end.y - start.y)
              : 0,
          internal: start.layer !== "top" && start.layer !== "bottom",
        }
      })
      .filter((candidate) => candidate.length >= minimumSwapLength)
      .sort(
        (left, right) =>
          right.index - left.index ||
          Number(right.internal) - Number(left.internal) ||
          right.length - left.length,
      )
    const candidates = segments.flatMap((segment) => {
      const available = segment.length - minimumSwapLength
      const edgeMargin = Math.min(0.5, Math.max(0, available / 2))
      const minimumInset = edgeMargin
      const maximumInset = Math.max(minimumInset, available - edgeMargin)
      const insets = [
        available / 2,
        minimumInset,
        maximumInset,
        minimumInset + (maximumInset - minimumInset) / 4,
        minimumInset + ((maximumInset - minimumInset) * 3) / 4,
      ].filter(
        (inset, index, all) =>
          all.findIndex((other) => Math.abs(other - inset) <= 1e-8) === index,
      )
      const auxiliaryLayers = Array.from(
        { length: input.layerCount },
        (_, index) => getLayerName(index, input.layerCount),
      )
        .filter((layer) => layer !== segment.start.layer)
        .sort((left, right) => {
          const rank = (layer: string) =>
            layer.startsWith("inner") ? 0 : layer === "bottom" ? 1 : 2
          return rank(left) - rank(right) || left.localeCompare(right)
        })
      const singleLaneLayerPairs = auxiliaryLayers.flatMap((layer) => [
        [segment.start.layer, layer] as [string, string],
        [layer, segment.start.layer] as [string, string],
      ])
      const dualLaneLayerPairs = auxiliaryLayers.flatMap((firstLayer) =>
        auxiliaryLayers
          .filter((secondLayer) => secondLayer !== firstLayer)
          .map((secondLayer) => [firstLayer, secondLayer] as [string, string]),
      )
      const layerPairs = [...singleLaneLayerPairs, ...dualLaneLayerPairs]
      return insets.flatMap((inset) =>
        layerPairs.map((layers) => ({ ...segment, inset, layers })),
      )
    })
    const selected = candidates[input.swapSegmentRank ?? 0]
    if (!selected)
      throw new Error(
        "PostProcessingSolver: no straight segment is long enough for a lane-order crossover",
      )
    const unit = {
      x: (selected.end.x - selected.start.x) / selected.length,
      y: (selected.end.y - selected.start.y) / selected.length,
    }
    const inset = selected.inset
    const swapStart = {
      x: selected.start.x + unit.x * inset,
      y: selected.start.y + unit.y * inset,
      layer: selected.start.layer,
    }
    const swapEnd = {
      x: swapStart.x + unit.x * minimumSwapLength,
      y: swapStart.y + unit.y * minimumSwapLength,
      layer: selected.start.layer,
    }
    path = [
      ...path.slice(0, selected.index + 1),
      swapStart,
      swapEnd,
      ...path.slice(selected.index + 1),
    ].filter(
      (point, index, all) =>
        index === 0 ||
        point.layer !== all[index - 1]!.layer ||
        !samePoint(point, all[index - 1]!),
    )
    swapStartIndex = path.findIndex((point) => point === swapStart)
    swapEndIndex = path.findIndex((point) => point === swapEnd)
    swapLayers = selected.layers
  }
  const getSpatialNeighbor = (
    index: number,
    direction: -1 | 1,
  ): CoupledPathPoint | null => {
    for (
      let cursor = index + direction;
      cursor >= 0 && cursor < path.length;
      cursor += direction
    ) {
      const candidate = path[cursor]!
      if (!samePoint(candidate, path[index]!)) return candidate
    }
    return null
  }
  const getOffset = (index: number): Point => {
    const point = path[index]!
    const previous = getSpatialNeighbor(index, -1)
    const next = getSpatialNeighbor(index, 1)
    const createNormal = (from: Point, to: Point): Point => {
      const dx = to.x - from.x
      const dy = to.y - from.y
      const length = Math.hypot(dx, dy)
      if (length <= 1e-10)
        throw new Error(
          "PostProcessingSolver: cannot offset a zero-length spine",
        )
      return { x: -dy / length, y: dx / length }
    }
    const side =
      swapEndIndex !== null && index >= swapEndIndex
        ? requestedEndSide
        : input.side
    const halfSpacing = (side * input.centerlineSpacing) / 2
    if (!previous || !next) {
      const normal = createNormal(previous ?? point, next ?? point)
      return { x: normal.x * halfSpacing, y: normal.y * halfSpacing }
    }
    const scaleNormal = (normal: Point): Point => ({
      x: normal.x * halfSpacing,
      y: normal.y * halfSpacing,
    })
    if (input.terminalFanout && path[index + 1]?.layer !== point.layer)
      return scaleNormal(createNormal(previous, point))
    const incomingNormal = createNormal(previous, point)
    const outgoingNormal = createNormal(point, next)
    const bisector = {
      x: incomingNormal.x + outgoingNormal.x,
      y: incomingNormal.y + outgoingNormal.y,
    }
    const bisectorLength = Math.hypot(bisector.x, bisector.y)
    if (bisectorLength <= 1e-10)
      throw new Error(
        "PostProcessingSolver: cannot offset a reversing spine corner",
      )
    const unitBisector = {
      x: bisector.x / bisectorLength,
      y: bisector.y / bisectorLength,
    }
    const projection =
      unitBisector.x * incomingNormal.x + unitBisector.y * incomingNormal.y
    const miterLength = halfSpacing / projection
    return { x: unitBisector.x * miterLength, y: unitBisector.y * miterLength }
  }
  const firstStart = input.first.points[0]!
  const firstEnd = input.first.points.at(-1)!
  const secondLogicalStart = input.reverseSecond
    ? input.second.points.at(-1)!
    : input.second.points[0]!
  const secondLogicalEnd = input.reverseSecond
    ? input.second.points[0]!
    : input.second.points.at(-1)!
  const routes: [
    SimplifiedPcbTraceRoutePoint[],
    SimplifiedPcbTraceRoutePoint[],
  ] = [
    [
      {
        route_type: "wire",
        x: firstStart.x,
        y: firstStart.y,
        width: firstStart.width,
        layer: firstStart.layer,
      },
    ],
    [
      {
        route_type: "wire",
        x: secondLogicalStart.x,
        y: secondLogicalStart.y,
        width: secondLogicalStart.width,
        layer: secondLogicalStart.layer,
      },
    ],
  ]
  const viaTemplates = [input.first.transitions[0], input.second.transitions[0]]
  const throughViaLayers = Array.from(
    { length: input.layerCount },
    (_, index) =>
      index === 0
        ? "top"
        : index === input.layerCount - 1
          ? "bottom"
          : `inner${index}`,
  )
  const viaDiameters = [
    viaTemplates[0]?.via_diameter ?? input.first.viaDiameter,
    viaTemplates[1]?.via_diameter ?? input.second.viaDiameter,
  ] as const
  let viaPairCount = 0

  // For terminal-fanout searches, the first/last search edges were validated
  // as direct pad-to-lane fanout segments.  Emit the interior offset stations
  // and let the physical terminal points form those two boundary edges.
  const routeStartIndex = input.terminalFanout ? 1 : 0
  const routeEndIndex = input.terminalFanout ? path.length - 1 : path.length
  for (let index = routeStartIndex; index < routeEndIndex; index++) {
    const station = path[index]!
    const offset = getOffset(index)
    for (const lane of [0, 1] as const) {
      const polarity = lane === 0 ? 1 : -1
      const point = {
        x: station.x + offset.x * polarity,
        y: station.y + offset.y * polarity,
      }
      const route = routes[lane]
      const previous = path[index - 1]
      if (previous && previous.layer !== station.layer) {
        if (!samePoint(previous, station))
          throw new Error(
            "PostProcessingSolver: a coupled layer transition moved in the plane",
          )
        let lastWire = [...route]
          .reverse()
          .find(
            (entry): entry is SimplifiedPcbTraceWireRoutePoint =>
              entry.route_type === "wire",
          )
        if (!lastWire)
          throw new Error(
            "PostProcessingSolver: generated via has no preceding wire",
          )
        const previousSpatial = getSpatialNeighbor(index, -1)
        const nextSpatial = getSpatialNeighbor(index, 1)
        const tangentStart = previousSpatial ?? station
        const tangentEnd = nextSpatial ?? station
        const tangentLength = Math.hypot(
          tangentEnd.x - tangentStart.x,
          tangentEnd.y - tangentStart.y,
        )
        if (tangentLength <= 1e-10)
          throw new Error(
            "PostProcessingSolver: cannot stagger a via on a zero-length path",
          )
        const tangent = {
          x: (tangentEnd.x - tangentStart.x) / tangentLength,
          y: (tangentEnd.y - tangentStart.y) / tangentLength,
        }
        const effectiveSide =
          swapEndIndex !== null && index >= swapEndIndex
            ? requestedEndSide
            : input.side
        const normal = {
          x: -tangent.y * effectiveSide,
          y: tangent.x * effectiveSide,
        }
        const lanePolarity = lane === 0 ? 1 : -1
        const requiredViaSpacing = Math.max(
          input.centerlineSpacing,
          viaDiameters[0] / 2 + viaDiameters[1] / 2 + input.edgeGap,
        )
        const viaPoint = {
          x: station.x + normal.x * lanePolarity * (requiredViaSpacing / 2),
          y: station.y + normal.y * lanePolarity * (requiredViaSpacing / 2),
        }
        // Widen transversely from the nominal coupled lane to the via center.
        // Do not invent a fixed longitudinal fan length: on a short searched
        // segment that used to extend behind the preceding corner and create a
        // large, unvalidated U-turn.  The symmetric outward stubs preserve the
        // searched transition coordinate and cannot cross each other.
        if (!samePoint(lastWire, viaPoint))
          route.push({
            route_type: "wire",
            ...viaPoint,
            width: lane === 0 ? input.first.width : input.second.width,
            layer: previous.layer,
          })
        const template = viaTemplates[lane]
        route.push({
          route_type: "via",
          ...viaPoint,
          from_layer: previous.layer,
          to_layer: station.layer,
          via_span_layers: throughViaLayers,
          via_diameter:
            template?.via_diameter ??
            (lane === 0 ? input.first.viaDiameter : input.second.viaDiameter),
          ...(template?.via_hole_diameter !== undefined
            ? { via_hole_diameter: template.via_hole_diameter }
            : {}),
        })
        route.push({
          route_type: "wire",
          ...viaPoint,
          width: lane === 0 ? input.first.width : input.second.width,
          layer: station.layer,
        })
      } else {
        const last = route.at(-1)
        if (
          last?.route_type !== "wire" ||
          !samePoint(last, point) ||
          last.layer !== station.layer
        )
          route.push({
            route_type: "wire",
            ...point,
            width: lane === 0 ? input.first.width : input.second.width,
            layer: station.layer,
          })
      }
    }
    if (path[index - 1]?.layer !== station.layer && index > 0) viaPairCount++
    if (
      swapStartIndex !== null &&
      swapEndIndex !== null &&
      swapLayers &&
      index === swapStartIndex
    ) {
      const swapEnd = path[swapEndIndex]!
      const swapLength = Math.hypot(
        swapEnd.x - station.x,
        swapEnd.y - station.y,
      )
      const swapDirection = {
        x: (swapEnd.x - station.x) / swapLength,
        y: (swapEnd.y - station.y) / swapLength,
      }
      // Keep the crossover's entry and exit leads parallel to its spine. Using
      // the general corner-miter offset here can rotate either endpoint when
      // the selected swap segment is adjacent to a bend, making the two base-
      // layer lead-ins intersect before the lanes have reached their separate
      // auxiliary layers.
      const swapUnitNormal = {
        x: -swapDirection.y * input.side,
        y: swapDirection.x * input.side,
      }
      const swapNormal = {
        x: (swapUnitNormal.x * input.centerlineSpacing) / 2,
        y: (swapUnitNormal.y * input.centerlineSpacing) / 2,
      }
      for (const lane of [0, 1] as const) {
        const route = routes[lane]
        const lastWire = route.at(-1)
        if (!lastWire || lastWire.route_type !== "wire")
          throw new Error(
            "PostProcessingSolver: lane crossover has no incoming wire",
          )
        const polarity = lane === 0 ? 1 : -1
        const target = {
          x: swapEnd.x - swapNormal.x * polarity,
          y: swapEnd.y - swapNormal.y * polarity,
        }
        if (swapLayers[lane] === station.layer) {
          if (!samePoint(lastWire, target))
            route.push({
              route_type: "wire",
              ...target,
              width: lane === 0 ? input.first.width : input.second.width,
              layer: station.layer,
            })
          continue
        }
        const requiredViaSpacing = Math.max(
          input.centerlineSpacing,
          viaDiameters[0] / 2 + viaDiameters[1] / 2 + input.edgeGap,
        )
        const transverseExpansion =
          (requiredViaSpacing - input.centerlineSpacing) / 2
        const startVia = {
          x: lastWire.x + swapUnitNormal.x * polarity * transverseExpansion,
          y: lastWire.y + swapUnitNormal.y * polarity * transverseExpansion,
        }
        const endVia = {
          x: target.x - swapUnitNormal.x * polarity * transverseExpansion,
          y: target.y - swapUnitNormal.y * polarity * transverseExpansion,
        }
        const template = viaTemplates[lane]
        const viaShape = {
          via_diameter:
            template?.via_diameter ??
            (lane === 0 ? input.first.viaDiameter : input.second.viaDiameter),
          ...(template?.via_hole_diameter !== undefined
            ? { via_hole_diameter: template.via_hole_diameter }
            : {}),
        }
        if (!samePoint(lastWire, startVia))
          route.push({
            route_type: "wire",
            ...startVia,
            width: lane === 0 ? input.first.width : input.second.width,
            layer: station.layer,
          })
        route.push({
          route_type: "via",
          ...startVia,
          from_layer: station.layer,
          to_layer: swapLayers[lane],
          via_span_layers: throughViaLayers,
          ...viaShape,
        })
        route.push({
          route_type: "wire",
          ...startVia,
          width: lane === 0 ? input.first.width : input.second.width,
          layer: swapLayers[lane],
        })
        route.push({
          route_type: "wire",
          ...endVia,
          width: lane === 0 ? input.first.width : input.second.width,
          layer: swapLayers[lane],
        })
        route.push({
          route_type: "via",
          ...endVia,
          from_layer: swapLayers[lane],
          to_layer: station.layer,
          via_span_layers: throughViaLayers,
          ...viaShape,
        })
        route.push({
          route_type: "wire",
          ...endVia,
          width: lane === 0 ? input.first.width : input.second.width,
          layer: station.layer,
        })
        if (!samePoint(endVia, target))
          route.push({
            route_type: "wire",
            ...target,
            width: lane === 0 ? input.first.width : input.second.width,
            layer: station.layer,
          })
      }
      viaPairCount += 2
      index = swapEndIndex
    }
  }
  const appendTerminal = (
    route: SimplifiedPcbTraceRoutePoint[],
    endpoint: typeof firstEnd,
  ): void => {
    const last = route.at(-1)
    if (!last || last.route_type !== "wire")
      throw new Error(
        "PostProcessingSolver: terminal fanout has no preceding wire",
      )
    // A terminal-fanout search validates the direct segment from the offset
    // lane station to the terminal.  Preserve that exact geometry here.  The
    // generic corner miter/Manhattan fallback below is for legacy candidates;
    // applying it to a validated fanout can make the two emitted lanes cross
    // even though the search geometry was clear.
    if (input.terminalFanout) {
      route.push({
        route_type: "wire",
        x: endpoint.x,
        y: endpoint.y,
        width: endpoint.width,
        layer: endpoint.layer,
      })
      return
    }
    const preceding = route.at(-2)
    let terminalMitered = false
    if (
      preceding?.route_type === "wire" &&
      preceding.layer === last.layer &&
      last.layer === endpoint.layer
    ) {
      const incoming = { x: last.x - preceding.x, y: last.y - preceding.y }
      const outgoing = { x: endpoint.x - last.x, y: endpoint.y - last.y }
      const incomingLength = Math.hypot(incoming.x, incoming.y)
      const outgoingLength = Math.hypot(outgoing.x, outgoing.y)
      const isOrthogonalCorner =
        incomingLength > 1e-8 &&
        outgoingLength > 1e-8 &&
        Math.abs(incoming.x * outgoing.x + incoming.y * outgoing.y) <= 1e-8
      if (isOrthogonalCorner) {
        // Move the corner back by its orthogonal leg for a 45-degree pad entry.
        const miter = {
          x: last.x - (incoming.x / incomingLength) * outgoingLength,
          y: last.y - (incoming.y / incomingLength) * outgoingLength,
        }
        const remainingIncomingLength =
          (miter.x - preceding.x) * (incoming.x / incomingLength) +
          (miter.y - preceding.y) * (incoming.y / incomingLength)
        if (remainingIncomingLength > 1e-8) {
          last.x = miter.x
          last.y = miter.y
          terminalMitered = true
        }
      }
    }
    route.push({
      route_type: "wire",
      x: endpoint.x,
      y: endpoint.y,
      width: endpoint.width,
      layer: endpoint.layer,
    })
  }
  appendTerminal(routes[0], firstEnd)
  appendTerminal(routes[1], secondLogicalEnd)

  if (input.reverseSecond) {
    routes[1] = routes[1]
      .reverse()
      .map((entry) =>
        entry.route_type === "via"
          ? { ...entry, from_layer: entry.to_layer, to_layer: entry.from_layer }
          : entry,
      )
  }
  if (
    input.lengthTolerance !== undefined &&
    input.lengthCompensationVariant !== undefined
  ) {
    const provisional = routes.map((route, lane) =>
      parseSimplifiedPcbTrace(
        {
          ...(lane === 0 ? input.first.source : input.second.source),
          route,
        },
        input.layerCount,
      ),
    ) as [ParsedTrace, ParsedTrace]
    const lengths = provisional.map(getSimplifiedTraceLength) as [
      number,
      number,
    ]
    const residual = Math.abs(lengths[0] - lengths[1])
    if (residual > input.lengthTolerance + 1e-8) {
      // Do not target the exact acceptance boundary. Import serialization and
      // downstream length calculation can differ by a few floating-point ULPs,
      // which would make an electrically valid route re-enter the matcher.
      const guardedTolerance = Math.max(
        0,
        input.lengthTolerance - Math.min(0.01, input.lengthTolerance / 10),
      )
      const requiredAddedLength = residual - guardedTolerance
      const shorterLane: 0 | 1 = lengths[0] < lengths[1] ? 0 : 1
      const route = routes[shorterLane]
      if (input.lengthCompensationVariant >= 35) {
        const detourVariant = input.lengthCompensationVariant - 35
        const segmentSelection = Math.floor(detourVariant / 2)
        const directionSign = detourVariant % 2 === 0 ? 1 : -1
        const requiredBaseLength =
          requiredAddedLength / (Math.SQRT2 - 1)
        const detourLength = requiredBaseLength + requiredAddedLength
        if (
          input.maxUncoupledLength !== undefined &&
          detourLength > input.maxUncoupledLength + 1e-8
        )
          throw new Error(
            "PostProcessingSolver: segment length compensation exceeds maxUncoupledLength",
          )
        const planarSegments = route
          .slice(0, -1)
          .map((start, index) => {
            const end = route[index + 1]
            const length =
              start.route_type === "wire" &&
              end?.route_type === "wire" &&
              start.layer === end.layer
                ? Math.hypot(end.x - start.x, end.y - start.y)
                : 0
            return { start, end, index, length }
          })
          .filter(
            (segment): segment is {
              start: SimplifiedPcbTraceWireRoutePoint
              end: SimplifiedPcbTraceWireRoutePoint
              index: number
              length: number
            } =>
              segment.start.route_type === "wire" &&
              segment.end?.route_type === "wire" &&
              segment.start.layer === segment.end.layer &&
              segment.length >= requiredBaseLength - 1e-8,
          )
        const selected = planarSegments[segmentSelection]
        if (!selected)
          throw new Error(
            "PostProcessingSolver: segment length compensation has no eligible planar segment",
          )
        const tangent = {
          x: (selected.end.x - selected.start.x) / selected.length,
          y: (selected.end.y - selected.start.y) / selected.length,
        }
        const normal = {
          x: -tangent.y * directionSign,
          y: tangent.x * directionSign,
        }
        const midpoint = {
          x: (selected.start.x + selected.end.x) / 2,
          y: (selected.start.y + selected.end.y) / 2,
        }
        const halfBase = requiredBaseLength / 2
        const halfDepth = requiredBaseLength / 2
        const width = Math.max(selected.start.width, selected.end.width)
        route.splice(
          selected.index + 1,
          0,
          {
            route_type: "wire",
            x: midpoint.x - tangent.x * halfBase,
            y: midpoint.y - tangent.y * halfBase,
            width,
            layer: selected.start.layer,
          },
          {
            route_type: "wire",
            x: midpoint.x + normal.x * halfDepth,
            y: midpoint.y + normal.y * halfDepth,
            width,
            layer: selected.start.layer,
          },
          {
            route_type: "wire",
            x: midpoint.x + tangent.x * halfBase,
            y: midpoint.y + tangent.y * halfBase,
            width,
            layer: selected.start.layer,
          },
        )
      } else if (input.lengthCompensationVariant >= 11) {
        const viaIndexes = route
          .map((entry, index) => ({ entry, index }))
          .filter(({ entry }) => entry.route_type === "via")
          .map(({ index }) => index)
        const variantOffset = input.lengthCompensationVariant - 11
        const moveSelections =
          variantOffset < 8
            ? [
                {
                  viaSelection: Math.floor(variantOffset / 4),
                  directionSelection: variantOffset % 4,
                },
              ]
            : [
                {
                  viaSelection: 0,
                  directionSelection: Math.floor((variantOffset - 8) / 4),
                },
                {
                  viaSelection: 1,
                  directionSelection: (variantOffset - 8) % 4,
                },
              ]
        const moves = moveSelections.map(
          ({ viaSelection, directionSelection }) => {
            const viaIndex = viaIndexes[viaSelection]
            const before =
              viaIndex === undefined ? undefined : route[viaIndex - 2]
            const entry = viaIndex === undefined ? undefined : route[viaIndex]
            const after =
              viaIndex === undefined ? undefined : route[viaIndex + 2]
            if (
              viaIndex === undefined ||
              !before ||
              !entry ||
              !after ||
              before.route_type !== "wire" ||
              entry.route_type !== "via" ||
              after.route_type !== "wire"
            )
              throw new Error(
                "PostProcessingSolver: via-stagger length compensation has no complete via transition",
              )
            const tangent = { x: after.x - before.x, y: after.y - before.y }
            const tangentLength = Math.hypot(tangent.x, tangent.y)
            if (tangentLength <= 1e-8)
              throw new Error(
                "PostProcessingSolver: via-stagger length compensation has no local tangent",
              )
            const unitTangent = {
              x: tangent.x / tangentLength,
              y: tangent.y / tangentLength,
            }
            const directions = [
              unitTangent,
              { x: -unitTangent.x, y: -unitTangent.y },
              { x: -unitTangent.y, y: unitTangent.x },
              { x: unitTangent.y, y: -unitTangent.x },
            ]
            return {
              direction: directions[directionSelection]!,
              basePoints: [viaIndex - 1, viaIndex, viaIndex + 1].map(
                (index) => {
                  const point = route[index]
                  if (
                    !point ||
                    (point.route_type !== "wire" && point.route_type !== "via")
                  )
                    throw new Error(
                      "PostProcessingSolver: via-stagger length compensation lost its via station",
                    )
                  return { index, x: point.x, y: point.y }
                },
              ),
            }
          },
        )
        const applyViaShift = (distance: number) => {
          for (const move of moves)
            for (const base of move.basePoints) {
              const point = route[base.index]
              if (
                !point ||
                (point.route_type !== "wire" && point.route_type !== "via")
              )
                return false
              point.x = base.x + move.direction.x * distance
              point.y = base.y + move.direction.y * distance
            }
          return true
        }
        const getSignedDifference = (): number => {
          const shifted = routes.map((candidateRoute, lane) =>
            parseSimplifiedPcbTrace(
              {
                ...(lane === 0 ? input.first.source : input.second.source),
                route: candidateRoute,
              },
              input.layerCount,
            ),
          ) as [ParsedTrace, ParsedTrace]
          const shiftedLengths = shifted.map(getSimplifiedTraceLength) as [
            number,
            number,
          ]
          return (
            shiftedLengths[shorterLane] -
            shiftedLengths[shorterLane === 0 ? 1 : 0]
          )
        }
        let lower = 0
        let upper = Math.min(1.5, (input.maxUncoupledLength ?? 3) / 2)
        applyViaShift(upper)
        if (getSignedDifference() < -guardedTolerance) applyViaShift(0)
        else {
          for (let iteration = 0; iteration < 32; iteration++) {
            const middle = (lower + upper) / 2
            applyViaShift(middle)
            if (getSignedDifference() >= -guardedTolerance) upper = middle
            else lower = middle
          }
          applyViaShift((lower + upper) / 2)
        }
      } else if (input.lengthCompensationVariant >= 8) {
        const shiftedEnds =
          input.lengthCompensationVariant === 8
            ? [false]
            : input.lengthCompensationVariant === 9
              ? [true]
              : [false, true]
        const getLogicalEndpointIndex = (lane: 0 | 1, useEnd: boolean) => {
          const reversed = lane === 1 && input.reverseSecond
          return useEnd !== reversed ? routes[lane].length - 1 : 0
        }
        const stationRecords = shiftedEnds.flatMap((useEnd) => {
          const endpointIndexes = ([0, 1] as const).map((lane) =>
            getLogicalEndpointIndex(lane, useEnd),
          )
          const stationIndexes = endpointIndexes.map((endpointIndex) =>
            endpointIndex === 0 ? 1 : routes[0].length - 2,
          )
          // The two routes may not contain the same number of stations.
          stationIndexes[1] =
            endpointIndexes[1] === 0 ? 1 : routes[1].length - 2
          const endpoints = ([0, 1] as const).map(
            (lane) => routes[lane][endpointIndexes[lane]],
          )
          const stations = ([0, 1] as const).map(
            (lane) => routes[lane][stationIndexes[lane]],
          )
          if (
            endpoints.some((point) => point?.route_type !== "wire") ||
            stations.some((point) => point?.route_type !== "wire")
          )
            throw new Error(
              "PostProcessingSolver: pair-station length compensation has no terminal wire station",
            )
          const wireEndpoints = endpoints as SimplifiedPcbTraceWireRoutePoint[]
          const wireStations = stations as SimplifiedPcbTraceWireRoutePoint[]
          const shorterEndpoint = wireEndpoints[shorterLane]!
          const longerEndpoint = wireEndpoints[shorterLane === 0 ? 1 : 0]!
          const axis = {
            x: longerEndpoint.x - shorterEndpoint.x,
            y: longerEndpoint.y - shorterEndpoint.y,
          }
          const axisLength = Math.hypot(axis.x, axis.y)
          if (axisLength <= 1e-8)
            throw new Error(
              "PostProcessingSolver: pair-station length compensation has coincident terminals",
            )
          return ([0, 1] as const).map((lane) => ({
            lane,
            useEnd,
            endpoint: wireEndpoints[lane]!,
            station: wireStations[lane]!,
            stationIndex: stationIndexes[lane]!,
            baseX: wireStations[lane]!.x,
            baseY: wireStations[lane]!.y,
            direction: {
              x: axis.x / axisLength,
              y: axis.y / axisLength,
            },
          }))
        })
        const applyShift = (distance: number): boolean => {
          for (const record of stationRecords) {
            const station = routes[record.lane][record.stationIndex]
            if (!station || station.route_type !== "wire") return false
            station.x = record.baseX + record.direction.x * distance
            station.y = record.baseY + record.direction.y * distance
            if (
              input.maxUncoupledLength !== undefined &&
              Math.hypot(
                station.x - record.endpoint.x,
                station.y - record.endpoint.y,
              ) >
                input.maxUncoupledLength + 1e-8
            )
              return false
          }
          return true
        }
        const getSignedDifference = (): number => {
          const shifted = routes.map((candidateRoute, lane) =>
            parseSimplifiedPcbTrace(
              {
                ...(lane === 0 ? input.first.source : input.second.source),
                route: candidateRoute,
              },
              input.layerCount,
            ),
          ) as [ParsedTrace, ParsedTrace]
          const shiftedLengths = shifted.map(getSimplifiedTraceLength) as [
            number,
            number,
          ]
          return (
            shiftedLengths[shorterLane] -
            shiftedLengths[shorterLane === 0 ? 1 : 0]
          )
        }
        let lower = 0
        let upper = 2.5
        if (
          !applyShift(upper) ||
          getSignedDifference() < -guardedTolerance
        ) {
          applyShift(0)
        } else {
          for (let iteration = 0; iteration < 32; iteration++) {
            const middle = (lower + upper) / 2
            if (
              !applyShift(middle) ||
              getSignedDifference() >= -guardedTolerance
            )
              upper = middle
            else lower = middle
          }
          applyShift((lower + upper) / 2)
        }
      } else {
        const compensationPlans =
          input.lengthCompensationVariant < 4
            ? [
                {
                  useEnd: input.lengthCompensationVariant >= 2,
                  directionSign:
                    input.lengthCompensationVariant % 2 === 0 ? 1 : -1,
                  targetAddedLength: requiredAddedLength,
                },
              ]
            : [
                {
                  useEnd: true,
                  directionSign: input.lengthCompensationVariant >= 6 ? -1 : 1,
                  targetAddedLength: requiredAddedLength / 2,
                },
                {
                  useEnd: false,
                  directionSign:
                    input.lengthCompensationVariant % 2 === 0 ? 1 : -1,
                  targetAddedLength: requiredAddedLength / 2,
                },
              ]
        // End-first ordering keeps the start segment index stable after the end
        // dogleg is inserted.
        for (const plan of compensationPlans) {
          let targetAddedLength = plan.targetAddedLength
          if (!plan.useEnd) {
            const terminal = route[0]
            const firstStation = route[1]
            const secondStation = route[2]
            if (
              terminal?.route_type === "wire" &&
              firstStation?.route_type === "wire" &&
              secondStation?.route_type === "wire" &&
              terminal.layer === firstStation.layer &&
              firstStation.layer === secondStation.layer
            ) {
              const firstLength = Math.hypot(
                firstStation.x - terminal.x,
                firstStation.y - terminal.y,
              )
              if (firstLength < 0.25) {
                const secondLength = Math.hypot(
                  secondStation.x - firstStation.x,
                  secondStation.y - firstStation.y,
                )
                const mergedLength = Math.hypot(
                  secondStation.x - terminal.x,
                  secondStation.y - terminal.y,
                )
                // Preserve the requested total route length after removing the
                // tiny station and its otherwise unavoidable copper shortcut.
                targetAddedLength += firstLength + secondLength - mergedLength
                route.splice(1, 1)
              }
            }
          }
          const segmentIndex = plan.useEnd ? route.length - 2 : 0
          const segmentStart = route[segmentIndex]
          const segmentEnd = route[segmentIndex + 1]
          if (
            !segmentStart ||
            !segmentEnd ||
            segmentStart.route_type !== "wire" ||
            segmentEnd.route_type !== "wire" ||
            segmentStart.layer !== segmentEnd.layer
          )
            throw new Error(
              "PostProcessingSolver: terminal length compensation has no planar wire segment",
            )
          const dx = segmentEnd.x - segmentStart.x
          const dy = segmentEnd.y - segmentStart.y
          const segmentLength = Math.hypot(dx, dy)
          if (segmentLength <= 1e-8)
            throw new Error(
              "PostProcessingSolver: terminal length compensation has a zero-length segment",
            )
          const compensatedLength = segmentLength + targetAddedLength
          if (
            input.maxUncoupledLength !== undefined &&
            compensatedLength > input.maxUncoupledLength + 1e-8
          )
            throw new Error(
              "PostProcessingSolver: terminal length compensation exceeds maxUncoupledLength",
            )
          const depth =
            Math.sqrt(
              Math.max(
                0,
                compensatedLength * compensatedLength -
                  segmentLength * segmentLength,
              ),
            ) / 2
          const normal = {
            x: (-dy / segmentLength) * plan.directionSign,
            y: (dx / segmentLength) * plan.directionSign,
          }
          route.splice(segmentIndex + 1, 0, {
            route_type: "wire",
            x: (segmentStart.x + segmentEnd.x) / 2 + normal.x * depth,
            y: (segmentStart.y + segmentEnd.y) / 2 + normal.y * depth,
            width: Math.max(segmentStart.width, segmentEnd.width),
            layer: segmentStart.layer,
          })
        }
      }
    }
  }
  const applyEndpointMetadata = (
    route: SimplifiedPcbTraceRoutePoint[],
    parsed: ParsedTrace,
  ): void => {
    const wires = route.filter(
      (entry): entry is SimplifiedPcbTraceWireRoutePoint =>
        entry.route_type === "wire",
    )
    for (const wire of wires) {
      delete wire.start_pcb_port_id
      delete wire.end_pcb_port_id
    }
    if (parsed.startPortId) wires[0]!.start_pcb_port_id = parsed.startPortId
    if (parsed.endPortId) wires.at(-1)!.end_pcb_port_id = parsed.endPortId
  }
  applyEndpointMetadata(routes[0], input.first)
  applyEndpointMetadata(routes[1], input.second)
  const first: SimplifiedPcbTrace = { ...input.first.source, route: routes[0] }
  const second: SimplifiedPcbTrace = {
    ...input.second.source,
    route: routes[1],
  }
  const firstParsed = parseSimplifiedPcbTrace(first, input.layerCount)
  const secondParsed = parseSimplifiedPcbTrace(second, input.layerCount)
  return {
    first,
    second,
    firstParsed,
    secondParsed,
    edgeGap: input.edgeGap,
    centerlineDistance: input.centerlineSpacing,
    bendCount: Math.max(0, path.length - viaPairCount - 2),
    viaPairCount,
  }
}
