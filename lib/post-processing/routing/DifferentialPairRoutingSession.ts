import type { DifferentialPair, SimplifiedPcbTrace } from "../../types"
import { DifferentialPairRoutingError } from "../errors/DifferentialPairRoutingError"
import { createSearchGeometryValidator } from "../geometry/createSearchGeometryValidator"
import {
  type CandidateGeometryContext,
  validateCandidateGeometry,
} from "../geometry/validateCandidateGeometry"
import { getSimplifiedTraceLength } from "../length-matching/getSimplifiedTraceLength"
import type {
  PairCandidate,
  PairSolveResult,
  ParsedTrace,
} from "../model/internal-types"
import { parseSimplifiedPcbTrace } from "../model/parseSimplifiedPcbTrace"
import type { PostProcessingGridConfig } from "../types"
import { IncrementalCoupledPathSearch } from "./IncrementalCoupledPathSearch"
import type { CoupledPathSearchDiagnostics } from "./IncrementalCoupledPathSearch"
import { createCoupledPairCandidate } from "./createCoupledPairCandidate"
import { getConnectionNetAliases } from "./getConnectionNetAliases"
import { getCenterlineDistanceSamples } from "./getCenterlineDistanceSamples"
import { resolvePostProcessingGridConfig } from "./resolvePostProcessingGridConfig"
import { resolveTerminalFanoutStation } from "./resolveTerminalFanoutStation"
import type { CoupledPathPoint, CoupledPathSearchInput } from "./types"

const EDGE_GAP_SAMPLES = [0.75, 0.5, 1, 0.25, 1.25]
const CENTERLINE_DISTANCE_PENALTY_PER_MM = 100
const MAX_CROSSOVER_CANDIDATES = 512
const SEGMENT_LENGTH_COMPENSATION_VARIANTS = 64
const LENGTH_COMPENSATION_VARIANTS: Array<number | undefined> = [
  undefined,
  ...Array.from(
    { length: 35 + SEGMENT_LENGTH_COMPENSATION_VARIANTS },
    (_, index) => index,
  ),
]

type PreparedPair = {
  first: ParsedTrace
  second: ParsedTrace
  reverseSecond: boolean
  terminalFanout: boolean
  context: CandidateGeometryContext
  attempts: Array<{
    edgeGap: number
    side: 1 | -1
    endSide: 1 | -1
    guidedPath?: CoupledPathPoint[]
    guidedTerminalFanout?: boolean
    input: CoupledPathSearchInput
  }>
}

export type DifferentialPairAttemptDiagnostics = {
  edgeGap: number
  side: 1 | -1
  endSide: 1 | -1
  start: CoupledPathPoint
  end: CoupledPathPoint
  outcome: "path-not-found" | "candidate-invalid" | "accepted"
  search: CoupledPathSearchDiagnostics
  geometryDiagnostics: string[]
  path?: CoupledPathPoint[]
  candidateRoutes?: [SimplifiedPcbTrace["route"], SimplifiedPcbTrace["route"]]
}

export type DifferentialPairPreparationDiagnostics = {
  centerlineSpacing: number
  side: 1 | -1
  resolvedStart: boolean
  resolvedEnd: boolean
  coupledTravelMm: number | null
  searchStart?: CoupledPathPoint
  searchEnd?: CoupledPathPoint
  outcome: "terminal-fanout-failed" | "insufficient-coupled-travel" | "ready"
}

export type DifferentialPairRoutingInput = {
  pair: DifferentialPair
  traces: SimplifiedPcbTrace[]
  obstacles: CandidateGeometryContext["obstacles"]
  bounds: CandidateGeometryContext["bounds"]
  layerCount: number
  routingGrid?: PostProcessingGridConfig
  replaceableTraceConnectionNames?: ReadonlySet<string>
  replaceableTrackConnectionNames?: ReadonlySet<string>
  bundleGuideAxis?: "x" | "y"
  bundleGuideSide?: -1 | 0 | 1
}

/** Incrementally explores and scores coupled route candidates for one differential pair. */
export class DifferentialPairRoutingSession {
  private readonly pairName: string
  private readonly prepared: PreparedPair
  private readonly candidates: PairCandidate[] = []
  private result: PairSolveResult | null = null
  private search: IncrementalCoupledPathSearch | null = null
  private nextAttempt = 0
  private exploredNodeCount = 0
  private readonly attemptedGuidedPaths = new Set<number>()
  private readonly attemptDiagnostics: DifferentialPairAttemptDiagnostics[] = []
  private readonly guidedPathDiagnostics: Array<{
    attemptIndex: number
    geometryDiagnostics: string[]
    candidateRoutes?: [SimplifiedPcbTrace["route"], SimplifiedPcbTrace["route"]]
  }> = []
  private readonly preparationDiagnostics: DifferentialPairPreparationDiagnostics[] =
    []

  constructor(private readonly input: DifferentialPairRoutingInput) {
    this.pairName = input.pair.connectionNames.join("/")
    this.prepared = this.prepare()
  }

  isComplete(): boolean {
    return this.result !== null
  }

  getResult(): PairSolveResult {
    if (!this.result)
      throw new Error(
        `PostProcessingSolver: differential pair ${this.pairName} is not complete`,
      )
    return this.result
  }

  getPreviewPath(): CoupledPathPoint[] | null {
    return this.search?.getPreviewPath() ?? null
  }

  getProgress(): number {
    if (this.result) return 1
    const attemptCount = this.prepared.attempts.length
    const attemptProgress = this.search?.getProgress() ?? 0
    return Math.min(0.99, (this.nextAttempt + attemptProgress) / attemptCount)
  }

  getStats(): Record<string, number | string> {
    return {
      phase: this.search ? "searching" : "candidate-selection",
      pair: this.pairName,
      attemptIndex: this.nextAttempt,
      attemptCount: this.prepared.attempts.length,
      exploredNodeCount:
        this.exploredNodeCount + (this.search?.getExploredCount() ?? 0),
      gridNodeCount: this.search?.getGridNodeCount() ?? 0,
      acceptedCandidateCount: this.candidates.length,
      completedAttemptCount: this.attemptDiagnostics.length,
    }
  }

  getAttemptDiagnostics(): DifferentialPairAttemptDiagnostics[] {
    return structuredClone(this.attemptDiagnostics)
  }

  getPreparationDiagnostics(): DifferentialPairPreparationDiagnostics[] {
    return structuredClone(this.preparationDiagnostics)
  }

  getGuidedPathDiagnostics() {
    return structuredClone(this.guidedPathDiagnostics)
  }

  private createBestCandidate(
    path: CoupledPathPoint[],
    attempt: PreparedPair["attempts"][number],
    terminalFanout = this.prepared.terminalFanout,
  ): {
    candidate?: PairCandidate
    lastCandidate?: PairCandidate
    geometryDiagnostics: string[]
  } {
    const prepared = this.prepared
    let candidate: PairCandidate | undefined
    let candidateResidual = Number.POSITIVE_INFINITY
    let lastCandidate: PairCandidate | undefined
    const geometryDiagnostics: string[] = []
    const crossoverCandidateCount =
      attempt.side === attempt.endSide ? 1 : MAX_CROSSOVER_CANDIDATES
    candidateSearch: for (const lengthCompensationVariant of LENGTH_COMPENSATION_VARIANTS) {
      for (
        let swapSegmentRank = 0;
        swapSegmentRank < crossoverCandidateCount;
        swapSegmentRank++
      ) {
        try {
          const proposed = createCoupledPairCandidate({
            first: prepared.first,
            second: prepared.second,
            reverseSecond: prepared.reverseSecond,
            path,
            centerlineSpacing:
              attempt.edgeGap +
              prepared.first.width / 2 +
              prepared.second.width / 2,
            edgeGap: attempt.edgeGap,
            side: attempt.side,
            endSide: attempt.endSide,
            swapSegmentRank,
            layerCount: this.input.layerCount,
            terminalFanout,
            lengthTolerance: this.input.pair.lengthTolerance,
            maxUncoupledLength: this.input.pair.maxUncoupledLength,
            lengthCompensationVariant,
          })
          lastCandidate = proposed
          const proposedDiagnostics: string[] = []
          if (
            validateCandidateGeometry(
              proposed.firstParsed,
              proposed.secondParsed,
              { ...prepared.context, diagnostics: proposedDiagnostics },
            )
          ) {
            const residual = Math.abs(
              getSimplifiedTraceLength(proposed.firstParsed) -
                getSimplifiedTraceLength(proposed.secondParsed),
            )
            if (
              residual <= this.input.pair.lengthTolerance + 1e-8 &&
              residual < candidateResidual
            ) {
              candidate = proposed
              candidateResidual = residual
              break candidateSearch
            }
            continue
          }
          geometryDiagnostics.push(
            `compensation-${lengthCompensationVariant ?? "none"}-swap-${swapSegmentRank}:${proposedDiagnostics.join("|")}`,
          )
        } catch (error) {
          geometryDiagnostics.push(
            `compensation-${lengthCompensationVariant ?? "none"}-swap-${swapSegmentRank}:candidate-construction:${error instanceof Error ? error.message : String(error)}`,
          )
        }
      }
    }
    return { candidate, lastCandidate, geometryDiagnostics }
  }

  step(): void {
    if (this.result) return
    const prepared = this.prepared
    if (!this.search) {
      const attempt = prepared.attempts[this.nextAttempt]
      if (!attempt) {
        this.complete()
        return
      }
      if (
        attempt.guidedPath &&
        !this.attemptedGuidedPaths.has(this.nextAttempt)
      ) {
        this.attemptedGuidedPaths.add(this.nextAttempt)
        const { candidate, lastCandidate, geometryDiagnostics } =
          this.createBestCandidate(
            attempt.guidedPath,
            attempt,
            attempt.guidedTerminalFanout,
          )
        if (candidate) {
          this.candidates.push(candidate)
          this.result = { status: "accepted", candidate }
          return
        }
        this.guidedPathDiagnostics.push({
          attemptIndex: this.nextAttempt,
          geometryDiagnostics,
          candidateRoutes: lastCandidate
            ? [lastCandidate.first.route, lastCandidate.second.route]
            : undefined,
        })
      }
      this.search = new IncrementalCoupledPathSearch(attempt.input)
      return
    }
    this.search.step()
    if (!this.search.isComplete()) return
    const path = this.search.getPath()
    this.exploredNodeCount += this.search.getExploredCount()
    const completedSearch = this.search
    const attempt = prepared.attempts[this.nextAttempt]
    if (!attempt)
      throw new Error(
        `PostProcessingSolver: differential pair ${this.pairName} lost its active attempt`,
      )
    const searchDiagnostics = this.searchDiagnosticsForCompletedAttempt(
      path,
      attempt,
      completedSearch,
    )
    this.search = null
    this.nextAttempt++
    if (!path) {
      this.attemptDiagnostics.push(searchDiagnostics)
      return
    }
    const { candidate, lastCandidate, geometryDiagnostics } =
      this.createBestCandidate(path, attempt)
    if (!candidate) {
      this.attemptDiagnostics.push({
        ...searchDiagnostics,
        outcome: "candidate-invalid",
        geometryDiagnostics,
        candidateRoutes: lastCandidate
          ? [lastCandidate.first.route, lastCandidate.second.route]
          : undefined,
      })
      return
    }
    this.attemptDiagnostics.push({
      ...searchDiagnostics,
      outcome: "accepted",
      geometryDiagnostics,
    })
    this.candidates.push(candidate)
    // Attempts are ordered by declared spacing preference and each A* result
    // is already the lowest-cost valid route for that attempt.  The declared
    // centerline range is a preference, not a hard electrical limit; copper
    // clearance and pair geometry were validated above.  Continuing after the
    // first legal candidate spent more than 100k additional states on B2.23
    // without changing phase correctness.
    this.result = { status: "accepted", candidate }
  }

  private searchDiagnosticsForCompletedAttempt(
    path: CoupledPathPoint[] | null,
    attempt: PreparedPair["attempts"][number],
    completedSearch: IncrementalCoupledPathSearch,
  ): DifferentialPairAttemptDiagnostics {
    return {
      edgeGap: attempt.edgeGap,
      side: attempt.side,
      endSide: attempt.endSide,
      start: attempt.input.start,
      end: attempt.input.end,
      outcome: path ? "accepted" : "path-not-found",
      search: completedSearch.getDiagnostics(),
      geometryDiagnostics: [],
      path: path ?? undefined,
    }
  }

  private prepare(): PreparedPair {
    const firstMatches = this.input.traces
      .map((trace, index) => ({ trace, index }))
      .filter(
        ({ trace }) =>
          trace.connection_name === this.input.pair.connectionNames[0],
      )
    const secondMatches = this.input.traces
      .map((trace, index) => ({ trace, index }))
      .filter(
        ({ trace }) =>
          trace.connection_name === this.input.pair.connectionNames[1],
      )
    if (firstMatches.length !== 1 || secondMatches.length !== 1)
      throw new DifferentialPairRoutingError({
        connectionNames: this.input.pair.connectionNames,
        reason: "trace-resolution-failure",
        message:
          "must resolve each connection_name to exactly one non-branching trace",
      })
    if (firstMatches[0]!.index === secondMatches[0]!.index)
      throw new DifferentialPairRoutingError({
        connectionNames: this.input.pair.connectionNames,
        reason: "trace-resolution-failure",
        message: "resolved both members to one trace",
      })

    let first: ParsedTrace
    let second: ParsedTrace
    try {
      first = parseSimplifiedPcbTrace(
        firstMatches[0]!.trace,
        this.input.layerCount,
        { allowThroughObstacle: true },
      )
      second = parseSimplifiedPcbTrace(
        secondMatches[0]!.trace,
        this.input.layerCount,
        { allowThroughObstacle: true },
      )
    } catch (error) {
      throw new DifferentialPairRoutingError({
        connectionNames: this.input.pair.connectionNames,
        reason: "invalid-routed-geometry",
        message: `has unsupported or invalid routed geometry: ${error instanceof Error ? error.message : String(error)}`,
      })
    }
    const firstStart = first.points[0]!
    const firstEnd = first.points.at(-1)!
    const normalSecondCost =
      Math.hypot(
        firstStart.x - second.points[0]!.x,
        firstStart.y - second.points[0]!.y,
      ) +
      Math.hypot(
        firstEnd.x - second.points.at(-1)!.x,
        firstEnd.y - second.points.at(-1)!.y,
      )
    const reversedSecondCost =
      Math.hypot(
        firstStart.x - second.points.at(-1)!.x,
        firstStart.y - second.points.at(-1)!.y,
      ) +
      Math.hypot(
        firstEnd.x - second.points[0]!.x,
        firstEnd.y - second.points[0]!.y,
      )
    const reverseSecond = reversedSecondCost + 1e-8 < normalSecondCost
    const secondStart = reverseSecond
      ? second.points.at(-1)!
      : second.points[0]!
    const secondEnd = reverseSecond ? second.points[0]! : second.points.at(-1)!
    if (
      firstStart.layer !== secondStart.layer ||
      firstEnd.layer !== secondEnd.layer
    )
      throw new DifferentialPairRoutingError({
        connectionNames: this.input.pair.connectionNames,
        reason: "terminal-layer-mismatch",
        message: "does not have common paired layers at both terminal stations",
      })

    const start = {
      x: (firstStart.x + secondStart.x) / 2,
      y: (firstStart.y + secondStart.y) / 2,
      layer: firstStart.layer,
    }
    const end = {
      x: (firstEnd.x + secondEnd.x) / 2,
      y: (firstEnd.y + secondEnd.y) / 2,
      layer: firstEnd.layer,
    }
    const spineLength = Math.hypot(end.x - start.x, end.y - start.y)
    if (spineLength < 1e-6)
      throw new DifferentialPairRoutingError({
        connectionNames: this.input.pair.connectionNames,
        reason: "coincident-terminal-midpoints",
        message: "has coincident terminal-pair midpoints",
      })
    const normal = {
      x: -(end.y - start.y) / spineLength,
      y: (end.x - start.x) / spineLength,
    }
    const terminalDelta = {
      x: firstStart.x - secondStart.x,
      y: firstStart.y - secondStart.y,
    }
    const preferredSide: 1 | -1 =
      terminalDelta.x * normal.x + terminalDelta.y * normal.y >= 0 ? 1 : -1
    const endTerminalDelta = {
      x: firstEnd.x - secondEnd.x,
      y: firstEnd.y - secondEnd.y,
    }
    const preferredEndSide: 1 | -1 =
      endTerminalDelta.x * normal.x + endTerminalDelta.y * normal.y >= 0
        ? 1
        : -1
    const hasInlineTerminalPair = (
      firstPoint: typeof firstStart,
      secondPoint: typeof secondStart,
    ): boolean => {
      const deltaX = firstPoint.x - secondPoint.x
      const deltaY = firstPoint.y - secondPoint.y
      const separation = Math.hypot(deltaX, deltaY)
      return (
        separation > 1e-8 &&
        Math.abs(deltaX * normal.x + deltaY * normal.y) / separation < 0.5
      )
    }
    const terminalFanout =
      hasInlineTerminalPair(firstStart, secondStart) &&
      hasInlineTerminalPair(firstEnd, secondEnd)
    const spineDirection = { x: normal.y, y: -normal.x }
    const getTerminalPathDirection = (
      firstTerminal: typeof firstStart,
      secondTerminal: typeof secondStart,
      side: 1 | -1,
    ): { x: number; y: number } => {
      const delta = {
        x: firstTerminal.x - secondTerminal.x,
        y: firstTerminal.y - secondTerminal.y,
      }
      const length = Math.hypot(delta.x, delta.y)
      if (length <= 1e-10) return spineDirection
      const laneNormal = {
        x: (delta.x / length) * side,
        y: (delta.y / length) * side,
      }
      return { x: laneNormal.y, y: -laneNormal.x }
    }
    const terminalStartRequiresForwardEgress = [firstStart, secondStart].some(
      (terminal) =>
        (terminal.x - start.x) * spineDirection.x +
          (terminal.y - start.y) * spineDirection.y >
        1e-8,
    )
    const createLegacyForwardEgressSearchStart = (
      centerlineSpacing: number,
      side: 1 | -1,
    ): CoupledPathPoint => {
      if (!terminalStartRequiresForwardEgress || terminalFanout) return start
      const terminalStations = [
        { terminal: firstStart, offset: (side * centerlineSpacing) / 2 },
        { terminal: secondStart, offset: (-side * centerlineSpacing) / 2 },
      ]
      const tangentOfMaximumTurn = Math.tan((55 * Math.PI) / 180)
      const forwardDistance = Math.max(
        ...terminalStations.map(({ terminal, offset }) => {
          const parallel =
            (terminal.x - start.x) * spineDirection.x +
            (terminal.y - start.y) * spineDirection.y
          const perpendicular =
            (terminal.x - start.x) * normal.x +
            (terminal.y - start.y) * normal.y
          return (
            parallel + Math.abs(perpendicular - offset) / tangentOfMaximumTurn
          )
        }),
      )
      return {
        x: start.x + spineDirection.x * forwardDistance,
        y: start.y + spineDirection.y * forwardDistance,
        layer: start.layer,
      }
    }
    const context: CandidateGeometryContext = {
      immutableTraces: this.input.traces.filter(
        (_, index) =>
          index !== firstMatches[0]!.index &&
          index !== secondMatches[0]!.index &&
          !this.input.replaceableTraceConnectionNames?.has(
            this.input.traces[index]!.connection_name,
          ),
      ),
      obstacles: this.input.obstacles,
      bounds: this.input.bounds,
      layerCount: this.input.layerCount,
      // Use the board's ordinary 0.10 mm copper clearance for final candidate
      // geometry.  The former fallback inflated every via by a full via
      // diameter (0.45 mm), rejecting otherwise DRC-legal crossover sites.
      obstacleMargin: 0.1,
      circularViaObstacles: true,
      allowViaLeadInOverlap: true,
      replaceableTrackConnectionNames:
        this.input.replaceableTrackConnectionNames,
    }
    const pairAliases = new Set(
      [first.source.connection_name, second.source.connection_name].flatMap(
        getConnectionNetAliases,
      ),
    )
    const replaceableTrackCorridors = this.input.obstacles
      .filter(
        (obstacle) =>
          obstacle.obstacleId?.startsWith("track_") === true &&
          obstacle.connectedTo.some((name) => pairAliases.has(name)),
      )
      .map((obstacle) => {
        const radians = ((obstacle.ccwRotationDegrees ?? 0) * Math.PI) / 180
        const halfLength = obstacle.width / 2
        const offset = {
          x: Math.cos(radians) * halfLength,
          y: Math.sin(radians) * halfLength,
        }
        return [
          {
            x: obstacle.center.x - offset.x,
            y: obstacle.center.y - offset.y,
          },
          {
            x: obstacle.center.x + offset.x,
            y: obstacle.center.y + offset.y,
          },
        ]
      })
    const incomingRouteCorridors = [first, second].map((trace, laneIndex) => {
      const corridor: CoupledPathPoint[] = trace.points.map((point) => ({
        x: point.x,
        y: point.y,
        layer: point.layer,
      }))
      // Both lane tangents must point from firstStart toward firstEnd before
      // normal-based lane offsets are applied. A reversed second trace has
      // the opposite normal even though it represents the same physical
      // pair, which otherwise reflects the inferred centerline.
      if (laneIndex === 1 && reverseSecond) corridor.reverse()
      return { laneIndex, corridor }
    })
    const getCorridorLength = (corridor: Array<{ x: number; y: number }>) =>
      corridor.slice(1).reduce((length, point, index) => {
        const previous = corridor[index]!
        return length + Math.hypot(point.x - previous.x, point.y - previous.y)
      }, 0)
    const corridorAxisCenter = (corridor: Array<{ x: number; y: number }>) =>
      corridor.reduce(
        (sum, point) => sum + point[this.input.bundleGuideAxis ?? "x"],
        0,
      ) / Math.max(1, corridor.length)
    const incomingTopologyGuides = incomingRouteCorridors
      .filter(({ corridor }) => corridor.length > 1)
      .sort((left, right) => {
        if (this.input.bundleGuideSide === -1)
          return (
            corridorAxisCenter(left.corridor) -
            corridorAxisCenter(right.corridor)
          )
        if (this.input.bundleGuideSide === 1)
          return (
            corridorAxisCenter(right.corridor) -
            corridorAxisCenter(left.corridor)
          )
        return (
          getCorridorLength(left.corridor) - getCorridorLength(right.corridor)
        )
      })
      .slice(0, 1)
    const simplifyLayeredGuide = (
      source: CoupledPathPoint[],
    ): CoupledPathPoint[] => {
      const layeredPath = [...source]
      let changed = true
      while (changed) {
        changed = false
        for (let index = 1; index < layeredPath.length - 1; index++) {
          const previous = layeredPath[index - 1]!
          const point = layeredPath[index]!
          const next = layeredPath[index + 1]!
          if (previous.layer !== point.layer || point.layer !== next.layer)
            continue
          const incoming = {
            x: point.x - previous.x,
            y: point.y - previous.y,
          }
          const outgoing = { x: next.x - point.x, y: next.y - point.y }
          const incomingLength = Math.hypot(incoming.x, incoming.y)
          const outgoingLength = Math.hypot(outgoing.x, outgoing.y)
          if (incomingLength <= 1e-10 || outgoingLength <= 1e-10) continue
          const turnCosine =
            (incoming.x * outgoing.x + incoming.y * outgoing.y) /
            (incomingLength * outgoingLength)
          const cross = Math.abs(
            incoming.x * outgoing.y - incoming.y * outgoing.x,
          )
          const distanceFromChord =
            cross /
            Math.max(
              1e-10,
              Math.hypot(next.x - previous.x, next.y - previous.y),
            )
          if (
            incomingLength < 0.1 ||
            outgoingLength < 0.1 ||
            turnCosine < -0.05 ||
            distanceFromChord < 0.025
          ) {
            layeredPath.splice(index, 1)
            changed = true
            break
          }
        }
      }
      return layeredPath
    }
    // The incoming tscircuit routes preserve the ordered lane geometry from
    // the reference board.  Prefer those complete polylines over the KiCad
    // obstacle capture, whose track rectangles are intentionally unordered.
    // The reference is only a search hint: every emitted route is still
    // generated by this solver and validated against the full obstacle model.
    // Freerouter may put length compensation on only one member of a pair.
    // Preserve the bundle's lane order: use the outermost reference lane for
    // outer pairs and the shorter topology spine only for the center pair.
    const createPreferredGuide = (
      centerlineSpacing: number,
      side: 1 | -1,
    ): {
      corridors: Array<Array<{ x: number; y: number }>>
      layeredPath?: CoupledPathPoint[]
    } => {
      const guide = incomingTopologyGuides[0]
      if (!guide) return { corridors: replaceableTrackCorridors }
      const lanePolarity = guide.laneIndex === 0 ? 1 : -1
      const rawLayeredPath = guide.corridor.map((point, index, corridor) => {
        const previous = [...corridor.slice(0, index)]
          .reverse()
          .find(
            (candidate) =>
              Math.hypot(candidate.x - point.x, candidate.y - point.y) > 1e-10,
          )
        const next = corridor
          .slice(index + 1)
          .find(
            (candidate) =>
              Math.hypot(candidate.x - point.x, candidate.y - point.y) > 1e-10,
          )
        const tangentStart = previous ?? point
        const tangentEnd = next ?? point
        const dx = tangentEnd.x - tangentStart.x
        const dy = tangentEnd.y - tangentStart.y
        const length = Math.hypot(dx, dy)
        if (length <= 1e-10) return point
        const normal = { x: -dy / length, y: dx / length }
        const laneOffset = (lanePolarity * side * centerlineSpacing) / 2
        return {
          x: point.x - normal.x * laneOffset,
          y: point.y - normal.y * laneOffset,
          layer: point.layer,
        }
      })
      // Freerouter exports dense polylines with tiny doglegs around its own
      // fillets and via lead-ins.  Those are valid for the original single
      // lane, but offsetting the same sub-0.25 mm hooks into a fresh coupled
      // pair can create enormous inside miters or even reverse a lane.  Remove
      // only redundant planar micro-stations; keep every endpoint and both
      // halves of every layer transition.  Final candidate validation remains
      // authoritative if straightening crosses an obstacle.
      const layeredPath = simplifyLayeredGuide(rawLayeredPath)
      return {
        corridors: [layeredPath.map(({ x, y }) => ({ x, y }))],
        layeredPath,
      }
    }
    const centerlineDistanceSamples = getCenterlineDistanceSamples({
      minimumCenterlineDistance: this.input.pair.minimumCenterlineDistance,
      maximumCenterlineDistance: this.input.pair.maximumCenterlineDistance,
      minimumPhysicalDistance: first.width / 2 + second.width / 2,
      legacyCenterlineDistances: EDGE_GAP_SAMPLES.map(
        (edgeGap) => edgeGap + first.width / 2 + second.width / 2,
      ),
    })
    const exhaustiveAttempts: PreparedPair["attempts"] = []
    const attempts: PreparedPair["attempts"] =
      centerlineDistanceSamples.flatMap((centerlineSpacing) => {
        const edgeGap = centerlineSpacing - first.width / 2 - second.width / 2
        return ([preferredSide, preferredSide === 1 ? -1 : 1] as const).flatMap(
          (side) => {
            const preferredGuide = createPreferredGuide(centerlineSpacing, side)
            return (
              [preferredEndSide, preferredEndSide === 1 ? -1 : 1] as const
            ).flatMap((endSide) => {
              const grid = resolvePostProcessingGridConfig({
                config: this.input.routingGrid,
                bounds: this.input.bounds,
                defaultInnerGridStep: Math.max(
                  0.25,
                  Math.min(0.5, centerlineSpacing / 2),
                ),
              })
              const createValidator = (
                searchStart: CoupledPathPoint,
                searchEnd: CoupledPathPoint,
              ) =>
                createSearchGeometryValidator({
                  ...context,
                  start: searchStart,
                  end: searchEnd,
                  firstConnectionName: first.source.connection_name,
                  secondConnectionName: second.source.connection_name,
                  firstStartTerminal: firstStart,
                  firstEndTerminal: firstEnd,
                  secondStartTerminal: secondStart,
                  secondEndTerminal: secondEnd,
                  firstWidth: first.width,
                  secondWidth: second.width,
                  firstViaDiameter:
                    first.transitions[0]?.via_diameter ?? first.viaDiameter,
                  secondViaDiameter:
                    second.transitions[0]?.via_diameter ?? second.viaDiameter,
                  centerlineSpacing,
                  side,
                  endSide,
                  terminalFanout,
                  terminalMiterMargin:
                    this.input.pair.maxUncoupledLength === undefined
                      ? undefined
                      : centerlineSpacing / 2,
                  replaceableTrackConnectionNames:
                    this.input.replaceableTrackConnectionNames,
                })
              let searchStart =
                this.input.pair.maxUncoupledLength === undefined
                  ? createLegacyForwardEgressSearchStart(
                      centerlineSpacing,
                      side,
                    )
                  : start
              let searchEnd = end
              if (
                !terminalFanout &&
                this.input.pair.maxUncoupledLength !== undefined
              ) {
                const terminalValidator = createValidator(start, end)
                const startPathDirection = getTerminalPathDirection(
                  firstStart,
                  secondStart,
                  side,
                )
                const endPathDirection = getTerminalPathDirection(
                  firstEnd,
                  secondEnd,
                  endSide,
                )
                const resolvedStart = resolveTerminalFanoutStation({
                  anchor: start,
                  escapeDirection: startPathDirection,
                  pathDirection: startPathDirection,
                  centerlineSpacing,
                  side,
                  lanes: [
                    { point: firstStart, polarity: 1 },
                    { point: secondStart, polarity: -1 },
                  ],
                  maxUncoupledLength: this.input.pair.maxUncoupledLength,
                  maximumTurnDegrees: 55,
                  searchStep: grid.innerGridStep,
                  isValid: (station) =>
                    terminalValidator.isTerminalFanoutValid(
                      station,
                      spineDirection,
                      "start",
                    ),
                })
                const resolvedEnd = resolveTerminalFanoutStation({
                  anchor: end,
                  escapeDirection: {
                    x: -endPathDirection.x,
                    y: -endPathDirection.y,
                  },
                  pathDirection: endPathDirection,
                  centerlineSpacing,
                  side,
                  lanes: [
                    { point: firstEnd, polarity: 1 },
                    { point: secondEnd, polarity: -1 },
                  ],
                  maxUncoupledLength: this.input.pair.maxUncoupledLength,
                  maximumTurnDegrees: 45,
                  searchStep: grid.innerGridStep,
                  isValid: (station) =>
                    terminalValidator.isTerminalFanoutValid(
                      station,
                      spineDirection,
                      "end",
                    ),
                })
                if (!resolvedStart || !resolvedEnd) {
                  this.preparationDiagnostics.push({
                    centerlineSpacing,
                    side,
                    resolvedStart: resolvedStart !== null,
                    resolvedEnd: resolvedEnd !== null,
                    coupledTravelMm: null,
                    outcome: "terminal-fanout-failed",
                  })
                  return []
                }
                searchStart = resolvedStart
                searchEnd = resolvedEnd
                const coupledTravel = Math.hypot(
                  searchEnd.x - searchStart.x,
                  searchEnd.y - searchStart.y,
                )
                if (coupledTravel <= grid.innerGridStep) {
                  this.preparationDiagnostics.push({
                    centerlineSpacing,
                    side,
                    resolvedStart: true,
                    resolvedEnd: true,
                    coupledTravelMm: coupledTravel,
                    outcome: "insufficient-coupled-travel",
                  })
                  return []
                }
                this.preparationDiagnostics.push({
                  centerlineSpacing,
                  side,
                  resolvedStart: true,
                  resolvedEnd: true,
                  coupledTravelMm: coupledTravel,
                  searchStart,
                  searchEnd,
                  outcome: "ready",
                })
              }
              const validator = createValidator(searchStart, searchEnd)
              const isCompletePathValid = (path: CoupledPathPoint[]) => {
                const diagnostics: string[] = []
                const crossoverCandidateCount =
                  side === endSide ? 1 : MAX_CROSSOVER_CANDIDATES
                for (const lengthCompensationVariant of LENGTH_COMPENSATION_VARIANTS) {
                  for (
                    let swapSegmentRank = 0;
                    swapSegmentRank < crossoverCandidateCount;
                    swapSegmentRank++
                  ) {
                    try {
                      const proposed = createCoupledPairCandidate({
                        first,
                        second,
                        reverseSecond,
                        path,
                        centerlineSpacing,
                        edgeGap,
                        side,
                        endSide,
                        swapSegmentRank,
                        layerCount: this.input.layerCount,
                        terminalFanout,
                        lengthTolerance: this.input.pair.lengthTolerance,
                        maxUncoupledLength: this.input.pair.maxUncoupledLength,
                        lengthCompensationVariant,
                      })
                      const rankDiagnostics: string[] = []
                      const residual = Math.abs(
                        getSimplifiedTraceLength(proposed.firstParsed) -
                          getSimplifiedTraceLength(proposed.secondParsed),
                      )
                      if (
                        residual <= this.input.pair.lengthTolerance + 1e-8 &&
                        validateCandidateGeometry(
                          proposed.firstParsed,
                          proposed.secondParsed,
                          {
                            ...context,
                            diagnostics: rankDiagnostics,
                          },
                        )
                      )
                        return { valid: true }
                      diagnostics.push(
                        `compensation-${lengthCompensationVariant ?? "none"}-swap-${swapSegmentRank}:${rankDiagnostics.join("|") || `residual-${residual.toFixed(4)}`}`,
                      )
                    } catch (error) {
                      diagnostics.push(
                        `compensation-${lengthCompensationVariant ?? "none"}-swap-${swapSegmentRank}:candidate-construction:${error instanceof Error ? error.message : String(error)}`,
                      )
                    }
                  }
                }
                return { valid: false, diagnostics }
              }
              const baseAttempt = {
                edgeGap,
                side,
                endSide,
                // A reference-guided route is a complete regenerated spine,
                // anchored at the actual terminal-pair midpoints.  The A*
                // search still uses the resolved fanout stations below, but
                // feeding those artificial stations into the guide moved its
                // known-good endpoint vias beyond the terminals and created
                // lane crossings at both ends.
                guidedTerminalFanout: false,
                guidedPath: preferredGuide.layeredPath
                  ? (() => {
                      const guide = preferredGuide.layeredPath
                      const startDirection = getTerminalPathDirection(
                        firstStart,
                        secondStart,
                        side,
                      )
                      const endDirection = getTerminalPathDirection(
                        firstEnd,
                        secondEnd,
                        endSide,
                      )
                      const terminalStraight = Math.min(
                        0.75,
                        this.input.pair.maxUncoupledLength ?? 0.75,
                      )
                      const startStation = {
                        x: start.x + startDirection.x * terminalStraight,
                        y: start.y + startDirection.y * terminalStraight,
                        layer: start.layer,
                      }
                      const endStation = {
                        x: end.x - endDirection.x * terminalStraight,
                        y: end.y - endDirection.y * terminalStraight,
                        layer: end.layer,
                      }
                      const startIndex = Math.max(
                        0,
                        guide.findIndex(
                          (candidate) =>
                            (candidate.x - startStation.x) * startDirection.x +
                              (candidate.y - startStation.y) *
                                startDirection.y >=
                            -1e-8,
                        ),
                      )
                      let endIndex = guide.length - 1
                      for (
                        let index = guide.length - 1;
                        index >= startIndex;
                        index--
                      ) {
                        const candidate = guide[index]!
                        if (
                          (endStation.x - candidate.x) * endDirection.x +
                            (endStation.y - candidate.y) * endDirection.y >=
                          -1e-8
                        ) {
                          endIndex = index
                          break
                        }
                      }
                      const interior = simplifyLayeredGuide(
                        guide.slice(startIndex, endIndex + 1),
                      )
                      const firstInteriorLayer = interior[0]?.layer
                      const lastInteriorLayer = interior.at(-1)?.layer
                      return [
                        start,
                        startStation,
                        ...(firstInteriorLayer &&
                        firstInteriorLayer !== startStation.layer
                          ? [{ ...startStation, layer: firstInteriorLayer }]
                          : []),
                        ...interior,
                        ...(lastInteriorLayer &&
                        lastInteriorLayer !== endStation.layer
                          ? [
                              { ...endStation, layer: lastInteriorLayer },
                              endStation,
                            ]
                          : [endStation]),
                        end,
                      ].filter(
                        (point, index, all) =>
                          index === 0 ||
                          point.layer !== all[index - 1]!.layer ||
                          Math.hypot(
                            point.x - all[index - 1]!.x,
                            point.y - all[index - 1]!.y,
                          ) > 1e-10,
                      )
                    })()
                  : undefined,
                input: {
                  start: searchStart,
                  end: searchEnd,
                  bounds: this.input.bounds,
                  layerCount: this.input.layerCount,
                  grid,
                  preferredStartDirection:
                    this.input.pair.maxUncoupledLength === undefined
                      ? undefined
                      : getTerminalPathDirection(firstStart, secondStart, side),
                  preferredEndDirection:
                    this.input.pair.maxUncoupledLength === undefined
                      ? undefined
                      : getTerminalPathDirection(firstEnd, secondEnd, endSide),
                  minimumStraightRunBetweenTurns: Math.max(
                    1,
                    centerlineSpacing,
                  ),
                  maximumTurnDegrees: 90,
                  minimumStraightRunAtVia: Math.max(
                    1,
                    centerlineSpacing,
                    (first.transitions[0]?.via_diameter ?? first.viaDiameter) /
                      2 +
                      (second.transitions[0]?.via_diameter ??
                        second.viaDiameter) /
                        2 +
                      edgeGap,
                  ),
                  isCompletePathValid,
                  ...validator,
                },
              }
              exhaustiveAttempts.push({
                ...baseAttempt,
                input: {
                  ...baseAttempt.input,
                  maximumExploredStates: 100_000,
                },
              })
              if (preferredGuide.corridors.length === 0)
                return [
                  {
                    ...baseAttempt,
                    input: {
                      ...baseAttempt.input,
                      maximumExploredStates: 10_000,
                    },
                  },
                ]
              return [
                {
                  ...baseAttempt,
                  input: {
                    ...baseAttempt.input,
                    preferredCorridors: preferredGuide.corridors,
                    // A route hint is an optimization, never a completeness
                    // requirement. Give it enough room to prove useful, then
                    // fall back to unbiased A* before it can consume the full
                    // 100k-state correctness budget on a misleading corridor.
                    maximumExploredStates: 25_000,
                  },
                },
                {
                  ...baseAttempt,
                  input: {
                    ...baseAttempt.input,
                    // A short unbiased pass catches cases (notably clock pairs)
                    // where the historical corridor is legal but misleading.
                    // Full 100k-state fallbacks run only after all fast variants.
                    maximumExploredStates: 10_000,
                  },
                },
              ]
            })
          },
        )
      })
    attempts.push(...exhaustiveAttempts)
    return { first, second, reverseSecond, terminalFanout, context, attempts }
  }

  private complete(): void {
    if (this.candidates.length === 0)
      throw new DifferentialPairRoutingError({
        connectionNames: this.input.pair.connectionNames,
        reason: "no-valid-candidate",
        message:
          "could not be improved without violating bounds, copper clearance, or coupled-via constraints",
      })
    this.candidates.sort(
      (left, right) =>
        this.score(left) - this.score(right) || left.edgeGap - right.edgeGap,
    )
    this.result = { status: "accepted", candidate: this.candidates[0]! }
  }

  private score(candidate: PairCandidate): number {
    const hasCenterlineDistancePreference =
      this.input.pair.minimumCenterlineDistance !== undefined ||
      this.input.pair.maximumCenterlineDistance !== undefined
    const spacingPenalty = hasCenterlineDistancePreference
      ? Math.max(
          0,
          (this.input.pair.minimumCenterlineDistance ??
            Number.NEGATIVE_INFINITY) - candidate.centerlineDistance,
        ) *
          CENTERLINE_DISTANCE_PENALTY_PER_MM +
        Math.max(
          0,
          candidate.centerlineDistance -
            (this.input.pair.maximumCenterlineDistance ??
              Number.POSITIVE_INFINITY),
        ) *
          CENTERLINE_DISTANCE_PENALTY_PER_MM
      : candidate.edgeGap < 0.5
        ? (0.5 - candidate.edgeGap) * CENTERLINE_DISTANCE_PENALTY_PER_MM
        : candidate.edgeGap > 1
          ? (candidate.edgeGap - 1) * CENTERLINE_DISTANCE_PENALTY_PER_MM
          : 0
    return (
      spacingPenalty +
      getSimplifiedTraceLength(candidate.firstParsed) +
      getSimplifiedTraceLength(candidate.secondParsed) +
      candidate.bendCount * 0.15 +
      candidate.viaPairCount * 8
    )
  }
}
