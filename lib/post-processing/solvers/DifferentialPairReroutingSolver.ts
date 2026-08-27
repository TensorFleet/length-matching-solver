import { BaseSolver } from "@tscircuit/solver-utils"
import type { GraphicsObject } from "graphics-debug"
import type { DifferentialPair, SimplifiedPcbTraces } from "../../types"
import {
  DifferentialPairRoutingError,
  type DifferentialPairRoutingFailureReason,
} from "../errors/DifferentialPairRoutingError"
import { cloneSimplifiedPcbTraces } from "../model/cloneSimplifiedPcbTraces"
import { DifferentialPairRoutingSession } from "../routing/DifferentialPairRoutingSession"
import { getConnectionNetAliases } from "../routing/getConnectionNetAliases"
import { getDifferentialPairReroutingIterationLimit } from "../routing/getDifferentialPairReroutingIterationLimit"
import type { InternalPostProcessingParams } from "../types"
import { createPostProcessingVisualization } from "../visualization/createPostProcessingVisualization"

export type DifferentialPairReroutingOutput = {
  traces: SimplifiedPcbTraces
  reroutedPairs: DifferentialPair[]
  failures: DifferentialPairReroutingFailure[]
}

export type DifferentialPairReroutingFailure = {
  connectionNames: [string, string]
  reason: DifferentialPairRoutingFailureReason
  message: string
}

/** Incrementally reroutes one declared differential pair at a time. */
export class DifferentialPairReroutingSolver extends BaseSolver {
  private readonly outputTraces: SimplifiedPcbTraces
  private readonly reroutedPairs: DifferentialPair[] = []
  private readonly failures: DifferentialPairReroutingFailure[] = []
  private nextPairIndex = 0
  private activeConnectionNames: [string, string] | null = null
  private activeSession: DifferentialPairRoutingSession | null = null
  private readonly routingPairs: DifferentialPair[]
  private readonly bundleGuideByPairName = new Map<
    string,
    { axis: "x" | "y"; side: -1 | 0 | 1 }
  >()

  constructor(private readonly params: InternalPostProcessingParams) {
    super()
    this.outputTraces = cloneSimplifiedPcbTraces(params.simpleRouteJson.traces)
    const pairCenters = params.simpleRouteJson.differentialPairs.map(
      (pair, originalIndex) => {
        const pairEndpoints = pair.connectionNames.map((connectionName) => {
          const trace = params.simpleRouteJson.traces.find(
            (candidate) => candidate.connection_name === connectionName,
          )
          const wires =
            trace?.route.filter((point) => point.route_type === "wire") ?? []
          return wires.length === 0
            ? undefined
            : { start: wires[0]!, end: wires.at(-1)! }
        })
        const endpoints = pairEndpoints.flatMap((entry) =>
          entry ? [entry.start, entry.end] : [],
        )
        const start = pairEndpoints.every((entry) => entry !== undefined)
          ? {
              x:
                pairEndpoints.reduce((sum, entry) => sum + entry!.start.x, 0) /
                pairEndpoints.length,
              y:
                pairEndpoints.reduce((sum, entry) => sum + entry!.start.y, 0) /
                pairEndpoints.length,
            }
          : undefined
        const end = pairEndpoints.every((entry) => entry !== undefined)
          ? {
              x:
                pairEndpoints.reduce((sum, entry) => sum + entry!.end.x, 0) /
                pairEndpoints.length,
              y:
                pairEndpoints.reduce((sum, entry) => sum + entry!.end.y, 0) /
                pairEndpoints.length,
            }
          : undefined
        return {
          pair,
          originalIndex,
          x:
            endpoints.reduce((sum, point) => sum + point.x, 0) /
            Math.max(1, endpoints.length),
          y:
            endpoints.reduce((sum, point) => sum + point.y, 0) /
            Math.max(1, endpoints.length),
          travelX: start && end ? Math.abs(end.x - start.x) : 0,
          travelY: start && end ? Math.abs(end.y - start.y) : 0,
        }
      },
    )
    const spread = (axis: "x" | "y") =>
      Math.max(...pairCenters.map((entry) => entry[axis])) -
      Math.min(...pairCenters.map((entry) => entry[axis]))
    const bundleOrderAxis: "x" | "y" = spread("x") >= spread("y") ? "x" : "y"
    const aggregateTravel = pairCenters.reduce(
      (sum, entry) => ({
        x: sum.x + entry.travelX,
        y: sum.y + entry.travelY,
      }),
      { x: 0, y: 0 },
    )
    // A physical reference lane is selected by its lateral coordinate, not by
    // the coordinate along which the bundle travels. Connector banks may be
    // staggered, so endpoint-center spread is useful for ordering pairs but is
    // not a reliable lane-selection axis.
    const bundleGuideAxis: "x" | "y" =
      aggregateTravel.x >= aggregateTravel.y ? "y" : "x"
    const orderedPairCenters = [...pairCenters].sort(
      (left, right) =>
        left[bundleOrderAxis] - right[bundleOrderAxis] ||
        left.originalIndex - right.originalIndex,
    )
    const medianIndex = Math.floor(orderedPairCenters.length / 2)
    orderedPairCenters.forEach((entry, index) =>
      this.bundleGuideByPairName.set(
        entry.pair.connectionNames.join("\u0000"),
        {
          axis: bundleGuideAxis,
          side: index < medianIndex ? -1 : index > medianIndex ? 1 : 0,
        },
      ),
    )
    // Commit the two outside lanes first and work inward. Each accepted lane
    // becomes negotiated copper for the remaining phase members, while the
    // center clock lane retains the most routing choices and is solved last.
    const outsideInIndexes: number[] = []
    for (let inset = 0; outsideInIndexes.length < orderedPairCenters.length; inset++) {
      outsideInIndexes.push(inset)
      if (orderedPairCenters.length - 1 - inset !== inset)
        outsideInIndexes.push(orderedPairCenters.length - 1 - inset)
    }
    this.routingPairs = outsideInIndexes
      .map((index) => orderedPairCenters[index])
      .filter(
        (entry): entry is (typeof orderedPairCenters)[number] =>
          entry !== undefined,
      )
      .map(({ pair }) => pair)
    this.MAX_ITERATIONS = getDifferentialPairReroutingIterationLimit(params)
  }

  override getSolverName(): string {
    return "DifferentialPairReroutingSolver"
  }

  override _step(): void {
    const pair = this.routingPairs[this.nextPairIndex]
    if (!pair) {
      this.finish()
      return
    }
    this.activeConnectionNames = pair.connectionNames
    try {
      if (!this.activeSession) {
        const bundleGuide = this.bundleGuideByPairName.get(
          pair.connectionNames.join("\u0000"),
        )
        this.activeSession = new DifferentialPairRoutingSession({
          pair,
          traces: this.outputTraces,
          obstacles: this.params.simpleRouteJson.obstacles,
          bounds: this.params.simpleRouteJson.bounds,
          layerCount: this.params.simpleRouteJson.layerCount,
          routingGrid: this.params.routingGrid,
          // Rip up the current and not-yet-routed phase members. Previously
          // accepted phase copper is real negotiated geometry and must remain
          // visible so later members cannot overlap it.
          replaceableTraceConnectionNames: new Set(
            this.routingPairs
              .slice(this.nextPairIndex)
              .flatMap((declaredPair) => declaredPair.connectionNames),
          ),
          // Captured Freerouter tracks are guidance, not board obstacles. Keep
          // accepted tscircuit traces immutable, but remove every stale guide
          // track/via from collision checks for each negotiated search.
          replaceableTrackConnectionNames: new Set(
            this.routingPairs.flatMap((declaredPair) =>
              declaredPair.connectionNames.flatMap(getConnectionNetAliases),
            ),
          ),
          bundleGuideAxis: bundleGuide?.axis,
          bundleGuideSide: bundleGuide?.side,
        })
        this.stats = this.activeSession.getStats()
        return
      }
      this.activeSession.step()
    } catch (error) {
      if (!(error instanceof DifferentialPairRoutingError)) throw error
      this.skipFailedPair(pair, error)
      return
    }
    this.stats = this.activeSession.getStats()
    if (!this.activeSession.isComplete()) return

    const result = this.activeSession.getResult()
    this.activeSession = null
    for (const replacement of [
      result.candidate.first,
      result.candidate.second,
    ]) {
      const index = this.outputTraces.findIndex(
        (trace) => trace.connection_name === replacement.connection_name,
      )
      if (index < 0)
        throw new Error(
          `DifferentialPairReroutingSolver: accepted replacement for unknown connection "${replacement.connection_name}"`,
        )
      this.outputTraces[index] = replacement
    }
    if (!this.reroutedPairs.includes(pair)) this.reroutedPairs.push(pair)
    this.nextPairIndex++
    if (this.nextPairIndex === this.routingPairs.length) {
      this.finish()
      return
    }
    this.stats = {
      phase: "accepted",
      pair: pair.connectionNames.join("/"),
      pairIndex: this.nextPairIndex - 1,
      pairCount: this.routingPairs.length,
    }
  }

  private finish(): void {
    this.activeConnectionNames = null
    this.solved = true
    this.stats = {
      phase: "complete",
      acceptedPairCount: this.reroutedPairs.length,
      skippedPairCount: this.failures.length,
    }
  }

  private skipFailedPair(
    pair: DifferentialPair,
    error: DifferentialPairRoutingError,
  ): void {
    this.failures.push({
      connectionNames: [...pair.connectionNames],
      reason: error.reason,
      message: error.message,
    })
    this.activeSession = null
    this.nextPairIndex++
    if (this.nextPairIndex === this.routingPairs.length) {
      this.finish()
      return
    }
    this.stats = {
      phase: "skipped",
      pair: pair.connectionNames.join("/"),
      pairIndex: this.nextPairIndex - 1,
      pairCount: this.routingPairs.length,
      skippedPairCount: this.failures.length,
    }
  }

  override getConstructorParams(): [InternalPostProcessingParams] {
    return [this.params]
  }

  override getOutput(): DifferentialPairReroutingOutput {
    if (!this.solved)
      throw new Error(
        "DifferentialPairReroutingSolver: getOutput() called before completion",
      )
    return this.getBestEffortOutput()
  }

  /** Returns all candidates committed before an interruption. */
  getBestEffortOutput(): DifferentialPairReroutingOutput {
    return {
      traces: cloneSimplifiedPcbTraces(this.outputTraces),
      reroutedPairs: this.reroutedPairs.map((pair) => ({
        ...pair,
        connectionNames: [...pair.connectionNames],
      })),
      failures: this.failures.map((failure) => ({
        ...failure,
        connectionNames: [...failure.connectionNames],
      })),
    }
  }

  computeProgress(): number {
    if (this.solved) return 1
    if (this.routingPairs.length === 0) return 0
    return (
      (this.nextPairIndex + (this.activeSession?.getProgress() ?? 0)) /
      this.routingPairs.length
    )
  }

  override visualize(): GraphicsObject {
    return createPostProcessingVisualization({
      traces: this.outputTraces,
      obstacles: this.params.simpleRouteJson.obstacles,
      bounds: this.params.simpleRouteJson.bounds,
      layerCount: this.params.simpleRouteJson.layerCount,
      activeConnectionNames: this.activeConnectionNames,
      previewPath: this.activeSession?.getPreviewPath() ?? null,
    })
  }
}
