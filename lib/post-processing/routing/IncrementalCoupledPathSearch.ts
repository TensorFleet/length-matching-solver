import { getLayerIndex } from "../geometry/getLayerIndex"
import { getLayerName } from "../geometry/getLayerName"
import { CompositeRoutingGrid } from "./CompositeRoutingGrid"
import type { CoupledPathPoint, CoupledPathSearchInput } from "./types"

type Direction = { x: number; y: number; key: string }

type SearchNode = {
  stateKey: string
  point: CoupledPathPoint
  direction: Direction | null
  straightRunLength: number
  viaLeadPending: boolean
  cost: number
  estimate: number
  parent: SearchNode | null
  sequence: number
}

const MAXIMUM_EXPLORED_STATES_PER_ATTEMPT = 100_000
const HEURISTIC_WEIGHT = 3
const PREFERRED_CORRIDOR_COST_PER_MM = 2

export type CoupledPathSearchDiagnostics = {
  status: "searching" | "found" | "queue-exhausted" | "state-limit"
  exploredStates: number
  exploredStateLimit: number
  graphStateUpperBound: number
  maximumQueueLength: number
  planarEdgesChecked: number
  planarEdgesRejected: number
  viaTransitionsChecked: number
  viaTransitionsRejected: number
  completePathsRejected: number
  rejectedCompletePathTails: CoupledPathPoint[][]
  rejectedCompletePathDiagnostics: string[][]
  closestDistanceToEnd: number
  closestPoint: CoupledPathPoint
  exploredStatesByLayer: Record<string, number>
}

/** Advances the common-spine composite-grid A* search one explored node at a time. */
export class IncrementalCoupledPathSearch {
  private readonly queue: SearchNode[]
  private readonly bestCosts = new Map<string, number>()
  private readonly startLayer: number
  private readonly endLayer: number
  private readonly grid: CompositeRoutingGrid
  private readonly maxSearchStates: number
  private readonly exploredStateLimit: number
  private current: SearchNode | null = null
  private result: CoupledPathPoint[] | null = null
  private status: "searching" | "found" | "exhausted" = "searching"
  private explored = 0
  private nextSequence = 1
  private maximumQueueLength = 1
  private planarEdgesChecked = 0
  private planarEdgesRejected = 0
  private viaTransitionsChecked = 0
  private viaTransitionsRejected = 0
  private completePathsRejected = 0
  private readonly rejectedCompletePathTails: CoupledPathPoint[][] = []
  private readonly rejectedCompletePathDiagnostics: string[][] = []
  private completionReason: CoupledPathSearchDiagnostics["status"] = "searching"
  private closestDistanceToEnd: number
  private closestPoint: CoupledPathPoint
  private readonly exploredStatesByLayer = new Map<string, number>()

  constructor(private readonly input: CoupledPathSearchInput) {
    this.startLayer = getLayerIndex(input.start.layer, input.layerCount)
    this.endLayer = getLayerIndex(input.end.layer, input.layerCount)
    this.grid = new CompositeRoutingGrid(input)
    this.closestDistanceToEnd = Math.hypot(
      input.start.x - input.end.x,
      input.start.y - input.end.y,
    )
    this.closestPoint = input.start
    this.maxSearchStates = this.grid.getSearchStateCountUpperBound(
      input.layerCount,
    )
    this.exploredStateLimit = Math.min(
      this.maxSearchStates,
      input.maximumExploredStates ?? MAXIMUM_EXPLORED_STATES_PER_ATTEMPT,
    )
    if (this.startLayer < 0 || this.endLayer < 0) {
      this.queue = []
      this.status = "exhausted"
      this.completionReason = "queue-exhausted"
      return
    }
    const start: SearchNode = {
      stateKey: this.keyFor(input.start, null),
      point: input.start,
      direction: null,
      straightRunLength: 0,
      viaLeadPending: false,
      cost: 0,
      estimate: this.estimate(input.start),
      parent: null,
      sequence: 0,
    }
    this.queue = [start]
    this.bestCosts.set(start.stateKey, 0)
  }

  isComplete(): boolean {
    return this.status !== "searching"
  }

  getPath(): CoupledPathPoint[] | null {
    return this.result
  }

  getPreviewPath(): CoupledPathPoint[] {
    return this.current ? this.createPath(this.current) : [this.input.start]
  }

  getExploredCount(): number {
    return this.explored
  }

  getProgress(): number {
    if (this.status !== "searching") return 1
    return Math.min(0.99, this.explored / this.exploredStateLimit)
  }

  getGridNodeCount(): number {
    return this.grid.getNodeCount()
  }

  getDiagnostics(): CoupledPathSearchDiagnostics {
    return {
      status: this.completionReason,
      exploredStates: this.explored,
      exploredStateLimit: this.exploredStateLimit,
      graphStateUpperBound: this.maxSearchStates,
      maximumQueueLength: this.maximumQueueLength,
      planarEdgesChecked: this.planarEdgesChecked,
      planarEdgesRejected: this.planarEdgesRejected,
      viaTransitionsChecked: this.viaTransitionsChecked,
      viaTransitionsRejected: this.viaTransitionsRejected,
      completePathsRejected: this.completePathsRejected,
      rejectedCompletePathTails: structuredClone(
        this.rejectedCompletePathTails,
      ),
      rejectedCompletePathDiagnostics: structuredClone(
        this.rejectedCompletePathDiagnostics,
      ),
      closestDistanceToEnd: this.closestDistanceToEnd,
      closestPoint: this.closestPoint,
      exploredStatesByLayer: Object.fromEntries(this.exploredStatesByLayer),
    }
  }

  step(): void {
    if (this.status !== "searching") return
    const current = this.popQueue()
    if (!current) {
      this.status = "exhausted"
      this.completionReason = "queue-exhausted"
      return
    }
    const currentBestCost = this.bestCosts.get(current.stateKey)
    if (currentBestCost === undefined)
      throw new Error(
        "PostProcessingSolver: coupled path queue contains an untracked state",
      )
    if (current.cost > currentBestCost + 1e-10) {
      if (this.queue.length === 0) this.status = "exhausted"
      return
    }
    this.current = current
    this.explored++
    this.exploredStatesByLayer.set(
      current.point.layer,
      (this.exploredStatesByLayer.get(current.point.layer) ?? 0) + 1,
    )
    const distanceToEnd = Math.hypot(
      current.point.x - this.input.end.x,
      current.point.y - this.input.end.y,
    )
    if (distanceToEnd < this.closestDistanceToEnd) {
      this.closestDistanceToEnd = distanceToEnd
      this.closestPoint = current.point
    }
    if (this.explored > this.maxSearchStates)
      throw new Error(
        `PostProcessingSolver: coupled path search exceeded its ${this.maxSearchStates}-state graph invariant limit`,
      )
    if (this.isEnd(current.point, current.direction)) {
      const path = this.createPath(current)
      path[path.length - 1] = this.input.end
      const simplified = this.simplifyPath(this.shortenPath(path))
      const completePathValidation = this.input.isCompletePathValid?.(
        simplified,
      ) ?? { valid: true }
      if (!completePathValidation.valid) {
        this.completePathsRejected++
        if (this.rejectedCompletePathTails.length < 8) {
          this.rejectedCompletePathTails.push(simplified.slice(-12))
          this.rejectedCompletePathDiagnostics.push(
            completePathValidation.diagnostics ?? [],
          )
        }
        if (this.queue.length === 0) {
          this.status = "exhausted"
          this.completionReason = "queue-exhausted"
        }
        return
      }
      this.result = simplified
      this.status = "found"
      this.completionReason = "found"
      return
    }
    if (this.explored >= this.exploredStateLimit) {
      this.status = "exhausted"
      this.completionReason = "state-limit"
      return
    }
    this.enqueuePlanarNeighbors(current)
    this.enqueueViaNeighbors(current)
    if (this.queue.length === 0) {
      this.status = "exhausted"
      this.completionReason = "queue-exhausted"
    }
  }

  private directionMatchesPreferred(
    direction: Direction | null,
    preferred: { x: number; y: number } | undefined,
  ): boolean {
    if (!preferred) return true
    if (!direction) return false
    const preferredLength = Math.hypot(preferred.x, preferred.y)
    if (preferredLength <= 1e-10) return true
    return (
      direction.x * (preferred.x / preferredLength) +
        direction.y * (preferred.y / preferredLength) >=
      0.999
    )
  }

  private isEnd(point: CoupledPathPoint, direction: Direction | null): boolean {
    return (
      point.layer === this.input.end.layer &&
      point.x === this.input.end.x &&
      point.y === this.input.end.y &&
      this.directionMatchesPreferred(
        direction,
        this.input.preferredEndDirection,
      )
    )
  }

  private estimate(point: CoupledPathPoint): number {
    const planarEstimate = this.input.preferredEndDirection
      ? (() => {
          if (
            point.layer === this.input.end.layer &&
            point.x === this.input.end.x &&
            point.y === this.input.end.y
          )
            return 0
          const leadInDistance = this.input.grid.innerGridStep * 2
          const approach = {
            x:
              this.input.end.x -
              this.input.preferredEndDirection.x * leadInDistance,
            y:
              this.input.end.y -
              this.input.preferredEndDirection.y * leadInDistance,
          }
          return (
            Math.hypot(point.x - approach.x, point.y - approach.y) +
            leadInDistance
          )
        })()
      : Math.hypot(point.x - this.input.end.x, point.y - this.input.end.y)
    // A through-via can return to the destination layer in one transition,
    // independent of the selected internal copper layer. Do not multiply the
    // heuristic by layer-index distance (that incorrectly models stacked blind
    // vias and starves viable inner-layer states).
    const layerTransitionEstimate = point.layer === this.input.end.layer ? 0 : 2
    return (
      planarEstimate +
      layerTransitionEstimate +
      this.getPreferredCorridorDistance(point)
    )
  }

  /**
   * Prefer the vicinity of the incoming tscircuit route without making it an
   * acceptance shortcut. The returned route is still freshly searched,
   * emitted, and checked against the complete obstacle model.
   */
  private getPreferredCorridorDistance(point: CoupledPathPoint): number {
    const corridors = this.input.preferredCorridors
    if (!corridors?.some((corridor) => corridor.length > 0)) return 0
    let minimumDistance = Number.POSITIVE_INFINITY
    for (const corridor of corridors) {
      if (corridor.length === 1) {
        minimumDistance = Math.min(
          minimumDistance,
          Math.hypot(point.x - corridor[0]!.x, point.y - corridor[0]!.y),
        )
        continue
      }
      for (let index = 1; index < corridor.length; index++) {
        const start = corridor[index - 1]!
        const end = corridor[index]!
        const dx = end.x - start.x
        const dy = end.y - start.y
        const lengthSquared = dx * dx + dy * dy
        const progress =
          lengthSquared <= 1e-12
            ? 0
            : Math.max(
                0,
                Math.min(
                  1,
                  ((point.x - start.x) * dx + (point.y - start.y) * dy) /
                    lengthSquared,
                ),
              )
        minimumDistance = Math.min(
          minimumDistance,
          Math.hypot(
            point.x - (start.x + progress * dx),
            point.y - (start.y + progress * dy),
          ),
        )
      }
    }
    return Number.isFinite(minimumDistance) ? minimumDistance : 0
  }

  private keyFor(point: CoupledPathPoint, direction: Direction | null): string {
    const x = Object.is(point.x, -0) ? 0 : point.x
    const y = Object.is(point.y, -0) ? 0 : point.y
    return `${x}:${y}:${point.layer}:${direction?.key ?? "start"}`
  }

  private createDirection(
    start: CoupledPathPoint,
    end: CoupledPathPoint,
  ): Direction {
    const dx = end.x - start.x
    const dy = end.y - start.y
    const length = Math.hypot(dx, dy)
    if (length <= 1e-10)
      throw new Error(
        "PostProcessingSolver: composite grid produced a zero-length planar edge",
      )
    const x = dx / length
    const y = dy / length
    return { x, y, key: `${x.toFixed(6)}:${y.toFixed(6)}` }
  }

  private createPath(node: SearchNode): CoupledPathPoint[] {
    const path: CoupledPathPoint[] = []
    let cursor: SearchNode | null = node
    while (cursor) {
      path.push(cursor.point)
      cursor = cursor.parent
    }
    return path.reverse()
  }

  private simplifyPath(path: CoupledPathPoint[]): CoupledPathPoint[] {
    return path.filter((point, index) => {
      if (index === 0 || index === path.length - 1) return true
      const previous = path[index - 1]!
      const next = path[index + 1]!
      const incoming = { x: point.x - previous.x, y: point.y - previous.y }
      const outgoing = { x: next.x - point.x, y: next.y - point.y }
      const crossProduct = incoming.x * outgoing.y - incoming.y * outgoing.x
      const lengthProduct =
        Math.hypot(incoming.x, incoming.y) * Math.hypot(outgoing.x, outgoing.y)
      return (
        Math.abs(crossProduct) > lengthProduct * 1e-10 ||
        point.layer !== previous.layer ||
        point.layer !== next.layer
      )
    })
  }

  /**
   * Remove grid-search doglegs whenever the same-layer copper can directly
   * connect the surrounding stations. A* deliberately operates on a dense
   * composite grid; without this string-pulling pass, equal-cost 0.25 mm
   * zigzags can survive into the offset pair and make its inside miters touch.
   */
  private shortenPath(path: CoupledPathPoint[]): CoupledPathPoint[] {
    const shortened = [...path]
    let changed = true
    while (changed) {
      changed = false
      for (let index = 1; index < shortened.length - 1; index++) {
        const previous = shortened[index - 1]!
        const beforePrevious = shortened[index - 2]
        const next = shortened[index + 1]!
        const afterNext = shortened[index + 2]
        if (previous.layer !== next.layer) continue
        const previousArrivedThroughVia =
          beforePrevious !== undefined &&
          beforePrevious.layer !== previous.layer &&
          beforePrevious.x === previous.x &&
          beforePrevious.y === previous.y
        const nextDepartsThroughVia =
          afterNext !== undefined &&
          afterNext.layer !== next.layer &&
          afterNext.x === next.x &&
          afterNext.y === next.y
        if (previousArrivedThroughVia || nextDepartsThroughVia) continue
        if (!this.input.isEdgeValid(previous, next)) continue
        const direction = this.createDirection(previous, next)
        const createsAcuteIncomingTurn =
          beforePrevious !== undefined &&
          beforePrevious.layer === previous.layer &&
          (previous.x !== beforePrevious.x ||
            previous.y !== beforePrevious.y) &&
          (() => {
            const incoming = this.createDirection(beforePrevious, previous)
            return incoming.x * direction.x + incoming.y * direction.y < -1e-8
          })()
        const createsAcuteOutgoingTurn =
          afterNext !== undefined &&
          afterNext.layer === next.layer &&
          (next.x !== afterNext.x || next.y !== afterNext.y) &&
          (() => {
            const outgoing = this.createDirection(next, afterNext)
            return direction.x * outgoing.x + direction.y * outgoing.y < -1e-8
          })()
        if (createsAcuteIncomingTurn || createsAcuteOutgoingTurn) continue
        if (
          index === 1 &&
          !this.directionMatchesPreferred(
            direction,
            this.input.preferredStartDirection,
          )
        )
          continue
        if (
          index === shortened.length - 2 &&
          !this.directionMatchesPreferred(
            direction,
            this.input.preferredEndDirection,
          )
        )
          continue
        shortened.splice(index, 1)
        changed = true
        break
      }
    }
    return shortened
  }

  private hasHigherQueuePriority(left: SearchNode, right: SearchNode): boolean {
    if (left.estimate !== right.estimate) return left.estimate < right.estimate
    // On equal A* scores, prefer the state that has already made more progress.
    // Preferring the cheaper/shallower state fans out across the entire board
    // before advancing through long, mostly-open routing corridors.
    if (left.cost !== right.cost) return left.cost > right.cost
    if (left.point.x !== right.point.x) return left.point.x < right.point.x
    if (left.point.y !== right.point.y) return left.point.y < right.point.y
    if (left.point.layer !== right.point.layer)
      return left.point.layer < right.point.layer
    return left.sequence < right.sequence
  }

  private pushQueue(node: SearchNode): void {
    this.queue.push(node)
    this.maximumQueueLength = Math.max(
      this.maximumQueueLength,
      this.queue.length,
    )
    let nodeIndex = this.queue.length - 1
    while (nodeIndex > 0) {
      const parentIndex = Math.floor((nodeIndex - 1) / 2)
      const parent = this.queue[parentIndex]!
      if (!this.hasHigherQueuePriority(node, parent)) break
      this.queue[nodeIndex] = parent
      nodeIndex = parentIndex
    }
    this.queue[nodeIndex] = node
  }

  private popQueue(): SearchNode | undefined {
    const first = this.queue[0]
    const last = this.queue.pop()
    if (!first || !last || this.queue.length === 0) return first

    let nodeIndex = 0
    while (true) {
      const leftIndex = nodeIndex * 2 + 1
      if (leftIndex >= this.queue.length) break
      const rightIndex = leftIndex + 1
      let childIndex = leftIndex
      if (
        rightIndex < this.queue.length &&
        this.hasHigherQueuePriority(
          this.queue[rightIndex]!,
          this.queue[leftIndex]!,
        )
      ) {
        childIndex = rightIndex
      }
      const child = this.queue[childIndex]!
      if (!this.hasHigherQueuePriority(child, last)) break
      this.queue[nodeIndex] = child
      nodeIndex = childIndex
    }
    this.queue[nodeIndex] = last
    return first
  }

  private enqueuePlanarNeighbors(current: SearchNode): void {
    for (const next of this.grid.getPlanarNeighbors(current.point)) {
      this.planarEdgesChecked++
      if (!this.input.isEdgeValid(current.point, next)) {
        this.planarEdgesRejected++
        continue
      }
      const direction = this.createDirection(current.point, next)
      const changesDirection =
        current.direction !== null && current.direction.key !== direction.key
      if (
        changesDirection &&
        current.straightRunLength + 1e-8 <
          (this.input.minimumStraightRunBetweenTurns ?? 0)
      )
        continue
      if (
        changesDirection &&
        current.viaLeadPending &&
        current.straightRunLength + 1e-8 <
          (this.input.minimumStraightRunAtVia ?? 0)
      )
        continue
      const arrivedThroughVia =
        current.parent !== null &&
        current.parent.point.layer !== current.point.layer &&
        current.parent.point.x === current.point.x &&
        current.parent.point.y === current.point.y
      // A staggered differential-via pair needs a straight trace tangent on
      // both sides. Turning immediately after the layer transition produces
      // crossing/acute lead-outs even when the center-spine itself is clear.
      if (
        arrivedThroughVia &&
        current.direction !== null &&
        current.direction.key !== direction.key
      )
        continue
      if (
        current.direction &&
        current.direction.x * direction.x + current.direction.y * direction.y <
          Math.cos(
            (((this.input.maximumTurnDegrees ?? 90) + 1e-8) * Math.PI) / 180,
          )
      )
        continue
      if (
        current.parent === null &&
        !this.directionMatchesPreferred(
          direction,
          this.input.preferredStartDirection,
        )
      )
        continue
      const bendCost = !changesDirection ? 0 : 0.18
      const edgeLength = Math.hypot(
        next.x - current.point.x,
        next.y - current.point.y,
      )
      // A reference corridor is more than a tie-breaker: accumulating a soft
      // deviation cost preserves the lane assignment of a routed bundle while
      // still allowing A* to leave the guide when real obstacles require it.
      // Keeping this in the path cost (rather than only the heuristic) prevents
      // an early pair from taking a shorter neighboring lane and starving a
      // later pair during sequential negotiated routing.
      const corridorCost =
        edgeLength *
        this.getPreferredCorridorDistance(next) *
        PREFERRED_CORRIDOR_COST_PER_MM
      const cost = current.cost + edgeLength + bendCost + corridorCost
      // Keep one end-state per predecessor so a fully emitted-copper gate can
      // reject a tight hairpin and continue with another terminal approach.
      // Ordinary graph states remain cost-deduplicated as before.
      const nextStraightRunLength =
        current.direction === null || changesDirection
          ? edgeLength
          : current.straightRunLength + edgeLength
      const nextViaLeadPending =
        current.viaLeadPending &&
        nextStraightRunLength + 1e-8 < (this.input.minimumStraightRunAtVia ?? 0)
      const baseKey = `${this.keyFor(next, direction)}:${nextViaLeadPending ? "via-lead" : "free"}`
      const reachesEnd = this.isEnd(next, direction)
      const key = reachesEnd ? `${baseKey}:from:${current.stateKey}` : baseKey
      if ((this.bestCosts.get(key) ?? Number.POSITIVE_INFINITY) <= cost)
        continue
      this.bestCosts.set(key, cost)
      this.pushQueue({
        stateKey: key,
        point: next,
        direction,
        straightRunLength: nextStraightRunLength,
        viaLeadPending: nextViaLeadPending,
        cost,
        estimate: cost + HEURISTIC_WEIGHT * this.estimate(next),
        parent: current,
        sequence: this.nextSequence++,
      })
    }
  }

  private enqueueViaNeighbors(current: SearchNode): void {
    if (!current.direction) return
    if (
      current.straightRunLength + 1e-8 <
      (this.input.minimumStraightRunAtVia ?? 0)
    )
      return
    const currentLayer = getLayerIndex(
      current.point.layer,
      this.input.layerCount,
    )
    // A PCB through-via is one physical transition that may connect the
    // current copper layer to any other copper layer. Restricting the graph to
    // adjacent layers models stacked blind vias, which is both needlessly
    // expensive and not manufacturable on common through-via processes.
    for (
      let nextLayerIndex = 0;
      nextLayerIndex < this.input.layerCount;
      nextLayerIndex++
    ) {
      if (nextLayerIndex === currentLayer) continue
      const nextLayer = getLayerName(nextLayerIndex, this.input.layerCount)
      this.viaTransitionsChecked++
      if (!this.input.isViaValid(current.point, nextLayer, current.direction)) {
        this.viaTransitionsRejected++
        continue
      }
      const next = { ...current.point, layer: nextLayer }
      // This is a search-order cost, not the final route quality score. Keep it
      // small enough that a clear internal-layer corridor is explored before
      // tens of thousands of planar detours on a congested terminal layer.
      const cost = current.cost + 2
      const key = `${this.keyFor(next, current.direction)}:via-lead`
      if ((this.bestCosts.get(key) ?? Number.POSITIVE_INFINITY) <= cost)
        continue
      this.bestCosts.set(key, cost)
      this.pushQueue({
        stateKey: key,
        point: next,
        direction: current.direction,
        // The destination-side lead must earn its own straight-run clearance
        // before another bend or layer transition.
        straightRunLength: 0,
        viaLeadPending: true,
        cost,
        estimate: cost + HEURISTIC_WEIGHT * this.estimate(next),
        parent: current,
        sequence: this.nextSequence++,
      })
    }
  }
}
