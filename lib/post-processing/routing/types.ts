import type { Point } from "../model/internal-types"

export type CoupledPathPoint = Point & { layer: string }

export type CompositeGridConfig = {
  innerGridStep: number
  outerGridStep: number
  outerPerimeterWidth: number
}

export type CoupledPathSearchInput = {
  start: CoupledPathPoint
  end: CoupledPathPoint
  bounds: { minX: number; maxX: number; minY: number; maxY: number }
  layerCount: number
  grid: CompositeGridConfig
  /** Required travel direction of the first planar segment away from the pair start. */
  preferredStartDirection?: Point
  /** Preferred travel direction of the final planar segment into the pair end. */
  preferredEndDirection?: Point
  /**
   * Existing tscircuit route geometry used only to bias search order. Copper is
   * still regenerated and must pass every geometry/clearance gate.
   */
  preferredCorridors?: Point[][]
  /** Optional per-attempt cap used for speculative search-order hints. */
  maximumExploredStates?: number
  /**
   * Minimum straight center-spine travel between two bends.  This prevents a
   * grid-valid but physically impossible close hairpin whose offset members
   * cross each other.
   */
  minimumStraightRunBetweenTurns?: number
  /** Maximum change in center-spine heading at one grid station. */
  maximumTurnDegrees?: number
  /** Required straight center-spine lead on each side of a via transition. */
  minimumStraightRunAtVia?: number
  /** Reject a complete spine whose fully emitted pair copper is invalid. */
  isCompletePathValid?: (path: CoupledPathPoint[]) => {
    valid: boolean
    diagnostics?: string[]
  }
  isEdgeValid: (start: CoupledPathPoint, end: CoupledPathPoint) => boolean
  isViaValid: (
    point: CoupledPathPoint,
    toLayer: string,
    direction: Point,
  ) => boolean
}
