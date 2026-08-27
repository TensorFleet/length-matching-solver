/**
 * Return the opposite longitudinal offset applied to each member of a paired
 * via transition. The offsets preserve the routed trace gap between the larger
 * via pads instead of placing both pads on one undersized transverse pitch.
 */
export const getCoupledViaHalfStagger = (input: {
  centerlineSpacing: number
  firstTraceWidth: number
  secondTraceWidth: number
  firstViaDiameter: number
  secondViaDiameter: number
}): number => {
  const edgeGap = Math.max(
    0,
    input.centerlineSpacing -
      input.firstTraceWidth / 2 -
      input.secondTraceWidth / 2,
  )
  const requiredViaCenterDistance =
    Math.max(
      input.firstViaDiameter / 2 + input.secondViaDiameter / 2 + edgeGap,
      input.firstViaDiameter / 2 +
        input.secondTraceWidth / 2 +
        Math.max(input.firstViaDiameter, input.secondTraceWidth),
      input.secondViaDiameter / 2 +
        input.firstTraceWidth / 2 +
        Math.max(input.secondViaDiameter, input.firstTraceWidth),
    ) + 0.05
  const longitudinalDistance = Math.sqrt(
    Math.max(
      0,
      requiredViaCenterDistance * requiredViaCenterDistance -
        input.centerlineSpacing * input.centerlineSpacing,
    ),
  )
  return longitudinalDistance / 2 + (longitudinalDistance > 0 ? 1e-4 : 0)
}
