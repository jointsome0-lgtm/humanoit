// A request updates the brain, never the physical state. null means continue.
// Reject impossible depths at this layer rather than count a silent clamp.
export function send(s, request) {
  if (request === null) return
  if (!s.brain || s.failed) throw Error('No current control')
  if (typeof request !== 'object' ||
      !Object.hasOwn(request,'lowerMM') || Reflect.ownKeys(request).length !== 1) {
    throw TypeError('Only {lowerMM} accepted')
  }
  const depth = request.lowerMM
  if (!Number.isFinite(depth) || depth < 0 || depth > 220*s.body.fit.leg) {
    throw RangeError('Outside the current squat model')
  }
  s.brain.goal = {drop: depth/1000}
  return depth
}
