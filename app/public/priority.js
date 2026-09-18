// Cleaning-priority scoring: the four factors from the project spec.
// Camera dirt 40% | predicted dirt 30% | lifestyle usage 20% | time since last clean 10%.
export function priorityScore({ dirtLevel = 0, predictedDirt = 0, lifestyleUsage = 0, hoursSinceClean = 24 }) {
  const clamp = (n) => Math.min(100, Math.max(0, Number(n) || 0));
  const recency = Math.min(Math.max(hoursSinceClean, 0) / 24, 1) * 100;
  return Math.round(0.4 * clamp(dirtLevel) + 0.3 * clamp(predictedDirt) + 0.2 * clamp(lifestyleUsage) + 0.1 * recency);
}

export const priorityLabel = (s) => (s >= 70 ? 'HIGH' : s >= 45 ? 'MEDIUM' : 'LOW');

export const sortByPriority = (rooms) =>
  rooms
    .map((r) => ({ ...r, score: priorityScore(r) }))
    .sort((a, b) => b.score - a.score);
