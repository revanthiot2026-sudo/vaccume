// How the app's schedule list becomes the six slots the robot keeps in flash.
// Pure and dependency-free so app/test.js can exercise it: the firmware stores only
// hour, minute and a weekday mask, never a date, so a wrong conversion here means
// the robot simply never fires and nothing anywhere reports an error.

// Weekday bitmask the firmware expects: bit0 = Sunday .. bit6 = Saturday.
// 0 means "every day", which is how Daily is stored.
export function schedToSlot(s) {
  const d = new Date(s.at);
  return {
    en: s.enabled === false ? 0 : 1,
    h: d.getHours(),
    m: d.getMinutes(),
    d: s.repeat === 'Daily' ? 0 : 1 << d.getDay(),
    o: s.repeat === 'Once' ? 1 : 0,
  };
}

// The robot has exactly this many slots in flash (SCHED_MAX in include/config.h).
export const SLOTS = 6;

// Stable, meaningful order: by time of day. Which six get pushed must not depend on
// the order Firestore happens to return documents in, and for a daily schedule the
// date attached to `at` is just whenever it was created, so only h:m is meaningful.
export const byTimeOfDay = (list) => {
  const key = (s) => { const d = new Date(s.at); return d.getHours() * 60 + d.getMinutes(); };
  return [...list].sort((a, b) => key(a) - key(b));
};
