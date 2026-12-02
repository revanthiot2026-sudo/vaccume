// Voice commands. Speech-to-text is the browser's own Web Speech API (Chrome/Edge,
// needs localhost or https) - no library, no server, no key.
// ponytail: keyword matching, not NLU. Add phrases to RULES when someone says one it misses.

// First match wins, so the multi-word phrases sit above the single words they contain
// ("stop cleaning" before "stop", "go home" before "go").
const RULES = [
  [/\b(start|begin)\b.*\bclean/, 'clean'],
  [/\b(go|return|back)\b.*\b(home|dock|base|charg)/, 'home'],
  [/\b(dock|charge)\b/, 'home'],
  [/\b(stop|halt|pause|freeze|wait)\b/, 'stop'],
  [/\b(back|backward|backwards|reverse|retreat)\b/, 'backward'],
  [/\b(forward|forwards|ahead|straight|go)\b/, 'forward'],
  [/\b(left)\b/, 'left'],
  [/\b(right)\b/, 'right'],
];

export function parseCommand(text) {
  const t = String(text || '').toLowerCase();
  for (const [re, cmd] of RULES) if (re.test(t)) return cmd;
  return null;
}

const SR = globalThis.SpeechRecognition || globalThis.webkitSpeechRecognition;
export const supported = !!SR;

let rec = null, on = false, handler = () => {}, status = () => {};

// onCommand(cmd, heard) is called per recognised phrase; onStatus(state, text) for the UI.
export function setVoiceHandlers(onCommand, onStatus) { handler = onCommand; status = onStatus; }
export const listening = () => on;

export function toggleVoice() {
  if (!SR) return status('error', 'Voice needs Chrome or Edge');
  if (on) { on = false; rec?.stop(); return status('off', ''); }
  on = true;
  rec = new SR();
  rec.lang = 'en-US';
  rec.continuous = true;
  rec.interimResults = false;
  rec.onresult = (e) => {
    const heard = e.results[e.results.length - 1][0].transcript.trim();
    const cmd = parseCommand(heard);
    status('heard', heard);
    if (cmd) handler(cmd, heard);
  };
  rec.onerror = (e) => {
    if (e.error === 'not-allowed' || e.error === 'service-not-allowed') { on = false; status('error', 'Microphone permission denied'); }
  };
  // Chrome ends a continuous session after a silence; restart while the user wants it on.
  rec.onend = () => { if (on) try { rec.start(); } catch { /* already restarting */ } };
  rec.start();
  status('on', '');
}
