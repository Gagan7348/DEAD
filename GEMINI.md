# PS168 — Gemini Rules

See `AGENTS.md` for full agent instructions. See `docs/PS168_MASTER_PROMPT.md` for the
authoritative system design.

## Quick Rules

1. Read `AGENTS.md` + `.agents/rules/` before every session.
2. Architecture (§4.2), repo skeleton (§8), and data contracts (§4.3) are **locked**.
3. Follow the build order in §12 — do not skip ahead.
4. Default to Floor tier (§10) when uncertain about scope.
5. Native Android/Kotlin only — no Expo/React Native.
6. `timestampNanos` = nanoseconds since boot, never wall-clock.
