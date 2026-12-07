// userStorage.js — per-user-scoped localStorage keys.
//
// Cached client state (workspace/canvas/file-tree, XP) is namespaced as
// `base:username` so one account's data doesn't leak to the next person to
// sign in on a shared browser. Register every scoped base in USER_SCOPED_BASES
// so logout() clears them all — a scoped key added without registering here
// would silently survive logout (the exact leak this module prevents).

export const WORKSPACE_CACHE_BASE = "ide_workspace_cache";
export const XP_BASE = "lad_xp";

// Every base that must be cleared on logout.
export const USER_SCOPED_BASES = [WORKSPACE_CACHE_BASE, XP_BASE];

// One logged-out fallback convention shared by all callers.
const ANON = "anon";

/** Resolve the username to scope by: explicit arg → stored session → anon. */
function scopedUsername(username) {
  return username || localStorage.getItem("username") || ANON;
}

/** Build the namespaced key for a base and (optional) username. */
export function userScopedKey(base, username) {
  return `${base}:${scopedUsername(username)}`;
}

/**
 * Clear every registered scoped key for a user, plus the anon fallback and the
 * legacy un-namespaced key, so no cached state survives logout. Pass the
 * username explicitly when the session may already be torn down.
 */
export function clearUserScopedStorage(username) {
  const uname = username || localStorage.getItem("username");
  for (const base of USER_SCOPED_BASES) {
    if (uname) localStorage.removeItem(`${base}:${uname}`);
    localStorage.removeItem(`${base}:${ANON}`);
    localStorage.removeItem(base); // legacy un-namespaced key
  }
}

/** True for the various browser spellings of "localStorage is full". */
function isQuotaExceeded(err) {
  return (
    !!err &&
    (err.name === "QuotaExceededError" ||
      err.name === "NS_ERROR_DOM_QUOTA_REACHED" ||
      err.code === 22 ||
      err.code === 1014)
  );
}

// Regenerable cache key prefixes — safe to drop to reclaim space because every
// one is rebuilt from the backend on demand. These are the biggest localStorage
// consumers (serialized file trees / canvas lists). Deliberately excludes user
// DATA such as `lad_custom_nodes`, which is authored client-side and must never
// be evicted. Kept central so any full-store write can free the heavy caches
// regardless of which module wrote them.
const EVICTABLE_CACHE_PREFIXES = [
  WORKSPACE_CACHE_BASE, // "ide_workspace_cache" (research IDE, user-scoped)
  "ros2_workspace_cache", // learning IDE file tree
  "canvas_list_cache", // canvas list (CanvasSelector)
];

/**
 * Remove every regenerable cache entry except `keepKey` to reclaim space.
 * Returns how many keys were removed.
 */
function evictRegenerableCaches(keepKey) {
  const toRemove = [];
  for (let i = 0; i < localStorage.length; i++) {
    const k = localStorage.key(i);
    if (!k || k === keepKey) continue;
    if (EVICTABLE_CACHE_PREFIXES.some((p) => k.startsWith(p))) {
      toRemove.push(k);
    }
  }
  toRemove.forEach((k) => localStorage.removeItem(k));
  return toRemove.length;
}

/**
 * localStorage.setItem that tolerates a full or unavailable store. Caching is
 * an optimization — it must never break the underlying action (e.g. creating a
 * file). On a quota error we evict other cached workspaces and retry once; if
 * the value still won't fit — or storage is unavailable entirely (private mode,
 * blocked storage) — we give up quietly and return false. Callers keep their
 * in-memory state, so a skipped cache write is invisible beyond slower reloads.
 * Returns true only when the value was actually stored.
 */
export function safeSetItem(key, value) {
  try {
    localStorage.setItem(key, value);
    return true;
  } catch (err) {
    if (isQuotaExceeded(err)) {
      if (evictRegenerableCaches(key) > 0) {
        try {
          localStorage.setItem(key, value);
          return true;
        } catch (retryErr) {
          if (!isQuotaExceeded(retryErr)) {
            console.warn("[storage] setItem failed after eviction:", retryErr);
          }
        }
      }
      console.warn(
        `[storage] localStorage full; skipping cache write for "${key}" ` +
          `(${value ? value.length : 0} chars). App state is unaffected.`
      );
    } else {
      // Storage disabled/blocked (private mode, cookie settings) — non-fatal.
      console.warn("[storage] localStorage unavailable; skipping cache write:", err);
    }
    return false;
  }
}
