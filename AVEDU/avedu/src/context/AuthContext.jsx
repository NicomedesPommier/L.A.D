// =============================================================
// FILE: src/context/AuthContext.jsx
// =============================================================
import React, { createContext, useContext, useMemo, useState, useCallback, useEffect } from "react";
import { API_BASE } from "../config";
import { startHeartbeat, stopHeartbeat } from "../services/analytics";
import { clearUserScopedStorage } from "../utils/userStorage";

const AuthContext = createContext();
export const useAuth = () => useContext(AuthContext);

// Dev-only logging. In a production build (npm run build) NODE_ENV is "production",
// so these calls are dead-code-eliminated — tokens, Authorization headers, and
// request/response bodies never reach the browser console for real users.
const DEBUG = process.env.NODE_ENV !== "production";
const dlog = (...args) => { if (DEBUG) console.log(...args); };

// Single-flight token refresh. Multiple concurrent 401s share one in-flight
// /token/refresh/ call instead of each firing their own. Module-level so
// apiFetch() (also module-level) and the provider can both reach it.
let refreshPromise = null;

export async function refreshAccessToken() {
  const refresh = localStorage.getItem("refresh");
  if (!refresh) return null;
  if (refreshPromise) return refreshPromise; // already refreshing → await the same call

  const apiRoot = API_BASE.replace(/\/$/, "");
  refreshPromise = (async () => {
    try {
      const res = await fetch(`${apiRoot}/token/refresh/`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ refresh }),
      });
      if (!res.ok) return null;
      const data = await res.json().catch(() => null);
      if (data?.access) {
        localStorage.setItem("token", data.access);
        return data.access;
      }
      return null;
    } catch {
      return null;
    } finally {
      refreshPromise = null;
    }
  })();

  return refreshPromise;
}

export default function AuthProvider({ children }) {
  const [token, setToken] = useState(() => localStorage.getItem("token") || null);
  const [user, setUser] = useState(() =>
    token ? { username: localStorage.getItem("username") || "user" } : null
  );
  const [loading, setLoading] = useState(false);

  // Normaliza base: sin slash final
  const apiRoot = API_BASE.replace(/\/$/, "");

  // Presence heartbeat: run while logged in so "online now" works (metrics).
  useEffect(() => {
    if (token) startHeartbeat();
    else stopHeartbeat();
    return () => stopHeartbeat();
  }, [token]);

  const saveSession = useCallback(({ access, refresh, username }) => {
    dlog("[Auth] saveSession access(head):", (access || "").slice(0, 20) + "...");
    dlog("[Auth] username:", username);
    localStorage.setItem("token", access);
    // Persist the refresh token so an expired access token can be silently
    // renewed (see refreshAccessToken / apiFetch) instead of leaving the user
    // "logged in" while every API call 401s.
    if (refresh) localStorage.setItem("refresh", refresh);
    if (username) localStorage.setItem("username", username);
    setToken(access);
    setUser({ username: username || "user" });
  }, []);

  const login = useCallback(
    async (username, password) => {
      setLoading(true);
      try {
        const loginUrl = `${apiRoot}/token/`; // típicamente => http://host/api/token/
        dlog("[Auth] login fetch ->", loginUrl);
        const res = await fetch(loginUrl, {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ username, password }),
        });

        dlog("[Auth] /token/ status:", res.status);
        if (!res.ok) {
          const text = await res.text().catch(() => "");
          dlog("[Auth] /token/ body:", text);
          throw new Error("Invalid credentials");
        }

        const data = await res.json(); // { access, refresh }
        dlog("[Auth] token(access) head:", (data?.access || "").slice(0, 20) + "...");
        saveSession({ access: data.access, refresh: data.refresh, username });
        return true;
      } finally {
        setLoading(false);
      }
    },
    [apiRoot, saveSession]
  );

  const logout = useCallback(() => {
    dlog("[Auth] logout()");
    const uname = localStorage.getItem("username");
    localStorage.removeItem("token");
    localStorage.removeItem("refresh");
    localStorage.removeItem("username");
    // Clear per-user cached state so a shared browser doesn't leak one user's
    // workspace/canvas/file-tree or XP to the next person to sign in.
    clearUserScopedStorage(uname);
    setToken(null);
    setUser(null);
  }, []);

  const register = useCallback(
    async ({ username, password, firstName, lastName, email, inviteCode }) => {
      setLoading(true);
      try {
        const registerUrl = `${apiRoot}/register/`; // típicamente => http://host/api/register/
        dlog("[Auth] register fetch ->", registerUrl);
        const res = await fetch(registerUrl, {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({
            username,
            password,
            first_name: firstName,
            last_name: lastName,
            email,
            invite_code: inviteCode,
          }),
        });

        if (!res.ok) {
          let detail = "No se pudo crear el usuario";
          try {
            const data = await res.json();
            if (typeof data === "string") detail = data;
            else if (data?.detail) detail = data.detail;
            else if (typeof data === "object") {
              detail = Object.entries(data)
                .map(([key, value]) => `${key}: ${Array.isArray(value) ? value.join(", ") : value}`)
                .join("\n");
            }
          } catch {
            /* ignore parse error */
          }
          throw new Error(detail);
        }

        await login(username, password);
        return true;
      } finally {
        setLoading(false);
      }
    },
    [apiRoot, login]
  );

  const value = useMemo(
    () => ({ token, user, login, logout, register, loading, refreshAccessToken }),
    [token, user, login, logout, register, loading]
  );

  return <AuthContext.Provider value={value}>{children}</AuthContext.Provider>;
}

// =============================================================
// Helper para fetch con token y logs
// =============================================================
export async function apiFetch(url, options = {}) {
  const t = localStorage.getItem("token");
  const headers = { ...(options.headers || {}), ...(t ? { Authorization: `Bearer ${t}` } : {}) };

  // 🔎 REQUEST (dev-only — never logs tokens/bodies in a production build)
  if (DEBUG) {
    dlog("[apiFetch] →", options.method || "GET", url);
    dlog("[apiFetch] headers:", {
      ...headers,
      Authorization: headers.Authorization ? headers.Authorization.slice(0, 30) + "..." : undefined,
    });
    if (options.body) {
      try {
        dlog(
          "[apiFetch] body:",
          typeof options.body === "string" ? options.body : JSON.stringify(options.body)
        );
      } catch {
        /* ignore */
      }
    }
  }

  let res = await fetch(url, { ...options, headers });

  // Refresh-on-401: if an authenticated call is rejected, try to silently renew
  // the access token once (single-flight) and replay the request. If the refresh
  // token is gone/invalid, clear the session and bounce to login so the user
  // isn't left in a zombie "logged in but every call fails" state.
  if (res.status === 401 && localStorage.getItem("refresh")) {
    const newToken = await refreshAccessToken();
    if (newToken) {
      const retryHeaders = { ...(options.headers || {}), Authorization: `Bearer ${newToken}` };
      res = await fetch(url, { ...options, headers: retryHeaders });
    } else {
      localStorage.removeItem("token");
      localStorage.removeItem("refresh");
      localStorage.removeItem("username");
      // Home ("/") is the login gate — there is no dedicated /login route.
      if (typeof window !== "undefined" && window.location) {
        window.location.assign("/");
      }
    }
  }

  // 🔎 RESPONSE (dev-only) — clone so we don't consume the stream
  if (DEBUG) {
    const clone = res.clone();
    let text = "";
    try {
      text = await clone.text();
    } catch {
      /* ignore */
    }
    dlog("[apiFetch] ←", res.status, res.statusText, url);
    if (text) {
      try {
        dlog("[apiFetch] JSON:", JSON.parse(text));
      } catch {
        dlog("[apiFetch] TEXT:", text.slice(0, 2000));
      }
    } else {
      dlog("[apiFetch] (empty body)");
    }
  }

  return res;
}
