# Gating a tunneled app with Cloudflare Access

A reusable playbook for putting **identity-based access** in front of any app this
machine serves through a Cloudflare Tunnel. This is the recommended hardening for
a public beta — it gates **every** path at Cloudflare's edge, which the Caddy
basic-auth gate can't (basic-auth breaks WebSockets).

## Mental model — three independent layers

| Layer | Question | Mechanism |
|-------|----------|-----------|
| **Tunnel** | Can anything reach the origin at all? | `cloudflared` dials *out*, so the machine has **no inbound ports**. The only way in is `Cloudflare edge → tunnel`. |
| **Cloudflare Access** | *Who* gets in? | Identity check at the edge before traffic reaches the machine. Covers all paths incl. `/api/token`, `/api/health`, `/rosbridge`, `/ws`, `/static`, mesh files. |
| **App auth** | *What* can they do once in? | JWT, `REGISTRATION_INVITE_CODE`, the terminal concurrency cap, `connect_to_qcar` admin-only. |

> **Golden rule:** Access only protects you if the origin is unreachable except
> through the proxied hostname. Never expose a port directly, and never add a
> DNS-only (grey-cloud) record for the app — either bypasses Access. Keep
> everything behind the one tunnel hostname.

## Prerequisites
- The app is reachable only via a Cloudflare Tunnel public hostname (e.g.
  `lad.example.com` → Caddy `:8088`). See [docs/DEPLOYMENT.md](../docs/DEPLOYMENT.md).
- A Cloudflare Zero Trust organization (this deployment already has one).

## Steps

1. **one.dash.cloudflare.com → Access → Applications → Add an application → Self-hosted.**
2. **Application configuration:**
   - *Application name:* anything (e.g. `L.A.D`).
   - *Session duration:* e.g. **24 hours** (how long before re-login).
   - *Public hostname:* the tunnel hostname (`lad.example.com`); leave the path
     blank to gate the whole app.
3. **Login method:** the zero-setup option is **One-time PIN** — testers enter
   their email and get a 6-digit code. No external IdP needed (Google/GitHub can
   be added later under Settings → Authentication).
4. **Add a policy** (the actual gate):
   - *Action:* **Allow**.
   - *Include* one of:
     - **Emails** → specific tester addresses (tightest), or
     - **Emails ending in** → `@your-domain` for a whole class.
   - Everyone not matching is blocked **at Cloudflare's edge** — the request
     never reaches the machine.
5. **Save.** Cloudflare issues a `CF_Authorization` cookie on login; browsers send
   it on same-origin requests **including WebSocket upgrades**, so the IDE
   terminal (`/ws`) and the simulator (`/rosbridge`) keep working with no app
   changes.

## Verify

From a logged-out client, every path should redirect to the Access login instead
of reaching the app:

```bash
curl -sS -o /dev/null -w "%{http_code} %{redirect_url}\n" https://lad.example.com/api/token/
# expect 302 -> <team>.cloudflareaccess.com  (without Access this returns 405 — reachable)
```

When `/api/token/`, `/api/health/`, and the mesh routes all redirect to Access
(not just `/static`), the public-by-design endpoints are gated too — the upgrade
over a basic-auth-only setup.

## Simplify the front door once Access is on

With Access enabled, the Caddy `basic_auth` block **and** the `lad_ros` cookie gate
become redundant — they exist only because basic-auth can't cover WebSockets,
which Access does natively. You can drop both, leaving Access as the single gate.
Keep `REGISTRATION_INVITE_CODE` as defense-in-depth.

## Future-use refinements
- **Free up to 50 users** — fine for any beta.
- **Service tokens** (Access → Service Auth) — for non-browser automation/CI that
  can't do an interactive login; they send `CF-Access-Client-Id/Secret` headers.
- **Audit log** — Zero Trust → Logs → Access shows every login; removing an email
  from the policy cuts that person off instantly (finer than rotating a shared
  password).
- **Per-path policies** — if a future app needs a genuinely public endpoint (e.g.
  a webhook), add a second Access application for just that path with an
  *Allow Everyone* (or IP-restricted) policy, rather than opening the whole host.

## When you can skip this
For a tiny, short-lived beta you're about to close, the existing stack
(basic-auth + `lad_ros` cookie gate + invite code + terminal cap) is adequate.
The value of Access is the repeatable pattern for next time:
**tunnel-only origin + Access-by-email + app-level auth.**
