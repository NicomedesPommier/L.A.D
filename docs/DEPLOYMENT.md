# Publishing L.A.D outside a local network

The default settings of L.A.D are intended for a trusted classroom network. This guide
describes the supported setup for internet access: a single reverse proxy as the only
public entry point, behind a tunnel that provides HTTPS.

Read the [exposed surfaces](#exposed-surfaces) first. Publish L.A.D only for users who
can be trusted with a shell in the ROS container.

## Exposed surfaces

| Surface | Access it gives |
|---|---|
| WebSocket terminal (`/ws/terminal/...`) | Every signed-in user gets a bash shell in the **shared** ROS container. Workspaces are separated by ROS namespace, not by the operating system. |
| Registration (`/api/register/`) | Open by default. Anyone can create an account and then open a terminal. |
| rosbridge (port 9090) | No authentication. Any client that reaches it can read and publish any ROS topic. |
| Static files (7000), camera streams (8080) | No authentication. |
| Development settings | `DEBUG=true`, any host accepted, and a secret key that is public in this repository. |
| QCar workspaces | The server opens SSH connections to the IP entered by a user. |

## Setup overview

```
browser ─https─► tunnel edge ─► tunnel client ─http─► Caddy :8088 (deploy/Caddyfile)
                                                        ├─ /                  built frontend
                                                        ├─ /api /admin /ws    Django :8000
                                                        ├─ /rosbridge         rosbridge :9090
                                                        ├─ /ros-static        static files :7000
                                                        └─ /wvs               camera streams :8080
```

Only the Caddy port is connected to the tunnel. Ports 8000, 9090, 7000 and 8080 stay private.

Caddy requires one shared password (`basic_auth`) for the pages. This password does not
cover the API or the WebSockets, because the API uses the `Authorization` header for its
own tokens and browsers cannot send a password with a WebSocket. For this reason:

- `/api` and `/ws` are protected by L.A.D's own sign-in (and the invite code for
  registration).
- `/rosbridge`, `/ros-static` and `/wvs` require a cookie (`lad_ros`) that Caddy sets
  after the shared password is accepted.

For per-person access control instead of a shared password, see
[deploy/CLOUDFLARE_ACCESS.md](../deploy/CLOUDFLARE_ACCESS.md).

## One-time setup

1. **Backend settings.** Copy the template and edit it:

   ```bash
   cp LAD/lad/.env.example LAD/lad/.env
   ```

   ```
   DJANGO_SECRET_KEY=<a new random key>
   DJANGO_DEBUG=false
   DJANGO_ALLOWED_HOSTS=lad.example.com
   DJANGO_EXTRA_ORIGINS=https://lad.example.com
   REGISTRATION_INVITE_CODE=<invite code for your users>
   QCAR_WORKSPACES=off
   ```

   Generate the key with:

   ```bash
   python -c "from django.core.management.utils import get_random_secret_key; print(get_random_secret_key())"
   ```

   With `DJANGO_DEBUG=false` the backend refuses to start if the key is missing or is the
   development one, or if the allowed hosts are missing or `*`.

   Keep `QCAR_WORKSPACES=off` unless a physical car is on the host's network and the
   users are allowed to use it (`staff` restricts it to staff accounts).

2. **Proxy password.** Create a hash and paste it into `deploy/Caddyfile` in place of
   `REPLACE_WITH_BCRYPT_HASH`:

   ```bash
   caddy hash-password --plaintext '<the shared password>'
   ```

3. **Tunnel.** Point the public host name of the tunnel (for example `lad.example.com`) to
   `http://localhost:8088`. With Cloudflare: Zero Trust dashboard → Networks → Tunnels →
   your tunnel → Public Hostname.

4. **Private ports.** In `qcar_docker/docker-compose.yml`, bind the container's ports to
   the host only, so they are not reachable from the network:

   ```yaml
   ports:
     - "127.0.0.1:9090:9090"
     - "127.0.0.1:7000:7000"
     - "127.0.0.1:8080:8080"
   ```

## Start the services

```bash
# 1. ROS 2 container
cd qcar_docker && docker compose up -d && cd ..

# 2. Backend in production mode (reads LAD/lad/.env)
cd LAD/lad && source ../.venv/bin/activate
python manage.py migrate
python manage.py runserver 0.0.0.0:8000 &
cd ../..

# 3. Frontend build for the proxy (again only when the frontend changes)
./scripts/build-prod.sh

# 4. Proxy, from the repository root
LAD_ROS_COOKIE="$(openssl rand -hex 24)" caddy run --config deploy/Caddyfile &

# 5. Tunnel
cloudflared tunnel run <your tunnel name>
```

Notes:

- Use `./scripts/build-prod.sh` instead of `npm run build`. It builds the frontend in
  same-origin mode (all requests go through the host of the page) and fails if the
  result still points to port 8000. With a standard build the terminal and the
  simulator cannot connect behind the proxy.
- If port 8000 is in use on the host, start Django on another port and set
  `LAD_BACKEND_PORT` to it before starting Caddy.
- The `lad_ros` cookie is marked `Secure`, so test through the tunnel's `https` address,
  not `http://localhost:8088`.
- Do not serve the development servers (`npm start`) through a tunnel.

## Verification

- The page asks for the shared password, and loads after it.
- Signing in and registering (with the invite code) work.
- The IDE terminal opens a shell.
- The simulator connects and the car moves.
- A browser without the password gets a 401 response.

## Known limits

- **Shared shell.** All terminals run in the same container. This is suitable for a known
  group. For unknown users, use one disposable container per user, without access to the
  local network.
- **Django admin without styles.** With `DJANGO_DEBUG=false` the development server does
  not serve the admin's static files. Use the admin from the local network, or run
  `python manage.py collectstatic` and serve the result.
- **Capacity.** One backend process with SQLite supports about 15 to 25 concurrent students.
  For more, run several ASGI workers (gunicorn with uvicorn workers) on Postgres; the
  terminal counter and the channel layer then need a shared store (Redis). Measurements
  in [LOAD_TESTING.md](LOAD_TESTING.md); host protection in
  [deploy/RESOURCE_LIMITS.md](../deploy/RESOURCE_LIMITS.md).
- **Token in the terminal address.** The terminal's WebSocket carries the sign-in token in
  its address, so it can appear in proxy logs. Always use HTTPS.

## Checklist

- [ ] `LAD/lad/.env` has a new `DJANGO_SECRET_KEY`, `DJANGO_DEBUG=false` and exact host names.
- [ ] `REGISTRATION_INVITE_CODE` is set.
- [ ] `QCAR_WORKSPACES` is `off` or `staff`, unless users are allowed to use a car.
- [ ] Only the proxy port is connected to the tunnel; 8000, 9090, 7000 and 8080 are private.
- [ ] The frontend was built with `./scripts/build-prod.sh`.
- [ ] `LAD_ROS_COOKIE` is a random value.
- [ ] On Linux, the Docker socket is not world-writable (`ls -l /var/run/docker.sock`).
