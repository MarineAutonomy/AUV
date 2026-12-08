# MAV-GUI

Desktop and web-based interface for controlling and monitoring your AUV/ASV fleet from your PC. 
**Onboard layout:** This GUI expects the same repository layout as the [AUV](https://github.com/MarineAutonomy/AUV) software stack on the vehicle. Clone that repo on the AUV machine and keep the expected folder structure so paths and tooling match what the GUI assumes.

---

## Option A — Run from source (development)

Use this when you are developing or running the latest code from this repository.

### Requirements

- **Node.js** 18+ and **npm** (LTS recommended) for backend/frontend dev
- **Node.js** 22.12+ for **desktop packaging** (`MAV-GUI/desktop`, AppImage / `.deb` / `.exe`)
- Network path from your PC to the AUV computer (**SSH**)
- The **AUV** repository on the vehicle, arranged as that project documents

### Install

From the repository root:

```bash
cd backend && npm install
cd ../frontend && npm install
```

### Configuration

Edit the `backend/.env` and set the defaults for your configuration.

If you omit `backend/.env`, defaults from `backend/src/config.ts` are used.

| Variable | Description | Default |
|---|---|---|
| `JETSON_HOST` | AUV / Jetson hostname or IP | `192.168.194.10` (LAN; UI Wi‑Fi default is `192.168.1.164`) |
| `JETSON_USER` | SSH username | `timi` |
| `JETSON_PORT` | SSH port | `22` |
| `JETSON_AUV_DIR` | Path to the AUV repo on the vehicle | `/home/timi/AUV` |
| `DOCKER_CONTAINER` | Docker container name used for ROS/sensors | `auv` |
| `JETSON_PASSWORD` | SSH password (if not using keys) | — |
| `JETSON_PRIVATE_KEY` | Path to SSH private key on the machine running the GUI | — |
| `SSH_AUTH_SOCK` | SSH auth socket override | — |
| `BACKEND_PORT` | HTTP API / WebSocket port | `8000` |
| `FRONTEND_ORIGIN` | Allowed browser origin (CORS) | `http://localhost:5173` |

For frontend dev proxy (Vite), optionally add `frontend/.env`:

| Variable | Description | Default |
|---|---|---|
| `VITE_BACKEND_HOST` | Backend host for `/api` + `/ws` proxy | `localhost` |
| `VITE_BACKEND_PORT` | Backend port for `/api` + `/ws` proxy | `8000` |

You can also set connection details in the GUI **Connection** tab; those apply for the session and override `.env` defaults.

### Run

Use **two terminals** from the repository root:

```bash
# Terminal 1 — backend API
cd backend && npm run dev
```

```bash
# Terminal 2 — frontend (Vite)
cd frontend && npm run dev
```

Open **http://localhost:5173** in your browser. The dev server proxies API and WebSocket traffic to the backend (default port **8000**).

---

## Option B — Install the desktop app (releases)

Use this when you want a packaged app without installing Node or cloning the repository for daily use.

### Build desktop installers (from source)

Desktop packaging needs **Node 22.12+** (Electron 43). If you use `nvm`:

```bash
cd MAV-GUI/desktop
nvm install    # reads .nvmrc (22)
nvm use
npm install
npm run linux      # Linux: AppImage + .deb + ./mav-gui launcher
npm run win        # Windows
```

---

Use releases when you want a packaged app without building locally. Installers are published from the **[AUV repository Releases](https://github.com/MarineAutonomy/AUV/releases)** (not a separate MAV-GUI repo).

1. Open the **[AUV Releases](https://github.com/MarineAutonomy/AUV/releases)** page.
2. Download the artifact for your system (`mav-gui-<version>.deb` / AppImage / `.exe`):
   - **Linux (any Ubuntu PC — recommended):** run the **`mav-gui`** launcher next to the AppImage (no FUSE required):
     ```bash
     chmod +x mav-gui mav-gui-*.AppImage
     ./mav-gui
     ```
     Or install the **`.deb`**: `sudo apt install ./mav-gui-*.deb` then open **MAV GUI** from the app menu.
   - **Linux (portable AppImage only):** needs working FUSE (`/dev/fuse`). Prefer `./mav-gui` if you see “Cannot mount AppImage”.
   - **Windows:** run the installer (`.exe`) and start **MAV GUI** from the Start menu or desktop shortcut.

   On first launch the app may show **Setting up ground station…** (Docker image for the PC acoustic modem). You do not need to clone anything. Packaged builds also check AUV Releases for a newer GUI and can offer **Update available**.

### Cutting a GUI release

1. Bump `MAV-GUI/desktop/package.json` `"version"` (e.g. `1.0.1`).
2. Commit on AUV, tag `v1.0.1`, push the tag.
3. The `mav-gui-release` GitHub Action builds and attaches installers to that AUV release.

Requirements are the same in practice: SSH reachability to the AUV and the onboard **AUV** repo layout on the vehicle.

---

