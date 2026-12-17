const { app, BrowserWindow, Menu, ipcMain } = require("electron");
const path = require("path");
const http = require("http");
const net = require("net");
const { spawn } = require("child_process");

// Linux: set MAV_GUI_DISABLE_GPU=1 only if the window is blank on your GPU/driver.
// Default stays accelerated — software rendering makes PWM bars feel laggy.
if (process.platform === "linux" && process.env.MAV_GUI_DISABLE_GPU === "1") {
  app.disableHardwareAcceleration();
}

if (process.env.MAV_GUI_OZONE_X11 === "1" || process.env.AUV_GUI_OZONE_X11 === "1") {
  app.commandLine.appendSwitch("ozone-platform", "x11");
}

let mainWindow = null;
let backendProcess = null;
let allowWindowClose = false;
let closeHoldTimer = null;

const DEFAULT_BACKEND_PORT = Number(process.env.BACKEND_PORT || 8000);
let backendPort = DEFAULT_BACKEND_PORT;
let guiUrl = `http://127.0.0.1:${backendPort}`;

function backendPaths() {
  const isDev = !app.isPackaged;
  if (isDev) {
    return {
      cwd: path.join(__dirname, "../backend"),
      staticDir: path.join(__dirname, "../frontend/dist"),
      entry: path.join(__dirname, "../backend/dist/index.js"),
    };
  }
  const res = process.resourcesPath;
  return {
    cwd: path.join(res, "backend"),
    staticDir: path.join(res, "frontend-dist"),
    entry: path.join(res, "backend/dist/index.js"),
  };
}

function waitForHttp(url, timeoutMs, intervalMs) {
  return new Promise((resolve, reject) => {
    const deadline = Date.now() + timeoutMs;
    const tryOnce = () => {
      const u = new URL(url);
      const reqPath = u.pathname && u.pathname !== "" ? u.pathname : "/";
      const req = http.request(
        { hostname: u.hostname, port: u.port, path: reqPath, method: "GET", timeout: 2000 },
        (res) => {
          res.resume();
          resolve();
        }
      );
      req.on("error", () => {
        if (Date.now() > deadline) {
          reject(new Error(`Server did not respond at ${url} within ${timeoutMs}ms`));
          return;
        }
        setTimeout(tryOnce, intervalMs);
      });
      req.on("timeout", () => {
        req.destroy();
        if (Date.now() > deadline) {
          reject(new Error(`Server did not respond at ${url} within ${timeoutMs}ms`));
          return;
        }
        setTimeout(tryOnce, intervalMs);
      });
      req.end();
    };
    tryOnce();
  });
}

function findAvailablePort(preferredPort) {
  return new Promise((resolve, reject) => {
    const server = net.createServer();
    server.unref();
    server.on("error", (err) => {
      if (preferredPort !== 0 && err && err.code === "EADDRINUSE") {
        const fallback = net.createServer();
        fallback.unref();
        fallback.on("error", reject);
        fallback.listen(0, "127.0.0.1", () => {
          const address = fallback.address();
          const port = address && typeof address === "object" ? address.port : null;
          fallback.close(() => {
            if (port == null) reject(new Error("Could not allocate fallback backend port"));
            else resolve(port);
          });
        });
        return;
      }
      reject(err);
    });
    server.listen(preferredPort, "127.0.0.1", () => {
      const address = server.address();
      const port = address && typeof address === "object" ? address.port : null;
      server.close(() => {
        if (port == null) reject(new Error("Could not determine backend port"));
        else resolve(port);
      });
    });
  });
}

function startBackend() {
  const { cwd, staticDir, entry } = backendPaths();
  const fs = require("fs");
  if (!fs.existsSync(entry)) {
    console.error("Backend entry missing:", entry);
    return;
  }
  const resourcesPath = app.isPackaged ? process.resourcesPath : path.join(__dirname, "..");

  backendProcess = spawn(process.execPath, [entry], {
    cwd,
    env: {
      ...process.env,
      ELECTRON_RUN_AS_NODE: "1",
      MAV_GUI_STATIC: staticDir,
      AUV_GUI_STATIC: staticDir,
      MAV_GUI_RESOURCES: resourcesPath,
      GROUND_STATION_BUNDLE: app.isPackaged
        ? path.join(resourcesPath, "ground_station")
        : path.join(__dirname, "../../ground_station"),
      FRONTEND_ORIGIN: guiUrl,
      BACKEND_PORT: String(backendPort),
      // Packaged update check (AUV GitHub Releases). Dev runs leave these unset.
      MAV_GUI_APP_VERSION: app.getVersion(),
      MAV_GUI_PACKAGED: app.isPackaged ? "1" : "0",
      MAV_GUI_UPDATE_OWNER: process.env.MAV_GUI_UPDATE_OWNER || "MarineAutonomy",
      MAV_GUI_UPDATE_REPO: process.env.MAV_GUI_UPDATE_REPO || "AUV",
    },
    stdio: "inherit",
  });
  backendProcess.on("error", (e) => {
    console.error("backend spawn error", e);
  });
  backendProcess.on("exit", (code) => {
    console.log("backend exited", code);
  });
}

function appIconPath() {
  const packaged = path.join(process.resourcesPath || "", "icon.png");
  const dev = path.join(__dirname, "build", "icon.png");
  const fs = require("fs");
  if (app.isPackaged && fs.existsSync(packaged)) return packaged;
  if (fs.existsSync(dev)) return dev;
  return undefined;
}

function createWindow() {
  const icon = appIconPath();
  mainWindow = new BrowserWindow({
    width: 1280,
    height: 800,
    ...(icon ? { icon } : {}),
    webPreferences: {
      nodeIntegration: false,
      contextIsolation: true,
      preload: path.join(__dirname, "preload.cjs"),
      // Some Linux setups fail to paint the renderer with sandbox on.
      sandbox: false,
    },
  });

  mainWindow.on("close", (event) => {
    if (allowWindowClose) return;
    event.preventDefault();
    if (closeHoldTimer) {
      clearTimeout(closeHoldTimer);
      closeHoldTimer = null;
    }
    // If the renderer never acknowledges the close request, do not trap the window.
    closeHoldTimer = setTimeout(() => {
      closeHoldTimer = null;
      allowWindowClose = true;
      if (mainWindow && !mainWindow.isDestroyed()) mainWindow.close();
    }, 8000);
    try {
      mainWindow.webContents.send("app-close-requested");
    } catch {
      allowWindowClose = true;
      mainWindow.close();
    }
  });

  mainWindow.webContents.on("did-fail-load", (_event, errorCode, errorDescription, validatedURL) => {
    console.error("[gui] did-fail-load", { errorCode, errorDescription, validatedURL });
  });
  mainWindow.webContents.on("console-message", (_event, level, message) => {
    if (process.env.MAV_GUI_DEBUG === "1" || process.env.AUV_GUI_DEBUG === "1") {
      console.log("[renderer]", message);
      return;
    }
    if (level >= 2) console.error("[renderer]", message);
  });

  if (process.env.MAV_GUI_DEBUG === "1" || process.env.AUV_GUI_DEBUG === "1") {
    mainWindow.webContents.openDevTools({ mode: "detach" });
  }

  waitForHttp(guiUrl, 60000, 300)
    .then(() => mainWindow.loadURL(guiUrl))
    .catch((err) => {
      console.error(err);
      mainWindow.loadURL("data:text/plain," + encodeURIComponent(String(err)));
    });
}

app.whenReady().then(async () => {
  // Electron’s default File / Edit / View / … menu; hide so only the web UI shows.
  Menu.setApplicationMenu(null);
  backendPort = await findAvailablePort(DEFAULT_BACKEND_PORT);
  guiUrl = `http://127.0.0.1:${backendPort}`;
  startBackend();
  createWindow();
});

app.on("window-all-closed", () => {
  if (process.platform !== "darwin") {
    app.quit();
  }
});

ipcMain.on("app-close-held", () => {
  if (closeHoldTimer) {
    clearTimeout(closeHoldTimer);
    closeHoldTimer = null;
  }
});

ipcMain.on("app-close-allow", () => {
  if (closeHoldTimer) {
    clearTimeout(closeHoldTimer);
    closeHoldTimer = null;
  }
  allowWindowClose = true;
  if (mainWindow && !mainWindow.isDestroyed()) mainWindow.close();
});

app.on("before-quit", () => {
  if (backendProcess && !backendProcess.killed) {
    backendProcess.kill("SIGTERM");
  }
});
