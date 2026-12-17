const { contextBridge, ipcRenderer } = require("electron");

let closeListener = null;
let pendingClose = false;
let pendingTimer = null;

function deliverClose() {
  if (typeof closeListener === "function") {
    pendingClose = false;
    if (pendingTimer) {
      clearTimeout(pendingTimer);
      pendingTimer = null;
    }
    closeListener();
    return;
  }
  pendingClose = true;
  if (pendingTimer) clearTimeout(pendingTimer);
  // Renderer never became ready — allow the window to close.
  pendingTimer = setTimeout(() => {
    pendingTimer = null;
    if (pendingClose) ipcRenderer.send("app-close-allow");
  }, 8000);
}

ipcRenderer.on("app-close-requested", () => {
  ipcRenderer.send("app-close-held");
  deliverClose();
});

contextBridge.exposeInMainWorld("mavGuiDesktop", {
  onCloseRequested(cb) {
    closeListener = cb;
    if (pendingClose) deliverClose();
    return () => {
      if (closeListener === cb) closeListener = null;
    };
  },
  holdClose() {
    ipcRenderer.send("app-close-held");
  },
  allowClose() {
    ipcRenderer.send("app-close-allow");
  },
});
