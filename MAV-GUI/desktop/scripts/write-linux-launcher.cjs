#!/usr/bin/env node
/**
 * After electron-builder: write a Ubuntu-friendly launcher next to the AppImage.
 * AppImages need FUSE (/dev/fuse); many PCs lack it. EXTRACT_AND_RUN needs no FUSE.
 */
const fs = require("fs");
const path = require("path");

const outDir = path.join(__dirname, "..", "dist-electron");
const version = require("../package.json").version;
const appImageName = `mav-gui-${version}.AppImage`;
const appImagePath = path.join(outDir, appImageName);

if (!fs.existsSync(appImagePath)) {
  console.warn(`[write-linux-launcher] skip: ${appImageName} not found in dist-electron/`);
  process.exit(0);
}

const launcher = `#!/usr/bin/env bash
# MAV GUI — run on any Ubuntu PC without FUSE.
# Usage: ./mav-gui
set -euo pipefail
HERE="$(cd "$(dirname "\${BASH_SOURCE[0]}")" && pwd)"
APPIMAGE="\$HERE/${appImageName}"
if [[ ! -x "\$APPIMAGE" ]]; then
  echo "ERROR: missing \$APPIMAGE" >&2
  exit 1
fi
# Avoid "Cannot mount AppImage / check your FUSE setup" on machines without /dev/fuse.
export APPIMAGE_EXTRACT_AND_RUN=1
exec "\$APPIMAGE" "\$@"
`;

const launcherPath = path.join(outDir, "mav-gui");
fs.writeFileSync(launcherPath, launcher, { mode: 0o755 });
fs.chmodSync(launcherPath, 0o755);
console.log(`[write-linux-launcher] wrote ${launcherPath} (APPIMAGE_EXTRACT_AND_RUN=1)`);

const readme = `# MAV GUI — Linux

## Recommended (any Ubuntu PC)

\`\`\`bash
chmod +x mav-gui ${appImageName}
./mav-gui
\`\`\`

\`mav-gui\` is a small launcher that runs the AppImage **without FUSE**
(so it works even when \`/dev/fuse\` is missing).

## Or install the .deb

\`\`\`bash
sudo apt install ./mav-gui-${version}.deb
# then open "MAV GUI" from the app menu, or:
mav-gui
\`\`\`

## Direct AppImage (needs FUSE)

\`\`\`bash
./${appImageName}
\`\`\`

If you see \`Cannot mount AppImage\` / \`fuse: device not found\`, use \`./mav-gui\` instead.
`;

fs.writeFileSync(path.join(outDir, "LINUX-README.txt"), readme);
console.log(`[write-linux-launcher] wrote LINUX-README.txt`);
