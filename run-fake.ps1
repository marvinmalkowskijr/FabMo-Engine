# Start FabMo-Engine against the fake G2 board (see FAKE_G2.md).
# Not "Stop": Node writes warnings to stderr, which PowerShell 5.1 would treat as fatal.
# The engine needs Node 20 (Node 24 crashes on startup). Looked for in this order:
# $env:FABMO_NODE, a portable copy in a "tools" folder beside this repo, then PATH.
$portable = Join-Path $PSScriptRoot "..\tools\node-v20.20.2-win-x64\node.exe"
if ($env:FABMO_NODE) {
    $node = $env:FABMO_NODE
} elseif (Test-Path $portable) {
    $node = (Resolve-Path $portable).Path
} else {
    $onPath = Get-Command node -ErrorAction SilentlyContinue
    if ($onPath) { $node = $onPath.Source }
}

if (-not $node -or -not (Test-Path $node)) {
    throw "Node 20 not found. Set FABMO_NODE to the full path of a Node 20 node.exe."
}

# Point the engine at the fake board. The config only exists after a first run.
# Edited with Node, not PowerShell: PowerShell 5.1 adds a byte-order mark the engine can't parse.
& $node -e @'
const fs = require('fs');
const f = 'C:/fabmo/config/engine.json';
if (fs.existsSync(f)) {
    const j = JSON.parse(fs.readFileSync(f, 'utf8'));
    if (j.control_port_windows !== 'fake') {
        j.control_port_windows = 'fake';
        fs.writeFileSync(f, JSON.stringify(j, null, 4));
        console.log(`Set control_port_windows to fake in ${f}`);
    }
}
'@

Set-Location $PSScriptRoot
Write-Host "Dashboard:       http://localhost/"
Write-Host "Fake G2 panel:   http://127.0.0.1:8811/"
& $node --no-deprecation server.js --debug
