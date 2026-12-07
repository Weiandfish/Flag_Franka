#!/bin/bash
set -euo pipefail
umask 077
root="$(cd "$(dirname "$0")" && pwd -P)"
support="$HOME/Library/Application Support/FrankaControlPanel"
app="$support/Franka控制台.app"
mkdir -p "$app/Contents/MacOS" "$HOME/.ssh/franka-panel"
config="$HOME/.ssh/franka-panel/config"
if [[ ! -e "$config" ]]; then
    cat > "$config" <<'CONFIG'
Host *
    ControlMaster auto
    ControlPath ~/.ssh/franka-panel/socket-%C
    ControlPersist 180
    NumberOfPasswordPrompts 1
Include ~/.ssh/config
CONFIG
fi
plist="$app/Contents/Info.plist"
rebuild=0
if [[ ! -f "$plist" || "$root" != "$(/usr/libexec/PlistBuddy -c 'Print FrankaProjectRoot' "$plist" 2>/dev/null || true)" ]]; then
    rebuild=1
    cat > "$plist" <<'PLIST'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
<key>CFBundleExecutable</key><string>FrankaPanel</string>
<key>CFBundleIdentifier</key><string>local.franka.control-panel</string>
<key>CFBundleName</key><string>Franka 控制台</string>
<key>CFBundlePackageType</key><string>APPL</string>
<key>CFBundleVersion</key><string>1</string>
<key>NSHighResolutionCapable</key><true/>
</dict></plist>
PLIST
    /usr/bin/plutil -insert FrankaProjectRoot -string "$root" "$plist"
fi
binary="$app/Contents/MacOS/FrankaPanel"
sources=("$root"/panel/*.swift)
for source in "${sources[@]}"; do
    if [[ ! -x "$binary" || "$source" -nt "$binary" ]]; then rebuild=1; fi
done
if [[ -r "$root/.franka-host" ]]; then
    IFS= read -r host < "$root/.franka-host"
    /usr/bin/plutil -replace FrankaDefaultHost -string "$host" "$plist"
fi
if [[ $rebuild == 1 ]]; then
    /usr/bin/swiftc -parse-as-library -O "${sources[@]}" -o "$binary.new"
    mv -f "$binary.new" "$binary"
fi
/usr/bin/open "$app"
