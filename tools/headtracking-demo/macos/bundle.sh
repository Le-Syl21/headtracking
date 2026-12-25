#!/usr/bin/env bash
# bundle.sh PROGRAM VERSION FOLDER
# Makes "FOLDER/Headtracking Demo.app" around the demo. It is not signed.
#
# An application rather than a bare program: macOS shows its whole name and our
# own sentence when it asks for a permission (a bare program is cut to 15
# letters, "headtracking-de"), and remembers the answer for the demo rather than
# for the Terminal.
set -euo pipefail
program=$1 version=$2 app="$3/Headtracking Demo.app"
here=$(cd "$(dirname "$0")" && pwd)

minos=$(otool -l "$program" | awk '/LC_BUILD_VERSION/{b=1} b && $1=="minos"{print $2; exit}')
[ -n "$minos" ] || { echo "$program does not say which macOS it needs" >&2; exit 1; }

rm -rf "$app"
mkdir -p "$app/Contents/MacOS" "$app/Contents/Resources"
cp "$program" "$app/Contents/MacOS/headtracking-demo"
chmod +x "$app/Contents/MacOS/headtracking-demo"
cp -R "$here/icon.icns" "$here/en.lproj" "$here/fr.lproj" "$app/Contents/Resources/"
sed -e "s/@VERSION@/$version/g" -e "s/@MACOS_MIN@/$minos/g" "$here/Info.plist" > "$app/Contents/Info.plist"
plutil -lint "$app/Contents/Info.plist" "$app"/Contents/Resources/*.lproj/InfoPlist.strings
echo "$app: version $version, macOS $minos or later"
