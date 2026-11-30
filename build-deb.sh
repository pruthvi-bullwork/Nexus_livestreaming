#!/usr/bin/env bash
# Build bullwork-livestream_<version>_all.deb
#
#   ./build-deb.sh            # version from VERSION below
#   ./build-deb.sh 1.2.0      # or pass one
#
# Architecture is "all": the agent is Python and the encode is done by
# GStreamer, so nothing here is compiled for a particular CPU.
#
# Supervisor configuration is deliberately NOT in this package. Supervisor
# belongs to the platform, and a program definition installed from here would
# fight whatever the platform already has. Point the platform's program at
# /usr/bin/bullwork-livestream instead.
set -euo pipefail
cd "$(dirname "$0")"

PKG=bullwork-livestream
VERSION="${1:-1.0.0}"
BUILD="$(mktemp -d)"
trap 'rm -rf "$BUILD"' EXIT

for f in vehicle_agent.py bullwork-livestream fleet.env; do
  [ -f "$f" ] || { echo "missing: $f"; exit 1; }
done

# A token committed by accident would ship to every vehicle and sit in the
# package forever. Cheaper to check here than to find out later.
if grep -qE "^PROVISION_TOKEN=.+" fleet.env; then
  echo "fleet.env has PROVISION_TOKEN filled in."
  echo "It is set per vehicle at install time, not shipped in the package."
  exit 1
fi

install -d "$BUILD/DEBIAN" \
          "$BUILD/opt/$PKG" \
          "$BUILD/usr/bin" \
          "$BUILD/etc/$PKG"

install -m 644 vehicle_agent.py    "$BUILD/opt/$PKG/vehicle_agent.py"
install -m 755 bullwork-livestream "$BUILD/usr/bin/$PKG"
install -m 644 fleet.env           "$BUILD/etc/$PKG/fleet.env"

cat > "$BUILD/DEBIAN/control" <<EOF
Package: $PKG
Version: $VERSION
Section: video
Priority: optional
Architecture: all
Maintainer: Bullwork Mobility <engineering@bullworkmobility.com>
Depends: python3, python3-gi, python3-requests,
 gstreamer1.0-plugins-base, gstreamer1.0-plugins-good,
 gstreamer1.0-plugins-bad, gstreamer1.0-nice,
 gir1.2-gst-plugins-bad-1.0
Recommends: gstreamer1.0-plugins-ugly, python3-paho-mqtt
Description: Vehicle camera livestream agent
 Publishes the vehicle's camera to the fleet streaming server over WHIP.
 Runs continuously and idles until commanded on /livestream_control; it does
 not need to be started and stopped to control a stream.
 .
 gstreamer1.0-nice supplies nicesrc, without which webrtcbin fails with a caps
 error that says nothing about ICE. gir1.2-gst-plugins-bad-1.0 is the Python
 binding and is separate from the plugin itself.
 .
 Hardware H.264 encoding uses nvv4l2h264enc from JetPack, which cannot be
 expressed as a dependency. Without it the agent falls back to software
 encoding, which works but costs noticeably more CPU.
EOF

# Keep an edited fleet.env across upgrades — it holds the per-vehicle token.
cat > "$BUILD/DEBIAN/conffiles" <<EOF
/etc/$PKG/fleet.env
EOF

cat > "$BUILD/DEBIAN/postinst" <<'EOF'
#!/bin/sh
set -e
PKG=bullwork-livestream

if ! grep -qE "^PROVISION_TOKEN=.+" "/etc/$PKG/fleet.env" 2>/dev/null; then
  cat <<'MSG'

bullwork-livestream installed. One value is still needed before it can run:

  PROVISION_TOKEN   lets this vehicle ask the server for its publish URL

Put it with the vehicle's other credentials, where it belongs:

  echo 'PROVISION_TOKEN=<token>' >> /home/bullwork/.env_vars

The launcher reads that file after /etc/bullwork-livestream/fleet.env, so a
value there wins and the package never has to carry one.

Then point the platform's supervisor program at /usr/bin/bullwork-livestream.
This package installs no supervisor configuration of its own.

MSG
fi

# Tell the operator what the vehicle cannot do before they find out mid-shift.
if ! gst-inspect-1.0 nvv4l2h264enc >/dev/null 2>&1; then
  echo "note: nvv4l2h264enc not found — software encoding will be used."
  echo "      On a Jetson this usually means the JetPack GStreamer packages"
  echo "      are missing: apt install nvidia-l4t-gstreamer"
fi
if ! gst-inspect-1.0 nicesrc >/dev/null 2>&1; then
  echo "warning: nicesrc not found. webrtcbin cannot gather ICE candidates"
  echo "         and every publish will fail. apt install gstreamer1.0-nice"
fi
exit 0
EOF

cat > "$BUILD/DEBIAN/prerm" <<'EOF'
#!/bin/sh
set -e
# Supervisor is the platform's, so stopping the program is the platform's job.
# Removing this package only takes the files away.
exit 0
EOF

chmod 755 "$BUILD/DEBIAN/postinst" "$BUILD/DEBIAN/prerm"

OUT="${PKG}_${VERSION}_all.deb"
dpkg-deb --build --root-owner-group "$BUILD" "$OUT" >/dev/null
echo "built $OUT"
echo
dpkg-deb -c "$OUT" | awk '{print "  " $6, $7, $8}' | grep -v '/$'
echo
echo "install with:  sudo dpkg -i $OUT"
echo "               sudo apt-get -f install     # if dependencies are missing"
