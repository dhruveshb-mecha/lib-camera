#!/usr/bin/env bash
# SPDX-License-Identifier: CC0-1.0
#
# Build libcamera RPMs for Fedora 45 against the custom GStreamer RPMs.
#
# Usage: build-rpm.sh <gstreamer-rpm-dir> <output-dir>
#
# <gstreamer-rpm-dir> must contain the gstreamer and gstreamer-devel RPMs.
# Runs on a Fedora 45 system (or fedora:45 container) as root, from inside a
# full (non-shallow) git checkout of this repository.

set -euo pipefail

if [[ $# -ne 2 ]]; then
	echo "Usage: $0 <gstreamer-rpm-dir> <output-dir>" >&2
	exit 2
fi

gst_dir="$(realpath "$1")"
mkdir -p "$2"
out_dir="$(realpath "$2")"

cd "$(git rev-parse --show-toplevel)"
spec="packaging/fedora/libcamera.spec"

. /etc/os-release
if [[ "$ID" != "fedora" || "$VERSION_ID" != "45" ]]; then
	echo "Fedora 45 required, found $ID $VERSION_ID" >&2
	exit 1
fi

commit="$(git rev-parse HEAD)"
short="${commit:0:7}"
version="$(grep -m1 -oP "^\s*version\s*:\s*'\K[0-9]+\.[0-9]+\.[0-9]+" meson.build)"
# Commit count keeps the release monotonic across merges for dnf upgrades.
release="$(git rev-list --count HEAD).git${short}"

shopt -s nullglob
gst_rpms=("$gst_dir"/gstreamer-[0-9]*.aarch64.rpm)
if [[ ${#gst_rpms[@]} -ne 1 ]]; then
	echo "Expected exactly one gstreamer RPM in $gst_dir" >&2
	exit 1
fi
gst_version="$(rpm -qp --qf '%{VERSION}' "${gst_rpms[0]}")"

echo "==> libcamera $version-$release.fc45 ($commit), gstreamer $gst_version"

defines=(
	--define "dist .fc45"
	--define "project_version $version"
	--define "snapshot_release $release"
	--define "commit $commit"
	--define "shortcommit $short"
	--define "gst_version $gst_version"
)

# Serve the custom GStreamer RPMs as a local repository so builddep can
# resolve the versioned gstreamer-devel requirement.
createrepo_c -q "$gst_dir"
dnf -y builddep \
	--repofrompath="mecha-gst,file://$gst_dir" \
	--setopt=mecha-gst.gpgcheck=0 \
	"${defines[@]}" "$spec"

topdir="$HOME/rpmbuild"
rm -rf "$topdir"
mkdir -p "$topdir"/{SOURCES,RPMS,SRPMS}
git archive --format=tar.gz --prefix="libcamera-$commit/" \
	-o "$topdir/SOURCES/libcamera-$commit.tar.gz" HEAD

rpmbuild -ba "${defines[@]}" "$spec"

# Validate the produced packages.
rpms=("$topdir"/RPMS/*/*.rpm "$topdir"/SRPMS/*.rpm)
for f in "${rpms[@]}"; do
	case "$f" in
	*.fc45.aarch64.rpm | *.fc45.src.rpm) ;;
	*) echo "Unexpected package: $f" >&2; exit 1 ;;
	esac
done

main="$topdir/RPMS/aarch64/libcamera-$version-$release.fc45.aarch64.rpm"
files="$(rpm -qpl "$main")"
for want in ipa_rkisp1.so libgstlibcamera.so v4l2-compat.so libcamera.so.; do
	grep -q "$want" <<< "$files" || { echo "$want missing from $main" >&2; exit 1; }
done
rpm -qp --requires "$main" | grep -qx "gstreamer = $gst_version" ||
	{ echo "$main does not require gstreamer = $gst_version" >&2; exit 1; }

cp "${rpms[@]}" "$out_dir/"
{
	echo "VERSION=$version"
	echo "RELEASE=$release"
	echo "SHORT=$short"
	echo "GST_VERSION=$gst_version"
} > "$out_dir/build.env"

echo "==> Built packages:"
rpm -qp --qf '%{NAME}-%{VERSION}-%{RELEASE}.%{ARCH}\n' "${rpms[@]}"
