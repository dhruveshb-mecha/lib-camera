%{!?project_version: %global project_version 0.8.0}
%{!?commit: %global commit 0000000000000000000000000000000000000000}
%{!?shortcommit: %global shortcommit %(echo %{commit} | cut -c1-7)}
%{!?snapshot_release: %global snapshot_release 1.git%{shortcommit}}
%{!?gst_version: %global gst_version 1.29.2}

Name:           libcamera
Version:        %{project_version}
Release:        %{snapshot_release}%{?dist}
Summary:        Camera support library for Linux with RkISP1 support
License:        LGPL-2.1-or-later AND CC0-1.0
URL:            https://libcamera.org
Source0:        %{name}-%{commit}.tar.gz

BuildRequires:  meson >= 1.0.1
BuildRequires:  ninja-build
BuildRequires:  gcc
BuildRequires:  gcc-c++
BuildRequires:  pkgconfig
BuildRequires:  python3-devel
BuildRequires:  python3-jinja2
BuildRequires:  python3-pyyaml
BuildRequires:  python3-ply
BuildRequires:  glib2-devel >= 2.62
BuildRequires:  libdrm-devel
BuildRequires:  boost-devel
BuildRequires:  libyaml-devel
BuildRequires:  openssl-devel
BuildRequires:  systemd-devel
BuildRequires:  openssl
BuildRequires:  libevent-devel
# Custom GStreamer installed under /opt/gstreamer
BuildRequires:  gstreamer-devel = %{gst_version}

Requires:       gstreamer = %{gst_version}
Requires:       libyaml

%description
libcamera %{version} built from commit %{commit}, configured for Comet camera
devices with GStreamer integration, the RkISP1 pipeline, the rkisp1 and softisp
IPA modules, and the V4L2 compatibility layer.

%package devel
Summary:        Development files for %{name}
Requires:       %{name}%{?_isa} = %{version}-%{release}
Requires:       gstreamer-devel = %{gst_version}

%description devel
Headers, pkg-config metadata, and linker symlinks for building software against
the Comet libcamera package installed under /opt/libcamera.

%prep
%autosetup -n %{name}-%{commit}

%build
export CCACHE_DISABLE=1
# Make Meson find the custom GStreamer first
export PKG_CONFIG_PATH=/opt/gstreamer/lib64/pkgconfig${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}

meson setup builddir \
  --prefix=/opt/libcamera \
  --libdir=lib64 \
  --buildtype=release \
  -Dgstreamer=enabled \
  -Dpipelines=rkisp1 \
  -Dipas=rkisp1,softisp \
  -Dcam=enabled \
  -Dqcam=disabled \
  -Ddocumentation=disabled \
  -Dlc-compliance=disabled \
  -Dv4l2=enabled

meson compile -C builddir %{?_smp_mflags}

%install
DESTDIR=%{buildroot} meson install -C builddir

# Fail the build if critical modules are missing
test -f %{buildroot}/opt/libcamera/lib64/libcamera/ipa/ipa_rkisp1.so || { echo "FATAL: ipa_rkisp1.so missing"; exit 1; }
test -f %{buildroot}/opt/libcamera/lib64/gstreamer-1.0/libgstlibcamera.so || { echo "FATAL: libgstlibcamera.so missing"; exit 1; }

# Install the GStreamer plugin into the custom GStreamer plugin directory
install -d %{buildroot}/opt/gstreamer/lib64/gstreamer-1.0
mv %{buildroot}/opt/libcamera/lib64/gstreamer-1.0/libgstlibcamera.so %{buildroot}/opt/gstreamer/lib64/gstreamer-1.0/
rm -rf %{buildroot}/opt/libcamera/lib64/gstreamer-1.0

install -d %{buildroot}%{_sysconfdir}/profile.d
cat > %{buildroot}%{_sysconfdir}/profile.d/libcamera.sh <<'EOF'
if [ -z "${_COMET_LIBCAMERA_SETUP_DONE:-}" ]; then
  export PATH=/opt/libcamera/bin${PATH:+:$PATH}
  export PKG_CONFIG_PATH=/opt/libcamera/lib64/pkgconfig${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}
  export _COMET_LIBCAMERA_SETUP_DONE=1
fi
EOF

install -d %{buildroot}%{_sysconfdir}/ld.so.conf.d
cat > %{buildroot}%{_sysconfdir}/ld.so.conf.d/libcamera.conf <<'EOF'
/opt/libcamera/lib64
EOF

%files
%license COPYING.rst LICENSES/*
/opt/libcamera/
/opt/gstreamer/lib64/gstreamer-1.0/libgstlibcamera.so
%exclude /opt/libcamera/include
%exclude /opt/libcamera/lib64/pkgconfig
%exclude /opt/libcamera/lib64/*.so
%{_sysconfdir}/profile.d/libcamera.sh
%{_sysconfdir}/ld.so.conf.d/libcamera.conf

%files devel
/opt/libcamera/include/
/opt/libcamera/lib64/pkgconfig/
/opt/libcamera/lib64/*.so

%post -p /sbin/ldconfig
%postun -p /sbin/ldconfig

%changelog
* Thu Dec 10 2026 Mecha Camera Build <build@mecha.local> - 0.8.0-1
- Package libcamera v0.8.0 for Fedora 45 aarch64 against custom GStreamer 1.29.2.
- Use the softisp IPA name (renamed from simple in v0.8.0).
- Install libgstlibcamera.so into /opt/gstreamer/lib64/gstreamer-1.0.
