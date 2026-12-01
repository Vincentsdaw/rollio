# debian/

`debian/` is the static template for the core `rollio` `.deb`. `build.py
package` (via `buildlib/deb.py`) treats this whole tree as the package root: it
copies `debian/` into the staging directory, layers the freshly-built Rust
binaries plus the C++ camera driver(s) (`/usr/bin/`) and UI bundles
(`/usr/share/rollio/`) on top, then runs `dpkg-deb --build`. Nothing else
outside this directory is needed at pack time, so packaging no longer reaches
into `third_party/`.

Cora-family device binaries live in a separate `rollio-cora` package built
from `debian-cora/`. That package depends on `cora-sdk` and deliberately does
not own `/opt/cora`, avoiding file ownership conflicts with the SDK deb.

```
debian/
├── DEBIAN/
│   ├── control.in   # template; build.py substitutes @DEB_VERSION@,
│   │                #            @DEB_ARCH@, @SHLIBS@ at pack time
│   ├── postinst     # CAN module loads + udev/systemd reload (configure)
│   ├── prerm        # stop/disable rollio-collect.service on removal
│   └── postrm       # udev/systemd reload, prune /etc/udev/rules.d/*airbot* on purge
├── bin/             # → /bin/ (== /usr/bin via Ubuntu usrmerge)
│   ├── bind_airbot_device
│   ├── can_add.sh
│   ├── rollio-collect-enable
│   └── slcan_add.sh
└── lib/             # → /lib/
    ├── systemd/system/{rollio-collect.service,slcan@.service}
    └── udev/rules.d/{90-usb-can.rules,90-usb-slcan.rules}
```

The CAN helper scripts, udev rules, and `slcan@.service` were originally
sourced from `third_party/airbot-play-rust/root/`. They are now vendored
here so the rollio packaging is self-contained; if upstream changes those
files, refresh the copies in this directory.

Edit files in place. The staged tree under `.deb-staging/rollio/` is wiped
and recreated on every `./build.py package --targets core` run.
