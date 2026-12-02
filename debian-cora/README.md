# debian-cora/

`debian-cora/` is the static template for the optional `rollio-cora`
package. `build.py package` (`--targets cora`) copies this tree into
`.deb-staging/rollio-cora/`, layers the Cora-family device bridge binaries
under `/usr/bin`, moves the real ELFs to `/usr/libexec/rollio`, and leaves
wrapper scripts on `PATH`.

The package intentionally does not stage `/opt/cora`. That tree is owned by
the upstream `cora-sdk` package, which `rollio-cora` declares as an exact
version dependency.

Installing `cora-sdk` and `rollio-cora` in one OTA transaction is sufficient;
the generated wrappers use `/opt/cora/lib` automatically. No follow-up
environment export or repair command is required.
