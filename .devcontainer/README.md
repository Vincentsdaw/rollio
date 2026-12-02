# Devcontainer

This devcontainer uses the **same image as GitLab CI** (`CI_IMAGE` in
[`../.gitlab-ci.yml`](../.gitlab-ci.yml)), so your local environment is
byte-identical to CI. The image is toolchain-only (host amd64 + arm64 cross);
it is built from [`../Dockerfile`](../Dockerfile) by `build.py ci-image`.

## Pulling the image

The image lives in the project's GitLab container registry. Log in once:

```bash
docker login registry.jihulab.com
```

Then "Reopen in Container". No registry access? Edit
[`devcontainer.json`](devcontainer.json): comment out `"image"` and uncomment
the `"build"` block to build the same image locally from `../Dockerfile`.

## Building inside the container

```bash
./build.py build --release                 # native amd64 (targets Ubuntu 24.04)
./build.py test
./build.py package --release               # deb + wheels into dist/

# arm64 (Horizon X5) -- cross-build against the external jammy/X5 rootfs:
./build.py sysroot --arch arm64            # assemble .sysroot/aarch64-linux-gnu from prebuilt/
export ROLLIO_ARM64_SYSROOT="$PWD/.sysroot/aarch64-linux-gnu"
./build.py build --release --arch arm64
./build.py package --release --arch arm64
```

There is no separate "x5-build": the X5 package is just the arm64 target with
the X5 rootfs supplied via `ROLLIO_ARM64_SYSROOT`.
