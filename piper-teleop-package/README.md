> **适用范围：历史单臂遥操运行包。** 当前脚本未包含双臂三相机 LeRobot 采集所需的 encoder、LeRobot assembler/storage 和相机驱动。不要将它当作当前完整采集系统的迁移包。当前部署请使用 [源码部署说明](../docs/piper-linux-deployment.md)。

# PiPER 遥操独立打包目录

本目录为本次新增内容。原项目的既有代码、配置和构建入口保持不变。

- `dist/`：可迁移运行包、SHA256、完整中文说明及验证结果。
- `templates/`：仅用于运行包的入口脚本、离线检查、服务配置和使用说明。
- `build.py`：从原项目只读提取已有二进制和 Python 依赖，在本目录生成精简包。

从原项目根目录重新打包：

```bash
python3 piper-teleop-package/build.py package
```

只预览：

```bash
python3 piper-teleop-package/build.py package --dry-run
```

可加 `--release` 读取已构建的 release 产物。部署到新主机只需复制 `dist/` 中的压缩包、校验文件和使用说明。
