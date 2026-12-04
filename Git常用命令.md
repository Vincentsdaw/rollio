# Rollio 项目 Git 操作指南（新手版）

这份指南帮助你在本地修改 Rollio、上传到自己的 GitHub 仓库，并通过合并请求把功能合并到 `main`。不需要一次记住所有命令，按照当前要做的事情找到对应章节即可。

## 1. 先认识几个地方

| 名称 | 可以怎样理解 | 这个项目中的位置 |
| --- | --- | --- |
| 本地项目 | 电脑上正在编辑的文件 | `/home/www/Rollio` |
| GitHub 仓库 | GitHub 上保存代码和历史的地方 | 你自己的 `Vincentsdaw/rollio` |
| 原作者仓库 | 你最初 fork 的仓库 | `yutingyeti-hub/rollio` |
| 分支 | 从某个版本开始的一条开发线 | 例如 `main`、`功能/整体优化` |
| `main` | 仓库的主要分支 | 一般把完成并检查好的功能合并进来 |
| Pull Request（PR） | 合并请求，请求把一个分支的提交合并到另一个分支 | 可以在 GitHub 上查看差异后合并 |

本项目中的 `origin` 是**你自己的 GitHub 仓库**，`upstream` 是**原作者仓库**。同一个分支名称可能同时存在于本地和 GitHub；本地修改不会自动上传。

每次开始操作，先打开终端并进入项目：

```bash
cd /home/www/Rollio
```

下面的命令可以逐行复制、执行；每一行执行完后按回车。命令行末尾**不用输入反斜杠 `\`**。示例中的分支名、文件名和提交说明要按实际情况替换。

## 2. 最重要的概念：修改、暂存、提交、上传

代码从电脑到 GitHub，一般经过以下步骤：

```text
编辑文件 → git add → git commit → git push → GitHub 上创建合并请求
  工作区      暂存       本地提交       上传
```

1. **工作区**：你正在电脑上编辑的文件。保存文件只改变电脑上的文件。
2. **暂存**：用 `git add` 选择哪些修改要放进下一次提交。
3. **提交**：用 `git commit` 将暂存内容保存成一个本地版本记录。
4. **上传**：用 `git push` 把已经提交的记录上传到 GitHub。没有提交的修改不会被上传。
5. **合并**：在 GitHub 上创建并合并 PR，才会将功能分支的提交加入目标分支，例如你的 `main`。

**上传分支不等于上传所有本地修改，也不等于合并到 `main`。**如果新分支和 `main` 指向同一个提交，GitHub 会提示没有差异可以比较。

## 3. 先看清楚现在处于什么状态

```bash
git status
```

重点看：

- `位于分支 ...`：你现在在哪个分支。
- `尚未暂存以备提交的变更`：已经被 Git 跟踪的文件发生了修改，还没有加入下一次提交。
- `要提交的变更`：已经暂存，准备放入下一次提交。
- `未跟踪的文件`：新出现的文件，还没有加入 Git；不一定都是应该上传的文件。
- `无文件要提交，干净的工作区`：当前没有待提交的修改。即使工作区干净，仍可能有已提交但尚未推送的记录。

查看所有本地分支：

```bash
git branch -vv
```

前面带 `*` 的是当前分支。方括号中的 `origin/...` 表示它跟踪的 GitHub 分支；没有方括号通常表示还没有设置远程跟踪分支。

## 4. 开始一个新功能

推荐从自己的 `main` 创建新分支，让不同功能的修改更容易检查。

**第一步：检查并处理现有修改。**

```bash
git status
```

如果有尚未提交的修改，先确认它们是否属于当前分支：可以检查后提交，或者按第 8 节暂时保存。切换分支时，未提交修改可能跟着出现在另一个分支，也可能阻止切换。

**第二步：切换到 `main` 并更新。**

```bash
git switch main
git pull --ff-only
```

`git switch main` 切换到本地 `main`；`git pull --ff-only` 获取并更新你自己 GitHub 仓库的 `main`。如果第二条失败，先查看提示，不要继续创建分支或使用强制命令。

**第三步：创建并切换到新分支。**

例如，你要开发一个名叫“相机优化”的功能：

```bash
git switch -c 功能/相机优化
```

`-c` 表示创建新分支。如果分支已经存在，去掉 `-c`：

```bash
git switch 功能/相机优化
```

中文分支名可以使用。名称中的 `/` 是分支名的一部分，不会在项目里创建文件夹。切换分支后仍在同一个项目目录中开发。

## 5. 开发完成后：检查、提交、上传

下面以当前分支上的工作为例。上传前请先完成适合该功能的测试。

### 第一步：查看改了什么

```bash
git status
git diff
```

`git diff` 展示**已跟踪文件中尚未暂存**的具体修改：通常 `-` 表示删除的内容，`+` 表示新增的内容。新建的未跟踪文件不会出现在普通 `git diff` 中，要结合 `git status` 检查文件内容。如果显示页面底部有 `:` 或 `(END)`，按 `q` 退出查看。

特别检查本机配置、设备信息、备份、数据、密码和密钥是否应该上传。

### 第二步：选择要提交的文件

如果只提交指定文件，可以写实际路径，例如：

```bash
git add docs/device-console.md
git add scripts/device_console.py
```

如果有多个文件，也可以放在同一行：

```bash
git add docs/device-console.md scripts/device_console.py
```

如果你**已经确认所有未被忽略的新增、修改、删除都属于本次提交**，也可以全部暂存：

```bash
git add -A
```

然后再次检查：

```bash
git status
git diff --cached
```

`git diff --cached` 展示即将提交的内容，包括已暂存的新文件。如果暂存错了文件，可以执行以下命令撤销它的暂存，文件内容仍保留在电脑上：

```bash
git restore --staged 文件路径
```

把 `文件路径` 替换为实际路径。**不要把这条命令误写成 `git restore 文件路径`**：没有 `--staged` 时，它可能丢弃工作区中尚未提交的修改。

### 第三步：创建本地提交

```bash
git commit -m "说明这次完成了什么"
```

把引号内文字改成实际内容，例如 `git commit -m "优化设备连接界面"`。一次提交只包含已经暂存的内容；未暂存的修改仍留在工作区。

### 第四步：上传到自己的 GitHub 仓库

如果这是一个**从未上传过的新分支**，例如当前分支名为 `功能/相机优化`：

```bash
git push -u origin 功能/相机优化
```

`-u` 会为本地分支设置对应的远程跟踪分支。以后继续在该分支提交时，只需：

```bash
git push
```

不知道分支是否已关联远程时，可以用 `git branch -vv` 查看。上传后可再次执行 `git status` 查看状态。

## 6. 在 GitHub 合并到自己的 main

功能分支上传后，在 GitHub 打开你自己的仓库 `Vincentsdaw/rollio`：

1. 选择 **Pull requests → New pull request**。
2. 确认目标仓库（base repository）为 `Vincentsdaw/rollio`，目标分支（base）为 `main`。
3. 确认来源仓库（head repository）也为 `Vincentsdaw/rollio`，来源分支（compare）为你的功能分支，例如 `功能/相机优化`。
4. 查看差异和检查结果，确认没有混入不需要的文件。
5. 点击 **Create pull request**；准备好后点击 **Merge pull request** 并确认。

如果显示 **There isn’t anything to compare**，先确认仓库和分支选对了。也可能是功能分支还没有比 `main` 新的提交：本地未提交的文件不会出现在 GitHub 上。

合并完成后，GitHub 上的 `main` 已经更新，但本地 `main` 不会自动更新。先处理工作区中的未提交修改，然后执行：

```bash
git switch main
git pull --ff-only
```

如果当前只是想继续已有分支的工作，用 `git switch 已有分支名` 切换即可，不需要重新下载项目。

## 7. 获取原作者的更新

`upstream` 代表原作者仓库；`origin` 代表你自己的仓库。下面的操作将原作者 `main` 的更新合并进**当前所在的本地分支**，不会自动更新你的 GitHub `main`。

先检查工作区并确认当前分支：

```bash
git status
```

建议先提交或妥善保存未完成的修改，再获取原作者更新：

```bash
git fetch upstream
git log --oneline HEAD..upstream/main
```

`fetch` 只下载远程记录，不修改当前项目文件；第二条命令列出原作者 `main` 中当前分支尚未包含的提交。确认需要合并后：

```bash
git merge upstream/main
```

Git 会尝试保留双方的提交和修改。如果提示冲突或因本地修改拒绝合并，先查看 `git status` 和提示，解决问题后再继续；不要使用强制覆盖命令。如果解决冲突有困难，可以把完整提示发给助手。合并完成并测试后，在需要时用 `git push` 上传当前分支。

如果希望贡献给原作者，在自己的功能分支推送后创建跨仓库 PR：目标选择 `yutingyeti-hub/rollio` 及维护者要求的分支，来源选择 `Vincentsdaw/rollio` 的功能分支。提交前查看 **Files changed**，确认只包含希望贡献的内容；原仓库维护者审核后决定是否合并。

## 8. 工作做到一半，想切换分支

先运行 `git status`。如果修改已经达到可以保存的阶段，可以按第 5 节提交后再切换。

如果暂时不想提交，可以用 stash 把当前工作暂存起来：

```bash
git stash push -u -m "功能开发中"
git switch 要切换到的已有分支
```

`-u` 会一起保存未跟踪文件；被 `.gitignore` 忽略的文件不会被这条命令保存。stash 是本地临时保存，不会上传到 GitHub。确认 stash 成功后再切换。

以后恢复时，先处理好当前工作区，再切回原分支：

```bash
git switch 原来的分支名
git stash list
```

确认要恢复的是哪一条，例如列表中的 `stash@{0}`，然后执行：

```bash
git stash apply 'stash@{0}'
```

检查文件恢复正确后，才删除对应的 stash：

```bash
git stash drop 'stash@{0}'
```

如果恢复时发生冲突，先处理冲突；`apply` 会保留 stash，方便确认。列表编号会随新增或删除 stash 改变，执行前要再次确认。

## 9. 常用命令速查

| 命令 | 用途 |
| --- | --- |
| `git status` | 查看当前分支和工作区状态 |
| `git branch -vv` | 查看本地分支及远程跟踪关系 |
| `git switch 分支名` | 切换已有分支 |
| `git switch -c 分支名` | 创建并切换到新分支 |
| `git diff` | 查看已跟踪文件中尚未暂存的修改 |
| `git add 文件路径` | 选择文件加入暂存区 |
| `git diff --cached` | 查看已经暂存、准备提交的修改 |
| `git commit -m "说明"` | 创建一次本地提交 |
| `git push` | 上传已提交的记录 |
| `git pull --ff-only` | 获取并快进更新当前跟踪分支 |
| `git log --oneline -5` | 查看最近五次提交 |
| `git remote -v` | 查看 `origin`、`upstream` 指向哪里 |

遇到看不懂的提示时，可以先停下来运行 `git status`，把完整输出提供给助手。不要随意执行 `git reset --hard`、`git clean` 或强制推送，它们可能覆盖或删除工作。
