# Git 常用命令

在终端逐行执行命令，行末不要输入反斜杠 `\`。本项目目录为：

```bash
cd /home/www/Rollio
```

`origin` 是自己的 GitHub 仓库，`upstream` 是原作者的仓库。以下上传操作使用 `origin`。

## 查看当前状态

```bash
git status                 # 查看当前分支和文件修改状态
git branch -vv             # 查看本地分支及其跟踪的远程分支
git diff                   # 查看尚未暂存的具体修改
git diff --cached          # 查看已暂存、将要提交的修改
git log --oneline -5       # 查看最近五次提交
```

## 继续开发设备连接界面

切换分支前先查看 `git status`；如有未提交的修改，先确认如何保存，避免把它们带到其他分支。

```bash
cd /home/www/Rollio
git status
git switch 功能/设备连接ui界面
```

该分支已经在本地创建，并配置了 `origin` 远程跟踪关系。完成修改并测试后：

```bash
git status
git diff
git add -A
git diff --cached
git commit -m "更新设备连接UI界面"
git push
```

- `git add -A`：将所有未被忽略的新增、修改和删除加入暂存区。提交前检查是否包含不应上传的文件。
- `git commit -m "..."`：将暂存内容保存为本地提交，引号内替换成实际修改说明。
- `git push`：将提交上传到当前分支跟踪的 GitHub 分支。没有文件修改时不需要提交；已有未上传提交时仍可推送。

如果将来创建了一个尚未关联远程的新分支，首次上传用：

```bash
git push -u origin 分支名
```

## 开发新的独立功能

先在 GitHub 将已完成的功能分支合并到自己的 `main`，然后在终端更新本地 `main` 并创建新分支：

```bash
cd /home/www/Rollio
git status
git switch main
git pull --ff-only
git switch -c 功能/新功能名称
```

将 `功能/新功能名称` 替换成需要的分支名。`git pull --ff-only` 只在可以快进更新时执行更新；如果失败，先检查状态和分支历史，不要强行覆盖。

开发完成后，使用上面的检查、暂存和提交命令，再首次上传：

```bash
git push -u origin 功能/新功能名称
```

在 GitHub 创建 Pull Request，将自己仓库的功能分支合并到自己仓库的 `main`。合并后回到本地执行：

```bash
git switch main
git pull --ff-only
```

分支名中的 `/` 是名称的一部分，不会创建本地文件夹。`git switch -c` 只用于创建尚不存在的分支；切换到已有分支使用 `git switch 分支名`。
