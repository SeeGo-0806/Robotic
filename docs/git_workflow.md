# GitHub 关联与日常更新/备份速查

## 一、首次使用配置（只需做一次）

### 1. 设置您的 Git 用户名和邮箱
在 PowerShell 或终端中运行（替换为您的 GitHub 用户名和邮箱）：

```powershell
git config --global user.name "你的名字或GitHub用户名"
git config --global user.email "你的邮箱@example.com"
```

### 2. 在 GitHub 上新建一个空仓库
1. 登录 [GitHub](https://github.com)，点击右上角 **`+` → `New repository`**。
2. 仓库名建议填 `Robotic`（可选 Private 私有仓库，保护您的数据和配置）。
3. **不要勾选** `Add a README file` 或 `.gitignore`（本地已经建好了）。
4. 创建后复制仓库地址，例如 `https://github.com/你的用户名/Robotic.git`。

### 3. 关联远程仓库并首次推送
在 `C:\Robotic` 目录下执行：

```powershell
cd C:\Robotic
git remote add origin https://github.com/你的用户名/Robotic.git
git branch -M main
git push -u origin main
```

> 首次 `git push` 时会弹出 GitHub 登录窗口，按提示在浏览器中授权登录即可。

---

## 二、日常更新与备份（每次改完配置/脚本/实验记录后）

```powershell
cd C:\Robotic
git status                        # 1. 查看改动了哪些文件
git add .                         # 2. 加入暂存区（大数据集和权重已被 .gitignore 自动忽略）
git commit -m "记录本次修改说明"    # 3. 提交到本地版本库
git push                          # 4. 推送备份到 GitHub
```

## 三、换电脑或拉取最新更新

```powershell
cd C:\Robotic
git pull                          # 拉取 GitHub 最新版本
```

## 四、常见问题
- **如果发现某个大文件差点被 `git add` 进来**：不要强行推送！把它移到 `raw/`、`checkpoints/` 或 `models/` 目录，或把后缀名加进 `.gitignore`。
- **回退某次误修改的文件**：`git checkout -- 文件路径`。
