# Git 协作规范

五个人、两条技术栈（C++ 固件 + Python 上位机）、一个中文路径的交付目录。
这套规范就是为这三个约束设计的，**不是抄来的模板**。

---

## 一、先解决三个真问题

在定分支模型之前，有三个坑必须先处理，否则用什么模型都白搭。

### 问题 1：代码现在有两份

`D:\school\...\台灯项目框架\esp32\` 和 `D:\Embedded\lianghua\` 是同一份代码的两个副本，
`host/` 也一样。改错地方、改完忘了同步，是这类项目最典型的翻车方式。

**原则：仓库是唯一真源，`D:\Embedded\lianghua` 降级为「构建目录」。**

```
台灯项目框架/            ← 唯一真源，git 管这里，人在这里改
    esp32/               ← 源码
    host/

D:\Embedded\lianghua/    ← 派生物，只用来编译，不在这里改代码
```

编译走一条命令，自动同步 + 编译：

```powershell
.\tools\build_firmware.ps1              # 同步到 D:\Embedded\lianghua 并编译
.\tools\build_firmware.ps1 -Upload      # 同步 + 编译 + 烧录 COM3
.\tools\build_firmware.ps1 -Test        # 只跑 native 单测（中文路径直接跑，不用同步）
```

为什么非要多这一层：中文路径下 xtensa 链接器会 `cannot open map file`，
这是工具链问题，改不了。但 `pio test -e native` 在中文路径下是正常的（已验证 30/30），
所以日常写代码 + 跑单测**全在中文目录**，只有烧录才走同步。

### 问题 2：五个人的改动会撞车

`docs/分工与任务.md` 已经切好了边界，git 层面用 `CODEOWNERS` 固化：

| 路径 | 负责人 | 别人能不能改 |
|---|---|---|
| `esp32/` | 孙朝源 | 不能，提 issue |
| `host/lamp_host/vision/` | 李泫铭 | 不能 |
| `host/lamp_host/voice/`、`brain/llm.py` | 李明轩 | 不能 |
| `host/lamp_host/panel/` | 杨瑞 | 不能 |
| `host/docs/`、`runtime.py`、`settings.yaml` | 全体 | 要改先在群里说 |

### 问题 3：密钥和二进制不能进仓库

- 云端 key 一律走 `host/config/settings.local.yaml`（已 gitignore）或环境变量
- 第三方库 `参考/python-dvr/`（7.7 MB）原样提交，**不修改**，改了就说明你在改别人的库
- PDF / xlsx / jpg 提交一次就不再变，成本可接受；**不要反复覆盖同名二进制**，git 会存全量副本

---

## 二、分支模型：主干开发 + 短分支 + PR 合入

长期只保留 `main` 一条主干线，不设长期 `develop` / `release` 分支，也不多人共用一条功能分支。**后续所有功能、修复、文档改动统一走「短分支 + PR」合入 main，禁止直接改完 main 就 push。**

不要 git-flow（`develop`/`release`/`hotfix` 那套），五个人用不上，只会增加合并次数。

```
main ──●──●──────●──────●──────●──▶   永远可编译、测试全绿
        \        /       \    /
         ●──●──●          ●─●        feat 分支，活不过 2 天
```

规则只有五条：

1. `main` 上的任何提交都必须能通过测试（`host` 全量单测 + `esp32` native 单测，当前基线 295 条 + 31 条）
2. 任何改动都从最新 `main` 切短分支，**不直接在 main 上改、不直接向 main push**
3. 短分支只做一件事，活不过 2 天，做不完就拆小
4. 推短分支后去 GitHub 开 PR，标题写清楚改了什么；合并前至少一个人 review，CI 三个 job 全绿后选 **Squash and merge** 合入
5. 合并后立即删除这条短分支：本地 `git branch -d <branch>`，远程在 PR 页面点 **Delete branch**（或 `git push origin --delete <branch>`），不要在远程堆积已合并的历史分支

标准流程：`git switch main && git pull` → `git switch -c <type>/<简短描述>` → 改代码 → 提交 → `git push -u origin <分支>` → GitHub 开 PR → review + CI 通过 → Squash and merge → 删分支。完整命令见 §六「每天怎么用」。

### 分支命名

```
feat/s02-yolo-detect          新功能：编号 + 一句话
fix/firmware-pose-known       修 bug
docs/git-workflow             文档
refactor/host-split-context   重构
chore/ci-setup                杂务（CI、依赖、脚本）
```

> 远程只保留 `main` 作为长期分支；已合入的旧功能分支清理掉即可，不要留作“备份”。

---

## 三、提交规范

格式：`<type>(<scope>): <中文描述>`

```
feat(vision): 接入 YOLOv8n，桌面坐标映射到固件坐标系
fix(firmware): 上电不再假设位姿等于 home，强制下发绝对位置
docs(host): 补 §5.1 上下文层的裁剪策略
test(host): 补云端接口的 401/500 分支
chore(ci): 加 GitHub Actions，跑两边单测
```

- `type`：`feat` / `fix` / `docs` / `test` / `refactor` / `chore` / `build`
- `scope`：`firmware` / `host` / `vision` / `voice` / `brain` / `panel` / `tools` / `docs`
- 描述写**做了什么、为什么**，不写"update"、"修改一下"

一次提交只做一件事。既改了固件又改了上位机的，拆成两个提交——以后 `git bisect` 找 bug 时你会感谢自己。

---

## 四、版本与 tag

固件版本号在 `esp32/src/BoardConfig.h`，上位机接口契约在 `host/docs/02-接口契约.md` 头部。
打 tag 和这两处必须一致：

```bash
git tag -a fw-v0.4.0 -m "固件 0.4.0：EVT 上报 + OK 哨兵 + mDNS"
git tag -a host-v0.4  -m "上位机接口契约 v0.4：补上下文层"
git push origin --tags
```

**什么时候打 tag**：能烧进板子跑、或者能演示的时候。不要每次提交都打。

---

## 五、CI 与提交前检查

### 提交前（本地，快）

`.githooks/pre-commit` 会自动跑：

- 改动涉及 `host/` → `python -m unittest discover -s tests`
- 改动涉及 `esp32/lib/` 或 `esp32/test/` → `pio test -e native`
- 任何提交 → 扫一遍有没有 `sk-` 开头的 key、`LTAI` 开头的 AccessKey

启用一次即可（每个 clone 都要执行）：

```bash
git config core.hooksPath .githooks
```

### 推送后（远程，全量）

`.github/workflows/ci.yml` 两个 job：

| job | 干什么 |
|---|---|
| `host` | Ubuntu + Python 3.11，只装 `pyyaml`，跑 106 条基础单测（面板测试缺依赖时 skip） |
| `panel` | Ubuntu + Python 3.11，装面板测试依赖，跑 38 条面板单测 |
| `firmware-native` | Ubuntu + PlatformIO，`pio test -e native` 跑 30 条 |

**注意**：CI 里**不跑** `pio run -e esp32dev`。那是交叉编译，耗时 3 分钟且需要下载 200 MB 工具链，
每次提交都跑不值。烧录前的完整编译在本地做。

---

## 六、每天怎么用

### 第一天（每个组员）

仓库地址：<https://github.com/bailiudada/desk-lamp-arm>

```bash
git clone https://github.com/bailiudada/desk-lamp-arm.git
cd desk-lamp-arm
git config core.hooksPath .githooks
git config core.quotepath false      # 中文文件名正常显示，不显示 \344\270\255

# 提交署名：真名拼音 + GitHub 免回信邮箱（见下方"署名规范"）
git config user.name  "Li Xuanming"
git config user.email "312371381+Ashy-stars@users.noreply.github.com"

cd host && pip install -r requirements.txt
python -m unittest discover -s tests     # 应该 106 条全绿（面板 38 条另跑）
```

### 署名规范（组长已定，必须照做）

**名字用真名拼音，邮箱用 GitHub 的 `noreply` 地址。** 两条都不能改。

为什么不能随便填邮箱：GitHub 是**靠邮箱认人**的，`user.name` 只是显示用的字符串。
邮箱对不上账号，提交记录里虽然有你的名字，但**不算你的贡献**，PR 里也没有你的头像，
`git log --author` 也搜不到你。之前写的 `@lamp.local` 就是这个问题，现在已经作废。

| 人 | 账号 | `user.name` | `user.email` |
|---|---|---|---|
| 孙朝源 | `bailiudada` | `Sun Zhaoyuan` | `138186214+bailiudada@users.noreply.github.com` |
| 李明轩 | `bayleighp248` | `Li Mingxuan` | `247109672+bayleighp248@users.noreply.github.com` |
| 杨瑞 | `Jamjamljy` | `Yang Rui` | `365851626+Jamjamljy@users.noreply.github.com` |
| 李泫铭 | `Ashy-stars` | `Li Xuanming` | `312371381+Ashy-stars@users.noreply.github.com` |
| 陶吴辰 | `colintao` | `Tao Wuchen` | `96122292+colintao@users.noreply.github.com` |

三条硬规矩：

1. **只设仓库级**（`git config --local`，在仓库目录里执行就是默认行为）。不要加 `--global`，
   否则会改掉你自己其他项目的署名。
2. 邮箱必须是上面那个 `数字ID+账号@users.noreply.github.com` 的形式。这个地址不会暴露真实邮箱，
   而且一定匹配账号。想用学校邮箱也行，但必须先在 GitHub 账号的 Emails 里验证过。
3. 禁止填别人的邮箱、`root@localhost`、`admin@` 这类。填了别人的已验证邮箱，提交会被算到对方头上。

设完自查一条命令：

```bash
git log -3 --format='%an <%ae>'
```

看到自己的拼音名和 `@users.noreply.github.com` 就对了。

### 两种接入方式

仓库已公开，**读**不需要授权，但**写**仍然要权限。按情况选一种：

| 方式 | 怎么用 | 适合 |
|---|---|---|
| **A. 协作者** | 接受邀请后直接 `git push` 到 `origin` | 核心成员，天天改 |
| **B. Fork + PR** | Fork 到自己账号，改完向上游提 PR | 临时参与、不想被加权限 |

A 的日常流程就是下面几节。B 的流程多两步：

```bash
# 在网页上点 Fork，然后
git clone https://github.com/<你的用户名>/desk-lamp-arm.git
cd desk-lamp-arm
git remote add upstream https://github.com/bailiudada/desk-lamp-arm.git
git switch -c feat/s02-yolo-detect
# ...改代码、提交...
git push -u origin feat/s02-yolo-detect
```

推完去上游仓库页面点 **Compare & pull request**。合并仍然只有维护者能做，Fork 不会自动获得写权限。

### 每天开工

```bash
git switch main
git pull
git switch -c feat/s02-yolo-detect
```

### 提交

```bash
git add host/lamp_host/vision/yolo.py
git commit -m "feat(vision): 接入 YOLOv8n，桌面坐标映射到固件坐标系"
git push -u origin feat/s02-yolo-detect
```

### 合并前

```bash
git switch main && git pull
git switch feat/s02-yolo-detect
git rebase main                  # 把 main 的新提交垫到下面，历史保持直线
# 解决冲突 → git add → git rebase --continue
python -m unittest discover -s tests   # 必须全绿
git push --force-with-lease
```

然后开 PR，@ 一个人 review，合并时选 **Squash and merge**（一个 PR 变成 main 上一个提交，历史干净）。

---

## 七、几个必须知道的坑

### 中文文件名显示成 `\344\270\255`

```bash
git config --global core.quotepath false
```

只是显示问题，文件本身没坏。

### 换行符把整个文件标成改动

已经用 `.gitattributes` 统一了：源码 LF、Windows 脚本 CRLF。**不要关掉它**，
否则某个人用不同编辑器保存一次，diff 里全是红绿。

### 误提交了 key

**key 一旦 push 上去就当已泄露，第一件事是去控制台吊销重发，不是删文件。**

删历史很麻烦（要 `git filter-repo` 重写所有提交、所有人重新 clone），而且 fork 和缓存里还有。
换 key 只花两分钟，删历史要花两小时还可能出错。

### `esp32/` 里出现 `.pio/`

`.gitignore` 已经排除了。如果还是被 add 进去：

```bash
git rm -r --cached esp32/.pio
```

### 有人直接在 `D:\Embedded\lianghua` 改代码

这是最容易发生的事，因为那儿能直接编译。发现后：

```bash
# 在 lianghua 里看改了什么
cd /d/Embedded/lianghua && git status   # 如果它不是仓库，就 diff 一下
# 手工搬回 台灯项目框架/esp32/，然后在构建目录重新同步覆盖
.\tools\build_firmware.ps1
```

`build_firmware.ps1` 用的是 `robocopy /MIR`（镜像），**构建目录里手改的东西会被直接覆盖**。
这条要提前跟全组说清楚。

---

## 八、远程仓库放哪

| 选项 | 适合 | 注意 |
|---|---|---|
| GitHub 私有仓库 | 有外网、想要 Actions | 免费额度够用，Actions 2000 分钟/月 |
| Gitee 私有仓库 | 国内网络快 | 免费版 CI 有限，可只用来托管 |
| 学校 GitLab | 老师要求提交记录 | 看学校是否给 CI |
| 只本地 + U 盘 | 完全离线 | 至少每天 `git bundle` 备份一次 |

**建议**：GitHub 私有仓库做主线（CI 好用），演示前 `git bundle create backup.bundle --all` 存一份到 U 盘。
不要把 `.git` 目录塞进交付压缩包——评阅的人不需要，而且会让包大好几倍。
